//! 원본 RTAB-Map 0.24.2(C++, cpp/rtab.cc)을 위치 추적 백엔드로(`rtabmap` 기능). 카메라 입력(rsdriver · 녹화 재생)과
//! 받는 쪽(물체 기억 줄)은 포팅판과 같고, 장면마다 컬러 · 깊이를 원본 Odometry + Rtabmap 에 넣어 위치 · 그래프 블록을 받는다.
//! 설정 = docs/rtabmap_orig.ini(빌드에 넣음) ← 명령줄 `--Group/Name 값`.
use crate::app::{Args, LocalQ, Sink};
use crate::backend::SlamBackend;
use crate::io::{FrameSource, Prep, TumSource};
use crate::stream::{GraphNode, OutFrame};
use crate::{Features, Frame};
use std::ffi::{CString, c_char, c_int, c_void};

const INI: &str = include_str!("../../docs/rtabmap_orig.ini");

/// cpp/rtab.cc RtabOut 과 같은 배치
#[repr(C)]
#[derive(Default)]
struct Out {
    flags: u32,
    map_id: u32,
    anchor: u32,
    looped: i32,
    features: i32,
    inliers: i32,
    t: [f64; 12],
    odom_ms: f64,
    slam_ms: f64,
}

unsafe extern "C" {
    fn rtab_new(ini: *const c_char, n: c_int, keys: *const *const c_char, vals: *const *const c_char) -> *mut c_void;
    fn rtab_reset(h: *mut c_void);
    fn rtab_need_restart(h: *mut c_void) -> c_int;
    fn rtab_step(h: *mut c_void, color: *const u8, is_rgb: c_int, depth_mm: *const u16, w: c_int, hh: c_int, fx: f64, fy: f64, cx: f64, cy: f64, t: f64, send: c_int, out: *mut Out) -> c_int;
    fn rtab_graph(h: *mut c_void, ids: *mut u32, held: *mut u32, t: *mut f64, cap: c_int) -> c_int;
    fn rtab_free(h: *mut c_void);
    fn rtab_set_imu(h: *mut c_void, r_ci: *const f64);
    fn rtab_imu(h: *mut c_void, t: f64, gx: f64, gy: f64, gz: f64, ax: f64, ay: f64, az: f64);
}

pub struct Rtab {
    h: *mut c_void,
    sink: Sink,
    n: i64,
    send_every: i64,
    reset_file: String,
    reset_at: i64,
    odom_ms: f64,
    slam_ms: (f64, i64),
    /// IMU 읽기 링 · 시각 보정(t_imu = t_cam + shift)
    imu: Option<(std::sync::Arc<crate::imu::Ring>, f64)>,
    /// 녹화 IMU 재생(--imu-csv)
    replay: Option<crate::imu::CsvReplay>,
    /// --stats: 장면마다 시각 · 상태(놓침 · 맡아 둠 · 새 지도 · 루프) · 특징 · 맞은 점
    stats: Option<std::io::BufWriter<std::fs::File>>,
}

// SAFETY: 한 스레드(처리 루프)만 부른다
unsafe impl Send for Rtab {}

impl Rtab {
    /// 이번 장면의 그래프 블록 노드
    fn graph(&mut self) -> Vec<GraphNode> {
        let mut cap = 64usize;
        loop {
            let (mut ids, mut held, mut t) = (vec![0u32; cap], vec![0u32; cap], vec![0f64; cap * 12]);
            // SAFETY: 세 버퍼 모두 cap 칸
            let k = unsafe { rtab_graph(self.h, ids.as_mut_ptr(), held.as_mut_ptr(), t.as_mut_ptr(), cap as c_int) } as usize;
            if k <= cap {
                return (0..k).map(|i| GraphNode { id: ids[i], held: held[i], t: t[i * 12..i * 12 + 12].try_into().unwrap() }).collect();
            }
            cap = k;
        }
    }
}

impl SlamBackend for Rtab {
    fn step(&mut self, mut f: Frame, _read_ms: f64, _prepped: Option<Features>) -> bool {
        let n = self.n;
        // 리셋 요청(뷰어 Reset) · 지도가 작을 때 놓쳐 처음부터: 위치 추적과 지도를 비우고 받는 쪽에 리셋 블록
        let reset_req = n == self.reset_at || common::control::take_reset() || (!self.reset_file.is_empty() && std::path::Path::new(&self.reset_file).exists());
        if reset_req {
            let _ = std::fs::remove_file(&self.reset_file);
        }
        // SAFETY: 살아 있는 핸들
        if reset_req || unsafe { rtab_need_restart(self.h) } != 0 {
            common::info!("장면 {n}: {} → 위치 추적·지도를 처음부터", if reset_req { "리셋" } else { "지도가 작을 때 놓침" });
            unsafe { rtab_reset(self.h) };
            if !self.sink.push(OutFrame { reset: true, ..Default::default() }) {
                return false;
            }
        }
        // 지금까지 들어온 IMU 표본을 장면보다 먼저(위치 추적이 장면 시각의 IMU 자세를 앞뒤 표본으로 끼워 구함)
        if let Some((ring, shift)) = &self.imu {
            if let Some(r) = self.replay.as_mut() {
                r.feed(ring, f.t + shift + crate::imu::REPLAY_LEAD);
            }
            let hd = self.h;
            // SAFETY: 살아 있는 핸들, 처리 루프 한 스레드
            ring.drain(|s| unsafe { rtab_imu(hd, s.t - shift, s.w[0] as f64, s.w[1] as f64, s.w[2] as f64, s.a[0] as f64, s.a[1] as f64, s.a[2] as f64) });
        }
        let (w, h) = (f.cam.width as usize, f.cam.height as usize);
        if f.color.len() < w * h * 3 || f.depth_mm.len() < w * h {
            common::info!("장면 {n}: 컬러 · 깊이 크기가 {w}x{h} 와 다름 → 건너뜀");
            return true;
        }
        let send = n % self.send_every == 0;
        let mut o = Out::default();
        // SAFETY: 컬러 w·h·3, 깊이 w·h 이상(위에서 확인), o 는 지역 값
        let rc = unsafe {
            rtab_step(self.h, f.color.as_ptr(), f.color_is_rgb as c_int, f.depth_mm.as_ptr(), w as c_int, h as c_int, f.cam.fx, f.cam.fy, f.cam.cx, f.cam.cy, f.t, send as c_int, &mut o)
        };
        if rc != 0 {
            return false;
        }
        self.odom_ms += o.odom_ms;
        if let Some(w) = self.stats.as_mut() {
            use crate::stream::{HELD, LOST, NEW_MAP};
            let st = if o.flags & HELD != 0 { "held" } else if o.flags & LOST != 0 { "lost" } else { "ok" };
            // 끝 12 칸: 보낸 위치(지도 ← 카메라 광학, 3×4 행 순서). 놓친 장면은 0
            let tm: Vec<String> = o.t.iter().map(|v| format!("{v:.5}")).collect();
            let _ = std::io::Write::write_fmt(w, format_args!("{n},{:.6},{st},{},{},{},{},{},{:.1},{}
", f.t, (o.flags & NEW_MAP != 0) as u8, (o.looped > 0) as u8, o.features, o.inliers, o.map_id, o.odom_ms, tm.join(",")));
        }
        if o.slam_ms >= 0.0 {
            self.slam_ms.0 += o.slam_ms;
            self.slam_ms.1 += 1;
        }
        let g = self.graph();
        if !g.is_empty() && !self.sink.push(OutFrame { graph: g, ..Default::default() }) {
            return false;
        }
        self.n += 1;
        if !send {
            return true;
        }
        let posed = o.flags & crate::stream::LOST == 0 || o.flags & crate::stream::HELD != 0;
        let mut of = OutFrame {
            flags: o.flags,
            map_id: o.map_id,
            seq: n as u64,
            t: f.t,
            pose: if posed { o.t } else { crate::stream::IDENTITY },
            fx: f.cam.fx,
            fy: f.cam.fy,
            cx: f.cam.cx,
            cy: f.cam.cy,
            depth_per_m: f.depth_per_m,
            width: w as u32,
            height: h as u32,
            anchor: o.anchor,
            color_is_rgb: f.color_is_rgb,
            ..Default::default()
        };
        of.color = std::mem::take(&mut f.color);
        of.depth = f.take_stream_depth();
        self.sink.push(of)
    }

    fn pop(&mut self) -> Option<OutFrame> {
        match &mut self.sink {
            Sink::Local(l) => l.q.pop_front(),
            Sink::Pipe(_) => None,
        }
    }

    fn frames(&self) -> i64 {
        self.n
    }

    fn finish(self: Box<Self>) -> Result<i32, String> {
        let n = self.n.max(1) as f64;
        common::info!("원본 RTAB-Map: 위치 추적 평균 {:.1} ms/장, 지도 갱신 평균 {:.1} ms/회({} 회)", self.odom_ms / n, self.slam_ms.0 / self.slam_ms.1.max(1) as f64, self.slam_ms.1);
        // SAFETY: 한 번만 놓음(self 를 받음)
        unsafe { rtab_free(self.h) };
        Ok(0)
    }
}

/// 원본 RTAB-Map 백엔드와 장면 입력(카메라 · 녹화 재생)을 연다. `--imu <I2C 장치>` · `--imu-csv <녹화 imu0.csv>` 면 IMU 를 위치 추적에 넣고(지도 = 중력 수평),
/// 없으면 카메라만(바닥 수평은 받는 쪽이 시작 장면으로 맞춤)
pub fn open(a: Args) -> Result<(Box<dyn SlamBackend>, Box<dyn FrameSource>, Option<Prep>), String> {
    if a.realsense || a.rate > 0.0 {
        common::info!("위치 추적 스레드 우선: {}", common::threads::boost_tracking());
    }
    // IMU 읽기 스레드를 카메라보다 먼저 띄워 첫 장면 전에 중력을 잡는다(장치가 응답하지 않으면 카메라만으로 계속)
    // 녹화 재생(--imu-csv): 녹화한 표본을 장면마다 그 시각까지 같은 링에 넣는다
    let mut replay = None;
    let imu = if a.imu.is_empty() && a.imu_csv.is_empty() {
        None
    } else {
        let calib = crate::imu::Calib::parse(&if a.imu_calib.is_empty() { crate::imu::DEFAULT_CALIB.to_string() } else { std::fs::read_to_string(&a.imu_calib).map_err(|e| format!("{}: {e}", a.imu_calib))? })?;
        let ring = crate::imu::Ring::new();
        let started = if a.imu_csv.is_empty() {
            crate::imu::spawn_reader(&a.imu, ring.clone()).map(|_| ())
        } else {
            crate::imu::CsvReplay::load(&a.imu_csv, calib.shift).map(|r| {
                common::info!("IMU 재생: {} 표본 {} 개", a.imu_csv, r.len());
                replay = Some(r);
            })
        };
        match started {
            Ok(_) => {
                common::info!("모드: IMU + 원본 RTAB-Map(시각 보정 {:+.4} 초)", calib.shift);
                Some((ring, calib))
            }
            Err(e) => {
                common::info!("IMU 없음: {e} → 카메라 전용으로 계속(IMU 배선 · I2C 를 확인)");
                None
            }
        }
    };
    let src: Box<dyn FrameSource> = if !a.tum.is_empty() { Box::new(TumSource::with_stride(&a.tum, a.rate, a.stride)?) } else { crate::app::open_camera(&a)? };
    common::info!("입력: {}", src.describe());
    if !a.config.is_empty() {
        common::info!("원본 RTAB-Map 설정은 docs/rtabmap_orig.ini(빌드에 넣음) ← 명령줄: --config {} 은 포팅판 설정이라 읽지 않음", a.config);
    }
    let mut p = crate::params::Params::parse_ini(INI);
    for (k, v) in &a.overrides {
        p.set(k, v);
    }
    let cs: Vec<(CString, CString)> = p.0.iter().map(|(k, v)| (CString::new(k.as_str()).unwrap(), CString::new(v.as_str()).unwrap())).collect();
    let (keys, vals): (Vec<*const c_char>, Vec<*const c_char>) = cs.iter().map(|(k, v)| (k.as_ptr(), v.as_ptr())).unzip();
    // SAFETY: 문자열들은 이 호출 동안 cs 가 쥐고 있음
    let h = unsafe { rtab_new(std::ptr::null(), keys.len() as c_int, keys.as_ptr(), vals.as_ptr()) };
    if h.is_null() {
        return Err("원본 RTAB-Map 을 만들지 못함".into());
    }
    let imu = imu.map(|(ring, calib)| {
        let m = calib.r_ci;
        let r_ci: [f64; 9] = [0, 1, 2].map(|i| [0, 1, 2].map(|j| m[i][j] as f64)).concat().try_into().unwrap();
        // SAFETY: 살아 있는 핸들, r_ci 9 칸
        unsafe { rtab_set_imu(h, r_ci.as_ptr()) };
        (ring, calib.shift)
    });
    let block = a.block_mode();
    let sink = Sink::Local(LocalQ { q: Default::default(), cap: a.queue.max(1), block, written: 0, dropped: 0 });
    let stats = if a.stats.is_empty() {
        None
    } else {
        let mut w = std::io::BufWriter::new(std::fs::File::create(&a.stats).map_err(|e| format!("{}: {e}", a.stats))?);
        std::io::Write::write_all(&mut w, b"seq,t,state,new_map,loop,features,inliers,map_id,odom_ms,t00,t01,t02,t03,t10,t11,t12,t13,t20,t21,t22,t23
").map_err(|e| e.to_string())?;
        Some(w)
    };
    let r = Rtab { h, sink, n: 0, send_every: a.send_every.max(1), reset_file: a.reset_file.clone(), reset_at: a.reset_at, odom_ms: 0.0, slam_ms: (0.0, 0), imu, replay, stats };
    Ok((Box::new(r), src, None))
}
