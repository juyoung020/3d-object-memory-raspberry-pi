//! rsdriver 로 녹화(D435 녹화 도구): rgb · depth(정렬) · calib.json · frames.tsv 폴더.
//!   rsd_rec <출력 폴더> [장면=60] [--size 640x480] [--color-size 1280x720] [--fps 15] [--exposure ms | --ae-cap ms] [--camera-profile librealsense|tracking] [--gain g] [--emitter on|off] [--ir] [--raw] [--skip 30] [--writers 3] [--queue 150]
//! 폴더: rgb/ depth/(rsdriver 정렬, depth_rs.txt 도 이것을 가리킴) calib.json frames.tsv(시각·순번·메타·해시, 장면마다 순번 차례로 바로 씀)
//! --raw: 정렬 전 깊이 depth_raw/ 와 컬러 원본 yuyv/<시각>.bin 도 씀(장면당 약 0.8 MB 더, 정렬 · 색 변환 검증용)
//! PNG 는 빠른 압축(fdeflate, 거르기 Sub)으로 써서 쓰기 스레드가 카메라를 따라감
//! --ir: 적외선 좌우를 EuRoC 꼴로 mav0/cam0/data/<ns>.png(왼쪽) · mav0/cam1/data/<ns>.png(오른쪽) + ir_times.txt(ns, 줄마다).
//!       시각은 깊이 장치 시각(적외선과 같은 노출)을 컬러와 같은 차이로 시스템 시계에 옮긴 값. IMU(imu0.csv)를 mav0/imu0/data.csv 로 두면 EuRoC 녹화와 같은 꼴
#[cfg(target_os = "linux")]
fn main() {
    use rsdriver::camera::*;
    use std::io::Write;
    use tools::common::*;
    let a: Vec<String> = std::env::args().collect();
    if a.len() < 2 {
        eprintln!("rsd_rec <출력 폴더> [장면=60] [--size WxH] [--color-size WxH] [--fps 15] [--exposure ms | --ae-cap ms] [--gain g] [--emitter on|off] [--ir] [--raw] [--skip 30]");
        std::process::exit(1);
    }
    let arg = |k: &str| a.iter().position(|x| x == k).and_then(|i| a.get(i + 1)).cloned();
    let out = a[1].clone();
    let n: usize = a.get(2).filter(|s| !s.starts_with("--")).and_then(|s| s.parse().ok()).unwrap_or(60);
    // (dw, dh) = 깊이 --size, (w, h) = 컬러 --color-size(없으면 깊이와 같음)
    let (dw, dh) = arg("--size").and_then(|s| parse_wh(&s)).unwrap_or((640, 480));
    let (w, h) = arg("--color-size").and_then(|s| parse_wh(&s)).unwrap_or((dw, dh));
    let ir = a.iter().any(|x| x == "--ir");
    let raw = a.iter().any(|x| x == "--raw");
    let cfg = Config {
        ir,
        width: dw as u32,
        height: dh as u32,
        color_width: w as u32,
        color_height: h as u32,
        fps: arg("--fps").and_then(|s| s.parse().ok()).unwrap_or(15),
        exposure_ms: arg("--exposure").and_then(|s| s.parse().ok()).unwrap_or(0.0),
        gain: arg("--gain").and_then(|s| s.parse().ok()).unwrap_or(-1),
        ae_cap_ms: arg("--ae-cap").and_then(|s| s.parse().ok()).unwrap_or(0.0),
        profile: arg("--camera-profile").map(|s| rsdriver::camera::Profile::parse(&s)).transpose().unwrap_or_else(|e| {
            eprintln!("rsd_rec: {e}");
            std::process::exit(2)
        }).unwrap_or(rsdriver::camera::Profile::Librealsense),
        emitter: arg("--emitter").map(|s| s != "off").unwrap_or(true),
        warmup: arg("--skip").and_then(|s| s.parse().ok()).unwrap_or(30),
        ..Default::default()
    };
    let mut cam = match Camera::open(cfg) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("rsd_rec: {e}");
            std::process::exit(2);
        }
    };
    println!("{}", cam.describe());
    for s in ["rgb", "depth"].into_iter().chain(raw.then_some(["depth_raw", "yuyv"]).into_iter().flatten()) {
        let _ = std::fs::create_dir_all(join(&out, s));
    }
    if ir {
        for s in ["mav0/cam0/data", "mav0/cam1/data"] {
            let _ = std::fs::create_dir_all(join(&out, s));
        }
    }
    let c = &cam.calib;
    let cj = format!(
        "{{\n  \"driver\": \"rsdriver\",\n  \"serial\": {},\n  \"firmware\": {},\n  \"depth_intrinsics\": {},\n  \"color_intrinsics\": {},\n  \"depth_to_color\": {},\n  \"depth_unit_m\": {},\n  \"depth_png_per_m\": {}\n}}\n",
        jstr(&c.gvd.serial),
        jstr(&c.gvd.firmware),
        intrin_json(&c.depth, "Brown Conrady"),
        intrin_json(&c.color, "Inverse Brown Conrady"),
        extrin_json(&c.depth_to_color),
        jnum(c.depth_scale as f64),
        jnum(cam.depth_per_m() as f64)
    );
    let _ = std::fs::write(join(&out, "calib.json"), cj);
    let mk = |p: &str| std::fs::File::create(join(&out, p)).unwrap();
    let (mut frgb, mut fd, mut frs, mut ft) = (mk("rgb.txt"), mk("depth.txt"), mk("depth_rs.txt"), mk("frames.tsv"));
    let mut fraw = raw.then(|| mk("depth_raw.txt"));
    let mut fir = ir.then(|| mk("ir_times.txt"));
    let _ = writeln!(ft, "color_ts_us\tdepth_ts_us\tcolor_seq\tdepth_seq\tcolor_counter\tdepth_counter\texposure\tgain\tt_ms\tyuyv_fnv\tz16_fnv\trgb_fnv\taligned_fnv\twait_ms\talign_ms");
    // 받기 스레드는 카메라만(파일 쓰기 · 잠금 없음): 장면 버퍼를 통째로 일감으로 넘기고(복사 없이 옮김) PNG 압축 · 쓰기는 쓰기 스레드들이,
    // 목록(rgb.txt 등)과 frames.tsv 는 목록 스레드가 장면 순번 차례로 쓴다. 디스크가 잠깐 멈춰도 받기 스레드는 카메라 버퍼를 계속 비운다.
    // 다 쓴 버퍼는 돌려받아 다시 씀. 일감 줄이 꽉 차면(디스크가 못 따라감) 그 장면은 버리고 센다(카메라는 멈추지 않음).
    // 받기 스레드가 실시간 우선순위로 떠 있으면(scripts/rec_dataset.sh 의 chrt) 쓰기 · 목록 스레드는 보통 우선순위로 내린다.
    fn normal_priority() {
        let p = libc::sched_param { sched_priority: 0 };
        unsafe { libc::sched_setscheduler(0, libc::SCHED_OTHER, &p) };
    }
    struct Job {
        seq: usize,
        tc: String,
        meta: String,
        rgb: Vec<u8>,
        aligned: Vec<u16>,
        raw: Vec<u16>,
        yuyv: Vec<u8>,
        /// 적외선 시각(ns 글자) · 왼쪽 · 오른쪽(--ir 일 때만)
        tir: String,
        ir_l: Vec<u8>,
        ir_r: Vec<u8>,
    }
    let fnv = |b: &[u8]| b.iter().fold(0xcbf29ce484222325u64, |h, &x| (h ^ x as u64).wrapping_mul(0x100000001b3));
    let b16 = |v: &[u16]| v.iter().fold(0xcbf29ce484222325u64, |h, x| x.to_le_bytes().iter().fold(h, |h, &b| (h ^ b as u64).wrapping_mul(0x100000001b3)));
    // 빠른 PNG(fdeflate): 기본 압축보다 파일은 조금 크고 압축 시간은 몇 분의 일
    fn png_fast(path: &str, px: &[u8], w: i32, h: i32, ct: image::ExtendedColorType) -> bool {
        use image::ImageEncoder;
        use image::codecs::png::{CompressionType, FilterType, PngEncoder};
        let mut v = Vec::with_capacity(px.len() / 2);
        PngEncoder::new_with_quality(&mut v, CompressionType::Fast, FilterType::Sub).write_image(px, w as u32, h as u32, ct).is_ok() && std::fs::write(path, &v).is_ok()
    }
    // 16 비트는 이 기계의 바이트 순서 그대로 넘김(PNG 안에서는 큰 끝, common::img::png_u16 과 같음)
    fn u16b(v: &[u16]) -> &[u8] {
        unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, v.len() * 2) }
    }
    // 목록 스레드: (순번, 다 쓴 장면 | None = 버린 장면)을 받아 앞 순번이 다 모이면 차례로 목록 · frames.tsv 에 씀.
    // 끝나면 (쓰기 스레드 장면당 시간 합, 최대, 쓴 장면 수)
    struct Done {
        tc: String,
        tir: String,
        tsv: String,
        ms: f64,
    }
    let (ltx, lrx) = std::sync::mpsc::channel::<(usize, Option<Done>)>();
    let lister = std::thread::spawn(move || {
        normal_priority();
        let mut pending = std::collections::BTreeMap::<usize, Option<Done>>::new();
        let (mut next, mut sum, mut max, mut nw) = (0usize, 0.0f64, 0.0f64, 0usize);
        for (seq, d) in lrx {
            pending.insert(seq, d);
            while let Some(d) = pending.remove(&next) {
                next += 1;
                let Some(d) = d else { continue };
                let tc = &d.tc;
                let _ = writeln!(frgb, "{tc} rgb/{tc}.png");
                let _ = writeln!(fd, "{tc} depth/{tc}.png");
                let _ = writeln!(frs, "{tc} depth/{tc}.png"); // depth_rs = depth(같은 rsdriver 정렬), 따로 쓰지 않음
                if let Some(f) = &mut fraw {
                    let _ = writeln!(f, "{tc} depth_raw/{tc}.png");
                }
                if let Some(f) = &mut fir {
                    let _ = writeln!(f, "{}", d.tir);
                }
                let _ = writeln!(ft, "{}", d.tsv);
                (sum, max, nw) = (sum + d.ms, max.max(d.ms), nw + 1);
            }
        }
        (sum, max, nw)
    });
    let writers: usize = arg("--writers").and_then(|s| s.parse().ok()).unwrap_or(3);
    let (tx, rx) = std::sync::mpsc::sync_channel::<Job>(arg("--queue").and_then(|s| s.parse().ok()).unwrap_or(150));
    let rx = std::sync::Arc::new(std::sync::Mutex::new(rx));
    let (back_tx, back_rx) = std::sync::mpsc::channel::<Job>();
    let mut hs = Vec::new();
    for _ in 0..writers.max(1) {
        let (rx, back_tx, ltx, out) = (rx.clone(), back_tx.clone(), ltx.clone(), out.clone());
        hs.push(std::thread::spawn(move || {
            normal_priority();
            loop {
                let job = { rx.lock().unwrap().recv() };
                let Ok(j) = job else { break };
                let t0 = std::time::Instant::now();
                let tc = &j.tc;
                use image::ExtendedColorType::{L8, L16, Rgb8};
                let (cn, dn) = ((w * h) as usize, (dw * dh) as usize);
                let _ = png_fast(&join(&out, &format!("rgb/{tc}.png")), &j.rgb[..cn * 3], w, h, Rgb8);
                let _ = png_fast(&join(&out, &format!("depth/{tc}.png")), u16b(&j.aligned[..cn]), w, h, L16);
                if raw {
                    let _ = png_fast(&join(&out, &format!("depth_raw/{tc}.png")), u16b(&j.raw[..dn]), dw, dh, L16);
                    let _ = std::fs::write(join(&out, &format!("yuyv/{tc}.bin")), &j.yuyv);
                }
                if !j.ir_l.is_empty() {
                    let _ = png_fast(&join(&out, &format!("mav0/cam0/data/{}.png", j.tir)), &j.ir_l[..dn], dw, dh, L8);
                    let _ = png_fast(&join(&out, &format!("mav0/cam1/data/{}.png", j.tir)), &j.ir_r[..dn], dw, dh, L8);
                }
                // 원본을 안 쓴 녹화(--raw 없음)는 YUYV · Z16 해시 칸이 "-"
                let hx = |v: Option<u64>| v.map_or("-".to_string(), |x| format!("{x:016x}"));
                let tsv = j.meta.replace(
                    "{H}",
                    &format!("{}\t{}\t{:016x}\t{:016x}", hx(raw.then(|| fnv(&j.yuyv))), hx(raw.then(|| b16(&j.raw))), fnv(&j.rgb), b16(&j.aligned)),
                );
                let ms = t0.elapsed().as_secs_f64() * 1e3;
                let _ = ltx.send((j.seq, Some(Done { tc: j.tc.clone(), tir: j.tir.clone(), tsv, ms })));
                let _ = back_tx.send(j);
            }
        }));
    }
    drop(back_tx);
    let mut o = Output { want_raw: raw, want_yuyv: raw, ..Default::default() };
    let mut dropped = 0usize;
    for seq in 0..n {
        // 돌려받은 버퍼가 있으면 그것에 채움
        if let Ok(j) = back_rx.try_recv() {
            (o.rgb, o.aligned, o.depth_raw, o.yuyv, o.ir_left, o.ir_right) = (j.rgb, j.aligned, j.raw, j.yuyv, j.ir_l, j.ir_r);
        }
        let fi = match cam.next_into(&mut o) {
            Ok(f) => f,
            Err(e) => {
                eprintln!("rsd_rec: {e}");
                std::process::exit(3);
            }
        };
        let tc = format!("{:.6}", fi.t_ms * 1e-3);
        let o2 = |v: Option<u32>| v.map_or("-".to_string(), |x| x.to_string());
        let meta = format!(
            "{}\t{}\t{}\t{}\t{}\t{}\t{}\t{}\t{:.3}\t{{H}}\t{:.3}\t{:.3}",
            o2(fi.color_meta.frame_ts_us),
            o2(fi.depth_meta.frame_ts_us),
            fi.color_seq,
            fi.depth_seq,
            o2(fi.color_meta.frame_counter),
            o2(fi.depth_meta.frame_counter),
            o2(fi.color_meta.actual_exposure),
            o2(fi.color_meta.gain),
            fi.t_ms,
            fi.wait_ms,
            fi.align_ms
        );
        // 적외선 시각: 깊이 장치 시각 + (컬러 장치 시각 → 시스템 시계 차이)
        let tir = format!("{}", ((fi.t_ms - fi.color_hw_ms + fi.depth_hw_ms) * 1e6).round() as i64);
        let job = Job {
            seq,
            tc,
            meta,
            rgb: std::mem::take(&mut o.rgb),
            aligned: std::mem::take(&mut o.aligned),
            raw: std::mem::take(&mut o.depth_raw),
            yuyv: std::mem::take(&mut o.yuyv),
            tir,
            ir_l: std::mem::take(&mut o.ir_left),
            ir_r: std::mem::take(&mut o.ir_right),
        };
        if let Err(std::sync::mpsc::TrySendError::Full(j) | std::sync::mpsc::TrySendError::Disconnected(j)) = tx.try_send(job) {
            dropped += 1;
            let _ = ltx.send((seq, None));
            (o.rgb, o.aligned, o.depth_raw, o.yuyv, o.ir_left, o.ir_right) = (j.rgb, j.aligned, j.raw, j.yuyv, j.ir_l, j.ir_r);
        }
    }
    drop(tx);
    for hd in hs {
        let _ = hd.join();
    }
    drop(ltx);
    let (sum, max, nw) = lister.join().unwrap_or_default();
    eprintln!("rsd_rec: 장면 {n}, 쓰기 줄이 꽉 차 버린 장면 {dropped}, 쓰기 스레드 장면당 {:.1} ms(최대 {:.0}), frames.tsv {nw} 줄", sum / nw.max(1) as f64, max);
}

#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("rsd_rec: 리눅스 전용");
    std::process::exit(2);
}
