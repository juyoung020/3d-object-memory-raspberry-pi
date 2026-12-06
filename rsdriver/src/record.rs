//! 장면 녹화(rsd_rec 와 같은 폴더 꼴): rgb/<t>.png · depth/<t>.png(컬러에 정렬한 깊이 원본 값) · rgb.txt · depth.txt · depth_rs.txt · calib.json.
//! 카메라가 적외선을 함께 받으면 왼쪽 적외선 mav0/cam0/data/<ns>.png · 정렬 전 깊이 depth_raw/<t>.png · ir_times.txt · depth_raw.txt 도(rsd_rec --ir --raw 와 같은 꼴).
//! 실시간 프로그램(`ondevice slam --realsense --record <폴더>`)이 카메라 장면을 그대로 넘기면 쓰기 스레드가 PNG 로 쓴다.
//! 쓰기 줄이 꽉 차면(디스크가 못 따라감) 그 장면은 버리고 센다(카메라 · 처리는 멈추지 않음).
use crate::camera::Camera;
use std::io::Write;
use tools::common::{extrin_json, intrin_json, jnum, jstr, join};

/// 카메라 보정값 → calib.json 글
pub fn calib_json(cam: &Camera) -> String {
    let c = &cam.calib;
    format!(
        "{{\n  \"driver\": \"rsdriver\",\n  \"serial\": {},\n  \"firmware\": {},\n  \"depth_intrinsics\": {},\n  \"color_intrinsics\": {},\n  \"depth_to_color\": {},\n  \"depth_unit_m\": {},\n  \"depth_png_per_m\": {}\n}}\n",
        jstr(&c.gvd.serial),
        jstr(&c.gvd.firmware),
        intrin_json(&c.depth, "Brown Conrady"),
        intrin_json(&c.color, "Inverse Brown Conrady"),
        extrin_json(&c.depth_to_color),
        jnum(c.depth_scale as f64),
        jnum(cam.depth_per_m() as f64)
    )
}

/// 빠른 PNG(fdeflate, 거르기 Sub): 기본 압축보다 파일은 조금 크고 압축 시간은 몇 분의 일
pub fn png_fast(path: &str, px: &[u8], w: u32, h: u32, ct: image::ExtendedColorType) -> bool {
    use image::ImageEncoder;
    use image::codecs::png::{CompressionType, FilterType, PngEncoder};
    let mut v = Vec::with_capacity(px.len() / 2);
    PngEncoder::new_with_quality(&mut v, CompressionType::Fast, FilterType::Sub).write_image(px, w, h, ct).is_ok() && std::fs::write(path, &v).is_ok()
}

/// 16 비트는 이 기계의 바이트 순서 그대로 넘김(PNG 안에서는 큰 끝)
pub fn u16b(v: &[u16]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(v.as_ptr() as *const u8, v.len() * 2) }
}

struct Job {
    t: f64,
    rgb: Vec<u8>,
    depth: Vec<u16>,
    /// 왼쪽 적외선 · 정렬 전 깊이(깊이 크기)
    ir: Option<(Vec<u8>, Vec<u16>)>,
}

pub struct Recorder {
    tx: Option<std::sync::mpsc::SyncSender<Job>>,
    writer: Option<std::thread::JoinHandle<usize>>,
    w: u32,
    h: u32,
    dropped: usize,
    dir: String,
}

impl Recorder {
    /// 폴더를 만들고 calib.json 을 씀. 쓰기 스레드 하나가 장면 차례로 PNG · 목록을 씀(줄 queue 장)
    pub fn new(dir: &str, cam: &Camera, queue: usize) -> Result<Recorder, String> {
        let ir = cam.cfg.ir;
        for s in ["rgb", "depth"].into_iter().chain(ir.then_some(["depth_raw", "mav0/cam0/data"]).into_iter().flatten()) {
            std::fs::create_dir_all(join(dir, s)).map_err(|e| format!("{dir}/{s}: {e}"))?;
        }
        std::fs::write(join(dir, "calib.json"), calib_json(cam)).map_err(|e| format!("{dir}/calib.json: {e}"))?;
        let mk = |p: &str| std::fs::File::create(join(dir, p)).map_err(|e| format!("{dir}/{p}: {e}"));
        let (mut frgb, mut fd, mut frs) = (mk("rgb.txt")?, mk("depth.txt")?, mk("depth_rs.txt")?);
        let (mut fir, mut fraw) = if ir { (Some(mk("ir_times.txt")?), Some(mk("depth_raw.txt")?)) } else { (None, None) };
        let (w, h) = cam.cfg.color_size();
        let (dw, dh) = (cam.cfg.width, cam.cfg.height);
        let (tx, rx) = std::sync::mpsc::sync_channel::<Job>(queue);
        let d = dir.to_string();
        let writer = std::thread::spawn(move || {
            let mut n = 0;
            for j in rx {
                let tc = format!("{:.6}", j.t);
                let ok = png_fast(&join(&d, &format!("rgb/{tc}.png")), &j.rgb, w, h, image::ExtendedColorType::Rgb8)
                    && png_fast(&join(&d, &format!("depth/{tc}.png")), u16b(&j.depth), w, h, image::ExtendedColorType::L16);
                let ok = ok
                    && match (&j.ir, &mut fir, &mut fraw) {
                        (Some((g, raw)), Some(fi), Some(fr)) => {
                            let ns = format!("{:.0}", j.t * 1e9);
                            let ok = png_fast(&join(&d, &format!("mav0/cam0/data/{ns}.png")), g, dw, dh, image::ExtendedColorType::L8)
                                && png_fast(&join(&d, &format!("depth_raw/{tc}.png")), u16b(raw), dw, dh, image::ExtendedColorType::L16);
                            if ok {
                                let _ = writeln!(fi, "{ns}");
                                let _ = writeln!(fr, "{tc} depth_raw/{tc}.png");
                            }
                            ok
                        }
                        _ => true,
                    };
                if ok {
                    let _ = writeln!(frgb, "{tc} rgb/{tc}.png");
                    let _ = writeln!(fd, "{tc} depth/{tc}.png");
                    let _ = writeln!(frs, "{tc} depth/{tc}.png");
                    n += 1;
                }
            }
            n
        });
        Ok(Recorder { tx: Some(tx), writer: Some(writer), w, h, dropped: 0, dir: dir.to_string() })
    }

    /// 장면 하나(t = 초, rgb = RGB8, depth = 컬러에 정렬한 깊이 원본 값, ir = 왼쪽 적외선 · 정렬 전 깊이)를 복사해 쓰기 줄에 넣음
    pub fn push(&mut self, t: f64, rgb: &[u8], depth: &[u16], ir: Option<(&[u8], &[u16])>) {
        let n = (self.w * self.h) as usize;
        let job = Job { t, rgb: rgb[..n * 3].to_vec(), depth: depth[..n].to_vec(), ir: ir.map(|(g, d)| (g.to_vec(), d.to_vec())) };
        if let Some(tx) = &self.tx
            && tx.try_send(job).is_err()
        {
            self.dropped += 1;
        }
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        self.tx.take();
        let n = self.writer.take().and_then(|h| h.join().ok()).unwrap_or(0);
        eprintln!("녹화 끝: {} 장면 {n} 개, 쓰기 줄이 꽉 차 버린 장면 {}", self.dir, self.dropped);
    }
}
