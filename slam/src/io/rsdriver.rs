//! D435 입력(`rsdriver` 기능): librealsense2 없이 V4L2·UVC 로 직접(rsdriver 크레이트). 장면 모양은 원본 C++ realsense_source 와 같다
//! (컬러 RGB8, 컬러 격자에 정렬한 깊이, 보정값 = 컬러 카메라).
//! 위치 추적 영상: 왼쪽 적외선 + 정렬 전 깊이(같은 노출)를 함께 받아 `Frame::track` 에 담는다. 적외선 노드를 못 열면 컬러로만
//! 시각: rsdriver 는 컬러 장치 시각에 첫 장면에서 한 번 정한 시스템 시계 차이를 더한다(librealsense 의 global time 처럼
//! 장치·시스템 시계 차이를 계속 따라가지 않음). 장면끼리의 간격은 장치 시각 그대로다.
use super::{optical_rotation, split_depth, FrameSource};
use crate::{Camera, Frame};
use rsdriver::camera::{Camera as RsCamera, Config, Output};
use std::time::Instant;

pub struct RsDriverSource {
    cam: RsCamera,
    out: Output,
    id: i64,
    read_ms: f64,
    desc: String,
    /// --record <폴더>: 받은 장면을 rsd_rec 꼴로 함께 녹화
    rec: Option<rsdriver::record::Recorder>,
    /// 위치 추적 카메라(왼쪽 적외선, 몸체 = 컬러 몸체). None = 적외선 없이 컬러로 위치 추적
    ir_cam: Option<Camera>,
}

impl RsDriverSource {
    pub fn new(w: u32, h: u32, color: (u32, u32), fps: u32, serial: &str, exposure_ms: f64, gain: i32, ae_cap_ms: f64, profile: &str, record: &str) -> Result<RsDriverSource, String> {
        let profile = rsdriver::camera::Profile::parse(profile)?;
        let cfg = Config { width: w, height: h, color_width: color.0, color_height: color.1, fps, serial: serial.to_string(), exposure_ms, gain, ae_cap_ms, profile, ir: true, ..Default::default() };
        let cam = match RsCamera::open(cfg.clone()) {
            Ok(c) => c,
            Err(e) => {
                common::info!("D435 적외선을 함께 열지 못함({e}) → 컬러로 위치 추적");
                RsCamera::open(Config { ir: false, ..cfg })?
            }
        };
        let ir_cam = cam.cfg.ir.then(|| {
            let (d, e) = (&cam.calib.depth, &cam.calib.depth_to_color);
            let r: [f64; 9] = std::array::from_fn(|i| e.rotation[i] as f64);
            let t: [f64; 3] = std::array::from_fn(|i| e.translation[i] as f64);
            Camera { fx: d.fx as f64, fy: d.fy as f64, cx: d.ppx as f64, cy: d.ppy as f64, width: d.width as u32, height: d.height as u32, local: crate::ir_local(&r, &t), oriented: false }
        });
        let desc = format!("{}{}", cam.describe(), if ir_cam.is_some() { ", 위치 추적 = 왼쪽 적외선 + 정렬 전 깊이" } else { "" });
        crate::bufpool::enable();
        let rec = if record.is_empty() { None } else { Some(rsdriver::record::Recorder::new(record, &cam, 60)?) };
        let want_raw = ir_cam.is_some();
        Ok(RsDriverSource { cam, out: Output { want_gray: true, want_raw, ..Default::default() }, id: 0, read_ms: 0.0, desc, rec, ir_cam })
    }
}

impl RsDriverSource {
    /// 버퍼를 맞추고 한 묶음(block = 쌍이 올 때까지 기다림, 아니면 준비된 쌍만)
    fn read(&mut self, block: bool) -> Result<Option<Frame>, String> {
        let c0 = Instant::now();
        // 받는 쪽이 다 쓰고 돌려준 버퍼가 있으면 그것에 채움(길이가 맞아 0 으로 채우지 않음, 화소는 모두 덮어씀)
        let (cw, ch) = self.cam.cfg.color_size();
        let n = cw as usize * ch as usize;
        if self.out.rgb.capacity() == 0 {
            self.out.rgb = crate::bufpool::take_rgb(n * 3);
        }
        if self.out.aligned.capacity() == 0 {
            self.out.aligned = crate::bufpool::take_depth(n);
        }
        if self.out.gray.capacity() == 0 {
            self.out.gray = crate::bufpool::take_gray(n);
        }
        let info = if block {
            self.cam.next_into(&mut self.out)?
        } else {
            match self.cam.try_next_into(&mut self.out)? {
                Some(i) => i,
                None => return Ok(None),
            }
        };
        // 장치 버퍼에서 한 번 채운 컬러·깊이를 그대로 장면으로 넘김(다음 장면은 돌려받은 버퍼나 새 버퍼에: 앞 장면은 memmap 이 들고 있음)
        let color = std::mem::take(&mut self.out.rgb);
        let depth_raw = std::mem::take(&mut self.out.aligned);
        let k = &self.cam.calib.color;
        let dpm = self.cam.depth_per_m();
        // 위치 추적 영상: 왼쪽 적외선 · 정렬 전 깊이(카메라 버퍼는 다음 장면에 다시 씀)
        let has_ir = self.ir_cam.is_some() && !self.out.ir_left.is_empty() && !self.out.depth_raw.is_empty();
        if let Some(r) = &mut self.rec {
            r.push(info.t_ms * 1e-3, &color, &depth_raw, has_ir.then(|| (&self.out.ir_left[..], &self.out.depth_raw[..])));
        }
        let track = match &self.ir_cam {
            Some(c) if has_ir => Some(crate::Track { gray: self.out.ir_left.clone(), depth_mm: super::depth_to_mm(&self.out.depth_raw, dpm), cam: c.clone() }),
            _ => None,
        };
        let gray = std::mem::take(&mut self.out.gray); // YUYV→RGB 와 같은 훑기에서 채운 회색조(to_gray(&color, true) 와 같은 값)
        let (depth_mm, depth_raw) = split_depth(depth_raw, dpm); // 1000/m 이면 복사 없이 한 버퍼
        self.id += 1;
        self.read_ms = c0.elapsed().as_secs_f64() * 1e3;
        Ok(Some(Frame {
            id: self.id,
            t: info.t_ms * 1e-3,
            gray,
            color,
            color_is_rgb: true,
            depth_mm,
            depth_raw,
            depth_per_m: dpm,
            cam: Camera { fx: k.fx as f64, fy: k.fy as f64, cx: k.ppx as f64, cy: k.ppy as f64, width: cw, height: ch, local: optical_rotation(), oriented: false },
            track,
        }))
    }
}

impl FrameSource for RsDriverSource {
    fn next(&mut self) -> Result<Option<Frame>, String> {
        self.read(true)
    }
    fn try_next(&mut self) -> Result<Option<Option<Frame>>, String> {
        Ok(self.read(false)?.map(Some))
    }
    fn fds(&self) -> Vec<i32> {
        self.cam.fds()
    }
    fn last_read_ms(&self) -> f64 {
        self.read_ms
    }
    fn describe(&self) -> String {
        self.desc.clone()
    }
}
