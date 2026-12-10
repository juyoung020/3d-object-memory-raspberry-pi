# On-Device Scene Memory

[English](README.md) · **한국어**

**깊이 카메라를 들고 방을 한 바퀴 걸으면, 라즈베리파이 5가 물건 하나하나를 기억합니다. 어디에 있는지, 어떻게 생겼는지, 언제 마지막으로 봤는지. 그리고 말로 물으면 찾아 줍니다.**

모든 계산은 보드 안에서 합니다. 라즈베리파이 5 + DEEPX DX-M1 NPU + RealSense D435 하나. 클라우드도, GPU도, 노트북도 없습니다.

![실제 연구실을 돌며 보드가 3D 지도 · 방 · 물체 씬그래프를 쌓고 "프린터"를 찾는 모습(3 배속)](docs/cover-lab.gif)

*실제 연구실(3층)을 D435 로 돈 녹화를 보드가 실제 속도로 처리한 화면을 3 배속으로. 아래는 3D 점 지도와 카메라 길, 위는 방 · 물체 씬그래프, 왼쪽 위는 "프린터" 검색. 고화질: [cover-lab.mp4](docs/cover-lab.mp4) · [발표 자료(pptx)](docs/presentation/8팀_최종발표.pptx) · [변경 기록](CHANGELOG.md)*

## 핵심

- **보드 안에서, 실시간으로.** 실시간 D435 로 초당 약 15 장, 8 분 내내 유지(최고 61 °C, 메모리 3.7 GB). 위치 추적 · 물체 분할 · 지도 · 씬그래프 · 웹 뷰어를 Rust 실행 파일 하나(`ondevice`)가 합니다.
- **말로 찾기.** "의자", "chair", "앉을 것" 무엇이든. SigLIP2 사진 · 글 벡터로 이름이 정해져 있지 않은 말도 찾습니다(한국어 · 영어).
- **3D 씬그래프.** 층 → 방 → 물체, 방 사이 문, 물체 사이 관계(위 · 옆). 물체가 옮겨졌는지, 사라졌는지도 표시합니다.
- **벽은 빼고 물체만 자르는 ObjectSAM.** 직접 학습한 분할 모델(YOLO26n-seg, 파라미터 3.05 M). 연구실 녹화에서 벽 · 바닥을 물체로 잡는 비율이 FastSAM-s 의 절반 아래(28.0 % → 13.0 %), 파라미터는 4 분의 1.
- **INT8 에서 살아남은 ViT.** SigLIP2 는 그대로 양자화하면 cosine 0.27. 재학습 없이 신경망을 고쳐 **0.9875**, 전부 NPU 에서 돕니다.
- **Rust 로 옮긴 SLAM.** 쓰는 RTAB-Map 경로(위치 추적 · 루프 클로저 · GTSAM 그래프 최적화)를 Rust 로 옮겨, PC 에서 C++ 원본과 출력이 바이트까지 같고 약 2.2 배 빠릅니다.

## 어떻게 돌아가나

```
D435(컬러 + 깊이 + 적외선) ─► 위치(Rust RTAB-Map: 위치 추적 · 루프 클로저)
                                  │
                                  ▼
     NPU: ObjectSAM 마스크 ─► 물체 기억(memmap) ─► 뷰어 서버 ─► 브라우저
     NPU: SigLIP2 벡터 ────┘   3D 지도 · 물체 · 방 · 씬그래프
```

| 단계 | 하는 일 |
|---|---|
| 위치 | D435(적외선 + 깊이)로 위치 추적과 루프 클로저. NPU 의 MegaLoc 이 루프 후보를 찾고 XFeat 이 확인 |
| 분할 | ObjectSAM 이 장면의 물체를 하나하나 잘라 냄(NPU, INT8, 9 ms) |
| 이름 | SigLIP2 가 물체 사진마다 768 차원 벡터를 만들고(NPU, INT8, 13.5 ms), 실내 낱말 표에서 가장 닮은 말이 이름이 됨 |
| 기억 | 마스크 + 깊이 → 3D 물체. 다시 본 같은 물체는 합침(새 장면마다 · 15 장마다 전체 한 번 더 · 루프 클로저 뒤) |
| 뷰어 | 브라우저 three.js: 점 지도(Potree 방식 옥트리) · 물체 · 방 · 씬그래프 · 검색. 서버는 바뀐 몫만 보냄 |

- **위치:** 위치 프로그램(크레이트 [slam/](slam/README.md), `ondevice --slam` · `ondevice slam`)은 RTAB-Map 0.24.2 에서 쓰는 경로를 Rust 로 옮긴 것입니다. 한 바퀴 돌아 아까 본 곳을 알아보면(루프 클로저) 지나온 위치를 다시 맞춥니다. 형식은 [docs/bridge.md](docs/bridge.md).
- **점 지도:** 옥트리 단계별 상세도로 저장해 뷰어는 화면에 필요한 만큼만 받습니다. 루프 클로저로 위치가 고쳐지면 보관한 장면으로 지도와 물체를 다시 쌓습니다.
- **실시간:** 처리가 밀리면 최신 장면부터 처리합니다(위치 정보는 버리지 않음). 지도 작업 · 다시 쌓기는 본 스레드 밖에서 돕니다.

## NPU 양자화 (DX-COM 2.4.1, INT8)

| 모델 | 하는 일 | 양자화 | FP32 대비 |
|---|---|---|---|
| **ObjectSAM** (YOLO26n-seg) | 물체 마스크 | 후처리를 잘라 앱으로 옮기고(`npu_prep cut`) PTQ INT8, 보정 실내 사진 300 장 · EMA | cosine 0.983, 마스크 IoU 0.857, 9 ms |
| **SigLIP2 vision** (ViT-B/32) | 이름 · 검색 벡터 | 그대로는 cosine **0.27**: attention sink 토큰 몇 개에 600 가까운 값이 실려 INT8 scale 이 약 4.7 이 되고, 작은 값이 모두 0 이 됨. 재학습 없이 네 단계로 고침 | cosine **0.9875**(컴파일러), 보드 0.928, 13.5 ms |

SigLIP2 네 단계(어느 단계도 FP32 결과는 원본과 같음, cosine 0.9999):

1. **attention sink 토큰 고정**(massive activations): 그 토큰의 key · value 를 미리 계산한 상수로. 0.27 → 0.849
2. **잔차 채널 회전**(QuaRot 방식 무작위 직교 회전, 가중치에 합침): → 0.852
3. **GELU 를 2 에서 나눔**: `GELU(min(f, 2)) + ReLU(f − 2)` 로 작은 값과 큰 값이 각자 scale 을 씀: → 0.987
4. **회전 학습**(SpinQuant 방식: 튀는 값이 작아지게 직교 행렬을 경사 하강, 최대 33.9 → 10.8): → **0.9875**

앱 쪽에서는 NPU 를 비동기로 부릅니다(`dxrt_engine_run_async`, 장면 여러 장을 함께 올림): 분할 8.2 → 16.1 번/초. 만드는 순서는 [docs/npu_models.md](docs/npu_models.md), SigLIP2 가 왜 깨지고 어떻게 고쳤는지는 [docs/performance_log.md](docs/performance_log.md), 최적화 전 · 후는 [docs/optimization.md](docs/optimization.md).

## 결과

| | |
|---|---|
| 보드, 실시간 D435 | 초당 약 15 장, 8 분 내내(최고 61 °C, 3.7 GB) |
| 전체 흐름 | 키프레임 0.2 장/초(첫 파이썬 판) → 16.7 장/초(PC) |
| 같은 ObjectSAM, 보드 CPU 대 NPU | 장당 0.6 초 대 0.009 초(약 25 배) |
| 카메라 위치 오차(TUM) | 책상 4 cm, 사무실 3 cm, 58 m 복도 24 cm |
| 연구실 녹화(8 분) | 루프 클로저 35 번, 지도 끊김 0 번, 지도 기울기 5.4° → 0.7° |

ObjectSAM 대 FastSAM-s, 연구실 녹화 960 장(정답 = 벽 · 바닥을 뺀 CropFormer):

| 지표 | FastSAM-s | ObjectSAM |
|---|---|---|
| 벽 · 바닥 마스크 ↓ | 28.0 % | **13.0 %** |
| 벽 · 바닥 화소 ↓ | 51.8 % | **21.4 %** |
| Precision ↑ | 28.1 | **74.0** |
| Recall ↑ | **69.8** | 36.6 |
| F1 ↑ | 40.1 | **49.0** |
| mAP@0.5 ↑ | 43.4 | **50.7** |
| 파라미터 · 속도(같은 CPU, 640×640) | 11.8 M · 21 장/초 | **3.05 M · 68 장/초** |

측정 방법과 기록은 [docs/performance_log.md](docs/performance_log.md), 최적화별 전 · 후는 [docs/optimization.md](docs/optimization.md).

## 코드 구조

| 폴더 | 하는 일 |
|---|---|
| [`pipeline/`](pipeline/) | 실행 파일 `ondevice`. 물체 기억(memmap): 분할 `seg.rs` · 사진 벡터 `embed.rs` · 물체 합치기 `maps.rs` · 방 나누기 `rooms.rs` · 씬그래프 `graph.rs` · 장면 보관과 다시 쌓기 `kfstore.rs` · `chunks.rs` |
| [`slam/`](slam/README.md) | 위치: RTAB-Map 경로를 Rust 로 — 위치 추적 `odom.rs` · 루프 클로저 `loopclose/` · NPU MegaLoc · XFeat `lcnet.rs` · `xfeat.rs` · 그래프 최적화 `graph/` |
| [`viewer/sgview/`](viewer/sgview/README.md) | 뷰어 서버와 브라우저 화면(`assets/index.html`, three.js) |
| [`common/`](common/) | 공통: DEEPX 런타임 연결과 비동기 추론 `dxrt.rs` · ONNX Runtime `ort.rs` · 스레드 · 명령줄 |
| [`rsdriver/`](rsdriver/) | D435 입력(V4L2 · UVC 직접, Rust): 컬러 · 깊이 · 적외선 맞추기와 녹화 |
| [`tools/`](tools/) | NPU 용 ONNX 손질(`npu_prep`)과 시험 도구 |
| [`train/ObjectSAM/`](train/ObjectSAM/README.md) | ObjectSAM 학습 |
| [`scripts/`](scripts/) | 보드 실행 · 시연 · 빌드 스크립트 |
| [`vocab/`](vocab/) | 물체 이름 · 벽 바닥 판정용 SigLIP2 글 벡터 표 |
| [`docs/`](docs/) | 설계 · 측정 기록 · 모델 만들기 · 발표 자료 |

## 빠른 시작 — PC(Windows·WSL)

보드 없이 PC에서 같은 과정을 돌려 볼 수 있습니다.

**1. 모델 받기** — `models/` 폴더에 둡니다.

| 파일 | 하는 일 | 받는 곳 |
|---|---|---|
| `ObjectSAM-416_640.onnx` | 물체 자르기(분할, 이름 없는 물체 1 클래스) | `train/ObjectSAM` 에서 내보냄 |
| `siglip2-base-patch32-256/` | 물체 사진 → 이름 · 검색 벡터(SigLIP2) | Hugging Face `google/siglip2-base-patch32-256` 을 ONNX 로 |

물체는 ObjectSAM 으로 자르고, 이름은 SigLIP2 사진 벡터가 가장 닮은 실내 낱말(`vocab/indoor.voc`, 104 개)로 붙습니다. 이 셋이 `--seg` · `--embed` · `--vocab` 의 기본값이라 따로 주지 않아도 됩니다(모델 폴더는 `ONDEVICE_MODELS`, 기본 PC `models/` · 보드 `~/models`, `--embed off` 로 이름 붙이기 끔). 분할은 클래스 없는 ObjectSAM 만 받습니다(클래스를 내는 모델은 첫 검출에서 멈춤).

**2. 시험 영상 받기** — [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download)에서 영상을 받아 `data/` 아래에 풉니다(D435 로 찍은 사무실 영상 `data/d435/rgbd_dataset_freiburg3_office_sync` 와 같은 TUM 형식). 쓴 데이터 전체 목록은 [data/README.md](data/README.md).

**3. 빌드하고 실행** — 저장소 맨 위가 Cargo 작업 공간 하나입니다(`common` · `slam` · `pipeline` · `viewer/sgview` · `tools` · `rsdriver`, 빌드 결과는 `target/release/` 한 곳). 실행 파일은 `ondevice` 하나로, 위치 추적(slam) → 지도·물체(memmap) → 뷰어 서버(sgview)를 한 프로세스에서 돌립니다. 장면은 메모리 큐로 복사 없이 넘어가고, 뷰어는 이 프로세스가 기억 폴더에 쓴 파일(view.json · pose.json · map.pgm · 물체 사진 · 점 파일 · 사진 벡터 …)을 쓴 바이트 그대로 메모리에서 받습니다. 기억 폴더는 결과물로 그대로 디스크에 쓰입니다. 명령줄은 처음에 한 번 읽어 세 부분의 설정으로 나누고, ONNX Runtime 환경도 하나를 함께 씁니다. 자세한 것은 [slam/README.md](slam/README.md)와 [docs/bridge.md](docs/bridge.md).

```bash
cargo build --release --features directml        # target/release/ondevice

# TUM 영상 → 위치 추적 → 점 지도 + 물체(ObjectSAM + SigLIP2 이름) → 뷰어(http://127.0.0.1:8091), 한 명령
target/release/ondevice --slam "--tum data/d435/rgbd_dataset_freiburg3_office_sync --config docs/rtabmap_pi.ini" \
    --every 2 \
    --max-depth 3.5 --out data/memory/office \
    --serve "8091 --bind 127.0.0.1 --search-model models/siglip2-base-patch32-256 --vocab vocab/names.voc"
```

- `--slam "<위치 인자>"`: 위치 프로그램을 같은 프로세스의 스레드로 돌립니다. 인자·큐 규칙(`--queue`, `--block`/`--drop`, 그래프 블록은 버리지 않음)은 `ondevice slam` 과 같고, 기억 폴더는 그 장면 스트림을 `--stream` 으로 받았을 때와 바이트까지 같습니다.
- `--serve "<포트> [뷰어 인자]"`: 뷰어 서버를 같은 프로세스에서 띄웁니다. 입력이 끝나도 뷰어는 계속 떠 있고(Ctrl-C 로 끝냄), `--serve-exit` 를 주면 입력이 끝날 때 함께 끝납니다.
- 부분만 돌리기: `ondevice slam …`(위치만, 장면 스트림을 파일·표준출력으로), `ondevice view <기억 폴더> …`(뷰어만), `ondevice --stream <파일|-> …`(녹화한 장면 스트림으로 물체 기억).

검색 모델은 Hugging Face 의 SigLIP2 base patch32-256 을 ONNX 로 내보낸 것으로, `models/siglip2-base-patch32-256/` 에 `vision_model.onnx`(물체 기억이 물체 사진에), `text_model_fp16.onnx`·`tokenizer.json`(뷰어가 검색어에) 을 둡니다. `--embed`·`--search-model` 을 빼면 검색창은 저장된 이름의 글자만 비교합니다.

`vocab/names.voc` 는 이름 1,225 개(LVIS v1 의 범주 이름(CC BY 4.0) · COCO, ObjectSAM 라벨에 쓴 문 · 창 · 계단 · 바닥 · 벽 등, 목록 `vocab/names.txt`)의 글 벡터를 PC 에서 미리 계산해 둔 파일입니다. 물체 기억은 기본으로 더 작은 실내 표 `vocab/indoor.voc` 를 쓰고, `--vocab vocab/names.voc` 로 이 큰 표를 줄 수 있습니다. 물체 기억은 `--vocab` 으로 물체 사진이 가장 닮은 이름을 지도 이름표로 쓰고(tv → monitor), 뷰어는 같은 파일을 검색어 글 벡터 캐시로 씁니다(검색어가 그 낱말이면 글 인코더를 건너뜀). 목록을 바꾸면 `ondevice view --search-model models/siglip2-base-patch32-256 --encode-vocab vocab/names.txt vocab/names.voc` 로 다시 만듭니다.

## 보드에서 실행 — Raspberry Pi 5 + DX-M1 + D435

D435 → 위치 추적 → 물체 기억 → 뷰어가 한 프로세스입니다. 보드 실행 파일은 Rust 이고, 함께 링크하는 것은 NPU 런타임(DXRT) · RTAB-Map · C 표준 라이브러리입니다(설치: [docs/board_bridge.md](docs/board_bridge.md)). 모든 설정은 스크립트 기본값이라 인자 없이 실행합니다.

| 하고 싶은 것 | 명령(보드의 `~/ondevice-scene-memory` 에서) |
|---|---|
| **한 번에 다 켜기**(VNC + 위치 · 물체 기억 · 뷰어 서버, 뷰어는 노트북 · 폰 브라우저 `http://<보드 주소>:8091`) | `bash scripts/board_demo.sh` (Ctrl+C 로 모두 끝냄, 기록 `data/memory/live.log`) |
| 같은 것을 연구실 3층 녹화로(7.5 분, 실제 속도 · 15 Hz, 보드 화면에 뷰어) | `bash scripts/board_demo.sh lab` (`~/rec/trolley1126_go`) |
| 위치 · 물체 기억 · 뷰어 서버만 | `bash scripts/board_run.sh` → PC · 폰 브라우저 `http://<보드 주소>:8091` |
| 보드 화면(HDMI)에 뷰어 | `bash scripts/board_view.sh` |
| 보드 화면을 PC 로(VNC) | `bash scripts/board_vnc.sh` → PC 의 TigerVNC Viewer 에서 `<보드 주소>:1` |
| 빌드 | `cargo build --release -j2 --no-default-features --features dxrt,rtabmap` |

- **기본값:** 분할 `~/models/objectsam-416_640.dxnn`(ObjectSAM) · 사진 벡터 `~/models/siglip2-vision_npu.dxnn` · 이름 표 `vocab/indoor.voc` · 뷰어 `:8091` · 루프 후보 MegaLoc + XFeat 검증. 카메라(D435)만 씁니다.
- **VNC 처음 한 번:** `sudo apt install tigervnc-scraping-server` 후 `tigervncpasswd` 로 접속 비밀번호를 정합니다. 뷰어는 색을 전체 색으로 둡니다(자동 화질은 색을 줄여 점 지도 색이 뭉개짐: TigerVNC Viewer 는 Options → Compression 에서 자동 선택을 끄고 Full color, RealVNC Viewer 는 `-Quality=High`).

- **D435 입력:** 리눅스 빌드는 `rsdriver`(V4L2 · UVC 직접, Rust)로 카메라를 엽니다. 제어 기본값은 librealsense 2.59.1 과 같습니다([docs/realsense_input.md](docs/realsense_input.md)). 장면 시각은 컬러 장치 시각에 첫 장면에서 한 번 정한 시스템 시계 차이를 더한 값입니다.

- **아무 말로 찾기(보드):** 물체 기억은 기본으로 `~/models/siglip2-vision_npu.dxnn`(NPU) 사진 벡터를 남기고, 뷰어에 `--search-model <text_model_fp16.onnx 와 tokenizer.json 이 든 폴더>` 를 더합니다. 보드는 글 인코더를 Rust 로 계산하고(질의 하나 약 75 ms), PC 는 ONNX Runtime 으로 계산합니다. 확인 값은 [docs/npu_models.md](docs/npu_models.md) "글 인코더".
- **움직일 때 번지면:** `--slam "… --exposure 8 --gain 110"` 으로 컬러 노출을 8 ms 로 고정합니다(기본은 자동 노출).

- **보드 화면 뷰어:** `board_view.sh` 는 Chromium 앱 창을 코어 0 · 1 에 묶어 띄웁니다. 한글은 보드 입력기 fcitx5 로 칩니다(Ctrl+Space 로 한/영). 보드 GPU 에서는 점 섞기 · EDL 패스를 끄고 한 번에 그립니다(점 크기 · 화질은 그대로). 주소 뒤 `?metrics=1` 이면 2 초마다 그리기 · 지연 · 프레임 간격 · 긴 작업 · 메모리를 서버 로그에 남깁니다.
- **보드 메모리:** 무거운 실행(위치 + 분할)은 한 번에 둘까지 두세요(8 GB 에서 셋이면 메모리가 모자라 프로세스가 강제 종료됨).

## 주요 옵션 (ondevice)

| 옵션 | 뜻 |
|---|---|
| `--slam "<위치 인자>"` | 위치 프로그램을 같은 프로세스에서 돌려 장면을 메모리로 받음(인자는 `ondevice slam` 과 같음) |
| `--stream -\|<파일>` | 녹화한 장면 스트림 입력(`ondevice slam` 이 쓴 파일, 표준입력) |
| `--serve "<포트> [뷰어 인자]"` · `--serve-exit` | 뷰어 서버를 같은 프로세스에서 띄움(기억 폴더에 쓴 파일은 메모리에서 보냄) / 입력이 끝나면 함께 끝냄 |
| `--rebuild-every S` | 루프 클로저 뒤 다시 쌓기 간격(초, 기본 5, 0 = 끝에만) |
| `--no-drop` | 밀려도 장면을 버리지 않음(재생 결과를 늘 같게) |
| `--threads auto\|none\|…` | 스레드 우선순위·코어 배치(기본 auto; 역할 main · reader · pts · rebuild · writer · infer · slam, 예 `slam=0:2-3` 은 위치 프로그램 풀을 코어 2·3 에) |
| `--npu-jobs K` | 스트림 분할 장면을 NPU 에 K 장까지 함께 올림(NPU 코어 여럿이 나눠 돎, 기본 4, `1` 은 한 장씩) |
| `--seg <모델>` / `--conf 0.35` | ObjectSAM 분할 모델(기본 PC `models/ObjectSAM-416_640.onnx`, 보드 `~/models/objectsam-416_640.dxnn`) / 물체로 인정할 확신도 |
| `--embed <vision_model.onnx \| .dxnn \| off>` | 물체 사진마다 이름·검색용 SigLIP2 벡터(기본 켬: PC `models/siglip2-base-patch32-256/vision_model.onnx`, 보드 `~/models/siglip2-vision_npu.dxnn`) |
| `--vocab <글 벡터 파일>` | 물체 사진이 가장 닮은 이름을 물체 이름으로 씀(기본 `vocab/indoor.voc`, 큰 표 `vocab/names.voc`) |
| `--structural <글 벡터 파일>` | 벽 · 바닥 · 천장 면 판정 표(기본 `vocab/structural.voc`, 8 낱말: 가장 닮은 낱말이 floor · wall · ceiling · baseboard 이고 p ≥ 0.003 이면 구조물, 천장은 기억에서 뺌) |
| `--max-depth` | 지도에 넣을 최대 거리(m) |
| `--every N` | 받은 장면 N장마다 처리 |
| `--live 1` / `--loop` | 실제 속도로 재생하며 뷰어에 계속 갱신 / 끝나면 반복 |
| `--out <폴더>` | 기억을 저장할 폴더(뷰어가 이 폴더를 읽음) |

## 뷰어 보는 법

- **마우스:** 끌면 돌리기, 휠은 확대·축소, 오른쪽 끌기는 이동.
- **오른쪽 위 도구줄:** `Plan`(위에서 본 평면, `T`) · `3D`(비스듬히 본 전체, `F`) · `Demo`(천천히 자동 회전) · `High/Low`(화질) · `Settings`(설정 패널).
- **오른쪽 아래 `Level`:** 카메라를 수평으로 든 채 누르면 지금 카메라 자세를 수평으로 삼아 지도를 다시 세웁니다(숙인 채 시작해 지도가 기울었을 때).
- **위쪽 검색창(`/` 키):** 찾을 물체를 아무 말로나(한국어 · 영어) 칩니다. 사진이 맞을 확률이 문턱을 넘는 물체가 닮은 순으로 왼쪽에 뜨고 지도에 초록 윤곽으로 표시됩니다(문턱을 넘는 물체가 없으면 사진 코사인이 가장 높은 3 개를 `near` 로 보여 줌: "tv" → 모니터). Enter 는 가장 맞는 물체로 이동.
- **오른쪽 아래 새로고침 아이콘:** 리셋. 위치를 다시 잡고 지도를 처음부터 쌓습니다.
- **화질:** High는 PC용(점 섞기로 가까이서도 면처럼 보임), Low는 보드·폰용입니다. Low는 돌리는 동안 절반 해상도로 가볍게 그리고 멈추면 0.2초 뒤 원래 화질로 다시 그립니다.
- **화면 구성:** 색 점이 3D 점 지도, 파란 원뿔이 지금 카메라(위치를 놓친 동안은 빨간색, 다시 잡았지만 지도에 붙기 전이면 주황), 위쪽 층이 물체와 방 노드입니다. 빨강 · 주황이 1 초 넘게 이어지면 위쪽 가운데에 할 일이 한 줄 뜹니다(주황: 이미 지도에 있는 곳으로 천천히 돌아가기, 그동안 지도는 쌓지 않음).
- **물체 색:** 초록 = 지금 보임, 주황 = 옮겨짐, 회색 = 그 자리에서 사라짐.
- **설정 패널에서 켜고 끄기:** `3D map points`(점 지도), `Object name labels`(이름표), `Show graph layers`(물체·방 층) 등.
- **시연할 때:** `3D` 버튼(F)을 3D 시점에서 한 번 더 누르면(또는 `Follow the handheld camera (behind)`) 시점이 손카메라 뒤 위에서 카메라가 보는 곳을 보며 따라갑니다(마우스로 돌리거나 한 번 더 누르면 꺼짐).

## 시연 순서 — 보드, 손에 든 카메라로 방 한 바퀴

1. 보드에서 `bash scripts/board_demo.sh`. 노트북 · 폰 브라우저로 `http://<보드 주소>:8091` 을 엽니다(보드 화면은 TigerVNC Viewer 로 `<보드 주소>:1`).
2. 카메라를 수평으로 들고 3 초 멈춘 뒤 시작합니다. 지도가 기울어 보이면 수평으로 든 채 `Level`.
3. 천천히 걷고 천천히 돕니다(빨리 돌면 위치를 놓침). 위쪽에 주황 띠가 뜨면 이미 지도에 있는 곳으로 돌아가 잠깐 멈춥니다(붙으면 띠가 사라지고 원뿔이 파랑).
4. 예비(실시간이 흔들릴 때): 미리 같은 방을 돈 녹화를 실시간 속도로 재생 `bash scripts/board_run.sh --rec ~/rec/<이름>`. 녹화는 실시간 실행에 `SLAM_EXTRA="--record ~/rec/<이름>"` 을 붙여 만듭니다(뷰어를 띄운 채 녹화, demo1205 는 111 초 동안 장면 빈틈 0.53 초 한 번).

설명 문서: 연결·루프 클로저·다시 쌓기는 [docs/bridge.md](docs/bridge.md), 뷰어 세부는 [viewer/sgview/README.md](viewer/sgview/README.md).

## 만든 사람들

온디바이스 AI 수업 기말 프로젝트(2026). Claude Code(Claude Opus 5.5)로 만들었습니다. 연구실 녹화의 라이다 정답 위치와 우리 위치를 비교하는 에이전트 루프를 돌려, 맞을 때까지 쉬지 않고 고치게 했습니다. 모든 변경은 [CHANGELOG](CHANGELOG.md)에 있습니다.

## 라이선스

[PolyForm Noncommercial License 1.0.0](LICENSE.md) — 개인 공부·연구·교육·비영리 목적으로는 자유롭게 쓰고 고치고 나눌 수 있고, **상업적 이용은 허용하지 않습니다.** 나눌 때는 `LICENSE.md` 의 저작권 표시(Required Notice)를 함께 전합니다.

저장소에 함께 든 외부 코드(three.js, OrbitControls), `slam/` 에 Rust 로 옮긴 코드(RTAB-Map, OpenCV, GTSAM, FLANN, CCOLAMD — 출처는 [slam/README.md](slam/README.md)), `tools/src/rsref.rs` 에 시험 기준으로 옮긴 librealsense 정렬 코드(Apache-2.0), rsdriver 에 옮긴 librealsense 코드(Apache-2.0), 연결해 쓰는 라이브러리·모델(ONNX Runtime, SigLIP2, DEEPX 런타임)은 각자의 라이선스를 따릅니다.
