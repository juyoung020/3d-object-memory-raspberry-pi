# 라즈베리파이 3D 물체 기억

[English](README.md) · **한국어**

**깊이 카메라를 들고 방을 한 바퀴 걸으면, 라즈베리파이 5가 본 물건을 모두 기억합니다. 그리고 물으면 찾아 줍니다.**

"프린터 어디 있지?"라고 치면 지도가 그 자리로 날아갑니다. 계산은 모두 보드 안에서 합니다(라즈베리파이 5 + DEEPX DX-M1 NPU + RealSense D435). 클라우드도, GPU도, 노트북도 일하지 않습니다.

![실제 연구실을 돌며 보드가 3D 지도 · 방 · 물체를 쌓고 "프린터"를 찾는 모습(3 배속)](docs/cover-lab.gif)

*실제 연구실을 D435 로 돈 녹화를 보드가 실시간으로 처리한 화면(3 배속). 아래는 3D 지도와 카메라 길, 위는 방과 물체, 왼쪽 위는 "프린터" 검색. [고화질 영상](docs/cover-lab.mp4) · [발표 자료(pptx)](docs/presentation/8팀_최종발표.pptx)*

**목차:** [무엇을 하나](#무엇을-하나) · [준비물](#준비물) · [빠른 시작](#빠른-시작) · [쓰는 법](#쓰는-법) · [문제 해결](#문제-해결) · [PC 에서 해 보기](#pc-에서-해-보기) · [어떻게 돌아가나](#어떻게-돌아가나) · [결과](#결과) · [코드 구조](#코드-구조) · [라이선스](#라이선스)

## 무엇을 하나

- **무엇이 어디 있는지 기억합니다.** 물체마다 3D 위치, 사진, 이름, 마지막으로 본 시각이 남습니다. 옮겨지거나 사라진 물체도 표시합니다.
- **말로 찾습니다.** "의자", "chair", "앉을 것" 무엇이든. 한국어와 영어 모두 됩니다.
- **3D 지도와 씬그래프를 만듭니다.** 점 지도, 평면도, 방, 방 사이 문, 어떤 물체가 어떤 물체 위나 옆에 있는지.
- **손바닥만 한 보드에서 실시간으로 돕니다.** 카메라 화면을 초당 약 15 장, 8 분 내내 처리합니다. 같은 네트워크의 브라우저(폰 포함)로 뷰어를 엽니다.

## 준비물

| 부품 | 참고 |
|---|---|
| 라즈베리파이 5 (8 GB) | Debian 13(trixie) arm64 |
| DEEPX DX-M1 NPU (M.2) | DXRT 3.4 런타임 |
| Intel RealSense D435 | 파란 USB 3 포트에, 짧은 케이블로 |
| 5 V / 5 A 전원 | 약한 전원은 보드가 속도를 낮춤 |
| 브라우저 | 노트북 · 폰 · 보드 화면 |

## 빠른 시작

보드에서:

```bash
# 1. NPU 런타임과 RTAB-Map 설치(처음 한 번): docs/board_bridge.md
git clone https://github.com/juyoung020/3d-object-memory-raspberry-pi.git && cd 3d-object-memory-raspberry-pi

# 2. 빌드(Pi 5 에서 약 5 분)
cargo build --release -j2 --no-default-features --features dxrt,rtabmap

# 3. 최신 릴리스의 모델을 ~/models 에 두고 시작
bash scripts/board_demo.sh
```

브라우저로 `http://<보드 주소>:8091` 을 열고 걷기 시작하면 됩니다. `Ctrl+C` 로 모두 끕니다.

`~/models` 에 둘 모델:

| 파일 | 쓰임 | 받는 곳 |
|---|---|---|
| `objectsam-416_640.dxnn` | 장면에서 물체 잘라 내기(NPU) | [릴리스 `models-v2`](https://github.com/juyoung020/3d-object-memory-raspberry-pi/releases/tag/models-v2) |
| `siglip2-vision_npu.dxnn` | 물체 이름 붙이기 · 사진 검색(NPU) | [릴리스 `models-v2`](https://github.com/juyoung020/3d-object-memory-raspberry-pi/releases/tag/models-v2) |
| `siglip2/` (`text_model_fp16.onnx`, `tokenizer.json`) | 검색어를 벡터로 | Hugging Face `google/siglip2-base-patch32-256` 의 글 모델을 ONNX 로 |
| `megaloc_168x224.dxnn` · `megaloc_head_pca1024.bin` · `xfeat_480x640.dxnn` | 선택: 전에 와 본 곳을 더 잘 알아보기(NPU). 없으면 낱말 루프 클로저만 씀 | [docs/loop_closure_npu.md](docs/loop_closure_npu.md) 대로 만듦 |

다른 실행 방법:

| 하고 싶은 것 | 명령 |
|---|---|
| 실시간 카메라 대신 연구실 녹화 재생 | `bash scripts/board_demo.sh lab` |
| 보드 화면에 뷰어 띄우기 | `bash scripts/board_view.sh` |
| 보드 화면을 PC 에서 보기 | `bash scripts/board_vnc.sh` → TigerVNC Viewer `<보드 주소>:1` |
| 위치 · 물체 기억 · 뷰어 서버만 | `bash scripts/board_run.sh` |

## 쓰는 법

**훑기**

1. 카메라를 수평으로 들고 3 초 멈춘 뒤 시작합니다.
2. 천천히 걷고 천천히 돕니다. 벽 · 물체에서 30 cm 넘게 떨어집니다.
3. 카메라 원뿔이 주황색이 되면, 이미 훑은 곳으로 돌아가 파란색이 될 때까지 잠깐 멈춥니다.

**뷰어**

| | |
|---|---|
| 검색(`/`) | 아무 말이나 칩니다. 맞는 물체가 왼쪽에 뜨고 지도에서 초록으로 빛납니다. Enter 는 가장 맞는 물체로 이동 |
| 마우스 | 끌기 = 돌리기, 휠 = 확대 · 축소, 오른쪽 끌기 = 이동 |
| `Plan` / `3D Follow` | 위에서 본 평면도, 또는 카메라 뒤를 부드럽게 따라가는 화면(손 떨림은 거름) |
| `Level` | 카메라를 수평으로 든 채 누르면 기운 지도를 바로 세움 |
| 새로고침(↻) | 지도를 처음부터 새로 |
| 카메라 원뿔 | 파랑 = 추적 중 · 주황 = 다시 잡았지만 지도에 붙기 전 · 빨강 = 놓침 |
| 물체 색 | 초록 = 지금 보임 · 주황 = 옮겨짐 · 회색 = 사라짐 |

## 문제 해결

| 증상 | 할 일 |
|---|---|
| 카메라 원뿔이 빨개짐 | 너무 빨리 움직였거나 벽에 너무 가깝습니다. 훑은 곳으로 돌아가 천천히 움직이세요 |
| 지도가 기울어 보임 | 카메라를 수평으로 들고 `Level` |
| 검색 결과가 늦게 뜸 | 검색어는 보드 CPU 가 벡터로 바꿉니다. 영어는 1 초 안, 한국어는 보드가 바쁠 때 몇 초 걸릴 수 있습니다 |
| 점점 느려짐 | `vcgencmd get_throttled` 가 0 이 아니면 전압 부족 · 과열입니다. 5 V / 5 A 전원과 팬을 쓰세요 |
| 켜자마자 멈춤 | 모델 표의 파일이 모두 `~/models` 에 있는지, 기록 `data/memory/live.log` 를 보세요 |
| 메모리 부족 | 실시간 실행은 한 번에 하나만(8 GB) |

## PC 에서 해 보기

보드가 없어도 같은 프로그램이 Windows · WSL 에서 ONNX Runtime 으로 돕니다. 공개 [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download) 녹화를 넣어 봅니다(쓴 데이터 목록: [data/README.md](data/README.md)).

```bash
cargo build --release --features directml        # target/release/ondevice

target/release/ondevice --slam "--tum data/d435/rgbd_dataset_freiburg3_office_sync --config docs/rtabmap_pi.ini" \
    --every 2 --max-depth 3.5 --out data/memory/office \
    --serve "8091 --bind 127.0.0.1 --search-model models/siglip2-base-patch32-256 --vocab vocab/names.voc"
# 브라우저로 http://127.0.0.1:8091
```

PC 모델: `models/ObjectSAM-416_640.onnx`([`train/ObjectSAM`](train/ObjectSAM/README.md) 에서 내보냄), `models/siglip2-base-patch32-256/`(Hugging Face `google/siglip2-base-patch32-256` 을 ONNX 로: 사진용 `vision_model.onnx`, 검색어용 `text_model_fp16.onnx` · `tokenizer.json`).

- 부분만 돌리기: `ondevice slam …`(위치만), `ondevice view <기억 폴더> …`(뷰어만), `ondevice --stream <파일|-> …`(녹화한 장면 스트림으로 물체 기억).
- 이름 표: 물체 기억은 실내 낱말 표 `vocab/indoor.voc` 를, 뷰어 검색은 이름 1,225 개 표 `vocab/names.voc`(LVIS v1 범주 이름(CC BY 4.0) · COCO)를 씁니다. 목록을 바꾸면 `ondevice view --search-model models/siglip2-base-patch32-256 --encode-vocab vocab/names.txt vocab/names.voc` 로 다시 만듭니다.

## 어떻게 돌아가나

```
D435(컬러 + 깊이 + 적외선) ─► 위치(Rust 로 옮긴 RTAB-Map: 위치 추적 · 루프 클로저)
                                  │
                                  ▼
     NPU: ObjectSAM 마스크 ─► 물체 기억 ─► 뷰어 서버 ─► 브라우저
     NPU: SigLIP2 벡터 ────┘   3D 지도 · 물체 · 방 · 씬그래프
```

Rust 실행 파일 하나(`ondevice`)가 한 프로세스에서 모두 돌립니다.

| 단계 | 하는 일 |
|---|---|
| 위치 | 적외선 + 깊이로 카메라를 따라갑니다. 전에 와 본 곳에 돌아오면(루프 클로저: MegaLoc 이 후보를 찾고 XFeat 이 확인, 둘 다 NPU) 지나온 길 전체를 고치고 지도를 다시 쌓습니다 |
| 분할 | 직접 학습한 **ObjectSAM** 이 장면의 물체를 하나하나 잘라 냅니다. 벽과 바닥은 건드리지 않습니다(NPU, INT8, 9 ms) |
| 이름 | **SigLIP2** 가 물체 사진마다 768 차원 벡터를 만들고(NPU, INT8, 13.5 ms), 실내 낱말 표에서 가장 닮은 말이 이름이 됩니다. 검색은 검색어 벡터와 이 벡터를 견줍니다 |
| 기억 | 마스크 + 깊이 → 3D 물체. 다시 본 같은 물체는 합칩니다(새 장면마다 · 15 장마다 지도 전체 한 번 더 · 루프 클로저 뒤) |
| 뷰어 | 브라우저 three.js. 서버는 바뀐 몫만 보냅니다 |

위치 프로그램은 RTAB-Map 0.24.2 에서 쓰는 경로(위치 추적 · 루프 클로저 · GTSAM 그래프 최적화)를 Rust 로 옮긴 것으로, PC 에서 C++ 원본과 출력이 바이트까지 같고 약 2.2 배 빠릅니다([slam/README.md](slam/README.md), 형식은 [docs/bridge.md](docs/bridge.md)).

### ViT 를 INT8 로 돌리기

NPU 는 8 비트 정수만 돌립니다(DX-COM 2.4.1, 학습 뒤 양자화).

| 모델 | 양자화 | FP32 와 같은 정도 |
|---|---|---|
| **ObjectSAM** (YOLO26n-seg, 파라미터 3.05 M) | 후처리를 그래프에서 빼 앱으로 옮김, 실내 사진 300 장으로 INT8 캘리브레이션(EMA) | cosine 0.983, 마스크 IoU 0.857 |
| **SigLIP2 vision** (ViT-B/32) | 그대로는 cosine **0.27**: attention sink 토큰 몇 개에 600 가까운 값이 실려 INT8 한 칸(scale)이 약 4.7 이 되고, 작은 값이 모두 0 이 됨. **재학습 없이** 네 단계로 고침 | cosine **0.9875**(컴파일러), 보드 0.928 |

1. **attention sink 토큰 고정**(massive activations): 그 토큰의 key · value 를 미리 계산한 상수로. 0.27 → 0.849
2. **잔차 채널 회전**(QuaRot 방식 직교 회전, 가중치에 합침): → 0.852
3. **GELU 를 2 에서 나눔**: `GELU(min(f, 2)) + ReLU(f − 2)` 로 작은 값과 큰 값이 각자 scale 을 씀: → 0.987
4. **회전 학습**(SpinQuant 방식: 직교 행렬을 경사 하강으로 골라 가장 큰 값 33.9 → 10.8): → **0.9875**

어느 단계도 FP32 결과는 원본과 같습니다(cosine 0.9999). NPU 는 비동기로 장면 여러 장을 함께 올려 부릅니다(`dxrt_engine_run_async`): 분할 8.2 → 16.1 번/초. 만드는 순서는 [docs/npu_models.md](docs/npu_models.md), SigLIP2 를 고친 과정은 [docs/performance_log.md](docs/performance_log.md), 최적화 전 · 후는 [docs/optimization.md](docs/optimization.md).

## 결과

| | |
|---|---|
| 보드, 실시간 D435 | 초당 약 15 장, 8 분 내내(최고 61 °C, 3.7 GB) |
| 전체 흐름 | 키프레임 0.2 → 16.7 장/초(첫 파이썬 판 대비, PC) |
| 같은 ObjectSAM, 보드 CPU 대 NPU | 장당 0.6 초 대 0.009 초(약 25 배) |
| 카메라 위치 오차(TUM RGB-D) | 책상 4 cm · 사무실 3 cm · 58 m 복도 24 cm |
| 연구실 8 분 걷기 | 루프 클로저 35 번, 지도 끊김 없음, 지도 기울기 5.4° → 0.7° |
| SLAM 포팅(Rust 대 C++ RTAB-Map) | 출력 바이트 동일, 약 2.2 배 빠름 |

ObjectSAM 대 FastSAM-s, 연구실 녹화 960 장(정답 = 벽 · 바닥을 뺀 CropFormer):

| 지표 | FastSAM-s | ObjectSAM |
|---|---|---|
| 벽 · 바닥을 물체로 잡음 ↓ | 28.0 % | **13.0 %** |
| 벽 · 바닥 화소 ↓ | 51.8 % | **21.4 %** |
| Precision ↑ | 28.1 | **74.0** |
| Recall ↑ | **69.8** | 36.6 |
| F1 ↑ | 40.1 | **49.0** |
| mAP@0.5 ↑ | 43.4 | **50.7** |
| 크기 · 속도(같은 CPU, 640×640) | 11.8 M · 21 장/초 | **3.05 M · 68 장/초** |

측정 방법과 기록은 [docs/performance_log.md](docs/performance_log.md).

## 코드 구조

| 폴더 | 하는 일 |
|---|---|
| [`pipeline/`](pipeline/) | 실행 파일 `ondevice` 와 물체 기억: 분할 `seg.rs` · 사진 벡터 `embed.rs` · 물체 합치기 `maps.rs` · 방 나누기 `rooms.rs` · 씬그래프 `graph.rs` · 장면 보관 `kfstore.rs` |
| [`slam/`](slam/README.md) | 위치: 위치 추적 `odom.rs` · 루프 클로저 `loopclose/` · MegaLoc · XFeat `lcnet.rs` · `xfeat.rs` · 그래프 최적화 `graph/` |
| [`viewer/sgview/`](viewer/sgview/README.md) | 뷰어 서버와 브라우저 화면(`assets/index.html`) |
| [`common/`](common/) | DEEPX 런타임 연결과 비동기 추론 `dxrt.rs` · ONNX Runtime · 스레드 · 명령줄 |
| [`rsdriver/`](rsdriver/) | D435 드라이버(Rust, V4L2 · UVC): 컬러 · 깊이 · 적외선 · 녹화 |
| [`tools/`](tools/) | NPU 용 ONNX 손질(`npu_prep`)과 시험 도구 |
| [`train/ObjectSAM/`](train/ObjectSAM/README.md) | ObjectSAM 학습 |
| [`scripts/`](scripts/) | 보드 실행 · 시연 · 빌드 스크립트 |
| [`vocab/`](vocab/) | 물체 이름 · 벽 바닥 판정용 낱말 벡터 표 |
| [`docs/`](docs/) | 설계 · 측정 기록 · 모델 만들기 · 발표 자료 |

변경 기록은 [CHANGELOG](CHANGELOG.md).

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

## 라이선스

[PolyForm Noncommercial License 1.0.0](LICENSE.md) — 개인 공부·연구·교육·비영리 목적으로는 자유롭게 쓰고 고치고 나눌 수 있고, **상업적 이용은 허용하지 않습니다.** 나눌 때는 `LICENSE.md` 의 저작권 표시(Required Notice)를 함께 전합니다.

저장소에 함께 든 외부 코드(three.js, OrbitControls), `slam/` 에 Rust 로 옮긴 코드(RTAB-Map, OpenCV, GTSAM, FLANN, CCOLAMD — 출처는 [slam/README.md](slam/README.md)), `tools/src/rsref.rs` 에 시험 기준으로 옮긴 librealsense 정렬 코드(Apache-2.0), rsdriver 에 옮긴 librealsense 코드(Apache-2.0), 연결해 쓰는 라이브러리·모델(ONNX Runtime, SigLIP2, DEEPX 런타임)은 각자의 라이선스를 따릅니다.
