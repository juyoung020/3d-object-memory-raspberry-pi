# On-Device Scene Memory

**English** · [한국어](README.ko.md)

**Walk through a room with a depth camera. A Raspberry Pi 5 remembers every object — where it is, what it looks like, when it last saw it — and finds it again when you ask.**

Everything runs on the board: a Raspberry Pi 5 with a DEEPX DX-M1 NPU and one RealSense D435. No cloud, no GPU, no laptop in the loop.

![The board maps our real lab in 3D, builds a scene graph of rooms and objects, and finds "printer" (3x speed)](docs/cover-lab.gif)

*Our real lab (3rd floor), recorded with a D435 and processed by the board at real-time speed — shown at 3x. Bottom: 3D point map and camera path. Top: scene graph of rooms and objects. Top left: a search for "printer". Full quality: [cover-lab.mp4](docs/cover-lab.mp4) · Slides: [presentation (pptx, Korean)](docs/presentation/8팀_최종발표.pptx)*

## Highlights

- **Fully on-device, in real time.** ~15 frames/s from a live D435, held for an 8-minute run (peak 61 °C, 3.7 GB RAM). A single Rust binary, `ondevice`, does tracking, segmentation, mapping, the scene graph and the web viewer.
- **Find anything by asking.** Type "chair", "의자" or "something to sit on" — open-vocabulary search with SigLIP2 image and text embeddings, in Korean or English.
- **3D scene graph.** Floor → rooms → objects, doors between rooms, and object relations (on / next to). Objects are marked as seen, moved or gone.
- **ObjectSAM — segments objects, not walls.** Our own segmentation model (YOLO26n-seg, 3.05 M parameters), trained to cut out objects and ignore walls and floors. On our lab recording it marks walls/floors as objects half as often as FastSAM-s (28.0 % → 13.0 %), with 4x fewer parameters.
- **A ViT that survives INT8.** SigLIP2 drops to cosine 0.27 when quantized as-is. We rewrote the network — no retraining — and reached **0.9875**, fully on the NPU.
- **SLAM ported to Rust.** The RTAB-Map path we use (tracking, loop closure, GTSAM graph optimization) rewritten in Rust: byte-identical output to the C++ original on PC, about 2.2x faster.

## How it works

```
D435 (color + depth + IR) ─► Pose (Rust RTAB-Map: tracking · loop closure)
                                  │
                                  ▼
          NPU: ObjectSAM masks ─► Object memory (memmap) ─► Viewer server ─► any browser
          NPU: SigLIP2 vectors ─┘   3D map · objects · rooms · scene graph
```

| Stage | What it does |
|---|---|
| Pose | Feature tracking and loop closure on the D435 (IR + depth); MegaLoc + XFeat on the NPU propose and verify loops |
| Segmentation | ObjectSAM cuts every object out of the frame on the NPU (INT8, 9 ms) |
| Naming | SigLIP2 turns each object crop into a 768-d vector on the NPU (INT8, 13.5 ms); the closest word from an indoor vocabulary becomes its name |
| Memory | Masks + depth become 3D objects; the same object seen again is merged (every keyframe, every 15 keyframes, and after each loop closure) |
| Viewer | Three.js in the browser: point map (Potree-style octree), objects, rooms, scene graph, search. The server streams only what changed |

## Quantization on the DEEPX NPU (DX-COM 2.4.1, INT8)

| Model | Job | How it was quantized | vs. FP32 |
|---|---|---|---|
| **ObjectSAM** (YOLO26n-seg) | object masks | Post-processing cut out of the graph and moved into the app (`npu_prep cut`), PTQ INT8 with 300 indoor calibration images, EMA ranges | cosine 0.983, mask IoU 0.857, 9 ms |
| **SigLIP2 vision** (ViT-B/32) | names and search vectors | As-is: cosine **0.27** — a few attention-sink tokens carry values near 600, so the INT8 scale becomes ~4.7 and every small activation rounds to zero. Fixed without retraining in four steps | cosine **0.9875** (compiler), 0.928 on the board, 13.5 ms |

The four SigLIP2 steps, each keeping the FP32 output unchanged (cosine 0.9999):

1. **Freeze the attention-sink tokens** (massive activations) — their keys/values become precomputed constants: 0.27 → 0.849
2. **Rotate the residual stream** (QuaRot-style random orthogonal rotation, folded into the weights): → 0.852
3. **Split GELU at 2** — `GELU(min(f, 2)) + ReLU(f − 2)`, so small and large activations get their own scales: → 0.987
4. **Learn the rotation** (SpinQuant-style: gradient descent on the orthogonal matrix to shrink outliers, 33.9 → 10.8): → **0.9875**

On the app side, NPU calls are asynchronous (`dxrt_engine_run_async`, several frames in flight): segmentation 8.2 → 16.1 runs/s. Details: [docs/npu_models.md](docs/npu_models.md) (build steps), [docs/performance_log.md](docs/performance_log.md) (the SigLIP2 story), [docs/optimization.md](docs/optimization.md) (every optimization, before → after).

## Results

| | |
|---|---|
| Board, live D435 | ~15 frames/s for 8 minutes, peak 61 °C, 3.7 GB |
| Whole pipeline | 0.2 keyframes/s (first Python prototype) → 16.7 keyframes/s (PC) |
| Same ObjectSAM on board CPU vs NPU | 0.6 s vs 0.009 s per frame (~25x) |
| Camera pose error (TUM) | desk 4 cm, office 3 cm, 58 m corridor 24 cm |
| Lab recording (8 min) | 35 loop closures, 0 map breaks, map tilt 5.4° → 0.7° after fixes |

ObjectSAM vs FastSAM-s on our lab recording (960 frames, ground truth = CropFormer without walls/floors):

| Metric | FastSAM-s | ObjectSAM |
|---|---|---|
| Wall/floor masks ↓ | 28.0 % | **13.0 %** |
| Wall/floor pixels ↓ | 51.8 % | **21.4 %** |
| Precision ↑ | 28.1 | **74.0** |
| Recall ↑ | **69.8** | 36.6 |
| F1 ↑ | 40.1 | **49.0** |
| mAP@0.5 ↑ | 43.4 | **50.7** |
| Parameters · speed (same CPU, 640×640) | 11.8 M · 21 fps | **3.05 M · 68 fps** |

## Code structure

| Folder | What's inside |
|---|---|
| [`pipeline/`](pipeline/) | The `ondevice` binary. Object memory: segmentation `seg.rs` · embeddings `embed.rs` · object merging `maps.rs` · rooms `rooms.rs` · scene graph `graph.rs` · keyframe store and rebuilds `kfstore.rs` · `chunks.rs` |
| [`slam/`](slam/README.md) | Pose: RTAB-Map path in Rust — tracking `odom.rs` · loop closure `loopclose/` · MegaLoc/XFeat on the NPU `lcnet.rs` · `xfeat.rs` · graph optimization `graph/` |
| [`viewer/sgview/`](viewer/sgview/README.md) | Viewer server and the browser app (`assets/index.html`, three.js) |
| [`common/`](common/) | Shared: DEEPX runtime binding with async inference `dxrt.rs` · ONNX Runtime `ort.rs` · threads · CLI |
| [`rsdriver/`](rsdriver/) | D435 input in Rust (V4L2/UVC directly): color, depth, IR alignment and recording |
| [`tools/`](tools/) | ONNX surgery for the NPU (`npu_prep`) and test tools |
| [`train/ObjectSAM/`](train/ObjectSAM/README.md) | ObjectSAM training |
| [`scripts/`](scripts/) | Board run, demo and build scripts |
| [`vocab/`](vocab/) | SigLIP2 text-vector tables for object names and wall/floor detection |
| [`docs/`](docs/) | Design notes, measurements, model builds, slides |

## Run it on the board — Raspberry Pi 5 + DX-M1 + D435

Models go in `~/models` (from the [models-v2 release](https://github.com/juyoung020/ondevice-scene-memory/releases/tag/models-v2)). Then, in `~/ondevice-scene-memory`:

| To do | Command |
|---|---|
| Build | `cargo build --release -j2 --no-default-features --features dxrt,rtabmap` |
| Live demo (D435) | `bash scripts/board_demo.sh` → open `http://<board>:8091` in any browser |
| Replay the lab recording | `bash scripts/board_demo.sh lab` (viewer on the board screen) |
| Only pose + memory + viewer server | `bash scripts/board_run.sh` |
| Board screen to your PC (VNC) | `bash scripts/board_vnc.sh` → TigerVNC Viewer `<board>:1` |

Setup of the runtime and RTAB-Map on the board: [docs/board_bridge.md](docs/board_bridge.md).

## Run it on a PC (Windows / WSL)

```bash
cargo build --release --features directml        # target/release/ondevice

# TUM RGB-D sequence → pose → point map + objects → viewer at http://127.0.0.1:8091
target/release/ondevice --slam "--tum data/d435/rgbd_dataset_freiburg3_office_sync --config docs/rtabmap_pi.ini" \
    --every 2 --max-depth 3.5 --out data/memory/office \
    --serve "8091 --bind 127.0.0.1 --search-model models/siglip2-base-patch32-256 --vocab vocab/names.voc"
```

PC models: `models/ObjectSAM-416_640.onnx` (exported from `train/ObjectSAM`) and `models/siglip2-base-patch32-256/` (Hugging Face `google/siglip2-base-patch32-256` as ONNX). Test data: [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download), list in [data/README.md](data/README.md). All `ondevice` options are described in the [Korean README](README.ko.md#주요-옵션-ondevice).

## Using the viewer

- **Mouse:** drag to orbit, wheel to zoom, right-drag to pan.
- **Search (`/`):** type anything, in Korean or English. Matches appear on the left and glow green in the map; Enter flies to the best one.
- **Plan / 3D Follow:** top-down floor plan, or a camera that glides behind the handheld camera (shake filtered out).
- **Level:** hold the camera level and press it to re-level the map.
- **Colors:** green = visible now, orange = moved, grey = gone. Blue cone = camera (red = tracking lost).

## About

Final project for the On-Device AI course (2026). Built with Claude Code (Claude Opus 5.5): an agent loop compared our pose against LiDAR ground truth on a recorded lab run and kept fixing until it held; every change is in the [CHANGELOG](CHANGELOG.md).

## License

[PolyForm Noncommercial License 1.0.0](LICENSE.md) — free for personal, research, educational and other noncommercial use. **Commercial use is not permitted.** Keep the Required Notice in `LICENSE.md` when sharing.

Bundled third-party code (three.js, OrbitControls), code ported to Rust in `slam/` (RTAB-Map, OpenCV, GTSAM, FLANN, CCOLAMD — see [slam/README.md](slam/README.md)), librealsense code ported in `rsdriver/` and `tools/src/rsref.rs` (Apache-2.0), and linked libraries and models (ONNX Runtime, SigLIP2, DEEPX runtime) keep their own licenses.
