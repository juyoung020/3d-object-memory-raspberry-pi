# 3D Object Memory on Raspberry Pi

**English** · [한국어](README.ko.md)

**Walk through a room with a depth camera. A Raspberry Pi 5 remembers every object it sees — and finds it again when you ask.**

Ask "where is the printer?" and the map flies to it. Everything runs on the board itself (Raspberry Pi 5 + DEEPX DX-M1 NPU + RealSense D435): no cloud, no GPU, no laptop doing the work.

![The board maps our real lab in 3D, builds a scene graph of rooms and objects, and finds "printer" (3x speed)](docs/cover-lab.gif)

*Our real lab, recorded with a D435 and processed by the board in real time (shown at 3x). Bottom: 3D map and camera path. Top: rooms and objects. Top left: searching "printer". [Full-quality video](docs/cover-lab.mp4) · [Slides (pptx, Korean)](docs/presentation/8팀_최종발표.pptx)*

**Contents:** [What it does](#what-it-does) · [What you need](#what-you-need) · [Quick start](#quick-start) · [Using it](#using-it) · [Troubleshooting](#troubleshooting) · [Try it on a PC](#try-it-on-a-pc) · [How it works](#how-it-works) · [Results](#results) · [Code structure](#code-structure) · [License](#license)

## What it does

- **Remembers what is where.** Every object gets a 3D position, a photo, a name and the time it was last seen. Objects that moved or disappeared are marked.
- **Finds things by asking.** Type "chair", "의자" or "something to sit on" — any words, in English or Korean.
- **Builds a 3D map and a scene graph.** Point map, floor plan, rooms, doors between rooms, and which object is on or next to which.
- **Runs live on a palm-sized board.** About 15 frames/s from the camera, held for an 8-minute walk. Open the viewer from any browser on the same network — phone included.

## What you need

| Part | Notes |
|---|---|
| Raspberry Pi 5 (8 GB) | Debian 13 (trixie) arm64 |
| DEEPX DX-M1 NPU (M.2) | DXRT 3.4 runtime |
| Intel RealSense D435 | plug into a blue USB 3 port, short cable |
| 5 V / 5 A power supply | weaker supplies throttle the board |
| A browser | laptop, phone or the board's own screen |

## Quick start

On the board:

```bash
# 1. One-time setup of the NPU runtime and RTAB-Map: see docs/board_bridge.md
git clone https://github.com/juyoung020/3d-object-memory-raspberry-pi.git && cd 3d-object-memory-raspberry-pi

# 2. Build (about 5 minutes on the Pi 5)
cargo build --release -j2 --no-default-features --features dxrt,rtabmap

# 3. Put the models from the latest release into ~/models, then start
bash scripts/board_demo.sh
```

Open `http://<board-address>:8091` in a browser and start walking. `Ctrl+C` stops everything.

Models expected in `~/models`:

| File | Used for | Where to get it |
|---|---|---|
| `objectsam-416_640.dxnn` | cutting objects out of each frame (NPU) | [release `models-v2`](https://github.com/juyoung020/3d-object-memory-raspberry-pi/releases/tag/models-v2) |
| `siglip2-vision_npu.dxnn` | naming objects and image search (NPU) | [release `models-v2`](https://github.com/juyoung020/3d-object-memory-raspberry-pi/releases/tag/models-v2) |
| `siglip2/` (`text_model_fp16.onnx`, `tokenizer.json`) | turning your search words into vectors | Hugging Face `google/siglip2-base-patch32-256`, text model exported to ONNX |
| `megaloc_168x224.dxnn` · `megaloc_head_pca1024.bin` · `xfeat_480x640.dxnn` | optional: better recognition of places you visited before (NPU). Without them, loop closure uses visual words only | build them with [docs/loop_closure_npu.md](docs/loop_closure_npu.md) |

Other ways to run:

| To do | Command |
|---|---|
| Replay our lab recording instead of the live camera | `bash scripts/board_demo.sh lab` |
| Show the viewer on the board's own screen | `bash scripts/board_view.sh` |
| See the board's screen from your PC | `bash scripts/board_vnc.sh` → TigerVNC Viewer `<board-address>:1` |

## Using it

**Scanning**

1. Hold the camera level and keep still for 3 seconds before you start.
2. Walk slowly and turn slowly. Stay at least 30 cm away from surfaces.
3. If the camera cone turns orange, go back to a place you already scanned and pause until it turns blue again.

**Viewer**

| | |
|---|---|
| Search (`/`) | Type any words. Matches are listed on the left and glow green in the map; Enter flies to the best match |
| Mouse | drag = orbit, wheel = zoom, right-drag = pan |
| `Plan` / `3D Follow` | top-down floor plan, or a view that glides behind the camera (hand shake filtered out) |
| `Level` | hold the camera level and press it to straighten a tilted map |
| Reset (↻) | start a new map |
| Camera cone | blue = tracking · orange = back on track, not yet joined to the map · red = lost |
| Objects | green = visible now · orange = moved · grey = gone |

## Troubleshooting

| Problem | What to do |
|---|---|
| Camera cone turns red | You moved too fast or too close to a wall. Go back to a scanned area and move slowly |
| The map looks tilted | Hold the camera level and press `Level` |
| Search answers late | Search words are encoded on the board's CPU. English is answered in under a second; Korean can take several seconds while the board is busy |
| Frame rate drops over time | Check `vcgencmd get_throttled`. A non-zero value means low voltage or heat: use a 5 V / 5 A supply and a fan |
| It stops right after starting | Check that every file in the model table is in `~/models`, and the log `data/memory/live.log` |
| Board runs out of memory | Run at most one live session at a time (8 GB) |

## Try it on a PC

No board? The same program runs on Windows or WSL with ONNX Runtime, on public [TUM RGB-D](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download) recordings:

```bash
cargo build --release --features directml        # target/release/ondevice

target/release/ondevice --slam "--tum data/d435/rgbd_dataset_freiburg3_office_sync --config docs/rtabmap_pi.ini" \
    --every 2 --max-depth 3.5 --out data/memory/office \
    --serve "8091 --bind 127.0.0.1 --search-model models/siglip2-base-patch32-256 --vocab vocab/names.voc"
# then open http://127.0.0.1:8091
```

PC models: `models/ObjectSAM-416_640.onnx` (exported from [`train/ObjectSAM`](train/ObjectSAM/README.md)) and `models/siglip2-base-patch32-256/` (Hugging Face `google/siglip2-base-patch32-256` exported to ONNX). All `ondevice` options: [Korean README](README.ko.md#주요-옵션-ondevice).

## How it works

```
D435 (color + depth + IR) ─► Pose (RTAB-Map ported to Rust: tracking · loop closure)
                                  │
                                  ▼
          NPU: ObjectSAM masks ─► Object memory ─► Viewer server ─► browser
          NPU: SigLIP2 vectors ─┘   3D map · objects · rooms · scene graph
```

One Rust binary, `ondevice`, runs all of it in a single process:

| Stage | What happens |
|---|---|
| Pose | Tracks the camera from IR + depth. When you return to a known place (loop closure: MegaLoc proposes, XFeat verifies, both on the NPU), the whole path is corrected and the map rebuilt |
| Segmentation | **ObjectSAM**, our own model, cuts every object out of the frame — and leaves walls and floors alone (NPU, INT8, 9 ms) |
| Naming | **SigLIP2** turns each object crop into a 768-d vector (NPU, INT8, 13.5 ms); the closest word in an indoor vocabulary becomes its name, and search compares your words against these vectors |
| Memory | Masks + depth become 3D objects. Seeing the same object again merges it: on every keyframe, every 15 keyframes over the whole map, and after each loop closure |
| Viewer | three.js in the browser. The server streams only what changed |

### Making a ViT run in INT8

The NPU only runs 8-bit integers (DX-COM 2.4.1, post-training quantization).

| Model | Quantization | Matches FP32 |
|---|---|---|
| **ObjectSAM** (YOLO26n-seg, 3.05 M params) | post-processing moved from the graph into the app; INT8 calibrated on 300 indoor images (EMA ranges) | cosine 0.983, mask IoU 0.857 |
| **SigLIP2 vision** (ViT-B/32) | As-is the output drops to cosine **0.27**: a few attention-sink tokens carry values near 600, so one INT8 step becomes ~4.7 and every small activation rounds to zero. Fixed **without retraining**: | cosine **0.9875** (compiler), 0.928 on the board |

1. **Freeze the attention-sink tokens** (massive activations) — their keys and values become precomputed constants: 0.27 → 0.849
2. **Rotate the residual stream** (QuaRot-style orthogonal rotation folded into the weights): → 0.852
3. **Split GELU at 2** — `GELU(min(f, 2)) + ReLU(f − 2)`, so small and large values get separate scales: → 0.987
4. **Learn the rotation** (SpinQuant-style gradient descent on the orthogonal matrix; largest value 33.9 → 10.8): → **0.9875**

Each step leaves the FP32 output unchanged (cosine 0.9999). NPU calls are asynchronous with several frames in flight (`dxrt_engine_run_async`): segmentation 8.2 → 16.1 runs/s. Build steps: [docs/npu_models.md](docs/npu_models.md) · the SigLIP2 investigation: [docs/performance_log.md](docs/performance_log.md) · every optimization before/after: [docs/optimization.md](docs/optimization.md).

## Results

| | |
|---|---|
| Board, live D435 | ~15 frames/s for 8 minutes (peak 61 °C, 3.7 GB) |
| Whole pipeline speed-up | 0.2 → 16.7 keyframes/s since the first Python prototype (PC) |
| ObjectSAM, board CPU vs NPU | 0.6 s vs 0.009 s per frame (~25x) |
| Camera pose error (TUM RGB-D) | desk 4 cm · office 3 cm · 58 m corridor 24 cm |
| 8-minute lab walk | 35 loop closures, no map breaks, map tilt 5.4° → 0.7° |
| SLAM port (Rust vs C++ RTAB-Map) | byte-identical output, ~2.2x faster |

ObjectSAM vs FastSAM-s on our lab recording (960 frames; ground truth = CropFormer with walls and floors removed):

| Metric | FastSAM-s | ObjectSAM |
|---|---|---|
| Walls/floors detected as objects ↓ | 28.0 % | **13.0 %** |
| Wall/floor pixels ↓ | 51.8 % | **21.4 %** |
| Precision ↑ | 28.1 | **74.0** |
| Recall ↑ | **69.8** | 36.6 |
| F1 ↑ | 40.1 | **49.0** |
| mAP@0.5 ↑ | 43.4 | **50.7** |
| Size · speed (same CPU, 640×640) | 11.8 M · 21 fps | **3.05 M · 68 fps** |

## Code structure

| Folder | What's inside |
|---|---|
| [`pipeline/`](pipeline/) | The `ondevice` binary and object memory: segmentation `seg.rs` · embeddings `embed.rs` · object merging `maps.rs` · rooms `rooms.rs` · scene graph `graph.rs` · keyframe store `kfstore.rs` |
| [`slam/`](slam/README.md) | Pose: tracking `odom.rs` · loop closure `loopclose/` · MegaLoc/XFeat `lcnet.rs` · `xfeat.rs` · graph optimization `graph/` |
| [`viewer/sgview/`](viewer/sgview/README.md) | Viewer server and browser app (`assets/index.html`) |
| [`common/`](common/) | DEEPX runtime binding with async inference `dxrt.rs` · ONNX Runtime · threads · CLI |
| [`rsdriver/`](rsdriver/) | D435 driver in Rust (V4L2/UVC): color, depth, IR and recording |
| [`tools/`](tools/) | ONNX surgery for the NPU (`npu_prep`) and test tools |
| [`train/ObjectSAM/`](train/ObjectSAM/README.md) | ObjectSAM training |
| [`scripts/`](scripts/) | Board run, demo and build scripts |
| [`vocab/`](vocab/) | Word-vector tables for object names and wall/floor detection |
| [`docs/`](docs/) | Design notes, measurements, model builds, slides |

Changes are listed in the [CHANGELOG](CHANGELOG.md).

## License

[PolyForm Noncommercial License 1.0.0](LICENSE.md) — free for personal, research, educational and other noncommercial use. **Commercial use is not permitted.** Keep the Required Notice in `LICENSE.md` when you share it.

Bundled third-party code (three.js, OrbitControls), code ported to Rust in `slam/` (RTAB-Map, OpenCV, GTSAM, FLANN, CCOLAMD — see [slam/README.md](slam/README.md)), librealsense code ported in `rsdriver/` and `tools/src/rsref.rs` (Apache-2.0), and linked libraries and models (ONNX Runtime, SigLIP2, DEEPX runtime) keep their own licenses.
