# 관련 연구 · 오픈소스에서 가져올 것 (2026-12-05 조사)

비슷한 시스템(열린 낱말 3D 물체 지도 · 3D 씬그래프 · 카메라 전용 SLAM)의 코드 · 설정 · 문서를 직접 읽고, 우리 파이프라인(D435 손카메라 → 원본 RTAB-Map 0.24.2 → 점 지도 → YOLO26-seg + SigLIP2 → `pipeline/src/maps.rs` 물체 층 → `viewer/sgview` 웹 뷰어)에 바로 옮길 수 있는 것을 고른 문서.
숫자 옆의 파일 · 함수 이름은 그 저장소 기본 브랜치(따로 적은 곳은 그 브랜치) 기준이다. **[미확인]** 은 코드 · 문서 원문이 아니라 논문 기억 · 검색 요약에서 온 값이다.

## 1. 바로 할 일 순위

| # | 무엇 | 출처 | 기대 효과 | 품 | 건드릴 파일 |
|---|---|---|---|---|---|
| 1 | COCO 실내 클래스 전부에 전형 크기(`typical`) 채우기 — 지금 10 개(chair · couch · bottle · cup · book · tv · laptop · keyboard · teddy bear · potted plant)뿐이라 dining table · bed · refrigerator · mouse · remote · cell phone · backpack · suitcase · sink · oven · microwave · clock · vase 등은 `too_big` 상한이 없음(두 이름 모두 모르면 `false`) | Clio `max_object_volume` 8 m³, 우리 `SIZE_CAP` | 2 m 로 자라는 물체(책상 줄 · 테이블 덩어리)를 이름별 상한으로 막음 | S | `pipeline/src/maps.rs` `typical` |
| 2 | 다른 이름 병합을 끄는 강한 이름 문(호환 표 `COMPAT` 만 예외) | Khronos `semanticsMatch`, Hydra `SemanticNearestNode` | 의자 → 책상 같은 다른 클래스 병합 제거(YOLO26 은 클래스를 직접 내므로 이름이 믿을 만함) | S | `maps.rs` `same_thing`(`xcls` 길: `look` · `boxed` · `slid` 의 다른 이름 허용) |
| 3 | 루프 클로저 거부 풀기: 지도 노드 사이 위치 추적 공분산을 장면마다 모아(최대값 또는 합) `Rtabmap::process` 에 주고, `RGBD/OptimizeMaxError` 3 → 8(5–10) | RTAB-Map `RtabmapThread.cpp`(노드 사이 가장 큰 공분산 사용), matlabbe 손카메라 D435i 답(3 → 10) | 맞는 루프 · 맡아 둔 지도 잇기 링크가 "최적화 오차"로 버려지는 것 감소 → 지도 갈림 · 중복 물체 감소 | S | `slam/cpp/rtab.cc`(`r.rtabmap.process` 부르는 곳) · `docs/rtabmap_orig.ini` |
| 4 | 같은 이름 중복 합치기: 한쪽 중심이 다른 쪽 상자(+0.1 m) 안이면 합침(5 의 금지 짝 제외) | Hydra `update_objects_functor.cpp` `findMerges`, Clio `OverlapIntersection` 0.1 m, HOV-SG `Room.merge_objects(0.01, 0.1)` | 0.3–0.5 m 어긋난 같은 의자 두 번 쌓임 제거 | S | `maps.rs` `same_thing` · `merge_pass_with` |
| 5 | 같은 장면에서 따로 검출된 두 물체는 병합 금지(cannot-link) | voxblox++ 장면당 라벨 하나 · 세그먼트 하나 배정, MaskClustering view consensus | 나란한 의자 둘을 지키면서 4 를 느슨하게 쓸 수 있음 | M | `maps.rs` `Memory`(장면별 붙인 물체 id 짝 기록) · `same_thing` |
| 6 | 연결(`find`)의 겹침을 "물체 전체 칸"이 아니라 "지난 관측 칸" 또는 "지금 화면에 보이는 칸"과 대칭 IoU 로 | Khronos `max_iou_tracker.cpp` `computeIoUVoxels`(0.10 m 칸, IoU ≥ 0.5), OVIR-3D `compute_relation_matrix`(깊이 4 cm 로 보이는 점만, IoU ≥ 0.25) | 큰 물체가 옆 검출을 계속 빨아들여 자라는 것 방지 | M | `maps.rs` `find` · `summarize` |
| 7 | RTAB-Map 설정 묶음: `Kp/MaxFeatures` 300 → 500(기본), `Vis/MaxDepth`·`Kp/MaxDepth` 4.0, `Optimizer/GravitySigma` 0(IMU 없음), `RGBD/AggressiveLoopThr` 0.05 유지, `Odom/KeyFrameThr` 0.6 | RTAB-Map 0.24.2 `Parameters.h`, matlabbe Jetson Nano · RPi 답 | 낱말 루프 재현율 · 먼 깊이 잡음 · 빠른 회전 개선 | S | `docs/rtabmap_orig.ini` |
| 8 | 칸 지지율 거르기: (이 물체로 붙은 횟수) / (화면에 보인 횟수) < 0.2 인 칸 제거 + 병합 뒤 DBSCAN(eps 0.1, min 10) 가장 큰 덩어리만(떨어진 덩어리는 새 물체로) | OVIR-3D `filter_pt_by_visibility_count`, ConceptGraphs `pcd_denoise_dbscan`, MaskClustering `dbscan_process` | 번진 칸 · 떨어진 조각 제거, 상자 크기 안정 | M | `maps.rs` `Obj::solid` · `merge_pass_with` |
| 9 | 검색 결과를 모든 물체의 닮음 색(turbo)으로 칠하고 1 위 강조 | ConceptGraphs `visualize_cfslam_results.py` `color_by_clip_sim`(F 키), OpenScene 데모 | 왜 그 물체가 맞았는지(의자 질의에 소파도 약하게) 한눈에 | S | `viewer/sgview/assets/index.html` · `viewer/sgview/src/search.rs`(전체 점수 내보내기) |
| 10 | 방마다 바닥에 반투명 채운 다각형 + 방 이름, 물체 상자 · 노드는 그 방 색을 물려받음 | Hydra-ROS `visualizer_config.yaml`(`ParentColorAdapter`, `footprint_plugin`), HOV-SG 위에서 본 방 그림 | Top 보기가 평면도처럼 읽힘, 물체가 어느 방인지 색으로 앎 | M | `index.html`(방 그리기, `roomHex`) |
| 11 | 옮겨진 물체: 처음 자리(`first_pos`) 흐린 상자 + 지금 상자 + 잇는 선, 이름표에 본 횟수(`의자 ×14`) | Khronos `khronos_object_plugin.cpp`, ConceptGraphs ali-dev `optional_rerun_wrapper.py` | "기억이 바뀌는 지도"와 확신도를 쉬운 그림 · 말로 | S | `index.html` |
| 12 | 위치 추적을 적외선 왼쪽(전역 셔터, 넓은 시야) + 깊이로, 방사기 끔 | matlabbe(포럼 td10688 · td11532, rtabmap#1418) | 컬러 롤링 셔터 번짐으로 놓치는 것 감소(색은 물체 기억용으로 따로) | L | `rsdriver` · `slam/cpp/rtab.cc` · 녹화 형식 |

## 2. 프로젝트 표

GitHub API 기준(2026-12-05). "최근 커밋" = 기본 브랜치 마지막 커밋.

| 프로젝트 | 라이선스 | 최근 커밋 | 무엇 |
|---|---|---|---|
| [ConceptGraphs](https://github.com/concept-graphs/concept-graphs) | MIT | 2025-01-15(실시간 `ali-dev` 2024-09) | SAM + CLIP 물체별 융합, LLaVA 설명 · 관계, ICRA'24. `ali-dev` 에 Rerun 실시간 · 아이폰 RGB-D |
| [HOV-SG](https://github.com/hovsg/HOV-SG) | MIT | 2026-01-19 | 층 → 방 → 물체 씬그래프, 언어 길찾기, RSS'24(오프라인) |
| [Clio](https://github.com/MIT-SPARK/Clio) | BSD-2 | 2025-09-01 | 할 일에 맞춘 물체 · 영역 묶기(정보 병목), RA-L'24, Spot 위 노트북 |
| [Hydra](https://github.com/MIT-SPARK/Hydra) · [Hydra-ROS](https://github.com/MIT-SPARK/Hydra-ROS) | BSD-2 | 2026-01-14(push 2026-12-04) | 실시간 층 씬그래프(메시 · 물체 · 장소 · 방), Xavier NX 탑재 |
| [Khronos](https://github.com/MIT-SPARK/Khronos) | BSD-3 | 2025-11-10 | 시간까지 담는 의미 지도(바뀌는 장면), RSS'24 |
| [Kimera-Semantics](https://github.com/MIT-SPARK/Kimera-Semantics) | BSD-2 | 2021-02-23 | 2D 의미 라벨 → TSDF 의미 메시 |
| [OpenScene](https://github.com/pengsongyou/openscene) | Apache-2.0 | 2023-10-27 | 점마다 CLIP 특징, CVPR'23 |
| [OVIR-3D](https://github.com/shiyoung77/OVIR-3D) | MIT | 2023-11-10 | 2D 검출 → 3D 물체 융합, CoRL'23 |
| [OpenMask3D](https://github.com/OpenMask3D/openmask3d) | MIT | 2023-12-15 | 클래스 없는 3D 마스크 + 여러 시점 CLIP, NeurIPS'23 |
| [Open3DIS](https://github.com/VinAIResearch/Open3DIS) | BSD-3 | 2024-11-12 | 2D 마스크로 돕는 3D 물체 분할, CVPR'24 |
| [Open-YOLO 3D](https://github.com/aminebdj/OpenYOLO3D) | 라이선스 파일 없음 | 2025-03-17 | 2D 검출 상자로 빠른 3D 물체 분할, ICLR'25 |
| [MaskClustering](https://github.com/PKU-EPIC/MaskClustering) | 라이선스 파일 없음 | 2024-04-25 | 마스크 그래프 view consensus 묶기, CVPR'24 |
| [OK-Robot](https://github.com/ok-robot/ok-robot) | MIT | 2024-02-27 | CLIP 복셀 지도 + 집기, Stretch |
| [SG-Nav](https://github.com/bagh2178/SG-Nav) | MIT | 2025-09-16 | 온라인 씬그래프를 LLM 길찾기 프롬프트로, NeurIPS'24 |
| [Voxblox++](https://github.com/ethz-asl/voxblox-plusplus) | BSD-3 | 2021-02-04 | 물체 단위 체적 의미 지도(Mask R-CNN + 기하 분할) |
| [OpenFusion](https://github.com/UARK-AICV/OpenFusion) | 라이선스 파일 없음 | 2024-08-19 | TSDF + 영역 임베딩 실시간, ICRA'24 |
| [BBQ](https://github.com/linukc/BeyondBareQueries) | 라이선스 파일 없음 | 2025-07-16 | ConceptGraphs 기반 씬그래프 + LLM, ICRA'25 |
| [DovSG](https://github.com/BJHYZJ/DovSG) | 라이선스 파일 없음 | 2025-04-17 | 바뀌는 장면 열린 낱말 씬그래프, RA-L'25 |
| [3D-Mem(SnapMem)](https://github.com/UMass-Embodied-AGI/3D-Mem) | MIT | 2025-10-02 | 사진 묶음 단위 3D 기억, CVPR'25 |
| [RayFronts](https://github.com/RayFronts/RayFronts) | MIT | 2026-10-29 | 열린 낱말 복셀 + 광선 경계, IROS'25 |
| [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) | GPL-3.0 | 2022-02-10 | 다중 지도(Atlas) 시각 · 관성 SLAM |
| [RTAB-Map](https://github.com/introlab/rtabmap) | BSD-3(일부 의존성 별도) | 2026-12-01 | RGB-D · 라이다 그래프 SLAM, 다중 세션 |
| PanopticFusion(IROS'19) | — | — | 공식 공개 코드 찾지 못함 **[미확인]** |

엣지 장치 사례(모두 Jetson, 라즈베리파이 · NPU 사례는 찾지 못함 — 우리 구성의 차별점):

| 사례 | 장치 · 속도 | 엣지에 맞춘 방법 |
|---|---|---|
| Hydra([arXiv 2305.07154](https://arxiv.org/abs/2305.07154)) | Xavier NX(Unitree A1) | 닫힌 클래스 MobileNetV2 분할 |
| RayFronts([arXiv 2504.06994](https://arxiv.org/abs/2504.06994)) | Orin AGX 8.84 Hz(인코더 17.5 Hz) | 224×224 입력, 30 cm 복셀, 특징 PCA 100 차원 |
| FindAnything([arXiv 2504.08603](https://arxiv.org/html/2504.08603v3)) | Orin NX 16 GB, D455 드론 | 효율 SAM 반 해상도 · 36 점 프롬프트, 언어 특징은 물체별 평균, 키프레임 서브맵, 깊이 융합 3 Hz. 우리와 가장 비슷한 설계(코드 미공개) |
| 관계 인식 층 씬그래프([arXiv 2602.02456](https://arxiv.org/html/2602.02456v1)) | Orin AGX, D455 사족 로봇 | YOLOe + CLIP 탑재, 씬그래프 1 Hz |
| OneMap([arXiv 2409.11764](https://arxiv.org/abs/2409.11764)) | Orin AGX | 3D 대신 2D 위에서 본 특징 격자 |

공통점: 작은 입력 해상도, 점 · 복셀마다가 아니라 물체마다 벡터 하나, 의미는 1–5 Hz · 기하는 더 빠르게, 키프레임 서브맵. 우리 구성(물체별 SigLIP2 벡터 하나, 분할 약 10 Hz)이 이 공통 방식과 같다.

## 3. 물체 연결 · 병합: "같은 물체"를 어떻게 정하나

### 3.1 시스템별 규칙(코드에서 읽은 값)

**ConceptGraphs** — `conceptgraph/slam/mapping.py`, `conceptgraph/slam/utils.py`, 설정 `ali-dev` `conceptgraph/hydra_configs/base_mapping.yaml`
- 연결: 공간 닮음 = 검출 점 중 물체 점과 `downsample_voxel_size`(0.025 m, 실시간 0.01) 안인 비율(FAISS 최근접, 3D 상자 IoU > 0 인 짝만, `compute_overlap_matrix_2set`) — 검출 쪽 기준이라 비대칭. 시각 닮음 = CLIP 코사인. 합 = (1 + `phys_bias`)·공간 + (1 − `phys_bias`)·시각, `phys_bias` 0 → `sim_threshold` 1.2 아래면 새 물체(`cfslam_pipeline_batch.py`). 클래스 문 없음.
- 주기 병합 `merge_overlap_objects`: 겹침 비율 > `merge_overlap_thresh` 0.7 이고 CLIP > `merge_visual_sim_thresh` 0.7 (README 추천 0.8, 간격 `merge_interval` 20, 실시간 설정 5).
- 잡음: 병합 · `denoise_interval`(20, 실시간 5)마다 `pcd_denoise_dbscan`(eps 0.1, min 10) 가장 큰 덩어리만 남김. `obj_min_detections` 3.
- 2D 전처리 `utils/ious.py` `mask_subtract_contained(th1=0.8, th2=0.7)`: 상자 j 가 상자 i 안에 80 % 넘게 들면 i 마스크에서 j 화소를 뺌(책상 마스크에서 의자 화소 제거).

**HOV-SG** — `config/create_graph.yaml`, `hovsg/utils/graph_utils.py` `merge_3d_masks`
- 3D 상자 IoU > 0.05 인 짝만 → `find_overlapping_ratio_faiss` = max(A 점 중 B 3 cm 안 비율, B 점 중 A 3 cm 안 비율) > 0.75 → 연결 성분 합침 → 복셀 다운샘플 + DBSCAN(eps 0.1, min 10) 가장 큰 덩어리.
- 같은 이름 근접 합치기 `hovsg/graph/room.py` `Room.merge_objects(overlap_threshold=0.01, radius=0.1)`: 이름이 같고 점의 1 % 이상이 10 cm 안이면 합침(기본 꺼짐).
- 층: 점 높이 히스토그램 봉우리 DBSCAN(eps 1), 방: 벽 골격 히스토그램 0.25·최대 문턱(`segment_floors` · `segment_rooms`).

**MaskClustering** — `graph/iterative_clustering.py` `update_graph`, `configs/scannet.json`
- 관측 수 = 두 마스크를 함께 본 장면 수, 지지 수 = 두 마스크가 같은 장면 마스크 하나에 함께 든 장면 수, **view consensus = 지지 / 관측 ≥ 0.9** 이면 잇는다. 함께 본 장면이 많은 짝부터(관측 수 백분위 95 → 0 %, 5 % 씩).
- 후처리 `utils/post_process.py`: DBSCAN(eps 0.1, min 4)으로 떨어진 덩어리는 **나눔**, 노드 장면의 50 % 이상에서 검출된 점만 남김, 점 80 % 가 다른 물체 안이면 버림.

**OVIR-3D** — `src/proposed_fusion.py`
- 연결 `compute_relation_matrix` + `matching_with_feature_rejection`: 물체 점 중 **지금 장면에서 보이는 점만**(깊이 4 cm 검사)과 IoU, IoU ≥ 0.25 이고 특징 코사인 ≥ 0.75.
- 300 장마다: 점 지지율(이 물체로 붙은 횟수 / 보인 횟수) < 0.2 인 점 제거(`filter_pt_by_visibility_count`), (IoU ≥ 0.25 또는 포함 ≥ 0.5) 이고 코사인 ≥ 0.75 면 합침. 끝에 DBSCAN(eps 0.1) 가장 큰 덩어리.

**Khronos** — `khronos/src/active_window/tracking/max_iou_tracker.cpp`
- `semanticsMatch`: **category_id 가 다르면 바로 거절**, 그다음 특징 코사인 ≥ `min_cosine_sim`.
- `computeIoUVoxels`: 검출의 0.10 m 칸과 **추적의 지난 관측 칸만** IoU(≥ 0.5). 물체 전체 자취가 아니라 지난 관측과 비교해 물체 크기가 관측 크기에 머묾. 3 s 안 보이면 창에서 꺼내 물체로.

**Clio** — `clio_ros/config/realsense/realsense.yaml`
- 추적: 칸 IoU ≥ 0.4(`min_semantic_iou`), 코사인 ≥ 0.7, `min_num_observations` 5, 물체 부피 상한 `max_object_volume` 8 m³.
- 묶기 후보: 상자가 0.1 m 여유 안에서 만남(`object_update_functor.h` `OverlapIntersection`), 정보 병목 `ib_edge_selector.cpp` `scoreEdge`.

**Hydra** — `src/backend/association_strategies.cpp`, `src/backend/update_objects_functor.cpp`
- 후보는 **같은 semantic_label** 의 가장 가까운 노드 하나(이름별 kd-tree, `SemanticNearestNode`).
- `findMerges`: A 상자가 B 중심을 품거나 B 상자가 A 중심을 품으면 합침. 이미 이어진 형제는 합칠 후보에서 빠짐. 활성 물체는 백엔드 갱신마다, 루프 클로저 뒤에는 전체 물체에 다시 돈다.

**Voxblox++** — `global_segment_map/.../label_tsdf_integrator.cc`, `cfg/default.yaml`
- 라벨 × 세그먼트 칸 수 행렬에서 가장 큰 칸 수(> 20)부터 탐욕 배정, **한 장면에서 라벨 하나는 세그먼트 하나에만**(상호 배제).
- 라벨이 세그먼트 10 % 넘게 덮으면 병합 후보, 장면마다 짝 확신 +1, `merging_min_frame_count`(2, 헤더 기본 30) 넘을 때 합침.

**BBQ** — `bbq/objects_map/utils/postprocessing.py`: 공간 병합은 겹침 > 0.3 이 **양쪽 방향 모두**(`matrix_bool * matrix_bool.T`), 한쪽 포함만으로는 부족. 연결 3D IoU ≥ 0.01 + 시각 ≥ 0.5, 병합 겹침 0.7 · 시각 0.4.

**DovSG** — `dovsg/memory/instances/instance_process.py`: 점수 = 0.5·공간 + 0.4·시각 + 0.1·글, ≥ 0.75 면 연결. 병합은 겹침 0.90 · 시각 0.95 · 글 0.9(엄격).

**[미확인]** OpenMask3D · Open3DIS · Open-YOLO 3D 는 오프라인 클래스 없는 3D 제안(Mask3D · 슈퍼포인트) 위에 2D 마스크를 올림. Fusion++ 는 그린 물체 마스크와 IoU 약 0.2 + 존재 확률, PanopticFusion 은 그린 지도와 IoU 약 0.25. OK-Robot · OpenFusion 은 점 · 복셀 특징만 둠.

### 3.2 우리 규칙과 비교

지금 `maps.rs`(자세히는 [object_merge.md](object_merge.md)):
- 연결 `find`: 같은 이름 또는 `COMPAT`(tv · laptop, keyboard · remote) — 이미 Khronos · Hydra 처럼 이름 문이 있음. 겹침은 4 cm 칸, 관측 칸 25 % 이상이 **물체 전체 지지 칸**과 겹치면 후보(검출 기준 비대칭, ConceptGraphs 와 같은 꼴).
- 병합 `same_thing`: IoU ≥ 0.5, 또는 작은 쪽 기준 겹침 ≥ 0.6 + (이름 투표 ≥ 0.5 또는 색 ≥ 0.8). 다른 이름도 사진 코사인 ≥ 0.88(`LOOK_COS`) + 굳은 칸 25 %(`LOOK_OVL`), 코사인 ≥ 0.9 + 상자 60 %(`BOX_COS`), 두께 방향 밀림(`slid`)이면 합침. 크기 상한 `too_big`(전형 크기 × 1.3) 은 `typical` 10 개 이름에만.

### 3.3 우리 문제별 처방

**(a) 다른 클래스끼리 합쳐짐(의자 → 책상)**
- 원인 후보: `same_thing` 의 다른 이름 길(`look` · `boxed` · `slid`). SigLIP2 사진 코사인은 "의자와 그 위 인형 0.85"처럼 붙어 있는 물체끼리 높게 나와 0.88 문턱이 얇다.
- 처방: YOLO26 처럼 클래스를 내는 분할에서는 Khronos `semanticsMatch` 처럼 `compat` 밖 짝을 바로 거절(사진 벡터 길은 이름 없는 분할(`object`)에만). 남기려면 DovSG 처럼 시각 0.95 + 겹침 0.9 를, 겹침은 BBQ 처럼 양방향(각 0.3 이상)으로.
- 보강: ConceptGraphs `mask_subtract_contained(0.8, 0.7)` 로 2D 마스크 단계에서 큰 상자 마스크의 작은 물체 화소를 뺀다(책상 점에서 의자 점이 빠짐).

**(b) 같은 이름 물체가 0.3–0.5 m 떨어져 두 번**
- 원인 후보: 4 cm 칸에서는 0.3 m 어긋나면 칸 IoU 가 거의 0. `twin`(코사인 0.95 + 상자 25 %) · `slid`(얇은 축 0.25 m)는 좁다.
- 처방: Hydra `findMerges`(같은 이름 + 한쪽 중심이 다른 쪽 상자(+0.1 m, Clio 여유) 안) 또는 HOV-SG `Room.merge_objects`(점 1 % 가 10 cm 안). 연결 칸을 Khronos · Clio 처럼 0.10 m 로(기하는 4 cm 그대로).
- 안전장치: voxblox++ · MaskClustering 의 같은 장면 동시 검출 금지 짝(cannot-link). 한 장면에서 두 검출로 따로 보인 두 의자는 늘 따로 남으므로 위 느슨한 규칙을 써도 나란한 의자가 지켜진다.
- 근본: 지도 어긋남 자체는 4 장(위치 추적). Hydra 는 루프 클로저 뒤 전체 물체 병합을 다시 돈다 — 우리 다시 쌓기 뒤 `merge_pass` 와 같은 자리.

**(c) 물체가 2 m 까지 자람**
- 원인 후보: `typical` 에 없는 이름(dining table · bed · refrigerator 등)은 `too_big` 이 늘 `false`. 연결 겹침이 물체 전체 지지 칸 기준이라 큰 물체일수록 옆 검출을 잘 받음.
- 처방 순서: ① `typical` 을 COCO 실내 클래스 전부로(Clio 는 모든 물체에 8 m³ 상한) ② Khronos 처럼 지난 관측 칸과 대칭 IoU, 또는 OVIR-3D 처럼 지금 보이는 칸과 IoU ③ OVIR-3D 칸 지지율 0.2 거르기 ④ 병합 뒤 DBSCAN(eps 0.1, min 10) — MaskClustering 처럼 떨어진 덩어리는 나눠 새 물체로.

시작값(코드 출처 값, 우리 데이터에서는 아직 안 잼): 연결 칸 0.10 m · 대칭 IoU ≥ 0.4 · SigLIP2 ≥ 0.7 + 이름 문 / 병합 같은 이름 + 양방향 겹침 ≥ 0.3(또는 IoU ≥ 0.5) + 금지 짝 아님 / 중복 같은 이름 + 중심이 상대 상자(+0.1 m) 안 / DBSCAN eps 0.1 · min 10 / 칸 지지율 ≥ 0.2 / 물체 인정 관측 ≥ 3.

## 4. 카메라 전용 위치 추적 견고성(놓침 · 다중 지도)

기본값은 RTAB-Map [0.24.2 `Parameters.h`](https://raw.githubusercontent.com/introlab/rtabmap/0.24.2/corelib/include/rtabmap/core/Parameters.h)(0.21.4 와 같은 값), 동작은 같은 판 `Rtabmap.cpp` · `RtabmapThread.cpp` 에서 읽었다. matlabbe = RTAB-Map 저자.

### 4.1 우리 증상과 원인 후보

| 증상 | 원인 후보 | 근거 |
|---|---|---|
| 루프 클로저가 거부되거나 보정 0 | 루프를 넣은 뒤 그래프 최적화에서 어느 링크든 오차 / 표준편차 > `RGBD/OptimizeMaxError`(기본 3.0) 이면 그 회차 루프를 모두 버림. 손카메라는 위치 추적 표류가 공분산 추정보다 커서 맞는 루프가 버려짐. `RtabmapThread` 는 노드 사이 장면 중 **가장 큰** 공분산을 링크에 씀(`RtabmapThread.cpp` 524–531행), 우리 `slam/cpp/rtab.cc` 는 1 Hz 노드에서 그 장면 하나의 공분산(`info.reg.covariance`)만 `rtabmap.process` 에 넘김 | matlabbe: "odometry is drifting a lot more than the estimated covariance … I had to increase RGBD/OptimizeMaxError from 3 to 10" ([포럼: Tips for handheld devices](http://official-rtab-map-forum.206.s1.nabble.com/Tips-and-parameter-optimization-for-handheld-devices-td11532.html)), [rtabmap#387](https://github.com/introlab/rtabmap/issues/387) |
| 맡아 둔 지도가 이어진 뒤에도 "보정 0" | 끊긴 두 그래프를 잇는 첫 링크는 고리를 닫지 않아 새 지도를 옮겨 놓기만 함. 같은 지도 안 두 번째 루프부터 보정이 보임 | 그래프 최적화 구조에서 추론 **[미확인]** |
| 새 지도가 옛 지도에 다시 안 붙음 | 근접 검출(`RGBD/ProximityBySpace`)은 지금 이어진 그래프(`_optimizedPoses`)에서만 찾음(`Rtabmap.cpp` 5278행) → 끊긴 지도는 낱말 루프(베이즈) → `Vis/MinInliers` → `OptimizeMaxError` 를 모두 지나야 붙음. 0.24 에는 아직 안 이어진 세션에 낮은 문턱을 쓰는 `RGBD/AggressiveLoopThr`(기본 0.05) | [rtabmap_ros#1112](https://github.com/introlab/rtabmap_ros/issues/1112)(거부 경고 먼저 볼 것), `Parameters.h` 408행 |
| 움직이면 번짐 | D435 컬러는 롤링 셔터 · 시야 약 69°, 적외선은 전역 셔터 · 약 86–91° | [D435 사양](https://realsense.intel.com/wp-content/uploads/sites/63/D435x_SII_certificate.pdf), matlabbe: "Using IR cameras for visual odometry is recommended" · "strongly recommend to disable the IR emitter"([드론 스레드](http://official-rtab-map-forum.206.s1.nabble.com/implementing-rtabmap-drone-example-in-real-drone-td10688.html), [rtabmap#1418](https://github.com/introlab/rtabmap/issues/1418)) |
| 4 m 넘는 깊이 잡음 | 깊이 RMS ≈ z² × 부화소(0.08) / (fx × 기준선 50 mm): 1 m 4 mm, 2 m 17 mm, 3 m 38 mm, 4 m 67 mm, 5 m 104 mm(fx 383 가정) | Intel D4xx 튜닝 BKM 공식 |

### 4.2 위치 추적(odometry) 설정

| 파라미터 | 기본(0.24.2) | 추천 · 근거 |
|---|---|---|
| `Odom/Strategy` | 0(F2M) | 1(F2F) + `Vis/CorType=1`(광류)이 "가장 빠른 방식"(matlabbe, [rpi4 스레드](http://official-rtab-map-forum.206.s1.nabble.com/rpi4-and-rtabmap-td10939.html)). F2M 은 국소 묶음 조정으로 덜 표류([rtabmap#1418](https://github.com/introlab/rtabmap/issues/1418)) — 둘을 녹화로 비교 |
| `Vis/CorType` | 0 | 위치 추적 객체에만 1. 지도(`Rtabmap`) 쪽은 0 이어야 함([포럼](http://official-rtab-map-forum.206.s1.nabble.com/stereo-odometry-and-optical-flow-crash-tp4273p4275.html)) → 위치 추적 · 지도에 따로 ParametersMap. F2F 는 실패하면 추측 없이 · 특징 짝짓기로 한 번 더 함(`OdometryF2F.cpp` 137–172행) |
| `Odom/KeyFrameThr` | 0.3 | 0.6(matlabbe Jetson Nano 추천 `--Odom/Strategy 1 --Vis/CorType 1 --Odom/KeyFrameThr 0.6`, [포럼](http://official-rtab-map-forum.206.s1.nabble.com/need-help-to-integrate-RTAB-slam-with-intel-realsnse-d455-camera-through-jetson-nano-with-ROS2-foxy-tp11173p11181.html)). F2F 키프레임 = 맞은 점 ≤ KeyFrameThr × 기준 점 또는 ≤ `Odom/VisKeyFrameThr` |
| `OdomF2M/MaxSize` · `OdomF2M/BundleAdjustment` | 2000 · 빌드에 따라 1 | F2M 이면 1000 · 0(matlabbe [RPi3 예](http://official-rtab-map-forum.206.s1.nabble.com/RGB-D-SLAM-example-on-ROS-and-Raspberry-Pi-3-td1250.html), [rpi3.ini](http://official-rtab-map-forum.206.s1.nabble.com/file/n5254/rpi3.ini)) |
| `Vis/CorGuessWinSize` | 40 px | rpi3.ini 20. 빠른 회전이면 40–60 **[미확인]** |
| `Vis/CorFlowWinSize` · `Vis/CorFlowMaxLevel` | 16 · 3 | 빠른 움직임에 MaxLevel 5 를 쓴 사용자 예 **[미확인]** |
| `Odom/GuessMotion` | true | 유지(등속 추측) |
| `Odom/ResetCountdown` | 0 | 1: 놓친 다음 장면에 마지막 위치에서 큰 공분산으로 다시 시작 → 새 지도 번호 |
| `Odom/ImageDecimation` | 1 | 1 유지. 라즈베리파이 5 측정에서 4 배 줄이면 TUM 6 개 중 4 개에서 놓침, 장당 44.9 ms(4 배) · 75.5 ms(1 배)([arXiv 2611.16472](https://arxiv.org/html/2611.16472)) |
| `Vis/MinInliers` | 20 | 위치 추적과 루프 등록이 같은 값을 씀 |
| `Vis/MaxDepth` · `Kp/MaxDepth` | 0(무제한) | 4.0(위 깊이 잡음), PnP(`Vis/EstimationType=1`)는 먼 잡음 점에 강함 |
| `Vis/MaxFeatures` · `Kp/MaxFeatures` | 1000 · 500 | 우리 400 · 300. `Kp` 를 500 으로 되돌리면 낱말 루프 재현율 ↑ **[추론]** |
| `GFTT/MinDistance` · `GFTT/QualityLevel` | 7 · 0.001 | matlabbe 는 이 둘을 조정하라고만 함, 5 · 0.0005 시도 **[미확인]** |
| `Odom/FilteringStrategy` · `Odom/Holonomic` | 0 · true | 그대로(필터는 출력만 매끄럽게, Holonomic false 는 바퀴 로봇용) |

### 4.3 루프 클로저 · 다중 세션 설정

| 파라미터 | 기본 | 추천 · 근거 |
|---|---|---|
| `RGBD/OptimizeMaxError` | 3.0 | 8(5–10). matlabbe 손카메라 D435i 에 10, 확인용으로 0(끔). 대안: `Optimizer/Robust=true`(Vertigo) + `OptimizeMaxError=0`(둘은 함께 못 씀, [Robust Graph Optimization 위키](https://github.com/introlab/rtabmap/wiki/Robust-Graph-Optimization)) |
| `RGBD/OptimizeMaxErrorRepairRadius` | 0 | 0.24 새 값: 같은 옛 링크 때문에 루프가 연달아 거부되면 그 옛 링크를 지움 |
| `RGBD/AggressiveLoopThr` | 0.05 | 유지(아직 안 이어진 세션은 `Rtabmap/LoopThr` 0.11 대신 이 문턱, 1 이면 꺼짐) |
| `Rtabmap/StartNewMapOnLoopClosure` | false | true 면 새 세션 노드는 옛 지도와 전역 루프가 생길 때까지 지움(`Rtabmap.cpp` 4532행), 근접 검출도 그동안 끔 — "다시 붙을 때까지 안 쌓기"를 RTAB-Map 이 직접 함([rtabmap#387](https://github.com/introlab/rtabmap/issues/387)) |
| `RGBD/AngularSpeedUpdate` · `RGBD/LinearSpeedUpdate` | 0 · 0 | 넘으면 그 노드 · 전역 루프를 건너뜀(`Rtabmap.cpp` 약 1593행 `tooFastMovement`, `process` 에 속도 6 개 필요). 1.0 rad/s 근처 **[미확인]** |
| `Optimizer/GravitySigma` | 0.3(g2o · GTSAM 빌드) | IMU 없으면 0 |
| `Mem/STMSize` | 10 | 단기 기억 안 노드는 루프 후보 아님 |
| `RGBD/LocalRadius` · `RGBD/ProximityMaxGraphDepth` · `RGBD/ProximityAngle` | 10 m · 50 · 45° | 그대로 |
| `RGBD/LoopCovLimited` | false | 그대로(켜면 루프 링크를 더 약하게 만듦) |
| `Mem/BinDataKept` | true | 조정하는 동안 true 면 `rtabmap-reprocess --RGBD/OptimizeMaxError 10 in.db out.db` 로 오프라인 재처리(matlabbe 방법) |

새 지도: 위치 추적이 항등 위치 또는 공분산 ≥ 9999 를 내면 지도 번호가 오르고(`RtabmapThread.cpp` 507–521행), 옛 지도와의 루프가 받아들여지면 한 그래프로 합쳐진다([Multi-session 위키](https://github.com/introlab/rtabmap/wiki/Multi-session)).

### 4.4 ORB-SLAM3 Atlas(IMU 없이) — 비교

출처: [`Tracking.cc`](https://raw.githubusercontent.com/UZ-SLAMLab/ORB_SLAM3/master/src/Tracking.cc), [`LoopClosing.cc`](https://raw.githubusercontent.com/UZ-SLAMLab/ORB_SLAM3/master/src/LoopClosing.cc), [`KeyFrameDatabase.cc`](https://raw.githubusercontent.com/UZ-SLAMLab/ORB_SLAM3/master/src/KeyFrameDatabase.cc), [논문](https://arxiv.org/abs/2007.11898). 라이선스 GPL-3.0.
- 놓침: 지도 키프레임 > 10 이면 RECENTLY_LOST 로 3.0 초 동안 `Relocalization()`, 그 뒤 LOST → 키프레임 < 10 이면 지도 리셋, 아니면 `CreateMapInAtlas()` 새 지도.
- 재위치: 후보는 **지금 지도 안**만(`DetectRelocalizationCandidates(&frame, mpAtlas->GetCurrentMap())`). BoW 짝 < 15 이면 건너뜀, MLPnP 맞은 점 < 10 거절, 10–49 투영 탐색 더, ≥ 50 성공. 뒤이은 국소 지도 추적 맞은 점 50(최근 재위치) · 30.
- 지도 합치기: 지금 지도 키프레임 ≥ 12 부터, `DetectCommonRegionsFromBoW`(BoW 짝 20 · BoW 맞은 점 15 · Sim3 맞은 점 20 · 투영 짝 50 · 최적화 뒤 투영 80) + 공시 키프레임 3 개 검증, 연속 3 번 일치(`mnMergeNumCoincidences >= 3`) 해야 `MergeLocal()`.
- 약점: 놓친 뒤 새 지도가 12 키프레임 + 3 번 검증 + 투영 80 짝까지 가야 해서 번짐 · 무늬 적은 곳에서는 잘 안 붙음. 라즈베리파이 5 측정에서도 두 번째 지도가 생긴 뒤 합쳐지지 않음([arXiv 2611.16472](https://arxiv.org/html/2611.16472)). 우리 `slam/orb3` 브랜치 결과와 같은 방향.

### 4.5 가벼운 견고성 방법

- 적외선 왼쪽 + 깊이로 위치 추적, 방사기 끔(matlabbe 가장 강한 추천). 위치 추적은 적외선, 지도 · 물체는 컬러 + 정렬 깊이에 그 위치를 붙여 `Rtabmap::process`([포럼 td11532](http://official-rtab-map-forum.206.s1.nabble.com/Tips-and-parameter-optimization-for-handheld-devices-td11532.html)). 방사기 켜고 끄기 번갈기는 짝 · 지연 문제 보고([librealsense#1299](https://github.com/IntelRealSense/librealsense/issues/1299)).
- 번진 장면 거르기: 줄인 회색 영상 라플라시안 분산 < 0.5 × 이동 중앙값이면 위치 추적에서 건너뛰고 등속 추측으로 이음([pyimagesearch 방법](https://pyimagesearch.com/2015/09/07/blur-detection-with-opencv/)) **[RTAB-Map 내장 아님]**.
- 노출: 짧게 고정 · 감도 올림(지금 `--exposure 8 --gain 110` 선택지와 같은 방향).

## 5. 뷰어 · UI

지금 뷰어(`viewer/sgview/assets/index.html`)에 있는 것: 점 지도(EDL), 물체 이름표(큰 것 10 개), 물체 상자(설정, 기본 끔), 층 → 방 → 물체 층과 물체로 내리는 선, 방 색(`roomHex`), 검색 초록 윤곽 · 왼쪽 목록, 물체 카드, 손카메라 원뿔(초록 · 주황 · 빨강), 바닥 길, Top · Demo, 천장 숨김.

| 아이디어 | 출처 | 왜 시연에 좋나 | three.js 품 |
|---|---|---|---|
| 방 바닥을 반투명으로 채우고 방 이름을 바닥에 | Hydra-ROS `footprint_plugin.cpp` · `partitions.boundaries`, [HOV-SG 프로젝트 페이지](https://hovsg.github.io) 위에서 본 방 | Top 보기가 평면도로 읽힘 | M(`ShapeGeometry` + 투명 재질) |
| 물체 상자 · 노드 · 선을 그 방 색으로(부모 색 물려받기) | Hydra `ParentColorAdapter`(`hydra_visualizer/src/adapters/graph_color.cpp`) | 물체가 어느 방인지 색만으로 앎 | S |
| 검색 닮음 색(turbo) 전체 칠하기 + 1 위 강조 | [ConceptGraphs](https://github.com/concept-graphs/concept-graphs) `color_by_clip_sim`, [OpenScene](https://pengsongyou.github.io/openscene)(노랑 높음 · 파랑 낮음 · 가장 낮은 것은 원래 색) | SigLIP2 검색이 "얼마나 닮았나"로 보임 | S(물체마다 색), M(점마다) |
| 색 모드 버튼: RGB / 물체별 / 클래스별 / 닮음 / 방별 | ConceptGraphs 키(R · I · C · F) | "보는 것"과 "이해한 것"을 한 번에 바꿔 보임 | S |
| 검색 맞으면 다른 방은 20 % 로 흐리게 → 층 → 방 → 물체 길 깜빡 → 카메라 이동 | HOV-SG `application/visualize_query_graph.py` | 층 구조가 검색에 쓰인다는 것을 보여 줌 | M |
| 옮겨진 물체: 처음 자리 흐린 상자 + 지금 상자 + 선 | Khronos `khronos_object_plugin.cpp` | 바뀌는 장면을 기억하는 지도 | S(`first_pos` 있음) |
| 이름표 `이름 ×본 횟수`, 관계 선 위 "on · near", 한 번만 본 관계는 숨김 | ConceptGraphs ali-dev `optional_rerun_wrapper.py` | 확신도를 쉬운 말로 | S |
| 사진 카드 ↔ 3D 물체 서로 강조, 왼쪽 목록을 층 › 방 › 물체로 묶음 | Rerun 선택 연동, [3D-Mem](https://github.com/UMass-Embodied-AGI/3D-Mem) | 목록과 지도가 한 몸으로 읽힘 | S |
| 손카메라 원뿔 안에 지금 장면 사진, 물체 카드에서 "찍은 자리로 가기" | Rerun `Pinhole` + `Image`, [Viser](https://arxiv.org/abs/2507.22885) | 사진과 3D 자리를 바로 잇기 | M |
| 지도 쌓이는 과정 시간 막대 | BBQ `visualize/show_construction.py` | 짧은 이야기로 시연 | M |
| 다중 지도(맡아 둔 지도 · 이어진 지도)를 지도 번호별 한 색으로 | [RTAB-Map 다중 세션 튜토리얼](https://github.com/introlab/rtabmap/wiki/Multi-Session-Mapping-with-RTAB-Map-Tango) 세션별 색 점 지도 | 어디서 놓쳤고 어디서 다시 이어졌나를 보여 줌 | M(점 노드에 지도 번호 필요) |

공통 시각 규칙(ConceptGraphs · HOV-SG · Clio · Hydra 결과 그림): 흰 배경 위 천장 없는 인형집 시점(위에서 비스듬히), 층 구조 노드는 지도 위에 띄우고 가는 선으로 지도 속 물체에 내림, 층 → 방 → 물체 단계마다 다른 색, 방 이름은 색 알약 · 그 방 물체는 같은 색, 물체는 3D 상자(선) 또는 물체별 단색, 질의 결과는 밝은 초록 한 가지로 강조, 길은 바닥 위 색 선. 글자 이름표를 다 띄우면(Clio RViz 화면) 겹쳐서 읽을 수 없어 시연 그림은 몇 개만 고른 큰 알약 이름표를 쓴다.
