// 원본 RTAB-Map 0.24.2(introlab, BSD-3-Clause)를 C 함수로 감싼 것. Rust(slam::rtab)가 장면마다 부른다.
// 처리 순서는 RTAB-Map 의 rtabmap-rgbd_dataset 도구와 같다: 위치 추적(Odometry) 매 장 + 지도 갱신(Rtabmap::process) DetectionRate 마다.
// 놓쳤을 때 같은 지도에서 다시 잡기 · 새 지도 · 믿는 지도와 이어질 때까지 맡아 두기 · 그래프 블록은 옛 C++ 연결 프로그램(rtab_bridge)과 같다.
// IMU(있으면): 표본마다 원본 IMUFilter(상보 필터)로 자세를 만들어 Odometry 에 넣는다 → 첫 장면 자세 = 중력 수평, 장면 사이 회전 추측 = IMU.
// 지도 노드에도 그 시각의 IMU 를 붙여 그래프 최적화가 중력 방향을 지킨다.
// 위치는 모두 3×4 행 우선(OpenCV 카메라 → 지도).
#include <rtabmap/core/CameraModel.h>
#include <rtabmap/core/IMU.h>
#include <rtabmap/core/IMUFilter.h>
#include <rtabmap/core/Memory.h>
#include <rtabmap/core/Odometry.h>
#include <rtabmap/core/OdometryEvent.h>
#include <rtabmap/core/OdometryInfo.h>
#include <rtabmap/core/Parameters.h>
#include <rtabmap/core/RegistrationIcp.h>
#include <rtabmap/core/RegistrationVis.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/core/util3d.h>
#include <rtabmap/core/util3d_filtering.h>
#include <rtabmap/utilite/UConversion.h>
#include <rtabmap/utilite/ULogger.h>
#include <opencv2/imgproc.hpp>
#include <Eigen/Eigenvalues>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <deque>
#include <exception>
#include <map>
#include <memory>
#include <vector>

using namespace rtabmap;
using clk = std::chrono::steady_clock;

// Rtabmap::_mapCorrection(비공개)을 쓰는 손잡이. 증분 지도에서 triggerNewMap 은 지도 보정을 그대로 두어 새 지도 첫 노드가
// 옛 보정 × 위치 추적 위치에 놓이고, 새 지도 안에서 첫 최적화 때 뿌리 노드가 위치 추적 위치로 돌아가며 지도 전체가 옛 보정만큼 튐.
// 위치 추적을 지도 좌표에서 다시 시작하므로 새 지도의 보정은 단위 행렬이어야 함(명시적 인스턴스화는 접근 제한을 받지 않음)
struct MapCorrTag { using type = Transform Rtabmap::*; friend type member(MapCorrTag); };
template <typename Tag, typename Tag::type M> struct Expose { friend typename Tag::type member(Tag) { return M; } };
template struct Expose<MapCorrTag, &Rtabmap::_mapCorrection>;

// 장면 플래그(slam::stream 과 같은 값)
static const uint32_t kLost = 1, kNewMap = 2, kMapCorrected = 4, kHeld = 8, kGravity = 64;

// 깊이 다리 점구름: 화소 간격 · 칸(m)
static int g_br_dec = 4;
static float g_br_vox = 0.05f;
static int g_br_pts = 1500;

// Rust slam::rtab::Out 과 같은 배치
struct RtabOut {
    uint32_t flags, map_id, anchor;
    int32_t loop, features, inliers;
    double T[12];
    double odom_ms, slam_ms;
};

static double ms_since(clk::time_point a) { return std::chrono::duration<double, std::milli>(clk::now() - a).count(); }
static double thread_cpu_ms() {
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return ts.tv_sec * 1e3 + ts.tv_nsec * 1e-6;
}

struct Ref {
    Signature sig;
    Transform pose;  // 위치 추적 좌표
    double t;
};

struct Node {
    uint32_t id, held;
    double T[12];
};

// 되돌린 루프 하나가 말하는 지도 보정 바뀜 X = C1·C0⁻¹(same = 같은 조각 안 루프, 아니면 맡은 조각 → 믿는 지도)
struct JoinHyp {
    double t;
    bool same;
    Transform X;
    float inl;
};

// 깊이 다리: 위치 추적을 놓친 동안 깊이 점구름 ICP(점-면)로 놓치기 직전 장면부터 위치를 이어 감(위치 추적 좌표)
struct Bridge {
    bool on = false, ok = false;  // on = 이어 가는 중, ok = 지금까지 모든 단계가 믿을 만함
    LaserScan key;                // 기준 장면 점구름(몸체 축)과 그 위치
    Transform key_pose, pose, vel;  // pose = 마지막으로 이은 위치, vel = 장면당 움직임(등속 추측)
    double t0 = -1, t_last = -1;  // 마지막 믿는 장면 시각, 마지막으로 이은 장면 시각
    int steps = 0, keys = 0;
    float inl_min = 1, rot_min = 1e9f, cplx_min = 1;
    std::string why;              // 믿지 못하게 된 까닭
};

struct Rtab {
    ParametersMap params;
    std::unique_ptr<Odometry> odom;
    std::unique_ptr<RegistrationVis> reloc;
    std::unique_ptr<RegistrationIcp> icp;
    Rtabmap rtabmap;
    bool intermediate = false;
    float detection_rate = 1.f;
    double reloc_wait = 1.0;  // 놓친 뒤 이 시간(초) 동안은 같은 지도에서 다시 잡기만 시도(맡아 둔 지도에서도 이만큼 기다린 뒤 새 지도)
    double gap_join = 2.0;    // 맡은 지도를 루프 하나로 믿는 지도에 붙이는 것은 마지막 믿는 장면에서 이 시간(초) 안에 새 지도를 연 것만(오래 놓치면 그동안 돈 각도를 몰라 임시 위치가 틀림)
    // 맞은 점 join_inl_lo 개 · join_n_lo 개 합의로 맡은 조각을 붙이는 것은 이 시간(초) 안에 놓친 조각만(보드 실시간 놓침은 1.3–2.7 초.
    // 트롤리 196 초 놓친 조각이 맞은 점 183 인 반복 구조 루프 6 개로 틀리게 붙어 가짜 지도 9.1 %)
    double gap_agree = 3.0;
    // 여러 루프가 같은 옮김을 말하면 받음(옮김 크기 · 놓친 시간과 상관없이, 같은 조각 안 루프 · 맡은 조각 붙이기 각각): join_win 초 안에 맞은 점 join_inl 개 넘는
    // 루프가 연이어 join_n 개, 지금 위치에서 서로 join_m m · join_deg° 안. 반복 구조(트롤리 선반)의 틀린 루프도 서로 맞지만 맞은 점이 적음(트롤리 되돌린 루프 최대 232, 실시간 진짜 297–587).
    // 맞은 점이 join_inl_lo 개 넘는 루프는 연이어 join_n_lo 개 같으면 받음(보드 실시간: 바닥을 보다 놓친 조각이 맞은 점 230–244 인 루프 15 개가 0.42 m · 51.8° 로 같은 옮김을 말했으나 되돌려 노란색으로 남음)
    double join_win = 30.0, join_m = 0.2, join_deg = 5.0;
    float join_inl = 250.f, join_inl_lo = 180.f;
    int join_n = 3, join_n_lo = 6;
    // 깊이 확인: 다른 조각을 잇는 루프(맡은 조각 붙이기 · 맡은 조각끼리) · 같은 조각 안에서 지금 위치를 0.1 m · 5° 넘게 옮기는 루프는, 두 노드 깊이 점구름을 루프 옮김에서 시작해
    // ICP 로 맞춘 결과가 루프 옮김과 geo_m · geo_deg 안이고 ICP 맞은 비율이 geo_inl 넘을 때만 받음(확인 못 하면 받지 않음).
    // demo1205(손으로 흔든 책상, 4 번씩 재생): 확인 없이 2 번이 이중 지도(다시 본 쌍 24–29 % 가 20 cm 넘게 어긋남), 확인하면 4 번 모두 0 %.
    // 맡은 조각끼리도 확인 없이 받으면 0.4 m · 17° 어긋난 루프가 들어가 나중에 붙을 때 지도를 끌어감(ir_off2). 트롤리 · 강의실 녹화는 결과 같음(docs/pose_issues.md "깊이로 루프 확인")
    double geo_m = 0.05, geo_deg = 3.0;
    float geo_inl = 0.4f;
    // 깊이 다리 한 단계가 이 속도(m/s · °/s)를 넘게 옮기면 잘못 맞춘 것으로 보고 잇지 않음
    double br_v = 1.5, br_w = 180.0;
    double gap_wait = 0.3;    // 장면 사이가 이 시간(초)을 넘게 빈 뒤(녹화 빈틈) 놓치면 기다리지 않고 바로 새 지도(지도 전체 루프 클로저로 찾음)
    double max_speed = 5.0;   // 장면 사이 위치가 이 속도(m/s)를 넘게 옮겨지면 잘못 맞춘 것으로 보고 놓침 처리(손에 든 카메라)
    // 깊이 다리: br_max 초 안에 위치 추적이 다시 시작하고, 모든 단계에서 ICP 맞은 비율 ≥ br_inl · 방향(위 축 회전) 정보 ≥ br_rot(m², 점당) · 구조 복잡도 ≥ br_cplx 이면 그 위치에서 같은 지도로 이어 감.
    // 정보 행렬 고윳값이 br_weak_rot(회전, m²) · br_weak_t(이동, 합 1 비율)보다 작은 축은 추측에 묶음. 추측 = 회전 등속 · 이동은 등속 × br_tv(0 = 멈춤:
    // 놓치기 직전 흔들린 장면의 이동 속도가 틀려 등속이면 1.1 초 다리 이동 오차 0.64 m, 멈춤이면 0.26 m)
    double br_max = 3.0;
    // br_cplx: 트롤리 복도(한 방향 벽뿐)에서 복잡도 0.007–0.010 인 다리는 이동을 0.57 m 틀림, 0.047 은 0.27 m, 실시간 방 0.30–0.73
    float br_inl = 0.3f, br_rot = 0.02f, br_cplx = 0.03f;
    float br_weak_rot = 0.02f, br_weak_t = 0.1f, br_tv = 0.f;
    const Transform optical = CameraModel::opticalRotation();
    // 아래는 리셋 때 처음으로
    std::deque<Ref> refs;
    size_t ref_next = 0;
    double lost_since = -1, good_t0 = -1, good_t1 = -1, prev_stamp = 0, last_t = -1, held_gap = 0, t_first = -1;  // t_first: 첫 장면 시각(로그의 초)
    bool restart = false, fresh = true, anchored = true, lost_gap = false;
    int good_id = -1, held_last = -1;
    Transform prev_pose;  // 직전에 믿은 위치 추적 위치와 시각(속도 검사)
    double prev_t = -1;
    // 깊이 다리: 마지막으로 위치가 나온 장면의 깊이 · 위치 · 장면당 움직임
    cv::Mat good_depth;
    Transform good_pose, good_vel;
    std::deque<std::pair<double, Transform>> good_hist;  // 최근 0.6 초 위치(등속 추측)
    double good_t = -1;
    Bridge br;
    bool br_reset = false;  // 놓친 뒤 위치 추적을 이은 위치에서(지도 보정 없이) 다시 시작해 둠
    long n_br = 0, n_br_join = 0, n_br_step = 0;
    double br_ms = 0, br_ms_max = 0, br_cpu = 0, br_cpu_max = 0;  // 깊이 다리 한 장면 시간(벽시계 · 이 스레드 CPU)
    long n_fast = 0;
    uint32_t map_id = 0;
    Transform prev_corr = Transform::getIdentity();
    cv::Mat cov_acc;  // 지난 노드 뒤 가장 큰 위치 추적 공분산
    std::map<int, Transform> sent_nodes;  // 보낸 노드 위치(지도 몸체 축)
    std::map<int, long> held_nodes;       // 맡아 둔 노드 id → 그 노드를 기준으로 맡긴 장면 수
    std::deque<JoinHyp> hyps;             // 맡은 조각 → 믿는 지도 가설(맡은 좌표가 지도 보정으로 바뀌면 같이 옮김)
    std::map<int, std::pair<double, double>> br_nodes;  // 깊이 다리 뒤 첫 노드 id → 다리 불확실성(m, °): 루프 문턱이 그만큼 더 받아 줌
    std::map<int, LaserScan> node_scans;  // 지도 노드 id → 깊이 점구름(몸체 축, depth_scan): 루프를 깊이로 확인
    std::pair<double, double> br_sig{0, 0};
    bool br_sig_pending = false;
    std::vector<Node> upd;                // 이번 장면의 그래프 블록(새로 생기거나 움직인 노드)
    // IMU(rtab_set_imu 뒤): 상보 필터 · 몸체 → IMU · 지도 노드에 붙일 최근 표본
    std::unique_ptr<IMUFilter> imu_filter;
    Transform imu_local;
    Transform imu_off;  // 위치 추적 방향 × IMU 몸체 방향⁻¹(믿는 장면마다 갱신): 놓친 뒤 다시 시작할 때 방향을 IMU 로 이어 받음
    std::deque<std::pair<double, IMU>> imu_recent;
    long n_imu = 0;
    // 10 초 통계 창
    struct Win {
        double t0 = -1, odom = 0, odom_max = 0, slam = 0, slam_max = 0;
        long n = 0, n_slam = 0, feat = 0, inl = 0, lost = 0;
    } win;
    long n_reloc_try = 0;
    long n = 0, n_lost = 0, n_newmap = 0, n_loop = 0, n_corr = 0, n_reloc = 0, n_held = 0, n_joined = 0, n_gated = 0;

    void clear() {
        odom->reset();
        rtabmap.resetMemory();
        refs.clear();
        ref_next = 0;
        lost_since = good_t0 = good_t1 = last_t = -1;
        prev_stamp = 0;
        restart = lost_gap = false;
        fresh = anchored = true;
        good_id = held_last = -1;
        map_id = 0;
        prev_corr = Transform::getIdentity();
        cov_acc = cv::Mat();
        prev_pose = Transform();
        prev_t = -1;
        good_depth = cv::Mat();
        good_pose = good_vel = Transform();
        good_hist.clear();
        good_t = -1;
        br = Bridge();
        br_reset = false;
        sent_nodes.clear();
        hyps.clear();
        br_nodes.clear();
        node_scans.clear();
        br_sig_pending = false;
        held_nodes.clear();
        upd.clear();
    }
};

static void put34(const Transform& T, double* o) {
    const float* d = T.data();
    for (int i = 0; i < 12; ++i) o[i] = d[i];
}

extern "C" {

// ini([Core]) ← 덮어쓰기(이름 · 값 n 쌍)로 만든다. 실패하면 NULL
void* rtab_new(const char* ini, int n, const char* const* keys, const char* const* vals) {
    try {
        ULogger::setType(ULogger::kTypeConsole);
        ULogger::setLevel(ULogger::kWarning);
        auto* r = new Rtab;
        if (ini && *ini) Parameters::readINI(ini, r->params);
        for (int i = 0; i < n; ++i) {
            if (Parameters::getDefaultParameters().count(keys[i]) == 0) {
                std::fprintf(stderr, "rtab: 원본 RTAB-Map 에 없는 파라미터 건너뜀: %s\n", keys[i]);
                continue;
            }
            r->params[keys[i]] = vals[i];
        }
        r->intermediate = Parameters::defaultRtabmapCreateIntermediateNodes();
        r->detection_rate = Parameters::defaultRtabmapDetectionRate();
        Parameters::parse(r->params, Parameters::kRtabmapCreateIntermediateNodes(), r->intermediate);
        Parameters::parse(r->params, Parameters::kRtabmapDetectionRate(), r->detection_rate);
        r->params.erase(Parameters::kRtabmapPublishRAMUsage());
        std::fprintf(stderr, "slam: 원본 RTAB-Map %s, 설정 %s, 바꾼 파라미터 %zu 개:", RTABMAP_VERSION, ini && *ini ? ini : "(기본값)", r->params.size());
        for (auto& kv : r->params) std::fprintf(stderr, " %s=%s", kv.first.c_str(), kv.second.c_str());
        std::fprintf(stderr, "\n");
        int mi = Parameters::defaultVisMinInliers();
        Parameters::parse(r->params, Parameters::kVisMinInliers(), mi);
        // 놓쳤을 때 다시 잡기는 아래에서 직접 한다: 위치 추적이 혼자 '마지막 위치'에서 다시 시작하지 않게 함.
        // 위치 추적만 맞은 점 15 개면 받음(장면 사이는 추측 위치로 좁혀 맞춰 틀린 짝이 적음). 루프 클로저는 Vis/MinInliers(기본 20), 다시 잡기는 25 이상
        ParametersMap op = r->params;
        op[Parameters::kOdomResetCountdown()] = "0";
        op[Parameters::kVisMinInliers()] = std::to_string(std::min(mi, 15));
        r->odom.reset(Odometry::create(op));
        // 다시 잡기: 놓치기 전의 장면(기준 장면)과 지금 장면의 특징점을 직접 맞춰 위치를 구함
        ParametersMap rp = r->params;
        rp[Parameters::kVisMinInliers()] = std::to_string(std::max(mi, 25));
        r->reloc.reset(new RegistrationVis(rp));
        // 깊이 다리 ICP: 점-면(PCL), 점구름은 depth_scan 이 5 cm 칸 · 법선까지 만들어 둠. 구조가 모자란 방향(복도 · 벽 하나)은 이동을 추측(등속)에 묶음
        ParametersMap ip;
        ip[Parameters::kIcpStrategy()] = "0";
        ip[Parameters::kIcpPointToPlane()] = "true";
        ip[Parameters::kIcpVoxelSize()] = "0";
        ip[Parameters::kIcpMaxCorrespondenceDistance()] = "0.15";
        // 고친 양 한계는 약한 축을 추측에 묶은 뒤 bridge_step 이 봄(벽 하나에서는 ICP 가 벽을 따라 미끄러져 묶기 전 값이 큼)
        ip[Parameters::kIcpMaxTranslation()] = "0";
        ip[Parameters::kIcpMaxRotation()] = "0";
        ip[Parameters::kIcpIterations()] = "15";
        ip[Parameters::kIcpEpsilon()] = "0.0001";
        ip[Parameters::kIcpCorrespondenceRatio()] = "0.2";
        ip[Parameters::kIcpPointToPlaneMinComplexity()] = "0";
        ip[Parameters::kIcpReciprocalCorrespondences()] = "false";
        r->icp.reset(new RegistrationIcp(ip));
        r->rtabmap.init(r->params, "");
        return r;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "rtab_new: %s\n", e.what());
        return nullptr;
    }
}

// IMU 상보 필터가 본 몸체 방향(필터 세계 좌표, 회전만)
static Transform imu_body(Rtab& r) {
    double qx, qy, qz, qw;
    r.imu_filter->getOrientation(qx, qy, qz, qw);
    return (Transform(0, 0, 0, (float)qx, (float)qy, (float)qz, (float)qw) * r.imu_local.inverse()).rotation();
}

// 놓친 뒤 새 지도를 여는 위치: 놓치기 전 위치 + (IMU 가 있으면) 놓친 동안 돈 만큼 돌린 방향. IMU 가 없으면 놓치기 전 방향 그대로
static Transform restart_pose(Rtab& r) {
    Transform p = r.odom->getPose();
    if (!r.imu_filter || r.n_imu == 0 || r.imu_off.isNull()) return p;
    const Transform R = r.imu_off * imu_body(r);
    const Transform d = p.rotation().inverse() * R;
    const double ang = std::acos(std::clamp((d.r11() + d.r22() + d.r33() - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / M_PI;
    std::fprintf(stderr, "slam: 놓친 동안 IMU 로 %.0f° 돎 → 그 방향으로 다시 시작\n", ang);
    return Transform(R.r11(), R.r12(), R.r13(), p.x(), R.r21(), R.r22(), R.r23(), p.y(), R.r31(), R.r32(), R.r33(), p.z());
}

static double rot_deg(const Transform& d) { return std::acos(std::clamp((d.r11() + d.r22() + d.r33() - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / M_PI; }

// 위치 추적을 p(위치 추적 좌표)에서 다시 시작. 다시 시작한 첫 장면이 새 지도를 열고 새 지도의 지도 보정은 단위 행렬로 시작하므로
// 지금 지도 보정 C 를 곱한 지도 좌표에서 시작해야 보내는 위치가 이어진다(C 를 빼면 새 지도가 C 만큼 어긋나 쌓임)
static void restart_odom(Rtab& r, const Transform& p) {
    Transform C = r.rtabmap.getMapCorrection();
    if (C.isNull()) C = Transform::getIdentity();
    if (C.getNorm() > 0.01f || rot_deg(C) > 0.5) std::fprintf(stderr, "slam: 지도 보정 %.2f m · %.1f° 를 넣어 지도 좌표에서 다시 시작\n", C.getNorm(), rot_deg(C));
    r.odom->reset(C * p);
    // 위치 추적 좌표가 C 만큼 바뀜: 그 좌표로 적어 둔 기준 장면 · IMU 방향도 옮김
    for (auto& ref : r.refs) ref.pose = C * ref.pose;
    if (!r.imu_off.isNull()) r.imu_off = C.rotation() * r.imu_off;
    r.prev_pose = Transform();  // 속도 검사가 이 옮김을 튄 것으로 보지 않게
    // 새 지도로 가므로 깊이 다리는 여기서 끝(다리는 같은 위치 추적 좌표 안에서만 이음)
    r.good_depth = cv::Mat();
    r.good_hist.clear();
    r.br.on = r.br_reset = false;
}

// 깊이 사진 → 몸체 축 점구름(g_br_dec 화소 간격, 0.3–4 m, g_br_vox 칸, 이웃 10 점 법선)
static LaserScan depth_scan(const cv::Mat& depth, const CameraModel& model) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr c = util3d::cloudFromDepth(depth, model, g_br_dec, 4.0f, 0.3f);
    LaserScan s = util3d::commonFiltering(util3d::laserScanFromPointCloud(*c, model.localTransform()), 1, 0, 0, g_br_vox, 10);
    // ICP 시간이 점 수에 비례: g_br_pts 개 넘으면 고르게 솎음
    if (g_br_pts > 0 && s.size() > g_br_pts) {
        const int k = (s.size() + g_br_pts - 1) / g_br_pts;
        cv::Mat d(1, (s.size() + k - 1) / k, s.data().type());
        for (int i = 0; i < d.cols; ++i) s.data().col(i * k).copyTo(d.col(i));
        s = LaserScan(d, 0, 0, s.format(), s.localTransform());
    }
    return s;
}

// 점-면 ICP 정보 행렬(점구름 자기 좌표, 점당): 회전 블록에서 이동을 지운(Schur) 최소 고윳값(m²) = 회전이 얼마나 잡히는지.
// 이동 블록 고윳값(합 1): 하나가 0 에 가까우면 그 방향 이동은 추측에 묶임(벽 하나 + 바닥 = 벽을 따라가는 방향)
static float icp_rot_eig(const LaserScan& s, Eigen::Vector3d& tev, Eigen::Vector3d* rev = nullptr, Eigen::Vector3d* weak = nullptr, Eigen::Matrix3d* Sout = nullptr,
                         Eigen::Matrix3d* Tout = nullptr) {
    Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
    const int no = s.getNormalsOffset();
    long m = 0;
    for (int i = 0; no >= 0 && i < s.size(); ++i) {
        const float* p = s.data().ptr<float>(0, i);
        const Eigen::Vector3d x(p[0], p[1], p[2]), n(p[no], p[no + 1], p[no + 2]);
        if (!n.allFinite() || n.squaredNorm() < 0.5) continue;
        Eigen::Matrix<double, 6, 1> J;
        J << x.cross(n), n;
        H += J * J.transpose();
        ++m;
    }
    if (m < 10) {
        tev.setZero();
        if (rev) rev->setZero();
        if (weak) weak->setZero();
        if (Sout) Sout->setZero();
        if (Tout) Tout->setZero();
        return 0;
    }
    H /= (double)m;
    const Eigen::Matrix3d Htt = H.bottomRightCorner<3, 3>();
    tev = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(Htt).eigenvalues();
    const Eigen::Matrix3d S = H.topLeftCorner<3, 3>() - H.topRightCorner<3, 3>() * (Htt + 1e-3 * Eigen::Matrix3d::Identity()).inverse() * H.bottomLeftCorner<3, 3>();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(S);
    if (Sout) *Sout = S;
    if (Tout) *Tout = Htt;
    if (rev) *rev = es.eigenvalues();
    if (weak) *weak = es.eigenvectors().col(0);
    return (float)es.eigenvalues()(0);
}

// 놓친 장면 하나를 깊이로 잇기: 기준 장면 → 지금 장면 ICP(추측 = 등속). 믿지 못할 단계가 나오면 ok = false(그 뒤로는 계산 안 함)
static void bridge_step(Rtab& r, const cv::Mat& depth, const CameraModel& model, double t) {
    Bridge& b = r.br;
    if (!b.on || !b.ok) return;
    if (t - b.t0 > r.br_max) {
        b.ok = false;
        b.why = "놓침이 길어짐";
        return;
    }
    auto c = clk::now();
    const double cpu0 = thread_cpu_ms();
    LaserScan cur = depth_scan(depth, model);
    const double ms_scan = ms_since(c);
    SensorData from, to;
    from.setLaserScan(b.key);
    to.setLaserScan(cur);
    RegistrationInfo ri;
    // 추측: 회전은 등속, 이동은 등속 × br_tv(0 = 멈춤)
    const Transform M(b.vel.r11(), b.vel.r12(), b.vel.r13(), b.vel.x() * r.br_tv, b.vel.r21(), b.vel.r22(), b.vel.r23(), b.vel.y() * r.br_tv, b.vel.r31(),
                      b.vel.r32(), b.vel.r33(), b.vel.z() * r.br_tv);
    const Transform G = b.key_pose.inverse() * b.pose * M;
    Transform T = r.icp->computeTransformation(from, to, G, &ri);
    const double ms_icp = ms_since(c) - ms_scan;
    Eigen::Vector3d tev, rev, weak;
    Eigen::Matrix3d S, Htt;
    icp_rot_eig(cur, tev, &rev, &weak, &S, &Htt);
    // 위(위치 추적 좌표 z, 첫 장면이 수평이라 봄) 축 회전 = 방향(yaw) 이 얼마나 잡히는지
    const Transform Rb = b.pose.rotation().inverse();
    const Eigen::Vector3d up(Rb.r13(), Rb.r23(), Rb.r33());
    const float rot = (float)(up.transpose() * S * up);
    // 구조가 모자란 방향(정보 행렬 고윳값이 작은 회전 · 이동 축)은 ICP 가 고친 만큼을 버리고 추측에 묶음(벽 하나: 벽 따라 이동 · 벽 법선 축 회전)
    int n_weak = 0;
    if (!T.isNull()) {
        const Eigen::Affine3d Cm = (G.inverse() * T).toEigen3d();
        Eigen::Vector3d w = Eigen::AngleAxisd(Cm.rotation()).axis() * Eigen::AngleAxisd(Cm.rotation()).angle(), tr = Cm.translation();
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(S), et(Htt);
        for (int i = 0; i < 3; ++i) {
            if (es.eigenvalues()(i) < r.br_weak_rot) w -= w.dot(es.eigenvectors().col(i)) * es.eigenvectors().col(i), ++n_weak;
            if (et.eigenvalues()(i) < r.br_weak_t) tr -= tr.dot(et.eigenvectors().col(i)) * et.eigenvectors().col(i), n_weak += 10;
        }
        Eigen::Isometry3d C2 = Eigen::Isometry3d::Identity();
        if (w.norm() > 1e-9) C2.linear() = Eigen::AngleAxisd(w.norm(), w.normalized()).toRotationMatrix();
        C2.translation() = tr;
        T = G * Transform::fromEigen3d(C2);
        if (tr.norm() > 0.3 || w.norm() > 20 * M_PI / 180) {
            ri.rejectedMsg = uFormat("추측에서 고친 양이 큼(%.2f m · %.1f°)", tr.norm(), w.norm() * 180 / M_PI);
            T = Transform();
        }
    }
    if (T.isNull()) {
        b.ok = false;
        b.why = "ICP 실패: " + ri.rejectedMsg;
    } else {
        const Transform p = b.key_pose * T;
        const Transform step = b.pose.inverse() * p;
        const double dt = std::max(t - b.t_last, 1.0 / 15);
        b.t_last = t;
        b.vel = step;  // 장면 간격이 고르다고 봄
        b.pose = p;
        ++b.steps;
        b.inl_min = std::min(b.inl_min, ri.icpInliersRatio);
        b.rot_min = std::min(b.rot_min, rot);
        b.cplx_min = std::min(b.cplx_min, ri.icpStructuralComplexity);
        if (step.getNorm() / dt > r.br_v || rot_deg(step) / dt > r.br_w)
            b.ok = false, b.why = uFormat("한 단계 움직임이 너무 빠름(%.2f m · %.1f° / %.2f 초)", step.getNorm(), rot_deg(step), dt);
        else if (ri.icpInliersRatio < r.br_inl) b.ok = false, b.why = "맞은 비율 모자람";
        else if (rot < r.br_rot) b.ok = false, b.why = "방향이 덜 잡힘";
        else if (ri.icpStructuralComplexity < r.br_cplx) b.ok = false, b.why = uFormat("구조가 모자람(복잡도 %.3f)", ri.icpStructuralComplexity);
        // 겹침이 줄거나 많이 돌았으면 지금 장면을 기준으로
        if (ri.icpInliersRatio < 0.7f || rot_deg(T) > 15) {
            b.key = cur;
            b.key_pose = p;
            ++b.keys;
        }
    }
    const double ms = ms_since(c);
    r.br_ms += ms;
    r.br_ms_max = std::max(r.br_ms_max, ms);
    const double cpu = thread_cpu_ms() - cpu0;
    r.br_cpu += cpu;
    r.br_cpu_max = std::max(r.br_cpu_max, cpu);
    ++r.n_br_step;
    float rpy[3];
    {
        float x, y, z;
        b.pose.getTranslationAndEulerAngles(x, y, z, rpy[0], rpy[1], rpy[2]);
        for (float& a : rpy) a *= 180 / M_PI;
    }
    if (r.n_br <= 3)
        std::fprintf(stderr, "slam: 깊이 다리 %.2f 초: 점 %d, 맞은 비율 %.2f, 복잡도 %.3f, 방향 정보 %.4f, 회전 고윳값 %.4f/%.4f/%.4f(약한 축 %.2f %.2f %.2f), 이동 고윳값 %.2f/%.2f/%.2f, 기준에서 %.2f m · %.1f°, 지금 %.2f %.2f %.2f m rpy %.1f %.1f %.1f°, 묶은 축 회전 %d · 이동 %d, %.1f ms(점구름 %.1f, ICP %.1f)%s%s\n",
                     t - b.t0, cur.size(), ri.icpInliersRatio, ri.icpStructuralComplexity, rot, rev(0), rev(1), rev(2), weak(0), weak(1), weak(2), tev(0), tev(1), tev(2),
                     T.isNull() ? 0.f : T.getNorm(), T.isNull() ? 0.0 : rot_deg(T), b.pose.x(), b.pose.y(), b.pose.z(), rpy[0], rpy[1], rpy[2], n_weak % 10, n_weak / 10, ms, ms_scan, ms_icp,
                     b.ok ? "" : " → 못 믿음: ", b.ok ? "" : b.why.c_str());
}

// IMU 켜기: r_ci = IMU → OpenCV 카메라 회전(3×3 행 우선, Kalibr T_cam_imu)
void rtab_set_imu(void* h, const double* m) {
    Rtab& r = *static_cast<Rtab*>(h);
    r.imu_local = r.optical * Transform(m[0], m[1], m[2], 0, m[3], m[4], m[5], 0, m[6], m[7], m[8], 0);
    r.imu_filter.reset(IMUFilter::create(IMUFilter::kComplementaryFilter, r.params));
    std::fprintf(stderr, "slam: IMU → 원본 Odometry(상보 필터 자세, 몸체 → IMU %s)\n", r.imu_local.prettyPrint().c_str());
}

// IMU 표본 하나(t = 카메라 시계 초, 자이로 rad/s, 가속도 m/s², IMU 축). 장면보다 먼저, 시각 순서대로
void rtab_imu(void* h, double t, double gx, double gy, double gz, double ax, double ay, double az) {
    Rtab& r = *static_cast<Rtab*>(h);
    try {
        r.imu_filter->update(gx, gy, gz, ax, ay, az, t);
        cv::Vec4d q;
        r.imu_filter->getOrientation(q[0], q[1], q[2], q[3]);
        const cv::Mat cov = cv::Mat::eye(3, 3, CV_64FC1) * 1e-4;
        IMU imu(q, cv::Mat(), cv::Vec3d(gx, gy, gz), cov, cv::Vec3d(ax, ay, az), cov, r.imu_local);
        SensorData d(imu, 0, t);
        r.odom->process(d);
        r.imu_recent.emplace_back(t, imu);
        if (r.imu_recent.size() > 64) r.imu_recent.pop_front();
        ++r.n_imu;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "rtab_imu: %s\n", e.what());
    }
}

// 위치 추적과 지도를 처음부터(뷰어 리셋)
void rtab_reset(void* h) { static_cast<Rtab*>(h)->clear(); }

// 지도가 작을 때 놓쳐 처음부터 다시 해야 하는가(부르는 쪽이 리셋 블록을 보내고 rtab_reset)
int rtab_need_restart(void* h) { return static_cast<Rtab*>(h)->restart ? 1 : 0; }

// 장면 하나: 컬러(3 채널, is_rgb 이면 RGB 아니면 BGR) · 깊이(mm u16, 컬러 격자) w×h. send = 이 장면을 받는 쪽에 보냄(맡긴 장면 수 셈)
// 돌려줌: 0 = 됨, -1 = 오류
int rtab_step(void* h, const uint8_t* color, int is_rgb, const uint16_t* depth_mm, int w, int hh, double fx, double fy, double cx, double cy, double t, int send,
              RtabOut* out) {
    Rtab& r = *static_cast<Rtab*>(h);
    try {
        r.upd.clear();
        cv::Mat bgr;
        cv::Mat c(hh, w, CV_8UC3, const_cast<uint8_t*>(color));
        if (is_rgb) cv::cvtColor(c, bgr, cv::COLOR_RGB2BGR);
        else bgr = c.clone();
        cv::Mat depth = cv::Mat(hh, w, CV_16UC1, const_cast<uint16_t*>(depth_mm)).clone();
        CameraModel model(fx, fy, cx, cy, r.optical, 0, bgr.size());
        SensorData data(bgr, depth, model, (int)r.n + 1, t);

        auto c1 = clk::now();
        OdometryInfo info;
        Transform pose = r.odom->process(data, &info);
        bool restarted = false, fast_reset = false;
        if (r.t_first < 0) r.t_first = t;
        const bool gap = r.last_t > 0 && t - r.last_t > r.gap_wait;
        r.last_t = t;
        // 흔들린 장면에서 잘못 맞추면 위치가 한 번에 멀리 옮겨진다: 손에 든 카메라로 낼 수 없는 속도면 놓친 것으로 보고 직전 위치에서 다시 시작
        if (!pose.isNull() && !info.lost && !r.prev_pose.isNull()) {
            const double d = pose.getDistance(r.prev_pose), v = d / std::clamp(t - r.prev_t, 1.0 / 15, 0.5);
            if (v > r.max_speed) {
                if (++r.n_fast <= 5) std::fprintf(stderr, "slam: 장면 %ld 위치가 한 번에 %.2f m(%.1f m/s) 옮겨짐 → 잘못 맞춘 것으로 보고 놓침 처리\n", r.n, d, v);
                if (!r.good_depth.empty() && t - r.good_t < 0.5) {
                    r.odom->reset(r.prev_pose);
                    fast_reset = true;
                } else
                    restart_odom(r, r.prev_pose);
                restarted = true;
                pose = Transform();
                info.lost = true;
            }
        }
        bool relocalized = false;
        if (pose.isNull() || info.lost) {
            pose = Transform();
            if (r.lost_since < 0) {
                r.lost_since = t;
                r.lost_gap = gap;
            }
            // 깊이 다리 시작: 마지막으로 위치가 나온 장면(0.5 초 안)을 기준으로
            if (!r.br.on && !r.good_depth.empty() && t - r.good_t < 0.5) {
                r.br = Bridge();
                r.br.on = r.br.ok = true;
                r.br.key = depth_scan(r.good_depth, model);
                r.br.key_pose = r.br.pose = r.good_pose;
                r.br.vel = r.good_vel.isNull() ? Transform::getIdentity() : r.good_vel;
                r.br.t0 = r.br.t_last = r.good_t;
                r.br_reset = false;
                ++r.n_br;
            }
            if (fast_reset && r.br.on) r.br_reset = true;
            bridge_step(r, depth, model, t);
            // 기준 장면을 최근 것부터 한 장면에 둘씩 돌아가며 맞춰 봄
            for (int k = 0; r.anchored && k < 2 && k < (int)r.refs.size(); ++k) {
                Ref& ref = r.refs[r.refs.size() - 1 - (r.ref_next++ % r.refs.size())];
                // 기준 장면과 같게 날 사진에서 특징을 새로 뽑음(data 에는 위치 추적이 줄인 사진에서 뽑은 특징이 붙어 있음)
                Signature cur(SensorData(bgr, depth, model, (int)r.n + 1, t));
                RegistrationInfo ri;
                Transform tr = r.reloc->computeTransformationMod(ref.sig, cur, Transform(), &ri);
                ++r.n_reloc_try;
                if (tr.isNull()) {
                    if (r.n_reloc_try <= 3) std::fprintf(stderr, "slam: 다시 잡기 실패(%.2f 초 전 장면): %s\n", t - ref.t, ri.rejectedMsg.c_str());
                    continue;
                }
                r.odom->reset(ref.pose * tr);
                OdometryInfo info2;
                pose = r.odom->process(data, &info2);
                if (pose.isNull()) {
                    if (r.n_reloc_try <= 3) std::fprintf(stderr, "slam: 다시 잡기는 맞았으나(맞은 점 %d) 위치 추적이 이어 받지 못함\n", ri.inliers);
                    continue;
                }
                info = info2;
                info.reg.covariance = ri.covariance;
                info.reg.inliers = ri.inliers;
                relocalized = true;
                ++r.n_reloc;
                std::fprintf(stderr, "slam: 장면 %ld 같은 지도에서 다시 잡음(%.2f 초 전 장면, 맞은 점 %d)\n", r.n, t - ref.t, ri.inliers);
                break;
            }
            // 기다려도 못 잡으면(빈틈 뒤면 바로) 마지막 위치에서 다시 시작 → 새 지도(이전 지도와 이어질 때까지 맡아 둠)
            if (!relocalized && !restarted && (r.lost_gap || t - r.lost_since > r.reloc_wait)) {
                // 믿는 지도가 3 초 몫도 안 되면 붙들 것이 없다: 처음부터 다시
                if (r.anchored && r.good_t1 - r.good_t0 < 3.0) r.restart = true;
                // 깊이로 잇는 중이면 이은 위치에서(같은 위치 추적 좌표) 다시 시작해 두고, 다시 시작한 장면에서 이을지 정함(아래)
                else if (r.br.on && r.br.ok) {
                    r.odom->reset(r.br.pose);
                    r.prev_pose = Transform();
                    r.br_reset = true;
                } else restart_odom(r, r.br.on ? r.br.pose : restart_pose(r));
                r.lost_since = -1;
            }
        }
        // 위치 추적이 다시 시작한 장면: 놓친 동안을 깊이로 믿을 만하게 이었으면 이은 위치에서 같은 지도로 이어 감(새 지도 없음),
        // 아니면 지도 좌표에서 다시 시작 → 아래에서 새 지도(이어질 때까지 맡아 둠)
        bool bridged = false;
        if (!relocalized && r.br_reset && r.br.on && !pose.isNull() && !info.reg.covariance.empty() && info.reg.covariance.at<double>(0, 0) >= 9999) {
            bridge_step(r, depth, model, t);
            Bridge& b = r.br;
            if (b.ok) {
                r.odom->reset(b.pose);
                OdometryInfo info2;
                const Transform p2 = r.odom->process(data, &info2);
                if (!p2.isNull()) {
                    pose = p2;
                    info = info2;
                    // 이은 구간의 불확실성: 놓친 시간에 비례(1 초에 30 cm · 3°, 트롤리 재생에서 1.1 초 다리 오차 0.3–0.6 m · 4–6°)
                    const double gap_s = t - b.t0, sl = 0.1 + 0.3 * gap_s, sa = (1.0 + 3.0 * gap_s) * M_PI / 180;
                    info.reg.covariance = cv::Mat::eye(6, 6, CV_64FC1);
                    for (int i = 0; i < 6; ++i) info.reg.covariance.at<double>(i, i) = i < 3 ? sl * sl : sa * sa;
                    bridged = true;
                    ++r.n_br_join;
                    r.br_sig = {sl, sa * 180 / M_PI};
                    r.br_sig_pending = true;
                    const Transform d = r.good_pose.isNull() ? Transform() : r.good_pose.inverse() * b.pose;
                    std::fprintf(stderr, "slam: 장면 %ld 깊이로 이어 같은 지도에서 다시 시작(놓침 %.1f 초, ICP %d 단계 · 기준 장면 %d 번 바꿈, 맞은 비율 최소 %.2f, 방향 정보 최소 %.4f, 복잡도 최소 %.3f, 놓친 동안 %.2f m · %.1f°)\n",
                                 r.n, gap_s, b.steps, b.keys, b.inl_min, b.rot_min, b.cplx_min, d.getNorm(), rot_deg(d));
                }
            }
            if (!bridged) {
                std::fprintf(stderr, "slam: 장면 %ld 깊이로 잇지 못함(%s, %.1f 초) → 새 지도\n", r.n, b.why.empty() ? "위치 추적이 이어 받지 못함" : b.why.c_str(), t - b.t0);
                restart_odom(r, b.pose);
                OdometryInfo info2;
                pose = r.odom->process(data, &info2);
                info = info2;
            }
            r.br_reset = false;
        }
        if (!pose.isNull()) {
            r.lost_since = -1;
            r.br.on = r.br_reset = false;
        }
        if (!pose.isNull() && !info.lost) (r.prev_pose = pose, r.prev_t = t);
        // 깊이 다리 기준: 위치가 나온 마지막 장면
        if (!pose.isNull() && !info.lost) {
            if (t - r.good_t > 0.2 || bridged || relocalized) r.good_hist.clear();
            r.good_hist.emplace_back(t, pose);
            while (t - r.good_hist.front().first > 0.6) r.good_hist.pop_front();
            // 장면당 움직임 = 최근 0.5 초 남짓 동안의 움직임을 장면 수로 나눔(놓치기 직전 흔들린 장면 한둘에 끌리지 않게)
            r.good_vel = Transform();
            if (r.good_hist.size() >= 3) {
                const auto& [t0h, p0h] = r.good_hist.front();
                const double k = (double)(r.good_hist.size() - 1);
                r.good_vel = Transform::getIdentity().interpolate((float)(1.0 / k), p0h.inverse() * pose);
                (void)t0h;
            }
            r.good_depth = depth;
            r.good_pose = pose;
            r.good_t = t;
        }
        out->odom_ms = ms_since(c1);

        // 새 지도는 위치 추적이 실제로 다시 시작한 장면(위치가 채워져 옴)에서만 연다
        bool new_map = false;
        if (!r.fresh && !relocalized && !bridged && !pose.isNull() && !info.reg.covariance.empty() && info.reg.covariance.at<double>(0, 0) >= 9999) {
            r.held_gap = r.good_t1 >= 0 ? t - r.good_t1 : 1e9;
            std::fprintf(stderr, "slam: 장면 %ld 위치 추적 다시 시작 → 새 지도(마지막 믿는 장면 %.1f 초 뒤)\n", r.n, r.held_gap);
            int id = r.rtabmap.triggerNewMap();
            r.rtabmap.*member(MapCorrTag()) = Transform::getIdentity();
            r.map_id = id >= 0 ? (uint32_t)id : r.map_id + 1;
            new_map = true;
            r.held_last = -1;
            if (r.good_id > 0) r.anchored = false;
            ++r.n_newmap;
        }
        r.fresh = false;
        // 노드 사이(1 Hz) 장면들의 가장 큰 위치 추적 공분산을 노드 링크에 씀(RtabmapThread 와 같게). 이번 장면 것만 넘기면 링크를 지나치게 믿어
        // 맞는 루프가 RGBD/OptimizeMaxError 로 거부되고 틀린 루프는 그래프를 끌어당김
        if (new_map) r.cov_acc = cv::Mat();
        {
            const cv::Mat& c = info.reg.covariance;
            if (!pose.isNull() && !c.empty() && std::isfinite(c.at<double>(0, 0)) && c.at<double>(0, 0) > 0 && c.at<double>(0, 0) != 1.0 && c.at<double>(0, 0) < 9999 &&
                (r.cov_acc.empty() || c.at<double>(0, 0) > r.cov_acc.at<double>(0, 0)))
                r.cov_acc = c.clone();
        }
        bool process = true;
        const float det_rate = r.detection_rate;
        if (det_rate > 0 && r.prev_stamp > 0 && data.stamp() > r.prev_stamp && data.stamp() - r.prev_stamp < 1.0 / det_rate) process = false;
        if (process) r.prev_stamp = data.stamp();
        if (!process) {
            data.setId(-1);  // 중간 장면(지도 노드 아님)
            data.setFeatures(std::vector<cv::KeyPoint>(), std::vector<cv::Point3f>(), cv::Mat());
            process = r.intermediate;
        }
        auto c2 = clk::now();
        out->slam_ms = -1;
        bool loop = false;
        if (process && !r.imu_recent.empty()) {
            // 지도 노드에 장면 시각과 가장 가까운 IMU(중력 방향)
            auto best = std::min_element(r.imu_recent.begin(), r.imu_recent.end(),
                                         [&](const auto& a, const auto& b) { return std::abs(a.first - t) < std::abs(b.first - t); });
            if (std::abs(best->first - t) < 0.05) data.setIMU(best->second);
        }
        if (process) {
            OdometryEvent e(SensorData(), Transform(), info);
            // 루프 문턱(아래)에서 되돌릴 수 있게 지도 갱신 전 그래프 · 지도 보정을 적어 둠
            const std::map<int, Transform> lp0 = r.rtabmap.getLocalOptimizedPoses();
            const std::multimap<int, Link> k0 = r.rtabmap.getLocalConstraints();
            Transform C0 = r.rtabmap.getMapCorrection();
            if (C0.isNull()) C0 = Transform::getIdentity();
            r.rtabmap.process(data, pose, r.cov_acc.empty() || new_map ? info.reg.covariance : r.cov_acc, e.velocity());
            if (data.id() > 0) r.cov_acc = cv::Mat();
            if (data.id() > 0 && r.rtabmap.getLastLocationId() > 0) r.node_scans[r.rtabmap.getLastLocationId()] = depth_scan(depth, model);
            if (data.id() > 0 && r.br_sig_pending && r.rtabmap.getLastLocationId() > 0) {
                r.br_nodes[r.rtabmap.getLastLocationId()] = r.br_sig;
                r.br_sig_pending = false;
            }
            out->slam_ms = ms_since(c2);
            loop = r.rtabmap.getLoopClosureId() > 0;
            {
                // 받은 루프 · 근처 링크마다 한 줄(어느 노드 · 시각끼리, 맞은 점, 지금 위치가 옮겨진 양)
                const auto& sd = r.rtabmap.getStatistics().data();
                auto st = [&](const std::string& k) { auto i = sd.find(k); return i == sd.end() ? 0.f : i->second; };
                const int prox = (int)st(Statistics::kProximitySpace_last_detection_id());
                const int to = loop ? r.rtabmap.getLoopClosureId() : prox;
                const int cur = r.rtabmap.getLastLocationId();
                if (to > 0 && !pose.isNull()) {
                    Transform C1 = r.rtabmap.getMapCorrection();
                    if (C1.isNull()) C1 = Transform::getIdentity();
                    const Transform d = (C0 * pose).inverse() * C1 * pose;
                    const double dm = d.getNorm(), dd = rot_deg(d);
                    // 루프 문턱(반복 구조 = 같아 보이는 다른 곳을 잇는 루프는 맞은 점이 많고 서로 맞아 그래프 오차로는 못 거르므로 옮김 크기로 거름):
                    //  같은 지도 조각 안(맞은 노드가 갱신 전 그래프에 있음): 맞은 노드부터 지나온 길 L 에 견줘 옮김이 0.3 m + 5 %·L, 10° + 0.5°/m 안
                    //  맡은 조각을 믿는 지도에 붙임: 짧게(gap_join 초 안) 놓친 조각이고 옮김이 0.5 m · 15° 안일 때만(오래 놓쳤으면 임시 위치를 몰라 맞는지 알 수 없음)
                    //  믿는 지도에 다른 맡은 조각을 끌어옴: 그 조각을 연 놓침을 모르므로 받지 않음
                    //  맡은 조각끼리: 받음(둘 다 계속 맡아 둠)
                    //  조각 사이 루프와 같은 조각 안에서 0.1 m · 5° 넘게 옮기는 루프는 깊이 확인(geo_*)도 맞아야 받음
                    const bool same = lp0.count(to) > 0;
                    const bool join = !r.anchored && r.rtabmap.getLocalOptimizedPoses().count(r.good_id);
                    double path = 0;
                    if (same) {
                        const Transform* prev = nullptr;
                        for (auto it = lp0.find(to); it != lp0.end(); ++it) {
                            if (prev) path += prev->getDistance(it->second);
                            prev = &it->second;
                        }
                        path += prev->getDistance(C0 * pose);
                    }
                    // 맞은 노드 뒤에 깊이 다리가 있으면 다리마다 그 불확실성(2σ m, 3σ °)만큼 더 받아 줌(다리에서 생긴 방향 오차는 지나온 길로 갚지 못함)
                    double em = 0, ed = 0;
                    int nb = 0;
                    for (auto it = r.br_nodes.upper_bound(to); same && it != r.br_nodes.end() && it->first <= cur; ++it, ++nb) em += 2 * it->second.first, ed += 3 * it->second.second;
                    // 같은 옮김 가설: 맞은 점이 많은 루프마다 지도 보정 바뀜 X 를 모아 두고, 같은 종류의 최근 것부터 지금 위치에서 견줘 연이어 맞는 수를 셈
                    const float inl = st(Statistics::kLoopVisual_inliers());
                    // 깊이 확인: 루프 옮김에서 시작해 두 노드 깊이 점구름을 ICP 로 맞춰, 사진 특징이 말한 옮김과 얼마나 다른지
                    double vm = -1, vd = -1;
                    float vinl = 0;
                    {
                        const Signature* sc = r.rtabmap.getMemory()->getSignature(cur);
                        auto a = r.node_scans.find(cur), b = r.node_scans.find(to);
                        if (sc && a != r.node_scans.end() && b != r.node_scans.end()) {
                            auto li = sc->getLinks().find(to);
                            if (li != sc->getLinks().end()) {
                                SensorData fa, fb;
                                fa.setLaserScan(a->second);
                                fb.setLaserScan(b->second);
                                RegistrationInfo ri;
                                const Transform G = li->second.transform();
                                const Transform T = r.icp->computeTransformation(fa, fb, G, &ri);
                                if (!T.isNull()) {
                                    const Transform D = G.inverse() * T;
                                    vm = D.getNorm(), vd = rot_deg(D), vinl = ri.icpInliersRatio;
                                }
                            }
                        }
                    }
                    const bool geo = vm >= 0 && vm <= r.geo_m && vd <= r.geo_deg && vinl >= r.geo_inl;
                    const bool need_geo = !same || dm > 0.1 || dd > 5;
                    const bool hyp = same || join;
                    int n_agree = 0, n_hi = 0;
                    if (hyp && inl >= r.join_inl_lo) {
                        while (!r.hyps.empty() && t - r.hyps.front().t > r.join_win) r.hyps.pop_front();
                        const Transform X = C1 * C0.inverse(), W = C0 * pose;
                        r.hyps.push_back(JoinHyp{t, same, X, inl});
                        for (auto it = r.hyps.rbegin(); it != r.hyps.rend(); ++it) {
                            if (it->same != same) continue;
                            const Transform D = (it->X * W).inverse() * (X * W);
                            if (D.getNorm() > r.join_m || rot_deg(D) > r.join_deg) break;
                            ++n_agree;
                            n_hi += it->inl >= r.join_inl;
                        }
                    }
                    const bool consensus = n_hi >= r.join_n || (n_agree >= r.join_n_lo && (same || r.held_gap <= r.gap_agree));
                    const bool ok = (!need_geo || geo) && (same ? ((dm <= 0.3 + 0.05 * path + em && dd <= 10 + 0.5 * path + ed) || consensus)
                                                          : join ? ((r.held_gap <= r.gap_join && dm <= 0.5 && dd <= 15) || consensus)
                                                                 : !r.anchored);
                    if (consensus) r.hyps.clear();
                    const Signature* sa = r.rtabmap.getMemory()->getSignature(to);
                    std::fprintf(stderr, "slam: %s %d(%.1f s) → %d(%.1f s), 맞은 점 %.0f, 지금 위치 옮김 %.2f m · %.1f°, %s %.1f%s%s%s → %s\n",
                                 loop ? "루프" : "근처 링크", to, sa ? sa->getStamp() - r.t_first : 0.0, cur, t - r.t_first, st(Statistics::kLoopVisual_inliers()), dm, dd,
                                 same ? "같은 조각, 지나온 길(m)" : join ? "맡은 조각 붙이기, 놓침(초)" : r.anchored ? "믿는 지도에 맡은 조각 끌어오기" : "맡은 조각끼리",
                                 same ? path : join ? r.held_gap : 0.0, nb ? uFormat(", 깊이 다리 %d 번(+%.2f m · %.0f°)", nb, em, ed).c_str() : "",
                                 hyp ? uFormat(", 같은 옮김 연이어 %d 개%s", n_agree, consensus ? "(여럿이 같은 옮김 → 받음)" : "").c_str() : "",
                                 vm >= 0 ? uFormat(", 깊이 확인 %.2f m · %.1f° · 맞은 비율 %.2f%s", vm, vd, vinl, geo ? "" : "(어긋남)").c_str() : ", 깊이 확인 못 함",
                                 ok ? "받음" : "되돌림");
                    if (!ok) {
                        // 이번 노드에 붙은 루프 · 근처 링크를 지우고 그래프 · 지도 보정을 갱신 전으로(이번 노드는 이웃 링크로 이어 붙임).
                        // 이번 장면이 노드로 남지 않았으면(조금만 움직여 RTAB-Map 이 지움) 그래프 · 지도 보정만 되돌림
                        Memory* mem = const_cast<Memory*>(r.rtabmap.getMemory());
                        std::multimap<int, Link> k1 = k0;
                        std::map<int, Transform> p1 = lp0;
                        if (const Signature* sc = mem->getSignature(cur)) {
                            std::vector<int> drop;
                            for (const auto& [o, l] : sc->getLinks()) {
                                if (l.type() == Link::kNeighbor || l.type() == Link::kNeighborMerged) {
                                    if (lp0.count(o)) k1.insert(std::make_pair(o, l.inverse()));
                                } else if (o != cur) {
                                    drop.push_back(o);
                                }
                            }
                            for (int o : drop) mem->removeLink(cur, o);
                            p1[cur] = C0 * sc->getPose();
                        }
                        r.rtabmap.setOptimizedPoses(p1, k1);
                        r.rtabmap.*member(MapCorrTag()) = C0;
                        loop = false;
                        ++r.n_gated;
                    }
                }
            }
            r.n_loop += loop;
            const auto& lp = r.rtabmap.getLocalOptimizedPoses();
            // 새 지도는 RTAB-Map 루프 클로저로 믿는 지도에 링크될 때만 믿음(맡아 둔 노드는 아래 그래프 블록에서 믿는 노드로 다시 나감). 안 이어지면 끝까지 맡아 둠
            if (!r.anchored && lp.count(r.good_id)) {
                r.anchored = true;
                r.hyps.clear();
                std::fprintf(stderr, "slam: 장면 %ld 이전 지도와 다시 이어짐\n", r.n);
            }
            if (r.anchored && lp.count(r.rtabmap.getLastLocationId())) r.good_id = r.rtabmap.getLastLocationId();
            if (!r.anchored && data.id() > 0 && lp.count(r.rtabmap.getLastLocationId())) r.held_last = r.rtabmap.getLastLocationId();
        }
        // 기준 장면: 믿는 위치의 장면을 0.4 초마다 하나씩, 최근 6 개
        if (r.anchored && !pose.isNull() && !new_map) {
            if (r.good_t0 < 0) r.good_t0 = t;
            if (r.imu_filter && r.n_imu > 0) r.imu_off = pose.rotation() * imu_body(r).inverse();
            r.good_t1 = t;
            if (r.refs.empty() || t - r.refs.back().t >= 0.4) {
                r.refs.push_back(Ref{Signature(SensorData(bgr, depth, model, (int)r.n + 1, t)), pose, t});
                if (r.refs.size() > 6) r.refs.pop_front();
            }
        }
        // 이번 장면의 지도 위치 = 지도 보정 × 오도메트리 위치 × 광학 축
        Transform corr = r.rtabmap.getMapCorrection();
        bool corrected = false;
        if (!corr.isNull())
            for (int i = 0; i < 12; ++i) corrected |= std::abs(corr.data()[i] - r.prev_corr.data()[i]) > 1e-6f;
        if (corrected) {
            // 지도 좌표 W = C · 위치 추적: 같은 지도에서 C → C' 이면 W' = C'·C⁻¹·W 이므로 가설 X' = X·C·C'⁻¹
            if (!new_map && !r.prev_corr.isNull())
                for (auto& h : r.hyps) h.X = h.X * r.prev_corr * corr.inverse();
            r.prev_corr = corr;
            ++r.n_corr;
        }
        if (new_map) r.hyps.clear();
        const bool lost = pose.isNull() || info.lost || new_map || !r.anchored;
        r.n_lost += pose.isNull() || info.lost;  // 위치 추적이 위치를 못 낸 장면만(맡아 둔 지도에서 위치가 나온 장면은 놓침 아님)

        // 그래프 블록: 지도 갱신 뒤 새로 생기거나 움직인(행렬 원소 1e-3 넘게) 노드. 이어지지 않은 동안의 노드는 맡아 둠 표시로
        if (process) {
            for (const auto& [id, P] : r.rtabmap.getLocalOptimizedPoses()) {
                if (id <= 0 || P.isNull()) continue;
                auto it = r.sent_nodes.find(id);
                auto hit = r.held_nodes.find(id);
                const bool was_held = hit != r.held_nodes.end();
                if (!r.anchored && it != r.sent_nodes.end() && !was_held) continue;  // 믿는 노드는 이어지지 않은 지도의 값으로 덮지 않음
                if (it != r.sent_nodes.end() && was_held == !r.anchored) {
                    float dmax = 0;
                    for (int i = 0; i < 12; ++i) dmax = std::max(dmax, std::abs(it->second.data()[i] - P.data()[i]));
                    if (dmax < 1e-3f) continue;
                }
                r.sent_nodes[id] = P;
                if (!r.anchored && !was_held) r.held_nodes[id] = 0;
                if (r.anchored && was_held) {
                    r.n_joined += hit->second;
                    r.held_nodes.erase(hit);
                }
                Node nd;
                nd.id = (uint32_t)id;
                nd.held = r.anchored ? 0 : 1;
                put34(P * r.optical, nd.T);
                r.upd.push_back(nd);
            }
        }

        const bool held = !r.anchored && !pose.isNull() && !info.lost && !new_map && r.held_nodes.count(r.held_last);
        out->flags = (lost ? kLost : 0) | (new_map ? kNewMap : 0) | (corrected ? kMapCorrected : 0) | (held ? kHeld : 0) | (r.n_imu > 0 ? kGravity : 0);
        out->map_id = r.map_id;
        out->anchor = 0;
        out->loop = loop;
        out->features = info.features;
        out->inliers = info.reg.inliers;
        const Transform C = corr.isNull() ? Transform::getIdentity() : corr;
        if (!lost) {
            put34(C * pose * r.optical, out->T);
            int last_id = r.rtabmap.getLastLocationId();
            out->anchor = r.sent_nodes.count(last_id) ? (uint32_t)last_id : 0;
        } else if (held) {
            put34(C * pose * r.optical, out->T);
            out->anchor = (uint32_t)r.held_last;
            if (send) ++r.held_nodes[r.held_last];
            ++r.n_held;
        }
        ++r.n;
        // 10 초마다 한 줄: 장면 수 · 위치 추적 시간(평균 · 최대) · 지도 갱신 시간 · 특징점 · 맞은 점 · 놓친 장면
        auto& w = r.win;
        if (w.t0 < 0) w.t0 = t;
        ++w.n;
        w.odom += out->odom_ms;
        w.odom_max = std::max(w.odom_max, out->odom_ms);
        if (out->slam_ms >= 0) {
            w.slam += out->slam_ms;
            w.slam_max = std::max(w.slam_max, out->slam_ms);
            ++w.n_slam;
        }
        w.feat += std::max(info.features, 0);
        w.inl += std::max(info.reg.inliers, 0);
        w.lost += lost && !held;
        if (t - w.t0 >= 10.0) {
            std::fprintf(stderr, "slam 10초: %.1f 장/초, 위치 추적 %.1f ms(최대 %.0f), 지도 갱신 %.0f ms × %ld 회(최대 %.0f), 특징점 %.0f, 맞은 점 %.0f, 놓친 장면 %ld\n",
                         w.n / (t - w.t0), w.odom / w.n, w.odom_max, w.n_slam ? w.slam / w.n_slam : 0.0, w.n_slam, w.slam_max, (double)w.feat / w.n,
                         (double)w.inl / w.n, w.lost);
            w = Rtab::Win{};
        }
        return 0;
    } catch (const std::exception& e) {
        std::fprintf(stderr, "rtab_step: %s\n", e.what());
        return -1;
    }
}

// 이번 장면의 그래프 블록 노드: cap 개까지 채우고 전체 개수를 돌려줌
int rtab_graph(void* h, uint32_t* ids, uint32_t* held, double* T, int cap) {
    const auto& u = static_cast<Rtab*>(h)->upd;
    for (int i = 0; i < (int)u.size() && i < cap; ++i) {
        ids[i] = u[i].id;
        held[i] = u[i].held;
        std::copy(u[i].T, u[i].T + 12, T + 12 * i);
    }
    return (int)u.size();
}

void rtab_free(void* h) {
    Rtab* r = static_cast<Rtab*>(h);
    std::fprintf(stderr, "slam: 원본 RTAB-Map 장면 %ld, 놓침 %ld, 새 지도 %ld, 루프 클로저 %ld(옮김이 커 되돌림 %ld), 지도 보정 바뀜 %ld, 다시 잡음 %ld / %ld 번, 너무 빨라 버림 %ld, 맡긴 장면 %ld(링크로 이어져 들어감 %ld), IMU 표본 %ld\n", r->n,
                 r->n_lost, r->n_newmap, r->n_loop, r->n_gated, r->n_corr, r->n_reloc, r->n_reloc_try, r->n_fast, r->n_held, r->n_joined, r->n_imu);
    std::fprintf(stderr, "slam: 깊이 다리 %ld 번 시작 · %ld 번 같은 지도로 이음, ICP %ld 장면 평균 %.1f ms(최대 %.1f), 스레드 CPU 평균 %.1f ms(최대 %.1f)\n", r->n_br, r->n_br_join,
                 r->n_br_step, r->n_br_step ? r->br_ms / r->n_br_step : 0.0, r->br_ms_max, r->n_br_step ? r->br_cpu / r->n_br_step : 0.0, r->br_cpu_max);
    r->rtabmap.close(false);
    delete r;
}
}
