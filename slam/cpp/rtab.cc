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
#include <rtabmap/core/RegistrationVis.h>
#include <rtabmap/core/Rtabmap.h>
#include <rtabmap/core/SensorData.h>
#include <rtabmap/core/Signature.h>
#include <rtabmap/utilite/ULogger.h>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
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

// Rust slam::rtab::Out 과 같은 배치
struct RtabOut {
    uint32_t flags, map_id, anchor;
    int32_t loop, features, inliers;
    double T[12];
    double odom_ms, slam_ms;
};

static double ms_since(clk::time_point a) { return std::chrono::duration<double, std::milli>(clk::now() - a).count(); }

struct Ref {
    Signature sig;
    Transform pose;  // 위치 추적 좌표
    double t;
};

struct Node {
    uint32_t id, held;
    double T[12];
};

struct Rtab {
    ParametersMap params;
    std::unique_ptr<Odometry> odom;
    std::unique_ptr<RegistrationVis> reloc;
    Rtabmap rtabmap;
    bool intermediate = false;
    float detection_rate = 1.f;
    double reloc_wait = 1.0;  // 놓친 뒤 이 시간(초) 동안은 같은 지도에서 다시 잡기만 시도(맡아 둔 지도에서도 이만큼 기다린 뒤 새 지도)
    double gap_join = 2.0;    // 맡은 지도를 루프로 믿는 지도에 붙이는 것은 마지막 믿는 장면에서 이 시간(초) 안에 새 지도를 연 것만(오래 놓치면 그동안 돈 각도를 몰라 임시 위치가 틀림)
    double gap_wait = 0.3;    // 장면 사이가 이 시간(초)을 넘게 빈 뒤(녹화 빈틈) 놓치면 기다리지 않고 바로 새 지도(지도 전체 루프 클로저로 찾음)
    double max_speed = 5.0;   // 장면 사이 위치가 이 속도(m/s)를 넘게 옮겨지면 잘못 맞춘 것으로 보고 놓침 처리(손에 든 카메라)
    const Transform optical = CameraModel::opticalRotation();
    // 아래는 리셋 때 처음으로
    std::deque<Ref> refs;
    size_t ref_next = 0;
    double lost_since = -1, good_t0 = -1, good_t1 = -1, prev_stamp = 0, last_t = -1, held_gap = 0, t_first = -1;  // t_first: 첫 장면 시각(로그의 초)
    bool restart = false, fresh = true, anchored = true, lost_gap = false;
    int good_id = -1, held_last = -1;
    Transform prev_pose;  // 직전에 믿은 위치 추적 위치와 시각(속도 검사)
    double prev_t = -1;
    long n_fast = 0;
    uint32_t map_id = 0;
    Transform prev_corr = Transform::getIdentity();
    cv::Mat cov_acc;  // 지난 노드 뒤 가장 큰 위치 추적 공분산
    std::map<int, Transform> sent_nodes;  // 보낸 노드 위치(지도 몸체 축)
    std::map<int, long> held_nodes;       // 맡아 둔 노드 id → 그 노드를 기준으로 맡긴 장면 수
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
        sent_nodes.clear();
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
        bool restarted = false;
        if (r.t_first < 0) r.t_first = t;
        const bool gap = r.last_t > 0 && t - r.last_t > r.gap_wait;
        r.last_t = t;
        // 흔들린 장면에서 잘못 맞추면 위치가 한 번에 멀리 옮겨진다: 손에 든 카메라로 낼 수 없는 속도면 놓친 것으로 보고 직전 위치에서 다시 시작
        if (!pose.isNull() && !info.lost && !r.prev_pose.isNull()) {
            const double d = pose.getDistance(r.prev_pose), v = d / std::clamp(t - r.prev_t, 1.0 / 15, 0.5);
            if (v > r.max_speed) {
                if (++r.n_fast <= 5) std::fprintf(stderr, "slam: 장면 %ld 위치가 한 번에 %.2f m(%.1f m/s) 옮겨짐 → 잘못 맞춘 것으로 보고 놓침 처리\n", r.n, d, v);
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
                else restart_odom(r, restart_pose(r));
                r.lost_since = -1;
            }
        }
        if (!pose.isNull()) r.lost_since = -1;
        if (!pose.isNull() && !info.lost) (r.prev_pose = pose, r.prev_t = t);
        out->odom_ms = ms_since(c1);

        // 새 지도는 위치 추적이 실제로 다시 시작한 장면(위치가 채워져 옴)에서만 연다
        bool new_map = false;
        if (!r.fresh && !relocalized && !pose.isNull() && !info.reg.covariance.empty() && info.reg.covariance.at<double>(0, 0) >= 9999) {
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
                    const bool ok = same ? (dm <= 0.3 + 0.05 * path && dd <= 10 + 0.5 * path)
                                  : join ? (r.held_gap <= r.gap_join && dm <= 0.5 && dd <= 15)
                                         : !r.anchored;
                    const Signature* sa = r.rtabmap.getMemory()->getSignature(to);
                    std::fprintf(stderr, "slam: %s %d(%.1f s) → %d(%.1f s), 맞은 점 %.0f, 지금 위치 옮김 %.2f m · %.1f°, %s %.1f → %s\n",
                                 loop ? "루프" : "근처 링크", to, sa ? sa->getStamp() - r.t_first : 0.0, cur, t - r.t_first, st(Statistics::kLoopVisual_inliers()), dm, dd,
                                 same ? "같은 조각, 지나온 길(m)" : join ? "맡은 조각 붙이기, 놓침(초)" : r.anchored ? "믿는 지도에 맡은 조각 끌어오기" : "맡은 조각끼리",
                                 same ? path : join ? r.held_gap : 0.0, ok ? "받음" : "되돌림");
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
            r.prev_corr = corr;
            ++r.n_corr;
        }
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
    r->rtabmap.close(false);
    delete r;
}
}
