#include "fast_lio_sam/core/preprocessing/lidar_preprocessor.hpp"

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace fast_lio_sam {
namespace core {
namespace {

constexpr double kUsPerMs{1000.0};
constexpr double kNsPerMs{1e6};
constexpr double kDegPerRad{57.2957};      // [deg/rad] upstream's rounding, kept
constexpr double kDegPerMsPerHz{0.361};    // [deg/ms per Hz] upstream's spin rate factor
constexpr double kFullTurn{360.0};         // [deg]

// Azimuth timing of one ring; assumes a clockwise spin starting at the ring's first point
struct RingTiming {
    bool started{false};
    double yaw_first{0.0};  // [deg]
    float time_last{0.0f};  // [ms]
};

void RequireAtLeastOne(const std::string &name, const int value) {
    if (value < 1) {
        throw std::invalid_argument(name + " must be at least 1, got " + std::to_string(value));
    }
}

template <typename PointT>
bool IsFinite(const PointT &p) {
    return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

template <typename PointT>
ScanPoint MakeScanPoint(const PointT &p, const float time_ms) {
    ScanPoint point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point.normal_x = 0;
    point.normal_y = 0;
    point.normal_z = 0;
    point.curvature = time_ms;
    return point;
}

// Time of a point from its azimuth [ms]; false for the ring's first point, which is dropped
bool AzimuthTime(const float x, const float y, const double omega,
                 RingTiming &ring, float &time_ms) {
    const double yaw = std::atan2(y, x) * kDegPerRad;
    if (!ring.started) {
        ring.started = true;
        ring.yaw_first = yaw;
        return false;
    }
    if (yaw <= ring.yaw_first) {
        time_ms = (ring.yaw_first - yaw) / omega;
    } else {
        time_ms = (ring.yaw_first - yaw + kFullTurn) / omega;
    }
    if (time_ms < ring.time_last) {
        time_ms += kFullTurn / omega;
    }
    ring.time_last = time_ms;
    return true;
}

}  // namespace

LidarPreprocessor::LidarPreprocessor(const LidarPreprocessorParams &params) :
    params_(params) {
    RequireAtLeastOne("point_filter_num", params_.point_filter_num);
    RequireAtLeastOne("scan_line", params_.scan_line);
    RequireAtLeastOne("scan_rate", params_.scan_rate);
    if (!std::isfinite(params_.blind) || params_.blind < 0.0) {
        throw std::invalid_argument("blind must be finite and not negative, got " +
                                    std::to_string(params_.blind));
    }
}

void LidarPreprocessor::Process(const pcl::PointCloud<VelodynePoint> &scan,
                                ScanCloud &out) const {
    ProcessSpinning_(scan, out);
}

void LidarPreprocessor::Process(const pcl::PointCloud<RobosensePoint> &scan,
                                ScanCloud &out) const {
    ProcessSpinning_(scan, out);
}

void LidarPreprocessor::Process(const pcl::PointCloud<OusterPoint> &scan,
                                ScanCloud &out) const {
    out.clear();
    out.is_dense = true;    // only finite points are kept
    out.reserve(scan.size());
    for (std::size_t i = 0; i < scan.size(); i++) {
        const OusterPoint &p = scan.points[i];
        if (i % params_.point_filter_num != 0 || !IsFinite(p)) {
            continue;
        }
        const double range_sq = p.x * p.x + p.y * p.y + p.z * p.z;
        if (range_sq < params_.blind * params_.blind) {
            continue;
        }
        out.push_back(MakeScanPoint(p, p.t / kNsPerMs));
    }
}

void LidarPreprocessor::Process(const pcl::PointCloud<pcl::PointXYZI> &scan,
                                ScanCloud &out) const {
    out.clear();
    out.is_dense = true;    // only finite points are kept
    out.reserve(scan.size() / params_.point_filter_num + 1);
    int num_finite = 0;
    for (const pcl::PointXYZI &p : scan) {
        if (!IsFinite(p)) {
            continue;
        }
        if (num_finite % params_.point_filter_num == 0 &&
            p.x * p.x + p.y * p.y + p.z * p.z > params_.blind * params_.blind) {
            out.push_back(MakeScanPoint(p, kSnapshotTime));
        }
        num_finite++;
    }
}

// Point times come from the cloud if its last point has one, otherwise from the azimuth
template<typename PointT>
void LidarPreprocessor::ProcessSpinning_(const pcl::PointCloud<PointT> &scan,
                                         ScanCloud &out) const {
    out.clear();
    out.is_dense = true;    // only finite points are kept
    if (scan.empty()) {
        return;
    }
    out.reserve(scan.size());
    const bool times_given = scan.points.back().time > 0;
    const double omega = kDegPerMsPerHz * params_.scan_rate;    // [deg/ms]
    std::vector<RingTiming> rings(params_.scan_line);

    for (std::size_t i = 0; i < scan.size(); i++) {
        const PointT &p = scan.points[i];
        if (!IsFinite(p)) {
            continue;
        }
        float time_ms = p.time / kUsPerMs;
        if (!times_given) {
            if (p.ring >= rings.size() || !AzimuthTime(p.x, p.y, omega, rings[p.ring], time_ms)) {
                continue;
            }
        }
        if (i % params_.point_filter_num == 0 &&
            p.x * p.x + p.y * p.y + p.z * p.z > params_.blind * params_.blind) {
            out.push_back(MakeScanPoint(p, time_ms));
        }
    }
}

}  // namespace core
}  // namespace fast_lio_sam
