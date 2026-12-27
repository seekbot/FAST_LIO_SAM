#include "fast_lio_sam/core/estimation/lio_frontend.hpp"

#include <algorithm>
#include <optional>

#include <omp.h>

#include "fast_lio_sam/core/estimation/point_to_plane.hpp"
#include "fast_lio_sam/core/estimation/process_model.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

// IKFoM accepts only a plain function pointer. This names the object whose update is running on
// this thread; IKFoM calls back on the same thread.
thread_local LioFrontend *updating = nullptr;

class ScopedUpdate {
public:
    explicit ScopedUpdate(LioFrontend *frontend) { updating = frontend; }
    ~ScopedUpdate() { updating = nullptr; }
    ScopedUpdate(const ScopedUpdate &) = delete;
    ScopedUpdate &operator=(const ScopedUpdate &) = delete;
};

ScanPoint ToWorld(const state_ikfom &state, const ScanPoint &point) {
    const Eigen::Vector3d p = LidarToWorld(state, Eigen::Vector3d(point.x, point.y, point.z));
    ScanPoint world;
    world.x = p(0);
    world.y = p(1);
    world.z = p(2);
    world.intensity = point.intensity;
    return world;
}

}  // namespace

LioFrontend::LioFrontend(const LioFrontendParams &params)
    : params_(params), map_(params.map), scan_(new ScanCloud()) {
    const float leaf = params_.scan_voxel_size;
    scan_filter_.setLeafSize(leaf, leaf, leaf);
    double limits[state_ikfom::DOF];
    std::fill(std::begin(limits), std::end(limits), kConvergedStep);
    filter_.init_dyn_share(ProcessModel, ProcessModelJacobianX, ProcessModelJacobianW,
                           MeasureCallback_, params_.max_iters, limits);
}

ScanResult LioFrontend::ProcessScan(const ScanCloud::ConstPtr &scan) {
    matches_.clear();
    if (scan->empty()) {
        return ScanResult::kSkipped;
    }
    const state_ikfom state = filter_.get_x();
    map_.MoveCube(state.pos + state.rot * state.offset_T_L_I);
    scan_filter_.setInputCloud(scan);
    scan_filter_.filter(*scan_);

    const int num_points = scan_->size();
    if (map_.empty()) {
        if (num_points <= kMinScanPoints) {
            return ScanResult::kSkipped;
        }
        ScanPoints world;
        world.reserve(num_points);
        for (const ScanPoint &point : scan_->points) {
            world.push_back(ToWorld(state, point));
        }
        map_.Build(world);
        return ScanResult::kMapStarted;
    }
    if (num_points < kMinScanPoints) {
        return ScanResult::kSkipped;
    }

    nearest_.resize(num_points);
    matched_.resize(num_points);
    candidates_.resize(num_points);
    double solve_time = 0.0;    // [s] summed by IKFoM; not used
    const ScopedUpdate scope(this);
    filter_.update_iterated_dyn_share_modified(kPointVariance, solve_time);
    return ScanResult::kUpdated;
}

void LioFrontend::CorrectPose(const Eigen::Vector3d &pos, const Eigen::Quaterniond &rot) {
    state_ikfom state = filter_.get_x();
    state.pos = pos;
    state.rot = rot;
    filter_.change_x(state);
}

void LioFrontend::RebuildMap(const ScanPoints &points) {
    map_.Rebuild(points);
    for (ScanPoints &nearest : nearest_) {
        nearest.clear();    // points of the old map
    }
}

void LioFrontend::AddScanToMap(const bool use_matches) {
    const state_ikfom state = filter_.get_x();
    ScanPoints world;
    world.reserve(scan_->size());
    for (const ScanPoint &point : scan_->points) {
        world.push_back(ToWorld(state, point));
    }
    if (use_matches) {
        map_.Add(world, nearest_);
    } else {
        map_.Add(world, std::vector<ScanPoints>(world.size()));     // no neighbours: keep all
    }
}

void LioFrontend::MeasureCallback_(state_ikfom &state, Measurement &measurement) {
    updating->Measure_(state, measurement);
}

// Distances and Jacobian of all matched points at this state
void LioFrontend::Measure_(const state_ikfom &state, Measurement &measurement) {
    FindMatches_(state, measurement.converge);
    if (matches_.empty()) {
        measurement.valid = false;
        return;
    }
    const int num_matches = matches_.size();
    measurement.h_x.resize(num_matches, JacobianRow::ColsAtCompileTime);
    measurement.h.resize(num_matches);
    for (int i = 0; i < num_matches; i++) {
        const Match &match = matches_[i];
        measurement.h_x.row(i) = PlaneDistJacobian(state, match.p_lidar, match.normal,
                                                   params_.estimate_extrinsic);
        measurement.h(i) = -match.dist;     // measured (0) minus predicted distance
    }
}

// search: look up the map points again; otherwise reuse those of the last search and only the
// points that were still matched at the last evaluation
void LioFrontend::FindMatches_(const state_ikfom &state, const bool search) {
    const int num_points = scan_->size();
#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);   // not a clause: Eigen's products use this setting too
#pragma omp parallel for
#endif
    for (int i = 0; i < num_points; i++) {
        const ScanPoint &point = scan_->points[i];
        const ScanPoint world = ToWorld(state, point);
        if (search) {
            std::vector<float> sq_dist;
            map_.FindNearest(world, nearest_[i], sq_dist);
            matched_[i] = nearest_[i].size() >= kNumMatchPoints &&
                          sq_dist[kNumMatchPoints - 1] <= kMaxSqMatchDist;
        }
        if (!matched_[i]) {
            continue;
        }
        matched_[i] = false;
        const std::optional<Eigen::Vector4f> plane = FitPlane(nearest_[i]);
        if (!plane) {
            continue;
        }
        const Eigen::Vector3d p_lidar(point.x, point.y, point.z);
        const float distance = PlaneDist(*plane, world);
        if (PassesGate(distance, p_lidar.norm())) {
            matched_[i] = true;
            candidates_[i] = {p_lidar, plane->head<3>().cast<double>(), distance};
        }
    }

    matches_.clear();
    for (int i = 0; i < num_points; i++) {
        if (matched_[i]) {
            matches_.push_back(candidates_[i]);
        }
    }
}

}  // namespace core
}  // namespace fast_lio_sam
