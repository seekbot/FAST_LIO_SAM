#include "fast_lio_sam/core/runtime/estimator.hpp"

#include <cmath>
#include <mutex>
#include <stdexcept>
#include <utility>

#include <Eigen/Geometry>

#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

// Pose of the filter as a keyframe pose
PosePoint ToKeyframePoses(const state_ikfom &state) {
    const Eigen::Vector3d ypr = state.rot.matrix().eulerAngles(2, 1, 0);
    PosePoint pose;
    pose.x = state.pos(0);
    pose.y = state.pos(1);
    pose.z = state.pos(2);
    pose.intensity = 0.0;
    pose.roll = ypr(2);
    pose.pitch = ypr(1);
    pose.yaw = ypr(0);
    pose.time = 0.0;
    return pose;
}

PosePoint ToPosePoint(const gtsam::Pose3 &est) {
    PosePoint pose;
    pose.x = est.translation().x();
    pose.y = est.translation().y();
    pose.z = est.translation().z();
    pose.intensity = 0.0;
    pose.roll = est.rotation().roll();
    pose.pitch = est.rotation().pitch();
    pose.yaw = est.rotation().yaw();
    pose.time = 0.0;
    return pose;
}

// Orientation of a pose; its angles are float
Eigen::Quaterniond Orientation(const PosePoint &pose) {
    Eigen::Quaterniond rot = Eigen::AngleAxisd(double(pose.yaw), Eigen::Vector3d::UnitZ()) *
                             Eigen::AngleAxisd(double(pose.pitch), Eigen::Vector3d::UnitY()) *
                             Eigen::AngleAxisd(double(pose.roll), Eigen::Vector3d::UnitX());
    rot.normalize();
    return rot;
}

float Dist(const Eigen::Vector3f &a, const Eigen::Vector3f &b) {
    return std::sqrt((a.x() - b.x()) * (a.x() - b.x()) +
                     (a.y() - b.y()) * (a.y() - b.y()) +
                     (a.z() - b.z()) * (a.z() - b.z()));
}

}  // namespace

Estimator::Estimator(const EstimatorParams &params, LoopCloser::Observer observer)
    : params_(params),
      imu_(params.imu),
      frontend_(params.frontend),
      loop_closer_(params.loop, keyframes_, std::move(observer)) {
    const float spacing = params_.submap.keyframe_spacing;
    if (!std::isfinite(spacing) || spacing <= 0.0f) {
        throw std::invalid_argument("submap: keyframe spacing must be finite and above 0");
    }
}

ScanOutput Estimator::ProcessScan(const MeasureGroup &group) {
    RequireScanInMap_();
    loop_closer_.SetScanTime(group.lidar_end_time);
    ScanOutput out;
    if (!first_scan_time_) {
        first_scan_time_ = group.lidar_beg_time;
        return out;
    }

    const bool was_initialized = imu_.initialized();
    if (!imu_.Process(group, frontend_.filter(), *deskewed_)) {
        out.status = ScanStatus::kNoImu;
        return out;
    }
    out.imu_initialized = !was_initialized && imu_.initialized();
    out.predicted = frontend_.filter().get_x();
    if (deskewed_->empty()) {
        out.status = ScanStatus::kNoPoints;
        return out;
    }

    const ScanResult result = frontend_.ProcessScan(deskewed_);
    if (result != ScanResult::kUpdated) {
        out.status = result == ScanResult::kSkipped ? ScanStatus::kSkipped
                                                    : ScanStatus::kMapStarted;
        return out;
    }
    out.status = ScanStatus::kUpdated;
    out.num_matches = frontend_.num_matches();
    out.updated = frontend_.filter().get_x();

    const PosePoint pose = ToKeyframePoses(out.updated);
    if (keyframes_.empty() || IsNewKeyframe(keyframes_.last(), pose, params_.keyframe_min_dist,
                                            params_.keyframe_min_angle)) {
        AddKeyframe_(pose, group.lidar_end_time, out.graph);
    }
    out.state = frontend_.filter().get_x();

    num_updated_scans_++;
    if (params_.keep_front_end_poses && num_updated_scans_ % kFrontendPosePeriod == 0) {
        const Eigen::Vector3d rot_vector = Log(out.state.rot.toRotationMatrix());
        PosePoint kept;
        kept.x = out.state.pos(0);
        kept.y = out.state.pos(1);
        kept.z = out.state.pos(2);
        kept.intensity = 0.0f;
        kept.roll = rot_vector(0);
        kept.pitch = rot_vector(1);
        kept.yaw = rot_vector(2);
        kept.time = group.lidar_end_time;
        front_end_poses_.push_back(kept);
    }
    use_matches_ = !(group.lidar_beg_time - *first_scan_time_ < kMapFilterDelay);
    scan_waits_for_map_ = true;
    return out;
}

void Estimator::AddScanToMap() {
    if (!scan_waits_for_map_) {
        throw std::logic_error("Estimator: no updated scan for the map");
    }
    frontend_.AddScanToMap(use_matches_);
    scan_waits_for_map_ = false;
}

void Estimator::RequireScanInMap_() const {
    if (scan_waits_for_map_) {
        throw std::logic_error("Estimator: AddScanToMap is missing after an updated scan");
    }
}

void Estimator::AddGnss(const GnssMeasurement &measurement) {
    if (measurement.time < last_gnss_time_) {
        gnss_.clear();
    }
    last_gnss_time_ = measurement.time;
    gnss_.push_back(measurement);
    PosePoint pose;
    pose.x = measurement.pos.x();
    pose.y = measurement.pos.y();
    pose.z = measurement.pos.z();
    pose.intensity = 0.0f;
    pose.roll = 0.0f;
    pose.pitch = 0.0f;
    pose.yaw = 0.0f;
    pose.time = measurement.time;
    gnss_poses_.push_back(pose);
}

// Order in the graph: odometry, GNSS position, loops
void Estimator::AddKeyframe_(const PosePoint &pose, const double time, GraphUpdate &update) {
    const gtsam::Pose3 current = ToPose3(pose);
    graph_.AddKeyframe(keyframes_.empty() ? current : ToPose3(keyframes_.last()), current);
    AddGnssFactor_(pose, time, update);
    AddLoops_(loop_closer_.TakeLoops(), update);
    update.corrected = graph_.Optimize();

    const gtsam::Pose3 estimate = graph_.LatestPose();
    PosePoint keyframe = ToPosePoint(estimate);
    keyframe.time = time;
    frontend_.CorrectPose(estimate.translation(), Orientation(keyframe));

    // one step for the loop worker: keyframe, extrinsic after this update, corrected poses
    keyframes_.Publish(keyframe, ScanCloud::ConstPtr(new ScanCloud(*deskewed_)), Extrinsic_(),
                       update.corrected ? GraphPoses_() : std::vector<PosePoint>());
    if (update.corrected) {
        RebuildMap_(update);
    }
}

void Estimator::AddGnssFactor_(const PosePoint &pose, const double time, GraphUpdate &update) {
    if (gnss_.empty() || keyframes_.empty()) {
        return;
    }
    const PoseCloud poses = keyframes_.Snapshot().poses;
    if (Dist(poses.front().getVector3fMap(), poses.back().getVector3fMap()) < kMinGnssDist) {
        return;
    }
    const PoseCovariance &covariance = graph_.LatestCovariance();   // of the latest keyframe
    if (covariance(3, 3) < params_.min_pose_variance &&
        covariance(4, 4) < params_.min_pose_variance) {
        return;
    }
    while (!gnss_.empty()) {
        const GnssMeasurement gnss = gnss_.front();
        if (gnss.time > time + kGnssTimeWindow) {
            return;
        }
        gnss_.pop_front();
        if (gnss.time < time - kGnssTimeWindow) {
            continue;
        }
        Eigen::Vector3f position = gnss.pos.cast<float>();     // [m]
        Eigen::Vector3f variances = gnss.vars.cast<float>();   // [m^2]
        if (variances.x() > params_.max_gnss_var ||
            variances.y() > params_.max_gnss_var) {
            continue;
        }
        if (!params_.use_gnss_elevation) {
            position.z() = pose.z;
            variances.z() = 0.01f;
        }
        if (std::abs(position.x()) < 1e-6 && std::abs(position.y()) < 1e-6) {
            continue;       // no position
        }
        if (Dist(position, last_gnss_position_) < kMinGnssDist) {
            continue;
        }
        // checked before the minimum, which would make a negative variance valid
        if (!variances.allFinite() || variances.minCoeff() < 0.0f ||
            !graph_.AddPosition(position.cast<double>(),
                                variances.cast<double>().cwiseMax(kMinGnssVar))) {
            update.positions_refused++;
            continue;
        }
        last_gnss_position_ = position;
        update.position_added = true;
        return;
    }
}

bool Estimator::AddLoops_(const std::vector<LoopConstraint> &loops, GraphUpdate &update) {
    bool added = false;
    for (const LoopConstraint &loop : loops) {
        if (graph_.AddLoop(loop)) {
            added = true;
        } else {
            update.refused_loops.push_back(loop);
        }
    }
    return added;
}

MapSnapshot Estimator::TakeSnapshot(GraphUpdate &flushed) {
    RequireScanInMap_();
    flushed = GraphUpdate{};
    FlushLoops_(flushed);
    MapSnapshot snapshot;
    snapshot.keyframes = keyframes_.Snapshot();
    snapshot.keyframes.extrinsic = Extrinsic_();
    snapshot.front_end_poses = front_end_poses_;
    snapshot.gnss_poses = gnss_poses_;
    return snapshot;
}

void Estimator::FlushLoops_(GraphUpdate &update) {
    // no pass of the worker until the local map is rebuilt
    const std::unique_lock<std::mutex> paused = loop_closer_.Pause();
    if (!AddLoops_(loop_closer_.Flush(paused), update)) {
        return;
    }
    const gtsam::Pose3 last_before = graph_.LatestPose();
    update.corrected = graph_.Optimize();
    const gtsam::Pose3 last_after = graph_.LatestPose();
    keyframes_.Correct(GraphPoses_());

    // the current pose keeps its place relative to the last keyframe
    const state_ikfom state = frontend_.filter().get_x();
    const gtsam::Pose3 current(gtsam::Rot3(state.rot.toRotationMatrix()), state.pos);
    const gtsam::Pose3 corrected = last_after * last_before.inverse() * current;
    frontend_.CorrectPose(corrected.translation(),
                          Eigen::Quaterniond(corrected.rotation().matrix()));
    RebuildMap_(update);
}

void Estimator::RebuildMap_(GraphUpdate &update) {
    if (!params_.rebuild_map) {
        return;
    }
    SubmapParams params = params_.submap;
    params.voxel_size = params_.frontend.map.voxel_size;    // for matching, not for display
    const ScanCloud::Ptr submap =
        BuildSubmap(keyframes_.Snapshot(), Extrinsic_(),
                    params, params_.num_threads);
    frontend_.RebuildMap(submap->points);
    update.rebuild = GraphUpdate::Rebuild{submap->size(), frontend_.map().NumPoints()};
}

ScanCloud::Ptr Estimator::Submap() const {
    return BuildSubmap(keyframes_.Snapshot(), Extrinsic_(),
                       params_.submap, params_.num_threads);
}

std::vector<PosePoint> Estimator::GraphPoses_() const {
    std::vector<PosePoint> poses(graph_.size());
    for (std::size_t i = 0; i < poses.size(); i++) {
        poses[i] = ToPosePoint(graph_.Pose(i));
    }
    return poses;
}

Extrinsic Estimator::Extrinsic_() const {
    const state_ikfom &state = frontend_.filter().get_x();
    return {state.offset_R_L_I, state.offset_T_L_I};
}

}  // namespace core
}  // namespace fast_lio_sam
