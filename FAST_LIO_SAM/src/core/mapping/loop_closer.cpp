#include "fast_lio_sam/core/mapping/loop_closer.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/registration/icp.h>

namespace fast_lio_sam {
namespace core {
namespace {

bool IsPositive(const float value) {
    return std::isfinite(value) && value > 0.0f;
}

// Worker period for a frequency [Hz]
std::chrono::steady_clock::duration ToPeriod(const float freq) {
    using Duration = std::chrono::steady_clock::duration;
    const std::chrono::duration<double> period(1.0 / freq);
    // a quarter of the range, so that deadlines can be added to the current time
    if (period < Duration(1) || period > Duration::max() / 4) {
        throw std::invalid_argument("loop closure: no usable period for this frequency");
    }
    return std::chrono::duration_cast<Duration>(period);
}

// Keyframes key - num to key + num in the world frame, downsampled
ScanCloud::Ptr CloudAround(const KeyframeSnapshot &keyframes, const int key,
                           const int num, const LoopCloserParams &params) {
    ScanCloud::Ptr cloud(new ScanCloud());
    const int size = static_cast<int>(keyframes.poses.size());
    for (int i = -num; i <= num; i++) {
        const int near = key + i;
        if (near >= 0 && near < size) {
            *cloud += *TransformCloud(*keyframes.clouds[near],
                                      keyframes.poses[near],
                                      keyframes.extrinsic,
                                      params.num_threads);
        }
    }
    if (cloud->empty()) {
        return cloud;
    }
    ScanCloud::Ptr sparse(new ScanCloud());
    pcl::VoxelGrid<ScanPoint> filter;
    filter.setLeafSize(params.voxel_size, params.voxel_size, params.voxel_size);
    filter.setInputCloud(cloud);
    filter.filter(*sparse);
    return sparse;
}

}  // namespace

gtsam::Pose3 ToPose3(const PosePoint &pose) {
    return gtsam::Pose3(
        gtsam::Rot3::RzRyRx(double(pose.roll), double(pose.pitch), double(pose.yaw)),
        gtsam::Point3(double(pose.x), double(pose.y), double(pose.z)));
}

std::optional<int> FindLoopCandidate(const PoseCloud &poses, const double scan_time,
                                     const float radius, const float min_time_diff) {
    const ScanCloud::Ptr positions = Positions(poses);
    std::vector<int> indices;
    std::vector<float> sq_dist;
    pcl::KdTreeFLANN<ScanPoint> tree;
    tree.setInputCloud(positions);
    tree.radiusSearch(positions->back(), radius, indices, sq_dist, 0);
    const int latest = static_cast<int>(poses.size()) - 1;
    for (const int index : indices) {
        if (std::abs(poses[index].time - scan_time) > min_time_diff) {
            return index == latest ? std::nullopt : std::optional<int>(index);
        }
    }
    return std::nullopt;
}

gtsam::Pose3 CorrectedRelPose(const PosePoint &from, const PosePoint &to,
                              const Eigen::Affine3f &correction) {
    // the clouds are in the world frame, so the correction acts from the left
    const PosePoint corrected = ToPosePoint(correction * ToAffine(from));
    return ToPose3(corrected).between(ToPose3(to));
}

LoopCloser::LoopCloser(const LoopCloserParams &params, const KeyframeStore &keyframes,
                       Observer observer)
    : params_(params), keyframes_(keyframes), observer_(std::move(observer)) {
    if (!params_.enabled) {
        return;
    }
    if (!IsPositive(params_.freq) || !IsPositive(params_.voxel_size)) {
        throw std::invalid_argument("loop closure: frequency and voxel size must be above 0");
    }
    if (params_.search_num < 0) {
        throw std::invalid_argument("loop closure: negative number of neighbours");
    }
    period_ = ToPeriod(params_.freq);
}

LoopCloser::~LoopCloser() {
    Stop();
}

void LoopCloser::Start() {
    if (!params_.enabled || worker_.joinable()) {
        return;
    }
    stop_ = false;      // no worker runs
    worker_ = std::thread(&LoopCloser::Run_, this);
}

void LoopCloser::Stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    stopped_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
}

void LoopCloser::SetScanTime(const double time) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_time_ = time;
}

std::vector<LoopConstraint> LoopCloser::TakeLoops() {
    std::vector<LoopConstraint> loops;
    std::lock_guard<std::mutex> lock(mutex_);
    loops.swap(queue_);
    return loops;
}

std::unique_lock<std::mutex> LoopCloser::Pause() {
    return std::unique_lock<std::mutex>(pass_mutex_);
}

std::vector<LoopConstraint> LoopCloser::Flush(const std::unique_lock<std::mutex> &paused) {
    if (paused.mutex() != &pass_mutex_ || !paused.owns_lock()) {
        throw std::logic_error("LoopCloser: Flush without Pause");
    }
    if (params_.enabled) {
        EvaluateLatest_();
    }
    return TakeLoops();
}

// Passes start on a fixed grid, late ones at once; far behind, the grid starts again
void LoopCloser::Run_() {
    Clock::time_point next = Clock::now();
    while (true) {
        next += period_;
        const Clock::time_point start = next;
        const Clock::time_point now = Clock::now();
        if (now > next + period_) {
            next = now + period_;
        }
        if (!WaitUntil_(start)) {
            return;
        }
        std::lock_guard<std::mutex> pass(pass_mutex_);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stop_) {    // requested while waiting for pass_mutex_
                return;
            }
        }
        EvaluateLatest_();
        observer_(LoopEvent::kPassDone, pass_);
    }
}

bool LoopCloser::WaitUntil_(const Clock::time_point time) {
    std::unique_lock<std::mutex> lock(mutex_);
    return !stopped_.wait_until(lock, time, [this] { return stop_; });
}

void LoopCloser::EvaluateLatest_() {
    {
        std::lock_guard<std::mutex> lock(mutex_);   // keyframes and scan time belong together
        pass_.keyframes = keyframes_.Snapshot();
        pass_.scan_time = scan_time_;
    }
    pass_.source.reset();
    pass_.target.reset();
    pass_.matched = false;
    if (pass_.keyframes.poses.empty()) {
        return;
    }
    const PoseCloud &poses = pass_.keyframes.poses;
    const int latest = static_cast<int>(poses.size()) - 1;
    if (pass_.loops.count(latest) > 0) {
        return;
    }
    const std::optional<int> old = FindLoopCandidate(poses, pass_.scan_time,
                                                     params_.search_radius,
                                                     params_.min_time_diff);
    if (!old) {
        return;
    }
    observer_(LoopEvent::kCandidate, pass_);

    pass_.source = CloudAround(pass_.keyframes, latest, 0, params_);
    pass_.target = CloudAround(pass_.keyframes, *old, params_.search_num, params_);
    pcl::IterativeClosestPoint<ScanPoint, ScanPoint> icp;
    icp.setMaxCorrespondenceDistance(kIcpMaxCorrespondence);
    icp.setMaximumIterations(kIcpMaxIters);
    icp.setTransformationEpsilon(kIcpEpsilon);
    icp.setEuclideanFitnessEpsilon(kIcpEpsilon);
    icp.setRANSACIterations(0);
    icp.setInputSource(pass_.source);
    icp.setInputTarget(pass_.target);
    ScanCloud aligned;
    icp.align(aligned);

    pass_.correction = icp.getFinalTransformation();
    pass_.matched = icp.hasConverged() && !(icp.getFitnessScore() > params_.max_fitness);
    if (pass_.matched) {
        // rounded to float as before, so that the factor keeps its weight
        const float fitness = icp.getFitnessScore();
        pass_.loop = {latest, *old,
                      CorrectedRelPose(poses[latest], poses[*old], pass_.correction), fitness};
    }
    observer_(LoopEvent::kMatch, pass_);
    if (!pass_.matched || !IsValid(pass_.loop)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push_back(pass_.loop);
    }
    pass_.loops[latest] = *old;
}

}  // namespace core
}  // namespace fast_lio_sam
