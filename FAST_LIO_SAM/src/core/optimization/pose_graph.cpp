#include "fast_lio_sam/core/optimization/pose_graph.hpp"

#include <cmath>

#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace fast_lio_sam {
namespace core {
namespace {

using gtsam::noiseModel::Diagonal;

gtsam::ISAM2Params Isam2Params() {
    gtsam::ISAM2Params params;
    params.relinearizeThreshold = kRelinearizeThreshold;
    params.relinearizeSkip = 1;
    return params;
}

Diagonal::shared_ptr OdometryNoise() {
    gtsam::Vector6 variances;   // rotation first
    variances << kOdomRotVariance, kOdomRotVariance, kOdomRotVariance,
                 kOdomTransVariance, kOdomTransVariance, kOdomTransVariance;
    return Diagonal::Variances(variances);
}

}  // namespace

PoseGraph::PoseGraph() : isam_(Isam2Params()) {}

void PoseGraph::AddKeyframe(const gtsam::Pose3 &prev, const gtsam::Pose3 &current) {
    const int key = num_keyframes_;
    if (key == 0) {
        new_factors_.add(gtsam::PriorFactor<gtsam::Pose3>(
            key, current, Diagonal::Variances(gtsam::Vector6::Constant(kPriorVariance))));
    } else {
        new_factors_.add(gtsam::BetweenFactor<gtsam::Pose3>(
            key - 1, key, prev.between(current), OdometryNoise()));
    }
    new_poses_.insert(key, current);
    num_keyframes_++;
}

bool PoseGraph::AddPosition(const Eigen::Vector3d &position, const Eigen::Vector3d &variances) {
    const bool valid = position.allFinite() &&
                       variances.allFinite() && variances.minCoeff() > 0.0;
    if (num_keyframes_ == 0 || !valid) {
        return false;
    }
    new_factors_.add(gtsam::GPSFactor(num_keyframes_ - 1, position,
                                      Diagonal::Variances(variances)));
    corrects_older_poses_ = true;
    return true;
}

bool PoseGraph::AddLoop(int from, int to, const gtsam::Pose3 &rel, const double variance) {
    const bool known = from >= 0 && from < num_keyframes_ &&
                       to >= 0 && to < num_keyframes_;
    const bool valid = rel.matrix().allFinite() && std::isfinite(variance) &&
                       variance > 0.0;
    if (!known || from == to || !valid) {
        return false;
    }
    new_factors_.add(gtsam::BetweenFactor<gtsam::Pose3>(
        from, to, rel, Diagonal::Variances(gtsam::Vector6::Constant(variance))));
    corrects_older_poses_ = true;
    return true;
}

bool PoseGraph::Optimize() {
    isam_.update(new_factors_, new_poses_);
    isam_.update();
    if (corrects_older_poses_) {
        for (int i = 0; i < kExtraUpdates; i++) {
            isam_.update();
        }
    }
    new_factors_.resize(0);     // iSAM2 keeps them
    new_poses_.clear();

    estimate_ = isam_.calculateBestEstimate();
    latest_covariance_ = isam_.marginalCovariance(estimate_.size() - 1);
    const bool corrected = corrects_older_poses_;
    corrects_older_poses_ = false;
    return corrected;
}

}  // namespace core
}  // namespace fast_lio_sam
