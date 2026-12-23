#ifndef FAST_LIO_SAM_CORE_OPTIMIZATION_POSE_GRAPH_HPP_
#define FAST_LIO_SAM_CORE_OPTIMIZATION_POSE_GRAPH_HPP_

#include <Eigen/Core>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

namespace fast_lio_sam {
namespace core {

constexpr double kPriorVariance{1e-12};         // [rad^2, m^2] first keyframe
constexpr double kOdomRotVariance{1e-6};        // [rad^2] per keyframe step
constexpr double kOdomTransVariance{1e-4};      // [m^2] per keyframe step
constexpr double kRelinearizeThreshold{0.01};   // [rad, m]
constexpr int kExtraUpdates{5};                 // [-] after a loop or position factor

using PoseCovariance = Eigen::Matrix<double, 6, 6>;     // rotation first, frame of the pose

// Graph of the keyframe poses (IMU in the world frame), solved with iSAM2.
// Keyframes are numbered from 0 in the order they are added. Added factors wait
// until Optimize; at a keyframe the order is AddKeyframe, AddPosition, AddLoop.
// Not thread-safe: one thread calls everything.
class PoseGraph {
public:
    PoseGraph();

    // Adds the next keyframe, connected to the one before by the motion from prev to current.
    // The 1st keyframe is fixed at current; prev is not used.
    void AddKeyframe(const gtsam::Pose3 &prev, const gtsam::Pose3 &current);

    // Measured position of the newest keyframe [m], world frame, with its variances [m^2].
    // Returns false and adds nothing without a keyframe or for invalid values.
    bool AddPosition(const Eigen::Vector3d &position, const Eigen::Vector3d &variances);

    // Measured pose of keyframe to in the frame of keyframe from; one variance for all 6 axes.
    // Returns false and adds nothing for unknown keyframes or invalid values; a variance of 0
    // (ICP fitness 0) is invalid, it would make the loop a hard constraint.
    bool AddLoop(int from, int to, const gtsam::Pose3 &rel, double variance);

    // Solves with the added factors. Returns true if a loop or position factor was among them:
    // then the poses of older keyframes have changed. Needs at least 1 keyframe.
    bool Optimize();

    // Results of the last Optimize
    int size() const { return static_cast<int>(estimate_.size()); }
    gtsam::Pose3 Pose(int keyframe) const { return estimate_.at<gtsam::Pose3>(keyframe); }
    gtsam::Pose3 LatestPose() const { return Pose(size() - 1); }
    const PoseCovariance &LatestCovariance() const { return latest_covariance_; }

private:
    gtsam::ISAM2 isam_;
    gtsam::NonlinearFactorGraph new_factors_;
    gtsam::Values new_poses_;
    int num_keyframes_{0};                  // including those waiting for Optimize
    bool corrects_older_poses_{false};      // a loop or position factor is waiting
    gtsam::Values estimate_;
    PoseCovariance latest_covariance_ = PoseCovariance::Zero();
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_OPTIMIZATION_POSE_GRAPH_HPP_
