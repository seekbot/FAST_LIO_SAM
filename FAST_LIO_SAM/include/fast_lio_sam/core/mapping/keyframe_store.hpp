#ifndef FAST_LIO_SAM_CORE_MAPPING_KEYFRAME_STORE_HPP_
#define FAST_LIO_SAM_CORE_MAPPING_KEYFRAME_STORE_HPP_

#include <mutex>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "fast_lio_sam/core/common/point_types.hpp"

namespace fast_lio_sam {
namespace core {

using PoseCloud = pcl::PointCloud<PosePoint>;

// LiDAR pose in the IMU frame: p_imu = rot * p_lidar + trans
struct Extrinsic {
    Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d trans = Eigen::Vector3d::Zero();    // [m]
};

// Consistent copy of all keyframes; the clouds are shared, not copied
struct KeyframeSnapshot {
    PoseCloud poses;                            // IMU poses in the world frame
    std::vector<ScanCloud::ConstPtr> clouds;    // deskewed scans, LiDAR frame, one per pose
    Extrinsic extrinsic;                        // of the latest keyframe
};

// Keyframe poses, clouds and the latest extrinsic.
// Safe to use from several threads: each call is one step for the others,
// so no snapshot shows a half-finished change.
class KeyframeStore {
public:
    // Adds a keyframe and, after a graph correction, replaces the poses of all keyframes.
    // corrected: empty, or one pose per keyframe including the new one. The index of
    // the keyframe is set here; the cloud must not be changed afterwards.
    // Throws std::invalid_argument for a missing cloud or a wrong size, without any change.
    void Publish(const PosePoint &pose, const ScanCloud::ConstPtr &cloud,
                 const Extrinsic &extrinsic, const std::vector<PosePoint> &corrected);

    // Replaces the poses of all keyframes; index and time stay.
    // Throws std::invalid_argument for a wrong size without any change.
    void Correct(const std::vector<PosePoint> &corrected);

    KeyframeSnapshot Snapshot() const;
    bool empty() const { return size() == 0; }
    int size() const;
    PosePoint last() const;     // throws std::out_of_range if empty

private:
    void Correct_(const std::vector<PosePoint> &corrected);     // caller holds mutex_
    mutable std::mutex mutex_;
    KeyframeSnapshot keyframes_;
};

// Same as pcl::getTransformation and pcl::getTranslationAndEulerAngles, in float throughout.
// PCL's sin and asin are float or double, depending on the headers included before.
Eigen::Affine3f ToAffine(const PosePoint &pose);
PosePoint ToPosePoint(const Eigen::Affine3f &transform);    // intensity and time are 0

// True if the motion since the last keyframe reaches min_dist [m] or,
// in roll, pitch or yaw, min_angle [rad]
bool IsNewKeyframe(const PosePoint &last, const PosePoint &now,
                   float min_dist, float min_angle);

// Positions of the poses, with the keyframe index as intensity
ScanCloud::Ptr Positions(const PoseCloud &poses);

// Keyframe cloud in the world frame; keeps position and intensity of the points
ScanCloud::Ptr TransformCloud(const ScanCloud &cloud, const PosePoint &pose,
                              const Extrinsic &extrinsic, int num_threads);

struct SubmapParams {
    float radius{1000.0f};          // [m] around the latest keyframe
    float keyframe_spacing{10.0f};  // [m] one keyframe is used per cell of this size
    float voxel_size{1.0f};         // [m] downsampling of the submap
};

// World-frame map of the keyframes around the latest one; needs at least one keyframe.
// Each cell uses the keyframe nearest to the mean position of its keyframes within the radius.
ScanCloud::Ptr BuildSubmap(const KeyframeSnapshot &keyframes, const Extrinsic &extrinsic,
                           const SubmapParams &params, int num_threads);

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_MAPPING_KEYFRAME_STORE_HPP_
