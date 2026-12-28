#include "fast_lio_sam/ros/extrinsic_lookup.hpp"

#include <stdexcept>

#include <geometry_msgs/msg/transform.hpp>

namespace fast_lio_sam {
namespace ros {

bool AcceptFrame(const std::string &sensor, const std::string &frame, std::string &expected) {
    if (expected.empty()) {
        if (frame.empty()) {
            throw std::runtime_error("the first " + sensor + " message has an empty frame_id");
        }
        expected = frame;
    }
    return frame == expected;
}

std::optional<core::Extrinsic> LookupExtrinsic(const tf2::BufferCore &transforms,
                                               const std::string &imu_frame,
                                               const std::string &lidar_frame,
                                               std::string &reason) {
    if (imu_frame == lidar_frame) {
        throw std::runtime_error("IMU & LiDAR messages have the same frame_id " +
                                 imu_frame + ", no extrinsic can be looked up");
    }
    if (!transforms.canTransform(imu_frame, lidar_frame, tf2::TimePointZero, &reason)) {
        return std::nullopt;
    }
    const geometry_msgs::msg::Transform transform =
        transforms.lookupTransform(imu_frame, lidar_frame, tf2::TimePointZero).transform;
    const auto &t = transform.translation;
    const auto &q = transform.rotation;     // tf2 refuses norms that are not about 1
    core::Extrinsic extrinsic;
    extrinsic.trans << t.x, t.y, t.z;
    extrinsic.rot = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized();
    if (!extrinsic.trans.allFinite()) {
        reason = "the translation is not finite";
        return std::nullopt;
    }
    return extrinsic;
}

std::optional<core::Extrinsic> LookupExtrinsicInTime(
    const tf2::BufferCore &transforms, const std::string &imu_frame,
    const std::string &lidar_frame, const std::chrono::steady_clock::duration waited) {
    std::string reason = "no IMU message received";
    std::optional<core::Extrinsic> extrinsic;
    if (!imu_frame.empty()) {
        extrinsic = LookupExtrinsic(transforms, imu_frame, lidar_frame, reason);
    }
    if (waited < kExtrinsicTimeout) {
        return extrinsic;
    }
    if (extrinsic) {
        reason = "it came too late";
    }
    throw std::runtime_error("no extrinsic of LiDAR frame '" + lidar_frame + "' in IMU frame '" +
                             imu_frame + "' on /tf_static in time: " + reason);
}

}  // namespace ros
}  // namespace fast_lio_sam
