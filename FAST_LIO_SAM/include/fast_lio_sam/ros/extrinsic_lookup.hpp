#ifndef FAST_LIO_SAM_ROS_EXTRINSIC_LOOKUP_HPP_
#define FAST_LIO_SAM_ROS_EXTRINSIC_LOOKUP_HPP_

#include <chrono>
#include <optional>
#include <string>

#include <tf2/buffer_core.hpp>

#include "fast_lio_sam/core/mapping/keyframe_store.hpp"

namespace fast_lio_sam {
namespace ros {

constexpr std::chrono::seconds kExtrinsicTimeout{10};   // after the first LiDAR message

// True if frame is the one of the sensor's first message, which sets expected. Throws
// std::runtime_error if the first message has no frame name.
bool AcceptFrame(const std::string &sensor, const std::string &frame, std::string &expected);

// LiDAR pose in the IMU frame; nothing, and the reason, while the transforms do not connect the
// frames. Throws std::runtime_error for equal names: tf2 would return the identity without
// knowing the frame.
std::optional<core::Extrinsic> LookupExtrinsic(const tf2::BufferCore &transforms,
                                               const std::string &imu_frame,
                                               const std::string &lidar_frame,
                                               std::string &reason);

// The same at startup; imu_frame is empty until an IMU message came. waited: since the first
// LiDAR message. From kExtrinsicTimeout on it throws std::runtime_error, even if the extrinsic
// is there by now.
std::optional<core::Extrinsic> LookupExtrinsicInTime(const tf2::BufferCore &transforms,
                                                     const std::string &imu_frame,
                                                     const std::string &lidar_frame,
                                                     std::chrono::steady_clock::duration waited);

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_EXTRINSIC_LOOKUP_HPP_
