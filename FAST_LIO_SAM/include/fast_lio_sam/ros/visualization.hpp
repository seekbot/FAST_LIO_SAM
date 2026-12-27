#ifndef FAST_LIO_SAM_ROS_VISUALIZATION_HPP_
#define FAST_LIO_SAM_ROS_VISUALIZATION_HPP_

#include <string>

#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/estimation/filter_state.hpp"
#include "fast_lio_sam/core/mapping/keyframe_store.hpp"
#include "fast_lio_sam/core/mapping/loop_closer.hpp"

namespace fast_lio_sam {
namespace ros {

// Frame names of upstream
inline const std::string kMapFrame{"camera_init"};
inline const std::string kBodyFrame{"body"};        // IMU

// time: stamp of the message [s]
sensor_msgs::msg::PointCloud2 ToCloudMsg(const core::ScanCloud &cloud, double time,
                                         const std::string &frame);

// All keyframes at their current poses, each with its own time
nav_msgs::msg::Path KeyframePath(const core::PoseCloud &poses, double time);

// The keyframes of loops found so far as spheres, and a line for each loop
visualization_msgs::msg::MarkerArray LoopMarkers(const core::LoopPass &pass);

// Position and intensity of a scan in the LiDAR frame, moved to the IMU or the map frame
core::ScanCloud ToImuFrame(const core::ScanCloud &scan, const core::state_ikfom &state);
core::ScanCloud ToMapFrame(const core::ScanCloud &scan, const core::state_ikfom &state);

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_VISUALIZATION_HPP_
