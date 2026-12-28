#ifndef FAST_LIO_SAM_ROS_LIDAR_CONVERSION_HPP_
#define FAST_LIO_SAM_ROS_LIDAR_CONVERSION_HPP_

#include <sensor_msgs/msg/point_cloud2.hpp>

#include "fast_lio_sam/core/preprocessing/lidar_preprocessor.hpp"

namespace fast_lio_sam {
namespace ros {

// Values of the parameter preprocess.lidar_type; 1 (Livox) is not supported.
// kSnapshot: all points measured at the message stamp, e.g. Gazebo's gpu_lidar
enum LidarType { kVelodyne = 2, kOuster = 3, kRobosense = 4, kSnapshot = 5 };

bool IsSupportedLidar(int lidar_type);

// Reads the message as lidar_type's point layout and preprocesses it into out.
// Throws std::invalid_argument for an unsupported type.
void PreprocessScan(const sensor_msgs::msg::PointCloud2 &msg, int lidar_type,
                    const core::LidarPreprocessor &preprocessor, core::ScanCloud &out);

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_LIDAR_CONVERSION_HPP_
