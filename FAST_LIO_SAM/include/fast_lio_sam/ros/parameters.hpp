#ifndef FAST_LIO_SAM_ROS_PARAMETERS_HPP_
#define FAST_LIO_SAM_ROS_PARAMETERS_HPP_

#include <string>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>

#include "fast_lio_sam/core/preprocessing/lidar_preprocessor.hpp"
#include "fast_lio_sam/core/runtime/estimator.hpp"

namespace fast_lio_sam {
namespace ros {

constexpr double kRotationTolerance{1e-3};      // [-] max |R^T R - I| entry and |det R - 1|

// Parameters of the node; names and defaults are upstream's
struct NodeParams {
    std::string lidar_topic{"/livox/lidar"};
    std::string imu_topic{"/livox/imu"};
    std::string gnss_topic{"/gps/fix"};
    int lidar_type{1};                  // see LidarType; the default is refused
    core::LidarPreprocessorParams preprocessor;
    core::EstimatorParams estimator;
    core::Extrinsic extrinsic;          // LiDAR pose in the IMU frame
    // GNSS build only: north, east, down frame of the positions in the map frame
    Eigen::Matrix3d gnss_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d gnss_trans = Eigen::Vector3d::Zero();       // [m]
    bool publish_paths{true};
    bool publish_scan{true};            // false: neither of the 2 scan clouds
    bool publish_dense_scan{true};      // world frame: all points, not the downsampled
    bool publish_body_scan{true};       // also in the IMU frame
    std::string save_dir{"/Downloads/LOAM/"};  // below $HOME
};

// Declares and reads all parameters. Throws std::invalid_argument for an
// unsupported LiDAR, an invalid extrinsic, or a removed feature that the
// configuration still enables.
NodeParams LoadParams(rclcpp::Node &node);

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_PARAMETERS_HPP_
