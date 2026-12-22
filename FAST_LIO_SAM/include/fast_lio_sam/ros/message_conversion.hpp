#ifndef FAST_LIO_SAM_ROS_MESSAGE_CONVERSION_HPP_
#define FAST_LIO_SAM_ROS_MESSAGE_CONVERSION_HPP_

#include <builtin_interfaces/msg/time.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "fast_lio_sam/core/common/measurement.hpp"

namespace fast_lio_sam {
namespace ros {

// [s] with the arithmetic of ROS 1's ros::Time::toSec()
double StampToSec(const builtin_interfaces::msg::Time &stamp);

// Arithmetic of ROS 1's ros::Time::fromSec() (floor, then round the rest); t in [s]
builtin_interfaces::msg::Time SecToStamp(double t);

core::ImuSample ToImuSample(const sensor_msgs::msg::Imu &msg);

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_MESSAGE_CONVERSION_HPP_
