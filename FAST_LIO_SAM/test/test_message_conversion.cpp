#include <gtest/gtest.h>

#include "fast_lio_sam/ros/message_conversion.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

TEST(MessageConversion, StampsKeepTheirNanoseconds) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = 32;
    stamp.nanosec = 700001000;
    EXPECT_DOUBLE_EQ(StampToSec(stamp), 32.700001);
    EXPECT_EQ(SecToStamp(StampToSec(stamp)), stamp);
}

TEST(MessageConversion, RoundingUpCarriesIntoTheSeconds) {
    const builtin_interfaces::msg::Time stamp = SecToStamp(1.9999999999);
    EXPECT_EQ(stamp.sec, 2);
    EXPECT_EQ(stamp.nanosec, 0u);
}

TEST(MessageConversion, ImuFieldsAreNotMixedUp) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp.sec = 5;
    msg.header.stamp.nanosec = 500000000;
    msg.linear_acceleration.x = 1.0;
    msg.linear_acceleration.y = 2.0;
    msg.linear_acceleration.z = 3.0;
    msg.angular_velocity.x = 4.0;
    msg.angular_velocity.y = 5.0;
    msg.angular_velocity.z = 6.0;
    const core::ImuSample sample = ToImuSample(msg);
    EXPECT_DOUBLE_EQ(sample.time, 5.5);
    EXPECT_EQ(sample.acc, Eigen::Vector3d(1.0, 2.0, 3.0));
    EXPECT_EQ(sample.gyro, Eigen::Vector3d(4.0, 5.0, 6.0));
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
