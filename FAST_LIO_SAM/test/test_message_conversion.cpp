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

// Body turned by 90 deg about z: its x axis is the map's y axis, its y axis the map's -x axis
TEST(MessageConversion, CovarianceGetsFixedAxes) {
    Eigen::Matrix<double, 6, 6> cov = Eigen::Matrix<double, 6, 6>::Zero();
    cov.diagonal() << 1.0, 2.0, 3.0, 4.0, 5.0, 6.0;
    cov(0, 3) = cov(3, 0) = 0.5;        // position x with rotation about the body's x axis
    cov(1, 4) = cov(4, 1) = 0.25;       // position y with rotation about the body's y axis
    Eigen::Matrix3d rot;
    rot << 0, -1, 0, 1, 0, 0, 0, 0, 1;

    Eigen::Matrix<double, 6, 6> expected = Eigen::Matrix<double, 6, 6>::Zero();
    expected.diagonal() << 1.0, 2.0, 3.0, 5.0, 4.0, 6.0;
    expected(0, 4) = expected(4, 0) = 0.5;
    expected(1, 3) = expected(3, 1) = -0.25;
    const std::array<double, 36> out = ToPoseCovariance(cov, rot);
    for (int row = 0; row < 6; row++) {
        for (int col = 0; col < 6; col++) {
            EXPECT_DOUBLE_EQ(out[row * 6 + col], expected(row, col)) << row << ", " << col;
        }
    }

    // Deliberate asymmetry to verify row-major serialization
    cov(0, 3) += 1e-10;
    const auto layout = ToPoseCovariance(cov, Eigen::Matrix3d::Identity());
    EXPECT_DOUBLE_EQ(layout[3], cov(0, 3));
    EXPECT_DOUBLE_EQ(layout[18], cov(3, 0));
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
