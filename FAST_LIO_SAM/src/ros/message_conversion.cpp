#include "fast_lio_sam/ros/message_conversion.hpp"

#include <cmath>
#include <cstdint>

namespace fast_lio_sam {
namespace ros {
namespace {

constexpr uint32_t kNsPerS{1000000000u};

}  // namespace

double StampToSec(const builtin_interfaces::msg::Time &stamp) {
    return static_cast<double>(stamp.sec) + 1e-9 *
           static_cast<double>(stamp.nanosec);
}

builtin_interfaces::msg::Time SecToStamp(const double t) {
    const int64_t sec = static_cast<int64_t>(std::floor(t));
    const uint32_t nsec = static_cast<uint32_t>(std::round((t - sec) * 1e9));
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(sec + nsec / kNsPerS);
    stamp.nanosec = nsec % kNsPerS;
    return stamp;
}

core::ImuSample ToImuSample(const sensor_msgs::msg::Imu &msg) {
    core::ImuSample sample;
    sample.time = StampToSec(msg.header.stamp);
    sample.acc << msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z;
    sample.gyro << msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z;
    return sample;
}

std::array<double, 36> ToPoseCovariance(const Eigen::Matrix<double, 6, 6> &cov,
                                        const Eigen::Matrix3d &rot) {
    Eigen::Matrix<double, 6, 6> to_fixed = Eigen::Matrix<double, 6, 6>::Identity();
    to_fixed.block<3, 3>(3, 3) = rot;
    std::array<double, 36> out;
    Eigen::Map<Eigen::Matrix<double, 6, 6, Eigen::RowMajor>> fixed(out.data());
    fixed = to_fixed * cov * to_fixed.transpose();
    return out;
}

}  // namespace ros
}  // namespace fast_lio_sam
