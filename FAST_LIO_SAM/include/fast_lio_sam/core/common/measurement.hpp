#ifndef FAST_LIO_SAM_CORE_COMMON_MEASUREMENT_HPP_
#define FAST_LIO_SAM_CORE_COMMON_MEASUREMENT_HPP_

#include <deque>

#include <Eigen/Core>

#include "fast_lio_sam/core/common/point_types.hpp"

namespace fast_lio_sam {
namespace core {

struct ImuSample {
    double time{0.0};       // [s]
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();  // [m/s^2] specific force, IMU frame
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero(); // [rad/s] IMU frame
};

struct GnssMeasurement {
    double time{0.0};                               // [s]
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();  // [m] map frame
    Eigen::Vector3d vars = Eigen::Vector3d::Zero(); // [m^2]
};

// One scan & the IMU samples since the previous one, in time order, none after the scan end
struct MeasureGroup {
    double lidar_beg_time{0.0};     // [s]
    double lidar_end_time{0.0};     // [s]
    ScanCloud::Ptr lidar = ScanCloud::Ptr(new ScanCloud());
    std::deque<ImuSample> imu;
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_COMMON_MEASUREMENT_HPP_
