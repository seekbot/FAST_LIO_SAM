#ifndef FAST_LIO_SAM_CORE_ESTIMATION_IMU_PROCESSOR_HPP_
#define FAST_LIO_SAM_CORE_ESTIMATION_IMU_PROCESSOR_HPP_

#include <optional>
#include <vector>

#include <Eigen/Core>

#include "fast_lio_sam/core/common/measurement.hpp"
#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/estimation/filter_state.hpp"

namespace fast_lio_sam {
namespace core {

constexpr double kGravity = 9.81;       // [m/s^2]
constexpr int kMinInitSamples = 20;     // [-] IMU samples averaged at standstill, at least

struct ImuProcessorParams {
    double gyr_cov{0.1};            // [(rad/s)^2] gyroscope noise
    double acc_cov{0.1};            // [(m/s^2)^2] accelerometer noise
    double b_gyr_cov{0.0001};       // [(rad/s^2)^2] gyroscope bias random walk
    double b_acc_cov{0.0001};       // [(m/s^3)^2] accelerometer bias random walk
    Eigen::Matrix3d extrinsic_rot = Eigen::Matrix3d::Identity();    // LiDAR to IMU
    Eigen::Vector3d extrinsic_trans = Eigen::Vector3d::Zero();      // [m] LiDAR -> IMU
};

// Initializes the filter from IMU samples at standstill; afterwards predicts the filter to each
// scan end and moves every point of the scan to that instant.
class ImuProcessor {
public:
    explicit ImuProcessor(const ImuProcessorParams &params);

    // out: the deskewed scan in the LiDAR frame at the scan end; empty while initializing.
    // Returns false if the group has no IMU sample newer than the last prediction: out is empty and
    // the filter unchanged. The next prediction starts where the last one ended, with one averaged
    // input across the gap.
    bool Process(const MeasureGroup &group, Filter &filter, ScanCloud &out);

    bool initialized() const { return num_init_samples_ >= kMinInitSamples; }

private:
    // Predicted motion at one instant of the scan, world frame except gyro
    struct ImuPose {
        double offset_time;     // [s] since the scan start, negative before it
        Eigen::Vector3d acc;    // [m/s^2] over the interval ending here
        Eigen::Vector3d gyro;   // [rad/s] over the interval ending here, IMU frame
        Eigen::Vector3d vel;    // [m/s]
        Eigen::Vector3d pos;    // [m]
        Eigen::Matrix3d rot;    // IMU -> world
    };

    void Initialize_(const MeasureGroup &group, Filter &filter);
    void Predict_(const MeasureGroup &group, Filter &filter);
    void Deskew_(const state_ikfom &end_state, ScanCloud &cloud) const;

    ImuProcessorParams params_;
    Eigen::Matrix<double, 12, 12> noise_;   // order: gyro, acc, gyro bias, acc bias
    int num_init_samples_{0};
    Eigen::Vector3d mean_acc_ = Eigen::Vector3d::Zero();    // [m/s^2] at standstill
    Eigen::Vector3d mean_gyro_ = Eigen::Vector3d::Zero();   // [rad/s] at standstill
    ImuSample last_imu_;                    // last sample of the prev group
    std::optional<double> last_scan_end_;   // [s] empty until the first pred.
    bool after_gap_{false};                 // the prev group was skipped
    std::vector<ImuPose> poses_;            // of the current scan, in time order
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_ESTIMATION_IMU_PROCESSOR_HPP_
