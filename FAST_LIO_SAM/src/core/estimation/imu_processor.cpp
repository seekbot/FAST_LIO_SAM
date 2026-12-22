#include "fast_lio_sam/core/estimation/imu_processor.hpp"

#include <algorithm>

#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

constexpr double kMsPerS{1000.0};

// Initial variances of the error state
constexpr double kInitVarDefault{1.0};          // position, attitude, velocity
constexpr double kInitVarExtrinsic{0.00001};    // rotation and translation
constexpr double kInitVarGyroBias{0.0001};
constexpr double kInitVarAccBias{0.001};
constexpr double kInitVarGravity{0.00001};

bool EarlierPoint(const ScanPoint &a, const ScanPoint &b) {
    return a.curvature < b.curvature;
}

}  // namespace

ImuProcessor::ImuProcessor(const ImuProcessorParams &params) : params_(params) {
    noise_.setZero();
    noise_.block<3, 3>(0, 0).diagonal().setConstant(params_.gyr_cov);
    noise_.block<3, 3>(3, 3).diagonal().setConstant(params_.acc_cov);
    noise_.block<3, 3>(6, 6).diagonal().setConstant(params_.b_gyr_cov);
    noise_.block<3, 3>(9, 9).diagonal().setConstant(params_.b_acc_cov);
}

bool ImuProcessor::Process(const MeasureGroup &group, Filter &filter, ScanCloud &out) {
    out.clear();
    // Samples are in time order: if the last one is not newer, none is
    if (group.imu.empty() ||
        (last_scan_end_ && group.imu.back().time <= *last_scan_end_)) {
        after_gap_ = initialized();
        return false;
    }
    if (!initialized()) {
        Initialize_(group, filter);
        return true;
    }
    Predict_(group, filter);
    out = *group.lidar;
    std::sort(out.points.begin(), out.points.end(), EarlierPoint);
    Deskew_(filter.get_x(), out);
    return true;
}

// Gravity and gyroscope bias from the mean sample; the robot must stand still
void ImuProcessor::Initialize_(const MeasureGroup &group, Filter &filter) {
    for (const ImuSample &imu : group.imu) {
        num_init_samples_++;
        mean_acc_ += (imu.acc - mean_acc_) / num_init_samples_;
        mean_gyro_ += (imu.gyro - mean_gyro_) / num_init_samples_;
    }
    last_imu_ = group.imu.back();

    state_ikfom state = filter.get_x();
    state.grav = S2(-mean_acc_ / mean_acc_.norm() * kGravity);
    state.bg = mean_gyro_;
    state.offset_T_L_I = params_.extrinsic_trans;
    state.offset_R_L_I = params_.extrinsic_rot;
    filter.change_x(state);

    // Error state: pos 0, rot 3, extrinsic rot 6 and trans 9, vel 12, bg 15, ba 18, grav 21
    Filter::cov cov = Filter::cov::Identity() * kInitVarDefault;
    cov.diagonal().segment<6>(6).setConstant(kInitVarExtrinsic);
    cov.diagonal().segment<3>(15).setConstant(kInitVarGyroBias);
    cov.diagonal().segment<3>(18).setConstant(kInitVarAccBias);
    cov.diagonal().segment<2>(21).setConstant(kInitVarGravity);
    filter.change_P(cov);
}

// Predicts the filter to the scan end and keeps the pose at each IMU sample.
// The first interval starts at the prev scan end or, before any scan, at the last sample
// used for initialization.
void ImuProcessor::Predict_(const MeasureGroup &group, Filter &filter) {
    state_ikfom state = filter.get_x();
    // Without a gap the previous scan end counts as the scan start (upstream's convention)
    const double state_time = last_scan_end_.value_or(last_imu_.time);
    const double offset_time = after_gap_ ? state_time - group.lidar_beg_time : 0.0;
    after_gap_ = false;
    poses_.clear();
    poses_.push_back({offset_time, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
                      state.vel, state.pos, state.rot.toRotationMatrix()});
    input_ikfom input;
    ImuSample head = last_imu_;
    for (const ImuSample &tail : group.imu) {
        if (last_scan_end_ && tail.time < *last_scan_end_) {
            head = tail;
            continue;
        }
        const Eigen::Vector3d gyro = 0.5 * (head.gyro + tail.gyro);
        Eigen::Vector3d acc = 0.5 * (head.acc + tail.acc);
        acc = acc * kGravity / mean_acc_.norm();    // scale so that standstill reads kGravity

        const bool starts_at_scan_end = last_scan_end_ && head.time < *last_scan_end_;
        double dt = tail.time - (starts_at_scan_end ? *last_scan_end_ : head.time);
        input.acc = acc;
        input.gyro = gyro;
        filter.predict(dt, noise_, input);

        state = filter.get_x();
        const Eigen::Vector3d gyro_unbiased = gyro - state.bg;
        Eigen::Vector3d acc_world = state.rot * (acc - state.ba);
        for (int i = 0; i < 3; i++) {
            acc_world[i] += state.grav[i];
        }
        poses_.push_back({tail.time - group.lidar_beg_time, acc_world,
                          gyro_unbiased, state.vel,
                          state.pos, state.rot.toRotationMatrix()});
        head = tail;
    }

    double dt = group.lidar_end_time - group.imu.back().time;
    filter.predict(dt, noise_, input);
    last_imu_ = group.imu.back();
    last_scan_end_ = group.lidar_end_time;
}

// Moves each point to the LiDAR frame at the scan end, last point first; cloud sorted by time
void ImuProcessor::Deskew_(const state_ikfom &end_state, ScanCloud &cloud) const {
    if (cloud.points.empty()) {
        return;
    }
    auto point = cloud.points.end() - 1;
    for (auto tail = poses_.end() - 1; tail != poses_.begin(); tail--) {
        const auto head = tail - 1;
        for (; point->curvature / kMsPerS > head->offset_time; point--) {
            const double dt = point->curvature / kMsPerS - head->offset_time;
            const Eigen::Matrix3d rot(head->rot * Exp(tail->gyro, dt));
            const Eigen::Vector3d trans(head->pos + head->vel * dt +
                                        0.5 * tail->acc * dt * dt -
                                        end_state.pos);  // from the IMU position at the end
            const Eigen::Vector3d p(point->x, point->y, point->z);
            const Eigen::Vector3d p_end =
                end_state.offset_R_L_I.conjugate() * (
                    end_state.rot.conjugate() * (
                        rot * (end_state.offset_R_L_I * p + end_state.offset_T_L_I) +
                        trans) - end_state.offset_T_L_I);
            point->x = p_end(0);
            point->y = p_end(1);
            point->z = p_end(2);
            if (point == cloud.points.begin()) {
                break;  // known defect: ends only this loop, see README
            }
        }
    }
}

}  // namespace core
}  // namespace fast_lio_sam
