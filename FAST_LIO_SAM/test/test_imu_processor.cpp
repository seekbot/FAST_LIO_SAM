#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

#include "fast_lio_sam/core/estimation/imu_processor.hpp"
#include "fast_lio_sam/core/estimation/process_model.hpp"
#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kImuPeriod = 0.005;    // [s]
constexpr double kPhase = 0.4;          // [-] scan ends this part of a period after a sample
constexpr double kScanPeriod = 0.1;     // [s]
constexpr double kStart = 100.0;        // [s] start of the first scan

// Known motion: standstill until move_start, then constant world acceleration and body rate.
// World = IMU frame at standstill, gravity along -x (IMU x axis up, as on the Husky).
struct Motion {
    double move_start = 0.0;                                // [s]
    Vector3d acc = Vector3d::Zero();                        // [m/s^2] world
    Vector3d gyro = Vector3d::Zero();                       // [rad/s] body
    Vector3d gravity = Vector3d(-kGravity, 0.0, 0.0);       // [m/s^2] world

    double Moving(const double t) const { return std::max(0.0, t - move_start); }
    Matrix3d Rot(const double t) const { return Exp(gyro, Moving(t)); }
    Vector3d Pos(const double t) const { return 0.5 * acc * Moving(t) * Moving(t); }
    ImuSample Sample(const double t) const {
        const bool moving = t >= move_start;
        ImuSample imu;
        imu.time = t;
        imu.acc = Rot(t).transpose() * ((moving ? acc : Vector3d::Zero()) - gravity);
        imu.gyro = moving ? gyro : Vector3d::Zero();
        return imu;
    }
};

void NoMeasurement(state_ikfom &, esekfom::dyn_share_datastruct<double> &) {}

class ImuProcessorTest : public ::testing::Test {
protected:
    ImuProcessorTest() {
        double limit[23] = {};
        filter_.init_dyn_share(ProcessModel, ProcessModelJacobianX, ProcessModelJacobianW,
                               NoMeasurement, 1, limit);
        // Rotated and shifted LiDAR, so that a missing or swapped extrinsic is visible
        Matrix3d rot;
        rot << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
        extrinsic_.rot = rot;
        extrinsic_.trans << 0.26, 0.4, -0.1088;
    }

    ImuProcessor Processor() const {
        ImuProcessor processor{ImuProcessorParams()};
        processor.SetExtrinsic(extrinsic_);
        return processor;
    }

    // Group for scan k with IMU samples up to the scan end; points sample a fixed world landmark
    MeasureGroup Group(const int k, const int num_points) const {
        MeasureGroup group;
        group.lidar_beg_time = kStart + k * kScanPeriod;
        group.lidar_end_time = group.lidar_beg_time + kScanPeriod;
        const int per_scan = std::lround(kScanPeriod / kImuPeriod);
        for (int i = 1; i <= per_scan; i++) {
            group.imu.push_back(motion_.Sample(kStart + (k * per_scan + i - kPhase) * kImuPeriod));
        }
        for (int i = 1; i <= num_points; i++) {
            const double offset = kScanPeriod * i / num_points;
            const Vector3d p = ToLidar(landmark_, group.lidar_beg_time + offset);
            ScanPoint point;
            point.x = p.x();
            point.y = p.y();
            point.z = p.z();
            point.curvature = 1000.0 * offset;
            group.lidar->push_back(point);
        }
        return group;
    }

    Vector3d ToLidar(const Vector3d &world, const double t) const {
        const Vector3d imu = motion_.Rot(t).transpose() * (world - motion_.Pos(t));
        return extrinsic_.rot.conjugate() * (imu - extrinsic_.trans);
    }

    Extrinsic extrinsic_;
    Motion motion_;
    Vector3d landmark_ = Vector3d(3.0, 8.0, -4.0);
    Filter filter_;
};

TEST_F(ImuProcessorTest, InitialisesGravityAndGyroBiasAtStandstill) {
    motion_.move_start = 1e9;
    MeasureGroup group = Group(0, 1);
    for (ImuSample &imu : group.imu) {
        imu.gyro = Vector3d(0.01, -0.02, 0.03);
        imu.acc *= 1.02;    // a scale error must not change the size of gravity
    }
    ImuProcessor processor = Processor();
    EXPECT_FALSE(processor.initialized());
    ScanCloud out;
    processor.Process(group, filter_, out);
    EXPECT_TRUE(processor.initialized());
    EXPECT_TRUE(out.empty());
    const state_ikfom state = filter_.get_x();
    for (int i = 0; i < 3; i++) {
        EXPECT_NEAR(state.grav[i], motion_.gravity[i], 2e-3);   // IKFoM's length is 9.809
        EXPECT_NEAR(state.bg[i], group.imu[0].gyro[i], 1e-12);
        EXPECT_NEAR(state.offset_T_L_I[i], extrinsic_.trans[i], 1e-12);
    }
}

// The scan end pose must follow the motion, and the landmark must become one point
TEST_F(ImuProcessorTest, KnownMotionWithExtrinsicIsPredictedAndDeskewed) {
    // Midway between two samples
    motion_.move_start = kStart + 2 * kScanPeriod - (kPhase + 0.5) * kImuPeriod;
    motion_.acc = Vector3d(0.5, 2.0, -1.0);
    motion_.gyro = Vector3d(0.3, -0.2, 0.8);
    ImuProcessor processor = Processor();
    ScanCloud out;
    processor.Process(Group(0, 1), filter_, out);
    processor.Process(Group(1, 1), filter_, out);
    for (int k = 2; k <= 4; k++) {
        const MeasureGroup group = Group(k, 50);
        processor.Process(group, filter_, out);
        const double end = group.lidar_end_time;
        const state_ikfom state = filter_.get_x();
        const Vector3d pos_error = state.pos - motion_.Pos(end);
        const Matrix3d rot_error = motion_.Rot(end).transpose() * state.rot.toRotationMatrix();
        EXPECT_LT(pos_error.norm(), 4e-3) << k;     // [m] IKFoM integrates to first order
        EXPECT_LT(Log(rot_error).norm(), 1e-3) << k;

        ASSERT_EQ(out.size(), 50u);
        const Vector3d expected = ToLidar(landmark_, end);
        const auto &raw = group.lidar->points.front();
        EXPECT_GT((Vector3d(raw.x, raw.y, raw.z) - expected).norm(), 0.05) << k;
        for (std::size_t i = 0; i < out.size(); i++) {
            const Vector3d p(out.points[i].x, out.points[i].y, out.points[i].z);
            EXPECT_LT((p - expected).norm(), 2e-3) << "scan " << k << " point " << i;
        }
    }
}

// The last scan ends 1 ms before or after this one starts; no IMU sample in between
TEST_F(ImuProcessorTest, PausesAndOverlapsBetweenScansAreDeskewed) {
    motion_.move_start = kStart + 2 * kScanPeriod - (kPhase + 0.5) * kImuPeriod;
    motion_.acc = Vector3d(0.5, 2.0, -1.0);
    motion_.gyro = Vector3d(0.3, -0.2, 0.8);
    const Filter initial = filter_;
    for (const double duration : {0.099, 0.101}) {
        filter_ = initial;
        ImuProcessor processor = Processor();
        ScanCloud out;
        double end = 0.0;
        for (int k = 0; k <= 4; k++) {
            MeasureGroup group = Group(k, 0);
            end = group.lidar_beg_time + duration;
            group.lidar_end_time = end;
            for (double offset = 0.0002; offset < duration; offset += 0.002) {
                const Vector3d p = ToLidar(landmark_, group.lidar_beg_time + offset);
                ScanPoint point;
                point.x = p.x();
                point.y = p.y();
                point.z = p.z();
                point.curvature = 1000.0 * offset;
                group.lidar->push_back(point);
            }
            processor.Process(group, filter_, out);
        }
        ASSERT_GE(out.size(), 50u);
        const Vector3d expected = ToLidar(landmark_, end);
        for (std::size_t i = 0; i < out.size(); i++) {
            const Vector3d p(out.points[i].x, out.points[i].y, out.points[i].z);
            EXPECT_LT((p - expected).norm(), 2e-3) << duration << " s, point " << i;
        }
    }
}

// Constant motion, so the averaged input across the gap is close to the truth
TEST_F(ImuProcessorTest, GroupWithoutNewImuIsSkippedAndTheGapIsBridged) {
    motion_.move_start = kStart + 2 * kScanPeriod - (kPhase + 0.5) * kImuPeriod;
    motion_.acc = Vector3d(0.5, 2.0, -1.0);
    motion_.gyro = Vector3d(0.3, -0.2, 0.8);
    ImuProcessor processor = Processor();
    ScanCloud out;
    for (int k = 0; k <= 2; k++) {
        EXPECT_TRUE(processor.Process(Group(k, 50), filter_, out));
    }
    ASSERT_EQ(out.size(), 50u);

    // Scan 3 without samples, with samples from before the end of scan 2 only, and with the last
    // of these exactly at that end
    const MeasureGroup previous = Group(2, 1);
    std::vector<std::deque<ImuSample>> cases = {{}, previous.imu, previous.imu};
    cases[2].back().time = previous.lidar_end_time;
    const state_ikfom before = filter_.get_x();
    const Filter::cov cov_before = filter_.get_P();
    MeasureGroup gap = Group(3, 50);
    for (std::size_t i = 0; i < cases.size(); i++) {
        gap.imu = cases[i];
        EXPECT_FALSE(processor.Process(gap, filter_, out)) << i;
        EXPECT_TRUE(out.empty()) << i;      // not the previous scan
        EXPECT_EQ(filter_.get_x().pos, before.pos) << i;
        EXPECT_EQ(filter_.get_x().vel, before.vel) << i;
        EXPECT_EQ(filter_.get_P(), cov_before) << i;
    }

    // The IMU returns 28 ms into scan 4: one interval of 130 ms instead of 5 ms
    MeasureGroup group = Group(4, 50);
    group.imu.erase(group.imu.begin(), group.imu.begin() + 5);
    EXPECT_TRUE(processor.Process(group, filter_, out));
    const double end = group.lidar_end_time;
    const state_ikfom state = filter_.get_x();
    const Matrix3d rot_error = motion_.Rot(end).transpose() * state.rot.toRotationMatrix();
    EXPECT_LT((state.pos - motion_.Pos(end)).norm(), 0.03);                     // [m]
    EXPECT_LT((state.vel - motion_.acc * motion_.Moving(end)).norm(), 0.1);     // [m/s]
    EXPECT_LT(Log(rot_error).norm(), 1e-3);                                     // [rad]
    ASSERT_EQ(out.size(), 50u);
    const Vector3d expected = ToLidar(landmark_, end);
    for (std::size_t i = 0; i < out.size(); i++) {
        const Vector3d p(out.points[i].x, out.points[i].y, out.points[i].z);
        EXPECT_LT((p - expected).norm(), 0.04) << "point " << i;
    }
}

// No points in the first part of the scan: the earliest point must still be moved only once.
TEST_F(ImuProcessorTest, EarliestPointIsMovedOnce) {
    motion_.move_start = kStart + 2 * kScanPeriod - (kPhase + 0.5) * kImuPeriod;
    motion_.acc = Vector3d(0.5, 2.0, -1.0);
    motion_.gyro = Vector3d(0.3, -0.2, 0.8);
    ImuProcessor processor = Processor();
    ScanCloud out;
    for (int k = 0; k <= 3; k++) {
        MeasureGroup group = Group(k, 50);
        group.lidar->erase(group.lidar->begin(), group.lidar->begin() + 30);    // before 62 ms
        processor.Process(group, filter_, out);
    }
    ASSERT_EQ(out.size(), 20u);
    const Vector3d expected = ToLidar(landmark_, kStart + 4 * kScanPeriod);
    for (std::size_t i = 0; i < out.size(); i++) {
        const Vector3d p(out.points[i].x, out.points[i].y, out.points[i].z);
        EXPECT_LT((p - expected).norm(), 2e-3) << "point " << i;
    }
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
