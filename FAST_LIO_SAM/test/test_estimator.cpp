#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include "fast_lio_sam/core/estimation/so3_math.hpp"
#include "fast_lio_sam/core/runtime/estimator.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kStart = 100.0;        // [s] start of the first scan
constexpr double kScanPeriod = 0.1;     // [s]
constexpr int kImuPerScan = 20;
constexpr int kStandingScans = 5;

void Ignore(LoopEvent, const LoopPass &) {}

EstimatorParams Params() {
    EstimatorParams params;
    params.keyframe_min_dist = 0.5f;
    params.num_threads = 1;
    params.submap.voxel_size = 0.5f;
    params.submap.keyframe_spacing = 0.5f;
    params.loop.enabled = true;
    params.loop.freq = 100.0f;
    params.loop.search_radius = 0.4f;
    params.loop.min_time_diff = 2.0f;
    params.loop.search_num = 0;
    params.loop.num_threads = 1;
    params.min_pose_variance = 0.0f;    // GNSS is always useful
    return params;
}

// Robot in a closed room of 20 m x 16 m. After standing still it drives along x to the distance
// reach and back, again and again, turning by up to turn. LiDAR and IMU coincide.
class EstimatorTest : public ::testing::Test {
protected:
    double Phase(const double t) const {
        const double start = kStart + kStandingScans * kScanPeriod;
        return t < start ? 0.0 : 2.0 * M_PI * (t - start) / period_;
    }
    double X(const double t) const { return 0.5 * reach_ * (1.0 - std::cos(Phase(t))) - 4.0; }
    double AccX(const double t) const {
        const double w = 2.0 * M_PI / period_;
        return Phase(t) == 0.0 ? 0.0 : 0.5 * reach_ * w * w * std::cos(Phase(t));
    }
    double Yaw(const double t) const { return 0.5 * turn_ * (1.0 - std::cos(Phase(t))); }
    double YawRate(const double t) const {
        return 0.5 * turn_ * 2.0 * M_PI / period_ * std::sin(Phase(t));
    }
    // World to body
    Matrix3d RotInverse(const double t) const {
        return mount_.transpose() * Eigen::AngleAxisd(-Yaw(t), Vector3d::UnitZ());
    }

    // Seen at the scan end, so that nothing has to be deskewed. On the floor and the long walls the
    // pattern moves with the robot, as for a real LiDAR: ICP between two scans is then biased.
    ScanCloud::Ptr Scan(const double t) const {
        ScanCloud::Ptr scan(new ScanCloud());
        const Matrix3d rot_inverse = RotInverse(t);
        const auto add = [&](const double x, const double y, const double z) {
            const Vector3d p = rot_inverse * Vector3d(x - X(t), y, z);
            ScanPoint point;
            point.x = p.x();
            point.y = p.y();
            point.z = p.z();
            point.curvature = 1000.0 * kScanPeriod;     // [ms]
            scan->push_back(point);
        };
        for (double ahead = -20.0; ahead < 20.0; ahead += 0.4) {
            const double x = X(t) + ahead;
            if (std::abs(x) > 9.0) {
                continue;
            }
            for (double b = -6.8; b < 7.0; b += 0.4) {
                add(x, b, -1.2);
            }
            for (double z = -0.8; z < 3.0; z += 0.4) {
                add(x, -8.2, z);
                add(x, 8.2, z);
            }
        }
        for (double b = -6.8; b < 7.0; b += 0.4) {
            for (double z = -0.8; z < 3.0; z += 0.4) {
                add(-10.2, b, z);
                add(10.2, b, z);
            }
        }
        return scan;
    }

    double End(const int k) const { return kStart + (k + 1) * kScanPeriod; }

    MeasureGroup Group(const int k) const {
        MeasureGroup group;
        group.lidar_beg_time = End(k) - kScanPeriod;
        group.lidar_end_time = End(k);
        for (int i = 1; i <= kImuPerScan; i++) {
            ImuSample imu;
            imu.time = group.lidar_beg_time + (i - 0.5) * kScanPeriod / kImuPerScan;
            imu.acc = RotInverse(imu.time) * Vector3d(AccX(imu.time), 0.0, kGravity);
            imu.gyro = mount_.transpose() * Vector3d(0.0, 0.0, YawRate(imu.time));
            group.imu.push_back(imu);
        }
        group.lidar = Scan(group.lidar_end_time);
        return group;
    }

    // Next scan, completely
    ScanOutput Step(Estimator &estimator) {
        const ScanOutput out = estimator.ProcessScan(Group(next_++));
        if (out.status == ScanStatus::kUpdated) {
            estimator.AddScanToMap();
        }
        return out;
    }

    // Until num keyframes exist; returns the output of the last scan
    ScanOutput DriveToKeyframe(Estimator &estimator, const std::size_t num) {
        ScanOutput out;
        for (int i = 0; i < 200 && estimator.KeyframePoses().size() < num; i++) {
            out = Step(estimator);
        }
        EXPECT_EQ(estimator.KeyframePoses().size(), num);
        return out;
    }

    double reach_{2.0};     // [m]
    double turn_{0.0};      // [rad]
    Matrix3d mount_ = Matrix3d::Identity();     // sensors to robot
    double period_{4.0};    // [s]
    int next_{0};
};

TEST_F(EstimatorTest, StatusOfTheFirstScans) {
    Estimator estimator(Params(), Ignore);
    EXPECT_EQ(Step(estimator).status, ScanStatus::kFirstScan);
    ScanOutput out = Step(estimator);
    EXPECT_EQ(out.status, ScanStatus::kNoPoints);       // the IMU is initialised at standstill
    EXPECT_TRUE(out.imu_initialized);
    out = Step(estimator);
    EXPECT_EQ(out.status, ScanStatus::kMapStarted);
    EXPECT_FALSE(out.imu_initialized);
    EXPECT_TRUE(estimator.KeyframePoses().empty());
    out = Step(estimator);
    EXPECT_EQ(out.status, ScanStatus::kUpdated);
    EXPECT_GT(out.num_matches, 100);
    EXPECT_EQ(estimator.KeyframePoses().size(), 1u);    // the first pose is always a keyframe

    MeasureGroup late = Group(next_);
    late.imu.clear();
    EXPECT_EQ(estimator.ProcessScan(late).status, ScanStatus::kNoImu);
}

TEST_F(EstimatorTest, FollowsTheMotionAndAddsKeyframesByDistance) {
    Estimator estimator(Params(), Ignore);
    const double start = X(kStart);
    ScanOutput out;
    std::size_t keyframes = 0;
    double last_keyframe = start;
    for (int i = 0; i < 24; i++) {
        out = Step(estimator);
        const double moved = X(End(next_ - 1)) - last_keyframe;
        const std::size_t now = estimator.KeyframePoses().size();
        if (now > keyframes && now > 1) {
            EXPECT_GT(moved, 0.48);
            last_keyframe = X(End(next_ - 1));
        } else {
            EXPECT_LT(moved, 0.52);
        }
        keyframes = now;
        EXPECT_FALSE(out.graph.corrected);
    }
    EXPECT_NEAR(out.state.pos(0), X(End(next_ - 1)) - start, 0.02);
    EXPECT_GE(keyframes, 4u);
    EXPECT_NEAR(estimator.KeyframePoses().back().time, kStart, 3.0);
}

// The two calls of a scan belong together
TEST_F(EstimatorTest, EveryUpdatedScanEntersTheMapExactlyOnce) {
    Estimator estimator(Params(), Ignore);
    for (int i = 0; i < 3; i++) {
        EXPECT_NE(Step(estimator).status, ScanStatus::kUpdated);
        EXPECT_THROW(estimator.AddScanToMap(), std::logic_error);   // nothing to add
    }
    ASSERT_EQ(estimator.ProcessScan(Group(next_++)).status, ScanStatus::kUpdated);
    GraphUpdate flushed;
    EXPECT_THROW(estimator.ProcessScan(Group(next_)), std::logic_error);
    EXPECT_THROW(estimator.TakeSnapshot(flushed), std::logic_error);
    estimator.AddScanToMap();
    EXPECT_THROW(estimator.AddScanToMap(), std::logic_error);
    EXPECT_EQ(estimator.TakeSnapshot(flushed).keyframes.poses.size(), 1u);
    EXPECT_EQ(Step(estimator).status, ScanStatus::kUpdated);
}

// The worker finds the loop; the graph gets it with the next keyframe, not before
TEST_F(EstimatorTest, LoopEntersWithTheNextKeyframe) {
    std::atomic<int> matches{0};
    std::atomic<int> passes{0};
    EstimatorParams params = Params();
    params.loop.freq = 500.0f;
    reach_ = 2.8;
    float max_moved = 0.0f;             // [m]
    double max_pose_change = 0.0;       // [m] of the current pose
    Estimator estimator(params, [&](const LoopEvent event, const LoopPass &pass) {
        matches += event == LoopEvent::kMatch && pass.matched;
        passes += event == LoopEvent::kPassDone;
    });
    estimator.Start();
    int corrections = 0;
    for (int i = 0; i < 60; i++) {
        const bool loop_waits = matches > 0;
        const PoseCloud before = estimator.KeyframePoses();
        const ScanOutput out = Step(estimator);
        const PoseCloud after = estimator.KeyframePoses();
        ASSERT_EQ(out.graph.corrected, loop_waits && after.size() > before.size()) << i;
        EXPECT_TRUE(out.graph.refused_loops.empty());
        if (after.size() > before.size()) {     // the filter continues from the graph pose
            EXPECT_LT((out.state.pos - after.back().getVector3fMap().cast<double>()).norm(), 1e-5);
        }
        float moved = 0.0f;                     // [m] largest change of an older keyframe
        for (std::size_t k = 0; k < before.size(); k++) {
            moved = std::max(moved, std::abs(after[k].x - before[k].x));
        }
        if (out.graph.corrected) {
            corrections++;
            matches = 0;
            max_moved = std::max(max_moved, moved);
            max_pose_change = std::max(max_pose_change, (out.state.pos - out.updated.pos).norm());
        } else {
            EXPECT_EQ(moved, 0.0f);
        }
        const int now = passes;     // two complete passes with this scan
        for (int k = 0; k < 5000 && passes < now + 2; k++) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        ASSERT_GE(passes, now + 2);
    }
    EXPECT_GT(max_moved, 0.005f);
    EXPECT_GT(max_pose_change, 0.005);
    EXPECT_GE(corrections, 1);
}

// Two identical drives, one with a save between two keyframes that inserts a loop
TEST_F(EstimatorTest, SaveInsertsTheLoopAndMovesTheCurrentPoseAlong) {
    reach_ = 2.8;
    turn_ = 1.0;
    const auto drive = [this](Estimator &estimator) {
        next_ = 0;
        EXPECT_FALSE(DriveToKeyframe(estimator, 9).graph.corrected);    // near the start again
        Step(estimator);                                                // no keyframe
        EXPECT_EQ(estimator.KeyframePoses().size(), 9u);
    };
    Estimator with_save(Params(), Ignore);      // no worker: only the save evaluates loops
    Estimator without(Params(), Ignore);
    drive(with_save);
    drive(without);

    GraphUpdate flushed;
    const MapSnapshot snapshot = with_save.TakeSnapshot(flushed);
    EXPECT_TRUE(flushed.corrected);
    ASSERT_EQ(snapshot.keyframes.poses.size(), 9u);
    const PosePoint old_last = without.KeyframePoses().back();
    const PosePoint new_last = snapshot.keyframes.poses.back();
    EXPECT_EQ(new_last.x, with_save.KeyframePoses().back().x);      // already corrected
    EXPECT_GT(std::abs(new_last.x - old_last.x), 0.01f);            // about 27 mm

    // the prediction of the next scan starts from the corrected pose
    const MeasureGroup group = Group(next_);
    const gtsam::Pose3 moved = ToPose3(new_last) * ToPose3(old_last).inverse();
    const state_ikfom before = without.ProcessScan(group).predicted;
    const state_ikfom after = with_save.ProcessScan(group).predicted;
    const gtsam::Pose3 expected =
        moved * gtsam::Pose3(gtsam::Rot3(before.rot.toRotationMatrix()), before.pos);
    EXPECT_LT((expected.translation() - after.pos).norm(), 1e-5);
    EXPECT_LT((expected.rotation().matrix() - after.rot.toRotationMatrix()).norm(), 1e-5);
}

// The same GraphUpdate for both saves: nothing of the first one may remain in it
TEST_F(EstimatorTest, SecondSaveChangesNothing) {
    reach_ = 2.8;
    EstimatorParams params = Params();
    params.rebuild_map = true;
    Estimator estimator(params, Ignore);
    GraphUpdate flushed;
    PoseCloud poses;
    for (int i = 0; i < 80 && !flushed.rebuild; i++) {      // until a save rebuilds the map
        Step(estimator);
        poses = estimator.TakeSnapshot(flushed).keyframes.poses;
    }
    ASSERT_TRUE(flushed.corrected);
    ASSERT_TRUE(flushed.rebuild.has_value());

    const PoseCloud again = estimator.TakeSnapshot(flushed).keyframes.poses;
    EXPECT_FALSE(flushed.corrected);
    EXPECT_FALSE(flushed.rebuild.has_value());
    ASSERT_EQ(poses.size(), again.size());
    for (std::size_t i = 0; i < poses.size(); i++) {
        EXPECT_EQ(poses[i].x, again[i].x);
        EXPECT_EQ(poses[i].yaw, again[i].yaw);
    }
}

TEST_F(EstimatorTest, LocalMapIsRebuiltAtEveryCorrection) {
    reach_ = 2.8;
    for (const bool rebuild : {true, false}) {
        next_ = 0;
        EstimatorParams params = Params();
        params.rebuild_map = rebuild;
        params.submap.voxel_size = 50.0f;       // for display, not for the local map
        Estimator estimator(params, Ignore);
        int corrections = 0;
        for (int i = 0; i < 80 && corrections < 3; i++) {
            Step(estimator);
            GraphUpdate flushed;
            estimator.TakeSnapshot(flushed);
            if (flushed.corrected) {
                corrections++;
                ASSERT_EQ(flushed.rebuild.has_value(), rebuild);
            }
            if (flushed.rebuild) {
                EXPECT_GT(flushed.rebuild->submap_pts, 500u);
                EXPECT_GT(flushed.rebuild->map_pts, 500);
            }
        }
        EXPECT_EQ(corrections, 3);
    }
}

// The extrinsic is estimated online here, so it changes between the last keyframe and the save
TEST_F(EstimatorTest, SnapshotHasTheCurrentExtrinsic) {
    EstimatorParams params = Params();
    params.frontend.estimate_extrinsic = true;
    Estimator estimator(params, Ignore);
    const ScanOutput keyframe = DriveToKeyframe(estimator, 4);
    const ScanOutput last = Step(estimator);
    ASSERT_EQ(estimator.KeyframePoses().size(), 4u);
    ASSERT_NE(keyframe.state.offset_T_L_I, last.state.offset_T_L_I);
    GraphUpdate flushed;
    const MapSnapshot snapshot = estimator.TakeSnapshot(flushed);
    EXPECT_EQ(snapshot.keyframes.extrinsic.trans, Vector3d(last.state.offset_T_L_I));
}

// The sensors are mounted askew, so that a turn of the robot changes roll, pitch and yaw
TEST_F(EstimatorTest, SnapshotHasThePoseOfEveryTenthUpdatedScan) {
    mount_ = Exp(0.6, -0.4, 0.3);
    turn_ = 0.8;
    Estimator estimator(Params(), Ignore);
    std::vector<ScanOutput> updated;
    std::vector<double> times;
    for (int i = 0; i < 50 && updated.size() < 35; i++) {
        const ScanOutput out = Step(estimator);
        if (out.status == ScanStatus::kUpdated) {
            updated.push_back(out);
            times.push_back(End(next_ - 1));
        }
    }
    ASSERT_EQ(updated.size(), 35u);
    GraphUpdate flushed;
    const PoseCloud kept = estimator.TakeSnapshot(flushed).front_end_poses;
    ASSERT_EQ(kept.size(), 3u);
    for (std::size_t i = 0; i < kept.size(); i++) {
        const state_ikfom &state = updated[10 * i + 9].state;
        const gtsam::Pose3 pose = ToPose3(kept[i]);
        EXPECT_EQ(kept[i].time, times[10 * i + 9]);
        EXPECT_LT((pose.translation() - state.pos).norm(), 1e-6);
        EXPECT_LT((pose.rotation().matrix() - state.rot.toRotationMatrix()).norm(), 1e-6);
    }
    EXPECT_GT(std::min({std::abs(kept[2].roll), std::abs(kept[2].pitch), std::abs(kept[2].yaw)}),
              0.05f);
}

// Drives 12 m with GNSS positions and counts those that enter the graph
class EstimatorGnssTest : public EstimatorTest {
protected:
    EstimatorGnssTest() {
        reach_ = 12.0;
        period_ = 12.0;
        params_.loop.enabled = false;
        gnss_.vars = Vector3d(1.0, 1.0, 1.0);
    }

    // One position per scan, or only for scan number only_scan, time_shift [s] after the scan end
    int Drive(const double time_shift = 0.0, const int only_scan = -1) {
        next_ = 0;
        used_.clear();
        refused_ = 0;
        Estimator estimator(params_, Ignore);
        if (start_late_) {
            gnss_.time = End(1000);
            estimator.AddGnss(gnss_);
        }
        for (int k = 0; k < 65; k++) {
            if (only_scan < 0 || only_scan == k) {
                gnss_.time = End(k) + time_shift;
                gnss_.pos.x() = X(End(k)) - X(kStart);
                estimator.AddGnss(gnss_);
            }
            const ScanOutput out = Step(estimator);
            EXPECT_EQ(out.graph.corrected, out.graph.position_added);
            if (out.graph.position_added) {
                used_.push_back(k);
            }
            refused_ += out.graph.positions_refused;
        }
        GraphUpdate flushed;
        saved_ = estimator.TakeSnapshot(flushed);
        return static_cast<int>(used_.size());
    }

    float MaxHeight() const {
        float height = 0.0f;
        for (const PosePoint &pose : saved_.keyframes.poses) {
            height = std::max(height, std::abs(pose.z));
        }
        return height;
    }

    EstimatorParams params_ = Params();
    GnssMeasurement gnss_;
    bool start_late_{false};    // a first position from the future
    std::vector<int> used_;     // scans
    int refused_{0};
    MapSnapshot saved_;
};

TEST_F(EstimatorGnssTest, OnePositionEveryFiveMetres) {
    ASSERT_EQ(Drive(), 2);
    EXPECT_EQ(refused_, 0);
    ASSERT_EQ(saved_.gnss_poses.size(), 65u);
    for (const PosePoint &pose : saved_.gnss_poses) {   // no attitude
        EXPECT_TRUE(pose.roll == 0.0f && pose.pitch == 0.0f && pose.yaw == 0.0f);
    }
    EXPECT_GT(X(End(used_[0])) - X(kStart), 4.9);
    EXPECT_GT(X(End(used_[1])) - X(End(used_[0])), 4.9);
}

TEST_F(EstimatorGnssTest, OnlyWithinFiftyMillisecondsOfTheScanEnd) {
    ASSERT_EQ(Drive(), 2);
    const int scan = used_[0];
    EXPECT_EQ(Drive(0.049, scan), 1);
    EXPECT_EQ(Drive(-0.049, scan), 1);
    EXPECT_EQ(Drive(0.051, scan), 0);
    EXPECT_EQ(Drive(-0.051, scan), 0);
}

TEST_F(EstimatorGnssTest, OldPositionsAreDroppedIfTheTimeGoesBack) {
    start_late_ = true;
    EXPECT_EQ(Drive(), 2);      // the one from the future would block all others
}

TEST_F(EstimatorGnssTest, UnusableOrUnneededPositionsAreLeftOut) {
    gnss_.vars = Vector3d(2.1, 1.0, 1.0);           // too uncertain
    EXPECT_EQ(Drive(), 0);
    EXPECT_EQ(refused_, 0);
    gnss_.vars = Vector3d(-1.0, 1.0, 1.0);          // invalid
    EXPECT_EQ(Drive(), 0);
    EXPECT_GT(refused_, 0);
    gnss_.vars = Vector3d(1.0, 1.0, 1.0);
    params_.min_pose_variance = 25.0f;              // the pose is certain enough
    EXPECT_EQ(Drive(), 0);
}

TEST_F(EstimatorGnssTest, HeightCountsOnlyIfConfigured) {
    gnss_.pos.z() = 30.0;
    EXPECT_EQ(Drive(), 2);
    EXPECT_LT(MaxHeight(), 0.002f);
    params_.use_gnss_elevation = true;
    EXPECT_EQ(Drive(), 2);
    EXPECT_GT(MaxHeight(), 0.01f);
}

TEST(Estimator, RefusesUnusableLoopParameters) {
    EstimatorParams params = Params();
    params.loop.freq = 0.0f;
    EXPECT_THROW(Estimator(params, Ignore), std::invalid_argument);
}

TEST(Estimator, RefusesUnusableKeyframeSpacing) {
    constexpr float kInf = std::numeric_limits<float>::infinity();
    for (const float bad : {0.0f, -10.0f, kInf, std::numeric_limits<float>::quiet_NaN()}) {
        EstimatorParams params = Params();
        params.submap.keyframe_spacing = bad;
        EXPECT_THROW(Estimator(params, Ignore), std::invalid_argument) << bad;
    }
}

TEST_F(EstimatorTest, DestructionEndsTheWorker) {
    std::atomic<int> events{0};
    EstimatorParams params = Params();
    params.loop.freq = 1000.0f;
    for (int i = 0; i < 5; i++) {
        next_ = 0;
        {
            Estimator estimator(params, [&](LoopEvent, const LoopPass &) { events++; });
            estimator.Start();
            DriveToKeyframe(estimator, 2);
        }
        const int at_end = events;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        EXPECT_EQ(events, at_end);
    }
    EXPECT_GT(events, 0);
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
