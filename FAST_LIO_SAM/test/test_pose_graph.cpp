#include <gtest/gtest.h>

#include <limits>
#include <vector>

#include "fast_lio_sam/core/optimization/pose_graph.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Vector3d;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;

const double kNan = std::numeric_limits<double>::quiet_NaN();

Pose3 OnLine(const double x) {
    return Pose3(Rot3(), Point3(x, 0.0, 0.0));
}

// Keyframes 0 ... last, 1 m apart on the x axis, optimised after each one
void DriveStraight(PoseGraph &graph, const int last) {
    for (int i = 0; i <= last; i++) {
        graph.AddKeyframe(OnLine(i - 1), OnLine(i));
        EXPECT_FALSE(graph.Optimize());
    }
}

TEST(PoseGraph, OdometryAloneDoesNotMoveThePoses) {
    PoseGraph graph;
    const Pose3 step(Rot3::RzRyRx(0.05, -0.1, 0.2), Point3(1.0, 0.1, -0.05));
    std::vector<Pose3> poses{Pose3(Rot3::RzRyRx(0.3, 0.2, 0.1), Point3(4.0, 5.0, 6.0))};
    for (int i = 1; i < 20; i++) {
        poses.push_back(poses.back() * step);
    }
    for (std::size_t i = 0; i < poses.size(); i++) {
        graph.AddKeyframe(poses[i == 0 ? 0 : i - 1], poses[i]);
        EXPECT_FALSE(graph.Optimize());
    }
    ASSERT_EQ(graph.size(), 20);
    for (int i = 0; i < graph.size(); i++) {
        EXPECT_TRUE(graph.Pose(i).equals(poses[i], 1e-9)) << i;
    }
}

// The loop measures 0.30 m less than the odometry over 33 steps. It is shared by variance:
// 0.30 * 33e-4 / (33e-4 + 0.0434502) = 21.18 mm
TEST(PoseGraph, LoopIsWeightedAgainstTheOdometry) {
    PoseGraph graph;
    DriveStraight(graph, 33);
    const double loop_variance = 0.0434502;
    ASSERT_TRUE(graph.AddLoop({33, 0, OnLine(-32.7), loop_variance}));
    EXPECT_TRUE(graph.Optimize());      // no new keyframe, as before saving

    const double odom_variance = 33 * kOdomTransVariance;
    const double shift = 0.30 * odom_variance / (odom_variance + loop_variance);
    EXPECT_NEAR(shift, 0.0211764, 1e-7);
    EXPECT_NEAR(graph.LatestPose().x(), 33.0 - shift, 1e-6);
    EXPECT_NEAR(graph.Pose(11).x(), 11.0 - shift / 3.0, 1e-6);
    EXPECT_NEAR(graph.Pose(0).x(), 0.0, 1e-6);
}

// A loop that agrees with the poses changes nothing, if from and to have the right roles
TEST(PoseGraph, LoopIsThePoseOfToInTheFrameOfFrom) {
    PoseGraph graph;
    const Pose3 first(Rot3::Yaw(0.4), Point3(1.0, 2.0, 0.0));
    const Pose3 second(Rot3::Yaw(1.9), Point3(4.0, 3.0, 0.5));
    const Pose3 third(Rot3::Yaw(-2.5), Point3(2.0, 6.0, 1.0));
    graph.AddKeyframe(Pose3(), first);
    graph.AddKeyframe(first, second);
    graph.AddKeyframe(second, third);
    ASSERT_TRUE(graph.AddLoop({2, 0, third.between(first), 1e-4}));
    EXPECT_TRUE(graph.Optimize());
    EXPECT_TRUE(graph.Pose(0).equals(first, 1e-9));
    EXPECT_TRUE(graph.Pose(1).equals(second, 1e-9));
    EXPECT_TRUE(graph.Pose(2).equals(third, 1e-9));
}

// 1 m off along the line, variance 1 m^2, against 10 steps: 1 * 10e-4 / (10e-4 + 1) = 0.999 mm
TEST(PoseGraph, PositionPullsTheNewestKeyframe) {
    PoseGraph graph;
    DriveStraight(graph, 9);
    graph.AddKeyframe(OnLine(9), OnLine(10));
    ASSERT_TRUE(graph.AddPosition(Vector3d(11.0, 0.0, 0.0), Vector3d(1.0, 1.0, 1.0)));
    EXPECT_TRUE(graph.Optimize());
    EXPECT_NEAR(graph.LatestPose().x(), 10.0 + 1e-3 / (1e-3 + 1.0), 1e-9);
    EXPECT_NEAR(graph.Pose(5).x(), 5.0 + 0.5 * 1e-3 / (1e-3 + 1.0), 1e-9);

    graph.AddKeyframe(OnLine(10), OnLine(11));
    EXPECT_FALSE(graph.Optimize());     // the position counted once
}

// After 10 steps of 1 m: along the line 10 * 1e-4; across it also the rotation errors of the
// earlier steps, 10 * 1e-4 + (1 + 4 + ... + 81) * 1e-6 = 1.285e-3 m^2
TEST(PoseGraph, CovarianceBelongsToTheLastOptimisedKeyframe) {
    PoseGraph graph;
    DriveStraight(graph, 10);
    const PoseCovariance after_10 = graph.LatestCovariance();
    EXPECT_NEAR(after_10(0, 0), 10e-6, 1e-10);
    EXPECT_NEAR(after_10(3, 3), 1.0e-3, 1e-8);
    EXPECT_NEAR(after_10(4, 4), 1.285e-3, 1e-8);

    graph.AddKeyframe(OnLine(10), OnLine(11));
    EXPECT_EQ(graph.LatestCovariance(), after_10);
    ASSERT_TRUE(graph.AddPosition(Vector3d(11.0, 0.0, 0.0), Vector3d(1.0, 1.0, 1.0)));
    ASSERT_TRUE(graph.AddLoop({11, 0, OnLine(-11.0), 0.05}));
    EXPECT_EQ(graph.LatestCovariance(), after_10);
    EXPECT_EQ(graph.size(), 11);

    graph.Optimize();
    EXPECT_EQ(graph.size(), 12);
    EXPECT_NE(graph.LatestCovariance(), after_10);
}

TEST(PoseGraph, RefusedMeasurementsLeaveNoTrace) {
    PoseGraph graph;
    PoseGraph reference;
    const Vector3d one(1.0, 1.0, 1.0);
    EXPECT_FALSE(graph.AddPosition(one, one));      // no keyframe yet
    for (int i = 0; i < 5; i++) {
        graph.AddKeyframe(OnLine(i - 1), OnLine(i));
        reference.AddKeyframe(OnLine(i - 1), OnLine(i));
        EXPECT_FALSE(graph.AddPosition(Vector3d(kNan, 0.0, 0.0), one));
        EXPECT_FALSE(graph.AddPosition(one, Vector3d(1.0, kNan, 1.0)));
        EXPECT_FALSE(graph.AddPosition(one, Vector3d(1.0, 1.0, 0.0)));
        EXPECT_FALSE(graph.AddLoop({i, i, OnLine(0.0), 0.05}));
        EXPECT_FALSE(graph.AddLoop({i, i + 1, OnLine(1.0), 0.05}));
        EXPECT_FALSE(graph.AddLoop({i + 1, i, OnLine(1.0), 0.05}));
        EXPECT_FALSE(graph.AddLoop({-1, i, OnLine(1.0), 0.05}));
        EXPECT_FALSE(graph.AddLoop({i, 0, OnLine(kNan), 0.05}));
        EXPECT_FALSE(graph.AddLoop({i, 0, OnLine(-i), 0.0}));
        EXPECT_FALSE(graph.Optimize());
        EXPECT_FALSE(reference.Optimize());
    }
    for (int i = 0; i < 5; i++) {
        EXPECT_EQ(graph.Pose(i).matrix(), reference.Pose(i).matrix());
    }
    EXPECT_EQ(graph.LatestCovariance(), reference.LatestCovariance());
}

TEST(LoopConstraint, OneRuleForEveryValue) {
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_FALSE(IsValid(LoopConstraint()));
    EXPECT_TRUE(IsValid({5, 0, OnLine(-5.0), 0.05}));
    EXPECT_FALSE(IsValid({5, 5, OnLine(0.0), 0.05}));
    EXPECT_FALSE(IsValid({-1, 0, OnLine(1.0), 0.05}));
    EXPECT_FALSE(IsValid({5, -1, OnLine(1.0), 0.05}));
    EXPECT_FALSE(IsValid({5, 0, OnLine(kNan), 0.05}));
    for (const double variance : {0.0, -0.05, inf, -inf, kNan}) {
        EXPECT_FALSE(IsValid({5, 0, OnLine(-5.0), variance})) << variance;
    }
    EXPECT_TRUE(IsValid({5, 0, OnLine(-5.0), 1e-11}));      // kept with its full weight
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
