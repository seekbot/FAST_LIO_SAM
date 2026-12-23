#include <gtest/gtest.h>

#include <cmath>
#include <optional>

#include "fast_lio_sam/core/estimation/point_to_plane.hpp"
#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Vector3d;
using Eigen::Vector4f;

ScanPoint Point(const float x, const float y, const float z) {
    ScanPoint point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

// Square of 1 m with its centre, in the plane z = height
ScanPoints Floor(const float height) {
    return {Point(0, 0, height), Point(1, 0, height), Point(0, 1, height), Point(1, 1, height),
            Point(0.5f, 0.5f, height)};
}

TEST(PointToPlane, FitsAPlane) {
    const std::optional<Vector4f> plane = FitPlane(Floor(-2.0f));
    ASSERT_TRUE(plane);
    EXPECT_TRUE(plane->isApprox(Vector4f(0, 0, 1, 2), 1e-5f));     // z + 2 = 0
    EXPECT_NEAR(PlaneDist(*plane, Point(7, -3, -1.5f)), 0.5, 1e-5);
    EXPECT_NEAR(PlaneDist(*plane, Point(7, -3, -2.5f)), -0.5, 1e-5);
}

TEST(PointToPlane, RefusesPointsThatAreNotAPlane) {
    ScanPoints points = Floor(-2.0f);
    points[4].z += 0.1f;                        // the plane moves too: still within 0.1 m
    EXPECT_TRUE(FitPlane(points));
    points[4].z += 0.2f;
    EXPECT_FALSE(FitPlane(points));
    EXPECT_FALSE(FitPlane(Floor(0.0f)));        // through the world origin, refused in this case
    EXPECT_FALSE(FitPlane(ScanPoints(5, Point(0, 0, 0))));  // no finite plane
    points.pop_back();
    EXPECT_FALSE(FitPlane(points));             // four points
}

TEST(PointToPlane, GateGrowsWithTheRange) {
    for (const double range : {1.0, 4.0, 25.0, 100.0}) {
        const float limit = 0.1 / 0.9 * std::sqrt(range);
        EXPECT_TRUE(PassesGate(0.99f * limit, range));
        EXPECT_TRUE(PassesGate(-0.99f * limit, range));
        EXPECT_FALSE(PassesGate(1.01f * limit, range));
        EXPECT_FALSE(PassesGate(-1.01f * limit, range));
    }
}

TEST(PointToPlane, JacobianMatchesNumericalDerivatives) {
    state_ikfom state;
    state.pos = Vector3d(0.0, 2.0, 1.0);
    state.rot = Exp(0.5, -0.3, 0.8);
    Eigen::Matrix3d extrinsic;
    extrinsic << 0, 0, 1, 0, -1, 0, 1, 0, 0;    // Husky
    state.offset_R_L_I = extrinsic;
    state.offset_T_L_I = Vector3d(0.26, 0.0, -0.1088);
    const Vector3d p_lidar(6.0, 2.0, 0.5);
    const Vector3d normal(0.0, 0.8, 0.6);

    // The filter's own boxplus defines the error state, so its order and frames are checked too
    const double step = 1e-6;
    const JacobianRow row = PlaneDistJacobian(state, p_lidar, normal, true);
    for (int i = 0; i < state_ikfom::DOF; i++) {
        Filter::vectorized_state delta = Filter::vectorized_state::Zero();
        delta(i) = step;
        state_ikfom plus = state;
        state_ikfom minus = state;
        plus.boxplus(delta);
        minus.boxplus(delta, -1.0);
        const double numerical = normal.dot(LidarToWorld(plus, p_lidar) -
                                            LidarToWorld(minus, p_lidar)) / (2.0 * step);
        EXPECT_NEAR(i < row.size() ? row(i) : 0.0, numerical, 1e-8) << "component " << i;
    }

    const JacobianRow fixed = PlaneDistJacobian(state, p_lidar, normal, false);
    EXPECT_EQ(fixed.head<6>(), row.head<6>());
    EXPECT_TRUE(fixed.tail<6>().isZero(0.0));
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
