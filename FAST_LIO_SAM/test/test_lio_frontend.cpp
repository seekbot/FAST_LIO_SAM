#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "fast_lio_sam/core/estimation/lio_frontend.hpp"
#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

// Floor and four walls around the world origin, seen from a known pose. The surfaces end 1 m before
// the corners, where averaged points would lie on neither plane, and off the voxel borders.
class LioFrontendTest : public ::testing::Test {
protected:
    LioFrontendTest() {
        extrinsic_rot_ << 0, 0, 1, 0, -1, 0, 1, 0, 0;   // Husky
        extrinsic_trans_ = Vector3d(0.26, 0.0, -0.1088);
    }

    // Points every spacing [m] on the floor and the walls
    ScanCloud::Ptr Scan(const Vector3d &pos, const Matrix3d &rot, const double spacing) const {
        ScanCloud::Ptr scan(new ScanCloud());
        const auto add = [&](const double x, const double y, const double z) {
            const Vector3d p_imu = rot.transpose() * (Vector3d(x, y, z) - pos);
            const Vector3d p = extrinsic_rot_.transpose() * (p_imu - extrinsic_trans_);
            ScanPoint point;
            point.x = p.x();
            point.y = p.y();
            point.z = p.z();
            scan->push_back(point);
        };
        const auto grid = [&](const double a, const double b, const auto &point) {
            for (int i = 0; i * spacing <= 2.0 * a; i++) {
                for (int j = 0; j * spacing <= 2.0 * b; j++) {
                    point(i * spacing - a + 0.2, j * spacing - b + 0.2);
                }
            }
        };
        grid(9, 7, [&](double u, double v) { add(u, v, -3.2); });
        for (const double side : {-1.0, 1.0}) {
            grid(7, 2, [&](double u, double v) { add(10.2 * side, u, v); });
            grid(9, 2, [&](double u, double v) { add(u, 8.2 * side, v); });
        }
        return scan;
    }

    // Pose with a standard deviation of 0.3 m and 0.1 rad, everything else nearly certain
    void Predict(LioFrontend &frontend, const Vector3d &pos, const Matrix3d &rot) const {
        state_ikfom state = frontend.filter().get_x();
        state.pos = pos;
        state.rot = rot;
        state.offset_R_L_I = extrinsic_rot_;
        state.offset_T_L_I = extrinsic_trans_;
        frontend.filter().change_x(state);
        Filter::cov cov = Filter::cov::Identity() * 1e-6;
        cov.diagonal().segment<3>(0).setConstant(0.09);
        cov.diagonal().segment<3>(3).setConstant(0.01);
        frontend.filter().change_P(cov);
    }

    Matrix3d extrinsic_rot_;
    Vector3d extrinsic_trans_;
};

TEST_F(LioFrontendTest, FindsTheKnownPose) {
    LioFrontend frontend{LioFrontendParams()};
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    ASSERT_EQ(frontend.ProcessScan(Scan(Vector3d::Zero(), Matrix3d::Identity(), 0.25)),
              ScanResult::kMapStarted);

    const Vector3d pos(0.2, -0.15, 0.1);
    const Matrix3d rot = Exp(0.01, -0.02, 0.04);
    ASSERT_EQ(frontend.ProcessScan(Scan(pos, rot, 0.25)), ScanResult::kUpdated);
    const state_ikfom state = frontend.filter().get_x();
    EXPECT_GT(frontend.num_matches(), 1000);
    EXPECT_LT((state.pos - pos).norm(), 0.002);
    EXPECT_LT(Log(Matrix3d(rot.transpose() * state.rot.toRotationMatrix())).norm(), 0.0005);
    EXPECT_LT(frontend.filter().get_P().diagonal().head<3>().maxCoeff(), 1e-4);     // was 0.09
}

TEST_F(LioFrontendTest, SkipsScansWithTooFewPoints) {
    LioFrontend frontend{LioFrontendParams()};
    const ScanCloud::Ptr scan(new ScanCloud());
    EXPECT_EQ(frontend.ProcessScan(scan), ScanResult::kSkipped);
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    ASSERT_EQ(frontend.ProcessScan(Scan(Vector3d::Zero(), Matrix3d::Identity(), 0.5)),
              ScanResult::kMapStarted);
    for (int i = 0; i < 4; i++) {
        scan->push_back(ScanPoint());
        scan->back().x = 2.0f * i;
    }
    EXPECT_EQ(frontend.ProcessScan(scan), ScanResult::kSkipped);
    EXPECT_EQ(frontend.filter().get_x().pos, Vector3d::Zero());
}

TEST_F(LioFrontendTest, KeepsThePredictionWithoutMatches) {
    LioFrontend frontend{LioFrontendParams()};
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    const ScanCloud::Ptr scan = Scan(Vector3d::Zero(), Matrix3d::Identity(), 0.5);
    ASSERT_EQ(frontend.ProcessScan(scan), ScanResult::kMapStarted);
    const Vector3d far(100.0, 0.0, 0.0);
    Predict(frontend, far, Matrix3d::Identity());
    EXPECT_EQ(frontend.ProcessScan(scan), ScanResult::kUpdated);
    EXPECT_EQ(frontend.num_matches(), 0);
    EXPECT_EQ(frontend.filter().get_x().pos, far);
}

TEST_F(LioFrontendTest, AddsTheScanAtTheCorrectedPose) {
    LioFrontend frontend{LioFrontendParams()};
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    const ScanCloud::Ptr scan = Scan(Vector3d::Zero(), Matrix3d::Identity(), 0.5);
    ASSERT_EQ(frontend.ProcessScan(scan), ScanResult::kMapStarted);
    ASSERT_EQ(frontend.ProcessScan(scan), ScanResult::kUpdated);

    const int before = frontend.map().NumPoints();
    frontend.AddScanToMap(true);
    EXPECT_EQ(frontend.map().NumPoints(), before);      // the map already covers the room
    const Vector3d pos(50.0, 0.0, 0.0);
    frontend.CorrectPose(pos, Eigen::Quaterniond::Identity());
    EXPECT_EQ(frontend.filter().get_x().pos, pos);
    frontend.AddScanToMap(false);
    float max_x = 0.0f;
    for (const ScanPoint &point : frontend.map().Points()) {
        max_x = std::max(max_x, point.x);
    }
    EXPECT_NEAR(max_x, 60.2, 0.001);    // the wall at x = 10.2 m, now 50 m further
}

// The neighbours found in the old map must not keep points out of the new one
TEST_F(LioFrontendTest, RebuiltMapGetsTheWholeScan) {
    LioFrontend frontend{LioFrontendParams()};
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    // below 1500 points: a larger tree is balanced on its own thread, NumPoints is then -1
    const ScanCloud::Ptr scan = Scan(Vector3d::Zero(), Matrix3d::Identity(), 1.0);
    ASSERT_EQ(frontend.ProcessScan(scan), ScanResult::kMapStarted);
    const int whole_map = frontend.map().NumPoints();
    ASSERT_EQ(frontend.ProcessScan(scan), ScanResult::kUpdated);
    ScanPoints few(10);
    for (std::size_t i = 0; i < few.size(); i++) {
        few[i].x = 100.0f + i;
    }
    frontend.RebuildMap(few);
    ASSERT_EQ(frontend.map().NumPoints(), 10);
    frontend.AddScanToMap(true);
    EXPECT_GT(frontend.map().NumPoints() - 10, 0.9 * whole_map);    // without the 10 points
}

// Upstream used fixed arrays for 100,000 points
TEST_F(LioFrontendTest, HandlesMoreThan100000Points) {
    LioFrontendParams params;
    params.scan_voxel_size = 0.05;
    LioFrontend frontend(params);
    Predict(frontend, Vector3d::Zero(), Matrix3d::Identity());
    const Vector3d pos(0.02, 0.01, -0.01);
    ASSERT_EQ(frontend.ProcessScan(Scan(Vector3d::Zero(), Matrix3d::Identity(), 0.25)),
              ScanResult::kMapStarted);
    ASSERT_EQ(frontend.ProcessScan(Scan(pos, Matrix3d::Identity(), 0.07)), ScanResult::kUpdated);
    EXPECT_GT(frontend.num_matches(), 100000);
    EXPECT_LT((frontend.filter().get_x().pos - pos).norm(), 0.002);
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
