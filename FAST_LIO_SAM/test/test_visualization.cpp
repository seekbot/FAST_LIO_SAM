#include <gtest/gtest.h>

#include <cmath>

#include "fast_lio_sam/ros/message_conversion.hpp"
#include "fast_lio_sam/ros/visualization.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

core::PosePoint Keyframe(const float x, const float yaw, const double time) {
    core::PosePoint pose;
    pose.x = x;
    pose.y = 2.0f;
    pose.z = 3.0f;
    pose.intensity = 0.0f;
    pose.roll = 0.0f;
    pose.pitch = 0.0f;
    pose.yaw = yaw;
    pose.time = time;
    return pose;
}

TEST(Visualization, ScansReachBothFrames) {
    core::state_ikfom state;
    state.pos << 10.0, 0.0, 0.0;
    state.rot = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()));
    state.offset_T_L_I << 1.0, 0.0, 0.0;
    core::ScanPoint point;
    point.x = 2.0f;
    point.intensity = 7.0f;
    point.curvature = 50.0f;
    core::ScanCloud scan;
    scan.push_back(point);

    const core::ScanCloud in_imu = ToImuFrame(scan, state);     // (2, 0, 0) + (1, 0, 0)
    ASSERT_EQ(in_imu.size(), 1u);
    EXPECT_FLOAT_EQ(in_imu[0].x, 3.0f);
    EXPECT_FLOAT_EQ(in_imu[0].intensity, 7.0f);
    EXPECT_FLOAT_EQ(in_imu[0].curvature, 0.0f);     // the point time is not kept

    const core::ScanCloud in_map = ToMapFrame(scan, state);     // (3, 0, 0) turned, + (10, 0, 0)
    ASSERT_EQ(in_map.size(), 1u);
    EXPECT_NEAR(in_map[0].x, 10.0f, 1e-6);
    EXPECT_NEAR(in_map[0].y, 3.0f, 1e-6);
    EXPECT_FLOAT_EQ(in_map[0].intensity, 7.0f);

    // with an extrinsic rotation, 90 deg about x: (2, 1, 3) -> (2, -3, 1)
    state.offset_R_L_I = Eigen::Quaterniond(Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitX()));
    state.offset_T_L_I << 1.0, 1.0, 3.0;
    scan[0].y = 1.0f;
    scan[0].z = 3.0f;
    const core::ScanPoint turned_imu = ToImuFrame(scan, state)[0];
    EXPECT_NEAR(turned_imu.x, 3.0f, 1e-6);
    EXPECT_NEAR(turned_imu.y, -2.0f, 1e-6);
    EXPECT_NEAR(turned_imu.z, 4.0f, 1e-6);
    const core::ScanPoint turned_map = ToMapFrame(scan, state)[0];      // (2, 3, 4) + (10, 0, 0)
    EXPECT_NEAR(turned_map.x, 12.0f, 1e-6);
    EXPECT_NEAR(turned_map.y, 3.0f, 1e-6);
    EXPECT_NEAR(turned_map.z, 4.0f, 1e-6);
}

TEST(Visualization, PathKeepsPosesAndTimes) {
    core::PoseCloud poses;
    poses.push_back(Keyframe(1.0f, 0.0f, 5.5));
    poses.push_back(Keyframe(4.0f, 1.0f, 6.5));
    const nav_msgs::msg::Path path = KeyframePath(poses, 7.0);
    EXPECT_EQ(path.header.frame_id, "camera_init");
    EXPECT_EQ(path.header.stamp, SecToStamp(7.0));
    ASSERT_EQ(path.poses.size(), 2u);
    EXPECT_EQ(path.poses[0].header.stamp, SecToStamp(5.5));
    EXPECT_EQ(path.poses[1].pose.position.x, 4.0);
    EXPECT_EQ(path.poses[1].pose.position.y, 2.0);
    EXPECT_EQ(path.poses[1].pose.position.z, 3.0);
    EXPECT_NEAR(path.poses[1].pose.orientation.z, std::sin(0.5), 1e-7);
    EXPECT_NEAR(path.poses[1].pose.orientation.w, std::cos(0.5), 1e-7);
}

TEST(Visualization, LoopsConnectTheirKeyframes) {
    core::LoopPass pass;
    pass.scan_time = 8.0;
    for (int i = 0; i < 4; i++) {
        pass.keyframes.poses.push_back(Keyframe(i, 0.0f, i));
    }
    pass.loops = {{3, 1}};
    const visualization_msgs::msg::MarkerArray markers = LoopMarkers(pass);
    ASSERT_EQ(markers.markers.size(), 2u);
    EXPECT_EQ(markers.markers[0].ns, "loop_nodes");
    EXPECT_EQ(markers.markers[1].ns, "loop_edges");
    for (const visualization_msgs::msg::Marker &marker : markers.markers) {
        EXPECT_EQ(marker.header.stamp, SecToStamp(8.0));
        ASSERT_EQ(marker.points.size(), 2u);
        EXPECT_EQ(marker.points[0].x, 3.0);     // the newer keyframe first
        EXPECT_EQ(marker.points[1].x, 1.0);
    }
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
