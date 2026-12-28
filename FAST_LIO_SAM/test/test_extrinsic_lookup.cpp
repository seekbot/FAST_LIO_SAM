#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include "fast_lio_sam/ros/extrinsic_lookup.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

using Eigen::Quaterniond;
using Eigen::Vector3d;

class ExtrinsicLookupTest : public ::testing::Test {
protected:
    // False if tf2 refuses the transform
    bool Set(const std::string &parent, const std::string &child, const Vector3d &trans,
             const Quaterniond &rot = Quaterniond::Identity()) {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = parent;
        transform.child_frame_id = child;
        transform.transform.translation.x = trans.x();
        transform.transform.translation.y = trans.y();
        transform.transform.translation.z = trans.z();
        transform.transform.rotation.w = rot.w();
        transform.transform.rotation.x = rot.x();
        transform.transform.rotation.y = rot.y();
        transform.transform.rotation.z = rot.z();
        return transforms_.setTransform(transform, "test", true);
    }

    std::optional<core::Extrinsic> Lookup() {
        return LookupExtrinsic(transforms_, "imu", "lidar", reason_);
    }

    tf2::BufferCore transforms_;
    std::string reason_;
};

// The chain of the simulated Husky, as robot_state_publisher sends it
TEST_F(ExtrinsicLookupTest, ChainOfTheHusky) {
    Set("base", "imu", Vector3d(0.19, 0.0, 0.149),
        Quaterniond(-2.5973434669646147e-06, 0.7071080798547033, 2.597353007557415e-06,
                    0.707105482506466));
    Set("base", "plate", Vector3d(0.0812, 0.0, 0.245));
    Set("plate", "mount", Vector3d(0.0, 0.0, 0.12));
    Set("mount", "lidar_base", Vector3d(0.0, 0.0, 0.0063));
    Set("lidar_base", "lidar", Vector3d(0.0, 0.0, 0.0377));
    const std::optional<core::Extrinsic> extrinsic = Lookup();
    ASSERT_TRUE(extrinsic) << reason_;
    const Vector3d p = extrinsic->rot * Vector3d(1.0, 2.0, 3.0) + extrinsic->trans;
    EXPECT_LT((extrinsic->trans - Vector3d(0.26, 0.0, -0.1088)).norm(), 2e-6);
    EXPECT_LT((p - Vector3d(3.26, -2.0, 0.8912)).norm(), 5e-5);
}

// 90 deg about z. The rotation of the Husky equals its transpose and would hide a wrong direction;
// here the transpose gives (2.26, -1, 2.8912)
TEST_F(ExtrinsicLookupTest, RotationIsFromLidarToImu) {
    Set("imu", "lidar", Vector3d(0.26, 0.0, -0.1088),
        Quaterniond(Eigen::AngleAxisd(M_PI / 2.0, Vector3d::UnitZ())));
    const std::optional<core::Extrinsic> extrinsic = Lookup();
    ASSERT_TRUE(extrinsic) << reason_;
    const Vector3d p = extrinsic->rot * Vector3d(1.0, 2.0, 3.0) + extrinsic->trans;
    EXPECT_LT((p - Vector3d(-1.74, 1.0, 2.8912)).norm(), 1e-12);
}

TEST_F(ExtrinsicLookupTest, NothingWithAReasonWhileTheFramesAreNotConnected) {
    EXPECT_FALSE(Lookup());
    EXPECT_FALSE(reason_.empty());
    Set("base", "imu", Vector3d::Zero());
    reason_.clear();
    EXPECT_FALSE(Lookup());
    EXPECT_FALSE(reason_.empty());
    Set("other", "lidar", Vector3d::Zero());
    reason_.clear();
    EXPECT_FALSE(Lookup());
    EXPECT_FALSE(reason_.empty());
    Set("base", "other", Vector3d::Zero());
    EXPECT_TRUE(Lookup());
}

TEST_F(ExtrinsicLookupTest, InvalidTransformsAreNotUsed) {
    EXPECT_FALSE(Set("imu", "lidar", Vector3d::Zero(), Quaterniond(2.0, 0.0, 0.0, 0.0)));
    EXPECT_FALSE(Lookup());
    Set("imu", "lidar", Vector3d(std::numeric_limits<double>::infinity(), 0.0, 0.0));
    EXPECT_FALSE(Lookup());
}

TEST_F(ExtrinsicLookupTest, EqualFramesAreRefused) {
    EXPECT_THROW(LookupExtrinsic(transforms_, "unknown", "unknown", reason_), std::runtime_error);
    Set("base", "imu", Vector3d::Zero());
    EXPECT_THROW(LookupExtrinsic(transforms_, "imu", "imu", reason_), std::runtime_error);
}

// The deadline itself is too late, also for an extrinsic that is there by then
TEST_F(ExtrinsicLookupTest, NothingIsAcceptedFromTheDeadlineOn) {
    const auto lookup = [&](const std::string &imu_frame, const std::chrono::nanoseconds waited) {
        return LookupExtrinsicInTime(transforms_, imu_frame, "lidar", waited);
    };
    constexpr std::chrono::nanoseconds kDeadline = kExtrinsicTimeout;
    constexpr std::chrono::nanoseconds kBefore = kDeadline - std::chrono::nanoseconds(1);
    EXPECT_EQ(kDeadline.count(), 10000000000);      // 10 s
    for (const char *imu_frame : {"", "imu"}) {     // no IMU message, no transform
        EXPECT_FALSE(lookup(imu_frame, kBefore));
        EXPECT_THROW(lookup(imu_frame, kDeadline), std::runtime_error);
    }
    Set("imu", "lidar", Vector3d(1.0, 2.0, 3.0));
    EXPECT_FALSE(lookup("", kBefore));
    ASSERT_TRUE(lookup("imu", kBefore));
    EXPECT_EQ(lookup("imu", kBefore)->trans, Vector3d(1.0, 2.0, 3.0));
    EXPECT_THROW(lookup("imu", kDeadline), std::runtime_error);
    EXPECT_THROW(lookup("imu", 2 * kDeadline), std::runtime_error);
}

TEST(AcceptFrame, TheFirstMessageSetsTheFrame) {
    std::string expected;
    EXPECT_THROW(AcceptFrame("LiDAR", "", expected), std::runtime_error);
    EXPECT_TRUE(AcceptFrame("LiDAR", "a", expected));
    EXPECT_FALSE(AcceptFrame("LiDAR", "b", expected));
    EXPECT_FALSE(AcceptFrame("LiDAR", "", expected));
    EXPECT_TRUE(AcceptFrame("LiDAR", "a", expected));
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
