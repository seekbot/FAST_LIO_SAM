#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "fast_lio_sam/core/preprocessing/lidar_preprocessor.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kNan = std::numeric_limits<float>::quiet_NaN();

template <typename PointT>
PointT MakePoint(const float x, const float y, const float z, const int ring) {
    PointT p{};
    p.x = x;
    p.y = y;
    p.z = z;
    p.intensity = 10.0f * x;
    p.ring = ring;
    return p;
}

template <typename PointT>
PointT AtYaw(const double yaw_deg, const int ring) {
    const double yaw = yaw_deg * M_PI / 180.0;
    return MakePoint<PointT>(5.0 * std::cos(yaw), 5.0 * std::sin(yaw), 0.0f, ring);
}

LidarPreprocessorParams Params(const int point_filter_num, const double blind) {
    LidarPreprocessorParams params;
    params.point_filter_num = point_filter_num;
    params.blind = blind;
    params.scan_line = 2;
    return params;
}

// The size and flags PCL and ROS conversions rely on
void ExpectConsistentMetadata(const ScanCloud &cloud) {
    EXPECT_EQ(static_cast<std::size_t>(cloud.width) * cloud.height, cloud.points.size());
    EXPECT_TRUE(cloud.is_dense);
}

template <typename PointT>
class SpinningLidar : public ::testing::Test {};
using SpinningTypes = ::testing::Types<VelodynePoint, RobosensePoint>;
TYPED_TEST_SUITE(SpinningLidar, SpinningTypes);

// Given times: [us] to [ms]; index decimation; points at or inside the blind range dropped
TYPED_TEST(SpinningLidar, GivenTimesAreConvertedDecimatedAndFiltered) {
    pcl::PointCloud<TypeParam> scan;
    for (const float x : {2.0f, 3.0f, 0.5f, 4.0f, 1.0f, 5.0f, 6.0f}) {
        scan.push_back(MakePoint<TypeParam>(x, 0.0f, 0.0f, 9));  // ring 9 is unused here
        scan.back().time = 1500.0f * scan.size();
    }
    ScanCloud out;
    LidarPreprocessor(Params(2, 1.0)).Process(scan, out);
    ASSERT_EQ(out.points.size(), 2u);  // indices 0, 2, 4, 6; x = 0.5 and x = 1.0 are blind
    EXPECT_FLOAT_EQ(out.points[0].x, 2.0f);
    EXPECT_FLOAT_EQ(out.points[0].intensity, 20.0f);
    EXPECT_FLOAT_EQ(out.points[0].curvature, 1.5f);
    EXPECT_FLOAT_EQ(out.points[1].x, 6.0f);
    EXPECT_FLOAT_EQ(out.points[1].curvature, 10.5f);
    ExpectConsistentMetadata(out);
}

// No times: omega = 0.361 * 10 Hz = 3.61 deg/ms, clockwise from each ring's first point
TYPED_TEST(SpinningLidar, TimesFromAzimuthPerRing) {
    pcl::PointCloud<TypeParam> scan;
    scan.push_back(AtYaw<TypeParam>(100.0, 0));
    scan.push_back(AtYaw<TypeParam>(50.0, 1));
    scan.push_back(AtYaw<TypeParam>(63.9, 0));    // 36.1 deg after ring 0's first point
    scan.push_back(AtYaw<TypeParam>(13.9, 1));    // 36.1 deg after ring 1's first point
    scan.push_back(AtYaw<TypeParam>(136.1, 0));   // 323.9 deg after ring 0's first point
    ScanCloud out;
    LidarPreprocessor(Params(1, 1.0)).Process(scan, out);
    ASSERT_EQ(out.points.size(), 3u);             // the first point of each ring is dropped
    EXPECT_NEAR(out.points[0].curvature, 10.0, 1e-3);
    EXPECT_NEAR(out.points[1].curvature, 10.0, 1e-3);
    EXPECT_NEAR(out.points[2].curvature, 323.9 / 3.61, 1e-3);
}

TYPED_TEST(SpinningLidar, InvalidRingsAreDroppedOnlyWhenTimesComeFromAzimuth) {
    pcl::PointCloud<TypeParam> scan;
    scan.push_back(AtYaw<TypeParam>(100.0, 0));
    scan.push_back(AtYaw<TypeParam>(90.0, 2));      // scan_line is 2
    scan.push_back(AtYaw<TypeParam>(80.0, 65535));
    scan.push_back(AtYaw<TypeParam>(63.9, 0));
    ScanCloud out;
    LidarPreprocessor(Params(1, 1.0)).Process(scan, out);
    ASSERT_EQ(out.points.size(), 1u);
    EXPECT_NEAR(out.points[0].curvature, 10.0, 1e-3);
    scan.back().time = 1.0f;
    LidarPreprocessor(Params(1, 1.0)).Process(scan, out);
    EXPECT_EQ(out.points.size(), 4u);
}

// A non-finite first point must not set its ring's start, nor shift the decimation index
TYPED_TEST(SpinningLidar, NonFinitePointsAreIgnored) {
    pcl::PointCloud<TypeParam> scan;
    scan.push_back(MakePoint<TypeParam>(kInf, kInf, kInf, 0));
    scan.push_back(AtYaw<TypeParam>(100.0, 0));
    scan.push_back(AtYaw<TypeParam>(63.9, 0));
    scan.push_back(MakePoint<TypeParam>(3.0f, kNan, 0.0f, 0));
    scan.push_back(AtYaw<TypeParam>(27.8, 0));
    ScanCloud out;
    LidarPreprocessor(Params(2, 1.0)).Process(scan, out);
    ASSERT_EQ(out.points.size(), 2u);             // indices 2 and 4
    EXPECT_NEAR(out.points[0].curvature, 10.0, 1e-3);
    EXPECT_NEAR(out.points[1].curvature, 20.0, 1e-3);
}

TYPED_TEST(SpinningLidar, EmptyScanGivesEmptyResult) {
    ScanCloud out;
    out.push_back(ScanPoint());
    out.is_dense = false;
    LidarPreprocessor(Params(1, 1.0)).Process(pcl::PointCloud<TypeParam>(), out);
    EXPECT_TRUE(out.points.empty());
    ExpectConsistentMetadata(out);
}

// Points were received but none survives: all inside the blind range or non-finite
TYPED_TEST(SpinningLidar, FullyFilteredScanGivesEmptyResult) {
    pcl::PointCloud<TypeParam> scan;
    scan.push_back(MakePoint<TypeParam>(0.5f, 0.0f, 0.0f, 0));
    scan.push_back(MakePoint<TypeParam>(kNan, kNan, kNan, 0));
    scan.back().time = 1.0f;
    ScanCloud out;
    LidarPreprocessor(Params(1, 1.0)).Process(scan, out);
    EXPECT_FALSE(scan.empty());
    EXPECT_TRUE(out.points.empty());
    ExpectConsistentMetadata(out);
}

// Ouster: t in [ns]; a point exactly at the blind range is kept (upstream's comparison)
TEST(Ouster, TimesDecimationBlindAndNonFinite) {
    pcl::PointCloud<OusterPoint> scan;
    for (const float x : {2.0f, 3.0f, 0.5f, 4.0f, 1.0f, 5.0f, kNan, 7.0f, kInf}) {
        scan.push_back(MakePoint<OusterPoint>(x, 0.0f, 0.0f, 200));
        scan.back().t = 2500000u * scan.size();
    }
    ScanCloud out;
    LidarPreprocessor(Params(2, 1.0)).Process(scan, out);
    ASSERT_EQ(out.points.size(), 2u);             // indices 0 and 4
    EXPECT_FLOAT_EQ(out.points[0].curvature, 2.5f);
    EXPECT_FLOAT_EQ(out.points[1].x, 1.0f);
    EXPECT_FLOAT_EQ(out.points[1].curvature, 12.5f);
    ExpectConsistentMetadata(out);
    LidarPreprocessor(Params(2, 1.0)).Process(pcl::PointCloud<OusterPoint>(), out);
    EXPECT_TRUE(out.points.empty());
}

// Every 2nd finite point: x = 1, 3 and 5; the first one is inside the blind range
TEST(Snapshot, NonFinitePointsDoNotCountForTheDecimation) {
    pcl::PointCloud<pcl::PointXYZI> scan;
    for (const float x : {1.0f, kInf, 2.0f, 3.0f, kNan, -kInf, 4.0f, 5.0f}) {
        pcl::PointXYZI p;
        p.x = x;
        p.intensity = 10.0f * x;
        scan.push_back(p);
    }
    ScanCloud out;
    LidarPreprocessor(Params(2, 1.5)).Process(scan, out);
    ExpectConsistentMetadata(out);
    ASSERT_EQ(out.size(), 2u);
    EXPECT_FLOAT_EQ(out[0].x, 3.0f);
    EXPECT_FLOAT_EQ(out[1].x, 5.0f);
    EXPECT_FLOAT_EQ(out[1].intensity, 50.0f);
    for (const ScanPoint &point : out) {
        EXPECT_FLOAT_EQ(point.curvature, kSnapshotTime);
    }

    scan.resize(2);
    scan[0].x = kNan;
    LidarPreprocessor(Params(1, 0.0)).Process(scan, out);
    EXPECT_TRUE(out.empty());
}

TEST(Params, ValuesOutsideTheirRangeAreRefused) {
    EXPECT_NO_THROW(LidarPreprocessor(Params(1, 0.0)));
    for (const int invalid : {0, -1}) {
        EXPECT_THROW(LidarPreprocessor(Params(invalid, 1.0)), std::invalid_argument);
        LidarPreprocessorParams params;
        params.scan_line = invalid;
        EXPECT_THROW(LidarPreprocessor{params}, std::invalid_argument);
        params = LidarPreprocessorParams();
        params.scan_rate = invalid;
        EXPECT_THROW(LidarPreprocessor{params}, std::invalid_argument);
    }
    for (const double invalid : {-0.1, static_cast<double>(kInf), static_cast<double>(kNan)}) {
        EXPECT_THROW(LidarPreprocessor(Params(1, invalid)), std::invalid_argument);
    }
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
