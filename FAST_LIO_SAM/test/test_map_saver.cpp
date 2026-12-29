#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <pcl/io/pcd_io.h>

#include "fast_lio_sam/core/io/map_saver.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

constexpr float kHalfPi = 1.57079633f;

PosePoint Pose(const float x, const float y, const float z, const float yaw, const double time) {
    PosePoint pose;
    pose.x = x;
    pose.y = y;
    pose.z = z;
    pose.intensity = 0.0f;
    pose.roll = 0.0f;
    pose.pitch = 0.0f;
    pose.yaw = yaw;
    pose.time = time;
    return pose;
}

ScanCloud::Ptr Cloud(const std::vector<Eigen::Vector3f> &points) {
    ScanCloud::Ptr cloud(new ScanCloud());
    for (const Eigen::Vector3f &p : points) {
        ScanPoint point;
        point.getVector3fMap() = p;
        point.intensity = 7.0f;
        cloud->push_back(point);
    }
    return cloud;
}

std::string ReadText(const std::string &path) {
    std::ifstream file(path);
    std::stringstream text;
    text << file.rdbuf();
    return text.str();
}

// A new empty directory per test, removed at the end
class MapSaver : public ::testing::Test {
protected:
    void SetUp() override {
        std::string name = (std::filesystem::temp_directory_path() / "map_saver_XXXXXX").string();
        ASSERT_NE(mkdtemp(name.data()), nullptr);
        directory_ = name;
    }
    void TearDown() override { std::filesystem::remove_all(directory_); }

    std::string Path(const std::string &file) const { return directory_ + "/" + file; }
    bool Exists(const std::string &file) const { return std::filesystem::exists(Path(file)); }

    template <typename PointT>
    pcl::PointCloud<PointT> Load(const std::string &file) const {
        pcl::PointCloud<PointT> cloud;
        EXPECT_EQ(pcl::io::loadPCDFile(Path(file), cloud), 0) << file;
        return cloud;
    }

    std::string directory_;
};

// Pose (1, 2, 0.5), yaw 90 deg; LiDAR 0.1 m in front of and 0.2 m above the IMU
MapSnapshot OneKeyframe(const std::vector<Eigen::Vector3f> &points) {
    MapSnapshot snapshot;
    snapshot.keyframes.poses.push_back(Pose(1.0f, 2.0f, 0.5f, kHalfPi, 1.5));
    snapshot.keyframes.clouds.push_back(Cloud(points));
    snapshot.keyframes.extrinsic.trans = Eigen::Vector3d(0.1, 0.0, 0.2);
    return snapshot;
}

TEST_F(MapSaver, PoseFilesHoldOneMatrixPerLine) {
    MapSnapshot snapshot = OneKeyframe({});
    snapshot.keyframes.poses.push_back(Pose(-1.0f, 0.0f, 0.0f, 0.0f, 2.5));
    PosePoint turned = Pose(0.0f, 0.0f, 3.0f, 0.0f, 0.0);
    turned.roll = kHalfPi;
    snapshot.front_end_poses.push_back(turned);
    SavePoses(directory_, snapshot);
    EXPECT_EQ(ReadText(Path("optimized_pose.txt")),
              "-0.000000 -1.000000 0.000000 1.000000 "
              "1.000000 -0.000000 0.000000 2.000000 "
              "0.000000 0.000000 1.000000 0.500000\n"
              "1.000000 0.000000 0.000000 -1.000000 "
              "0.000000 1.000000 0.000000 0.000000 "
              "0.000000 0.000000 1.000000 0.000000\n");
    EXPECT_EQ(ReadText(Path("without_optimized_pose.txt")),
              "1.000000 0.000000 0.000000 0.000000 "
              "0.000000 -0.000000 -1.000000 0.000000 "
              "0.000000 1.000000 -0.000000 3.000000\n");
    ASSERT_TRUE(Exists("gnss_pose.txt"));
    EXPECT_EQ(ReadText(Path("gnss_pose.txt")), "");
}

// R = Rz(1.5) * Ry(-0.2) * Rx(0.1), calculated by hand. As a rotation vector, the same numbers
// give another matrix; with a single angle both agree.
TEST_F(MapSaver, PoseFilesHoldTheAttitudeOfThePose) {
    PosePoint pose = Pose(1.0f, 2.0f, 0.5f, 1.5f, 1.5);
    pose.roll = 0.1f;
    pose.pitch = -0.2f;
    MapSnapshot snapshot;
    snapshot.keyframes.poses.push_back(pose);
    snapshot.front_end_poses.push_back(pose);
    snapshot.gnss_poses.push_back(Pose(4.0f, 5.0f, 6.0f, 0.0f, 1.5));
    SavePoses(directory_, snapshot);
    const std::string line = "0.069327 -0.993915 0.085600 1.000000 "
                             "0.977611 0.050600 -0.204244 2.000000 "
                             "0.198669 0.097843 0.975170 0.500000\n";
    EXPECT_EQ(ReadText(Path("optimized_pose.txt")), line);
    EXPECT_EQ(ReadText(Path("without_optimized_pose.txt")), line);
    EXPECT_EQ(ReadText(Path("gnss_pose.txt")),
              "1.000000 0.000000 0.000000 4.000000 "
              "0.000000 1.000000 0.000000 5.000000 "
              "0.000000 0.000000 1.000000 6.000000\n");
}

TEST_F(MapSaver, KeyframesAreStoredExactly) {
    MapSnapshot snapshot = OneKeyframe({{3.0f, 0.0f, 0.0f}});
    PosePoint &pose = snapshot.keyframes.poses[0];
    pose.roll = 0.1f;
    pose.pitch = -0.2f;
    pose.time = 1797866922.115328070;       // does not fit into a float
    SaveMap(directory_, snapshot, {});
    const PoseCloud loaded = Load<PosePoint>("transformations.pcd");
    ASSERT_EQ(loaded.size(), 1u);
    EXPECT_EQ(loaded[0].x, pose.x);
    EXPECT_EQ(loaded[0].y, pose.y);
    EXPECT_EQ(loaded[0].z, pose.z);
    EXPECT_EQ(loaded[0].roll, pose.roll);
    EXPECT_EQ(loaded[0].pitch, pose.pitch);
    EXPECT_EQ(loaded[0].yaw, pose.yaw);
    EXPECT_EQ(loaded[0].time, pose.time);
    const ScanCloud positions = Load<ScanPoint>("trajectory.pcd");
    ASSERT_EQ(positions.size(), 1u);
    EXPECT_EQ(positions[0].getVector3fMap(), Eigen::Vector3f(1.0f, 2.0f, 0.5f));
}

TEST_F(MapSaver, MapIsInTheWorldFrameAndFiltered) {
    // two points in one voxel of 0.4 m, one far away
    const MapSnapshot snapshot =
        OneKeyframe({{3.0f, 0.0f, 0.0f}, {2.9f, 0.0f, 0.0f}, {9.0f, 0.0f, 0.0f}});
    MapSaveParams params;
    params.voxel_size = 0.4f;
    const ScanCloud::Ptr filtered = SaveMap(directory_, snapshot, params);
    const ScanCloud map = Load<ScanPoint>("GlobalMap.pcd");
    ASSERT_EQ(map.size(), 3u);
    EXPECT_LT((map[0].getVector3fMap() - Eigen::Vector3f(1.0f, 5.1f, 0.7f)).norm(), 1e-6f);
    EXPECT_EQ(map[0].intensity, 7.0f);
    EXPECT_EQ(filtered->size(), 2u);
    const Eigen::Vector3f centroid(1.0f, 5.05f, 0.7f);      // of the two near points
    EXPECT_EQ(std::count_if(filtered->begin(), filtered->end(), [&](const ScanPoint &point) {
        return (point.getVector3fMap() - centroid).norm() < 1e-5f;
    }), 1);
    EXPECT_EQ(Load<ScanPoint>("filterGlobalMap.pcd").size(), 2u);
    EXPECT_FALSE(Exists("SurfMap.pcd"));

    params.res = 0.05f;      // overrides voxel_size
    EXPECT_EQ(SaveMap(directory_, snapshot, params)->size(), 3u);
    EXPECT_EQ(ReadText(Path("SurfMap.pcd")), ReadText(Path("filterGlobalMap.pcd")));
}

// The estimator goes on after the snapshot: new extrinsic, new keyframe, corrected poses
TEST_F(MapSaver, LaterChangesDoNotReachTheFiles) {
    KeyframeStore store;
    Extrinsic live;
    live.trans = Eigen::Vector3d(0.1, 0.0, 0.2);
    store.Publish(Pose(1.0f, 2.0f, 0.5f, kHalfPi, 1.5), Cloud({{3.0f, 0.0f, 0.0f}}), live, {});
    MapSnapshot snapshot;
    snapshot.keyframes = store.Snapshot();
    snapshot.keyframes.extrinsic = live;

    live.trans = Eigen::Vector3d(5.0, 5.0, 5.0);
    live.rot = Eigen::AngleAxisd(1.0, Eigen::Vector3d::UnitX());
    store.Publish(Pose(7.0f, 7.0f, 7.0f, 0.0f, 2.5), Cloud({{1.0f, 1.0f, 1.0f}}), live,
                  {Pose(9.0f, 9.0f, 9.0f, 0.0f, 1.5), Pose(8.0f, 8.0f, 8.0f, 0.0f, 2.5)});
    SavePoses(directory_, snapshot);
    SaveMap(directory_, snapshot, {});

    const ScanCloud map = Load<ScanPoint>("GlobalMap.pcd");
    ASSERT_EQ(map.size(), 1u);
    EXPECT_LT((map[0].getVector3fMap() - Eigen::Vector3f(1.0f, 5.1f, 0.7f)).norm(), 1e-6f);
    const PoseCloud poses = Load<PosePoint>("transformations.pcd");
    ASSERT_EQ(poses.size(), 1u);
    EXPECT_EQ(poses[0].x, 1.0f);
    const std::string text = ReadText(Path("optimized_pose.txt"));
    EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 1);
}

TEST_F(MapSaver, NoKeyframeYet) {
    SavePoses(directory_, {});
    EXPECT_TRUE(SaveMap(directory_, {}, {})->empty());
    EXPECT_TRUE(Load<ScanPoint>("GlobalMap.pcd").empty());
}

TEST(SaveDirectory, IsBelowHome) {
    EXPECT_EQ(SaveDirectory("/home/me", "maps"), "/home/me/maps");
    EXPECT_EQ(SaveDirectory("/home/me", "/maps"), "/home/me/maps");
    EXPECT_EQ(SaveDirectory("/home/me/", "//maps/./a/"), "/home/me/maps/a/");
    EXPECT_EQ(SaveDirectory("/home/me", "a..b/..c"), "/home/me/a..b/..c");   // plain names
    EXPECT_EQ(SaveDirectory("/home/me", ""), "/home/me/");
    EXPECT_THROW(SaveDirectory("", "maps"), std::invalid_argument);
    for (const char *bad : {"..", "/..", "../maps", "/../maps", "maps/..", "maps/../../x"}) {
        EXPECT_THROW(SaveDirectory("/home/me", bad), std::invalid_argument) << bad;
    }
}

TEST(SelectVoxelSize, RequestedOrConfigured) {
    MapSaveParams params;
    params.voxel_size = 0.4f;
    EXPECT_EQ(SelectVoxelSize(params), 0.4f);
    params.res = 0.01f;      // the smallest one
    EXPECT_EQ(SelectVoxelSize(params), 0.01f);
}

TEST_F(MapSaver, UnusableVoxelSizeIsRefusedBeforeAnyFile) {
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const float bad : {-0.4f, 0.0099f, 1e-30f, inf, -inf, nan}) {
        MapSaveParams requested;
        requested.res = bad;
        EXPECT_THROW(SaveMap(directory_, {}, requested), std::invalid_argument) << bad;
        MapSaveParams configured;
        configured.voxel_size = bad;
        EXPECT_THROW(SaveMap(directory_, {}, configured), std::invalid_argument) << bad;
    }
    MapSaveParams zero;
    zero.voxel_size = 0.0f;
    EXPECT_THROW(SaveMap(directory_, {}, zero), std::invalid_argument);
    EXPECT_TRUE(std::filesystem::is_empty(directory_));
}

TEST_F(MapSaver, FailedWritesAreReported) {
    const MapSnapshot snapshot = OneKeyframe({{3.0f, 0.0f, 0.0f}});
    EXPECT_THROW(SavePoses(Path("missing"), snapshot), std::runtime_error);
    EXPECT_THROW(SaveMap(Path("missing"), snapshot, {}), std::runtime_error);
    // /dev/full can be opened, but every write fails as on a full disk
    std::filesystem::create_symlink("/dev/full", Path("optimized_pose.txt"));
    EXPECT_THROW(SavePoses(directory_, snapshot), std::runtime_error);
    std::filesystem::create_symlink("/dev/full", Path("GlobalMap.pcd"));
    EXPECT_THROW(SaveMap(directory_, snapshot, {}), std::runtime_error);
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
