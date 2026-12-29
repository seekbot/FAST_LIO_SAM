#include "fast_lio_sam/core/io/map_saver.hpp"

#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include "fast_lio_sam/core/mapping/loop_closer.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

// One line per pose: the rows of [R | t], 6 decimals
void WritePoses(const std::string &path, const PoseCloud &poses) {
    std::ofstream file(path);
    if (!file) {
        throw std::runtime_error("cannot open " + path);
    }
    file << std::fixed;
    for (const PosePoint &pose : poses) {
        const gtsam::Pose3 transform = ToPose3(pose);
        const Eigen::Matrix3d R = transform.rotation().matrix().array() + 0.0;  // no -0
        const Eigen::Vector3d t = transform.translation();
        for (int row = 0; row < 3; row++) {
            file << R(row, 0) << ' ' << R(row, 1) << ' ' << R(row, 2) << ' ' << t(row)
                 << (row < 2 ? ' ' : '\n');
        }
    }
    file.close();       // writes the rest; sets the error state if that fails
    if (!file) {
        throw std::runtime_error("cannot write " + path);
    }
}

template <typename PointT>
void WritePcd(const std::string &path, const pcl::PointCloud<PointT> &cloud) {
    int result = 0;
    try {
        result = pcl::io::savePCDFileBinary(path, cloud);
    } catch (const pcl::PCLException &error) {
        throw std::runtime_error("cannot write " + path + error.what());
    }
    if (result != 0) {
        throw std::runtime_error("cannot write " + path);
    }
}

}  // namespace

std::string SaveDirectory(const std::string &home, const std::string &destination) {
    if (home.empty()) {
        throw std::invalid_argument("HOME is not set");
    }
    for (const std::filesystem::path &part : std::filesystem::path(destination)) {
        if (part == "..") {
            throw std::invalid_argument("'..' is not allowed in the save directory " +
                                        destination);
        }
    }
    return std::filesystem::path(home + "/" + destination).lexically_normal().string();
}

float SelectVoxelSize(const MapSaveParams &params) {
    const float size = params.res != 0.0f ? params.res : params.voxel_size;
    if (!std::isfinite(size) || size < kMinMapVoxelSize) {
        throw std::invalid_argument("map voxel size must be finite and at least 0.01 m");
    }
    return size;
}

void SavePoses(const std::string &dir, const MapSnapshot &snapshot) {
    WritePoses(dir + "/optimized_pose.txt", snapshot.keyframes.poses);
    WritePoses(dir + "/without_optimized_pose.txt", snapshot.front_end_poses);
    WritePoses(dir + "/gnss_pose.txt", snapshot.gnss_poses);
}

ScanCloud::Ptr SaveMap(const std::string &dir, const MapSnapshot &snapshot,
                       const MapSaveParams &params) {
    const float voxel_size = SelectVoxelSize(params);
    const KeyframeSnapshot &keyframes = snapshot.keyframes;
    WritePcd(dir + "/trajectory.pcd", *Positions(keyframes.poses));
    WritePcd(dir + "/transformations.pcd", keyframes.poses);

    ScanCloud::Ptr map(new ScanCloud());
    for (std::size_t i = 0; i < keyframes.poses.size(); i++) {
        *map += *TransformCloud(*keyframes.clouds[i], keyframes.poses[i],
                                keyframes.extrinsic, params.num_threads);
    }
    ScanCloud::Ptr filtered(new ScanCloud());
    if (!map->empty()) {
        pcl::VoxelGrid<ScanPoint> filter;
        filter.setLeafSize(voxel_size, voxel_size, voxel_size);
        filter.setInputCloud(map);
        filter.filter(*filtered);
    }
    if (params.res != 0.0f) {
        WritePcd(dir + "/SurfMap.pcd", *filtered);
    }
    WritePcd(dir + "/filterGlobalMap.pcd", *filtered);
    WritePcd(dir + "/GlobalMap.pcd", *map);
    return filtered;
}

}  // namespace core
}  // namespace fast_lio_sam
