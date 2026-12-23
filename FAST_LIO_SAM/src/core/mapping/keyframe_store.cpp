#include "fast_lio_sam/core/mapping/keyframe_store.hpp"

#include <cmath>
#include <stdexcept>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

namespace fast_lio_sam {
namespace core {
namespace {

Eigen::Affine3f ToAffine(const PosePoint &pose) {
    return pcl::getTransformation(pose.x, pose.y, pose.z,
                                  pose.roll, pose.pitch, pose.yaw);
}

float Distance(const ScanPoint &a, const ScanPoint &b) {
    return std::sqrt((a.x - b.x) * (a.x - b.x) +
                     (a.y - b.y) * (a.y - b.y) +
                     (a.z - b.z) * (a.z - b.z));
}

void Downsample(const ScanCloud::ConstPtr &cloud, const float voxel_size, ScanCloud &result) {
    pcl::VoxelGrid<ScanPoint> filter;
    filter.setLeafSize(voxel_size, voxel_size, voxel_size);
    filter.setInputCloud(cloud);
    filter.filter(result);
}

}  // namespace

void KeyframeStore::Publish(const PosePoint &pose, const ScanCloud::ConstPtr &cloud,
                            const Extrinsic &extrinsic, const std::vector<PosePoint> &corrected) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!cloud) {
        throw std::invalid_argument("KeyframeStore: keyframe without a cloud");
    }
    if (!corrected.empty() && corrected.size() != keyframes_.poses.size() + 1) {
        throw std::invalid_argument("KeyframeStore: corrections do not match the keyframes");
    }
    PosePoint keyframe = pose;
    keyframe.intensity = static_cast<float>(keyframes_.poses.size());
    keyframes_.poses.push_back(keyframe);
    keyframes_.clouds.push_back(cloud);
    keyframes_.extrinsic = extrinsic;
    if (!corrected.empty()) {
        Correct_(corrected);
    }
}

void KeyframeStore::Correct(const std::vector<PosePoint> &corrected) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (corrected.size() != keyframes_.poses.size()) {
        throw std::invalid_argument("KeyframeStore: corrections do not match the keyframes");
    }
    Correct_(corrected);
}

KeyframeSnapshot KeyframeStore::Snapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return keyframes_;
}

int KeyframeStore::size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<int>(keyframes_.poses.size());
}

PosePoint KeyframeStore::last() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (keyframes_.poses.empty()) {
        throw std::out_of_range("KeyframeStore: no keyframe yet");
    }
    return keyframes_.poses.back();
}

void KeyframeStore::Correct_(const std::vector<PosePoint> &corrected) {
    for (std::size_t i = 0; i < corrected.size(); i++) {
        PosePoint &pose = keyframes_.poses[i];
        pose.x = corrected[i].x;
        pose.y = corrected[i].y;
        pose.z = corrected[i].z;
        pose.roll = corrected[i].roll;
        pose.pitch = corrected[i].pitch;
        pose.yaw = corrected[i].yaw;
    }
}

bool IsNewKeyframe(const PosePoint &last, const PosePoint &now,
                   const float min_dist, const float min_angle) {
    const Eigen::Affine3f motion = ToAffine(last).inverse() * ToAffine(now);
    float x, y, z, roll, pitch, yaw;
    pcl::getTranslationAndEulerAngles(motion, x, y, z, roll, pitch, yaw);
    const bool small = std::abs(roll) < min_angle && std::abs(pitch) < min_angle &&
                       std::abs(yaw) < min_angle &&
                       std::sqrt(x * x + y * y + z * z) < min_dist;
    return !small;
}

ScanCloud::Ptr Positions(const PoseCloud &poses) {
    ScanCloud::Ptr positions(new ScanCloud());
    for (const PosePoint &pose : poses) {
        ScanPoint position;
        position.x = pose.x;
        position.y = pose.y;
        position.z = pose.z;
        position.intensity = pose.intensity;
        positions->push_back(position);
    }
    return positions;
}

ScanCloud::Ptr TransformCloud(const ScanCloud &cloud, const PosePoint &pose,
                              const Extrinsic &extrinsic, const int num_threads) {
    Eigen::Isometry3d T_imu_lidar(extrinsic.rot);
    T_imu_lidar.pretranslate(extrinsic.trans);
    Eigen::Isometry3d T_world_imu;
    T_world_imu.matrix() = ToAffine(pose).matrix().cast<double>();
    const Eigen::Isometry3d T = T_world_imu * T_imu_lidar;

    const int size = static_cast<int>(cloud.size());
    ScanCloud::Ptr result(new ScanCloud());
    result->resize(size);

    #pragma omp parallel for num_threads(num_threads)
    for (int i = 0; i < size; i++) {
        const ScanPoint &from = cloud[i];
        ScanPoint &to = (*result)[i];
        to.x = T(0, 0) * from.x + T(0, 1) * from.y + T(0, 2) * from.z + T(0, 3);
        to.y = T(1, 0) * from.x + T(1, 1) * from.y + T(1, 2) * from.z + T(1, 3);
        to.z = T(2, 0) * from.x + T(2, 1) * from.y + T(2, 2) * from.z + T(2, 3);
        to.intensity = from.intensity;
    }
    return result;
}

ScanCloud::Ptr BuildSubmap(const KeyframeSnapshot &keyframes, const Extrinsic &extrinsic,
                           const SubmapParams &params, const int num_threads) {
    // keyframes within the radius, thinned to one position per cell
    const ScanCloud::Ptr positions = Positions(keyframes.poses);
    const ScanPoint latest = positions->back();
    std::vector<int> indices;
    std::vector<float> sq_dist;
    pcl::KdTreeFLANN<ScanPoint> tree;
    tree.setInputCloud(positions);
    tree.radiusSearch(latest, params.radius, indices, sq_dist, 0);
    ScanCloud::Ptr nearby(new ScanCloud());
    for (const int index : indices) {
        nearby->push_back((*positions)[index]);
    }
    ScanCloud cells;
    Downsample(nearby, params.keyframe_spacing, cells);

    ScanCloud::Ptr dense(new ScanCloud());
    for (const ScanPoint &cell : cells) {
        if (Distance(cell, latest) > params.radius) {
            continue;
        }
        const int index = static_cast<int>(cell.intensity);     // mean index of the cell
        *dense += *TransformCloud(*keyframes.clouds[index], keyframes.poses[index],
                                  extrinsic, num_threads);
    }
    ScanCloud::Ptr submap(new ScanCloud());
    Downsample(dense, params.voxel_size, *submap);
    return submap;
}

}  // namespace core
}  // namespace fast_lio_sam
