#include "fast_lio_sam/core/mapping/local_map.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <ikd-Tree/ikd_Tree.h>

namespace fast_lio_sam {
namespace core {
namespace {

float SquaredDist(const ScanPoint &a, const ScanPoint &b) {
    return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) +
           (a.z - b.z) * (a.z - b.z);
}

// Centre of the voxel that contains p
ScanPoint VoxelCentre(const ScanPoint &p, const double size) {
    ScanPoint centre;
    centre.x = std::floor(p.x / size) * size + 0.5 * size;
    centre.y = std::floor(p.y / size) * size + 0.5 * size;
    centre.z = std::floor(p.z / size) * size + 0.5 * size;
    return centre;
}

// Upstream's test: farther than half a voxel from the centre along all three axes
bool OutsideOnAllAxes(const ScanPoint &p, const ScanPoint &centre, const double size) {
    return std::fabs(p.x - centre.x) > 0.5 * size &&
           std::fabs(p.y - centre.y) > 0.5 * size &&
           std::fabs(p.z - centre.z) > 0.5 * size;
}

}  // namespace

LocalMap::LocalMap(const LocalMapParams &params)
    : params_(params), tree_(std::make_unique<KD_TREE>()) {}

LocalMap::~LocalMap() = default;

bool LocalMap::empty() const {
    return tree_->Root_Node == nullptr;
}

int LocalMap::NumPoints() const {
    return tree_->validnum();
}

ScanPoints LocalMap::Points() const {
    ScanPoints points;
    tree_->flatten(tree_->Root_Node, points, NOT_RECORD);
    return points;
}

void LocalMap::Build(const ScanPoints &points) {
    tree_->set_downsample_param(params_.voxel_size);
    tree_->Build(points);
}

void LocalMap::Rebuild(const ScanPoints &points) {
    // Not KD_TREE::reconstruct(): it deletes the tree while the tree's own thread
    // may still be rebalancing it. The destructor waits for that thread first.
    tree_.reset();
    tree_ = std::make_unique<KD_TREE>();
    Build(points);
}

void LocalMap::MoveCube(const Eigen::Vector3d &lidar_pos) {
    if (!cube_initialized_) {
        for (int i = 0; i < 3; i++) {
            cube_min_[i] = lidar_pos[i] - params_.cube_side / 2.0;
            cube_max_[i] = lidar_pos[i] + params_.cube_side / 2.0;
        }
        cube_initialized_ = true;
        return;
    }

    const float margin = kMoveThreshold * params_.det_range;    // [m]
    const float step = std::max((params_.cube_side - 2.0 * kMoveThreshold * params_.det_range) *
                                0.5 * 0.9, double(params_.det_range * (kMoveThreshold - 1)));  // [m]
    Eigen::Vector3f new_min = cube_min_;
    Eigen::Vector3f new_max = cube_max_;
    std::vector<BoxPointType> left_behind;
    for (int i = 0; i < 3; i++) {
        const float to_min = std::fabs(lidar_pos[i] - cube_min_[i]);
        const float to_max = std::fabs(lidar_pos[i] - cube_max_[i]);
        if (to_min > margin && to_max > margin) {
            continue;
        }
        BoxPointType box;   // the old cube, cut down along axis i to the part left behind
        for (int k = 0; k < 3; k++) {
            box.vertex_min[k] = cube_min_[k];
            box.vertex_max[k] = cube_max_[k];
        }
        if (to_min <= margin) {
            new_min[i] -= step;
            new_max[i] -= step;
            box.vertex_min[i] = cube_max_[i] - step;
        } else {
            new_min[i] += step;
            new_max[i] += step;
            box.vertex_max[i] = cube_min_[i] + step;
        }
        left_behind.push_back(box);
    }
    if (left_behind.empty()) {
        return;
    }
    cube_min_ = new_min;
    cube_max_ = new_max;

    ScanPoints removed;     // the tree stores removed points until they are collected; not used
    tree_->acquire_removed_points(removed);
    tree_->Delete_Point_Boxes(left_behind);
}

void LocalMap::FindNearest(const ScanPoint &point, ScanPoints &nearest,
                           std::vector<float> &sq_dist) const {
    tree_->Nearest_Search(point, kNumMatchPoints, nearest, sq_dist);
}

void LocalMap::Add(const ScanPoints &points, const std::vector<ScanPoints> &nearest) {
    if (nearest.size() != points.size()) {
        throw std::invalid_argument("LocalMap::Add: points and nearest differ in size");
    }
    ScanPoints downsampled;     // the tree keeps one point per voxel
    ScanPoints unchanged;       // no map point near their voxel
    downsampled.reserve(points.size());
    unchanged.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); i++) {
        if (nearest[i].empty()) {
            downsampled.push_back(points[i]);
            continue;
        }
        const ScanPoint centre = VoxelCentre(points[i], params_.voxel_size);
        if (OutsideOnAllAxes(nearest[i][0], centre, params_.voxel_size)) {
            unchanged.push_back(points[i]);
            continue;
        }
        const float dist = SquaredDist(points[i], centre);
        const bool closer_exists =
            nearest[i].size() >= kNumMatchPoints &&
            std::any_of(nearest[i].begin(), nearest[i].begin() + kNumMatchPoints,
                        [&](const ScanPoint &p) { return SquaredDist(p, centre) < dist; });
        if (!closer_exists) {
            downsampled.push_back(points[i]);
        }
    }
    tree_->Add_Points(downsampled, true);
    tree_->Add_Points(unchanged, false);
}

}  // namespace core
}  // namespace fast_lio_sam
