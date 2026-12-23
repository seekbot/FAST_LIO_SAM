#ifndef FAST_LIO_SAM_CORE_MAPPING_LOCAL_MAP_HPP_
#define FAST_LIO_SAM_CORE_MAPPING_LOCAL_MAP_HPP_

#include <memory>
#include <vector>

#include <Eigen/Core>

#include "fast_lio_sam/core/common/point_types.hpp"

class KD_TREE;  // third_party/ikd-Tree, included only in the source file

namespace fast_lio_sam {
namespace core {

constexpr int kNumMatchPoints{5};       // [-] map points used to fit a plane
constexpr float kMoveThreshold{1.5f};   // [-] the cube keeps this many detection ranges of margin

using ScanPoints = ScanCloud::VectorType;

// cube_side must exceed 3.5 * det_range, otherwise the cube does not stay around the LiDAR
struct LocalMapParams {
    double cube_side{1000.0};           // [m] side of the cube of map kept around the LiDAR
    float det_range{100.0f};            // [m] detection range of the LiDAR
    double voxel_size{0.5};             // [m] at most one downsampled point per voxel
};

// World-frame map points around the LiDAR in an ikd-Tree. Not thread-safe, except
// that FindNearest may be called from several threads while nothing else runs.
class LocalMap {
public:
    explicit LocalMap(const LocalMapParams &params);
    ~LocalMap();

    bool empty() const;     // true until Build
    int NumPoints() const;  // points not marked as deleted
    ScanPoints Points() const;
    const Eigen::Vector3f &cube_min() const { return cube_min_; }   // [m]
    const Eigen::Vector3f &cube_max() const { return cube_max_; }   // [m]

    void Build(const ScanPoints &points);       // from the first scan
    void Rebuild(const ScanPoints &points);     // replaces the map, e.g. after a loop closure

    // Centres the cube on the LiDAR at the first call; later moves it when the LiDAR comes close
    // to a side, and deletes the points left behind
    void MoveCube(const Eigen::Vector3d &lidar_pos);

    // The closest map points, nearest first, and their squared distances [m^2]
    void FindNearest(const ScanPoint &point, ScanPoints &nearest,
                     std::vector<float> &sq_dist) const;

    // Adds the points of a scan; nearest[i] are the map points found for points[i], or empty.
    // A point is dropped if one of them is closer to the centre of its voxel.
    // Throws std::invalid_argument if the sizes differ.
    void Add(const ScanPoints &points, const std::vector<ScanPoints> &nearest);

private:
    LocalMapParams params_;
    std::unique_ptr<KD_TREE> tree_;     // about 80 MB, therefore never on the stack
    bool cube_initialized_{false};
    Eigen::Vector3f cube_min_ = Eigen::Vector3f::Zero();    // [m] world
    Eigen::Vector3f cube_max_ = Eigen::Vector3f::Zero();    // [m] world
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_MAPPING_LOCAL_MAP_HPP_
