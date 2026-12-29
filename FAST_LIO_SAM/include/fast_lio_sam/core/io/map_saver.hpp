#ifndef FAST_LIO_SAM_CORE_IO_MAP_SAVER_HPP_
#define FAST_LIO_SAM_CORE_IO_MAP_SAVER_HPP_

#include <string>

#include "fast_lio_sam/core/mapping/keyframe_store.hpp"

namespace fast_lio_sam {
namespace core {

constexpr float kMinMapVoxelSize{0.01f};        // [m] smallest supported voxel size of a saved map

// Everything a save needs, copied on the estimator thread; the clouds are shared and never change
struct MapSnapshot {
    KeyframeSnapshot keyframes;     // extrinsic: at the time of the save
    PoseCloud front_end_poses;      // of every 10th updated scan
    PoseCloud gnss_poses;           // positions only, roll, pitch and yaw are 0
};

struct MapSaveParams {
    float res{0.0f};                // [m] requested voxel size; 0: use voxel_size
    float voxel_size{0.2f};         // [m] configured voxel size
    int num_threads{2};
};

// home/destination, also if destination starts with a slash.
// Throws std::invalid_argument if home is empty or a part of destination is ".."
std::string SaveDirectory(const std::string &home, const std::string &destination);

// Voxel size [m] that a save will use.
// Throws std::invalid_argument if it is not finite or below kMinMapVoxelSize
float SelectVoxelSize(const MapSaveParams &params);

// SavePoses and SaveMap write into an existing directory & share no state.
// They throw std::runtime_error if a file can't be written completely; files written before stay.

// optimized_pose.txt, without_optimized_pose.txt & gnss_pose.txt, one 3x4 matrix per line
void SavePoses(const std::string &dir, const MapSnapshot &snapshot);

// trajectory.pcd, transformations.pcd, GlobalMap.pcd (all points) & filterGlobalMap.pcd and, for
// a requested resolution, SurfMap.pcd with the same points. Returns the filtered map.
// Throws like SelectVoxelSize before any file is opened.
ScanCloud::Ptr SaveMap(const std::string &dir, const MapSnapshot &snapshot,
                       const MapSaveParams &params);

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_IO_MAP_SAVER_HPP_
