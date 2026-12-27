#ifndef FAST_LIO_SAM_CORE_ESTIMATION_LIO_FRONTEND_HPP_
#define FAST_LIO_SAM_CORE_ESTIMATION_LIO_FRONTEND_HPP_

#include <cstdint>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>

#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/estimation/filter_state.hpp"
#include "fast_lio_sam/core/mapping/local_map.hpp"

namespace fast_lio_sam {
namespace core {

constexpr double kPointVariance{0.001};     // [m^2] noise of one point-to-plane distance
constexpr double kConvergedStep{0.001};     // [m, rad, ...] a smaller step counts as converged
constexpr float kMaxSqMatchDist{5.0f};      // [m^2] to the farthest of the matched map points
constexpr int kMinScanPoints{5};            // [-] downsampled points needed for an update

struct LioFrontendParams {
    int max_iters{3};                   // [-] the filter evaluates the scan at most once more
    double scan_voxel_size{0.5};        // [m] downsampling of each scan
    bool estimate_extrinsic{false};     // refine the LiDAR-IMU extrinsic online
    LocalMapParams map;
};

enum class ScanResult {
    kSkipped,       // too few points
    kMapStarted,    // the map was empty: built from this scan at the predicted pose
    kUpdated        // the filter update ran; with num_matches() == 0 it kept the prediction
};

// Corrects the predicted filter with one deskewed scan by matching it to planes in the local map.
// Per scan: predict filter(), ProcessScan, optionally CorrectPose and RebuildMap (back end), then
// AddScanToMap if the result was kUpdated. Not thread-safe: one thread calls everything.
class LioFrontend {
public:
    explicit LioFrontend(const LioFrontendParams &params);

    // scan: deskewed, in the LiDAR frame at the scan end
    ScanResult ProcessScan(const ScanCloud::ConstPtr &scan);

    // Replaces the pose of the filter; its covariance stays as it is
    void CorrectPose(const Eigen::Vector3d &pos, const Eigen::Quaterniond &rot);

    // points: world frame. AddScanToMap then adds the whole last scan.
    void RebuildMap(const ScanPoints &points);

    // Adds the last scan at the current pose. use_matches: drop points that the map already
    // covers, judged by the map points found in ProcessScan
    void AddScanToMap(bool use_matches);

    Filter &filter() { return filter_; }                // predicted by ImuProcessor
    const Filter &filter() const { return filter_; }
    const LocalMap &map() const { return map_; }
    const ScanCloud &scan() const { return *scan_; }    // last scan, downsampled, LiDAR frame
    int num_matches() const { return static_cast<int>(matches_.size()); }   // last evaluation

private:
    struct Match {
        Eigen::Vector3d p_lidar;    // [m]
        Eigen::Vector3d normal;     // of the plane, world frame
        double dist;                // [m] signed, to the plane
    };
    using Measurement = esekfom::dyn_share_datastruct<double>;

    // Called by the filter at every evaluation, for the object that is being updated
    static void MeasureCallback_(state_ikfom &state, Measurement &measurement);
    void Measure_(const state_ikfom &state, Measurement &measurement);
    void FindMatches_(const state_ikfom &state, bool search);

    LioFrontendParams params_;
    Filter filter_;
    LocalMap map_;
    pcl::VoxelGrid<ScanPoint> scan_filter_;
    ScanCloud::Ptr scan_;
    // One entry per point of scan_
    std::vector<ScanPoints> nearest_;       // map points of the last search
    std::vector<std::uint8_t> matched_;     // not vector<bool>: written by several threads
    std::vector<Match> candidates_;         // valid where matched_
    std::vector<Match> matches_;            // the matched points only, in scan order
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_ESTIMATION_LIO_FRONTEND_HPP_
