#ifndef FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_HPP_
#define FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_HPP_

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

#include "fast_lio_sam/core/common/measurement.hpp"
#include "fast_lio_sam/core/estimation/imu_processor.hpp"
#include "fast_lio_sam/core/estimation/lio_frontend.hpp"
#include "fast_lio_sam/core/io/map_saver.hpp"
#include "fast_lio_sam/core/mapping/keyframe_store.hpp"
#include "fast_lio_sam/core/mapping/loop_closer.hpp"
#include "fast_lio_sam/core/optimization/pose_graph.hpp"

namespace fast_lio_sam {
namespace core {

constexpr double kMapFilterDelay{0.1};      // [s] after the 1st scan: all points enter the map
constexpr int kFrontendPosePeriod{10};      // [-] updated scans per front-end pose kept for saving
constexpr double kGnssTimeWindow{0.05};     // [s] between a GNSS position and the scan end
constexpr float kMinGnssDist{5.0f};         // [m] from the start and between used positions
constexpr double kMinGnssVar{1.0};          // [m^2]

struct EstimatorParams {
    ImuProcessorParams imu;
    LioFrontendParams frontend;
    LoopCloserParams loop;
    SubmapParams submap;                // map made of the keyframes
    float keyframe_min_dist{20.0f};     // [m]
    float keyframe_min_angle{0.2f};     // [rad]
    bool rebuild_map{false};            // local map from the keyframes after a correction
    int num_threads{2};
    float max_gnss_var{2.0f};           // [m^2] of the horizontal GNSS position
    float min_pose_variance{25.0f};     // [m^2] GNSS is not used while the pose is more certain
    bool use_gnss_elevation{false};
    bool keep_front_end_poses{true};    // for saving
};

struct GnssMeasurement {
    double time{0.0};                                   // [s]
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();      // [m] map frame
    Eigen::Vector3d vars = Eigen::Vector3d::Zero();     // [m^2]
};

// What the back end did, for the log
struct GraphUpdate {
    struct Rebuild {
        std::size_t submap_pts;
        int map_pts;
    };
    bool position_added{false};                         // GNSS
    int positions_refused{0};                           // GNSS, invalid values
    std::vector<LoopConstraint> refused_loops;
    bool corrected{false};                              // the poses of older keyframes changed
    std::optional<Rebuild> rebuild;                     // the local map was replaced
};

enum class ScanStatus {
    kFirstScan,     // only its time is used
    kNoImu,         // no new IMU sample
    kNoPoints,      // no point after deskewing, also while the IMU is initialized
    kSkipped,       // too few points
    kMapStarted,    // first scan in the local map
    kUpdated,       // the pose is new; AddScanToMap must follow
};

struct ScanOutput {
    ScanStatus status{ScanStatus::kFirstScan};
    bool imu_initialized{false};        // with this scan
    int num_matches{0};                 // points matched to a plane of the map
    state_ikfom predicted;              // before the filter update
    state_ikfom updated;                // after it, before the graph correction
    state_ikfom state;                  // after the graph correction
    GraphUpdate graph;
};

// Owns the whole estimate: filter, local map, keyframes, pose graph and loop closer.
// Not thread-safe: one thread calls everything. The worker of the loop closer runs inside; it
// reads the keyframes and calls the observer, which must not use the estimator.
class Estimator {
public:
    // Throws std::invalid_argument for unusable loop parameters
    Estimator(const EstimatorParams &params, LoopCloser::Observer observer);

    void Start() { loop_closer_.Start(); }      // the worker of the loop closer

    // Prediction, filter update and, at a new keyframe, graph and loops. The scans must be in
    // time order. After kUpdated, AddScanToMap must be the next call.
    ScanOutput ProcessScan(const MeasureGroup &group);

    // Adds the scan to the local map at its final pose
    void AddScanToMap();

    // Waits for the next keyframe at its time. If the time goes back, older ones are dropped.
    void AddGnss(const GnssMeasurement &measurement);

    // Inserts the loops found since the last keyframe, then copies everything a save needs
    MapSnapshot TakeSnapshot(GraphUpdate &flushed);

    const ScanCloud &deskewed() const { return *deskewed_; }            // last scan, LiDAR frame
    const ScanCloud &downsampled() const { return frontend_.scan(); }   // the same, downsampled
    const Filter::cov &covariance() const { return frontend_.filter().get_P(); }
    PoseCloud KeyframePoses() const { return keyframes_.Snapshot().poses; }
    ScanCloud::Ptr Submap() const;      // needs at least one keyframe

private:
    void RequireScanInMap_() const;     // throws std::logic_error if AddScanToMap is missing
    void AddKeyframe_(const PosePoint &pose, double time, GraphUpdate &update);
    void AddGnssFactor_(const PosePoint &pose, double time, GraphUpdate &update);
    bool AddLoops_(const std::vector<LoopConstraint> &loops, GraphUpdate &update);
    void FlushLoops_(GraphUpdate &update);
    void RebuildMap_(GraphUpdate &update);
    std::vector<PosePoint> GraphPoses_() const;
    Extrinsic Extrinsic_() const;

    const EstimatorParams params_;

    ImuProcessor imu_;
    LioFrontend frontend_;
    ScanCloud::Ptr deskewed_{new ScanCloud()};
    std::optional<double> first_scan_time_;         // [s]
    bool use_matches_{false};                       // when the current scan enters the map
    bool scan_waits_for_map_{false};                // between ProcessScan and AddScanToMap
    bool corrected_before_{false};                  // the first correction does not rebuild the map

    PoseGraph graph_;
    std::deque<GnssMeasurement> gnss_;
    double last_gnss_time_{-1.0};       // [s]
    Eigen::Vector3f last_gnss_position_ = Eigen::Vector3f::Zero();      // [m] last one in the graph

    int num_updated_scans_{0};
    PoseCloud front_end_poses_;
    PoseCloud gnss_poses_;

    // The worker reads the keyframes: the loop closer is destroyed first
    KeyframeStore keyframes_;
    LoopCloser loop_closer_;
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_HPP_
