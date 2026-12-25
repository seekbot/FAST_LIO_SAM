#ifndef FAST_LIO_SAM_CORE_MAPPING_LOOP_CLOSER_HPP_
#define FAST_LIO_SAM_CORE_MAPPING_LOOP_CLOSER_HPP_

#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <gtsam/geometry/Pose3.h>

#include "fast_lio_sam/core/mapping/keyframe_store.hpp"
#include "fast_lio_sam/core/optimization/loop_constraint.hpp"

namespace fast_lio_sam {
namespace core {

constexpr double kIcpMaxCorrespondence{150.0};      // [m]
constexpr int kIcpMaxIters{100};                    // [-]
constexpr double kIcpEpsilon{1e-6};                 // change of transform and of fitness

struct LoopCloserParams {
    bool enabled{false};
    float freq{1.0f};               // [Hz] passes of the worker
    float search_radius{10.0f};     // [m] around the latest keyframe
    float min_time_diff{30.0f};     // [s] between the old keyframe and the latest scan
    int search_num{25};             // neighbours on each side of the old keyframe
    float max_fitness{0.3f};        // [m^2] mean squared distance after ICP
    float voxel_size{0.2f};         // [m] downsampling before ICP
    int num_threads{2};
};

// One evaluation of the latest keyframe
struct LoopPass {
    KeyframeSnapshot keyframes;
    double scan_time{0.0};         // [s] end of the latest scan, taken together with keyframes
    std::map<int, int> loops;       // all loops found so far, newer to older keyframe

    // Of the candidate, set at kMatch; no clouds without a candidate
    ScanCloud::ConstPtr source;     // latest keyframe, world frame
    ScanCloud::ConstPtr target;     // keyframes around the old one, world frame
    Eigen::Affine3f correction = Eigen::Affine3f::Identity();   // moves source onto target
    bool matched{false};            // ICP converged with a small enough fitness
    LoopConstraint loop;            // set if matched, may still be invalid
};

enum class LoopEvent {
    kCandidate,         // old keyframe found, ICP not started
    kMatch,             // ICP done, loop not queued yet
    kPassDone           // pass of the worker finished, not sent by Flush
};

gtsam::Pose3 ToPose3(const PosePoint &pose);

// Nearest keyframe to the latest one within radius [m] whose time differs from
// scan_time by more than min_time_diff [s]. None if that is the latest keyframe itself.
std::optional<int> FindLoopCandidate(const PoseCloud &poses, double scan_time,
                                     float radius, float min_time_diff);

// Pose of 'to' in the frame of 'from', after correction has moved 'from' in the world frame
gtsam::Pose3 CorrectedRelPose(const PosePoint &from, const PosePoint &to,
                              const Eigen::Affine3f &correction);

// Finds loops of the latest keyframe with ICP, at most one per keyframe, and queues them for
// the estimator. The observer is called on the thread that runs the pass.
// Lock order: pass_mutex_, mutex_, keyframe store.
class LoopCloser {
public:
    using Observer = std::function<void(LoopEvent, const LoopPass &)>;

    // Throws std::invalid_argument if enabled with a freq or voxel size that is not finite
    // and above 0, a period that the clock can't represent, or a negative search_num.
    // keyframes must outlive this object.
    LoopCloser(const LoopCloserParams &params, const KeyframeStore &keyframes,
               Observer observer);
    ~LoopCloser();      // Stop

    void Start();       // starts the worker; without effect if disabled or running
    // Ends the wait of the worker and waits for its pass. Release the lock from Pause first:
    // the worker may be waiting for it, and Stop would never return. Also for the destructor.
    void Stop();

    void SetScanTime(double time);              // [s] end of the latest scan
    std::vector<LoopConstraint> TakeLoops();    // queued loops; empties the queue

    // Waits for a running pass; the worker starts no pass while the returned lock is held
    std::unique_lock<std::mutex> Pause();

    // Evaluates the latest keyframe on this thread and returns all queued loops.
    // Throws std::logic_error unless paused is the lock from Pause.
    std::vector<LoopConstraint> Flush(const std::unique_lock<std::mutex> &paused);

private:
    using Clock = std::chrono::steady_clock;

    void Run_();
    bool WaitUntil_(Clock::time_point time);        // false if stopped
    void EvaluateLatest_();                         // caller holds pass_mutex_

    const LoopCloserParams params_;
    const KeyframeStore &keyframes_;
    const Observer observer_;
    Clock::duration period_{};

    std::mutex pass_mutex_;     // one pass at a time
    LoopPass pass_;

    std::mutex mutex_;          // members below
    std::condition_variable stopped_;
    bool stop_{false};
    double scan_time_{0.0};
    std::vector<LoopConstraint> queue_;

    std::thread worker_;
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_MAPPING_LOOP_CLOSER_HPP_
