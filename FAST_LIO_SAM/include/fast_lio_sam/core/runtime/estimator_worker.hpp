#ifndef FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_WORKER_HPP_
#define FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_WORKER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <thread>

#include "fast_lio_sam/core/common/measurement.hpp"
#include "fast_lio_sam/core/io/map_saver.hpp"
#include "fast_lio_sam/core/mapping/loop_closer.hpp"
#include "fast_lio_sam/core/runtime/estimator.hpp"
#include "fast_lio_sam/core/runtime/measurement_buffer.hpp"

namespace fast_lio_sam {
namespace core {

constexpr std::chrono::milliseconds kSaveQueueTimeout{20000};   // until the estimator begins a save
constexpr std::chrono::milliseconds kCancelCheckPeriod{50};     // while a save waits

struct SavedState {
    MapSnapshot snapshot;
    GraphUpdate flushed;            // what the save changed, for the log
    double scan_time{0.0};          // [s] end of the last processed scan
};

// Owns the estimator and runs it on its own thread. In turn: GNSS positions, one save, one scan.
class EstimatorWorker {
public:
    // Called on the estimator thread, the only place where the estimator can be read.
    // What they use must live until Stop.
    struct Hooks {
        std::function<void(const GnssMeasurement &)> gnss;
        // every scan; an updated one is not in the local map yet
        std::function<void(const MeasureGroup &, const ScanOutput &, const Estimator &)> scan;
        // an updated scan, now in the local map
        std::function<void(const MeasureGroup &, const ScanOutput &, const Estimator &)>
            scan_in_map;
    };

    // Throws std::invalid_argument for unusable loop parameters or keyframe spacing
    EstimatorWorker(const EstimatorParams &params, LoopCloser::Observer observer);
    ~EstimatorWorker() { Stop(); }      // no other call may be running

    void Start(Hooks hooks);            // once
    // LiDAR pose in the IMU frame, from any thread. The scans wait for it with their measurements;
    // saves do not. Throws std::logic_error if it is already set; the first one stays.
    void SetExtrinsic(const Extrinsic &extrinsic);
    // Waits for the save and the scan that the thread has taken. Waiting saves are refused,
    // waiting measurements dropped.
    void Stop();

    // From any thread; the return values are those of MeasurementBuffer
    bool AddScan(double time, const ScanCloud::Ptr &scan);
    bool AddImu(const ImuSample &sample);
    void AddGnss(const GnssMeasurement &measurement);

    // Inserts the loops found so far and copies the state, on the estimator thread between two
    // scans. Waits for it; never call it from a hook. Nothing if, before the estimator began,
    // the worker was stopped, cancelled was set, or the timeout passed: the estimator then
    // never sees the request. A begun save is always finished. cancelled needs no notification.
    std::optional<SavedState> RequestSnapshot(
        const std::atomic<bool> &cancelled,
        std::chrono::milliseconds timeout = kSaveQueueTimeout);

private:
    friend struct EstimatorWorkerPeer;      // for the tests
    using Clock = std::chrono::steady_clock;

    enum class SaveState { kWaiting, kBegun, kRefused };

    struct SaveRequest {
        const std::atomic<bool> &cancelled;
        Clock::time_point deadline;         // to begin
        SaveState state{SaveState::kWaiting};
        std::optional<SavedState> result{};

        bool MayBegin() const { return !cancelled && Clock::now() < deadline; }
    };

    void Run_();
    // The oldest save that may begin; refuses the ones before it. The caller holds the mutex.
    SaveRequest *ClaimSave_();
    void Save_(SaveRequest &request);
    void ProcessScan_(const MeasureGroup &group);

    // Estimator thread only
    Estimator estimator_;
    Hooks hooks_;
    double scan_time_{0.0};             // [s]

    // Guards the members below; held neither during the work of the estimator nor in a hook
    std::mutex mutex_;
    std::condition_variable work_;      // for the estimator thread
    std::condition_variable answered_;  // for waiting saves
    MeasurementBuffer buffer_;
    std::optional<Extrinsic> extrinsic_;
    bool new_data_{false};              // the buffer may hold a complete scan or GNSS positions
    std::deque<SaveRequest *> requests_;    // waiting; each on the stack of its caller
    bool stop_{false};

    std::thread thread_;
};

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_RUNTIME_ESTIMATOR_WORKER_HPP_
