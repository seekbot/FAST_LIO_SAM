#include "fast_lio_sam/core/runtime/estimator_worker.hpp"

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fast_lio_sam {
namespace core {

EstimatorWorker::EstimatorWorker(const EstimatorParams &params, LoopCloser::Observer observer)
    : estimator_(params, std::move(observer)) {}

void EstimatorWorker::Start(Hooks hooks) {
    hooks_ = std::move(hooks);
    estimator_.Start();
    thread_ = std::thread(&EstimatorWorker::Run_, this);
}

void EstimatorWorker::SetExtrinsic(const Extrinsic &extrinsic) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (extrinsic_) {
        throw std::logic_error("EstimatorWorker: the extrinsic is already set");
    }
    extrinsic_ = extrinsic;
    new_data_ = true;       // scans may wait
    work_.notify_one();
}

void EstimatorWorker::Stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    work_.notify_all();
    answered_.notify_all();
    if (thread_.joinable()) {
        thread_.join();
    }
}

bool EstimatorWorker::AddScan(const double time, const ScanCloud::Ptr &scan) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool in_order = buffer_.AddScan(time, scan);
    new_data_ = true;
    work_.notify_one();
    return in_order;
}

bool EstimatorWorker::AddImu(const ImuSample &sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool in_order = buffer_.AddImu(sample);
    new_data_ = true;
    work_.notify_one();
    return in_order;
}

void EstimatorWorker::AddGnss(const GnssMeasurement &measurement) {
    std::lock_guard<std::mutex> lock(mutex_);
    buffer_.AddGnss(measurement);
    new_data_ = true;
    work_.notify_one();
}

std::optional<SavedState> EstimatorWorker::RequestSnapshot(
    const std::atomic<bool> &cancelled, const std::chrono::milliseconds timeout) {
    SaveRequest request{cancelled, Clock::now() + timeout};
    std::unique_lock<std::mutex> lock(mutex_);
    if (stop_ || !request.MayBegin()) {
        return std::nullopt;
    }
    requests_.push_back(&request);
    work_.notify_one();
    while (request.state == SaveState::kWaiting) {
        // cancelled may be set without a notification, e.g. in a signal handler
        answered_.wait_until(lock, std::min(request.deadline, Clock::now() + kCancelCheckPeriod),
                             [&] { return request.state != SaveState::kWaiting || stop_; });
        if (request.state == SaveState::kWaiting && (stop_ || !request.MayBegin())) {
            requests_.erase(std::find(requests_.begin(), requests_.end(), &request));
            return std::nullopt;
        }
    }
    if (request.state == SaveState::kRefused) {
        return std::nullopt;
    }
    answered_.wait(lock, [&] { return request.result.has_value(); });
    return std::move(request.result);
}

// Begun or refused is decided once, under the mutex: here, or by the caller while it waits
EstimatorWorker::SaveRequest *EstimatorWorker::ClaimSave_() {
    while (!requests_.empty()) {
        SaveRequest *request = requests_.front();
        requests_.pop_front();
        if (request->MayBegin()) {
            request->state = SaveState::kBegun;
            return request;
        }
        request->state = SaveState::kRefused;
        answered_.notify_all();
    }
    return nullptr;
}

void EstimatorWorker::Run_() {
    bool ready = false;     // the estimator has the extrinsic
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
        work_.wait(lock, [this] { return stop_ || new_data_ || !requests_.empty(); });
        if (stop_) {
            return;
        }
        if (!ready && extrinsic_) {
            estimator_.SetExtrinsic(*extrinsic_);
            ready = true;
        }
        // one step under the lock: a position that came before the scan was complete is included
        const std::vector<GnssMeasurement> gnss = buffer_.TakeGnss();
        SaveRequest *request = ClaimSave_();
        const std::optional<MeasureGroup> group = ready ? buffer_.TakeGroup() : std::nullopt;
        new_data_ = group.has_value();      // then look again, else wait for the next measurement
        lock.unlock();

        for (const GnssMeasurement &measurement : gnss) {
            if (hooks_.gnss) {
                hooks_.gnss(measurement);
            }
            estimator_.AddGnss(measurement);
        }
        if (request != nullptr) {
            Save_(*request);
        }
        if (group) {
            ProcessScan_(*group);
        }
        lock.lock();
    }
}

void EstimatorWorker::Save_(SaveRequest &request) {
    SavedState saved;
    saved.snapshot = estimator_.TakeSnapshot(saved.flushed);
    saved.scan_time = scan_time_;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        request.result = std::move(saved);      // from here on the caller may end the request
    }
    answered_.notify_all();
}

void EstimatorWorker::ProcessScan_(const MeasureGroup &group) {
    const ScanOutput scan = estimator_.ProcessScan(group);
    scan_time_ = group.lidar_end_time;
    if (hooks_.scan) {
        hooks_.scan(group, scan, estimator_);
    }
    if (scan.status != ScanStatus::kUpdated) {
        return;
    }
    estimator_.AddScanToMap();
    if (hooks_.scan_in_map) {
        hooks_.scan_in_map(group, scan, estimator_);
    }
}

}  // namespace core
}  // namespace fast_lio_sam
