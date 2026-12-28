#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

#include "fast_lio_sam/core/runtime/estimator_worker.hpp"

namespace fast_lio_sam {
namespace core {

// Access to the queue of the saves
struct EstimatorWorkerPeer {
    static std::size_t NumWaiting(EstimatorWorker &worker) {
        std::lock_guard<std::mutex> lock(worker.mutex_);
        return worker.requests_.size();
    }

    // Takes the place of the estimator thread, for a worker that is not started. No caller can
    // go on during before_claim, because the mutex is held. False if no save began.
    static bool ServeOne(EstimatorWorker &worker, const std::function<void()> &before_claim,
                         const std::function<void()> &after_claim = [] {}) {
        std::unique_lock<std::mutex> lock(worker.mutex_);
        before_claim();
        EstimatorWorker::SaveRequest *request = worker.ClaimSave_();
        lock.unlock();
        after_claim();
        if (request == nullptr) {
            return false;
        }
        worker.Save_(*request);
        return true;
    }
};

namespace {

using Eigen::Vector3d;
using std::chrono::milliseconds;

constexpr double kStart = 100.0;            // [s] start of the first scan
constexpr double kScanPeriod = 0.125;       // [s]
constexpr int kImuPerScan = 20;
constexpr int kFirstUpdate = 3;             // scan number; IMU initialisation and map start before
constexpr milliseconds kLong{20000};        // bound of every wait, reached only by a failing test

const std::atomic<bool> kNever{false};      // cancelled

double End(const int scan) { return kStart + (scan + 1) * kScanPeriod; }

// Points on the floor and the walls of a room, LiDAR and IMU in its middle and at rest
ScanCloud::Ptr Scan() {
    ScanCloud::Ptr scan(new ScanCloud());
    const auto add = [&scan](const double x, const double y, const double z) {
        ScanPoint point;
        point.x = x;
        point.y = y;
        point.z = z;
        point.curvature = 1000.0 * kScanPeriod;     // [ms]
        scan->push_back(point);
    };
    for (double a = -7.8; a < 8.0; a += 0.4) {
        for (double b = -7.8; b < 8.0; b += 0.4) {
            add(a, b, -1.2);
        }
        for (double z = -0.8; z < 3.0; z += 0.4) {
            add(a, -8.2, z);
            add(a, 8.2, z);
            add(-8.2, a, z);
            add(8.2, a, z);
        }
    }
    return scan;
}

// Every updated scan is a keyframe. From 0.3 s on, each flush reports one loop candidate, and
// no loop is ever accepted: the candidates count the flushes.
EstimatorParams Params() {
    EstimatorParams params;
    params.keyframe_min_dist = 0.0f;
    params.num_threads = 1;
    params.loop.enabled = true;
    params.loop.freq = 0.001f;              // the loop worker never gets to its first pass
    params.loop.search_radius = 1.0f;
    params.loop.min_time_diff = 0.3f;
    params.loop.max_fitness = -1.0f;
    params.loop.num_threads = 1;
    return params;
}

// Lets a hook wait until the test has seen it and goes on
class Gate {
public:
    void Pass() {                           // in the hook; only the first call waits
        if (!used_.exchange(true)) {
            entered_.set_value();
            opened_.get_future().wait_for(kLong);
        }
    }
    bool Entered() { return entered_.get_future().wait_for(kLong) == std::future_status::ready; }
    void Open() { opened_.set_value(); }

private:
    std::atomic<bool> used_{false};
    std::promise<void> entered_;
    std::promise<void> opened_;
};

class EstimatorWorkerTest : public ::testing::Test {
protected:
    // Waits until condition holds
    template <typename Condition>
    static bool Eventually(const Condition &condition) {
        const auto end = std::chrono::steady_clock::now() + kLong;
        while (!condition()) {
            if (std::chrono::steady_clock::now() > end) {
                return false;
            }
            std::this_thread::sleep_for(milliseconds(1));
        }
        return true;
    }

    LoopCloser::Observer CountFlushes() {
        return [this](const LoopEvent event, const LoopPass &) {
            if (event == LoopEvent::kCandidate) {
                flushes_++;
                in_flush_.Pass();
            }
        };
    }

    // Counts the scans; scan number gated_scan waits at gate_ before it enters the map
    EstimatorWorker::Hooks Hooks(const int gated_scan = -1) {
        EstimatorWorker::Hooks hooks;
        hooks.scan = [this, gated_scan](const MeasureGroup &, const ScanOutput &,
                                        const Estimator &) {
            if (scans_ == gated_scan) {
                gate_.Pass();
            }
            scans_++;
        };
        hooks.scan_in_map = [this](const MeasureGroup &, const ScanOutput &, const Estimator &) {
            scans_in_map_++;
        };
        return hooks;
    }

    // Scan number k and its IMU samples, the last one at the scan end
    template <typename Receiver>
    void Push(Receiver &receiver, const int first, const int num) {
        for (int k = first; k < first + num; k++) {
            receiver.AddScan(End(k) - kScanPeriod, scan_);
            for (int i = 1; i <= kImuPerScan; i++) {
                ImuSample imu;
                imu.time = End(k) - kScanPeriod + i * kScanPeriod / kImuPerScan;
                imu.acc = Vector3d(0.0, 0.0, 9.81);
                receiver.AddImu(imu);
            }
        }
    }

    // Asks for a save on another thread; returns when it waits behind num_before others
    static std::future<std::optional<SavedState>> RequestSave(
        EstimatorWorker &worker, const std::atomic<bool> &cancelled, const std::size_t num_before,
        const milliseconds timeout = kLong) {
        std::future<std::optional<SavedState>> save =
            std::async(std::launch::async, [&worker, &cancelled, timeout] {
                return worker.RequestSnapshot(cancelled, timeout);
            });
        EXPECT_TRUE(Eventually([&worker, num_before] {
            return EstimatorWorkerPeer::NumWaiting(worker) == num_before + 1;
        }));
        return save;
    }

    const ScanCloud::Ptr scan_ = Scan();
    std::atomic<int> scans_{0};
    std::atomic<int> scans_in_map_{0};
    std::atomic<int> flushes_{0};
    Gate gate_;
    Gate in_flush_;
};

// Same data, same results as an estimator that is called directly
TEST_F(EstimatorWorkerTest, GivesTheResultsOfTheEstimator) {
    constexpr int kScans = 12;
    in_flush_.Open();
    GnssMeasurement gnss;
    gnss.pos = Vector3d(1.0, 2.0, 3.0);

    MeasurementBuffer buffer;
    Push(buffer, 0, kScans);
    Estimator alone(Params(), CountFlushes());
    std::vector<ScanOutput> expected;
    alone.AddGnss(gnss);
    while (const std::optional<MeasureGroup> group = buffer.TakeGroup()) {
        expected.push_back(alone.ProcessScan(*group));
        if (expected.back().status == ScanStatus::kUpdated) {
            alone.AddScanToMap();
        }
    }
    ASSERT_EQ(expected.size(), 12u);
    ASSERT_EQ(expected.back().status, ScanStatus::kUpdated);

    std::vector<ScanOutput> outputs;        // written on the estimator thread, read after Stop
    int in_map = 0;
    int gnss_calls = 0;
    std::thread::id thread;
    EstimatorWorker::Hooks hooks;
    hooks.gnss = [&](const GnssMeasurement &measurement) {
        EXPECT_EQ(measurement.pos, gnss.pos);
        gnss_calls++;
    };
    hooks.scan = [&](const MeasureGroup &group, const ScanOutput &out, const Estimator &) {
        EXPECT_EQ(group.lidar_end_time, End(static_cast<int>(outputs.size())));
        EXPECT_EQ(in_map, std::max(static_cast<int>(outputs.size()) - kFirstUpdate, 0));
        outputs.push_back(out);
        thread = std::this_thread::get_id();
        scans_++;
    };
    hooks.scan_in_map = [&](const MeasureGroup &, const ScanOutput &out, const Estimator &) {
        EXPECT_EQ(out.status, ScanStatus::kUpdated);
        in_map++;
    };
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(hooks);
    worker.SetExtrinsic({});
    worker.AddGnss(gnss);
    Push(worker, 0, kScans);
    ASSERT_TRUE(Eventually([&] { return scans_ == kScans; }));
    const std::optional<SavedState> saved = worker.RequestSnapshot(kNever);
    worker.Stop();
    EXPECT_NE(thread, std::this_thread::get_id());
    EXPECT_EQ(gnss_calls, 1);
    EXPECT_EQ(in_map, kScans - kFirstUpdate);
    ASSERT_EQ(outputs.size(), expected.size());
    for (std::size_t i = 0; i < outputs.size(); i++) {
        EXPECT_EQ(outputs[i].status, expected[i].status);
        EXPECT_EQ(outputs[i].state.pos, expected[i].state.pos);
        EXPECT_EQ(outputs[i].state.rot.coeffs(), expected[i].state.rot.coeffs());
    }
    ASSERT_TRUE(saved);
    EXPECT_EQ(saved->scan_time, End(kScans - 1));
    EXPECT_EQ(saved->snapshot.gnss_poses.size(), 1u);
    GraphUpdate flushed;
    const PoseCloud poses = alone.TakeSnapshot(flushed).keyframes.poses;
    ASSERT_EQ(saved->snapshot.keyframes.poses.size(), poses.size());
    EXPECT_EQ(saved->snapshot.keyframes.poses.back().x, poses.back().x);
}

// The scans wait for the extrinsic; then the results are those without waiting
TEST_F(EstimatorWorkerTest, ScansWaitForTheExtrinsic) {
    constexpr int kScans = 8;
    Extrinsic extrinsic;
    extrinsic.rot = Eigen::AngleAxisd(0.3, Vector3d(1.0, 2.0, 3.0).normalized());
    extrinsic.trans << 0.1, 0.2, 0.3;
    std::vector<ScanOutput> outputs[2];     // written on the estimator thread, read after Stop
    for (const bool wait : {false, true}) {
        scans_ = 0;
        EstimatorWorker::Hooks hooks;
        hooks.scan = [&](const MeasureGroup &group, const ScanOutput &out, const Estimator &) {
            EXPECT_EQ(group.lidar_end_time, End(static_cast<int>(outputs[wait].size())));
            EXPECT_EQ(group.imu.size(), static_cast<std::size_t>(kImuPerScan));
            outputs[wait].push_back(out);
            scans_++;
        };
        EstimatorWorker worker(Params(), CountFlushes());
        worker.Start(hooks);
        if (!wait) {
            worker.SetExtrinsic(extrinsic);
        }
        Push(worker, 0, kScans);
        if (wait) {
            const std::optional<SavedState> saved = worker.RequestSnapshot(kNever);
            ASSERT_TRUE(saved);             // the thread runs and has seen the scans
            EXPECT_EQ(saved->scan_time, 0.0);
            EXPECT_EQ(scans_, 0);
            worker.SetExtrinsic(extrinsic);
        }
        ASSERT_TRUE(Eventually([&] { return scans_ == kScans; }));
        worker.Stop();
    }
    ASSERT_EQ(outputs[0].size(), outputs[1].size());
    EXPECT_EQ(outputs[1].back().status, ScanStatus::kUpdated);
    EXPECT_EQ(outputs[1].back().state.offset_T_L_I, extrinsic.trans);
    EXPECT_EQ(outputs[1].back().state.offset_R_L_I.coeffs(), extrinsic.rot.coeffs());
    for (std::size_t i = 0; i < outputs[0].size(); i++) {
        EXPECT_EQ(outputs[1][i].status, outputs[0][i].status);
        EXPECT_EQ(outputs[1][i].state.pos, outputs[0][i].state.pos);
        EXPECT_EQ(outputs[1][i].state.rot.coeffs(), outputs[0][i].state.rot.coeffs());
    }
}

// Also before the estimator thread has taken the first one
TEST_F(EstimatorWorkerTest, ExtrinsicCannotBeSetTwice) {
    Extrinsic first;
    first.trans << 0.1, 0.2, 0.3;
    Vector3d used = Vector3d::Zero();       // written on the estimator thread, read after Stop
    EstimatorWorker::Hooks hooks;
    hooks.scan = [&](const MeasureGroup &, const ScanOutput &out, const Estimator &) {
        used = out.state.offset_T_L_I;
        scans_++;
    };
    EstimatorWorker worker(Params(), CountFlushes());
    worker.SetExtrinsic(first);
    EXPECT_THROW(worker.SetExtrinsic({}), std::logic_error);
    worker.Start(hooks);
    ASSERT_TRUE(worker.RequestSnapshot(kNever));    // the thread has taken it before the save
    EXPECT_THROW(worker.SetExtrinsic({}), std::logic_error);
    Push(worker, 0, kFirstUpdate + 1);
    ASSERT_TRUE(Eventually([&] { return scans_ == kFirstUpdate + 1; }));
    worker.Stop();
    EXPECT_EQ(used, first.trans);
}

TEST_F(EstimatorWorkerTest, EverythingPushedWhileBusyIsProcessed) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks(kFirstUpdate));
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 1);
    ASSERT_TRUE(gate_.Entered());
    Push(worker, kFirstUpdate + 1, 10);
    gate_.Open();       // no further measurement comes
    EXPECT_TRUE(Eventually([this] { return scans_in_map_ == 11; }));
}

TEST_F(EstimatorWorkerTest, SaveNeedsNoMeasurement) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks());
    worker.SetExtrinsic({});
    const std::optional<SavedState> saved = worker.RequestSnapshot(kNever);
    ASSERT_TRUE(saved);
    EXPECT_TRUE(saved->snapshot.keyframes.poses.empty());
    EXPECT_EQ(saved->scan_time, 0.0);
}

// Three saves wait, then eight complete scans: scans and saves alternate, in their order
TEST_F(EstimatorWorkerTest, SavesAndScansTakeTurns) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks(kFirstUpdate));
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 1);
    ASSERT_TRUE(gate_.Entered());
    std::vector<std::future<std::optional<SavedState>>> saves;
    for (std::size_t i = 0; i < 3; i++) {
        saves.push_back(RequestSave(worker, kNever, i));
    }
    Push(worker, kFirstUpdate + 1, 8);
    gate_.Open();
    for (int i = 0; i < 3; i++) {
        const std::optional<SavedState> saved = saves[i].get();
        ASSERT_TRUE(saved);
        EXPECT_EQ(saved->scan_time, End(kFirstUpdate + i));
        EXPECT_EQ(saved->snapshot.keyframes.poses.size(), i + 1u);
    }
    EXPECT_TRUE(Eventually([this] { return scans_in_map_ == 9; }));
}

// The estimator is busy, so the save waits; it must return long before the estimator is free
TEST_F(EstimatorWorkerTest, RefusedSaveNeverReachesTheEstimator) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks(kFirstUpdate + 4));
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 5);
    ASSERT_TRUE(gate_.Entered());
    EXPECT_FALSE(worker.RequestSnapshot(kNever, milliseconds(120)));
    std::atomic<bool> shutdown{false};      // set without a notification, like by a signal
    std::future<std::optional<SavedState>> save = std::async(std::launch::async, [&] {
        return worker.RequestSnapshot(shutdown);
    });
    EXPECT_EQ(save.wait_for(milliseconds(200)), std::future_status::timeout);
    shutdown = true;
    ASSERT_EQ(save.wait_for(milliseconds(2000)), std::future_status::ready);
    EXPECT_FALSE(save.get());

    gate_.Open();
    in_flush_.Open();
    EXPECT_TRUE(Eventually([this] { return scans_in_map_ == 5; }));
    EXPECT_TRUE(worker.RequestSnapshot(kNever));
    EXPECT_EQ(flushes_, 1);     // only the one of the last save
}

TEST_F(EstimatorWorkerTest, UnusableSaveIsNotQueued) {
    EstimatorWorker worker(Params(), CountFlushes());       // not started: a queued save would wait
    const std::atomic<bool> cancelled{true};
    std::chrono::nanoseconds shortest = kLong;              // the computer may be busy
    for (int i = 0; i < 10; i++) {
        const auto start = std::chrono::steady_clock::now();
        EXPECT_FALSE(worker.RequestSnapshot(cancelled));
        shortest = std::min<std::chrono::nanoseconds>(
            shortest, std::chrono::steady_clock::now() - start);
    }
    EXPECT_LT(shortest, kCancelCheckPeriod);
    EXPECT_FALSE(worker.RequestSnapshot(kNever, milliseconds(0)));
}

// The estimator thread gets the mutex before the cancelled caller
TEST_F(EstimatorWorkerTest, CancelledSaveIsNotBegun) {
    EstimatorWorker worker(Params(), CountFlushes());
    std::atomic<bool> cancelled{false};
    auto first = RequestSave(worker, cancelled, 0);
    auto second = RequestSave(worker, kNever, 1);
    EXPECT_TRUE(EstimatorWorkerPeer::ServeOne(worker, [&cancelled] { cancelled = true; }));
    EXPECT_FALSE(first.get());
    EXPECT_TRUE(second.get());      // the next one is served instead
}

// The estimator thread gets the mutex after the deadline, but before the caller
TEST_F(EstimatorWorkerTest, ExpiredSaveIsNotBegun) {
    constexpr milliseconds kTimeout{1000};
    EstimatorWorker worker(Params(), CountFlushes());
    auto save = RequestSave(worker, kNever, 0, kTimeout);
    EXPECT_FALSE(EstimatorWorkerPeer::ServeOne(
        worker, [kTimeout] { std::this_thread::sleep_for(kTimeout); }));
    EXPECT_FALSE(save.get());
}

// Cancelled and expired right after the estimator thread took it
TEST_F(EstimatorWorkerTest, ClaimedSaveIsAnsweredOnce) {
    constexpr milliseconds kTimeout{1000};
    EstimatorWorker worker(Params(), CountFlushes());
    std::atomic<bool> cancelled{false};
    auto save = RequestSave(worker, cancelled, 0, kTimeout);
    EXPECT_TRUE(EstimatorWorkerPeer::ServeOne(worker, [] {}, [&] {
        cancelled = true;
        EXPECT_EQ(save.wait_for(kTimeout + milliseconds(200)), std::future_status::timeout);
    }));
    EXPECT_TRUE(save.get());
    EXPECT_FALSE(EstimatorWorkerPeer::ServeOne(worker, [] {}));     // nothing is left
}

TEST_F(EstimatorWorkerTest, StopRefusesTheWaitingSaveAndFinishesTheScan) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks(kFirstUpdate + 4));
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 8);      // three scans wait behind the gated one
    ASSERT_TRUE(gate_.Entered());
    std::future<std::optional<SavedState>> save = std::async(std::launch::async, [&worker] {
        return worker.RequestSnapshot(kNever);
    });
    EXPECT_EQ(save.wait_for(milliseconds(100)), std::future_status::timeout);
    std::future<void> stop = std::async(std::launch::async, [&worker] { worker.Stop(); });
    ASSERT_EQ(save.wait_for(milliseconds(2000)), std::future_status::ready);
    EXPECT_FALSE(save.get());
    EXPECT_EQ(stop.wait_for(milliseconds(50)), std::future_status::timeout);    // the scan runs
    gate_.Open();
    ASSERT_EQ(stop.wait_for(kLong), std::future_status::ready);
    EXPECT_EQ(scans_, kFirstUpdate + 5);
    EXPECT_EQ(scans_in_map_, 5);            // finished; the three others are dropped
    EXPECT_EQ(flushes_, 0);
    EXPECT_FALSE(worker.RequestSnapshot(kNever));
}

// Shutdown, timeout and Stop while the save runs: it is still finished, once
TEST_F(EstimatorWorkerTest, BegunSaveIsFinished) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks());
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 5);
    ASSERT_TRUE(Eventually([this] { return scans_in_map_ == 5; }));
    std::atomic<bool> shutdown{false};
    std::future<std::optional<SavedState>> save = std::async(std::launch::async, [&] {
        return worker.RequestSnapshot(shutdown, milliseconds(300));
    });
    ASSERT_TRUE(in_flush_.Entered());
    shutdown = true;
    std::future<void> stop = std::async(std::launch::async, [&worker] { worker.Stop(); });
    EXPECT_EQ(save.wait_for(milliseconds(500)), std::future_status::timeout);
    in_flush_.Open();
    const std::optional<SavedState> saved = save.get();
    ASSERT_TRUE(saved);
    EXPECT_EQ(saved->snapshot.keyframes.poses.size(), 5u);
    stop.get();
    EXPECT_EQ(flushes_, 1);
}

TEST_F(EstimatorWorkerTest, SnapshotStaysWhileScansGoOn) {
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Start(Hooks());
    worker.SetExtrinsic({});
    Push(worker, 0, kFirstUpdate + 2);
    ASSERT_TRUE(Eventually([this] { return scans_in_map_ == 2; }));
    const std::optional<SavedState> saved = worker.RequestSnapshot(kNever);
    ASSERT_TRUE(saved);
    const KeyframeSnapshot &keyframes = saved->snapshot.keyframes;
    const float x = keyframes.poses.back().x;
    const std::size_t points = keyframes.clouds.back()->size();
    Push(worker, kFirstUpdate + 2, 5);      // as if the files were written meanwhile
    EXPECT_TRUE(Eventually([this] { return scans_in_map_ == 7; }));
    EXPECT_EQ(keyframes.poses.size(), 2u);
    EXPECT_EQ(keyframes.poses.back().x, x);
    EXPECT_EQ(keyframes.clouds.back()->size(), points);
}

TEST_F(EstimatorWorkerTest, EndsWithoutStart) {
    { EstimatorWorker worker(Params(), CountFlushes()); }
    EstimatorWorker worker(Params(), CountFlushes());
    worker.Stop();
    worker.Stop();
    EXPECT_FALSE(worker.RequestSnapshot(kNever));
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
