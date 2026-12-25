#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

#include "fast_lio_sam/core/mapping/loop_closer.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using std::chrono::milliseconds;

PosePoint Pose(const float x, const double time, const float yaw = 0.0f) {
    PosePoint pose;
    pose.x = x;
    pose.y = 0.0f;
    pose.z = 0.0f;
    pose.intensity = 0.0f;
    pose.roll = 0.0f;
    pose.pitch = 0.0f;
    pose.yaw = yaw;
    pose.time = time;
    return pose;
}

PoseCloud Poses(const std::vector<PosePoint> &poses) {
    PoseCloud cloud;
    for (const PosePoint &pose : poses) {
        cloud.push_back(pose);
    }
    return cloud;
}

// Floor and two walls, 0.5 m grid, moved by dx along x
ScanCloud::Ptr Corner(const float dx) {
    ScanCloud::Ptr cloud(new ScanCloud());
    for (int i = 0; i < 20; i++) {
        for (int j = 0; j < 20; j++) {
            const float a = 0.25f + 0.5f * i;
            const float b = 0.25f + 0.5f * j;
            for (const Eigen::Vector3f &p : {Eigen::Vector3f(a, b, 0.0f),
                                            Eigen::Vector3f(a, 0.0f, b),
                                            Eigen::Vector3f(0.0f, a, b)}) {
                ScanPoint point;
                point.x = p.x() + dx;
                point.y = p.y();
                point.z = p.z();
                point.intensity = 1.0f;
                cloud->push_back(point);
            }
        }
    }
    return cloud;
}

LoopCloserParams Params() {
    LoopCloserParams params;
    params.enabled = true;
    params.freq = 200.0f;
    params.search_radius = 1.5f;
    params.search_num = 0;
    params.voxel_size = 0.1f;
    params.num_threads = 1;
    return params;
}

void Ignore(LoopEvent, const LoopPass &) {}

// False if the worker needs more than 10 s for num further passes
bool WaitForPasses(const std::atomic<int> &passes, const int num) {
    const int goal = passes + num;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (passes < goal) {
        if (std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(milliseconds(1));
    }
    return true;
}

// Keyframe 0 at the start; keyframe 1 at the same place 100 s later, with 0.1 m drift along x
void PublishRevisit(KeyframeStore &store) {
    store.Publish(Pose(0.0f, 0.0), Corner(0.0f), {}, {});
    store.Publish(Pose(0.1f, 100.0), Corner(0.0f), {}, {});
}

TEST(FindLoopCandidate, NearestKeyframeThatIsOldEnough) {
    const PoseCloud poses = Poses({Pose(1.0f, 0.0), Pose(0.4f, 10.0), Pose(-0.2f, 80.0),
                                   Pose(9.0f, 90.0), Pose(0.0f, 100.0)});
    EXPECT_EQ(FindLoopCandidate(poses, 100.0, 1.5f, 30.0f), 1);     // 2 is nearer but too young
    EXPECT_EQ(FindLoopCandidate(poses, 100.0, 1.5f, 95.0f), 0);
    EXPECT_EQ(FindLoopCandidate(poses, 100.0, 0.3f, 30.0f), std::nullopt);
    // the age counts to the latest scan, not to the latest keyframe
    EXPECT_EQ(FindLoopCandidate(poses, 110.1, 1.5f, 30.0f), 2);
}

// Upstream behaviour: after a long stop the latest keyframe is itself the nearest old one
TEST(FindLoopCandidate, NoneAfterALongStop) {
    const PoseCloud poses = Poses({Pose(0.4f, 0.0), Pose(0.0f, 100.0)});
    EXPECT_EQ(FindLoopCandidate(poses, 130.0, 1.5f, 30.0f), 0);
    EXPECT_EQ(FindLoopCandidate(poses, 130.1, 1.5f, 30.0f), std::nullopt);
}

// x, y, yaw: from (0.5, 0.3, 1.6), to at the origin, correction (-0.28, -0.05, -0.05)
TEST(CorrectedRelPose, CorrectionActsInTheWorldFrame) {
    PosePoint from = Pose(0.5f, 0.0, 1.6f);
    from.y = 0.3f;
    const Eigen::Affine3f correction =
        Eigen::Translation3f(-0.28f, -0.05f, 0.0f) *
        Eigen::AngleAxisf(-0.05f, Eigen::Vector3f::UnitZ());
    const gtsam::Pose3 pose = CorrectedRelPose(from, Pose(0.0f, 0.0), correction);
    EXPECT_NEAR(pose.x(), -0.2295, 1e-4);
    EXPECT_NEAR(pose.y(), 0.2296, 1e-4);
    EXPECT_NEAR(pose.z(), 0.0, 1e-6);
    EXPECT_NEAR(pose.rotation().yaw(), -1.55, 1e-5);

    // all six axes, and the target away from the origin
    from.z = 0.2f;
    from.roll = 0.1f;
    from.pitch = -0.2f;
    PosePoint to = Pose(1.0f, 0.0, 0.3f);
    to.y = -0.5f;
    to.z = 0.4f;
    to.roll = -0.05f;
    to.pitch = 0.15f;
    const Eigen::Affine3f correction_3d =
        Eigen::Translation3f(-0.28f, -0.05f, 0.12f) *
        Eigen::AngleAxisf(-0.05f, Eigen::Vector3f::UnitZ()) *
        Eigen::AngleAxisf(0.03f, Eigen::Vector3f::UnitY());
    const gtsam::Pose3 pose_3d = CorrectedRelPose(from, to, correction_3d);
    EXPECT_NEAR(pose_3d.x(), -0.67056, 1e-4);
    EXPECT_NEAR(pose_3d.y(), -0.74202, 1e-4);
    EXPECT_NEAR(pose_3d.z(), 0.33298, 1e-4);
    EXPECT_NEAR(pose_3d.rotation().roll(), -0.28201, 1e-4);
    EXPECT_NEAR(pose_3d.rotation().pitch(), 0.08613, 1e-4);
    EXPECT_NEAR(pose_3d.rotation().yaw(), -1.28455, 1e-4);
}

TEST(LoopCloser, RefusesUnusableParameters) {
    KeyframeStore store;
    const auto create = [&store](const LoopCloserParams &params) {
        LoopCloser closer(params, store, Ignore);
    };
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    EXPECT_NO_THROW(create(Params()));
    for (const float bad : {0.0f, -1.0f, inf, nan}) {
        LoopCloserParams frequency = Params();
        frequency.freq = bad;
        EXPECT_THROW(create(frequency), std::invalid_argument) << bad;
        LoopCloserParams voxel = Params();
        voxel.voxel_size = bad;
        EXPECT_THROW(create(voxel), std::invalid_argument) << bad;
        frequency.enabled = false;
        EXPECT_NO_THROW(create(frequency));     // not used
    }
    for (const float bad : {1e10f, 1e-12f, 1e-45f}) {   // period 0 or beyond the clock
        LoopCloserParams params = Params();
        params.freq = bad;
        EXPECT_THROW(create(params), std::invalid_argument) << bad;
    }
    LoopCloserParams params = Params();
    params.search_num = -1;
    EXPECT_THROW(create(params), std::invalid_argument);
}

TEST(LoopCloser, FindsTheDriftOfARevisitOnce) {
    KeyframeStore store;
    std::vector<LoopEvent> events;
    LoopCloser closer(Params(), store, [&](const LoopEvent event, const LoopPass &pass) {
        events.push_back(event);
        EXPECT_EQ(pass.source != nullptr, event == LoopEvent::kMatch);
        EXPECT_TRUE(pass.loops.empty());        // recorded after the events
    });
    EXPECT_TRUE(closer.Flush(closer.Pause()).empty());      // no keyframe yet
    PublishRevisit(store);
    closer.SetScanTime(100.0);

    const std::vector<LoopConstraint> loops = closer.Flush(closer.Pause());
    ASSERT_EQ(loops.size(), 1u);
    EXPECT_EQ(loops[0].from, 1);
    EXPECT_EQ(loops[0].to, 0);
    EXPECT_NEAR(loops[0].rel.x(), 0.0, 1e-3);      // same place, the drift is gone
    EXPECT_GT(loops[0].var, 0.0);
    EXPECT_LT(loops[0].var, 1e-4);
    EXPECT_EQ(events, (std::vector<LoopEvent>{LoopEvent::kCandidate, LoopEvent::kMatch}));

    EXPECT_TRUE(closer.Flush(closer.Pause()).empty());      // one loop per keyframe
    EXPECT_EQ(events.size(), 2u);
}

TEST(LoopCloser, RefusedMatchesAreNotRecordedAndTriedAgain) {
    KeyframeStore store;
    PublishRevisit(store);
    int matches = 0;
    LoopCloserParams params = Params();
    params.max_fitness = -1.0f;     // nothing is good enough
    LoopCloser strict(params, store, [&](const LoopEvent event, const LoopPass &pass) {
        matches += event == LoopEvent::kMatch;
        EXPECT_FALSE(pass.matched);
        EXPECT_TRUE(pass.loops.empty());
    });
    strict.SetScanTime(100.0);
    EXPECT_TRUE(strict.Flush(strict.Pause()).empty());
    EXPECT_TRUE(strict.Flush(strict.Pause()).empty());
    EXPECT_EQ(matches, 2);
}

// Points on the axes only: ICP is exact and the fitness exactly 0
TEST(LoopCloser, ZeroFitnessIsRefused) {
    KeyframeStore store;
    ScanCloud::Ptr cloud(new ScanCloud());
    for (int i = 0; i < 6; i++) {
        const float distance = i % 2 == 0 ? 4.0f + i : -4.0f - i + 1;
        ScanPoint point;
        point.getVector3fMap() = Eigen::Vector3f::Unit(i / 2) * distance;
        cloud->push_back(point);
    }
    store.Publish(Pose(0.0f, 0.0), cloud, {}, {});
    store.Publish(Pose(0.0f, 100.0), cloud, {}, {});
    int matches = 0;
    LoopCloser closer(Params(), store, [&](const LoopEvent event, const LoopPass &pass) {
        matches += event == LoopEvent::kMatch;
        if (event == LoopEvent::kMatch) {
            EXPECT_TRUE(pass.matched);
            EXPECT_EQ(pass.loop.var, 0.0);
        }
    });
    closer.SetScanTime(100.0);
    EXPECT_TRUE(closer.Flush(closer.Pause()).empty());
    EXPECT_TRUE(closer.Flush(closer.Pause()).empty());      // not marked as closed either
    EXPECT_EQ(matches, 2);
}

TEST(LoopCloser, FlushNeedsItsOwnLock) {
    KeyframeStore store;
    LoopCloser closer(Params(), store, Ignore);
    LoopCloser other(Params(), store, Ignore);
    std::unique_lock<std::mutex> lock = closer.Pause();
    EXPECT_THROW(other.Flush(lock), std::logic_error);
    lock.unlock();
    EXPECT_THROW(closer.Flush(lock), std::logic_error);
}

TEST(LoopCloser, DisabledDoesNothing) {
    KeyframeStore store;
    PublishRevisit(store);
    LoopCloserParams params = Params();
    params.enabled = false;
    LoopCloser closer(params, store, [](LoopEvent, const LoopPass &) { ADD_FAILURE(); });
    closer.SetScanTime(100.0);
    closer.Start();
    std::this_thread::sleep_for(milliseconds(20));
    EXPECT_TRUE(closer.Flush(closer.Pause()).empty());
}

TEST(LoopCloser, StopEndsTheWait) {
    KeyframeStore store;
    LoopCloserParams params = Params();
    params.freq = 0.01f;       // 100 s
    std::atomic<int> passes{0};
    LoopCloser closer(params, store, [&](LoopEvent, const LoopPass &) { passes++; });
    closer.Start();
    closer.Start();                 // no second worker
    std::this_thread::sleep_for(milliseconds(50));      // the worker is waiting now
    const auto start = std::chrono::steady_clock::now();
    closer.Stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(10));
    EXPECT_EQ(passes, 0);
}

// The worker waits for the pass lock while Stop is called: it must not start that pass
TEST(LoopCloser, NoPassAfterStop) {
    KeyframeStore store;
    std::atomic<int> passes{0};
    LoopCloser closer(Params(), store, [&](LoopEvent, const LoopPass &) { passes++; });
    closer.Start();
    ASSERT_TRUE(WaitForPasses(passes, 3));
    std::unique_lock<std::mutex> paused = closer.Pause();
    const int at_pause = passes;
    std::this_thread::sleep_for(milliseconds(50));      // the worker waits for the lock now
    std::thread stopper([&closer] { closer.Stop(); });
    std::this_thread::sleep_for(milliseconds(200));     // stop is requested
    paused.unlock();
    stopper.join();
    EXPECT_EQ(passes, at_pause);
}

TEST(LoopCloser, WorkerQueuesTheLoop) {
    KeyframeStore store;
    std::atomic<int> passes{0};
    LoopCloser closer(Params(), store, [&](const LoopEvent event, const LoopPass &) {
        passes += event == LoopEvent::kPassDone;
    });
    closer.SetScanTime(100.0);
    closer.Start();
    PublishRevisit(store);
    std::vector<LoopConstraint> loops;
    for (int i = 0; i < 1000 && loops.empty(); i++) {
        std::this_thread::sleep_for(milliseconds(5));
        loops = closer.TakeLoops();
    }
    ASSERT_EQ(loops.size(), 1u);
    ASSERT_TRUE(WaitForPasses(passes, 5));
    EXPECT_TRUE(closer.TakeLoops().empty());
}

// As before saving: evaluate, optimise, correct all poses, rebuild the map. The worker wants
// about 10 passes meanwhile and must not get one; its next snapshot has the corrected poses.
TEST(LoopCloser, NoWorkerPassWhilePaused) {
    KeyframeStore store;
    store.Publish(Pose(0.0f, 0.0), Corner(0.0f), {}, {});
    std::atomic<int> passes{0};
    std::atomic<bool> corrected{false};
    std::atomic<int> stale{0};
    LoopCloser closer(Params(), store, [&](const LoopEvent event, const LoopPass &pass) {
        if (event == LoopEvent::kPassDone) {
            passes++;
            stale += corrected && pass.keyframes.poses.back().y != 1.0f;
        }
    });
    closer.Start();
    for (int round = 0; round < 5; round++) {
        ASSERT_TRUE(WaitForPasses(passes, 3));      // the worker is running
        {
            const std::unique_lock<std::mutex> paused = closer.Pause();
            const int at_pause = passes;
            closer.Flush(paused);
            std::this_thread::sleep_for(milliseconds(25));
            PosePoint pose = Pose(0.0f, 0.0);
            pose.y = 1.0f;
            store.Correct({pose});
            corrected = true;
            std::this_thread::sleep_for(milliseconds(25));
            EXPECT_EQ(passes, at_pause);
        }
    }
    ASSERT_TRUE(WaitForPasses(passes, 3));      // and goes on afterwards
    closer.Stop();
    EXPECT_EQ(stale, 0);
}

// Keyframes appear while the worker runs and the estimator flushes: every loop comes out once
TEST(LoopCloser, NoLoopIsLostOrDoubled) {
    KeyframeStore store;
    std::atomic<int> accepted{0};
    LoopCloser closer(Params(), store, [&](const LoopEvent event, const LoopPass &pass) {
        accepted += event == LoopEvent::kMatch && pass.matched && IsValid(pass.loop);
    });
    closer.Start();
    store.Publish(Pose(0.0f, 0.0), Corner(0.0f), {}, {});
    std::vector<int> seen;
    const auto collect = [&seen](const std::vector<LoopConstraint> &loops) {
        for (const LoopConstraint &loop : loops) {
            seen.push_back(loop.from);
        }
    };
    for (int i = 1; i <= 20; i++) {
        closer.SetScanTime(100.0 + i);
        collect(closer.TakeLoops());
        store.Publish(Pose(0.005f * i, 100.0 + i), Corner(0.0f), {}, {});
        std::this_thread::sleep_for(milliseconds(i % 4));
        if (i % 5 == 0) {
            collect(closer.Flush(closer.Pause()));
        }
    }
    closer.Stop();
    collect(closer.TakeLoops());
    EXPECT_EQ(static_cast<int>(seen.size()), accepted);
    EXPECT_GE(seen.size(), 4u);         // at least those of the flushes
    for (std::size_t i = 1; i < seen.size(); i++) {
        EXPECT_LT(seen[i - 1], seen[i]);
    }
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
