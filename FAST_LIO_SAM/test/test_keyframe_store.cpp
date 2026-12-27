#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <vector>

#include "fast_lio_sam/core/mapping/keyframe_store.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

PosePoint Pose(const float x, const float y, const float z, const float roll = 0.0f,
               const float pitch = 0.0f, const float yaw = 0.0f, const double time = 0.0) {
    PosePoint pose;
    pose.x = x;
    pose.y = y;
    pose.z = z;
    pose.intensity = 0.0f;
    pose.roll = roll;
    pose.pitch = pitch;
    pose.yaw = yaw;
    pose.time = time;
    return pose;
}

ScanCloud::Ptr OnePoint(const float x, const float y, const float z) {
    ScanCloud::Ptr cloud(new ScanCloud());
    ScanPoint point;
    point.x = x;
    point.y = y;
    point.z = z;
    point.intensity = 7.0f;
    cloud->push_back(point);
    return cloud;
}

TEST(IsNewKeyframe, UsesTheMotionSinceTheLastKeyframe) {
    const PosePoint last = Pose(5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f);
    EXPECT_FALSE(IsNewKeyframe(last, last, 1.0f, 0.2f));
    EXPECT_FALSE(IsNewKeyframe(last, Pose(5.9f, 0.0f, 0.0f, 0.0f, 0.0f, 1.19f), 1.0f, 0.2f));
    EXPECT_TRUE(IsNewKeyframe(last, Pose(6.1f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f), 1.0f, 0.2f));
    EXPECT_TRUE(IsNewKeyframe(last, Pose(5.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.21f), 1.0f, 0.2f));
    const PosePoint origin = Pose(0.0f, 0.0f, 0.0f);
    EXPECT_TRUE(IsNewKeyframe(origin, Pose(1.0f, 0.0f, 0.0f), 1.0f, 0.2f));     // the limit counts
    EXPECT_TRUE(IsNewKeyframe(origin, Pose(0.0f, 0.0f, 0.0f, 0.21f), 1.0f, 0.2f));
    EXPECT_TRUE(IsNewKeyframe(origin, Pose(0.0f, 0.0f, 0.0f, 0.0f, -0.21f), 1.0f, 0.2f));
}

// Computed in float. A double sin or asin, rounded afterwards, can differ in the last bit;
// for how many inputs depends on the math library, so the counts are only recorded.
TEST(ToAffine, UsesFloatFunctions) {
    int sin_differs = 0;
    int asin_differs = 0;
    for (int i = 1; i < 20000; i++) {
        const float angle = 0.00007f * i;       // up to 1.4 rad
        ASSERT_EQ(ToAffine(Pose(0, 0, 0, angle, 0, 0))(2, 1), std::sin(angle));
        ASSERT_EQ(ToAffine(Pose(0, 0, 0, 0, angle, 0))(2, 0), -std::sin(angle));
        const Eigen::Affine3f yawed = ToAffine(Pose(0, 0, 0, 0, 0, angle));
        ASSERT_EQ(yawed(1, 0), std::sin(angle));
        ASSERT_EQ(yawed(0, 0), std::cos(angle));
        sin_differs += std::sin(angle) != static_cast<float>(std::sin(double(angle)));

        Eigen::Affine3f pitched = Eigen::Affine3f::Identity();
        const float sine = 0.00005f * i;
        pitched(2, 0) = -sine;
        ASSERT_EQ(ToPosePoint(pitched).pitch, std::asin(sine));
        asin_differs += std::asin(sine) != static_cast<float>(std::asin(double(sine)));
    }
    RecordProperty("sin_differs", sin_differs);
    RecordProperty("asin_differs", asin_differs);
}

TEST(ToAffine, AndBack) {
    const PosePoint pose = Pose(1.0f, -2.0f, 3.0f, 0.3f, -0.4f, 2.5f);
    const Eigen::Affine3f transform = ToAffine(pose);
    const Eigen::Matrix3f expected = (Eigen::AngleAxisf(2.5f, Eigen::Vector3f::UnitZ()) *
                                      Eigen::AngleAxisf(-0.4f, Eigen::Vector3f::UnitY()) *
                                      Eigen::AngleAxisf(0.3f, Eigen::Vector3f::UnitX())).toRotationMatrix();
    EXPECT_LT((transform.linear() - expected).cwiseAbs().maxCoeff(), 1e-6f);
    const PosePoint back = ToPosePoint(transform);
    EXPECT_EQ(back.x, 1.0f);
    EXPECT_EQ(back.y, -2.0f);
    EXPECT_EQ(back.z, 3.0f);
    EXPECT_NEAR(back.roll, 0.3f, 1e-6f);
    EXPECT_NEAR(back.pitch, -0.4f, 1e-6f);
    EXPECT_NEAR(back.yaw, 2.5f, 1e-6f);
}

TEST(KeyframeStore, SetsTheIndexAndKeepsItWithTheTime) {
    KeyframeStore store;
    EXPECT_TRUE(store.empty());
    EXPECT_THROW(store.last(), std::out_of_range);
    store.Publish(Pose(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 10.0), OnePoint(1, 0, 0), {}, {});
    store.Publish(Pose(1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 11.0), OnePoint(2, 0, 0), {}, {});
    store.Correct({Pose(0.1f, 0.0f, 0.0f), Pose(1.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f)});

    EXPECT_EQ(store.size(), 2);
    const PosePoint last = store.last();
    EXPECT_EQ(last.intensity, 1.0f);
    EXPECT_EQ(last.time, 11.0);
    EXPECT_EQ(last.x, 1.1f);
    EXPECT_EQ(last.y, 0.2f);
    EXPECT_EQ(last.z, 0.3f);
    EXPECT_EQ(last.roll, 0.4f);
    EXPECT_EQ(last.pitch, 0.5f);
    EXPECT_EQ(last.yaw, 0.6f);

    const ScanCloud::Ptr positions = Positions(store.Snapshot().poses);
    ASSERT_EQ(positions->size(), 2u);
    EXPECT_EQ((*positions)[1].x, 1.1f);
    EXPECT_EQ((*positions)[1].intensity, 1.0f);
}

TEST(KeyframeStore, SnapshotStaysUnchangedAndSharesTheClouds) {
    KeyframeStore store;
    const ScanCloud::Ptr cloud = OnePoint(1, 2, 3);
    store.Publish(Pose(0.0f, 0.0f, 0.0f), cloud, {}, {});
    const KeyframeSnapshot before = store.Snapshot();
    Extrinsic extrinsic;
    extrinsic.trans.x() = 0.5;
    store.Publish(Pose(1.0f, 0.0f, 0.0f), OnePoint(4, 5, 6), extrinsic,
                  {Pose(-0.1f, 0.0f, 0.0f), Pose(0.9f, 0.0f, 0.0f)});

    ASSERT_EQ(before.poses.size(), 1u);
    EXPECT_EQ(before.poses[0].x, 0.0f);
    EXPECT_EQ(before.extrinsic.trans.x(), 0.0);
    const KeyframeSnapshot after = store.Snapshot();
    ASSERT_EQ(after.poses.size(), 2u);
    EXPECT_EQ(after.poses[0].x, -0.1f);
    EXPECT_EQ(after.poses[1].x, 0.9f);
    EXPECT_EQ(after.extrinsic.trans.x(), 0.5);
    EXPECT_EQ(after.clouds[0], cloud);
    EXPECT_EQ(before.clouds[0], cloud);
}

TEST(KeyframeStore, RefusesInvalidInputWithoutAnyChange) {
    KeyframeStore store;
    store.Publish(Pose(0.0f, 0.0f, 0.0f), OnePoint(1, 0, 0), {}, {});
    const PosePoint moved = Pose(9.0f, 9.0f, 9.0f);
    EXPECT_THROW(store.Publish(moved, nullptr, {}, {}), std::invalid_argument);
    EXPECT_THROW(store.Publish(moved, OnePoint(1, 0, 0), {}, {moved}), std::invalid_argument);
    EXPECT_THROW(store.Correct({moved, moved}), std::invalid_argument);
    EXPECT_THROW(store.Correct({}), std::invalid_argument);
    const KeyframeSnapshot keyframes = store.Snapshot();
    EXPECT_EQ(keyframes.poses.size(), 1u);
    EXPECT_EQ(keyframes.clouds.size(), 1u);
    EXPECT_EQ(keyframes.poses[0].x, 0.0f);
}

// Every keyframe comes with a correction of all poses. A reader must never see the new
// keyframe with older poses that are not corrected yet.
TEST(KeyframeStore, PublishesKeyframeAndCorrectionsTogether) {
    constexpr int kKeyframes = 1000;
    KeyframeStore store;
    std::atomic<bool> done{false};
    std::atomic<int> intermediate{0};   // snapshots taken before the last keyframe
    int inconsistent = 0;
    std::thread reader([&]() {
        while (!done) {
            const KeyframeSnapshot keyframes = store.Snapshot();
            const float version = static_cast<float>(keyframes.poses.size());
            bool same = keyframes.clouds.size() == keyframes.poses.size() &&
                        keyframes.extrinsic.trans.x() == version;
            for (const PosePoint &pose : keyframes.poses) {
                same = same && pose.x == version;
            }
            inconsistent += same ? 0 : 1;
            if (!keyframes.poses.empty() && keyframes.poses.size() < kKeyframes) {
                intermediate++;
            }
        }
    });
    const ScanCloud::Ptr cloud = OnePoint(1, 0, 0);
    for (int n = 1; n <= kKeyframes; n++) {
        Extrinsic extrinsic;
        extrinsic.trans.x() = n;
        const PosePoint pose = Pose(static_cast<float>(n), 0.0f, 0.0f);
        store.Publish(pose, cloud, extrinsic, std::vector<PosePoint>(n, pose));

        // every 10 keyframes, wait for a snapshot, so that reading and publishing overlap
        const int seen = intermediate;
        while (n % 10 == 0 && n < kKeyframes && intermediate == seen) {
            std::this_thread::yield();
        }
    }
    done = true;
    reader.join();
    EXPECT_EQ(inconsistent, 0);
    EXPECT_GT(intermediate, 0);
    EXPECT_EQ(store.size(), kKeyframes);
}

TEST(TransformCloud, AppliesExtrinsicThenPose) {
    const PosePoint pose = Pose(1.0f, 2.0f, 3.0f, 0.1f, -0.2f, 1.5f);
    Extrinsic extrinsic;
    extrinsic.rot = Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, 3.0).normalized());
    extrinsic.trans << 0.26, 0.0, -0.11;
    const ScanCloud::Ptr world = TransformCloud(*OnePoint(4, 5, 6), pose, extrinsic, 2);

    const Eigen::Matrix3d rot = (Eigen::AngleAxisd(1.5, Eigen::Vector3d::UnitZ()) *
                                 Eigen::AngleAxisd(-0.2, Eigen::Vector3d::UnitY()) *
                                 Eigen::AngleAxisd(0.1, Eigen::Vector3d::UnitX()))
                                    .toRotationMatrix();
    const Eigen::Vector3d expected =
        rot * (extrinsic.rot * Eigen::Vector3d(4, 5, 6) + extrinsic.trans) +
        Eigen::Vector3d(1, 2, 3);
    ASSERT_EQ(world->size(), 1u);
    EXPECT_NEAR((*world)[0].x, expected.x(), 1e-5);
    EXPECT_NEAR((*world)[0].y, expected.y(), 1e-5);
    EXPECT_NEAR((*world)[0].z, expected.z(), 1e-5);
    EXPECT_EQ((*world)[0].intensity, 7.0f);
}

// The path leaves the first cell and returns: the mean index of that cell (4) is in the next one
TEST(BuildSubmap, UsesTheNearestKeyframeOfEachCellWithinTheRadius) {
    KeyframeStore store;
    // index 0 is out of range; 1, 5 and 6 share a cell; 2, 3 and 4 share the next one
    for (const float x : {-100.0f, 1.0f, 11.0f, 12.0f, 13.0f, 3.0f, 4.0f}) {
        const float index = static_cast<float>(store.size());
        store.Publish(Pose(x, 1.0f, 1.0f), OnePoint(0.0f, 0.0f, 5.0f * index), {}, {});
    }
    SubmapParams params;
    params.radius = 50.0f;
    const ScanCloud::Ptr submap = BuildSubmap(store.Snapshot(), {}, params, 1);
    ASSERT_EQ(submap->size(), 2u);
    EXPECT_FLOAT_EQ((*submap)[0].x, 12.0f);     // index 3
    EXPECT_FLOAT_EQ((*submap)[0].z, 16.0f);
    EXPECT_FLOAT_EQ((*submap)[1].x, 3.0f);      // index 5
    EXPECT_FLOAT_EQ((*submap)[1].z, 26.0f);
}

// The mean of the first cell is (9, 4): 2 m from (9, 2), 1.5 m from the keyframe of the next cell
TEST(BuildSubmap, UsesNoKeyframeOfAnotherCell) {
    KeyframeStore store;
    const std::vector<Eigen::Vector2f> positions{{9.0f, 1.0f}, {9.0f, 2.0f}, {9.0f, 9.0f},
                                                 {10.5f, 4.0f}};
    for (const Eigen::Vector2f &p : positions) {
        store.Publish(Pose(p.x(), p.y(), 1.0f), OnePoint(0.0f, 0.0f, 0.0f), {}, {});
    }
    const ScanCloud::Ptr submap = BuildSubmap(store.Snapshot(), {}, SubmapParams(), 1);
    ASSERT_EQ(submap->size(), 2u);
    EXPECT_FLOAT_EQ((*submap)[0].x, 9.0f);
    EXPECT_FLOAT_EQ((*submap)[0].y, 2.0f);
    EXPECT_FLOAT_EQ((*submap)[1].x, 10.5f);
    EXPECT_FLOAT_EQ((*submap)[1].y, 4.0f);
}

// (-49.9, 5) is out of range but nearest to the mean (-49, 5) of the others in its cell. These
// are equally far from the mean: the lower index is used, although the other one is nearer to
// the latest keyframe.
TEST(BuildSubmap, UsesNoKeyframeOutOfRangeAndTheLowerIndexInATie) {
    KeyframeStore store;
    const std::vector<Eigen::Vector2f> positions{{-49.0f, 9.0f}, {-49.0f, 1.0f}, {-49.9f, 5.0f},
                                                 {0.0f, 0.0f}};
    for (const Eigen::Vector2f &p : positions) {
        store.Publish(Pose(p.x(), p.y(), 1.0f), OnePoint(0.0f, 0.0f, 0.0f), {}, {});
    }
    SubmapParams params;
    params.radius = 50.0f;
    const ScanCloud::Ptr submap = BuildSubmap(store.Snapshot(), {}, params, 1);
    ASSERT_EQ(submap->size(), 2u);
    EXPECT_FLOAT_EQ((*submap)[1].x, -49.0f);    // [0] is the latest keyframe
    EXPECT_FLOAT_EQ((*submap)[1].y, 9.0f);
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
