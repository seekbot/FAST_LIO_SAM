#include <gtest/gtest.h>

#include <algorithm>
#include <random>
#include <stdexcept>
#include <vector>

#include "fast_lio_sam/core/mapping/local_map.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

using Eigen::Vector3d;
using Eigen::Vector3f;

ScanPoint Point(const float x, const float y, const float z) {
    ScanPoint point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

std::vector<float> SortedX(const LocalMap &map) {
    std::vector<float> x;
    for (const ScanPoint &point : map.Points()) {
        x.push_back(point.x);
    }
    std::sort(x.begin(), x.end());
    return x;
}

// Adds one point as the front end does, with the neighbours found before
void AddOne(LocalMap &map, const ScanPoint &point) {
    std::vector<ScanPoints> nearest(1);
    std::vector<float> sq_dist;
    map.FindNearest(point, nearest[0], sq_dist);
    map.Add({point}, nearest);
}

LocalMapParams HuskyParams() {
    LocalMapParams params;
    params.cube_side = 1000.0;
    params.det_range = 100.0f;
    params.voxel_size = 0.5;
    return params;
}

TEST(LocalMap, FindsTheFiveNearestPointsInOrder) {
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> uniform(-20.0f, 20.0f);
    ScanPoints points;
    for (int i = 0; i < 2000; i++) {
        points.push_back(Point(uniform(rng), uniform(rng), uniform(rng)));
    }
    LocalMap map(HuskyParams());
    EXPECT_TRUE(map.empty());
    map.Build(points);
    EXPECT_FALSE(map.empty());
    EXPECT_EQ(map.NumPoints(), 2000);

    const ScanPoint query = Point(1.0f, -2.0f, 3.0f);
    std::vector<float> expected;
    for (const ScanPoint &point : points) {
        expected.push_back((point.getVector3fMap() - query.getVector3fMap()).squaredNorm());
    }
    std::sort(expected.begin(), expected.end());
    ScanPoints nearest;
    std::vector<float> sq_dist;
    map.FindNearest(query, nearest, sq_dist);
    ASSERT_EQ(nearest.size(), 5u);
    for (int i = 0; i < 5; i++) {
        EXPECT_FLOAT_EQ(sq_dist[i], expected[i]);
        EXPECT_FLOAT_EQ((nearest[i].getVector3fMap() - query.getVector3fMap()).squaredNorm(),
                        expected[i]);
    }
}

// Voxel [0, 0.5) has its centre at 0.25 on each axis
TEST(LocalMap, KeepsThePointClosestToTheVoxelCentre) {
    LocalMap map(HuskyParams());
    map.Build({Point(0.10f, 0.25f, 0.25f), Point(1.1f, 0.25f, 0.25f), Point(2.1f, 0.25f, 0.25f),
               Point(3.1f, 0.25f, 0.25f), Point(4.1f, 0.25f, 0.25f)});
    AddOne(map, Point(0.45f, 0.25f, 0.25f));    // farther from the centre: dropped
    EXPECT_EQ(SortedX(map), (std::vector<float>{0.10f, 1.1f, 2.1f, 3.1f, 4.1f}));
    AddOne(map, Point(0.30f, 0.25f, 0.25f));    // closer: replaces the old point
    EXPECT_EQ(SortedX(map), (std::vector<float>{0.30f, 1.1f, 2.1f, 3.1f, 4.1f}));
    AddOne(map, Point(9.10f, 0.25f, 0.25f));    // new voxel: added
    EXPECT_EQ(map.NumPoints(), 6);
    EXPECT_THROW(map.Add({Point(20, 0, 0)}, {}), std::invalid_argument);
    EXPECT_EQ(map.NumPoints(), 6);
}

// Cube +-500 m, margin 1.5 * 100 = 150 m, step 0.45 * (1000 - 300) = 315 m
TEST(LocalMap, CubeMovesNearASideAndDropsThePointsLeftBehind) {
    LocalMap stationary{LocalMapParams()};      // the default cube stays around a LiDAR at rest
    stationary.Build({Point(0, 0, 0)});
    for (int i = 0; i < 3; i++) {
        stationary.MoveCube(Vector3d::Zero());
        EXPECT_EQ(stationary.cube_min(), Vector3f(-500, -500, -500));
        EXPECT_EQ(stationary.cube_max(), Vector3f(500, 500, 500));
        EXPECT_EQ(stationary.NumPoints(), 1);
    }

    for (const float sign : {1.0f, -1.0f}) {
        LocalMap map(HuskyParams());
        map.MoveCube(Vector3d::Zero());
        map.Build({Point(-490 * sign, 0, 0), Point(-186 * sign, 0, 0), Point(-184 * sign, 0, 0),
                   Point(0, 0, 0), Point(490 * sign, 0, 0)});
        map.MoveCube(Vector3d(349.0 * sign, 0.0, 0.0));
        EXPECT_EQ(map.cube_min(), Vector3f(-500, -500, -500));
        EXPECT_EQ(map.NumPoints(), 5);

        map.MoveCube(Vector3d(351.0 * sign, 0.0, 0.0));
        EXPECT_EQ(map.cube_min(), Vector3f(-500 + 315 * sign, -500, -500));
        EXPECT_EQ(map.cube_max(), Vector3f(500 + 315 * sign, 500, 500));
        std::vector<float> expected{-184 * sign, 0.0f, 490 * sign};
        std::sort(expected.begin(), expected.end());
        EXPECT_EQ(SortedX(map), expected);
    }
}

TEST(LocalMap, RebuildReplacesTheMap) {
    LocalMap map(HuskyParams());
    map.Build({Point(1, 0, 0), Point(2, 0, 0)});
    map.Rebuild({Point(5, 0, 0), Point(6, 0, 0), Point(7, 0, 0)});
    EXPECT_EQ(SortedX(map), (std::vector<float>{5, 6, 7}));
}

// Scans along a drive unbalance the tree, whose own thread is then still rebalancing it when the
// map is replaced
TEST(LocalMap, RebuildIsSafeWhileTheTreeIsRebalanced) {
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> uniform(-60.0f, 60.0f);
    LocalMap map(HuskyParams());
    map.Build({Point(0, 0, 0)});
    for (int round = 0; round < 10; round++) {
        for (int scan = 0; scan < 50; scan++) {
            ScanPoints points;
            for (int i = 0; i < 400; i++) {
                points.push_back(Point(5.0f * scan + uniform(rng), uniform(rng), uniform(rng)));
            }
            map.Add(points, std::vector<ScanPoints>(points.size()));
        }
        map.Rebuild({Point(5, 0, 0), Point(6, 0, 0)});
        EXPECT_EQ(SortedX(map), (std::vector<float>{5, 6}));
    }
}

}  // namespace
}  // namespace core
}  // namespace fast_lio_sam
