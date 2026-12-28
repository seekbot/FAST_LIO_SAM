#include <gtest/gtest.h>

#include <algorithm>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "fast_lio_sam/ros/parameters.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

using Overrides = std::vector<rclcpp::Parameter>;

class ParametersTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }

    // The parameters without a usable default
    static Overrides Required() {
        return {{"preprocess.lidar_type", 2},
                {"mapping.extrinsic_T", std::vector<double>{0.0, 0.0, 0.0}},
                {"mapping.extrinsic_R", kIdentity},
                {"mapping.extrinT_Gnss2Lidar", std::vector<double>{0.0, 0.0, 0.0}},
                {"mapping.extrinR_Gnss2Lidar", kIdentity}};
    }

    // Required(), with changed added or replacing an entry
    static NodeParams Load(const Overrides &changed) {
        Overrides overrides = Required();
        for (const rclcpp::Parameter &parameter : changed) {
            const auto same = [&](const auto &p) { return p.get_name() == parameter.get_name(); };
            overrides.erase(std::remove_if(overrides.begin(), overrides.end(), same),
                            overrides.end());
            overrides.push_back(parameter);
        }
        rclcpp::Node node("test", rclcpp::NodeOptions().parameter_overrides(overrides));
        return LoadParams(node);
    }

    inline static const std::vector<double> kIdentity{1, 0, 0, 0, 1, 0, 0, 0, 1};
};

// A swap of two parameters with equal values in the configuration would not show in a replay
TEST_F(ParametersTest, EveryParameterReachesItsField) {
    const std::vector<double> lidar_rot{0, -1, 0, 1, 0, 0, 0, 0, 1};    // 90 deg about z
    const std::vector<double> gnss_rot{1, 0, 0, 0, 0, -1, 0, 1, 0};     // 90 deg about x
    const Overrides overrides{
        {"common.lid_topic", "a"}, {"common.imu_topic", "b"}, {"common.gnss_topic", "c"},
        {"savePCDDirectory", "d"}, {"publish.path_en", false},
        {"publish.scan_publish_en", true}, {"publish.dense_publish_en", false},
        {"publish.scan_bodyframe_pub_en", true},
        {"preprocess.lidar_type", 3}, {"preprocess.blind", 1.5}, {"preprocess.scan_line", 32},
        {"preprocess.scan_rate", 20}, {"point_filter_num", 5},
        {"max_iteration", 6}, {"filter_size_surf", 2.5}, {"mapping.extrinsic_est_en", false},
        {"filter_size_map", 3.5}, {"cube_side_length", 4.5}, {"mapping.det_range", 5.5},
        {"mapping.gyr_cov", 6.5}, {"mapping.acc_cov", 7.5}, {"mapping.b_gyr_cov", 8.5},
        {"mapping.b_acc_cov", 9.5},
        {"mapping.extrinsic_T", std::vector<double>{1, 2, 3}},
        {"mapping.extrinsic_R", lidar_rot},
        {"mapping.extrinT_Gnss2Lidar", std::vector<double>{4, 5, 6}},
        {"mapping.extrinR_Gnss2Lidar", gnss_rot},
        {"numberOfCores", 7}, {"surroundingkeyframeAddingDistThreshold", 10.5},
        {"surroundingkeyframeAddingAngleThreshold", 11.5}, {"recontructKdTree", true},
        {"loopClosureEnableFlag", false}, {"loopClosureFrequency", 12.5},
        {"historyKeyframeSearchRadius", 13.5}, {"historyKeyframeSearchTimeDiff", 14.5},
        {"historyKeyframeSearchNum", 8}, {"historyKeyframeFitnessScore", 15.5},
        {"mappingSurfLeafSize", 16.5}, {"globalMapVisualizationSearchRadius", 17.5},
        {"globalMapVisualizationPoseDensity", 18.5}, {"globalMapVisualizationLeafSize", 19.5},
        {"useGpsElevation", true}, {"gpsCovThreshold", 20.5}, {"poseCovThreshold", 21.5}};
    rclcpp::Node node("test", rclcpp::NodeOptions().parameter_overrides(overrides));
    const std::vector<std::string> before = node.list_parameters({}, 0).names;
    const NodeParams params = LoadParams(node);

    EXPECT_EQ(params.lidar_topic, "a");
    EXPECT_EQ(params.imu_topic, "b");
    EXPECT_EQ(params.gnss_topic, "c");
    EXPECT_EQ(params.save_dir, "d");
    EXPECT_FALSE(params.publish_paths);
    EXPECT_TRUE(params.publish_scan);
    EXPECT_FALSE(params.publish_dense_scan);
    EXPECT_TRUE(params.publish_body_scan);
    EXPECT_EQ(params.lidar_type, 3);
    EXPECT_EQ(params.preprocessor.blind, 1.5);
    EXPECT_EQ(params.preprocessor.scan_line, 32);
    EXPECT_EQ(params.preprocessor.scan_rate, 20);
    EXPECT_EQ(params.preprocessor.point_filter_num, 5);

    const core::EstimatorParams &estimator = params.estimator;
    EXPECT_EQ(estimator.frontend.max_iters, 6);
    EXPECT_EQ(estimator.frontend.scan_voxel_size, 2.5);
    EXPECT_FALSE(estimator.frontend.estimate_extrinsic);
    EXPECT_EQ(estimator.frontend.map.voxel_size, 3.5);
    EXPECT_EQ(estimator.frontend.map.cube_side, 4.5);
    EXPECT_EQ(estimator.frontend.map.det_range, 5.5f);
    EXPECT_EQ(estimator.imu.gyr_cov, 6.5);
    EXPECT_EQ(estimator.imu.acc_cov, 7.5);
    EXPECT_EQ(estimator.imu.b_gyr_cov, 8.5);
    EXPECT_EQ(estimator.imu.b_acc_cov, 9.5);
    EXPECT_EQ(params.extrinsic.trans, Eigen::Vector3d(1, 2, 3));
    Eigen::Matrix3d expected_rot;       // filled row by row, as the parameter
    expected_rot << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    EXPECT_TRUE(params.extrinsic.rot.isApprox(Eigen::Quaterniond(expected_rot), 1e-15));

    EXPECT_EQ(estimator.num_threads, 7);
    EXPECT_EQ(estimator.loop.num_threads, 7);
    EXPECT_EQ(estimator.keyframe_min_dist, 10.5f);
    EXPECT_EQ(estimator.keyframe_min_angle, 11.5f);
    EXPECT_TRUE(estimator.rebuild_map);
    EXPECT_FALSE(estimator.keep_front_end_poses);       // publish.path_en, as upstream (D35)
    EXPECT_FALSE(estimator.loop.enabled);
    EXPECT_EQ(estimator.loop.freq, 12.5f);
    EXPECT_EQ(estimator.loop.search_radius, 13.5f);
    EXPECT_EQ(estimator.loop.min_time_diff, 14.5f);
    EXPECT_EQ(estimator.loop.search_num, 8);
    EXPECT_EQ(estimator.loop.max_fitness, 15.5f);
    EXPECT_EQ(estimator.loop.voxel_size, 16.5f);
    EXPECT_EQ(estimator.submap.radius, 17.5f);
    EXPECT_EQ(estimator.submap.keyframe_spacing, 18.5f);
    EXPECT_EQ(estimator.submap.voxel_size, 19.5f);
    EXPECT_TRUE(estimator.use_gnss_elevation);
    EXPECT_EQ(estimator.max_gnss_var, 20.5f);
    EXPECT_EQ(estimator.min_pose_variance, 21.5f);
#ifdef FAST_LIO_SAM_GNSS
    EXPECT_EQ(params.gnss_trans, Eigen::Vector3d(4, 5, 6));
    expected_rot << 1, 0, 0, 0, 0, -1, 0, 1, 0;
    EXPECT_EQ(params.gnss_rot, expected_rot);
#endif

    // the list above is complete
    EXPECT_EQ(node.list_parameters({}, 0).names.size() - before.size(), overrides.size());

    // Second set of flags: with the first one, no two flags of a group always have equal values
    const NodeParams second = Load(
        {{"publish.path_en", true}, {"publish.scan_publish_en", true},
         {"publish.dense_publish_en", false}, {"publish.scan_bodyframe_pub_en", false},
         {"mapping.extrinsic_est_en", false}, {"recontructKdTree", true},
         {"loopClosureEnableFlag", true}, {"useGpsElevation", false}});
    EXPECT_TRUE(second.publish_paths);
    EXPECT_TRUE(second.publish_scan);
    EXPECT_FALSE(second.publish_dense_scan);
    EXPECT_FALSE(second.publish_body_scan);
    EXPECT_FALSE(second.estimator.frontend.estimate_extrinsic);
    EXPECT_TRUE(second.estimator.rebuild_map);
    EXPECT_TRUE(second.estimator.loop.enabled);
    EXPECT_FALSE(second.estimator.use_gnss_elevation);
    EXPECT_TRUE(second.estimator.keep_front_end_poses);
}

TEST_F(ParametersTest, DefaultsAreThoseOfUpstream) {
    const NodeParams params = Load({});
    EXPECT_EQ(params.lidar_topic, "/livox/lidar");
    EXPECT_EQ(params.save_dir, "/Downloads/LOAM/");
    EXPECT_EQ(params.preprocessor.point_filter_num, 2);
    EXPECT_EQ(params.estimator.frontend.max_iters, 4);
    EXPECT_TRUE(params.estimator.frontend.estimate_extrinsic);
    EXPECT_FALSE(params.estimator.loop.enabled);
    EXPECT_EQ(params.estimator.loop.voxel_size, 0.2f);
    EXPECT_TRUE(params.estimator.keep_front_end_poses);
}

TEST_F(ParametersTest, EnabledRemovedFeaturesAreRefused) {
    for (const char *name : {"feature_extract_enable", "runtime_pos_log_enable"}) {
        EXPECT_THROW(Load({{name, true}}), std::invalid_argument) << name;
        EXPECT_NO_THROW(Load({{name, false}})) << name;
    }
    EXPECT_NO_THROW(Load({{"pcd_save.pcd_save_en", true}}));    // only a warning
}

TEST_F(ParametersTest, UnusableValuesAreRefused) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(Load({{"preprocess.lidar_type", 1}}), std::invalid_argument);
    EXPECT_THROW(Load({{"mapping.extrinsic_T", std::vector<double>{0, 0}}}),
                 std::invalid_argument);
    EXPECT_THROW(Load({{"mapping.extrinsic_T", std::vector<double>{0, nan, 0}}}),
                 std::invalid_argument);
    const std::vector<double> scaled{2, 0, 0, 0, 1, 0, 0, 0, 1};
    const std::vector<double> mirrored{-1, 0, 0, 0, 1, 0, 0, 0, 1};
    for (const std::vector<double> &rot : {scaled, mirrored}) {
        EXPECT_THROW(Load({{"mapping.extrinsic_R", rot}}), std::invalid_argument);
    }
}

}  // namespace
}  // namespace ros
}  // namespace fast_lio_sam
