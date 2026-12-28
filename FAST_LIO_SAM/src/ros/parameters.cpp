#include "fast_lio_sam/ros/parameters.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/LU>

#include "fast_lio_sam/ros/lidar_conversion.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

// Declares a parameter; value is the default and receives the configured value
template <typename T>
void Declare(rclcpp::Node &node, const std::string &name, T &value) {
    value = node.declare_parameter<T>(name, value);
}

// True if the configuration sets name to anything but false. Works without declaring it.
bool IsEnabled(rclcpp::Node &node, const std::string &name) {
    const auto &overrides = node.get_node_parameters_interface()->get_parameter_overrides();
    const auto it = overrides.find(name);
    return it != overrides.end() &&
           (it->second.get_type() != rclcpp::ParameterType::PARAMETER_BOOL ||
            it->second.get<bool>());
}

// Features that no longer exist: refused, except one that changes no result
void CheckRemovedFeatures(rclcpp::Node &node) {
    if (IsEnabled(node, "feature_extract_enable")) {
        throw std::invalid_argument(
            "feature_extract_enable: true is not supported, feature extraction was removed");
    }
    if (IsEnabled(node, "runtime_pos_log_enable")) {
        throw std::invalid_argument("runtime_pos_log_enable: true is not supported,"
                                    " the timing log was removed");
    }
    for (const std::string name : {"mapping.extrinsic_T", "mapping.extrinsic_R"}) {
        if (IsEnabled(node, name)) {
            throw std::invalid_argument(name + " is not supported, the LiDAR-IMU extrinsic"
                                        " comes from TF (/tf_static)");
        }
    }
    if (IsEnabled(node, "pcd_save.pcd_save_en")) {
        RCLCPP_WARN(node.get_logger(), "pcd_save.pcd_save_en: true is ignored, "
                    "no scans will be written: collecting all scans was removed. "
                    "Use /save_map for the map");
    }
}

#ifdef FAST_LIO_SAM_GNSS
// Reads a rotation (row by row) and a translation; throws std::invalid_argument if invalid
void DeclareExtrinsic(rclcpp::Node &node, const std::string &name_t, const std::string &name_r,
                      Eigen::Vector3d &trans, Eigen::Matrix3d &rot) {
    std::vector<double> t;
    std::vector<double> r;
    Declare(node, name_t, t);
    Declare(node, name_r, r);
    if (t.size() != 3 || r.size() != 9) {
        throw std::invalid_argument(name_t + " needs 3 values and " + name_r + " 9, got " +
                                    std::to_string(t.size()) + " and " + std::to_string(r.size()));
    }
    trans = Eigen::Vector3d(t.data());
    rot = Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(r.data());
    if (!trans.allFinite() || !rot.allFinite()) {
        throw std::invalid_argument(name_t + " or " + name_r + " has non-finite values");
    }
    const double orthogonality_error =
        (rot.transpose() * rot - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff();
    const double determinant_error = std::abs(rot.determinant() - 1.0);
    if (orthogonality_error > kRotationTolerance || determinant_error > kRotationTolerance) {
        throw std::invalid_argument(name_r + " is not a rotation: |R^T R - I| = " +
                                    std::to_string(orthogonality_error) +
                                    ", |det R - 1| = " + std::to_string(determinant_error) +
                                    " (tolerance " + std::to_string(kRotationTolerance) + ")");
    }
}
#endif

void DeclareFrontend(rclcpp::Node &node, core::EstimatorParams &params) {
    // upstream's defaults, different from those of the core
    params.frontend.max_iters = 4;
    params.frontend.estimate_extrinsic = true;

    Declare(node, "max_iteration", params.frontend.max_iters);
    Declare(node, "filter_size_surf", params.frontend.scan_voxel_size);
    Declare(node, "mapping.extrinsic_est_en", params.frontend.estimate_extrinsic);
    Declare(node, "filter_size_map", params.frontend.map.voxel_size);
    Declare(node, "cube_side_length", params.frontend.map.cube_side);
    Declare(node, "mapping.det_range", params.frontend.map.det_range);
    Declare(node, "mapping.gyr_cov", params.imu.gyr_cov);
    Declare(node, "mapping.acc_cov", params.imu.acc_cov);
    Declare(node, "mapping.b_gyr_cov", params.imu.b_gyr_cov);
    Declare(node, "mapping.b_acc_cov", params.imu.b_acc_cov);
}

void DeclareBackend(rclcpp::Node &node, core::EstimatorParams &params) {
    Declare(node, "numberOfCores", params.num_threads);
    Declare(node, "surroundingkeyframeAddingDistThreshold", params.keyframe_min_dist);
    Declare(node, "surroundingkeyframeAddingAngleThreshold", params.keyframe_min_angle);
    Declare(node, "recontructKdTree", params.rebuild_map);

    Declare(node, "loopClosureEnableFlag", params.loop.enabled);
    Declare(node, "loopClosureFrequency", params.loop.freq);
    Declare(node, "historyKeyframeSearchRadius", params.loop.search_radius);
    Declare(node, "historyKeyframeSearchTimeDiff", params.loop.min_time_diff);
    Declare(node, "historyKeyframeSearchNum", params.loop.search_num);
    Declare(node, "historyKeyframeFitnessScore", params.loop.max_fitness);
    Declare(node, "mappingSurfLeafSize", params.loop.voxel_size);
    params.loop.num_threads = params.num_threads;

    Declare(node, "globalMapVisualizationSearchRadius", params.submap.radius);
    Declare(node, "globalMapVisualizationPoseDensity", params.submap.keyframe_spacing);
    Declare(node, "globalMapVisualizationLeafSize", params.submap.voxel_size);

    Declare(node, "useGpsElevation", params.use_gnss_elevation);
    Declare(node, "gpsCovThreshold", params.max_gnss_var);
    Declare(node, "poseCovThreshold", params.min_pose_variance);
}

}  // namespace

NodeParams LoadParams(rclcpp::Node &node) {
    CheckRemovedFeatures(node);

    NodeParams params;
    Declare(node, "common.lid_topic", params.lidar_topic);
    Declare(node, "common.imu_topic", params.imu_topic);
    Declare(node, "common.gnss_topic", params.gnss_topic);
    Declare(node, "publish.path_en", params.publish_paths);
    Declare(node, "publish.scan_publish_en", params.publish_scan);
    Declare(node, "publish.dense_publish_en", params.publish_dense_scan);
    Declare(node, "publish.scan_bodyframe_pub_en", params.publish_body_scan);
    Declare(node, "savePCDDirectory", params.save_dir);

    Declare(node, "preprocess.lidar_type", params.lidar_type);
    Declare(node, "preprocess.blind", params.preprocessor.blind);
    Declare(node, "preprocess.scan_line", params.preprocessor.scan_line);
    Declare(node, "preprocess.scan_rate", params.preprocessor.scan_rate);
    Declare(node, "point_filter_num", params.preprocessor.point_filter_num);
    if (!IsSupportedLidar(params.lidar_type)) {
        throw std::invalid_argument("preprocess.lidar_type " + std::to_string(params.lidar_type) +
                                    " is not supported (2 Velodyne, 3 Ouster,"
                                    " 4 RoboSense, 5 snapshot (Gazebo gpu_lidar))");
    }

    DeclareFrontend(node, params.estimator);
    DeclareBackend(node, params.estimator);
    params.estimator.keep_front_end_poses = params.publish_paths;
#ifdef FAST_LIO_SAM_GNSS
    DeclareExtrinsic(node, "mapping.extrinT_Gnss2Lidar", "mapping.extrinR_Gnss2Lidar",
                     params.gnss_trans, params.gnss_rot);
#else
    // declared in every build, checked and used only with GNSS
    node.declare_parameter("mapping.extrinT_Gnss2Lidar", std::vector<double>());
    node.declare_parameter("mapping.extrinR_Gnss2Lidar", std::vector<double>());
#endif
    return params;
}

}  // namespace ros
}  // namespace fast_lio_sam
