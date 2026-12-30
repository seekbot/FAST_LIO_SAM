#include "fast_lio_sam/ros/laser_mapping_node.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>

#include <pcl/common/transforms.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/qos.hpp>

#include "fast_lio_sam/ros/extrinsic_lookup.hpp"
#include "fast_lio_sam/ros/lidar_conversion.hpp"
#include "fast_lio_sam/ros/message_conversion.hpp"
#include "fast_lio_sam/ros/visualization.hpp"
#ifdef FAST_LIO_SAM_GNSS
#include "GNSS_Processing.hpp"
#endif

namespace fast_lio_sam {
namespace ros {

LaserMappingNode::LaserMappingNode(const rclcpp::NodeOptions &options)
    : Node("laserMapping", options),
      params_(LoadParams(*this)),
      preprocessor_(params_.preprocessor),
      sensor_group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
      save_group_(create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
      prediction_log_(std::string(ROOT_DIR) + "Log/mat_pre.txt"),
      worker_(params_.estimator, [this](const core::LoopEvent event, const core::LoopPass &pass) {
          OnLoopEvent_(event, pass);
      }) {
    if (!prediction_log_) {
        RCLCPP_WARN(get_logger(), "Cannot write %sLog/mat_pre.txt", ROOT_DIR);
    }
    path_.header.stamp = now();
    path_.header.frame_id = kMapFrame;
    Advertise_();
    Subscribe_();
    StartWorker_();
    shutdown_callback_ = get_node_base_interface()->get_context()->add_pre_shutdown_callback(
        [this] { Stop_(); });
}

LaserMappingNode::~LaserMappingNode() {
    // waits if the callback runs in another thread
    get_node_base_interface()->get_context()->remove_pre_shutdown_callback(shutdown_callback_);
    Stop_();
}

void LaserMappingNode::Stop_() {
    std::call_once(stopped_, [this] {
        cancel_saves_ = true;       // before the gate: a waiting save must leave it
        gate_->Close();
        worker_.Stop();
    });
}

// Names without a leading slash: they follow the namespace of the node
void LaserMappingNode::Advertise_() {
    using sensor_msgs::msg::PointCloud2;
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("Odometry", 100000);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("path", 100000);
    keyframe_path_pub_ = create_publisher<nav_msgs::msg::Path>("fast_lio_sam/path_update", 100000);
    gnss_path_pub_ = create_publisher<nav_msgs::msg::Path>("gnss_path", 100000);
    map_scan_pub_ = create_publisher<PointCloud2>("cloud_registered", 100000);
    body_scan_pub_ = create_publisher<PointCloud2>("cloud_registered_body", 100000);

    const std::string prefix = "fast_lio_sam/mapping/";
    submap_pub_ = create_publisher<PointCloud2>(prefix + "keyframe_submap", 1);
    saved_map_pub_ = create_publisher<PointCloud2>(prefix + "map_global_optimized", 1);
    loop_target_pub_ = create_publisher<PointCloud2>(prefix + "icp_loop_closure_history_cloud", 1);
    loop_source_pub_ =
        create_publisher<PointCloud2>(prefix + "icp_loop_closure_corrected_cloud", 1);
    loop_markers_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
        prefix + "loop_closure_constraints", 1);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
}

// The callbacks use the node only inside the gate: an executor can start them at any time
template <typename MessageT>
typename rclcpp::Subscription<MessageT>::SharedPtr LaserMappingNode::SubscribeSensor_(
    const std::string &topic, const rclcpp::QoS &qos,
    void (LaserMappingNode::*on_message)(const MessageT &)) {
    rclcpp::SubscriptionOptions options;
    options.callback_group = sensor_group_;
    return create_subscription<MessageT>(
        topic, qos,
        [this, gate = gate_, on_message](const typename MessageT::ConstSharedPtr &msg) {
            gate->Run([&] { RunSensorCallback_([&] { (this->*on_message)(*msg); }); });
        },
        options);
}

template <typename ServiceT>
typename rclcpp::Service<ServiceT>::SharedPtr LaserMappingNode::CreateSaveService_(
    const std::string &name, bool (LaserMappingNode::*save)(const typename ServiceT::Request &)) {
    return create_service<ServiceT>(
        name,
        [this, gate = gate_, save](const std::shared_ptr<rclcpp::Service<ServiceT>> service,
                                   const std::shared_ptr<rmw_request_id_t> id,
                                   const std::shared_ptr<typename ServiceT::Request> request) {
            gate->Run([&] {
                typename ServiceT::Response response;
                if (failed_) {
                    RCLCPP_ERROR(get_logger(), "Not saved: the start of the node failed");
                } else {
                    response.success = (this->*save)(*request);
                }
                // Sent here, before the middleware can close, and only once. A failure leaves the
                // save as it is.
                try {
                    service->send_response(*id, response);
                } catch (const std::exception &error) {
                    RCLCPP_ERROR(get_logger(), "Sending the answer of %s failed (success: %s): %s",
                                 service->get_service_name(), response.success ? "true" : "false",
                                 error.what());
                }
            });
        },
        rclcpp::ServicesQoS(), save_group_);
}

void LaserMappingNode::Subscribe_() {
    tf_static_sub_ = SubscribeSensor_("/tf_static", tf2_ros::StaticListenerQoS(),
                                      &LaserMappingNode::OnStaticTransforms_);
    extrinsic_timer_ = create_wall_timer(
        kExtrinsicPeriod,
        [this, gate = gate_] {
            gate->Run([&] { RunSensorCallback_([&] { LookUpExtrinsic_(); }); });
        },
        sensor_group_);
    lidar_sub_ = SubscribeSensor_(params_.lidar_topic, 200000, &LaserMappingNode::OnLidar_);
    imu_sub_ = SubscribeSensor_(params_.imu_topic, 200000, &LaserMappingNode::OnImu_);
#ifdef FAST_LIO_SAM_GNSS
    gnss_ = std::make_shared<GnssProcess>();
    gnss_sub_ = SubscribeSensor_(params_.gnss_topic, 200000, &LaserMappingNode::OnGnss_);
#endif
    save_map_srv_ = CreateSaveService_<srv::SaveMap>("save_map", &LaserMappingNode::SaveMap_);
    save_pose_srv_ = CreateSaveService_<srv::SavePose>("save_pose", &LaserMappingNode::SavePoses_);
}

void LaserMappingNode::StartWorker_() {
    core::EstimatorWorker::Hooks hooks;
    hooks.gnss = [this](const core::GnssMeasurement &measurement) { OnGnssUsed_(measurement); };
    hooks.scan = [this](const core::MeasureGroup &group, const core::ScanOutput &scan,
                        const core::Estimator &estimator) { OnScan_(group, scan, estimator); };
    hooks.scan_in_map = [this](const core::MeasureGroup &group, const core::ScanOutput &,
                               const core::Estimator &estimator) {
        OnScanInMap_(estimator, group.lidar_end_time);
    };
    worker_.Start(std::move(hooks));
}

// std::runtime_error: the start failed. One error, the data that follows is ignored.
void LaserMappingNode::RunSensorCallback_(const std::function<void()> &callback) {
    if (failed_) {
        return;
    }
    try {
        callback();
    } catch (const std::runtime_error &error) {
        RCLCPP_FATAL(get_logger(), "%s", error.what());
        failed_ = true;
    }
}

void LaserMappingNode::OnStaticTransforms_(const tf2_msgs::msg::TFMessage &msg) {
    for (const geometry_msgs::msg::TransformStamped &transform : msg.transforms) {
        try {
            transforms_.setTransform(transform, "/tf_static", true);
        } catch (const tf2::TransformException &error) {
            RCLCPP_ERROR(get_logger(), "Transform refused: %s", error.what());
        }
    }
}

// Until the extrinsic is known. The measurements wait in the worker.
void LaserMappingNode::LookUpExtrinsic_() {
    if (lidar_frame_.empty()) {
        return;
    }
    const std::optional<core::Extrinsic> extrinsic = LookupExtrinsicInTime(
        transforms_, imu_frame_, lidar_frame_, std::chrono::steady_clock::now() - first_lidar_);
    if (extrinsic) {
        worker_.SetExtrinsic(*extrinsic);
        extrinsic_timer_->cancel();
        tf_static_sub_.reset();
        RCLCPP_INFO(get_logger(), "Extrinsic from TF: %s in %s", lidar_frame_.c_str(),
                    imu_frame_.c_str());
    }
}

// The extrinsic holds only for the frames of the first messages
bool LaserMappingNode::HasKnownFrame_(const std::string &sensor,
                                      const std_msgs::msg::Header &header, std::string &frame) {
    if (AcceptFrame(sensor, header.frame_id, frame)) {
        return true;
    }
    RCLCPP_ERROR_THROTTLE(get_logger(), warn_clock_, kWarnPeriodMs,
                          "%s message refused: frame_id changed from '%s' to '%s'",
                          sensor.c_str(), frame.c_str(), header.frame_id.c_str());
    return false;
}

void LaserMappingNode::OnLidar_(const sensor_msgs::msg::PointCloud2 &msg) {
    if (lidar_frame_.empty()) {
        first_lidar_ = std::chrono::steady_clock::now();
    }
    if (!HasKnownFrame_("LiDAR", msg.header, lidar_frame_)) {
        return;
    }
    const double time = StampToSec(msg.header.stamp);
    const core::ScanCloud::Ptr scan(new core::ScanCloud());
    PreprocessScan(msg, params_.lidar_type, preprocessor_, *scan);
    const std::size_t num_raw_points = static_cast<std::size_t>(msg.width) * msg.height;
    if (num_raw_points == 0) {
        RCLCPP_WARN(get_logger(), "LiDAR scan %.6f: the message has no points", time);
    } else if (scan->empty()) {
        RCLCPP_WARN(get_logger(), "LiDAR scan %.6f: all %zu points were filtered out", time,
                    num_raw_points);
    }
    if (!worker_.AddScan(time, scan)) {
        RCLCPP_ERROR(get_logger(), "lidar loop back, clear buffer");
    }
}

void LaserMappingNode::OnImu_(const sensor_msgs::msg::Imu &msg) {
    if (!HasKnownFrame_("IMU", msg.header, imu_frame_)) {
        return;
    }
    if (!worker_.AddImu(ToImuSample(msg))) {
        RCLCPP_WARN(get_logger(), "imu loop back, clear buffer");
    }
}

#ifdef FAST_LIO_SAM_GNSS
void LaserMappingNode::OnGnss_(const sensor_msgs::msg::NavSatFix &msg) {
    // an invalid message is refused before it can set the origin, the buffer or the path
    const bool has_altitude = std::isfinite(msg.altitude);
    if (msg.status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
        !std::isfinite(msg.latitude) || std::abs(msg.latitude) > 90.0 ||
        !std::isfinite(msg.longitude) ||
        (params_.estimator.use_gnss_elevation && !has_altitude)) {
        RCLCPP_WARN_THROTTLE(get_logger(), warn_clock_, kWarnPeriodMs,
                             "GNSS message refused: no fix or invalid coordinates");
        return;
    }

    const double time = StampToSec(msg.header.stamp);
    if (time < last_gnss_time_) {
        RCLCPP_WARN(get_logger(), "gnss loop back, clear buffer");      // by the estimator
    }
    last_gnss_time_ = time;

    // without an altitude: the one of the origin, 0 m if the origin had none
    const double altitude = has_altitude ? msg.altitude : gnss_->origin_altitude;
    if (!has_gnss_origin_) {
        gnss_->InitOriginPosition(msg.latitude, msg.longitude, altitude);
        has_gnss_origin_ = true;
        return;
    }
    gnss_->UpdateXYZ(msg.latitude, msg.longitude, altitude);

    // north, east, down, moved into the map frame
    Eigen::Matrix4d position = Eigen::Matrix4d::Identity();
    position(0, 3) = gnss_->local_N;
    position(1, 3) = gnss_->local_E;
    position(2, 3) = -gnss_->local_U;
    Eigen::Isometry3d gnss_to_map(params_.gnss_rot);
    gnss_to_map.pretranslate(params_.gnss_trans);
    position = gnss_to_map * position;

    core::GnssMeasurement measurement;
    measurement.time = StampToSec(SecToStamp(time));
    measurement.pos = position.block<3, 1>(0, 3);
    measurement.vars << msg.position_covariance[0], msg.position_covariance[4],
                        msg.position_covariance[8];
    worker_.AddGnss(measurement);
}
#endif

// $HOME/destination, or $HOME/savePCDDirectory for an empty one; created if it is missing
std::string LaserMappingNode::MakeSaveDir_(const std::string &destination) const {
    const char *home = std::getenv("HOME");
    const std::string dir = core::SaveDirectory(
        home == nullptr ? "" : home, destination.empty() ? params_.save_dir : destination);
    std::filesystem::create_directories(dir);
    return dir;
}

// Copied by the estimator thread between two scans; nothing if it did not begin
std::optional<core::SavedState> LaserMappingNode::RequestSnapshot_() {
    std::optional<core::SavedState> saved = worker_.RequestSnapshot(cancel_saves_);
    if (saved) {
        LogGraphUpdate_(saved->flushed);
    }
    return saved;
}

bool LaserMappingNode::SavePoses_(const srv::SavePose::Request &request) {
    try {
        const std::string dir = MakeSaveDir_(request.destination);      // refused before the flush
        const std::optional<core::SavedState> saved = RequestSnapshot_();
        if (!saved) {
            throw std::runtime_error("shutdown, or the estimator was busy for too long");
        }
        std::cout << "Saving poses to pose files ... " << dir << std::endl;
        core::SavePoses(dir, saved->snapshot);
    } catch (const std::exception &error) {
        RCLCPP_ERROR(get_logger(), "Poses not saved: %s", error.what());
        return false;
    }
    std::cout << "Saving poses to pose files completed" << std::endl;
    return true;
}

// Poses and map of one state; also publishes the filtered map
bool LaserMappingNode::SaveMap_(const srv::SaveMap::Request &request) {
    core::MapSaveParams params;
    params.res = request.resolution;
    params.voxel_size = params_.estimator.loop.voxel_size;
    params.num_threads = params_.estimator.num_threads;
    try {
        core::SelectVoxelSize(params);      // refused before anything is created or flushed
        const std::string dir = MakeSaveDir_(request.destination);
        const std::optional<core::SavedState> saved = RequestSnapshot_();
        if (!saved) {
            throw std::runtime_error("shutdown, or the estimator was busy for too long");
        }
        std::cout << "Saving map to pcd files ... " << dir << std::endl;
        core::SavePoses(dir, saved->snapshot);
        const core::ScanCloud::ConstPtr filtered = core::SaveMap(dir, saved->snapshot, params);
        if (saved_map_pub_->get_subscription_count() != 0) {
            saved_map_pub_->publish(ToCloudMsg(*filtered, saved->scan_time, kMapFrame));
        }
    } catch (const std::exception &error) {
        RCLCPP_ERROR(get_logger(), "Map not saved: %s", error.what());
        return false;
    }
    std::cout << "Saving map to pcd files completed" << std::endl;
    return true;
}

void LaserMappingNode::OnGnssUsed_(const core::GnssMeasurement &measurement) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = kMapFrame;
    pose.header.stamp = SecToStamp(measurement.time);
    pose.pose.position.x = measurement.pos.x();
    pose.pose.position.y = measurement.pos.y();
    pose.pose.position.z = measurement.pos.z();
    gnss_path_.poses.push_back(pose);
}

void LaserMappingNode::OnScan_(const core::MeasureGroup &group, const core::ScanOutput &scan,
                               const core::Estimator &estimator) {
    LogScan_(group, scan);
    if (scan.status == core::ScanStatus::kFirstScan) {
        first_scan_time_ = group.lidar_beg_time;
    }
    if (scan.status != core::ScanStatus::kUpdated) {
        return;
    }
    WritePrediction_(group.lidar_beg_time - first_scan_time_, scan.predicted);

    last_euler_ = core::SO3ToEuler(scan.updated.rot);
    state_ = scan.state;
    geometry_msgs::msg::Pose &pose = odometry_.pose.pose;
    pose.position.x = state_.pos(0);
    pose.position.y = state_.pos(1);
    pose.position.z = state_.pos(2);
    pose.orientation.x = state_.rot.x();
    pose.orientation.y = state_.rot.y();
    pose.orientation.z = state_.rot.z();
    pose.orientation.w = state_.rot.w();
    PublishOdometry_(estimator, group.lidar_end_time);
}

void LaserMappingNode::OnScanInMap_(const core::Estimator &estimator, const double time) {
    if (params_.publish_paths) {
        PublishPaths_(estimator, time);
    }
    if (params_.publish_scan) {
        PublishScan_(estimator, time);
    }
}

void LaserMappingNode::LogScan_(const core::MeasureGroup &group, const core::ScanOutput &scan) {
    using core::ScanStatus;
    if (group.lidar->size() <= 1) {
        RCLCPP_WARN(get_logger(), "Too few input point cloud!\n");
    }
    if (scan.imu_initialized) {
        RCLCPP_INFO(get_logger(), "IMU Initial Done");
    }
    if (scan.status == ScanStatus::kNoImu) {
        RCLCPP_WARN(get_logger(), "LiDAR scan %.6f: no new IMU samples, scan skipped",
                    group.lidar_beg_time);
    }
    if (scan.status == ScanStatus::kNoPoints || scan.status == ScanStatus::kSkipped) {
        RCLCPP_WARN(get_logger(), "No point, skip this scan!\n");
    }
    if (scan.status == ScanStatus::kUpdated && scan.num_matches == 0) {
        RCLCPP_WARN(get_logger(), "No Effective Points! \n");
    }
    LogGraphUpdate_(scan.graph);
}

// One line per updated scan; the replay tools count them
void LaserMappingNode::WritePrediction_(const double scan_time,
                                        const core::state_ikfom &predicted) {
    const Eigen::Vector3d ext_euler = core::SO3ToEuler(predicted.offset_R_L_I);
    prediction_log_ << std::setw(20) << scan_time << " "
                    << last_euler_.transpose() << " " << predicted.pos.transpose() << " "
                    << ext_euler.transpose() << " " << predicted.offset_T_L_I.transpose() << " "
                    << predicted.vel.transpose() << " " << predicted.bg.transpose() << " "
                    << predicted.ba.transpose() << " " << predicted.grav << std::endl;
}

void LaserMappingNode::PublishOdometry_(const core::Estimator &estimator, const double time) {
    odometry_.header.frame_id = kMapFrame;
    odometry_.child_frame_id = kBodyFrame;
    odometry_.header.stamp = SecToStamp(time);
    odometry_.pose.covariance = ToPoseCovariance(
        estimator.covariance().topLeftCorner<6, 6>(), state_.rot.toRotationMatrix());
    odometry_pub_->publish(odometry_);

    const geometry_msgs::msg::Pose &pose = odometry_.pose.pose;
    const tf2::Transform transform(
        tf2::Quaternion(pose.orientation.x, pose.orientation.y, pose.orientation.z,
                        pose.orientation.w),
        tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
    geometry_msgs::msg::TransformStamped stamped;
    stamped.header = odometry_.header;
    stamped.child_frame_id = kBodyFrame;
    stamped.transform = tf2::toMsg(transform);
    tf_broadcaster_->sendTransform(stamped);
}

void LaserMappingNode::PublishPaths_(const core::Estimator &estimator, const double time) {
    num_paths_++;
    if (num_paths_ % kPathPeriod == 0) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = odometry_.header;
        pose.pose = odometry_.pose.pose;
        path_.poses.push_back(pose);
        path_pub_->publish(path_);

        gnss_path_.header = odometry_.header;
        gnss_path_pub_->publish(gnss_path_);
    }
    if (keyframe_path_pub_->get_subscription_count() != 0) {
        num_keyframe_paths_++;
        if (num_keyframe_paths_ % kPathPeriod == 0) {
            keyframe_path_pub_->publish(KeyframePath(estimator.KeyframePoses(), time));
        }
    }
    if (num_paths_ % kSubmapPeriod == 0 && submap_pub_->get_subscription_count() != 0) {
        submap_pub_->publish(ToCloudMsg(*estimator.Submap(), time, kMapFrame));
    }
}

void LaserMappingNode::PublishScan_(const core::Estimator &estimator, const double time) {
    const core::ScanCloud &scan =
        params_.publish_dense_scan ? estimator.deskewed() : estimator.downsampled();
    map_scan_pub_->publish(ToCloudMsg(ToMapFrame(scan, state_), time, kMapFrame));
    if (params_.publish_body_scan) {
        body_scan_pub_->publish(
            ToCloudMsg(ToImuFrame(estimator.deskewed(), state_), time, kBodyFrame));
    }
}

// Uses only the pass and publishers, never the estimator
void LaserMappingNode::OnLoopEvent_(const core::LoopEvent event, const core::LoopPass &pass) {
    if (event == core::LoopEvent::kCandidate) {
        RCLCPP_INFO(get_logger(), "Find loop clousre frame ");
        return;
    }
    if (event == core::LoopEvent::kPassDone) {
        if (!pass.loops.empty()) {
            loop_markers_pub_->publish(LoopMarkers(pass));
        }
        return;
    }

    // ICP is done
    if (loop_target_pub_->get_subscription_count() != 0) {
        loop_target_pub_->publish(ToCloudMsg(*pass.target, pass.scan_time, kMapFrame));
    }
    if (!pass.matched) {
        return;
    }
    std::cout << "icp  success  " << std::endl;
    if (loop_source_pub_->get_subscription_count() != 0) {
        core::ScanCloud moved;
        pcl::transformPointCloud(*pass.source, moved, pass.correction);
        loop_source_pub_->publish(ToCloudMsg(moved, pass.scan_time, kMapFrame));
    }
    if (!IsValid(pass.loop)) {
        RCLCPP_WARN_THROTTLE(get_logger(), warn_clock_, kWarnPeriodMs,
                             "Loop %d-%d refused: ICP fitness %g or relative pose invalid",
                             pass.loop.from, pass.loop.to, pass.loop.var);
        return;
    }
    std::cout << "loopNoiseQueue   =   " << pass.loop.var << std::endl;
}

void LaserMappingNode::LogGraphUpdate_(const core::GraphUpdate &update) {
    for (int i = 0; i < update.positions_refused; i++) {
        RCLCPP_WARN(get_logger(), "GPS measurement refused: invalid position or variance");
    }
    if (update.position_added) {
        RCLCPP_INFO(get_logger(), "GPS Factor Added");
    }
    for (const core::LoopConstraint &loop : update.refused_loops) {
        RCLCPP_ERROR(get_logger(), "Loop %d-%d refused by the pose graph", loop.from, loop.to);
    }
    if (update.rebuild) {
        std::cout << "subMapKeyFramesDS sizes = " << update.rebuild->submap_pts << std::endl;
        RCLCPP_INFO(get_logger(), "Reconstructed ikdtree ");
        std::cout << "featsFromMapNum = " << update.rebuild->map_pts << std::endl;
    }
    if (update.corrected) {
        RCLCPP_INFO(get_logger(), "ISAM2 Update");
    }
}

}  // namespace ros
}  // namespace fast_lio_sam

RCLCPP_COMPONENTS_REGISTER_NODE(fast_lio_sam::ros::LaserMappingNode)
