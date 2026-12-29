#ifndef FAST_LIO_SAM_ROS_LASER_MAPPING_NODE_HPP_
#define FAST_LIO_SAM_ROS_LASER_MAPPING_NODE_HPP_

#include <atomic>
#include <chrono>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <Eigen/Core>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "fast_lio_sam/core/preprocessing/lidar_preprocessor.hpp"
#include "fast_lio_sam/core/runtime/callback_gate.hpp"
#include "fast_lio_sam/core/runtime/estimator_worker.hpp"
#include "fast_lio_sam/ros/parameters.hpp"
#include "fast_lio_sam/srv/save_map.hpp"
#include "fast_lio_sam/srv/save_pose.hpp"

class GnssProcess;      // GNSS build only

namespace fast_lio_sam {
namespace ros {

constexpr int kWarnPeriodMs{5000};      // [ms] for warnings that can repeat with every message
constexpr std::chrono::milliseconds kExtrinsicPeriod{50};   // between two lookups in TF
constexpr int kPathPeriod{10};          // [-] updated scans per path message
constexpr int kSubmapPeriod{100};       // [-] updated scans per keyframe submap

// ROS side of the estimator: receives the sensor data, publishes the results, saves on request.
// Any executor can run it; with at least 2 threads, sensor data arrives also during a save.
class LaserMappingNode : public rclcpp::Node {
public:
    // Throws std::invalid_argument for unusable parameters
    explicit LaserMappingNode(const rclcpp::NodeOptions &options);
    ~LaserMappingNode() override;

    // The sensors have no usable frames or no extrinsic in TF. The node then ignores their data
    // and refuses saves.
    bool failed() const { return failed_; }

private:
    using CloudPublisher = rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr;
    using PathPublisher = rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr;

    void Advertise_();
    void Subscribe_();
    void StartWorker_();
    template <typename MessageT>
    typename rclcpp::Subscription<MessageT>::SharedPtr SubscribeSensor_(
        const std::string &topic, const rclcpp::QoS &qos,
        void (LaserMappingNode::*on_message)(const MessageT &));
    template <typename ServiceT>
    typename rclcpp::Service<ServiceT>::SharedPtr CreateSaveService_(
        const std::string &name,
        bool (LaserMappingNode::*save)(const typename ServiceT::Request &));

    // Before the node or its context goes away, from any thread but never from a callback of
    // this node. Finishes the scan and the save in progress. Runs once; other callers wait.
    void Stop_();

    // Sensor group
    void RunSensorCallback_(const std::function<void()> &callback);
    void OnStaticTransforms_(const tf2_msgs::msg::TFMessage &msg);
    void OnLidar_(const sensor_msgs::msg::PointCloud2 &msg);
    void OnImu_(const sensor_msgs::msg::Imu &msg);
    bool HasKnownFrame_(const std::string &sensor, const std_msgs::msg::Header &header,
                        std::string &frame);
    void LookUpExtrinsic_();
    void OnGnss_(const sensor_msgs::msg::NavSatFix &msg);

    // Save group
    std::string MakeSaveDir_(const std::string &destination) const;
    std::optional<core::SavedState> RequestSnapshot_();
    bool SavePoses_(const srv::SavePose::Request &request);
    bool SaveMap_(const srv::SaveMap::Request &request);

    // Estimator thread
    void OnGnssUsed_(const core::GnssMeasurement &measurement);
    void OnScan_(const core::MeasureGroup &group, const core::ScanOutput &scan,
                 const core::Estimator &estimator);
    void OnScanInMap_(const core::Estimator &estimator, double time);
    void LogScan_(const core::MeasureGroup &group, const core::ScanOutput &scan);
    void WritePrediction_(double scan_time, const core::state_ikfom &predicted);
    void PublishOdometry_(const core::Estimator &estimator, double time);
    void PublishPaths_(const core::Estimator &estimator, double time);
    void PublishScan_(const core::Estimator &estimator, double time);

    // The thread that runs the loop pass: the loop worker, or the estimator during a save
    void OnLoopEvent_(core::LoopEvent event, const core::LoopPass &pass);

    // Any thread
    void LogGraphUpdate_(const core::GraphUpdate &update);

    const NodeParams params_;
    const core::LidarPreprocessor preprocessor_;
    rclcpp::Clock warn_clock_{RCL_STEADY_TIME};     // only read, by any thread

    // Callbacks of one group never overlap. The node must own them: rclcpp keeps weak pointers.
    const rclcpp::CallbackGroup::SharedPtr sensor_group_;
    const rclcpp::CallbackGroup::SharedPtr save_group_;
    const std::shared_ptr<core::CallbackGate> gate_{std::make_shared<core::CallbackGate>()};
    rclcpp::PreShutdownCallbackHandle shutdown_callback_;
    std::once_flag stopped_;
    std::atomic<bool> cancel_saves_{false};     // those that the estimator has not begun
    std::atomic<bool> failed_{false};

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
    PathPublisher path_pub_;
    PathPublisher keyframe_path_pub_;
    PathPublisher gnss_path_pub_;
    CloudPublisher map_scan_pub_;
    CloudPublisher body_scan_pub_;
    CloudPublisher submap_pub_;
    CloudPublisher saved_map_pub_;
    CloudPublisher loop_target_pub_;
    CloudPublisher loop_source_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr loop_markers_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Sensor group only
    std::shared_ptr<GnssProcess> gnss_;
    bool has_gnss_origin_{false};
    double last_gnss_time_{-1.0};           // [s]
    std::string lidar_frame_;               // of the first message; empty before it
    std::string imu_frame_;
    std::chrono::steady_clock::time_point first_lidar_;     // arrival of the first message
    tf2::BufferCore transforms_;            // /tf_static only: the extrinsic is a calibration
    // until the extrinsic is known
    rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
    rclcpp::TimerBase::SharedPtr extrinsic_timer_;

    // Estimator thread only
    std::ofstream prediction_log_;          // Log/mat_pre.txt
    double first_scan_time_{0.0};           // [s]
    core::state_ikfom state_;               // after the graph correction
    Eigen::Vector3d last_euler_ = Eigen::Vector3d::Zero();      // [deg] before the correction
    nav_msgs::msg::Odometry odometry_;      // of the last scan; its pose also for the path
    nav_msgs::msg::Path path_;
    nav_msgs::msg::Path gnss_path_;
    int num_paths_{0};                      // calls so far
    int num_keyframe_paths_{0};             // of them with a subscriber

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
    rclcpp::Service<srv::SaveMap>::SharedPtr save_map_srv_;
    rclcpp::Service<srv::SavePose>::SharedPtr save_pose_srv_;

    // Its threads use the members above: declared last, destroyed first
    core::EstimatorWorker worker_;
};

}  // namespace ros
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_ROS_LASER_MAPPING_NODE_HPP_
