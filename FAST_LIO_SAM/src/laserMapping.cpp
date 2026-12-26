// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "common_lib.h"
#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/io/map_saver.hpp"
#include "fast_lio_sam/core/mapping/loop_closer.hpp"
#include "fast_lio_sam/core/runtime/estimator.hpp"
#include "fast_lio_sam/ros/lidar_conversion.hpp"
#include "fast_lio_sam/ros/message_conversion.hpp"

#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/crop_box.h>
#include <pcl_conversions/pcl_conversions.h>

// gstam
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>

// gnss
#ifdef FAST_LIO_SAM_GNSS
#include "GNSS_Processing.hpp"
#endif
#include "sensor_msgs/msg/nav_sat_fix.hpp"

// save map
#include "fast_lio_sam/srv/save_map.hpp"
#include "fast_lio_sam/srv/save_pose.hpp"

// save data in kitti format 
#include <sstream>
#include <fstream>
#include <iomanip>

// using namespace gtsam;

#define PUBFRAME_PERIOD (20)

bool pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;

float DET_RANGE = 0.0f;

mutex mtx_buffer;
condition_variable sig_buffer;

string map_file_path, lid_topic, imu_topic;

double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int iterCount = 0, publish_count = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool lidar_pushed, flg_exit = false;
bool scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<double> extrinT(3, 0.0);
vector<double> extrinR(9, 0.0);
deque<double> time_buffer;               // lidar times
deque<PointCloudXYZI::Ptr> lidar_buffer; // lidar (feature) data after feature extraction or interval sampling
deque<fast_lio_sam::core::ImuSample> imu_buffer;

pcl::VoxelGrid<PointType> downSizeFilterMap;  // unused

V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d); // T lidar to imu (imu = r * lidar + t)
M3D Lidar_R_wrt_IMU(Eye3d);  // R lidar to imu (imu = r * lidar + t)

/*** estimator input, and its last state for publishing ***/
MeasureGroup Measures;
state_ikfom state_point;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

typedef fast_lio_sam::core::PosePoint PointTypePose;
int lidar_type = 0; // fast_lio_sam::ros::LidarType
fast_lio_sam::core::LidarPreprocessorParams preprocess_params;
std::unique_ptr<fast_lio_sam::core::LidarPreprocessor> preprocessor;    // created in main()
std::unique_ptr<fast_lio_sam::core::Estimator> estimator;  // created in main(), main thread only

// voxel filter paprams
float odometrySurfLeafSize;
float mappingCornerLeafSize;
float mappingSurfLeafSize;

float z_tollerance;
float rotation_tollerance;

// CPU Params
int numberOfCores = 4;
double mappingProcessInterval;

/*loop clousre*/
int surroundingKeyframeSize;
bool potentialLoopFlag = false;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubHistoryKeyFrames; // publishes the loop history keyframe submap
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubIcpKeyFrames;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubRecentKeyFrames;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubRecentKeyFrame;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCloudRegisteredRaw;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubLoopConstraintEdge;

deque<std_msgs::msg::Float64MultiArray> loopInfoVec;

// map cloud built from nearby keyframes, its kdtree, used to find neighbours for scan-to-map
pcl::KdTreeFLANN<PointType>::Ptr kdtreeCornerFromMap(new pcl::KdTreeFLANN<PointType>());
pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurfFromMap(new pcl::KdTreeFLANN<PointType>());

pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurroundingKeyPoses(new pcl::KdTreeFLANN<PointType>());

// downsampling
pcl::VoxelGrid<PointType> downSizeFilterCorner;
// pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterSurroundingKeyPoses; // for surrounding key poses of scan-to-map optimization

std::mutex mtxLoopInfo;

// Surrounding map
float surroundingKeyframeDensity;
float surroundingKeyframeSearchRadius;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudSurround;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubOptimizedGlobalMap ;           // publishes the final optimised map

// gnss
double last_timestamp_gnss = -1.0 ;
geometry_msgs::msg::PoseStamped msg_gnss_pose;
string gnss_topic ;
bool useImuHeadingInitialization;   
bool useGpsElevation;             // whether to use GPS elevation in the optimisation

M3D Gnss_R_wrt_Lidar(Eye3d) ;         // gnss to imu extrinsic
V3D Gnss_T_wrt_Lidar(Zero3d);
bool gnss_inited = false ;                        // whether gnss initialisation is done
#ifdef FAST_LIO_SAM_GNSS
shared_ptr<GnssProcess> p_gnss(new GnssProcess());
GnssProcess gnss_data;
#endif
rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubGnssPath ;
nav_msgs::msg::Path gps_path ;
vector<double>       extrinT_Gnss2Lidar(3, 0.0);
vector<double>       extrinR_Gnss2Lidar(9, 0.0);

// saveMap
rclcpp::Service<fast_lio_sam::srv::SaveMap>::SharedPtr srvSaveMap;
rclcpp::Service<fast_lio_sam::srv::SavePose>::SharedPtr srvSavePose;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
const rclcpp::Logger kLogger = rclcpp::get_logger("laserMapping");
rclcpp::Clock warn_clock(RCL_STEADY_TIME);      // for warnings that can repeat with every message
constexpr int kWarnPeriodMs{5000};              // [ms]
using fast_lio_sam::ros::SecToStamp;
using fast_lio_sam::ros::StampToSec;
bool savePCD;               // whether to save the map
string savePCDDirectory;    // save path


/**
 * Path through all keyframes at their current poses
 */
nav_msgs::msg::Path keyframePath()
{
    nav_msgs::msg::Path keyframe_path;
    for (const PointTypePose &pose : estimator->KeyframePoses())
    {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header.stamp = SecToStamp(pose.time);
        pose_stamped.header.frame_id = "camera_init";
        pose_stamped.pose.position.x = pose.x;
        pose_stamped.pose.position.y = pose.y;
        pose_stamped.pose.position.z = pose.z;
        tf2::Quaternion q;
        q.setRPY(pose.roll, pose.pitch, pose.yaw);
        pose_stamped.pose.orientation.x = q.x();
        pose_stamped.pose.orientation.y = q.y();
        pose_stamped.pose.orientation.z = q.z();
        pose_stamped.pose.orientation.w = q.w();
        keyframe_path.poses.push_back(pose_stamped);
    }
    return keyframe_path;
}

/**
 * Publish thisCloud and return it as a msg
 */
sensor_msgs::msg::PointCloud2 publishCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &thisPub,
    pcl::PointCloud<PointType>::ConstPtr thisCloud,
    builtin_interfaces::msg::Time thisStamp, std::string thisFrame)
{
    sensor_msgs::msg::PointCloud2 tempCloud;
    pcl::toROSMsg(*thisCloud, tempCloud);
    tempCloud.header.stamp = thisStamp;
    tempCloud.header.frame_id = thisFrame;
    if (thisPub->get_subscription_count() != 0)
        thisPub->publish(tempCloud);
    return tempCloud;
}

/**
 * Show the loops found so far in rviz; they enter the graph with the next keyframe,
 * or before saving (Estimator::TakeSnapshot)
 */
void visualizeLoopClosure(const fast_lio_sam::core::LoopPass &pass)
{
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(pass.scan_time); // timestamp
    string odometryFrame = "camera_init";

    if (pass.loops.empty())
        return;

    visualization_msgs::msg::MarkerArray markerArray;
    // loop vertices
    visualization_msgs::msg::Marker markerNode;
    markerNode.header.frame_id = odometryFrame;
    markerNode.header.stamp = timeLaserInfoStamp;
    markerNode.action = visualization_msgs::msg::Marker::ADD;
    markerNode.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    markerNode.ns = "loop_nodes";
    markerNode.id = 0;
    markerNode.pose.orientation.w = 1;
    markerNode.scale.x = 0.3;
    markerNode.scale.y = 0.3;
    markerNode.scale.z = 0.3;
    markerNode.color.r = 0;
    markerNode.color.g = 0.8;
    markerNode.color.b = 1;
    markerNode.color.a = 1;
    // loop edges
    visualization_msgs::msg::Marker markerEdge;
    markerEdge.header.frame_id = odometryFrame;
    markerEdge.header.stamp = timeLaserInfoStamp;
    markerEdge.action = visualization_msgs::msg::Marker::ADD;
    markerEdge.type = visualization_msgs::msg::Marker::LINE_LIST;
    markerEdge.ns = "loop_edges";
    markerEdge.id = 1;
    markerEdge.pose.orientation.w = 1;
    markerEdge.scale.x = 0.1;
    markerEdge.color.r = 0.9;
    markerEdge.color.g = 0.9;
    markerEdge.color.b = 0;
    markerEdge.color.a = 1;

    // iterate over the loops
    const fast_lio_sam::core::PoseCloud &poses = pass.keyframes.poses;
    for (const auto &[key_cur, key_pre] : pass.loops)
    {
        geometry_msgs::msg::Point p;
        p.x = poses[key_cur].x;
        p.y = poses[key_cur].y;
        p.z = poses[key_cur].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
        p.x = poses[key_pre].x;
        p.y = poses[key_pre].y;
        p.z = poses[key_pre].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
    }

    markerArray.markers.push_back(markerNode);
    markerArray.markers.push_back(markerEdge);
    pubLoopConstraintEdge->publish(markerArray);
}

// Called by the loop closer on the thread that runs the pass: log, loop clouds, and loop edges.
// Uses only the pass and publishers, never the estimator.
void onLoopEvent(const fast_lio_sam::core::LoopEvent event, const fast_lio_sam::core::LoopPass &pass)
{
    if (event == fast_lio_sam::core::LoopEvent::kCandidate)
    {
        RCLCPP_INFO(kLogger, "Find loop clousre frame ");
        return;
    }
    if (event == fast_lio_sam::core::LoopEvent::kPassDone)
    {
        visualizeLoopClosure(pass);
        return;
    }

    // ICP is done
    const builtin_interfaces::msg::Time stamp = SecToStamp(pass.scan_time);
    if (pubHistoryKeyFrames->get_subscription_count() != 0)
    {
        publishCloud(pubHistoryKeyFrames, pass.target, stamp, "camera_init");
    }
    if (!pass.matched)
    {
        return;
    }
    std::cout << "icp  success  " << std::endl;
    if (pubIcpKeyFrames->get_subscription_count() != 0)
    {
        pcl::PointCloud<PointType>::Ptr closed_cloud(new pcl::PointCloud<PointType>());
        pcl::transformPointCloud(*pass.source, *closed_cloud, pass.correction);
        publishCloud(pubIcpKeyFrames, closed_cloud, stamp, "camera_init");
    }
    if (!IsValid(pass.loop))
    {
        RCLCPP_WARN_THROTTLE(kLogger, warn_clock, kWarnPeriodMs,
                             "Loop %d-%d refused: ICP fitness %g or relative pose invalid",
                             pass.loop.from, pass.loop.to, pass.loop.var);
        return;
    }
    std::cout << "loopNoiseQueue   =   " << pass.loop.var << std::endl;
}

// Log what the back end did
void logGraphUpdate(const fast_lio_sam::core::GraphUpdate &update)
{
    for (int i = 0; i < update.positions_refused; i++)
    {
        RCLCPP_WARN(kLogger, "GPS measurement refused: invalid position or variance");
    }
    if (update.position_added)
    {
        RCLCPP_INFO(kLogger, "GPS Factor Added");
    }
    for (const fast_lio_sam::core::LoopConstraint &loop : update.refused_loops)
    {
        RCLCPP_ERROR(kLogger, "Loop %d-%d refused by the pose graph", loop.from, loop.to);
    }
    if (update.rebuild)
    {
        std::cout << "subMapKeyFramesDS sizes = " << update.rebuild->submap_pts << std::endl;
        RCLCPP_INFO(kLogger, "Reconstructed ikdtree ");
        std::cout << "featsFromMapNum = " << update.rebuild->map_pts << std::endl;
    }
    if (update.corrected)
    {
        RCLCPP_INFO(kLogger, "ISMA2 Update");
    }
}

// Log what happened to a scan
void logScan(const fast_lio_sam::core::ScanOutput &scan)
{
    using fast_lio_sam::core::ScanStatus;
    if (scan.imu_initialized)
    {
        RCLCPP_INFO(kLogger, "IMU Initial Done");
        ofstream(DEBUG_FILE_DIR("imu.txt"), ios::out);  // empty file, kept until parameter cleanup
    }
    if (scan.status == ScanStatus::kNoImu)
    {
        RCLCPP_WARN(kLogger, "LiDAR scan %.6f: no new IMU samples, scan skipped",
                    Measures.lidar_beg_time);
    }
    if (scan.status == ScanStatus::kNoPoints || scan.status == ScanStatus::kSkipped)
    {
        RCLCPP_WARN(kLogger, "No point, skip this scan!\n");
    }
    if (scan.status == ScanStatus::kUpdated && scan.num_matches == 0)
    {
        RCLCPP_WARN(kLogger, "No Effective Points! \n");
    }
    logGraphUpdate(scan.graph);
}

void SigHandle(int sig)
{
    flg_exit = true;
    RCLCPP_WARN(kLogger, "catch sig %d", sig);
    sig_buffer.notify_all();
}

void pointBodyToWorld_ikfom(PointType const *const pi, PointType *const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

// transform a local point into the world frame using the current body (lidar) state
void RGBpointBodyToWorld(PointType const *const pi, PointType *const po)        //  lidar2world
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void test_RGBpointBodyToWorld(PointType const *const pi, PointType *const po,Eigen::Vector3d pos, Eigen::Matrix3d rotation)        //  lidar2world
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(rotation * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const *const pi, PointType *const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I * p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
    mtx_buffer.lock();
    if (StampToSec(msg->header.stamp) < last_timestamp_lidar)
    {
        RCLCPP_ERROR(kLogger, "lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
    fast_lio_sam::ros::PreprocessScan(*msg, lidar_type, *preprocessor, *ptr);
    const size_t raw_points = static_cast<size_t>(msg->width) * msg->height;
    if (raw_points == 0)
    {
        RCLCPP_WARN(kLogger, "LiDAR scan %.6f: the message has no points",
                    StampToSec(msg->header.stamp));
    }
    else if (ptr->empty())
    {
        RCLCPP_WARN(kLogger, "LiDAR scan %.6f: all %zu points were filtered out",
                    StampToSec(msg->header.stamp), raw_points);
    }
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(StampToSec(msg->header.stamp));
    last_timestamp_lidar = StampToSec(msg->header.stamp);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool timediff_set_flg = false; // whether time compensation has already been applied
void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in)
{
    publish_count++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    fast_lio_sam::core::ImuSample sample = fast_lio_sam::ros::ToImuSample(*msg_in);

    // lidar and imu time difference too large and time sync on: correct the incoming imu time
    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        // corrected imu time = time difference + original time
        sample.time =
            StampToSec(SecToStamp(timediff_lidar_wrt_imu + sample.time));
    }

    double timestamp = sample.time;

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        RCLCPP_WARN(kLogger, "imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp; // update imu time

    imu_buffer.push_back(sample);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

#ifdef FAST_LIO_SAM_GNSS
void gnss_cbk(const sensor_msgs::msg::NavSatFix::ConstSharedPtr& msg_in)
{
    // an invalid message is refused before it can set the origin, the buffer or the path
    const bool has_altitude = std::isfinite(msg_in->altitude);
    if (msg_in->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
        !std::isfinite(msg_in->latitude) || std::abs(msg_in->latitude) > 90.0 ||
        !std::isfinite(msg_in->longitude) || (useGpsElevation && !has_altitude))
    {
        RCLCPP_WARN_THROTTLE(kLogger, warn_clock, kWarnPeriodMs,
                             "GNSS message refused: no fix or invalid coordinates");
        return;
    }

    double timestamp = StampToSec(msg_in->header.stamp);
    mtx_buffer.lock();

    // no time correction
    if (timestamp < last_timestamp_gnss)
    {
        RCLCPP_WARN(kLogger, "gnss loop back, clear buffer");   // cleared by the estimator
    }

    last_timestamp_gnss = timestamp;

    // convert ROS NavSatFix to GeographicLib compatible GNSS message:
    gnss_data.time = StampToSec(msg_in->header.stamp);
    gnss_data.status = msg_in->status.status;
    gnss_data.service = msg_in->status.service;
    gnss_data.pose_cov[0] = msg_in->position_covariance[0];
    gnss_data.pose_cov[1] = msg_in->position_covariance[4];
    gnss_data.pose_cov[2] = msg_in->position_covariance[8];

    mtx_buffer.unlock();

    // without an altitude: the one of the origin, 0 m if the origin had none
    const double altitude = has_altitude ? msg_in->altitude : gnss_data.origin_altitude;
    if(!gnss_inited){           // initial position
        gnss_data.InitOriginPosition(msg_in->latitude, msg_in->longitude, altitude) ;
        gnss_inited = true ;
    }else{                               // initialisation done
        gnss_data.UpdateXYZ(msg_in->latitude, msg_in->longitude, altitude) ;             // WGS84 -> ENU ??? debugging suggests it is actually NED (north east down)

        Eigen::Matrix4d gnss_pose = Eigen::Matrix4d::Identity();
        gnss_pose(0,3) = gnss_data.local_N ;                 // north
        gnss_pose(1,3) = gnss_data.local_E ;                 // east
        gnss_pose(2,3) = -gnss_data.local_U ;                 // down

        Eigen::Isometry3d gnss_to_lidar(Gnss_R_wrt_Lidar) ;
        gnss_to_lidar.pretranslate(Gnss_T_wrt_Lidar);
        gnss_pose  =  gnss_to_lidar  *  gnss_pose ;                    // gnss into the lidar frame (the current Gnss_T_wrt_Lidar is only a rough initial value)

        fast_lio_sam::core::GnssMeasurement measurement;
        measurement.time = StampToSec(SecToStamp(gnss_data.time));
        measurement.pos = gnss_pose.block<3, 1>(0, 3);  // north, east, down
        measurement.vars = V3D(gnss_data.pose_cov[0], gnss_data.pose_cov[1], gnss_data.pose_cov[2]);
        estimator->AddGnss(measurement);

        // visial gnss path in rviz:
        msg_gnss_pose.header.frame_id = "camera_init";
        msg_gnss_pose.header.stamp = SecToStamp(gnss_data.time);

        msg_gnss_pose.pose.position.x = gnss_pose(0,3) ;  
        msg_gnss_pose.pose.position.y = gnss_pose(1,3) ;
        msg_gnss_pose.pose.position.z = gnss_pose(2,3) ;

        gps_path.poses.push_back(msg_gnss_pose);
    }


}
#endif

double lidar_mean_scantime = 0.0;
int scan_num = 0;
bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty())
    {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();         // lidar pointer to the oldest lidar data
        meas.lidar_beg_time = time_buffer.front(); // record the earliest time

        // update the end time
        if (meas.lidar->points.size() <= 1) // time too little: too short, not enough points
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime; // lidar end time = start time + scan time
            RCLCPP_WARN(kLogger, "Too few input point cloud!\n");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime) // last point's time is less than half the scan time
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime; // lidar end time = start time + scan time
        }
        else
        {
            scan_num++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000); // end time = start time + last point's (relative) time
            // update the running mean scan time per lidar frame
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;

        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front().time; // oldest IMU time
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time)) // record imu data with time before the current lidar frame's end time
    {
        imu_time = imu_buffer.front().time;
        if (imu_time > lidar_end_time)
            break;
        meas.imu.push_back(imu_buffer.front()); // record the imu data within the current lidar frame into meas.imu
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFull)         // convert the dense cloud from imu to world
{
    if (scan_pub_en)
    {
        const PointCloudXYZI *laserCloudFullRes = dense_pub_en ? &estimator->deskewed()
                                                               : &estimator->downsampled();
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(
            new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i],
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = SecToStamp(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = estimator->deskewed().points.size();
        PointCloudXYZI::Ptr laserCloudWorld(
            new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&estimator->deskewed().points[i],
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0 && scan_wait_num >= pcd_save_interval)
        {
            pcd_index++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFull_body)          // publish the cloud in the body (imu) frame
{
    int size = estimator->deskewed().points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&estimator->deskewed().points[i],
                               &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = SecToStamp(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

template <typename T>
void set_posestamp(T &out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr &pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = SecToStamp(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    pubOdomAftMapped->publish(odomAftMapped);
    const auto &P = estimator->covariance();
    for (int i = 0; i < 6; i++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i * 6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i * 6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i * 6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i * 6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i * 6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i * 6 + 5] = P(k, 2);
    }

    tf2::Transform transform;
    tf2::Quaternion q;
    transform.setOrigin(tf2::Vector3(odomAftMapped.pose.pose.position.x,
                                    odomAftMapped.pose.pose.position.y,
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation(q);
    geometry_msgs::msg::TransformStamped transform_stamped;
    transform_stamped.header.stamp = odomAftMapped.header.stamp;
    transform_stamped.header.frame_id = "camera_init";
    transform_stamped.child_frame_id = "body";
    transform_stamped.transform = tf2::toMsg(transform);
    tf_broadcaster->sendTransform(transform_stamped);
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = SecToStamp(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0)
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void publish_path_update(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(lidar_end_time); // timestamp
    string odometryFrame = "camera_init";
    if (pubPath->get_subscription_count() != 0)
    {
        /*** if path is too large, the rvis will crash ***/
        static int kkk = 0;
        kkk++;
        if (kkk % 10 == 0)
        {
            nav_msgs::msg::Path keyframe_path = keyframePath();
            keyframe_path.header.stamp = timeLaserInfoStamp;
            keyframe_path.header.frame_id = odometryFrame;
            pubPath->publish(keyframe_path);
        }
    }
}

// publish the gnss trajectory
void publish_gnss_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    gps_path.header.stamp = SecToStamp(lidar_end_time);
    gps_path.header.frame_id = "camera_init";

    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        pubPath->publish(gps_path);
    }
}

// $HOME + destination, or $HOME + savePCDDirectory; throws std::invalid_argument without HOME
string saveDir(const string &destination) {
    const char *home = std::getenv("HOME");
    if (home == nullptr)
    {
        throw std::invalid_argument("HOME is not set");
    }
    return home + (destination.empty() ? savePCDDirectory : destination);
}

/**
 * Insert the loops that wait for a keyframe, then copy everything a save needs
 */
fast_lio_sam::core::MapSnapshot takeSnapshot()
{
    fast_lio_sam::core::GraphUpdate flushed;
    const fast_lio_sam::core::MapSnapshot snapshot = estimator->TakeSnapshot(flushed);
    logGraphUpdate(flushed);
    return snapshot;
}

/**
 * Save the trajectories; false, with the reason in the log, if that fails
 */
bool savePoseService(const fast_lio_sam::srv::SavePose::Request &req)
{
    string dir;
    try     // before the flush: a refused request changes nothing
    {
        dir = saveDir(req.destination);
    }
    catch (const std::invalid_argument &error)
    {
        RCLCPP_ERROR(kLogger, "Poses not saved: %s", error.what());
        return false;
    }
    const fast_lio_sam::core::MapSnapshot snapshot = takeSnapshot();
    cout << "****************************************************" << endl;
    cout << "Saving poses to pose file ..." << endl;
    cout << "Save destination: " << dir << endl;
    try
    {
        fast_lio_sam::core::SavePoses(dir, snapshot);
    }
    catch (const std::exception &error)
    {
        RCLCPP_ERROR(kLogger, "Poses not saved: %s", error.what());
        return false;
    }
    cout << "Sucess global optimized  poses to pose files ..." << endl;
    cout << "Sucess unoptimized  poses to pose files ..." << endl;
    cout << "Sucess gnss  poses to pose files ..." << endl;
    return true;
}

/**
 * Save the keyframes and the map and publish the filtered map;
 * false, with the reason in the log, if that fails
 */
bool saveMapService(const fast_lio_sam::srv::SaveMap::Request &req)
{
    fast_lio_sam::core::MapSaveParams params;
    params.res = req.resolution;
    params.voxel_size = mappingSurfLeafSize;
    params.num_threads = numberOfCores;
    string dir;
    try     // before the flush: a refused request changes nothing
    {
        dir = saveDir(req.destination);
        fast_lio_sam::core::SelectVoxelSize(params);
    }
    catch (const std::invalid_argument &error)
    {
        RCLCPP_ERROR(kLogger, "Map not saved: %s", error.what());
        return false;
    }
    const fast_lio_sam::core::MapSnapshot snapshot = takeSnapshot();
    cout << "****************************************************" << endl;
    cout << "Saving map to pcd files ..." << endl;
    cout << "Save destination: " << dir << endl;
    if (params.res != 0)
    {
        cout << "Save resolution: " << params.res << endl;
    }
    pcl::PointCloud<PointType>::Ptr filtered;
    try
    {
        filtered = fast_lio_sam::core::SaveMap(dir, snapshot, params);
    }
    catch (const std::exception &error)
    {
        RCLCPP_ERROR(kLogger, "Map not saved: %s", error.what());
        return false;
    }
    cout << "****************************************************" << endl;
    cout << "Saving map to pcd files completed\n" << endl;
    publishCloud(pubOptimizedGlobalMap, filtered, SecToStamp(lidar_end_time), "camera_init");
    return true;
}

/**
 * Publish the feature cloud of the local keyframe map
 */
void publishGlobalMap()
{
    /*** if path is too large, the rvis will crash ***/
    if (pubLaserCloudSurround->get_subscription_count() == 0)
        return;
    publishCloud(pubLaserCloudSurround, estimator->Submap(),
                 SecToStamp(lidar_end_time), "camera_init");
}

// declares a ROS 2 parameter and reads it into value, as nh.param() did
template <typename T>
void GetParam(const rclcpp::Node::SharedPtr &node, const std::string &name, T &value, const T &default_value)
{
    value = node->declare_parameter<T>(name, default_value);
}

constexpr double kRotationTolerance = 1e-3; // [-] max |R^T R - I| entry and |det R - 1|

// extrinsic (translation, rotation) from parameter vectors; false (with an error) if sizes or values are invalid
bool ExtrinsicFromParams(const std::string &name_t, const std::string &name_r,
                         const vector<double> &transl, const vector<double> &rot, V3D &T, M3D &R)
{
    if (transl.size() != 3 || rot.size() != 9)
    {
        RCLCPP_FATAL(kLogger, "%s needs 3 values and %s 9, got %zu and %zu",
                     name_t.c_str(), name_r.c_str(), transl.size(), rot.size());
        return false;
    }
    T << VEC_FROM_ARRAY(transl);
    R << MAT_FROM_ARRAY(rot);
    if (!T.allFinite() || !R.allFinite())
    {
        RCLCPP_FATAL(kLogger, "%s or %s has non-finite values", name_t.c_str(), name_r.c_str());
        return false;
    }
    const double orthogonality_error = (R.transpose() * R - M3D::Identity()).cwiseAbs().maxCoeff();
    const double determinant_error = std::abs(R.determinant() - 1.0);
    if (orthogonality_error > kRotationTolerance || determinant_error > kRotationTolerance)
    {
        RCLCPP_FATAL(kLogger, "%s is not a rotation: |R^T R - I| = %g, |det R - 1| = %g (tolerance %g)",
                     name_r.c_str(), orthogonality_error, determinant_error, kRotationTolerance);
        return false;
    }
    return true;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("laserMapping");

    GetParam<bool>(node, "publish.path_en", path_en, true);
    GetParam<bool>(node, "publish.scan_publish_en", scan_pub_en, true);
    GetParam<bool>(node, "publish.dense_publish_en", dense_pub_en, true);
    GetParam<bool>(node, "publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
    GetParam<int>(node, "max_iteration", NUM_MAX_ITERATIONS, 4);
    GetParam<string>(node, "map_file_path", map_file_path, "");
    GetParam<string>(node, "common.lid_topic", lid_topic, "/livox/lidar");
    GetParam<string>(node, "common.imu_topic", imu_topic, "/livox/imu");
    GetParam<bool>(node, "common.time_sync_en", time_sync_en, false);
    GetParam<double>(node, "filter_size_corner", filter_size_corner_min, 0.5);
    GetParam<double>(node, "filter_size_surf", filter_size_surf_min, 0.5);
    GetParam<double>(node, "filter_size_map", filter_size_map_min, 0.5);
    const fast_lio_sam::core::LocalMapParams map_defaults;
    GetParam<double>(node, "cube_side_length", cube_len, map_defaults.cube_side);
    GetParam<float>(node, "mapping.det_range", DET_RANGE, map_defaults.det_range);
    GetParam<double>(node, "mapping.fov_degree", fov_deg, 180);
    GetParam<double>(node, "mapping.gyr_cov", gyr_cov, 0.1);
    GetParam<double>(node, "mapping.acc_cov", acc_cov, 0.1);
    GetParam<double>(node, "mapping.b_gyr_cov", b_gyr_cov, 0.0001);
    GetParam<double>(node, "mapping.b_acc_cov", b_acc_cov, 0.0001);
    GetParam<double>(node, "preprocess.blind", preprocess_params.blind, 0.01);
    GetParam<int>(node, "preprocess.lidar_type", lidar_type, 1);
    GetParam<int>(node, "preprocess.scan_line", preprocess_params.scan_line, 16);
    GetParam<int>(node, "preprocess.scan_rate", preprocess_params.scan_rate, 10);
    GetParam<int>(node, "point_filter_num", preprocess_params.point_filter_num, 2);
    bool feature_extract_enable = false;
    GetParam<bool>(node, "feature_extract_enable", feature_extract_enable, false);
    bool runtime_pos_log_enable = false;
    GetParam<bool>(node, "runtime_pos_log_enable", runtime_pos_log_enable, false);
    GetParam<bool>(node, "mapping.extrinsic_est_en", extrinsic_est_en, true);
    GetParam<bool>(node, "pcd_save.pcd_save_en", pcd_save_en, false);
    GetParam<int>(node, "pcd_save.interval", pcd_save_interval, -1);
    GetParam<vector<double>>(node, "mapping.extrinsic_T", extrinT, vector<double>());
    GetParam<vector<double>>(node, "mapping.extrinsic_R", extrinR, vector<double>());
    cout << "p_pre->lidar_type " << lidar_type << endl;
    if (feature_extract_enable)
    {
        RCLCPP_FATAL(kLogger, "feature_extract_enable: true is not supported, feature extraction was removed");
        rclcpp::shutdown();
        return 1;
    }
    if (runtime_pos_log_enable)
    {
        RCLCPP_FATAL(kLogger, "runtime_pos_log_enable: true is not supported, the timing log was removed");
        rclcpp::shutdown();
        return 1;
    }
    if (!fast_lio_sam::ros::IsSupportedLidar(lidar_type))
    {
        RCLCPP_FATAL(kLogger, "preprocess.lidar_type %d is not supported "
                     "(2 Velodyne, 3 Ouster, 4 RoboSense)", lidar_type);
        rclcpp::shutdown();
        return 1;
    }
    try
    {
        preprocessor = std::make_unique<fast_lio_sam::core::LidarPreprocessor>(preprocess_params);
    }
    catch (const std::invalid_argument &error)
    {
        RCLCPP_FATAL(kLogger, "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }

    GetParam<float>(node, "odometrySurfLeafSize", odometrySurfLeafSize, 0.2);
    GetParam<float>(node, "mappingCornerLeafSize", mappingCornerLeafSize, 0.2);
    GetParam<float>(node, "mappingSurfLeafSize", mappingSurfLeafSize, 0.2);

    GetParam<float>(node, "z_tollerance", z_tollerance, FLT_MAX);
    GetParam<float>(node, "rotation_tollerance", rotation_tollerance, FLT_MAX);

    GetParam<int>(node, "numberOfCores", numberOfCores, 2);
    GetParam<double>(node, "mappingProcessInterval", mappingProcessInterval, 0.15);

    // save keyframes
    fast_lio_sam::core::EstimatorParams estimator_params;
    estimator_params.num_threads = numberOfCores;
    estimator_params.keep_front_end_poses = path_en;
    GetParam<float>(node, "surroundingkeyframeAddingDistThreshold", estimator_params.keyframe_min_dist, 20.0);
    GetParam<float>(node, "surroundingkeyframeAddingAngleThreshold", estimator_params.keyframe_min_angle, 0.2);
    GetParam<float>(node, "surroundingKeyframeDensity", surroundingKeyframeDensity, 1.0);
    GetParam<float>(node, "surroundingKeyframeSearchRadius", surroundingKeyframeSearchRadius, 50.0);

    // loop clousre
    fast_lio_sam::core::LoopCloserParams &loop_params = estimator_params.loop;
    GetParam<bool>(node, "loopClosureEnableFlag", loop_params.enabled, false);
    GetParam<float>(node, "loopClosureFrequency", loop_params.freq, 1.0);
    GetParam<int>(node, "surroundingKeyframeSize", surroundingKeyframeSize, 50);
    GetParam<float>(node, "historyKeyframeSearchRadius", loop_params.search_radius, 10.0);
    GetParam<float>(node, "historyKeyframeSearchTimeDiff", loop_params.min_time_diff, 30.0);
    GetParam<int>(node, "historyKeyframeSearchNum", loop_params.search_num, 25);
    GetParam<float>(node, "historyKeyframeFitnessScore", loop_params.max_fitness, 0.3);
    loop_params.voxel_size = mappingSurfLeafSize;
    loop_params.num_threads = numberOfCores;
    if (!loop_params.enabled)
    {
        std::cout << "loopClosureEnableFlag   ==  false " << endl;
    }

    // gnss
    GetParam<string>(node, "common.gnss_topic", gnss_topic,"/gps/fix");
    GetParam<vector<double>>(node, "mapping.extrinR_Gnss2Lidar", extrinR_Gnss2Lidar, vector<double>());
    GetParam<vector<double>>(node, "mapping.extrinT_Gnss2Lidar", extrinT_Gnss2Lidar, vector<double>());
    GetParam<bool>(node, "useImuHeadingInitialization", useImuHeadingInitialization, false);
    GetParam<bool>(node, "useGpsElevation", useGpsElevation, false);
    estimator_params.use_gnss_elevation = useGpsElevation;
    GetParam<float>(node, "gpsCovThreshold", estimator_params.max_gnss_var, 2.0);
    GetParam<float>(node, "poseCovThreshold", estimator_params.min_pose_variance, 25.0);


    // Visualization
    GetParam<float>(node, "globalMapVisualizationSearchRadius", estimator_params.submap.radius, 1e3);
    GetParam<float>(node, "globalMapVisualizationPoseDensity", estimator_params.submap.keyframe_spacing, 10.0);
    GetParam<float>(node, "globalMapVisualizationLeafSize", estimator_params.submap.voxel_size, 1.0);

    // reconstruct ikdtree 
    GetParam<bool>(node, "recontructKdTree", estimator_params.rebuild_map, false);

    // savMap
    GetParam<bool>(node, "savePCD", savePCD, false);
    GetParam<std::string>(node, "savePCDDirectory", savePCDDirectory, "/Downloads/LOAM/");

    downSizeFilterCorner.setLeafSize(mappingCornerLeafSize, mappingCornerLeafSize, mappingCornerLeafSize);
    // downSizeFilterSurf.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize, mappingSurfLeafSize);
    downSizeFilterSurroundingKeyPoses.setLeafSize(surroundingKeyframeDensity, surroundingKeyframeDensity, surroundingKeyframeDensity); // for surrounding key poses of scan-to-map optimization

    path.header.stamp = node->now();
    path.header.frame_id = "camera_init";

    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG)*0.5 * PI_M / 180.0);

    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);

    // set the imu-lidar extrinsic, imu parameters etc.
    if (!ExtrinsicFromParams("mapping.extrinsic_T", "mapping.extrinsic_R",
                             extrinT, extrinR, Lidar_T_wrt_IMU, Lidar_R_wrt_IMU))
    {
        rclcpp::shutdown();
        return 1;
    }
    fast_lio_sam::core::ImuProcessorParams &imu_params = estimator_params.imu;
    imu_params.gyr_cov = gyr_cov;
    imu_params.acc_cov = acc_cov;
    imu_params.b_gyr_cov = b_gyr_cov;
    imu_params.b_acc_cov = b_acc_cov;
    imu_params.extrinsic_rot = Lidar_R_wrt_IMU;
    imu_params.extrinsic_trans = Lidar_T_wrt_IMU;

    // set the gnss extrinsic
#ifdef FAST_LIO_SAM_GNSS
    if (!ExtrinsicFromParams("mapping.extrinT_Gnss2Lidar", "mapping.extrinR_Gnss2Lidar",
                             extrinT_Gnss2Lidar, extrinR_Gnss2Lidar, Gnss_T_wrt_Lidar, Gnss_R_wrt_Lidar))
    {
        rclcpp::shutdown();
        return 1;
    }
#endif

    fast_lio_sam::core::LioFrontendParams &frontend_params = estimator_params.frontend;
    frontend_params.max_iters = NUM_MAX_ITERATIONS;
    frontend_params.scan_voxel_size = filter_size_surf_min;
    frontend_params.estimate_extrinsic = extrinsic_est_en;
    frontend_params.map.cube_side = cube_len;
    frontend_params.map.det_range = DET_RANGE;
    frontend_params.map.voxel_size = filter_size_map_min;
    try
    {
        estimator =
            std::make_unique<fast_lio_sam::core::Estimator>(estimator_params, onLoopEvent);
    }
    catch (const std::invalid_argument &error)
    {
        RCLCPP_FATAL(kLogger, "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    /*** debug record ***/
    ofstream fout_pre(DEBUG_FILE_DIR("mat_pre.txt"), ios::out);
    for (const char *name : {"mat_out.txt", "dbg.txt", "pos_log.txt"})
    {
        ofstream(DEBUG_FILE_DIR(name), ios::out);  // empty files, kept until the param cleanup
    }
    if (fout_pre)
        cout << "~~~~" << ROOT_DIR << " file opened" << endl;
    else
        cout << "~~~~" << ROOT_DIR << " doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    auto sub_pcl = node->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, 200000, standard_pcl_cbk);
    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 200000, imu_cbk);
    auto pubLaserCloudFull = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100000);        // dense cloud in the world frame
    auto pubLaserCloudFull_body = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 100000);      // dense cloud in the body frame
    auto pubOdomAftMapped = node->create_publisher<nav_msgs::msg::Odometry>("/Odometry", 100000);
    auto pubPath = node->create_publisher<nav_msgs::msg::Path>("/path", 1e00000);

    auto pubPathUpdate = node->create_publisher<nav_msgs::msg::Path>("fast_lio_sam/path_update", 100000);                   // path after the isam update
    pubGnssPath = node->create_publisher<nav_msgs::msg::Path>("/gnss_path", 100000);
    pubLaserCloudSurround = node->create_publisher<sensor_msgs::msg::PointCloud2>("fast_lio_sam/mapping/keyframe_submap", 1); // publishes the feature cloud of the local keyframe map
    pubOptimizedGlobalMap = node->create_publisher<sensor_msgs::msg::PointCloud2>("fast_lio_sam/mapping/map_global_optimized", 1); // publishes the feature cloud of the local keyframe map

    // loop clousre
    // publishes the local map of the loop match keyframe
    pubHistoryKeyFrames = node->create_publisher<sensor_msgs::msg::PointCloud2>("fast_lio_sam/mapping/icp_loop_closure_history_cloud", 1);
    // publishes the current keyframe's feature cloud after the loop-corrected transform
    pubIcpKeyFrames = node->create_publisher<sensor_msgs::msg::PointCloud2>("fast_lio_sam/mapping/icp_loop_closure_corrected_cloud", 1);
    // publishes the loop edges, drawn in rviz as lines between loop frames
    pubLoopConstraintEdge = node->create_publisher<visualization_msgs::msg::MarkerArray>("/fast_lio_sam/mapping/loop_closure_constraints", 1);

    // gnss
#ifdef FAST_LIO_SAM_GNSS
    auto sub_gnss = node->create_subscription<sensor_msgs::msg::NavSatFix>(gnss_topic, 200000, gnss_cbk);
#endif

    // saveMap: advertises the map save service
    srvSaveMap  = node->create_service<fast_lio_sam::srv::SaveMap>(
        "/save_map", [](const std::shared_ptr<fast_lio_sam::srv::SaveMap::Request> req,
        std::shared_ptr<fast_lio_sam::srv::SaveMap::Response> res) {
            res->success = saveMapService(*req);
        });

    // savePose: advertises the trajectory save service
    srvSavePose  = node->create_service<fast_lio_sam::srv::SavePose>(
        "/save_pose" , [](const std::shared_ptr<fast_lio_sam::srv::SavePose::Request> req,
        std::shared_ptr<fast_lio_sam::srv::SavePose::Response>) {
            savePoseService(*req);      // success stays false, as upstream
        });

    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    // loop detection thread
    estimator->Start();

    //------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    rclcpp::WallRate rate(5000);
    bool status = rclcpp::ok();
    while (status)
    {
        if (flg_exit)
            break;
        executor.spin_some();

        /// in Measure, store the current lidar data and the imu data within its scan time
        if (sync_packages(Measures))
        {
            const fast_lio_sam::core::ScanOutput scan = estimator->ProcessScan(Measures);
            logScan(scan);
            if (scan.status == fast_lio_sam::core::ScanStatus::kFirstScan)
            {
                first_lidar_time = Measures.lidar_beg_time;     // record the first frame's absolute time
            }
            if (scan.status != fast_lio_sam::core::ScanStatus::kUpdated)
            {
                continue;
            }

            // predicted state
            const state_ikfom &predicted = scan.predicted;
            V3D ext_euler = SO3ToEuler(predicted.offset_R_L_I);
            fout_pre << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                     << euler_cur.transpose() << " " << predicted.pos.transpose() << " "
                     << ext_euler.transpose() << " " << predicted.offset_T_L_I.transpose() << " "
                     << predicted.vel.transpose() << " " << predicted.bg.transpose() << " "
                     << predicted.ba.transpose() << " " << predicted.grav << endl;

            // the published orientation is the one before the graph correction
            euler_cur = SO3ToEuler(scan.updated.rot);
            geoQuat.x = scan.updated.rot.coeffs()[0];
            geoQuat.y = scan.updated.rot.coeffs()[1];
            geoQuat.z = scan.updated.rot.coeffs()[2];
            geoQuat.w = scan.updated.rot.coeffs()[3];
            state_point = scan.state;
            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);
            /*** add the feature points to map kdtree ***/
            estimator->AddScanToMap();
            /******* Publish points *******/
            if (path_en){
                publish_path(pubPath);
                publish_gnss_path(pubGnssPath);                        // publish the gnss trajectory
                publish_path_update(pubPathUpdate);             // publish the path after isam2 optimisation
                static int jjj = 0;
                jjj++;
                if (jjj % 100 == 0)
                {
                    publishGlobalMap();             // publish the local feature map
                }
            }
            if (scan_pub_en || pcd_save_en)
                publish_frame_world(pubLaserCloudFull);        // publish the cloud in the world frame
            if (scan_pub_en && scan_body_pub_en)
                publish_frame_body(pubLaserCloudFull_body);         // publish the cloud in the imu frame


        }

        status = rclcpp::ok();
        rate.sleep();
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name << endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_pre.close();

    estimator.reset();    // stops the worker before the publishers it uses are released

    // release the global ROS handles before shutdown (they would outlive main otherwise)
    pubHistoryKeyFrames.reset();
    pubIcpKeyFrames.reset();
    pubRecentKeyFrames.reset();
    pubRecentKeyFrame.reset();
    pubCloudRegisteredRaw.reset();
    pubLoopConstraintEdge.reset();
    pubLaserCloudSurround.reset();
    pubOptimizedGlobalMap.reset();
    pubGnssPath.reset();
    srvSaveMap.reset();
    srvSavePose.reset();
    tf_broadcaster.reset();
    rclcpp::shutdown();

    return 0;
}
