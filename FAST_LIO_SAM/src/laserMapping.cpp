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
#include <atomic>
#include <math.h>
#include <thread>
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
#include "fast_lio_sam/core/estimation/imu_processor.hpp"
#include "fast_lio_sam/core/estimation/lio_frontend.hpp"
#include "fast_lio_sam/core/mapping/keyframe_store.hpp"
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
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/crop_box.h>
#include <pcl_conversions/pcl_conversions.h>

// gstam
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/navigation/GPSFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/ISAM2.h>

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

#define INIT_TIME (0.1)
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
bool lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<double> extrinT(3, 0.0);
vector<double> extrinR(9, 0.0);
deque<double> time_buffer;               // lidar times
deque<PointCloudXYZI::Ptr> lidar_buffer; // lidar (feature) data after feature extraction or interval sampling
deque<fast_lio_sam::core::ImuSample> imu_buffer;

PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());

pcl::VoxelGrid<PointType> downSizeFilterSurf; // used only by saveMapService
pcl::VoxelGrid<PointType> downSizeFilterMap;  // unused

V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d); // T lidar to imu (imu = r * lidar + t)
M3D Lidar_R_wrt_IMU(Eye3d);  // R lidar to imu (imu = r * lidar + t)

/*** EKF inputs and output ***/
MeasureGroup Measures;
state_ikfom state_point;
vect3 pos_lid; // lidar position in the world frame

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

typedef fast_lio_sam::core::PosePoint PointTypePose;
int lidar_type = 0; // fast_lio_sam::ros::LidarType
fast_lio_sam::core::LidarPreprocessorParams preprocess_params;
std::unique_ptr<fast_lio_sam::core::LidarPreprocessor> preprocessor;    // created in main()
std::unique_ptr<fast_lio_sam::core::ImuProcessor> imu_processor;        // created in main()
std::unique_ptr<fast_lio_sam::core::LioFrontend> lio_frontend;          // created in main()

/*back end*/
fast_lio_sam::core::KeyframeStore keyframes;            // written by the main thread only
fast_lio_sam::core::KeyframeSnapshot loop_keyframes;    // of the last loop detection (guarded by loopPassMtx)
pcl::PointCloud<PointTypePose>::Ptr fastlio_unoptimized_cloudKeyPoses6D(new pcl::PointCloud<PointTypePose>()); // fastlio poses before optimisation
pcl::PointCloud<PointTypePose>::Ptr gnss_cloudKeyPoses6D(new pcl::PointCloud<PointTypePose>()); // gnss trajectory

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
std::atomic<bool> startFlag(true);
bool loopClosureEnableFlag;
float loopClosureFrequency; // loop detection frequency
int surroundingKeyframeSize;
float historyKeyframeSearchRadius;   // loop detection kdtree search radius
float historyKeyframeSearchTimeDiff; // time difference threshold between frames
int historyKeyframeSearchNum;        // number of keyframes stitched into the loop submap
float historyKeyframeFitnessScore;   // icp matching threshold
bool potentialLoopFlag = false;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubHistoryKeyFrames; // publishes the loop history keyframe submap
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubIcpKeyFrames;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubRecentKeyFrames;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubRecentKeyFrame;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubCloudRegisteredRaw;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pubLoopConstraintEdge;

bool aLoopIsClosed = false;
map<int, int> loopIndexContainer; // from new to old
vector<pair<int, int>> loopIndexQueue;
vector<gtsam::Pose3> loopPoseQueue;
vector<gtsam::noiseModel::Diagonal::shared_ptr> loopNoiseQueue;
deque<std_msgs::msg::Float64MultiArray> loopInfoVec;
double shared_lidar_end_time = 0.0;  // [s] latest synchronized scan end time, updated every scan (guarded by mtx)
double copy_lidar_end_time = 0.0;    // [s] value taken together with loop_keyframes

nav_msgs::msg::Path globalPath;

// map cloud built from nearby keyframes, its kdtree, used to find neighbours for scan-to-map
pcl::KdTreeFLANN<PointType>::Ptr kdtreeCornerFromMap(new pcl::KdTreeFLANN<PointType>());
pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurfFromMap(new pcl::KdTreeFLANN<PointType>());

pcl::KdTreeFLANN<PointType>::Ptr kdtreeSurroundingKeyPoses(new pcl::KdTreeFLANN<PointType>());
pcl::KdTreeFLANN<PointType>::Ptr kdtreeHistoryKeyPoses(new pcl::KdTreeFLANN<PointType>());

// downsampling
pcl::VoxelGrid<PointType> downSizeFilterCorner;
// pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterICP;
pcl::VoxelGrid<PointType> downSizeFilterSurroundingKeyPoses; // for surrounding key poses of scan-to-map optimization

float transformTobeMapped[6]; // current frame pose (world frame)

std::mutex mtx;
std::mutex mtxLoopInfo;
std::mutex loopPassMtx;  // one loop-detection pass at a time: loop thread or save flush

// Surrounding map
float surroundingkeyframeAddingDistThreshold;  // distance threshold for a new keyframe
float surroundingkeyframeAddingAngleThreshold; // angle threshold for a new keyframe
float surroundingKeyframeDensity;
float surroundingKeyframeSearchRadius;

// gtsam
gtsam::NonlinearFactorGraph gtSAMgraph;
gtsam::Values initialEstimate;
gtsam::Values optimizedEstimate;
gtsam::ISAM2 *isam;
gtsam::Values isamCurrentEstimate;
Eigen::MatrixXd poseCovariance;

rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudSurround;
rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubOptimizedGlobalMap ;           // publishes the final optimised map

bool    recontructKdTree = false;
int updateKdtreeCount = 0 ;        // update once every 100 times

// gnss
double last_timestamp_gnss = -1.0 ;
deque<nav_msgs::msg::Odometry> gnss_buffer;
geometry_msgs::msg::PoseStamped msg_gnss_pose;
string gnss_topic ;
bool useImuHeadingInitialization;   
bool useGpsElevation;             // whether to use GPS elevation in the optimisation
float gpsCovThreshold;          // covariance threshold for GPS heading and height difference
float poseCovThreshold;       // pose covariance threshold, from isam2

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


// global map visualization radius
float globalMapVisualizationSearchRadius;
float globalMapVisualizationPoseDensity;
float globalMapVisualizationLeafSize;

// saveMap
rclcpp::Service<fast_lio_sam::srv::SaveMap>::SharedPtr srvSaveMap;
rclcpp::Service<fast_lio_sam::srv::SavePose>::SharedPtr srvSavePose;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;
const rclcpp::Logger kLogger = rclcpp::get_logger("laserMapping");
using fast_lio_sam::ros::SecToStamp;
using fast_lio_sam::ros::StampToSec;
bool savePCD;               // whether to save the map
string savePCDDirectory;    // save path


/**
 * Update the odometry path
 */
void updatePath(const PointTypePose &pose_in)
{
    string odometryFrame = "camera_init";
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header.stamp = SecToStamp(pose_in.time);

    pose_stamped.header.frame_id = odometryFrame;
    pose_stamped.pose.position.x =  pose_in.x;
    pose_stamped.pose.position.y = pose_in.y;
    pose_stamped.pose.position.z =  pose_in.z;
    tf2::Quaternion q;
    q.setRPY(pose_in.roll, pose_in.pitch, pose_in.yaw);
    pose_stamped.pose.orientation.x = q.x();
    pose_stamped.pose.orientation.y = q.y();
    pose_stamped.pose.orientation.z = q.z();
    pose_stamped.pose.orientation.w = q.w();

    globalPath.poses.push_back(pose_stamped);
}

/**
 * Pose format conversion
 */
gtsam::Pose3 pclPointTogtsamPose3(PointTypePose thisPoint)
{
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(double(thisPoint.roll), double(thisPoint.pitch), double(thisPoint.yaw)),
                        gtsam::Point3(double(thisPoint.x), double(thisPoint.y), double(thisPoint.z)));
}

/**
 * Pose format conversion
 */
gtsam::Pose3 trans2gtsamPose(float transformIn[])
{
    return gtsam::Pose3(gtsam::Rot3::RzRyRx(transformIn[0], transformIn[1], transformIn[2]),
                        gtsam::Point3(transformIn[3], transformIn[4], transformIn[5]));
}

/**
 * Pose transform in Eigen format
 */
Eigen::Affine3f pclPointToAffine3f(PointTypePose thisPoint)
{
    return pcl::getTransformation(thisPoint.x, thisPoint.y, thisPoint.z, thisPoint.roll, thisPoint.pitch, thisPoint.yaw);
}

/**
 * Pose format conversion
 */
PointTypePose trans2PointTypePose(float transformIn[])
{
    PointTypePose thisPose6D;
    thisPose6D.x = transformIn[3];
    thisPose6D.y = transformIn[4];
    thisPose6D.z = transformIn[5];
    thisPose6D.roll = transformIn[0];
    thisPose6D.pitch = transformIn[1];
    thisPose6D.yaw = transformIn[2];
    return thisPose6D;
}

/**
 * Publish thisCloud and return it as a msg
 */
sensor_msgs::msg::PointCloud2 publishCloud(
    const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &thisPub,
    pcl::PointCloud<PointType>::Ptr thisCloud,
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
 * Distance from a point to the origin
 */
float pointDistance(PointType p)
{
    return sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
}

/**
 * Distance between two points
 */
float pointDistance(PointType p1, PointType p2)
{
    return sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z));
}

/**
 * Initialisation
 */
void allocateMemory()
{
    kdtreeSurroundingKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());
    kdtreeHistoryKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());

    kdtreeCornerFromMap.reset(new pcl::KdTreeFLANN<PointType>());
    kdtreeSurfFromMap.reset(new pcl::KdTreeFLANN<PointType>());

    for (int i = 0; i < 6; ++i)
    {
        transformTobeMapped[i] = 0;
    }
}

//  eulerAngle 2 Quaterniond
Eigen::Quaterniond  EulerToQuat(float roll_, float pitch_, float yaw_)
{
    Eigen::Quaterniond q ;            // quaternions q and -q are equal
    Eigen::AngleAxisd roll(double(roll_), Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd pitch(double(pitch_), Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd yaw(double(yaw_), Eigen::Vector3d::UnitZ());
    q = yaw * pitch * roll ;
    q.normalize();
    return q ;
}

// copy the updated pose into transformTobeMapped
void getCurPose(state_ikfom cur_state)
{
    // Euler angles have no group property, so converting from SO3 or from a plain rotation matrix gives the same result
    Eigen::Vector3d eulerAngle = cur_state.rot.matrix().eulerAngles(2,1,0);        // yaw pitch roll, unit: rad
    // V3D eulerAngle  =  SO3ToEuler(cur_state.rot)/57.3 ;     // fastlio's own roll pitch yaw, unit: deg, rotation order zyx

    // transformTobeMapped[0] = eulerAngle(0);                // roll; with SO3ToEuler the order is rpy
    // transformTobeMapped[1] = eulerAngle(1);                //  pitch
    // transformTobeMapped[2] = eulerAngle(2);                //  yaw
    
    transformTobeMapped[0] = eulerAngle(2);                // roll; with eulerAngles(2,1,0) the order is ypr
    transformTobeMapped[1] = eulerAngle(1);                //  pitch
    transformTobeMapped[2] = eulerAngle(0);                //  yaw
    transformTobeMapped[3] = cur_state.pos(0);          //  x
    transformTobeMapped[4] = cur_state.pos(1);          //   y
    transformTobeMapped[5] = cur_state.pos(2);          // z
}

/**
 * Show loop edges in rviz
 */
void visualizeLoopClosure()
{
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(copy_lidar_end_time); // timestamp
    string odometryFrame = "camera_init";

    if (loopIndexContainer.empty())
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
    for (auto it = loopIndexContainer.begin(); it != loopIndexContainer.end(); ++it)
    {
        int key_cur = it->first;
        int key_pre = it->second;
        geometry_msgs::msg::Point p;
        p.x = loop_keyframes.poses[key_cur].x;
        p.y = loop_keyframes.poses[key_cur].y;
        p.z = loop_keyframes.poses[key_cur].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
        p.x = loop_keyframes.poses[key_pre].x;
        p.y = loop_keyframes.poses[key_pre].y;
        p.z = loop_keyframes.poses[key_pre].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
    }

    markerArray.markers.push_back(markerNode);
    markerArray.markers.push_back(markerEdge);
    pubLoopConstraintEdge->publish(markerArray);
}

/**
 * Add the lidar odometry factor
 */
void addOdomFactor()
{
    if (keyframes.empty())
    {
        // first frame: initialise with a prior factor
        gtsam::noiseModel::Diagonal::shared_ptr priorNoise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) <<1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12).finished()); // rad*rad, meter*meter   // indoor 1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12    //  1e-2, 1e-2, M_PI*M_PI, 1e8, 1e8, 1e8
        gtSAMgraph.add(gtsam::PriorFactor<gtsam::Pose3>(0, trans2gtsamPose(transformTobeMapped), priorNoise));
        // set the initial value of the variable node
        initialEstimate.insert(0, trans2gtsamPose(transformTobeMapped));
    }
    else
    {
        // add the lidar odometry factor
        gtsam::noiseModel::Diagonal::shared_ptr odometryNoise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4).finished());
        gtsam::Pose3 poseFrom = pclPointTogtsamPose3(keyframes.last()); /// pre
        gtsam::Pose3 poseTo = trans2gtsamPose(transformTobeMapped);                   // cur
        // arguments: previous frame id, current frame id, relative pose between them (as the measurement), noise covariance
        gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(keyframes.size() - 1, keyframes.size(), poseFrom.between(poseTo), odometryNoise));
        // set the initial value of the variable node
        initialEstimate.insert(keyframes.size(), poseTo);
    }
}

/**
 * Add the loop factors
 */
void addLoopFactor()
{
    // take all queued loops at once (the loop thread appends under mtx)
    vector<pair<int, int>> indexQueue;
    vector<gtsam::Pose3> poseQueue;
    vector<gtsam::noiseModel::Diagonal::shared_ptr> noiseQueue;
    {
        std::lock_guard<std::mutex> lock(mtx);
        indexQueue.swap(loopIndexQueue);
        poseQueue.swap(loopPoseQueue);
        noiseQueue.swap(loopNoiseQueue);
    }
    if (indexQueue.empty())
    {
        return;
    }

    // loop queue
    for (int i = 0; i < (int)indexQueue.size(); ++i)
    {
        // indices of the two frames of the loop edge
        int indexFrom = indexQueue[i].first;  // cur
        int indexTo = indexQueue[i].second;   // pre
        // relative pose of the loop edge
        gtsam::Pose3 poseBetween = poseQueue[i];
        gtsam::noiseModel::Diagonal::shared_ptr noiseBetween = noiseQueue[i];
        gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(
            indexFrom, indexTo, poseBetween, noiseBetween));
    }

    aLoopIsClosed = true;
}

/**
 * Add the GPS factor
*/
void addGPSFactor()
{
    if (gnss_buffer.empty())
        return;
    // no GPS factor if there are no keyframes or the first and last keyframes are less than 5 m apart
    const auto positions = fast_lio_sam::core::Positions(keyframes.Snapshot().poses);
    if (positions->empty() || pointDistance(positions->front(), positions->back()) < 5.0)
        return;
    // pose covariance small: no need for GPS correction
    if (poseCovariance(3,3) < poseCovThreshold && poseCovariance(4,4) < poseCovThreshold)
        return;
    static PointType lastGPSPoint;      // latest gps data
    while (!gnss_buffer.empty())
    {
        // drop odometry older than 0.2 s before the current frame
        if (StampToSec(gnss_buffer.front().header.stamp) < lidar_end_time - 0.05)
        {
            gnss_buffer.pop_front();
        }
        // more than 0.2 s after the current frame: stop
        else if (StampToSec(gnss_buffer.front().header.stamp) > lidar_end_time + 0.05)
        {
            break;
        }
        else
        {
            nav_msgs::msg::Odometry thisGPS = gnss_buffer.front();
            gnss_buffer.pop_front();
            // GPS noise covariance too large: unusable
            float noise_x = thisGPS.pose.covariance[0];         // x covariance
            float noise_y = thisGPS.pose.covariance[7];
            float noise_z = thisGPS.pose.covariance[14];      // z (elevation) covariance
            if (noise_x > gpsCovThreshold || noise_y > gpsCovThreshold)
                continue;
            // GPS odometry position
            float gps_x = thisGPS.pose.pose.position.x;
            float gps_y = thisGPS.pose.pose.position.y;
            float gps_z = thisGPS.pose.pose.position.z;
            if (!useGpsElevation)           // whether to use the gps height
            {
                gps_z = transformTobeMapped[5];
                noise_z = 0.01;
            }

            // (0,0,0) is invalid data
            if (abs(gps_x) < 1e-6 && abs(gps_y) < 1e-6)
                continue;
            // add a GPS odometry point every 5 m
            PointType curGPSPoint;
            curGPSPoint.x = gps_x;
            curGPSPoint.y = gps_y;
            curGPSPoint.z = gps_z;
            if (pointDistance(curGPSPoint, lastGPSPoint) < 5.0)
                continue;
            else
                lastGPSPoint = curGPSPoint;
            // add the GPS factor
            gtsam::Vector Vector3(3);
            Vector3 << max(noise_x, 1.0f), max(noise_y, 1.0f), max(noise_z, 1.0f);
            gtsam::noiseModel::Diagonal::shared_ptr gps_noise = gtsam::noiseModel::Diagonal::Variances(Vector3);
            gtsam::GPSFactor gps_factor(keyframes.size(), gtsam::Point3(gps_x, gps_y, gps_z), gps_noise);
            gtSAMgraph.add(gps_factor);
            aLoopIsClosed = true;
            RCLCPP_INFO(kLogger, "GPS Factor Added");
            break;
        }
    }
}

/**
 * Run the isam2 updates on the queued factors, then read the estimate and the latest pose covariance
 */
void optimizeGraph()
{
    isam->update(gtSAMgraph, initialEstimate);
    isam->update();
    if (aLoopIsClosed)  // loop factors present: run update a few more times
    {
        isam->update();
        isam->update();
        isam->update();
        isam->update();
        isam->update();
    }
    // clear the stored factor graph after update; the history is not lost, iSAM keeps it
    gtSAMgraph.resize(0);
    initialEstimate.clear();

    // optimisation result and covariance of the latest pose
    isamCurrentEstimate = isam->calculateBestEstimate();
    poseCovariance = isam->marginalCovariance(isamCurrentEstimate.size() - 1);
}

// poses of all keyframes from the isam2 estimate
std::vector<PointTypePose> estimatedKeyPoses()
{
    std::vector<PointTypePose> key_poses(isamCurrentEstimate.size());
    for (size_t i = 0; i < key_poses.size(); ++i)
    {
        const gtsam::Pose3 estimate = isamCurrentEstimate.at<gtsam::Pose3>(i);
        key_poses[i].x = estimate.translation().x();
        key_poses[i].y = estimate.translation().y();
        key_poses[i].z = estimate.translation().z();
        key_poses[i].roll = estimate.rotation().roll();
        key_poses[i].pitch = estimate.rotation().pitch();
        key_poses[i].yaw = estimate.rotation().yaw();
    }
    return key_poses;
}

// LiDAR-IMU extrinsic of the current filter state
fast_lio_sam::core::Extrinsic currentExtrinsic()
{
    return {state_point.offset_R_L_I, state_point.offset_T_L_I};
}

void saveKeyFramesAndFactor()
{
    // compute the pose change between the current and previous frame; if it is too small, not a keyframe, otherwise a keyframe
    if (!keyframes.empty() &&
        !fast_lio_sam::core::IsNewKeyframe(keyframes.last(),
                                           trans2PointTypePose(transformTobeMapped),
                                           surroundingkeyframeAddingDistThreshold,
                                           surroundingkeyframeAddingAngleThreshold)) {
        return;
    }
    // lidar odometry factor (from fast-lio); input is the frame_relative pose between frames (body frame)
    addOdomFactor();
    // GPS factor (UTM -> WGS84)
    addGPSFactor();
    // loop factor (rs-loop-detect), detection based on Euclidean distance
    addLoopFactor();
    // run the optimisation
    optimizeGraph();

    PointTypePose thisPose6D;
    gtsam::Pose3 latestEstimate;

    // current frame pose result
    latestEstimate = isamCurrentEstimate.at<gtsam::Pose3>(isamCurrentEstimate.size() - 1);

    thisPose6D.x = latestEstimate.translation().x();
    thisPose6D.y = latestEstimate.translation().y();
    thisPose6D.z = latestEstimate.translation().z();
    thisPose6D.roll = latestEstimate.rotation().roll();
    thisPose6D.pitch = latestEstimate.rotation().pitch();
    thisPose6D.yaw = latestEstimate.rotation().yaw();
    thisPose6D.time = lidar_end_time;

    Eigen::Vector3d pos(latestEstimate.translation().x(),
                        latestEstimate.translation().y(),
                        latestEstimate.translation().z());
    Eigen::Quaterniond q = EulerToQuat(latestEstimate.rotation().roll(),
                                       latestEstimate.rotation().pitch(),
                                       latestEstimate.rotation().yaw());

    // correct the filter pose with isam2 result
    lio_frontend->CorrectPose(pos, q);
    state_point = lio_frontend->filter().get_x();

    // TODO: correcting P needs study; doing it the way yanliangwang does (modifying p) makes it diverge
    // esekfom::esekf<state_ikfom, 12, input_ikfom>::cov P_updated = kf.get_P(); // get the covariance matrix of the current state estimate
    // P_updated.setIdentity();
    // P_updated(6, 6) = P_updated(7, 7) = P_updated(8, 8) = 0.00001;
    // P_updated(9, 9) = P_updated(10, 10) = P_updated(11, 11) = 0.00001;
    // P_updated(15, 15) = P_updated(16, 16) = P_updated(17, 17) = 0.0001;
    // P_updated(18, 18) = P_updated(19, 19) = P_updated(20, 20) = 0.001;
    // P_updated(21, 21) = P_updated(22, 22) = 0.00001;
    // kf.change_P(P_updated);

    // keyframe cloud: a copy of the whole scan, not downsampled
    const pcl::PointCloud<PointType>::ConstPtr cloud(
        new pcl::PointCloud<PointType>(*feats_undistort));
    // one step for the loop thread: keyframe, extrinsic after this scan's update, corrected poses
    keyframes.Publish(thisPose6D, cloud, currentExtrinsic(),
                      aLoopIsClosed ? estimatedKeyPoses() : std::vector<PointTypePose>());
    updatePath(thisPose6D); // visualise the path after update
}

// the visualization parameters also define the map that replaces the ikd-Tree after a loop
fast_lio_sam::core::SubmapParams submapParams()
{
    return {globalMapVisualizationSearchRadius, globalMapVisualizationPoseDensity,
            globalMapVisualizationLeafSize};
}

void recontructIKdTree(){
    if(recontructKdTree  &&  updateKdtreeCount >  0){
        const pcl::PointCloud<PointType>::Ptr submap =
            fast_lio_sam::core::BuildSubmap(
                keyframes.Snapshot(), currentExtrinsic(), submapParams(), numberOfCores);
        std::cout << "subMapKeyFramesDS sizes = " << submap->points.size() << std::endl;
        lio_frontend->RebuildMap(submap->points);
        updateKdtreeCount = 0;
        RCLCPP_INFO(kLogger, "Reconstructed ikdtree ");
        std::cout << "featsFromMapNum = " << lio_frontend->map().NumPoints() << std::endl;
    }
        updateKdtreeCount ++ ; 
}

/**
 * Update the poses of all variable nodes in the factor graph, i.e. all past keyframe poses, and update the odometry path
 */
void correctPoses()
{
    if (keyframes.empty())
        return;

    if (aLoopIsClosed == true)
    {
        // clear the odometry path
        globalPath.poses.clear();
        // rebuild the odometry path from the keyframe poses corrected in saveKeyFramesAndFactor
        const fast_lio_sam::core::PoseCloud key_poses = keyframes.Snapshot().poses;
        for (const PointTypePose &key_pose : key_poses)
        {
            updatePath(key_pose);
        }
        // clear the local map, reconstruct the ikdtree submap
        recontructIKdTree();
        RCLCPP_INFO(kLogger, "ISMA2 Update");
        aLoopIsClosed = false;
    }
}

// three key points of loop detection
// 1. set a minimum time difference; frames too close are pointless
// 2. limit the loop frequency to avoid frequent detection; wait after each detection
// 3. recompute the waiting time from the current minimum distance
bool detectLoopClosureDistance(int *latestID, int *closestID)
{
    // current keyframe
    const pcl::PointCloud<PointType>::Ptr positions =
        fast_lio_sam::core::Positions(loop_keyframes.poses);
    int loopKeyCur = positions->size() - 1;     // current keyframe index
    int loopKeyPre = -1;

    // current frame already has a loop correspondence: do not add another
    auto it = loopIndexContainer.find(loopKeyCur);
    if (it != loopIndexContainer.end())
        return false;
    // find the past keyframes closest to the current keyframe
    std::vector<int> pointSearchIndLoop;                        // candidate keyframe indices
    std::vector<float> pointSearchSqDisLoop;                    // candidate keyframe distances
    kdtreeHistoryKeyPoses->setInputCloud(positions);            // build a kdtree over past frames
    kdtreeHistoryKeyPoses->radiusSearch(positions->back(),
                                        historyKeyframeSearchRadius,
                                        pointSearchIndLoop,
                                        pointSearchSqDisLoop, 0);
    // among the candidates, take a frame far enough away in time as the match candidate
    for (int i = 0; i < (int)pointSearchIndLoop.size(); ++i)
    {
        int id = pointSearchIndLoop[i];
        if (abs(loop_keyframes.poses[id].time - copy_lidar_end_time) > historyKeyframeSearchTimeDiff)
        {
            loopKeyPre = id;
            break;
        }
    }
    if (loopKeyPre == -1 || loopKeyCur == loopKeyPre)
        return false;
    *latestID = loopKeyCur;
    *closestID = loopKeyPre;

    RCLCPP_INFO(kLogger, "Find loop clousre frame ");
    return true;
}

/**
 * Extract the feature clouds of the keyframes around keyframe key, downsampled
 */
void loopFindNearKeyframes(pcl::PointCloud<PointType>::Ptr &nearKeyframes, const int &key, const int &searchNum)
{
    // extract the feature clouds of the keyframes around keyframe key
    nearKeyframes->clear();
    int cloudSize = loop_keyframes.poses.size();
    for (int i = -searchNum; i <= searchNum; ++i)
    {
        int keyNear = key + i;
        if (keyNear < 0 || keyNear >= cloudSize)
            continue;

        *nearKeyframes += *fast_lio_sam::core::TransformCloud(
            *loop_keyframes.clouds[keyNear], loop_keyframes.poses[keyNear],
            loop_keyframes.extrinsic, numberOfCores);
    }

    if (nearKeyframes->empty())
        return;

    // downsampling
    pcl::PointCloud<PointType>::Ptr cloud_temp(new pcl::PointCloud<PointType>());
    downSizeFilterICP.setInputCloud(nearKeyframes);
    downSizeFilterICP.filter(*cloud_temp);
    *nearKeyframes = *cloud_temp;
}

void performLoopClosure()
{
    string odometryFrame = "camera_init";

    // consistent snapshot: keyframe poses and clouds, scan time and extrinsic, taken together
    {
        std::lock_guard<std::mutex> lock(mtx);
        if (keyframes.empty())
        {
            return;     // no keyframe published yet, so no extrinsic either
        }
        loop_keyframes = keyframes.Snapshot();  // lock order: mtx, then the store
        copy_lidar_end_time = shared_lidar_end_time;
    }
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(copy_lidar_end_time); // timestamp

    // current keyframe index, candidate loop match index
    int loopKeyCur;
    int loopKeyPre;
    // find the past keyframes closest to the current keyframe and pick one far enough away in time as the loop candidate
    if (detectLoopClosureDistance(&loopKeyCur, &loopKeyPre) == false)
    {
        return;
    }

    // extract
    pcl::PointCloud<PointType>::Ptr cureKeyframeCloud(new pcl::PointCloud<PointType>()); //  cue keyframe
    pcl::PointCloud<PointType>::Ptr prevKeyframeCloud(new pcl::PointCloud<PointType>()); //   history keyframe submap
    {
        // extract the current keyframe's feature points, downsampled
        loopFindNearKeyframes(cureKeyframeCloud, loopKeyCur, 0); // transform the cur keyframe into the world frame
        // extract the feature clouds of the keyframes around the loop match, downsampled
        loopFindNearKeyframes(prevKeyframeCloud, loopKeyPre, historyKeyframeSearchNum); // stitch historyKeyframeSearchNum keyframes into the submap
        // too few feature points: return
        // if (cureKeyframeCloud->size() < 300 || prevKeyframeCloud->size() < 1000)
        //     return;
        // publish the local map of the loop match keyframe
        if (pubHistoryKeyFrames->get_subscription_count() != 0)
            publishCloud(pubHistoryKeyFrames, prevKeyframeCloud, timeLaserInfoStamp, odometryFrame);
    }

    // ICP Settings
    pcl::IterativeClosestPoint<PointType, PointType> icp;
    icp.setMaxCorrespondenceDistance(150); // giseop , use a value can cover 2*historyKeyframeSearchNum range in meter
    icp.setMaximumIterations(100);
    icp.setTransformationEpsilon(1e-6);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setRANSACIterations(0);

    // scan-to-map with icp
    icp.setInputSource(cureKeyframeCloud);
    icp.setInputTarget(prevKeyframeCloud);
    pcl::PointCloud<PointType>::Ptr unused_result(new pcl::PointCloud<PointType>());
    icp.align(*unused_result);

    // not converged, or match not good enough
    if (icp.hasConverged() == false || icp.getFitnessScore() > historyKeyframeFitnessScore)
        return;

    std::cout << "icp  success  " << std::endl;

    // publish the current keyframe's feature cloud after the loop-corrected transform
    if (pubIcpKeyFrames->get_subscription_count() != 0)
    {
        pcl::PointCloud<PointType>::Ptr closed_cloud(new pcl::PointCloud<PointType>());
        pcl::transformPointCloud(*cureKeyframeCloud, *closed_cloud, icp.getFinalTransformation());
        publishCloud(pubIcpKeyFrames, closed_cloud, timeLaserInfoStamp, odometryFrame);
    }

    // relative pose between the current keyframe and the loop keyframe from the loop optimisation
    float x, y, z, roll, pitch, yaw;
    Eigen::Affine3f correctionLidarFrame;
    correctionLidarFrame = icp.getFinalTransformation();

    // current frame pose before loop correction
    Eigen::Affine3f tWrong = pclPointToAffine3f(loop_keyframes.poses[loopKeyCur]);
    // current frame pose after loop correction
    Eigen::Affine3f tCorrect = correctionLidarFrame * tWrong;
    pcl::getTranslationAndEulerAngles(tCorrect, x, y, z, roll, pitch, yaw); // pose of the previous frame relative to the current frame
    gtsam::Pose3 poseFrom = gtsam::Pose3(gtsam::Rot3::RzRyRx(roll, pitch, yaw), gtsam::Point3(x, y, z));
    // pose of the loop match frame
    gtsam::Pose3 poseTo = pclPointTogtsamPose3(loop_keyframes.poses[loopKeyPre]);
    gtsam::Vector Vector6(6);
    float noiseScore = icp.getFitnessScore() ; //  loop_clousre  noise from icp
    Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
    gtsam::noiseModel::Diagonal::shared_ptr constraintNoise = gtsam::noiseModel::Diagonal::Variances(Vector6);
    std::cout << "loopNoiseQueue   =   " << noiseScore << std::endl;

    // data needed to add the loop factor
    mtx.lock();
    loopIndexQueue.push_back(make_pair(loopKeyCur, loopKeyPre));
    loopPoseQueue.push_back(poseFrom.between(poseTo));
    loopNoiseQueue.push_back(constraintNoise);
    mtx.unlock();

    loopIndexContainer[loopKeyCur] = loopKeyPre; // store the loop pair in a hash map
}

// loop detection thread
void loopClosureThread()
{
    if (loopClosureEnableFlag == false)
    {
        std::cout << "loopClosureEnableFlag   ==  false " << endl;
        return;
    }

    rclcpp::WallRate rate(loopClosureFrequency); // loop frequency
    while (rclcpp::ok() && startFlag)
    {
        rate.sleep();
        std::lock_guard<std::mutex> pass(loopPassMtx);  // a save flush waits for this pass
        performLoopClosure();   // loop detection
        visualizeLoopClosure(); // show loop edges in rviz
    }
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
    //  ROS_INFO("GNSS DATA IN ");
    double timestamp = StampToSec(msg_in->header.stamp);

    mtx_buffer.lock();

    // no time correction
    if (timestamp < last_timestamp_gnss)
    {
        RCLCPP_WARN(kLogger, "gnss loop back, clear buffer");
        gnss_buffer.clear();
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
   
    if(!gnss_inited){           // initial position
        gnss_data.InitOriginPosition(msg_in->latitude, msg_in->longitude, msg_in->altitude) ; 
        gnss_inited = true ;
    }else{                               // initialisation done
        gnss_data.UpdateXYZ(msg_in->latitude, msg_in->longitude, msg_in->altitude) ;             // WGS84 -> ENU ??? debugging suggests it is actually NED (north east down)

        Eigen::Matrix4d gnss_pose = Eigen::Matrix4d::Identity();
        gnss_pose(0,3) = gnss_data.local_N ;                 // north
        gnss_pose(1,3) = gnss_data.local_E ;                 // east
        gnss_pose(2,3) = -gnss_data.local_U ;                 // down

        Eigen::Isometry3d gnss_to_lidar(Gnss_R_wrt_Lidar) ;
        gnss_to_lidar.pretranslate(Gnss_T_wrt_Lidar);
        gnss_pose  =  gnss_to_lidar  *  gnss_pose ;                    // gnss into the lidar frame (the current Gnss_T_wrt_Lidar is only a rough initial value)

        nav_msgs::msg::Odometry gnss_data_enu ;
        // add new message to buffer:
        gnss_data_enu.header.stamp = SecToStamp(gnss_data.time);
        gnss_data_enu.pose.pose.position.x =  gnss_pose(0,3) ;  //gnss_data.local_E ;   north
        gnss_data_enu.pose.pose.position.y =  gnss_pose(1,3) ;  //gnss_data.local_N;    east
        gnss_data_enu.pose.pose.position.z =  gnss_pose(2,3) ;  // down

        gnss_data_enu.pose.pose.orientation.x =  geoQuat.x ;                // gnss attitude is unobservable, so attitude is for visualisation only, taken from the imu
        gnss_data_enu.pose.pose.orientation.y =  geoQuat.y;
        gnss_data_enu.pose.pose.orientation.z =  geoQuat.z;
        gnss_data_enu.pose.pose.orientation.w =  geoQuat.w;

        gnss_data_enu.pose.covariance[0] = gnss_data.pose_cov[0] ;
        gnss_data_enu.pose.covariance[7] = gnss_data.pose_cov[1] ;
        gnss_data_enu.pose.covariance[14] = gnss_data.pose_cov[2] ;

        gnss_buffer.push_back(gnss_data_enu);

        // visial gnss path in rviz:
        msg_gnss_pose.header.frame_id = "camera_init";
        msg_gnss_pose.header.stamp = SecToStamp(gnss_data.time);

        msg_gnss_pose.pose.position.x = gnss_pose(0,3) ;  
        msg_gnss_pose.pose.position.y = gnss_pose(1,3) ;
        msg_gnss_pose.pose.position.z = gnss_pose(2,3) ;

        gps_path.poses.push_back(msg_gnss_pose);

        //  save_gnss path
        PointTypePose thisPose6D;  
        thisPose6D.x = msg_gnss_pose.pose.position.x ;
        thisPose6D.y = msg_gnss_pose.pose.position.y ;
        thisPose6D.z = msg_gnss_pose.pose.position.z ;
        thisPose6D.intensity = 0;
        thisPose6D.roll =0;
        thisPose6D.pitch = 0;
        thisPose6D.yaw = 0;
        thisPose6D.time = lidar_end_time;
        gnss_cloudKeyPoses6D->push_back(thisPose6D);   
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
        const PointCloudXYZI *laserCloudFullRes = dense_pub_en ? feats_undistort.get() : &lio_frontend->scan();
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
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld(
            new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i],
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
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i],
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
    auto P = lio_frontend->filter().get_P();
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
        
        //  save  unoptimized pose
         V3D rot_ang(Log( state_point.rot.toRotationMatrix())); // rotation vector
        PointTypePose thisPose6D;  
        thisPose6D.x = msg_body_pose.pose.position.x ;
        thisPose6D.y = msg_body_pose.pose.position.y ;
        thisPose6D.z = msg_body_pose.pose.position.z ;
        thisPose6D.roll = rot_ang(0) ;
        thisPose6D.pitch = rot_ang(1) ;
        thisPose6D.yaw = rot_ang(2) ;
        fastlio_unoptimized_cloudKeyPoses6D->push_back(thisPose6D);   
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
            // path.poses.push_back(globalPath);
            globalPath.header.stamp = timeLaserInfoStamp;
            globalPath.header.frame_id = odometryFrame;
            pubPath->publish(globalPath);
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


/* define the pose struct */
struct pose
{
    Eigen::Vector3d  t ;
    Eigen::Matrix3d  R;
};

bool CreateFile(std::ofstream& ofs, std::string file_path) {
    ofs.open(file_path, std::ios::out);                          // std::ios::out overwrites the file
    if(!ofs)
    {
        std::cout << "open csv file error " << std::endl;
        return  false;
    }
    return true;
}

/* write2txt   format  KITTI*/
void WriteText(std::ofstream& ofs, pose data){
    ofs << std::fixed  <<  data.R(0,0)  << " " << data.R(0,1)   << " "<<   data.R(0,2)  << " "  <<    data.t[0]  <<  " "
                                      <<  data.R(1,0)  << " "  << data.R(1,1)  <<" " <<   data.R(1,2)   << " "  <<   data.t[1]  <<  " "
                                      <<  data.R(2,0)  << " "  << data.R(2,1)  <<" " <<   data.R(2,2)   << " "  <<   data.t[2]  <<  std::endl;

}

/**
 * Insert loops accepted after the last keyframe before saving: evaluate the last keyframe once,
 * optimise, correct the keyframe poses and the filter pose, rebuild the path and the ikd-Tree
 */
void flushPendingLoops()
{
    std::lock_guard<std::mutex> pass(loopPassMtx);  // lock order: loopPassMtx, then mtx
    if (loopClosureEnableFlag)
    {
        performLoopClosure();   // last keyframe, if the loop thread has not evaluated it yet
    }
    addLoopFactor();
    if (!aLoopIsClosed)
    {
        return; // nothing pending: estimator unchanged
    }
    const int last = isamCurrentEstimate.size() - 1;
    const gtsam::Pose3 lastBefore = isamCurrentEstimate.at<gtsam::Pose3>(last); // T_lo
    optimizeGraph();
    const gtsam::Pose3 lastAfter = isamCurrentEstimate.at<gtsam::Pose3>(last);   // T_ln

    keyframes.Correct(estimatedKeyPoses());

    // filter pose kept relative to the last keyframe; T_c' = T_ln * T_lo^-1 * T_c
    const state_ikfom state = lio_frontend->filter().get_x();
    const gtsam::Pose3 cur(gtsam::Rot3(state.rot.toRotationMatrix()), state.pos);
    const gtsam::Pose3 corrected = lastAfter * lastBefore.inverse() * cur;
    lio_frontend->CorrectPose(corrected.translation(),
                              Eigen::Quaterniond(corrected.rotation().matrix()));
    state_point = lio_frontend->filter().get_x();
    correctPoses(); // path, ikd-Tree, "ISMA2 Update"; clears aLoopIsClosed
}

bool savePoseService(fast_lio_sam::srv::SavePose::Request& req,
                     fast_lio_sam::srv::SavePose::Response& res)
{
    flushPendingLoops();
    pose pose_gnss ;
    pose pose_optimized ;
    pose pose_without_optimized ;

    std::ofstream  file_pose_gnss ;
    std::ofstream  file_pose_optimized ;
    std::ofstream  file_pose_without_optimized ;

    string savePoseDirectory;
    cout << "****************************************************" << endl;
    cout << "Saving poses to pose files ..." << endl;
    if(req.destination.empty()) savePoseDirectory = std::getenv("HOME") + savePCDDirectory;
    else savePoseDirectory = std::getenv("HOME") + req.destination;
    cout << "Save destination: " << savePoseDirectory << endl;

    // create file 
    CreateFile(file_pose_gnss, savePoseDirectory + "/gnss_pose.txt");
    CreateFile(file_pose_optimized, savePoseDirectory + "/optimized_pose.txt");
    CreateFile(file_pose_without_optimized, savePoseDirectory + "/without_optimized_pose.txt");

    //  save optimize data
    const fast_lio_sam::core::PoseCloud key_poses = keyframes.Snapshot().poses;
    for (const PointTypePose &key_pose : key_poses) {
        pose_optimized.t = Eigen::Vector3d(key_pose.x, key_pose.y, key_pose.z);
        pose_optimized.R = Exp(double(key_pose.roll), double(key_pose.pitch), double(key_pose.yaw));
        WriteText(file_pose_optimized, pose_optimized);
    }
    cout << "Sucess global optimized  poses to pose files ..." << endl;

    for(int i = 0; i  < fastlio_unoptimized_cloudKeyPoses6D->size(); i++){  
        pose_without_optimized.t =  Eigen::Vector3d(fastlio_unoptimized_cloudKeyPoses6D->points[i].x, fastlio_unoptimized_cloudKeyPoses6D->points[i].y, fastlio_unoptimized_cloudKeyPoses6D->points[i].z  );
        pose_without_optimized.R = Exp(double(fastlio_unoptimized_cloudKeyPoses6D->points[i].roll), double(fastlio_unoptimized_cloudKeyPoses6D->points[i].pitch), double(fastlio_unoptimized_cloudKeyPoses6D->points[i].yaw) );
        WriteText(file_pose_without_optimized, pose_without_optimized);
    }
    cout << "Sucess unoptimized  poses to pose files ..." << endl;

    for(int i = 0; i  < gnss_cloudKeyPoses6D->size(); i++){  
        pose_gnss.t =  Eigen::Vector3d(gnss_cloudKeyPoses6D->points[i].x, gnss_cloudKeyPoses6D->points[i].y, gnss_cloudKeyPoses6D->points[i].z  );
        pose_gnss.R = Exp(double(gnss_cloudKeyPoses6D->points[i].roll), double(gnss_cloudKeyPoses6D->points[i].pitch), double(gnss_cloudKeyPoses6D->points[i].yaw) );
        WriteText(file_pose_gnss, pose_gnss);
    }
    cout << "Sucess gnss  poses to pose files ..." << endl;

    file_pose_gnss.close();
    file_pose_optimized.close();
    file_pose_without_optimized.close();
    return true  ;
}

/**
 * Save the feature points of all keyframes
*/
bool saveMapService(fast_lio_sam::srv::SaveMap::Request& req,
                    fast_lio_sam::srv::SaveMap::Response& res)
{
      flushPendingLoops();
      string saveMapDirectory;
    
      cout << "****************************************************" << endl;
      cout << "Saving map to pcd files ..." << endl;
      if(req.destination.empty()) saveMapDirectory = std::getenv("HOME") + savePCDDirectory;
      else saveMapDirectory = std::getenv("HOME") + req.destination;
      cout << "Save destination: " << saveMapDirectory << endl;
      // this code is a trap!! commented out
    //   int unused = system((std::string("exec rm -r ") + saveMapDirectory).c_str());
    //   unused = system((std::string("mkdir -p ") + saveMapDirectory).c_str());
      // save the past keyframe poses
      const fast_lio_sam::core::KeyframeSnapshot saved = keyframes.Snapshot();
      pcl::io::savePCDFileBinary(saveMapDirectory + "/trajectory.pcd",
                                 *fast_lio_sam::core::Positions(saved.poses));  // keyframe positions
      pcl::io::savePCDFileBinary(saveMapDirectory + "/transformations.pcd",
                                 saved.poses);  // keyframe poses
      // extract the corner and plane points of past keyframes
    //   pcl::PointCloud<PointType>::Ptr globalCornerCloud(new pcl::PointCloud<PointType>());
    //   pcl::PointCloud<PointType>::Ptr globalCornerCloudDS(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalSurfCloud(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalSurfCloudDS(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalMapCloud(new pcl::PointCloud<PointType>());

      // clouds are in the lidar frame, poses are imu poses; the extrinsic connects them
      for (size_t i = 0; i < saved.poses.size(); i++) {
        *globalSurfCloud += *fast_lio_sam::core::TransformCloud(
            *saved.clouds[i], saved.poses[i], currentExtrinsic(), numberOfCores);
        cout << "\r" << std::flush << "Processing feature cloud " << i << " of "
             << saved.poses.size() << " ...";
      }

      if(req.resolution != 0)
      {
        cout << "\n\nSave resolution: " << req.resolution << endl;

        // downsampling
        // downSizeFilterCorner.setInputCloud(globalCornerCloud);
        // downSizeFilterCorner.setLeafSize(req.resolution, req.resolution, req.resolution);
        // downSizeFilterCorner.filter(*globalCornerCloudDS);
        // pcl::io::savePCDFileBinary(saveMapDirectory + "/CornerMap.pcd", *globalCornerCloudDS);
        // downsampling
        downSizeFilterSurf.setInputCloud(globalSurfCloud);
        downSizeFilterSurf.setLeafSize(req.resolution, req.resolution, req.resolution);
        downSizeFilterSurf.filter(*globalSurfCloudDS);
        pcl::io::savePCDFileBinary(saveMapDirectory + "/SurfMap.pcd", *globalSurfCloudDS);
      }
      else
      {
        //   downSizeFilterCorner.setLeafSize(mappingCornerLeafSize, mappingCornerLeafSize, mappingCornerLeafSize);
         downSizeFilterSurf.setInputCloud(globalSurfCloud);
         downSizeFilterSurf.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize, mappingSurfLeafSize);
         downSizeFilterSurf.filter(*globalSurfCloudDS);
        // pcl::io::savePCDFileBinary(saveMapDirectory + "/CornerMap.pcd", *globalCornerCloud);       
        // pcl::io::savePCDFileBinary(saveMapDirectory + "/SurfMap.pcd", *globalSurfCloud);           // dense point cloud map
      }

      // store together: feature points of all keyframes
    //   *globalMapCloud += *globalCornerCloud;
      *globalMapCloud += *globalSurfCloud;
      pcl::io::savePCDFileBinary(saveMapDirectory + "/filterGlobalMap.pcd", *globalSurfCloudDS);       // filtered map
      int ret = pcl::io::savePCDFileBinary(saveMapDirectory + "/GlobalMap.pcd", *globalMapCloud);       // dense map
      res.success = ret == 0;

      cout << "****************************************************" << endl;
      cout << "Saving map to pcd files completed\n" << endl;

      // visial optimize global map on viz
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(lidar_end_time);
    string odometryFrame = "camera_init";
    publishCloud(pubOptimizedGlobalMap, globalSurfCloudDS, timeLaserInfoStamp, odometryFrame);

      return true;
}


void saveMap()
{
    fast_lio_sam::srv::SaveMap::Request  req;
    fast_lio_sam::srv::SaveMap::Response res;
    // save the feature points of all keyframes
    if(!saveMapService(req, res)){
        cout << "Fail to save map" << endl;
    }
}

/**
 * Publish the feature cloud of the local keyframe map
 */
void publishGlobalMap()
{
    /*** if path is too large, the rvis will crash ***/
    if (pubLaserCloudSurround->get_subscription_count() == 0 || keyframes.empty())
        return;
    const pcl::PointCloud<PointType>::Ptr submap = fast_lio_sam::core::BuildSubmap(
        keyframes.Snapshot(), currentExtrinsic(), submapParams(), numberOfCores);
    publishCloud(pubLaserCloudSurround, submap, SecToStamp(lidar_end_time), "camera_init");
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
    // allocateMemory();
    for (int i = 0; i < 6; ++i)
    {
        transformTobeMapped[i] = 0;
    }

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
    GetParam<float>(node, "surroundingkeyframeAddingDistThreshold", surroundingkeyframeAddingDistThreshold, 20.0);
    GetParam<float>(node, "surroundingkeyframeAddingAngleThreshold", surroundingkeyframeAddingAngleThreshold, 0.2);
    GetParam<float>(node, "surroundingKeyframeDensity", surroundingKeyframeDensity, 1.0);
    GetParam<float>(node, "surroundingKeyframeSearchRadius", surroundingKeyframeSearchRadius, 50.0);

    // loop clousre
    GetParam<bool>(node, "loopClosureEnableFlag", loopClosureEnableFlag, false);
    GetParam<float>(node, "loopClosureFrequency", loopClosureFrequency, 1.0);
    GetParam<int>(node, "surroundingKeyframeSize", surroundingKeyframeSize, 50);
    GetParam<float>(node, "historyKeyframeSearchRadius", historyKeyframeSearchRadius, 10.0);
    GetParam<float>(node, "historyKeyframeSearchTimeDiff", historyKeyframeSearchTimeDiff, 30.0);
    GetParam<int>(node, "historyKeyframeSearchNum", historyKeyframeSearchNum, 25);
    GetParam<float>(node, "historyKeyframeFitnessScore", historyKeyframeFitnessScore, 0.3);

    // gnss
    GetParam<string>(node, "common.gnss_topic", gnss_topic,"/gps/fix");
    GetParam<vector<double>>(node, "mapping.extrinR_Gnss2Lidar", extrinR_Gnss2Lidar, vector<double>());
    GetParam<vector<double>>(node, "mapping.extrinT_Gnss2Lidar", extrinT_Gnss2Lidar, vector<double>());
    GetParam<bool>(node, "useImuHeadingInitialization", useImuHeadingInitialization, false);
    GetParam<bool>(node, "useGpsElevation", useGpsElevation, false);
    GetParam<float>(node, "gpsCovThreshold", gpsCovThreshold, 2.0);
    GetParam<float>(node, "poseCovThreshold", poseCovThreshold, 25.0);


    // Visualization
    GetParam<float>(node, "globalMapVisualizationSearchRadius", globalMapVisualizationSearchRadius, 1e3);
    GetParam<float>(node, "globalMapVisualizationPoseDensity", globalMapVisualizationPoseDensity, 10.0);
    GetParam<float>(node, "globalMapVisualizationLeafSize", globalMapVisualizationLeafSize, 1.0);

    // reconstruct ikdtree 
    GetParam<bool>(node, "recontructKdTree", recontructKdTree, false);

    // savMap
    GetParam<bool>(node, "savePCD", savePCD, false);
    GetParam<std::string>(node, "savePCDDirectory", savePCDDirectory, "/Downloads/LOAM/");

    downSizeFilterCorner.setLeafSize(mappingCornerLeafSize, mappingCornerLeafSize, mappingCornerLeafSize);
    // downSizeFilterSurf.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize, mappingSurfLeafSize);
    downSizeFilterICP.setLeafSize(mappingSurfLeafSize, mappingSurfLeafSize, mappingSurfLeafSize);
    downSizeFilterSurroundingKeyPoses.setLeafSize(surroundingKeyframeDensity, surroundingKeyframeDensity, surroundingKeyframeDensity); // for surrounding key poses of scan-to-map optimization

    // ISAM2 parameters
    gtsam::ISAM2Params parameters;
    parameters.relinearizeThreshold = 0.01;
    parameters.relinearizeSkip = 1;
    isam = new gtsam::ISAM2(parameters);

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
    fast_lio_sam::core::ImuProcessorParams imu_params;
    imu_params.gyr_cov = gyr_cov;
    imu_params.acc_cov = acc_cov;
    imu_params.b_gyr_cov = b_gyr_cov;
    imu_params.b_acc_cov = b_acc_cov;
    imu_params.extrinsic_rot = Lidar_R_wrt_IMU;
    imu_params.extrinsic_trans = Lidar_T_wrt_IMU;
    imu_processor = std::make_unique<fast_lio_sam::core::ImuProcessor>(imu_params);

    // set the gnss extrinsic
#ifdef FAST_LIO_SAM_GNSS
    if (!ExtrinsicFromParams("mapping.extrinT_Gnss2Lidar", "mapping.extrinR_Gnss2Lidar",
                             extrinT_Gnss2Lidar, extrinR_Gnss2Lidar, Gnss_T_wrt_Lidar, Gnss_R_wrt_Lidar))
    {
        rclcpp::shutdown();
        return 1;
    }
#endif

    fast_lio_sam::core::LioFrontendParams frontend_params;
    frontend_params.max_iters = NUM_MAX_ITERATIONS;
    frontend_params.scan_voxel_size = filter_size_surf_min;
    frontend_params.estimate_extrinsic = extrinsic_est_en;
    frontend_params.map.cube_side = cube_len;
    frontend_params.map.det_range = DET_RANGE;
    frontend_params.map.voxel_size = filter_size_map_min;
    lio_frontend =
        std::make_unique<fast_lio_sam::core::LioFrontend>(frontend_params);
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
            saveMapService(*req, *res);
        });

    // savePose: advertises the trajectory save service
    srvSavePose  = node->create_service<fast_lio_sam::srv::SavePose>(
        "/save_pose" , [](const std::shared_ptr<fast_lio_sam::srv::SavePose::Request> req,
        std::shared_ptr<fast_lio_sam::srv::SavePose::Response> res) {
            savePoseService(*req, *res);
        });

    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(node);

    // loop detection thread
    std::thread loopthread(&loopClosureThread);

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
            {
                std::lock_guard<std::mutex> lock(mtx);  // scan time for the loop thread
                shared_lidar_end_time = lidar_end_time;
            }
            // first lidar frame
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time; // record the first frame's absolute time
                flg_first_scan = false;
                continue;
            }

            // propagate with the imu data and lidar data to undistort the cloud; interval sampling or feature extraction already done
            // feats_undistort is the undistorted cloud, lidar frame
            const bool was_initialized = imu_processor->initialized();
            if (!imu_processor->Process(Measures, lio_frontend->filter(), *feats_undistort))
            {
                RCLCPP_WARN(kLogger, "LiDAR scan %.6f: no new IMU samples, scan skipped",
                            Measures.lidar_beg_time);
                continue;
            }
            if (!was_initialized && imu_processor->initialized())
            {
                RCLCPP_INFO(kLogger, "IMU Initial Done");
                ofstream(DEBUG_FILE_DIR("imu.txt"), ios::out);  // empty file, kept until parameter cleanup
            }
            state_point = lio_frontend->filter().get_x();                           // predicted body state after forward propagation
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I; // lidar position in the global frame

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(kLogger, "No point, skip this scan!\n");
                continue;
            }

            // check that the current lidar time is far enough from the earliest lidar time
            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? false : true;

            /*** scan matching and iterated Kalman filter update ***/
            const fast_lio_sam::core::ScanResult result = lio_frontend->ProcessScan(feats_undistort);
            if (result == fast_lio_sam::core::ScanResult::kSkipped)
            {
                RCLCPP_WARN(kLogger, "No point, skip this scan!\n");
            }
            if (result != fast_lio_sam::core::ScanResult::kUpdated)
            {
                continue;
            }
            if (lio_frontend->num_matches() == 0)
            {
                RCLCPP_WARN(kLogger, "No Effective Points! \n");
            }

            // predicted state (state_point is not updated yet)
            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre << setw(20) << Measures.lidar_beg_time - first_lidar_time << " "
                     << euler_cur.transpose() << " " << state_point.pos.transpose() << " "
                     << ext_euler.transpose() << " " << state_point.offset_T_L_I.transpose() << " "
                     << state_point.vel.transpose() << " " << state_point.bg.transpose() << " "
                     << state_point.ba.transpose() << " " << state_point.grav << endl;

            state_point = lio_frontend->filter().get_x();

            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I; // lidar position in the world frame
            geoQuat.x = state_point.rot.coeffs()[0];                                // current imu attitude quaternion in the world frame
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            getCurPose(state_point); // update transformTobeMapped
            /*back end*/
            // 1. compute the pose change between the current and previous frame; if it is too small, not a keyframe, otherwise a keyframe
            // 2. add the lidar odometry, GPS and loop factors
            // 3. run the factor graph optimisation
            // 4. get the optimised pose and pose covariance of the current frame
            // 5. publish the keyframe with its cloud and the corrected poses, correct the filter pose
            saveKeyFramesAndFactor();
            // update the poses of all variable nodes in the factor graph, i.e. all past keyframe poses, update the odometry path, rebuild the ikdtree
            correctPoses();
            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);
            /*** add the feature points to map kdtree ***/
            lio_frontend->AddScanToMap(flg_EKF_inited);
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


            // if(savePCD)  saveMap();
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

    startFlag = false;
    loopthread.join(); // detach the thread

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
