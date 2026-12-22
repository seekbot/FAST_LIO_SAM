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
#include "fast_lio_sam/core/estimation/process_model.hpp"
#include "fast_lio_sam/ros/lidar_conversion.hpp"
#include "fast_lio_sam/ros/message_conversion.hpp"
#include <ikd-Tree/ikd_Tree.h>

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
#define LASER_POINT_COV (0.001)
#define MAXN (720000)
#define PUBFRAME_PERIOD (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool runtime_pos_log = false, pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
/**************************/

float res_last[100000] = {0.0}; // residuals, sum of squared point-to-plane distances
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool point_selected_surf[100000] = {0}; // whether the point is a plane feature
bool lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<vector<int>> pointSearchInd_surf;
vector<BoxPointType> cub_needrm; // ikd-tree: boxes of the map to remove
vector<PointVector> Nearest_Points;
vector<double> extrinT(3, 0.0);
vector<double> extrinR(9, 0.0);
deque<double> time_buffer;               // lidar times
deque<PointCloudXYZI::Ptr> lidar_buffer; // lidar (feature) data after feature extraction or interval sampling
deque<fast_lio_sam::core::ImuSample> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());  // undistorted, downsampled single scan, lidar frame
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI()); // undistorted, downsampled single scan, world frame
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1)); // local plane parameters of each feature point's match in the map, world frame
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1)); // normal vectors of the matched points?
PointCloudXYZI::Ptr _featsArray;                                  // ikd-tree: map points to remove

pcl::VoxelGrid<PointType> downSizeFilterSurf; // voxel grid downsampling within one scan
pcl::VoxelGrid<PointType> downSizeFilterMap;  // unused

KD_TREE ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d); // T lidar to imu (imu = r * lidar + t)
M3D Lidar_R_wrt_IMU(Eye3d);  // R lidar to imu (imu = r * lidar + t)

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf; // state, noise dimension, input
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

/*back end*/
vector<pcl::PointCloud<PointType>::Ptr> cornerCloudKeyFrames; // corner points of all past keyframes (downsampled)
vector<pcl::PointCloud<PointType>::Ptr> surfCloudKeyFrames;   // plane points of all past keyframes (downsampled)

pcl::PointCloud<PointType>::Ptr cloudKeyPoses3D(new pcl::PointCloud<PointType>());         // past keyframe poses (position)
pcl::PointCloud<PointTypePose>::Ptr cloudKeyPoses6D(new pcl::PointCloud<PointTypePose>()); // past keyframe poses
pcl::PointCloud<PointType>::Ptr copy_cloudKeyPoses3D(new pcl::PointCloud<PointType>());
pcl::PointCloud<PointTypePose>::Ptr copy_cloudKeyPoses6D(new pcl::PointCloud<PointTypePose>());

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
SO3 shared_offset_R_L_I;    // post-update LiDAR-IMU extrinsic of the latest published keyframe (guarded by mtx)
vect3 shared_offset_T_L_I;  // [m] translation of the same extrinsic (guarded by mtx)
double copy_lidar_end_time = 0.0;   // [s] loop-thread snapshot of the latest scan end time (keyframe time: copy_cloudKeyPoses6D->back().time)
SO3 copy_offset_R_L_I;  // loop-thread snapshot of shared_offset_R_L_I
vect3 copy_offset_T_L_I;    // [m] loop-thread snapshot of shared_offset_T_L_I
vector<pcl::PointCloud<PointType>::Ptr> copy_surfCloudKeyFrames;  // loop-thread snapshot of surfCloudKeyFrames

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
bool visulize_IkdtreeMap = false;            //  visual iktree submap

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
 * Transform cloudIn by transformIn and return the result; modified from liosam to account for the extrinsic
 */
pcl::PointCloud<PointType>::Ptr transformPointCloud(pcl::PointCloud<PointType>::Ptr cloudIn, PointTypePose *transformIn,
                                                    const SO3 &offset_R_L_I, const vect3 &offset_T_L_I)
{
    pcl::PointCloud<PointType>::Ptr cloudOut(new pcl::PointCloud<PointType>());

    int cloudSize = cloudIn->size();
    cloudOut->resize(cloudSize);
    
   // Note: lio_sam stores attitude as Euler angles, while fastlio stores a rotation vector. pcl::getTransformation converts euler_angle to rotation_matrix, which does not fit here, so commented out
  // Eigen::Affine3f transCur = pcl::getTransformation(transformIn->x, transformIn->y, transformIn->z, transformIn->roll, transformIn->pitch, transformIn->yaw);
    Eigen::Isometry3d T_b_lidar(offset_R_L_I  );       // body2lidar extrinsic
    T_b_lidar.pretranslate(offset_T_L_I);

    Eigen::Affine3f T_w_b_ = pcl::getTransformation(transformIn->x, transformIn->y, transformIn->z, transformIn->roll, transformIn->pitch, transformIn->yaw);
    Eigen::Isometry3d T_w_b ;          //   world2body  
    T_w_b.matrix() = T_w_b_.matrix().cast<double>();

    Eigen::Isometry3d  T_w_lidar  =  T_w_b * T_b_lidar  ;           // T_w_lidar transform

    Eigen::Isometry3d transCur = T_w_lidar;        

#pragma omp parallel for num_threads(numberOfCores)
    for (int i = 0; i < cloudSize; ++i)
    {
        const auto &pointFrom = cloudIn->points[i];
        cloudOut->points[i].x = transCur(0, 0) * pointFrom.x + transCur(0, 1) * pointFrom.y + transCur(0, 2) * pointFrom.z + transCur(0, 3);
        cloudOut->points[i].y = transCur(1, 0) * pointFrom.x + transCur(1, 1) * pointFrom.y + transCur(1, 2) * pointFrom.z + transCur(1, 3);
        cloudOut->points[i].z = transCur(2, 0) * pointFrom.x + transCur(2, 1) * pointFrom.y + transCur(2, 2) * pointFrom.z + transCur(2, 3);
        cloudOut->points[i].intensity = pointFrom.intensity;
    }
    return cloudOut;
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
 * Pose transform in Eigen format
 */
Eigen::Affine3f trans2Affine3f(float transformIn[])
{
    return pcl::getTransformation(transformIn[3], transformIn[4], transformIn[5], transformIn[0], transformIn[1], transformIn[2]);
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
    cloudKeyPoses3D.reset(new pcl::PointCloud<PointType>());
    cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());
    copy_cloudKeyPoses3D.reset(new pcl::PointCloud<PointType>());
    copy_cloudKeyPoses6D.reset(new pcl::PointCloud<PointTypePose>());

    kdtreeSurroundingKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());
    kdtreeHistoryKeyPoses.reset(new pcl::KdTreeFLANN<PointType>());

    laserCloudOri.reset(new pcl::PointCloud<PointType>());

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
        p.x = copy_cloudKeyPoses6D->points[key_cur].x;
        p.y = copy_cloudKeyPoses6D->points[key_cur].y;
        p.z = copy_cloudKeyPoses6D->points[key_cur].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
        p.x = copy_cloudKeyPoses6D->points[key_pre].x;
        p.y = copy_cloudKeyPoses6D->points[key_pre].y;
        p.z = copy_cloudKeyPoses6D->points[key_pre].z;
        markerNode.points.push_back(p);
        markerEdge.points.push_back(p);
    }

    markerArray.markers.push_back(markerNode);
    markerArray.markers.push_back(markerEdge);
    pubLoopConstraintEdge->publish(markerArray);
}

/**
 * Compute the pose change between the current and previous frame; if it is too small, not a keyframe, otherwise a keyframe
 */
bool saveFrame()
{
    if (cloudKeyPoses3D->points.empty())
        return true;

    // previous frame pose
    Eigen::Affine3f transStart = pclPointToAffine3f(cloudKeyPoses6D->back());
    // current frame pose
    Eigen::Affine3f transFinal = trans2Affine3f(transformTobeMapped);
    // Eigen::Affine3f transFinal = pcl::getTransformation(transformTobeMapped[3], transformTobeMapped[4], transformTobeMapped[5],
    //                                                     transformTobeMapped[0], transformTobeMapped[1], transformTobeMapped[2]);
                    
    // pose increment
    Eigen::Affine3f transBetween = transStart.inverse() * transFinal;
    float x, y, z, roll, pitch, yaw;
    pcl::getTranslationAndEulerAngles(transBetween, x, y, z, roll, pitch, yaw); // pose of the previous frame relative to the current frame

    // rotation and translation both small: current frame is not a keyframe
    if (abs(roll) < surroundingkeyframeAddingAngleThreshold &&
        abs(pitch) < surroundingkeyframeAddingAngleThreshold &&
        abs(yaw) < surroundingkeyframeAddingAngleThreshold &&
        sqrt(x * x + y * y + z * z) < surroundingkeyframeAddingDistThreshold)
        return false;
    return true;
}

/**
 * Add the lidar odometry factor
 */
void addOdomFactor()
{
    if (cloudKeyPoses3D->points.empty())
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
        gtsam::Pose3 poseFrom = pclPointTogtsamPose3(cloudKeyPoses6D->points.back()); /// pre
        gtsam::Pose3 poseTo = trans2gtsamPose(transformTobeMapped);                   // cur
        // arguments: previous frame id, current frame id, relative pose between them (as the measurement), noise covariance
        gtSAMgraph.add(gtsam::BetweenFactor<gtsam::Pose3>(cloudKeyPoses3D->size() - 1, cloudKeyPoses3D->size(), poseFrom.between(poseTo), odometryNoise));
        // set the initial value of the variable node
        initialEstimate.insert(cloudKeyPoses3D->size(), poseTo);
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
    if (cloudKeyPoses3D->points.empty())
        return;
    else
    {
        if (pointDistance(cloudKeyPoses3D->front(), cloudKeyPoses3D->back()) < 5.0)
            return;
    }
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
            gtsam::GPSFactor gps_factor(cloudKeyPoses3D->size(), gtsam::Point3(gps_x, gps_y, gps_z), gps_noise);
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

/**
 * Overwrite all keyframe poses with the isam2 estimate (caller holds mtx)
 */
void correctKeyPosesFromEstimate()
{
    int numPoses = isamCurrentEstimate.size();
    for (int i = 0; i < numPoses; ++i) {
        cloudKeyPoses3D->points[i].x = isamCurrentEstimate.at<gtsam::Pose3>(i).translation().x();
        cloudKeyPoses3D->points[i].y = isamCurrentEstimate.at<gtsam::Pose3>(i).translation().y();
        cloudKeyPoses3D->points[i].z = isamCurrentEstimate.at<gtsam::Pose3>(i).translation().z();

        cloudKeyPoses6D->points[i].x = cloudKeyPoses3D->points[i].x;
        cloudKeyPoses6D->points[i].y = cloudKeyPoses3D->points[i].y;
        cloudKeyPoses6D->points[i].z = cloudKeyPoses3D->points[i].z;
        cloudKeyPoses6D->points[i].roll = isamCurrentEstimate.at<gtsam::Pose3>(i).rotation().roll();
        cloudKeyPoses6D->points[i].pitch = isamCurrentEstimate.at<gtsam::Pose3>(i).rotation().pitch();
        cloudKeyPoses6D->points[i].yaw = isamCurrentEstimate.at<gtsam::Pose3>(i).rotation().yaw();
    }
}

void saveKeyFramesAndFactor()
{
    // compute the pose change between the current and previous frame; if it is too small, not a keyframe, otherwise a keyframe
    if (saveFrame() == false)
        return;
    // lidar odometry factor (from fast-lio); input is the frame_relative pose between frames (body frame)
    addOdomFactor();
    // GPS factor (UTM -> WGS84)
    addGPSFactor();
    // loop factor (rs-loop-detect), detection based on Euclidean distance
    addLoopFactor();
    // run the optimisation
    optimizeGraph();

    PointType thisPose3D;
    PointTypePose thisPose6D;
    gtsam::Pose3 latestEstimate;

    // current frame pose result
    latestEstimate = isamCurrentEstimate.at<gtsam::Pose3>(isamCurrentEstimate.size() - 1);

    // add the current frame position to cloudKeyPoses3D
    thisPose3D.x = latestEstimate.translation().x();
    thisPose3D.y = latestEstimate.translation().y();
    thisPose3D.z = latestEstimate.translation().z();
    // index
    thisPose3D.intensity = cloudKeyPoses3D->size(); // intensity stores the cloud index of this frame

    // add the current frame pose to cloudKeyPoses6D
    thisPose6D.x = thisPose3D.x;
    thisPose6D.y = thisPose3D.y;
    thisPose6D.z = thisPose3D.z;
    thisPose6D.intensity = thisPose3D.intensity;
    thisPose6D.roll = latestEstimate.rotation().roll();
    thisPose6D.pitch = latestEstimate.rotation().pitch();
    thisPose6D.yaw = latestEstimate.rotation().yaw();
    thisPose6D.time = lidar_end_time;

    // update the ESKF state and covariance
    state_ikfom state_updated = kf.get_x(); // get cur_pose (not yet corrected)
    Eigen::Vector3d pos(latestEstimate.translation().x(), latestEstimate.translation().y(), latestEstimate.translation().z());
    Eigen::Quaterniond q = EulerToQuat(latestEstimate.rotation().roll(), latestEstimate.rotation().pitch(), latestEstimate.rotation().yaw());

    // update the state
    state_updated.pos = pos;
    state_updated.rot =  q;
    state_point = state_updated; // update state_point; used for visualisation
    // if(aLoopIsClosed == true )
    kf.change_x(state_updated);  // correct cur_pose with the isam2 result

    // TODO: correcting P needs study; doing it the way yanliangwang does (modifying p) makes it diverge
    // esekfom::esekf<state_ikfom, 12, input_ikfom>::cov P_updated = kf.get_P(); // get the covariance matrix of the current state estimate
    // P_updated.setIdentity();
    // P_updated(6, 6) = P_updated(7, 7) = P_updated(8, 8) = 0.00001;
    // P_updated(9, 9) = P_updated(10, 10) = P_updated(11, 11) = 0.00001;
    // P_updated(15, 15) = P_updated(16, 16) = P_updated(17, 17) = 0.0001;
    // P_updated(18, 18) = P_updated(19, 19) = P_updated(20, 20) = 0.001;
    // P_updated(21, 21) = P_updated(22, 22) = 0.00001;
    // kf.change_P(P_updated);

    // corner and plane points of the current lidar frame, downsampled
    // pcl::PointCloud<PointType>::Ptr thisCornerKeyFrame(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr thisSurfKeyFrame(new pcl::PointCloud<PointType>());
    // pcl::copyPointCloud(*feats_undistort,  *thisCornerKeyFrame);
    pcl::copyPointCloud(*feats_undistort, *thisSurfKeyFrame); // store the keyframe cloud, not downsampled

    // store the downsampled feature points
    // cornerCloudKeyFrames.push_back(thisCornerKeyFrame);
    {
        std::lock_guard<std::mutex> lock(mtx);  // loop thread sees the keyframe only with its extrinsic and corrections
        cloudKeyPoses3D->push_back(thisPose3D);
        cloudKeyPoses6D->push_back(thisPose6D);
        surfCloudKeyFrames.push_back(thisSurfKeyFrame);
        shared_offset_R_L_I = state_point.offset_R_L_I; // extrinsic after this scan's update
        shared_offset_T_L_I = state_point.offset_T_L_I;
        if (aLoopIsClosed) {
            // update the poses of all variable nodes in the factor graph, i.e., all past keyframe poses
            correctKeyPosesFromEstimate();
        }
    }

    updatePath(thisPose6D); // visualise the path after update
}

void recontructIKdTree(){
    if(recontructKdTree  &&  updateKdtreeCount >  0){
        /*** if path is too large, the rvis will crash ***/
        pcl::KdTreeFLANN<PointType>::Ptr kdtreeGlobalMapPoses(new pcl::KdTreeFLANN<PointType>());
        pcl::PointCloud<PointType>::Ptr subMapKeyPoses(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr subMapKeyPosesDS(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr subMapKeyFrames(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr subMapKeyFramesDS(new pcl::PointCloud<PointType>());

        // kdtree search for keyframes near the most recent keyframe
        std::vector<int> pointSearchIndGlobalMap;
        std::vector<float> pointSearchSqDisGlobalMap;
        mtx.lock();
        kdtreeGlobalMapPoses->setInputCloud(cloudKeyPoses3D);
        kdtreeGlobalMapPoses->radiusSearch(cloudKeyPoses3D->back(), globalMapVisualizationSearchRadius, pointSearchIndGlobalMap, pointSearchSqDisGlobalMap, 0);
        mtx.unlock();

        for (int i = 0; i < (int)pointSearchIndGlobalMap.size(); ++i)
            subMapKeyPoses->push_back(cloudKeyPoses3D->points[pointSearchIndGlobalMap[i]]);     // poses of the subMap
        // downsampling
        pcl::VoxelGrid<PointType> downSizeFilterSubMapKeyPoses;
        downSizeFilterSubMapKeyPoses.setLeafSize(globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity); // for global map visualization
        downSizeFilterSubMapKeyPoses.setInputCloud(subMapKeyPoses);
        downSizeFilterSubMapKeyPoses.filter(*subMapKeyPosesDS);         //  subMap poses  downsample
        // extract the feature clouds of the nearby keyframes
        for (int i = 0; i < (int)subMapKeyPosesDS->size(); ++i)
        {
            // too far away
            if (pointDistance(subMapKeyPosesDS->points[i], cloudKeyPoses3D->back()) > globalMapVisualizationSearchRadius)
                    continue;
            int thisKeyInd = (int)subMapKeyPosesDS->points[i].intensity;
            // *globalMapKeyFrames += *transformPointCloud(cornerCloudKeyFrames[thisKeyInd],  &cloudKeyPoses6D->points[thisKeyInd]);
            *subMapKeyFrames += *transformPointCloud(surfCloudKeyFrames[thisKeyInd], &cloudKeyPoses6D->points[thisKeyInd],
                                                     state_point.offset_R_L_I, state_point.offset_T_L_I); //  fast_lio only use  surfCloud
        }
        // downsample and publish
        pcl::VoxelGrid<PointType> downSizeFilterGlobalMapKeyFrames;                                                                                   // for global map visualization
        downSizeFilterGlobalMapKeyFrames.setLeafSize(globalMapVisualizationLeafSize, globalMapVisualizationLeafSize, globalMapVisualizationLeafSize); // for global map visualization
        downSizeFilterGlobalMapKeyFrames.setInputCloud(subMapKeyFrames);
        downSizeFilterGlobalMapKeyFrames.filter(*subMapKeyFramesDS);

        std::cout << "subMapKeyFramesDS sizes  =  "   << subMapKeyFramesDS->points.size()  << std::endl;
        
        ikdtree.reconstruct(subMapKeyFramesDS->points);
        updateKdtreeCount = 0;
        RCLCPP_INFO(kLogger, "Reconstructed  ikdtree ");
        int featsFromMapNum = ikdtree.validnum();
        kdtree_size_st = ikdtree.size();
        std::cout << "featsFromMapNum  =  "   << featsFromMapNum   <<  "\t" << " kdtree_size_st   =  "  <<  kdtree_size_st  << std::endl;
    }
        updateKdtreeCount ++ ; 
}

/**
 * Update the poses of all variable nodes in the factor graph, i.e. all past keyframe poses, and update the odometry path
 */
void correctPoses()
{
    if (cloudKeyPoses3D->points.empty())
        return;

    if (aLoopIsClosed == true)
    {
        // clear the odometry path
        globalPath.poses.clear();
        // rebuild the odometry path from the keyframe poses corrected in saveKeyFramesAndFactor
        int numPoses = isamCurrentEstimate.size();
        for (int i = 0; i < numPoses; ++i)
        {
            // update the odometry path
            updatePath(cloudKeyPoses6D->points[i]);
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
    int loopKeyCur = copy_cloudKeyPoses3D->size() - 1; // current keyframe index
    int loopKeyPre = -1;

    // current frame already has a loop correspondence: do not add another
    auto it = loopIndexContainer.find(loopKeyCur);
    if (it != loopIndexContainer.end())
        return false;
    // find the past keyframes closest to the current keyframe
    std::vector<int> pointSearchIndLoop;                        // candidate keyframe indices
    std::vector<float> pointSearchSqDisLoop;                    // candidate keyframe distances
    kdtreeHistoryKeyPoses->setInputCloud(copy_cloudKeyPoses3D); // build a kdtree over past frames
    kdtreeHistoryKeyPoses->radiusSearch(copy_cloudKeyPoses3D->back(), historyKeyframeSearchRadius, pointSearchIndLoop, pointSearchSqDisLoop, 0);
    // among the candidates, take a frame far enough away in time as the match candidate
    for (int i = 0; i < (int)pointSearchIndLoop.size(); ++i)
    {
        int id = pointSearchIndLoop[i];
        if (abs(copy_cloudKeyPoses6D->points[id].time - copy_lidar_end_time) > historyKeyframeSearchTimeDiff)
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
    int cloudSize = copy_cloudKeyPoses6D->size();
    auto surfcloud_keyframes_size = copy_surfCloudKeyFrames.size() ;
    for (int i = -searchNum; i <= searchNum; ++i)
    {
        int keyNear = key + i;
        if (keyNear < 0 || keyNear >= cloudSize)
            continue;

        if (keyNear < 0 || keyNear >= surfcloud_keyframes_size)
            continue;

        // *nearKeyframes += *transformPointCloud(cornerCloudKeyFrames[keyNear], &copy_cloudKeyPoses6D->points[keyNear]);
        // Note: cloudKeyPoses6D stores T_w_b, while the clouds are in the lidar frame; building the icp submap needs the extrinsic T_b_lidar, see pointBodyToWorld
        *nearKeyframes += *transformPointCloud(copy_surfCloudKeyFrames[keyNear], &copy_cloudKeyPoses6D->points[keyNear],
                                               copy_offset_R_L_I, copy_offset_T_L_I); // fast-lio does no feature extraction; all points are treated as surf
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
        if (cloudKeyPoses3D->points.empty())
        {
            return;  // no keyframe published yet, so no extrinsic either
        }
        *copy_cloudKeyPoses3D = *cloudKeyPoses3D;
        *copy_cloudKeyPoses6D = *cloudKeyPoses6D;
        copy_surfCloudKeyFrames = surfCloudKeyFrames;
        copy_lidar_end_time = shared_lidar_end_time;
        copy_offset_R_L_I = shared_offset_R_L_I;
        copy_offset_T_L_I = shared_offset_T_L_I;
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
    Eigen::Affine3f tWrong = pclPointToAffine3f(copy_cloudKeyPoses6D->points[loopKeyCur]);
    // current frame pose after loop correction
    Eigen::Affine3f tCorrect = correctionLidarFrame * tWrong;
    pcl::getTranslationAndEulerAngles(tCorrect, x, y, z, roll, pitch, yaw); // pose of the previous frame relative to the current frame
    gtsam::Pose3 poseFrom = gtsam::Pose3(gtsam::Rot3::RzRyRx(roll, pitch, yaw), gtsam::Point3(x, y, z));
    // pose of the loop match frame
    gtsam::Pose3 poseTo = pclPointTogtsamPose3(copy_cloudKeyPoses6D->points[loopKeyPre]);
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

inline void dump_lio_state_to_log(FILE *fp)
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                            // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2));    // Pos
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                                 // omega
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2));    // Vel
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                                 // Acc
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));       // Bias_g
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));       // Bias_a
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a
    fprintf(fp, "\r\n");
    fflush(fp);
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
void pointBodyToWorld(PointType const *const pi, PointType *const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    // world <-- imu <-- lidar
    V3D p_global(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template <typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I * p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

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

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    for (int i = 0; i < points_history.size(); i++)
        _featsArray->push_back(points_history[i]);
}

// split the scene by the lidar FoV
BoxPointType LocalMap_Points; // ikd-tree: corners of the local map box
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear(); // clear the regions to remove
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world); // X-axis split point in the world frame
    V3D pos_LiD = pos_lid;                               // lidar position in the global frame

    // initialise the local map box corners, centred on the lidar position in the world frame
    if (!Localmap_Initialized)
    {
        for (int i = 0; i < 3; i++)
        {
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }

    float dist_to_map_edge[3][2]; // distance to the local map boundary in each direction
    bool need_move = false;
    for (int i = 0; i < 3; i++)
    {
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);

        // too close to the boundary in some direction: mark need_move
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
            need_move = true;
    }

    // nothing to remove: return
    if (!need_move)
        return;

    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points; // new local map corners
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD - 1)));
    for (int i = 0; i < 3; i++)
    {
        tmp_boxpoints = LocalMap_Points;
        // distance to the minimum corner of the box
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints); // remove the far boxes
        }
        else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE)
        {
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if (cub_needrm.size() > 0)
        kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg)
{
    mtx_buffer.lock();
    scan_count++;
    double preprocess_start_time = omp_get_wtime();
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
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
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

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;            // points to add to the ikd-tree
    PointVector PointNoNeedDownsample; // points added to the ikd-tree without downsampling
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);

    // decide by distance to the centre of the point's box whether downsampling is needed
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point;
            mid_point.x = floor(feats_down_world->points[i].x / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z / filter_size_map_min) * filter_size_map_min + 0.5 * filter_size_map_min;
            float dist = calc_dist(feats_down_world->points[i], mid_point); // distance of the current point to the box centre

            // check the nearest point's x, y, z distance to the centre to decide whether to downsample on insertion
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min)
            {
                PointNoNeedDownsample.push_back(feats_down_world->points[i]); // if all three distances exceed half the map grid size, no downsampling needed
                continue;
            }

            // check the distance of the current point's NUM_MATCH_POINTS neighbours to the box centre
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++)
            {
                if (points_near.size() < NUM_MATCH_POINTS)
                    break;
                if (calc_dist(points_near[readd_i], mid_point) < dist) // if a neighbour is closer to the centre than the current point, the current point is not added
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add)
                PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true); // added with downsampling
    ikdtree.Add_Points(PointNoNeedDownsample, false);      // added without downsampling
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudFull)         // convert the dense cloud from imu to world
{
    if (scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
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

void publish_effect_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld(
        new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i],
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = SecToStamp(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pubLaserCloudMap)
{
    sensor_msgs::msg::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = SecToStamp(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap->publish(laserCloudMap);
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
    auto P = kf.get_P();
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

    {
        std::lock_guard<std::mutex> lock(mtx);
        correctKeyPosesFromEstimate();
    }

    // filter pose kept relative to the last keyframe; T_c' = T_ln * T_lo^-1 * T_c
    state_ikfom state_updated = kf.get_x();
    const gtsam::Pose3 cur(gtsam::Rot3(state_updated.rot.toRotationMatrix()),
                           state_updated.pos);
    const gtsam::Pose3 corrected = lastAfter * lastBefore.inverse() * cur;
    state_updated.pos = corrected.translation();
    state_updated.rot = Eigen::Quaterniond(corrected.rotation().matrix());
    state_point = state_updated;
    kf.change_x(state_updated);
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
    for(int i = 0; i  < cloudKeyPoses6D->size(); i++){  
        pose_optimized.t =  Eigen::Vector3d(cloudKeyPoses6D->points[i].x, cloudKeyPoses6D->points[i].y, cloudKeyPoses6D->points[i].z  );
        pose_optimized.R = Exp(double(cloudKeyPoses6D->points[i].roll), double(cloudKeyPoses6D->points[i].pitch), double(cloudKeyPoses6D->points[i].yaw) );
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
      pcl::io::savePCDFileBinary(saveMapDirectory + "/trajectory.pcd", *cloudKeyPoses3D);                    // keyframe positions
      pcl::io::savePCDFileBinary(saveMapDirectory + "/transformations.pcd", *cloudKeyPoses6D);      // keyframe poses
      // extract the corner and plane points of past keyframes
    //   pcl::PointCloud<PointType>::Ptr globalCornerCloud(new pcl::PointCloud<PointType>());
    //   pcl::PointCloud<PointType>::Ptr globalCornerCloudDS(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalSurfCloud(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalSurfCloudDS(new pcl::PointCloud<PointType>());
      pcl::PointCloud<PointType>::Ptr globalMapCloud(new pcl::PointCloud<PointType>());

      // Note: when stitching the map, keyframes are in the lidar frame, while the keyframe poses fastlio stores in cloudKeyPoses6D are in the body frame, so
      //cloudKeyPoses6D must be converted to T_world_lidar. T_world_lidar = T_world_body * T_body_lidar, T_body_lidar is the extrinsic
      for (int i = 0; i < (int)cloudKeyPoses6D->size(); i++) {
            //   *globalCornerCloud += *transformPointCloud(cornerCloudKeyFrames[i],  &cloudKeyPoses6D->points[i]);
            *globalSurfCloud   += *transformPointCloud(surfCloudKeyFrames[i],    &cloudKeyPoses6D->points[i],
                                                       state_point.offset_R_L_I, state_point.offset_T_L_I);
            cout << "\r" << std::flush << "Processing feature cloud " << i << " of " << cloudKeyPoses6D->size() << " ...";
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
    builtin_interfaces::msg::Time timeLaserInfoStamp = SecToStamp(lidar_end_time);
    string odometryFrame = "camera_init";
    if (pubLaserCloudSurround->get_subscription_count() == 0)
        return;

    if (cloudKeyPoses3D->points.empty() == true)
        return;
    pcl::KdTreeFLANN<PointType>::Ptr kdtreeGlobalMap(new pcl::KdTreeFLANN<PointType>());
    ;
    pcl::PointCloud<PointType>::Ptr globalMapKeyPoses(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr globalMapKeyPosesDS(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr globalMapKeyFrames(new pcl::PointCloud<PointType>());
    pcl::PointCloud<PointType>::Ptr globalMapKeyFramesDS(new pcl::PointCloud<PointType>());

    // kdtree search for keyframes near the most recent keyframe
    std::vector<int> pointSearchIndGlobalMap;
    std::vector<float> pointSearchSqDisGlobalMap;
    mtx.lock();
    kdtreeGlobalMap->setInputCloud(cloudKeyPoses3D);
    kdtreeGlobalMap->radiusSearch(cloudKeyPoses3D->back(), globalMapVisualizationSearchRadius, pointSearchIndGlobalMap, pointSearchSqDisGlobalMap, 0);
    mtx.unlock();

    for (int i = 0; i < (int)pointSearchIndGlobalMap.size(); ++i)
        globalMapKeyPoses->push_back(cloudKeyPoses3D->points[pointSearchIndGlobalMap[i]]);
    // downsampling
    pcl::VoxelGrid<PointType> downSizeFilterGlobalMapKeyPoses;
    downSizeFilterGlobalMapKeyPoses.setLeafSize(globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity, globalMapVisualizationPoseDensity); // for global map visualization
    downSizeFilterGlobalMapKeyPoses.setInputCloud(globalMapKeyPoses);
    downSizeFilterGlobalMapKeyPoses.filter(*globalMapKeyPosesDS);
    // extract the feature clouds of the nearby keyframes
    for (int i = 0; i < (int)globalMapKeyPosesDS->size(); ++i)
    {
        // too far away
        if (pointDistance(globalMapKeyPosesDS->points[i], cloudKeyPoses3D->back()) > globalMapVisualizationSearchRadius)
                continue;
        int thisKeyInd = (int)globalMapKeyPosesDS->points[i].intensity;
        // *globalMapKeyFrames += *transformPointCloud(cornerCloudKeyFrames[thisKeyInd],  &cloudKeyPoses6D->points[thisKeyInd]);
        *globalMapKeyFrames += *transformPointCloud(surfCloudKeyFrames[thisKeyInd], &cloudKeyPoses6D->points[thisKeyInd],
                                                    state_point.offset_R_L_I, state_point.offset_T_L_I); //  fast_lio only use  surfCloud
    }
    // downsample and publish
    pcl::VoxelGrid<PointType> downSizeFilterGlobalMapKeyFrames;                                                                                   // for global map visualization
    downSizeFilterGlobalMapKeyFrames.setLeafSize(globalMapVisualizationLeafSize, globalMapVisualizationLeafSize, globalMapVisualizationLeafSize); // for global map visualization
    downSizeFilterGlobalMapKeyFrames.setInputCloud(globalMapKeyFrames);
    downSizeFilterGlobalMapKeyFrames.filter(*globalMapKeyFramesDS);
    publishCloud(pubLaserCloudSurround, globalMapKeyFramesDS, timeLaserInfoStamp, odometryFrame);
}

// build the H matrix
void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear();
    corr_normvect->clear();
    total_residual = 0.0;

/** closest surface search and residual computation **/
#ifdef MP_EN
    omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
    for (int i = 0; i < feats_down_size; i++) // check whether each point's neighbourhood fits the plane assumption
    {
        PointType &point_body = feats_down_body->points[i];   // lidar frame coordinates
        PointType &point_world = feats_down_world->points[i]; // world frame coordinates of the lidar point

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);                     // lidar frame coordinates
        V3D p_global(s.rot * (s.offset_R_L_I * p_body + s.offset_T_L_I) + s.pos); // world frame coordinates
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)        // if converged
        {
            /** Find the closest surfaces in the map **/
            // find 5 nearest points in the ikdtree (world frame) for the plane fit
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            // more than NUM_MATCH_POINTS neighbours and max distance <= 5: point_selected_surf = true
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false
                                                                                                                                : true;
        }

        // not a plane feature
        if (!point_selected_surf[i])
            continue;

        VF(4)  pabcd;          // plane parameters a b c d
        point_selected_surf[i] = false; // second plane point check
        // fit a local plane; returns whether there are inliers beyond the distance threshold
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            // plane distance
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm()); // criterion: 1 - 0.9 * (point-to-plane distance / point-to-lidar-origin distance)

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2; // intensity stores the point-to-plane residual
                res_last[i] = abs(pd2);             // residual, distance
            }
        }
    }

    effct_feat_num = 0; // number of valid matches

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i]; // plane feature points, body frame
            corr_normvect->points[effct_feat_num] = normvec->points[i];         // plane parameters, world frame
            total_residual += res_last[i];                                      // residual sum
            effct_feat_num++;
        }
    }

    if (effct_feat_num < 1)
    {
        ekfom_data.valid = false;
        RCLCPP_WARN(kLogger, "No Effective Points! \n");
        return;
    }

    res_mean_last = total_residual / effct_feat_num; // mean residual (distance)
    match_time += omp_get_wtime() - match_start;
    double solve_start_ = omp_get_wtime();

    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); // H dimensions
    ekfom_data.h.resize(effct_feat_num);                 // number of valid equations

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p = laserCloudOri->points[i]; // plane feature point, lidar frame
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat = fast_lio_sam::core::Skew(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I; // point coordinates in the current imu frame
        M3D point_crossmat;
        point_crossmat = fast_lio_sam::core::Skew(point_this); // skew-symmetric matrix of the point in the current imu frame

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z); // matched local normal vector, world frame

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() * norm_vec); // rotate the matched local normal into the imu frame, corr_normal_I
        V3D A(point_crossmat * C);           // residual derivative w.r.t. rotation: P(IMU)^ [R(imu <-- w) * normal_w]
        // add the data to the matrix
        if (extrinsic_est_en)
        {
            // B = lidar_p^ R(L <-- I) * corr_normal_I
            // B = lidar_p^ R(L <-- I) * R(I <-- W) * normal_W
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); // s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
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
    GetParam<double>(node, "cube_side_length", cube_len, 200);
    GetParam<float>(node, "mapping.det_range", DET_RANGE, 300.f);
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
    GetParam<bool>(node, "runtime_pos_log_enable", runtime_pos_log, 0);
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

    // visual ikdtree map
    GetParam<bool>(node, "visulize_IkdtreeMap", visulize_IkdtreeMap, false);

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

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;

    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG)*0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf)); // duplicate?
    memset(res_last, -1000.0f, sizeof(res_last));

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

    double epsi[23] = {0.001};
    fill(epsi, epsi + 23, 0.001);
    /// initialise; h_share_model defines the plane search and residual computation
    kf.init_dyn_share(fast_lio_sam::core::ProcessModel,
                      fast_lio_sam::core::ProcessModelJacobianX,
                      fast_lio_sam::core::ProcessModelJacobianW,
                      h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(), "w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"), ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"), ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"), ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~" << ROOT_DIR << " file opened" << endl;
    else
        cout << "~~~~" << ROOT_DIR << " doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    auto sub_pcl = node->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, 200000, standard_pcl_cbk);
    auto sub_imu = node->create_subscription<sensor_msgs::msg::Imu>(imu_topic, 200000, imu_cbk);
    auto pubLaserCloudFull = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100000);        // dense cloud in the world frame
    auto pubLaserCloudFull_body = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 100000);      // dense cloud in the body frame
    auto pubLaserCloudEffect = node->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 100000);         //  no used
    auto pubLaserCloudMap = node->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 100000);                    //  no used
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

            double t0, t1, t2, t3, t4, t5, match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time = 0;
            t0 = omp_get_wtime();

            // propagate with the imu data and lidar data to undistort the cloud; interval sampling or feature extraction already done
            // feats_undistort is the undistorted cloud, lidar frame
            const bool was_initialized = imu_processor->initialized();
            if (!imu_processor->Process(Measures, kf, *feats_undistort))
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
            state_point = kf.get_x();                                               // predicted body state after forward propagation
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I; // lidar position in the global frame

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(kLogger, "No point, skip this scan!\n");
                continue;
            }

            // check that the current lidar time is far enough from the earliest lidar time
            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? false : true;

            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment(); // re-centre the local map box on the lidar position in W and remove far points

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size(); // number of points in the current frame after downsampling

            /*** initialize the map kdtree ***/
            if (ikdtree.Root_Node == nullptr)
            {
                if (feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for (int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i])); // point into the world frame
                    }
                    // initialise the ikd-tree with the downsampled current frame in the world frame
                    ikdtree.Build(feats_down_world->points);
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();

            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(kLogger, "No point, skip this scan!\n");
                continue;
            }

            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            // lidar --> imu
            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose() << " " << ext_euler.transpose() << " " << state_point.offset_T_L_I.transpose() << " " << state_point.vel.transpose()
                     << " " << state_point.bg.transpose() << " " << state_point.ba.transpose() << " " << state_point.grav << endl;

            if (visulize_IkdtreeMap) // If you need to see map point, change to "if(1)"
            {
                PointVector().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
                publish_map(pubLaserCloudMap);
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();

            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time); // predict, update
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I; // lidar position in the world frame
            geoQuat.x = state_point.rot.coeffs()[0];                                // current imu attitude quaternion in the world frame
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            getCurPose(state_point); // update transformTobeMapped
            /*back end*/
            // 1. compute the pose change between the current and previous frame; if it is too small, not a keyframe, otherwise a keyframe
            // 2. add the lidar odometry, GPS and loop factors
            // 3. run the factor graph optimisation
            // 4. get the optimised pose and pose covariance of the current frame
            // 5. add to cloudKeyPoses3D and cloudKeyPoses6D, update transformTobeMapped, add the corner and plane points of the current keyframe
            saveKeyFramesAndFactor();
            // update the poses of all variable nodes in the factor graph, i.e. all past keyframe poses, update the odometry path, rebuild the ikdtree
            correctPoses();
            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped);
            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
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

            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1) / frame_num + (match_time) / frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1) / frame_num + (kdtree_incremental_time) / frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time + solve_H_time) / frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n", t1 - t0, aver_time_match, aver_time_solve, t3 - t1, t5 - t3, aver_time_consu, aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose() << " " << ext_euler.transpose() << " " << state_point.offset_T_L_I.transpose() << " " << state_point.vel.transpose()
                         << " " << state_point.bg.transpose() << " " << state_point.ba.transpose() << " " << state_point.grav << " " << feats_undistort->points.size() << endl;
                dump_lio_state_to_log(fp);
            }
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

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(), "w");
        fprintf(fp2, "time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0; i < time_log_counter; i++)
        {
            fprintf(fp2, "%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n", T1[i], s_plot[i], int(s_plot2[i]), s_plot3[i], s_plot4[i], int(s_plot5[i]), s_plot6[i], int(s_plot7[i]), int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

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
