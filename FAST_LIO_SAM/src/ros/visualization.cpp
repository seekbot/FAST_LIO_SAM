#include "fast_lio_sam/ros/visualization.hpp"

#include <cstddef>

#include <pcl_conversions/pcl_conversions.h>
#include <tf2/LinearMath/Quaternion.h>

#include "fast_lio_sam/ros/message_conversion.hpp"

namespace fast_lio_sam {
namespace ros {
namespace {

using visualization_msgs::msg::Marker;

core::ScanPoint At(const Eigen::Vector3d &position, const float intensity) {
    core::ScanPoint pt;
    pt.x = position.x();
    pt.y = position.y();
    pt.z = position.z();
    pt.intensity = intensity;
    return pt;
}

geometry_msgs::msg::Point ToPointMsg(const core::PosePoint &pose) {
    geometry_msgs::msg::Point pt;
    pt.x = pose.x;
    pt.y = pose.y;
    pt.z = pose.z;
    return pt;
}

Marker LoopMarker(const double time, const std::string &ns, const int id, const int type) {
    Marker marker;
    marker.header.frame_id = kMapFrame;
    marker.header.stamp = SecToStamp(time);
    marker.action = Marker::ADD;
    marker.type = type;
    marker.ns = ns;
    marker.id = id;
    marker.pose.orientation.w = 1;
    marker.color.a = 1;
    return marker;
}

}  // namespace

sensor_msgs::msg::PointCloud2 ToCloudMsg(const core::ScanCloud &cloud, const double time,
                                         const std::string &frame) {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = SecToStamp(time);
    msg.header.frame_id = frame;
    return msg;
}

nav_msgs::msg::Path KeyframePath(const core::PoseCloud &poses, const double time) {
    nav_msgs::msg::Path path;
    path.header.stamp = SecToStamp(time);
    path.header.frame_id = kMapFrame;
    for (const core::PosePoint &pose : poses) {
        geometry_msgs::msg::PoseStamped stamped;
        stamped.header.stamp = SecToStamp(pose.time);
        stamped.header.frame_id = kMapFrame;
        stamped.pose.position = ToPointMsg(pose);
        tf2::Quaternion q;
        q.setRPY(pose.roll, pose.pitch, pose.yaw);
        stamped.pose.orientation.x = q.x();
        stamped.pose.orientation.y = q.y();
        stamped.pose.orientation.z = q.z();
        stamped.pose.orientation.w = q.w();
        path.poses.push_back(stamped);
    }
    return path;
}

visualization_msgs::msg::MarkerArray LoopMarkers(const core::LoopPass &pass) {
    Marker nodes = LoopMarker(pass.scan_time, "loop_nodes", 0, Marker::SPHERE_LIST);
    nodes.scale.x = 0.3;
    nodes.scale.y = 0.3;
    nodes.scale.z = 0.3;
    nodes.color.r = 0;
    nodes.color.g = 0.8;
    nodes.color.b = 1;
    Marker edges = LoopMarker(pass.scan_time, "loop_edges", 1, Marker::LINE_LIST);
    edges.scale.x = 0.1;
    edges.color.r = 0.9;
    edges.color.g = 0.9;
    edges.color.b = 0;

    for (const auto &[newer, older] : pass.loops) {
        for (const int key : {newer, older}) {
            const geometry_msgs::msg::Point point = ToPointMsg(pass.keyframes.poses[key]);
            nodes.points.push_back(point);
            edges.points.push_back(point);
        }
    }
    visualization_msgs::msg::MarkerArray markers;
    markers.markers = {nodes, edges};
    return markers;
}

core::ScanCloud ToImuFrame(const core::ScanCloud &scan, const core::state_ikfom &state) {
    core::ScanCloud out;
    out.reserve(scan.size());
    for (const core::ScanPoint &point : scan) {
        const Eigen::Vector3d p_lidar(point.x, point.y, point.z);
        out.push_back(At(state.offset_R_L_I * p_lidar + state.offset_T_L_I, point.intensity));
    }
    return out;
}

core::ScanCloud ToMapFrame(const core::ScanCloud &scan, const core::state_ikfom &state) {
    core::ScanCloud out;
    out.reserve(scan.size());
    for (const core::ScanPoint &point : scan) {
        const Eigen::Vector3d p_lidar(point.x, point.y, point.z);
        const Eigen::Vector3d p_map =
            state.rot * (state.offset_R_L_I * p_lidar + state.offset_T_L_I) + state.pos;
        out.push_back(At(p_map, point.intensity));
    }
    return out;
}

}  // namespace ros
}  // namespace fast_lio_sam
