#include "fast_lio_sam/ros/lidar_conversion.hpp"

#include <stdexcept>
#include <string>

#include <pcl_conversions/pcl_conversions.h>

namespace fast_lio_sam {
namespace ros {
namespace {

template <typename PointT>
void Preprocess(const sensor_msgs::msg::PointCloud2 &msg,
                const core::LidarPreprocessor &preprocessor, core::ScanCloud &out) {
    pcl::PointCloud<PointT> scan;
    pcl::fromROSMsg(msg, scan);
    preprocessor.Process(scan, out);
}

}  // namespace

bool IsSupportedLidar(const int lidar_type) {
    return lidar_type == kVelodyne || lidar_type == kOuster ||
           lidar_type == kRobosense || lidar_type == kSnapshot;
}

void PreprocessScan(const sensor_msgs::msg::PointCloud2 &msg, const int lidar_type,
                    const core::LidarPreprocessor &preprocessor, core::ScanCloud &out) {
    switch (lidar_type) {
        case kVelodyne:
            Preprocess<core::VelodynePoint>(msg, preprocessor, out);
            break;
        case kOuster:
            Preprocess<core::OusterPoint>(msg, preprocessor, out);
            break;
        case kRobosense:
            Preprocess<core::RobosensePoint>(msg, preprocessor, out);
            break;
        case kSnapshot:
            Preprocess<pcl::PointXYZI>(msg, preprocessor, out);
            break;
        default:
            throw std::invalid_argument("unsupported lidar_type " + std::to_string(lidar_type));
    }
}

}  // namespace ros
}  // namespace fast_lio_sam
