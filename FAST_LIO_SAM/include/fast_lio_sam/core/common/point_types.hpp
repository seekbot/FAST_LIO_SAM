#ifndef FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_
#define FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>

namespace fast_lio_sam {
namespace core {

// Point of a preprocessed scan; curvature holds the time since the scan stamp [ms]
using ScanPoint = pcl::PointXYZINormal;
using ScanCloud = pcl::PointCloud<ScanPoint>;

// Pose with its time: R = Rz(yaw) * Ry(pitch) * Rx(roll).
// Keyframes are saved like this as transformations.pcd.
struct EIGEN_ALIGN16 PosePoint {
    PCL_ADD_POINT4D;
    float intensity;    // keyframe index
    float roll;         // [rad]
    float pitch;        // [rad]
    float yaw;          // [rad]
    double time;        // [s]
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace core
}  // namespace fast_lio_sam

POINT_CLOUD_REGISTER_POINT_STRUCT(fast_lio_sam::core::PosePoint,
                                  (float, x, x)(float, y, y)(float, z, z)
                                  (float, intensity, intensity)
                                  (float, roll, roll)(float, pitch, pitch)(float, yaw, yaw)
                                  (double, time, time))

#endif  // FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_
