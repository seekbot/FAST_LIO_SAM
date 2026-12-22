#ifndef FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_
#define FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace fast_lio_sam {
namespace core {

// Point of a preprocessed scan; curvature holds the time since the scan stamp [ms]
using ScanPoint = pcl::PointXYZINormal;
using ScanCloud = pcl::PointCloud<ScanPoint>;

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_COMMON_POINT_TYPES_HPP_
