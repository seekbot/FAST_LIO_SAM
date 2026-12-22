#ifndef FAST_LIO_SAM_CORE_PREPROCESSING_RAW_POINTS_HPP_
#define FAST_LIO_SAM_CORE_PREPROCESSING_RAW_POINTS_HPP_

#include <cstdint>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>

namespace fast_lio_sam {
namespace core {

// Raw point layouts below: field names and time units are those upstream expects from each driver,
// not properties of the sensor. Ouster and RoboSense are untested on real hardware.
struct EIGEN_ALIGN16 VelodynePoint {
    PCL_ADD_POINT4D;
    float intensity;
    float time;  // [us] since the scan stamp; 0 on the last point: not given
    uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 RobosensePoint {
    PCL_ADD_POINT4D;
    float intensity;    // message field "curvature" (upstream's mapping)
    float time;         // [us] message field "normal_x" (upstream's mapping)
    uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct EIGEN_ALIGN16 OusterPoint {
    PCL_ADD_POINT4D;
    float intensity;
    uint32_t t;     // [ns] since the scan stamp
    uint16_t reflectivity;
    uint8_t ring;
    uint16_t ambient;
    uint32_t range;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

}  // namespace core
}  // namespace fast_lio_sam

POINT_CLOUD_REGISTER_POINT_STRUCT(fast_lio_sam::core::VelodynePoint,
                                  (float, x, x)(float, y, y)(float, z, z)
                                  (float, intensity, intensity)
                                  (float, time, time)(uint16_t, ring, ring))

POINT_CLOUD_REGISTER_POINT_STRUCT(fast_lio_sam::core::RobosensePoint,
                                  (float, x, x)(float, y, y)(float, z, z)
                                  (float, intensity, curvature)
                                  (float, time, normal_x)(uint16_t, ring, ring))

POINT_CLOUD_REGISTER_POINT_STRUCT(fast_lio_sam::core::OusterPoint,
                                  (float, x, x)(float, y, y)(float, z, z)
                                  (float, intensity, intensity)(uint32_t, t, t)
                                  (uint16_t, reflectivity, reflectivity)
                                  (uint8_t, ring, ring)(uint16_t, ambient, ambient)(uint32_t, range, range))

#endif  // FAST_LIO_SAM_CORE_PREPROCESSING_RAW_POINTS_HPP_
