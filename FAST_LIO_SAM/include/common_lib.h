#ifndef COMMON_LIB_H
#define COMMON_LIB_H

#include <Eigen/Eigen>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <cmath>
#include <deque>
#include <nav_msgs/msg/odometry.hpp>

#include "fast_lio_sam/core/common/measurement.hpp"
#include "fast_lio_sam/core/estimation/filter_state.hpp"
#include "fast_lio_sam/core/estimation/so3_math.hpp"

using namespace std;
using namespace Eigen;

// core names used by the node code that has not been moved yet
using fast_lio_sam::core::Exp;
using fast_lio_sam::core::Log;
using fast_lio_sam::core::MeasureGroup;
using fast_lio_sam::core::SO3ToEuler;
using fast_lio_sam::core::input_ikfom;
using fast_lio_sam::core::state_ikfom;
using fast_lio_sam::core::S2;
using fast_lio_sam::core::SO3;
using fast_lio_sam::core::vect3;

#define USE_IKFOM

#define PI_M (3.14159265358)
#define G_m_s2 (9.81)         // Gravaty const in GuangDong/China
#define DIM_STATE (18)        // Dimension of states (Let Dim(SO(3)) = 3)
#define DIM_PROC_N (12)       // Dimension of process noise (Let Dim(SO(3)) = 3)
#define CUBE_LEN  (6.0)
#define INIT_COV   (1)
#define MAX_MEAS_DIM        (10000)

#define VEC_FROM_ARRAY(v)        v[0],v[1],v[2]
#define MAT_FROM_ARRAY(v)        v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7],v[8]
#define CONSTRAIN(v,min,max)     ((v>min)?((v<max)?v:max):min)
#define ARRAY_FROM_EIGEN(mat)    mat.data(), mat.data() + mat.rows() * mat.cols()
#define STD_VEC_FROM_EIGEN(mat)  vector<decltype(mat)::Scalar> (mat.data(), mat.data() + mat.rows() * mat.cols())
#define DEBUG_FILE_DIR(name)     (string(string(ROOT_DIR) + "Log/"+ name))

typedef pcl::PointXYZINormal PointType;
typedef pcl::PointCloud<PointType> PointCloudXYZI;
typedef Vector3d V3D;
typedef Matrix3d M3D;
typedef Vector3f V3F;
typedef Matrix3f M3F;

#define MD(a,b)  Matrix<double, (a), (b)>
#define VD(a)    Matrix<double, (a), 1>
#define MF(a,b)  Matrix<float, (a), (b)>
#define VF(a)    Matrix<float, (a), 1>

inline const M3D Eye3d(M3D::Identity());
inline const M3F Eye3f(M3F::Identity());
inline const V3D Zero3d(0, 0, 0);
inline const V3F Zero3f(0, 0, 0);

template<typename T>
T rad2deg(T radians)
{
  return radians * 180.0 / PI_M;
}

template<typename T>
T deg2rad(T degrees)
{
  return degrees * PI_M / 180.0;
}

#endif
