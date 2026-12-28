#ifndef FAST_LIO_SAM_CORE_ESTIMATION_POINT_TO_PLANE_HPP_
#define FAST_LIO_SAM_CORE_ESTIMATION_POINT_TO_PLANE_HPP_

#include <optional>

#include <Eigen/Core>

#include "fast_lio_sam/core/common/point_types.hpp"
#include "fast_lio_sam/core/estimation/filter_state.hpp"
#include "fast_lio_sam/core/mapping/local_map.hpp"

namespace fast_lio_sam {
namespace core {

constexpr float kMaxPlaneError{0.1f};   // [m] largest distance of a map point to its fitted plane
constexpr double kPointVariance{0.001};     // [m^2] noise of one point-to-plane distance
// [m^2] least squared spread of the map points off their main line, summed over the points:
// chi-square with 6 DoF at 99.9%, times kPointVariance
constexpr double kMinSpreadOffLine{22.46 * kPointVariance};

using JacobianRow = Eigen::Matrix<double, 1, 12>;

// p_world = R * (R_LI * p_lidar + t_LI) + p
Eigen::Vector3d LidarToWorld(const state_ikfom &state, const Eigen::Vector3d &p_lidar);

// Plane (n, d) with n * x + d = 0 and |n| = 1 fitted to the first kNumMatchPoints points. Empty if
// there are fewer, if they could lie on a line (kMinSpreadOffLine), if the fit is not finite, or if
// a point is farther than kMaxPlaneError from it.
// A plane through the world origin (d = 0) cannot be represented exactly: the fit is then usually
// refused, but a plane with a wrong normal can pass the kMaxPlaneError check.
std::optional<Eigen::Vector4f> FitPlane(const ScanPoints &points);

// Signed distance [m] of a world point to the plane
float PlaneDist(const Eigen::Vector4f &plane, const ScanPoint &point);

// True if the distance [m] is small enough for a point measured at this range [m]
bool PassesGate(float distance, double range);

// Derivative of the plane distance w.r.t. position, rotation, extrinsic rotation and extrinsic
// translation (error state order of the filter); the extrinsic part is zero if not estimated
JacobianRow PlaneDistJacobian(const state_ikfom &state, const Eigen::Vector3d &p_lidar,
                              const Eigen::Vector3d &normal, bool estimate_extrinsic);

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_ESTIMATION_POINT_TO_PLANE_HPP_
