#include "fast_lio_sam/core/estimation/point_to_plane.hpp"

#include <cmath>

#include <Eigen/Eigenvalues>
#include <Eigen/QR>

#include "fast_lio_sam/core/estimation/so3_math.hpp"

namespace fast_lio_sam {
namespace core {
namespace {

// False if the points could lie on a line: the plane could then turn freely around it
bool SpreadsBeyondLine(const ScanPoints &points) {
    Eigen::Matrix<double, kNumMatchPoints, 3> offsets;
    for (int i = 0; i < kNumMatchPoints; i++) {
        offsets.row(i) << points[i].x, points[i].y, points[i].z;
    }
    const Eigen::RowVector3d mean = offsets.colwise().mean();
    offsets.rowwise() -= mean;
    const Eigen::Matrix3d scatter = offsets.transpose() * offsets;
    if (!scatter.allFinite()) {
        return false;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(scatter, Eigen::EigenvaluesOnly);
    if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
        return false;
    }
    const Eigen::Vector3d spread = solver.eigenvalues().cwiseMax(0.0);  // smallest first
    return spread(0) + spread(1) >= kMinSpreadOffLine;
}

}  // namespace

Eigen::Vector3d LidarToWorld(const state_ikfom &state, const Eigen::Vector3d &p_lidar) {
    return state.rot * (state.offset_R_L_I * p_lidar + state.offset_T_L_I) + state.pos;
}

std::optional<Eigen::Vector4f> FitPlane(const ScanPoints &points) {
    if (points.size() < kNumMatchPoints) {
        return std::nullopt;
    }
    if (!SpreadsBeyondLine(points)) {
        return std::nullopt;
    }
    // n * x + d = 0 divided by d: a * x = -1 with a = n / d, one row per point
    Eigen::Matrix<float, kNumMatchPoints, 3> coords;
    for (int i = 0; i < kNumMatchPoints; i++) {
        coords.row(i) << points[i].x, points[i].y, points[i].z;
    }
    const Eigen::Matrix<float, kNumMatchPoints, 1> rhs =
        Eigen::Matrix<float, kNumMatchPoints, 1>::Constant(-1.0f);
    const Eigen::Vector3f a = coords.colPivHouseholderQr().solve(rhs);

    const float norm = a.norm();
    if (!std::isfinite(norm) || norm <= 0.0f) {
        return std::nullopt;
    }
    const Eigen::Vector4f plane(a(0) / norm, a(1) / norm, a(2) / norm, 1.0 / norm);
    if (!plane.allFinite()) {
        return std::nullopt;
    }
    for (int i = 0; i < kNumMatchPoints; i++) {
        if (std::fabs(PlaneDist(plane, points[i])) > kMaxPlaneError) {
            return std::nullopt;
        }
    }
    return plane;
}

float PlaneDist(const Eigen::Vector4f &plane, const ScanPoint &point) {
    return plane(0) * point.x + plane(1) * point.y + plane(2) * point.z + plane(3);
}

bool PassesGate(const float distance, const double range) {
    const float score = 1 - 0.9 * std::fabs(distance) / std::sqrt(range);
    return score > 0.9;     // |distance| < 0.111 * sqrt(range)
}

JacobianRow PlaneDistJacobian(const state_ikfom &state, const Eigen::Vector3d &p_lidar,
                              const Eigen::Vector3d &normal, const bool estimate_extrinsic) {
    const Eigen::Vector3d p_imu = state.offset_R_L_I * p_lidar + state.offset_T_L_I;
    const Eigen::Vector3d normal_imu = state.rot.conjugate() * normal;
    JacobianRow row = JacobianRow::Zero();
    row.segment<3>(0) = normal;
    row.segment<3>(3) = Skew(p_imu) * normal_imu;
    if (estimate_extrinsic) {
        row.segment<3>(6) = Skew(p_lidar) * state.offset_R_L_I.conjugate() * normal_imu;
        row.segment<3>(9) = normal_imu;
    }
    return row;
}

}  // namespace core
}  // namespace fast_lio_sam
