#ifndef FAST_LIO_SAM_CORE_ESTIMATION_SO3_MATH_HPP_
#define FAST_LIO_SAM_CORE_ESTIMATION_SO3_MATH_HPP_

#include <cmath>
#include <Eigen/Core>

namespace fast_lio_sam {
namespace core {

// Skew-symmetric matrix of v: Skew(v) * w = v x w
template <typename T>
Eigen::Matrix<T, 3, 3> Skew(const Eigen::Matrix<T, 3, 1> &v) {
    Eigen::Matrix<T, 3, 3> m;
    m << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
    return m;
}

// Rotation by angle [rad] about a unit axis (Rodrigues' formula)
template <typename T>
Eigen::Matrix<T, 3, 3> AxisAngle(const Eigen::Matrix<T, 3, 1> &axis, const T angle) {
    const Eigen::Matrix<T, 3, 3> k = Skew(axis);
    return Eigen::Matrix<T, 3, 3>::Identity() + std::sin(angle) * k +
           (1.0 - std::cos(angle)) * k * k;
}

// Rotation after turning at angular velocity ang_vel [rad/s] for dt [s]
template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const Eigen::Matrix<T, 3, 1> &ang_vel, const T dt) {
    const T norm = ang_vel.norm();
    if (norm <= 0.0000001) {
        return Eigen::Matrix<T, 3, 3>::Identity();
    }
    return AxisAngle<T>(ang_vel / norm, norm * dt);
}

// Rotation matrix of the rotation vector (v1, v2, v3) [rad]
template <typename T>
Eigen::Matrix<T, 3, 3> Exp(const T v1, const T v2, const T v3) {
    const T norm = std::sqrt(v1 * v1 + v2 * v2 + v3 * v3);
    if (norm <= 0.00001) {
        return Eigen::Matrix<T, 3, 3>::Identity();
    }
    return AxisAngle<T>(Eigen::Matrix<T, 3, 1>(v1 / norm, v2 / norm, v3 / norm), norm);
}

// Rotation vector [rad] of a rotation matrix
template <typename T>
Eigen::Matrix<T, 3, 1> Log(const Eigen::Matrix<T, 3, 3> &rot) {
    const T theta = (rot.trace() > 3.0 - 1e-6) ? 0.0 : std::acos(0.5 * (rot.trace() - 1));
    const Eigen::Matrix<T, 3, 1> k(rot(2, 1) - rot(1, 2), rot(0, 2) - rot(2, 0),
                                   rot(1, 0) - rot(0, 1));
    return (std::abs(theta) < 0.001) ? (0.5 * k) : (0.5 * theta / std::sin(theta) * k);
}

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_ESTIMATION_SO3_MATH_HPP_
