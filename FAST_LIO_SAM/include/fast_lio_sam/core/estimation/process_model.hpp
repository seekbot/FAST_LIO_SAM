#ifndef FAST_LIO_SAM_CORE_ESTIMATION_PROCESS_MODEL_HPP_
#define FAST_LIO_SAM_CORE_ESTIMATION_PROCESS_MODEL_HPP_

#include <Eigen/Core>

#include "fast_lio_sam/core/estimation/filter_state.hpp"

namespace fast_lio_sam {
namespace core {

constexpr double kGyroNoiseVar = 0.0001;        // ng: [(rad/s)^2] gyroscope white noise
constexpr double kAccNoiseVar = 0.0001;         // na: [(m/s^2)^2] accelerometer white noise
constexpr double kGyroBiasNoiseVar = 0.00001;   // nbg: [(rad/s^2)^2] gyroscope bias random walk
constexpr double kAccBiasNoiseVar = 0.00001;    // nba: [(m/s^3)^2] accelerometer bias random walk

// Process noise covariance Q (12 x 12, diagonal: ng, na, nbg, nba)
MTK::get_cov<process_noise_ikfom>::type ProcessNoiseCovariance();

// Continuous-time state derivative f(x, u) (24 x 1), passed to IKFoM by pointer
Eigen::Matrix<double, 24, 1> ProcessModel(state_ikfom &s, const input_ikfom &in);

// Jacobian of f w.r.t the error state (24 x 23)
Eigen::Matrix<double, 24, 23> ProcessModelJacobianX(state_ikfom &s, const input_ikfom &in);

// Jacobian of f w.r.t the process noise (24 x 12)
Eigen::Matrix<double, 24, 12> ProcessModelJacobianW(state_ikfom &s, const input_ikfom &in);

}  // namespace core
}  // namespace fast_lio_sam

#endif  // FAST_LIO_SAM_CORE_ESTIMATION_PROCESS_MODEL_HPP_
