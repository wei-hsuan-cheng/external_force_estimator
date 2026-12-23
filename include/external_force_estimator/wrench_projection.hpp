// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__WRENCH_PROJECTION_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__WRENCH_PROJECTION_HPP_

#include <Eigen/Core>

#include "external_force_estimator/external_wrench_estimate.hpp"

namespace external_force_estimator
{

/// Per-joint vectors are in the order of the Pinocchio model.
struct WrenchProjectionSettings
{
  Eigen::VectorXd joint_torque_std_dev;
  double damping_min{0.01};
  double damping_high{0.5};
  double sigma_min_threshold{0.03};
  double relative_projection_error_threshold{0.3};
};

/**
 * The end-effector wrench F that explains an external joint torque tau_ext = J^T F, by damped weighted least squares
 * (docs/momentum_observer.md): F = (J W J^T + lambda^2 I)^-1 J W tau_ext with W = diag(1 / jointTorqueStdDev^2), and
 * lambda = dampingHigh below sigmaMinThreshold, else dampingMin. The estimate is valid when the fraction of tau_ext
 * that F leaves unexplained is at most relativeProjectionErrorThreshold.
 */
class WrenchProjection
{
public:
  WrenchProjection(Eigen::Index nv, WrenchProjectionSettings settings);

  /// Fill the external joint torque, wrench, diagnostics and validity of the estimate.
  void project(
    const Eigen::Matrix<double, 6, Eigen::Dynamic> & jacobian,
    const Eigen::VectorXd & externalJointTorque,
    ExternalWrenchEstimate & estimate);

  /// The linear map A of the last projection, F = A tau_ext (6 x nv), e.g. to propagate a covariance: P_F = A P A^T.
  const Eigen::Matrix<double, 6, Eigen::Dynamic> & lastMap();

private:
  WrenchProjectionSettings settings_;
  Eigen::VectorXd inverse_torque_variance_;
  Eigen::VectorXd predicted_residual_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> weighted_jacobian_;
  Eigen::Matrix<double, 6, 6> lhs_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> map_;
  bool map_current_{false};
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__WRENCH_PROJECTION_HPP_
