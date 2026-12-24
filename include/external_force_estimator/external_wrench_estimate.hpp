// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_WRENCH_ESTIMATE_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_WRENCH_ESTIMATE_HPP_

#include <Eigen/Core>

namespace external_force_estimator
{

/// What an external force estimator gives: the external joint torque and the end-effector wrench that explains it.
struct ExternalWrenchEstimate
{
  Eigen::VectorXd external_joint_torque;                                  //!< [N m], one entry per joint
  Eigen::Matrix<double, 6, 1> wrench{Eigen::Matrix<double, 6, 1>::Zero()};  //!< [force; torque] in the EE frame
  double observer_residual_norm{0.0};       //!< |external_joint_torque| [N m]
  double jacobian_sigma_min{0.0};           //!< smallest singular value of the EE Jacobian
  double jacobian_condition_number{0.0};    //!< its condition number
  double projection_error{0.0};             //!< |external_joint_torque - J^T wrench| [N m]
  double relative_projection_error{0.0};    //!< projection_error / observer_residual_norm
  bool valid{false};                        //!< the wrench explains the external torque

  // Only from the estimators with a covariance (Kalman filters); left empty, or zero, by the others.
  Eigen::VectorXd external_joint_torque_std;                                  //!< [N m], one entry per joint
  Eigen::Matrix<double, 6, 1> wrench_std{Eigen::Matrix<double, 6, 1>::Zero()};  //!< [N; N m] in the EE frame
  double normalized_innovation_squared{0.0};  //!< e^T S^-1 e of the last update; chi-square with nv dof if consistent
  double step_probability{0.0};  //!< probability of the step model of a multiple-model filter; 0 for one model
  double ramp_probability{0.0};  //!< probability of the ramp model of a multiple-model filter; 0 without one
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_WRENCH_ESTIMATE_HPP_
