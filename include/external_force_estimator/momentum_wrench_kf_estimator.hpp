// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_WRENCH_KF_ESTIMATOR_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_WRENCH_KF_ESTIMATOR_HPP_

#include <memory>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include "external_force_estimator/interacting_multiple_model.hpp"
#include "external_force_estimator/model_order_estimator.hpp"
#include "external_force_estimator/momentum_dynamics.hpp"

namespace external_force_estimator
{

/**
 * Cartesian wrench momentum Kalman filter (docs/momentum_wrench_kf.md): the state is the generalized momentum and the
 * end-effector wrench in world-aligned axes, a random walk, with dp/dt = u + J_W^T F; the measurement is the momentum
 * M(q) v. The filter estimates the wrench directly, with its covariance, and no projection; the external joint torque
 * it reports is the one the wrench explains, J^T F. With multipleModel.enabled it runs as an interacting multiple model
 * of a hold model (the random walk of the parameters) and a step model whose wrench prior is the momentum noise mapped
 * to the wrench (docs/math/06_multiple_model.md). Declares only this estimator's parameters
 * (config/momentum_wrench_kf_parameter.yaml).
 */
class MomentumWrenchKfEstimator : public ModelOrderEstimator
{
public:
  MomentumWrenchKfEstimator();

  bool providesCovariance() const override { return true; }
  void configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node) override;
  void reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau) override;
  const ExternalWrenchEstimate & update(
    const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt) override;

private:
  /// The input map G = J_W^T and the measurement covariance R at the last evaluation of the dynamics.
  void evaluate();
  /// The wrench, external torque, their standard deviations and the diagnostics from the filter state.
  void fillEstimate();
  /// The priors of the step and ramp models over a step of h seconds, with W = J_W R^-1 J_W^T + delta I: the step
  /// model's wrench spectral density w_s^4 h W^-1 and the ramp model's wrench-rate spectral density w_r^6 h W^-1.
  void setModelPriors(double h);

  std::unique_ptr<MomentumDynamics> dynamics_;
  std::unique_ptr<InteractingMultipleModel> filter_;  // the hold model; then the step and the ramp models
  Eigen::VectorXd torque_bias_;
  Eigen::VectorXd momentum_variance_;  // floor of R
  Eigen::VectorXd velocity_variance_;
  double sigma_min_threshold_{0.0};
  double step_bandwidth_{0.0};  // [rad/s]; 0 without the step model
  double ramp_bandwidth_{0.0};  // [rad/s]; 0 without the ramp model
  bool initialized_{false};

  Eigen::VectorXd input_previous_;  // u = tau - bias - beta
  Eigen::VectorXd input_;
  Eigen::MatrixXd map_previous_;    // G = J_W^T, nv x 6
  Eigen::MatrixXd map_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> world_jacobian_;  // LOCAL_WORLD_ALIGNED
  Eigen::MatrixXd measurement_covariance_;
  Eigen::MatrixXd velocity_covariance_map_;  // M diag(velocity_variance)
  Eigen::Matrix<double, 6, 6> to_local_;     // blkdiag(R^T, R^T): world-aligned to end-effector axes
  Eigen::Matrix<double, 6, 6> wrench_covariance_;  // end-effector axes
  Eigen::MatrixXd torque_covariance_map_;          // J^T P_F, nv x 6
  Eigen::LDLT<Eigen::MatrixXd> measurement_ldlt_;   // of R
  Eigen::MatrixXd noise_weighted_map_;             // R^-1 J_W^T, nv x 6
  Eigen::Matrix<double, 6, 6> wrench_information_;  // J_W R^-1 J_W^T + delta I
  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> information_ldlt_;
  Eigen::MatrixXd step_noise_;                     // 6 x 6
  Eigen::MatrixXd ramp_noise_;                     // 6 x 6
  ExternalWrenchEstimate model_estimate_;  // model order
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_WRENCH_KF_ESTIMATOR_HPP_
