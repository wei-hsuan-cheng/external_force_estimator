// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DKF_ESTIMATOR_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DKF_ESTIMATOR_HPP_

#include <memory>

#include <Eigen/Core>

#include "external_force_estimator/model_order_estimator.hpp"
#include "external_force_estimator/momentum_dynamics.hpp"
#include "external_force_estimator/momentum_kalman_filter.hpp"
#include "external_force_estimator/wrench_projection.hpp"

namespace external_force_estimator
{

/**
 * Joint-space momentum disturbance Kalman filter (docs/momentum_dkf.md): the state is the generalized momentum and
 * the external joint torque, a random walk; the measurement is the momentum M(q) v. The external torque goes through
 * the wrench projection of the momentum observer, and its covariance with it. Declares only this estimator's
 * parameters (config/momentum_dkf_parameter.yaml).
 */
class MomentumDkfEstimator : public ModelOrderEstimator
{
public:
  MomentumDkfEstimator();

  bool providesCovariance() const override { return true; }
  void configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node) override;
  void reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau) override;
  const ExternalWrenchEstimate & update(
    const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt) override;

private:
  void updateMeasurementCovariance();
  void fillCovariance();

  std::unique_ptr<MomentumDynamics> dynamics_;
  std::unique_ptr<WrenchProjection> projection_;
  std::unique_ptr<MomentumKalmanFilter> filter_;
  Eigen::VectorXd torque_bias_;
  Eigen::VectorXd momentum_variance_;  // floor of R
  Eigen::VectorXd velocity_variance_;
  bool initialized_{false};

  Eigen::VectorXd input_previous_;  // u = tau - bias - beta
  Eigen::VectorXd input_;
  Eigen::MatrixXd identity_;        // G
  Eigen::MatrixXd measurement_covariance_;
  Eigen::MatrixXd velocity_covariance_map_;  // M diag(velocity_variance)
  Eigen::VectorXd disturbance_;
  Eigen::Matrix<double, 6, 6> wrench_covariance_;
  ExternalWrenchEstimate model_estimate_;  // model order
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DKF_ESTIMATOR_HPP_
