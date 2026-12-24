// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/model_order_estimator.hpp"

namespace external_force_estimator
{

Eigen::VectorXd ModelOrderEstimator::perJoint(
  const std::vector<double> & values, double fallback, const std::string & name) const
{
  const std::vector<double> ordered = model_->toModelOrder(values, name);
  if (ordered.empty()) {
    return Eigen::VectorXd::Constant(static_cast<Eigen::Index>(model_->size()), fallback);
  }
  return Eigen::Map<const Eigen::VectorXd>(ordered.data(), static_cast<Eigen::Index>(ordered.size()));
}

void ModelOrderEstimator::allocate()
{
  const auto n = static_cast<Eigen::Index>(model_->size());
  q_ = Eigen::VectorXd::Zero(n);
  v_ = Eigen::VectorXd::Zero(n);
  tau_ = Eigen::VectorXd::Zero(n);
  estimate_ = ExternalWrenchEstimate{};
  estimate_.external_joint_torque = Eigen::VectorXd::Zero(n);
  if (providesCovariance()) {
    estimate_.external_joint_torque_std = Eigen::VectorXd::Zero(n);
  }
}

void ModelOrderEstimator::toModel(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau)
{
  if (!model_) {
    throw std::logic_error(name() + " is not configured.");
  }
  const auto n = static_cast<Eigen::Index>(model_->size());
  if (q.size() != n || v.size() != n || tau.size() != n) {
    throw std::invalid_argument(name() + " sample dimensions do not match jointNames.");
  }
  model_->toModel(q, q_);
  model_->toModel(v, v_);
  model_->toModel(tau, tau_);
}

const ExternalWrenchEstimate & ModelOrderEstimator::toJoints(const ExternalWrenchEstimate & estimate)
{
  model_->toJoints(estimate.external_joint_torque, estimate_.external_joint_torque);
  estimate_.wrench = estimate.wrench;
  estimate_.observer_residual_norm = estimate.observer_residual_norm;
  estimate_.jacobian_sigma_min = estimate.jacobian_sigma_min;
  estimate_.jacobian_condition_number = estimate.jacobian_condition_number;
  estimate_.projection_error = estimate.projection_error;
  estimate_.relative_projection_error = estimate.relative_projection_error;
  estimate_.valid = estimate.valid;
  if (estimate.external_joint_torque_std.size() == estimate_.external_joint_torque_std.size() &&
      estimate_.external_joint_torque_std.size() > 0) {
    model_->toJoints(estimate.external_joint_torque_std, estimate_.external_joint_torque_std);
  }
  estimate_.wrench_std = estimate.wrench_std;
  estimate_.normalized_innovation_squared = estimate.normalized_innovation_squared;
  estimate_.step_probability = estimate.step_probability;
  estimate_.ramp_probability = estimate.ramp_probability;
  return estimate_;
}

}  // namespace external_force_estimator
