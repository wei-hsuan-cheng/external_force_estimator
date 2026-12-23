// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_dkf_estimator.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "external_force_estimator/momentum_dkf_parameters.hpp"

namespace external_force_estimator
{

MomentumDkfEstimator::MomentumDkfEstimator() : ModelOrderEstimator("momentum_dkf") {}

void MomentumDkfEstimator::configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  const auto p = momentum_dkf::ParamListener(node).get_params();
  configureCommon(p);
  const auto n = static_cast<Eigen::Index>(model_->size());

  torque_bias_ = perJoint(p.torqueBias, 0.0, "torqueBias");
  const Eigen::VectorXd momentum_std = perJoint(p.momentumMeasurementStdDev, 1.0e-3, "momentumMeasurementStdDev");
  const Eigen::VectorXd velocity_std = perJoint(p.velocityStdDev, 0.0, "velocityStdDev");
  if (!torque_bias_.allFinite() || !momentum_std.allFinite() || (momentum_std.array() <= 0.0).any() ||
      !velocity_std.allFinite() || (velocity_std.array() < 0.0).any()) {
    throw std::invalid_argument(
      "momentum_dkf needs a finite torqueBias, momentumMeasurementStdDev > 0 and velocityStdDev >= 0.");
  }
  momentum_variance_ = momentum_std.array().square();
  velocity_variance_ = velocity_std.array().square();

  MomentumKalmanFilterSettings filter;
  filter.momentum_process_noise = perJoint(p.momentumProcessNoise, 0.0, "momentumProcessNoise");
  filter.disturbance_process_noise = perJoint(p.disturbanceProcessNoise, 1.6e-4, "disturbanceProcessNoise");
  filter.initial_disturbance_std = perJoint(p.initialDisturbanceStdDev, 1.0, "initialDisturbanceStdDev");

  dynamics_ = std::make_unique<MomentumDynamics>(model_->model(), frame_id_, friction_, p.velocityFilterCutoffHz);
  projection_ = std::make_unique<WrenchProjection>(n, projection_settings_);
  filter_ = std::make_unique<MomentumKalmanFilter>(n, n, std::move(filter));

  input_previous_ = Eigen::VectorXd::Zero(n);
  input_ = Eigen::VectorXd::Zero(n);
  identity_ = Eigen::MatrixXd::Identity(n, n);
  measurement_covariance_ = Eigen::MatrixXd::Zero(n, n);
  velocity_covariance_map_ = Eigen::MatrixXd::Zero(n, n);
  disturbance_ = Eigen::VectorXd::Zero(n);
  wrench_covariance_.setZero();
  model_estimate_ = ExternalWrenchEstimate{};
  model_estimate_.external_joint_torque = Eigen::VectorXd::Zero(n);
  model_estimate_.external_joint_torque_std = Eigen::VectorXd::Zero(n);
  initialized_ = false;
}

void MomentumDkfEstimator::updateMeasurementCovariance()
{
  const Eigen::MatrixXd & M = dynamics_->massMatrix();
  velocity_covariance_map_.noalias() = M * velocity_variance_.asDiagonal();
  measurement_covariance_.noalias() = velocity_covariance_map_ * M.transpose();
  measurement_covariance_.diagonal() += momentum_variance_;
}

void MomentumDkfEstimator::fillCovariance()
{
  const auto P = filter_->disturbanceCovariance();
  model_estimate_.external_joint_torque_std = P.diagonal().cwiseMax(0.0).cwiseSqrt();
  const auto & A = projection_->lastMap();
  wrench_covariance_.noalias() = A * P * A.transpose();
  model_estimate_.wrench_std = wrench_covariance_.diagonal().cwiseMax(0.0).cwiseSqrt();
  model_estimate_.normalized_innovation_squared = filter_->normalizedInnovationSquared();
}

void MomentumDkfEstimator::reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau)
{
  toModel(q, v, tau);
  dynamics_->validateSample(q_, v_, tau_);
  dynamics_->reset(q_, v_);
  input_previous_ = tau_ - torque_bias_ - dynamics_->beta();
  updateMeasurementCovariance();
  filter_->reset(dynamics_->momentum(), measurement_covariance_);

  model_estimate_.external_joint_torque.setZero();
  model_estimate_.wrench.setZero();
  model_estimate_.observer_residual_norm = 0.0;
  model_estimate_.external_joint_torque_std = filter_->disturbanceCovariance().diagonal().cwiseSqrt();
  model_estimate_.wrench_std.setZero();
  model_estimate_.normalized_innovation_squared = 0.0;
  model_estimate_.valid = false;
  initialized_ = true;
  toJoints(model_estimate_);
}

const ExternalWrenchEstimate & MomentumDkfEstimator::update(
  const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt)
{
  toModel(q, v, tau);
  dynamics_->validateSample(q_, v_, tau_);
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("momentum_dkf update period must be finite and positive.");
  }
  if (!initialized_) {
    reset(q, v, tau);
    return estimate_;
  }

  dynamics_->update(q_, v_, dt);
  input_ = tau_ - torque_bias_ - dynamics_->beta();
  updateMeasurementCovariance();
  filter_->step(input_previous_, input_, identity_, identity_, dt, dynamics_->momentum(), measurement_covariance_);
  input_previous_ = input_;

  disturbance_ = filter_->disturbance();
  projection_->project(dynamics_->jacobian(), disturbance_, model_estimate_);
  fillCovariance();
  return toJoints(model_estimate_);
}

}  // namespace external_force_estimator
