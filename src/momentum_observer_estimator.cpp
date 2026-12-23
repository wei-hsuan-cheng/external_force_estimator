// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_observer_estimator.hpp"

#include <utility>

#include "external_force_estimator/momentum_observer_parameters.hpp"

namespace external_force_estimator
{

MomentumObserverEstimator::MomentumObserverEstimator() : ModelOrderEstimator("momentum_observer") {}

void MomentumObserverEstimator::configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  const auto p = momentum_observer::ParamListener(node).get_params();
  configureCommon(p);

  MomentumObserverSettings settings;
  settings.observer_gains = perJoint(p.observerGains, 20.0, "observerGains");
  settings.velocity_filter_cutoff_hz = p.velocityFilterCutoffHz;
  settings.torque_bias = perJoint(p.torqueBias, 0.0, "torqueBias");
  settings.joint_torque_std_dev = projection_settings_.joint_torque_std_dev;
  settings.damping_min = projection_settings_.damping_min;
  settings.damping_high = projection_settings_.damping_high;
  settings.sigma_min_threshold = projection_settings_.sigma_min_threshold;
  settings.relative_projection_error_threshold = projection_settings_.relative_projection_error_threshold;

  observer_ = std::make_unique<MomentumObserver>(model_->model(), frame_id_, friction_, std::move(settings));
}

void MomentumObserverEstimator::reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau)
{
  toModel(q, v, tau);
  observer_->reset(q_, v_, tau_);
  toJoints(observer_->estimate());
}

const ExternalWrenchEstimate & MomentumObserverEstimator::update(
  const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt)
{
  toModel(q, v, tau);
  return toJoints(observer_->update(q_, v_, tau_, dt));
}

}  // namespace external_force_estimator
