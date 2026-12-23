// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_observer_estimator.hpp"

#include <stdexcept>
#include <string>
#include <vector>

#include "external_force_estimator/momentum_observer_parameters.hpp"

namespace external_force_estimator
{
namespace
{

// A per-joint parameter in the order of jointNames, in the model's order; empty = fallback for every joint.
Eigen::VectorXd perJoint(
  const JointSpaceModel & model, const std::vector<double> & values, double fallback, const std::string & name)
{
  const std::vector<double> ordered = model.toModelOrder(values, name);
  if (ordered.empty()) {
    return Eigen::VectorXd::Constant(static_cast<Eigen::Index>(model.size()), fallback);
  }
  return Eigen::Map<const Eigen::VectorXd>(ordered.data(), static_cast<Eigen::Index>(ordered.size()));
}

}  // namespace

MomentumObserverEstimator::MomentumObserverEstimator() : ExternalForceEstimator("momentum_observer") {}

void MomentumObserverEstimator::configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  const auto p = momentum_observer::ParamListener(node).get_params();
  model_ = std::make_unique<JointSpaceModel>(p.urdfFile, p.jointNames, p.armature);
  const auto & model = model_->model();
  if (!model.existFrame(p.endEffectorFrame)) {
    throw std::invalid_argument("endEffectorFrame '" + p.endEffectorFrame + "' is not in " + p.urdfFile + ".");
  }

  MomentumObserverSettings settings;
  settings.observer_gains = perJoint(*model_, p.observerGains, 20.0, "observerGains");
  settings.velocity_filter_cutoff_hz = p.velocityFilterCutoffHz;
  settings.torque_bias = perJoint(*model_, p.torqueBias, 0.0, "torqueBias");
  settings.joint_torque_std_dev = perJoint(*model_, p.jointTorqueStdDev, 1.0, "jointTorqueStdDev");
  settings.damping_min = p.dampingMin;
  settings.damping_high = p.dampingHigh;
  settings.sigma_min_threshold = p.sigmaMinThreshold;
  settings.relative_projection_error_threshold = p.relativeProjectionErrorThreshold;

  const auto & f = p.jointFriction;
  const JointFriction friction = JointFriction::create(
    model_->size(), model_->toModelOrder(f.fc, "jointFriction.fc"), model_->toModelOrder(f.fv, "jointFriction.fv"),
    model_->toModelOrder(f.kc, "jointFriction.kc"), model_->toModelOrder(f.as, "jointFriction.as"),
    model_->toModelOrder(f.vs, "jointFriction.vs"), f.coulombEpsilon);

  observer_ = std::make_unique<MomentumObserver>(
    model, model.getFrameId(p.endEffectorFrame), friction, std::move(settings));

  settings_.joint_names = p.jointNames;
  settings_.frame = p.endEffectorFrame;
  settings_.publish = p.publish;
  settings_.topic = p.topic;
  settings_.publish_rate = p.publishRate;
  settings_.status_log_period = p.statusLogPeriod;

  const auto n = static_cast<Eigen::Index>(model_->size());
  q_ = Eigen::VectorXd::Zero(n);
  v_ = Eigen::VectorXd::Zero(n);
  tau_ = Eigen::VectorXd::Zero(n);
  estimate_ = ExternalWrenchEstimate{};
  estimate_.external_joint_torque = Eigen::VectorXd::Zero(n);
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

void MomentumObserverEstimator::toModel(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau)
{
  if (!observer_) {
    throw std::logic_error("momentum_observer is not configured.");
  }
  const auto n = static_cast<Eigen::Index>(model_->size());
  if (q.size() != n || v.size() != n || tau.size() != n) {
    throw std::invalid_argument("Momentum observer sample dimensions do not match jointNames.");
  }
  model_->toModel(q, q_);
  model_->toModel(v, v_);
  model_->toModel(tau, tau_);
}

const ExternalWrenchEstimate & MomentumObserverEstimator::toJoints(const ExternalWrenchEstimate & estimate)
{
  model_->toJoints(estimate.external_joint_torque, estimate_.external_joint_torque);
  estimate_.wrench = estimate.wrench;
  estimate_.observer_residual_norm = estimate.observer_residual_norm;
  estimate_.jacobian_sigma_min = estimate.jacobian_sigma_min;
  estimate_.jacobian_condition_number = estimate.jacobian_condition_number;
  estimate_.projection_error = estimate.projection_error;
  estimate_.relative_projection_error = estimate.relative_projection_error;
  estimate_.valid = estimate.valid;
  return estimate_;
}

}  // namespace external_force_estimator
