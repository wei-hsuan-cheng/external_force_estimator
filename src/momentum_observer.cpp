// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_observer.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace external_force_estimator
{
namespace
{

WrenchProjectionSettings projectionSettings(const MomentumObserverSettings& settings)
{
  WrenchProjectionSettings projection;
  projection.joint_torque_std_dev = settings.joint_torque_std_dev;
  projection.damping_min = settings.damping_min;
  projection.damping_high = settings.damping_high;
  projection.sigma_min_threshold = settings.sigma_min_threshold;
  projection.relative_projection_error_threshold = settings.relative_projection_error_threshold;
  return projection;
}

}  // namespace

MomentumObserver::MomentumObserver(
  const pinocchio::Model& model,
  pinocchio::FrameIndex endEffectorFrameId,
  const JointFriction& jointFriction,
  MomentumObserverSettings settings)
: settings_(std::move(settings)),
  dynamics_(model, endEffectorFrameId, jointFriction, settings_.velocity_filter_cutoff_hz),
  projection_(model.nv, projectionSettings(settings_)),
  integral_state_(Eigen::VectorXd::Zero(model.nv)),
  residual_(Eigen::VectorXd::Zero(model.nv)),
  previous_integrand_(Eigen::VectorXd::Zero(model.nv))
{
  validateSettings();
  estimate_.external_joint_torque = Eigen::VectorXd::Zero(model.nv);
}

void MomentumObserver::validateSettings() const
{
  const auto nv = dynamics_.nv();
  if (settings_.observer_gains.size() != nv || settings_.torque_bias.size() != nv) {
    throw std::invalid_argument("Momentum observer gains and torque bias must match model.nv.");
  }
  if (!settings_.observer_gains.allFinite() || (settings_.observer_gains.array() <= 0.0).any() ||
      !settings_.torque_bias.allFinite()) {
    throw std::invalid_argument("Momentum observer settings are invalid.");
  }
}

void MomentumObserver::reset(
  const Eigen::VectorXd& q,
  const Eigen::VectorXd& v,
  const Eigen::VectorXd& measuredTorque)
{
  dynamics_.validateSample(q, v, measuredTorque);
  dynamics_.reset(q, v);

  integral_state_ = dynamics_.momentum();
  residual_.setZero();
  previous_integrand_ = measuredTorque - settings_.torque_bias - dynamics_.beta();
  estimate_.external_joint_torque.setZero();
  estimate_.wrench.setZero();
  estimate_.observer_residual_norm = 0.0;
  estimate_.valid = false;
  initialized_ = true;
}

const ExternalWrenchEstimate& MomentumObserver::update(
  const Eigen::VectorXd& q,
  const Eigen::VectorXd& v,
  const Eigen::VectorXd& measuredTorque,
  double dt)
{
  dynamics_.validateSample(q, v, measuredTorque);
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Momentum observer update period must be finite and positive.");
  }
  if (!initialized_) {
    reset(q, v, measuredTorque);
    return estimate_;
  }

  dynamics_.update(q, v, dt);

  const Eigen::VectorXd integrand =
    measuredTorque - settings_.torque_bias - dynamics_.beta() + residual_;
  integral_state_ += 0.5 * dt * (integrand + previous_integrand_);
  previous_integrand_ = integrand;
  residual_ = settings_.observer_gains.asDiagonal() * (dynamics_.momentum() - integral_state_);

  projection_.project(dynamics_.jacobian(), residual_, estimate_);
  return estimate_;
}

}  // namespace external_force_estimator
