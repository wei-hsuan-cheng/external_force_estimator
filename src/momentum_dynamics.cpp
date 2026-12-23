// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_dynamics.hpp"

#include <cmath>
#include <stdexcept>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/rnea-derivatives.hpp>

namespace external_force_estimator
{
namespace
{

constexpr double kTwoPi = 6.28318530717958647692;

}  // namespace

MomentumDynamics::MomentumDynamics(
  const pinocchio::Model& model,
  pinocchio::FrameIndex endEffectorFrameId,
  const JointFriction& jointFriction,
  double velocityFilterCutoffHz)
: model_(model),
  data_(model_),
  end_effector_frame_id_(endEffectorFrameId),
  friction_(jointFriction),
  friction_active_(jointFriction.active()),
  velocity_filter_cutoff_hz_(velocityFilterCutoffHz),
  filtered_velocity_(Eigen::VectorXd::Zero(model_.nv)),
  generalized_momentum_(Eigen::VectorXd::Zero(model_.nv)),
  beta_(Eigen::VectorXd::Zero(model_.nv)),
  ee_jacobian_(6, model_.nv)
{
  if (end_effector_frame_id_ >= model_.frames.size()) {
    throw std::invalid_argument("Momentum observer end-effector frame ID is invalid.");
  }
  if (friction_.fc.size() != model_.nv || friction_.fv.size() != model_.nv || friction_.kc.size() != model_.nv ||
      friction_.as.size() != model_.nv || friction_.vs.size() != model_.nv) {
    throw std::invalid_argument("Momentum observer joint friction must match model.nv.");
  }
  if (!std::isfinite(velocity_filter_cutoff_hz_) || velocity_filter_cutoff_hz_ <= 0.0) {
    throw std::invalid_argument("The velocity filter cutoff must be finite and positive.");
  }
  ee_jacobian_.setZero();
}

void MomentumDynamics::validateSample(
  const Eigen::VectorXd& q,
  const Eigen::VectorXd& v,
  const Eigen::VectorXd& tau) const
{
  if (q.size() != model_.nq || v.size() != model_.nv || tau.size() != model_.nv) {
    throw std::invalid_argument("Momentum observer sample dimensions do not match the model.");
  }
  if (!q.allFinite() || !v.allFinite() || !tau.allFinite()) {
    throw std::invalid_argument("Momentum observer sample contains nonfinite values.");
  }
}

void MomentumDynamics::reset(const Eigen::VectorXd& q, const Eigen::VectorXd& v)
{
  filtered_velocity_ = v;
  evaluate(q);
}

void MomentumDynamics::update(const Eigen::VectorXd& q, const Eigen::VectorXd& v, double dt)
{
  const double velocity_alpha = 1.0 - std::exp(-kTwoPi * velocity_filter_cutoff_hz_ * dt);
  filtered_velocity_ += velocity_alpha * (v - filtered_velocity_);
  evaluate(q);
}

void MomentumDynamics::evaluate(const Eigen::VectorXd& q)
{
  pinocchio::crba(model_, data_, q);
  data_.M.triangularView<Eigen::StrictlyLower>() =
    data_.M.transpose().triangularView<Eigen::StrictlyLower>();
  generalized_momentum_.noalias() = data_.M * filtered_velocity_;

  const Eigen::VectorXd gravity = pinocchio::computeGeneralizedGravity(model_, data_, q);
  pinocchio::computeCoriolisMatrix(model_, data_, q, filtered_velocity_);
  beta_.noalias() = gravity - data_.C.transpose() * filtered_velocity_;
  // The measured motor torque also overcomes the joint friction, which is not an external torque.
  if (friction_active_) {
    beta_ += friction_.torque(filtered_velocity_, gravity);
  }

  ee_jacobian_.setZero();
  pinocchio::computeFrameJacobian(
    model_, data_, q, end_effector_frame_id_, pinocchio::LOCAL, ee_jacobian_);
  // The LOCAL Jacobian does not place the frame; the Coriolis matrix pass has placed the joints (data_.oMi).
  pinocchio::updateFramePlacement(model_, data_, end_effector_frame_id_);
}

}  // namespace external_force_estimator
