// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DYNAMICS_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DYNAMICS_HPP_

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "external_force_estimator/joint_friction.hpp"

namespace external_force_estimator
{

/**
 * The model terms every momentum-based estimator shares, at one sample of a fixed-base arm: the low-pass filtered
 * joint velocity v, the mass matrix M(q), the generalized momentum p = M v, beta = g(q) - C(q, v)^T v + tau_f(v) and
 * the end-effector Jacobian J (Pinocchio LOCAL). With the measured motor torque tau, the momentum obeys
 * dp/dt = tau - beta + tau_ext (docs/momentum_observer.md). Vectors are in the order of the Pinocchio model.
 */
class MomentumDynamics
{
public:
  MomentumDynamics(
    const pinocchio::Model & model,
    pinocchio::FrameIndex endEffectorFrameId,
    const JointFriction & jointFriction,
    double velocityFilterCutoffHz);

  /// Restart the velocity filter at v and evaluate the terms at (q, v).
  void reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v);

  /// Filter v over dt seconds and evaluate the terms at q and the filtered velocity.
  void update(const Eigen::VectorXd & q, const Eigen::VectorXd & v, double dt);

  /// Throws std::invalid_argument on a wrong size or a nonfinite value.
  void validateSample(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau) const;

  const pinocchio::Model & model() const { return model_; }
  Eigen::Index nv() const { return model_.nv; }
  const Eigen::VectorXd & filteredVelocity() const { return filtered_velocity_; }
  const Eigen::MatrixXd & massMatrix() const { return data_.M; }
  const Eigen::VectorXd & momentum() const { return generalized_momentum_; }
  const Eigen::VectorXd & beta() const { return beta_; }
  const Eigen::Matrix<double, 6, Eigen::Dynamic> & jacobian() const { return ee_jacobian_; }
  /// Orientation of the end-effector frame in the world, at the last evaluation.
  const Eigen::Matrix3d & endEffectorRotation() const { return data_.oMf[end_effector_frame_id_].rotation(); }

private:
  void evaluate(const Eigen::VectorXd & q);

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::FrameIndex end_effector_frame_id_;
  JointFriction friction_;
  bool friction_active_{false};
  double velocity_filter_cutoff_hz_;

  Eigen::VectorXd filtered_velocity_;
  Eigen::VectorXd generalized_momentum_;
  Eigen::VectorXd beta_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> ee_jacobian_;
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_DYNAMICS_HPP_
