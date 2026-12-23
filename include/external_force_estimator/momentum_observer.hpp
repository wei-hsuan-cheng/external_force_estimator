// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_HPP_

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "external_force_estimator/external_wrench_estimate.hpp"
#include "external_force_estimator/joint_friction.hpp"

namespace external_force_estimator
{

/// Per-joint vectors are in the order of the Pinocchio model.
struct MomentumObserverSettings
{
  Eigen::VectorXd observer_gains;
  double velocity_filter_cutoff_hz{20.0};
  Eigen::VectorXd torque_bias;
  Eigen::VectorXd joint_torque_std_dev;
  double damping_min{0.01};
  double damping_high{0.5};
  double sigma_min_threshold{0.03};
  double relative_projection_error_threshold{0.3};
};

/**
 * Generalized momentum observer of the external joint torque of a fixed-base arm, and the end-effector wrench that
 * explains it, by damped weighted least squares (docs/momentum_observer.md). q, v and the measured motor torque are
 * in the order of the Pinocchio model; the wrench is [force; torque] in the end-effector frame (Pinocchio LOCAL).
 */
class MomentumObserver
{
public:
  MomentumObserver(
    const pinocchio::Model & model,
    pinocchio::FrameIndex endEffectorFrameId,
    const JointFriction & jointFriction,
    MomentumObserverSettings settings);

  void reset(
    const Eigen::VectorXd & q,
    const Eigen::VectorXd & v,
    const Eigen::VectorXd & measuredTorque);

  /// Resets instead on the first call.
  const ExternalWrenchEstimate & update(
    const Eigen::VectorXd & q,
    const Eigen::VectorXd & v,
    const Eigen::VectorXd & measuredTorque,
    double dt);

  const ExternalWrenchEstimate & estimate() const { return estimate_; }

private:
  void validateSettings() const;
  void validateSample(
    const Eigen::VectorXd & q,
    const Eigen::VectorXd & v,
    const Eigen::VectorXd & measuredTorque) const;
  void updateModelTerms(const Eigen::VectorXd & q);
  void updateWrenchEstimate();

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::FrameIndex end_effector_frame_id_;
  JointFriction friction_;
  bool friction_active_{false};
  MomentumObserverSettings settings_;

  bool initialized_{false};
  Eigen::VectorXd filtered_velocity_;
  Eigen::VectorXd generalized_momentum_;
  Eigen::VectorXd beta_;
  Eigen::VectorXd integral_state_;
  Eigen::VectorXd residual_;
  Eigen::VectorXd previous_integrand_;
  Eigen::VectorXd inverse_torque_variance_;
  Eigen::VectorXd predicted_residual_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> ee_jacobian_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> weighted_jacobian_;
  ExternalWrenchEstimate estimate_;
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_HPP_
