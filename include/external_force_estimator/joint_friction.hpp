// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__JOINT_FRICTION_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__JOINT_FRICTION_HPP_

#include <cstddef>
#include <vector>

#include <Eigen/Core>

namespace external_force_estimator
{

/**
 * Friction of the joints, a sliding law (Coulomb, load-dependent, viscous, Stribeck):
 *
 *   tau_f = (fc + kc |tau_load|) tanh(v / coulomb_epsilon) + fv v + as exp(-(v / vs)^2) tanh(v / coulomb_epsilon)
 *
 * tau_f is the extra motor torque that overcomes the friction; tau_load is the gravity torque g(q). One entry per
 * joint, in the order of the Pinocchio model. All zero = no friction.
 */
struct JointFriction
{
  Eigen::VectorXd fc;               //!< Coulomb friction [N m]
  Eigen::VectorXd fv;               //!< viscous friction [N m / (rad/s)]
  Eigen::VectorXd kc;               //!< load-dependent Coulomb coefficient [-]
  Eigen::VectorXd as;               //!< Stribeck amplitude [N m]
  Eigen::VectorXd vs;               //!< Stribeck velocity [rad/s], > 0
  double coulomb_epsilon{0.01};     //!< Coulomb transition width [rad/s], > 0

  /// No friction on joint_dim joints.
  static JointFriction none(std::size_t joint_dim);

  /// An empty array means zero for every joint (vs: 0.2). Throws std::invalid_argument on a wrong size or value.
  static JointFriction create(
    std::size_t joint_dim, const std::vector<double> & fc, const std::vector<double> & fv,
    const std::vector<double> & kc, const std::vector<double> & as, const std::vector<double> & vs,
    double coulomb_epsilon);

  /// True if any joint has friction.
  bool active() const;

  /// tau_f at the joint velocity v and the gravity torque tau_load.
  Eigen::VectorXd torque(const Eigen::VectorXd & v, const Eigen::VectorXd & tau_load) const;
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__JOINT_FRICTION_HPP_
