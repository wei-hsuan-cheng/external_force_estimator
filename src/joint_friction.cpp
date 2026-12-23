// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/joint_friction.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace external_force_estimator
{
namespace
{

Eigen::VectorXd toJointVector(
  const std::vector<double> & values, std::size_t joint_dim, double fallback, const std::string & name)
{
  if (values.empty()) {
    return Eigen::VectorXd::Constant(static_cast<Eigen::Index>(joint_dim), fallback);
  }
  if (values.size() != joint_dim) {
    throw std::invalid_argument(
      "jointFriction." + name + " must contain " + std::to_string(joint_dim) + " values, got " +
      std::to_string(values.size()) + ".");
  }
  for (const double value : values) {
    if (!std::isfinite(value) || value < 0.0) {
      throw std::invalid_argument("jointFriction." + name + " must be finite and non-negative.");
    }
  }
  return Eigen::Map<const Eigen::VectorXd>(values.data(), static_cast<Eigen::Index>(values.size()));
}

}  // namespace

JointFriction JointFriction::none(std::size_t joint_dim)
{
  return create(joint_dim, {}, {}, {}, {}, {}, 0.01);
}

JointFriction JointFriction::create(
  std::size_t joint_dim, const std::vector<double> & fc, const std::vector<double> & fv,
  const std::vector<double> & kc, const std::vector<double> & as, const std::vector<double> & vs,
  double coulomb_epsilon)
{
  JointFriction friction;
  friction.fc = toJointVector(fc, joint_dim, 0.0, "fc");
  friction.fv = toJointVector(fv, joint_dim, 0.0, "fv");
  friction.kc = toJointVector(kc, joint_dim, 0.0, "kc");
  friction.as = toJointVector(as, joint_dim, 0.0, "as");
  friction.vs = toJointVector(vs, joint_dim, 0.2, "vs");
  friction.coulomb_epsilon = coulomb_epsilon;
  if ((friction.vs.array() <= 0.0).any()) {
    throw std::invalid_argument("jointFriction.vs must be positive.");
  }
  if (!std::isfinite(coulomb_epsilon) || coulomb_epsilon <= 0.0) {
    throw std::invalid_argument("jointFriction.coulombEpsilon must be positive.");
  }
  return friction;
}

bool JointFriction::active() const
{
  return (fc.array() > 0.0).any() || (fv.array() > 0.0).any() || (as.array() > 0.0).any() ||
         (kc.array() > 0.0).any();
}

Eigen::VectorXd JointFriction::torque(const Eigen::VectorXd & v, const Eigen::VectorXd & tau_load) const
{
  const Eigen::Index nv = v.size();
  Eigen::VectorXd tau_friction(nv);
  for (Eigen::Index i = 0; i < nv; ++i) {
    const double sign = std::tanh(v(i) / coulomb_epsilon);
    const double r = v(i) / vs(i);
    const double stribeck = as(i) * std::exp(-r * r) * sign;
    const double coulomb = fc(i) + kc(i) * std::abs(tau_load(i));
    tau_friction(i) = coulomb * sign + fv(i) * v(i) + stribeck;
  }
  return tau_friction;
}

}  // namespace external_force_estimator
