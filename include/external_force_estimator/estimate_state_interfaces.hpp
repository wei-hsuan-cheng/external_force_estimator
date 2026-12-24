// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__ESTIMATE_STATE_INTERFACES_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__ESTIMATE_STATE_INTERFACES_HPP_

#include <string>
#include <vector>

#include "external_force_estimator/external_wrench_estimate.hpp"

namespace external_force_estimator::estimate_interfaces
{

/**
 * The state interfaces an estimator controller exports, as <controller>/<name>. This visitor is the only definition
 * of the fixed part of the layout: names() and pack() are both generated from it. The per-joint external torques
 * follow it, as external_torque.<joint>, in the order of the estimator's joints. An estimator with a covariance
 * (ExternalForceEstimator::providesCovariance()) then exports visitCovariance() and external_torque_std.<joint>.
 */
template<class Estimate, class F>
void visit(Estimate & e, F && f)
{
  f("wrench.force.x", e.wrench(0));
  f("wrench.force.y", e.wrench(1));
  f("wrench.force.z", e.wrench(2));
  f("wrench.torque.x", e.wrench(3));
  f("wrench.torque.y", e.wrench(4));
  f("wrench.torque.z", e.wrench(5));
  f("valid", e.valid);
  f("diagnostics.residual_norm", e.observer_residual_norm);
  f("diagnostics.jacobian_sigma_min", e.jacobian_sigma_min);
  f("diagnostics.jacobian_condition_number", e.jacobian_condition_number);
  f("diagnostics.projection_error", e.projection_error);
  f("diagnostics.relative_projection_error", e.relative_projection_error);
}

/// The standard deviations of an estimator with a covariance.
template<class Estimate, class F>
void visitCovariance(Estimate & e, F && f)
{
  f("wrench_std.force.x", e.wrench_std(0));
  f("wrench_std.force.y", e.wrench_std(1));
  f("wrench_std.force.z", e.wrench_std(2));
  f("wrench_std.torque.x", e.wrench_std(3));
  f("wrench_std.torque.y", e.wrench_std(4));
  f("wrench_std.torque.z", e.wrench_std(5));
  f("diagnostics.normalized_innovation_squared", e.normalized_innovation_squared);
  f("diagnostics.step_probability", e.step_probability);
  f("diagnostics.ramp_probability", e.ramp_probability);
}

inline std::vector<std::string> names(const std::vector<std::string> & joint_names, bool with_covariance = false)
{
  std::vector<std::string> list;
  ExternalWrenchEstimate e;
  const auto add = [&list](const char * name, auto &) { list.emplace_back(name); };
  visit(e, add);
  for (const auto & joint : joint_names) {
    list.emplace_back("external_torque." + joint);
  }
  if (with_covariance) {
    visitCovariance(e, add);
    for (const auto & joint : joint_names) {
      list.emplace_back("external_torque_std." + joint);
    }
  }
  return list;
}

/// values must already have names().size() entries; nothing is allocated.
inline void pack(const ExternalWrenchEstimate & e, std::vector<double> & values, bool with_covariance = false)
{
  std::size_t i = 0;
  const auto put = [&](const char *, const auto & field) { values[i++] = static_cast<double>(field); };
  visit(e, put);
  for (Eigen::Index j = 0; j < e.external_joint_torque.size(); ++j) {
    values[i++] = e.external_joint_torque(j);
  }
  if (with_covariance) {
    visitCovariance(e, put);
    for (Eigen::Index j = 0; j < e.external_joint_torque_std.size(); ++j) {
      values[i++] = e.external_joint_torque_std(j);
    }
  }
}

}  // namespace external_force_estimator::estimate_interfaces

#endif  // EXTERNAL_FORCE_ESTIMATOR__ESTIMATE_STATE_INTERFACES_HPP_
