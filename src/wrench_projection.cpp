// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/wrench_projection.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Cholesky>
#include <Eigen/SVD>

namespace external_force_estimator
{
namespace
{

constexpr double kNumericalEpsilon = 1.0e-12;

}  // namespace

WrenchProjection::WrenchProjection(Eigen::Index nv, WrenchProjectionSettings settings)
: settings_(std::move(settings)),
  inverse_torque_variance_(Eigen::VectorXd::Zero(nv)),
  predicted_residual_(Eigen::VectorXd::Zero(nv)),
  weighted_jacobian_(6, nv),
  map_(6, nv)
{
  if (settings_.joint_torque_std_dev.size() != nv) {
    throw std::invalid_argument("The joint torque standard deviation must match model.nv.");
  }
  if (!settings_.joint_torque_std_dev.allFinite() ||
      (settings_.joint_torque_std_dev.array() <= 0.0).any() ||
      !std::isfinite(settings_.damping_min) || settings_.damping_min <= 0.0 ||
      !std::isfinite(settings_.damping_high) ||
      settings_.damping_high < settings_.damping_min ||
      !std::isfinite(settings_.sigma_min_threshold) ||
      settings_.sigma_min_threshold <= 0.0 ||
      !std::isfinite(settings_.relative_projection_error_threshold) ||
      settings_.relative_projection_error_threshold < 0.0) {
    throw std::invalid_argument("The wrench projection settings are invalid.");
  }
  inverse_torque_variance_ = settings_.joint_torque_std_dev.array().square().inverse();
  weighted_jacobian_.setZero();
  lhs_.setZero();
  map_.setZero();
}

void WrenchProjection::project(
  const Eigen::Matrix<double, 6, Eigen::Dynamic>& jacobian,
  const Eigen::VectorXd& externalJointTorque,
  ExternalWrenchEstimate& estimate)
{
  const auto& tau = externalJointTorque;
  map_current_ = false;

  Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian);
  const Eigen::VectorXd singular_values = svd.singularValues();
  const double sigma_max = singular_values.size() > 0 ? singular_values.maxCoeff() : 0.0;
  const double sigma_min = singular_values.size() > 0 ? singular_values.minCoeff() : 0.0;
  const double condition_number = sigma_max / std::max(sigma_min, kNumericalEpsilon);
  const double damping = sigma_min < settings_.sigma_min_threshold ?
    settings_.damping_high : settings_.damping_min;

  weighted_jacobian_ = jacobian * inverse_torque_variance_.asDiagonal();
  Eigen::Matrix<double, 6, 6> lhs = weighted_jacobian_ * jacobian.transpose();
  lhs.diagonal().array() += damping * damping;
  const Eigen::Matrix<double, 6, 1> rhs =
    jacobian * (inverse_torque_variance_.array() * tau.array()).matrix();

  Eigen::LDLT<Eigen::Matrix<double, 6, 6>> solver(lhs);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("Failed to factor the momentum-observer wrench system.");
  }
  estimate.wrench = solver.solve(rhs);
  if (solver.info() != Eigen::Success || !estimate.wrench.allFinite()) {
    throw std::runtime_error("Failed to calculate a finite momentum-observer wrench.");
  }
  lhs_ = lhs;

  predicted_residual_.noalias() = jacobian.transpose() * estimate.wrench;
  const double residual_norm = tau.norm();
  const double projection_error = (tau - predicted_residual_).norm();
  const double relative_projection_error =
    projection_error / std::max(residual_norm, 1.0e-9);

  estimate.external_joint_torque = tau;
  estimate.observer_residual_norm = residual_norm;
  estimate.jacobian_sigma_min = sigma_min;
  estimate.jacobian_condition_number = condition_number;
  estimate.projection_error = projection_error;
  estimate.relative_projection_error = relative_projection_error;
  estimate.valid = tau.allFinite() && sigma_min > kNumericalEpsilon &&
    std::isfinite(condition_number) &&
    relative_projection_error <= settings_.relative_projection_error_threshold;
}

const Eigen::Matrix<double, 6, Eigen::Dynamic>& WrenchProjection::lastMap()
{
  if (!map_current_) {
    map_ = lhs_.ldlt().solve(weighted_jacobian_);
    map_current_ = true;
  }
  return map_;
}

}  // namespace external_force_estimator
