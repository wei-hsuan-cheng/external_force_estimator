// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_wrench_kf_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <Eigen/Eigenvalues>

#include "external_force_estimator/momentum_wrench_kf_parameters.hpp"

namespace external_force_estimator
{

MomentumWrenchKfEstimator::MomentumWrenchKfEstimator() : ModelOrderEstimator("momentum_wrench_kf") {}

void MomentumWrenchKfEstimator::configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
{
  const auto p = momentum_wrench_kf::ParamListener(node).get_params();
  configureModel(p);
  const auto n = static_cast<Eigen::Index>(model_->size());

  torque_bias_ = perJoint(p.torqueBias, 0.0, "torqueBias");
  const Eigen::VectorXd momentum_std = perJoint(p.momentumMeasurementStdDev, 1.0e-3, "momentumMeasurementStdDev");
  const Eigen::VectorXd velocity_std = perJoint(p.velocityStdDev, 0.0, "velocityStdDev");
  if (!torque_bias_.allFinite() || !momentum_std.allFinite() || (momentum_std.array() <= 0.0).any() ||
      !velocity_std.allFinite() || (velocity_std.array() < 0.0).any()) {
    throw std::invalid_argument(
      "momentum_wrench_kf needs a finite torqueBias, momentumMeasurementStdDev > 0 and velocityStdDev >= 0.");
  }
  momentum_variance_ = momentum_std.array().square();
  velocity_variance_ = velocity_std.array().square();
  sigma_min_threshold_ = p.sigmaMinThreshold;

  MomentumKalmanFilterSettings filter;
  filter.momentum_process_noise = perJoint(p.momentumProcessNoise, 0.0, "momentumProcessNoise");
  filter.disturbance_process_noise.resize(6);
  filter.disturbance_process_noise << Eigen::Vector3d::Constant(p.forceProcessNoise),
    Eigen::Vector3d::Constant(p.torqueProcessNoise);
  filter.initial_disturbance_std.resize(6);
  filter.initial_disturbance_std << Eigen::Vector3d::Constant(p.initialForceStdDev),
    Eigen::Vector3d::Constant(p.initialTorqueStdDev);

  dynamics_ = std::make_unique<MomentumDynamics>(model_->model(), frame_id_, friction_, p.velocityFilterCutoffHz);
  filter_ = std::make_unique<MomentumKalmanFilter>(n, 6, std::move(filter));

  input_previous_ = Eigen::VectorXd::Zero(n);
  input_ = Eigen::VectorXd::Zero(n);
  map_previous_ = Eigen::MatrixXd::Zero(n, 6);
  map_ = Eigen::MatrixXd::Zero(n, 6);
  world_jacobian_ = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, n);
  measurement_covariance_ = Eigen::MatrixXd::Zero(n, n);
  velocity_covariance_map_ = Eigen::MatrixXd::Zero(n, n);
  to_local_.setZero();
  wrench_covariance_.setZero();
  torque_covariance_map_ = Eigen::MatrixXd::Zero(n, 6);
  model_estimate_ = ExternalWrenchEstimate{};
  model_estimate_.external_joint_torque = Eigen::VectorXd::Zero(n);
  model_estimate_.external_joint_torque_std = Eigen::VectorXd::Zero(n);
  initialized_ = false;
}

void MomentumWrenchKfEstimator::evaluate()
{
  // J_W = blkdiag(R, R) J: the wrench at the end-effector origin, in world-aligned axes.
  const Eigen::Matrix3d & R = dynamics_->endEffectorRotation();
  const auto & J = dynamics_->jacobian();
  world_jacobian_.topRows<3>().noalias() = R * J.topRows<3>();
  world_jacobian_.bottomRows<3>().noalias() = R * J.bottomRows<3>();
  map_ = world_jacobian_.transpose();

  const Eigen::MatrixXd & M = dynamics_->massMatrix();
  velocity_covariance_map_.noalias() = M * velocity_variance_.asDiagonal();
  measurement_covariance_.noalias() = velocity_covariance_map_ * M.transpose();
  measurement_covariance_.diagonal() += momentum_variance_;
}

void MomentumWrenchKfEstimator::fillEstimate()
{
  const Eigen::Matrix3d Rt = dynamics_->endEffectorRotation().transpose();
  to_local_.topLeftCorner<3, 3>() = Rt;
  to_local_.bottomRightCorner<3, 3>() = Rt;
  model_estimate_.wrench.noalias() = to_local_ * filter_->disturbance();
  wrench_covariance_.noalias() = to_local_ * filter_->disturbanceCovariance() * to_local_.transpose();
  model_estimate_.wrench_std = wrench_covariance_.diagonal().cwiseMax(0.0).cwiseSqrt();

  // The external joint torque the wrench explains, and its standard deviation: diag(J^T P_F J).
  const auto & J = dynamics_->jacobian();
  model_estimate_.external_joint_torque.noalias() = J.transpose() * model_estimate_.wrench;
  torque_covariance_map_.noalias() = J.transpose() * wrench_covariance_;
  model_estimate_.external_joint_torque_std =
    (torque_covariance_map_.array() * J.transpose().array()).rowwise().sum().max(0.0).sqrt().matrix();

  // Below sigmaMinThreshold some wrench directions barely move the joints: their estimate is the prior's.
  const Eigen::Matrix<double, 6, 6> JJt = J * J.transpose();
  const Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> eigen(JJt, Eigen::EigenvaluesOnly);
  const double sigma_min = std::sqrt(std::max(eigen.eigenvalues().minCoeff(), 0.0));
  const double sigma_max = std::sqrt(std::max(eigen.eigenvalues().maxCoeff(), 0.0));
  model_estimate_.jacobian_sigma_min = sigma_min;
  model_estimate_.jacobian_condition_number = sigma_max / std::max(sigma_min, 1.0e-12);
  model_estimate_.observer_residual_norm = model_estimate_.external_joint_torque.norm();
  model_estimate_.projection_error = 0.0;  // the wrench is the state: nothing to project
  model_estimate_.relative_projection_error = 0.0;
  model_estimate_.normalized_innovation_squared = filter_->normalizedInnovationSquared();
  model_estimate_.valid = model_estimate_.wrench.allFinite() && sigma_min >= sigma_min_threshold_;
}

void MomentumWrenchKfEstimator::reset(
  const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau)
{
  toModel(q, v, tau);
  dynamics_->validateSample(q_, v_, tau_);
  dynamics_->reset(q_, v_);
  input_previous_ = tau_ - torque_bias_ - dynamics_->beta();
  evaluate();
  map_previous_ = map_;
  filter_->reset(dynamics_->momentum(), measurement_covariance_);

  fillEstimate();
  model_estimate_.normalized_innovation_squared = 0.0;
  model_estimate_.valid = false;
  initialized_ = true;
  toJoints(model_estimate_);
}

const ExternalWrenchEstimate & MomentumWrenchKfEstimator::update(
  const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt)
{
  toModel(q, v, tau);
  dynamics_->validateSample(q_, v_, tau_);
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("momentum_wrench_kf update period must be finite and positive.");
  }
  if (!initialized_) {
    reset(q, v, tau);
    return estimate_;
  }

  dynamics_->update(q_, v_, dt);
  input_ = tau_ - torque_bias_ - dynamics_->beta();
  evaluate();
  filter_->step(input_previous_, input_, map_previous_, map_, dt, dynamics_->momentum(), measurement_covariance_);
  input_previous_ = input_;
  map_previous_ = map_;

  fillEstimate();
  return toJoints(model_estimate_);
}

}  // namespace external_force_estimator
