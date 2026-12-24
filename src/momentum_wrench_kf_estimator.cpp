// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_wrench_kf_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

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
  // The hold model alone; or the hold and the step models; or the hold, step and ramp models, the ramp model with
  // the wrench rate in its state and the others holding it at zero. The step and ramp priors are set every step.
  const bool ramp = p.multipleModel.enabled && p.multipleModel.rampModel;
  if (ramp) {
    filter.rate = DisturbanceRate::HeldAtZero;
  }
  std::vector<MomentumKalmanFilter> models;
  models.emplace_back(n, 6, filter);
  Eigen::VectorXd mean_durations = Eigen::VectorXd::Constant(1, p.multipleModel.holdMeanDuration);
  step_bandwidth_ = 0.0;
  ramp_bandwidth_ = 0.0;
  if (p.multipleModel.enabled) {
    models.emplace_back(n, 6, filter);
    mean_durations = Eigen::Vector2d(p.multipleModel.holdMeanDuration, p.multipleModel.stepMeanDuration);
    step_bandwidth_ = p.multipleModel.stepBandwidth;
  }
  if (ramp) {
    // A ramp of the initial deviation over 1 / w_r is the initial rate deviation.
    MomentumKalmanFilterSettings rate = filter;
    rate.rate = DisturbanceRate::Integrated;
    rate.rate_process_noise = Eigen::VectorXd::Zero(6);
    rate.initial_rate_std = p.multipleModel.rampBandwidth * filter.initial_disturbance_std;
    models.emplace_back(n, 6, rate);
    mean_durations = Eigen::Vector3d(
      p.multipleModel.holdMeanDuration, p.multipleModel.stepMeanDuration, p.multipleModel.rampMeanDuration);
    ramp_bandwidth_ = p.multipleModel.rampBandwidth;
  }
  filter_ = std::make_unique<InteractingMultipleModel>(std::move(models), mean_durations);
  if (ramp) {
    // The ramp model's wrench changes only through its rate: the rate's random walk is its whole prior.
    filter_->filter(2).setDisturbanceProcessNoise(Eigen::MatrixXd::Zero(6, 6));
  }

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
  measurement_ldlt_ = Eigen::LDLT<Eigen::MatrixXd>(n);
  noise_weighted_map_ = Eigen::MatrixXd::Zero(n, 6);
  wrench_information_.setZero();
  step_noise_ = Eigen::MatrixXd::Zero(6, 6);
  ramp_noise_ = Eigen::MatrixXd::Zero(6, 6);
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

void MomentumWrenchKfEstimator::setModelPriors(double h)
{
  // The momentum noise R mapped to the wrench: the step model is a DKF of S_d = w^4 h R in wrench coordinates, and
  // the ramp model one of S_r = w^6 h R on the wrench rate, the same bandwidth w along every joint direction
  // (docs/math/06_multiple_model.md). delta caps the prior of the directions that move the joints less than
  // sigmaMinThreshold, whose estimate is invalid anyway.
  measurement_ldlt_.compute(measurement_covariance_);
  if (measurement_ldlt_.info() != Eigen::Success) {
    throw std::runtime_error("momentum_wrench_kf: the momentum covariance cannot be factored.");
  }
  noise_weighted_map_ = measurement_ldlt_.solve(map_);
  wrench_information_.noalias() = map_.transpose() * noise_weighted_map_;
  const double delta = sigma_min_threshold_ * sigma_min_threshold_ / measurement_covariance_.diagonal().maxCoeff();
  wrench_information_.diagonal().array() += delta;
  information_ldlt_.compute(wrench_information_);
  step_noise_ = information_ldlt_.solve(Eigen::Matrix<double, 6, 6>::Identity());
  wrench_information_ = 0.5 * (step_noise_ + step_noise_.transpose());  // W^-1, reused as scratch
  const double w2 = step_bandwidth_ * step_bandwidth_;
  step_noise_ = wrench_information_ * (w2 * w2 * h);
  filter_->filter(1).setDisturbanceProcessNoise(step_noise_);
  if (filter_->size() > 2) {
    const double r2 = ramp_bandwidth_ * ramp_bandwidth_;
    ramp_noise_ = wrench_information_ * (r2 * r2 * r2 * h);
    filter_->filter(2).setRateProcessNoise(ramp_noise_);
  }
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
  model_estimate_.step_probability = filter_->size() > 1 ? filter_->probabilities()(1) : 0.0;
  model_estimate_.ramp_probability = filter_->size() > 2 ? filter_->probabilities()(2) : 0.0;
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
  if (filter_->size() > 1) {
    setModelPriors(dt);
  }
  filter_->step(input_previous_, input_, map_previous_, map_, dt, dynamics_->momentum(), measurement_covariance_);
  input_previous_ = input_;
  map_previous_ = map_;

  fillEstimate();
  return toJoints(model_estimate_);
}

}  // namespace external_force_estimator
