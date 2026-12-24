// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/momentum_kalman_filter.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace external_force_estimator
{

MomentumKalmanFilter::MomentumKalmanFilter(Eigen::Index n, Eigen::Index m, MomentumKalmanFilterSettings settings)
: n_(n),
  m_(m),
  settings_(std::move(settings)),
  z_(Eigen::VectorXd::Zero(n + m)),
  P_(Eigen::MatrixXd::Zero(n + m, n + m)),
  Sd_(Eigen::MatrixXd::Zero(m, m)),
  A_(Eigen::MatrixXd::Identity(n + m, n + m)),
  Q_(Eigen::MatrixXd::Zero(n + m, n + m)),
  G_(Eigen::MatrixXd::Zero(n, m)),
  GSd_(Eigen::MatrixXd::Zero(n, m)),
  S_(Eigen::MatrixXd::Zero(n, n)),
  K_(Eigen::MatrixXd::Zero(n + m, n)),
  IKH_(Eigen::MatrixXd::Identity(n + m, n + m)),
  tmp_(Eigen::MatrixXd::Zero(n + m, n + m)),
  u_(Eigen::VectorXd::Zero(n)),
  e_(Eigen::VectorXd::Zero(n)),
  ldlt_(n)
{
  if (n <= 0 || m <= 0) {
    throw std::invalid_argument("The momentum Kalman filter needs a momentum and a disturbance.");
  }
  const auto & s = settings_;
  if (s.momentum_process_noise.size() != n || s.disturbance_process_noise.size() != m ||
      s.initial_disturbance_std.size() != m) {
    throw std::invalid_argument("The momentum Kalman filter noise sizes do not match the state.");
  }
  if (!s.momentum_process_noise.allFinite() || (s.momentum_process_noise.array() < 0.0).any() ||
      !s.disturbance_process_noise.allFinite() || (s.disturbance_process_noise.array() <= 0.0).any() ||
      !s.initial_disturbance_std.allFinite() || (s.initial_disturbance_std.array() <= 0.0).any()) {
    throw std::invalid_argument(
      "The momentum Kalman filter needs a momentum process noise >= 0, and a disturbance process noise and "
      "initial disturbance standard deviation > 0.");
  }
  Sd_.diagonal() = s.disturbance_process_noise;
}

void MomentumKalmanFilter::setDisturbanceProcessNoise(const Eigen::MatrixXd & Sd)
{
  if (Sd.rows() != m_ || Sd.cols() != m_ || !Sd.allFinite() || (Sd.diagonal().array() < 0.0).any()) {
    throw std::invalid_argument("The momentum Kalman filter disturbance process noise is not an m x m covariance.");
  }
  Sd_ = Sd;
}

void MomentumKalmanFilter::setState(const Eigen::VectorXd & z, const Eigen::MatrixXd & P)
{
  if (z.size() != n_ + m_ || P.rows() != n_ + m_ || P.cols() != n_ + m_ || !z.allFinite() || !P.allFinite()) {
    throw std::invalid_argument("The momentum Kalman filter state has a wrong size or is not finite.");
  }
  z_ = z;
  P_ = P;
}

void MomentumKalmanFilter::reset(const Eigen::VectorXd & p, const Eigen::MatrixXd & R)
{
  if (p.size() != n_ || R.rows() != n_ || R.cols() != n_ || !p.allFinite() || !R.allFinite()) {
    throw std::invalid_argument("The momentum Kalman filter reset has a wrong or nonfinite momentum.");
  }
  z_.head(n_) = p;
  z_.tail(m_).setZero();
  P_.setZero();
  P_.topLeftCorner(n_, n_) = R;
  P_.bottomRightCorner(m_, m_).diagonal() = settings_.initial_disturbance_std.array().square().matrix();
  nis_ = 0.0;
  log_likelihood_ = 0.0;
}

void MomentumKalmanFilter::step(
  const Eigen::VectorXd & u0, const Eigen::VectorXd & u1,
  const Eigen::MatrixXd & G0, const Eigen::MatrixXd & G1,
  double h, const Eigen::VectorXd & p, const Eigen::MatrixXd & R)
{
  if (!std::isfinite(h) || h <= 0.0) {
    throw std::invalid_argument("The momentum Kalman filter step must be finite and positive.");
  }

  // Prediction of the held model: p += h (u + G d), d unchanged.
  u_ = 0.5 * (u0 + u1);
  G_ = 0.5 * (G0 + G1);
  z_.head(n_).noalias() += h * (u_ + G_ * z_.tail(m_));

  A_.topRightCorner(n_, m_) = h * G_;
  GSd_.noalias() = G_ * Sd_;
  Q_.topLeftCorner(n_, n_).noalias() = (h * h * h / 3.0) * GSd_ * G_.transpose();
  Q_.topLeftCorner(n_, n_).diagonal() += h * settings_.momentum_process_noise;
  Q_.topRightCorner(n_, m_) = (0.5 * h * h) * GSd_;
  Q_.bottomLeftCorner(m_, n_) = Q_.topRightCorner(n_, m_).transpose();
  Q_.bottomRightCorner(m_, m_) = h * Sd_;
  tmp_.noalias() = A_ * P_;
  P_.noalias() = tmp_ * A_.transpose();
  P_ += Q_;

  // Correction with the measured momentum, H = [I 0].
  e_ = p - z_.head(n_);
  S_ = P_.topLeftCorner(n_, n_) + R;
  ldlt_.compute(S_);
  if (ldlt_.info() != Eigen::Success || !(ldlt_.vectorD().array() > 0.0).all()) {
    throw std::runtime_error("The momentum Kalman filter innovation covariance is not positive definite.");
  }
  K_.transpose() = ldlt_.solve(P_.topRows(n_));
  z_.noalias() += K_ * e_;
  nis_ = e_.dot(ldlt_.solve(e_));
  // log det S from the LDLT factor (its permutation has determinant +-1 and cancels in P D P^T).
  constexpr double kLog2Pi = 1.8378770664093453;
  log_likelihood_ = -0.5 * (nis_ + ldlt_.vectorD().array().log().sum() + static_cast<double>(n_) * kLog2Pi);

  IKH_.setIdentity();
  IKH_.leftCols(n_) -= K_;
  tmp_.noalias() = IKH_ * P_;
  P_.noalias() = tmp_ * IKH_.transpose();
  P_.noalias() += K_ * R * K_.transpose();
  tmp_ = 0.5 * (P_ + P_.transpose());
  P_ = tmp_;

  if (!z_.allFinite() || !P_.allFinite()) {
    throw std::runtime_error("The momentum Kalman filter state is not finite.");
  }
}

}  // namespace external_force_estimator
