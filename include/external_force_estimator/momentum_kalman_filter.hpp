// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_KALMAN_FILTER_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_KALMAN_FILTER_HPP_

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace external_force_estimator
{

/// Rate states r = dd/dt of the disturbance, after it in the state.
enum class DisturbanceRate
{
  None,        //!< no rate states: d is a random walk
  HeldAtZero,  //!< r is held at zero and d is a random walk: a model that shares the state of a rate model
  Integrated,  //!< dd/dt = r + w_d, dr/dt = w_r: a disturbance of nearly constant rate
};

/// Continuous white-noise spectral densities (diagonal) and the initial disturbance uncertainty.
struct MomentumKalmanFilterSettings
{
  Eigen::VectorXd momentum_process_noise;     //!< S_p, n entries: uncertainty of the momentum input [(N m)^2 s]
  Eigen::VectorXd disturbance_process_noise;  //!< S_d, m entries: random-walk rate of the disturbance [unit^2 / s]
  Eigen::VectorXd initial_disturbance_std;    //!< m entries [unit]
  DisturbanceRate rate{DisturbanceRate::None};
  Eigen::VectorXd rate_process_noise;         //!< S_r, m entries, for Integrated [unit^2 / s^3]
  Eigen::VectorXd initial_rate_std;           //!< m entries, for Integrated [unit / s]
};

/**
 * Linear Kalman filter of the generalized momentum p (n) and a disturbance d (m) that drives it
 * (docs/momentum_dkf.md):
 *
 *   dp/dt = u + G d + w_p,   dd/dt = w_d,   y = p_measured + nu,
 *
 * optionally with the rate states r of DisturbanceRate (docs/math/06_multiple_model.md),
 *
 * with the known input u = tau - beta and a disturbance map G (n x m): G = I for the joint-space disturbance torque,
 * G = J^T for an end-effector wrench. Over a step of h seconds the input and G are averaged over the two samples
 * (trapezoidal rule, as the momentum observer) and held; the process covariance is the exact one of the held
 * continuous model. The correction uses an LDLT solve and the Joseph form.
 */
class MomentumKalmanFilter
{
public:
  MomentumKalmanFilter(Eigen::Index n, Eigen::Index m, MomentumKalmanFilterSettings settings);

  /// p_hat = p, d_hat = 0, P = blkdiag(R, diag(initial_disturbance_std^2)).
  void reset(const Eigen::VectorXd & p, const Eigen::MatrixXd & R);

  /**
   * Replaces the disturbance spectral density, diag(disturbance_process_noise) at construction, by a full symmetric
   * positive semidefinite S_d (m x m) for the next steps: a prior that depends on the configuration.
   */
  void setDisturbanceProcessNoise(const Eigen::MatrixXd & Sd);

  /// Replaces the rate spectral density S_r (m x m) of an Integrated rate model for the next steps.
  void setRateProcessNoise(const Eigen::MatrixXd & Sr);

  /// Overwrites the state [p; d; r] and its covariance, as the mixing of an interacting multiple model does.
  void setState(const Eigen::VectorXd & z, const Eigen::MatrixXd & P);

  /**
   * Predict over h seconds with the inputs u0, u1 and disturbance maps G0, G1 of the previous and current samples,
   * then correct with the current measured momentum p and its covariance R. Throws std::runtime_error when the
   * innovation covariance cannot be factored or the result is not finite.
   */
  void step(
    const Eigen::VectorXd & u0, const Eigen::VectorXd & u1,
    const Eigen::MatrixXd & G0, const Eigen::MatrixXd & G1,
    double h, const Eigen::VectorXd & p, const Eigen::MatrixXd & R);

  Eigen::Index n() const { return n_; }
  Eigen::Index m() const { return m_; }
  /// n + m, and m more with rate states.
  Eigen::Index stateSize() const { return z_.size(); }
  DisturbanceRate rateModel() const { return settings_.rate; }
  auto momentum() const { return z_.head(n_); }
  auto disturbance() const { return z_.segment(n_, m_); }
  auto disturbanceCovariance() const { return P_.block(n_, n_, m_, m_); }
  const Eigen::VectorXd & state() const { return z_; }
  const Eigen::MatrixXd & covariance() const { return P_; }
  /// e^T S^-1 e of the last correction.
  double normalizedInnovationSquared() const { return nis_; }
  /// log N(e; 0, S) of the last correction: the likelihood of the measured momentum under this filter's model.
  double logLikelihood() const { return log_likelihood_; }

private:
  Eigen::Index n_;
  Eigen::Index m_;
  Eigen::Index k_;  // rate states: m, or 0
  MomentumKalmanFilterSettings settings_;

  Eigen::VectorXd z_;
  Eigen::MatrixXd P_;
  Eigen::MatrixXd Sd_;  // m x m
  Eigen::MatrixXd Sr_;  // m x m, Integrated rate only
  // Work space, sized once.
  Eigen::MatrixXd A_;
  Eigen::MatrixXd Q_;
  Eigen::MatrixXd G_;
  Eigen::MatrixXd GSd_;
  Eigen::MatrixXd GSr_;
  Eigen::MatrixXd S_;
  Eigen::MatrixXd K_;
  Eigen::MatrixXd IKH_;
  Eigen::MatrixXd tmp_;
  Eigen::VectorXd u_;
  Eigen::VectorXd e_;
  Eigen::LDLT<Eigen::MatrixXd> ldlt_;
  double nis_{0.0};
  double log_likelihood_{0.0};
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_KALMAN_FILTER_HPP_
