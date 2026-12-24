// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__INTERACTING_MULTIPLE_MODEL_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__INTERACTING_MULTIPLE_MODEL_HPP_

#include <vector>

#include <Eigen/Core>

#include "external_force_estimator/momentum_kalman_filter.hpp"

namespace external_force_estimator
{

/**
 * Interacting multiple model (IMM) estimator (Blom and Bar-Shalom, 1988; docs/math/06_multiple_model.md) over
 * momentum Kalman filters that share the state and the measurement and differ in their process model: the noise on
 * the disturbance, and whether its rate is integrated or held at zero (DisturbanceRate). A model that holds the rate
 * at zero has no rate estimate: mixed into a model that integrates it, it takes that model's rate estimate and
 * covariance, the unbiased mixing for states of unequal dimension (Yuan et al., 2012; Granstrom et al., 2015). The
 * active
 * model is a Markov chain: over a step of h seconds model i switches with probability h / mean_durations(i), to one of
 * the others with equal probability, so that it lasts mean_durations(i) seconds on average. Each step mixes the
 * filters' estimates by the probabilities that each model was active before, runs every filter from its mixed
 * estimate, weighs the models by the likelihood of the measured momentum, and combines them into the minimum
 * mean-square-error estimate of the mixture. With one model it is that model's Kalman filter.
 */
class InteractingMultipleModel
{
public:
  InteractingMultipleModel(std::vector<MomentumKalmanFilter> filters, const Eigen::VectorXd & mean_durations);

  /// Resets every filter; the model probabilities start at the chain's stationary distribution, proportional to
  /// the mean durations.
  void reset(const Eigen::VectorXd & p, const Eigen::MatrixXd & R);

  /// One mixing, prediction, correction and combination over h seconds (MomentumKalmanFilter::step).
  void step(
    const Eigen::VectorXd & u0, const Eigen::VectorXd & u1,
    const Eigen::MatrixXd & G0, const Eigen::MatrixXd & G1,
    double h, const Eigen::VectorXd & p, const Eigen::MatrixXd & R);

  std::size_t size() const { return filters_.size(); }
  /// Model j's filter, for example to set a process noise that depends on the configuration before step().
  MomentumKalmanFilter & filter(std::size_t j) { return filters_.at(j); }
  Eigen::Index n() const { return n_; }
  Eigen::Index m() const { return m_; }
  auto disturbance() const { return z_.segment(n_, m_); }
  auto disturbanceCovariance() const { return P_.block(n_, n_, m_, m_); }
  const Eigen::VectorXd & state() const { return z_; }
  const Eigen::MatrixXd & covariance() const { return P_; }
  /// The probability of each model after the last step.
  const Eigen::VectorXd & probabilities() const { return mu_; }
  /// The probability-weighted normalized innovation squared of the models' last corrections.
  double normalizedInnovationSquared() const { return nis_; }

private:
  /// The model's state and covariance as the combined estimate.
  void combine();
  /// Model i's estimate as model j mixes it, into source_z_ and source_P_: with the rate of model j if model i holds
  /// its rate at zero and model j integrates it.
  void source(Eigen::Index i, Eigen::Index j);

  std::vector<MomentumKalmanFilter> filters_;
  Eigen::VectorXd mean_durations_;
  Eigen::Index n_;
  Eigen::Index m_;

  Eigen::VectorXd mu_;   // model probabilities
  Eigen::VectorXd z_;    // combined state
  Eigen::MatrixXd P_;    // combined covariance
  double nis_{0.0};
  // Work space, sized once.
  Eigen::MatrixXd transition_;  // (i, j): probability of switching from model i to model j over one step
  Eigen::VectorXd predicted_;   // probability of each model before the correction
  Eigen::MatrixXd mixing_;      // (i, j): probability that model i was active, given model j is now
  Eigen::VectorXd log_weights_;
  std::vector<Eigen::VectorXd> z_before_;
  std::vector<Eigen::MatrixXd> P_before_;
  Eigen::VectorXd z_mixed_;
  Eigen::MatrixXd P_mixed_;
  Eigen::VectorXd source_z_;
  Eigen::MatrixXd source_P_;
  Eigen::VectorXd spread_;
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__INTERACTING_MULTIPLE_MODEL_HPP_
