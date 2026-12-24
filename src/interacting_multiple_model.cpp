// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/interacting_multiple_model.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace external_force_estimator
{

namespace
{

/// P += w d d^T, column by column: no temporary.
void addOuter(Eigen::MatrixXd & P, double w, const Eigen::VectorXd & d)
{
  for (Eigen::Index c = 0; c < d.size(); ++c) {
    P.col(c) += (w * d(c)) * d;
  }
}

}  // namespace

InteractingMultipleModel::InteractingMultipleModel(
  std::vector<MomentumKalmanFilter> filters, const Eigen::VectorXd & mean_durations)
: filters_(std::move(filters)),
  mean_durations_(mean_durations),
  n_(filters_.empty() ? 0 : filters_.front().n()),
  m_(filters_.empty() ? 0 : filters_.front().m())
{
  const auto k = static_cast<Eigen::Index>(filters_.size());
  if (k == 0 || mean_durations_.size() != k) {
    throw std::invalid_argument("The interacting multiple model needs one mean duration per filter.");
  }
  const Eigen::Index s = filters_.front().stateSize();
  for (const auto & f : filters_) {
    if (f.n() != n_ || f.m() != m_ || f.stateSize() != s) {
      throw std::invalid_argument(
        "The interacting multiple model filters must share the state: with rate states in one model, every other "
        "model holds them at zero.");
    }
  }
  if (!mean_durations_.allFinite() || (mean_durations_.array() <= 0.0).any()) {
    throw std::invalid_argument("The interacting multiple model mean durations must be finite and positive.");
  }
  mu_ = mean_durations_ / mean_durations_.sum();
  z_ = Eigen::VectorXd::Zero(s);
  P_ = Eigen::MatrixXd::Zero(s, s);
  transition_ = Eigen::MatrixXd::Identity(k, k);
  predicted_ = mu_;
  mixing_ = Eigen::MatrixXd::Identity(k, k);
  log_weights_ = Eigen::VectorXd::Zero(k);
  z_before_.assign(filters_.size(), Eigen::VectorXd::Zero(s));
  P_before_.assign(filters_.size(), Eigen::MatrixXd::Zero(s, s));
  z_mixed_ = Eigen::VectorXd::Zero(s);
  P_mixed_ = Eigen::MatrixXd::Zero(s, s);
  source_z_ = Eigen::VectorXd::Zero(s);
  source_P_ = Eigen::MatrixXd::Zero(s, s);
  spread_ = Eigen::VectorXd::Zero(s);
}

void InteractingMultipleModel::reset(const Eigen::VectorXd & p, const Eigen::MatrixXd & R)
{
  for (auto & f : filters_) {
    f.reset(p, R);
  }
  mu_ = mean_durations_ / mean_durations_.sum();
  combine();
  nis_ = 0.0;
}

void InteractingMultipleModel::step(
  const Eigen::VectorXd & u0, const Eigen::VectorXd & u1,
  const Eigen::MatrixXd & G0, const Eigen::MatrixXd & G1,
  double h, const Eigen::VectorXd & p, const Eigen::MatrixXd & R)
{
  if (!std::isfinite(h) || h <= 0.0) {
    throw std::invalid_argument("The interacting multiple model step must be finite and positive.");
  }
  const auto k = static_cast<Eigen::Index>(filters_.size());
  if (k == 1) {  // nothing to mix or weigh
    filters_.front().step(u0, u1, G0, G1, h, p, R);
    combine();
    return;
  }

  // Markov chain over one step: model i leaves with probability h / tau_i (Bar-Shalom, Li and Kirubarajan, 2001,
  // ch. 11), to another at random; its stationary distribution is proportional to the mean durations.
  for (Eigen::Index i = 0; i < k; ++i) {
    const double stay = 1.0 - std::min(h / mean_durations_(i), 1.0);
    transition_.row(i).setConstant((1.0 - stay) / static_cast<double>(k - 1));
    transition_(i, i) = stay;
  }
  predicted_.noalias() = transition_.transpose() * mu_;
  for (Eigen::Index j = 0; j < k; ++j) {
    for (Eigen::Index i = 0; i < k; ++i) {
      mixing_(i, j) = transition_(i, j) * mu_(i) / predicted_(j);
    }
  }

  // Mixing: each filter starts from the estimate the others would give if its model was the active one.
  for (Eigen::Index i = 0; i < k; ++i) {
    z_before_[i] = filters_[i].state();
    P_before_[i] = filters_[i].covariance();
  }
  for (Eigen::Index j = 0; j < k; ++j) {
    z_mixed_.setZero();
    for (Eigen::Index i = 0; i < k; ++i) {
      source(i, j);
      z_mixed_ += mixing_(i, j) * source_z_;
    }
    P_mixed_.setZero();
    for (Eigen::Index i = 0; i < k; ++i) {
      source(i, j);
      spread_ = source_z_ - z_mixed_;
      P_mixed_ += mixing_(i, j) * source_P_;
      addOuter(P_mixed_, mixing_(i, j), spread_);
    }
    filters_[j].setState(z_mixed_, P_mixed_);
  }

  // Mode-matched filtering, then the model probabilities from the likelihoods of the measured momentum.
  for (Eigen::Index j = 0; j < k; ++j) {
    filters_[j].step(u0, u1, G0, G1, h, p, R);
    log_weights_(j) = std::log(predicted_(j)) + filters_[j].logLikelihood();
  }
  const double largest = log_weights_.maxCoeff();
  mu_ = (log_weights_.array() - largest).exp().matrix();
  mu_ /= mu_.sum();
  if (!mu_.allFinite()) {
    throw std::runtime_error("The interacting multiple model probabilities are not finite.");
  }
  combine();
}

void InteractingMultipleModel::source(Eigen::Index i, Eigen::Index j)
{
  source_z_ = z_before_[i];
  source_P_ = P_before_[i];
  if (filters_[i].rateModel() != DisturbanceRate::HeldAtZero ||
      filters_[j].rateModel() != DisturbanceRate::Integrated) {
    return;
  }
  // Zero for the missing rate would pull model j's rate to zero whenever model i is likely (Granstrom et al., 2015,
  // eq. 11): model j's own rate estimate and covariance, uncorrelated with the rest, leave it unbiased (eq. 13).
  const Eigen::Index r = source_z_.size() - n_ - m_;
  source_z_.tail(r) = z_before_[j].tail(r);
  source_P_.rightCols(r).setZero();
  source_P_.bottomRows(r).setZero();
  source_P_.bottomRightCorner(r, r) = P_before_[j].bottomRightCorner(r, r);
}

void InteractingMultipleModel::combine()
{
  const auto k = static_cast<Eigen::Index>(filters_.size());
  z_.setZero();
  nis_ = 0.0;
  for (Eigen::Index j = 0; j < k; ++j) {
    z_ += mu_(j) * filters_[j].state();
    nis_ += mu_(j) * filters_[j].normalizedInnovationSquared();
  }
  P_.setZero();
  for (Eigen::Index j = 0; j < k; ++j) {
    spread_ = filters_[j].state() - z_;
    P_ += mu_(j) * filters_[j].covariance();
    addOuter(P_, mu_(j), spread_);
  }
}

}  // namespace external_force_estimator
