// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/external_force_estimator.hpp"

#include <stdexcept>

#include "external_force_estimator/momentum_dkf_estimator.hpp"
#include "external_force_estimator/momentum_observer_estimator.hpp"
#include "external_force_estimator/momentum_wrench_kf_estimator.hpp"

namespace external_force_estimator
{

std::unique_ptr<ExternalForceEstimator> makeExternalForceEstimator(const std::string & name)
{
  if (name == "momentum_observer") {
    return std::make_unique<MomentumObserverEstimator>();
  }
  if (name == "momentum_dkf") {
    return std::make_unique<MomentumDkfEstimator>();
  }
  if (name == "momentum_wrench_kf") {
    return std::make_unique<MomentumWrenchKfEstimator>();
  }
  throw std::invalid_argument("Unknown external force estimator '" + name + "'.");
}

}  // namespace external_force_estimator
