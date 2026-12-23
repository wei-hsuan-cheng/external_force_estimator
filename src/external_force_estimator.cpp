// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/external_force_estimator.hpp"

#include <stdexcept>

#include "external_force_estimator/momentum_observer_estimator.hpp"

namespace external_force_estimator
{

std::unique_ptr<ExternalForceEstimator> makeExternalForceEstimator(const std::string & name)
{
  if (name == "momentum_observer") {
    return std::make_unique<MomentumObserverEstimator>();
  }
  throw std::invalid_argument("Unknown external force estimator '" + name + "'.");
}

}  // namespace external_force_estimator
