// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_ESTIMATOR_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_ESTIMATOR_HPP_

#include <memory>

#include "external_force_estimator/external_force_estimator.hpp"
#include "external_force_estimator/joint_space_model.hpp"
#include "external_force_estimator/momentum_observer.hpp"

namespace external_force_estimator
{

/**
 * The momentum observer (momentum_observer.hpp) as an ExternalForceEstimator. Declares only this estimator's
 * parameters (config/momentum_observer_parameter.yaml) and maps between the order of its jointNames and the model's.
 */
class MomentumObserverEstimator : public ExternalForceEstimator
{
public:
  MomentumObserverEstimator();

  void configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node) override;
  void reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau) override;
  const ExternalWrenchEstimate & update(
    const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt) override;

private:
  void toModel(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau);
  const ExternalWrenchEstimate & toJoints(const ExternalWrenchEstimate & estimate);

  std::unique_ptr<JointSpaceModel> model_;
  std::unique_ptr<MomentumObserver> observer_;
  Eigen::VectorXd q_;    // model order
  Eigen::VectorXd v_;
  Eigen::VectorXd tau_;
  ExternalWrenchEstimate estimate_;  // joint order
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MOMENTUM_OBSERVER_ESTIMATOR_HPP_
