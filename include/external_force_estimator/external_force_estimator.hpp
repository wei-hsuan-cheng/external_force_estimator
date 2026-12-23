// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_HPP_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "external_force_estimator/external_wrench_estimate.hpp"

namespace external_force_estimator
{

/// The part of an estimator's configuration that does not depend on which estimator runs. Each concrete estimator
/// fills it from its OWN parameters.
struct EstimatorCommonSettings
{
  std::vector<std::string> joint_names;  //!< the joints read, in the order of every per-joint vector
  std::string frame;                     //!< the frame the wrench acts at and is expressed in
  bool publish{true};
  std::string topic;
  double publish_rate{100.0};
  double status_log_period{2.0};
};

/**
 * An external force estimator: the algorithm plus its parameters. ExternalForceEstimatorController runs one as a
 * ros2_control controller. Abstract: the concrete class decides WHICH estimator runs, and declares only that
 * estimator's parameters, at the root of its controller's node.
 *
 * q, v and tau (the effort state, i.e. the motor torque) are in the order of settings().joint_names, and so is the
 * external joint torque of the estimate.
 */
class ExternalForceEstimator
{
public:
  virtual ~ExternalForceEstimator() = default;

  /// Declare and read this estimator's parameters, then build it. Throws std::exception on a bad configuration.
  virtual void configure(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node) = 0;

  /// Restart from the given sample: the estimate is invalid until the next update.
  virtual void reset(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau) = 0;

  /// One step of dt seconds. Throws std::invalid_argument on a nonfinite sample.
  virtual const ExternalWrenchEstimate & update(
    const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau, double dt) = 0;

  /// Whether the estimate carries standard deviations (external_joint_torque_std, wrench_std) and an innovation.
  virtual bool providesCovariance() const { return false; }

  const EstimatorCommonSettings & settings() const { return settings_; }

  /// Log name, e.g. "momentum_observer".
  const std::string & name() const { return name_; }

protected:
  explicit ExternalForceEstimator(std::string name) : name_(std::move(name)) {}

  EstimatorCommonSettings settings_;

private:
  std::string name_;
};

/// The estimator of the given name; throws std::invalid_argument for an unknown one.
std::unique_ptr<ExternalForceEstimator> makeExternalForceEstimator(const std::string & name);

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_HPP_
