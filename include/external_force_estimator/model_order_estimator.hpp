// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__MODEL_ORDER_ESTIMATOR_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__MODEL_ORDER_ESTIMATOR_HPP_

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include "external_force_estimator/external_force_estimator.hpp"
#include "external_force_estimator/joint_friction.hpp"
#include "external_force_estimator/joint_space_model.hpp"
#include "external_force_estimator/wrench_projection.hpp"

namespace external_force_estimator
{

/**
 * An estimator built on a JointSpaceModel: it maps the samples from the order of its jointNames to the model's, and
 * the estimate back. The helpers read the parameters every model-based estimator has, with the same names, from the
 * generated parameter struct of the concrete estimator.
 */
class ModelOrderEstimator : public ExternalForceEstimator
{
protected:
  using ExternalForceEstimator::ExternalForceEstimator;

  /// A per-joint parameter in the order of jointNames, in the model's order; empty = fallback for every joint.
  Eigen::VectorXd perJoint(const std::vector<double> & values, double fallback, const std::string & name) const;

  /// Build the model and fill settings_ from the parameters common to every model-based estimator, and the
  /// projection settings from those of the estimators that project an external joint torque onto a wrench.
  template<class Params>
  void configureCommon(const Params & p)
  {
    configureModel(p);
    projection_settings_.joint_torque_std_dev = perJoint(p.jointTorqueStdDev, 1.0, "jointTorqueStdDev");
    projection_settings_.damping_min = p.dampingMin;
    projection_settings_.damping_high = p.dampingHigh;
    projection_settings_.sigma_min_threshold = p.sigmaMinThreshold;
    projection_settings_.relative_projection_error_threshold = p.relativeProjectionErrorThreshold;
  }

  /// Build the model and fill settings_ from the parameters common to every model-based estimator.
  template<class Params>
  void configureModel(const Params & p)
  {
    model_ = std::make_unique<JointSpaceModel>(p.urdfFile, p.jointNames, p.armature);
    if (!model_->model().existFrame(p.endEffectorFrame)) {
      throw std::invalid_argument("endEffectorFrame '" + p.endEffectorFrame + "' is not in " + p.urdfFile + ".");
    }
    frame_id_ = model_->model().getFrameId(p.endEffectorFrame);

    const auto & f = p.jointFriction;
    friction_ = JointFriction::create(
      model_->size(), model_->toModelOrder(f.fc, "jointFriction.fc"), model_->toModelOrder(f.fv, "jointFriction.fv"),
      model_->toModelOrder(f.kc, "jointFriction.kc"), model_->toModelOrder(f.as, "jointFriction.as"),
      model_->toModelOrder(f.vs, "jointFriction.vs"), f.coulombEpsilon);

    settings_.joint_names = p.jointNames;
    settings_.frame = p.endEffectorFrame;
    settings_.publish = p.publish;
    settings_.topic = p.topic;
    settings_.publish_rate = p.publishRate;
    settings_.status_log_period = p.statusLogPeriod;
    allocate();
  }

  /// Copy the sample into q_, v_ and tau_ in the model's order.
  void toModel(const Eigen::VectorXd & q, const Eigen::VectorXd & v, const Eigen::VectorXd & tau);

  /// The estimate in the order of jointNames.
  const ExternalWrenchEstimate & toJoints(const ExternalWrenchEstimate & estimate);

  std::unique_ptr<JointSpaceModel> model_;
  std::size_t frame_id_{0};
  JointFriction friction_;
  WrenchProjectionSettings projection_settings_;
  Eigen::VectorXd q_;    // model order
  Eigen::VectorXd v_;
  Eigen::VectorXd tau_;
  ExternalWrenchEstimate estimate_;  // joint order

private:
  void allocate();
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__MODEL_ORDER_ESTIMATOR_HPP_
