// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__JOINT_SPACE_MODEL_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__JOINT_SPACE_MODEL_HPP_

#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/model.hpp>

namespace external_force_estimator
{

/**
 * The fixed-base Pinocchio model of a URDF in which only the named joints move; every other joint is locked at zero.
 * Each named joint has one degree of freedom, so q, v and tau have one entry per joint. The names may come in any
 * order: toModel() and toJoints() map between that order and the model's.
 */
class JointSpaceModel
{
public:
  /// armature: the reflected inertia of each joint [kg m^2], in the order of joint_names; empty = none. Throws
  /// std::invalid_argument on an unknown, repeated or multi-DoF joint, or a wrong armature.
  JointSpaceModel(
    const std::string & urdf_file, const std::vector<std::string> & joint_names,
    const std::vector<double> & armature = {});

  const pinocchio::Model & model() const { return model_; }
  const std::vector<std::string> & jointNames() const { return joint_names_; }
  std::size_t size() const { return joint_names_.size(); }

  /// The model index of joint j of jointNames().
  Eigen::Index modelIndex(std::size_t j) const { return model_index_[j]; }

  /// From the order of jointNames() to the model's, and back. out must have size() entries; nothing is allocated.
  template<class In, class Out>
  void toModel(const In & joints, Out & model) const
  {
    for (std::size_t j = 0; j < model_index_.size(); ++j) {
      model[model_index_[j]] = joints[j];
    }
  }
  template<class In, class Out>
  void toJoints(const In & model, Out & joints) const
  {
    for (std::size_t j = 0; j < model_index_.size(); ++j) {
      joints[j] = model[model_index_[j]];
    }
  }

  /// A per-joint array in the order of jointNames(), in the model's order. Empty stays empty.
  std::vector<double> toModelOrder(const std::vector<double> & joints, const std::string & name) const;

private:
  pinocchio::Model model_;
  std::vector<std::string> joint_names_;
  std::vector<Eigen::Index> model_index_;
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__JOINT_SPACE_MODEL_HPP_
