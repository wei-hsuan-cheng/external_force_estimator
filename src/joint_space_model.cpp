// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/joint_space_model.hpp"

#include <algorithm>
#include <cmath>
#include <set>
#include <stdexcept>

#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

namespace external_force_estimator
{

JointSpaceModel::JointSpaceModel(
  const std::string & urdf_file, const std::vector<std::string> & joint_names, const std::vector<double> & armature)
: joint_names_(joint_names)
{
  if (joint_names_.empty()) {
    throw std::invalid_argument("jointNames is empty.");
  }
  if (std::set<std::string>(joint_names_.begin(), joint_names_.end()).size() != joint_names_.size()) {
    throw std::invalid_argument("jointNames repeats a joint.");
  }

  pinocchio::Model full;
  pinocchio::urdf::buildModel(urdf_file, full);
  for (const auto & name : joint_names_) {
    if (!full.existJointName(name)) {
      throw std::invalid_argument("Joint '" + name + "' is not in " + urdf_file + ".");
    }
  }
  std::vector<pinocchio::JointIndex> locked;
  for (pinocchio::JointIndex id = 1; id < static_cast<pinocchio::JointIndex>(full.njoints); ++id) {
    if (std::find(joint_names_.begin(), joint_names_.end(), full.names[id]) == joint_names_.end()) {
      locked.push_back(id);
    }
  }
  model_ = locked.empty() ? full : pinocchio::buildReducedModel(full, locked, pinocchio::neutral(full));

  for (const auto & name : joint_names_) {
    const auto & joint = model_.joints[model_.getJointId(name)];
    if (joint.nq() != 1 || joint.nv() != 1) {
      throw std::invalid_argument("Joint '" + name + "' does not have one degree of freedom.");
    }
    model_index_.push_back(joint.idx_v());
  }

  if (armature.empty()) {
    return;
  }
  if (armature.size() != joint_names_.size()) {
    throw std::invalid_argument(
      "armature must contain " + std::to_string(joint_names_.size()) + " values, got " +
      std::to_string(armature.size()) + ".");
  }
  for (std::size_t j = 0; j < armature.size(); ++j) {
    if (!std::isfinite(armature[j]) || armature[j] < 0.0) {
      throw std::invalid_argument("armature must be finite and non-negative.");
    }
    model_.armature(model_index_[j]) = armature[j];
  }
}

std::vector<double> JointSpaceModel::toModelOrder(const std::vector<double> & joints, const std::string & name) const
{
  if (joints.empty()) {
    return {};
  }
  if (joints.size() != size()) {
    throw std::invalid_argument(
      name + " must contain " + std::to_string(size()) + " values, got " + std::to_string(joints.size()) + ".");
  }
  std::vector<double> model(joints.size());
  toModel(joints, model);
  return model;
}

}  // namespace external_force_estimator
