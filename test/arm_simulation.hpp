// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.
//
// A simulated 6-DoF arm (test/fixtures/six_dof_arm.urdf) for the estimator tests.

#ifndef EXTERNAL_FORCE_ESTIMATOR__TEST__ARM_SIMULATION_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__TEST__ARM_SIMULATION_HPP_

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>

#include "external_force_estimator/joint_friction.hpp"

namespace arm_simulation
{

namespace efe = external_force_estimator;
using Vector = Eigen::VectorXd;
using Wrench = Eigen::Matrix<double, 6, 1>;

inline const std::vector<std::string> kArmJoints = {
  "joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
constexpr double kDt = 1.0e-3;       // observer period
constexpr int kSubsteps = 10;        // plant steps per observer period
constexpr double kArmature = 0.02;   // [kg m^2], every joint

struct Sample
{
  double t;
  Vector q;
  Vector v;
  Vector tau;  // the motor torque, what the effort state reads
};

// The arm of `model` (model order) moving along a ramp from q0 at `speed` under gravity compensation and a PD law.
// Its links also see the external torque external(t, q) and minus the joint friction. The motor torque is held over
// each observer period, so the samples are what a 1 kHz controller would read.
inline std::vector<Sample> simulate(
  const pinocchio::Model & model, const efe::JointFriction & friction,
  const std::function<Vector(double, const Vector &)> & external, double duration)
{
  pinocchio::Data data(model);
  const Eigen::Index n = model.nv;
  Vector q0(n);
  Vector speed(n);
  q0.setConstant(0.2);
  speed.setConstant(0.2);
  // Away from singular configurations: the smallest singular value of the tool0 Jacobian stays in 0.16 .. 0.20.
  q0.head(6) << 0.0, 0.3, 1.8, 0.2, 1.2, 0.0;
  speed.head(6) << 0.2, 0.1, -0.15, 0.3, 0.1, 0.3;
  Vector q = q0;
  Vector v = speed;
  std::vector<Sample> samples;
  for (int k = 0; k * kDt <= duration; ++k) {
    const double t = k * kDt;
    const Vector gravity = pinocchio::computeGeneralizedGravity(model, data, q);
    const Vector tau = gravity + 200.0 * (q0 + speed * t - q) + 20.0 * (speed - v);
    samples.push_back({t, q, v, tau});
    for (int s = 0; s < kSubsteps; ++s) {
      const double h = kDt / kSubsteps;
      const Vector g = pinocchio::computeGeneralizedGravity(model, data, q);
      const Vector tau_links = tau - (friction.active() ? friction.torque(v, g) : Vector::Zero(n)) +
        external(t + s * h, q);
      v += h * pinocchio::aba(model, data, q, v, tau_links);
      q += h * v;
    }
  }
  return samples;
}

// J^T W at the tool0 frame, W in the tool0 axes (Pinocchio LOCAL).
inline std::function<Vector(double, const Vector &)> toolWrench(
  const pinocchio::Model & model, const Wrench & W, double on)
{
  auto data = std::make_shared<pinocchio::Data>(model);
  const auto tool = model.getFrameId("tool0");
  return [&model, data, tool, W, on](double t, const Vector & q) {
    if (t < on) {
      return Vector::Zero(model.nv).eval();
    }
    Eigen::Matrix<double, 6, Eigen::Dynamic> J = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, model.nv);
    pinocchio::computeFrameJacobian(model, *data, q, tool, pinocchio::LOCAL, J);
    return (J.transpose() * W).eval();
  };
}

// J_W^T W at the tool0 frame, W in world-aligned axes at its origin (Pinocchio LOCAL_WORLD_ALIGNED): a contact force
// fixed in the world while the arm moves. W(t) may change.
inline std::function<Vector(double, const Vector &)> worldWrench(
  const pinocchio::Model & model, std::function<Wrench(double)> W, double on)
{
  auto data = std::make_shared<pinocchio::Data>(model);
  const auto tool = model.getFrameId("tool0");
  return [&model, data, tool, W, on](double t, const Vector & q) {
    if (t < on) {
      return Vector::Zero(model.nv).eval();
    }
    Eigen::Matrix<double, 6, Eigen::Dynamic> J = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, model.nv);
    pinocchio::computeFrameJacobian(model, *data, q, tool, pinocchio::LOCAL_WORLD_ALIGNED, J);
    return (J.transpose() * W(t)).eval();
  };
}

// A world-aligned wrench in the tool0 axes at q.
inline Wrench toTool(const pinocchio::Model & model, const Vector & q, const Wrench & world)
{
  pinocchio::Data data(model);
  pinocchio::framesForwardKinematics(model, data, q);
  const Eigen::Matrix3d Rt = data.oMf[model.getFrameId("tool0")].rotation().transpose();
  Wrench local;
  local << Rt * world.head<3>(), Rt * world.tail<3>();
  return local;
}

inline efe::JointFriction someFriction(std::size_t n)
{
  return efe::JointFriction::create(
    n, std::vector<double>(n, 0.5), std::vector<double>(n, 0.8), std::vector<double>(n, 0.01),
    std::vector<double>(n, 0.2), std::vector<double>(n, 0.2), 0.01);
}

inline const Wrench kWrench = (Wrench() << 6.0, -4.0, 9.0, 0.5, -0.3, 0.4).finished();

}  // namespace arm_simulation

#endif  // EXTERNAL_FORCE_ESTIMATOR__TEST__ARM_SIMULATION_HPP_
