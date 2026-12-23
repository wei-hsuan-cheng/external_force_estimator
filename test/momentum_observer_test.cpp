// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include <gtest/gtest.h>

#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <pinocchio/algorithm/aba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "external_force_estimator/estimate_state_interfaces.hpp"
#include "external_force_estimator/external_force_estimator.hpp"
#include "external_force_estimator/joint_space_model.hpp"
#include "external_force_estimator/momentum_observer.hpp"

namespace efe = external_force_estimator;
using Vector = Eigen::VectorXd;
using Wrench = Eigen::Matrix<double, 6, 1>;

namespace
{

const std::vector<std::string> kArmJoints = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"};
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
std::vector<Sample> simulate(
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
std::function<Vector(double, const Vector &)> toolWrench(const pinocchio::Model & model, const Wrench & W, double on)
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

efe::MomentumObserverSettings settings(Eigen::Index n)
{
  efe::MomentumObserverSettings s;
  s.observer_gains = Vector::Constant(n, 100.0);
  s.velocity_filter_cutoff_hz = 100.0;
  s.torque_bias = Vector::Zero(n);
  s.joint_torque_std_dev = Vector::Ones(n);
  return s;
}

efe::JointFriction someFriction(std::size_t n)
{
  return efe::JointFriction::create(
    n, std::vector<double>(n, 0.5), std::vector<double>(n, 0.8), std::vector<double>(n, 0.01),
    std::vector<double>(n, 0.2), std::vector<double>(n, 0.2), 0.01);
}

const Wrench kWrench = (Wrench() << 6.0, -4.0, 9.0, 0.5, -0.3, 0.4).finished();

// The largest wrench error over the samples at or after `from`.
double worstError(efe::MomentumObserver & observer, const std::vector<Sample> & samples, const Wrench & W, double from)
{
  double worst = 0.0;
  for (const auto & s : samples) {
    const auto & e = observer.update(s.q, s.v, s.tau, kDt);
    if (s.t >= from) {
      worst = std::max(worst, (e.wrench - W).norm());
    }
  }
  return worst;
}

}  // namespace

TEST(JointSpaceModel, LocksTheOtherJointsAndMapsAnyOrder)
{
  const std::vector<std::string> shuffled = {"joint_4", "joint_1", "joint_6", "joint_2", "joint_5", "joint_3"};
  const std::vector<double> armature = {0.4, 0.1, 0.6, 0.2, 0.5, 0.3};
  const efe::JointSpaceModel arm(TEST_URDF, shuffled, armature);
  ASSERT_EQ(arm.model().nv, 6);  // finger_joint is locked
  EXPECT_TRUE(arm.model().existFrame("tool0"));
  for (std::size_t j = 0; j < shuffled.size(); ++j) {
    EXPECT_EQ(arm.model().names[arm.model().getJointId(shuffled[j])], shuffled[j]);
    EXPECT_EQ(arm.model().joints[arm.model().getJointId(shuffled[j])].idx_v(), arm.modelIndex(j));
    EXPECT_DOUBLE_EQ(arm.model().armature(arm.modelIndex(j)), armature[j]);
  }
  // joint_k is model index k - 1, so the armature in model order is 0.1 ... 0.6.
  const std::vector<double> ordered = arm.toModelOrder(armature, "armature");
  for (std::size_t i = 0; i < ordered.size(); ++i) {
    EXPECT_DOUBLE_EQ(ordered[i], 0.1 * static_cast<double>(i + 1));
  }
  std::vector<double> back(6);
  arm.toJoints(ordered, back);
  EXPECT_EQ(back, armature);

  EXPECT_EQ(efe::JointSpaceModel(TEST_URDF, {"joint_1", "finger_joint"}).model().nv, 2);
  EXPECT_THROW(efe::JointSpaceModel(TEST_URDF, {"joint_1", "joint_7"}), std::invalid_argument);
  EXPECT_THROW(efe::JointSpaceModel(TEST_URDF, {"joint_1", "joint_1"}), std::invalid_argument);
  EXPECT_THROW(efe::JointSpaceModel(TEST_URDF, {"joint_1"}, {0.1, 0.2}), std::invalid_argument);
  EXPECT_THROW(arm.toModelOrder({1.0}, "observerGains"), std::invalid_argument);
}

TEST(MomentumObserver, RecoversAToolWrench)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto none = efe::JointFriction::none(6);
  const auto samples = simulate(model, none, toolWrench(model, kWrench, 1.0), 3.0);

  efe::MomentumObserver observer(model, model.getFrameId("tool0"), none, settings(6));
  double before = 0.0;
  double after = 0.0;
  for (const auto & s : samples) {
    const auto & e = observer.update(s.q, s.v, s.tau, kDt);
    if (s.t >= 0.5 && s.t < 1.0) {
      before = std::max(before, e.wrench.norm());
    }
    if (s.t >= 1.5) {
      after = std::max(after, (e.wrench - kWrench).norm());
      EXPECT_TRUE(e.valid) << "t " << s.t;
    }
  }
  EXPECT_LT(before, 0.01 * kWrench.norm());
  EXPECT_LT(after, 0.01 * kWrench.norm());
}

TEST(MomentumObserver, FrictionIsNotAnExternalTorque)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto friction = someFriction(6);
  const auto samples = simulate(model, friction, toolWrench(model, kWrench, 1.0), 3.0);

  efe::MomentumObserver with(model, model.getFrameId("tool0"), friction, settings(6));
  efe::MomentumObserver without(model, model.getFrameId("tool0"), efe::JointFriction::none(6), settings(6));
  const double error_with = worstError(with, samples, kWrench, 1.5);
  const double error_without = worstError(without, samples, kWrench, 1.5);
  EXPECT_LT(error_with, 0.01 * kWrench.norm());
  EXPECT_GT(error_without, 10.0 * error_with);
}

TEST(MomentumObserver, ATorqueNoToolWrenchExplainsIsInvalid)
{
  // The finger joint does not move tool0, so a torque on it alone is not a tool0 wrench.
  const std::vector<std::string> joints = {"joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6",
    "finger_joint"};
  const efe::JointSpaceModel arm(TEST_URDF, joints, std::vector<double>(7, kArmature));
  const auto & model = arm.model();
  const auto finger = arm.modelIndex(6);
  const auto none = efe::JointFriction::none(7);
  const auto samples = simulate(model, none, [&model, finger](double t, const Vector &) {
    Vector tau = Vector::Zero(model.nv);
    tau(finger) = t >= 1.0 ? 0.5 : 0.0;
    return tau;
  }, 2.0);

  efe::MomentumObserver observer(model, model.getFrameId("tool0"), none, settings(7));
  for (const auto & s : samples) {
    const auto & e = observer.update(s.q, s.v, s.tau, kDt);
    if (s.t >= 1.5) {
      EXPECT_NEAR(e.external_joint_torque(finger), 0.5, 0.005) << "t " << s.t;
      EXPECT_GT(e.relative_projection_error, 0.9) << "t " << s.t;
      EXPECT_FALSE(e.valid) << "t " << s.t;
    }
  }
}

TEST(MomentumObserverEstimator, ReadsItsParametersAndTakesTheJointsInAnyOrder)
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  // The arm's joints listed in another order, with every per-joint parameter in that order.
  const std::vector<std::string> shuffled = {"joint_4", "joint_1", "joint_6", "joint_2", "joint_5", "joint_3"};
  const std::vector<std::size_t> model_index = {3, 0, 5, 1, 4, 2};
  const std::vector<double> gains_model = {80.0, 90.0, 100.0, 110.0, 120.0, 130.0};
  const std::vector<double> std_model = {1.0, 1.2, 0.8, 2.0, 1.5, 0.5};
  const std::vector<double> bias_model = {0.01, -0.02, 0.03, 0.0, 0.01, -0.01};
  const auto shuffle = [&model_index](const std::vector<double> & model) {
    std::vector<double> joints(model.size());
    for (std::size_t j = 0; j < joints.size(); ++j) {
      joints[j] = model[model_index[j]];
    }
    return joints;
  };
  const std::vector<double> friction_model = {0.5, 0.4, 0.3, 0.2, 0.1, 0.05};

  const auto options = rclcpp::NodeOptions().parameter_overrides({
    {"urdfFile", std::string(TEST_URDF)},
    {"jointNames", shuffled},
    {"endEffectorFrame", std::string("tool0")},
    {"armature", std::vector<double>(6, kArmature)},
    {"jointFriction.fc", shuffle(friction_model)},
    {"jointFriction.fv", shuffle(friction_model)},
    {"observerGains", shuffle(gains_model)},
    {"velocityFilterCutoffHz", 100.0},
    {"torqueBias", shuffle(bias_model)},
    {"jointTorqueStdDev", shuffle(std_model)},
    {"topic", std::string("/test_wrench")},
    {"publishRate", 50.0},
  });
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("momentum_observer_test", options);
  auto estimator = efe::makeExternalForceEstimator("momentum_observer");
  estimator->configure(node);
  EXPECT_EQ(estimator->name(), "momentum_observer");
  EXPECT_EQ(estimator->settings().joint_names, shuffled);
  EXPECT_EQ(estimator->settings().frame, "tool0");
  EXPECT_EQ(estimator->settings().topic, "/test_wrench");
  EXPECT_DOUBLE_EQ(estimator->settings().publish_rate, 50.0);
  EXPECT_THROW(efe::makeExternalForceEstimator("kalman"), std::invalid_argument);

  // The same observer, built directly in model order.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto friction = efe::JointFriction::create(6, friction_model, friction_model, {}, {}, {}, 0.01);
  auto s = settings(6);
  s.observer_gains = Eigen::Map<const Vector>(gains_model.data(), 6);
  s.joint_torque_std_dev = Eigen::Map<const Vector>(std_model.data(), 6);
  s.torque_bias = Eigen::Map<const Vector>(bias_model.data(), 6);
  efe::MomentumObserver direct(model, model.getFrameId("tool0"), friction, s);

  const auto samples = simulate(model, friction, toolWrench(model, kWrench, 0.5), 1.5);
  Vector q(6);
  Vector v(6);
  Vector tau(6);
  for (const auto & sample : samples) {
    for (std::size_t j = 0; j < 6; ++j) {
      q(j) = sample.q(model_index[j]);
      v(j) = sample.v(model_index[j]);
      tau(j) = sample.tau(model_index[j]) + bias_model[model_index[j]];  // the effort state reads the bias too
    }
    const auto & a = estimator->update(q, v, tau, kDt);
    const auto & b = direct.update(sample.q, sample.v, sample.tau + s.torque_bias, kDt);
    ASSERT_EQ(a.wrench, b.wrench) << "t " << sample.t;
    ASSERT_EQ(a.valid, b.valid);
    for (std::size_t j = 0; j < 6; ++j) {
      ASSERT_EQ(a.external_joint_torque(j), b.external_joint_torque(model_index[j]));
    }
  }
  EXPECT_LT((direct.estimate().wrench - kWrench).norm(), 0.01 * kWrench.norm());

  // The exported layout: the wrench, its validity and diagnostics, then one external torque per joint.
  const auto names = efe::estimate_interfaces::names(shuffled);
  ASSERT_EQ(names.size(), 12u + 6u);
  EXPECT_EQ(names.front(), "wrench.force.x");
  EXPECT_EQ(names[6], "valid");
  EXPECT_EQ(names[12], "external_torque.joint_4");
  std::vector<double> values(names.size());
  const auto & e = estimator->update(q, v, tau, kDt);
  efe::estimate_interfaces::pack(e, values);
  EXPECT_EQ(values[2], e.wrench(2));
  EXPECT_EQ(values[6], 1.0);
  EXPECT_EQ(values[7], e.observer_residual_norm);
  EXPECT_EQ(values[12], e.external_joint_torque(0));
  rclcpp::shutdown();
}
