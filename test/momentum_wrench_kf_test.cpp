// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "external_force_estimator/external_force_estimator.hpp"
#include "external_force_estimator/interacting_multiple_model.hpp"
#include "external_force_estimator/joint_space_model.hpp"
#include "arm_simulation.hpp"

using namespace arm_simulation;  // NOLINT

namespace
{

class Ros : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
const auto * const kRos = ::testing::AddGlobalTestEnvironment(new Ros);

std::vector<rclcpp::Parameter> armParameters(std::vector<rclcpp::Parameter> extra)
{
  std::vector<rclcpp::Parameter> overrides = {
    {"urdfFile", std::string(TEST_URDF)},
    {"jointNames", kArmJoints},
    {"endEffectorFrame", std::string("tool0")},
    {"armature", std::vector<double>(6, kArmature)},
    {"velocityFilterCutoffHz", 100.0},
  };
  overrides.insert(overrides.end(), extra.begin(), extra.end());
  return overrides;
}

std::unique_ptr<efe::ExternalForceEstimator> make(
  const std::string & estimator, const std::string & node_name, std::vector<rclcpp::Parameter> extra)
{
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    node_name, rclcpp::NodeOptions().parameter_overrides(armParameters(std::move(extra))));
  auto e = efe::makeExternalForceEstimator(estimator);
  e->configure(node);
  return e;
}

// A momentum_wrench_kf on the test arm: about 100 rad/s for the arm's levers at R = 1e-6 and 1 kHz.
std::unique_ptr<efe::ExternalForceEstimator> makeWrenchKf(
  const std::string & node_name, std::vector<rclcpp::Parameter> extra = {})
{
  extra.insert(extra.begin(), {{"forceProcessNoise", 1.0}, {"torqueProcessNoise", 0.1}});
  return make("momentum_wrench_kf", node_name, std::move(extra));
}

const Wrench kWorldWrench = (Wrench() << 8.0, -5.0, -10.0, 0.6, 0.4, -0.5).finished();

}  // namespace

TEST(MomentumWrenchKf, RecoversAWorldFixedWrenchWithItsUncertainty)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto samples = simulate(
    model, efe::JointFriction::none(6), worldWrench(model, [](double) {return kWorldWrench;}, 1.0), 3.0);
  pinocchio::Data data(model);
  const auto tool = model.getFrameId("tool0");

  auto kf = makeWrenchKf("momentum_wrench_kf_wrench");
  EXPECT_TRUE(kf->providesCovariance());
  double before = 0.0;
  double after = 0.0;
  for (const auto & s : samples) {
    const auto & e = kf->update(s.q, s.v, s.tau, kDt);
    if (s.t >= 0.5 && s.t < 1.0) {
      before = std::max(before, e.wrench.norm());
    }
    if (s.t >= 1.5) {
      after = std::max(after, (e.wrench - toTool(model, s.q, kWorldWrench)).norm());
      EXPECT_TRUE(e.valid) << "t " << s.t;
      EXPECT_TRUE((e.wrench_std.array() > 0.0).all() && e.wrench_std.allFinite());
      ASSERT_EQ(e.external_joint_torque_std.size(), 6);
      EXPECT_TRUE((e.external_joint_torque_std.array() > 0.0).all());
      // The external torque is the one the wrench explains: nothing is left to project.
      Eigen::Matrix<double, 6, Eigen::Dynamic> J = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero(6, 6);
      pinocchio::computeFrameJacobian(model, data, s.q, tool, pinocchio::LOCAL, J);
      EXPECT_LT((e.external_joint_torque - J.transpose() * e.wrench).norm(), 1.0e-9);
      EXPECT_EQ(e.projection_error, 0.0);
    }
  }
  EXPECT_LT(before, 0.01 * kWorldWrench.norm());
  EXPECT_LT(after, 0.01 * kWorldWrench.norm());
}

TEST(MomentumWrenchKf, AWorldFixedWrenchNeedsNoTrackingWhileTheArmMoves)
{
  // The joint torque of a world-fixed wrench changes as the arm moves, and the DKF lags it; the wrench itself does
  // not change, and the wrench filter has nothing to track.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto samples = simulate(
    model, efe::JointFriction::none(6), worldWrench(model, [](double) {return kWorldWrench;}, 0.5), 3.0);

  auto kf = makeWrenchKf("momentum_wrench_kf_moving");
  auto dkf = make("momentum_dkf", "momentum_dkf_moving", {{"disturbanceProcessNoise", std::vector<double>(6, 0.1)}});
  double kf_error = 0.0;
  double dkf_error = 0.0;
  for (const auto & s : samples) {
    const auto & a = kf->update(s.q, s.v, s.tau, kDt);
    const auto & b = dkf->update(s.q, s.v, s.tau, kDt);
    if (s.t >= 1.5) {
      const Wrench truth = toTool(model, s.q, kWorldWrench);
      kf_error = std::max(kf_error, (a.wrench - truth).norm());
      dkf_error = std::max(dkf_error, (b.wrench - truth).norm());
    }
  }
  std::cout << "largest wrench error: wrench KF " << kf_error << ", DKF " << dkf_error << "\n";
  EXPECT_LT(kf_error, 0.2 * dkf_error);
}

TEST(MomentumWrenchKf, FrictionIsNotAnExternalTorque)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto samples = simulate(
    model, someFriction(6), worldWrench(model, [](double) {return kWorldWrench;}, 1.0), 3.0);

  auto with = makeWrenchKf("momentum_wrench_kf_with_friction", {
    {"jointFriction.fc", std::vector<double>(6, 0.5)}, {"jointFriction.fv", std::vector<double>(6, 0.8)},
    {"jointFriction.kc", std::vector<double>(6, 0.01)}, {"jointFriction.as", std::vector<double>(6, 0.2)},
    {"jointFriction.vs", std::vector<double>(6, 0.2)}});
  auto without = makeWrenchKf("momentum_wrench_kf_without_friction");
  double error_with = 0.0;
  double error_without = 0.0;
  for (const auto & s : samples) {
    const auto & a = with->update(s.q, s.v, s.tau, kDt);
    const auto & b = without->update(s.q, s.v, s.tau, kDt);
    if (s.t >= 1.5) {
      const Wrench truth = toTool(model, s.q, kWorldWrench);
      error_with = std::max(error_with, (a.wrench - truth).norm());
      error_without = std::max(error_without, (b.wrench - truth).norm());
    }
  }
  EXPECT_LT(error_with, 0.01 * kWorldWrench.norm());
  EXPECT_GT(error_without, 10.0 * error_with);
}

TEST(MomentumWrenchKf, TheInnovationIsConsistentWhenTheNoiseModelIsTrue)
{
  // The filter's own model: a world-aligned wrench that is a random walk, and white velocity noise of known standard
  // deviation with no velocity filter. The normalized innovation squared then averages nv.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const double Sf = 10.0;
  const double St = 1.0;
  const double sigma_v = 2.0e-3;
  const double duration = 3.0;
  std::mt19937 rng(5);
  std::normal_distribution<double> normal;
  std::vector<Wrench> walk(static_cast<std::size_t>(duration / kDt) + 2, Wrench::Zero());
  for (std::size_t k = 1; k < walk.size(); ++k) {
    walk[k] = walk[k - 1];
    for (Eigen::Index j = 0; j < 6; ++j) {
      walk[k](j) += std::sqrt((j < 3 ? Sf : St) * kDt) * normal(rng);
    }
  }
  const auto samples = simulate(model, efe::JointFriction::none(6), worldWrench(model, [&walk](double t) {
    return walk[static_cast<std::size_t>(t / kDt + 1.0e-9)];
  }, 0.0), duration);

  auto kf = make("momentum_wrench_kf", "momentum_wrench_kf_noise", {
    {"velocityFilterCutoffHz", 1.0e6}, {"velocityStdDev", std::vector<double>(6, sigma_v)},
    {"momentumMeasurementStdDev", std::vector<double>(6, 1.0e-6)},
    {"forceProcessNoise", Sf}, {"torqueProcessNoise", St}});
  double nis = 0.0;
  int count = 0;
  for (const auto & s : samples) {
    Vector v = s.v;
    for (Eigen::Index j = 0; j < v.size(); ++j) {
      v(j) += sigma_v * normal(rng);
    }
    const auto & e = kf->update(s.q, v, s.tau, kDt);
    if (s.t >= 0.5) {
      nis += e.normalized_innovation_squared;
      ++count;
    }
  }
  nis /= count;
  std::cout << "mean NIS " << nis << " (nv = 6)\n";
  EXPECT_GT(nis, 0.85 * 6.0);
  EXPECT_LT(nis, 1.2 * 6.0);
}

TEST(MomentumWrenchKf, IsInvalidBelowTheSingularValueThreshold)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto samples = simulate(
    arm.model(), efe::JointFriction::none(6), worldWrench(arm.model(), [](double) {return kWorldWrench;}, 0.0), 0.3);
  // The test motion keeps the smallest singular value in 0.16 .. 0.20.
  auto valid = makeWrenchKf("momentum_wrench_kf_valid", {{"sigmaMinThreshold", 0.1}});
  auto invalid = makeWrenchKf("momentum_wrench_kf_invalid", {{"sigmaMinThreshold", 0.3}});
  for (const auto & s : samples) {
    const auto & a = valid->update(s.q, s.v, s.tau, kDt);
    const auto & b = invalid->update(s.q, s.v, s.tau, kDt);
    if (s.t > 0.0) {
      EXPECT_TRUE(a.valid) << "t " << s.t;
      EXPECT_FALSE(b.valid) << "t " << s.t;
      EXPECT_GT(a.jacobian_sigma_min, 0.15);
      EXPECT_LT(a.jacobian_sigma_min, 0.21);
    }
  }
}

TEST(InteractingMultipleModel, OfTwoEqualModelsIsTheirKalmanFilter)
{
  // Equal models mix to the same estimate, weigh the same, and keep the stationary probabilities.
  efe::MomentumKalmanFilterSettings settings;
  settings.momentum_process_noise = Eigen::Vector3d(1.0e-4, 2.0e-4, 0.0);
  settings.disturbance_process_noise = Eigen::Vector2d(0.5, 2.0);
  settings.initial_disturbance_std = Eigen::Vector2d(3.0, 1.0);
  efe::MomentumKalmanFilter single(3, 2, settings);
  std::vector<efe::MomentumKalmanFilter> models(2, efe::MomentumKalmanFilter(3, 2, settings));
  efe::InteractingMultipleModel imm(std::move(models), Eigen::Vector2d(1.0, 0.05));

  std::mt19937 rng(3);
  std::normal_distribution<double> normal;
  const Eigen::MatrixXd R = Eigen::Vector3d(1.0e-4, 2.0e-4, 3.0e-4).asDiagonal();
  Eigen::MatrixXd G0 = Eigen::MatrixXd::Random(3, 2);
  Eigen::VectorXd u0 = Eigen::VectorXd::Random(3);
  Eigen::VectorXd p = Eigen::VectorXd::Zero(3);
  single.reset(p, R);
  imm.reset(p, R);
  for (int k = 0; k < 500; ++k) {
    const Eigen::MatrixXd G1 = G0 + 0.01 * Eigen::MatrixXd::Random(3, 2);
    const Eigen::VectorXd u1 = u0 + 0.1 * Eigen::VectorXd::Random(3);
    for (Eigen::Index j = 0; j < 3; ++j) {
      p(j) += kDt * (u1(j) + G1.row(j).sum()) + 0.01 * normal(rng);
    }
    single.step(u0, u1, G0, G1, kDt, p, R);
    imm.step(u0, u1, G0, G1, kDt, p, R);
    ASSERT_LT((imm.state() - single.state()).norm(), 1.0e-9 * (1.0 + single.state().norm())) << "step " << k;
    ASSERT_LT((imm.covariance() - single.covariance()).norm(), 1.0e-9 * single.covariance().norm()) << "step " << k;
    ASSERT_NEAR(imm.probabilities()(1), 0.05 / 1.05, 1.0e-9);
    G0 = G1;
    u0 = u1;
  }
}

TEST(MomentumWrenchKf, TheStepModelRemovesTheCrossAxisTransientOfATorqueStep)
{
  // A hold model with a slow torque prior lets the force states take a torque step at first. The step model, whose
  // prior has the same bandwidth along every joint direction, takes over at the step and has no such transient; at
  // rest the hold model is active.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const Wrench torque_step = (Wrench() << 0.0, 0.0, 0.0, 0.0, 0.0, 1.0).finished();
  const auto samples = simulate(model, efe::JointFriction::none(6), worldWrench(model, [&](double t) {
    return (t >= 1.0 ? torque_step : Wrench::Zero()).eval();
  }, 0.0), 2.0);
  const double sigma_v = 1.0e-3;
  const std::vector<rclcpp::Parameter> hold = {
    {"velocityFilterCutoffHz", 1.0e6}, {"velocityStdDev", std::vector<double>(6, sigma_v)},
    {"momentumMeasurementStdDev", std::vector<double>(6, 1.0e-6)},
    {"forceProcessNoise", 1.0e-3}, {"torqueProcessNoise", 1.0e-7}};  // about 70 and 16 rad/s on this arm
  auto one = make("momentum_wrench_kf", "momentum_wrench_kf_one_model", hold);
  auto extra = hold;
  extra.insert(extra.end(), {{"multipleModel.enabled", true}, {"multipleModel.stepBandwidth", 150.0}});
  auto imm = make("momentum_wrench_kf", "momentum_wrench_kf_two_models", extra);

  std::mt19937 rng(7);
  std::normal_distribution<double> normal;
  double one_off_axis = 0.0;
  double imm_off_axis = 0.0;
  double rest_probability = 0.0;
  int rest_count = 0;
  double step_probability = 0.0;
  double imm_settled = 0.0;
  for (const auto & s : samples) {
    Vector v = s.v;
    for (Eigen::Index j = 0; j < v.size(); ++j) {
      v(j) += sigma_v * normal(rng);
    }
    const auto & a = one->update(s.q, v, s.tau, kDt);
    const auto & b = imm->update(s.q, v, s.tau, kDt);
    // The force is zero throughout: its error, in the tool axes, is the transient on the other axes.
    if (s.t >= 1.0 && s.t < 1.5) {
      one_off_axis = std::max(one_off_axis, a.wrench.head<3>().norm());
      imm_off_axis = std::max(imm_off_axis, b.wrench.head<3>().norm());
    }
    if (s.t >= 0.5 && s.t < 1.0) {
      rest_probability += b.step_probability;
      ++rest_count;
    }
    if (s.t >= 1.0 && s.t < 1.02) {
      step_probability = std::max(step_probability, b.step_probability);
    }
    if (s.t >= 1.5) {
      imm_settled = std::max(imm_settled, (b.wrench - toTool(model, s.q, torque_step)).norm());
    }
  }
  rest_probability /= rest_count;
  std::cout << "largest force at the torque step: one model " << one_off_axis << " N, two models " << imm_off_axis
            << " N; step probability at rest " << rest_probability << ", after the step " << step_probability << "\n";
  EXPECT_LT(imm_off_axis, 0.3 * one_off_axis);
  EXPECT_LT(rest_probability, 0.1);
  EXPECT_GT(step_probability, 0.5);
  EXPECT_LT(imm_settled, 0.1);
}
