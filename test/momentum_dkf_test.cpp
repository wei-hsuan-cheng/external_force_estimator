// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include "external_force_estimator/estimate_state_interfaces.hpp"
#include "external_force_estimator/external_force_estimator.hpp"
#include "external_force_estimator/joint_space_model.hpp"
#include "external_force_estimator/momentum_dynamics.hpp"
#include "external_force_estimator/momentum_kalman_filter.hpp"
#include "arm_simulation.hpp"

using namespace arm_simulation;  // NOLINT
using Matrix = Eigen::MatrixXd;

namespace
{

class Ros : public ::testing::Environment
{
public:
  void SetUp() override { rclcpp::init(0, nullptr); }
  void TearDown() override { rclcpp::shutdown(); }
};
const auto * const kRos = ::testing::AddGlobalTestEnvironment(new Ros);

efe::MomentumKalmanFilterSettings filterSettings(Eigen::Index n, Eigen::Index m, double Sp, double Sd)
{
  efe::MomentumKalmanFilterSettings s;
  s.momentum_process_noise = Vector::Constant(n, Sp);
  s.disturbance_process_noise = Vector::Constant(m, Sd);
  s.initial_disturbance_std = Vector::Constant(m, 1.0);
  return s;
}

// A momentum_dkf on the test arm, with its parameters overridden.
std::unique_ptr<efe::ExternalForceEstimator> makeDkf(
  const std::string & node_name, std::vector<rclcpp::Parameter> extra = {})
{
  std::vector<rclcpp::Parameter> overrides = {
    {"urdfFile", std::string(TEST_URDF)},
    {"jointNames", kArmJoints},
    {"endEffectorFrame", std::string("tool0")},
    {"armature", std::vector<double>(6, kArmature)},
    {"velocityFilterCutoffHz", 100.0},
    // 100 rad/s at R = 1e-6 and 1 kHz, the bandwidth of the momentum observer tests.
    {"disturbanceProcessNoise", std::vector<double>(6, 0.1)},
  };
  overrides.insert(overrides.end(), extra.begin(), extra.end());
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    node_name, rclcpp::NodeOptions().parameter_overrides(overrides));
  auto estimator = efe::makeExternalForceEstimator("momentum_dkf");
  estimator->configure(node);
  return estimator;
}

}  // namespace

TEST(MomentumKalmanFilter, IsASecondOrderButterworthOfTheDisturbance)
{
  // Without momentum process noise the steady-state filter of a step in d is a Butterworth low-pass with natural
  // frequency (S_d / (R h))^(1/4): the 10-90 % rise time of a first-order filter of gain wn, and 4.3 % overshoot.
  const double h = 1.0e-3;
  const double R = 1.0e-6;
  const double wn = 100.0;
  efe::MomentumKalmanFilter filter(1, 1, filterSettings(1, 1, 0.0, std::pow(wn, 4) * R * h));
  const Matrix G = Matrix::Identity(1, 1);
  const Matrix Rm = Matrix::Constant(1, 1, R);
  const Vector u = Vector::Constant(1, 0.3);
  Vector p = Vector::Zero(1);
  filter.reset(p, Rm);
  // Converge to the steady-state gain without a disturbance first.
  for (int k = 0; k < 2000; ++k) {
    p += h * u;
    filter.step(u, u, G, G, h, p, Rm);
  }
  EXPECT_NEAR(filter.disturbance()(0), 0.0, 1.0e-9);
  double t10 = -1.0;
  double t90 = -1.0;
  double peak = 0.0;
  for (int k = 1; k <= 500; ++k) {
    p += h * (u + Vector::Constant(1, 1.0));
    filter.step(u, u, G, G, h, p, Rm);
    const double d = filter.disturbance()(0);
    if (t10 < 0.0 && d >= 0.1) {
      t10 = k * h;
    }
    if (t90 < 0.0 && d >= 0.9) {
      t90 = k * h;
    }
    peak = std::max(peak, d);
  }
  EXPECT_NEAR(t90 - t10, std::log(9.0) / wn, 1.5e-3);
  EXPECT_NEAR(peak, 1.043, 0.005);
}

TEST(MomentumKalmanFilter, EstimatesAWrenchThroughATimeVaryingMap)
{
  // G = J^T, a full-rank map that changes every step: the filter of an end-effector wrench.
  const Eigen::Index n = 6;
  const double h = 1.0e-3;
  efe::MomentumKalmanFilter filter(n, 6, filterSettings(n, 6, 1.0e-6, 10.0));
  std::mt19937 rng(7);
  std::normal_distribution<double> normal;
  const auto randomMatrix = [&]() {
    Matrix A(n, 6);
    for (Eigen::Index i = 0; i < A.size(); ++i) {
      A.data()[i] = normal(rng);
    }
    return A;
  };
  const Matrix G0 = randomMatrix();
  const Matrix dG = 0.2 * randomMatrix();
  const Matrix R = 1.0e-6 * Matrix::Identity(n, n);
  const Wrench F = kWrench;
  Vector p = Vector::Zero(n);
  Vector u = Vector::Zero(n);
  filter.reset(p, R);
  Matrix G_previous = G0;
  for (int k = 1; k <= 3000; ++k) {
    const Matrix G = G0 + std::sin(1.0e-3 * k) * dG;
    const Vector u_now = Vector::Constant(n, std::cos(2.0e-3 * k));
    p += 0.5 * h * ((u + G_previous * F) + (u_now + G * F));
    filter.step(u, u_now, G_previous, G, h, p, R);
    u = u_now;
    G_previous = G;

    const Matrix & P = filter.covariance();
    ASSERT_LT((P - P.transpose()).norm(), 1.0e-12 * P.norm());
    ASSERT_GT(Eigen::SelfAdjointEigenSolver<Matrix>(P).eigenvalues().minCoeff(), 0.0) << "k " << k;
  }
  EXPECT_LT((filter.disturbance() - F).norm(), 1.0e-3 * F.norm());
}

TEST(MomentumDynamics, PlacesTheEndEffectorFrame)
{
  // The LOCAL Jacobian does not place the frame: the rotation must be that of the current q, not a stale one.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto tool = arm.model().getFrameId("tool0");
  efe::MomentumDynamics dynamics(arm.model(), tool, efe::JointFriction::none(6), 100.0);
  pinocchio::Data data(arm.model());
  std::mt19937 rng(3);
  std::uniform_real_distribution<double> angle(-2.0, 2.0);
  Vector q(arm.model().nq);
  const Vector v = Vector::Constant(arm.model().nv, 0.1);
  for (int k = 0; k < 5; ++k) {
    for (Eigen::Index i = 0; i < q.size(); ++i) {
      q(i) = angle(rng);
    }
    if (k == 0) {
      dynamics.reset(q, v);
    } else {
      dynamics.update(q, v, 1.0e-3);
    }
    pinocchio::framesForwardKinematics(arm.model(), data, q);
    EXPECT_LT((dynamics.endEffectorRotation() - data.oMf[tool].rotation()).norm(), 1.0e-12) << "sample " << k;
  }
}

TEST(MomentumDkf, RecoversAToolWrenchWithItsUncertainty)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto none = efe::JointFriction::none(6);
  const auto samples = simulate(model, none, toolWrench(model, kWrench, 1.0), 3.0);

  auto dkf = makeDkf("momentum_dkf_wrench");
  EXPECT_TRUE(dkf->providesCovariance());
  double before = 0.0;
  double after = 0.0;
  for (const auto & s : samples) {
    const auto & e = dkf->update(s.q, s.v, s.tau, kDt);
    if (s.t >= 0.5 && s.t < 1.0) {
      before = std::max(before, e.wrench.norm());
    }
    if (s.t >= 1.5) {
      after = std::max(after, (e.wrench - kWrench).norm());
      EXPECT_TRUE(e.valid) << "t " << s.t;
      ASSERT_EQ(e.external_joint_torque_std.size(), 6);
      EXPECT_TRUE((e.external_joint_torque_std.array() > 0.0).all());
      EXPECT_TRUE((e.wrench_std.array() > 0.0).all() && e.wrench_std.allFinite());
    }
  }
  EXPECT_LT(before, 0.01 * kWrench.norm());
  EXPECT_LT(after, 0.01 * kWrench.norm());
}

TEST(MomentumDkf, FrictionIsNotAnExternalTorque)
{
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const auto friction = someFriction(6);
  const auto samples = simulate(model, friction, toolWrench(model, kWrench, 1.0), 3.0);

  auto with = makeDkf("momentum_dkf_with_friction", {
    {"jointFriction.fc", std::vector<double>(6, 0.5)}, {"jointFriction.fv", std::vector<double>(6, 0.8)},
    {"jointFriction.kc", std::vector<double>(6, 0.01)}, {"jointFriction.as", std::vector<double>(6, 0.2)},
    {"jointFriction.vs", std::vector<double>(6, 0.2)}});
  auto without = makeDkf("momentum_dkf_without_friction");
  double error_with = 0.0;
  double error_without = 0.0;
  for (const auto & s : samples) {
    const auto & a = with->update(s.q, s.v, s.tau, kDt);
    const auto & b = without->update(s.q, s.v, s.tau, kDt);
    if (s.t >= 1.5) {
      error_with = std::max(error_with, (a.wrench - kWrench).norm());
      error_without = std::max(error_without, (b.wrench - kWrench).norm());
    }
  }
  EXPECT_LT(error_with, 0.01 * kWrench.norm());
  EXPECT_GT(error_without, 10.0 * error_with);
}

TEST(MomentumDkf, TheInnovationIsConsistentWhenTheNoiseModelIsTrue)
{
  // The filter's own model: an external joint torque that is a random walk of spectral density S_d, and white velocity
  // noise of known standard deviation with no velocity filter, so that R = M diag(sigma_v^2) M is the momentum
  // measurement covariance. The normalized innovation squared then averages nv.
  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto & model = arm.model();
  const double Sd = 1.0;
  const double sigma_v = 2.0e-3;
  const double duration = 3.0;
  std::mt19937 rng(3);
  std::normal_distribution<double> normal;
  std::vector<Vector> walk(static_cast<std::size_t>(duration / kDt) + 2, Vector::Zero(6));
  for (std::size_t k = 1; k < walk.size(); ++k) {
    walk[k] = walk[k - 1];
    for (Eigen::Index j = 0; j < 6; ++j) {
      walk[k](j) += std::sqrt(Sd * kDt) * normal(rng);
    }
  }
  const auto samples = simulate(model, efe::JointFriction::none(6), [&walk](double t, const Vector &) {
    return walk[static_cast<std::size_t>(t / kDt + 1.0e-9)];
  }, duration);

  auto dkf = makeDkf("momentum_dkf_noise", {
    {"velocityFilterCutoffHz", 1.0e6}, {"velocityStdDev", std::vector<double>(6, sigma_v)},
    {"momentumMeasurementStdDev", std::vector<double>(6, 1.0e-6)},
    {"disturbanceProcessNoise", std::vector<double>(6, Sd)}});
  double nis = 0.0;
  int count = 0;
  for (const auto & s : samples) {
    Vector v = s.v;
    for (Eigen::Index j = 0; j < v.size(); ++j) {
      v(j) += sigma_v * normal(rng);
    }
    const auto & e = dkf->update(s.q, v, s.tau, kDt);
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

TEST(MomentumDkf, ExportsTheCovarianceAfterTheCommonLayout)
{
  const auto names = efe::estimate_interfaces::names(kArmJoints, true);
  ASSERT_EQ(names.size(), 12u + 6u + 9u + 6u);
  EXPECT_EQ(names[12], "external_torque.joint_1");
  EXPECT_EQ(names[18], "wrench_std.force.x");
  EXPECT_EQ(names[24], "diagnostics.normalized_innovation_squared");
  EXPECT_EQ(names[25], "diagnostics.step_probability");
  EXPECT_EQ(names[26], "diagnostics.ramp_probability");
  EXPECT_EQ(names[27], "external_torque_std.joint_1");
  EXPECT_EQ(efe::estimate_interfaces::names(kArmJoints).size(), 18u);

  const efe::JointSpaceModel arm(TEST_URDF, kArmJoints, std::vector<double>(6, kArmature));
  const auto samples = simulate(arm.model(), efe::JointFriction::none(6), toolWrench(arm.model(), kWrench, 0.0), 0.2);
  auto dkf = makeDkf("momentum_dkf_layout");
  efe::ExternalWrenchEstimate e;
  for (const auto & s : samples) {
    e = dkf->update(s.q, s.v, s.tau, kDt);
  }
  std::vector<double> values(names.size());
  efe::estimate_interfaces::pack(e, values, true);
  EXPECT_EQ(values[0], e.wrench(0));
  EXPECT_EQ(values[18], e.wrench_std(0));
  EXPECT_EQ(values[24], e.normalized_innovation_squared);
  EXPECT_EQ(values[25], 0.0);  // one model
  EXPECT_EQ(values[26], 0.0);
  EXPECT_EQ(values[32], e.external_joint_torque_std(5));
}
