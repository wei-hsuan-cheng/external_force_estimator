// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#include "external_force_estimator/external_force_estimator_controller.hpp"

#include <cmath>
#include <utility>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "external_force_estimator/estimate_state_interfaces.hpp"

namespace external_force_estimator
{

ExternalForceEstimatorController::ExternalForceEstimatorController(std::string estimator_name)
: estimator_name_(std::move(estimator_name))
{
}

controller_interface::CallbackReturn ExternalForceEstimatorController::on_init()
{
  try {
    estimator_ = makeExternalForceEstimator(estimator_name_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
ExternalForceEstimatorController::command_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::NONE, {}};
}

controller_interface::InterfaceConfiguration
ExternalForceEstimatorController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (const auto & joint : estimator_->settings().joint_names) {
    config.names.emplace_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    config.names.emplace_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
    config.names.emplace_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return config;
}

controller_interface::CallbackReturn ExternalForceEstimatorController::on_configure(
  const rclcpp_lifecycle::State &)
{
  try {
    estimator_->configure(get_node());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "[%s] configuration failed: %s", estimator_name_.c_str(), e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  const auto & se = estimator_->settings();
  const auto n = static_cast<Eigen::Index>(se.joint_names.size());
  q_ = Eigen::VectorXd::Zero(n);
  v_ = Eigen::VectorXd::Zero(n);
  tau_ = Eigen::VectorXd::Zero(n);
  estimate_ = ExternalWrenchEstimate{};
  estimate_.external_joint_torque = Eigen::VectorXd::Zero(n);
  if (estimator_->providesCovariance()) {
    estimate_.external_joint_torque_std = Eigen::VectorXd::Zero(n);
  }
  exported_values_.assign(
    estimate_interfaces::names(se.joint_names, estimator_->providesCovariance()).size(), 0.0);

  rt_wrench_publisher_.reset();
  wrench_publisher_.reset();
  if (se.publish) {
    wrench_publisher_ =
      get_node()->create_publisher<geometry_msgs::msg::WrenchStamped>(se.topic, rclcpp::SensorDataQoS());
    rt_wrench_publisher_ =
      std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::WrenchStamped>>(wrench_publisher_);
    wrench_msg_.header.frame_id = se.frame;
  }

  RCLCPP_INFO(
    get_node()->get_logger(), "[%s] frame=%s joints=%ld | %s%s | %zu exported state interfaces",
    estimator_name_.c_str(), se.frame.c_str(), static_cast<long>(n), se.publish ? "publishing on " : "not publishing",
    se.publish ? se.topic.c_str() : "", exported_values_.size());
  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface::SharedPtr>
ExternalForceEstimatorController::on_export_state_interfaces_list()
{
  exported_interfaces_.clear();
  for (const auto & name :
    estimate_interfaces::names(estimator_->settings().joint_names, estimator_->providesCovariance()))
  {
    hardware_interface::InterfaceInfo info;
    info.name = name;
    info.data_type = "double";
    // Zero, not the NaN default: `valid` must read false before the first update.
    info.initial_value = "0.0";
    exported_interfaces_.push_back(std::make_shared<hardware_interface::StateInterface>(
      hardware_interface::InterfaceDescription(get_node()->get_name(), info)));
  }
  return exported_interfaces_;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
ExternalForceEstimatorController::on_export_reference_interfaces_list()
{
  return {};
}

controller_interface::CallbackReturn ExternalForceEstimatorController::on_activate(
  const rclcpp_lifecycle::State &)
{
  estimate_.valid = false;
  publish_elapsed_ = 0.0;
  try {
    if (!read_joints()) {
      throw std::runtime_error("a joint state has no value");
    }
    estimator_->reset(q_, v_, tau_);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "[%s] failed to reset: %s", estimator_name_.c_str(), e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  write_exported_interfaces();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn ExternalForceEstimatorController::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  estimate_.valid = false;
  publish_elapsed_ = 0.0;
  write_exported_interfaces();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type ExternalForceEstimatorController::update_reference_from_subscribers(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  return controller_interface::return_type::OK;
}

bool ExternalForceEstimatorController::read_joints()
{
  std::size_t i = 0;
  for (Eigen::Index j = 0; j < q_.size(); ++j) {
    const auto p = state_interfaces_[i++].get_optional();
    const auto v = state_interfaces_[i++].get_optional();
    const auto e = state_interfaces_[i++].get_optional();
    if (!p || !v || !e) {
      return false;
    }
    q_(j) = *p;
    v_(j) = *v;
    tau_(j) = *e;
  }
  return true;
}

controller_interface::return_type ExternalForceEstimatorController::update_and_write_commands(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto & se = estimator_->settings();
  const double period_sec = period.seconds();
  const auto log_period_ms = static_cast<int64_t>(1000.0 * se.status_log_period);
  estimate_.valid = false;
  try {
    if (!read_joints()) {
      throw std::runtime_error("a joint state has no value");
    }
    estimate_ = estimator_->update(q_, v_, tau_, period_sec);
    if (!estimate_.valid) {
      RCLCPP_WARN_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), log_period_ms,
        "[%s] wrench estimate invalid | residual=%.3e Nm, sigmaMin=%.3e, condition=%.3e, "
        "relativeProjectionError=%.3e.",
        estimator_name_.c_str(), estimate_.observer_residual_norm, estimate_.jacobian_sigma_min,
        estimate_.jacobian_condition_number, estimate_.relative_projection_error);
    }
  } catch (const std::exception & e) {
    estimate_.valid = false;
    RCLCPP_WARN_THROTTLE(
      get_node()->get_logger(), *get_node()->get_clock(), log_period_ms, "[%s] wrench estimation failed: %s",
      estimator_name_.c_str(), e.what());
  }
  write_exported_interfaces();
  publish_wrench(time, period_sec);
  return controller_interface::return_type::OK;
}

void ExternalForceEstimatorController::write_exported_interfaces()
{
  estimate_interfaces::pack(estimate_, exported_values_, estimator_->providesCovariance());
  for (std::size_t i = 0; i < exported_interfaces_.size(); ++i) {
    (void)exported_interfaces_[i]->set_value(exported_values_[i]);
  }
}

void ExternalForceEstimatorController::publish_wrench(const rclcpp::Time & time, double period)
{
  if (!rt_wrench_publisher_ || !std::isfinite(period) || period <= 0.0) {
    return;
  }
  publish_elapsed_ += period;
  const double publish_period = 1.0 / estimator_->settings().publish_rate;
  if (publish_elapsed_ < publish_period) {
    return;
  }
  publish_elapsed_ = std::fmod(publish_elapsed_, publish_period);
  if (!estimate_.valid) {
    return;
  }
  wrench_msg_.header.stamp = time;
  wrench_msg_.wrench.force.x = estimate_.wrench(0);
  wrench_msg_.wrench.force.y = estimate_.wrench(1);
  wrench_msg_.wrench.force.z = estimate_.wrench(2);
  wrench_msg_.wrench.torque.x = estimate_.wrench(3);
  wrench_msg_.wrench.torque.y = estimate_.wrench(4);
  wrench_msg_.wrench.torque.z = estimate_.wrench(5);
  rt_wrench_publisher_->try_publish(wrench_msg_);
}

}  // namespace external_force_estimator

PLUGINLIB_EXPORT_CLASS(
  external_force_estimator::MomentumObserverController, controller_interface::ChainableControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  external_force_estimator::MomentumDkfController, controller_interface::ChainableControllerInterface)
PLUGINLIB_EXPORT_CLASS(
  external_force_estimator::MomentumWrenchKfController, controller_interface::ChainableControllerInterface)
