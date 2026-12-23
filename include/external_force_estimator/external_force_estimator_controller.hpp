// Copyright (c) 2026, Wei-Hsuan Cheng. All rights reserved.

#ifndef EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_CONTROLLER_HPP_
#define EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <controller_interface/chainable_controller_interface.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <realtime_tools/realtime_publisher.hpp>

#include "external_force_estimator/external_force_estimator.hpp"

namespace external_force_estimator
{

/**
 * An external force estimator as a ros2_control controller. It claims the position, velocity and effort state of
 * each of its joints and no command, and exports its estimate as state interfaces (estimate_state_interfaces.hpp),
 * so a controller of the arm can claim them, or ignore them: nothing in the arm's controller changes. The valid
 * estimates are also published as geometry_msgs/WrenchStamped.
 *
 * The estimator restarts from the measured state at each activation. The effort state is taken as the motor torque.
 *
 * Which estimator runs is decided by which controller is loaded.
 */
class ExternalForceEstimatorController : public controller_interface::ChainableControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

protected:
  explicit ExternalForceEstimatorController(std::string estimator_name);

  std::vector<hardware_interface::StateInterface::SharedPtr> on_export_state_interfaces_list() override;
  std::vector<hardware_interface::CommandInterface::SharedPtr> on_export_reference_interfaces_list() override;
  controller_interface::return_type update_reference_from_subscribers(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  controller_interface::return_type update_and_write_commands(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool read_joints();
  void write_exported_interfaces();
  void publish_wrench(const rclcpp::Time & time, double period);

  std::string estimator_name_;
  std::unique_ptr<ExternalForceEstimator> estimator_;

  // Claimed state interfaces, in this order: per joint position, velocity, effort.
  Eigen::VectorXd q_;
  Eigen::VectorXd v_;
  Eigen::VectorXd tau_;

  ExternalWrenchEstimate estimate_;
  std::vector<double> exported_values_;
  std::vector<hardware_interface::StateInterface::SharedPtr> exported_interfaces_;

  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::WrenchStamped>> rt_wrench_publisher_;
  geometry_msgs::msg::WrenchStamped wrench_msg_;
  double publish_elapsed_{0.0};
};

class MomentumObserverController : public ExternalForceEstimatorController
{
public:
  MomentumObserverController() : ExternalForceEstimatorController("momentum_observer") {}
};

class MomentumDkfController : public ExternalForceEstimatorController
{
public:
  MomentumDkfController() : ExternalForceEstimatorController("momentum_dkf") {}
};

class MomentumWrenchKfController : public ExternalForceEstimatorController
{
public:
  MomentumWrenchKfController() : ExternalForceEstimatorController("momentum_wrench_kf") {}
};

}  // namespace external_force_estimator

#endif  // EXTERNAL_FORCE_ESTIMATOR__EXTERNAL_FORCE_ESTIMATOR_CONTROLLER_HPP_
