// Copyright 2025 ResQ Bots -- Unitree GO-M8010-6 flipper motor integration

#include "lotti_control/flipper_interface.hpp"
#include "lotti_control/unitree_motor_comms.hpp"

#include <string>
#include <vector>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace flipper_interface {

CallbackReturn FlipperInterface::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // RS-485 device path for the flipper motor bus
  device_ = info_.hardware_parameters["device"];

  // 4 flipper joints: FR, FL, RR, RL
  joint_positions_.assign(4, 0);
  joint_velocities_command_.assign(4, 0);

  for (const auto & joint : info_.joints) {
    for (const auto & interface : joint.state_interfaces) {
      joint_interfaces[interface.name].push_back(joint.name);
    }
  }
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> FlipperInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  int ind = 0;
  for (const auto & joint_name : joint_interfaces["position"]) {
    state_interfaces.emplace_back(joint_name, "position", &joint_positions_[ind++]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> FlipperInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (int ind = 0; ind < 4; ind++) {
    command_interfaces.emplace_back(
      info_.joints[ind].name, "velocity", &joint_velocities_command_[ind]);
  }
  return command_interfaces;
}

hardware_interface::CallbackReturn FlipperInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Configuring ...please wait...");

  if (motor_bus_.connected()) {
    motor_bus_.disconnect();
  }

  // Connect to 4 Unitree GO motors on the flipper RS-485 bus
  // Motor ID 0 = FR, 1 = FL, 2 = RR, 3 = RL
  if (!motor_bus_.connect(device_, 4)) {
    RCLCPP_ERROR(rclcpp::get_logger("FlipperInterface"),
      "Failed to connect to Unitree flipper motor bus at %s", device_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Successfully configured");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FlipperInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Cleaning up ...please wait...");

  if (motor_bus_.connected()) {
    motor_bus_.emergency_stop();
    motor_bus_.disconnect();
  }

  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Successfully cleaned up!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FlipperInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Activating ...please wait...");

  if (!motor_bus_.connected()) {
    RCLCPP_ERROR(rclcpp::get_logger("FlipperInterface"), "Motor bus not connected!");
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Successfully activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn FlipperInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Deactivating ...please wait...");

  motor_bus_.emergency_stop();

  RCLCPP_INFO(rclcpp::get_logger("FlipperInterface"), "Successfully deactivated!");
  return hardware_interface::CallbackReturn::SUCCESS;
}

return_type FlipperInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  double dt = period.seconds();

  // Read all 4 flipper motors: FR(0), FL(1), RR(2), RL(3)
  for (int i = 0; i < 4; i++) {
    auto state = motor_bus_.read_state(i, dt);
    joint_positions_[i] = state.position;
  }

  return return_type::OK;
}

return_type FlipperInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Send velocity commands to all 4 flipper Unitree GO motors
  for (int i = 0; i < 4; i++) {
    motor_bus_.send_velocity(i, joint_velocities_command_[i]);
  }

  return return_type::OK;
}

}  // namespace flipper_interface

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  flipper_interface::FlipperInterface, hardware_interface::SystemInterface)
