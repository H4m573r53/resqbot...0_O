// Copyright 2021 ros2_control Development Team
// Copyright 2025 ResQ Bots -- Unitree GO motor integration

#ifndef LOTTI_CONTROL__DIFFBOT_SYSTEM_HPP_
#define LOTTI_CONTROL__DIFFBOT_SYSTEM_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "lotti_control/wheel.hpp"
#include "lotti_control/unitree_motor_comms.hpp"
#include "lotti_control/visibility_control.h"

namespace diffdrive_lotti {

class DiffDriveLotti : public hardware_interface::SystemInterface {

  struct Config {
    std::string left_wheel_name = "";
    std::string right_wheel_name = "";
    std::string device = "";  // RS-485 device path for Unitree motors
    int enc_counts_per_rev = 0;
  };

public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DiffDriveLotti);

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  DIFFDRIVE_LOTTI_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  DIFFDRIVE_LOTTI_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DIFFDRIVE_LOTTI_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  Config cfg_;
  Wheel wheel_l_;
  Wheel wheel_r_;
  unitree_motor::UnitreeMotorBus motor_bus_;
};

}  // namespace diffdrive_lotti

#endif  // LOTTI_CONTROL__DIFFBOT_SYSTEM_HPP_
