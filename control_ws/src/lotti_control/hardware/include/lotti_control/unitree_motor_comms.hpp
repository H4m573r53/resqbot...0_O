#ifndef LOTTI_CONTROL_UNITREE_MOTOR_COMMS_HPP
#define LOTTI_CONTROL_UNITREE_MOTOR_COMMS_HPP

// =============================================================================
// Unitree GO-M8010-6 Motor Communication Wrapper
// =============================================================================
//
// The GO-M8010-6 motor uses RS-485 serial at 4.0 Mbps.
// Up to 15 motors (ID 0-14) can share one RS-485 bus.
//
// Each command frame is 17 bytes, each response is 16 bytes containing:
//   - Position (rad), Velocity (rad/s), Torque (N*m), Temperature (C)
//
// SETUP INSTRUCTIONS:
//   1. Install the Unitree Motor SDK:
//      git clone https://github.com/unitreerobotics/unitree_actuator_sdk.git
//      cd unitree_actuator_sdk && mkdir build && cd build && cmake .. && make
//      sudo make install
//
//   2. Connect the USB-to-RS485 adapter (included with the motor)
//      The device will appear as /dev/ttyUSB0 (or similar)
//
//   3. Set permissions:
//      sudo chmod 666 /dev/ttyUSB0
//      Or create a udev rule for persistent access.
//
// MOTOR ID ASSIGNMENT:
//   Drive motors:   ID 0 = left chain, ID 1 = right chain
//   Flipper motors: ID 0 = front-right, ID 1 = front-left,
//                   ID 2 = rear-right,  ID 3 = rear-left
//   (Flippers on a separate RS-485 bus from drive motors)
//
// =============================================================================

#include <string>
#include <vector>
#include <cmath>
#include <iostream>
#include <cstring>

// TODO: Uncomment when Unitree Motor SDK is installed
// #include "serialPort/SerialPort.h"
// #include "unitreeMotor/unitreeMotor.h"

namespace unitree_motor {

struct MotorState {
  double position = 0.0;    // rad
  double velocity = 0.0;    // rad/s
  double torque   = 0.0;    // N*m
  double temperature = 0.0; // Celsius
};

struct MotorCommand {
  double position = 0.0;  // rad   (target position)
  double velocity = 0.0;  // rad/s (target velocity)
  double torque   = 0.0;  // N*m   (feedforward torque)
  double kp       = 0.0;  // position gain
  double kd       = 0.0;  // velocity gain
};

// GO-M8010-6 motor constants
constexpr double GEAR_RATIO = 6.33;            // Internal gear ratio
constexpr double MAX_TORQUE  = 23.7;           // N*m at output
constexpr double MAX_VELOCITY = 30.0;          // rad/s at output
constexpr double ENCODER_RESOLUTION = 16384.0; // 14-bit absolute encoder

class UnitreeMotorBus {

public:
  UnitreeMotorBus() = default;

  /// Connect to a RS-485 bus via USB adapter
  /// @param device e.g. "/dev/ttyUSB0" for drive bus, "/dev/ttyUSB1" for flipper bus
  /// @param num_motors Number of motors on this bus (2 for drive, 4 for flippers)
  bool connect(const std::string & device, int num_motors) {
    device_ = device;
    num_motors_ = num_motors;
    states_.resize(num_motors);
    commands_.resize(num_motors);

    // TODO: Replace with actual Unitree SDK initialization:
    // serial_port_ = new SerialPort(device.c_str());
    // for (int i = 0; i < num_motors; i++) {
    //   motor_cmd_[i].motorType = MotorType::GO_M8010_6;
    //   motor_cmd_[i].id = i;
    //   motor_cmd_[i].mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
    // }

    connected_ = true;  // TODO: Set based on actual connection success
    std::cout << "[UnitreeMotorBus] Connected to " << device
              << " with " << num_motors << " motors (STUB MODE)" << std::endl;
    return connected_;
  }

  void disconnect() {
    if (!connected_) return;
    // TODO: Send zero commands to all motors before disconnecting
    // for (int i = 0; i < num_motors_; i++) {
    //   send_command(i, {0, 0, 0, 0, 0});
    // }
    // delete serial_port_;
    connected_ = false;
    std::cout << "[UnitreeMotorBus] Disconnected from " << device_ << std::endl;
  }

  bool connected() const { return connected_; }

  /// Send velocity command to a specific motor
  /// @param motor_id Motor ID on this bus (0-indexed)
  /// @param velocity Target velocity in rad/s (at output shaft, after gear reduction)
  void send_velocity(int motor_id, double velocity) {
    if (motor_id < 0 || motor_id >= num_motors_) return;
    commands_[motor_id].velocity = velocity;
    commands_[motor_id].kp = 0.0;
    commands_[motor_id].kd = 3.0;  // Velocity tracking gain
    commands_[motor_id].torque = 0.0;

    // TODO: Actual SDK call:
    // motor_cmd_[motor_id].kp = 0.0;
    // motor_cmd_[motor_id].kd = commands_[motor_id].kd;
    // motor_cmd_[motor_id].q  = 0.0;
    // motor_cmd_[motor_id].dq = velocity * GEAR_RATIO;  // Convert to motor-side velocity
    // motor_cmd_[motor_id].tau = 0.0;
    // serial_port_->sendRecv(&motor_cmd_[motor_id], &motor_data_[motor_id]);
  }

  /// Send position command to a specific motor
  /// @param motor_id Motor ID on this bus (0-indexed)
  /// @param position Target position in rad (at output shaft)
  /// @param kp Position gain (suggested: 5.0-30.0)
  /// @param kd Velocity damping gain (suggested: 1.0-5.0)
  void send_position(int motor_id, double position, double kp = 10.0, double kd = 2.0) {
    if (motor_id < 0 || motor_id >= num_motors_) return;
    commands_[motor_id].position = position;
    commands_[motor_id].kp = kp;
    commands_[motor_id].kd = kd;

    // TODO: Actual SDK call:
    // motor_cmd_[motor_id].kp = kp;
    // motor_cmd_[motor_id].kd = kd;
    // motor_cmd_[motor_id].q  = position * GEAR_RATIO;
    // motor_cmd_[motor_id].dq = 0.0;
    // motor_cmd_[motor_id].tau = 0.0;
    // serial_port_->sendRecv(&motor_cmd_[motor_id], &motor_data_[motor_id]);
  }

  /// Read current state from a specific motor
  /// In stub mode, simulates position from velocity integration
  MotorState read_state(int motor_id, double dt) {
    if (motor_id < 0 || motor_id >= num_motors_) return {};

    // TODO: Replace with actual SDK readback:
    // states_[motor_id].position    = motor_data_[motor_id].q / GEAR_RATIO;
    // states_[motor_id].velocity    = motor_data_[motor_id].dq / GEAR_RATIO;
    // states_[motor_id].torque      = motor_data_[motor_id].tau * GEAR_RATIO;
    // states_[motor_id].temperature = motor_data_[motor_id].temp;

    // STUB: Simulate motor by integrating velocity commands
    states_[motor_id].velocity = commands_[motor_id].velocity;
    states_[motor_id].position += commands_[motor_id].velocity * dt;
    states_[motor_id].torque = 0.0;
    states_[motor_id].temperature = 25.0;

    return states_[motor_id];
  }

  /// Emergency stop: zero all motor commands
  void emergency_stop() {
    for (int i = 0; i < num_motors_; i++) {
      send_velocity(i, 0.0);
    }
    std::cout << "[UnitreeMotorBus] EMERGENCY STOP on " << device_ << std::endl;
  }

private:
  std::string device_;
  int num_motors_ = 0;
  bool connected_ = false;

  std::vector<MotorState> states_;
  std::vector<MotorCommand> commands_;

  // TODO: Actual SDK objects:
  // SerialPort * serial_port_ = nullptr;
  // MotorCmd motor_cmd_[15];
  // MotorData motor_data_[15];
};

}  // namespace unitree_motor

#endif  // LOTTI_CONTROL_UNITREE_MOTOR_COMMS_HPP
