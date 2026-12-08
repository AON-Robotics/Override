#ifndef AON_CONTROLS_SMART_MOTOR_HPP__
#define AON_CONTROLS_SMART_MOTOR_HPP__

#include <cmath>

#include "pros/device.h"
#include "pros/motors.hpp"

/**
 * SMART_MOTOR
 *
 * Inherits from okapi Motor class and implements moveVelocity
 * and moveVoltage methods to apply a slew rate and in turn
 * protect our motors from overheating or being damaged over
 * time from drastic changes in current.
 *
 */

namespace aon {

class SmartMotor : public pros::Motor {
 private:
  double current_voltage;
  // Using double because int conversions create loss of data.
  double current_velocity;
  int d_voltage;
  int acceleration;
  uint64_t now = 0;
  uint64_t previous_time = 0;
  int step = 0;

 public:
  explicit SmartMotor(std::int8_t iport, int voltage_delta = 0,
                      int velocity_delta = 0)
      : pros::Motor(iport) {
    current_voltage = 0;
    current_velocity = 0;

    SetDVoltage(voltage_delta);
    // Acceleration has units rpm^2/min^2
    // By default there will be no effect on the Slew Rate Controller
    SetAcceleration(velocity_delta);

    now = previous_time = pros::micros();
  }

  /// Getters
  double GetCurrentVoltage() { return current_voltage; }
  double GetCurrentVelocity() { return current_velocity; }
  int GetDVoltage() { return d_voltage; }
  int GetAcceleration() { return acceleration; }
  uint64_t GetNow() { return now; }

  /// Setters
  void SetCurrentVoltage(double current_vol) { current_voltage = current_vol; }
  void SetCurrentVelocity(double current_vel) {
    current_velocity = current_vel;
  }
  void SetDVoltage(int delta_voltage) { d_voltage = std::abs(delta_voltage); }
  void SetAcceleration(int delta_velocity) {
    acceleration = std::abs(delta_velocity);
  }

  /// @brief Move motor velocity according to slew rate calculations. Slew is in \b rev/min^2
  /// @param ivelocity – The new motor velocity in \b rpm from -+-100, +-200, or +-600 depending on the motor's gearset
  /// @returns 1 if the operation was successful or PROS_ERR if the operation failed, setting errno.
  std::int32_t move_velocity(std::int16_t ivelocity) {
    if (GetAcceleration() != 0) {
      now = pros::micros();

      // Kinematics equation v_f = v_o + a * Δt
      const double deltaTime = (GetNow() - previous_time) / 1E6;
      SetCurrentVelocity(std::clamp((double)ivelocity, GetCurrentVelocity() - GetAcceleration() * deltaTime,  GetCurrentVelocity() + GetAcceleration() * deltaTime));
      ivelocity = std::ceil(GetCurrentVelocity());

      previous_time = pros::micros();
    }
    return pros::Motor::move_velocity(ivelocity);
  }

  /// @brief Move motor voltage according to slew rate calculations. Slew is in \b mV/s
  /// @param ivoltage – ivoltage – The new voltage value from -12000 to 12000.
  /// @returns 1 if the operation was successful or PROS_ERR if the operation failed, setting errno.
  std::int32_t move_voltage(std::int16_t ivoltage) {
    if (GetDVoltage() != 0) {
      now = pros::micros();

      // Kinematics equation v_f = v_o + a * Δt
      const double deltaTime = (GetNow() - previous_time) / 1E6;
      SetCurrentVoltage(std::clamp((double)ivoltage, GetCurrentVoltage() - GetDVoltage() * deltaTime, GetCurrentVoltage() + GetDVoltage() * deltaTime));
      ivoltage = std::ceil(GetCurrentVoltage());

      previous_time = pros::micros();
    }
    return pros::Motor::move_voltage(ivoltage);
  }
};

/**
 * SMART_MOTOR_GROUP
 *
 * Inherits from okapi MotorGroup class and implements moveVelocity
 * and moveVoltage methods to apply a slew rate and in turn
 * protect our motors from overheating or being damaged over
 * time from drastic changes in current.
 *
 */

class SmartMotorGroup : public pros::MotorGroup {
 private:
  double current_voltage;
  double current_velocity;
  int d_voltage;
  double acceleration;
  uint64_t now = 0;
  uint64_t previous_time = 0;
  int step = 0;

 public:
  SmartMotorGroup(const std::initializer_list<std::int8_t> &ports,
                  int voltage_delta = 0, int velocity_delta = 0)
      : pros::MotorGroup(ports) {
    current_voltage = 0;
    current_velocity = 0;

    SetDVoltage(voltage_delta);
    // Acceleration has units rpm/min^2
    // By default there will be no effect on the Slew Rate Controller
    SetAcceleration(velocity_delta);

    now = previous_time = pros::micros();
  }

  /// Getters
  double GetCurrentVoltage() { return current_voltage; }
  double GetCurrentVelocity() { return current_velocity; }
  int GetDVoltage() { return d_voltage; }
  double GetAcceleration() { return acceleration; }
  uint64_t GetNow() { return now; }

  std::int32_t brake() {
    current_velocity = 0;
    current_voltage = 0;
    previous_time = pros::micros();
    // MotorGroup::brake() reports only its first port's result. Check every
    // brake individually so an empty bench port cannot veto a stopped drive.
    bool braked = true;
    for (const auto port : get_port_all()) {
      if (pros::c::motor_brake(port) != 1 &&
          pros::c::get_plugged_type(std::abs(port)) != pros::c::E_DEVICE_NONE) {
        braked = false;
      }
    }
    return braked ? 1 : PROS_ERR;
  }

  static bool brakeAll(std::initializer_list<SmartMotorGroup*> groups) {
    bool braked = true;
    for (auto* group : groups) {
      if (group->brake() != 1) braked = false;
    }
    return braked;
  }

  /// Setters
  void SetCurrentVoltage(double current_vol) { current_voltage = current_vol; }
  void SetCurrentVelocity(double current_vel) {
    current_velocity = current_vel;
  }
  void SetDVoltage(int delta_voltage) { d_voltage = std::abs(delta_voltage); }
  void SetAcceleration(double delta_velocity) {
    acceleration = std::fabs(delta_velocity);
  }

  /// @brief Move motor velocity according to slew rate calculations. Slew is in \b rev/min^2
  /// @param ivelocity – The new motor velocity in \b rpm from -+-100, +-200, or +-600 depending on the motor's gearset
  /// @returns 1 if the operation was successful or PROS_ERR if the operation failed, setting errno.
  std::int32_t move_velocity(std::int16_t ivelocity) {
    if (this->GetAcceleration() != 0) {
      now = pros::micros();

      // Kinematics equation v_f = v_o + a * Δt
      const double deltaTime = (this->GetNow() - previous_time) / 1E6;
      const double upperLimit = this->GetCurrentVelocity() + this->GetAcceleration() * deltaTime;
      const double lowerLimit = this->GetCurrentVelocity() - this->GetAcceleration() * deltaTime;
      this->SetCurrentVelocity(std::clamp((double)ivelocity, lowerLimit,  upperLimit));
      ivelocity = std::ceil(this->GetCurrentVelocity());

      previous_time = pros::micros();
    }
    return pros::MotorGroup::move_velocity(ivelocity);
  }

  /// @brief Move motor voltage according to slew rate calculations. Slew is in \b mV/s
  /// @param ivoltage – ivoltage – The new voltage value from -12000 to 12000.
  /// @returns 1 if the operation was successful or PROS_ERR if the operation failed, setting errno.
  std::int32_t move_voltage(std::int16_t ivoltage) {
    if (GetDVoltage() != 0) {
      now = pros::micros();

      // Kinematics equation v_f = v_o + a * Δt
      const double deltaTime = (GetNow() - previous_time) / 1E6;
      SetCurrentVoltage(std::clamp((double)ivoltage, GetCurrentVoltage() - GetDVoltage() * deltaTime, GetCurrentVoltage() + GetDVoltage() * deltaTime));
      ivoltage = std::ceil(GetCurrentVoltage());

      previous_time = pros::micros();
    }
    return pros::MotorGroup::move_voltage(ivoltage);
  }
};

}  // namespace aon

#endif  // AON_CONTROLS_SMART_MOTOR_HPP__
