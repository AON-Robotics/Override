#pragma once

#ifndef AON_GLOBALS_HPP_
#define AON_GLOBALS_HPP_

#include <optional>

#include "./constants.hpp"
#include "../api.h"
#include "pros/motors.hpp"
#include "./coprocessor/coprocessor.hpp"
#include "./controls/pid/pid.hpp"
#include "./tools/vector.hpp"
#include "./tools/gui/gui.hpp"
#include "./drivetrain/h-drive.hpp"
#include "./intake/intake.hpp"
#include "./drivetrain/x-drive.hpp"
#include "./drivetrain/differential-drive.hpp"
#include "./orbit/orbit.hpp"
#include "./drivetrain/drivetrain.hpp"
#include "./odometry/odometry.hpp"
#include "./piston/piston.hpp"
#include "./math/scaling/pilons-scaler.hpp"
#include "./math/scaling/exponential-scaler.hpp"
#include "./math/scaling/cubic-scaler.hpp"
#include "./math/scaling/driver-profile.hpp"
#include "./math/timer.hpp"

namespace aon::operator_control {

/// Driver profiles for all robots
enum Driver {
  DRIVER1,
  DRIVER2,
  DEFAULT,
};

//DRIVER PROFILES
// The Curve in the parameters are placeholders to be changed to the drivers prefered curve

const DriverProfile DRIVER1_PROFILE = DriverProfile("Driver1", ScalerType::PILONS, 10, 0.5);
const DriverProfile DRIVER2_PROFILE = DriverProfile("Driver2", ScalerType::CUBIC, 0.6, 0.5);
const DriverProfile DEFAULT_PROFILE = DriverProfile("Default", ScalerType::EXPONENTIAL, 15, 0.5);

inline void LoadDriverProfile(aon::operator_control::Driver driver);

std::unique_ptr<aon::Scaler> scaler = aon::buildScaler(aon::operator_control::DEFAULT_PROFILE);

inline void LoadDriverProfile(Driver driver){
  switch (driver) {
    case DRIVER1:
      scaler = aon::buildScaler(DRIVER1_PROFILE);
        break;
    
    case DRIVER2:
      scaler = aon::buildScaler(DRIVER2_PROFILE);
        break;

    default:
      scaler = aon::buildScaler(DEFAULT_PROFILE);
      break;
  }
}

}  // namespace aon::operator_control

// ============================================================================
//   __  __  ___ _____ ___  ___  ___ 
//  |  \/  |/ _ \_   _/ _ \| _ \/ __|
//  | |\/| | (_) || || (_) |   /\__ \
//  |_|  |_|\___/ |_| \___/|_|_\|___/
//
// ============================================================================

#if USING_BIG_ROBOT

// The scaler choice and subsequently tuning should be done as per driver preference

aon::operator_control::Driver driver = aon::operator_control::DRIVER1;

aon::Pose startingPose = aon::Pose(INITIAL_ODOMETRY_X, INITIAL_ODOMETRY_Y, INITIAL_ODOMETRY_THETA);
aon::Odometry odometry = aon::Odometry(0, 0, 0, 0, 14);

aon::Drivetrain::SpeedFactors speedFactors = aon::Drivetrain::SpeedFactors(0.6, 1.0, 0.6, 1.0, 1.0, 1.0);

aon::MotionProfile xProfile = aon::MotionProfile(MAX_RPM, MAX_ACCEL, MAX_DECEL, MAX_ACCEL);
aon::MotionProfile yProfile = aon::MotionProfile(MAX_RPM, MAX_ACCEL, MAX_DECEL, MAX_ACCEL);
aon::MotionProfile thetaProfile = aon::MotionProfile(MAX_RPM, MAX_ACCEL * 3, MAX_DECEL * 0.8, MAX_ACCEL * 3);

aon::XDrive drivetrain = aon::XDrive(
                          {-5},   // Front left
                          {10},  // Front right
                          {-19},  // Back left
                          {20},  // Back right
                          startingPose,
                          std::make_unique<aon::Odometry>(odometry),
                          speedFactors,
                          std::make_unique<aon::MotionProfile>(xProfile),
                          std::make_unique<aon::MotionProfile>(yProfile),
                          std::make_unique<aon::MotionProfile>(thetaProfile));
                          
                          aon::Intake intake = aon::Intake({0, 0, 0}, {0}, 'z', 0, 0, 'z', 'z');
                          
                          aon::Piston sem('z', aon::Piston::RETRACTED);
                          aon::Piston brooks('z', aon::Piston::RETRACTED);
  
#else

// The scaler choice and the subsequent tuning should be done as per driver preference

// The joystick scaler object to smoothen driver input

aon::operator_control::Driver driver = aon::operator_control::DRIVER2;

aon::Pose startingPose = aon::Pose(INITIAL_ODOMETRY_X, INITIAL_ODOMETRY_Y, INITIAL_ODOMETRY_THETA);
aon::Odometry odometry = aon::Odometry(0, 0, 0, 0, 16);

aon::Drivetrain::SpeedFactors speedFactors = aon::Drivetrain::SpeedFactors(0.6, 0.0, 0.6, 1.0, 0.0, 0.667);

aon::MotionProfile yProfile = aon::MotionProfile(MAX_RPM, MAX_ACCEL, MAX_DECEL, MAX_ACCEL);
aon::MotionProfile thetaProfile = aon::MotionProfile(MAX_RPM, MAX_ACCEL * 3, MAX_DECEL * 0.8, MAX_ACCEL * 3);

aon::DifferentialDrive drivetrain = aon::DifferentialDrive(
                                    {11, -12, 13, -14},
                                    {1, -2, 3, -4},
                                    startingPose,
                                    std::make_unique<aon::Odometry>(odometry),
                                    speedFactors,
                                    std::make_unique<aon::MotionProfile>(yProfile),
                                    std::make_unique<aon::MotionProfile>(thetaProfile));


aon::Intake intake = aon::Intake({0}, {0}, {0}, {0}, 'z', 'z', 'z', 0, 0);

aon::Piston arrow('z', aon::Piston::RETRACTED);
aon::Piston brooks('z', aon::Piston::RETRACTED);

#endif

namespace aon {

class Otos {
 public:
  static constexpr double stationaryRpmLimit = 3.0;

  /// Call from an auton routine at a verified checkpoint after stopping the drivetrain.
  [[nodiscard]] coprocessor::CommandResult reset() const {
    const auto stationary = [] { return !drivetrain.unsettledMotor(stationaryRpmLimit); };
    const auto mode = pros::competition::get_status();
    Timer settleDeadline(750);
    std::optional<Timer> stillFor;
    while (!settleDeadline.isCompleted()) {
      if (pros::competition::get_status() != mode) return {coprocessor::CommandOutcome::CheckpointEnded};
      if (!stationary()) {
        stillFor.reset();
      } else if (!stillFor) {
        stillFor.emplace(100);
      } else if (stillFor->isCompleted()) {
        return coprocessor::resetTrackingAtCheckpoint(stationary, 500);
      }
      pros::delay(20);
    }
    return {coprocessor::CommandOutcome::DriveNotStationary};
  }
};

}  // namespace aon

inline constexpr aon::Otos otos;

// Misc
aon::Orbit orbit(0, true, 0, 0);

// ============================================================================
//   ___ ___ _  _ ___  ___  ___  ___ 
//  / __| __| \| / __|/ _ \| _ \/ __|
//  \__ \ _|| .` \__ \ (_) |   /\__ \
//  |___/___|_|\_|___/\___/|_|_\|___/
//
// ============================================================================


/// Set by the GUI; drives color-sort accept/reject logic at runtime.
volatile Alliance ALLIANCE = Alliance::Red;

// Potentiometer
pros::ADIPotentiometer potentiometer('Z');

/// PIDs
aon::PID drivePID = aon::PID(0.02, 0, 0);
aon::PID turnPID = aon::PID(0.002, 0, 0);
aon::PID fastPID = aon::PID(1, 0, 0);


/// Controller
pros::Controller mainController = pros::Controller(CONTROLLER_MASTER);


// ============================================================================
//   ___ _   _ _  _  ___ _____ ___ ___  _  _ ___ 
//  | __| | | | \| |/ __|_   _|_ _/ _ \| \| / __|
//  | _|| |_| | .` | (__  | |  | | (_) | .` \__ \
//  |_|  \___/|_|\_|\___| |_| |___\___/|_|\_|___/
//
// ============================================================================

namespace aon {

inline void InitializeRobotServices() {
  const bool piTxReady = coprocessor::start();
  gui->configurePiLink(piTxReady, [] { return drivetrain.hasFreshOtos(); });
}

inline void Configure(const bool opcontrol = true) {
  // HOLD for AUTONOMOUS ||| BRAKE for OPERATOR CONTROL
  pros::MotorBrake brakeMode = opcontrol ? pros::MotorBrake::brake : pros::MotorBrake::hold;

  #if USING_BIG_ROBOT
  drivetrain.configure(brakeMode, pros::MotorGears::blue, MAX_ACCEL * 0.4);
  
  intake.configure(pros::MotorBrake::brake, pros::MotorGears::blue);
  
  #else
  drivetrain.configure(brakeMode, pros::MotorGears::blue, MAX_ACCEL);
  
  intake.configure(pros::MotorBrake::coast, pros::MotorGears::blue);

  intake.stopScan();

  #endif
  orbit.configure();
}

/// @brief Stops movement from robot
void STOP(){
  drivetrain.stop();
  intake.stop();
  orbit.stop();
}

/// @brief Used to make sure a condition is being met or a block of code is being run
/// @param speed The speed with which to spin the intake to differentiate between multiple tests
/// @note `speed` should vary if running multiple tests in one same run to be able to tell apart between them
void testEndpoint(int speed = 100){
  STOP(); 
  intake.move(speed);
  pros::delay(1000);
  intake.stop();
}

/// @brief Task to stop all motors during auton testing if something goes wrong
void autonSafety(){
  while(true){
    while(mainController.get_digital(DIGITAL_X)){
      STOP();
    }
    pros::delay(50);
  }
}

}  // namespace aon

#endif  // AON_GLOBALS_HPP_
