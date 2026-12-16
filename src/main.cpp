#include "../include/main.hpp"

namespace {
double guiAdjustTestValue = 0.0;
double guiAdjustTestValue2 = 1.0;
double guiAdjustTestValue3 = -1.0;
double guiAdjustTestValue4 = 10.0;
double guiAdjustTestValue5 = -10.0;
double guiAdjustTestValue6 = 0.5;
}

void initialize() {
  aon::InitializeRobotServices();
  aon::gui->setVariableRegister([] {
    aon::gui->variableChanger(guiAdjustTestValue, "Test Value");
    aon::gui->variableChanger(guiAdjustTestValue2, "Test Value 2");
    aon::gui->variableChanger(guiAdjustTestValue3, "Test Value 3");
    aon::gui->variableChanger(guiAdjustTestValue4, "Test Value 4");
    aon::gui->variableChanger(guiAdjustTestValue5, "Test Value 5");
    aon::gui->variableChanger(guiAdjustTestValue6, "Test Value 6");
  });
  pros::Task guiLoopTask([]{aon::gui->initialize();});
  aon::logging::Initialize();
  aon::Configure(false);
  pros::Task odomTask([]{drivetrain.initialize();});
  pros::delay(3000);
  pros::Task safetyTask(aon::autonSafety);
  // pros::Task turretFollowTask([]{orbit.follow();});
  // pros::Task turretScanTask([]{orbit.scan();}); // TODO: combine this with the follow task
  pros::Task intakeScanning([]{intake.scan();});
  pros::Task intakeSorting([]{intake.sort();});
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
  aon::Configure(false); // Set drivetrain to hold for auton
  // TODO: add presetFunction
  aon::autonomousReader->ExecuteFunction("autonomous");
  pros::delay(10);
}

// During development
// Program slot 1 with Pizza Icon is for opcontrol
// Program slot 2 with Planet Icon is for autonomous routine
// Program slot 3 with Alien Icon is for tests or miscellaneous components
void opcontrol() {
  aon::Configure();
  aon::operator_control::LoadDriverProfile(driver);
  while (true) {
    #if TESTING_AUTONOMOUS
    aon::Configure(false); // Set drivetrain to hold for auton testing

    // TODO: add presetFunction
    // aon::autonomousReader->ExecuteFunction("autonomous");

    pros::delay(5000);
    #else
    aon::operator_control::Run(driver);
    #endif
    pros::delay(10);
  }
}
