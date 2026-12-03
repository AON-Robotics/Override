#include "../include/main.hpp"

#include <limits>

#include "aon/coprocessor/coprocessor.hpp"

void initialize() {
  aon::coprocessor::start();
  aon::gui->setDataRegister([] {
    namespace pi = aon::coprocessor;
    aon::gui->registerDataEntry("Pi connected (1=yes)", [] { return pi::isConnected(); });
    aon::gui->registerDataEntry("Pi ACKs", [] { return pi::linkStatus().acknowledgments; });
    aon::gui->registerDataEntry("Pi failures", [] { return pi::linkStatus().failures; });
    aon::gui->registerDataEntry("Last ACK RTT (ms)", [] {
      const auto roundTripMs = pi::linkStatus().lastRoundTripMs;
      return roundTripMs ? static_cast<double>(*roundTripMs)
                         : std::numeric_limits<double>::quiet_NaN();
    });
    aon::gui->registerDataEntry("OTOS fresh (1=yes)", [] { return drivetrain.hasFreshOtos(); });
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
