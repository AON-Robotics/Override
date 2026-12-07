// Host test: c++ -std=c++17 -Iinclude tests/otos-checkpoint.cpp \
//   src/aon/coprocessor/protocol.cpp -o /tmp/otos-checkpoint-test
#include <cassert>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

// Substitute PROS time, competition mode and hardware. The fixture drives the
// production RX and TX handoffs in place of scheduling the USB worker tasks.
#define _PROS_API_H_
#define _PROS_API_EXTENDED_H_
#define _PROS_MISC_HPP_
#define _PROS_RTOS_HPP_
#ifndef __INTELLISENSE__
#define __INTELLISENSE__
#endif

constexpr auto PROS_ERR = std::numeric_limits<std::int32_t>::max();
constexpr auto PROS_ERR_F = std::numeric_limits<double>::infinity();
constexpr auto TIMEOUT_MAX = UINT32_MAX;
constexpr auto TASK_PRIORITY_DEFAULT = 8;
constexpr auto TASK_STACK_DEPTH_DEFAULT = 4096;
constexpr auto SERCTL_DEACTIVATE = 1;
constexpr auto SERCTL_ACTIVATE = 2;
constexpr auto SERCTL_DISABLE_COBS = 3;
constexpr std::uint8_t COMPETITION_DISABLED = 1;
constexpr std::uint8_t COMPETITION_AUTONOMOUS = 2;
constexpr std::uint8_t COMPETITION_CONNECTED = 4;

namespace pros {
using task_t = void*;
std::uint32_t timeMs = 100;
std::function<void()> onDelay;
int ownerTask;
int otherTask;
task_t currentTask = &ownerTask;
struct StopOdometryLoop {};

std::uint32_t millis() { return timeMs; }
void delay(std::uint32_t ms) {
  timeMs += ms;
  if (!onDelay) throw StopOdometryLoop{};
  onDelay();
}

struct Mutex : std::mutex {
  void take(std::uint32_t) { lock(); }
  void give() { unlock(); }
};
struct Rotation {
  explicit Rotation(int) {}
  std::int32_t get_position() const { return PROS_ERR; }
};
struct MotorGroup {
  std::vector<double> positions;
  std::vector<double> get_position_all() const { return positions; }
};
struct Gps {
  Gps(int, double, double, double, double, double) {}
};
struct Imu {
  explicit Imu(int) {}
  void reset(bool) {}
  bool is_calibrating() const { return false; }
  double get_rotation() const { return PROS_ERR_F; }
};
namespace lcd {
template <typename... Args> void print(Args...) {}
}
namespace competition {
std::uint8_t status = 0;
std::uint8_t get_status() { return status; }
}
namespace c {
std::uint64_t micros() { return std::uint64_t{timeMs} * 1000; }
task_t task_get_current() { return currentTask; }
task_t task_create(void (*)(void*), void*, int, int, const char*) { return &otherTask; }
void task_notify(task_t) {}
void task_notify_take(bool, std::uint32_t) {}
int serctl(int, void*) { return 0; }
int fdctl(int, int, void*) { return 0; }
}
}  // namespace pros

#include "../src/aon/coprocessor/coprocessor.cpp"
#include "../src/aon/odometry/odometry.cpp"

namespace aon::coprocessor {
namespace {

bool stationary = true;
bool stillAtReference() { return stationary; }

void receiveLine(std::string_view line) {
  PacketReader reader;
  Packet packet;
  bool parsed = false;
  for (const char character : line) parsed = reader.feed(character, packet);
  assert(parsed);
  receivePacket(packet);
}

void expectPose(Odometry& odometry, double x, double y, double heading) {
  const auto pose = odometry.getPose();
  assert(std::abs(pose.x - x) < 0.00001);
  assert(std::abs(pose.y - y) < 0.00001);
  assert(std::abs(pose.theta - heading) < 0.00001);
}

struct Fixture {
  explicit Fixture(bool guiRunner) : guiRunner(guiRunner) {
    requests = {};
    autonomousTestActive = false;
    autonomousOwner = nullptr;
    autonRequest.reset();
    latestOtos.reset();
    otosHandler = nullptr;
    otosContext = nullptr;
    transmitTask = &pros::otherTask;
    pros::currentTask = &pros::ownerTask;
    pros::timeMs = 100;
    pros::onDelay = {};
    stationary = true;
    try {
      odometry.initialize();
    } catch (const pros::StopOdometryLoop&) {
      // The production receiver has been registered.
    }
    receiveLine("O,3,5,7\n");
    odometry.resetCurrent(20, 30, 45);
    pros::competition::status = guiRunner ? 0 : COMPETITION_AUTONOMOUS | COMPETITION_CONNECTED;
    assert(guiRunner ? beginAutonomousTest() : prepareForAutonomous());
  }

  ~Fixture() {
    if (guiRunner) endAutonomousTest();
    else endAutonomous();
    pros::onDelay = {};
  }

  void write(RequestId id, std::string_view expected, WriteResult result = WriteResult::Written) {
    const auto transmission = nextTransmission();
    assert(transmission && transmission->id == id && transmission->frame.view() == expected);
    requests.finishWrite(id, result, nowMs());
  }

  bool guiRunner;
  Odometry odometry{1, 2, 3, 4, 5};
};

void successfulCommands(bool guiRunner) {
  Fixture f(guiRunner);
  assert(resetTracking().outcome == CommandOutcome::AutonomousActive);
  assert(sendCommand(Command::ResetTracking) == 0);
  assert(setPose({1, 2, 3}).outcome == CommandOutcome::AutonomousActive);

  pros::currentTask = &pros::otherTask;
  assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::CheckpointEnded);
  pros::currentTask = &pros::ownerTask;

  const auto status = getStatus();
  assert(status.id == 1);
  f.write(status.id, "C,GET_STATUS,1\n");
  receiveLine("A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n");
  assert(commandResult(status.id).otosStatus->ready());

  pros::onDelay = [&] {
    f.write(2, "C,RESET_TRACKING,2\n");
    receiveLine("A,90,OK\n");
    receiveLine("O,0,0,0\n");
    assert(commandResult(2).outcome == CommandOutcome::Pending);
    expectPose(f.odometry, 20, 30, 45);
    receiveLine("A,2,OK\n");
    assert(commandResult(2).outcome == CommandOutcome::Pending);
    assert(otosSyncState() == OtosSyncState::AwaitingPose);
    receiveLine("O,0.01,-0.01,0.2\n");
    expectPose(f.odometry, 0, 0, 0);
  };
  assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::PoseAdopted);

  pros::onDelay = [&] {
    f.write(3, "C,SET_POSE,3,24.000000,12.000000,90.000000\n");
    receiveLine("A,3,OK\n");
    receiveLine("O,23.99,12.02,89.9\n");
    expectPose(f.odometry, 24, 12, 90);
  };
  assert(setPoseAtCheckpoint({24, 12, 90}, stillAtReference, 500).outcome == CommandOutcome::PoseAdopted);

  f.odometry.resetCurrent(5, 6, 7);
  assert(!nextTransmission());
  receiveLine("O,23.99,12.02,89.9\n");
  f.odometry.update();
  expectPose(f.odometry, 5, 6, 7);
}

void checkpointAndModeEndBeforeDispatch(bool guiRunner) {
  {
    Fixture f(guiRunner);
    pros::onDelay = [] {
      stationary = false;
      assert(!nextTransmission());
    };
    assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::CheckpointEnded);
    assert(otosSyncState() == OtosSyncState::Tracking);
  }

  {
    Fixture f(guiRunner);
    pros::onDelay = [=] {
      if (guiRunner) endAutonomousTest();
      else pros::competition::status = COMPETITION_DISABLED | COMPETITION_CONNECTED;
      assert(!nextTransmission());
    };
    assert(setPoseAtCheckpoint({1, 2, 3}, stillAtReference, 500).outcome == CommandOutcome::CheckpointEnded);
    assert(otosSyncState() == OtosSyncState::Tracking);
  }
}

void assertQuarantined(Fixture& f) {
  assert(otosSyncState() == OtosSyncState::Uncertain);
  receiveLine("A,1,OK\n");
  receiveLine("O,0,0,0\n");
  assert(!f.odometry.hasFreshOtos());
  expectPose(f.odometry, 20, 30, 45);
  assert(!nextTransmission());
}

void queuedManualCommandCannotCrossIntoAutonomous() {
  Fixture f(false);
  endAutonomous();
  pros::competition::status = COMPETITION_DISABLED | COMPETITION_CONNECTED;
  const auto manual = resetTracking();
  assert(manual.id != 0);
  pros::competition::status = COMPETITION_AUTONOMOUS | COMPETITION_CONNECTED;
  assert(!nextTransmission());
  assert(commandResult(manual.id).outcome == CommandOutcome::AutonomousActive);
}

void ambiguousCommands() {
  {
    Fixture f(false);
    bool dispatched = false;
    pros::onDelay = [&] {
      if (dispatched) return;
      dispatched = true;
      f.write(1, "C,RESET_TRACKING,1\n");
      receiveLine("A,1,OK\n");
      assert(commandResult(1).outcome == CommandOutcome::Pending);
    };
    const auto result = resetTrackingAtCheckpoint(stillAtReference, 500);
    assert(result.outcome == CommandOutcome::TimedOut && result.roundTripMs.has_value());
    assertQuarantined(f);
  }
  {
    Fixture f(true);
    bool dispatched = false;
    pros::onDelay = [&] {
      if (dispatched) return;
      dispatched = true;
      f.write(1, "C,RESET_TRACKING,1\n");
    };
    const auto result = resetTrackingAtCheckpoint(stillAtReference, 30);
    assert(result.outcome == CommandOutcome::TimedOut && !result.roundTripMs);
    assertQuarantined(f);
  }
  {
    Fixture f(true);
    pros::onDelay = [&] { f.write(1, "C,RESET_TRACKING,1\n", WriteResult::Disconnected); };
    assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::Disconnected);
    assertQuarantined(f);
  }
  {
    Fixture f(false);
    pros::onDelay = [&] {
      f.write(1, "C,RESET_TRACKING,1\n");
      receiveLine("A,1,OK\n");
      receiveLine("O,3,5,7\n");
    };
    assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::PoseMismatch);
    assertQuarantined(f);
  }
  {
    Fixture f(true);
    pros::onDelay = [&] {
      f.write(1, "C,RESET_TRACKING,1\n");
      receiveLine("A,1,OK\n");
      stationary = false;
      receiveLine("O,0,0,0\n");
    };
    assert(resetTrackingAtCheckpoint(stillAtReference, 500).outcome == CommandOutcome::CheckpointEnded);
    assertQuarantined(f);
  }
}

}  // namespace
}  // namespace aon::coprocessor

int main() {
  using namespace aon::coprocessor;
  for (const bool guiRunner : {false, true}) {
    successfulCommands(guiRunner);
    checkpointAndModeEndBeforeDispatch(guiRunner);
  }
  queuedManualCommandCannotCrossIntoAutonomous();
  ambiguousCommands();
}
