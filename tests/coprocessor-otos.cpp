// Host test: c++ -std=c++17 -Iinclude tests/coprocessor-otos.cpp \
//   src/aon/coprocessor/protocol.cpp -o /tmp/coprocessor-otos-test
#include "aon/coprocessor/protocol.hpp"

#include <cassert>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

// Substitute PROS hardware and time for the production odometry implementation.
#define _PROS_API_H_
#define PROS_ERR INT32_MAX
#define PROS_ERR_F INFINITY
#define TIMEOUT_MAX UINT32_MAX
namespace pros {
std::uint32_t timeMs = 100;
std::uint32_t millis() { return timeMs; }
struct StopOdometryLoop {};
void delay(int) { throw StopOdometryLoop{}; }
struct Mutex {
  void take(std::uint32_t) {}
  void give() {}
};
struct Rotation {
  explicit Rotation(int) {}
  std::int32_t get_position() { return PROS_ERR; }
};
struct MotorGroup {
  std::vector<double> positions;
  std::vector<double> get_position_all() { return positions; }
};
struct Gps {
  template <typename... Args> explicit Gps(Args...) {}
};
struct Imu {
  explicit Imu(int) {}
  void reset(bool) {}
  bool is_calibrating() { return false; }
  double get_rotation() { return std::numeric_limits<double>::quiet_NaN(); }
};
namespace lcd {
template <typename... Args> void print(Args...) {}
}
}  // namespace pros

#include "../src/aon/odometry/odometry.cpp"

namespace {
using namespace aon::coprocessor;

OtosHandler odometryReceiver = nullptr;
void* odometryContext = nullptr;

Packet line(PacketReader& reader, std::string_view bytes) {
  Packet packet;
  bool received = false;
  for (char byte : bytes) {
    received = reader.feed(byte, packet);
    if (byte != '\n') assert(!received);
  }
  return received ? packet : Packet{};
}

void acknowledge(CommandRequests& requests, RequestId id, std::uint64_t now) {
  PacketReader reader;
  requests.acknowledge(line(reader, "A," + std::to_string(id) + ",OK\n"), now);
}

void write(CommandRequests& requests, RequestId id, std::uint64_t now) {
  const auto transmission = requests.beginTransmission(now);
  assert(transmission && transmission->id == id);
  requests.finishWrite(id, WriteResult::Written, now);
}

void expectPose(aon::Odometry& odometry, double x, double y, double heading) {
  const auto pose = odometry.getPose();
  assert(std::abs(pose.x - x) < 0.001);
  assert(std::abs(pose.y - y) < 0.001);
  assert(std::abs(pose.theta - heading) < 0.001);
}

void deliverPose(CommandRequests& requests, const Packet& packet, std::uint32_t now) {
  assert(packet.type == Packet::Type::Otos);
  pros::timeMs = now;
  const auto disposition = requests.receivePose(now);
  if (disposition != PoseDisposition::Discard) {
    odometryReceiver(odometryContext, packet.otos, disposition == PoseDisposition::NewFrame);
  }
}

void testFrames() {
  assert(encodeCommand(Command::Ping, 1).view() == "C,PING,1\n");
  assert(encodeCommand(Command::ResetTracking, 9).view() == "C,RESET_TRACKING,9\n");
  assert(encodeCommand(Command::GetStatus, 10).view() == "C,GET_STATUS,10\n");
  assert(encodeCommand(Command::SetPose, 2, OtosMeasurement{12.5, -3.25, 90}).view() ==
         "C,SET_POSE,2,12.500000,-3.250000,90.000000\n");
  const auto limit = encodeCommand(Command::SetPose, UINT32_MAX,
                                  OtosMeasurement{-393.7, std::nextafter(393.7, 0.0), -180});
  assert(limit.view() == "C,SET_POSE,4294967295,-393.700000,393.699999,180.000000\n");
  assert(limit.length <= 65);
  assert(!encodeCommand(Command::GetStatus, 0).length);
  assert(!encodeCommand(Command::SetPose, 1).length);
  assert(!encodeCommand(Command::ResetTracking, 1, OtosMeasurement{}).length);

  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto& invalid : {OtosMeasurement{393.7, 0, 0}, OtosMeasurement{0, -393.701, 0},
                              OtosMeasurement{0, 0, 180.001}, OtosMeasurement{inf, 0, 0},
                              OtosMeasurement{0, nan, 0}, OtosMeasurement{0, 0, -inf}}) {
    assert(!encodeCommand(Command::SetPose, 2, invalid).length);
  }
}

void testReplies() {
  PacketReader reader;
  const auto ready = line(reader, "A,42,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n");
  assert(ready.type == Packet::Type::Acknowledgment && ready.acknowledgmentId == 42);
  assert(ready.otosStatus && ready.otosStatus->ready() && ready.otosStatus->setPoseSupported);
  const auto down = line(reader, "A,4294967295,OK,OTOS,0,I2C_FAILURE,1,COMPLETE,PAUSED,0\r\n");
  assert(down.type == Packet::Type::Acknowledgment && down.acknowledgmentId == UINT32_MAX);
  assert(down.otosStatus && !down.otosStatus->available && !down.otosStatus->ready());
  assert(down.otosStatus->health == OtosHealth::I2cFailure && down.otosStatus->initialized);
  assert(down.otosStatus->calibration == OtosCalibration::Complete);
  assert(down.otosStatus->streaming == OtosStreaming::Paused && !down.otosStatus->setPoseSupported);
  const std::pair<const char*, CommandError> errors[] = {
      {"INVALID_ARGUMENTS", CommandError::InvalidArguments},
      {"OTOS_UNAVAILABLE", CommandError::OtosUnavailable},
      {"OTOS_UNHEALTHY", CommandError::OtosUnhealthy},
      {"UNSUPPORTED", CommandError::Unsupported},
      {"BUSY", CommandError::Busy},
      {"DUPLICATE_REQUEST", CommandError::DuplicateRequest},
      {"HARDWARE_FAILURE", CommandError::HardwareFailure},
  };
  for (const auto& [code, error] : errors) {
    const auto packet = line(reader, std::string("A,007,ERR,") + code + '\n');
    assert(packet.type == Packet::Type::Acknowledgment && packet.acknowledgmentId == 7);
    assert(packet.error == error && !packet.otosStatus);
  }
  for (const auto* invalid : {"A,0,OK\n", "A,4294967296,OK\n", "A,+1,OK\n",
                              "A,1,OK,extra\n", "A,1,ERR,BUSY,\n", "A,1,ERR,OTHER\n",
                              "A,1,OK,OTOS,2,HEALTHY,1,COMPLETE,ACTIVE,1\n",
                              "A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE\n",
                              "A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1,\n",
                              "A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,BOGUS,1\n",
                              "O,1,nan,2\n", "O,1,2,3,4\n"}) {
    assert(line(reader, invalid).type == Packet::Type::None);
  }
  assert(line(reader, std::string(100, 'X') + "A,1,OK\n").type == Packet::Type::None);
  assert(line(reader, "O,12.5,-3.25,90\n").otos.yInches == -3.25);
  assert(line(reader, "A,7,OK\n").type == Packet::Type::Acknowledgment);

  auto packet = ready;
  for (const char byte : std::string_view("O,1,nan,2\n")) {
    const bool received = reader.feed(byte, packet);
    assert(!received && packet.acknowledgmentId == 42 &&
           packet.otosStatus && packet.otosStatus->ready());
  }
  for (const char byte : std::string_view("O,12.5,-3.25,90\n")) {
    const bool received = reader.feed(byte, packet);
    assert(received == (byte == '\n'));
  }
  assert(packet.type == Packet::Type::Otos && packet.otos.yInches == -3.25);
  assert(!packet.otosStatus && packet.acknowledgmentId == 0);
}

void testRequestMatching() {
  CommandRequests requests;
  PacketReader reader;
  const auto id = requests.queue(Command::GetStatus, 100);
  const auto ready = line(reader, "A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n");
  requests.acknowledge(ready, 101);
  assert(requests.result(id, 101).outcome == CommandOutcome::Pending);
  write(requests, id, 102);
  acknowledge(requests, id + 1, 103);
  acknowledge(requests, id, 105);
  assert(requests.result(id, 105).outcome == CommandOutcome::Pending);
  requests.acknowledge(ready, 107);
  requests.acknowledge(ready, 108);
  const auto result = requests.result(id, 109);
  assert(result.outcome == CommandOutcome::Acknowledged && result.roundTripMs == 5);
  assert(result.otosStatus && result.otosStatus->ready());
  assert(!requests.status(109).recentPingAck && requests.status(109).acknowledgments == 1);
  const auto pingId = requests.queue(Command::Ping, 110);
  write(requests, pingId, 110);
  acknowledge(requests, pingId, 111);
  assert(requests.status(1610).recentPingAck && !requests.status(1611).recentPingAck);
}

void testFailureAndRecovery() {
  CommandRequests requests;
  PacketReader reader;
  const auto pending = requests.queue(Command::ResetTracking, 100);
  assert(requests.receivePose(101) == PoseDisposition::Discard);
  assert(requests.result(pending, 350).outcome == CommandOutcome::TimedOut);
  assert(!requests.beginTransmission(350) && requests.prepareForAutonomous(350));

  const auto rejected = requests.queue(Command::ResetTracking, 351);
  write(requests, rejected, 352);
  requests.acknowledge(line(reader, "A,2,ERR,OTOS_UNAVAILABLE\n"), 360);
  const auto failure = requests.result(rejected, 361);
  assert(failure.outcome == CommandOutcome::Rejected && failure.roundTripMs == 8);
  assert(failure.error == CommandError::OtosUnavailable);
  assert(requests.receivePose(361) == PoseDisposition::Sample);

  const auto badWrite = requests.queue(Command::ResetTracking, 362);
  write(requests, badWrite, 363);
  requests.acknowledge(line(reader, "A,3,ERR,HARDWARE_FAILURE\n"), 370);
  assert(requests.result(badWrite, 371).outcome == CommandOutcome::HardwareFailure);
  assert(requests.receivePose(372) == PoseDisposition::Discard);
  assert(requests.prepareForAutonomous(372));

  const auto duplicate = requests.queue(Command::ResetTracking, 373);
  write(requests, duplicate, 374);
  requests.acknowledge(line(reader, "A,4,ERR,DUPLICATE_REQUEST\n"), 375);
  assert(requests.result(duplicate, 375).outcome == CommandOutcome::Rejected);
  assert(requests.syncState(375) == OtosSyncState::Uncertain);

  const auto lost = requests.queue(Command::ResetTracking, 376);
  assert(requests.beginTransmission(377));
  assert(!requests.prepareForAutonomous(625));
  assert(requests.prepareForAutonomous(626));
  assert(requests.result(lost, 626).outcome == CommandOutcome::TimedOut);
  assert(requests.queue(Command::GetStatus, 626) == 0);  // The timed-out USB write still owns TX.
  assert(requests.receivePose(626) == PoseDisposition::Discard);
  requests.finishWrite(lost, WriteResult::Written, 627);
  acknowledge(requests, lost, 628);
  assert(requests.receivePose(629) == PoseDisposition::Discard);
  assert(requests.prepareForAutonomous(629));
  assert(!requests.beginTransmission(629));  // The command was never replayed.

  const auto disconnected = requests.queue(Command::ResetTracking, 630);
  assert(requests.beginTransmission(631));
  requests.finishWrite(disconnected, WriteResult::Disconnected, 632);
  assert(requests.result(disconnected, 633).outcome == CommandOutcome::Disconnected);
  assert(!requests.beginTransmission(633));
  assert(requests.receivePose(634) == PoseDisposition::Discard);
  assert(requests.prepareForAutonomous(634));

  const auto recovery = requests.queue(Command::SetPose, 635, OtosMeasurement{12, -3, 90});
  write(requests, recovery, 636);
  acknowledge(requests, recovery, 637);
  assert(requests.syncState(638) == OtosSyncState::AwaitingPose);
  assert(requests.receivePose(638) == PoseDisposition::NewFrame);
  assert(requests.prepareForAutonomous(639));

  const auto partialWrite = requests.queue(Command::ResetTracking, 640);
  assert(requests.beginTransmission(641));
  requests.finishWrite(partialWrite, WriteResult::Failed, 642);
  assert(requests.result(partialWrite, 642).outcome == CommandOutcome::WriteFailed);
  assert(requests.receivePose(643) == PoseDisposition::Discard);
}

void testAutonomousAndPoseDeadline() {
  CommandRequests requests;
  const auto cancelled = requests.queue(Command::ResetTracking, 100);
  assert(requests.prepareForAutonomous(101));
  assert(requests.result(cancelled, 101).outcome == CommandOutcome::AutonomousActive);
  assert(!requests.beginTransmission(101, true));
  assert(requests.receivePose(101) == PoseDisposition::Sample);

  const auto reset = requests.queue(Command::ResetTracking, 102);
  assert(requests.beginTransmission(103));
  assert(!requests.prepareForAutonomous(103));
  acknowledge(requests, reset, 104);  // A response can arrive before write returns.
  assert(requests.result(reset, 104).outcome == CommandOutcome::Acknowledged);
  assert(requests.receivePose(105) == PoseDisposition::NewFrame);
  assert(requests.prepareForAutonomous(105));
  requests.finishWrite(reset, WriteResult::Written, 106);
  assert(requests.prepareForAutonomous(106));

  const auto resetAgain = requests.queue(Command::ResetTracking, 107);
  write(requests, resetAgain, 108);
  assert(!requests.prepareForAutonomous(108));
  acknowledge(requests, resetAgain, 109);
  assert(requests.queue(Command::ResetTracking, 110) == 0);
  assert(requests.syncState(409) == OtosSyncState::AwaitingPose);
  assert(requests.receivePose(410) == PoseDisposition::Discard);
  assert(requests.syncState(410) == OtosSyncState::Uncertain);

  const auto finalReset = requests.queue(Command::ResetTracking, 411);
  write(requests, finalReset, 412);
  acknowledge(requests, finalReset, 413);
  requests.disconnected(414);
  assert(requests.receivePose(415) == PoseDisposition::Discard);
  assert(requests.result(finalReset, 415).outcome == CommandOutcome::Acknowledged);

  const auto stillWaiting = requests.queue(Command::ResetTracking, 416);
  write(requests, stillWaiting, 417);
  acknowledge(requests, stillWaiting, 418);
  assert(requests.prepareForAutonomous(419));
  assert(requests.syncState(419) == OtosSyncState::Uncertain);
  assert(requests.receivePose(420) == PoseDisposition::Discard);

  const auto status = requests.queue(Command::GetStatus, 421);
  write(requests, status, 422);
  assert(requests.prepareForAutonomous(423));
  assert(requests.result(status, 423).outcome == CommandOutcome::Pending);

  CommandRequests transition;
  const auto queued = transition.queue(Command::ResetTracking, 100);
  assert(!transition.beginTransmission(101, true));
  assert(transition.result(queued, 101).outcome == CommandOutcome::AutonomousActive);
}

void testOdometrySynchronization() {
  aon::Odometry odometry(1, 2, 3, 4, 5);
  odometry.resetCurrent(10, 12, 35);
  try {
    odometry.initialize();
    assert(false);
  } catch (const pros::StopOdometryLoop&) {}
  assert(odometryReceiver && odometryContext == &odometry);

  CommandRequests requests;
  PacketReader reader;
  const auto old = line(reader, "O,20,30,170\n");
  deliverPose(requests, old, 110);
  odometry.update();
  assert(odometry.hasFreshOtos());
  expectPose(odometry, 10, 12, 35);

  const auto id = requests.queue(Command::SetPose, 111, OtosMeasurement{3, -4, -170});
  odometryReceiver(odometryContext, std::nullopt, false);
  assert(!odometry.hasFreshOtos() && !odometry.hasFreshPose());
  assert(odometry.getOtosDegrees() == PROS_ERR_F);
  write(requests, id, 112);
  deliverPose(requests, old, 113);
  acknowledge(requests, id + 1, 114);
  deliverPose(requests, old, 115);
  odometry.update();
  expectPose(odometry, 10, 12, 35);

  acknowledge(requests, id, 116);
  assert(!odometry.hasFreshOtos());
  expectPose(odometry, 10, 12, 35);
  deliverPose(requests, line(reader, "O,3,-4,-170\n"), 117);
  assert(odometry.hasFreshOtos() && odometry.hasFreshPose());
  expectPose(odometry, 3, -4, -170);
  odometry.update();
  deliverPose(requests, line(reader, "O,4,-2,-168\n"), 137);
  odometry.update();
  expectPose(odometry, 4, -2, -168);

  pros::timeMs = 438;
  odometry.update();
  assert(!odometry.hasFreshOtos() && !odometry.hasFreshPose());

  pros::MotorGroup left{{0}}, right{{0}};
  odometry.setDriveMotorGroups(&left, &right);
  odometry.update();
  const auto failed = requests.queue(Command::ResetTracking, 438);
  odometryReceiver(odometryContext, std::nullopt, false);
  const auto transmission = requests.beginTransmission(439);
  assert(transmission && transmission->id == failed);
  requests.finishWrite(failed, WriteResult::Disconnected, 440);
  assert(requests.prepareForAutonomous(441));

  deliverPose(requests, old, 458);
  left.positions = right.positions = {50};
  odometry.update();
  assert(odometry.hasFreshPose() && !odometry.hasFreshOtos());
  assert(odometry.getPoseSource() == 1);
  assert(std::abs(odometry.getX() - 4) > 0.001);
}
}  // namespace

void aon::coprocessor::setOtosHandler(OtosHandler handler, void* context) {
  odometryReceiver = handler;
  odometryContext = context;
}

int main() {
  testFrames();
  testReplies();
  testRequestMatching();
  testFailureAndRecovery();
  testAutonomousAndPoseDeadline();
  testOdometrySynchronization();
}
