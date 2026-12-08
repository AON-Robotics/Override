#include "aon/coprocessor/coprocessor.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <mutex>
#include <unistd.h>

#include "pros/apix.h"
#include "pros/misc.hpp"
#include "pros/rtos.hpp"
#include "aon/coprocessor/protocol.hpp"

// The PROS macro checks GCC's file-scope spelling of __FUNCTION__.
#ifndef __INTELLISENSE__
ENABLE_BANNER(false)
#endif

namespace aon::coprocessor {
namespace {

bool disconnectedError(int error) {
  return error == ENODEV || error == ENXIO || error == ENOTCONN || error == EPIPE || error == EIO;
}

class SerialTransport {
 public:
  static bool muteConsole() {
    constexpr std::uintptr_t kStdoutStream = 0x74756f73;  // "sout", little endian
    return pros::c::serctl(SERCTL_DEACTIVATE, reinterpret_cast<void*>(kStdoutStream)) == 0;
  }

  bool configureTx() {
    // Own one descriptor for the run. Retrying setup or task allocation
    // reuses it, including on kernels that retain the stream's metadata on close.
    if (commandFd < 0) commandFd = ::open("/ser/copr", O_WRONLY);
    return commandFd >= 0 &&
           pros::c::fdctl(commandFd, SERCTL_ACTIVATE, nullptr) == 0 &&
           pros::c::serctl(SERCTL_DISABLE_COBS, nullptr) == 0;
  }

  // A silent USB link supplies no disconnect indication in PROS. Report
  // explicit I/O errors separately and let the request deadline cover silence.
  static std::optional<char> readByte() {
    while (true) {
      errno = 0;
      const int byte = std::fgetc(stdin);
      if (byte != EOF) return static_cast<char>(byte);
      const bool disconnected = std::ferror(stdin) && disconnectedError(errno);
      std::clearerr(stdin);
      if (disconnected) return std::nullopt;
      pros::delay(10);
    }
  }

  WriteResult write(std::string_view bytes) const {
    // PROS 4.2.2 does not retain SERCTL_NOBLKWRITE. Only the TX task can wait
    // here, and each frame goes through one write call.
    const auto count = ::write(commandFd, bytes.data(), bytes.size());
    if (count == static_cast<ssize_t>(bytes.size())) return WriteResult::Written;
    return count < 0 && disconnectedError(errno) ? WriteResult::Disconnected : WriteResult::Failed;
  }

 private:
  int commandFd = -1;
};

pros::Mutex startupMutex;
pros::Mutex stateMutex;
CommandRequests requests;
SerialTransport transport;
pros::task_t receiveTask = nullptr;
std::atomic<pros::task_t> transmitTask{nullptr};
OtosHandler otosHandler = nullptr;
void* otosContext = nullptr;
std::optional<OtosMeasurement> latestOtos;
std::uint64_t lastOtosMs = 0;
bool autonomousTestActive = false;
pros::task_t autonomousOwner = nullptr;

struct AutonRequest {
  RequestId id;
  StationaryCheck stillAtCheckpoint;
  std::uint64_t deadlineMs;
  std::uint8_t competitionMode;
};
std::optional<AutonRequest> autonRequest;

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

// Called with stateMutex held.
std::optional<OtosMeasurement> freshOtosPose(std::uint64_t now) {
  return now - lastOtosMs <= kOtosPoseTimeoutMs ? latestOtos : std::nullopt;
}

std::uint8_t competitionMode() {
  return pros::competition::get_status() &
         (COMPETITION_AUTONOMOUS | COMPETITION_DISABLED | COMPETITION_CONNECTED);
}

bool competitionAutonomous(std::uint8_t mode) {
  return (mode & (COMPETITION_AUTONOMOUS | COMPETITION_DISABLED)) == COMPETITION_AUTONOMOUS;
}

bool autonomousActive() {
  return autonomousTestActive || competitionAutonomous(competitionMode());
}

// Called with stateMutex held. The live mode must still match the one at
// submission, including when a GUI test is interrupted by competition mode.
bool checkpointModeActive(std::uint8_t mode) {
  if (!autonomousOwner || mode != competitionMode()) return false;
  return autonomousTestActive ? !competitionAutonomous(mode) : competitionAutonomous(mode);
}

void endCheckpoint(CommandOutcome outcome = CommandOutcome::CheckpointEnded) {
  if (!autonRequest) return;
  requests.cancel(autonRequest->id, outcome, nowMs());
  autonRequest.reset();
}

void updateCheckpoint(std::uint64_t now) {
  if (!autonRequest) return;
  const auto& request = *autonRequest;
  if (requests.result(request.id, now).outcome != CommandOutcome::Pending) {
    autonRequest.reset();
    return;
  }
  if (now >= request.deadlineMs) {
    endCheckpoint(CommandOutcome::TimedOut);
  } else if (!checkpointModeActive(request.competitionMode) || !request.stillAtCheckpoint() ||
             !checkpointModeActive(request.competitionMode)) {
    endCheckpoint();
  } else if (nowMs() >= request.deadlineMs) {
    endCheckpoint(CommandOutcome::TimedOut);
  }
}

// Serialize delivery and invalidation with dispatch so an RX callback cannot
// publish an old sample after the mutation has invalidated odometry.
void invalidateOtos() {
  if (!latestOtos) return;
  latestOtos.reset();
  if (otosHandler) otosHandler(otosContext, std::nullopt, std::nullopt);
}

void receivePacket(const Packet& packet) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  updateCheckpoint(nowMs());
  const auto now = nowMs();
  if (packet.type == Packet::Type::Acknowledgment) {
    requests.acknowledge(packet, now);
    return;
  }

  std::optional<OtosMeasurement> newOrigin;
  const auto disposition = requests.receivePose(packet.otos, now, newOrigin);
  if (disposition == PoseDisposition::Discard || (newOrigin && !otosHandler)) return;
  latestOtos = packet.otos;
  lastOtosMs = now;
  if (otosHandler) otosHandler(otosContext, latestOtos, newOrigin);
  if (disposition == PoseDisposition::NewFrame) requests.poseAdopted();
}

void receive(void*) {
  PacketReader reader;
  Packet packet;
  while (true) {
    const auto byte = SerialTransport::readByte();
    if (!byte) {
      reader = {};
      {
        std::lock_guard<pros::Mutex> lock(stateMutex);
        requests.disconnected(nowMs());
        autonRequest.reset();
        invalidateOtos();
      }
      pros::delay(10);
      continue;
    }
    if (reader.feed(*byte, packet)) receivePacket(packet);
  }
}

std::optional<Transmission> nextTransmission() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  updateCheckpoint(nowMs());
  const auto mode = competitionMode();
  const auto now = nowMs();
  if (autonRequest && now >= autonRequest->deadlineMs) {
    endCheckpoint(CommandOutcome::TimedOut);
  } else if (autonRequest && autonRequest->competitionMode != mode) {
    endCheckpoint();
  }
  // Mark dispatch while the checkpoint is still held. The unlocked USB write
  // can block and the legacy wire protocol provides no cancellation.
  const auto transmission = requests.beginTransmission(now, autonomousTestActive || competitionAutonomous(mode),
                                                       autonRequest ? autonRequest->id : 0);
  if (transmission && transmission->changesOtosFrame) invalidateOtos();
  return transmission;
}

void transmit(void*) {
  while (true) {
    pros::c::task_notify_take(true, TIMEOUT_MAX);
    const auto transmission = nextTransmission();
    if (!transmission) continue;

    // ACKs, deadlines, and OTOS routing remain available while USB is blocked.
    const auto written = transport.write(transmission->frame.view());
    std::lock_guard<pros::Mutex> lock(stateMutex);
    requests.finishWrite(transmission->id, written, nowMs());
    if (written == WriteResult::Disconnected) invalidateOtos();
  }
}

CommandSubmission submit(Command command, std::optional<OtosMeasurement> pose = std::nullopt,
                         const AutonRequest* checkpoint = nullptr) {
  if (command == Command::SetPose && (!pose || !validSetPose(*pose))) {
    return {0, CommandOutcome::InvalidArguments};
  }
  const auto task = transmitTask.load();
  if (!task) return {0, CommandOutcome::Disconnected};
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock) return {0, CommandOutcome::Busy};
  const bool mutation = changesCoordinates(command);
  const auto mode = competitionMode();
  if (checkpoint) {
    if (nowMs() >= checkpoint->deadlineMs) return {0, CommandOutcome::TimedOutBeforeDispatch};
    if (autonomousOwner != pros::c::task_get_current() || !checkpointModeActive(checkpoint->competitionMode) ||
        !checkpoint->stillAtCheckpoint() || !checkpointModeActive(checkpoint->competitionMode)) {
      return {0, CommandOutcome::CheckpointEnded};
    }
  } else if (mutation && (autonomousTestActive || competitionAutonomous(mode))) {
    return {0, CommandOutcome::AutonomousActive};
  }
  if (mutation && !otosHandler) return {0, CommandOutcome::Busy};
  const auto now = nowMs();
  if (checkpoint && now >= checkpoint->deadlineMs) return {0, CommandOutcome::TimedOutBeforeDispatch};
  const auto id = requests.queue(command, now, pose);
  if (id == 0) return {0, CommandOutcome::Busy};
  if (checkpoint) {
    autonRequest = *checkpoint;
    autonRequest->id = id;
  }
  lock.unlock();
  pros::c::task_notify(task);
  return {id, CommandOutcome::Pending};
}

CommandResult runAtCheckpoint(Command command, std::optional<OtosMeasurement> pose,
                              StationaryCheck stationary, std::uint32_t timeoutMs) {
  if (!stationary) return {CommandOutcome::InvalidArguments};
  constexpr std::uint64_t kPollMs = 5;
  const AutonRequest checkpoint{0, stationary, nowMs() + timeoutMs, competitionMode()};
  CommandSubmission submission;
  while (true) {
    if (nowMs() >= checkpoint.deadlineMs) return {CommandOutcome::TimedOutBeforeDispatch};
    submission = submit(command, pose, &checkpoint);
    if (submission.id || submission.outcome != CommandOutcome::Busy) break;

    const auto now = nowMs();
    if (now >= checkpoint.deadlineMs) return {CommandOutcome::TimedOutBeforeDispatch};
    pros::delay(static_cast<std::uint32_t>(std::min(kPollMs, checkpoint.deadlineMs - now)));
  }
  if (!submission.id) return {submission.outcome};

  while (true) {
    {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      const auto now = nowMs();
      updateCheckpoint(now);
      const auto result = requests.result(submission.id, now);
      if (result.outcome != CommandOutcome::Pending) return result;
    }
    const auto now = nowMs();
    if (now < checkpoint.deadlineMs) {
      pros::delay(static_cast<std::uint32_t>(std::min(kPollMs, checkpoint.deadlineMs - now)));
    }
  }
}

void waitForOtosMutation() {
  while (true) {
    {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      if (requests.prepareForAutonomous(nowMs())) return;
    }
    // Let RX and the request deadline advance before starting motion.
    pros::delay(5);
  }
}

}  // namespace

bool start() {
  std::lock_guard<pros::Mutex> lock(startupMutex);
  if (transmitTask.load()) return true;

  // Silence stdout even if setup fails and the GUI retries later.
  const bool consoleMuted = SerialTransport::muteConsole();
  if (!receiveTask) {
    receiveTask = pros::c::task_create(receive, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                     TASK_STACK_DEPTH_DEFAULT, "Coprocessor RX");
  }
  if (!receiveTask || !consoleMuted || !transport.configureTx()) return false;

  const auto task = pros::c::task_create(transmit, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                        TASK_STACK_DEPTH_DEFAULT, "Coprocessor TX");
  transmitTask.store(task);
  return task != nullptr;
}

RequestId sendCommand(Command command) {
  return submit(command).id;
}

CommandSubmission resetTracking() { return submit(Command::ResetTracking); }
CommandSubmission setPose(const OtosMeasurement& pose) { return submit(Command::SetPose, pose); }
CommandSubmission getStatus() { return submit(Command::GetStatus); }

CommandResult resetTrackingAtCheckpoint(StationaryCheck stationary, std::uint32_t timeoutMs) {
  return runAtCheckpoint(Command::ResetTracking, std::nullopt, stationary, timeoutMs);
}

CommandResult setPoseAtCheckpoint(const OtosMeasurement& pose, StationaryCheck stationary,
                                  std::uint32_t timeoutMs) {
  return runAtCheckpoint(Command::SetPose, pose, stationary, timeoutMs);
}

CommandResult commandResult(RequestId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.result(id, nowMs());
}

LinkStatus linkStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  auto status = requests.status(now);
  status.txAvailable = transmitTask.load() != nullptr;
  status.otosPose = freshOtosPose(now);
  return status;
}

std::optional<OtosMeasurement> latestOtosPose() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return freshOtosPose(nowMs());
}

OtosSyncState otosSyncState() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.syncState(nowMs());
}

bool prepareForAutonomous() {
  {
    std::lock_guard<pros::Mutex> lock(stateMutex);
    if (autonomousTestActive) return false;
    endCheckpoint();
    autonomousOwner = pros::c::task_get_current();
  }
  waitForOtosMutation();
  return true;
}

bool ownsAutonomousRoutine(std::uint8_t mode) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return autonomousOwner == pros::c::task_get_current() && checkpointModeActive(mode);
}

void endAutonomous() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (autonomousTestActive || autonomousOwner != pros::c::task_get_current()) return;
  endCheckpoint();
  autonomousOwner = nullptr;
}

bool beginAutonomousTest() {
  {
    std::lock_guard<pros::Mutex> lock(stateMutex);
    if (autonomousActive()) return false;
    endCheckpoint();
    autonomousTestActive = true;
    autonomousOwner = pros::c::task_get_current();
  }
  waitForOtosMutation();
  return true;
}

void endAutonomousTest() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  endCheckpoint();
  autonomousTestActive = false;
  autonomousOwner = nullptr;
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor
