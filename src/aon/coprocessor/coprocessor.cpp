#include "aon/coprocessor/coprocessor.hpp"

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
// And avoid spawning the PROS banner in the coprocessor task, which is not the main task.
#ifndef __INTELLISENSE__ //Intellisense doesn't like this macro, so we disable it for the IDE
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
constexpr std::uint64_t kCheckpointDurationMs = 750;
// Leave the Pi's full 180 ms permit window plus clock and scheduling margin.
constexpr std::uint64_t kRequiredCheckpointTimeMs = 200;
struct Checkpoint {
  CheckpointId id;
  StationaryCheck stationary;
  pros::task_t owner;
  std::uint64_t expiresMs;
};
CheckpointId lastCheckpoint = 0;
std::optional<Checkpoint> checkpoint;

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

// Called with stateMutex held.
std::optional<OtosMeasurement> freshOtosPose(std::uint64_t now) {
  return now - lastOtosMs <= kOtosPoseTimeoutMs ? latestOtos : std::nullopt;
}

bool officialAutonomous() {
  constexpr auto modeMask = COMPETITION_AUTONOMOUS | COMPETITION_DISABLED;
  return !autonomousTestActive &&
         (pros::competition::get_status() & modeMask) == COMPETITION_AUTONOMOUS;
}

CommandOutcome eligibility(CheckpointId id) {
  if (id == 0) {
    return pros::competition::is_disabled() && !autonomousTestActive ?
           CommandOutcome::Pending : CommandOutcome::RobotEnabled;
  }
  return checkpoint && checkpoint->id == id ? CommandOutcome::Pending :
                                              CommandOutcome::CheckpointInvalid;
}

bool hasDispatchTime(CheckpointId id, std::uint64_t now) {
  return id == 0 || (checkpoint && checkpoint->expiresMs >= now + kRequiredCheckpointTimeMs);
}

// Both workers check mode and checkpoint health, even when the GUI is closed.
void updateEligibility(std::uint64_t now) {
  if (checkpoint && (!officialAutonomous() || now >= checkpoint->expiresMs ||
                     !checkpoint->stationary())) checkpoint.reset();
  if (const auto id = requests.mutationCheckpoint()) {
    const auto allowed = eligibility(*id);
    if (allowed != CommandOutcome::Pending) requests.invalidateMutation(allowed);
  }
}

// Serialize delivery and invalidation with queueing so an RX callback cannot
// publish an old sample after the mutation has invalidated odometry.
void invalidateOtos() {
  if (!latestOtos) return;
  latestOtos.reset();
  if (otosHandler) otosHandler(otosContext, std::nullopt, false);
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
        invalidateOtos();
      }
      pros::delay(10);
      continue;
    }
    if (!reader.feed(*byte, packet)) continue;

    std::lock_guard<pros::Mutex> lock(stateMutex);
    const auto now = nowMs();
    updateEligibility(now);
    if (packet.type == Packet::Type::Acknowledgment) {
      requests.acknowledge(packet, now);
      if (const auto task = transmitTask.load()) pros::c::task_notify(task);
      continue;
    }

    const auto disposition = requests.receivePose(packet, now);
    if (disposition == PoseDisposition::Discard) continue;
    if (disposition == PoseDisposition::Invalidate) {
      invalidateOtos();
      continue;
    }
    latestOtos = packet.otos;
    lastOtosMs = now;
    if (otosHandler) {
      otosHandler(otosContext, latestOtos, disposition == PoseDisposition::NewFrame);
    }
  }
}

void transmit(void*) {
  while (true) {
    pros::c::task_notify_take(true, 10);
    const auto transmission = [] {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      const auto now = nowMs();
      updateEligibility(now);
      if (const auto id = requests.mutationCheckpoint();
          id && requests.syncState(now) == OtosSyncState::Tracking && !hasDispatchTime(*id, now)) {
        requests.invalidateMutation(CommandOutcome::CheckpointInvalid);
      }
      const auto transmission = requests.beginTransmission(now);
      if (requests.syncState(now) != OtosSyncState::Tracking) invalidateOtos();
      return transmission;
    }();
    if (!transmission) continue;

    // ACKs, deadlines, and OTOS routing remain available while USB is blocked.
    const auto written = transport.write(transmission->frame.view());
    std::lock_guard<pros::Mutex> lock(stateMutex);
    requests.finishWrite(transmission->id, written, nowMs());
    if (written == WriteResult::Disconnected) invalidateOtos();
  }
}

CommandSubmission submit(Command command, CheckpointId id = 0, const OtosMeasurement& pose = {}) {
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock) return {0, CommandOutcome::Busy};
  const auto now = nowMs();
  updateEligibility(now);
  if (isMutation(command)) {
    const auto allowed = eligibility(id);
    if (allowed != CommandOutcome::Pending) return {0, allowed};
    if (!hasDispatchTime(id, now) || (id && checkpoint->owner != pros::c::task_get_current())) {
      return {0, CommandOutcome::CheckpointInvalid};
    }
    if (!otosHandler) return {0, CommandOutcome::Busy};
  }
  const auto task = transmitTask.load();
  if (!task) return {0, CommandOutcome::Disconnected};
  const auto submission = requests.queue(command, now, id, pose);
  lock.unlock();
  if (submission.id) pros::c::task_notify(task);
  return submission;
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
  return command == Command::SetPose ? 0 : submit(command).id;
}

CheckpointId beginStationaryCheckpoint(StationaryCheck stationary) {
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock || !stationary || !officialAutonomous()) return 0;
  const auto now = nowMs();
  updateEligibility(now);
  if (checkpoint || requests.mutationCheckpoint() || lastCheckpoint == UINT32_MAX ||
      !stationary()) return 0;
  checkpoint = Checkpoint{++lastCheckpoint, stationary, pros::c::task_get_current(),
                          now + kCheckpointDurationMs};
  return lastCheckpoint;
}

bool endStationaryCheckpoint(CheckpointId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (!checkpoint || checkpoint->id != id || checkpoint->owner != pros::c::task_get_current()) return false;
  checkpoint.reset();
  updateEligibility(nowMs());
  if (const auto task = transmitTask.load()) pros::c::task_notify(task);
  return true;
}

CommandSubmission resetTracking(CheckpointId id) { return submit(Command::ResetTracking, id); }
CommandSubmission setPose(const OtosMeasurement& pose, CheckpointId id) {
  return submit(Command::SetPose, id, pose);
}
CommandSubmission getStatus() { return submit(Command::GetStatus); }

CommandResult waitForCommand(RequestId id, std::uint32_t timeoutMs) {
  const auto start = nowMs();
  while (true) {
    {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      const auto now = nowMs();
      updateEligibility(now);
      if (now - start >= timeoutMs) {
        requests.timeOut(id, now);
        if (const auto task = transmitTask.load()) pros::c::task_notify(task);
      }
      const auto result = requests.result(id, now);
      if (result.outcome != CommandOutcome::Pending) return result;
    }
    pros::delay(5);
  }
}

CommandResult commandResult(RequestId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  updateEligibility(now);
  return requests.result(id, now);
}

LinkStatus linkStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  updateEligibility(now);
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
  std::lock_guard<pros::Mutex> lock(stateMutex);
  // A new official autonomous entry cannot inherit an earlier checkpoint.
  checkpoint.reset();
  if (const auto pending = requests.mutationCheckpoint()) {
    requests.invalidateMutation(*pending ? CommandOutcome::CheckpointInvalid :
                                           CommandOutcome::RobotEnabled);
  }
  return !autonomousTestActive;
}

bool beginAutonomousTest() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (autonomousTestActive || officialAutonomous() || pros::competition::is_connected()) return false;
  autonomousTestActive = true;
  updateEligibility(nowMs());
  return true;
}

void endAutonomousTest() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  autonomousTestActive = false;
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor
