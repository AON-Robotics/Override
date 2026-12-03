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

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

// Called with stateMutex held.
std::optional<OtosMeasurement> freshOtosPose(std::uint64_t now) {
  return now - lastOtosMs <= kOtosPoseTimeoutMs ? latestOtos : std::nullopt;
}

bool autonomousActive() {
  return autonomousTestActive ||
         (pros::competition::is_autonomous() && !pros::competition::is_disabled());
}

// Called with stateMutex held. Observing enable also clears queued resets.
ResetPermission updateResetPermission(std::uint64_t now) {
  if (!pros::competition::is_disabled() || autonomousTestActive) {
    requests.robotEnabled(now);
    return ResetPermission::RobotEnabled;
  }
  // The Pi cannot independently hold the robot disabled across a sensor write.
  return ResetPermission::InterlockUnavailable;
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
    updateResetPermission(now);
    if (packet.type == Packet::Type::Acknowledgment) {
      requests.acknowledge(packet, now);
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
    pros::c::task_notify_take(true, TIMEOUT_MAX);
    const auto transmission = [] {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      const auto now = nowMs();
      return requests.beginTransmission(now, updateResetPermission(now));
    }();
    if (!transmission) continue;

    // ACKs, deadlines, and OTOS routing remain available while USB is blocked.
    const auto written = transport.write(transmission->frame.view());
    std::lock_guard<pros::Mutex> lock(stateMutex);
    requests.finishWrite(transmission->id, written, nowMs());
    if (written == WriteResult::Disconnected) invalidateOtos();
  }
}

CommandSubmission submit(Command command) {
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock) return {0, CommandOutcome::Busy};
  const bool reset = command == Command::ResetTracking;
  const auto now = nowMs();
  const auto permission = updateResetPermission(now);
  if (reset && permission != ResetPermission::Allowed) return {0, resetDenial(permission)};
  const auto task = transmitTask.load();
  if (!task) return {0, CommandOutcome::Disconnected};
  if (reset && !otosHandler) return {0, CommandOutcome::Busy};
  const auto id = requests.queue(command, now, permission);
  if (id == 0) return {0, CommandOutcome::Busy};
  if (reset) invalidateOtos();
  lock.unlock();
  pros::c::task_notify(task);
  return {id, CommandOutcome::Pending};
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
CommandSubmission getStatus() { return submit(Command::GetStatus); }

CommandResult commandResult(RequestId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  updateResetPermission(now);
  return requests.result(id, now);
}

LinkStatus linkStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  updateResetPermission(now);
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
  requests.robotEnabled(nowMs());
  return !autonomousTestActive;
}

bool beginAutonomousTest() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (autonomousActive() || pros::competition::is_connected()) return false;
  autonomousTestActive = true;
  requests.robotEnabled(nowMs());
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
