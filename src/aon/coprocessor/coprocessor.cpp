#include "aon/coprocessor/coprocessor.hpp"

#include <algorithm>
#include <array>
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

// Six periods at the Pi's maximum publish rate of 20 Hz per sensor.
constexpr std::uint64_t kTfLunaTimeoutMs = 300;

// Keep all fields in one lock-free snapshot so autonomous and GUI readers
// can poll even while OTOS delivery holds stateMutex.
struct TfLunaSample {
  std::uint64_t receivedMs : 48;
  std::uint64_t distanceCm : 15;
  std::uint64_t seen : 1;
};

static_assert(std::atomic<TfLunaSample>::is_always_lock_free);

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
std::array<std::atomic<TfLunaSample>, 2> latestTfLuna{};

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

unsigned tfLunaIndex(TfLunaSensor sensor) { return static_cast<unsigned>(sensor) - 1; }

PoseCommandAccess poseCommandAccess() {
  const auto status = pros::competition::get_status();
  const bool disabled = status & COMPETITION_DISABLED;
  const bool manual = disabled || !(status & COMPETITION_CONNECTED);
  return {manual, !disabled && bool(status & COMPETITION_AUTONOMOUS)};
}

// Serialize delivery and invalidation with dispatch so an RX callback cannot
// publish an old sample after the mutation has invalidated odometry.
void invalidateOtos() {
  if (!latestOtos) return;
  latestOtos.reset();
  if (otosHandler) otosHandler(otosContext, std::nullopt, std::nullopt);
}

void receivePacket(const Packet& packet) {
  if (packet.type == Packet::Type::TfLuna) {
    const auto& reading = packet.tfLuna;
    latestTfLuna[tfLunaIndex(reading.sensor)].store({nowMs(), reading.distanceCm, true},
                                                   std::memory_order_relaxed);
    return;
  }

  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  if (packet.type == Packet::Type::Acknowledgment) {
    requests.acknowledge(packet, now);
    return;
  }
  if (packet.type != Packet::Type::Otos) return;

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
  const auto transmission = requests.beginTransmission(nowMs(), poseCommandAccess());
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
                         PoseCommandMode requiredMode = PoseCommandMode::Manual,
                         std::optional<std::uint64_t> deadlineMs = std::nullopt) {
  if (command == Command::SetPose && (!pose || !validSetPose(*pose))) {
    return {0, CommandOutcome::InvalidArguments};
  }
  const auto task = transmitTask.load();
  if (!task) return {0, CommandOutcome::Disconnected};
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock) return {0, CommandOutcome::Busy};
  if (changesCoordinates(command)) {
    if (!poseCommandAccess().allows(requiredMode)) return {0, CommandOutcome::ModeNotAllowed};
    if (!otosHandler) return {0, CommandOutcome::Busy};
  }
  const auto now = nowMs();
  if (deadlineMs && now >= *deadlineMs) return {0, CommandOutcome::TimedOutBeforeDispatch};
  const auto id = requests.queue(command, now, requiredMode, pose, deadlineMs);
  if (id == 0) return {0, CommandOutcome::Busy};
  lock.unlock();
  pros::c::task_notify(task);
  return {id, CommandOutcome::Pending};
}

CommandResult resetDuringAutonomous() {
  constexpr std::uint64_t kTimeoutMs = 500;
  constexpr std::uint64_t kPollMs = 5;
  const auto deadlineMs = nowMs() + kTimeoutMs;
  const auto submission = submit(Command::ResetTracking, std::nullopt,
                                 PoseCommandMode::Autonomous, deadlineMs);
  if (!submission.id) return {submission.outcome};

  while (true) {
    if (std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock); lock) {
      const auto result = requests.result(submission.id, nowMs());
      if (result.outcome != CommandOutcome::Pending) return result;
    }
    const auto now = nowMs();
    if (now >= deadlineMs) return {CommandOutcome::TimedOut};
    pros::delay(static_cast<std::uint32_t>(std::min(kPollMs, deadlineMs - now)));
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

bool manualPoseCommandsAllowed() { return poseCommandAccess().manual; }

CommandSubmission resetTracking() { return submit(Command::ResetTracking); }
CommandSubmission setPose(const OtosMeasurement& pose) { return submit(Command::SetPose, pose); }
CommandSubmission getStatus() { return submit(Command::GetStatus); }

CommandResult commandResult(RequestId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.result(id, nowMs());
}

LinkStatus linkStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  const auto now = nowMs();
  auto status = requests.status(now);
  status.txAvailable = transmitTask.load() != nullptr;
  if (now - lastOtosMs <= kOtosPoseTimeoutMs) status.otosPose = latestOtos;
  return status;
}

TfLunaReading tfLunaReading(TfLunaSensor sensor) {
  const auto index = tfLunaIndex(sensor);
  if (index >= latestTfLuna.size()) return {};
  const auto sample = latestTfLuna[index].load(std::memory_order_relaxed);
  if (!sample.seen) return {};

  const auto ageMs = nowMs() - sample.receivedMs;
  if (ageMs >= kTfLunaTimeoutMs) return {TfLunaState::Stale, 0, ageMs};
  const auto state = sample.distanceCm ? TfLunaState::FreshValid : TfLunaState::FreshInvalid;
  return {state, static_cast<std::uint16_t>(sample.distanceCm), ageMs};
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor

aon::coprocessor::CommandResult aon::Otos::reset() const {
  return coprocessor::resetDuringAutonomous();
}
