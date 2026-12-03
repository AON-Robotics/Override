#include "aon/coprocessor/coprocessor.hpp"

#include <atomic>
#include <cstdio>
#include <fcntl.h>
#include <mutex>
#include <unistd.h>

#include "pros/apix.h"
#include "pros/rtos.hpp"
#include "aon/coprocessor/protocol.hpp"

ENABLE_BANNER(false)

namespace aon::coprocessor {
namespace {

constexpr std::uint64_t kOtosPoseTimeoutMs = 300;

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

  static char readByte() {
    while (true) {
      const int byte = std::fgetc(stdin);
      if (byte != EOF) return static_cast<char>(byte);
      std::clearerr(stdin);
      pros::delay(10);
    }
  }

  bool write(std::string_view bytes) const {
    // PROS 4.2.2 does not retain SERCTL_NOBLKWRITE. Only the TX task can wait
    // here, and each frame goes through one write call.
    return ::write(commandFd, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size());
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

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

void receive(void*) {
  PacketReader reader;
  while (true) {
    const Packet packet = reader.feed(SerialTransport::readByte());
    if (packet.type == Packet::Type::Acknowledgment) {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      requests.acknowledge(packet.acknowledgmentId, nowMs());
    } else if (packet.type == Packet::Type::Otos) {
      OtosHandler handler;
      void* context;
      {
        std::lock_guard<pros::Mutex> lock(stateMutex);
        latestOtos = packet.otos;
        lastOtosMs = nowMs();
        handler = otosHandler;
        context = otosContext;
      }
      if (handler) handler(context, packet.otos);
    }
  }
}

void transmit(void*) {
  while (true) {
    pros::c::task_notify_take(true, TIMEOUT_MAX);
    const auto transmission = [] {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      return requests.beginTransmission(nowMs());
    }();
    if (!transmission) continue;

    // ACKs, deadlines, and OTOS routing remain available while USB is blocked.
    const bool written = transport.write(transmission->frame.view());
    std::lock_guard<pros::Mutex> lock(stateMutex);
    requests.finishWrite(transmission->id, written, nowMs());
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
  const auto task = transmitTask.load();
  if (!task) return 0;
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock) return 0;
  const auto id = requests.queue(command, nowMs());
  lock.unlock();
  if (id != 0) pros::c::task_notify(task);
  return id;
}

CommandResult commandResult(RequestId id) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.result(id, nowMs());
}

LinkStatus linkStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  auto status = requests.status(nowMs());
  status.txAvailable = transmitTask.load() != nullptr;
  return status;
}

std::optional<OtosMeasurement> latestOtosPose() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (nowMs() - lastOtosMs > kOtosPoseTimeoutMs) return std::nullopt;
  return latestOtos;
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor
