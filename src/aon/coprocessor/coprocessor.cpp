#include "aon/coprocessor/coprocessor.hpp"

#include <cinttypes>
#include <cstdio>
#include <fcntl.h>
#include <mutex>
#include <unistd.h>

#include "pros/apix.h"
#include "pros/rtos.hpp"
#include "protocol.hpp"

ENABLE_BANNER(false)

namespace aon::coprocessor {
namespace {

pros::Mutex stateMutex;
PingRequests requests;
pros::task_t receiveTask = nullptr;
pros::task_t transmitTask = nullptr;
OtosHandler otosHandler = nullptr;
void* otosContext = nullptr;
int commandFd = -1;

std::uint64_t nowMs() { return pros::c::micros() / 1000; }

void receive(void*) {
  PacketReader reader;
  while (true) {
    const int byte = std::fgetc(stdin);
    if (byte == EOF) {
      std::clearerr(stdin);
      pros::delay(10);
      continue;
    }

    const Packet packet = reader.feed(static_cast<char>(byte));
    if (packet.type == Packet::Type::Acknowledgment) {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      requests.acknowledge(packet.id, nowMs());
    } else if (packet.type == Packet::Type::Otos) {
      OtosHandler handler;
      void* context;
      {
        std::lock_guard<pros::Mutex> lock(stateMutex);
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
    std::uint32_t id;
    {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      id = requests.beginSend(nowMs());
    }
    if (id == 0) continue;

    char command[sizeof("C,PING,4294967295\n")];
    const int length = std::snprintf(command, sizeof(command), "C,PING,%" PRIu32 "\n", id);
    // PROS 4.2.2 does not retain SERCTL_NOBLKWRITE. Only this task may wait
    // on USB backpressure, with no application lock held across the write.
    if (::write(commandFd, command, length) != length) {
      std::lock_guard<pros::Mutex> lock(stateMutex);
      requests.writeFailed(id, nowMs());
    }
  }
}

}  // namespace

bool start() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (receiveTask) return transmitTask != nullptr;
  receiveTask = pros::c::task_create(receive, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                    TASK_STACK_DEPTH_DEFAULT, "Coprocessor RX");
  if (!receiveTask) return false;

  // PROS VFS routes /ser/<four-character stream ID> to the USB User Port.
  // COBS is global. Silence application stdout before enabling raw output.
  constexpr std::uintptr_t kStdoutStream = 0x74756f73;  // "sout", little endian
  commandFd = ::open("/ser/copr", O_WRONLY);
  if (commandFd < 0) return false;
  if (pros::c::fdctl(commandFd, SERCTL_ACTIVATE, nullptr) == 0 &&
      pros::c::serctl(SERCTL_DEACTIVATE, reinterpret_cast<void*>(kStdoutStream)) == 0 &&
      pros::c::serctl(SERCTL_DISABLE_COBS, nullptr) == 0) {
    transmitTask = pros::c::task_create(transmit, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                       TASK_STACK_DEPTH_DEFAULT, "Coprocessor TX");
  }
  if (transmitTask) return true;
  ::close(commandFd);
  commandFd = -1;
  return false;
}

std::uint32_t ping() {
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock || !transmitTask) return 0;
  const auto id = requests.queue(nowMs());
  if (id != 0) pros::c::task_notify(transmitTask);
  return id;
}

PingStatus pingStatus() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.status(nowMs());
}

bool isConnected() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  return requests.isConnected(nowMs());
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor
