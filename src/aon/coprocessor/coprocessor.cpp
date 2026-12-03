#include "aon/coprocessor/coprocessor.hpp"

#include <mutex>

#include "pros/rtos.hpp"
#include "command-requests.hpp"
#include "protocol.hpp"
#include "serial-transport.hpp"

namespace aon::coprocessor {
namespace {

pros::Mutex stateMutex;
CommandRequests requests;
SerialTransport transport;
pros::task_t receiveTask = nullptr;
pros::task_t transmitTask = nullptr;
OtosHandler otosHandler = nullptr;
void* otosContext = nullptr;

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

    const bool written = transport.write(transmission->frame.view());
    std::lock_guard<pros::Mutex> lock(stateMutex);
    requests.finishWrite(transmission->id, written, nowMs());
  }
}

}  // namespace

bool start() {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  if (receiveTask) return transmitTask != nullptr;
  receiveTask = pros::c::task_create(receive, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                    TASK_STACK_DEPTH_DEFAULT, "Coprocessor RX");
  if (!receiveTask) return false;

  if (!transport.open()) return false;
  transmitTask = pros::c::task_create(transmit, nullptr, TASK_PRIORITY_DEFAULT - 1,
                                     TASK_STACK_DEPTH_DEFAULT, "Coprocessor TX");
  if (transmitTask) return true;
  transport.close();
  return false;
}

RequestId sendCommand(Command command) {
  std::unique_lock<pros::Mutex> lock(stateMutex, std::try_to_lock);
  if (!lock || !transmitTask) return 0;
  const auto id = requests.queue(command, nowMs());
  const auto task = transmitTask;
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
  return requests.status(nowMs());
}

void setOtosHandler(OtosHandler handler, void* context) {
  std::lock_guard<pros::Mutex> lock(stateMutex);
  otosHandler = handler;
  otosContext = context;
}

}  // namespace aon::coprocessor
