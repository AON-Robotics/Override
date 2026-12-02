#ifdef AON_COPROCESSOR_DIAGNOSTIC
#include "aon/coprocessor/coprocessor.hpp"

#include <atomic>
#include <cinttypes>

#include "pros/llemu.hpp"
#include "pros/rtos.hpp"

namespace {

namespace coprocessor = aon::coprocessor;
std::atomic<std::uint32_t> otosCount{0};

const char* resultLabel(coprocessor::PingResult result) {
  switch (result) {
    case coprocessor::PingResult::Acknowledged: return "OK";
    case coprocessor::PingResult::TimedOut: return "timeout";
    case coprocessor::PingResult::WriteFailed: return "write failed";
    case coprocessor::PingResult::None: return "waiting";
  }
  return "";
}

void runDiagnostic() {
  while (true) {
    coprocessor::ping();
    for (int refresh = 0; refresh < 10; ++refresh) {
      const auto status = coprocessor::pingStatus();
      pros::lcd::print(1, "Link: %s", coprocessor::isConnected() ? "connected" : "offline");
      pros::lcd::print(2, "ACKs: %" PRIu32 "  Failures: %" PRIu32,
                       status.acknowledgments, status.failures);
      pros::lcd::print(3, "Last #%" PRIu32 ": %s",
                       status.lastCompletedId, resultLabel(status.lastResult));
      if (status.acknowledgments > 0) {
        pros::lcd::print(4, "Last ACK RTT: %" PRIu32 " ms", status.lastRoundTripMs);
      }
      pros::lcd::print(5, "OTOS packets: %" PRIu32, otosCount.load());
      pros::delay(100);
    }
  }
}

}  // namespace

extern "C" void initialize() {
  pros::lcd::initialize();
  pros::lcd::set_text(0, "Coprocessor USB diagnostic");
  pros::lcd::set_text(4, "Last ACK RTT: --");
  coprocessor::setOtosHandler(
      [](void*, const coprocessor::OtosMeasurement&) { ++otosCount; }, nullptr);
  if (coprocessor::start()) {
    pros::Task task(runDiagnostic, "Coprocessor diagnostic");
  } else {
    pros::lcd::set_text(1, "USB transport setup failed");
  }
}

extern "C" void disabled() {}
extern "C" void competition_initialize() {}
extern "C" void autonomous() {}
extern "C" void opcontrol() {}
#endif
