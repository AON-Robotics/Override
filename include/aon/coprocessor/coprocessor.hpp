#pragma once

#include <cstdint>

namespace aon::coprocessor {

struct OtosMeasurement {
  double x;
  double y;
  double heading;
};

enum class PingResult { None, Acknowledged, TimedOut, WriteFailed };

struct PingStatus {
  std::uint32_t pendingId = 0;
  std::uint32_t lastCompletedId = 0;
  PingResult lastResult = PingResult::None;
  std::uint32_t acknowledgments = 0;
  std::uint32_t failures = 0;
  std::uint32_t lastRoundTripMs = 0;
};

/// Start the USB tasks at program startup. Returns whether PING is available.
bool start();

/// Queue one PING without waiting for USB or an acknowledgment.
/// Returns its ID, or zero if the interface is busy or unavailable.
std::uint32_t ping();

PingStatus pingStatus();
/// True for 1.5 seconds after the most recent matched OK. Call ping() to probe.
bool isConnected();

using OtosHandler = void (*)(void* context, const OtosMeasurement& measurement);
/// Install the OTOS consumer. It runs in the receiver task and should return
/// promptly. The context must remain valid for the lifetime of the program.
void setOtosHandler(OtosHandler handler, void* context);

}  // namespace aon::coprocessor
