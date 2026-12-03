#pragma once

#include <cstdint>
#include <optional>

namespace aon::coprocessor {

struct OtosMeasurement {
  double x;
  double y;
  double heading;
};

using RequestId = std::uint32_t;

enum class Command { Ping };
enum class CommandOutcome { Unknown, Pending, Acknowledged, TimedOut, WriteFailed };

struct CommandResult {
  CommandOutcome outcome = CommandOutcome::Unknown;
  std::optional<std::uint32_t> roundTripMs;
};

struct LinkStatus {
  bool connected = false;
  std::uint32_t acknowledgments = 0;
  std::uint32_t failures = 0;
  std::optional<std::uint32_t> lastRoundTripMs;
};

/// Start the USB tasks at program startup. Returns whether commands are available.
bool start();

/// Queue a command without waiting for USB or an acknowledgment.
/// Returns a nonzero ID on acceptance, or zero if the command could not be queued.
RequestId sendCommand(Command command);
inline RequestId ping() { return sendCommand(Command::Ping); }

/// Poll by ID without waiting for the peer. The eight most recent completions
/// remain available; invalid, unissued, and evicted IDs return Unknown.
CommandResult commandResult(RequestId id);

LinkStatus linkStatus();
/// True for 1.5 seconds after the most recent matched OK. Call ping() to probe.
inline bool isConnected() { return linkStatus().connected; }

using OtosHandler = void (*)(void* context, const OtosMeasurement& measurement);
/// Install the OTOS consumer. It runs in the receiver task and should return
/// promptly. The context must remain valid for the lifetime of the program.
void setOtosHandler(OtosHandler handler, void* context);

}  // namespace aon::coprocessor
