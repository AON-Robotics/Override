#pragma once

#include <cstdint>
#include <optional>

namespace aon::coprocessor {

struct OtosMeasurement {
  double xInches;
  double yInches;
  double headingDegrees;
};

using RequestId = std::uint32_t;

enum class Command { Ping, ResetTracking, SetPose, GetStatus };
enum class CommandOutcome {
  Unknown, Pending, Acknowledged, TimedOut, WriteFailed, Disconnected,
  Rejected, HardwareFailure, Busy, InvalidArguments, RobotEnabled, CheckpointInvalid, FrameUnavailable,
  UnknownOutcome,
};

enum class CommandError {
  InvalidArguments, OtosUnavailable, OtosUnhealthy, Unsupported, Busy,
  DuplicateRequest, StaleCheckpoint, NotStationary, HardwareFailure,
};
enum class OtosHealth {
  Unknown, Healthy, Warning, Fatal, I2cFailure, ReferenceLost, InvalidMeasurement,
};
enum class OtosCalibration { NotStarted, InProgress, Complete, Failed };
enum class OtosStreaming { Stopped, Waiting, Active, Paused, Halted };
enum class OtosSyncState { Tracking, AwaitingAcknowledgment, AwaitingPose, Uncertain };

struct OtosStatus {
  bool available;
  OtosHealth health;
  bool initialized;
  OtosCalibration calibration;
  OtosStreaming streaming;
  bool setPoseSupported;

  bool ready() const {
    return available && initialized && health == OtosHealth::Healthy &&
           calibration == OtosCalibration::Complete && streaming == OtosStreaming::Active;
  }
};

const char* name(CommandError value);
const char* name(OtosHealth value);
const char* name(OtosCalibration value);
const char* name(OtosStreaming value);

struct CommandSubmission {
  RequestId id = 0;
  CommandOutcome outcome = CommandOutcome::Unknown;
};

struct CommandResult {
  CommandOutcome outcome = CommandOutcome::Unknown;
  std::optional<std::uint32_t> roundTripMs = std::nullopt;
  std::optional<CommandError> error = std::nullopt;
  std::optional<OtosStatus> otosStatus = std::nullopt;
};

struct LinkStatus {
  // TX setup and recent peer activity are independent.
  bool txAvailable = false;
  bool recentPingAck = false;
  std::uint32_t acknowledgments = 0;
  std::uint32_t failures = 0;
  std::optional<std::uint32_t> lastRoundTripMs;
  OtosSyncState otosSync = OtosSyncState::Tracking;
  std::optional<OtosMeasurement> otosPose;
};

/// Start USB RX and TX. A failed TX setup can be retried without restarting RX.
/// Returns whether the command transmitter is ready.
bool start();

/// Queue a command without waiting for USB or an acknowledgment.
/// Returns a nonzero ID on acceptance, or zero if the command could not be queued.
RequestId sendCommand(Command command);
inline RequestId ping() { return sendCommand(Command::Ping); }

using CheckpointId = std::uint32_t;
using StationaryCheck = bool (*)();

/// Open a short-lived checkpoint in official autonomous. The check runs at submission and from
/// the service tasks and must be fast and safe to call concurrently. Keep the
/// robot stationary through completion or through recovery after an unknown result.
CheckpointId beginStationaryCheckpoint(StationaryCheck stationary);
bool endStationaryCheckpoint(CheckpointId checkpoint);

/// With no checkpoint, mutations are permitted only while disabled.
CommandSubmission resetTracking(CheckpointId checkpoint = 0);
CommandSubmission setPose(const OtosMeasurement& pose, CheckpointId checkpoint = 0);
CommandSubmission getStatus();

/// Cooperatively poll until complete. At the deadline, withdraw unsent work;
/// a dispatched mutation can have an unknown outcome.
CommandResult waitForCommand(RequestId id, std::uint32_t timeoutMs);

/// Poll by ID without waiting for the peer. The eight most recent completions
/// remain available; invalid, unissued, and evicted IDs return Unknown.
CommandResult commandResult(RequestId id);

/// Link diagnostics, OTOS synchronization, and fresh raw pose in one snapshot.
/// recentPingAck is true for 1.5 seconds after a matched PING reply.
LinkStatus linkStatus();

/// Latest raw OTOS pose received within the last 300 ms in a usable frame.
/// X is forward and Y is right in inches. Heading is clockwise in degrees.
std::optional<OtosMeasurement> latestOtosPose();
OtosSyncState otosSyncState();

/// Keep unresolved OTOS frames quarantined at official autonomous entry.
/// Returns false while a standalone debug routine owns the drivetrain.
bool prepareForAutonomous();
bool beginAutonomousTest();
void endAutonomousTest();

using OtosHandler = void (*)(void* context, const std::optional<OtosMeasurement>& pose,
                             bool newFrame);
/// A missing pose invalidates the consumer's sample. newFrame marks the first
/// sample after a successful mutation. The callback must return promptly and
/// must not call back into the coprocessor service. Its context must outlive it.
void setOtosHandler(OtosHandler handler, void* context);

}  // namespace aon::coprocessor
