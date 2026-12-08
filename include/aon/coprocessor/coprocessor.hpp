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
  Rejected, HardwareFailure, Busy, InvalidArguments, AutonomousActive,
  PoseAdopted, CheckpointEnded, PoseMismatch,
  TimedOutBeforeDispatch,
};

enum class CommandError {
  InvalidArguments, OtosUnavailable, OtosUnhealthy, Unsupported, Busy,
  DuplicateRequest, HardwareFailure,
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

enum class CommandStage { Admission, Queued, Writing, Written, MatchedAck };

struct CommandResult {
  CommandOutcome outcome = CommandOutcome::Unknown;
  std::optional<std::uint32_t> roundTripMs = std::nullopt;
  std::optional<CommandError> error = std::nullopt;
  std::optional<OtosStatus> otosStatus = std::nullopt;
  // Furthest confirmed stage when this request completed.
  CommandStage stage = CommandStage::Admission;
};

const char* name(const CommandResult& result);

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

/// Queue an OTOS command, then poll commandResult with the accepted ID.
/// Keep the robot stationary for mutations, which require an odometry consumer
/// and are interlocked with autonomous. SET_POSE uses inches forward/right and
/// clockwise degrees.
CommandSubmission resetTracking();
CommandSubmission setPose(const OtosMeasurement& pose);
CommandSubmission getStatus();

using StationaryCheck = bool (*)();

/// Call from the active competition or GUI autonomous routine after stopping
/// at a verified reference. The predicate must be fast and safe to call from
/// USB tasks, and must not call back into the command service. Keep the robot
/// stopped until the call returns. timeoutMs caps admission, dispatch, and pose
/// adoption. TimedOutBeforeDispatch confirms no write was attempted. Only
/// PoseAdopted confirms the new pose.
CommandResult resetTrackingAtCheckpoint(StationaryCheck stillAtCheckpoint, std::uint32_t timeoutMs);
CommandResult setPoseAtCheckpoint(const OtosMeasurement& pose, StationaryCheck stillAtCheckpoint,
                                  std::uint32_t timeoutMs);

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

/// Cancel unsent OTOS work and wait for an in-flight mutation's reply deadline
/// before motion starts. Quarantine any unfinished frame change so autonomous
/// can use its fallback odometry. Returns false if a debug auton is already running.
bool prepareForAutonomous();
void endAutonomous();
bool beginAutonomousTest();
void endAutonomousTest();

using OtosHandler = void (*)(void* context, const std::optional<OtosMeasurement>& pose,
                             const std::optional<OtosMeasurement>& newOrigin);
/// A missing pose invalidates the sample. A new origin accompanies the first
/// accepted post-mutation sample. The callback must apply it before returning,
/// return promptly, and must not reenter the service. Its context must outlive it.
void setOtosHandler(OtosHandler handler, void* context);

}  // namespace aon::coprocessor
