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
  Rejected, HardwareFailure, Busy, InvalidArguments, ModeNotAllowed,
  PoseAdopted, PoseMismatch, TimedOutBeforeDispatch,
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

struct CommandResult {
  CommandOutcome outcome = CommandOutcome::Unknown;
  std::optional<std::uint32_t> roundTripMs = std::nullopt;
  std::optional<CommandError> error = std::nullopt;
  std::optional<OtosStatus> otosStatus = std::nullopt;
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

/// Queue a bench pose command while disabled, then poll commandResult with its ID.
/// SET_POSE uses inches forward/right and clockwise degrees.
bool manualPoseCommandsAllowed();
CommandSubmission resetTracking();
CommandSubmission setPose(const OtosMeasurement& pose);
/// Read OTOS status in any competition mode.
CommandSubmission getStatus();

/// Poll by ID without waiting for the peer. The eight most recent completions
/// remain available; invalid, unissued, and evicted IDs return Unknown.
CommandResult commandResult(RequestId id);

/// Link diagnostics, OTOS synchronization, and fresh raw pose in one snapshot.
/// recentPingAck is true for 1.5 seconds after a matched PING reply.
LinkStatus linkStatus();

enum class TfLunaSensor : std::uint8_t { One = 1, Two = 2 };
enum class TfLunaState { NotSeen, FreshValid, FreshInvalid, Stale };

struct TfLunaReading {
  TfLunaState state = TfLunaState::NotSeen;
  // Latest distance in whole centimeters, or zero if the sample was invalid or
  // never received. Use it only in FreshValid state.
  std::uint16_t distanceCm = 0;
  // Time since the Brain received the last accepted frame. Zero for NotSeen.
  std::uint64_t ageMs = 0;
};

/// Read one sensor's latest sample without waiting for USB or another task.
TfLunaReading tfLunaReading(TfLunaSensor sensor);

using OtosHandler = void (*)(void* context, const std::optional<OtosMeasurement>& pose,
                             const std::optional<OtosMeasurement>& newOrigin);
/// A missing pose invalidates the sample. A new origin accompanies the first
/// accepted post-mutation sample. The callback must apply it before returning,
/// return promptly, and must not reenter the service. Its context must outlive it.
void setOtosHandler(OtosHandler handler, void* context);

}  // namespace aon::coprocessor

namespace aon {

class Otos {
 public:
  /// Reset the physical OTOS during competition autonomous at a reference chosen
  /// by the routine. Waits up to 500 ms for PoseAdopted and sends at most once.
  [[nodiscard]] coprocessor::CommandResult reset() const;
};

}  // namespace aon

inline constexpr aon::Otos otos;
