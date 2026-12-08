#include "aon/coprocessor/protocol.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace aon::coprocessor {
namespace {

constexpr auto kMaxId = std::numeric_limits<RequestId>::max();
constexpr std::uint64_t kResponseTimeoutMs = 250;
constexpr std::uint64_t kRecentPingAckMs = 1500;
constexpr double kMaxInches = 393.700;
constexpr double kMaxHeading = 180.0;
constexpr double kOriginToleranceInches = 0.25;
constexpr double kOriginToleranceDegrees = 2.0;

constexpr const char* kErrors[] = {
    "INVALID_ARGUMENTS", "OTOS_UNAVAILABLE", "OTOS_UNHEALTHY", "UNSUPPORTED",
    "BUSY", "DUPLICATE_REQUEST", "HARDWARE_FAILURE"};
constexpr const char* kHealth[] = {
    "UNKNOWN", "HEALTHY", "WARNING", "FATAL", "I2C_FAILURE", "REFERENCE_LOST",
    "INVALID_MEASUREMENT"};
constexpr const char* kCalibration[] = {"NOT_STARTED", "IN_PROGRESS", "COMPLETE", "FAILED"};
constexpr const char* kStreaming[] = {"STOPPED", "WAITING", "ACTIVE", "PAUSED", "HALTED"};

std::string_view commandName(Command command) {
  switch (command) {
    case Command::Ping: return "PING";
    case Command::ResetTracking: return "RESET_TRACKING";
    case Command::SetPose: return "SET_POSE";
    case Command::GetStatus: return "GET_STATUS";
  }
  return {};
}

bool parseOtos(const char* cursor, OtosMeasurement& result) {
  char* end = nullptr;
  const double xInches = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(xInches)) return false;
  cursor = end + 1;
  const double yInches = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(yInches)) return false;
  cursor = end + 1;
  const double headingDegrees = std::strtod(cursor, &end);
  if (end == cursor || *end != '\0' || !std::isfinite(headingDegrees)) return false;
  result = {xInches, yInches, headingDegrees};
  return true;
}

template <typename Enum, std::size_t Size>
std::optional<Enum> parseEnum(std::string_view field, const char* const (&names)[Size]) {
  for (std::size_t i = 0; i < Size; ++i) {
    if (field == names[i]) return static_cast<Enum>(i);
  }
  return std::nullopt;
}

std::string_view takeField(std::string_view& fields) {
  const auto comma = fields.find(',');
  const auto field = fields.substr(0, comma);
  fields.remove_prefix(comma == std::string_view::npos ? fields.size() : comma + 1);
  return field;
}

std::optional<bool> parseFlag(std::string_view field) {
  if (field == "0") return false;
  if (field == "1") return true;
  return std::nullopt;
}

std::optional<OtosStatus> parseStatus(std::string_view fields) {
  const auto available = parseFlag(takeField(fields));
  const auto health = parseEnum<OtosHealth>(takeField(fields), kHealth);
  const auto initialized = parseFlag(takeField(fields));
  const auto calibration = parseEnum<OtosCalibration>(takeField(fields), kCalibration);
  const auto streaming = parseEnum<OtosStreaming>(takeField(fields), kStreaming);
  const auto supported = parseFlag(fields);
  if (!available || !health || !initialized || !calibration || !streaming || !supported) {
    return std::nullopt;
  }
  return OtosStatus{*available, *health, *initialized, *calibration, *streaming, *supported};
}

bool parseAck(std::string_view fields, Packet& packet) {
  const auto idField = takeField(fields);
  if (idField.empty()) return false;
  RequestId id = 0;
  const auto end = idField.data() + idField.size();
  const auto result = std::from_chars(idField.data(), end, id);
  if (result.ec != std::errc{} || result.ptr != end || id == 0) return false;

  constexpr std::string_view kStatusPrefix = "OK,OTOS,";
  constexpr std::string_view kErrorPrefix = "ERR,";
  std::optional<OtosStatus> status;
  std::optional<CommandError> error;
  if (fields.substr(0, kStatusPrefix.size()) == kStatusPrefix) {
    status = parseStatus(fields.substr(kStatusPrefix.size()));
    if (!status) return false;
  } else if (fields.substr(0, kErrorPrefix.size()) == kErrorPrefix) {
    error = parseEnum<CommandError>(fields.substr(kErrorPrefix.size()), kErrors);
    if (!error) return false;
  } else if (fields != "OK") {
    return false;
  }
  packet = {Packet::Type::Acknowledgment, id, error, status, {}};
  return true;
}

}  // namespace

const char* name(CommandError value) { return kErrors[static_cast<std::size_t>(value)]; }
const char* name(OtosHealth value) { return kHealth[static_cast<std::size_t>(value)]; }
const char* name(OtosCalibration value) { return kCalibration[static_cast<std::size_t>(value)]; }
const char* name(OtosStreaming value) { return kStreaming[static_cast<std::size_t>(value)]; }

const char* name(const CommandResult& result) {
  if (result.error) return name(*result.error);
  switch (result.outcome) {
    case CommandOutcome::Unknown: return "RESULT UNAVAILABLE";
    case CommandOutcome::Pending: return result.roundTripMs ? "ACK OK / VERIFYING POSE" : "WAITING FOR ACK";
    case CommandOutcome::Acknowledged: return "ACK OK";
    case CommandOutcome::TimedOut: return result.roundTripMs ? "POSE TIMEOUT" : "ACK TIMEOUT";
    case CommandOutcome::TimedOutBeforeDispatch: return "EXPIRED BEFORE SEND";
    case CommandOutcome::WriteFailed: return "USB WRITE FAILED";
    case CommandOutcome::Disconnected: return "DISCONNECTED";
    case CommandOutcome::Rejected: return "REJECTED";
    case CommandOutcome::HardwareFailure: return "HARDWARE_FAILURE";
    case CommandOutcome::Busy: return "BUSY";
    case CommandOutcome::InvalidArguments: return "INVALID_ARGUMENTS";
    case CommandOutcome::AutonomousActive: return "AUTONOMOUS ACTIVE";
    case CommandOutcome::PoseAdopted: return "POSE SYNCED";
    case CommandOutcome::CheckpointEnded: return "CHECKPOINT ENDED";
    case CommandOutcome::PoseMismatch: return "POSE MISMATCH";
  }
  return "RESULT UNAVAILABLE";
}

bool PacketReader::feed(char byte, Packet& packet) {
  if (byte == '\n') return finishLine(packet);
  if (discardLine) return false;
  if (sawCarriageReturn) {
    discardLine = true;
  } else if (byte == '\r') {
    sawCarriageReturn = true;
  } else if (byte < ' ' || byte > '~' || length == sizeof(line) - 1) {
    discardLine = true;
  } else {
    line[length++] = byte;
  }
  return false;
}

bool PacketReader::finishLine(Packet& packet) {
  const auto lineLength = length;
  const bool valid = !discardLine && lineLength >= 2 && line[1] == ',';
  length = 0;
  discardLine = false;
  sawCarriageReturn = false;
  if (!valid) return false;

  line[lineLength] = '\0';
  if (line[0] == 'A') return parseAck({line + 2, lineLength - 2}, packet);
  OtosMeasurement pose;
  if (line[0] != 'O' || !parseOtos(line + 2, pose)) return false;
  packet = {Packet::Type::Otos, 0, {}, {}, pose};
  return true;
}

bool validSetPose(const OtosMeasurement& pose) {
  return pose.xInches >= -kMaxInches && pose.xInches < kMaxInches &&
         pose.yInches >= -kMaxInches && pose.yInches < kMaxInches &&
         pose.headingDegrees >= -kMaxHeading && pose.headingDegrees <= kMaxHeading;
}

bool changesCoordinates(Command command) {
  return command == Command::ResetTracking || command == Command::SetPose;
}

CommandFrame encodeCommand(Command command, RequestId id, std::optional<OtosMeasurement> pose) {
  CommandFrame frame;
  constexpr std::size_t kDelimiters = 3;  // 'C' and two commas
  const auto name = commandName(command);
  if (id == 0 || name.empty() || name.size() + kDelimiters >= frame.bytes.size() - 1) {
    return {};
  }
  if ((command == Command::SetPose) != pose.has_value() || (pose && !validSetPose(*pose))) {
    return {};
  }

  char* cursor = frame.bytes.data();
  *cursor++ = 'C';
  *cursor++ = ',';
  cursor = std::copy(name.begin(), name.end(), cursor);
  *cursor++ = ',';
  char* end = frame.bytes.data() + frame.bytes.size() - 1;
  const auto result = std::to_chars(cursor, end, id);
  if (result.ec != std::errc{}) return {};
  cursor = result.ptr;
  if (pose) {
    // Six decimal places fit the envelope and exceed the sensor's resolution.
    // Keep rounding inside the exclusive positive X/Y bound.
    const double heading = pose->headingDegrees <= -179.9999995 ? kMaxHeading :
                                                                 pose->headingDegrees;
    const double values[] = {std::min(pose->xInches, kMaxInches - 0.000001),
                             std::min(pose->yInches, kMaxInches - 0.000001), heading};
    for (double value : values) {
      if (cursor == end) return {};
      *cursor++ = ',';
      const auto field = std::to_chars(cursor, end, value, std::chars_format::fixed, 6);
      if (field.ec != std::errc{}) return {};
      cursor = field.ptr;
    }
  }
  *cursor++ = '\n';
  frame.length = cursor - frame.bytes.data();
  return frame;
}

RequestId CommandRequests::queue(Command command, std::uint64_t nowMs,
                                 std::optional<OtosMeasurement> pose) {
  expire(nowMs);
  // A timed-out write may still be blocked in PROS. Keep new requests out of
  // the queue until that write returns.
  if (pending || writingId != 0 || lastId == kMaxId) return 0;
  const bool mutation = changesCoordinates(command);
  if (mutation && otosSync == OtosSyncState::AwaitingPose) return 0;

  const RequestId id = lastId + 1;
  const CommandFrame frame = encodeCommand(command, id, pose);
  if (frame.length == 0) return 0;

  lastId = id;
  pending = PendingRequest{{id, frame, mutation}, command, nowMs, std::nullopt,
                           pose.value_or(OtosMeasurement{}), std::nullopt};
  return id;
}

std::optional<Transmission> CommandRequests::beginTransmission(std::uint64_t nowMs,
                                                               bool autonomousActive,
                                                               RequestId authorizedAutonRequest) {
  expire(nowMs);
  if (!pending || pending->sentMs) return std::nullopt;
  const bool mutation = changesCoordinates(pending->command);
  if (autonomousActive && mutation && pending->transmission.id != authorizedAutonRequest) {
    complete({CommandOutcome::AutonomousActive});
    return std::nullopt;
  }

  pending->sentMs = nowMs;
  writingId = pending->transmission.id;
  if (mutation) {
    previousSync = otosSync;
    otosSync = OtosSyncState::AwaitingAcknowledgment;
  }
  return pending->transmission;
}

void CommandRequests::finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0 || writingId != id) return;

  writingId = 0;
  if (written == WriteResult::Written && pending && pending->transmission.id == id) {
    pending->writeSucceeded = true;
  }
  if (written == WriteResult::Disconnected) {
    disconnected(nowMs);
  } else if (written == WriteResult::Failed && pending && pending->transmission.id == id) {
    complete({CommandOutcome::WriteFailed});
  }
}

void CommandRequests::acknowledge(const Packet& packet, std::uint64_t nowMs) {
  expire(nowMs);
  if (packet.type != Packet::Type::Acknowledgment || !pending || !pending->sentMs || pending->ackMs ||
      pending->transmission.id != packet.acknowledgmentId) return;
  const Command command = pending->command;
  if ((command == Command::Ping && packet.error) ||
      (!packet.error && (command == Command::GetStatus) != packet.otosStatus.has_value())) return;

  if (changesCoordinates(command) && !packet.error) {
    pending->ackMs = nowMs;
    otosSync = OtosSyncState::AwaitingPose;
    return;
  }

  const auto roundTripMs = static_cast<std::uint32_t>(nowMs - *pending->sentMs);
  if (command == Command::Ping) lastAckMs = nowMs;
  auto outcome = CommandOutcome::Acknowledged;
  if (packet.error) {
    outcome = *packet.error == CommandError::HardwareFailure ? CommandOutcome::HardwareFailure :
                                                               CommandOutcome::Rejected;
  }
  complete({outcome, roundTripMs, packet.error, packet.otosStatus});
}

void CommandRequests::disconnected(std::uint64_t nowMs) {
  expire(nowMs);
  lastAckMs.reset();
  if (pending) complete({CommandOutcome::Disconnected, mutationRoundTripMs()});
}

CommandResult CommandRequests::result(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0) return {};
  if (pending && pending->transmission.id == id) {
    return {CommandOutcome::Pending, mutationRoundTripMs()};
  }
  for (const auto& entry : completed) {
    if (entry.id == id) return entry.result;
  }
  return {};
}

LinkStatus CommandRequests::status(std::uint64_t nowMs) {
  expire(nowMs);
  LinkStatus snapshot = link;
  snapshot.recentPingAck = lastAckMs && nowMs - *lastAckMs < kRecentPingAckMs;
  snapshot.otosSync = otosSync;
  return snapshot;
}

void CommandRequests::expire(std::uint64_t nowMs) {
  if (!pending) return;
  const auto started = pending->ackMs.value_or(pending->queuedMs);
  const auto timeout = pending->ackMs ? kOtosPoseTimeoutMs : kResponseTimeoutMs;
  if (nowMs - started >= timeout) {
    complete({CommandOutcome::TimedOut, mutationRoundTripMs()});
  }
}

std::optional<std::uint32_t> CommandRequests::mutationRoundTripMs() const {
  if (!pending->ackMs) return std::nullopt;
  return static_cast<std::uint32_t>(*pending->ackMs - *pending->sentMs);
}

void CommandRequests::cancel(RequestId id, CommandOutcome outcome, std::uint64_t nowMs) {
  expire(nowMs);
  if (pending && id == pending->transmission.id) complete({outcome, mutationRoundTripMs()});
}

OtosSyncState CommandRequests::syncState(std::uint64_t nowMs) {
  expire(nowMs);
  return otosSync;
}

PoseDisposition CommandRequests::receivePose(const OtosMeasurement& pose, std::uint64_t nowMs,
                                             std::optional<OtosMeasurement>& newOrigin) {
  newOrigin.reset();
  switch (syncState(nowMs)) {
    case OtosSyncState::Tracking: return PoseDisposition::Sample;
    case OtosSyncState::AwaitingAcknowledgment:
    case OtosSyncState::Uncertain: return PoseDisposition::Discard;
    case OtosSyncState::AwaitingPose: {
      const auto& target = pending->target;
      if (std::hypot(pose.xInches - target.xInches, pose.yInches - target.yInches) > kOriginToleranceInches ||
          std::abs(std::remainder(pose.headingDegrees - target.headingDegrees, 360.0)) > kOriginToleranceDegrees) {
        complete({CommandOutcome::PoseMismatch, mutationRoundTripMs()});
        return PoseDisposition::Discard;
      }
      newOrigin = target;
      return PoseDisposition::NewFrame;
    }
  }
  return PoseDisposition::Discard;
}

void CommandRequests::poseAdopted() {
  if (otosSync == OtosSyncState::AwaitingPose) {
    complete({CommandOutcome::PoseAdopted, mutationRoundTripMs()});
  }
}

bool CommandRequests::prepareForAutonomous(std::uint64_t nowMs) {
  expire(nowMs);
  if (pending && changesCoordinates(pending->command)) {
    if (pending->sentMs) return false;
    complete({CommandOutcome::AutonomousActive});
  }
  return true;
}

void CommandRequests::complete(CommandResult result) {
  if (!pending->sentMs && result.outcome == CommandOutcome::TimedOut) {
    result.outcome = CommandOutcome::TimedOutBeforeDispatch;
  }
  if (pending->sentMs && pending->transmission.changesOtosFrame) {
    if (result.outcome == CommandOutcome::PoseAdopted) {
      otosSync = OtosSyncState::Tracking;
    } else if (result.outcome == CommandOutcome::Rejected && result.error != CommandError::DuplicateRequest) {
      otosSync = previousSync;
    } else {
      // The sensor might have changed frames before the reply or write failed.
      otosSync = OtosSyncState::Uncertain;
    }
  }
  if (result.roundTripMs) result.stage = CommandStage::MatchedAck;
  else if (pending->writeSucceeded) result.stage = CommandStage::Written;
  else if (pending->sentMs) result.stage = CommandStage::Writing;
  else result.stage = CommandStage::Queued;
  completed[nextCompletion] = {pending->transmission.id, result};
  nextCompletion = (nextCompletion + 1) % completed.size();
  pending.reset();

  if (result.roundTripMs) {
    ++link.acknowledgments;
    link.lastRoundTripMs = result.roundTripMs;
  }
  if (result.outcome != CommandOutcome::Acknowledged && result.outcome != CommandOutcome::PoseAdopted) ++link.failures;
}

}  // namespace aon::coprocessor
