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

constexpr const char* kErrors[] = {
    "INVALID_ARGUMENTS", "OTOS_UNAVAILABLE", "OTOS_UNHEALTHY", "UNSUPPORTED",
    "BUSY", "DUPLICATE_REQUEST", "HARDWARE_FAILURE", "RESET_DISABLED"};
constexpr const char* kHealth[] = {
    "UNKNOWN", "HEALTHY", "WARNING", "FATAL", "I2C_FAILURE", "REFERENCE_LOST",
    "INVALID_MEASUREMENT"};
constexpr const char* kCalibration[] = {"NOT_STARTED", "IN_PROGRESS", "COMPLETE", "FAILED"};
constexpr const char* kStreaming[] = {"STOPPED", "WAITING", "ACTIVE", "PAUSED", "HALTED"};

std::string_view commandName(Command command) {
  switch (command) {
    case Command::Ping: return "PING";
    case Command::ResetTracking: return "RESET_TRACKING";
    case Command::GetStatus: return "GET_STATUS";
  }
  return {};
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

template <typename Integer>
bool parseId(std::string_view field, Integer& value) {
  if (field.empty()) return false;
  const auto end = field.data() + field.size();
  const auto parsed = std::from_chars(field.data(), end, value);
  return parsed.ec == std::errc{} && parsed.ptr == end && value != 0;
}

std::optional<FrameStamp> parseFrame(std::string_view fields) {
  FrameStamp frame{};
  if (!parseId(takeField(fields), frame.session) || !parseId(fields, frame.generation)) {
    return std::nullopt;
  }
  return frame;
}

bool parseOtos(const char* cursor, Packet& packet) {
  char* end = nullptr;
  const double x = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(x)) return false;
  cursor = end + 1;
  const double y = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(y)) return false;
  cursor = end + 1;
  const double heading = std::strtod(cursor, &end);
  if (end == cursor || !std::isfinite(heading)) return false;
  std::optional<FrameStamp> frame;
  if (*end == ',') {
    frame = parseFrame(end + 1);
    if (!frame) return false;
  } else if (*end != '\0') {
    return false;
  }
  packet = {Packet::Type::Otos, 0, {}, {}, {x, y, heading}, frame};
  return true;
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
  RequestId id = 0;
  if (!parseId(takeField(fields), id)) return false;

  constexpr std::string_view kStatusPrefix = "OK,OTOS,";
  constexpr std::string_view kResetPrefix = "OK,ZERO,";
  constexpr std::string_view kErrorPrefix = "ERR,";
  std::optional<OtosStatus> status;
  std::optional<CommandError> error;
  std::optional<FrameStamp> frame;
  if (fields.substr(0, kStatusPrefix.size()) == kStatusPrefix) {
    status = parseStatus(fields.substr(kStatusPrefix.size()));
    if (!status) return false;
  } else if (fields.substr(0, kResetPrefix.size()) == kResetPrefix) {
    frame = parseFrame(fields.substr(kResetPrefix.size()));
    if (!frame) return false;
  } else if (fields.substr(0, kErrorPrefix.size()) == kErrorPrefix) {
    error = parseEnum<CommandError>(fields.substr(kErrorPrefix.size()), kErrors);
    if (!error) return false;
  } else if (fields != "OK") {
    return false;
  }
  packet = {Packet::Type::Acknowledgment, id, error, status, {}, frame};
  return true;
}

}  // namespace

const char* name(CommandError value) { return kErrors[static_cast<std::size_t>(value)]; }
const char* name(OtosHealth value) { return kHealth[static_cast<std::size_t>(value)]; }
const char* name(OtosCalibration value) { return kCalibration[static_cast<std::size_t>(value)]; }
const char* name(OtosStreaming value) { return kStreaming[static_cast<std::size_t>(value)]; }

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
  return line[0] == 'O' && parseOtos(line + 2, packet);
}

CommandOutcome resetDenial(ResetPermission permission) {
  return permission == ResetPermission::RobotEnabled ? CommandOutcome::RobotEnabled :
                                                       CommandOutcome::ResetDisabled;
}

CommandFrame encodeCommand(Command command, RequestId id, std::optional<FrameStamp> stamp) {
  CommandFrame frame;
  constexpr std::size_t kDelimiters = 3;  // 'C' and two commas
  const auto name = commandName(command);
  if (id == 0 || name.empty() || name.size() + kDelimiters >= frame.bytes.size() - 1) {
    return {};
  }
  if ((command == Command::ResetTracking) != stamp.has_value() ||
      (stamp && (stamp->session == 0 || stamp->generation == 0))) return {};
  char* cursor = frame.bytes.data();
  *cursor++ = 'C';
  *cursor++ = ',';
  cursor = std::copy(name.begin(), name.end(), cursor);
  *cursor++ = ',';
  char* end = frame.bytes.data() + frame.bytes.size() - 1;
  const auto result = std::to_chars(cursor, end, id);
  if (result.ec != std::errc{}) return {};
  cursor = result.ptr;
  if (stamp) {
    for (const std::uint64_t field : {stamp->session, std::uint64_t{stamp->generation}}) {
      if (cursor == end) return {};
      *cursor++ = ',';
      const auto formatted = std::to_chars(cursor, end, field);
      if (formatted.ec != std::errc{}) return {};
      cursor = formatted.ptr;
    }
  }
  *cursor++ = '\n';
  frame.length = cursor - frame.bytes.data();
  return frame;
}

RequestId CommandRequests::queue(Command command, std::uint64_t nowMs,
                                 ResetPermission resetPermission) {
  expire(nowMs);
  // A timed-out write may still be blocked in PROS. Keep new requests out of
  // the queue until that write returns.
  if (pending || writingId != 0 || lastId == kMaxId) return 0;
  const bool reset = command == Command::ResetTracking;
  if (reset && (resetPermission != ResetPermission::Allowed || !trackingFrame ||
                otosSync == OtosSyncState::AwaitingPose)) return 0;

  const RequestId id = lastId + 1;
  const CommandFrame frame = encodeCommand(command, id, reset ? trackingFrame : std::nullopt);
  if (frame.length == 0) return 0;

  lastId = id;
  pending = PendingRequest{{id, frame}, command, nowMs, std::nullopt};
  if (reset) {
    previousSync = otosSync;
    otosSync = OtosSyncState::AwaitingAcknowledgment;
    resetFrame.reset();
  }
  return id;
}

std::optional<Transmission> CommandRequests::beginTransmission(std::uint64_t nowMs,
                                                               ResetPermission resetPermission) {
  expire(nowMs);
  if (!pending || pending->sentMs) return std::nullopt;
  if (pending->command == Command::ResetTracking && resetPermission != ResetPermission::Allowed) {
    complete({resetDenial(resetPermission)});
    return std::nullopt;
  }

  pending->sentMs = nowMs;
  writingId = pending->transmission.id;
  return pending->transmission;
}

void CommandRequests::finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0 || writingId != id) return;

  writingId = 0;
  if (written == WriteResult::Disconnected) {
    disconnected(nowMs);
  } else if (written == WriteResult::Failed && pending && pending->transmission.id == id) {
    complete({pending->command == Command::ResetTracking ? CommandOutcome::UnknownOutcome :
                                                         CommandOutcome::WriteFailed});
  }
}

void CommandRequests::acknowledge(const Packet& packet, std::uint64_t nowMs) {
  expire(nowMs);
  if (packet.type != Packet::Type::Acknowledgment || !pending || !pending->sentMs ||
      pending->transmission.id != packet.acknowledgmentId) return;
  const Command command = pending->command;
  if ((command == Command::Ping && packet.error) ||
      (!packet.error && (command == Command::GetStatus) != packet.otosStatus.has_value())) return;
  if (!packet.error) {
    if (command == Command::ResetTracking) {
      if (!packet.frame || !trackingFrame || packet.frame->session != trackingFrame->session ||
          packet.frame->generation <= trackingFrame->generation ||
          packet.frame->generation - trackingFrame->generation != 1) return;
      if (otosSync == OtosSyncState::AwaitingAcknowledgment) {
        resetFrame = packet.frame;
        mutationAckMs = nowMs;
      }
    } else if (packet.frame) {
      return;
    }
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
  if (pending) {
    const bool resetSent = pending->command == Command::ResetTracking && pending->sentMs;
    complete({resetSent ? CommandOutcome::UnknownOutcome : CommandOutcome::Disconnected});
  }
  if (otosSync == OtosSyncState::AwaitingPose) otosSync = OtosSyncState::Uncertain;
}

CommandResult CommandRequests::result(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0) return {};
  if (pending && pending->transmission.id == id) {
    return {CommandOutcome::Pending};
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
  if (pending && nowMs - pending->queuedMs >= kResponseTimeoutMs) {
    const bool resetSent = pending->command == Command::ResetTracking && pending->sentMs;
    complete({resetSent ? CommandOutcome::UnknownOutcome : CommandOutcome::TimedOut});
  }
  if (otosSync == OtosSyncState::AwaitingPose && nowMs - mutationAckMs > kOtosPoseTimeoutMs) {
    otosSync = OtosSyncState::Uncertain;
  }
}

OtosSyncState CommandRequests::syncState(std::uint64_t nowMs) {
  expire(nowMs);
  return otosSync;
}

PoseDisposition CommandRequests::receivePose(const Packet& packet, std::uint64_t nowMs) {
  switch (syncState(nowMs)) {
    case OtosSyncState::Tracking:
      if (trackingFrame && !packet.frame) return PoseDisposition::Discard;
      if ((trackingFrame && trackingFrame != packet.frame) || (legacyPoseSeen && packet.frame)) {
        otosSync = OtosSyncState::Uncertain;
        return PoseDisposition::Invalidate;
      }
      trackingFrame = packet.frame;
      legacyPoseSeen = !packet.frame;
      return PoseDisposition::Sample;
    case OtosSyncState::AwaitingAcknowledgment:
    case OtosSyncState::Uncertain: return PoseDisposition::Discard;
    case OtosSyncState::AwaitingPose:
      if (!packet.frame) return PoseDisposition::Discard;
      if (packet.frame->session != resetFrame->session ||
          packet.frame->generation > resetFrame->generation) {
        otosSync = OtosSyncState::Uncertain;
        return PoseDisposition::Invalidate;
      }
      if (packet.frame != resetFrame) return PoseDisposition::Discard;
      if (std::hypot(packet.otos.xInches, packet.otos.yInches) > 0.25 ||
          std::abs(packet.otos.headingDegrees) > 2.0) {
        otosSync = OtosSyncState::Uncertain;
        return PoseDisposition::Invalidate;
      }
      trackingFrame = resetFrame;
      otosSync = OtosSyncState::Tracking;
      return PoseDisposition::NewFrame;
  }
  return PoseDisposition::Discard;
}

void CommandRequests::robotEnabled(std::uint64_t nowMs) {
  expire(nowMs);
  if (pending && pending->command == Command::ResetTracking && !pending->sentMs) {
    complete({CommandOutcome::RobotEnabled});
  }
  // An acknowledged change is finished on the Pi. Keep its new frame out of
  // odometry if the first sample hasn't arrived before motion starts.
  if (otosSync != OtosSyncState::Tracking) otosSync = OtosSyncState::Uncertain;
}

void CommandRequests::complete(CommandResult result) {
  if (pending->command == Command::ResetTracking && otosSync == OtosSyncState::AwaitingAcknowledgment) {
    if (result.outcome == CommandOutcome::Acknowledged) {
      otosSync = OtosSyncState::AwaitingPose;
    } else if (!pending->sentMs || (result.outcome == CommandOutcome::Rejected &&
                                   result.error != CommandError::DuplicateRequest)) {
      otosSync = previousSync;
    } else {
      // The sensor might have changed frames before the reply or write failed.
      otosSync = OtosSyncState::Uncertain;
    }
  }
  completed[nextCompletion] = {pending->transmission.id, result};
  nextCompletion = (nextCompletion + 1) % completed.size();
  pending.reset();

  if (result.roundTripMs) {
    ++link.acknowledgments;
    link.lastRoundTripMs = result.roundTripMs;
  }
  if (result.outcome != CommandOutcome::Acknowledged) ++link.failures;
}

}  // namespace aon::coprocessor
