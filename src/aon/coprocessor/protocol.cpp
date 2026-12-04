#include "aon/coprocessor/protocol.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <limits>

namespace aon::coprocessor {
namespace {

constexpr auto kMaxId = std::numeric_limits<RequestId>::max();
constexpr std::uint64_t kResponseTimeoutMs = 250;
constexpr std::uint64_t kMutationTimeoutMs = 500;
constexpr std::uint64_t kRecentPingAckMs = 1500;

constexpr const char* kErrors[] = {
    "INVALID_ARGUMENTS", "OTOS_UNAVAILABLE", "OTOS_UNHEALTHY", "UNSUPPORTED",
    "BUSY", "DUPLICATE_REQUEST", "STALE_CHECKPOINT", "NOT_STATIONARY", "HARDWARE_FAILURE"};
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
  RequestId cause = 0;
  if (*end == ',') {
    const std::string_view tags(end + 1);
    const auto comma = tags.rfind(',');
    if (comma == std::string_view::npos) return false;
    frame = parseFrame(tags.substr(0, comma));
    const auto id = tags.substr(comma + 1);
    if (!frame || (id != "0" && !parseId(id, cause))) return false;
  } else if (*end != '\0') {
    return false;
  }
  packet = {Packet::Type::Otos, 0, {}, {}, {x, y, heading}, frame};
  packet.frameCause = cause;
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

  using Phase = Packet::Phase;
  packet = {};
  packet.type = Packet::Type::Acknowledgment;
  packet.acknowledgmentId = id;
  if (fields == "OK") return true;
  const auto result = takeField(fields);
  if (result == "OK") {
    const auto type = takeField(fields);
    if (type == "OTOS") {
      packet.otosStatus = parseStatus(fields);
      return packet.otosStatus.has_value();
    }
    if (type == "ARM") {
      packet.phase = Phase::Arm;
      if (!parseId(takeField(fields), packet.ticket)) return false;
    } else if (type == "FRAME") {
      packet.phase = Phase::Frame;
    } else {
      return false;
    }
    packet.frame = parseFrame(fields);
    return packet.frame.has_value();
  }
  if (result != "ERR") return false;
  if (fields.substr(0, 4) == "ARM,") {
    packet.phase = Phase::Arm;
    fields.remove_prefix(4);
  } else if (fields.substr(0, 6) == "FRAME,") {
    packet.phase = Phase::Frame;
    fields.remove_prefix(6);
    const auto id = takeField(fields);
    if (id != "0" && !parseId(id, packet.ticket)) return false;
  }
  packet.error = parseEnum<CommandError>(fields, kErrors);
  return packet.error.has_value();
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

namespace {

template <typename... Args>
CommandFrame formatFrame(const char* format, Args... args) {
  // Leave separate room for the snprintf terminator at the full wire limit.
  char buffer[66];
  const int count = std::snprintf(buffer, sizeof(buffer), format, args...);
  if (count <= 0 || count >= static_cast<int>(sizeof(buffer))) return {};
  CommandFrame frame;
  std::copy_n(buffer, count, frame.bytes.begin());
  frame.length = count;
  return frame;
}

std::array<char, 14> wireTicket(std::uint64_t ticket) {
  std::array<char, 14> value{};
  std::to_chars(value.data(), value.data() + value.size() - 1, ticket, 36);
  return value;
}

CommandFrame armFrame(RequestId id, CheckpointId checkpoint, const FrameStamp& frame) {
  return formatFrame("C,ARM,%lu,%c,%llu,%lu\n", static_cast<unsigned long>(id),
                     checkpoint ? 'A' : 'M', static_cast<unsigned long long>(frame.session),
                     static_cast<unsigned long>(frame.generation));
}

}  // namespace

bool isMutation(Command command) {
  return command == Command::ResetTracking || command == Command::SetPose;
}

bool validTarget(const OtosMeasurement& pose) {
  const auto validPosition = [](double value) {
    return value >= -393.700 && value < 393.700 && std::round(value * 1000.0) < 393700;
  };
  return validPosition(pose.xInches) && validPosition(pose.yInches) &&
         pose.headingDegrees >= -180 && pose.headingDegrees <= 180;
}

CommandFrame encodeCommand(Command command, RequestId id, std::uint64_t ticket,
                           const OtosMeasurement& pose) {
  const auto name = commandName(command);
  if (id == 0 || name.empty() || isMutation(command) != (ticket != 0)) return {};
  const auto wireId = static_cast<unsigned long>(id);
  const auto token = wireTicket(ticket);
  if (command == Command::SetPose) {
    if (!validTarget(pose)) return {};
    return formatFrame("C,SET_POSE,%lu,%s,%.3f,%.3f,%.3f\n", wireId, token.data(),
                       pose.xInches, pose.yInches, pose.headingDegrees);
  }
  if (command == Command::ResetTracking) return formatFrame("C,RESET_TRACKING,%lu,%s\n", wireId, token.data());
  return formatFrame("C,%s,%lu\n", name.data(), wireId);
}

CommandSubmission CommandRequests::queue(Command command, std::uint64_t nowMs,
                                        CheckpointId checkpoint, const OtosMeasurement& pose) {
  expire(nowMs);
  if (pending || writingId || lastId == kMaxId) return {0, CommandOutcome::Busy};
  const bool mutation = isMutation(command);
  if (mutation && (otosSync != OtosSyncState::Tracking || !trackingFrame ||
                   nowMs - lastPoseMs > kOtosPoseTimeoutMs)) {
    return {0, CommandOutcome::FrameUnavailable};
  }
  if (command == Command::SetPose && !validTarget(pose)) return {0, CommandOutcome::InvalidArguments};
  pending = PendingRequest{++lastId, command, nowMs, mutation ? Stage::ArmQueued : Stage::Queued,
                           checkpoint, pose};
  return {lastId, CommandOutcome::Pending};
}

std::optional<CheckpointId> CommandRequests::mutationCheckpoint() const {
  if (pending && isMutation(pending->command)) return pending->checkpoint;
  return std::nullopt;
}

bool CommandRequests::commitStarted() const {
  return pending && (pending->stage == Stage::CommitSent || pending->stage == Stage::AwaitingPose);
}

std::optional<Transmission> CommandRequests::beginTransmission(std::uint64_t nowMs) {
  expire(nowMs);
  if (writingId) return std::nullopt;
  if (revoke) {
    const auto transmission = revoke;
    revoke.reset();
    return transmission;
  }
  if (!pending) return std::nullopt;

  CommandFrame frame;
  switch (pending->stage) {
    case Stage::Queued:
      frame = encodeCommand(pending->command, pending->id);
      pending->stage = Stage::Sent;
      break;
    case Stage::ArmQueued:
    case Stage::CommitQueued:
      if (!trackingFrame || otosSync != OtosSyncState::Tracking ||
          nowMs - lastPoseMs > kOtosPoseTimeoutMs) {
        interrupt(CommandOutcome::FrameUnavailable);
        return std::nullopt;
      }
      if (pending->stage == Stage::ArmQueued) {
        frame = armFrame(pending->id, pending->checkpoint, *trackingFrame);
        pending->stage = Stage::ArmSent;
      } else {
        frame = encodeCommand(pending->command, pending->id, pending->ticket, pending->target);
        pending->stage = Stage::CommitSent;
        otosSync = OtosSyncState::AwaitingAcknowledgment;
      }
      break;
    default:
      return std::nullopt;
  }
  pending->sentMs = nowMs;
  writingId = pending->id;
  return Transmission{writingId, frame};
}

void CommandRequests::finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs) {
  expire(nowMs);
  if (id && writingId == id) writingId = 0;
  if (written == WriteResult::Disconnected) {
    disconnected(nowMs);
  } else if (written == WriteResult::Failed && pending && pending->id == id &&
             pending->stage != Stage::CommitQueued && pending->stage != Stage::AwaitingPose) {
    interrupt(CommandOutcome::WriteFailed);
  }
}

void CommandRequests::acknowledge(const Packet& packet, std::uint64_t nowMs) {
  expire(nowMs);
  if (packet.type != Packet::Type::Acknowledgment || !pending ||
      pending->id != packet.acknowledgmentId) return;
  using Phase = Packet::Phase;
  const auto stage = pending->stage;
  if ((stage == Stage::ArmSent && packet.phase != Phase::Arm) ||
      (stage == Stage::CommitSent && packet.phase != Phase::Frame) ||
      (stage == Stage::Sent && packet.phase != Phase::None) ||
      (stage != Stage::ArmSent && stage != Stage::CommitSent && stage != Stage::Sent)) return;

  const auto roundTripMs = static_cast<std::uint32_t>(nowMs - pending->sentMs);
  if (packet.error) {
    if (pending->command == Command::Ping ||
        (stage == Stage::CommitSent && packet.ticket != pending->ticket)) return;
    const auto error = *packet.error;
    if (commitStarted() && (error == CommandError::DuplicateRequest ||
                            error == CommandError::HardwareFailure)) otosSync = OtosSyncState::Uncertain;
    const auto outcome = error == CommandError::HardwareFailure ? CommandOutcome::HardwareFailure :
                         commitStarted() && otosSync == OtosSyncState::Uncertain ? CommandOutcome::UnknownOutcome :
                                                               CommandOutcome::Rejected;
    complete({outcome, roundTripMs, error});
    return;
  }
  if (stage == Stage::ArmSent) {
    if (packet.frame != trackingFrame || packet.ticket == 0) return;
    pending->ticket = packet.ticket;
    pending->stage = Stage::CommitQueued;
    return;
  }
  if (stage == Stage::CommitSent) {
    if (!packet.frame || !trackingFrame || packet.frame->session != trackingFrame->session ||
        packet.frame->generation <= trackingFrame->generation ||
        packet.frame->generation - trackingFrame->generation != 1) return;
    pending->roundTripMs = roundTripMs;
    pending->stage = Stage::AwaitingPose;
    otosSync = OtosSyncState::AwaitingPose;
    return;
  }
  if ((pending->command == Command::GetStatus) != packet.otosStatus.has_value()) return;
  if (pending->command == Command::Ping) lastAckMs = nowMs;
  complete({CommandOutcome::Acknowledged, roundTripMs, {}, packet.otosStatus});
}

void CommandRequests::disconnected(std::uint64_t nowMs) {
  expire(nowMs);
  lastAckMs.reset();
  interrupt(CommandOutcome::Disconnected);
  revoke.reset();
}

CommandResult CommandRequests::result(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0) return {};
  if (pending && pending->id == id) return {CommandOutcome::Pending, pending->roundTripMs};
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
  if (pending && nowMs - pending->queuedMs >=
                     (isMutation(pending->command) ? kMutationTimeoutMs : kResponseTimeoutMs)) {
    interrupt(CommandOutcome::TimedOut);
  }
}

void CommandRequests::timeOut(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (pending && pending->id == id) interrupt(CommandOutcome::TimedOut);
}

OtosSyncState CommandRequests::syncState(std::uint64_t nowMs) {
  expire(nowMs);
  return otosSync;
}

PoseDisposition CommandRequests::receivePose(const Packet& packet, std::uint64_t nowMs) {
  expire(nowMs);
  if (otosSync == OtosSyncState::Uncertain) return PoseDisposition::Discard;
  if (!packet.frame) {
    if (trackingFrame) return PoseDisposition::Discard;
    legacyPoseSeen = true;
    return PoseDisposition::Sample;
  }
  const auto frame = *packet.frame;
  if (trackingFrame && frame.session == trackingFrame->session &&
      frame.generation < trackingFrame->generation) return PoseDisposition::Discard;

  if (commitStarted() && trackingFrame && frame.session == trackingFrame->session) {
    if (frame == *trackingFrame && packet.frameCause == trackingCause) return PoseDisposition::Discard;
    if (frame.generation > trackingFrame->generation &&
        frame.generation - trackingFrame->generation == 1 && packet.frameCause == pending->id) {
      if (pending->stage != Stage::AwaitingPose) return PoseDisposition::Discard;
      const auto& target = pending->target;
      if (std::hypot(packet.otos.xInches - target.xInches, packet.otos.yInches - target.yInches) <= 0.25 &&
          std::abs(std::remainder(packet.otos.headingDegrees - target.headingDegrees, 360.0)) <= 2.0) {
        trackingFrame = frame;
        trackingCause = packet.frameCause;
        lastPoseMs = nowMs;
        otosSync = OtosSyncState::Tracking;
        complete({CommandOutcome::Acknowledged, pending->roundTripMs});
        return PoseDisposition::NewFrame;
      }
      // A later matching sample may settle within the allowed measurement tolerance.
      return PoseDisposition::Discard;
    }
  }

  if ((trackingFrame && (frame != *trackingFrame || packet.frameCause != trackingCause)) ||
      (!trackingFrame && (legacyPoseSeen || packet.frameCause != 0))) {
    otosSync = OtosSyncState::Uncertain;
    invalidateMutation(CommandOutcome::FrameUnavailable);
    return PoseDisposition::Invalidate;
  }
  trackingFrame = frame;
  lastPoseMs = nowMs;
  return PoseDisposition::Sample;
}

void CommandRequests::invalidateMutation(CommandOutcome cause) {
  if (pending && isMutation(pending->command)) interrupt(cause);
}

void CommandRequests::interrupt(CommandOutcome cause) {
  if (!pending) return;
  if (pending->ticket) {
    revoke = Transmission{0, formatFrame("C,REVOKE,%lu,%s\n",
                            static_cast<unsigned long>(pending->id),
                            wireTicket(pending->ticket).data())};
  }
  if (commitStarted()) {
    otosSync = OtosSyncState::Uncertain;
    cause = CommandOutcome::UnknownOutcome;
  }
  complete({cause, pending->roundTripMs});
}

void CommandRequests::complete(CommandResult result) {
  if (otosSync == OtosSyncState::AwaitingAcknowledgment && result.outcome == CommandOutcome::Rejected) {
    otosSync = OtosSyncState::Tracking;
  }
  completed[nextCompletion] = {pending->id, result};
  nextCompletion = (nextCompletion + 1) % completed.size();
  pending.reset();

  if (result.roundTripMs) {
    ++link.acknowledgments;
    link.lastRoundTripMs = result.roundTripMs;
  }
  if (result.outcome != CommandOutcome::Acknowledged) ++link.failures;
}

}  // namespace aon::coprocessor
