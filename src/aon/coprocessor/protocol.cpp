#include "aon/coprocessor/protocol.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace aon::coprocessor {
namespace {

constexpr auto kMaxId = std::numeric_limits<RequestId>::max();
constexpr std::uint64_t kResponseTimeoutMs = 250;
constexpr std::uint64_t kRecentPingAckMs = 1500;

std::string_view commandName(Command command) {
  switch (command) {
    case Command::Ping: return "PING";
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

RequestId parseAck(const char* cursor) {
  RequestId id = 0;
  while (*cursor >= '0' && *cursor <= '9') {
    const auto digit = static_cast<RequestId>(*cursor++ - '0');
    if (id > (kMaxId - digit) / 10) return 0;
    id = id * 10 + digit;
  }
  return std::strcmp(cursor, ",OK") == 0 ? id : 0;
}

}  // namespace

Packet PacketReader::feed(char byte) {
  if (byte == '\n') {
    Packet packet;
    if (!discardLine && length >= 2 && line[1] == ',') {
      line[length] = '\0';
      if (line[0] == 'A') {
        packet.acknowledgmentId = parseAck(line + 2);
        if (packet.acknowledgmentId != 0) packet.type = Packet::Type::Acknowledgment;
      } else if (line[0] == 'O' && parseOtos(line + 2, packet.otos)) {
        packet.type = Packet::Type::Otos;
      }
    }
    length = 0;
    discardLine = false;
    sawCarriageReturn = false;
    return packet;
  }
  if (discardLine) return {};
  if (sawCarriageReturn) {
    discardLine = true;
  } else if (byte == '\r') {
    sawCarriageReturn = true;
  } else if (byte < ' ' || byte > '~' || length == sizeof(line) - 1) {
    discardLine = true;
  } else {
    line[length++] = byte;
  }
  return {};
}

CommandFrame encodeCommand(Command command, RequestId id) {
  CommandFrame frame;
  constexpr std::size_t kDelimiters = 3;  // 'C' and two commas
  const auto name = commandName(command);
  if (id == 0 || name.empty() || name.size() + kDelimiters >= frame.bytes.size() - 1) {
    return {};
  }

  char* cursor = frame.bytes.data();
  *cursor++ = 'C';
  *cursor++ = ',';
  cursor = std::copy(name.begin(), name.end(), cursor);
  *cursor++ = ',';
  const auto result = std::to_chars(cursor, frame.bytes.data() + frame.bytes.size() - 1, id);
  if (result.ec != std::errc{}) return {};
  *result.ptr = '\n';
  frame.length = result.ptr + 1 - frame.bytes.data();
  return frame;
}

RequestId CommandRequests::queue(Command command, std::uint64_t nowMs) {
  expire(nowMs);
  // A timed-out write may still be blocked in PROS. Keep new requests out of
  // the queue until that write returns.
  if (pending || writingId != 0 || lastId == kMaxId) return 0;

  const RequestId id = lastId + 1;
  const CommandFrame frame = encodeCommand(command, id);
  if (frame.length == 0) return 0;

  lastId = id;
  pending = PendingRequest{{id, frame}, nowMs, std::nullopt};
  return id;
}

std::optional<Transmission> CommandRequests::beginTransmission(std::uint64_t nowMs) {
  expire(nowMs);
  if (!pending || pending->sentMs) return std::nullopt;

  pending->sentMs = nowMs;
  writingId = pending->transmission.id;
  return pending->transmission;
}

void CommandRequests::finishWrite(RequestId id, bool written, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0 || writingId != id) return;

  writingId = 0;
  if (!written && pending && pending->transmission.id == id) {
    complete({CommandOutcome::WriteFailed, std::nullopt});
  }
}

void CommandRequests::acknowledge(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (!pending || !pending->sentMs || pending->transmission.id != id) return;

  const auto roundTripMs = static_cast<std::uint32_t>(nowMs - *pending->sentMs);
  lastAckMs = nowMs;
  complete({CommandOutcome::Acknowledged, roundTripMs});
}

CommandResult CommandRequests::result(RequestId id, std::uint64_t nowMs) {
  expire(nowMs);
  if (id == 0) return {};
  if (pending && pending->transmission.id == id) {
    return {CommandOutcome::Pending, std::nullopt};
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
  return snapshot;
}

void CommandRequests::expire(std::uint64_t nowMs) {
  if (pending && nowMs - pending->queuedMs >= kResponseTimeoutMs) {
    complete({CommandOutcome::TimedOut, std::nullopt});
  }
}

void CommandRequests::complete(CommandResult result) {
  completed[nextCompletion] = {pending->transmission.id, result};
  nextCompletion = (nextCompletion + 1) % completed.size();
  pending.reset();

  if (result.outcome == CommandOutcome::Acknowledged) {
    ++link.acknowledgments;
    link.lastRoundTripMs = result.roundTripMs;
  } else {
    ++link.failures;
  }
}

}  // namespace aon::coprocessor
