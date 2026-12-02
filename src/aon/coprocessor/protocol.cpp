#include "protocol.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace aon::coprocessor {
namespace {

constexpr std::uint64_t kResponseTimeoutMs = 250;
constexpr std::uint64_t kConnectionTimeoutMs = 1500;
constexpr auto kMaxId = std::numeric_limits<std::uint32_t>::max();

bool parseOtos(const char* cursor, OtosMeasurement& result) {
  char* end = nullptr;
  const double x = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(x)) return false;
  cursor = end + 1;
  const double y = std::strtod(cursor, &end);
  if (end == cursor || *end != ',' || !std::isfinite(y)) return false;
  cursor = end + 1;
  const double heading = std::strtod(cursor, &end);
  if (end == cursor || *end != '\0' || !std::isfinite(heading)) return false;
  result = {x, y, heading};
  return true;
}

std::uint32_t parseAck(const char* cursor) {
  std::uint32_t id = 0;
  while (*cursor >= '0' && *cursor <= '9') {
    const auto digit = static_cast<std::uint32_t>(*cursor++ - '0');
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
        packet.id = parseAck(line + 2);
        if (packet.id != 0) packet.type = Packet::Type::Acknowledgment;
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

std::uint32_t PingRequests::queue(std::uint64_t nowMs) {
  expire(nowMs);
  if (counts.pendingId != 0 || lastId == kMaxId) return 0;
  queuedMs = nowMs;
  return counts.pendingId = ++lastId;
}

std::uint32_t PingRequests::beginSend(std::uint64_t nowMs) {
  expire(nowMs);
  if (sent || counts.pendingId == 0) return 0;
  sent = true;
  sentMs = nowMs;
  return counts.pendingId;
}

void PingRequests::acknowledge(std::uint32_t id, std::uint64_t nowMs) {
  expire(nowMs);
  if (!sent || counts.pendingId != id) return;
  counts.lastRoundTripMs = static_cast<std::uint32_t>(nowMs - sentMs);
  lastAckMs = nowMs;
  complete(PingResult::Acknowledged);
}

void PingRequests::writeFailed(std::uint32_t id, std::uint64_t nowMs) {
  expire(nowMs);
  if (sent && counts.pendingId == id) complete(PingResult::WriteFailed);
}

PingStatus PingRequests::status(std::uint64_t nowMs) {
  expire(nowMs);
  return counts;
}

bool PingRequests::isConnected(std::uint64_t nowMs) const {
  return counts.acknowledgments != 0 && nowMs - lastAckMs < kConnectionTimeoutMs;
}

void PingRequests::expire(std::uint64_t nowMs) {
  if (counts.pendingId != 0 && nowMs - queuedMs >= kResponseTimeoutMs) {
    complete(PingResult::TimedOut);
  }
}

void PingRequests::complete(PingResult result) {
  counts.lastCompletedId = counts.pendingId;
  counts.lastResult = result;
  counts.pendingId = 0;
  sent = false;
  if (result == PingResult::Acknowledged) ++counts.acknowledgments;
  else ++counts.failures;
}

}  // namespace aon::coprocessor
