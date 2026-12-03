#include "protocol.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace aon::coprocessor {
namespace {

constexpr auto kMaxId = std::numeric_limits<RequestId>::max();

std::string_view commandName(Command command) {
  switch (command) {
    case Command::Ping: return "PING";
  }
  return {};
}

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

}  // namespace aon::coprocessor
