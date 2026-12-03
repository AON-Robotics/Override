#pragma once

#include "aon/coprocessor/coprocessor.hpp"

#include <array>
#include <cstddef>
#include <string_view>

namespace aon::coprocessor {

struct Packet {
  enum class Type { None, Acknowledgment, Otos };
  Type type = Type::None;
  RequestId acknowledgmentId = 0;
  OtosMeasurement otos{};
};

class PacketReader {
 public:
  Packet feed(char byte);

 private:
  // Match the previous OTOS receiver's limit of 95 data characters.
  char line[96]{};
  std::size_t length = 0;
  bool discardLine = false;
  bool sawCarriageReturn = false;
};

struct CommandFrame {
  // The Pi accepts up to 64 data characters followed by LF.
  std::array<char, 65> bytes{};
  std::size_t length = 0;

  std::string_view view() const { return {bytes.data(), length}; }
};

CommandFrame encodeCommand(Command command, RequestId id);

}  // namespace aon::coprocessor
