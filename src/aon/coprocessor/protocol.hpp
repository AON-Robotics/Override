#pragma once

#include "aon/coprocessor/coprocessor.hpp"

#include <cstddef>

namespace aon::coprocessor {

struct Packet {
  enum class Type { None, Acknowledgment, Otos };
  Type type = Type::None;
  std::uint32_t id = 0;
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

class PingRequests {
 public:
  std::uint32_t queue(std::uint64_t nowMs);
  std::uint32_t beginSend(std::uint64_t nowMs);
  void acknowledge(std::uint32_t id, std::uint64_t nowMs);
  void writeFailed(std::uint32_t id, std::uint64_t nowMs);
  PingStatus status(std::uint64_t nowMs);
  bool isConnected(std::uint64_t nowMs) const;

 private:
  void expire(std::uint64_t nowMs);
  void complete(PingResult result);

  PingStatus counts;
  std::uint32_t lastId = 0;
  bool sent = false;
  std::uint64_t queuedMs = 0;
  std::uint64_t sentMs = 0;
  std::uint64_t lastAckMs = 0;
};

}  // namespace aon::coprocessor
