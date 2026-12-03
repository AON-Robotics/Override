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

struct Transmission {
  RequestId id;
  CommandFrame frame;
};

// Owned by the coprocessor service. The caller serializes access.
class CommandRequests {
 public:
  RequestId queue(Command command, std::uint64_t nowMs);
  std::optional<Transmission> beginTransmission(std::uint64_t nowMs);
  void finishWrite(RequestId id, bool written, std::uint64_t nowMs);
  void acknowledge(RequestId id, std::uint64_t nowMs);
  CommandResult result(RequestId id, std::uint64_t nowMs);
  LinkStatus status(std::uint64_t nowMs);

 private:
  struct PendingRequest {
    Transmission transmission;
    std::uint64_t queuedMs;
    std::optional<std::uint64_t> sentMs;
  };

  struct CompletedRequest {
    RequestId id = 0;
    CommandResult result;
  };

  void expire(std::uint64_t nowMs);
  void complete(CommandResult result);

  RequestId lastId = 0;
  RequestId writingId = 0;
  std::optional<PendingRequest> pending;
  std::array<CompletedRequest, 8> completed{};
  std::size_t nextCompletion = 0;
  std::optional<std::uint64_t> lastAckMs;
  LinkStatus link;
};

}  // namespace aon::coprocessor
