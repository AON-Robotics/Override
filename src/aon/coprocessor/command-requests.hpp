#pragma once

#include "protocol.hpp"

namespace aon::coprocessor {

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
