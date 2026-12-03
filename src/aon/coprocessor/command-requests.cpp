#include "command-requests.hpp"

#include <limits>

namespace aon::coprocessor {
namespace {

constexpr std::uint64_t kResponseTimeoutMs = 250;
constexpr std::uint64_t kConnectionTimeoutMs = 1500;

}  // namespace

RequestId CommandRequests::queue(Command command, std::uint64_t nowMs) {
  expire(nowMs);
  // A timed-out write may still be blocked in PROS. Keep new requests out of
  // the queue until that write returns.
  if (pending || writingId != 0 || lastId == std::numeric_limits<RequestId>::max()) return 0;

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
  snapshot.connected = lastAckMs && nowMs - *lastAckMs < kConnectionTimeoutMs;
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
