#pragma once

#include "aon/coprocessor/coprocessor.hpp"

#include <array>
#include <cstddef>
#include <string_view>

namespace aon::coprocessor {

struct FrameStamp {
  std::uint64_t session;
  std::uint32_t generation;

  bool operator==(const FrameStamp& other) const {
    return session == other.session && generation == other.generation;
  }
  bool operator!=(const FrameStamp& other) const { return !(*this == other); }
};

struct Packet {
  enum class Type { None, Acknowledgment, Otos };
  Type type = Type::None;
  RequestId acknowledgmentId = 0;
  std::optional<CommandError> error;
  std::optional<OtosStatus> otosStatus;
  OtosMeasurement otos{};
  std::optional<FrameStamp> frame = std::nullopt;
};

class PacketReader {
 public:
  // Publish a packet only when a complete, valid line has arrived.
  bool feed(char byte, Packet& packet);

 private:
  bool finishLine(Packet& packet);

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

constexpr std::uint64_t kOtosPoseTimeoutMs = 300;

CommandFrame encodeCommand(Command command, RequestId id,
                           std::optional<FrameStamp> frame = std::nullopt);

struct Transmission {
  RequestId id;
  CommandFrame frame;
};

enum class WriteResult { Written, Failed, Disconnected };
enum class PoseDisposition { Discard, Invalidate, Sample, NewFrame };
enum class ResetPermission { Allowed, RobotEnabled, InterlockUnavailable };
CommandOutcome resetDenial(ResetPermission permission);

// Owned by the coprocessor service. The caller serializes access.
class CommandRequests {
 public:
  RequestId queue(Command command, std::uint64_t nowMs,
                  ResetPermission resetPermission);
  std::optional<Transmission> beginTransmission(std::uint64_t nowMs,
                                                ResetPermission resetPermission);
  void finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs);
  void acknowledge(const Packet& packet, std::uint64_t nowMs);
  void disconnected(std::uint64_t nowMs);
  CommandResult result(RequestId id, std::uint64_t nowMs);
  LinkStatus status(std::uint64_t nowMs);
  OtosSyncState syncState(std::uint64_t nowMs);
  PoseDisposition receivePose(const Packet& packet, std::uint64_t nowMs);
  void robotEnabled(std::uint64_t nowMs);

 private:
  struct PendingRequest {
    Transmission transmission;
    Command command;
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
  OtosSyncState otosSync = OtosSyncState::Tracking;
  OtosSyncState previousSync = OtosSyncState::Tracking;
  bool legacyPoseSeen = false;
  std::optional<FrameStamp> trackingFrame;
  std::optional<FrameStamp> resetFrame;
  std::uint64_t mutationAckMs = 0;
  LinkStatus link;
};

}  // namespace aon::coprocessor
