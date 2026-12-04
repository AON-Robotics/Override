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
  enum class Phase { None, Arm, Frame };
  Phase phase = Phase::None;
  std::uint64_t ticket = 0;
  RequestId frameCause = 0;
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

bool isMutation(Command command);
bool validTarget(const OtosMeasurement& pose);
CommandFrame encodeCommand(Command command, RequestId id, std::uint64_t ticket = 0,
                           const OtosMeasurement& pose = {});

struct Transmission {
  RequestId id;  // Zero for revocation, which has no completion.
  CommandFrame frame;
};

enum class WriteResult { Written, Failed, Disconnected };
enum class PoseDisposition { Discard, Invalidate, Sample, NewFrame };

// Owned by the coprocessor service. The caller serializes access.
class CommandRequests {
 public:
  CommandSubmission queue(Command command, std::uint64_t nowMs, CheckpointId checkpoint = 0,
                          const OtosMeasurement& pose = {});
  std::optional<CheckpointId> mutationCheckpoint() const;
  std::optional<Transmission> beginTransmission(std::uint64_t nowMs);
  void finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs);
  void acknowledge(const Packet& packet, std::uint64_t nowMs);
  void disconnected(std::uint64_t nowMs);
  CommandResult result(RequestId id, std::uint64_t nowMs);
  LinkStatus status(std::uint64_t nowMs);
  OtosSyncState syncState(std::uint64_t nowMs);
  PoseDisposition receivePose(const Packet& packet, std::uint64_t nowMs);
  void invalidateMutation(CommandOutcome cause);
  void timeOut(RequestId id, std::uint64_t nowMs);

 private:
  enum class Stage { Queued, Sent, ArmQueued, ArmSent, CommitQueued, CommitSent, AwaitingPose };
  struct PendingRequest {
    RequestId id;
    Command command;
    std::uint64_t queuedMs;
    Stage stage;
    CheckpointId checkpoint;
    OtosMeasurement target;
    std::uint64_t sentMs = 0;
    std::uint64_t ticket = 0;
    std::optional<std::uint32_t> roundTripMs = std::nullopt;
  };

  struct CompletedRequest {
    RequestId id = 0;
    CommandResult result;
  };

  bool commitStarted() const;
  void expire(std::uint64_t nowMs);
  void interrupt(CommandOutcome cause);
  void complete(CommandResult result);

  RequestId lastId = 0;
  RequestId writingId = 0;
  std::optional<PendingRequest> pending;
  std::optional<Transmission> revoke;
  std::array<CompletedRequest, 8> completed{};
  std::size_t nextCompletion = 0;
  std::optional<std::uint64_t> lastAckMs;
  OtosSyncState otosSync = OtosSyncState::Tracking;
  bool legacyPoseSeen = false;
  std::optional<FrameStamp> trackingFrame;
  RequestId trackingCause = 0;
  std::uint64_t lastPoseMs = 0;
  LinkStatus link;
};

}  // namespace aon::coprocessor
