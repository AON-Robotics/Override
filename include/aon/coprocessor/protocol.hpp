#pragma once

#include "aon/coprocessor/coprocessor.hpp"

#include <array>
#include <cstddef>
#include <string_view>

namespace aon::coprocessor {

struct TfLunaMeasurement {
  TfLunaSensor sensor = TfLunaSensor::One;
  std::uint16_t distanceCm = 0;  // Zero encodes an accepted invalid reading.
};

struct Packet {
  enum class Type { None, Acknowledgment, Otos, TfLuna };
  Type type = Type::None;
  RequestId acknowledgmentId = 0;
  std::optional<CommandError> error;
  std::optional<OtosStatus> otosStatus;
  OtosMeasurement otos{};
  TfLunaMeasurement tfLuna{};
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

bool validSetPose(const OtosMeasurement& pose);
bool changesCoordinates(Command command);
CommandFrame encodeCommand(Command command, RequestId id,
                           std::optional<OtosMeasurement> pose = std::nullopt);

struct Transmission {
  RequestId id;
  CommandFrame frame;
  bool changesOtosFrame;
};

enum class WriteResult { Written, Failed, Disconnected };
enum class PoseDisposition { Discard, Sample, NewFrame };
enum class PoseCommandMode { Manual, Autonomous };

struct PoseCommandAccess {
  bool manual;
  bool autonomous;

  bool allows(PoseCommandMode required) const {
    return required == PoseCommandMode::Manual ? manual : autonomous;
  }
};

// Owned by the coprocessor service. The caller serializes access.
class CommandRequests {
 public:
  RequestId queue(Command command, std::uint64_t nowMs, PoseCommandMode requiredMode,
                  std::optional<OtosMeasurement> pose,
                  std::optional<std::uint64_t> deadlineMs);
  std::optional<Transmission> beginTransmission(std::uint64_t nowMs, PoseCommandAccess access);
  void finishWrite(RequestId id, WriteResult written, std::uint64_t nowMs);
  void acknowledge(const Packet& packet, std::uint64_t nowMs);
  void disconnected(std::uint64_t nowMs);
  CommandResult result(RequestId id, std::uint64_t nowMs);
  LinkStatus status(std::uint64_t nowMs);
  PoseDisposition receivePose(const OtosMeasurement& pose, std::uint64_t nowMs,
                              std::optional<OtosMeasurement>& newOrigin);
  void poseAdopted();

 private:
  struct PendingRequest {
    Transmission transmission;
    Command command;
    PoseCommandMode requiredMode;
    std::optional<std::uint64_t> deadlineMs;
    std::uint64_t queuedMs;
    std::optional<std::uint64_t> sentMs;
    OtosMeasurement target;
    std::optional<std::uint64_t> ackMs;
  };

  struct CompletedRequest {
    RequestId id = 0;
    CommandResult result;
  };

  void expire(std::uint64_t nowMs);
  std::optional<std::uint32_t> mutationRoundTripMs() const;
  void complete(CommandResult result);

  RequestId lastId = 0;
  RequestId writingId = 0;
  std::optional<PendingRequest> pending;
  std::array<CompletedRequest, 8> completed{};
  std::size_t nextCompletion = 0;
  std::optional<std::uint64_t> lastAckMs;
  OtosSyncState otosSync = OtosSyncState::Tracking;
  OtosSyncState previousSync = OtosSyncState::Tracking;
  LinkStatus link;
};

}  // namespace aon::coprocessor
