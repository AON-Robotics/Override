#include "protocol.hpp"

#include <cassert>
#include <cstdio>
#include <string>
#include <string_view>

using namespace aon::coprocessor;

namespace {

Packet readPacket(PacketReader& reader, std::string_view bytes) {
  Packet packet;
  for (const char byte : bytes) packet = reader.feed(byte);
  return packet;
}

void testValidation() {
  PacketReader reader;
  assert(readPacket(reader, "A,4294967295,OK\n").id == 4294967295U);
  assert(readPacket(reader, "A,42,OK\r\n").id == 42);
  for (const auto* line : {"\n", "A,,OK\n", "A,0,OK\n", "A,-1,OK\n",
                           "A,4294967296,OK\n", "A,+1,OK\n", "A, 1,OK\n",
                           "A,1,ERR\n", "A,1,OK,extra\n", "A,1,O\rK\n",
                           "A,1,OK\r\r\n", "O,nan,1,2\n", "O,1,inf,2\n",
                           "O,1,2,1e999\n", "O,1,,2\n", "O,1,2,3,4\n",
                           "O,1,2\n", "O,1,2,3junk\n", "X,1,2\n"}) {
    assert(readPacket(reader, line).type == Packet::Type::None);
  }
  const std::string embeddedNull = std::string("A,1,OK") + '\0' + "extra\n";
  assert(readPacket(reader, embeddedNull).type == Packet::Type::None);
  assert(readPacket(reader, "O,1,2,3\xff\n").type == Packet::Type::None);

  const std::string longestOtos = "O," + std::string(88, '0') + "1,2,3";
  assert(longestOtos.size() == 95);
  assert(readPacket(reader, longestOtos + "\r\n").type == Packet::Type::Otos);
  assert(readPacket(reader, longestOtos + "0\n").type == Packet::Type::None);
  assert(readPacket(reader, std::string(120, 'X') + "A,1,OK\n").type == Packet::Type::None);
  assert(readPacket(reader, "A,1,OK\n").id == 1);
}

void testInterleavedTraffic() {
  PacketReader reader;
  PingRequests requests;
  const auto id = requests.queue(100);
  assert(id != 0);
  requests.acknowledge(id, 101);  // Still queued.
  assert(!requests.isConnected(101));
  assert(requests.queue(102) == 0);
  assert(requests.beginSend(105) == id);
  assert(requests.beginSend(106) == 0);

  const std::string ack = "A," + std::to_string(id) + ",OK\n";
  const std::string wrongAck = "A," + std::to_string(id + 1) + ",OK\n";
  const std::string stream = "O,-1.5,2e1,-90\n" + wrongAck + "A,1,OK,extra\n" +
                             "O,12.5,-0.75,359\r\n" + ack + ack + "O,1,2,3\n";
  unsigned poses = 0;
  std::uint64_t ackMs = 110;
  for (const char byte : stream) {
    const Packet packet = reader.feed(byte);
    if (packet.type == Packet::Type::Otos) {
      if (poses == 0) {
        assert(packet.otos.x == -1.5 && packet.otos.y == 20 && packet.otos.heading == -90);
      }
      ++poses;
    } else if (packet.type == Packet::Type::Acknowledgment) {
      requests.acknowledge(packet.id, ackMs);
      ackMs += 10;
    }
  }

  const auto status = requests.status(130);
  assert(poses == 3);
  assert(status.acknowledgments == 1 && status.failures == 0);
  assert(status.lastCompletedId == id && status.pendingId == 0);
  assert(status.lastResult == PingResult::Acknowledged && status.lastRoundTripMs == 15);
  assert(requests.isConnected(1619));
  assert(!requests.isConnected(1620));
}

void testTimeoutsAndRecovery() {
  PingRequests requests;
  const auto queued = requests.queue(100);
  assert(requests.status(349).pendingId == queued);
  assert(requests.beginSend(350) == 0);
  assert(requests.status(350).lastResult == PingResult::TimedOut);

  const auto disconnected = requests.queue(351);
  assert(disconnected != queued);
  assert(requests.beginSend(352) == disconnected);
  requests.acknowledge(disconnected, 601);
  assert(requests.status(601).lastResult == PingResult::TimedOut);
  assert(requests.status(601).failures == 2);
  assert(!requests.isConnected(601));

  const auto recovered = requests.queue(602);
  requests.writeFailed(disconnected, 603);
  requests.acknowledge(disconnected, 604);
  assert(requests.beginSend(605) == recovered);
  requests.acknowledge(disconnected, 606);
  assert(requests.status(606).pendingId == recovered);
  requests.acknowledge(recovered, 607);
  assert(requests.isConnected(607));

  const auto failedWrite = requests.queue(608);
  assert(requests.beginSend(609) == failedWrite);
  requests.writeFailed(failedWrite, 610);
  assert(requests.status(610).lastResult == PingResult::WriteFailed);
  assert(requests.status(610).failures == 3);
  assert(requests.status(610).pendingId == 0);
  assert(requests.isConnected(610));
  assert(!requests.isConnected(2107));
}

}  // namespace

int main() {
  testValidation();
  testInterleavedTraffic();
  testTimeoutsAndRecovery();
  std::puts("Coprocessor protocol tests passed");
}
