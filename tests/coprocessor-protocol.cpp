#include "protocol.hpp"

#include <cassert>
#include <string>
#include <string_view>

using namespace aon::coprocessor;

namespace {

Packet feedLine(PacketReader& reader, std::string_view bytes) {
  Packet packet;
  for (const char byte : bytes) {
    packet = reader.feed(byte);
    if (byte != '\n') assert(packet.type == Packet::Type::None);
  }
  return packet;
}

void assertOtos(const Packet& packet, double x, double y, double heading) {
  assert(packet.type == Packet::Type::Otos);
  assert(packet.otos.xInches == x);
  assert(packet.otos.yInches == y);
  assert(packet.otos.headingDegrees == heading);
}

void testInterleavedTraffic() {
  CommandRequests requests;
  PacketReader reader;
  const auto id = requests.queue(Command::Ping, 100);
  assert(id == 1);
  const auto transmission = requests.beginTransmission(105);
  assert(transmission && transmission->id == id);
  assert(transmission->frame.view() == "C,PING,1\n");
  requests.finishWrite(id, true, 106);

  assertOtos(feedLine(reader, "O,12.000,3.000,-90.000\n"), 12, 3, -90);
  const auto wrongAck = feedLine(reader, "A,2,OK\n");
  assert(wrongAck.type == Packet::Type::Acknowledgment);
  requests.acknowledge(wrongAck.acknowledgmentId, 110);
  assert(requests.result(id, 110).outcome == CommandOutcome::Pending);
  assert(!requests.status(110).recentPingAck);

  assertOtos(feedLine(reader, "O,-1.5,20,359\r\n"), -1.5, 20, 359);
  const auto ack = feedLine(reader, "A,1,OK\n");
  assert(ack.type == Packet::Type::Acknowledgment);
  requests.acknowledge(ack.acknowledgmentId, 120);
  requests.acknowledge(ack.acknowledgmentId, 125);
  assertOtos(feedLine(reader, "O,1,2,3\n"), 1, 2, 3);

  const auto result = requests.result(id, 130);
  assert(result.outcome == CommandOutcome::Acknowledged);
  assert(result.roundTripMs == 15);
  assert(requests.status(130).acknowledgments == 1);
  assert(requests.status(1619).recentPingAck);
  assert(!requests.status(1620).recentPingAck);
}

void testTimeoutWhileWriting() {
  CommandRequests requests;
  const auto oldId = requests.queue(Command::Ping, 100);
  const auto transmission = requests.beginTransmission(101);
  assert(transmission && transmission->id == oldId);

  assert(requests.result(oldId, 349).outcome == CommandOutcome::Pending);
  requests.acknowledge(oldId, 350);
  assert(requests.result(oldId, 350).outcome == CommandOutcome::TimedOut);
  assert(requests.status(350).failures == 1);
  assert(!requests.status(350).recentPingAck);
  assert(requests.queue(Command::Ping, 351) == 0);
  assert(!requests.beginTransmission(351));

  requests.finishWrite(oldId, true, 352);
  assert(!requests.beginTransmission(352));  // The old frame is never replayed.
  const auto newId = requests.queue(Command::Ping, 353);
  assert(newId > oldId);
  const auto next = requests.beginTransmission(354);
  assert(next && next->id == newId);
  requests.acknowledge(oldId, 355);
  assert(requests.result(newId, 355).outcome == CommandOutcome::Pending);
  requests.acknowledge(newId, 356);
  requests.finishWrite(newId, true, 357);
  assert(requests.result(newId, 357).outcome == CommandOutcome::Acknowledged);
  assert(requests.result(oldId, 357).outcome == CommandOutcome::TimedOut);
  assert(requests.status(357).recentPingAck);
}

void testFrameResync() {
  PacketReader reader;
  assert(feedLine(reader, "A,1,OK,extra\n").type == Packet::Type::None);
  assert(feedLine(reader, "A,4294967296,OK\n").type == Packet::Type::None);
  assert(feedLine(reader, "O,1,nan,2\n").type == Packet::Type::None);
  assertOtos(feedLine(reader, "O,4,5,6\n"), 4, 5, 6);

  const std::string overlong = std::string(100, 'x') + "A,1,OK\n";
  assert(feedLine(reader, overlong).type == Packet::Type::None);
  const auto ack = feedLine(reader, "A,4294967295,OK\n");
  assert(ack.type == Packet::Type::Acknowledgment);
  assert(ack.acknowledgmentId == 4294967295U);
}

}  // namespace

int main() {
  testInterleavedTraffic();
  testTimeoutWhileWriting();
  testFrameResync();
}
