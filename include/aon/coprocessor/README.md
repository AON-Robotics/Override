# Raspberry Pi coprocessor

The Brain sends `C,PING,<id>\n` on its USB User Port. A matching
`A,<id>,OK\n` can arrive between the existing `O,<x>,<y>,<heading>\n` packets.
OTOS coordinates remain in inches and heading in degrees.

## Send a command and read its result

`aon::coprocessor::ping()` is shorthand for `sendCommand(Command::Ping)`.
Save the returned ID and call `commandResult(id)` from a later update. A
zero ID means the request was declined, for example while the interface is
busy or unavailable. Accepted IDs increase for the lifetime of the Brain
program. The timeout is 250 ms from acceptance, including time spent waiting
to transmit.

The result starts as `Pending` and becomes `Acknowledged`, `TimedOut`, or
`WriteFailed`. A matched acknowledgment includes its round-trip time in
milliseconds. The eight most recent completions can be read repeatedly by
ID. `Unknown` covers invalid, unissued, and evicted IDs. The read-only
`linkStatus()` snapshot provides cumulative counts and the last successful
round-trip time. `isConnected()` stays true for 1.5 seconds after a matched
acknowledgment. OTOS freshness is tracked independently.

The service accepts one request at a time. It discards expired requests before
transmission and ignores wrong, duplicate, and late acknowledgments. If a
serial write is still in progress when its request expires, new submissions
are declined until that write returns. Transmission requires an explicit
submission, including after reconnect. Each accepted ID is dispatched at most
once. A timeout means delivery is unknown once a write has started. Bytes
already handed to PROS can still reach the Pi.

## Add a future command

1. Once the Pi implements a command, add its type to the public command API
   and its wire encoding to `protocol.cpp`. Validate any typed arguments
   there and keep the encoded command within the Pi's line limit. The
   transport receives an encoded frame and writes it as bytes.
2. Reuse the request IDs and completion handling in `command-requests.cpp`.
   If a command needs a different timeout, declare it in the command path.
   If it returns data, extend the packet parser and match the expected
   response type and request ID before storing a typed result.
3. Submit from a caller that owns the command and poll its result from later
   updates. For a command with side effects, define Pi-side freshness and
   duplicate handling before enabling it. Test the exact wire format, both
   outcomes and timeout behavior, and interleaving with OTOS.

## USB transport

One receive task reads `stdin` and routes validated packets. A separate task
owns command writes so USB backpressure stays off the robot and receive tasks.
The transport activates the dedicated `copr` output stream, suppresses
application `stdout`, and disables COBS globally so writes reach the peer as
raw ASCII. PROS 4.2.2 always delivers `stderr`, so Override routes its logger
through `stdout` and shows link status on the Brain display. The PROS terminal
can change the stream and framing settings. [PROS filesystem guide](https://pros.cs.purdue.edu/v5/pros-4/filesystem.html#serial),
[PROS 4.2.2 serial driver](https://github.com/purduesigbots/pros/blob/4.2.2/src/system/dev/ser_driver.c)

The RaspberryPi `feat/brain-to-raspberry-com` branch includes the PING responder.
On the RaspberryPi `main` revision checked during the refactor, OTOS works and
PING times out.

## Test on the robot from the Brain GUI

Build and upload Override as usual. Connect the Pi to the Brain with a USB
data cable and use the V5 User Port, typically `/dev/ttyACM1` on the Pi. Open
**PI LINK** from the Brain's home screen. In autonomous testing mode, use
**DEBUG → DATA**. The screen queues one PING per second while open.

- **Pi connected** reads 1 after a recent matched ACK and 0 when the link expires.
- **Pi ACKs** and **Pi failures** count completed requests since program startup.
- **Last ACK RTT** shows the most recent successful round-trip in milliseconds.
- **OTOS fresh** reads 1 while odometry is receiving fresh pose packets.

With the Pi connected, confirm ACKs increase and **OTOS fresh** reads 1
when OTOS is streaming. Unplug USB and check that failures increase and
both indicators fall to 0. Reconnect and check that the indicators recover.

## Run the host protocol tests

```sh
c++ -std=c++17 -Wall -Wextra -Werror -Iinclude -Isrc/aon/coprocessor \
  tests/coprocessor-protocol.cpp src/aon/coprocessor/protocol.cpp \
  src/aon/coprocessor/command-requests.cpp -o /tmp/override-coprocessor-tests
/tmp/override-coprocessor-tests
```

These checks cover command encoding, packet validation, interleaved ACK and
OTOS traffic, response matching, deadlines, write failures, bounded completion
history, and recovery after simulated backpressure.
