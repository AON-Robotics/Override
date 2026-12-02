# Raspberry Pi coprocessor

The Brain sends `C,PING,<id>\n` on its USB User Port. A matching
`A,<id>,OK\n` can arrive between the existing `O,<x>,<y>,<heading>\n` packets.
OTOS coordinates remain in inches and heading in degrees.

`aon::coprocessor::ping()` queues one request and returns its nonzero ID, or
zero if the interface is busy or unavailable. IDs increase during a program
run. The request expires 250 ms after it is queued. `pingStatus()` reports the
last completed ID and outcome, cumulative counts, and the last successful
round-trip time measured from transmit to acknowledgment. `isConnected()`
stays true for 1.5 seconds after a matched acknowledgment. Production callers
choose when to send PINGs. OTOS freshness is tracked independently.

One receive task reads `stdin` and routes validated packets. A separate task
owns command writes so USB backpressure stays off the robot and receive tasks.
The transport activates the dedicated `copr` output stream, suppresses
application `stdout`, and disables COBS globally so writes reach the peer as
raw ASCII. PROS 4.2.2 always delivers `stderr`, so Override routes its logger
through `stdout` while the diagnostic uses the Brain display. Use a raw serial
client during testing since the PROS terminal can change the stream and framing
settings. [PROS filesystem guide](https://pros.cs.purdue.edu/v5/pros-4/filesystem.html#serial),
[PROS 4.2.2 serial driver](https://github.com/purduesigbots/pros/blob/4.2.2/src/system/dev/ser_driver.c)

## Build and run the Brain diagnostic

From the Override root, use the PROS toolchain and choose a free Brain slot.
The example uses slot 3. The diagnostic build has its own binary and runs
without motors, tracking wheels, or an OTOS sensor.

```sh
make coprocessor-diagnostic
pros upload bin/coprocessor-diagnostic/monolith.bin --target v5 --slot 3 --name CoprocessorDiag
```

1. Start **CoprocessorDiag** on the Brain. Connect the powered Brain to the Pi
   with a USB data cable. Identify the **V5 User Port** via
   `ls -l /dev/serial/by-id/` on the Pi. It is often `/dev/ttyACM1`. Use raw
   115200 8N1 with no flow control and keep only one peer open on the User Port.
2. With the Pi's regular service stopped, run its existing
   `./build/vexpi_serial_diag <user-port>`. Expect about one new ACK per second,
   zero failures on a healthy link, an RTT in milliseconds, and **connected**
   on the Brain. Restart the Pi diagnostic with `--stream` to confirm that both
   ACK and synthetic OTOS counts increase. Alternatively, use the Override
   bench peer below from any computer with Python and `pyserial`.
3. To exercise wrong IDs, malformed frames, late ACKs, and no reply, run the
   bench peer with `--reply wrong`, `--reply malformed`, `--reply late`, and
   `--reply silent` in turn. Leave `--otos` enabled. Expect the failure count
   to grow, the ACK count to hold, the link to age offline, and the OTOS count
   to keep increasing. Restart with the default reply to check recovery. The
   peer also reports unexpected bytes from the Brain.
4. Unplug USB while the diagnostic runs. Expect timeouts and **offline**.
   Reconnect and reopen the peer as needed. Use the real Pi OTOS service with
   the same Brain diagnostic to check that ACKs and sensor packets arrive
   together. With the normal Override build, repeat the cable disconnect
   during a controlled bench run and confirm that operator control,
   autonomous execution, and the existing odometry fallback continue.

```sh
python3 tests/coprocessor-peer.py /dev/ttyACM1 --otos
```

## Run the host protocol tests

```sh
c++ -std=c++17 -Wall -Wextra -Werror -Iinclude -Isrc/aon/coprocessor \
  tests/coprocessor-protocol.cpp src/aon/coprocessor/protocol.cpp -o /tmp/override-coprocessor-tests
/tmp/override-coprocessor-tests
```

These checks exercise packet validation and recovery, concurrent packet types
on one input stream, ID matching, response timeouts, and connection expiry.
The bench checks exercise the USB wire, physical reconnect, and robot behavior.
