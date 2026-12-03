# Brain-to-Pi link

[Override PR #49](https://github.com/AON-Robotics/Override/pull/49) adds the
Brain command path. Run the Pi firmware from
[RaspberryPi PR #7](https://github.com/AON-Robotics/RaspberryPi/pull/7) to get
command replies alongside live OTOS. PING is the sole command in this pair of
changes. A Pi build that only streams OTOS can still supply pose data.

The Brain's USB User Port carries raw 115200 8N1 ASCII. For a PING such
as `C,PING,42\n`, the Pi replies `A,42,OK\n`. OTOS continues to send
`O,<x>,<y>,<heading>\n` with forward and right positions in inches and clockwise
heading in degrees. One RX task accepts both packet types and one TX task
writes the command frames.

## Request and startup behavior

`ping()` queues a request without waiting for USB. It returns a nonzero ID or
zero if it could not queue the request. `commandResult(id)` can be polled on a
later update. The eight most recent completions are retained.

A request expires after 250 ms. That deadline ends the wait for an ACK. An
in-progress write can still complete, and bytes already handed to PROS can
still reach the Pi. Treat a timed-out request as having an unknown delivery
outcome. Submission stays unavailable until any outstanding write returns.
The service sends each request at most once.

TX setup can be retried by reopening **PI LINK**. The retry preserves the OTOS
reader and reuses its command descriptor if one was opened. **TX** reports
local setup status, **Recent PING ACK** means a matched reply within 1.5
seconds, and **OTOS** reports pose freshness independently. PING probes run
about once per second while the link screen is open.

## Terminal and Brain output

The coprocessor claims the USB User Port. PROS startup banner output is
disabled. Override's terminal debug, warning, and error logs use the muted
`stdout` stream. PROS always forwards `stderr` on this port, so application
errors stay on `stdout`. The Brain shows a TX setup failure during startup.
**PI LINK** shows TX availability, ACKs, failures, and the last ACK latency.
Keep the PROS terminal closed on the User Port because it can change the
stream and COBS settings. [PROS 4.2.2 serial driver](https://github.com/purduesigbots/pros/blob/4.2.2/src/system/dev/ser_driver.c)

## Test

For the bench check, run a Pi build with PR #7 and its OTOS stream, connect the
Brain's USB User Port to the Pi, and open **PI LINK**. Check that **TX** reads
**Ready**, ACKs increase, and **OTOS** reads **Fresh**. Unplug and reconnect
USB with the screen open to check that the ACK and OTOS indicators recover.

The host regression test runs without PROS or robot hardware.

```sh
c++ -std=c++17 -Wall -Wextra -Werror -Iinclude -Isrc/aon/coprocessor \
  tests/coprocessor-protocol.cpp src/aon/coprocessor/protocol.cpp \
  -o /tmp/override-coprocessor-test
/tmp/override-coprocessor-test
```
