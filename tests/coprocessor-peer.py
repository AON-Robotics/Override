"""Bench peer for the V5 USB User Port. Requires pyserial."""

import argparse
import re
import time

import serial


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="V5 USB User Port device")
    parser.add_argument("--otos", action="store_true", help="send synthetic OTOS packets at 20 Hz")
    parser.add_argument(
        "--reply", choices=("ok", "wrong", "malformed", "late", "silent"), default="ok"
    )
    args = parser.parse_args()

    with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.25) as port:
        pending = bytearray()
        delayed_ack = None
        next_otos = time.monotonic()
        while True:
            pending.extend(port.read(min(port.in_waiting or 1, 256)))
            while b"\n" in pending:
                line, _, pending = pending.partition(b"\n")
                match = re.fullmatch(rb"C,PING,([1-9][0-9]{0,9})", line)
                if match is None:
                    print("Unexpected bytes from Brain:", repr(line), flush=True)
                    continue

                request_id = int(match[1])
                print("PING", request_id, flush=True)
                ack = f"A,{request_id},OK\n".encode("ascii")
                if args.reply == "ok":
                    port.write(ack)
                elif args.reply == "wrong":
                    wrong_id = request_id - 1 if request_id > 1 else 2
                    port.write(f"A,{wrong_id},OK\n".encode("ascii"))
                elif args.reply == "malformed":
                    port.write(f"A,{request_id},OK,extra\n".encode("ascii"))
                elif args.reply == "late":
                    delayed_ack = time.monotonic() + 0.4, ack

            if len(pending) > 256:
                print("Unexpected unterminated bytes from Brain:", repr(pending), flush=True)
                pending.clear()
            now = time.monotonic()
            if delayed_ack is not None and now >= delayed_ack[0]:
                port.write(delayed_ack[1])
                delayed_ack = None
            if args.otos and now >= next_otos:
                port.write(b"O,1.25,-2.5,30\n")
                next_otos = now + 0.05


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
