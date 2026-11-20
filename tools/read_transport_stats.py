#!/usr/bin/env python3

"""Verify HEARTBEAT and transport statistics from the firmware."""

import argparse
import sys
import time

try:
    from pymavlink import mavutil
    import serial
except ImportError as exc:
    print(
        "Missing dependency. Install with: "
        "python3 -m pip install -r tools/requirements.txt",
        file=sys.stderr,
    )
    raise SystemExit(2) from exc


REQUIRED_STATS = {"RX_BYTES", "RX_BUFFER", "TX_BYTES", "RX_OVFL"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=20.0)
    args = parser.parse_args()
    if args.baud <= 0 or args.duration <= 0.0:
        parser.error("--baud and --duration must be positive")
    return args


def normalized_name(value: object) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("ascii", errors="replace")
    return str(value).split("\0", 1)[0]


def run(args: argparse.Namespace) -> int:
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=255,
        source_component=190,
        dialect="common",
    )
    heartbeat_count = 0
    stats: dict[str, int] = {}
    deadline = time.monotonic() + args.duration

    print("Listening for HEARTBEAT and NAMED_VALUE_INT...")

    try:
        while time.monotonic() < deadline:
            message = connection.recv_match(
                type=["HEARTBEAT", "NAMED_VALUE_INT"],
                blocking=True,
                timeout=min(2.0, max(0.0, deadline - time.monotonic())),
            )

            if message is None:
                continue

            if message.get_type() == "HEARTBEAT":
                heartbeat_count += 1
                print(
                    f"HEARTBEAT #{heartbeat_count}: "
                    f"system={message.get_srcSystem()}, "
                    f"component={message.get_srcComponent()}"
                )
            else:
                name = normalized_name(message.name)
                stats[name] = int(message.value)
                print(
                    f"STAT: name={name}, value={message.value}, "
                    f"time_boot_ms={message.time_boot_ms}"
                )
    finally:
        connection.close()

    missing = sorted(REQUIRED_STATS - stats.keys())
    print("\n========== TEST SUMMARY ==========")
    print(f"HEARTBEAT messages: {heartbeat_count}")
    print(f"Statistic names:    {', '.join(sorted(stats)) or 'none'}")

    if heartbeat_count == 0:
        print("FAIL: no HEARTBEAT received", file=sys.stderr)
        return 1
    if missing:
        print(f"FAIL: missing statistics: {', '.join(missing)}", file=sys.stderr)
        return 1

    print("PASS: heartbeat and required transport statistics received")
    return 0


def main() -> int:
    args = parse_args()
    try:
        return run(args)
    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
