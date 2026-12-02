#!/usr/bin/env python3
"""Print HEARTBEAT and NAMED_VALUE_INT diagnostics from the firmware."""

from __future__ import annotations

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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=15.0)
    parser.add_argument(
        "--require",
        action="append",
        default=[],
        metavar="NAME",
        help="Fail unless this NAMED_VALUE_INT name is received (repeatable)",
    )
    args = parser.parse_args()
    if args.baud <= 0 or args.duration <= 0.0:
        parser.error("--baud and --duration must be positive")
    return args


def normalized_name(value: object) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("ascii", errors="replace")
    return str(value).split("\0", 1)[0]


def main() -> int:
    args = parse_args()
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=255,
        source_component=190,
        dialect="common",
    )

    heartbeats = 0
    stats: dict[str, int] = {}
    deadline = time.monotonic() + args.duration

    print(f"Listening for diagnostics on {args.port} for {args.duration:.0f}s")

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
                heartbeats += 1
                continue

            name = normalized_name(message.name)
            stats[name] = int(message.value)
            print(f"{name}={message.value}")
    finally:
        connection.close()

    print("\n========== DIAGNOSTIC SUMMARY ==========")
    print(f"HEARTBEAT messages: {heartbeats}")
    for name, value in sorted(stats.items()):
        print(f"{name:10s}: {value}")

    failures: list[str] = []
    if heartbeats == 0:
        failures.append("no HEARTBEAT received")
    for required in args.require:
        if required not in stats:
            failures.append(f"missing statistic: {required}")

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}", file=sys.stderr)
        return 1

    print("PASS: diagnostics received")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
