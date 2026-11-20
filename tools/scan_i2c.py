#!/usr/bin/env python3
"""Display I2C bus scan results emitted by the firmware scanner image."""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass, field

from pymavlink import mavutil


@dataclass
class ScanResults:
    status: list[str] = field(default_factory=list)
    stats: dict[str, int] = field(default_factory=dict)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read I2C scanner STATUSTEXT messages over MAVLink"
    )
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument(
        "--require-device",
        action="append",
        default=[],
        metavar="I2C0:0x68",
        help="Fail unless this bus:address was reported (repeatable)",
    )
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for the board heartbeat",
    )
    return parser.parse_args()


def wait_for_heartbeat(master: mavutil.mavfile, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        message = master.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if message is not None:
            return True
    return False


def collect(master: mavutil.mavfile, duration: float) -> ScanResults:
    results = ScanResults()
    deadline = time.monotonic() + duration

    while time.monotonic() < deadline:
        message = master.recv_match(
            type=["STATUSTEXT", "NAMED_VALUE_INT"],
            blocking=True,
            timeout=1.0,
        )
        if message is None:
            continue

        if message.get_type() == "STATUSTEXT":
            text = bytes(message.text).split(b"\x00", 1)[0]
            decoded = text.decode("ascii", errors="replace")
            results.status.append(decoded)
            print(decoded)
        else:
            name = bytes(message.name).split(b"\x00", 1)[0].decode(
                "ascii", errors="replace"
            )
            results.stats[name] = int(message.value)

    return results


def main() -> int:
    args = parse_args()

    master = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        autoreconnect=False,
    )

    if not wait_for_heartbeat(master, args.heartbeat_timeout):
        print("FAIL: no HEARTBEAT received", file=sys.stderr)
        return 1

    print(f"Listening for I2C scan results on {args.port} for {args.duration:.0f}s")
    results = collect(master, args.duration)

    print("\n========== I2C SCAN SUMMARY ==========")
    for name, value in sorted(results.stats.items()):
        print(f"{name:<12} {value}")

    failures: list[str] = []
    if not results.status:
        failures.append("no STATUSTEXT messages were received")

    for requirement in args.require_device:
        bus, separator, address = requirement.partition(":")
        if not separator or not address:
            failures.append(f"malformed --require-device value: {requirement}")
            continue
        expected = f"{bus} {address}".lower()
        observed = {line.lower() for line in results.status}
        if expected not in observed:
            failures.append(f"expected device not found: {requirement}")

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}")
        return 1

    print("PASS: I2C scan results received")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
