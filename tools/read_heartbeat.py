#!/usr/bin/env python3

"""Verify periodic HEARTBEAT messages from the ARIES V3 firmware."""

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
    parser.add_argument("--count", type=int, default=5)
    parser.add_argument("--timeout", type=float, default=5.0)
    parser.add_argument("--system-id", type=int, default=1)
    parser.add_argument("--component-id", type=int, default=1)
    args = parser.parse_args()

    if args.baud <= 0 or args.count <= 0 or args.timeout <= 0.0:
        parser.error("--baud, --count and --timeout must be positive")
    return args


def run(args: argparse.Namespace) -> int:
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        dialect="common",
    )
    previous_time = None
    received_count = 0

    print(f"Listening on {args.port} at {args.baud} baud")
    print("Waiting for HEARTBEAT messages...")

    try:
        while received_count < args.count:
            message = connection.recv_match(
                type="HEARTBEAT",
                blocking=True,
                timeout=args.timeout,
            )

            if message is None:
                print("Timeout waiting for the next HEARTBEAT.", file=sys.stderr)
                return 1

            if (
                message.get_srcSystem() != args.system_id
                or message.get_srcComponent() != args.component_id
            ):
                print(
                    "Ignoring HEARTBEAT from unexpected source "
                    f"{message.get_srcSystem()}/{message.get_srcComponent()}"
                )
                continue

            current_time = time.monotonic()
            received_count += 1

            print(f"HEARTBEAT #{received_count}")
            print(f"System ID:       {message.get_srcSystem()}")
            print(f"Component ID:    {message.get_srcComponent()}")
            print(f"Vehicle type:    {message.type}")
            print(f"System status:   {message.system_status}")

            if previous_time is not None:
                print(f"Interval:        {current_time - previous_time:.4f} seconds")

            print("-----------------------------------")
            previous_time = current_time
    finally:
        connection.close()

    print(f"PASS: received {received_count}/{args.count} HEARTBEAT messages")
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
