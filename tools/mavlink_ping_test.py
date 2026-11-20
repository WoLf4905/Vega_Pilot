#!/usr/bin/env python3

"""Perform one addressed MAVLink PING round trip with the firmware."""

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


HOST_SYSTEM_ID = 255
HOST_COMPONENT_ID = 190


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--system-id", type=int, default=1)
    parser.add_argument("--component-id", type=int, default=1)
    parser.add_argument("--sequence", type=int, default=42)
    parser.add_argument("--heartbeat-timeout", type=float, default=15.0)
    parser.add_argument("--response-timeout", type=float, default=5.0)
    args = parser.parse_args()

    if args.baud <= 0:
        parser.error("--baud must be positive")
    if args.heartbeat_timeout <= 0.0 or args.response_timeout <= 0.0:
        parser.error("timeouts must be positive")
    if not 0 <= args.sequence <= 0xFFFFFFFF:
        parser.error("--sequence must fit in uint32")
    return args


def run(args: argparse.Namespace) -> int:
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=HOST_SYSTEM_ID,
        source_component=HOST_COMPONENT_ID,
        dialect="common",
    )

    try:
        print(f"Connected to {args.port} at {args.baud} baud")
        print("Waiting for ARIES V3 HEARTBEAT...")

        heartbeat = connection.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=args.heartbeat_timeout,
        )
        if heartbeat is None:
            print("FAIL: no HEARTBEAT received", file=sys.stderr)
            return 1

        if (
            heartbeat.get_srcSystem() != args.system_id
            or heartbeat.get_srcComponent() != args.component_id
        ):
            print("FAIL: HEARTBEAT came from an unexpected source", file=sys.stderr)
            return 1

        request_timestamp = time.monotonic_ns() // 1000
        connection.mav.ping_send(
            request_timestamp,
            args.sequence,
            args.system_id,
            args.component_id,
        )

        deadline = time.monotonic() + args.response_timeout
        response = None
        while time.monotonic() < deadline:
            candidate = connection.recv_match(
                type="PING",
                blocking=True,
                timeout=max(0.0, deadline - time.monotonic()),
            )
            if candidate is None:
                break
            if (
                int(candidate.time_usec) == request_timestamp
                and int(candidate.seq) == args.sequence
            ):
                response = candidate
                break

        if response is None:
            print("FAIL: no matching PING response received", file=sys.stderr)
            return 1

        valid = (
            response.get_srcSystem() == args.system_id
            and response.get_srcComponent() == args.component_id
            and int(response.target_system) == HOST_SYSTEM_ID
            and int(response.target_component) == HOST_COMPONENT_ID
        )
        if not valid:
            print("FAIL: PING response fields did not match", file=sys.stderr)
            return 1

        print(
            "PASS: MAVLink PING round trip from "
            f"{response.get_srcSystem()}/{response.get_srcComponent()}"
        )
        return 0
    finally:
        connection.close()


def main() -> int:
    args = parse_args()
    try:
        return run(args)
    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
