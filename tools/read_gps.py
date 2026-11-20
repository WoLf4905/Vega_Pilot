#!/usr/bin/env python3

"""Verify UART2 u-blox configuration and MAVLink GPS_RAW_INT output."""

import argparse
import statistics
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


GPS_STATES = {
    0: "OFF",
    1: "CONFIG_PROTOCOL",
    2: "WAIT_PROTOCOL_ACK",
    3: "CONFIG_NAVIGATION",
    4: "WAIT_NAVIGATION_ACK",
    5: "CONFIG_BAUD",
    6: "WAIT_BAUD_SWITCH",
    7: "WAIT_DATA",
    8: "RUNNING",
    9: "RECOVERY_DELAY",
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument(
        "--require-fix",
        action="store_true",
        help="Fail unless at least one 3D-or-better fix is received",
    )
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
    deadline = time.monotonic() + args.duration
    gps_count = 0
    fix_count = 0
    previous_gps_time = None
    intervals: list[float] = []
    stats: dict[str, int] = {}

    print(f"Listening for GPS_RAW_INT on {args.port} for {args.duration:.1f}s")

    try:
        while time.monotonic() < deadline:
            message = connection.recv_match(
                type=["GPS_RAW_INT", "NAMED_VALUE_INT", "HEARTBEAT"],
                blocking=True,
                timeout=min(2.0, max(0.0, deadline - time.monotonic())),
            )
            if message is None:
                continue

            if message.get_type() == "NAMED_VALUE_INT":
                name = normalized_name(message.name)
                if name.startswith("GPS_"):
                    stats[name] = int(message.value)
                    if name == "GPS_STATE":
                        state_name = GPS_STATES.get(int(message.value), "UNKNOWN")
                        print(f"GPS_STATE={message.value} ({state_name})")
                    else:
                        print(f"{name}={message.value}")
                continue

            if message.get_type() != "GPS_RAW_INT":
                continue

            now = time.monotonic()
            if previous_gps_time is not None:
                intervals.append(now - previous_gps_time)
            previous_gps_time = now
            gps_count += 1
            if int(message.fix_type) >= 3:
                fix_count += 1

            print(
                f"GPS #{gps_count}: fix={message.fix_type}, "
                f"sat={message.satellites_visible}, "
                f"lat={message.lat / 1e7:.7f}, "
                f"lon={message.lon / 1e7:.7f}, "
                f"alt_msl={message.alt / 1000.0:.3f} m, "
                f"hacc={message.h_acc / 1000.0:.3f} m"
            )
    finally:
        connection.close()

    print("\n========== GPS SUMMARY ==========")
    print(f"GPS_RAW_INT messages: {gps_count}")
    print(f"3D-or-better fixes:   {fix_count}")
    if intervals:
        print(f"Mean output rate:     {1.0 / statistics.mean(intervals):.2f} Hz")
        print(f"Maximum interval:     {max(intervals) * 1000.0:.2f} ms")
    for name, value in sorted(stats.items()):
        print(f"{name:10s}: {value}")

    failures: list[str] = []
    if gps_count == 0:
        failures.append("no GPS_RAW_INT messages received")
    if stats.get("GPS_STATE") not in (None, 8):
        failures.append(
            f"GPS service is {GPS_STATES.get(stats['GPS_STATE'], 'UNKNOWN')}"
        )
    if stats.get("GPS_CRC", 0) != 0:
        failures.append(f"GPS parser reported {stats['GPS_CRC']} CRC errors")
    if stats.get("GPS_RX") == 0:
        failures.append("UART2 received zero bytes; check GPS power and TX/RX wiring")
    if stats.get("GPS_ERR", 0) != 0:
        failures.append(f"UART2 reported {stats['GPS_ERR']} line errors")
    if args.require_fix and fix_count == 0:
        failures.append("no 3D-or-better GPS fix received")

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}", file=sys.stderr)
        return 1

    print("PASS: UBX GPS data received and forwarded over MAVLink")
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
