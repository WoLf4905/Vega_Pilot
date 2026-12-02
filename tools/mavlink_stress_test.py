#!/usr/bin/env python3

"""Full-duplex MAVLink stress test for the current firmware.

The test sends addressed PING messages while receiving PING responses,
HEARTBEAT messages, and transport statistics. Optional CRC-corrupt packets
exercise parser recovery without requiring a separate echo firmware.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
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
BOARD_SYSTEM_ID = 1
BOARD_COMPONENT_ID = 1


@dataclass
class Results:
    sent: int = 0
    corrupt_sent: int = 0
    responses: int = 0
    invalid_responses: int = 0
    heartbeats: int = 0
    gps_messages: int = 0
    unexpected_messages: int = 0
    bad_data: int = 0
    latencies_ms: list[float] = field(default_factory=list)
    stats: dict[str, int] = field(default_factory=dict)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument(
        "--ping-rate",
        type=float,
        default=20.0,
        help="Addressed PING requests per second",
    )
    parser.add_argument(
        "--corrupt-rate",
        type=float,
        default=2.0,
        help="Additional CRC-corrupt MAVLink frames per second",
    )
    parser.add_argument(
        "--response-timeout",
        type=float,
        default=3.0,
        help="Seconds to drain responses after transmission stops",
    )
    parser.add_argument(
        "--startup-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for the first board HEARTBEAT before transmitting",
    )
    parser.add_argument(
        "--max-loss-percent",
        type=float,
        default=0.0,
        help="Maximum permitted missing PING responses",
    )
    parser.add_argument(
        "--max-bad-data",
        type=int,
        default=None,
        help="Fail if more than this many undecodable MAVLink frames are seen",
    )
    parser.add_argument(
        "--require-stats",
        action="store_true",
        help="Fail unless NAMED_VALUE_INT statistics are received",
    )
    parser.add_argument(
        "--require-gps",
        action="store_true",
        help="Fail unless GPS_RAW_INT traffic is received concurrently",
    )
    args = parser.parse_args()

    if args.baud <= 0:
        parser.error("--baud must be positive")
    if args.duration <= 0.0:
        parser.error("--duration must be positive")
    if args.ping_rate <= 0.0:
        parser.error("--ping-rate must be positive")
    if args.corrupt_rate < 0.0:
        parser.error("--corrupt-rate cannot be negative")
    if args.response_timeout <= 0.0 or args.startup_timeout <= 0.0:
        parser.error("timeouts must be positive")
    if not 0.0 <= args.max_loss_percent <= 100.0:
        parser.error("--max-loss-percent must be between 0 and 100")
    if args.max_bad_data is not None and args.max_bad_data < 0:
        parser.error("--max-bad-data cannot be negative")

    return args


def stat_name(value: object) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("ascii", errors="replace")
    return str(value).split("\0", 1)[0]


def send_ping(connection: object, sequence: int) -> tuple[int, int]:
    timestamp_us = time.monotonic_ns() // 1000
    connection.mav.ping_send(
        timestamp_us,
        sequence,
        BOARD_SYSTEM_ID,
        BOARD_COMPONENT_ID,
    )
    return sequence, timestamp_us


def send_corrupt_ping(connection: object, sequence: int) -> None:
    timestamp_us = time.monotonic_ns() // 1000
    message = connection.mav.ping_encode(
        timestamp_us,
        sequence,
        BOARD_SYSTEM_ID,
        BOARD_COMPONENT_ID,
    )
    packet = bytearray(message.pack(connection.mav))
    if len(packet) >= 2:
        packet[-1] ^= 0xA5
    connection.write(packet)


def process_message(
    message: object,
    pending: dict[tuple[int, int], float],
    results: Results,
) -> None:
    message_type = message.get_type()

    if message_type == "BAD_DATA":
        results.bad_data += 1
        return

    if message_type == "HEARTBEAT":
        if (
            message.get_srcSystem() == BOARD_SYSTEM_ID
            and message.get_srcComponent() == BOARD_COMPONENT_ID
        ):
            results.heartbeats += 1
        else:
            results.unexpected_messages += 1
        return

    if message_type == "NAMED_VALUE_INT":
        results.stats[stat_name(message.name)] = int(message.value)
        return

    if message_type == "GPS_RAW_INT":
        results.gps_messages += 1
        return

    if message_type != "PING":
        return

    key = (int(message.seq), int(message.time_usec))
    sent_at = pending.pop(key, None)
    valid = (
        sent_at is not None
        and message.get_srcSystem() == BOARD_SYSTEM_ID
        and message.get_srcComponent() == BOARD_COMPONENT_ID
        and int(message.target_system) == HOST_SYSTEM_ID
        and int(message.target_component) == HOST_COMPONENT_ID
    )

    if not valid:
        results.invalid_responses += 1
        return

    results.responses += 1
    results.latencies_ms.append((time.monotonic() - sent_at) * 1000.0)


def run_test(args: argparse.Namespace) -> int:
    results = Results()
    pending: dict[tuple[int, int], float] = {}
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=HOST_SYSTEM_ID,
        source_component=HOST_COMPONENT_ID,
        dialect="common",
    )

    print(
        f"Waiting up to {args.startup_timeout:.1f}s for the board HEARTBEAT "
        "before transmitting..."
    )
    heartbeat = connection.recv_match(
        type="HEARTBEAT",
        blocking=True,
        timeout=args.startup_timeout,
    )
    if heartbeat is None:
        connection.close()
        print("FAIL: no startup HEARTBEAT received", file=sys.stderr)
        return 1
    if (
        heartbeat.get_srcSystem() != BOARD_SYSTEM_ID
        or heartbeat.get_srcComponent() != BOARD_COMPONENT_ID
    ):
        connection.close()
        print("FAIL: startup HEARTBEAT came from an unexpected source", file=sys.stderr)
        return 1

    results.heartbeats = 1

    ping_interval = 1.0 / args.ping_rate
    corrupt_interval = (
        1.0 / args.corrupt_rate if args.corrupt_rate > 0.0 else float("inf")
    )
    started = time.monotonic()
    transmit_deadline = started + args.duration
    drain_deadline = transmit_deadline + args.response_timeout
    next_ping = started
    next_corrupt = started + corrupt_interval
    sequence = 0

    print(
        f"Testing {args.port} at {args.baud} baud for {args.duration:.1f}s "
        f"({args.ping_rate:.1f} PING/s, {args.corrupt_rate:.1f} corrupt/s)"
    )

    try:
        while time.monotonic() < drain_deadline:
            now = time.monotonic()

            if now < transmit_deadline:
                while now >= next_ping:
                    key = send_ping(connection, sequence)
                    pending[key] = time.monotonic()
                    results.sent += 1
                    sequence = (sequence + 1) & 0xFFFFFFFF
                    next_ping += ping_interval

                while now >= next_corrupt:
                    send_corrupt_ping(connection, sequence)
                    results.corrupt_sent += 1
                    sequence = (sequence + 1) & 0xFFFFFFFF
                    next_corrupt += corrupt_interval

            message = connection.recv_match(blocking=False)
            if message is not None:
                process_message(message, pending, results)
            else:
                time.sleep(0.001)

            if now >= transmit_deadline and not pending:
                # Continue briefly for HEARTBEAT/statistics, but no need to wait
                # the full response timeout once every PING has returned.
                drain_deadline = min(drain_deadline, now + 0.25)
    finally:
        connection.close()

    missing = results.sent - results.responses
    loss_percent = (100.0 * missing / results.sent) if results.sent else 100.0

    print("\n========== MAVLINK STRESS SUMMARY ==========")
    print(f"PING requests:          {results.sent}")
    print(f"PING responses:         {results.responses}")
    print(f"Missing responses:      {missing} ({loss_percent:.3f}%)")
    print(f"Invalid responses:      {results.invalid_responses}")
    print(f"Corrupt frames sent:    {results.corrupt_sent}")
    print(f"Bad MAVLink frames:     {results.bad_data}")
    print(f"HEARTBEAT messages:     {results.heartbeats}")
    print(f"GPS_RAW_INT messages:   {results.gps_messages}")

    if results.latencies_ms:
        ordered = sorted(results.latencies_ms)
        p95_index = min(len(ordered) - 1, int(len(ordered) * 0.95))
        print(f"PING latency mean:      {sum(ordered) / len(ordered):.2f} ms")
        print(f"PING latency p95:       {ordered[p95_index]:.2f} ms")
        print(f"PING latency max:       {ordered[-1]:.2f} ms")

    if results.stats:
        print("Transport/protocol stats:")
        for name, value in sorted(results.stats.items()):
            print(f"  {name:10s} {value}")

    failures: list[str] = []
    if results.sent == 0:
        failures.append("no PING requests were sent")
    if loss_percent > args.max_loss_percent:
        failures.append(
            f"PING loss {loss_percent:.3f}% exceeds {args.max_loss_percent:.3f}%"
        )
    if results.invalid_responses != 0:
        failures.append("invalid PING responses were received")
    if (
        args.max_bad_data is not None
        and results.bad_data > args.max_bad_data
    ):
        failures.append(
            f"{results.bad_data} bad MAVLink frames exceed "
            f"{args.max_bad_data}"
        )
    if results.heartbeats == 0:
        failures.append("no board HEARTBEAT was received")
    if args.require_stats and not results.stats:
        failures.append("no transport statistics were received")
    if args.require_gps and results.gps_messages == 0:
        failures.append("no concurrent GPS_RAW_INT messages were received")

    if failures:
        for failure in failures:
            print(f"FAIL: {failure}", file=sys.stderr)
        return 1

    print("PASS: full-duplex MAVLink stress test")
    return 0


def main() -> int:
    args = parse_args()
    try:
        return run_test(args)
    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
