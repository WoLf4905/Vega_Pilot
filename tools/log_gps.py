#!/usr/bin/env python3
"""Capture and validate GPS_RAW_INT samples from the ARIES V3 firmware.

Each run writes:
  samples.csv   one row per GPS_RAW_INT message
  summary.json  timing, fix, accuracy, diagnostics, thresholds, verdict

The same command is used for the indoor baseline (no fix expected) and for the
open-sky validation run (add --require-fix). A capture that is interrupted with
Ctrl+C is written for inspection but always fails validation.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
import time
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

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

CSV_FIELDS = [
    "index",
    "utc_time",
    "elapsed_s",
    "interval_ms",
    "fix_type",
    "satellites",
    "lat_deg",
    "lon_deg",
    "alt_msl_m",
    "alt_ellipsoid_m",
    "h_acc_m",
    "v_acc_m",
    "ground_speed_m_s",
    "course_deg",
    "vel_acc_m_s",
    "hdg_acc_deg",
    "boot_time_us",
]


@dataclass
class Sample:
    utc_time: str
    elapsed_s: float
    interval_ms: float | None
    fix_type: int
    satellites: int
    lat_deg: float
    lon_deg: float
    alt_msl_m: float
    alt_ellipsoid_m: float
    h_acc_m: float | None
    v_acc_m: float | None
    ground_speed_m_s: float | None
    course_deg: float | None
    vel_acc_m_s: float | None
    hdg_acc_deg: float | None
    boot_time_us: int


@dataclass
class Diagnostics:
    values: dict[str, int] = field(default_factory=dict)
    seen_running: bool = False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture and validate GPS_RAW_INT data",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=300.0)
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output directory (default: logs/gps/<UTC timestamp>)",
    )
    parser.add_argument(
        "--require-fix",
        action="store_true",
        help="Apply open-sky gates: 3D fix, satellites, accuracy, time to fix",
    )
    parser.add_argument("--min-rate-hz", type=float, default=7.0)
    parser.add_argument("--max-interval-ms", type=float, default=300.0)
    parser.add_argument("--min-sats", type=float, default=6.0)
    parser.add_argument(
        "--max-hacc-m",
        type=float,
        default=5.0,
        help="Maximum 95th-percentile horizontal accuracy with a fix",
    )
    parser.add_argument(
        "--max-time-to-first-fix",
        type=float,
        default=120.0,
        help="Seconds from tool start to first 3D-or-better fix",
    )
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for the board HEARTBEAT",
    )
    args = parser.parse_args()

    if args.baud <= 0 or args.duration <= 0.0:
        parser.error("--baud and --duration must be positive")
    if args.min_rate_hz <= 0.0 or args.max_interval_ms <= 0.0:
        parser.error("rate and interval limits must be positive")
    return args


def normalized_name(value: object) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("ascii", errors="replace")
    return str(value).split("\0", 1)[0]


def percentile(values: list[float], fraction: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return ordered[0]
    position = fraction * (len(ordered) - 1)
    lower = int(math.floor(position))
    upper = int(math.ceil(position))
    if lower == upper:
        return ordered[lower]
    weight = position - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    radius = 6371008.8
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)
    a = (
        math.sin(dphi / 2.0) ** 2
        + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2.0) ** 2
    )
    return 2.0 * radius * math.asin(min(1.0, math.sqrt(a)))


def wait_for_heartbeat(connection: mavutil.mavfile, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        message = connection.recv_match(type="HEARTBEAT", blocking=True, timeout=1.0)
        if message is not None:
            return True
    return False


def capture(
    connection: mavutil.mavfile,
    duration: float,
    writer: csv.DictWriter,
    csv_file: object,
) -> tuple[list[Sample], Diagnostics, float, bool]:
    samples: list[Sample] = []
    diagnostics = Diagnostics()
    started = time.monotonic()
    deadline = started + duration
    previous_receive: float | None = None
    last_progress = started
    index = 0
    interrupted = False

    try:
        while time.monotonic() < deadline:
            message = connection.recv_match(
                type=["GPS_RAW_INT", "NAMED_VALUE_INT", "HEARTBEAT"],
                blocking=True,
                timeout=min(2.0, max(0.0, deadline - time.monotonic())),
            )
            if message is None:
                continue

            message_type = message.get_type()

            if message_type == "NAMED_VALUE_INT":
                name = normalized_name(message.name)
                if name.startswith("GPS_"):
                    diagnostics.values[name] = int(message.value)
                    if name == "GPS_STATE" and int(message.value) == 8:
                        diagnostics.seen_running = True
                continue

            if message_type != "GPS_RAW_INT":
                continue

            now = time.monotonic()
            elapsed = now - started
            interval_ms = (
                None
                if previous_receive is None
                else (now - previous_receive) * 1000.0
            )
            previous_receive = now
            index += 1

            h_acc_raw = getattr(message, "h_acc", 0xFFFF)
            v_acc_raw = getattr(message, "v_acc", 0xFFFF)
            vel_acc_raw = getattr(message, "vel_acc", 0xFFFF)
            hdg_acc_raw = getattr(message, "hdg_acc", 0xFFFF)
            alt_ellipsoid = getattr(message, "alt_ellipsoid", 0)

            h_acc = None if h_acc_raw == 0xFFFF else h_acc_raw / 1000.0
            v_acc = None if v_acc_raw == 0xFFFF else v_acc_raw / 1000.0
            speed = None if message.vel == 0xFFFF else message.vel / 100.0
            course = None if message.cog == 0xFFFF else message.cog / 100.0
            vel_acc = None if vel_acc_raw == 0xFFFF else vel_acc_raw / 100.0
            hdg_acc = None if hdg_acc_raw == 0xFFFF else hdg_acc_raw / 1e5
            boot_time_us = int(message.time_usec)

            sample = Sample(
                utc_time=datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
                elapsed_s=elapsed,
                interval_ms=interval_ms,
                fix_type=int(message.fix_type),
                satellites=int(message.satellites_visible),
                lat_deg=message.lat / 1e7,
                lon_deg=message.lon / 1e7,
                alt_msl_m=message.alt / 1000.0,
                alt_ellipsoid_m=alt_ellipsoid / 1000.0,
                h_acc_m=h_acc,
                v_acc_m=v_acc,
                ground_speed_m_s=speed,
                course_deg=course,
                vel_acc_m_s=vel_acc,
                hdg_acc_deg=hdg_acc,
                boot_time_us=int(message.time_usec),
            )
            samples.append(sample)

            writer.writerow(
                {
                    "index": index,
                    "utc_time": sample.utc_time,
                    "elapsed_s": f"{sample.elapsed_s:.3f}",
                    "interval_ms": (
                        "" if interval_ms is None else f"{interval_ms:.3f}"
                    ),
                    "fix_type": sample.fix_type,
                    "satellites": sample.satellites,
                    "lat_deg": f"{sample.lat_deg:.7f}",
                    "lon_deg": f"{sample.lon_deg:.7f}",
                    "alt_msl_m": f"{sample.alt_msl_m:.3f}",
                    "alt_ellipsoid_m": f"{sample.alt_ellipsoid_m:.3f}",
                    "h_acc_m": "" if h_acc is None else f"{h_acc:.3f}",
                    "v_acc_m": "" if v_acc is None else f"{v_acc:.3f}",
                    "ground_speed_m_s": "" if speed is None else f"{speed:.2f}",
                    "course_deg": "" if course is None else f"{course:.2f}",
                    "vel_acc_m_s": "" if vel_acc is None else f"{vel_acc:.2f}",
                    "hdg_acc_deg": "" if hdg_acc is None else f"{hdg_acc:.5f}",
                    "boot_time_us": boot_time_us,
                }
            )

            if now - last_progress >= 10.0:
                last_progress = now
                print(
                    f"  {elapsed:6.1f}s  fix={sample.fix_type} "
                    f"sats={sample.satellites:2d} "
                    f"hacc={'-' if h_acc is None else f'{h_acc:5.2f} m'}"
                )
    except KeyboardInterrupt:
        interrupted = True
        print("\nCapture interrupted; writing partial results")

    csv_file.flush()
    return samples, diagnostics, time.monotonic() - started, interrupted


def summarize(
    samples: list[Sample],
    diagnostics: Diagnostics,
    actual_duration: float,
    args: argparse.Namespace,
    interrupted: bool,
) -> dict[str, object]:
    intervals = [
        sample.interval_ms for sample in samples if sample.interval_ms is not None
    ]
    fixed = [sample for sample in samples if sample.fix_type >= 3]
    fixed_hacc = [
        sample.h_acc_m for sample in fixed if sample.h_acc_m is not None
    ]
    fixed_sats = [float(sample.satellites) for sample in fixed]
    fix_counts = Counter(sample.fix_type for sample in samples)
    first_fix = fixed[0].elapsed_s if fixed else None

    rate_hz = 1.0 / (statistics.mean(intervals) / 1000.0) if intervals else 0.0
    p95_interval = percentile(intervals, 0.95)
    median_sats = statistics.median(fixed_sats) if fixed_sats else None
    p95_hacc = percentile(fixed_hacc, 0.95)

    path_m = 0.0
    max_distance_m = 0.0
    if len(fixed) >= 2:
        origin = fixed[0]
        for previous, current in zip(fixed, fixed[1:]):
            step = haversine_m(
                previous.lat_deg,
                previous.lon_deg,
                current.lat_deg,
                current.lon_deg,
            )
            path_m += step
            max_distance_m = max(
                max_distance_m,
                haversine_m(
                    origin.lat_deg, origin.lon_deg, current.lat_deg, current.lon_deg
                ),
            )

    failures: list[str] = []
    if interrupted:
        failures.append("capture was interrupted before the requested duration")
    if not samples:
        failures.append("no GPS_RAW_INT messages received")
    if not diagnostics.seen_running:
        failures.append("GPS service never reached RUNNING")
    if diagnostics.values.get("GPS_CRC", 0) != 0:
        failures.append(
            f"GPS parser reported {diagnostics.values['GPS_CRC']} CRC errors"
        )
    if diagnostics.values.get("GPS_RX", 0) == 0:
        failures.append("GPS UART received zero bytes")
    if diagnostics.values.get("GPS_ERR", 0) != 0:
        failures.append(
            f"GPS UART reported {diagnostics.values['GPS_ERR']} line errors"
        )
    if rate_hz < args.min_rate_hz:
        failures.append(
            f"output rate {rate_hz:.2f} Hz is below {args.min_rate_hz:.2f} Hz"
        )
    if p95_interval is not None and p95_interval > args.max_interval_ms:
        failures.append(
            f"95th-percentile interval {p95_interval:.1f} ms exceeds "
            f"{args.max_interval_ms:.1f} ms"
        )
    if args.require_fix:
        if not fixed:
            failures.append("no 3D-or-better fix was received")
        else:
            if first_fix is not None and first_fix > args.max_time_to_first_fix:
                failures.append(
                    f"first fix took {first_fix:.1f}s, limit is "
                    f"{args.max_time_to_first_fix:.1f}s"
                )
            if median_sats is not None and median_sats < args.min_sats:
                failures.append(
                    f"median satellites {median_sats:.1f} is below "
                    f"{args.min_sats:.1f}"
                )
            if p95_hacc is not None and p95_hacc > args.max_hacc_m:
                failures.append(
                    f"95th-percentile horizontal accuracy {p95_hacc:.2f} m "
                    f"exceeds {args.max_hacc_m:.2f} m"
                )

    summary: dict[str, object] = {
        "started_utc": samples[0].utc_time if samples else None,
        "duration_s": round(actual_duration, 3),
        "port": args.port,
        "baud": args.baud,
        "require_fix": args.require_fix,
        "interrupted": interrupted,
        "counts": {
            "gps_raw_int": len(samples),
            "fixed_3d_or_better": len(fixed),
            "fix_type_histogram": {str(key): value for key, value in sorted(fix_counts.items())},
        },
        "timing": {
            "rate_hz": round(rate_hz, 3),
            "mean_interval_ms": (
                round(statistics.mean(intervals), 3) if intervals else None
            ),
            "p95_interval_ms": round(p95_interval, 3) if p95_interval else None,
            "max_interval_ms": round(max(intervals), 3) if intervals else None,
        },
        "fix": {
            "first_fix_elapsed_s": round(first_fix, 3) if first_fix is not None else None,
            "median_satellites": median_sats,
            "min_satellites": min(fixed_sats) if fixed_sats else None,
            "max_satellites": max(fixed_sats) if fixed_sats else None,
        },
        "accuracy": {
            "p95_h_acc_m": round(p95_hacc, 3) if p95_hacc is not None else None,
            "median_h_acc_m": (
                round(statistics.median(fixed_hacc), 3) if fixed_hacc else None
            ),
            "max_h_acc_m": round(max(fixed_hacc), 3) if fixed_hacc else None,
        },
        "stationary": {
            "path_length_m": round(path_m, 2),
            "max_distance_from_first_fix_m": round(max_distance_m, 2),
        },
        "diagnostics": dict(sorted(diagnostics.values.items())),
        "thresholds": {
            "min_rate_hz": args.min_rate_hz,
            "max_interval_ms": args.max_interval_ms,
            "min_sats": args.min_sats,
            "max_hacc_m": args.max_hacc_m,
            "max_time_to_first_fix_s": args.max_time_to_first_fix,
        },
        "validation": {
            "passed": not failures,
            "failures": failures,
        },
    }
    return summary


def print_summary(summary: dict[str, object], paths: list[Path]) -> None:
    counts = summary["counts"]
    timing = summary["timing"]
    fix = summary["fix"]
    accuracy = summary["accuracy"]
    stationary = summary["stationary"]
    diagnostics = summary["diagnostics"]
    validation = summary["validation"]

    assert isinstance(counts, dict)
    assert isinstance(timing, dict)
    assert isinstance(fix, dict)
    assert isinstance(accuracy, dict)
    assert isinstance(stationary, dict)
    assert isinstance(diagnostics, dict)
    assert isinstance(validation, dict)

    print("\n========== GPS CAPTURE SUMMARY ==========")
    print(f"Duration:              {summary['duration_s']} s")
    if summary.get("interrupted"):
        print("Capture:               interrupted (partial data)")
    print(f"GPS_RAW_INT messages:  {counts['gps_raw_int']}")
    print(f"3D-or-better fixes:    {counts['fixed_3d_or_better']}")
    print(f"Fix type histogram:    {counts['fix_type_histogram']}")
    print(f"Output rate:           {timing['rate_hz']} Hz")
    print(f"95th interval:         {timing['p95_interval_ms']} ms")
    print(f"Maximum interval:      {timing['max_interval_ms']} ms")
    if fix["first_fix_elapsed_s"] is not None:
        print(f"First fix after:       {fix['first_fix_elapsed_s']} s")
        print(f"Median satellites:     {fix['median_satellites']}")
    if accuracy["p95_h_acc_m"] is not None:
        print(f"Median h accuracy:     {accuracy['median_h_acc_m']} m")
        print(f"95th h accuracy:       {accuracy['p95_h_acc_m']} m")
        print(f"Stationary path:       {stationary['path_length_m']} m")
        print(
            "Max distance from fix: "
            f"{stationary['max_distance_from_first_fix_m']} m"
        )
    for name, value in diagnostics.items():
        print(f"{name:10s}: {value}")

    print("\nFiles:")
    for path in paths:
        print(f"  {path}")

    if validation["passed"]:
        print("\nPASS: GPS capture satisfied all selected gates")
    else:
        print("\nFAIL: GPS capture did not satisfy all selected gates", file=sys.stderr)
        for failure in validation["failures"]:
            print(f"  - {failure}", file=sys.stderr)


def main() -> int:
    args = parse_args()

    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output = args.output or Path("logs/gps") / timestamp
    output.mkdir(parents=True, exist_ok=True)
    csv_path = output / "samples.csv"
    json_path = output / "summary.json"

    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=255,
        source_component=190,
        dialect="common",
    )

    try:
        if not wait_for_heartbeat(connection, args.heartbeat_timeout):
            print("FAIL: no board HEARTBEAT received", file=sys.stderr)
            return 1

        print(
            f"Capturing GPS on {args.port} for {args.duration:.0f}s "
            f"({'open-sky gates' if args.require_fix else 'baseline'})"
        )

        with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
            writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
            writer.writeheader()
            samples, diagnostics, actual_duration, interrupted = capture(
                connection, args.duration, writer, csv_file
            )

    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2
    finally:
        connection.close()

    summary = summarize(samples, diagnostics, actual_duration, args, interrupted)
    json_path.write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )

    print_summary(summary, [csv_path, json_path])

    return 0 if summary["validation"]["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
