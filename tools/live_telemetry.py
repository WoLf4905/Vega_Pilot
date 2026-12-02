#!/usr/bin/env python3
"""Live GPS and MAVLink/UART link-quality logger.

Receives GPS_RAW_INT, HEARTBEAT, NAMED_VALUE_INT, PING, and RADIO_STATUS
messages from the ARIES V3 telemetry link. Prints a live GPS/link line once per
second and writes gps.csv, link.csv, stats.csv, and summary.json.

The telemetry bring-up image keeps GPS on UART1 and sends MAVLink on UART2 at
57600 baud:

    build/telemetry_uart2/firmware_telemetry_uart2.bin

Typical use:

    tools/.venv/bin/python tools/live_telemetry.py \
        --port /dev/ttyUSB1 --baud 57600 --ping-rate 10

Press Ctrl+C to stop and write the summary. Use --duration for an unattended
run.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
import time
from collections import Counter, deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path

# The firmware emits MAVLink 2. Force the v20 dialect so GPS_RAW_INT extension
# fields (h_acc, v_acc, alt_ellipsoid, and so on) are decoded.
os.environ["MAVLINK20"] = "1"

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

FIX_NAMES = {
    0: "NO_FIX",
    1: "NO_FIX",
    2: "2D",
    3: "3D",
    4: "DGPS",
    5: "RTK_FLOAT",
    6: "RTK_FIXED",
}

STAT_NAMES = [
    "RX_BYTES",
    "RX_BUFFER",
    "TX_BYTES",
    "RX_OVFL",
    "RX_ERROR",
    "TX_FULL",
    "MAV_OK",
    "MAV_CRC",
    "GPS_STATE",
    "GPS_BAUD",
    "GPS_PVT",
    "GPS_RX",
    "GPS_CRC",
    "GPS_ERR",
    "GPS_TO",
]

COUNTER_STATS = [
    "RX_BYTES",
    "TX_BYTES",
    "RX_OVFL",
    "RX_ERROR",
    "TX_FULL",
    "MAV_OK",
    "MAV_CRC",
    "GPS_PVT",
    "GPS_RX",
    "GPS_CRC",
    "GPS_ERR",
    "GPS_TO",
]

GPS_CSV_FIELDS = [
    "index",
    "utc_time",
    "elapsed_s",
    "interval_ms",
    "fix_type",
    "fix_name",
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
    "time_usec",
    "seq",
    "arrival_gap_est",
]

LINK_CSV_FIELDS = [
    "utc_time",
    "elapsed_s",
    "gps_rate_hz",
    "gps_received",
    "gps_arrival_gap_est",
    "gps_arrival_gap_percent",
    "gps_age_ms",
    "gps_fix",
    "gps_fix_name",
    "gps_sats",
    "gps_lat_deg",
    "gps_lon_deg",
    "gps_alt_msl_m",
    "gps_h_acc_m",
    "ping_sent",
    "ping_responses",
    "ping_pending",
    "ping_missing",
    "ping_loss_percent",
    "ping_rtt_last_ms",
    "ping_rtt_p95_ms",
    "board_seq_received",
    "board_seq_gaps",
    "board_seq_loss_percent",
    "bad_data",
    "mav_packets_received",
    "mav_bytes_received",
    "mav_packets_sent",
    "mav_bytes_sent",
    "mav_receive_errors",
    "stats_boot_ms",
    "rx_bytes",
    "tx_bytes",
    "rx_error",
    "rx_ovfl",
    "tx_full",
    "mav_ok",
    "mav_crc",
    "gps_pvt",
    "gps_state",
    "gps_state_name",
    "gps_crc",
    "gps_err",
    "rx_error_delta",
    "rx_ovfl_delta",
    "tx_full_delta",
    "mav_crc_delta",
    "gps_crc_delta",
    "gps_err_delta",
    "rssi",
    "noise",
    "remrssi",
    "remnoise",
    "txbuf",
    "radio_rxerrors",
]


@dataclass
class StatsSnapshot:
    boot_ms: int
    elapsed_s: float
    utc_time: str
    values: dict[str, int]
    gps_count: int
    board_seq_gaps: int


@dataclass
class Results:
    started_monotonic: float
    started_utc: str
    sent: int = 0
    responses: int = 0
    invalid_responses: int = 0
    heartbeats: int = 0
    gps_count: int = 0
    latencies_ms: list[float] = field(default_factory=list)
    recent_latencies_ms: deque[float] = field(default_factory=lambda: deque(maxlen=200))
    bad_data: int = 0
    message_counts: Counter[str] = field(default_factory=Counter)
    board_seq_last: int | None = None
    board_seq_received: int = 0
    board_seq_gaps: int = 0
    board_seq_duplicates: int = 0
    board_seq_resets: int = 0
    host_receive_errors_baseline: int = 0
    stats_snapshots: list[StatsSnapshot] = field(default_factory=list)
    stats_baseline_index: int = 0
    current_stats_boot_ms: int | None = None
    current_stats_gps_count: int = 0
    current_stats_board_seq_gaps: int = 0
    current_stats: dict[str, int] = field(default_factory=dict)
    radio: dict[str, int] = field(default_factory=dict)
    radio_messages: int = 0
    last_gps: dict[str, object] | None = None
    gps_last_receive: float | None = None
    gps_recent_times: deque[float] = field(default_factory=deque)
    gps_intervals_ms: list[float] = field(default_factory=list)
    gps_missing_estimate: int = 0
    gps_fix_counts: Counter[int] = field(default_factory=Counter)
    gps_hacc_values: list[float] = field(default_factory=list)
    gps_sats_values: list[float] = field(default_factory=list)
    gps_path_m: float = 0.0
    gps_max_distance_m: float = 0.0
    gps_origin: tuple[float, float] | None = None
    gps_prev_fixed: tuple[float, float] | None = None
    pending: dict[tuple[int, int], float] = field(default_factory=dict)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def normalized_name(value: object) -> str:
    if isinstance(value, bytes):
        return value.split(b"\0", 1)[0].decode("ascii", errors="replace")
    return str(value).split("\0", 1)[0]


def fix_name(fix_type: int) -> str:
    return FIX_NAMES.get(fix_type, f"FIX_{fix_type}")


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


def loss_percent(missing: int, total: int) -> float:
    return (100.0 * missing / total) if total > 0 else 0.0


def completed_ping_missing(results: Results) -> int:
    return max(0, results.sent - results.responses - len(results.pending))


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


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Live GPS and MAVLink/UART link-quality logger",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--port", default="/dev/ttyUSB1")
    parser.add_argument("--baud", type=int, default=57600)
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Seconds to run; 0 means until Ctrl+C",
    )
    parser.add_argument(
        "--ping-rate",
        type=float,
        default=10.0,
        help="Addressed PING requests per second; 0 disables active probing",
    )
    parser.add_argument(
        "--expected-gps-rate",
        type=float,
        default=8.0,
        help="Expected GPS_RAW_INT rate for missing-sample estimation",
    )
    parser.add_argument(
        "--print-interval",
        type=float,
        default=1.0,
        help="Seconds between live lines and link.csv rows",
    )
    parser.add_argument(
        "--response-timeout",
        type=float,
        default=3.0,
        help="Seconds to wait for a PING response before giving up",
    )
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=10.0,
        help="Seconds to wait for the first board HEARTBEAT",
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=None,
        help="Output directory (default: logs/telemetry/<UTC timestamp>)",
    )
    parser.add_argument("--label", default="", help="Optional run label")
    parser.add_argument(
        "--max-loss-percent",
        type=float,
        default=1.0,
        help="Maximum permitted missing PING responses",
    )
    parser.add_argument(
        "--max-seq-loss-percent",
        type=float,
        default=1.0,
        help="Maximum permitted board MAVLink sequence loss",
    )
    parser.add_argument(
        "--max-gps-loss-percent",
        type=float,
        default=1.0,
        help="Maximum permitted GPS_RAW_INT delivery loss",
    )
    parser.add_argument(
        "--max-bad-data",
        type=int,
        default=0,
        help="Maximum permitted undecodable MAVLink frames on the host",
    )
    parser.add_argument(
        "--min-gps-rate-hz",
        type=float,
        default=7.0,
        help="Minimum acceptable GPS_RAW_INT output rate",
    )
    parser.add_argument(
        "--max-gps-age-ms",
        type=float,
        default=2000.0,
        help="Maximum age of the final GPS sample",
    )
    parser.add_argument(
        "--require-fix",
        action="store_true",
        help="Fail unless at least one 3D-or-better GPS fix is received",
    )
    args = parser.parse_args()

    if args.baud <= 0:
        parser.error("--baud must be positive")
    if args.duration < 0.0:
        parser.error("--duration cannot be negative")
    if args.ping_rate < 0.0:
        parser.error("--ping-rate cannot be negative")
    if args.expected_gps_rate <= 0.0:
        parser.error("--expected-gps-rate must be positive")
    if args.print_interval <= 0.0:
        parser.error("--print-interval must be positive")
    if args.response_timeout <= 0.0 or args.heartbeat_timeout <= 0.0:
        parser.error("timeouts must be positive")
    if not 0.0 <= args.max_loss_percent <= 100.0:
        parser.error("--max-loss-percent must be between 0 and 100")
    if not 0.0 <= args.max_seq_loss_percent <= 100.0:
        parser.error("--max-seq-loss-percent must be between 0 and 100")
    if not 0.0 <= args.max_gps_loss_percent <= 100.0:
        parser.error("--max-gps-loss-percent must be between 0 and 100")
    if args.max_bad_data < 0:
        parser.error("--max-bad-data cannot be negative")
    if args.min_gps_rate_hz <= 0.0:
        parser.error("--min-gps-rate-hz must be positive")
    if args.max_gps_age_ms <= 0.0:
        parser.error("--max-gps-age-ms must be positive")
    return args


def finalize_stats(results: Results, now: float) -> None:
    """Store the current NAMED_VALUE_INT group as one complete snapshot."""
    if not results.current_stats or results.current_stats_boot_ms is None:
        return
    results.stats_snapshots.append(
        StatsSnapshot(
            boot_ms=results.current_stats_boot_ms,
            elapsed_s=now - results.started_monotonic,
            utc_time=utc_now(),
            values=dict(results.current_stats),
            gps_count=results.current_stats_gps_count,
            board_seq_gaps=results.current_stats_board_seq_gaps,
        )
    )


def record_stats(results: Results, message: object, now: float) -> None:
    boot_ms = int(message.time_boot_ms)
    name = normalized_name(message.name)
    value = int(message.value)

    if (
        results.current_stats_boot_ms is not None
        and boot_ms < results.current_stats_boot_ms
    ):
        # The firmware restarted. Keep the old history, but start link-quality
        # deltas from the first snapshot after the restart.
        finalize_stats(results, now)
        results.stats_baseline_index = len(results.stats_snapshots)
        results.board_seq_resets += 1
        results.board_seq_last = None
        results.current_stats_boot_ms = None
        results.current_stats = {}

    if results.current_stats_boot_ms is None:
        results.current_stats_boot_ms = boot_ms
        results.current_stats = {}
        results.current_stats_gps_count = results.gps_count
        results.current_stats_board_seq_gaps = results.board_seq_gaps
    elif boot_ms != results.current_stats_boot_ms:
        finalize_stats(results, now)
        results.current_stats_boot_ms = boot_ms
        results.current_stats = {}
        results.current_stats_gps_count = results.gps_count
        results.current_stats_board_seq_gaps = results.board_seq_gaps

    results.current_stats[name] = value


def valid_stats_snapshots(results: Results) -> list[StatsSnapshot]:
    start = min(results.stats_baseline_index, len(results.stats_snapshots))
    return results.stats_snapshots[start:]


def latest_stats(results: Results) -> tuple[dict[str, int], int | None, float | None]:
    snapshots = valid_stats_snapshots(results)
    if snapshots:
        last = snapshots[-1]
        return last.values, last.boot_ms, last.elapsed_s
    return results.current_stats, results.current_stats_boot_ms, None


def stats_deltas(results: Results) -> dict[str, int]:
    snapshots = valid_stats_snapshots(results)
    if len(snapshots) < 2:
        return {}
    first = snapshots[0].values
    last = snapshots[-1].values
    deltas: dict[str, int] = {}
    for name in COUNTER_STATS:
        if name in first and name in last:
            deltas[name] = max(0, last[name] - first[name])
    return deltas


def record_gps(
    results: Results,
    message: object,
    expected_gps_rate: float,
) -> dict[str, object]:
    now = time.monotonic()
    elapsed = now - results.started_monotonic
    interval_ms: float | None = None
    missing_est = 0

    if results.gps_last_receive is not None:
        interval_ms = (now - results.gps_last_receive) * 1000.0
        results.gps_intervals_ms.append(interval_ms)
        expected_ms = 1000.0 / expected_gps_rate
        # Only count clearly large arrival gaps. USB/radio batching can stretch
        # a normal 8 Hz interval to 200-300 ms without losing a sample.
        if interval_ms > expected_ms * 2.5:
            expected_samples = int(round(interval_ms / expected_ms))
            missing_est = max(0, expected_samples - 1)
            results.gps_missing_estimate += missing_est

    results.gps_last_receive = now
    results.gps_recent_times.append(now)

    fix_type = int(message.fix_type)
    satellites = int(message.satellites_visible)
    lat_deg = message.lat / 1e7
    lon_deg = message.lon / 1e7
    alt_msl_m = message.alt / 1000.0
    alt_ellipsoid_m = getattr(message, "alt_ellipsoid", 0) / 1000.0
    h_acc_raw = getattr(message, "h_acc", 0xFFFF)
    v_acc_raw = getattr(message, "v_acc", 0xFFFF)
    vel_raw = getattr(message, "vel", 0xFFFF)
    cog_raw = getattr(message, "cog", 0xFFFF)
    vel_acc_raw = getattr(message, "vel_acc", 0xFFFF)
    hdg_acc_raw = getattr(message, "hdg_acc", 0xFFFF)

    unknown_acc = (0xFFFF, 0xFFFFFFFF)
    h_acc_m = None if h_acc_raw in unknown_acc else h_acc_raw / 1000.0
    v_acc_m = None if v_acc_raw in unknown_acc else v_acc_raw / 1000.0
    speed_m_s = None if vel_raw == 0xFFFF else vel_raw / 100.0
    course_deg = None if cog_raw == 0xFFFF else cog_raw / 100.0
    vel_acc_m_s = (
        None if vel_acc_raw in unknown_acc else vel_acc_raw / 100.0
    )
    hdg_acc_deg = (
        None if hdg_acc_raw in unknown_acc else hdg_acc_raw / 1e5
    )

    record: dict[str, object] = {
        "index": results.gps_count + 1,
        "utc_time": utc_now(),
        "elapsed_s": elapsed,
        "interval_ms": interval_ms,
        "fix_type": fix_type,
        "fix_name": fix_name(fix_type),
        "satellites": satellites,
        "lat_deg": lat_deg,
        "lon_deg": lon_deg,
        "alt_msl_m": alt_msl_m,
        "alt_ellipsoid_m": alt_ellipsoid_m,
        "h_acc_m": h_acc_m,
        "v_acc_m": v_acc_m,
        "ground_speed_m_s": speed_m_s,
        "course_deg": course_deg,
        "vel_acc_m_s": vel_acc_m_s,
        "hdg_acc_deg": hdg_acc_deg,
        "time_usec": int(message.time_usec),
        "seq": int(message.get_seq()),
        "arrival_gap_est": missing_est,
    }

    results.gps_count += 1
    results.gps_fix_counts[fix_type] += 1
    results.last_gps = record

    if fix_type >= 3:
        if h_acc_m is not None:
            results.gps_hacc_values.append(h_acc_m)
        results.gps_sats_values.append(float(satellites))
        current = (lat_deg, lon_deg)
        if results.gps_origin is None:
            results.gps_origin = current
        if results.gps_prev_fixed is not None:
            results.gps_path_m += haversine_m(
                results.gps_prev_fixed[0],
                results.gps_prev_fixed[1],
                lat_deg,
                lon_deg,
            )
        results.gps_prev_fixed = current
        if results.gps_origin is not None:
            results.gps_max_distance_m = max(
                results.gps_max_distance_m,
                haversine_m(
                    results.gps_origin[0],
                    results.gps_origin[1],
                    lat_deg,
                    lon_deg,
                ),
            )

    return record


def track_board_sequence(results: Results, message: object) -> None:
    if (
        message.get_srcSystem() != BOARD_SYSTEM_ID
        or message.get_srcComponent() != BOARD_COMPONENT_ID
    ):
        return
    msg_id = int(message.get_msgId())
    if msg_id < 0:
        return
    seq = int(message.get_seq())
    if results.board_seq_last is not None:
        if seq == results.board_seq_last:
            results.board_seq_duplicates += 1
            return
        expected = (results.board_seq_last + 1) & 0xFF
        gap = (seq - expected) & 0xFF
        if gap:
            results.board_seq_gaps += gap
    results.board_seq_last = seq
    results.board_seq_received += 1


def handle_ping(results: Results, message: object) -> None:
    key = (int(message.seq), int(message.time_usec))
    sent_at = results.pending.pop(key, None)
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
    latency_ms = (time.monotonic() - sent_at) * 1000.0
    results.responses += 1
    results.latencies_ms.append(latency_ms)
    results.recent_latencies_ms.append(latency_ms)


def update_radio(results: Results, message: object) -> None:
    results.radio_messages += 1
    for name in (
        "rssi",
        "noise",
        "remrssi",
        "remnoise",
        "txbuf",
        "rxerrors",
        "fixed",
    ):
        if hasattr(message, name):
            results.radio[name] = int(getattr(message, name))


def process_message(
    results: Results,
    message: object,
    expected_gps_rate: float,
) -> dict[str, object] | None:
    message_type = message.get_type()

    if message_type == "BAD_DATA":
        results.bad_data += 1
        return None

    results.message_counts[message_type] += 1
    track_board_sequence(results, message)

    if message_type == "HEARTBEAT":
        if (
            message.get_srcSystem() == BOARD_SYSTEM_ID
            and message.get_srcComponent() == BOARD_COMPONENT_ID
        ):
            results.heartbeats += 1
        return None

    if message_type == "GPS_RAW_INT":
        if (
            message.get_srcSystem() == BOARD_SYSTEM_ID
            and message.get_srcComponent() == BOARD_COMPONENT_ID
        ):
            return record_gps(results, message, expected_gps_rate)
        return None

    if message_type == "NAMED_VALUE_INT":
        if (
            message.get_srcSystem() == BOARD_SYSTEM_ID
            and message.get_srcComponent() == BOARD_COMPONENT_ID
        ):
            record_stats(results, message, time.monotonic())
        return None

    if message_type == "PING":
        handle_ping(results, message)
        return None

    if message_type == "RADIO_STATUS":
        update_radio(results, message)
        return None

    return None


def gps_rate_hz(results: Results, now: float) -> float:
    cutoff = now - 5.0
    while results.gps_recent_times and results.gps_recent_times[0] < cutoff:
        results.gps_recent_times.popleft()
    window = min(5.0, max(0.25, now - results.started_monotonic))
    return len(results.gps_recent_times) / window


def fmt_float(value: object, digits: int) -> str:
    if value is None:
        return ""
    return f"{float(value):.{digits}f}"


def write_gps_row(writer: csv.DictWriter, record: dict[str, object]) -> None:
    writer.writerow(
        {
            "index": record["index"],
            "utc_time": record["utc_time"],
            "elapsed_s": fmt_float(record["elapsed_s"], 3),
            "interval_ms": fmt_float(record["interval_ms"], 3),
            "fix_type": record["fix_type"],
            "fix_name": record["fix_name"],
            "satellites": record["satellites"],
            "lat_deg": fmt_float(record["lat_deg"], 7),
            "lon_deg": fmt_float(record["lon_deg"], 7),
            "alt_msl_m": fmt_float(record["alt_msl_m"], 3),
            "alt_ellipsoid_m": fmt_float(record["alt_ellipsoid_m"], 3),
            "h_acc_m": fmt_float(record["h_acc_m"], 3),
            "v_acc_m": fmt_float(record["v_acc_m"], 3),
            "ground_speed_m_s": fmt_float(record["ground_speed_m_s"], 2),
            "course_deg": fmt_float(record["course_deg"], 2),
            "vel_acc_m_s": fmt_float(record["vel_acc_m_s"], 2),
            "hdg_acc_deg": fmt_float(record["hdg_acc_deg"], 5),
            "time_usec": record["time_usec"],
            "seq": record["seq"],
            "arrival_gap_est": record["arrival_gap_est"],
        }
    )


def write_link_row(
    writer: csv.DictWriter,
    connection: object,
    results: Results,
    now: float,
) -> None:
    elapsed = now - results.started_monotonic
    last_gps = results.last_gps or {}
    last_receive = results.gps_last_receive
    gps_age_ms = None if last_receive is None else (now - last_receive) * 1000.0
    ping_pending = len(results.pending)
    ping_missing = completed_ping_missing(results)
    recent_latencies = list(results.recent_latencies_ms)
    ping_p95 = percentile(recent_latencies, 0.95)
    seq_loss = loss_percent(
        results.board_seq_gaps,
        results.board_seq_gaps + results.board_seq_received,
    )
    gps_total = results.gps_count + results.gps_missing_estimate
    gps_loss = loss_percent(results.gps_missing_estimate, gps_total)
    stats, boot_ms, _ = latest_stats(results)
    deltas = stats_deltas(results)
    gps_state = stats.get("GPS_STATE")

    def stat(name: str) -> object:
        return stats.get(name, "")

    def delta(name: str) -> object:
        return deltas.get(name, "")

    writer.writerow(
        {
            "utc_time": utc_now(),
            "elapsed_s": f"{elapsed:.3f}",
            "gps_rate_hz": f"{gps_rate_hz(results, now):.3f}",
            "gps_received": results.gps_count,
            "gps_arrival_gap_est": results.gps_missing_estimate,
            "gps_arrival_gap_percent": f"{gps_loss:.3f}",
            "gps_age_ms": fmt_float(gps_age_ms, 1),
            "gps_fix": last_gps.get("fix_type", ""),
            "gps_fix_name": last_gps.get("fix_name", ""),
            "gps_sats": last_gps.get("satellites", ""),
            "gps_lat_deg": fmt_float(last_gps.get("lat_deg"), 7),
            "gps_lon_deg": fmt_float(last_gps.get("lon_deg"), 7),
            "gps_alt_msl_m": fmt_float(last_gps.get("alt_msl_m"), 3),
            "gps_h_acc_m": fmt_float(last_gps.get("h_acc_m"), 3),
            "ping_sent": results.sent,
            "ping_responses": results.responses,
            "ping_pending": ping_pending,
            "ping_missing": ping_missing,
            "ping_loss_percent": f"{loss_percent(ping_missing, results.sent):.3f}",
            "ping_rtt_last_ms": (
                f"{results.latencies_ms[-1]:.2f}"
                if results.latencies_ms
                else ""
            ),
            "ping_rtt_p95_ms": fmt_float(ping_p95, 2),
            "board_seq_received": results.board_seq_received,
            "board_seq_gaps": results.board_seq_gaps,
            "board_seq_loss_percent": f"{seq_loss:.3f}",
            "bad_data": results.bad_data,
            "mav_packets_received": int(connection.mav.total_packets_received),
            "mav_bytes_received": int(connection.mav.total_bytes_received),
            "mav_packets_sent": int(connection.mav.total_packets_sent),
            "mav_bytes_sent": int(connection.mav.total_bytes_sent),
            "mav_receive_errors": max(
                0,
                int(connection.mav.total_receive_errors)
                - results.host_receive_errors_baseline,
            ),
            "stats_boot_ms": "" if boot_ms is None else boot_ms,
            "rx_bytes": stat("RX_BYTES"),
            "tx_bytes": stat("TX_BYTES"),
            "rx_error": stat("RX_ERROR"),
            "rx_ovfl": stat("RX_OVFL"),
            "tx_full": stat("TX_FULL"),
            "mav_ok": stat("MAV_OK"),
            "mav_crc": stat("MAV_CRC"),
            "gps_pvt": stat("GPS_PVT"),
            "gps_state": "" if gps_state is None else gps_state,
            "gps_state_name": GPS_STATES.get(gps_state, "UNKNOWN")
            if gps_state is not None
            else "",
            "gps_crc": stat("GPS_CRC"),
            "gps_err": stat("GPS_ERR"),
            "rx_error_delta": delta("RX_ERROR"),
            "rx_ovfl_delta": delta("RX_OVFL"),
            "tx_full_delta": delta("TX_FULL"),
            "mav_crc_delta": delta("MAV_CRC"),
            "gps_crc_delta": delta("GPS_CRC"),
            "gps_err_delta": delta("GPS_ERR"),
            "rssi": results.radio.get("rssi", ""),
            "noise": results.radio.get("noise", ""),
            "remrssi": results.radio.get("remrssi", ""),
            "remnoise": results.radio.get("remnoise", ""),
            "txbuf": results.radio.get("txbuf", ""),
            "radio_rxerrors": results.radio.get("rxerrors", ""),
        }
    )


def print_live(results: Results, now: float) -> None:
    elapsed = now - results.started_monotonic
    last = results.last_gps
    if last is None:
        gps_part = "GPS waiting"
    else:
        age_ms = (
            (now - results.gps_last_receive) * 1000.0
            if results.gps_last_receive is not None
            else 0.0
        )
        gps_part = (
            f"GPS {last['fix_name']} {int(last['satellites']):2d}sat "
            f"{float(last['lat_deg']):.7f},{float(last['lon_deg']):.7f} "
            f"alt {float(last['alt_msl_m']):.1f}m "
            f"hacc {fmt_float(last['h_acc_m'], 2) or '-'}m "
            f"age {age_ms:.0f}ms"
        )

    gps_rate = gps_rate_hz(results, now)
    ping_missing = completed_ping_missing(results)
    ping_loss = loss_percent(ping_missing, results.sent)
    ping_rtt = results.latencies_ms[-1] if results.latencies_ms else None
    ping_p95 = percentile(list(results.recent_latencies_ms), 0.95)
    seq_loss = loss_percent(
        results.board_seq_gaps,
        results.board_seq_gaps + results.board_seq_received,
    )
    stats, _, _ = latest_stats(results)
    deltas = stats_deltas(results)

    if results.sent == 0:
        ping_part = "PING off"
    else:
        ping_part = (
            f"PING {results.responses}/{results.sent} {ping_loss:.2f}% "
            f"rtt {fmt_float(ping_rtt, 0) or '-'}/"
            f"{fmt_float(ping_p95, 0) or '-'}ms"
        )

    uart_part = "UART -"
    if stats:
        uart_part = (
            "UART "
            f"e{deltas.get('RX_ERROR', '-')} "
            f"o{deltas.get('RX_OVFL', '-')} "
            f"f{deltas.get('TX_FULL', '-')} "
            f"crc{deltas.get('MAV_CRC', '-')}"
        )

    radio_part = "RADIO -"
    if results.radio:
        radio_part = (
            f"RSSI {results.radio.get('rssi', '-')} "
            f"noise {results.radio.get('noise', '-')} "
            f"rem {results.radio.get('remrssi', '-')} "
            f"txbuf {results.radio.get('txbuf', '-')}%"
        )

    bad_part = f" BAD {results.bad_data}" if results.bad_data else ""
    print(
        f"[{elapsed:8.1f}s] {gps_part} | {gps_rate:.1f}Hz | "
        f"{ping_part} | MAVseq {seq_loss:.2f}% | {uart_part} | "
        f"{radio_part}{bad_part}",
        flush=True,
    )


def write_stats_csv(path: Path, results: Results) -> None:
    fields = [
        "snapshot",
        "utc_time",
        "elapsed_s",
        "boot_ms",
        "gps_count",
        "board_seq_gaps",
    ] + STAT_NAMES
    with path.open("w", newline="", encoding="utf-8") as stats_file:
        writer = csv.DictWriter(stats_file, fieldnames=fields)
        writer.writeheader()
        for index, snapshot in enumerate(results.stats_snapshots, start=1):
            row: dict[str, object] = {
                "snapshot": index,
                "utc_time": snapshot.utc_time,
                "elapsed_s": f"{snapshot.elapsed_s:.3f}",
                "boot_ms": snapshot.boot_ms,
                "gps_count": snapshot.gps_count,
                "board_seq_gaps": snapshot.board_seq_gaps,
            }
            for name in STAT_NAMES:
                row[name] = snapshot.values.get(name, "")
            writer.writerow(row)


def build_summary(
    results: Results,
    connection: object,
    args: argparse.Namespace,
    actual_duration: float,
    interrupted: bool,
    transport_error: str | None = None,
) -> dict[str, object]:
    snapshots = valid_stats_snapshots(results)
    first = snapshots[0] if snapshots else None
    last = snapshots[-1] if snapshots else None
    deltas = stats_deltas(results)
    last_values, last_boot_ms, last_elapsed = latest_stats(results)

    gps_intervals = results.gps_intervals_ms
    gps_rate = (
        1000.0 / statistics.mean(gps_intervals) if gps_intervals else 0.0
    )
    gps_p95_interval = percentile(gps_intervals, 0.95)
    gps_total = results.gps_count + results.gps_missing_estimate
    gps_loss_est = loss_percent(results.gps_missing_estimate, gps_total)
    fixed_count = sum(
        count for fix_type, count in results.gps_fix_counts.items() if fix_type >= 3
    )
    hacc_p95 = percentile(results.gps_hacc_values, 0.95)
    hacc_median = (
        statistics.median(results.gps_hacc_values)
        if results.gps_hacc_values
        else None
    )
    sats_median = (
        statistics.median(results.gps_sats_values)
        if results.gps_sats_values
        else None
    )
    last_gps_age_ms = (
        (time.monotonic() - results.gps_last_receive) * 1000.0
        if results.gps_last_receive is not None
        else None
    )

    pvt_delta = 0
    host_gps_delta = 0
    delivery_windows = 0
    for previous, current in zip(snapshots, snapshots[1:]):
        if (
            "GPS_PVT" not in previous.values
            or "GPS_PVT" not in current.values
        ):
            continue
        pvt_step = current.values["GPS_PVT"] - previous.values["GPS_PVT"]
        host_step = current.gps_count - previous.gps_count
        if pvt_step >= 0 and host_step >= 0:
            delivery_windows += 1
            pvt_delta += pvt_step
            host_gps_delta += host_step

    gps_missing_delivery = max(0, pvt_delta - host_gps_delta)
    gps_delivery_loss = loss_percent(gps_missing_delivery, pvt_delta)

    ping_missing = completed_ping_missing(results)
    ping_loss = loss_percent(ping_missing, results.sent)
    seq_loss = loss_percent(
        results.board_seq_gaps,
        results.board_seq_gaps + results.board_seq_received,
    )
    latencies = results.latencies_ms

    capture_completed = not interrupted and (
        args.duration <= 0.0 or actual_duration >= args.duration - 1.0
    )

    required_stats = {
        "RX_ERROR",
        "RX_OVFL",
        "TX_FULL",
        "MAV_CRC",
        "GPS_PVT",
        "GPS_RX",
        "GPS_STATE",
        "GPS_CRC",
        "GPS_ERR",
    }
    missing_stats = sorted(required_stats - set(last_values))

    failures: list[str] = []
    if transport_error is not None:
        failures.append(f"serial transport error: {transport_error}")
    if results.heartbeats == 0:
        failures.append("no board HEARTBEAT received")
    if results.gps_count == 0:
        failures.append("no GPS_RAW_INT messages received")
    if last_values.get("GPS_RX", 0) == 0:
        failures.append("GPS UART received zero bytes")
    if (
        last_gps_age_ms is not None
        and last_gps_age_ms > args.max_gps_age_ms
    ):
        failures.append(
            f"last GPS sample is {last_gps_age_ms:.0f} ms old, limit is "
            f"{args.max_gps_age_ms:.0f} ms"
        )
    if not snapshots:
        failures.append("no complete firmware statistics snapshot received")
    elif len(snapshots) < 2:
        failures.append("fewer than two firmware statistics snapshots")
    if delivery_windows == 0:
        failures.append("no GPS delivery window could be measured")
    if missing_stats:
        failures.append(
            "missing firmware statistics: " + ", ".join(missing_stats)
        )
    if results.bad_data > args.max_bad_data:
        failures.append(
            f"{results.bad_data} bad MAVLink frames exceed {args.max_bad_data}"
        )
    if args.ping_rate > 0.0:
        if results.sent == 0:
            failures.append("no PING requests were sent")
        if ping_loss > args.max_loss_percent:
            failures.append(
                f"PING loss {ping_loss:.3f}% exceeds "
                f"{args.max_loss_percent:.3f}%"
            )
        if results.invalid_responses != 0:
            failures.append("invalid PING responses were received")
    if seq_loss > args.max_seq_loss_percent:
        failures.append(
            f"board MAVLink sequence loss {seq_loss:.3f}% exceeds "
            f"{args.max_seq_loss_percent:.3f}%"
        )
    if results.board_seq_resets != 0:
        failures.append(
            f"board reset detected {results.board_seq_resets} time(s); "
            "link counters restarted"
        )
    if gps_delivery_loss > args.max_gps_loss_percent:
        failures.append(
            f"GPS delivery loss {gps_delivery_loss:.3f}% exceeds "
            f"{args.max_gps_loss_percent:.3f}%"
        )
    if gps_rate < args.min_gps_rate_hz:
        failures.append(
            f"GPS rate {gps_rate:.2f} Hz is below {args.min_gps_rate_hz:.2f} Hz"
        )
    if args.require_fix and fixed_count == 0:
        failures.append("no 3D-or-better GPS fix received")
    for name, label in (
        ("RX_ERROR", "UART RX errors"),
        ("RX_OVFL", "UART RX overflows"),
        ("TX_FULL", "UART TX queue full"),
        ("MAV_CRC", "MAVLink CRC errors"),
        ("GPS_CRC", "GPS UBX CRC errors"),
        ("GPS_ERR", "GPS UART errors"),
    ):
        if deltas.get(name, 0) != 0:
            failures.append(f"{label} delta is {deltas[name]}")
    gps_state = last_values.get("GPS_STATE")
    if gps_state is not None and gps_state != 8:
        failures.append(
            f"GPS service is {GPS_STATES.get(gps_state, 'UNKNOWN')}"
        )
    if (
        args.duration > 0.0
        and not interrupted
        and actual_duration < args.duration - 1.0
    ):
        failures.append("capture ended before the requested duration")

    summary: dict[str, object] = {
        "label": args.label,
        "started_utc": results.started_utc,
        "finished_utc": utc_now(),
        "duration_s": round(actual_duration, 3),
        "requested_duration_s": args.duration,
        "interrupted": interrupted,
        "capture_completed": capture_completed,
        "transport_error": transport_error,
        "port": args.port,
        "baud": args.baud,
        "expected_gps_rate_hz": args.expected_gps_rate,
        "counts": {
            "gps_raw_int": results.gps_count,
            "gps_fixed_3d_or_better": fixed_count,
            "heartbeats": results.heartbeats,
            "ping_sent": results.sent,
            "ping_responses": results.responses,
            "ping_missing": ping_missing,
            "invalid_ping_responses": results.invalid_responses,
            "bad_data": results.bad_data,
            "radio_status": results.radio_messages,
        },
        "message_counts": dict(sorted(results.message_counts.items())),
        "host_parser": {
            "packets_received": int(connection.mav.total_packets_received),
            "bytes_received": int(connection.mav.total_bytes_received),
            "packets_sent": int(connection.mav.total_packets_sent),
            "bytes_sent": int(connection.mav.total_bytes_sent),
            "receive_errors": max(
                0,
                int(connection.mav.total_receive_errors)
                - results.host_receive_errors_baseline,
            ),
            "receive_errors_total": int(connection.mav.total_receive_errors),
        },
        "ping": {
            "sent": results.sent,
            "responses": results.responses,
            "pending": len(results.pending),
            "missing": ping_missing,
            "loss_percent": round(ping_loss, 3),
            "invalid_responses": results.invalid_responses,
            "latency_mean_ms": (
                round(statistics.mean(latencies), 2) if latencies else None
            ),
            "latency_p95_ms": (
                round(percentile(latencies, 0.95), 2) if latencies else None
            ),
            "latency_max_ms": round(max(latencies), 2) if latencies else None,
        },
        "board_sequence": {
            "received": results.board_seq_received,
            "expected": results.board_seq_received + results.board_seq_gaps,
            "gaps": results.board_seq_gaps,
            "duplicates": results.board_seq_duplicates,
            "loss_percent": round(seq_loss, 3),
            "resets": results.board_seq_resets,
        },
        "gps": {
            "samples": results.gps_count,
            "fixed_3d_or_better": fixed_count,
            "fix_histogram": {
                str(key): value
                for key, value in sorted(results.gps_fix_counts.items())
            },
            "rate_hz": round(gps_rate, 3),
            "mean_interval_ms": (
                round(statistics.mean(gps_intervals), 3)
                if gps_intervals
                else None
            ),
            "p95_interval_ms": (
                round(gps_p95_interval, 3)
                if gps_p95_interval is not None
                else None
            ),
            "max_interval_ms": (
                round(max(gps_intervals), 3) if gps_intervals else None
            ),
            "last_age_ms": (
                round(last_gps_age_ms, 1)
                if last_gps_age_ms is not None
                else None
            ),
            "arrival_gap_estimate": results.gps_missing_estimate,
            "arrival_gap_percent": round(gps_loss_est, 3),
            "median_satellites": sats_median,
            "min_satellites": (
                min(results.gps_sats_values) if results.gps_sats_values else None
            ),
            "max_satellites": (
                max(results.gps_sats_values) if results.gps_sats_values else None
            ),
            "median_h_acc_m": round(hacc_median, 3)
            if hacc_median is not None
            else None,
            "p95_h_acc_m": round(hacc_p95, 3)
            if hacc_p95 is not None
            else None,
            "max_h_acc_m": round(max(results.gps_hacc_values), 3)
            if results.gps_hacc_values
            else None,
            "path_length_m": round(results.gps_path_m, 2),
            "max_distance_from_first_fix_m": round(
                results.gps_max_distance_m, 2
            ),
            "last_sample": results.last_gps,
        },
        "gps_delivery": {
            "windows": delivery_windows,
            "firmware_gps_pvt_delta": pvt_delta,
            "host_gps_raw_int_delta": host_gps_delta,
            "missing": gps_missing_delivery,
            "loss_percent": round(gps_delivery_loss, 3),
        },
        "firmware_stats": {
            "first_snapshot": (
                {
                    "boot_ms": first.boot_ms,
                    "elapsed_s": round(first.elapsed_s, 3),
                    "values": first.values,
                }
                if first
                else None
            ),
            "last_snapshot": (
                {
                    "boot_ms": last.boot_ms,
                    "elapsed_s": round(last.elapsed_s, 3),
                    "values": last.values,
                }
                if last
                else None
            ),
            "last_boot_ms": last_boot_ms,
            "last_elapsed_s": last_elapsed,
            "deltas": deltas,
            "last_values": last_values,
        },
        "radio": {
            "messages": results.radio_messages,
            "latest": dict(results.radio),
        },
        "thresholds": {
            "ping_rate": args.ping_rate,
            "max_loss_percent": args.max_loss_percent,
            "max_seq_loss_percent": args.max_seq_loss_percent,
            "max_gps_loss_percent": args.max_gps_loss_percent,
            "max_bad_data": args.max_bad_data,
            "min_gps_rate_hz": args.min_gps_rate_hz,
            "max_gps_age_ms": args.max_gps_age_ms,
            "require_fix": args.require_fix,
        },
        "validation": {
            "passed": not failures,
            "failures": failures,
        },
    }
    return summary


def print_summary(summary: dict[str, object], paths: list[Path]) -> None:
    counts = summary["counts"]
    gps = summary["gps"]
    delivery = summary["gps_delivery"]
    ping = summary["ping"]
    sequence = summary["board_sequence"]
    host = summary["host_parser"]
    firmware = summary["firmware_stats"]
    radio = summary["radio"]
    validation = summary["validation"]

    assert isinstance(counts, dict)
    assert isinstance(gps, dict)
    assert isinstance(delivery, dict)
    assert isinstance(ping, dict)
    assert isinstance(sequence, dict)
    assert isinstance(host, dict)
    assert isinstance(firmware, dict)
    assert isinstance(radio, dict)
    assert isinstance(validation, dict)

    print("\n========== LIVE TELEMETRY SUMMARY ==========")
    if summary.get("label"):
        print(f"Label:                 {summary['label']}")
    print(f"Duration:              {summary['duration_s']} s")
    if summary.get("interrupted"):
        print("Capture:               interrupted (partial data retained)")
    elif summary.get("capture_completed"):
        print("Capture:               completed")
    print(f"GPS_RAW_INT messages:  {counts['gps_raw_int']}")
    print(f"3D-or-better fixes:    {counts['gps_fixed_3d_or_better']}")
    print(f"GPS output rate:       {gps['rate_hz']} Hz")
    print(f"GPS p95 interval:      {gps['p95_interval_ms']} ms")
    print(f"GPS max interval:      {gps['max_interval_ms']} ms")
    print(f"GPS last age:          {gps['last_age_ms']} ms")
    if gps["median_satellites"] is not None:
        print(f"Median satellites:     {gps['median_satellites']}")
        print(f"Median h accuracy:     {gps['median_h_acc_m']} m")
        print(f"95th h accuracy:       {gps['p95_h_acc_m']} m")
        print(f"Stationary path:       {gps['path_length_m']} m")
    print(
        "GPS arrival gaps:      "
        f"{gps['arrival_gap_estimate']} samples "
        f"({gps['arrival_gap_percent']}%, timing estimate)"
    )
    print(
        "Firmware GPS delivery: "
        f"{delivery['host_gps_raw_int_delta']}/"
        f"{delivery['firmware_gps_pvt_delta']} "
        f"({delivery['loss_percent']}% loss, "
        f"{delivery['windows']} windows)"
    )
    print(
        "PING:                  "
        f"{ping['responses']}/{ping['sent']} "
        f"({ping['loss_percent']}% loss, {ping['pending']} pending), "
        f"RTT mean/p95/max "
        f"{ping['latency_mean_ms']}/"
        f"{ping['latency_p95_ms']}/"
        f"{ping['latency_max_ms']} ms"
    )
    print(
        "Board MAVLink sequence:"
        f" {sequence['received']}/{sequence['expected']} received, "
        f"{sequence['gaps']} gaps "
        f"({sequence['loss_percent']}% loss), "
        f"{sequence['duplicates']} duplicates, "
        f"{sequence['resets']} resets"
    )
    host_errors = host["receive_errors"]
    host_error_text = f"{host_errors} receive errors"
    if host["receive_errors_total"] != host_errors:
        host_error_text += (
            f" ({host['receive_errors_total']} since port open)"
        )
    print(
        "Host parser:           "
        f"{host['packets_received']} packets, "
        f"{host['bytes_received']} bytes, "
        f"{host_error_text}"
    )
    print(f"Bad MAVLink frames:    {counts['bad_data']}")

    deltas = firmware.get("deltas")
    if isinstance(deltas, dict):
        print(
            "Firmware deltas:       "
            f"RX_ERROR={deltas.get('RX_ERROR', '-')} "
            f"RX_OVFL={deltas.get('RX_OVFL', '-')} "
            f"TX_FULL={deltas.get('TX_FULL', '-')} "
            f"MAV_CRC={deltas.get('MAV_CRC', '-')} "
            f"GPS_CRC={deltas.get('GPS_CRC', '-')} "
            f"GPS_ERR={deltas.get('GPS_ERR', '-')}"
        )
    last_values = firmware.get("last_values")
    if isinstance(last_values, dict):
        print(
            "Firmware totals:       "
            f"RX_BYTES={last_values.get('RX_BYTES', '-')} "
            f"TX_BYTES={last_values.get('TX_BYTES', '-')} "
            f"GPS_PVT={last_values.get('GPS_PVT', '-')} "
            f"GPS_RX={last_values.get('GPS_RX', '-')} "
            f"GPS_STATE={GPS_STATES.get(last_values.get('GPS_STATE'), 'UNKNOWN')}"
        )
    if radio.get("latest"):
        latest = radio["latest"]
        assert isinstance(latest, dict)
        print(
            "Radio:                 "
            f"RSSI={latest.get('rssi', '-')} "
            f"noise={latest.get('noise', '-')} "
            f"remRSSI={latest.get('remrssi', '-')} "
            f"remNoise={latest.get('remnoise', '-')} "
            f"txbuf={latest.get('txbuf', '-')}% "
            f"rxerrors={latest.get('rxerrors', '-')}"
        )
    else:
        print("Radio:                 no RADIO_STATUS messages")

    print("\nFiles:")
    for path in paths:
        print(f"  {path}")

    if validation.get("passed"):
        print("\nPASS: telemetry link quality gates satisfied")
    else:
        print("\nFAIL: telemetry link quality gates not satisfied", file=sys.stderr)
        failures = validation.get("failures", [])
        assert isinstance(failures, list)
        for failure in failures:
            print(f"  - {failure}", file=sys.stderr)


def send_ping(connection: object, sequence: int) -> tuple[int, int]:
    timestamp_us = time.monotonic_ns() // 1000
    connection.mav.ping_send(
        timestamp_us,
        sequence,
        BOARD_SYSTEM_ID,
        BOARD_COMPONENT_ID,
    )
    return sequence, timestamp_us


def run(args: argparse.Namespace) -> int:
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    output = args.output or Path("logs/telemetry") / timestamp
    output.mkdir(parents=True, exist_ok=True)
    gps_path = output / "gps.csv"
    link_path = output / "link.csv"
    stats_path = output / "stats.csv"
    summary_path = output / "summary.json"

    print(f"Opening {args.port} at {args.baud} baud")
    connection = mavutil.mavlink_connection(
        args.port,
        baud=args.baud,
        source_system=HOST_SYSTEM_ID,
        source_component=HOST_COMPONENT_ID,
        dialect="common",
    )

    try:
        print(
            f"Waiting up to {args.heartbeat_timeout:.1f}s for the board "
            "HEARTBEAT..."
        )
        heartbeat = connection.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=args.heartbeat_timeout,
        )
    except (serial.SerialException, OSError) as exc:
        connection.close()
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2

    if heartbeat is None:
        connection.close()
        print("FAIL: no board HEARTBEAT received", file=sys.stderr)
        return 1
    if (
        heartbeat.get_srcSystem() != BOARD_SYSTEM_ID
        or heartbeat.get_srcComponent() != BOARD_COMPONENT_ID
    ):
        connection.close()
        print("FAIL: startup HEARTBEAT came from an unexpected source", file=sys.stderr)
        return 1

    results = Results(
        started_monotonic=time.monotonic(),
        started_utc=utc_now(),
    )
    process_message(results, heartbeat, args.expected_gps_rate)
    results.host_receive_errors_baseline = int(
        connection.mav.total_receive_errors
    )
    started = results.started_monotonic
    transmit_deadline = started + args.duration if args.duration > 0.0 else None
    stop_deadline = (
        transmit_deadline + args.response_timeout
        if transmit_deadline is not None
        else None
    )
    ping_interval = (
        1.0 / args.ping_rate if args.ping_rate > 0.0 else float("inf")
    )
    next_ping = started
    next_print = started + args.print_interval
    sequence = 0
    interrupted = False
    transport_error: str | None = None

    gps_file = gps_path.open("w", newline="", encoding="utf-8")
    link_file = link_path.open("w", newline="", encoding="utf-8")
    gps_writer = csv.DictWriter(gps_file, fieldnames=GPS_CSV_FIELDS)
    link_writer = csv.DictWriter(link_file, fieldnames=LINK_CSV_FIELDS)
    gps_writer.writeheader()
    link_writer.writeheader()

    print(f"Logging to {output}")
    if transmit_deadline is None:
        print(
            f"Live GPS + link quality at {args.ping_rate:.1f} PING/s; "
            "Ctrl+C to stop and write the summary."
        )
    else:
        print(
            f"Live GPS + link quality at {args.ping_rate:.1f} PING/s "
            f"for {args.duration:.1f}s."
        )

    try:
        while True:
            now = time.monotonic()
            if stop_deadline is not None and now >= stop_deadline:
                break

            if transmit_deadline is None or now < transmit_deadline:
                if args.ping_rate > 0.0:
                    if now - next_ping > ping_interval:
                        next_ping = now
                    while now >= next_ping:
                        key = send_ping(connection, sequence)
                        results.pending[key] = now
                        results.sent += 1
                        sequence = (sequence + 1) & 0xFFFFFFFF
                        next_ping += ping_interval

            if results.pending:
                expired = [
                    key
                    for key, sent_at in results.pending.items()
                    if now - sent_at > args.response_timeout
                ]
                for key in expired:
                    results.pending.pop(key, None)

            received_any = False
            for _ in range(64):
                message = connection.recv_match(blocking=False)
                if message is None:
                    break
                received_any = True
                record = process_message(
                    results,
                    message,
                    args.expected_gps_rate,
                )
                if record is not None:
                    write_gps_row(gps_writer, record)

            now = time.monotonic()
            if now >= next_print:
                print_live(results, now)
                write_link_row(link_writer, connection, results, now)
                gps_file.flush()
                link_file.flush()
                next_print += args.print_interval
                if next_print <= now:
                    next_print = now + args.print_interval

            if not received_any:
                time.sleep(0.001)
    except KeyboardInterrupt:
        interrupted = True
        print("\nStopping live capture...")
    except (serial.SerialException, OSError) as exc:
        transport_error = str(exc)
        print(f"\nSerial error: {exc}", file=sys.stderr)
    finally:
        final_now = time.monotonic()
        finalize_stats(results, final_now)
        try:
            write_link_row(link_writer, connection, results, final_now)
        except (serial.SerialException, OSError):
            pass
        gps_file.flush()
        link_file.flush()
        gps_file.close()
        link_file.close()
        connection.close()

    actual_duration = time.monotonic() - started
    write_stats_csv(stats_path, results)
    summary = build_summary(
        results,
        connection,
        args,
        actual_duration,
        interrupted,
        transport_error,
    )
    summary_path.write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print_summary(
        summary,
        [gps_path, link_path, stats_path, summary_path],
    )

    if transport_error is not None:
        return 2
    return 0 if summary["validation"]["passed"] else 1


def main() -> int:
    args = parse_args()
    try:
        return run(args)
    except (serial.SerialException, OSError) as exc:
        print(f"Serial error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
