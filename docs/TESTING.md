# Testing and qualification

## Host tests

```sh
make test
make test-sanitize
```

Coverage includes:

- Two million randomized ring-buffer operations
- Ring wrap, full/empty, and overflow behavior
- Three independent UART contexts
- Per-port queue saturation and error accounting
- MAVLink handler replacement/table exhaustion
- MAVLink parser reset during a partial frame
- MAVLink bounded processing
- MAVLink TX failures
- 10,000 corrupt MAVLink 2 frames followed by valid frames
- 1,000 corrupt MAVLink 1 frames followed by valid frames
- UBX framing, oversized payload, checksum and resynchronization
- 10,000 corrupt UBX frames followed by valid NAV-PVT
- NAV-PVT field/unit decoding
- M9N configuration ACK sequence
- Early NAV-PVT during configuration
- Baud switch and recovery scan
- I2C timing-register calculation
- I2C register write, read, and write-then-read semantics
- I2C address probe, NACK isolation, oversize rejection
- I2C timeout detection and recovery

Host code is compiled with warnings as errors. Sanitizer tests use ASan and
UBSan.

## Hardware qualification completed

See [Stage 0 validation](validation/stage0_uart_baseline.md) for detailed
results.

Highest MAVLink load tested on UART0:

```text
100 valid PING/s
10 corrupt frames/s
60 seconds
6000/6000 responses
0% loss
RX_ERROR=0, RX_OVFL=0, TX_FULL=0
```

Concurrent UART0 MAVLink and UART1 GPS test:

```text
50 valid PING/s
5 corrupt MAVLink frames/s
8 Hz GPS_RAW_INT
3000/3000 responses
482 GPS messages in 60 seconds
0 UART errors, 0 UBX errors, 0 queue overflows
```

UART1 GPS result:

```text
GPS state: RUNNING
Operational baud: 115200
Measured rate: 7.96 Hz
UBX CRC errors: 0
UART errors: 0
```

The indoor GPS test had no fix. Outdoor fix, accuracy, reacquisition, antenna
disconnect, and RF interference tests remain.

## UART2 SiK telemetry qualification

Build the bring-up image and flash it deliberately:

```sh
make telemetry-uart2
# flash build/telemetry_uart2/firmware_telemetry_uart2.bin
```

This keeps GPS on UART1 and moves MAVLink to UART2 at 57600 baud. Connect the
paired SiK radios, confirm both use the same net ID and 57600 serial speed, and
identify the laptop radio's port:

```sh
ls -l /dev/serial/by-id/
```

Run the full-duplex test:

```sh
tools/.venv/bin/python tools/mavlink_stress_test.py \
  --port /dev/ttyUSB1 --baud 57600 --duration 60 \
  --ping-rate 20 --corrupt-rate 0 --require-stats --require-gps \
  --max-loss-percent 0 --max-bad-data 0
```

Pass criteria: every PING response returned, no bad MAVLink frames, at least
one HEARTBEAT and one statistics set, concurrent `GPS_RAW_INT` traffic, and
`RX_OVFL=0`, `RX_ERROR=0`, `TX_FULL=0`. The link is qualified at 20 Hz
full-duplex with 8 Hz GPS and zero loss/new CRC errors; 50 Hz exceeds the SiK
link's reliable capacity. Reflash `firmware.bin` to return MAVLink to UART0.

### Live outdoor logging

Use the live logger when the board is outside on a power bank and the laptop
radio is indoors. It prints one line per second and records every GPS sample,
link sample, firmware statistics snapshot, and a JSON verdict:

```sh
tools/.venv/bin/python tools/live_telemetry.py \
  --port /dev/ttyUSB1 --baud 57600 \
  --ping-rate 10 --require-fix \
  --label open-sky-powerbank
```

Stop with Ctrl+C, or add `--duration 1800` for an unattended run. The tool
writes `gps.csv`, `link.csv`, `stats.csv`, and `summary.json` under
`logs/telemetry/<UTC timestamp>/`.

Quality is reported independently as:

| Metric | Source | Meaning |
|---|---|---|
| PING loss | Host PING round trips | Loss in either direction over the radio |
| Board sequence loss | Board MAVLink 8-bit sequence | Missing board-to-host frames |
| GPS delivery loss | Firmware `GPS_PVT` delta vs host `GPS_RAW_INT` | GPS samples generated but not received |
| UART deltas | Firmware `NAMED_VALUE_INT` counters | ARIES UART errors, overflows, or queue pressure |
| Radio status | SiK `RADIO_STATUS` | RSSI, noise, remote RSSI, TX buffer |

`RADIO -` means the SiK radio is not emitting `RADIO_STATUS`. Enable MAVLink
reporting (`MAVLINK=1`) on both radios if RSSI/noise is wanted; the loss,
sequence, GPS-delivery, and UART gates do not depend on it.

The CSV arrival-gap estimate is informational only: USB and radio batching can
stretch a normal 8 Hz interval to 200-300 ms without losing a sample. Firmware
`GPS_PVT` versus host `GPS_RAW_INT` is the authoritative GPS delivery gate.

Default loss gates are 1% and the final GPS sample must be no more than 2 s old
(`--max-gps-age-ms`). A strict run uses
`--max-loss-percent 0 --max-seq-loss-percent 0 --max-gps-loss-percent 0
--max-bad-data 0`. The summary fails if the board resets, if fewer than two
five-second statistics snapshots were captured, or if any firmware UART/CRC
counter increased. At least 15 seconds of runtime is recommended so there are
enough statistics snapshots to measure GPS delivery.

## GPS capture and validation procedure

The same logger is used for the indoor baseline and the open-sky qualification.
It stores one CSV row per `GPS_RAW_INT` message and a JSON summary with timing,
fix, accuracy, stationary drift, diagnostics, thresholds, and the verdict.

Indoor baseline (no fix expected):

```sh
tools/.venv/bin/python tools/log_gps.py \
  --port /dev/ttyUSB0 --duration 60 \
  --output logs/gps/indoor-baseline
```

Open-sky run:

```sh
tools/.venv/bin/python tools/log_gps.py \
  --port /dev/ttyUSB0 --duration 600 --require-fix \
  --min-sats 8 --max-hacc-m 3 \
  --output logs/gps/open-sky-01
```

Default open-sky gates when `--require-fix` is used: at least one 3D-or-better
fix, first fix within 120 s, median satellites at least 6, 95th-percentile
horizontal accuracy at most 5 m, output rate at least 7 Hz, and 95th-percentile
interval at most 300 ms. Always enforced: the capture must run to completion
without Ctrl+C, `GPS_STATE` must reach RUNNING, `GPS_CRC` and `GPS_ERR` must be
zero, and `GPS_RX` must be non-zero.

Interpretation:

| Observation | Meaning |
|---|---|
| `GPS_STATE` never 8 | configuration/baud/wiring problem |
| `GPS_RX=0` | no UART data; power or TX/RX wiring |
| `GPS_CRC>0` | corrupted UBX frames; baud/level/noise |
| no fix indoors | expected |
| fix but low satellites | antenna placement or sky obstruction |
| high `p95_h_acc_m` | multipath, poor antenna, or interference |
| large stationary drift | multipath or unstable position solution |

Keep indoor and open-sky captures separate. Commit only a compact summary JSON
to `docs/validation/` when a run is accepted; raw CSV stays in ignored `logs/`.

## I2C scanner procedure

```sh
make i2c-scan
# flash build/i2c_scan.bin explicitly
tools/.venv/bin/python tools/scan_i2c.py \
  --port /dev/ttyUSB0 --baud 115200 --duration 15 \
  --require-device I2C0:0x68 --require-device I2C1:0x0E
```

The scanner probes all 7-bit addresses on both buses every five seconds. Record
the reported `I2C0_FOUND`, `I2C1_FOUND`, `I2C_NACK`, and `I2C_TO` counters.
`I2C_TO` must be zero; NACKs are expected for unpopulated addresses. Repeat
with the MPU6050 and magnetometer disconnected to verify NACK-only behavior,
then reflash `build/firmware.bin`.

## Test utilities

| Tool | Purpose |
|---|---|
| `read_heartbeat.py` | Heartbeat timing/source validation |
| `mavlink_ping_test.py` | One addressed round trip |
| `mavlink_stress_test.py` | Full-duplex valid/corrupt traffic stress |
| `live_telemetry.py` | Live GPS, PING, sequence, UART, and radio-quality logging |
| `read_transport_stats.py` | Firmware diagnostics |
| `read_gps.py` | GPS state/rate/fix validation |
| `log_gps.py` | GPS CSV capture, stored summary, and pass/fail gates |
| `scan_i2c.py` | I2C scanner result display and required-device check |
| `uart_stress_test.py` | Raw binary echo test image |

## Required future gates

- 10-minute, 1-hour, and 24-hour UART/GPS soak tests
- Outdoor GPS cold/hot start and fix tests
- GPS disconnect/reconnect and antenna-fault tests
- 433 MHz 500 mW telemetry/GPS interference test
- I²C NACK, stuck-bus, timeout, and unplug tests
- IMU 1 kHz rate/jitter/drop tests
- Thermal and vibration characterization
- Calibration NVM power-loss testing
- Whole-system CPU, interrupt latency, and stack high-water tests
