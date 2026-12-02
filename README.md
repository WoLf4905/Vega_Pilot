# ARIES V3 MAVLink firmware

Bare-metal RV32 firmware for the C-DAC ARIES V3 / THEJAS32 platform. The
current application provides bounded cooperative UART0 RX/TX, periodic
HEARTBEAT messages, PING responses, transport diagnostics, and a configured
u-blox M9N GPS service. It is the hardened platform baseline for the planned
sensor and navigation layers; it is not yet a flight controller.

Project documentation:

- [Architecture](docs/ARCHITECTURE.md)
- [Implementation status and roadmap](docs/STATUS.md)
- [Testing and qualification](docs/TESTING.md)
- [Third-party provenance](THIRD_PARTY.md)

## Current hardware configuration

- Target: ARIES V3, RV32I + Zicsr, ILP32, 100 MHz
- Firmware load address: `0x202000`
- MAVLink UART: UART0 at 115200 baud by default; UART2 at 57600 baud in the
  telemetry bring-up image
- GPS: CUAV NEO 3 / u-blox M9N on temporary UART1 mapping
- IMU: InvenSense MPU6050 planned on I2C0, address `0x68`
- Magnetometer: IST8310 in the NEO 3 planned on I2C1, address `0x0E`
- Timer0: one-second periodic application tick
- MAVLink dialect: `common`, MAVLink 2

## Build

Install the VEGA ARIES board package with its GCC 13.2.0 toolchain. The Makefile
uses a repository-local installation when present, otherwise it falls back to
`~/.arduino15/packages/vega/tools/riscv32-vega-elf-gcc/002/bin`. Override it
with `TOOLCHAIN=/path/to/bin` when required. The local Arduino data directory
is intentionally excluded from Git because it is approximately 441 MB.

```sh
make
make size
make readelf
```

`make` produces both `build/firmware.elf` and `build/firmware.bin`. Header
dependencies are tracked automatically. Firmware, heap, and stack must fit in
the 256 KiB SRAM region or the linker fails.

## Host tests

```sh
make test
```

The host suite performs randomized ring-buffer wrap/overflow stress and tests
the generic three-UART service, MAVLink dispatch and transport, CRC rejection,
parser reinitialization, UBX framing, NAV-PVT decoding, M9N configuration and
recovery, bounded processing, handler-table limits, queue saturation, and the
timeout-bounded I2C transaction state machine.

## Hardware stress tests

Install host dependencies in a fresh virtual environment:

```sh
python3 -m venv tools/.venv
tools/.venv/bin/python -m pip install -r tools/requirements.txt
```

### Normal MAVLink firmware

After intentionally flashing `firmware.bin` and resetting the board:

```sh
tools/.venv/bin/python tools/mavlink_stress_test.py \
  --port /dev/ttyUSB0 --baud 115200 --duration 60 \
  --ping-rate 20 --corrupt-rate 2 --require-stats
```

Start with a short run, then progress to higher rates and a 24-hour soak. The
test sends valid PINGs and deliberately CRC-corrupt frames while verifying
responses, HEARTBEAT traffic, parser recovery, and firmware diagnostics.

### UART2 SiK telemetry link

Build the bring-up image with MAVLink on UART2 at 57600 while GPS stays on
UART1:

```sh
make telemetry-uart2
# deliberately flash build/telemetry_uart2/firmware_telemetry_uart2.bin
```

Connect the SiK radio to UART2 (`J5_1`/`J5_2`) and the paired radio to the
laptop. Confirm both radios use the same net ID and 57600 serial speed, then:

```sh
tools/.venv/bin/python tools/mavlink_stress_test.py \
  --port /dev/ttyUSB1 --baud 57600 --duration 60 \
  --ping-rate 20 --corrupt-rate 0 --require-stats --require-gps \
  --max-loss-percent 0 --max-bad-data 0
```

Replace `/dev/ttyUSB1` with the laptop radio's port. A clean run reports zero
missing PING responses, zero bad frames, and zero `RX_OVFL`, `RX_ERROR`, or
`TX_FULL` counters. The UART2 image keeps GPS on UART1, so `--require-gps` also
checks that GPS traffic and telemetry coexist on the radio link. The link is
qualified at 20 Hz full-duplex with 8 Hz GPS and zero loss/new CRC errors; 50 Hz
exceeds the SiK link's reliable capacity. See
[the telemetry validation record](docs/validation/telemetry_uart2_sik.md).
Reflash `firmware.bin` to return MAVLink to UART0.

### Live outdoor GPS and link-quality logging

For an outdoor run, put the ARIES, GPS, and SiK radio on the power bank, keep
the paired radio on the laptop, and run the live logger. It prints one GPS and
link-quality line per second and writes every sample and counter to disk:

```sh
tools/.venv/bin/python tools/live_telemetry.py \
  --port /dev/ttyUSB1 --baud 57600 \
  --ping-rate 10 --require-fix \
  --label open-sky-powerbank
```

Press Ctrl+C to stop and write the summary. For an unattended run, add
`--duration 1800` (seconds). Replace `/dev/ttyUSB1` with the laptop radio's
port; `ls -l /dev/serial/by-id/` shows the stable name.

The output directory defaults to `logs/telemetry/<UTC timestamp>/`:

| File | Contents |
|---|---|
| `gps.csv` | Every `GPS_RAW_INT`: fix, satellites, position, altitude, accuracy, speed, interval |
| `link.csv` | One row per second: GPS rate/age, PING loss and RTT, board sequence gaps, host packets/bytes, firmware UART deltas, radio RSSI/noise/txbuf |
| `stats.csv` | Every five-second firmware statistics snapshot |
| `summary.json` | Totals, loss percentages, firmware counter deltas, GPS delivery ratio, thresholds, and pass/fail verdict |

The logger measures four independent things:

- **PING loss** — full round trip over the radio, both directions.
- **Board MAVLink sequence loss** — missing frames in the board-to-laptop stream.
- **GPS delivery** — firmware `GPS_PVT` count versus received `GPS_RAW_INT`.
- **UART health** — `RX_ERROR`, `RX_OVFL`, `TX_FULL`, `MAV_CRC`, `GPS_CRC`, and
  `GPS_ERR` deltas from the board's cumulative counters.

`RADIO -` means the SiK radio is not emitting `RADIO_STATUS`; the PING,
sequence, GPS-delivery, and UART metrics still work. To log RSSI/noise, enable
MAVLink reporting (`MAVLINK=1`) in both SiK radio configurations.

A single over-the-air corruption can appear as one lost PING plus one new
`MAV_CRC`. Rerun or inspect the timestamp in `link.csv` before treating it as a
link fault; a clean rerun confirms it was transient.

Default gates allow up to 1% loss. For a strict qualification run use:

```sh
tools/.venv/bin/python tools/live_telemetry.py \
  --port /dev/ttyUSB1 --baud 57600 \
  --ping-rate 10 --require-fix \
  --max-loss-percent 0 --max-seq-loss-percent 0 \
  --max-gps-loss-percent 0 --max-bad-data 0 \
  --label open-sky-strict
```

If the summary fails, inspect `link.csv` first. Radio RSSI/noise and PING loss
point to the RF path; non-zero firmware UART deltas point to the ARIES serial
path; GPS delivery loss with clean PINGs points to the board's telemetry
scheduling or queueing.

### Raw UART loopback

The raw binary UART test requires the dedicated loopback image; it cannot run
against the normal MAVLink application.

```sh
make uart-loopback
# Deliberately flash build/uart_loopback.bin, then:
tools/.venv/bin/python tools/uart_stress_test.py \
  --port /dev/ttyUSB0 --baud 115200 --bytes 1000000
```

Reflash the normal firmware after loopback testing.

### Three-UART Layer 1 echo image

`make serial-loopback` builds `build/serial_loopback.bin`. It independently
echoes UART0 at 115200, UART1 at 57600, and UART2 at 115200 through the generic
serial service. UART1/UART2 testing requires correctly wired 3.3 V USB-UART
adapters (cross TX/RX and common ground). Do not connect 5 V UART logic.

## CUAV NEO 3 / u-blox M9N GPS

For current hardware bring-up, the Layer 1 GPS service temporarily uses UART1.
On ARIES V3, connect the NEO 3 UART TX to UART1 RX (`J2_15`), NEO 3 UART RX to
UART1 TX (`J2_13`), and connect a common ground. The NEO 3 module needs its
specified 5 V supply, while UART logic must remain 3.3 V. UART2 is temporarily
reserved for telemetry; the final mapping can be restored in `board_config.h`
after UART2 wiring is diagnosed.

At every boot the service probes 38400, 115200, 9600, 57600, 230400, and
460800 baud. It applies RAM-only CFG-VALSET configuration, selects UBX-only
output, airborne-4g dynamics, and NAV-PVT at 8 Hz, then operates at 115200
baud. Eight hertz is used because M9N operation above 8 Hz can restrict the
number of satellites used with all constellations enabled.

Valid NAV-PVT samples are converted into the typed Layer 1 GPS contract and
forwarded as MAVLink `GPS_RAW_INT` on the currently validated UART0 link.

```sh
tools/.venv/bin/python tools/read_gps.py \
  --port /dev/ttyUSB0 --baud 115200 --duration 30
```

Add `--require-fix` only when the antenna has a clear view of the sky.

For repeatable validation, use the capture tool. It writes every sample to
`logs/gps/<timestamp>/samples.csv` plus a `summary.json` containing timing,
fix, accuracy, stationary-drift, diagnostics, thresholds, and the verdict.

Indoor baseline, where no fix is expected:

```sh
tools/.venv/bin/python tools/log_gps.py \
  --port /dev/ttyUSB0 --duration 60 \
  --output logs/gps/indoor-baseline
```

Open-sky validation with fix and accuracy gates:

```sh
tools/.venv/bin/python tools/log_gps.py \
  --port /dev/ttyUSB0 --duration 600 --require-fix \
  --min-sats 8 --max-hacc-m 3 \
  --output logs/gps/open-sky-01
```

`/logs/` is ignored by Git because it contains raw captures. Copy a compact
`summary.json` into `docs/validation/` if a run should be retained as a formal
validation record.

### Testing the final UART2 GPS mapping

The default firmware keeps GPS on UART1. To test a GPS wired to UART2 without
editing `board_config.h`:

```sh
make gps-uart2
# deliberately flash build/gps_uart2/firmware_gps_uart2.bin
tools/.venv/bin/python tools/read_gps.py --duration 30
```

If `GPS_RX` stays at zero on both mappings, the problem is before the UART:
GPS power, ground, or the GPS TX-to-ARIES RX wire.

## I2C bus foundation

Layer 1 now has a timeout-bounded controller for I2C0 and I2C1. Both buses use
the VEGA FIFO controller at 100 kHz by default, support 10 kHz to 1 MHz SCL
configuration, limit a single transfer to the 16-byte FIFO depth, and return
explicit NACK, timeout, oversize, and not-initialized results. Every wait is
bounded by the 64-bit cycle timebase, so a missing sensor cannot hang the main
loop.

Host tests simulate acknowledge, NACK, FIFO, register-pointer, timeout, and
recovery behavior. The hardware foundation is exercised by a dedicated scanner
image that probes every 7-bit address on both buses and reports each device and
bus counters over MAVLink:

```sh
make i2c-scan
# Deliberately flash build/i2c_scan.bin, then:
tools/.venv/bin/python tools/scan_i2c.py \
  --port /dev/ttyUSB0 --baud 115200 --duration 15
```

Expected devices when the sensors are connected:

| Bus | Device | Address |
|---|---|---:|
| I2C0 | MPU6050 | `0x68` |
| I2C1 | IST8310 (inside NEO 3) | `0x0E` |

Use `--require-device I2C0:0x68 --require-device I2C1:0x0E` in the tool to make
the run fail unless both are present. The scanner repeats every five seconds,
so it is safe to start the tool after the board has booted. Reflash
`build/firmware.bin` after scanning.

## Flashing

There is deliberately no ambiguous default `make flash`: ARIES boot-select
configuration determines the correct uploader.

```sh
make flash-vega PORT=/dev/ttyUSB0
# or
make flash-xmodem PORT=/dev/ttyUSB0
```

The Makefile invokes the vendor reset and uploader binaries directly, avoiding
the bundled wrapper scripts' unconditional `sudo`. Verify the boot-select
jumper, serial device, and generated image before running either target. If an
upload remains at `Waiting for Reset`, press the board RESET button once.

## Safety status

This firmware has no state estimator, arming logic, failsafe manager, actuator
output, hardware watchdog integration, or sensor redundancy. Do not use it to
control a vehicle until those layers and their hardware qualification tests
are complete.

## Repository note

`arduino/`, `tools/.venv/`, `build/`, and `vega-sdk-master/` are local
installations or generated artifacts and are intentionally ignored. Do not
force-add them to Git. The generated MAVLink headers in `lib/mavlink/` remain
vendored and their pinned upstream revision is recorded in
`lib/mavlink/UPSTREAM_REVISION.txt`.
