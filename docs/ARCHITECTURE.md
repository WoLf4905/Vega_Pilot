# Architecture

## Goal

This repository is building a bare-metal autopilot stack for the C-DAC ARIES
V3 / THEJAS32 RV32 platform. The implementation uses static memory, bounded
cooperative work, and explicit interfaces between hardware drivers, sensor
conditioning, state estimation, control, and telemetry.

The current repository contains the hardened platform baseline and the first
part of Layer 1. It is not yet a flight controller.

## Target

| Property | Value |
|---|---|
| CPU | VEGA RV32I + Zicsr, ILP32 |
| Clock | 100 MHz |
| SRAM | 256 KiB |
| Firmware address | `0x202000` |
| Build | GCC 13.2.0, freestanding C11, `-Os` |
| Dynamic allocation | Not used |
| Stack | 8 KiB, linker-reserved and 16-byte aligned |
| Heap | 8 KiB reserved; application code does not allocate |

## Layer model

```text
Layer 3  Mission, navigation, flight modes, failsafes
                         ▲
Layer 2  State estimation: attitude, velocity, position
                         ▲
Layer 1  Drivers, timestamps, validation, calibration, filtering
                         ▲
Layer 0  Startup, linker, traps, time, UART/I2C/SPI/GPIO/timer HAL
```

Only Layer 0 and part of Layer 1 currently exist.

## Current runtime

```text
startup/start.S
  ├─ initialize gp/sp
  ├─ copy .data and clear .bss
  ├─ initialize C runtime
  └─ main()
       ├─ initialize trap/interrupt controller
       ├─ initialize UART0 MAVLink service
       ├─ initialize UART1 u-blox GPS service
       ├─ initialize Timer0
       └─ bounded cooperative loop
```

The main loop performs:

```text
UART0 service → MAVLink parser/handlers → UART0 service
      → UART1 GPS service → GPS_RAW_INT publication
      → timer work → UART0 service
```

Each operation has a fixed work budget. No protocol parser or UART service is
allowed to drain an unbounded stream in one iteration.

## Interrupt policy

Timer0 is currently the only enabled external interrupt.

Mixed UART RX/TX interrupt testing exposed lost/latching behavior in the VEGA
UART/controller path. UARTs therefore use bounded cooperative polling. This
has passed 100 PING/s plus corrupt-frame injection with zero loss. UART FIFO and
interrupt behavior will be characterized separately before interrupts are
considered again.

Future sensor data-ready ISRs will only timestamp, acknowledge hardware, and
signal application work. Parsing, calibration, filtering, and estimation must
not execute in ISR context.

## Serial architecture

`serial_port.c` owns independent static RX/TX queues and diagnostics for all
three UARTs. It provides atomic packet queueing and explicit RX/TX budgets.

Current bring-up mapping:

| UART | Current role | Baud |
|---|---|---:|
| UART0 | MAVLink/debug via onboard CP2102N | 115200 |
| UART1 | CUAV NEO 3 GPS | probe, then 115200 |
| UART2 | Temporarily reserved for telemetry | 57600 planned |

Final intended mapping after UART2 wiring is resolved:

| UART | Final role |
|---|---|
| UART0 | Debug/recovery |
| UART1 | Holybro SiK telemetry at 57600 |
| UART2 | GPS at 115200 |

`board_config.h` is the single source of mapping and baud configuration.

## I2C architecture

`i2c.c` implements a timeout-bounded transaction engine for the two VEGA I2C
controllers. `i2c_hw.c` contains the only direct MMIO access, which also allows
the transaction state machine to be tested against a simulated controller on
the host.

```text
device driver (future MPU6050 / IST8310)
  ↓ i2c_write_read / i2c_write / i2c_read / i2c_probe
transaction engine: START, address, FIFO, NACK, STOP
  ↓ bounded by timebase_micros()
i2c_hw: byte-wide controller registers
```

Properties:

- 16-byte maximum transfer, matching the hardware FIFOs
- 100 kHz default, 400 kHz fast mode, 10 kHz to 1 MHz accepted
- Explicit NACK, timeout, oversize, and uninitialized results
- No interrupt use; bounded polling consistent with the UART policy
- `i2c_recover()` aborts a transfer, flushes the FIFO, and restores timing
- Separate counters for NACKs, timeouts, bytes, probes, and recoveries

Register reads perform a write phase followed by a read phase with a STOP
between them, matching the VEGA SDK sequence used by its sensor examples.
Repeated-START support will be characterized before high-rate sensor use.

## MAVLink path

```text
UART0 hardware
  ↕
generic serial service
  ↕
MAVLink transport
  ↕
bounded MAVLink parser and handler table
  ↕
application messages
```

Implemented messages:

- HEARTBEAT at 1 Hz
- PING response
- NAMED_VALUE_INT diagnostics at 5-second intervals
- GPS_RAW_INT at approximately 8 Hz

MAVLink CRC validates framing but is not authentication. Signing and command
authorization are required before control commands are accepted.

## GPS architecture

The GPS service is a nonblocking state machine:

```text
probe baud
  → configure UBX/NMEA protocols
  → configure dynamics/rate/NAV-PVT
  → switch receiver and host to 115200
  → wait for version/data
  → RUNNING
  → timeout recovery and baud rescan
```

It probes 38400, 115200, 9600, 57600, 230400, and 460800. Configuration is
written to receiver RAM only, preventing a failed experiment from permanently
locking out the receiver.

NAV-PVT is decoded into `gps_sample_t`, which preserves integer wire units:

- Latitude/longitude: degrees × 1e7
- Altitude and accuracy: millimetres
- Velocity: millimetres/second
- Heading: degrees × 1e5
- DOP: unitless × 100
- Monotonic reception timestamp: microseconds

The estimator will explicitly convert these values to SI units. Layer 1 does
not smooth GPS position; it validates protocol, age, fix status, and reported
accuracy, while Layer 2 performs probabilistic fusion.

## Concurrency and memory ownership

- Static storage only.
- Single producer/single consumer ring buffers.
- Complete TX packets are accepted or rejected atomically.
- Message pointers passed to callbacks are temporary.
- Layer 2 will consume copied, versioned sensor structures—not driver memory.
- Sequence numbers expose dropped or overwritten samples.

## Fault handling

Synchronous traps capture `mcause`, `mepc`, and `mtval`. Unregistered interrupt
sources are disabled to prevent trap storms. Initialization failures enter a
halt state. A hardware watchdog and persistent crash record are still required.
