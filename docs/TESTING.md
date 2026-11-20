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

## Test utilities

| Tool | Purpose |
|---|---|
| `read_heartbeat.py` | Heartbeat timing/source validation |
| `mavlink_ping_test.py` | One addressed round trip |
| `mavlink_stress_test.py` | Full-duplex valid/corrupt traffic stress |
| `read_transport_stats.py` | Firmware diagnostics |
| `read_gps.py` | GPS state/rate/fix validation |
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
