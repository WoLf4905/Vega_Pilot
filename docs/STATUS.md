# Implementation status and roadmap

## Implemented and hardware-validated

### Platform baseline

- RV32 startup and full integer-register trap entry
- Correct 16-byte stack alignment
- Real linker reservations for stack and heap
- SRAM overflow assertions
- Separate RX and RW ELF load segments
- Header dependency tracking and reproducible BIN generation
- Strict first-party warnings-as-errors build
- Stack-usage reports
- Timer tick accumulation without silent coalescing
- Trap and unhandled-interrupt diagnostics

### Communication

- Generic three-UART static serial service
- Independent RX/TX queues, budgets, baud rates, and counters
- Atomic complete-packet queueing
- UART overrun/parity/framing/overflow diagnostics
- Bounded MAVLink parser and handler table
- MAVLink 1 and 2 parsing
- HEARTBEAT, PING, diagnostics, and GPS_RAW_INT
- UART2 SiK telemetry link at 57600 baud
- 20 Hz full-duplex PING with 8 Hz GPS, zero loss and zero new CRC errors
- Live GPS/link logger with PING, sequence-gap, GPS-delivery, UART-delta, and
  radio-status logging

### GPS

- UBX framing/checksum parser
- Oversized and corrupt-frame recovery
- NAV-PVT decoding
- Typed Layer 1 GPS sample
- M9N auto-baud probing
- RAM-only CFG-VALSET configuration
- UBX-only 115200 operation
- Airborne-4g dynamics
- 8 Hz NAV-PVT
- ACK/NAK, timeout, and reconnect state machine
- UART1 hardware bring-up with zero UART/UBX errors

## Current hardware mapping

UART1 is temporarily used for GPS. UART0 remains the default MAVLink link. A
separate bring-up image moves MAVLink to UART2 at 57600 for the SiK telemetry
radio; that link is qualified at 20 Hz full-duplex with 8 Hz GPS. The final
mapping will swap UART1/UART2.

## Host-validated, hardware pending

### I2C bus foundation

- Timeout-bounded I2C0/I2C1 controller with 16-byte transfers
- Host simulation of ACK/NACK, FIFO, register-pointer, timeout, and recovery
- Hardware bus-scan image and MAVLink reporting tool
- I2C hardware scan and stuck-bus recovery not yet characterized

## Next

### Sensor drivers

1. MPU6050 on I2C0 with data-ready GPIO
2. IST8310 on I2C1
3. Generic SPI transaction layer
4. AT25SF161 calibration-record storage

### Sensor processing

1. Device IDs and board/body rotations
2. Raw IMU and magnetometer data contracts
3. Gyroscope stationary calibration
4. Six-position accelerometer calibration
5. Magnetometer hard/soft-iron calibration
6. Temperature compensation hooks
7. Anti-alias filters and bounded decimation
8. 500 Hz estimator handoff

### Layer 2

- Attitude/state estimator
- GPS/magnetometer/IMU fusion
- Innovation and health monitoring
- State and covariance publication

## Not implemented

- Barometer driver
- Hardware watchdog
- Flight logger
- Arming/disarming state machine
- RC input
- Actuator output and mixer
- Flight modes and mission handling
- Control loops
- MAVLink signing/key management
- Sensor redundancy/voting
- Layer 2 estimator
- Safety/failsafe manager

## Flight-safety status

The project is a validated communication/GPS and platform prototype. It must
not command motors or fly a vehicle. Production readiness requires all safety,
estimation, control, watchdog, logging, calibration, and fault-injection work
listed above.
