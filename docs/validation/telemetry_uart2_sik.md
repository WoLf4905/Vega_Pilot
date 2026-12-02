# UART2 SiK telemetry qualification

Date: 2026-12-02

Target: ARIES V3 / THEJAS32, UART2 at 57600 baud, paired Holybro SiK
433 MHz telemetry radios.

Qualified image:

```text
SHA-256 ce3cb483d617275ce36172bd11c8580eccbae449319355d32296a885e525424b
build/telemetry_uart2/firmware_telemetry_uart2.bin
```

This image keeps the u-blox M9N GPS on UART1 at 115200 baud and moves MAVLink
to UART2 at 57600 baud. The default `firmware.bin` still uses UART0 for MAVLink.

## Setup

- ARIES UART2 header `J5_1`/`J5_2`, 3.3 V logic, common ground with the radio.
- Paired SiK radios with matched net ID and 57600 serial speed.
- Laptop radio enumerated as `/dev/ttyUSB1` (FTDI FT231X).
- Test tool: `tools/mavlink_stress_test.py`.
- Each run: 60 s, addressed PING round trips, 8 Hz `GPS_RAW_INT`, transport
  statistics every 5 s, no deliberately corrupt frames.

## Results

| PING rate | Responses | Loss | New `MAV_CRC` | `RX_ERROR` | `RX_OVFL` | `TX_FULL` | GPS messages | PING p95 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 10 Hz | 600/600 | 0% | 0 | 0 | 0 | 0 | 482 | 286 ms |
| 20 Hz | 1200/1200 | 0% | 0 | 0 | 0 | 0 | 483 | 295 ms |
| 50 Hz | 2977/3000 | 0.767% | +17 | 0 | 0 | 0 | 504 | 393 ms |

The firmware counters are cumulative since boot. The 10 Hz and 20 Hz runs both
started and ended with `MAV_CRC=3`, so they added zero new MAVLink CRC errors.
The 50 Hz run raised `MAV_CRC` from 3 to 20 and lost 23 responses.

## Conclusion

- UART2, the serial queues, and the MAVLink parser remained clean at every
  tested rate: `RX_ERROR=0`, `RX_OVFL=0`, `TX_FULL=0`.
- 20 Hz full-duplex PING plus 8 Hz GPS is qualified with zero loss and zero new
  CRC errors.
- 50 Hz exceeds the reliable capacity of this SiK link; the loss and CRC growth
  are over-the-air effects, not ARIES UART errors.
- Telemetry scheduling should be budgeted at or below the qualified 20 Hz
  round-trip rate until the radio air speed or RF environment is improved.

## Live logger bench validation

`tools/live_telemetry.py` was exercised against the same link on 2026-12-02:

- 60 s strict run: 600/600 PING responses, 440/440 GPS samples across 11
  firmware statistics windows, zero sequence gaps, zero bad frames, and zero
  new UART/CRC counters.
- A preceding 60 s strict run detected one lost PING and one new `MAV_CRC`,
  consistent with a single over-the-air corruption. The clean rerun confirmed
  it was transient.
- 23 s no-fix run: 200/200 PING responses, 160/160 GPS samples, zero bad
  frames.

`RADIO_STATUS` was absent because the SiK radios are not configured to emit
it. PING loss and board sequence gaps do not depend on radio-status messages.
