# Stage 0 UART/MAVLink baseline qualification

Date: 2026-11-20

Target: ARIES V3 / THEJAS32, UART0 at 115200 baud.

Qualified firmware image before the generic multi-UART refactor:

```text
SHA-256 aac083c98ffd8c8af5bcc20c6037698a8da49fdce416e2313950476c6c64bea9
```

The VEGA UART external-interrupt path stalled or corrupted bytes under mixed
RX/TX traffic. The accepted baseline therefore uses bounded cooperative UART
polling and leaves UART interrupts disabled.

## Hardware results

| Duration | Valid PING/s | Corrupt frames/s | Valid responses | Loss | Result |
|---:|---:|---:|---:|---:|---|
| 30 s | 5 | 0 | 150/150 | 0% | PASS |
| 60 s | 20 | 0 | 1200/1200 | 0% | PASS |
| 60 s | 20 | 2 | 1200/1200 | 0% | PASS |
| 60 s | 50 | 5 | 3000/3000 | 0% | PASS |
| 60 s | 100 | 10 | 6000/6000 | 0% | PASS |

Highest-load result:

```text
PING latency mean: 7.58 ms
PING latency p95:  7.62 ms
PING latency max: 28.33 ms
RX_ERROR: 0
RX_OVFL:  0
TX_FULL:  0
```

Host tests also pass under AddressSanitizer and UndefinedBehaviorSanitizer,
including ring-buffer stress, transport budgets, queue saturation, MAVLink 1/2
parsing, parser reinitialization, and 11,000 CRC-failure recovery cases.

## UART1 GPS bring-up

The temporary UART1 GPS mapping successfully configured a CUAV NEO 3 / u-blox
M9N from its existing baud state to UBX-only 115200 baud. NAV-PVT was forwarded
as MAVLink `GPS_RAW_INT` at a measured 7.96 Hz with zero UBX checksum errors and
zero UART line errors. The indoor test had no satellite fix, as expected.
