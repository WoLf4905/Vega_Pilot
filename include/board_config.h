#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "uart.h"

/* ARIES V3 Layer 1 serial assignment. UART0 remains the validated baseline
 * link until the external telemetry/GPS harness is connected and qualified.
 * The Makefile can override the GPS/telemetry mapping without editing this
 * file, for example: make GPS_UART=UART_2 TELEMETRY_UART=UART_1 */
#define BOARD_DEBUG_UART              UART_0

#ifndef BOARD_GPS_UART
#define BOARD_GPS_UART                UART_1
#endif

#ifndef BOARD_TELEMETRY_UART
#define BOARD_TELEMETRY_UART          UART_2
#endif

#define BOARD_DEBUG_BAUD              115200U
#define BOARD_TELEMETRY_BAUD          57600U
#define BOARD_GPS_BOOT_BAUD           38400U
#define BOARD_GPS_OPERATIONAL_BAUD    115200U

#ifndef BOARD_MAVLINK_UART
#define BOARD_MAVLINK_UART            BOARD_DEBUG_UART
#endif

#ifndef BOARD_MAVLINK_BAUD
#define BOARD_MAVLINK_BAUD            BOARD_DEBUG_BAUD
#endif

#endif /* BOARD_CONFIG_H */
