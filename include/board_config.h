#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "uart.h"

/* ARIES V3 Layer 1 serial assignment. UART0 remains the validated baseline
 * link until the external telemetry/GPS harness is connected and qualified. */
#define BOARD_DEBUG_UART              UART_0
/* Temporary bring-up mapping: GPS is connected to UART1 while UART2 wiring is
 * diagnosed. Swap these two definitions for the final airframe harness. */
#define BOARD_GPS_UART                UART_1
#define BOARD_TELEMETRY_UART          UART_2

#define BOARD_DEBUG_BAUD              115200U
#define BOARD_TELEMETRY_BAUD          57600U
#define BOARD_GPS_BOOT_BAUD           38400U
#define BOARD_GPS_OPERATIONAL_BAUD    115200U

#define BOARD_MAVLINK_UART            BOARD_DEBUG_UART
#define BOARD_MAVLINK_BAUD            BOARD_DEBUG_BAUD

#endif /* BOARD_CONFIG_H */
