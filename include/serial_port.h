#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include "uart.h"

#include <stdint.h>

#define SERIAL_PORT_COUNT 3U
#define SERIAL_DEFAULT_RX_BUDGET 64U
#define SERIAL_DEFAULT_TX_BUDGET 16U

typedef struct
{
    uint32_t rx_bytes;
    uint32_t rx_buffered_bytes;
    uint32_t tx_bytes;
    uint32_t rx_overflows;
    uint32_t rx_overrun_errors;
    uint32_t rx_parity_errors;
    uint32_t rx_framing_errors;
    uint32_t tx_queue_full;
} serial_port_stats_t;

int serial_port_init(uart_id_t port, uint32_t baud_rate);
int serial_port_is_initialized(uart_id_t port);

/* Complete writes are queued atomically: success or no bytes accepted. */
int serial_port_write(uart_id_t port, const uint8_t *data, uint16_t length);

/* Nonblocking read from the software RX queue. */
int serial_port_read_byte(uart_id_t port, uint8_t *byte);

/* Poll hardware RX and drain software TX using explicit work budgets. */
uint32_t serial_port_process(
    uart_id_t port,
    uint32_t rx_budget,
    uint32_t tx_budget
);

uint32_t serial_port_process_all(void);

int serial_port_get_stats(uart_id_t port, serial_port_stats_t *stats);
int serial_port_reset_stats(uart_id_t port);

#endif /* SERIAL_PORT_H */
