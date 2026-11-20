#ifndef MAVLINK_TRANSPORT_H
#define MAVLINK_TRANSPORT_H

#include <stdint.h>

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
} mavlink_transport_stats_t;

int mavlink_transport_init(uint32_t baud_rate);

int mavlink_transport_write(const uint8_t *data, uint16_t length);

int mavlink_transport_read_byte(uint8_t *byte);

/* Poll RX and drain queued TX with fixed per-call work budgets. */
uint32_t mavlink_transport_process_io(void);

void mavlink_transport_get_stats(mavlink_transport_stats_t *stats);

void mavlink_transport_reset_stats(void);

#endif
