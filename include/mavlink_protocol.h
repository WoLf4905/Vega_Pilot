#ifndef MAVLINK_PROTOCOL_H
#define MAVLINK_PROTOCOL_H

#include <stdint.h>

#include "common/mavlink.h"

/*
 * Application callback for a complete, valid MAVLink message.
 *
 * The message pointer is temporary: the application must not
 * retain it after the callback returns.
 */
typedef void (*mavlink_message_handler_t)(
    const mavlink_message_t *message
);

typedef struct
{
    uint32_t rx_bytes;
    uint32_t rx_messages;
    uint32_t rx_bad_crc;
    uint32_t rx_bad_signature;
    uint32_t rx_unhandled_messages;
    uint32_t tx_messages;
    uint32_t tx_failures;
} mavlink_protocol_stats_t;

/*
 * Initialize the MAVLink parser and handler table.
 */
int mavlink_protocol_init(void);

/*
 * Register an application handler for a MAVLink message ID.
 *
 * Returns:
 *   0  success
 *  -1  invalid argument or protocol not initialized
 *  -2  handler table full
 */
int mavlink_protocol_register_handler(
    uint32_t message_id,
    mavlink_message_handler_t handler
);

/*
 * Serialize a MAVLink message and send its bytes
 * through the transport layer.
 */
int mavlink_protocol_send(const mavlink_message_t *message);

/*
 * Drain received transport bytes, parse them, and dispatch
 * each complete CRC-valid message to its registered handler.
 */
uint32_t mavlink_protocol_process_rx(void);

void mavlink_protocol_get_stats(mavlink_protocol_stats_t *stats);
void mavlink_protocol_reset_stats(void);

#endif
