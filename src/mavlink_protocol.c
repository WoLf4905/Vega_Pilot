
#include "mavlink_protocol.h"
#include "mavlink_transport.h"

#include <stdint.h>
#include <string.h>

#define MAVLINK_HANDLER_TABLE_SIZE 8U
#define MAVLINK_MESSAGE_ID_MAX     0x00FFFFFFUL
#define MAVLINK_RX_PROCESS_BUDGET  256U

typedef struct
{
    uint32_t message_id;
    mavlink_message_handler_t handler;
    uint8_t registered;
} handler_entry_t;

/*
 * Application message-handler table.
 */
static handler_entry_t handler_table[MAVLINK_HANDLER_TABLE_SIZE];

/*
 * MAVLink parser state.
 */
static mavlink_message_t rx_message;
static mavlink_status_t rx_status;

static uint8_t protocol_initialized = 0U;
static mavlink_protocol_stats_t protocol_stats;

/*
 * Initialize the MAVLink protocol layer.
 *
 * The UART transport must already be initialized.
 */
int mavlink_protocol_init(void)
{
    uint32_t i;
    mavlink_message_t *channel_buffer;
    mavlink_status_t *channel_status;

    protocol_initialized = 0U;

    for (i = 0U; i < MAVLINK_HANDLER_TABLE_SIZE; ++i)
    {
        handler_table[i].message_id = 0U;
        handler_table[i].handler = 0;
        handler_table[i].registered = 0U;
    }

    memset(&rx_message, 0, sizeof(rx_message));
    memset(&rx_status, 0, sizeof(rx_status));

    /* MAVLink's header-only parser keeps per-channel state in this translation
     * unit. Reset both that internal state and the caller-visible snapshots. */
    channel_buffer = mavlink_get_channel_buffer(MAVLINK_COMM_0);
    channel_status = mavlink_get_channel_status(MAVLINK_COMM_0);
    memset(channel_buffer, 0, sizeof(*channel_buffer));
    memset(channel_status, 0, sizeof(*channel_status));
    mavlink_reset_channel_status(MAVLINK_COMM_0);

    mavlink_protocol_reset_stats();

    protocol_initialized = 1U;

    return 0;
}

/*
 * Register an application callback for a MAVLink message ID.
 */
int mavlink_protocol_register_handler(
    uint32_t message_id,
    mavlink_message_handler_t handler)
{
    uint32_t i;

    if (!protocol_initialized || handler == 0 ||
        message_id > MAVLINK_MESSAGE_ID_MAX)
    {
        return -1;
    }

    /*
     * If this message ID is already registered,
     * replace its existing callback.
     */
    for (i = 0U; i < MAVLINK_HANDLER_TABLE_SIZE; ++i)
    {
        if (handler_table[i].registered &&
            handler_table[i].message_id == message_id)
        {
            handler_table[i].handler = handler;
            return 0;
        }
    }

    /*
     * Otherwise, find an empty entry.
     */
    for (i = 0U; i < MAVLINK_HANDLER_TABLE_SIZE; ++i)
    {
        if (!handler_table[i].registered)
        {
            handler_table[i].message_id = message_id;
            handler_table[i].handler = handler;
            handler_table[i].registered = 1U;

            return 0;
        }
    }

    return -2;
}

/*
 * Serialize a MAVLink message and pass its bytes
 * to the transport layer.
 */
int mavlink_protocol_send(const mavlink_message_t *message)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length;
    int result;

    if (!protocol_initialized || message == 0)
    {
        return -1;
    }

    /*
     * Convert the MAVLink message structure into
     * its serialized byte representation.
     */
    packet_length = mavlink_msg_to_send_buffer(
        packet,
        message
    );

    if (packet_length == 0U)
    {
        return -2;
    }

    /*
     * Queue the serialized bytes for UART transmission.
     */
    result = mavlink_transport_write(
        packet,
        packet_length
    );

    if (result == 0)
    {
        protocol_stats.tx_messages++;
    }
    else
    {
        protocol_stats.tx_failures++;
    }

    return result;
}

/*
 * Process all currently available RX bytes.
 *
 * This function runs in main/application context,
 * not inside the UART interrupt handler.
 */
uint32_t mavlink_protocol_process_rx(void)
{
    uint8_t received_byte;
    uint8_t framing_result;
    uint32_t i;
    uint32_t processed = 0U;
    uint8_t handled;

    if (!protocol_initialized)
    {
        return 0U;
    }

    /*
     * Drain the transport RX queue.
     */
    while (processed < MAVLINK_RX_PROCESS_BUDGET &&
           mavlink_transport_read_byte(&received_byte))
    {
        processed++;
        protocol_stats.rx_bytes++;
        /*
         * Feed one byte into the MAVLink parser.
         *
         * The parser maintains its state between calls.
         */
        framing_result = mavlink_frame_char(
            MAVLINK_COMM_0,
            received_byte,
            &rx_message,
            &rx_status
        );

        /*
         * Dispatch only complete, CRC-valid messages.
         */
        if (framing_result == MAVLINK_FRAMING_OK)
        {
            protocol_stats.rx_messages++;
            handled = 0U;

            for (i = 0U; i < MAVLINK_HANDLER_TABLE_SIZE; ++i)
            {
                if (handler_table[i].registered &&
                    handler_table[i].message_id == rx_message.msgid)
                {
                    handler_table[i].handler(&rx_message);
                    handled = 1U;
                    break;
                }
            }

            if (handled == 0U)
            {
                protocol_stats.rx_unhandled_messages++;
            }
        }
        else if (framing_result == MAVLINK_FRAMING_BAD_CRC)
        {
            protocol_stats.rx_bad_crc++;
        }
        else if (framing_result == MAVLINK_FRAMING_BAD_SIGNATURE)
        {
            protocol_stats.rx_bad_signature++;
        }
    }

    return processed;
}

void mavlink_protocol_get_stats(mavlink_protocol_stats_t *stats)
{
    if (stats == (mavlink_protocol_stats_t *)0)
    {
        return;
    }

    *stats = protocol_stats;
}

void mavlink_protocol_reset_stats(void)
{
    memset(&protocol_stats, 0, sizeof(protocol_stats));
}
