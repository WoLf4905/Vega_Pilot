#include "mavlink_protocol.h"
#include "mavlink_transport.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_BUFFER_SIZE 65536U

static uint8_t mock_rx[MOCK_BUFFER_SIZE];
static uint32_t mock_rx_head;
static uint32_t mock_rx_tail;
static uint8_t mock_tx[MAVLINK_MAX_PACKET_LEN];
static uint16_t mock_tx_length;
static int mock_write_result;

static uint32_t callback_count;
static uint32_t callback_message_id;
static uint8_t callback_system_id;

static void reset_mock_transport(void)
{
    mock_rx_head = 0U;
    mock_rx_tail = 0U;
    mock_tx_length = 0U;
    mock_write_result = 0;
}

static void feed_bytes(const uint8_t *data, uint32_t length)
{
    assert(data != NULL);
    assert(mock_rx_head + length <= MOCK_BUFFER_SIZE);
    memcpy(&mock_rx[mock_rx_head], data, length);
    mock_rx_head += length;
}

static uint16_t make_heartbeat(uint8_t *packet, uint8_t system_id)
{
    mavlink_message_t message;

    mavlink_msg_heartbeat_pack(
        system_id,
        MAV_COMP_ID_AUTOPILOT1,
        &message,
        MAV_TYPE_QUADROTOR,
        MAV_AUTOPILOT_GENERIC,
        0U,
        0U,
        MAV_STATE_STANDBY
    );

    return mavlink_msg_to_send_buffer(packet, &message);
}

static void test_handler(const mavlink_message_t *message)
{
    callback_count++;
    callback_message_id = message->msgid;
    callback_system_id = message->sysid;
}

/* Mock transport implementation linked in place of src/mavlink_transport.c. */
int mavlink_transport_init(uint32_t baud_rate)
{
    return (baud_rate == 0U) ? -1 : 0;
}

int mavlink_transport_write(const uint8_t *data, uint16_t length)
{
    assert(data != NULL);
    assert(length <= MAVLINK_MAX_PACKET_LEN);

    if (mock_write_result != 0)
    {
        return mock_write_result;
    }

    memcpy(mock_tx, data, length);
    mock_tx_length = length;
    return 0;
}

int mavlink_transport_read_byte(uint8_t *byte)
{
    if (byte == NULL || mock_rx_tail == mock_rx_head)
    {
        return 0;
    }

    *byte = mock_rx[mock_rx_tail++];
    return 1;
}

void mavlink_transport_get_stats(mavlink_transport_stats_t *stats)
{
    if (stats != NULL)
    {
        memset(stats, 0, sizeof(*stats));
    }
}

void mavlink_transport_reset_stats(void)
{
}

static void test_registration(void)
{
    assert(mavlink_protocol_register_handler(0U, test_handler) == -1);
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(0x01000000UL, test_handler) == -1);
    assert(mavlink_protocol_register_handler(0U, NULL) == -1);

    for (uint32_t id = 0U; id < 8U; ++id)
    {
        assert(mavlink_protocol_register_handler(id, test_handler) == 0);
    }

    assert(mavlink_protocol_register_handler(3U, test_handler) == 0);
    assert(mavlink_protocol_register_handler(8U, test_handler) == -2);
}

static void test_receive_and_crc(void)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length;
    mavlink_protocol_stats_t stats;

    reset_mock_transport();
    callback_count = 0U;
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);

    packet_length = make_heartbeat(packet, 42U);
    assert(packet_length > 0U);
    feed_bytes(packet, packet_length);
    assert(mavlink_protocol_process_rx() == packet_length);
    assert(callback_count == 1U);
    assert(callback_message_id == MAVLINK_MSG_ID_HEARTBEAT);
    assert(callback_system_id == 42U);

    packet[packet_length - 1U] ^= 0x5AU;
    feed_bytes(packet, packet_length);
    assert(mavlink_protocol_process_rx() == packet_length);
    assert(callback_count == 1U);

    mavlink_protocol_get_stats(&stats);
    assert(stats.rx_messages == 1U);
    assert(stats.rx_bad_crc == 1U);
    assert(stats.rx_unhandled_messages == 0U);
}

static void test_reinitialization_clears_partial_frame(void)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length = make_heartbeat(packet, 7U);
    uint16_t first_half = packet_length / 2U;

    reset_mock_transport();
    callback_count = 0U;
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);

    feed_bytes(packet, first_half);
    assert(mavlink_protocol_process_rx() == first_half);
    assert(callback_count == 0U);

    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);
    feed_bytes(&packet[first_half], packet_length - first_half);
    assert(mavlink_protocol_process_rx() ==
           (uint32_t)(packet_length - first_half));
    assert(callback_count == 0U);

    feed_bytes(packet, packet_length);
    assert(mavlink_protocol_process_rx() == packet_length);
    assert(callback_count == 1U);
}

static void test_processing_budget(void)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length;
    uint32_t total_processed = 0U;

    reset_mock_transport();
    callback_count = 0U;
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);

    for (uint32_t i = 0U; i < 20U; ++i)
    {
        packet_length = make_heartbeat(packet, (uint8_t)(i + 1U));
        feed_bytes(packet, packet_length);
    }

    total_processed += mavlink_protocol_process_rx();
    assert(total_processed == 256U);
    assert(callback_count < 20U);

    while (mock_rx_tail != mock_rx_head)
    {
        total_processed += mavlink_protocol_process_rx();
    }

    assert(total_processed == mock_rx_head);
    assert(callback_count == 20U);
}

static void test_send_statistics(void)
{
    mavlink_message_t message;
    mavlink_protocol_stats_t stats;

    reset_mock_transport();
    assert(mavlink_protocol_init() == 0);

    mavlink_msg_heartbeat_pack(
        1U,
        MAV_COMP_ID_AUTOPILOT1,
        &message,
        MAV_TYPE_QUADROTOR,
        MAV_AUTOPILOT_GENERIC,
        0U,
        0U,
        MAV_STATE_STANDBY
    );

    assert(mavlink_protocol_send(&message) == 0);
    assert(mock_tx_length > 0U);

    mock_write_result = -2;
    assert(mavlink_protocol_send(&message) == -2);

    mavlink_protocol_get_stats(&stats);
    assert(stats.tx_messages == 1U);
    assert(stats.tx_failures == 1U);

    mavlink_protocol_reset_stats();
    mavlink_protocol_get_stats(&stats);
    assert(stats.tx_messages == 0U);
    assert(stats.tx_failures == 0U);
}

static void test_crc_recovery_stress(void)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint8_t corrupt[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length;
    mavlink_protocol_stats_t stats;

    reset_mock_transport();
    callback_count = 0U;
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);

    for (uint32_t batch = 0U; batch < 100U; ++batch)
    {
        for (uint32_t frame = 0U; frame < 100U; ++frame)
        {
            packet_length = make_heartbeat(packet, 33U);
            memcpy(corrupt, packet, packet_length);

            /* Corrupt a payload byte while retaining the original checksum. */
            assert(packet_length > 13U);
            corrupt[12] ^= (uint8_t)(0x01U + (frame & 0x7FU));
            feed_bytes(corrupt, packet_length);

            if ((frame % 10U) == 9U)
            {
                feed_bytes(packet, packet_length);
            }
        }

        while (mock_rx_tail != mock_rx_head)
        {
            (void)mavlink_protocol_process_rx();
        }

        /* Reuse the mock transport storage without resetting parser state. */
        mock_rx_head = 0U;
        mock_rx_tail = 0U;
    }

    mavlink_protocol_get_stats(&stats);
    assert(stats.rx_bad_crc == 10000U);
    assert(stats.rx_messages == 1000U);
    assert(callback_count == 1000U);
}

static void test_mavlink1_crc_recovery(void)
{
    uint8_t packet[MAVLINK_MAX_PACKET_LEN];
    uint8_t corrupt[MAVLINK_MAX_PACKET_LEN];
    uint16_t packet_length;
    mavlink_protocol_stats_t stats;

    reset_mock_transport();
    callback_count = 0U;
    assert(mavlink_protocol_init() == 0);
    assert(mavlink_protocol_register_handler(
        MAVLINK_MSG_ID_HEARTBEAT, test_handler) == 0);

    /* pymavlink starts in MAVLink 1 until it observes a MAVLink 2 peer. */
    mavlink_set_proto_version(MAVLINK_COMM_0, 1U);

    for (uint32_t frame = 0U; frame < 1000U; ++frame)
    {
        packet_length = make_heartbeat(packet, 44U);
        assert(packet[0] == MAVLINK_STX_MAVLINK1);
        memcpy(corrupt, packet, packet_length);
        corrupt[8] ^= 0x55U;

        feed_bytes(corrupt, packet_length);
        feed_bytes(packet, packet_length);

        while (mock_rx_tail != mock_rx_head)
        {
            (void)mavlink_protocol_process_rx();
        }

        mock_rx_head = 0U;
        mock_rx_tail = 0U;
    }

    mavlink_set_proto_version(MAVLINK_COMM_0, 2U);
    mavlink_protocol_get_stats(&stats);
    assert(stats.rx_bad_crc == 1000U);
    assert(stats.rx_messages == 1000U);
    assert(callback_count == 1000U);
}

int main(void)
{
    test_registration();
    test_receive_and_crc();
    test_reinitialization_clears_partial_frame();
    test_processing_budget();
    test_send_statistics();
    test_crc_recovery_stress();
    test_mavlink1_crc_recovery();

    puts("PASS: MAVLink protocol host tests");
    return 0;
}
