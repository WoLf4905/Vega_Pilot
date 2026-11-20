#include "board_config.h"
#include "gps_service.h"
#include "serial_port.h"
#include "ubx_protocol.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_CAPACITY 4096U
#define NAV_PVT_LENGTH 92U

static uint8_t mock_rx[MOCK_CAPACITY];
static uint32_t mock_rx_head;
static uint32_t mock_rx_tail;
static uint8_t mock_tx[MOCK_CAPACITY];
static uint32_t mock_tx_length;
static uint32_t mock_active_baud;
static uint32_t mock_init_count;

static void reset_mock_queues(void)
{
    mock_rx_head = 0U;
    mock_rx_tail = 0U;
    mock_tx_length = 0U;
}

static void inject_bytes(const uint8_t *data, uint16_t length)
{
    assert(data != NULL);
    assert(mock_rx_head + length <= MOCK_CAPACITY);
    memcpy(&mock_rx[mock_rx_head], data, length);
    mock_rx_head += length;
}

static void put_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8);
}

static void put_u32_le(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8) & 0xFFU);
    data[2] = (uint8_t)((value >> 16) & 0xFFU);
    data[3] = (uint8_t)(value >> 24);
}

static void put_i32_le(uint8_t *data, int32_t value)
{
    put_u32_le(data, (uint32_t)value);
}

static void inject_ubx(
    uint8_t message_class,
    uint8_t message_id,
    const uint8_t *payload,
    uint16_t payload_length)
{
    uint8_t frame[UBX_MAX_PAYLOAD_LENGTH + UBX_FRAME_OVERHEAD];
    uint16_t frame_length = ubx_build_frame(
        message_class,
        message_id,
        payload,
        payload_length,
        frame,
        sizeof(frame)
    );
    assert(frame_length != 0U);
    inject_bytes(frame, frame_length);
}

static void inject_valset_ack(uint8_t ack_id)
{
    const uint8_t payload[] = {UBX_CLASS_CFG, UBX_ID_CFG_VALSET};
    inject_ubx(UBX_CLASS_ACK, ack_id, payload, sizeof(payload));
}

static void inject_nav_pvt(void)
{
    uint8_t payload[NAV_PVT_LENGTH] = {0};

    put_u32_le(&payload[0], 555000U);
    put_u16_le(&payload[4], 2026U);
    payload[6] = 11U;
    payload[7] = 20U;
    payload[8] = 16U;
    payload[9] = 1U;
    payload[10] = 2U;
    payload[11] = 7U;
    payload[20] = GPS_FIX_3D;
    payload[21] = 1U;
    payload[23] = 12U;
    put_i32_le(&payload[24], 770000000);
    put_i32_le(&payload[28], 120000000);
    put_i32_le(&payload[36], 100000);
    inject_ubx(UBX_CLASS_NAV, UBX_ID_NAV_PVT, payload, sizeof(payload));
}

/* Serial service mocks. */
int serial_port_init(uart_id_t port, uint32_t baud_rate)
{
    if (port != BOARD_GPS_UART || baud_rate == 0U)
    {
        return -1;
    }

    mock_active_baud = baud_rate;
    mock_init_count++;
    reset_mock_queues();
    return 0;
}

int serial_port_is_initialized(uart_id_t port)
{
    return port == BOARD_GPS_UART;
}

int serial_port_write(uart_id_t port, const uint8_t *data, uint16_t length)
{
    if (port != BOARD_GPS_UART || data == NULL ||
        mock_tx_length + length > MOCK_CAPACITY)
    {
        return -1;
    }

    memcpy(&mock_tx[mock_tx_length], data, length);
    mock_tx_length += length;
    return 0;
}

int serial_port_read_byte(uart_id_t port, uint8_t *byte)
{
    if (port != BOARD_GPS_UART || byte == NULL || mock_rx_tail == mock_rx_head)
    {
        return 0;
    }

    *byte = mock_rx[mock_rx_tail++];
    return 1;
}

uint32_t serial_port_process(
    uart_id_t port,
    uint32_t rx_budget,
    uint32_t tx_budget)
{
    (void)rx_budget;
    (void)tx_budget;
    return (port == BOARD_GPS_UART) ? 0U : 0U;
}

uint32_t serial_port_process_all(void)
{
    return 0U;
}

int serial_port_get_stats(uart_id_t port, serial_port_stats_t *stats)
{
    if (port != BOARD_GPS_UART || stats == NULL)
    {
        return -1;
    }
    memset(stats, 0, sizeof(*stats));
    return 0;
}

int serial_port_reset_stats(uart_id_t port)
{
    return (port == BOARD_GPS_UART) ? 0 : -1;
}

static ubx_frame_t parse_only_tx_frame(void)
{
    static ubx_parser_t parser;
    ubx_frame_t frame = {0};
    int complete = 0;

    ubx_parser_init(&parser);
    for (uint32_t i = 0U; i < mock_tx_length; ++i)
    {
        complete += ubx_parser_consume(&parser, mock_tx[i], &frame);
    }
    assert(complete == 1);
    return frame;
}

static void test_configuration_sequence(void)
{
    ubx_frame_t frame;
    gps_service_stats_t stats;
    gps_sample_t sample;
    gps_sample_t early_sample;

    mock_init_count = 0U;
    assert(gps_service_init(0U) == 0);
    assert(mock_active_baud == BOARD_GPS_BOOT_BAUD);
    assert(gps_service_get_state() == GPS_SERVICE_CONFIG_PROTOCOL);

    gps_service_process(0U);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_PROTOCOL_ACK);
    frame = parse_only_tx_frame();
    assert(frame.message_class == UBX_CLASS_CFG);
    assert(frame.message_id == UBX_ID_CFG_VALSET);
    assert(frame.payload[1] == 1U); /* RAM layer only */

    mock_tx_length = 0U;
    inject_valset_ack(UBX_ID_ACK_ACK);
    gps_service_process(1000U);
    assert(gps_service_get_state() == GPS_SERVICE_CONFIG_NAVIGATION);
    gps_service_process(1001U);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_NAVIGATION_ACK);
    frame = parse_only_tx_frame();
    assert(frame.message_class == UBX_CLASS_CFG);
    assert(frame.message_id == UBX_ID_CFG_VALSET);

    mock_tx_length = 0U;
    inject_valset_ack(UBX_ID_ACK_ACK);
    inject_nav_pvt();
    gps_service_process(2000U);
    assert(gps_service_get_state() == GPS_SERVICE_CONFIG_BAUD);
    assert(gps_service_take_sample(&early_sample) == 1);
    gps_service_process(2001U);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_BAUD_SWITCH);
    frame = parse_only_tx_frame();
    assert(frame.message_class == UBX_CLASS_CFG);
    assert(frame.message_id == UBX_ID_CFG_VALSET);

    gps_service_process(202001U);
    assert(mock_active_baud == BOARD_GPS_OPERATIONAL_BAUD);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_DATA);
    frame = parse_only_tx_frame();
    assert(frame.message_class == UBX_CLASS_MON);
    assert(frame.message_id == UBX_ID_MON_VER);

    reset_mock_queues();
    inject_ubx(UBX_CLASS_MON, UBX_ID_MON_VER, NULL, 0U);
    inject_nav_pvt();
    gps_service_process(203000U);
    assert(gps_service_get_state() == GPS_SERVICE_RUNNING);
    assert(gps_service_take_sample(&sample) == 1);
    assert(gps_service_take_sample(&sample) == 0);
    assert(sample.timestamp_received_us == 203000U);
    assert(sample.fix_type == GPS_FIX_3D);
    assert(sample.satellites_used == 12U);
    assert(sample.longitude_deg_e7 == 770000000);

    gps_service_get_stats(&stats);
    assert(stats.configuration_attempts == 3U);
    assert(stats.configuration_acks == 2U);
    assert(stats.configuration_naks == 0U);
    assert(stats.configuration_timeouts == 0U);
    assert(stats.baud_switches == 1U);
    assert(stats.nav_pvt_messages == 2U);
    assert(mock_init_count == 2U);
}

static void test_timeout_changes_probe_baud(void)
{
    gps_service_stats_t stats;

    mock_init_count = 0U;
    assert(gps_service_init(0U) == 0);
    gps_service_process(0U);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_PROTOCOL_ACK);

    gps_service_process(2500000U);
    assert(gps_service_get_state() == GPS_SERVICE_RECOVERY_DELAY);
    gps_service_process(3500000U);
    assert(gps_service_get_state() == GPS_SERVICE_CONFIG_PROTOCOL);
    assert(mock_active_baud == BOARD_GPS_OPERATIONAL_BAUD);

    gps_service_process(3500001U);
    assert(gps_service_get_state() == GPS_SERVICE_WAIT_PROTOCOL_ACK);
    gps_service_process(6000001U);
    assert(gps_service_get_state() == GPS_SERVICE_RECOVERY_DELAY);
    gps_service_process(7000001U);
    assert(gps_service_get_state() == GPS_SERVICE_CONFIG_PROTOCOL);
    assert(mock_active_baud == 9600U);

    gps_service_get_stats(&stats);
    assert(stats.configuration_timeouts == 2U);
    assert(stats.recoveries == 2U);
    assert(mock_init_count == 3U);
}

int main(void)
{
    test_configuration_sequence();
    test_timeout_changes_probe_baud();

    puts("PASS: nonblocking M9N GPS service state-machine tests");
    return 0;
}
