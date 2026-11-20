#include "gps_service.h"

#include "board_config.h"
#include "serial_port.h"
#include "ubx_protocol.h"

#include <stdint.h>
#include <string.h>

#define GPS_RX_BUDGET 256U
#define GPS_TX_BUDGET 64U
#define GPS_PARSE_BUDGET 512U
#define GPS_ACK_TIMEOUT_US 2500000ULL
#define GPS_BAUD_SETTLE_US 200000ULL
#define GPS_DATA_TIMEOUT_US 3000000ULL
#define GPS_RECOVERY_DELAY_US 1000000ULL

#define UBX_CFG_LAYER_RAM (1U << 0)

#define UBX_CFG_KEY_UART1_BAUDRATE       0x40520001UL
#define UBX_CFG_KEY_UART1_STOPBITS       0x20520002UL
#define UBX_CFG_KEY_UART1_DATABITS       0x20520003UL
#define UBX_CFG_KEY_UART1_PARITY         0x20520004UL
#define UBX_CFG_KEY_UART1_IN_UBX         0x10730001UL
#define UBX_CFG_KEY_UART1_IN_NMEA        0x10730002UL
#define UBX_CFG_KEY_UART1_IN_RTCM3       0x10730004UL
#define UBX_CFG_KEY_UART1_OUT_UBX        0x10740001UL
#define UBX_CFG_KEY_UART1_OUT_NMEA       0x10740002UL
#define UBX_CFG_KEY_NAV_FIX_MODE         0x20110011UL
#define UBX_CFG_KEY_NAV_DYNAMIC_MODEL    0x20110021UL
#define UBX_CFG_KEY_RATE_MEAS            0x30210001UL
#define UBX_CFG_KEY_RATE_NAV             0x30210002UL
#define UBX_CFG_KEY_RATE_TIME_REF        0x20210003UL
#define UBX_CFG_KEY_NAV_PVT_UART1        0x20910007UL

#define GPS_DYNAMIC_MODEL_AIRBORNE_4G 8U
#define GPS_FIX_MODE_AUTO_2D_3D 3U
#define GPS_MEASUREMENT_PERIOD_MS 125U

#define VALSET_BUFFER_SIZE 128U
#define UBX_TX_FRAME_SIZE (VALSET_BUFFER_SIZE + UBX_FRAME_OVERHEAD)

static const uint32_t gps_probe_bauds[] = {
    38400U,
    115200U,
    9600U,
    57600U,
    230400U,
    460800U
};

#define GPS_PROBE_BAUD_COUNT \
    (sizeof(gps_probe_bauds) / sizeof(gps_probe_bauds[0]))

typedef enum
{
    GPS_ACK_NONE = 0,
    GPS_ACK_RECEIVED,
    GPS_NAK_RECEIVED
} gps_ack_result_t;

typedef struct
{
    uint8_t data[VALSET_BUFFER_SIZE];
    uint16_t length;
} valset_builder_t;

typedef struct
{
    gps_service_state_t state;
    uint32_t active_baud;
    uint32_t sample_sequence;
    uint32_t probe_baud_index;
    uint64_t deadline_us;
    uint64_t last_frame_us;
    gps_ack_result_t ack_result;
    uint8_t sample_pending;
    uint8_t mon_ver_received;
    gps_sample_t latest_sample;
    ubx_parser_t parser;
    gps_service_stats_t stats;
} gps_service_context_t;

static gps_service_context_t gps;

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

static void valset_begin(valset_builder_t *builder)
{
    memset(builder, 0, sizeof(*builder));
    builder->data[0] = 0U;
    builder->data[1] = UBX_CFG_LAYER_RAM;
    builder->data[2] = 0U;
    builder->data[3] = 0U;
    builder->length = 4U;
}

static int valset_add_u1(
    valset_builder_t *builder,
    uint32_t key,
    uint8_t value)
{
    if ((uint32_t)builder->length + 5U > VALSET_BUFFER_SIZE)
    {
        return -1;
    }

    put_u32_le(&builder->data[builder->length], key);
    builder->length += 4U;
    builder->data[builder->length++] = value;
    return 0;
}

static int valset_add_u2(
    valset_builder_t *builder,
    uint32_t key,
    uint16_t value)
{
    if ((uint32_t)builder->length + 6U > VALSET_BUFFER_SIZE)
    {
        return -1;
    }

    put_u32_le(&builder->data[builder->length], key);
    builder->length += 4U;
    put_u16_le(&builder->data[builder->length], value);
    builder->length += 2U;
    return 0;
}

static int valset_add_u4(
    valset_builder_t *builder,
    uint32_t key,
    uint32_t value)
{
    if ((uint32_t)builder->length + 8U > VALSET_BUFFER_SIZE)
    {
        return -1;
    }

    put_u32_le(&builder->data[builder->length], key);
    builder->length += 4U;
    put_u32_le(&builder->data[builder->length], value);
    builder->length += 4U;
    return 0;
}

static int send_ubx(
    uint8_t message_class,
    uint8_t message_id,
    const uint8_t *payload,
    uint16_t payload_length)
{
    uint8_t frame[UBX_TX_FRAME_SIZE];
    uint16_t frame_length = ubx_build_frame(
        message_class,
        message_id,
        payload,
        payload_length,
        frame,
        sizeof(frame)
    );

    if (frame_length == 0U)
    {
        return -1;
    }

    return serial_port_write(BOARD_GPS_UART, frame, frame_length);
}

static int send_valset(const valset_builder_t *builder)
{
    gps.ack_result = GPS_ACK_NONE;
    gps.stats.configuration_attempts++;
    return send_ubx(
        UBX_CLASS_CFG,
        UBX_ID_CFG_VALSET,
        builder->data,
        builder->length
    );
}

static int send_protocol_configuration(void)
{
    valset_builder_t builder;

    valset_begin(&builder);
    if (valset_add_u1(&builder, UBX_CFG_KEY_UART1_STOPBITS, 1U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_DATABITS, 0U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_PARITY, 0U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_IN_UBX, 1U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_IN_NMEA, 0U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_IN_RTCM3, 1U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_OUT_UBX, 1U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_UART1_OUT_NMEA, 0U) != 0)
    {
        return -1;
    }

    return send_valset(&builder);
}

static int send_navigation_configuration(void)
{
    valset_builder_t builder;

    valset_begin(&builder);
    if (valset_add_u1(
            &builder,
            UBX_CFG_KEY_NAV_DYNAMIC_MODEL,
            GPS_DYNAMIC_MODEL_AIRBORNE_4G) != 0 ||
        valset_add_u1(
            &builder,
            UBX_CFG_KEY_NAV_FIX_MODE,
            GPS_FIX_MODE_AUTO_2D_3D) != 0 ||
        valset_add_u2(
            &builder,
            UBX_CFG_KEY_RATE_MEAS,
            GPS_MEASUREMENT_PERIOD_MS) != 0 ||
        valset_add_u2(&builder, UBX_CFG_KEY_RATE_NAV, 1U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_RATE_TIME_REF, 0U) != 0 ||
        valset_add_u1(&builder, UBX_CFG_KEY_NAV_PVT_UART1, 1U) != 0)
    {
        return -1;
    }

    return send_valset(&builder);
}

static int send_baud_configuration(void)
{
    valset_builder_t builder;

    valset_begin(&builder);
    if (valset_add_u4(
            &builder,
            UBX_CFG_KEY_UART1_BAUDRATE,
            BOARD_GPS_OPERATIONAL_BAUD) != 0)
    {
        return -1;
    }

    return send_valset(&builder);
}

static void begin_recovery(uint64_t now_us)
{
    gps.state = GPS_SERVICE_RECOVERY_DELAY;
    gps.deadline_us = now_us + GPS_RECOVERY_DELAY_US;
    gps.stats.recoveries++;
}

static int start_at_baud_index(uint32_t baud_index)
{
    uint32_t baud_rate;

    if (baud_index >= GPS_PROBE_BAUD_COUNT)
    {
        return -1;
    }

    baud_rate = gps_probe_bauds[baud_index];
    if (serial_port_init(BOARD_GPS_UART, baud_rate) != 0)
    {
        return -1;
    }

    gps.active_baud = baud_rate;
    gps.probe_baud_index = baud_index;
    gps.stats.active_baud = baud_rate;
    gps.ack_result = GPS_ACK_NONE;
    gps.mon_ver_received = 0U;
    ubx_parser_init(&gps.parser);
    gps.state = GPS_SERVICE_CONFIG_PROTOCOL;
    return 0;
}

static void handle_frame(const ubx_frame_t *frame, uint64_t now_us)
{
    gps.last_frame_us = now_us;

    if (frame->message_class == UBX_CLASS_ACK &&
        frame->payload_length >= 2U &&
        frame->payload[0] == UBX_CLASS_CFG &&
        frame->payload[1] == UBX_ID_CFG_VALSET)
    {
        if (frame->message_id == UBX_ID_ACK_ACK)
        {
            gps.ack_result = GPS_ACK_RECEIVED;
            gps.stats.configuration_acks++;
        }
        else if (frame->message_id == UBX_ID_ACK_NAK)
        {
            gps.ack_result = GPS_NAK_RECEIVED;
            gps.stats.configuration_naks++;
        }
        return;
    }

    if (frame->message_class == UBX_CLASS_MON &&
        frame->message_id == UBX_ID_MON_VER)
    {
        gps.mon_ver_received = 1U;
        return;
    }

    if (frame->message_class == UBX_CLASS_NAV &&
        frame->message_id == UBX_ID_NAV_PVT)
    {
        if (ubx_decode_nav_pvt(
                frame,
                now_us,
                gps.sample_sequence++,
                &gps.latest_sample) == 0)
        {
            if (gps.sample_pending != 0U)
            {
                gps.stats.samples_overwritten++;
            }
            gps.sample_pending = 1U;
            gps.stats.nav_pvt_messages++;

            /* NAV-PVT can start immediately after the navigation VALSET while
             * the service still needs to move both ends to 115200 baud. Do not
             * let an early epoch skip the remaining configuration states. */
            if (gps.state == GPS_SERVICE_WAIT_DATA ||
                gps.state == GPS_SERVICE_RUNNING)
            {
                gps.state = GPS_SERVICE_RUNNING;
                gps.deadline_us = now_us + GPS_DATA_TIMEOUT_US;
            }
        }
        else
        {
            gps.stats.invalid_nav_pvt_messages++;
        }
    }
}

static void process_serial(uint64_t now_us)
{
    uint8_t byte;
    ubx_frame_t frame;
    uint32_t processed = 0U;

    (void)serial_port_process(
        BOARD_GPS_UART,
        GPS_RX_BUDGET,
        GPS_TX_BUDGET
    );

    while (processed < GPS_PARSE_BUDGET &&
           serial_port_read_byte(BOARD_GPS_UART, &byte) == 1)
    {
        processed++;
        gps.stats.serial_rx_bytes++;
        if (ubx_parser_consume(&gps.parser, byte, &frame) == 1)
        {
            handle_frame(&frame, now_us);
        }
    }
}

int gps_service_init(uint64_t now_us)
{
    memset(&gps, 0, sizeof(gps));
    gps.state = GPS_SERVICE_OFF;

    if (start_at_baud_index(0U) != 0)
    {
        return -1;
    }

    gps.deadline_us = now_us;
    return 0;
}

void gps_service_process(uint64_t now_us)
{
    process_serial(now_us);

    switch (gps.state)
    {
        case GPS_SERVICE_CONFIG_PROTOCOL:
            if (send_protocol_configuration() == 0)
            {
                gps.state = GPS_SERVICE_WAIT_PROTOCOL_ACK;
                gps.deadline_us = now_us + GPS_ACK_TIMEOUT_US;
            }
            else
            {
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_WAIT_PROTOCOL_ACK:
            if (gps.ack_result == GPS_ACK_RECEIVED)
            {
                gps.state = GPS_SERVICE_CONFIG_NAVIGATION;
            }
            else if (gps.ack_result == GPS_NAK_RECEIVED)
            {
                begin_recovery(now_us);
            }
            else if (now_us >= gps.deadline_us)
            {
                gps.stats.configuration_timeouts++;
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_CONFIG_NAVIGATION:
            if (send_navigation_configuration() == 0)
            {
                gps.state = GPS_SERVICE_WAIT_NAVIGATION_ACK;
                gps.deadline_us = now_us + GPS_ACK_TIMEOUT_US;
            }
            else
            {
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_WAIT_NAVIGATION_ACK:
            if (gps.ack_result == GPS_ACK_RECEIVED)
            {
                if (gps.active_baud == BOARD_GPS_OPERATIONAL_BAUD)
                {
                    (void)send_ubx(UBX_CLASS_MON, UBX_ID_MON_VER, NULL, 0U);
                    gps.state = GPS_SERVICE_WAIT_DATA;
                    gps.deadline_us = now_us + GPS_DATA_TIMEOUT_US;
                }
                else
                {
                    gps.state = GPS_SERVICE_CONFIG_BAUD;
                }
            }
            else if (gps.ack_result == GPS_NAK_RECEIVED)
            {
                begin_recovery(now_us);
            }
            else if (now_us >= gps.deadline_us)
            {
                gps.stats.configuration_timeouts++;
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_CONFIG_BAUD:
            if (send_baud_configuration() == 0)
            {
                gps.state = GPS_SERVICE_WAIT_BAUD_SWITCH;
                gps.deadline_us = now_us + GPS_BAUD_SETTLE_US;
            }
            else
            {
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_WAIT_BAUD_SWITCH:
            if (now_us >= gps.deadline_us)
            {
                if (serial_port_init(
                        BOARD_GPS_UART,
                        BOARD_GPS_OPERATIONAL_BAUD) != 0)
                {
                    begin_recovery(now_us);
                    break;
                }

                gps.active_baud = BOARD_GPS_OPERATIONAL_BAUD;
                gps.probe_baud_index = 1U;
                gps.stats.active_baud = BOARD_GPS_OPERATIONAL_BAUD;
                gps.stats.baud_switches++;
                ubx_parser_init(&gps.parser);
                (void)send_ubx(UBX_CLASS_MON, UBX_ID_MON_VER, NULL, 0U);
                gps.state = GPS_SERVICE_WAIT_DATA;
                gps.deadline_us = now_us + GPS_DATA_TIMEOUT_US;
            }
            break;

        case GPS_SERVICE_WAIT_DATA:
            if (gps.mon_ver_received != 0U)
            {
                /* Version response proves the baud/protocol path. NAV-PVT will
                 * promote the service to RUNNING when the first epoch arrives. */
                gps.deadline_us = now_us + GPS_DATA_TIMEOUT_US;
                gps.mon_ver_received = 0U;
            }
            else if (now_us >= gps.deadline_us)
            {
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_RUNNING:
            if (now_us >= gps.deadline_us)
            {
                begin_recovery(now_us);
            }
            break;

        case GPS_SERVICE_RECOVERY_DELAY:
            if (now_us >= gps.deadline_us)
            {
                uint32_t next_baud_index =
                    (gps.probe_baud_index + 1U) % GPS_PROBE_BAUD_COUNT;

                if (start_at_baud_index(next_baud_index) != 0)
                {
                    gps.deadline_us = now_us + GPS_RECOVERY_DELAY_US;
                }
            }
            break;

        case GPS_SERVICE_OFF:
        default:
            break;
    }

    gps.stats.state = gps.state;
    gps.stats.active_baud = gps.active_baud;
    ubx_parser_get_stats(&gps.parser, &gps.stats.parser);
}

int gps_service_take_sample(gps_sample_t *sample)
{
    if (sample == (gps_sample_t *)0 || gps.sample_pending == 0U)
    {
        return 0;
    }

    *sample = gps.latest_sample;
    gps.sample_pending = 0U;
    return 1;
}

void gps_service_get_stats(gps_service_stats_t *stats)
{
    serial_port_stats_t serial_stats;

    if (stats == (gps_service_stats_t *)0)
    {
        return;
    }

    *stats = gps.stats;
    stats->state = gps.state;
    stats->active_baud = gps.active_baud;
    ubx_parser_get_stats(&gps.parser, &stats->parser);

    if (serial_port_get_stats(BOARD_GPS_UART, &serial_stats) == 0)
    {
        stats->serial_errors = serial_stats.rx_overrun_errors +
            serial_stats.rx_parity_errors +
            serial_stats.rx_framing_errors;
    }
}

gps_service_state_t gps_service_get_state(void)
{
    return gps.state;
}
