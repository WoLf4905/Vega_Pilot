#include "ubx_protocol.h"

#include <stdint.h>
#include <string.h>

#define UBX_NAV_PVT_CORE_LENGTH 84U

#define UBX_NAV_PVT_VALID_DATE          (1U << 0)
#define UBX_NAV_PVT_VALID_TIME          (1U << 1)
#define UBX_NAV_PVT_FULLY_RESOLVED      (1U << 2)
#define UBX_NAV_PVT_FLAG_FIX_OK         (1U << 0)
#define UBX_NAV_PVT_FLAG_DIFFERENTIAL   (1U << 1)
#define UBX_NAV_PVT_FLAG_HEADING_VALID  (1U << 5)

static void checksum_add(uint8_t byte, uint8_t *checksum_a, uint8_t *checksum_b)
{
    *checksum_a = (uint8_t)(*checksum_a + byte);
    *checksum_b = (uint8_t)(*checksum_b + *checksum_a);
}

static void parser_reset(ubx_parser_t *parser, uint8_t final_byte)
{
    parser->state = (final_byte == UBX_SYNC_1)
        ? UBX_PARSE_SYNC_2
        : UBX_PARSE_SYNC_1;
    parser->payload_index = 0U;
    parser->payload_length = 0U;
    parser->checksum_a = 0U;
    parser->checksum_b = 0U;
    parser->received_checksum_a = 0U;
}

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static int32_t read_i32_le(const uint8_t *data)
{
    return (int32_t)read_u32_le(data);
}

void ubx_parser_init(ubx_parser_t *parser)
{
    if (parser == (ubx_parser_t *)0)
    {
        return;
    }

    memset(parser, 0, sizeof(*parser));
    parser->state = UBX_PARSE_SYNC_1;
}

int ubx_parser_consume(
    ubx_parser_t *parser,
    uint8_t byte,
    ubx_frame_t *frame)
{
    if (parser == (ubx_parser_t *)0 || frame == (ubx_frame_t *)0)
    {
        return 0;
    }

    parser->stats.bytes_received++;

    switch (parser->state)
    {
        case UBX_PARSE_SYNC_1:
            if (byte == UBX_SYNC_1)
            {
                parser->state = UBX_PARSE_SYNC_2;
            }
            break;

        case UBX_PARSE_SYNC_2:
            if (byte == UBX_SYNC_2)
            {
                parser->checksum_a = 0U;
                parser->checksum_b = 0U;
                parser->state = UBX_PARSE_CLASS;
            }
            else if (byte == UBX_SYNC_1)
            {
                parser->stats.sync_restarts++;
            }
            else
            {
                parser->state = UBX_PARSE_SYNC_1;
            }
            break;

        case UBX_PARSE_CLASS:
            parser->message_class = byte;
            checksum_add(byte, &parser->checksum_a, &parser->checksum_b);
            parser->state = UBX_PARSE_ID;
            break;

        case UBX_PARSE_ID:
            parser->message_id = byte;
            checksum_add(byte, &parser->checksum_a, &parser->checksum_b);
            parser->state = UBX_PARSE_LENGTH_1;
            break;

        case UBX_PARSE_LENGTH_1:
            parser->payload_length = byte;
            checksum_add(byte, &parser->checksum_a, &parser->checksum_b);
            parser->state = UBX_PARSE_LENGTH_2;
            break;

        case UBX_PARSE_LENGTH_2:
            parser->payload_length |= (uint16_t)byte << 8;
            checksum_add(byte, &parser->checksum_a, &parser->checksum_b);
            parser->payload_index = 0U;

            if (parser->payload_length > UBX_MAX_PAYLOAD_LENGTH)
            {
                parser->stats.oversized_frames++;
                parser_reset(parser, byte);
            }
            else if (parser->payload_length == 0U)
            {
                parser->state = UBX_PARSE_CHECKSUM_A;
            }
            else
            {
                parser->state = UBX_PARSE_PAYLOAD;
            }
            break;

        case UBX_PARSE_PAYLOAD:
            parser->payload[parser->payload_index++] = byte;
            checksum_add(byte, &parser->checksum_a, &parser->checksum_b);
            if (parser->payload_index == parser->payload_length)
            {
                parser->state = UBX_PARSE_CHECKSUM_A;
            }
            break;

        case UBX_PARSE_CHECKSUM_A:
            parser->received_checksum_a = byte;
            parser->state = UBX_PARSE_CHECKSUM_B;
            break;

        case UBX_PARSE_CHECKSUM_B:
        {
            int valid = parser->received_checksum_a == parser->checksum_a &&
                        byte == parser->checksum_b;

            if (valid)
            {
                frame->message_class = parser->message_class;
                frame->message_id = parser->message_id;
                frame->payload_length = parser->payload_length;
                frame->payload = parser->payload;
                parser->stats.frames_received++;
            }
            else
            {
                parser->stats.checksum_errors++;
            }

            parser_reset(parser, byte);
            return valid;
        }

        default:
            parser_reset(parser, byte);
            break;
    }

    return 0;
}

void ubx_parser_get_stats(
    const ubx_parser_t *parser,
    ubx_parser_stats_t *stats)
{
    if (parser == (const ubx_parser_t *)0 || stats == (ubx_parser_stats_t *)0)
    {
        return;
    }

    *stats = parser->stats;
}

uint16_t ubx_build_frame(
    uint8_t message_class,
    uint8_t message_id,
    const uint8_t *payload,
    uint16_t payload_length,
    uint8_t *output,
    uint16_t output_capacity)
{
    uint16_t frame_length = payload_length + UBX_FRAME_OVERHEAD;
    uint8_t checksum_a = 0U;
    uint8_t checksum_b = 0U;

    if (output == (uint8_t *)0 ||
        (payload == (const uint8_t *)0 && payload_length != 0U) ||
        payload_length > UBX_MAX_PAYLOAD_LENGTH ||
        output_capacity < frame_length)
    {
        return 0U;
    }

    output[0] = UBX_SYNC_1;
    output[1] = UBX_SYNC_2;
    output[2] = message_class;
    output[3] = message_id;
    output[4] = (uint8_t)(payload_length & 0xFFU);
    output[5] = (uint8_t)(payload_length >> 8);

    for (uint16_t i = 2U; i < 6U; ++i)
    {
        checksum_add(output[i], &checksum_a, &checksum_b);
    }

    for (uint16_t i = 0U; i < payload_length; ++i)
    {
        output[6U + i] = payload[i];
        checksum_add(payload[i], &checksum_a, &checksum_b);
    }

    output[6U + payload_length] = checksum_a;
    output[7U + payload_length] = checksum_b;
    return frame_length;
}

int ubx_decode_nav_pvt(
    const ubx_frame_t *frame,
    uint64_t timestamp_received_us,
    uint32_t sequence,
    gps_sample_t *sample)
{
    const uint8_t *payload;
    uint8_t valid;
    uint8_t flags;

    if (frame == (const ubx_frame_t *)0 || sample == (gps_sample_t *)0 ||
        frame->message_class != UBX_CLASS_NAV ||
        frame->message_id != UBX_ID_NAV_PVT ||
        frame->payload == (const uint8_t *)0 ||
        frame->payload_length < UBX_NAV_PVT_CORE_LENGTH)
    {
        return -1;
    }

    payload = frame->payload;
    valid = payload[11];
    flags = payload[21];
    memset(sample, 0, sizeof(*sample));

    sample->timestamp_received_us = timestamp_received_us;
    sample->sequence = sequence;
    sample->i_tow_ms = read_u32_le(&payload[0]);
    sample->year = read_u16_le(&payload[4]);
    sample->month = payload[6];
    sample->day = payload[7];
    sample->hour = payload[8];
    sample->minute = payload[9];
    sample->second = payload[10];
    sample->fix_type = payload[20];
    sample->satellites_used = payload[23];

    sample->longitude_deg_e7 = read_i32_le(&payload[24]);
    sample->latitude_deg_e7 = read_i32_le(&payload[28]);
    sample->height_ellipsoid_mm = read_i32_le(&payload[32]);
    sample->height_msl_mm = read_i32_le(&payload[36]);
    sample->horizontal_accuracy_mm = read_u32_le(&payload[40]);
    sample->vertical_accuracy_mm = read_u32_le(&payload[44]);
    sample->velocity_north_mm_s = read_i32_le(&payload[48]);
    sample->velocity_east_mm_s = read_i32_le(&payload[52]);
    sample->velocity_down_mm_s = read_i32_le(&payload[56]);
    sample->ground_speed_mm_s = read_i32_le(&payload[60]);
    sample->heading_motion_deg_e5 = read_i32_le(&payload[64]);
    sample->speed_accuracy_mm_s = read_u32_le(&payload[68]);
    sample->heading_accuracy_deg_e5 = read_u32_le(&payload[72]);
    sample->position_dop_centi = read_u16_le(&payload[76]);
    sample->carrier_solution = (uint8_t)((flags >> 6) & 0x03U);

    if ((flags & UBX_NAV_PVT_FLAG_FIX_OK) != 0U)
    {
        sample->status_flags |= GPS_STATUS_FIX_VALID;
    }
    if ((valid & UBX_NAV_PVT_VALID_DATE) != 0U)
    {
        sample->status_flags |= GPS_STATUS_DATE_VALID;
    }
    if ((valid & UBX_NAV_PVT_VALID_TIME) != 0U)
    {
        sample->status_flags |= GPS_STATUS_TIME_VALID;
    }
    if ((valid & UBX_NAV_PVT_FULLY_RESOLVED) != 0U)
    {
        sample->status_flags |= GPS_STATUS_TIME_RESOLVED;
    }
    if ((flags & UBX_NAV_PVT_FLAG_DIFFERENTIAL) != 0U)
    {
        sample->status_flags |= GPS_STATUS_DIFFERENTIAL;
    }
    if ((flags & UBX_NAV_PVT_FLAG_HEADING_VALID) != 0U)
    {
        sample->status_flags |= GPS_STATUS_HEADING_VALID;
    }

    return 0;
}
