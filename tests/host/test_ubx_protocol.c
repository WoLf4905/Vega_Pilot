#include "ubx_protocol.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define NAV_PVT_LENGTH 92U
#define CORRUPT_FRAME_COUNT 10000U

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

static void make_nav_pvt_payload(uint8_t payload[NAV_PVT_LENGTH])
{
    memset(payload, 0, NAV_PVT_LENGTH);
    put_u32_le(&payload[0], 345678901U);
    put_u16_le(&payload[4], 2026U);
    payload[6] = 11U;
    payload[7] = 20U;
    payload[8] = 14U;
    payload[9] = 35U;
    payload[10] = 42U;
    payload[11] = 0x07U;
    payload[20] = GPS_FIX_3D;
    payload[21] = 0xA3U; /* valid, differential, heading valid, fixed carrier */
    payload[23] = 18U;
    put_i32_le(&payload[24], 772345678);
    put_i32_le(&payload[28], 129876543);
    put_i32_le(&payload[32], 123450);
    put_i32_le(&payload[36], 118900);
    put_u32_le(&payload[40], 850U);
    put_u32_le(&payload[44], 1400U);
    put_i32_le(&payload[48], 1250);
    put_i32_le(&payload[52], -340);
    put_i32_le(&payload[56], 75);
    put_i32_le(&payload[60], 1295);
    put_i32_le(&payload[64], 1234567);
    put_u32_le(&payload[68], 120U);
    put_u32_le(&payload[72], 45000U);
    put_u16_le(&payload[76], 123U);
}

static uint16_t make_nav_pvt_frame(uint8_t *frame, uint16_t capacity)
{
    uint8_t payload[NAV_PVT_LENGTH];
    make_nav_pvt_payload(payload);
    return ubx_build_frame(
        UBX_CLASS_NAV,
        UBX_ID_NAV_PVT,
        payload,
        NAV_PVT_LENGTH,
        frame,
        capacity
    );
}

static int feed_frame(
    ubx_parser_t *parser,
    const uint8_t *data,
    uint16_t length,
    ubx_frame_t *frame)
{
    int complete = 0;
    for (uint16_t i = 0U; i < length; ++i)
    {
        complete += ubx_parser_consume(parser, data[i], frame);
    }
    return complete;
}

static void test_build_parse_and_decode(void)
{
    uint8_t packet[NAV_PVT_LENGTH + UBX_FRAME_OVERHEAD];
    uint16_t packet_length;
    ubx_parser_t parser;
    ubx_frame_t frame;
    ubx_parser_stats_t stats;
    gps_sample_t sample;

    ubx_parser_init(&parser);
    packet_length = make_nav_pvt_frame(packet, sizeof(packet));
    assert(packet_length == sizeof(packet));
    assert(packet[0] == UBX_SYNC_1);
    assert(packet[1] == UBX_SYNC_2);

    /* Noise and a repeated first sync byte must not prevent acquisition. */
    assert(ubx_parser_consume(&parser, 0x11U, &frame) == 0);
    assert(ubx_parser_consume(&parser, UBX_SYNC_1, &frame) == 0);
    assert(ubx_parser_consume(&parser, UBX_SYNC_1, &frame) == 0);
    assert(feed_frame(&parser, &packet[1], packet_length - 1U, &frame) == 1);

    assert(frame.message_class == UBX_CLASS_NAV);
    assert(frame.message_id == UBX_ID_NAV_PVT);
    assert(frame.payload_length == NAV_PVT_LENGTH);
    assert(ubx_decode_nav_pvt(&frame, 987654321ULL, 17U, &sample) == 0);

    assert(sample.timestamp_received_us == 987654321ULL);
    assert(sample.sequence == 17U);
    assert(sample.i_tow_ms == 345678901U);
    assert(sample.year == 2026U);
    assert(sample.month == 11U);
    assert(sample.day == 20U);
    assert(sample.hour == 14U);
    assert(sample.minute == 35U);
    assert(sample.second == 42U);
    assert(sample.fix_type == GPS_FIX_3D);
    assert(sample.satellites_used == 18U);
    assert(sample.carrier_solution == 2U);
    assert(sample.longitude_deg_e7 == 772345678);
    assert(sample.latitude_deg_e7 == 129876543);
    assert(sample.height_ellipsoid_mm == 123450);
    assert(sample.height_msl_mm == 118900);
    assert(sample.horizontal_accuracy_mm == 850U);
    assert(sample.vertical_accuracy_mm == 1400U);
    assert(sample.velocity_north_mm_s == 1250);
    assert(sample.velocity_east_mm_s == -340);
    assert(sample.velocity_down_mm_s == 75);
    assert(sample.ground_speed_mm_s == 1295);
    assert(sample.heading_motion_deg_e5 == 1234567);
    assert(sample.speed_accuracy_mm_s == 120U);
    assert(sample.heading_accuracy_deg_e5 == 45000U);
    assert(sample.position_dop_centi == 123U);
    assert((sample.status_flags & GPS_STATUS_FIX_VALID) != 0U);
    assert((sample.status_flags & GPS_STATUS_DATE_VALID) != 0U);
    assert((sample.status_flags & GPS_STATUS_TIME_VALID) != 0U);
    assert((sample.status_flags & GPS_STATUS_TIME_RESOLVED) != 0U);
    assert((sample.status_flags & GPS_STATUS_DIFFERENTIAL) != 0U);
    assert((sample.status_flags & GPS_STATUS_HEADING_VALID) != 0U);

    ubx_parser_get_stats(&parser, &stats);
    assert(stats.frames_received == 1U);
    assert(stats.checksum_errors == 0U);
    assert(stats.sync_restarts == 1U);
}

static void test_bad_inputs_and_oversize(void)
{
    uint8_t packet[NAV_PVT_LENGTH + UBX_FRAME_OVERHEAD];
    uint8_t oversized[] = {
        UBX_SYNC_1, UBX_SYNC_2, UBX_CLASS_NAV, UBX_ID_NAV_PVT, 0x01U, 0x02U
    };
    uint16_t packet_length;
    ubx_parser_t parser;
    ubx_frame_t frame;
    ubx_parser_stats_t stats;
    gps_sample_t sample;

    ubx_parser_init(&parser);
    assert(feed_frame(&parser, oversized, sizeof(oversized), &frame) == 0);
    ubx_parser_get_stats(&parser, &stats);
    assert(stats.oversized_frames == 1U);

    packet_length = make_nav_pvt_frame(packet, sizeof(packet));
    assert(feed_frame(&parser, packet, packet_length, &frame) == 1);

    frame.payload_length = 83U;
    assert(ubx_decode_nav_pvt(&frame, 0U, 0U, &sample) == -1);
    assert(ubx_decode_nav_pvt(NULL, 0U, 0U, &sample) == -1);
    assert(ubx_parser_consume(NULL, 0U, &frame) == 0);
    assert(ubx_parser_consume(&parser, 0U, NULL) == 0);

    assert(ubx_build_frame(0U, 0U, NULL, 1U, packet, sizeof(packet)) == 0U);
    assert(ubx_build_frame(0U, 0U, NULL, 0U, packet, 7U) == 0U);
}

static void test_checksum_recovery_stress(void)
{
    uint8_t packet[NAV_PVT_LENGTH + UBX_FRAME_OVERHEAD];
    uint8_t corrupt[NAV_PVT_LENGTH + UBX_FRAME_OVERHEAD];
    uint16_t packet_length = make_nav_pvt_frame(packet, sizeof(packet));
    ubx_parser_t parser;
    ubx_frame_t frame;
    ubx_parser_stats_t stats;
    uint32_t valid_frames = 0U;

    ubx_parser_init(&parser);

    for (uint32_t i = 0U; i < CORRUPT_FRAME_COUNT; ++i)
    {
        memcpy(corrupt, packet, packet_length);
        corrupt[10U + (i % 80U)] ^= (uint8_t)(1U + (i & 0x7FU));
        assert(feed_frame(&parser, corrupt, packet_length, &frame) == 0);
        valid_frames += (uint32_t)feed_frame(
            &parser,
            packet,
            packet_length,
            &frame
        );
    }

    ubx_parser_get_stats(&parser, &stats);
    assert(valid_frames == CORRUPT_FRAME_COUNT);
    assert(stats.frames_received == CORRUPT_FRAME_COUNT);
    assert(stats.checksum_errors == CORRUPT_FRAME_COUNT);
}

int main(void)
{
    test_build_parse_and_decode();
    test_bad_inputs_and_oversize();
    test_checksum_recovery_stress();

    puts("PASS: UBX parser and NAV-PVT decoder tests");
    return 0;
}
