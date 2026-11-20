#ifndef UBX_PROTOCOL_H
#define UBX_PROTOCOL_H

#include "layer1/gps_sample.h"

#include <stdint.h>

#define UBX_SYNC_1 0xB5U
#define UBX_SYNC_2 0x62U

#define UBX_CLASS_NAV 0x01U
#define UBX_CLASS_ACK 0x05U
#define UBX_CLASS_CFG 0x06U
#define UBX_CLASS_MON 0x0AU

#define UBX_ID_NAV_PVT 0x07U
#define UBX_ID_ACK_NAK 0x00U
#define UBX_ID_ACK_ACK 0x01U
#define UBX_ID_CFG_VALSET 0x8AU
#define UBX_ID_MON_VER 0x04U

#define UBX_MAX_PAYLOAD_LENGTH 512U
#define UBX_FRAME_OVERHEAD 8U

typedef enum
{
    UBX_PARSE_SYNC_1 = 0,
    UBX_PARSE_SYNC_2,
    UBX_PARSE_CLASS,
    UBX_PARSE_ID,
    UBX_PARSE_LENGTH_1,
    UBX_PARSE_LENGTH_2,
    UBX_PARSE_PAYLOAD,
    UBX_PARSE_CHECKSUM_A,
    UBX_PARSE_CHECKSUM_B
} ubx_parse_state_t;

typedef struct
{
    uint8_t message_class;
    uint8_t message_id;
    uint16_t payload_length;
    const uint8_t *payload;
} ubx_frame_t;

typedef struct
{
    uint32_t bytes_received;
    uint32_t frames_received;
    uint32_t checksum_errors;
    uint32_t oversized_frames;
    uint32_t sync_restarts;
} ubx_parser_stats_t;

typedef struct
{
    ubx_parse_state_t state;
    uint8_t message_class;
    uint8_t message_id;
    uint16_t payload_length;
    uint16_t payload_index;
    uint8_t checksum_a;
    uint8_t checksum_b;
    uint8_t received_checksum_a;
    uint8_t payload[UBX_MAX_PAYLOAD_LENGTH];
    ubx_parser_stats_t stats;
} ubx_parser_t;

void ubx_parser_init(ubx_parser_t *parser);

/* Returns 1 for one complete checksum-valid frame, otherwise 0. The payload
 * pointer in frame remains valid only until the parser consumes another byte. */
int ubx_parser_consume(
    ubx_parser_t *parser,
    uint8_t byte,
    ubx_frame_t *frame
);

void ubx_parser_get_stats(
    const ubx_parser_t *parser,
    ubx_parser_stats_t *stats
);

/* Build a complete UBX packet. Returns packet length, or zero on failure. */
uint16_t ubx_build_frame(
    uint8_t message_class,
    uint8_t message_id,
    const uint8_t *payload,
    uint16_t payload_length,
    uint8_t *output,
    uint16_t output_capacity
);

/* Decode the core u-blox 8/9 NAV-PVT payload into the Layer 1 contract. */
int ubx_decode_nav_pvt(
    const ubx_frame_t *frame,
    uint64_t timestamp_received_us,
    uint32_t sequence,
    gps_sample_t *sample
);

#endif /* UBX_PROTOCOL_H */
