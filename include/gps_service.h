#ifndef GPS_SERVICE_H
#define GPS_SERVICE_H

#include "layer1/gps_sample.h"
#include "ubx_protocol.h"

#include <stdint.h>

typedef enum
{
    GPS_SERVICE_OFF = 0,
    GPS_SERVICE_CONFIG_PROTOCOL,
    GPS_SERVICE_WAIT_PROTOCOL_ACK,
    GPS_SERVICE_CONFIG_NAVIGATION,
    GPS_SERVICE_WAIT_NAVIGATION_ACK,
    GPS_SERVICE_CONFIG_BAUD,
    GPS_SERVICE_WAIT_BAUD_SWITCH,
    GPS_SERVICE_WAIT_DATA,
    GPS_SERVICE_RUNNING,
    GPS_SERVICE_RECOVERY_DELAY
} gps_service_state_t;

typedef struct
{
    gps_service_state_t state;
    uint32_t active_baud;
    uint32_t configuration_attempts;
    uint32_t configuration_acks;
    uint32_t configuration_naks;
    uint32_t configuration_timeouts;
    uint32_t baud_switches;
    uint32_t nav_pvt_messages;
    uint32_t invalid_nav_pvt_messages;
    uint32_t samples_overwritten;
    uint32_t recoveries;
    uint32_t serial_rx_bytes;
    uint32_t serial_errors;
    ubx_parser_stats_t parser;
} gps_service_stats_t;

int gps_service_init(uint64_t now_us);
void gps_service_process(uint64_t now_us);
int gps_service_take_sample(gps_sample_t *sample);
void gps_service_get_stats(gps_service_stats_t *stats);
gps_service_state_t gps_service_get_state(void);

#endif /* GPS_SERVICE_H */
