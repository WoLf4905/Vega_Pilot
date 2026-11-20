
#include <stdint.h>
#include <limits.h>

#include "mavlink_transport.h"
#include "mavlink_protocol.h"
#include "board_config.h"
#include "gps_service.h"
#include "interrupt.h"
#include "timebase.h"
#include "timer.h"

#define MAVLINK_SYSTEM_ID       1U
#define MAVLINK_COMPONENT_ID    MAV_COMP_ID_AUTOPILOT1

#define STATS_INTERVAL_SECONDS  5U

/*
 * Send one HEARTBEAT message.
 */
static int send_heartbeat(void)
{
    mavlink_message_t heartbeat;

    mavlink_msg_heartbeat_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &heartbeat,
        MAV_TYPE_QUADROTOR,
        MAV_AUTOPILOT_GENERIC,
        0U,
        0U,
        MAV_STATE_STANDBY
    );

    return mavlink_protocol_send(&heartbeat);
}

static uint16_t gps_ground_speed_cm_s(const gps_sample_t *sample)
{
    uint32_t speed;

    if ((sample->status_flags & GPS_STATUS_FIX_VALID) == 0U ||
        sample->ground_speed_mm_s < 0)
    {
        return UINT16_MAX;
    }

    speed = (uint32_t)sample->ground_speed_mm_s / 10U;
    return (speed > UINT16_MAX) ? UINT16_MAX : (uint16_t)speed;
}

static uint16_t gps_course_cdeg(const gps_sample_t *sample)
{
    int32_t heading;

    if ((sample->status_flags & GPS_STATUS_FIX_VALID) == 0U)
    {
        return UINT16_MAX;
    }

    heading = sample->heading_motion_deg_e5 % 36000000;
    if (heading < 0)
    {
        heading += 36000000;
    }

    return (uint16_t)((uint32_t)heading / 1000U);
}

static int send_gps_sample(const gps_sample_t *sample)
{
    mavlink_message_t message;
    uint8_t fix_type = ((sample->status_flags & GPS_STATUS_FIX_VALID) != 0U)
        ? sample->fix_type
        : GPS_FIX_NONE;

    mavlink_msg_gps_raw_int_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &message,
        sample->timestamp_received_us,
        fix_type,
        sample->latitude_deg_e7,
        sample->longitude_deg_e7,
        sample->height_msl_mm,
        UINT16_MAX,
        UINT16_MAX,
        gps_ground_speed_cm_s(sample),
        gps_course_cdeg(sample),
        sample->satellites_used,
        sample->height_ellipsoid_mm,
        sample->horizontal_accuracy_mm,
        sample->vertical_accuracy_mm,
        sample->speed_accuracy_mm_s,
        sample->heading_accuracy_deg_e5,
        0U
    );

    return mavlink_protocol_send(&message);
}

/*
 * Application handler for incoming PING messages.
 */
static void handle_ping(const mavlink_message_t *message)
{
    mavlink_ping_t incoming_ping;
    mavlink_message_t ping_response;

    mavlink_msg_ping_decode(message, &incoming_ping);

    /*
     * Accept PING addressed to this autopilot
     * or a broadcast PING.
     */
    if ((incoming_ping.target_system != 0U &&
         incoming_ping.target_system != MAVLINK_SYSTEM_ID) ||
        (incoming_ping.target_component != 0U &&
         incoming_ping.target_component != MAVLINK_COMPONENT_ID))
    {
        return;
    }

    /*
     * Respond to the original sender.
     */
    mavlink_msg_ping_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &ping_response,
        incoming_ping.time_usec,
        incoming_ping.seq,
        message->sysid,
        message->compid
    );

    (void)mavlink_protocol_send(&ping_response);
}

/*
 * Send one transport statistic using standard MAVLink.
 *
 * NAMED_VALUE_INT contains:
 *   time_boot_ms
 *   name[10]
 *   value
 */
static int send_named_stat(
    uint32_t time_boot_ms,
    const char *name,
    uint32_t value)
{
    mavlink_message_t message;
    char name_buffer[10] = {0};

    for (uint32_t i = 0U; i < sizeof(name_buffer) && name[i] != '\0'; ++i)
    {
        name_buffer[i] = name[i];
    }

    mavlink_msg_named_value_int_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &message,
        time_boot_ms,
        name_buffer,
        (value > (uint32_t)INT32_MAX) ? INT32_MAX : (int32_t)value
    );

    return mavlink_protocol_send(&message);
}

/*
 * Send a snapshot of transport statistics.
 */
static void send_transport_stats(uint32_t time_boot_ms)
{
    mavlink_transport_stats_t stats;
    mavlink_protocol_stats_t protocol_stats;
    gps_service_stats_t gps_stats;

    int result;

    mavlink_transport_get_stats(&stats);
    mavlink_protocol_get_stats(&protocol_stats);
    gps_service_get_stats(&gps_stats);

    /* 1. Received bytes */
    result = send_named_stat(
        time_boot_ms,
        "RX_BYTES",
        stats.rx_bytes
    );

    if (result != 0)
        return;

    /* 2. Successfully buffered received bytes */
    result = send_named_stat(
        time_boot_ms,
        "RX_BUFFER",
        stats.rx_buffered_bytes
    );

    if (result != 0)
        return;

    /* 3. Bytes handed to UART */
    result = send_named_stat(
        time_boot_ms,
        "TX_BYTES",
        stats.tx_bytes
    );

    if (result != 0)
        return;

    /* 4. RX ring-buffer overflows */
    result = send_named_stat(
        time_boot_ms,
        "RX_OVFL",
        stats.rx_overflows
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "RX_ERROR",
        stats.rx_overrun_errors + stats.rx_parity_errors +
        stats.rx_framing_errors
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "TX_FULL",
        stats.tx_queue_full
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "MAV_OK",
        protocol_stats.rx_messages
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "MAV_CRC",
        protocol_stats.rx_bad_crc
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_STATE",
        (uint32_t)gps_stats.state
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_BAUD",
        gps_stats.active_baud
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_PVT",
        gps_stats.nav_pvt_messages
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_CRC",
        gps_stats.parser.checksum_errors
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_RX",
        gps_stats.serial_rx_bytes
    );

    if (result != 0)
        return;

    result = send_named_stat(
        time_boot_ms,
        "GPS_ERR",
        gps_stats.serial_errors
    );

    if (result != 0)
        return;

    (void)send_named_stat(
        time_boot_ms,
        "GPS_TO",
        gps_stats.configuration_timeouts
    );
}

static void fatal_halt(void) __attribute__((noreturn));

static void fatal_halt(void)
{
    for (;;)
    {
        __asm__ volatile ("wfi");
    }
}

int main(void)
{
    uint32_t uptime_ms = 0U;
    uint32_t stats_divider = 0U;
    uint32_t ticks;
    uint64_t now_us;
    gps_sample_t gps_sample;

    /*
     * STEP 1: Initialize UART transport.
     */
    interrupt_init();

    if (mavlink_transport_init(BOARD_MAVLINK_BAUD) != 0)
    {
        fatal_halt();
    }

    /*
     * STEP 2: Initialize MAVLink protocol.
     */
    if (mavlink_protocol_init() != 0)
    {
        fatal_halt();
    }

    /*
     * STEP 3: Register PING handler.
     */
    if (mavlink_protocol_register_handler(
            MAVLINK_MSG_ID_PING,
            handle_ping) != 0)
    {
        fatal_halt();
    }

    if (gps_service_init(timebase_micros()) != 0)
    {
        fatal_halt();
    }

    /*
     * STEP 4: Initialize periodic Timer 0.
     */
    if (timer0_init_1hz() != 0)
    {
        fatal_halt();
    }

    /*
     * STEP 5: Send initial HEARTBEAT.
     */
    (void)send_heartbeat();

    /*
     * STEP 6: Main application loop.
     */
    while (1)
    {
        /* Move UART bytes before parsing protocol traffic. */
        (void)mavlink_transport_process_io();

        (void)mavlink_protocol_process_rx();

        (void)mavlink_transport_process_io();

        now_us = timebase_micros();
        gps_service_process(now_us);
        if (gps_service_take_sample(&gps_sample) == 1)
        {
            (void)send_gps_sample(&gps_sample);
        }

        /*
         * Timer interrupt sets a pending tick.
         * All application work happens here,
         * not inside the timer ISR.
         */
        ticks = timer0_take_ticks();
        if (ticks != 0U)
        {
            uptime_ms += ticks * 1000U;
            stats_divider += ticks;

            (void)send_heartbeat();

            /*
             * Report statistics every five seconds.
             */
            if (stats_divider >= STATS_INTERVAL_SECONDS)
            {
                stats_divider %= STATS_INTERVAL_SECONDS;
                send_transport_stats(uptime_ms);
            }
        }

        /* Give newly queued heartbeat/statistic packets an immediate chance
         * to progress without waiting for the next loop iteration. */
        (void)mavlink_transport_process_io();
    }

    return 0;
}
