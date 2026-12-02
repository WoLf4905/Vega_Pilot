#include "mavlink_protocol.h"
#include "mavlink_transport.h"
#include "timebase.h"
#include "uart.h"

#include <stdint.h>

/*
 * UART1 pin/path diagnostic.
 *
 * Disconnect the GPS, fit a jumper between UART1 TX (J2_13) and UART1 RX
 * (J2_15), then flash this image. Each burst is transmitted and read back.
 * If U1_RX and U1_MATCH increase, the ARIES UART1 pins and driver are good.
 */

#define MAVLINK_SYSTEM_ID       1U
#define MAVLINK_COMPONENT_ID    MAV_COMP_ID_AUTOPILOT1
#define UART0_BAUD              115200U
#define UART1_BAUD              115200U
#define BURST_INTERVAL_US       500000ULL
#define BURST_TIMEOUT_US        10000ULL
#define STATS_INTERVAL_US       2000000ULL
#define HEARTBEAT_INTERVAL_US   1000000ULL

static const uint8_t pattern[] = {
    0x55U, 0xAAU, 0x01U, 0x02U, 0x04U, 0x08U, 0x10U, 0x20U
};

static uint32_t tx_bytes;
static uint32_t rx_bytes;
static uint32_t matches;
static uint32_t mismatches;
static uint32_t stale_bytes;

static void send_heartbeat(void)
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

    (void)mavlink_protocol_send(&heartbeat);
}

static void send_named(const char *name, uint32_t value)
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
        (uint32_t)(timebase_micros() / 1000U),
        name_buffer,
        (int32_t)value
    );

    (void)mavlink_protocol_send(&message);
}

static void send_status(const char *text)
{
    mavlink_message_t message;
    char payload[50] = {0};

    for (uint32_t i = 0U; i < sizeof(payload) && text[i] != '\0'; ++i)
    {
        payload[i] = text[i];
    }

    mavlink_msg_statustext_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &message,
        MAV_SEVERITY_INFO,
        payload,
        0U,
        0U
    );

    (void)mavlink_protocol_send(&message);
}

static void run_burst(void)
{
    uint8_t received = 0U;
    uint8_t byte;
    uint64_t deadline;

    uart_write(UART_1, pattern, (uint32_t)sizeof(pattern));
    tx_bytes += (uint32_t)sizeof(pattern);

    deadline = timebase_micros() + BURST_TIMEOUT_US;

    while (received < sizeof(pattern) && timebase_micros() < deadline)
    {
        if (uart_read_byte(UART_1, &byte) == 1)
        {
            rx_bytes++;
            if (byte == pattern[received])
            {
                matches++;
            }
            else
            {
                mismatches++;
            }
            received++;
        }
    }

    /* Discard late bytes so they cannot poison the next burst. */
    while (uart_read_byte(UART_1, &byte) == 1)
    {
        stale_bytes++;
    }
}

static void send_stats(void)
{
    send_named("U1_TX", tx_bytes);
    send_named("U1_RX", rx_bytes);
    send_named("U1_MATCH", matches);
    send_named("U1_BAD", mismatches);
    send_named("U1_STALE", stale_bytes);
}

static void halt(void) __attribute__((noreturn));

static void halt(void)
{
    for (;;)
    {
        __asm__ volatile ("wfi");
    }
}

int main(void)
{
    uart_config_t config = {
        .baud_rate = UART1_BAUD
    };
    uint64_t last_burst;
    uint64_t last_stats;
    uint64_t last_heartbeat;

    if (mavlink_transport_init(UART0_BAUD) != 0 ||
        mavlink_protocol_init() != 0 ||
        uart_init(UART_1, &config) != 0)
    {
        halt();
    }

    send_status("UART1 loopback: jumper J2_13 to J2_15");
    send_heartbeat();

    last_burst = timebase_micros();
    last_stats = last_burst;
    last_heartbeat = last_burst;

    for (;;)
    {
        uint64_t now = timebase_micros();

        if ((now - last_burst) >= BURST_INTERVAL_US)
        {
            last_burst = now;
            run_burst();
        }

        if ((now - last_stats) >= STATS_INTERVAL_US)
        {
            last_stats = now;
            send_stats();
        }

        if ((now - last_heartbeat) >= HEARTBEAT_INTERVAL_US)
        {
            last_heartbeat = now;
            send_heartbeat();
        }

        (void)mavlink_transport_process_io();
    }
}
