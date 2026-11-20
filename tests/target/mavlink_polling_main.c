#include "mavlink_protocol.h"
#include "mavlink_transport.h"

#include <stdint.h>

#define MAVLINK_SYSTEM_ID       1U
#define MAVLINK_COMPONENT_ID    MAV_COMP_ID_AUTOPILOT1
#define UART_BAUD_RATE          115200U
#define CPU_CLOCK_HZ            100000000U

static uint32_t read_cycle(void)
{
    uint32_t value;
    __asm__ volatile ("csrr %0, mcycle" : "=r" (value));
    return value;
}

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

static void handle_ping(const mavlink_message_t *message)
{
    mavlink_ping_t ping;
    mavlink_message_t response;

    mavlink_msg_ping_decode(message, &ping);
    if ((ping.target_system != 0U && ping.target_system != MAVLINK_SYSTEM_ID) ||
        (ping.target_component != 0U &&
         ping.target_component != MAVLINK_COMPONENT_ID))
    {
        return;
    }

    mavlink_msg_ping_pack(
        MAVLINK_SYSTEM_ID,
        MAVLINK_COMPONENT_ID,
        &response,
        ping.time_usec,
        ping.seq,
        message->sysid,
        message->compid
    );
    (void)mavlink_protocol_send(&response);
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
    uint32_t last_heartbeat;

    if (mavlink_transport_init(UART_BAUD_RATE) != 0 ||
        mavlink_protocol_init() != 0 ||
        mavlink_protocol_register_handler(MAVLINK_MSG_ID_PING, handle_ping) != 0)
    {
        halt();
    }

    send_heartbeat();
    last_heartbeat = read_cycle();

    for (;;)
    {
        (void)mavlink_transport_process_io();
        (void)mavlink_protocol_process_rx();
        (void)mavlink_transport_process_io();

        /* Unsigned subtraction remains valid across the 32-bit cycle wrap. */
        if ((uint32_t)(read_cycle() - last_heartbeat) >= CPU_CLOCK_HZ)
        {
            last_heartbeat += CPU_CLOCK_HZ;
            send_heartbeat();
        }

        (void)mavlink_transport_process_io();
    }
}
