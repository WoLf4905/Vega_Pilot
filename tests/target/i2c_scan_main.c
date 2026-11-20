#include "i2c.h"
#include "mavlink_protocol.h"
#include "mavlink_transport.h"
#include "timebase.h"

#include <stdint.h>

#define MAVLINK_SYSTEM_ID       1U
#define MAVLINK_COMPONENT_ID    MAV_COMP_ID_AUTOPILOT1
#define UART_BAUD_RATE          115200U
#define SCAN_INTERVAL_MS        5000U
#define HEARTBEAT_INTERVAL_MS   1000U

static uint32_t boot_ms(void)
{
    return (uint32_t)(timebase_micros() / 1000U);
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

static void send_count(const char *name, uint32_t value)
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
        boot_ms(),
        name_buffer,
        (int32_t)value
    );

    (void)mavlink_protocol_send(&message);
}

static void announce_found(i2c_bus_t bus, uint8_t address)
{
    static const char hex[] = "0123456789ABCDEF";
    char line[10];

    line[0] = 'I';
    line[1] = '2';
    line[2] = 'C';
    line[3] = (bus == I2C_BUS_0) ? '0' : '1';
    line[4] = ' ';
    line[5] = '0';
    line[6] = 'x';
    line[7] = hex[(address >> 4) & 0x0FU];
    line[8] = hex[address & 0x0FU];
    line[9] = '\0';

    send_status(line);
}

static uint32_t scan_bus(i2c_bus_t bus)
{
    uint32_t found = 0U;

    for (uint16_t address = 1U; address < 127U; ++address)
    {
        if (i2c_probe(bus, (uint8_t)address) == I2C_OK)
        {
            announce_found(bus, (uint8_t)address);
            found++;
        }
    }

    if (found == 0U)
    {
        send_status((bus == I2C_BUS_0) ? "I2C0 no devices" : "I2C1 no devices");
    }

    return found;
}

static void run_scan(void)
{
    i2c_stats_t stats0;
    i2c_stats_t stats1;
    uint32_t found0;
    uint32_t found1;

    send_status("I2C scan start");

    found0 = scan_bus(I2C_BUS_0);
    found1 = scan_bus(I2C_BUS_1);

    send_count("I2C0_FOUND", found0);
    send_count("I2C1_FOUND", found1);

    if (i2c_get_stats(I2C_BUS_0, &stats0) == I2C_OK &&
        i2c_get_stats(I2C_BUS_1, &stats1) == I2C_OK)
    {
        send_count("I2C_NACK", stats0.nacks + stats1.nacks);
        send_count("I2C_TO", stats0.timeouts + stats1.timeouts);
    }

    send_status("I2C scan done");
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
    uint32_t last_scan;
    uint32_t last_heartbeat;

    if (mavlink_transport_init(UART_BAUD_RATE) != 0 ||
        mavlink_protocol_init() != 0)
    {
        halt();
    }

    if (i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) != I2C_OK ||
        i2c_init(I2C_BUS_1, I2C_STANDARD_CLOCK_HZ) != I2C_OK)
    {
        send_status("I2C init failed");
        halt();
    }

    send_heartbeat();

    run_scan();
    last_scan = boot_ms();
    last_heartbeat = last_scan;

    for (;;)
    {
        uint32_t now;

        (void)mavlink_transport_process_io();

        now = boot_ms();

        if ((uint32_t)(now - last_heartbeat) >= HEARTBEAT_INTERVAL_MS)
        {
            last_heartbeat = now;
            send_heartbeat();
        }

        if ((uint32_t)(now - last_scan) >= SCAN_INTERVAL_MS)
        {
            last_scan = now;
            run_scan();
        }

        (void)mavlink_transport_process_io();
    }
}
