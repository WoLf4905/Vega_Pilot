#include "board_config.h"
#include "serial_port.h"

#include <stdint.h>

#define ECHO_BATCH_SIZE 64U

static void halt(void) __attribute__((noreturn));

static void halt(void)
{
    for (;;)
    {
        __asm__ volatile ("wfi");
    }
}

static void echo_port(uart_id_t port)
{
    uint8_t bytes[ECHO_BATCH_SIZE];
    uint16_t count = 0U;

    while (count < ECHO_BATCH_SIZE &&
           serial_port_read_byte(port, &bytes[count]) == 1)
    {
        count++;
    }

    if (count != 0U && serial_port_write(port, bytes, count) != 0)
    {
        halt();
    }
}

int main(void)
{
    if (serial_port_init(BOARD_DEBUG_UART, BOARD_DEBUG_BAUD) != 0 ||
        serial_port_init(BOARD_TELEMETRY_UART, BOARD_TELEMETRY_BAUD) != 0 ||
        serial_port_init(BOARD_GPS_UART, BOARD_GPS_OPERATIONAL_BAUD) != 0)
    {
        halt();
    }

    for (;;)
    {
        (void)serial_port_process_all();
        echo_port(BOARD_DEBUG_UART);
        echo_port(BOARD_TELEMETRY_UART);
        echo_port(BOARD_GPS_UART);
        (void)serial_port_process_all();
    }
}
