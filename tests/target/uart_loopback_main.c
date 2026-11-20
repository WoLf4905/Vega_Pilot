#include "uart.h"

#include <stdint.h>

#define LOOPBACK_UART UART_0
#define LOOPBACK_BAUD 115200U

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
        .baud_rate = LOOPBACK_BAUD
    };
    uint8_t byte;

    if (uart_init(LOOPBACK_UART, &config) != 0)
    {
        halt();
    }

    for (;;)
    {
        if (uart_read_byte(LOOPBACK_UART, &byte) == 1)
        {
            uart_write_byte(LOOPBACK_UART, byte);
        }
    }
}
