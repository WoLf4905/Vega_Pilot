
#include "telemetry.h"
#include "uart.h"

#define TELEMETRY_UART UART_2

static uint8_t telemetry_initialized = 0U;

int telemetry_init(uint32_t baud_rate)
{
    uart_config_t config;

    if (baud_rate == 0U)
    {
        return -1;
    }

    config.baud_rate = baud_rate;

    telemetry_initialized = 0U;

    if (uart_init(TELEMETRY_UART, &config) != 0)
    {
        return -1;
    }

    telemetry_initialized = 1U;

    return 0;
}

int telemetry_read_byte(uint8_t *byte)
{
    if (byte == 0 || !telemetry_initialized)
    {
        return -1;
    }

    return uart_read_byte(TELEMETRY_UART, byte);
}

int telemetry_write_byte(uint8_t byte)
{
    if (!telemetry_initialized)
    {
        return -1;
    }

    uart_write_byte(TELEMETRY_UART, byte);

    return 0;
}

int telemetry_write(const uint8_t *data, uint32_t length)
{
    if (!telemetry_initialized || (data == 0 && length != 0U))
    {
        return -1;
    }

    for (uint32_t i = 0U; i < length; i++)
    {
        uart_write_byte(TELEMETRY_UART, data[i]);
    }

    return 0;
}
