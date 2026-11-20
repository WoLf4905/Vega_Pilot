#include "mavlink_transport.h"

#include "board_config.h"
#include "serial_port.h"

#include <stdint.h>

static uint8_t transport_initialized;

int mavlink_transport_init(uint32_t baud_rate)
{
    transport_initialized = 0U;

    if (baud_rate == 0U ||
        serial_port_init(BOARD_MAVLINK_UART, baud_rate) != 0)
    {
        return -1;
    }

    transport_initialized = 1U;
    return 0;
}

int mavlink_transport_write(const uint8_t *data, uint16_t length)
{
    if (transport_initialized == 0U)
    {
        return -1;
    }

    return serial_port_write(BOARD_MAVLINK_UART, data, length);
}

int mavlink_transport_read_byte(uint8_t *byte)
{
    if (transport_initialized == 0U)
    {
        return 0;
    }

    return serial_port_read_byte(BOARD_MAVLINK_UART, byte);
}

uint32_t mavlink_transport_process_io(void)
{
    if (transport_initialized == 0U)
    {
        return 0U;
    }

    return serial_port_process(
        BOARD_MAVLINK_UART,
        SERIAL_DEFAULT_RX_BUDGET,
        SERIAL_DEFAULT_TX_BUDGET
    );
}

void mavlink_transport_get_stats(mavlink_transport_stats_t *stats)
{
    serial_port_stats_t serial_stats;

    if (stats == (mavlink_transport_stats_t *)0 ||
        serial_port_get_stats(BOARD_MAVLINK_UART, &serial_stats) != 0)
    {
        return;
    }

    stats->rx_bytes = serial_stats.rx_bytes;
    stats->rx_buffered_bytes = serial_stats.rx_buffered_bytes;
    stats->tx_bytes = serial_stats.tx_bytes;
    stats->rx_overflows = serial_stats.rx_overflows;
    stats->rx_overrun_errors = serial_stats.rx_overrun_errors;
    stats->rx_parity_errors = serial_stats.rx_parity_errors;
    stats->rx_framing_errors = serial_stats.rx_framing_errors;
    stats->tx_queue_full = serial_stats.tx_queue_full;
}

void mavlink_transport_reset_stats(void)
{
    if (transport_initialized != 0U)
    {
        (void)serial_port_reset_stats(BOARD_MAVLINK_UART);
    }
}
