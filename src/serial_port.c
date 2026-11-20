#include "serial_port.h"

#include "ring_buffer.h"

#include <stdint.h>

typedef struct
{
    ring_buffer_t rx_buffer;
    ring_buffer_t tx_buffer;
    uint8_t initialized;
    uint32_t rx_bytes;
    uint32_t rx_buffered_bytes;
    uint32_t tx_bytes;
    uint32_t rx_overrun_errors;
    uint32_t rx_parity_errors;
    uint32_t rx_framing_errors;
    uint32_t tx_queue_full;
} serial_port_state_t;

static serial_port_state_t serial_ports[SERIAL_PORT_COUNT];

static int port_is_valid(uart_id_t port)
{
    return (unsigned int)port < SERIAL_PORT_COUNT;
}

static serial_port_state_t *port_state(uart_id_t port)
{
    return &serial_ports[(unsigned int)port];
}

int serial_port_init(uart_id_t port, uint32_t baud_rate)
{
    uart_config_t config;
    serial_port_state_t *state;

    if (!port_is_valid(port) || baud_rate == 0U)
    {
        return -1;
    }

    state = port_state(port);
    state->initialized = 0U;
    ring_buffer_init(&state->rx_buffer);
    ring_buffer_init(&state->tx_buffer);
    state->rx_bytes = 0U;
    state->rx_buffered_bytes = 0U;
    state->tx_bytes = 0U;
    state->rx_overrun_errors = 0U;
    state->rx_parity_errors = 0U;
    state->rx_framing_errors = 0U;
    state->tx_queue_full = 0U;

    config.baud_rate = baud_rate;
    if (uart_init(port, &config) != 0)
    {
        return -1;
    }

    /* UART interrupt behavior is not yet qualified on this VEGA revision. */
    if (uart_disable_interrupts(port) != 0)
    {
        return -1;
    }

    state->initialized = 1U;
    return 0;
}

int serial_port_is_initialized(uart_id_t port)
{
    if (!port_is_valid(port))
    {
        return 0;
    }

    return port_state(port)->initialized != 0U;
}

int serial_port_write(uart_id_t port, const uint8_t *data, uint16_t length)
{
    serial_port_state_t *state;
    uint32_t initial_head;
    uint32_t used;
    uint32_t free_space;

    if (!port_is_valid(port))
    {
        return -1;
    }

    state = port_state(port);
    if (state->initialized == 0U || (data == (const uint8_t *)0 && length != 0U))
    {
        return -1;
    }

    if (length == 0U)
    {
        return 0;
    }

    if ((uint32_t)length >= RX_BUFFER_SIZE)
    {
        state->tx_queue_full++;
        return -2;
    }

    initial_head = state->tx_buffer.head;
    used = (initial_head - state->tx_buffer.tail) & (RX_BUFFER_SIZE - 1U);
    free_space = (RX_BUFFER_SIZE - 1U) - used;

    if ((uint32_t)length > free_space)
    {
        state->tx_queue_full++;
        return -2;
    }

    for (uint32_t i = 0U; i < length; ++i)
    {
        if (!ring_buffer_push(&state->tx_buffer, data[i]))
        {
            state->tx_buffer.head = initial_head;
            state->tx_queue_full++;
            return -2;
        }
    }

    return 0;
}

int serial_port_read_byte(uart_id_t port, uint8_t *byte)
{
    if (!port_is_valid(port) || byte == (uint8_t *)0 ||
        port_state(port)->initialized == 0U)
    {
        return 0;
    }

    return ring_buffer_pop(&port_state(port)->rx_buffer, byte);
}

uint32_t serial_port_process(
    uart_id_t port,
    uint32_t rx_budget,
    uint32_t tx_budget)
{
    serial_port_state_t *state;
    uint8_t byte;
    uint32_t line_status;
    uint32_t rx_serviced = 0U;
    uint32_t tx_serviced = 0U;
    int available;

    if (!port_is_valid(port))
    {
        return 0U;
    }

    state = port_state(port);
    if (state->initialized == 0U)
    {
        return 0U;
    }

    while (rx_serviced < rx_budget)
    {
        available = uart_read_byte_with_status(port, &byte, &line_status);

        if ((line_status & UART_LINE_STATUS_OVERRUN) != 0U)
        {
            state->rx_overrun_errors++;
        }
        if ((line_status & UART_LINE_STATUS_PARITY) != 0U)
        {
            state->rx_parity_errors++;
        }
        if ((line_status & UART_LINE_STATUS_FRAMING) != 0U)
        {
            state->rx_framing_errors++;
        }

        if (available != 1)
        {
            break;
        }

        rx_serviced++;
        state->rx_bytes++;
        if (ring_buffer_push(&state->rx_buffer, byte))
        {
            state->rx_buffered_bytes++;
        }
    }

    while (tx_serviced < tx_budget &&
           uart_tx_ready(port) &&
           ring_buffer_pop(&state->tx_buffer, &byte))
    {
        uart_write_byte(port, byte);
        state->tx_bytes++;
        tx_serviced++;
    }

    return rx_serviced + tx_serviced;
}

uint32_t serial_port_process_all(void)
{
    uint32_t serviced = 0U;

    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        serviced += serial_port_process(
            (uart_id_t)port,
            SERIAL_DEFAULT_RX_BUDGET,
            SERIAL_DEFAULT_TX_BUDGET
        );
    }

    return serviced;
}

int serial_port_get_stats(uart_id_t port, serial_port_stats_t *stats)
{
    serial_port_state_t *state;

    if (!port_is_valid(port) || stats == (serial_port_stats_t *)0)
    {
        return -1;
    }

    state = port_state(port);
    if (state->initialized == 0U)
    {
        return -1;
    }

    stats->rx_bytes = state->rx_bytes;
    stats->rx_buffered_bytes = state->rx_buffered_bytes;
    stats->tx_bytes = state->tx_bytes;
    stats->rx_overflows = state->rx_buffer.overflow_count;
    stats->rx_overrun_errors = state->rx_overrun_errors;
    stats->rx_parity_errors = state->rx_parity_errors;
    stats->rx_framing_errors = state->rx_framing_errors;
    stats->tx_queue_full = state->tx_queue_full;
    return 0;
}

int serial_port_reset_stats(uart_id_t port)
{
    serial_port_state_t *state;

    if (!port_is_valid(port) || port_state(port)->initialized == 0U)
    {
        return -1;
    }

    state = port_state(port);
    state->rx_bytes = 0U;
    state->rx_buffered_bytes = 0U;
    state->tx_bytes = 0U;
    state->rx_buffer.overflow_count = 0U;
    state->rx_overrun_errors = 0U;
    state->rx_parity_errors = 0U;
    state->rx_framing_errors = 0U;
    state->tx_queue_full = 0U;
    return 0;
}
