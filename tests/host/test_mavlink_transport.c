#include "interrupt.h"
#include "mavlink_transport.h"
#include "ring_buffer.h"
#include "uart.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_CAPACITY 4096U

static uint8_t mock_uart_rx[MOCK_CAPACITY];
static uint32_t mock_uart_rx_head;
static uint32_t mock_uart_rx_tail;
static uint8_t mock_uart_tx[MOCK_CAPACITY];
static uint32_t mock_uart_tx_length;
static uint32_t mock_line_status;
static int mock_tx_ready = 1;

static void reset_mocks(void)
{
    mock_uart_rx_head = 0U;
    mock_uart_rx_tail = 0U;
    mock_uart_tx_length = 0U;
    mock_line_status = 0U;
    mock_tx_ready = 1;
}

static void inject_rx(const uint8_t *data, uint32_t length, uint32_t status)
{
    assert(data != NULL);
    assert(mock_uart_rx_head + length <= MOCK_CAPACITY);
    memcpy(&mock_uart_rx[mock_uart_rx_head], data, length);
    mock_uart_rx_head += length;
    mock_line_status = status;
}

/* UART mocks. */
int uart_init(uart_id_t uart, const uart_config_t *config)
{
    return (uart == UART_0 && config != NULL && config->baud_rate != 0U) ? 0 : -1;
}

void uart_write_byte(uart_id_t uart, uint8_t data)
{
    assert(uart == UART_0);
    assert(mock_uart_tx_length < MOCK_CAPACITY);
    mock_uart_tx[mock_uart_tx_length++] = data;
}

void uart_write(uart_id_t uart, const uint8_t *data, uint32_t length)
{
    for (uint32_t i = 0U; i < length; ++i)
    {
        uart_write_byte(uart, data[i]);
    }
}

void uart_puts(uart_id_t uart, const char *str)
{
    while (str != NULL && *str != '\0')
    {
        uart_write_byte(uart, (uint8_t)*str++);
    }
}

int uart_read_byte_with_status(
    uart_id_t uart,
    uint8_t *data,
    uint32_t *line_status)
{
    assert(uart == UART_0);
    if (line_status != NULL)
    {
        *line_status = mock_line_status;
    }
    mock_line_status = 0U;

    if (data == NULL || mock_uart_rx_tail == mock_uart_rx_head)
    {
        return 0;
    }

    *data = mock_uart_rx[mock_uart_rx_tail++];
    return 1;
}

int uart_read_byte(uart_id_t uart, uint8_t *data)
{
    return uart_read_byte_with_status(uart, data, NULL);
}

uint8_t uart_read_byte_blocking(uart_id_t uart)
{
    uint8_t value = 0U;
    (void)uart_read_byte(uart, &value);
    return value;
}

int uart_tx_ready(uart_id_t uart)
{
    return (uart == UART_0) ? mock_tx_ready : 0;
}

uint32_t uart_read_interrupt_identification(uart_id_t uart)
{
    assert(uart == UART_0);
    return 0U;
}

int uart_enable_rx_interrupt(uart_id_t uart)
{
    return (uart == UART_0) ? 0 : -1;
}

int uart_enable_tx_interrupt(uart_id_t uart)
{
    return (uart == UART_0) ? 0 : -1;
}

int uart_disable_tx_interrupt(uart_id_t uart)
{
    return (uart == UART_0) ? 0 : -1;
}

int uart_disable_interrupts(uart_id_t uart)
{
    return (uart == UART_0) ? 0 : -1;
}

/* Interrupt-controller mocks. */
void interrupt_init(void)
{
}

int interrupt_register_handler(uint8_t source, interrupt_handler_t handler)
{
    if (source != VEGA_IRQ_UART0 || handler == NULL)
    {
        return -1;
    }
    (void)handler;
    return 0;
}

int interrupt_enable_source(uint8_t source)
{
    return (source == VEGA_IRQ_UART0) ? 0 : -1;
}

int interrupt_disable_source(uint8_t source)
{
    return (source == VEGA_IRQ_UART0) ? 0 : -1;
}

void interrupt_get_diagnostics(interrupt_diagnostics_t *diagnostics)
{
    if (diagnostics != NULL)
    {
        memset(diagnostics, 0, sizeof(*diagnostics));
    }
}

void interrupt_handler(void)
{
}

static void test_tx_queue_and_budget(void)
{
    uint8_t data[40];
    mavlink_transport_stats_t stats;

    for (uint32_t i = 0U; i < sizeof(data); ++i)
    {
        data[i] = (uint8_t)i;
    }

    assert(mavlink_transport_write(data, sizeof(data)) == 0);
    assert(mock_uart_tx_length == 0U);
    assert(mavlink_transport_process_io() == 16U);
    assert(mavlink_transport_process_io() == 16U);
    assert(mavlink_transport_process_io() == 8U);
    assert(mavlink_transport_process_io() == 0U);
    assert(mock_uart_tx_length == sizeof(data));
    assert(memcmp(mock_uart_tx, data, sizeof(data)) == 0);

    mavlink_transport_get_stats(&stats);
    assert(stats.tx_bytes == sizeof(data));
    assert(stats.tx_queue_full == 0U);

    mock_tx_ready = 0;
    assert(mavlink_transport_write(data, sizeof(data)) == 0);
    assert(mavlink_transport_process_io() == 0U);
    mock_tx_ready = 1;
    while (mavlink_transport_process_io() != 0U)
    {
    }
}

static void test_tx_full_is_atomic(void)
{
    static uint8_t full_packet[RX_BUFFER_SIZE - 1U];
    const uint8_t extra = 0xAAU;
    mavlink_transport_stats_t stats;

    memset(full_packet, 0x5A, sizeof(full_packet));
    mock_tx_ready = 0;
    assert(mavlink_transport_write(full_packet, sizeof(full_packet)) == 0);
    assert(mavlink_transport_write(&extra, 1U) == -2);

    mavlink_transport_get_stats(&stats);
    assert(stats.tx_queue_full == 1U);

    mock_tx_ready = 1;
    while (mavlink_transport_process_io() != 0U)
    {
    }
}

static void test_rx_interrupt_budget_and_errors(void)
{
    uint8_t input[100];
    uint8_t output;
    mavlink_transport_stats_t stats;

    for (uint32_t i = 0U; i < sizeof(input); ++i)
    {
        input[i] = (uint8_t)(0x80U + i);
    }

    inject_rx(
        input,
        sizeof(input),
        UART_LINE_STATUS_OVERRUN |
        UART_LINE_STATUS_PARITY |
        UART_LINE_STATUS_FRAMING
    );
    assert(mavlink_transport_process_io() == 64U);
    assert(mock_uart_rx_tail == 64U);
    assert(mavlink_transport_process_io() == 36U);
    assert(mock_uart_rx_tail == sizeof(input));

    for (uint32_t i = 0U; i < sizeof(input); ++i)
    {
        assert(mavlink_transport_read_byte(&output) == 1);
        assert(output == input[i]);
    }
    assert(mavlink_transport_read_byte(&output) == 0);

    mavlink_transport_get_stats(&stats);
    assert(stats.rx_bytes == sizeof(input));
    assert(stats.rx_buffered_bytes == sizeof(input));
    assert(stats.rx_overflows == 0U);
    assert(stats.rx_overrun_errors == 1U);
    assert(stats.rx_parity_errors == 1U);
    assert(stats.rx_framing_errors == 1U);
}

int main(void)
{
    reset_mocks();
    assert(mavlink_transport_init(115200U) == 0);
    test_tx_queue_and_budget();
    test_tx_full_is_atomic();
    test_rx_interrupt_budget_and_errors();

    puts("PASS: MAVLink transport host tests");
    return 0;
}
