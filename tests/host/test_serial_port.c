#include "ring_buffer.h"
#include "serial_port.h"
#include "uart.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define MOCK_CAPACITY 4096U

typedef struct
{
    uint8_t rx[MOCK_CAPACITY];
    uint32_t rx_head;
    uint32_t rx_tail;
    uint8_t tx[MOCK_CAPACITY];
    uint32_t tx_length;
    uint32_t line_status;
    uint32_t configured_baud;
    int tx_ready;
} mock_uart_t;

static mock_uart_t mock_uart[SERIAL_PORT_COUNT];

static int valid_port(uart_id_t port)
{
    return (unsigned int)port < SERIAL_PORT_COUNT;
}

static void reset_mocks(void)
{
    memset(mock_uart, 0, sizeof(mock_uart));
    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        mock_uart[port].tx_ready = 1;
    }
}

static void inject_rx(
    uart_id_t port,
    const uint8_t *data,
    uint32_t length,
    uint32_t line_status)
{
    mock_uart_t *mock;

    assert(valid_port(port));
    assert(data != NULL);
    mock = &mock_uart[(unsigned int)port];
    assert(mock->rx_head + length <= MOCK_CAPACITY);
    memcpy(&mock->rx[mock->rx_head], data, length);
    mock->rx_head += length;
    mock->line_status = line_status;
}

int uart_init(uart_id_t port, const uart_config_t *config)
{
    if (!valid_port(port) || config == NULL || config->baud_rate == 0U)
    {
        return -1;
    }

    mock_uart[(unsigned int)port].configured_baud = config->baud_rate;
    return 0;
}

void uart_write_byte(uart_id_t port, uint8_t data)
{
    mock_uart_t *mock;

    assert(valid_port(port));
    mock = &mock_uart[(unsigned int)port];
    assert(mock->tx_length < MOCK_CAPACITY);
    mock->tx[mock->tx_length++] = data;
}

int uart_read_byte_with_status(
    uart_id_t port,
    uint8_t *data,
    uint32_t *line_status)
{
    mock_uart_t *mock;

    if (!valid_port(port) || data == NULL)
    {
        return 0;
    }

    mock = &mock_uart[(unsigned int)port];
    if (line_status != NULL)
    {
        *line_status = mock->line_status;
    }
    mock->line_status = 0U;

    if (mock->rx_tail == mock->rx_head)
    {
        return 0;
    }

    *data = mock->rx[mock->rx_tail++];
    return 1;
}

int uart_tx_ready(uart_id_t port)
{
    return valid_port(port) ? mock_uart[(unsigned int)port].tx_ready : 0;
}

int uart_disable_interrupts(uart_id_t port)
{
    return valid_port(port) ? 0 : -1;
}

static void test_initialization(void)
{
    assert(serial_port_init(UART_0, 115200U) == 0);
    assert(serial_port_init(UART_1, 57600U) == 0);
    assert(serial_port_init(UART_2, 38400U) == 0);
    assert(mock_uart[0].configured_baud == 115200U);
    assert(mock_uart[1].configured_baud == 57600U);
    assert(mock_uart[2].configured_baud == 38400U);
    assert(serial_port_is_initialized(UART_0) == 1);
    assert(serial_port_is_initialized(UART_1) == 1);
    assert(serial_port_is_initialized(UART_2) == 1);
    assert(serial_port_init((uart_id_t)3, 9600U) == -1);
    assert(serial_port_is_initialized((uart_id_t)3) == 0);
}

static void test_independent_tx(void)
{
    uint8_t data[SERIAL_PORT_COUNT][20];

    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        for (uint32_t i = 0U; i < 20U; ++i)
        {
            data[port][i] = (uint8_t)((port * 0x40U) + i);
        }
        assert(serial_port_write((uart_id_t)port, data[port], 20U) == 0);
    }

    assert(serial_port_process_all() == 48U);
    assert(serial_port_process_all() == 12U);
    assert(serial_port_process_all() == 0U);

    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        assert(mock_uart[port].tx_length == 20U);
        assert(memcmp(mock_uart[port].tx, data[port], 20U) == 0);
    }
}

static void test_independent_rx_and_errors(void)
{
    uint8_t input[SERIAL_PORT_COUNT][10];
    uint8_t value;
    serial_port_stats_t stats;

    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        for (uint32_t i = 0U; i < 10U; ++i)
        {
            input[port][i] = (uint8_t)(0x80U + (port * 16U) + i);
        }
        inject_rx(
            (uart_id_t)port,
            input[port],
            10U,
            (port == 1U) ? UART_LINE_STATUS_FRAMING : 0U
        );
    }

    assert(serial_port_process_all() == 30U);

    for (uint32_t port = 0U; port < SERIAL_PORT_COUNT; ++port)
    {
        for (uint32_t i = 0U; i < 10U; ++i)
        {
            assert(serial_port_read_byte((uart_id_t)port, &value) == 1);
            assert(value == input[port][i]);
        }
        assert(serial_port_read_byte((uart_id_t)port, &value) == 0);
        assert(serial_port_get_stats((uart_id_t)port, &stats) == 0);
        assert(stats.rx_bytes == 10U);
        assert(stats.rx_buffered_bytes == 10U);
        assert(stats.rx_overflows == 0U);
        assert(stats.rx_framing_errors == ((port == 1U) ? 1U : 0U));
    }
}

static void test_saturation_is_per_port(void)
{
    static uint8_t full_packet[RX_BUFFER_SIZE - 1U];
    const uint8_t extra = 0xA5U;
    serial_port_stats_t stats0;
    serial_port_stats_t stats2;

    memset(full_packet, 0xCC, sizeof(full_packet));
    mock_uart[2].tx_ready = 0;
    assert(serial_port_write(UART_2, full_packet, sizeof(full_packet)) == 0);
    assert(serial_port_write(UART_2, &extra, 1U) == -2);
    assert(serial_port_write(UART_0, &extra, 1U) == 0);
    assert(serial_port_process(UART_0, 0U, 1U) == 1U);

    assert(serial_port_get_stats(UART_0, &stats0) == 0);
    assert(serial_port_get_stats(UART_2, &stats2) == 0);
    assert(stats0.tx_queue_full == 0U);
    assert(stats2.tx_queue_full == 1U);

    mock_uart[2].tx_ready = 1;
    while (serial_port_process(UART_2, 0U, 64U) != 0U)
    {
    }
}

int main(void)
{
    reset_mocks();
    test_initialization();
    test_independent_tx();
    test_independent_rx_and_errors();
    test_saturation_is_per_port();

    puts("PASS: generic three-UART serial service tests");
    return 0;
}
