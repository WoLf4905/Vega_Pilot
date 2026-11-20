#include "i2c.h"
#include "i2c_hw.h"
#include "timebase.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/*
 * Deterministic I2C controller simulation.
 *
 * Each bus contains a 16-byte TX/RX FIFO model, the control/status flags used
 * by the driver, and 128 simple register-file devices. A device write sets its
 * register pointer from the first data byte and streams following bytes.
 */

#define MOCK_BUS_COUNT 2U
#define MOCK_DEVICE_COUNT 128U
#define MOCK_REGISTER_COUNT 256U
#define MOCK_FIFO_DEPTH 16U

typedef struct
{
    uint8_t registers[MOCK_REGISTER_COUNT];
    uint8_t pointer;
    uint8_t present;
} mock_device_t;

typedef struct
{
    uint8_t cr;
    uint8_t sr1;
    uint8_t stas;
    uint8_t stps;
    uint8_t txc;
    uint8_t rxc;
    uint8_t stall;
    uint8_t address;
    uint8_t read_mode;
    uint8_t write_started;
    uint8_t data_index;
    uint8_t timing[4];
    uint8_t rx[MOCK_FIFO_DEPTH];
    uint8_t rx_head;
    uint8_t rx_tail;
    uint8_t rx_count;
    mock_device_t devices[MOCK_DEVICE_COUNT];
} mock_bus_t;

static mock_bus_t mock_bus[MOCK_BUS_COUNT];
static uint64_t mock_time_us;

static void reset_mock(void)
{
    memset(mock_bus, 0, sizeof(mock_bus));
    mock_time_us = 0U;

    for (uint32_t bus = 0U; bus < MOCK_BUS_COUNT; ++bus)
    {
        /* The real controller reports an idle transmitter after reset. */
        mock_bus[bus].txc = 1U;
    }
}

static mock_bus_t *bus_state(uint8_t bus)
{
    assert(bus < MOCK_BUS_COUNT);
    return &mock_bus[bus];
}

static uint8_t bus_status(const mock_bus_t *mock)
{
    uint8_t status = 0U;

    if (mock->stas != 0U)
        status |= I2C_HW_SR0_STAS;
    if (mock->stps != 0U)
        status |= I2C_HW_SR0_STPS;
    if (mock->txc != 0U)
        status |= I2C_HW_SR0_TXC;
    if (mock->rxc != 0U)
        status |= I2C_HW_SR0_RXC;
    if (mock->rx_count == 0U)
        status |= I2C_HW_SR0_RXFFE;
    if (mock->rx_count == MOCK_FIFO_DEPTH)
        status |= I2C_HW_SR0_RXFFF;
    status |= I2C_HW_SR0_TXFFE;

    return status;
}

static void preload_read(mock_bus_t *mock)
{
    uint8_t length = (uint8_t)((mock->cr >> 2) & 0x0FU);
    mock_device_t *device = &mock->devices[mock->address];

    if (length == 0U)
        length = 1U;
    if (length > MOCK_FIFO_DEPTH)
        length = MOCK_FIFO_DEPTH;

    mock->rx_head = 0U;
    mock->rx_tail = 0U;
    mock->rx_count = length;

    for (uint8_t i = 0U; i < length; ++i)
    {
        mock->rx[i] = device->registers[device->pointer];
        device->pointer++;
    }

    mock->rxc = 1U;
}

static void process_tx_byte(mock_bus_t *mock, uint8_t value)
{
    if (mock->write_started == 0U)
    {
        mock->write_started = 1U;
        mock->data_index = 0U;
        mock->address = (uint8_t)(value >> 1);
        mock->read_mode = (uint8_t)(value & 0x01U);

        if (mock->devices[mock->address].present == 0U)
        {
            mock->sr1 |= I2C_HW_SR1_NACK;
            return;
        }

        if (mock->read_mode != 0U)
        {
            preload_read(mock);
        }
        else
        {
            mock->devices[mock->address].pointer = 0U;
        }

        return;
    }

    if (mock->read_mode == 0U)
    {
        mock_device_t *device = &mock->devices[mock->address];

        if (mock->data_index == 0U)
        {
            device->pointer = value;
        }
        else
        {
            device->registers[device->pointer] = value;
            device->pointer++;
        }

        mock->data_index++;
    }
}

void i2c_hw_write(uint8_t bus, uint8_t reg, uint8_t value)
{
    mock_bus_t *mock = bus_state(bus);

    switch (reg)
    {
        case I2C_HW_REG_CR:
            mock->cr = value;
            if ((value & I2C_HW_CR_START) != 0U)
            {
                mock->stas = 1U;
                mock->stps = 0U;
                mock->rxc = 0U;
                mock->txc = 1U;
                mock->write_started = 0U;
            }
            if ((value & I2C_HW_CR_STOP) != 0U)
            {
                mock->stps = 1U;
                mock->write_started = 0U;
            }
            break;

        case I2C_HW_REG_TXCLR:
            mock->write_started = 0U;
            mock->stas = 0U;
            mock->sr1 = 0U;
            mock->txc = 1U;
            break;

        case I2C_HW_REG_TXFF:
            if (mock->stall != 0U)
            {
                break;
            }
            process_tx_byte(mock, value);
            mock->txc = 1U;
            break;

        case I2C_HW_REG_CHL:
            mock->timing[0] = value;
            break;

        case I2C_HW_REG_CHH:
            mock->timing[1] = value;
            break;

        case I2C_HW_REG_CHHL:
            mock->timing[2] = value;
            break;

        case I2C_HW_REG_CHHH:
            mock->timing[3] = value;
            break;

        default:
            break;
    }
}

uint8_t i2c_hw_read(uint8_t bus, uint8_t reg)
{
    mock_bus_t *mock = bus_state(bus);

    switch (reg)
    {
        case I2C_HW_REG_SR0:
            return bus_status(mock);

        case I2C_HW_REG_SR1:
            return mock->sr1;

        case I2C_HW_REG_RXFF:
        {
            uint8_t value;

            if (mock->rx_count == 0U)
            {
                return 0U;
            }

            value = mock->rx[mock->rx_tail];
            mock->rx_tail = (uint8_t)((mock->rx_tail + 1U) % MOCK_FIFO_DEPTH);
            mock->rx_count--;

            if (mock->rx_count == 0U)
            {
                mock->rxc = 0U;
            }

            return value;
        }

        default:
            return 0U;
    }
}

uint64_t timebase_micros(void)
{
    mock_time_us += 10U;
    return mock_time_us;
}

static void add_device(uint8_t bus, uint8_t address)
{
    assert(bus < MOCK_BUS_COUNT);
    assert(address < MOCK_DEVICE_COUNT);
    mock_bus[bus].devices[address].present = 1U;
}

static void test_initialization(void)
{
    reset_mock();

    assert(i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    assert(i2c_is_initialized(I2C_BUS_0) == 1);
    assert(i2c_is_initialized(I2C_BUS_1) == 0);

    /* 100 MHz / (2 * 100 kHz) = 500 = 0x01F4; / (4 * clock) = 250. */
    assert(mock_bus[0].timing[0] == 0xF4U);
    assert(mock_bus[0].timing[1] == 0x01U);
    assert(mock_bus[0].timing[2] == 0xFAU);
    assert(mock_bus[0].timing[3] == 0x00U);

    assert(i2c_init(I2C_BUS_1, I2C_FAST_CLOCK_HZ) == I2C_OK);
    assert(mock_bus[1].timing[0] == 0x7DU); /* 125 = 0x7D */
    assert(mock_bus[1].timing[1] == 0x00U);

    assert(i2c_init((i2c_bus_t)2, I2C_STANDARD_CLOCK_HZ) == I2C_ERR_ARG);
    assert(i2c_init(I2C_BUS_0, 0U) == I2C_ERR_ARG);
    assert(i2c_init(I2C_BUS_0, 2000000U) == I2C_ERR_ARG);
}

static void test_write(void)
{
    const uint8_t payload[] = {0x6BU, 0x00U, 0x10U};

    reset_mock();
    assert(i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    add_device(0U, 0x68U);

    assert(i2c_write(I2C_BUS_0, 0x68U, payload, sizeof(payload)) == I2C_OK);
    assert(mock_bus[0].devices[0x68U].registers[0x6BU] == 0x00U);
    assert(mock_bus[0].devices[0x68U].registers[0x6CU] == 0x10U);

    assert(i2c_get_stats(I2C_BUS_0, NULL) == I2C_ERR_ARG);
}

static void test_read_and_write_read(void)
{
    i2c_stats_t stats;
    uint8_t value[4] = {0};
    uint8_t pointer = 0x75U;
    uint8_t expected[3] = {0x11U, 0x22U, 0x33U};

    reset_mock();
    assert(i2c_init(I2C_BUS_1, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    add_device(1U, 0x0EU);

    mock_bus[1].devices[0x0EU].registers[0x75U] = 0x11U;
    mock_bus[1].devices[0x0EU].registers[0x76U] = 0x22U;
    mock_bus[1].devices[0x0EU].registers[0x77U] = 0x33U;
    mock_bus[1].devices[0x0EU].registers[0x78U] = 0x44U;

    assert(i2c_write_read(
        I2C_BUS_1, 0x0EU, &pointer, 1U, value, sizeof(expected)
    ) == I2C_OK);
    assert(memcmp(value, expected, sizeof(expected)) == 0);

    assert(i2c_read(I2C_BUS_1, 0x0EU, value, 1U) == I2C_OK);
    assert(value[0] == 0x44U);

    assert(i2c_get_stats(I2C_BUS_1, &stats) == I2C_OK);
    assert(stats.transactions == 3U);
    assert(stats.bytes_read == 4U);
}

static void test_probe_and_nack(void)
{
    i2c_stats_t stats;

    reset_mock();
    assert(i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    add_device(0U, 0x68U);

    assert(i2c_probe(I2C_BUS_0, 0x68U) == I2C_OK);
    assert(i2c_probe(I2C_BUS_0, 0x0EU) == I2C_ERR_NACK);

    assert(i2c_get_stats(I2C_BUS_0, &stats) == I2C_OK);
    assert(stats.nacks == 1U);
    assert(stats.probe_transactions == 1U);

    /* A NACK must not poison the following transaction. */
    assert(i2c_probe(I2C_BUS_0, 0x68U) == I2C_OK);
    assert(i2c_get_stats(I2C_BUS_0, &stats) == I2C_OK);
    assert(stats.probe_transactions == 2U);
}

static void test_timeout_and_recover(void)
{
    i2c_stats_t stats;
    uint8_t value = 0U;

    reset_mock();
    assert(i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    add_device(0U, 0x68U);

    mock_bus[0].stall = 1U;
    assert(i2c_read(I2C_BUS_0, 0x68U, &value, 1U) == I2C_ERR_TIMEOUT);

    assert(i2c_get_stats(I2C_BUS_0, &stats) == I2C_OK);
    assert(stats.timeouts == 1U);

    mock_bus[0].stall = 0U;
    assert(i2c_recover(I2C_BUS_0) == I2C_OK);
    assert(i2c_get_stats(I2C_BUS_0, &stats) == I2C_OK);
    assert(stats.recoveries == 1U);

    mock_bus[0].devices[0x68U].registers[0x00U] = 0x5AU;
    assert(i2c_read(I2C_BUS_0, 0x68U, &value, 1U) == I2C_OK);
    assert(value == 0x5AU);
}

static void test_arguments(void)
{
    uint8_t value[I2C_MAX_TRANSFER + 1U] = {0};

    reset_mock();

    assert(i2c_probe(I2C_BUS_0, 0x68U) == I2C_ERR_NOT_INITIALIZED);
    assert(i2c_write(I2C_BUS_0, 0x68U, NULL, 0U) == I2C_ERR_NOT_INITIALIZED);

    assert(i2c_init(I2C_BUS_0, I2C_STANDARD_CLOCK_HZ) == I2C_OK);
    add_device(0U, 0x68U);

    assert(i2c_write(I2C_BUS_0, 0x80U, NULL, 0U) == I2C_ERR_ARG);
    assert(i2c_write(I2C_BUS_0, 0x68U, value, 0U) == I2C_OK);
    assert(i2c_write(I2C_BUS_0, 0x68U, value, I2C_MAX_TRANSFER + 1U)
           == I2C_ERR_OVERSIZE);
    assert(i2c_read(I2C_BUS_0, 0x68U, value, 0U) == I2C_ERR_ARG);
    assert(i2c_read(I2C_BUS_0, 0x68U, value, I2C_MAX_TRANSFER + 1U)
           == I2C_ERR_OVERSIZE);

    assert(strcmp(i2c_error_string(I2C_ERR_NACK), "device NACK") == 0);
    assert(strcmp(i2c_error_string(I2C_OK), "ok") == 0);
}

int main(void)
{
    test_arguments();
    test_initialization();
    test_write();
    test_read_and_write_read();
    test_probe_and_nack();
    test_timeout_and_recover();

    printf("PASS: I2C controller host tests\n");
    return 0;
}
