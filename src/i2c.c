#include "i2c.h"

#include "config.h"
#include "i2c_hw.h"
#include "timebase.h"

#include <stddef.h>

#define I2C_TIMING_MIN_CLOCK_HZ 10000U
#define I2C_TIMING_MAX_CLOCK_HZ 1000000U

#if defined(__riscv)
#define I2C_FENCE() __asm__ volatile ("fence" ::: "memory")
#else
#define I2C_FENCE() ((void)0)
#endif

typedef struct
{
    uint32_t clock_hz;
    uint8_t initialized;
    i2c_stats_t stats;
} i2c_state_t;

static i2c_state_t i2c_state[I2C_BUS_COUNT];

static int valid_bus(i2c_bus_t bus)
{
    return (unsigned int)bus < I2C_BUS_COUNT;
}

static uint64_t deadline_from_now(void)
{
    return timebase_micros() + I2C_TIMEOUT_DEFAULT_US;
}

/*
 * Poll SR0 until (status & mask) == expected.
 *
 * Both mask and expected use only the bits of interest. The loop exits on a
 * deadline instead of spinning forever on a missing or stuck device.
 */
static int wait_sr0(
    i2c_bus_t bus,
    uint8_t mask,
    uint8_t expected,
    uint64_t deadline
)
{
    do
    {
        uint8_t status = i2c_hw_read((uint8_t)bus, I2C_HW_REG_SR0);

        if ((status & mask) == expected)
        {
            return I2C_OK;
        }
    }
    while (timebase_micros() < deadline);

    return I2C_ERR_TIMEOUT;
}

static int wait_tx_ready(i2c_bus_t bus, uint64_t deadline)
{
    return wait_sr0(
        bus,
        (uint8_t)(I2C_HW_SR0_TXFFE | I2C_HW_SR0_TXC),
        (uint8_t)(I2C_HW_SR0_TXFFE | I2C_HW_SR0_TXC),
        deadline
    );
}

static int write_timing(i2c_bus_t bus, uint32_t clock_hz)
{
    uint32_t half;
    uint32_t quarter;

    half = (uint32_t)SYS_FREQ / (2U * clock_hz);
    quarter = (uint32_t)SYS_FREQ / (4U * clock_hz);

    if (half == 0U || quarter == 0U || half > 0xFFFFU || quarter > 0xFFFFU)
    {
        return I2C_ERR_ARG;
    }

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CHL, (uint8_t)(half & 0xFFU));
    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CHH, (uint8_t)((half >> 8) & 0xFFU));
    i2c_hw_write(
        (uint8_t)bus,
        I2C_HW_REG_CHHL,
        (uint8_t)(quarter & 0xFFU)
    );
    i2c_hw_write(
        (uint8_t)bus,
        I2C_HW_REG_CHHH,
        (uint8_t)((quarter >> 8) & 0xFFU)
    );

    return I2C_OK;
}

/*
 * Issue a best-effort STOP and clear the TX FIFO. The return value is
 * intentionally ignored by error paths.
 */
static void stop_and_clear(i2c_bus_t bus)
{
    uint64_t deadline = deadline_from_now();

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CR, I2C_HW_CR_STOP);
    (void)wait_sr0(bus, I2C_HW_SR0_STPS, I2C_HW_SR0_STPS, deadline);
    i2c_hw_write((uint8_t)bus, I2C_HW_REG_TXCLR, 0xFFU);
}

static int start_condition(
    i2c_bus_t bus,
    uint8_t read_length,
    int read,
    uint64_t deadline
)
{
    uint8_t control = I2C_HW_CR_START;

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_TXCLR, 0xFFU);

    if (wait_tx_ready(bus, deadline) != I2C_OK)
    {
        return I2C_ERR_TIMEOUT;
    }

    if (read != 0)
    {
        control = (uint8_t)((read_length << 2) | I2C_HW_CR_START);
    }

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CR, control);

    return wait_sr0(bus, I2C_HW_SR0_STAS, I2C_HW_SR0_STAS, deadline);
}

static int send_byte(i2c_bus_t bus, uint8_t value, uint64_t deadline)
{
    int result;

    result = wait_sr0(bus, I2C_HW_SR0_TXFFF, 0U, deadline);
    if (result != I2C_OK)
    {
        return result;
    }

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_TXFF, value);

    result = wait_sr0(bus, I2C_HW_SR0_TXC, I2C_HW_SR0_TXC, deadline);
    if (result != I2C_OK)
    {
        return result;
    }

    if ((i2c_hw_read((uint8_t)bus, I2C_HW_REG_SR1) & I2C_HW_SR1_NACK) != 0U)
    {
        return I2C_ERR_NACK;
    }

    return I2C_OK;
}

static int stop_condition(i2c_bus_t bus, uint64_t deadline)
{
    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CR, I2C_HW_CR_STOP);

    return wait_sr0(bus, I2C_HW_SR0_STPS, I2C_HW_SR0_STPS, deadline);
}

static int fail_transaction(i2c_bus_t bus, int result)
{
    if (result == I2C_ERR_NACK)
    {
        i2c_state[bus].stats.nacks++;
    }
    else if (result == I2C_ERR_TIMEOUT)
    {
        i2c_state[bus].stats.timeouts++;
    }

    stop_and_clear(bus);

    return result;
}

int i2c_init(i2c_bus_t bus, uint32_t clock_hz)
{
    int result;

    if (!valid_bus(bus) || clock_hz < I2C_TIMING_MIN_CLOCK_HZ ||
        clock_hz > I2C_TIMING_MAX_CLOCK_HZ)
    {
        return I2C_ERR_ARG;
    }

    i2c_state[bus].initialized = 0U;
    i2c_state[bus].clock_hz = clock_hz;
    i2c_state[bus].stats = (i2c_stats_t){0};

    i2c_hw_write((uint8_t)bus, I2C_HW_REG_TXCLR, 0xFFU);
    I2C_FENCE();

    result = write_timing(bus, clock_hz);
    if (result != I2C_OK)
    {
        return result;
    }

    i2c_state[bus].initialized = 1U;

    return I2C_OK;
}

int i2c_is_initialized(i2c_bus_t bus)
{
    if (!valid_bus(bus))
    {
        return 0;
    }

    return i2c_state[bus].initialized != 0U;
}

int i2c_write(
    i2c_bus_t bus,
    uint8_t address,
    const uint8_t *data,
    uint8_t length
)
{
    uint64_t deadline;
    int result;

    if (!valid_bus(bus) || address > 0x7FU ||
        (data == NULL && length != 0U))
    {
        return I2C_ERR_ARG;
    }

    if (!i2c_state[bus].initialized)
    {
        return I2C_ERR_NOT_INITIALIZED;
    }

    if (length > I2C_MAX_TRANSFER)
    {
        return I2C_ERR_OVERSIZE;
    }

    deadline = deadline_from_now();

    result = start_condition(bus, 0U, 0, deadline);
    if (result == I2C_OK)
    {
        result = send_byte(bus, (uint8_t)(address << 1), deadline);
    }

    for (uint8_t i = 0U; result == I2C_OK && i < length; ++i)
    {
        result = send_byte(bus, data[i], deadline);
    }

    if (result == I2C_OK)
    {
        result = stop_condition(bus, deadline);
    }

    if (result != I2C_OK)
    {
        return fail_transaction(bus, result);
    }

    i2c_state[bus].stats.transactions++;
    i2c_state[bus].stats.bytes_written += length;

    return I2C_OK;
}

int i2c_read(
    i2c_bus_t bus,
    uint8_t address,
    uint8_t *data,
    uint8_t length
)
{
    uint64_t deadline;
    int result;

    if (!valid_bus(bus) || address > 0x7FU || length == 0U || data == NULL)
    {
        return I2C_ERR_ARG;
    }

    if (!i2c_state[bus].initialized)
    {
        return I2C_ERR_NOT_INITIALIZED;
    }

    if (length > I2C_MAX_TRANSFER)
    {
        return I2C_ERR_OVERSIZE;
    }

    deadline = deadline_from_now();

    result = start_condition(bus, length, 1, deadline);
    if (result == I2C_OK)
    {
        result = send_byte(bus, (uint8_t)((address << 1) | 0x01U), deadline);
    }

    if (result == I2C_OK)
    {
        result = wait_sr0(
            bus,
            I2C_HW_SR0_RXC,
            I2C_HW_SR0_RXC,
            deadline
        );
    }

    for (uint8_t i = 0U; result == I2C_OK && i < length; ++i)
    {
        result = wait_sr0(bus, I2C_HW_SR0_RXFFE, 0U, deadline);
        if (result == I2C_OK)
        {
            data[i] = i2c_hw_read((uint8_t)bus, I2C_HW_REG_RXFF);
        }
    }

    if (result == I2C_OK)
    {
        result = stop_condition(bus, deadline);
    }

    if (result != I2C_OK)
    {
        return fail_transaction(bus, result);
    }

    i2c_state[bus].stats.transactions++;
    i2c_state[bus].stats.bytes_read += length;

    return I2C_OK;
}

int i2c_write_read(
    i2c_bus_t bus,
    uint8_t address,
    const uint8_t *tx_data,
    uint8_t tx_length,
    uint8_t *rx_data,
    uint8_t rx_length
)
{
    int result;

    if (!valid_bus(bus) || rx_data == NULL || rx_length == 0U ||
        (tx_data == NULL && tx_length != 0U))
    {
        return I2C_ERR_ARG;
    }

    if (!i2c_state[bus].initialized)
    {
        return I2C_ERR_NOT_INITIALIZED;
    }

    if (tx_length > I2C_MAX_TRANSFER || rx_length > I2C_MAX_TRANSFER)
    {
        return I2C_ERR_OVERSIZE;
    }

    result = i2c_write(bus, address, tx_data, tx_length);
    if (result != I2C_OK)
    {
        return result;
    }

    return i2c_read(bus, address, rx_data, rx_length);
}

int i2c_probe(i2c_bus_t bus, uint8_t address)
{
    int result;

    if (!valid_bus(bus) || address > 0x7FU)
    {
        return I2C_ERR_ARG;
    }

    if (!i2c_state[bus].initialized)
    {
        return I2C_ERR_NOT_INITIALIZED;
    }

    result = i2c_write(bus, address, NULL, 0U);
    if (result == I2C_OK)
    {
        i2c_state[bus].stats.probe_transactions++;
    }

    return result;
}

int i2c_recover(i2c_bus_t bus)
{
    uint64_t deadline;

    if (!valid_bus(bus))
    {
        return I2C_ERR_ARG;
    }

    if (!i2c_state[bus].initialized)
    {
        return I2C_ERR_NOT_INITIALIZED;
    }

    deadline = deadline_from_now();

    /* Abort any in-flight transfer, then flush both FIFO directions. */
    i2c_hw_write((uint8_t)bus, I2C_HW_REG_CR, I2C_HW_CR_STOP);
    (void)wait_sr0(bus, I2C_HW_SR0_STPS, I2C_HW_SR0_STPS, deadline);
    i2c_hw_write((uint8_t)bus, I2C_HW_REG_TXCLR, 0xFFU);

    if (write_timing(bus, i2c_state[bus].clock_hz) != I2C_OK)
    {
        i2c_state[bus].initialized = 0U;
        return I2C_ERR_ARG;
    }

    i2c_state[bus].stats.recoveries++;

    return I2C_OK;
}

int i2c_get_stats(i2c_bus_t bus, i2c_stats_t *stats)
{
    if (!valid_bus(bus) || stats == NULL)
    {
        return I2C_ERR_ARG;
    }

    *stats = i2c_state[bus].stats;

    return I2C_OK;
}

void i2c_reset_stats(i2c_bus_t bus)
{
    if (!valid_bus(bus))
    {
        return;
    }

    i2c_state[bus].stats = (i2c_stats_t){0};
}

const char *i2c_error_string(int result)
{
    switch (result)
    {
        case I2C_OK:
            return "ok";
        case I2C_ERR_ARG:
            return "invalid argument";
        case I2C_ERR_NACK:
            return "device NACK";
        case I2C_ERR_TIMEOUT:
            return "bus timeout";
        case I2C_ERR_OVERSIZE:
            return "transfer too large";
        case I2C_ERR_NOT_INITIALIZED:
            return "bus not initialized";
        default:
            return "unknown error";
    }
}
