#ifndef I2C_H
#define I2C_H

#include <stdint.h>

/*
 * Timeout-bounded I2C controller.
 *
 * The controller has 8-bit registers and 16-byte TX/RX FIFOs. Every wait in
 * this driver is bounded by a deadline derived from the cycle-accurate
 * timebase, so a missing device or a stuck bus cannot hang the main loop.
 */

typedef enum
{
    I2C_BUS_0 = 0,
    I2C_BUS_1 = 1,
    I2C_BUS_COUNT = 2
} i2c_bus_t;

#define I2C_MAX_TRANSFER           16U
#define I2C_TIMEOUT_DEFAULT_US     20000U
#define I2C_STANDARD_CLOCK_HZ      100000U
#define I2C_FAST_CLOCK_HZ          400000U

/* Result codes are negative so that 0 unambiguously means success. */
#define I2C_OK                     0
#define I2C_ERR_ARG               (-1)
#define I2C_ERR_NACK              (-2)
#define I2C_ERR_TIMEOUT           (-3)
#define I2C_ERR_OVERSIZE          (-4)
#define I2C_ERR_NOT_INITIALIZED   (-5)

typedef struct
{
    uint32_t transactions;
    uint32_t probe_transactions;
    uint32_t nacks;
    uint32_t timeouts;
    uint32_t bytes_written;
    uint32_t bytes_read;
    uint32_t recoveries;
} i2c_stats_t;

/*
 * Configure bus timing. clock_hz is the target SCL frequency.
 */
int i2c_init(i2c_bus_t bus, uint32_t clock_hz);

/*
 * True when i2c_init() completed for this bus.
 */
int i2c_is_initialized(i2c_bus_t bus);

/*
 * Master write: START, address+W, data bytes, STOP.
 *
 * length may be zero to perform a pure address probe. A probe uses the same
 * sequence and reports I2C_ERR_NACK when no device acknowledges.
 */
int i2c_write(
    i2c_bus_t bus,
    uint8_t address,
    const uint8_t *data,
    uint8_t length
);

/*
 * Master read: START, address+R, length bytes, STOP.
 */
int i2c_read(
    i2c_bus_t bus,
    uint8_t address,
    uint8_t *data,
    uint8_t length
);

/*
 * Register read: write tx bytes (normally the register index), then read.
 *
 * A STOP separates the two phases. This matches the VEGA SDK's proven
 * transaction sequence and is accepted by the MPU6050 and IST8310 register
 * interfaces. A repeated-START variant can be added after hardware
 * characterization.
 */
int i2c_write_read(
    i2c_bus_t bus,
    uint8_t address,
    const uint8_t *tx_data,
    uint8_t tx_length,
    uint8_t *rx_data,
    uint8_t rx_length
);

/*
 * Return I2C_OK when a device acknowledges its 7-bit address.
 */
int i2c_probe(i2c_bus_t bus, uint8_t address);

/*
 * Clear FIFOs and restore timing after a timeout or protocol error.
 */
int i2c_recover(i2c_bus_t bus);

int i2c_get_stats(i2c_bus_t bus, i2c_stats_t *stats);
void i2c_reset_stats(i2c_bus_t bus);

const char *i2c_error_string(int result);

#endif /* I2C_H */
