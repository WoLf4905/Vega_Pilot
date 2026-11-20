#ifndef I2C_HW_H
#define I2C_HW_H

#include <stdint.h>

/*
 * Raw register access for the VEGA I2C controller.
 *
 * The controller exposes byte-wide registers at a fixed stride. Keeping this
 * interface separate from the transaction engine allows the state machine to
 * be exercised on the host with a simulated controller.
 */

#define I2C_HW_REG_CR       0x00U
#define I2C_HW_REG_SR0      0x01U
#define I2C_HW_REG_SR1      0x02U
#define I2C_HW_REG_IER      0x03U
#define I2C_HW_REG_TXFF     0x04U
#define I2C_HW_REG_RXFF     0x05U
#define I2C_HW_REG_CHL      0x06U
#define I2C_HW_REG_CHH      0x07U
#define I2C_HW_REG_CHHL     0x08U
#define I2C_HW_REG_CHHH     0x09U
#define I2C_HW_REG_TXCLR    0x0AU

#define I2C_HW_CR_START     0x01U
#define I2C_HW_CR_STOP      0x02U

#define I2C_HW_SR0_STAS     (1U << 0)
#define I2C_HW_SR0_STPS     (1U << 1)
#define I2C_HW_SR0_TXFFF    (1U << 2)
#define I2C_HW_SR0_TXFFE    (1U << 3)
#define I2C_HW_SR0_TXC      (1U << 4)
#define I2C_HW_SR0_RXFFF    (1U << 5)
#define I2C_HW_SR0_RXFFE    (1U << 6)
#define I2C_HW_SR0_RXC      (1U << 7)

#define I2C_HW_SR1_NACK     (1U << 0)

void i2c_hw_write(uint8_t bus, uint8_t reg, uint8_t value);
uint8_t i2c_hw_read(uint8_t bus, uint8_t reg);

#endif /* I2C_HW_H */
