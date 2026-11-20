#include "i2c_hw.h"

#include "config.h"

#define I2C_HW_BASE      0x10000800UL
#define I2C_HW_BUS_STRIDE 0x100UL

static inline volatile uint8_t *i2c_hw_reg(uint8_t bus, uint8_t reg)
{
    return (volatile uint8_t *)(I2C_HW_BASE +
                                ((uintptr_t)bus * I2C_HW_BUS_STRIDE) +
                                (uintptr_t)reg);
}

void i2c_hw_write(uint8_t bus, uint8_t reg, uint8_t value)
{
    *i2c_hw_reg(bus, reg) = value;
    __asm__ volatile ("fence" ::: "memory");
}

uint8_t i2c_hw_read(uint8_t bus, uint8_t reg)
{
    uint8_t value = *i2c_hw_reg(bus, reg);

    __asm__ volatile ("fence" ::: "memory");
    return value;
}
