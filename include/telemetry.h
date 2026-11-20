
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stdint.h>

/*
 * Initialize the ARIES V3 telemetry UART.
 *
 * baud_rate must match the serial baud rate
 * configured in both telemetry radios.
 *
 * Returns:
 *   0  = success
 *  -1  = initialization failed
 */
int telemetry_init(uint32_t baud_rate);

/*
 * Non-blocking byte reception.
 *
 * Returns:
 *   1  = byte received
 *   0  = no byte currently available
 *  -1  = invalid argument or driver not initialized
 */
int telemetry_read_byte(uint8_t *byte);

/*
 * Transmit one byte.
 *
 * Returns:
 *   0  = byte handed to UART
 *  -1  = driver not initialized
 */
int telemetry_write_byte(uint8_t byte);

/*
 * Transmit an array of bytes.
 *
 * Returns:
 *   0  = all bytes handed to UART
 *  -1  = invalid argument or driver not initialized
 */
int telemetry_write(const uint8_t *data, uint32_t length);

#endif
