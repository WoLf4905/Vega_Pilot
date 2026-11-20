#include "uart.h"
#include "config.h"

#define UART_CLOCK_HZ ((uint32_t)SYS_FREQ)

/* UART register offsets. */
#define UART_REG_DR       0x00U
#define UART_REG_IE       0x04U
#define UART_REG_IIR_FCR  0x08U
#define UART_REG_LCR      0x0CU
#define UART_REG_LSR      0x14U

#define UART_LCR_DLAB     (1U << 7)
#define UART_LCR_8N1      0x03U

#define UART_LSR_DR       (1U << 0)
#define UART_LSR_THRE     (1U << 5)
#define UART_IER_RX_DATA_AVAILABLE (1U << 0)
#define UART_IER_TX_EMPTY (1U << 1)
#define RISCV_MSTATUS_MIE (1U << 3)

static const uintptr_t uart_base[] =
{
    0x10000100UL,
    0x10000200UL,
    0x10000300UL
};
/*
 * Software copy of each UART's interrupt-enable register.
 *
 * Bit 0: RX interrupt
 * Bit 1: TX interrupt
 */
static uint32_t uart_ier_shadow[3] = {0U, 0U, 0U};

static inline volatile uint32_t *uart_reg(uart_id_t uart, uint32_t offset)
{
    return (volatile uint32_t *)(uart_base[uart] + offset);
}



/*
 * Disable machine interrupts and return their previous state.
 */
static inline uint32_t uart_irq_save(void)
{
    uint32_t previous;

    __asm__ volatile (
        "csrrc %0, mstatus, %1"
        : "=r"(previous)
        : "r"(RISCV_MSTATUS_MIE)
        : "memory"
    );

    return previous;
}

/*
 * Restore the previous machine-interrupt state.
 */
static inline void uart_irq_restore(uint32_t previous)
{
    if (previous & RISCV_MSTATUS_MIE)
    {
        __asm__ volatile (
            "csrs mstatus, %0"
            :
            : "r"(RISCV_MSTATUS_MIE)
            : "memory"
        );
    }
}

int uart_init(uart_id_t uart, const uart_config_t *config)
{
    uint32_t divisor;
    uint32_t denominator;
    uint32_t actual_baud;
    uint32_t baud_error;

    if ((unsigned int)uart > UART_2 || config == 0 || config->baud_rate == 0)
        return -1;

    if (config->baud_rate > (UART_CLOCK_HZ / 16U))
        return -1;

    denominator = 16U * config->baud_rate;
    divisor = (UART_CLOCK_HZ + (denominator / 2U)) / denominator;
    if (divisor == 0 || divisor > 65535U)
        return -1;

    actual_baud = UART_CLOCK_HZ / (16U * divisor);
    baud_error = (actual_baud > config->baud_rate)
        ? (actual_baud - config->baud_rate)
        : (config->baud_rate - actual_baud);

    /* Reject configurations whose integer divisor is outside 3 percent. */
    if ((baud_error * 100U) > (config->baud_rate * 3U))
        return -1;

    /* DLAB=1: offsets 0x00 and 0x04 are divisor low/high. */
    *uart_reg(uart, UART_REG_LCR) = UART_LCR_DLAB;
    *uart_reg(uart, UART_REG_DR) = divisor & 0xFFU;
    *uart_reg(uart, UART_REG_IE) = (divisor >> 8) & 0xFFU;

    /* DLAB=0: offset 0x04 is now IER. Configure 8N1 and disable IRQs. */
    *uart_reg(uart, UART_REG_LCR) = UART_LCR_8N1;
    *uart_reg(uart, UART_REG_IE) = 0U;
    uart_ier_shadow[uart] = 0U;
    *uart_reg(uart, UART_REG_IIR_FCR) = 0U;

    __asm__ volatile ("fence" ::: "memory");
    return 0;
}

int uart_tx_ready(uart_id_t uart)
{
    if ((unsigned int)uart > UART_2)
        return 0;

    return ((*uart_reg(uart, UART_REG_LSR) & UART_LSR_THRE) != 0U);
}

uint32_t uart_read_interrupt_identification(uart_id_t uart)
{
    if ((unsigned int)uart > UART_2)
        return 1U;

    return *uart_reg(uart, UART_REG_IIR_FCR);
}

void uart_write_byte(uart_id_t uart, uint8_t data)
{
    if ((unsigned int)uart > UART_2)
        return;

    while (!uart_tx_ready(uart))
    {
    }

    *uart_reg(uart, UART_REG_DR) = data;
    __asm__ volatile ("fence" ::: "memory");
}

void uart_write(uart_id_t uart, const uint8_t *data, uint32_t length)
{
    if ((unsigned int)uart > UART_2 || data == 0)
        return;

    for (uint32_t i = 0; i < length; ++i)
        uart_write_byte(uart, data[i]);
}

void uart_puts(uart_id_t uart, const char *str)
{
    if ((unsigned int)uart > UART_2 || str == 0)
        return;

    while (*str)
    {
        if (*str == '\n')
            uart_write_byte(uart, '\r');

        uart_write_byte(uart, (uint8_t)*str++);
    }
}

int uart_read_byte_with_status(uart_id_t uart,
                               uint8_t *data,
                               uint32_t *line_status)
{
    uint32_t status;

    if (line_status != 0)
        *line_status = 0U;

    if ((unsigned int)uart > UART_2 || data == 0)
        return 0;

    status = *uart_reg(uart, UART_REG_LSR);
    if (line_status != 0)
        *line_status = status;

    if ((status & UART_LSR_DR) == 0U)
        return 0;

    *data = (uint8_t)(*uart_reg(uart, UART_REG_DR) & 0xFFU);
    return 1;
}

int uart_read_byte(uart_id_t uart, uint8_t *data)
{
    return uart_read_byte_with_status(uart, data, 0);
}

uint8_t uart_read_byte_blocking(uart_id_t uart)
{
    uint8_t data = 0U;

    if ((unsigned int)uart > UART_2)
        return 0U;

    while (!uart_read_byte(uart, &data))
    {
    }

    return data;
}

int uart_enable_rx_interrupt(uart_id_t uart)
{
    uint32_t previous;

    if ((unsigned int)uart > UART_2)
        return -1;

    previous = uart_irq_save();

    /* Ensure DLAB = 0 so offset 0x04 refers to IER. */
    *uart_reg(uart, UART_REG_LCR) &= ~UART_LCR_DLAB;

    /* Enable RX while preserving other interrupt settings. */
    uart_ier_shadow[uart] |= UART_IER_RX_DATA_AVAILABLE;

    *uart_reg(uart, UART_REG_IE) = uart_ier_shadow[uart];

    __asm__ volatile ("fence" ::: "memory");

    uart_irq_restore(previous);

    return 0;
}

int uart_enable_tx_interrupt(uart_id_t uart)
{
    uint32_t previous;

    if ((unsigned int)uart > UART_2)
        return -1;

    previous = uart_irq_save();

    *uart_reg(uart, UART_REG_LCR) &= ~UART_LCR_DLAB;

    /* Enable TX without disturbing RX. */
    uart_ier_shadow[uart] |= UART_IER_TX_EMPTY;

    *uart_reg(uart, UART_REG_IE) = uart_ier_shadow[uart];

    __asm__ volatile ("fence" ::: "memory");

    uart_irq_restore(previous);

    return 0;
}

int uart_disable_tx_interrupt(uart_id_t uart)
{
    uint32_t previous;

    if ((unsigned int)uart > UART_2)
        return -1;

    previous = uart_irq_save();

    *uart_reg(uart, UART_REG_LCR) &= ~UART_LCR_DLAB;

    /* Disable TX but preserve RX. */
    uart_ier_shadow[uart] &= ~UART_IER_TX_EMPTY;

    *uart_reg(uart, UART_REG_IE) = uart_ier_shadow[uart];

    __asm__ volatile ("fence" ::: "memory");

    uart_irq_restore(previous);

    return 0;
}

int uart_disable_interrupts(uart_id_t uart)
{
    uint32_t previous;

    if ((unsigned int)uart > UART_2)
        return -1;

    previous = uart_irq_save();

    *uart_reg(uart, UART_REG_LCR) &= ~UART_LCR_DLAB;

    uart_ier_shadow[uart] = 0U;

    *uart_reg(uart, UART_REG_IE) = 0U;

    __asm__ volatile ("fence" ::: "memory");

    uart_irq_restore(previous);

    return 0;
}
