#ifndef TIMER_H
#define TIMER_H

#include <stdint.h>

/*
 * Configure and start ARIES V3 Timer 0
 * with a nominal one-second periodic interval.
 *
 * Returns 0 on success, -1 on failure.
 */
int timer0_init_1hz(void);

/*
 * Atomically retrieve all timer events accumulated since the previous call.
 *
 * Returns:
 * Returns the number of pending one-second ticks and clears the counter.
 * The counter saturates rather than wrapping if main is unable to run.
 */
uint32_t timer0_take_ticks(void);

#endif
