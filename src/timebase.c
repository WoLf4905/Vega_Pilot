#include "timebase.h"

#include "config.h"

#include <stdint.h>

_Static_assert((SYS_FREQ % 1000000U) == 0U,
               "SYS_FREQ must convert exactly to microseconds");

uint64_t timebase_cycles(void)
{
    uint32_t high_before;
    uint32_t low;
    uint32_t high_after;

    do
    {
        __asm__ volatile ("csrr %0, mcycleh" : "=r" (high_before));
        __asm__ volatile ("csrr %0, mcycle" : "=r" (low));
        __asm__ volatile ("csrr %0, mcycleh" : "=r" (high_after));
    } while (high_before != high_after);

    return ((uint64_t)high_after << 32) | low;
}

uint64_t timebase_micros(void)
{
    return timebase_cycles() / (SYS_FREQ / 1000000U);
}
