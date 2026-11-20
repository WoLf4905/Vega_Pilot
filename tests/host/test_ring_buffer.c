#include "ring_buffer.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#define STRESS_OPERATIONS 2000000U

static uint32_t prng_state = 0x6d2b79f5U;

static uint32_t next_random(void)
{
    prng_state = (prng_state * 1664525U) + 1013904223U;
    return prng_state;
}

static void test_null_arguments(void)
{
    uint8_t value = 0U;

    ring_buffer_init((ring_buffer_t *)0);
    assert(ring_buffer_push((ring_buffer_t *)0, 1U) == 0);
    assert(ring_buffer_pop((ring_buffer_t *)0, &value) == 0);
    assert(ring_buffer_is_empty((const ring_buffer_t *)0) == 1);
}

static void test_capacity_and_wrap(void)
{
    ring_buffer_t buffer;
    uint8_t value;

    ring_buffer_init(&buffer);
    assert(ring_buffer_is_empty(&buffer) == 1);
    assert(ring_buffer_pop(&buffer, &value) == 0);

    for (uint32_t i = 0U; i < RX_BUFFER_SIZE - 1U; ++i)
    {
        assert(ring_buffer_push(&buffer, (uint8_t)i) == 1);
    }

    assert(ring_buffer_push(&buffer, 0xA5U) == 0);
    assert(buffer.overflow_count == 1U);

    for (uint32_t i = 0U; i < RX_BUFFER_SIZE - 1U; ++i)
    {
        assert(ring_buffer_pop(&buffer, &value) == 1);
        assert(value == (uint8_t)i);
    }

    assert(ring_buffer_is_empty(&buffer) == 1);

    /* Force many head/tail wraps while preserving byte ordering. */
    for (uint32_t round = 0U; round < 100U; ++round)
    {
        for (uint32_t i = 0U; i < 1000U; ++i)
        {
            assert(ring_buffer_push(&buffer, (uint8_t)(round + i)) == 1);
        }
        for (uint32_t i = 0U; i < 1000U; ++i)
        {
            assert(ring_buffer_pop(&buffer, &value) == 1);
            assert(value == (uint8_t)(round + i));
        }
    }
}

static void test_randomized_model(void)
{
    ring_buffer_t buffer;
    uint8_t model[RX_BUFFER_SIZE];
    uint32_t model_head = 0U;
    uint32_t model_tail = 0U;
    uint32_t model_count = 0U;
    uint32_t expected_overflows = 0U;

    ring_buffer_init(&buffer);

    for (uint32_t operation = 0U;
         operation < STRESS_OPERATIONS;
         ++operation)
    {
        uint32_t random_value = next_random();

        if ((random_value & 1U) != 0U)
        {
            uint8_t value = (uint8_t)(random_value >> 8);
            int pushed = ring_buffer_push(&buffer, value);

            if (model_count == RX_BUFFER_SIZE - 1U)
            {
                assert(pushed == 0);
                expected_overflows++;
            }
            else
            {
                assert(pushed == 1);
                model[model_head] = value;
                model_head = (model_head + 1U) & (RX_BUFFER_SIZE - 1U);
                model_count++;
            }
        }
        else
        {
            uint8_t value = 0U;
            int popped = ring_buffer_pop(&buffer, &value);

            if (model_count == 0U)
            {
                assert(popped == 0);
            }
            else
            {
                assert(popped == 1);
                assert(value == model[model_tail]);
                model_tail = (model_tail + 1U) & (RX_BUFFER_SIZE - 1U);
                model_count--;
            }
        }

        assert(ring_buffer_is_empty(&buffer) == (model_count == 0U));
    }

    assert(buffer.overflow_count == expected_overflows);
}

int main(void)
{
    test_null_arguments();
    test_capacity_and_wrap();
    test_randomized_model();

    puts("PASS: ring buffer host stress tests");
    return 0;
}
