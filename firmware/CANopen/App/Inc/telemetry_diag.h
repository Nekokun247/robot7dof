#pragma once
#include <stdint.h>
#include <stdbool.h>

/* Wrap-safe periodic scheduler. Return elapsed slots, emit at most one
 * sample per invocation, advance by ALL slots (no catch-up bursts). */
static inline uint32_t telemetry_due(uint32_t now, uint32_t *last, uint32_t period)
{
    uint32_t slots = (now - *last) / period;
    *last += slots * period;
    return slots;
}

typedef struct
{
    uint32_t events, periods, min_us, max_us, excluded;
    uint64_t sum_us;
    uint32_t previous_us;
    uint16_t previous_stamp;
    bool valid;
} SyncStats;

/* FDCAN hardware SOF timestamp ticks = 2 us at 500 kbit/s.
 * The 16-bit counter wraps in 131.072 ms. Use independent TIM2 time
 * to reject ambiguous gaps; events are only recorded on actual TX. */
static inline void sync_observe(SyncStats *s, uint16_t stamp, uint32_t now_us)
{
    s->events++;
    if (s->valid)
    {
        uint32_t elapsed = now_us - s->previous_us;
        if (elapsed < 120000u)
        {
            uint32_t period = (uint32_t)(uint16_t)(stamp - s->previous_stamp) * 2u;
            if (!s->periods || period < s->min_us)
                s->min_us = period;
            if (period > s->max_us)
                s->max_us = period;
            s->sum_us += period;
            s->periods++;
        }
        else
            s->excluded++;
    }
    s->previous_us = now_us;
    s->previous_stamp = stamp;
    s->valid = true;
}
