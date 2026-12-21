/**
 * @file    cycle_stats.h
 * @brief   v0.24: thống kê chu kỳ thật của vòng phát quỹ đạo (đo bằng bộ đếm chu kỳ CPU DWT->CYCCNT).
 *          Mã thuần, test trên máy tính bằng firmware/tests/test_cycle_stats.c.
 *
 *  Mỗi nhịp gọi cs_period() với thời điểm thức dậy (đơn vị chu kỳ CPU) và cs_work() với thời gian
 *  làm việc của nhịp đó. Bộ đếm CYCCNT 32 bit ở 170 MHz quay vòng sau ~25 s; hiệu hai thời điểm
 *  tính bằng phép trừ không dấu nên đúng với mọi khoảng < 25 s (chu kỳ dài nhất là 100 ms).
 */
#ifndef CYCLE_STATS_H
#define CYCLE_STATS_H

#include <stdint.h>

typedef struct {
    uint32_t n;             /* số chu kỳ đã đo (khoảng cách giữa 2 nhịp liên tiếp) */
    uint32_t min_us, max_us;
    uint64_t sum_us;        /* trung bình = sum_us / n */
    uint32_t late;          /* số chu kỳ lệch khỏi chu kỳ danh định quá tol_us */
    uint32_t work_max_us;   /* thời gian làm việc dài nhất của một nhịp */
    uint32_t last_cyc;      /* thời điểm nhịp trước (chu kỳ CPU) */
    uint8_t  have_last;
} CycleStats;

static inline void cs_reset(CycleStats *s)
{
    s->n = 0; s->min_us = 0xFFFFFFFFu; s->max_us = 0; s->sum_us = 0;
    s->late = 0; s->work_max_us = 0; s->last_cyc = 0; s->have_last = 0;
}

/* Bắt đầu một phiên mới: nhịp đầu tiên sau lệnh này không tạo ra một chu kỳ (không có nhịp trước). */
static inline void cs_restart(CycleStats *s) { s->have_last = 0; }

static inline uint32_t cs_cyc_to_us(uint32_t cyc, uint32_t cyc_per_us)
{
    return (cyc_per_us != 0u) ? (cyc / cyc_per_us) : 0u;
}

/* now_cyc: thời điểm thức dậy của nhịp này; nominal_us: chu kỳ danh định; tol_us: dung sai */
static inline void cs_period(CycleStats *s, uint32_t now_cyc, uint32_t cyc_per_us,
                             uint32_t nominal_us, uint32_t tol_us)
{
    if (s->have_last) {
        uint32_t us = cs_cyc_to_us(now_cyc - s->last_cyc, cyc_per_us);
        s->n++;
        s->sum_us += us;
        if (us < s->min_us) s->min_us = us;
        if (us > s->max_us) s->max_us = us;
        uint32_t dev = (us > nominal_us) ? (us - nominal_us) : (nominal_us - us);
        if (dev > tol_us) s->late++;
    }
    s->last_cyc = now_cyc;
    s->have_last = 1;
}

static inline void cs_work(CycleStats *s, uint32_t work_cyc, uint32_t cyc_per_us)
{
    uint32_t us = cs_cyc_to_us(work_cyc, cyc_per_us);
    if (us > s->work_max_us) s->work_max_us = us;
}

static inline uint32_t cs_mean_us(const CycleStats *s)
{
    return s->n ? (uint32_t)(s->sum_us / s->n) : 0u;
}

#endif /* CYCLE_STATS_H */
