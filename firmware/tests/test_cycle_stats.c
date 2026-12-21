/* Test cycle_stats.h: chu kỳ min/max/trung bình, đếm lệch, tràn bộ đếm CYCCNT. */
#include "test_common.h"
#include "cycle_stats.h"

int main(void)
{
    const uint32_t CPU = 170;                       /* chu kỳ / µs ở 170 MHz */
    CycleStats s;
    cs_reset(&s);
    CHECK_EQ(cs_mean_us(&s), 0);

    uint32_t t = 0xFFFFFFFFu - 5u * 10000u * CPU;   /* bắt đầu gần chỗ tràn 32 bit */
    cs_period(&s, t, CPU, 10000, 1000);             /* nhịp đầu: chưa có chu kỳ */
    CHECK_EQ(s.n, 0);
    uint32_t periods[] = { 10000, 10000, 9990, 10010, 12500, 10000, 7400, 10000, 10000, 10000 };
    uint64_t sum = 0;
    for (unsigned i = 0; i < sizeof periods / sizeof periods[0]; i++) {
        t += periods[i] * CPU;                      /* tự tràn qua 0 ở khoảng nhịp thứ 5 */
        cs_period(&s, t, CPU, 10000, 1000);
        sum += periods[i];
    }
    CHECK_EQ(s.n, 10);
    CHECK_EQ(s.min_us, 7400);
    CHECK_EQ(s.max_us, 12500);
    CHECK_EQ(s.late, 2);
    CHECK_EQ(cs_mean_us(&s), (uint32_t)(sum / 10u));

    cs_work(&s, 850u * CPU, CPU);
    cs_work(&s, 300u * CPU, CPU);
    CHECK_EQ(s.work_max_us, 850);

    /* phiên mới: nhịp đầu không tạo chu kỳ khổng lồ */
    cs_restart(&s);
    t += 5000000u * CPU / 1000u;                    /* nghỉ 5 s */
    cs_period(&s, t, CPU, 10000, 1000);
    CHECK_EQ(s.n, 10);
    CHECK_EQ(s.max_us, 12500);
    t += 10000u * CPU;
    cs_period(&s, t, CPU, 10000, 1000);
    CHECK_EQ(s.n, 11);

    cs_reset(&s);
    CHECK_EQ(s.n, 0); CHECK_EQ(s.late, 0); CHECK_EQ(s.work_max_us, 0);
    CHECK_EQ(cs_cyc_to_us(1000, 0), 0);             /* không chia cho 0 */
    return test_done("test_cycle_stats");
}
