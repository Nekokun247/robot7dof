/* Test cpu_load.h + cpu_load.c: tổng các ngăn luôn bằng thời gian trôi qua, ngắt lồng nhau được tính đúng ngăn, CYCCNT quay vòng;
 * báo cáo gửi PC khớp với sổ tính độc lập, tách đúng theo loại phiên, xoá đúng phần được yêu cầu. */
#include "test_common.h"
#include <string.h>
#include "../App/Src/cpu_load.c"

static CpuLoad c; static uint32_t t; static uint64_t want[CPU_SLOTS], el;
static void pass(uint32_t d) { want[c.cur] += d; t += d; el += d; }
static void isr(int depth)                                  /* ngắt chạy một lúc, có thể bị ngắt khác chen, rồi trả lại đúng ngăn cũ */
{
    uint32_t before = c.cur, old = cpu_switch(&c, t, CPU_TASK_SLOTS + rnd_n(CPU_ISR_N));
    CHECK_EQ(old, before); pass(rnd_n(3000));
    if (depth < 3 && rnd_n(3) == 0) isr(depth + 1);
    pass(rnd_n(3000)); (void)cpu_switch(&c, t, old); CHECK_EQ(c.cur, before);
}

/* ---------------- cpu_load.c với FreeRTOS / phiên quỹ đạo giả ---------------- */
StubCoreDebug g_stub_cd; StubDwt g_stub_dwt; uint32_t SystemCoreClock = 170000000u, g_stub_primask;
static int g_dt;                                            /* 0 = không có phiên */
bool Traj_Active(void) { return g_dt != 0; }
void Traj_GetStatus(TrajStatus *s) { memset(s, 0, sizeof *s); s->dt_ms = (uint16_t)g_dt; }
void vTaskGetInfo(TaskHandle_t h, TaskStatus_t *s, BaseType_t st, eTaskState e) { (void)st; (void)e; s->xTaskNumber = (UBaseType_t)(uintptr_t)h; }
#define IDLE_NO 11u
TaskHandle_t xTaskGetIdleTaskHandle(void) { return (TaskHandle_t)(uintptr_t)IDLE_NO; }
static TaskHandle_t g_h[10];                                /* 10 task của firmware: số tạo 1..10, idle 11, timer 12 */

static double L[3][CPU_SLOTS], g_pk[3];                     /* sổ độc lập, tính bằng µs */
static double g_w[CPU_SLOTS]; static uint32_t g_cur = 0; static double g_frac;
static void adv(double us) { g_w[g_cur] += us; g_frac += us * 170.0; uint32_t c_ = (uint32_t)g_frac; g_frac -= c_; g_stub_dwt.CYCCNT += c_; }
static void to(uint32_t slot) { Cpu_TaskIn(slot); g_cur = slot < 16 ? slot : 0; }
static void one_isr(uint32_t k, double us) { uint32_t b = g_cur, o = Cpu_IsrEnter(k); g_cur = 16 + k; adv(us); Cpu_IsrExit(o); g_cur = b; }
static void window(int dt, double load)                     /* một đoạn 100 ms; load = phần thời gian không rảnh */
{
    g_dt = dt; memset(g_w, 0, sizeof g_w);
    for (int ms = 0; ms < 100; ms++) {
        double busy = 1000.0 * load, isr = 0;
        for (uint32_t k = 0; k < CPU_ISR_N; k++) { double u = rnd_n(12); isr += u; one_isr(k, u); }
        for (uint32_t t = 1; t <= 10; t += 1 + rnd_n(4)) { double u = busy * 0.2; to(t); adv(u); if (rnd_n(2)) { double v = rnd_n(9); one_isr(0, v); isr += v; } busy -= u; }
        to(12); adv(1.0); to(IDLE_NO); adv(1000.0 * (1 - load)); (void)isr;
    }
    to(10); Cpu_Service(g_h, 10);
    double tot = 0; for (uint32_t i = 0; i < CPU_SLOTS; i++) tot += g_w[i];
    int sc = dt == 0 ? 0 : dt <= 10 ? 2 : 1; double b = 1e4 * (1 - g_w[IDLE_NO] / tot);
    for (uint32_t i = 0; i < CPU_SLOTS; i++) { L[0][i] += g_w[i]; if (sc) L[sc][i] += g_w[i]; }
    if (b > g_pk[0]) g_pk[0] = b;
    if (sc && b > g_pk[sc]) g_pk[sc] = b;
}
static uint32_t r16(const uint8_t *p) { return (uint32_t)(p[0] | p[1] << 8); }
static void near(double got, double want, double tol) { g_checks++; if (got < want - tol || got > want + tol) { g_fail++; fprintf(stderr, "FAIL: %.2f, cần %.2f ± %.2f\n", got, want, tol); } }
static void check(uint8_t sc, bool clear)
{
    uint8_t b[64]; memset(b, 0xA5, sizeof b); double tot = 0, named = 0;
    CHECK_EQ(Cpu_BuildReport(b, sc, clear), 41); CHECK_EQ(b[41], 0xA5); CHECK_EQ(g_stub_primask, 0);
    for (uint32_t i = 0; i < CPU_SLOTS; i++) tot += L[sc][i];
    near((double)(r16(b) | r16(b + 2) << 16), tot / 1000.0, 1.0);
    if (tot > 0) {
        near(r16(b + 4), 1e4 * (1 - L[sc][IDLE_NO] / tot), 1.5); near(r16(b + 6), g_pk[sc], 1.5); CHECK_EQ(b[9], CPU_ISR_N); CHECK_EQ(b[18], 10);
        for (uint32_t k = 0; k < CPU_ISR_N; k++) { near(r16(b + 10 + 2 * k), 1e4 * L[sc][16 + k] / tot, 1.5); named += L[sc][16 + k]; }
        for (uint32_t k = 0; k < 10; k++) { near(r16(b + 19 + 2 * k), 1e4 * L[sc][k + 1] / tot, 1.5); named += L[sc][k + 1]; }
        near(r16(b + 39), 1e4 * (tot - named - L[sc][IDLE_NO]) / tot, 1.5);
    } else { CHECK_EQ(r16(b + 4), 0); CHECK_EQ(r16(b + 6), 0); }
    if (clear) { memset(L[sc], 0, sizeof L[sc]); g_pk[sc] = 0; }
}
static void glue(void)
{
    for (uint32_t i = 0; i < 10; i++) g_h[i] = (TaskHandle_t)(uintptr_t)(i + 1);
    g_stub_dwt.CYCCNT = 0xFFF00000u; Cpu_Init();
    window(0, 0.1); for (int i = 0; i < 3; i++) { g_pk[i] = 0; } check(0, true);              /* đoạn đầu chỉ làm mốc */
    for (int k = 0; k < 40; k++) window(0, 0.05);
    check(0, false); check(1, false); check(2, false);
    static const struct { int dt, n; double load; } P[] = { { 20, 30, 0.2 }, { 0, 10, 0.05 }, { 10, 50, 0.4 }, { 0, 5, 0.05 }, { 20, 20, 0.25 }, { 10, 40, 0.35 } };
    for (int r = 0; r < 8; r++)
        for (uint32_t i = 0; i < sizeof P / sizeof P[0]; i++) {
            for (int k = 0; k < P[i].n; k++) {
                if (k == 0 && P[i].dt) {                    /* đoạn 100 ms mà phiên bắt đầu giữa chừng: chỉ tính cho cột "toàn bộ" */
                    double s1[CPU_SLOTS], s2[CPU_SLOTS], p1 = g_pk[1], p2 = g_pk[2];
                    memcpy(s1, L[1], sizeof s1); memcpy(s2, L[2], sizeof s2); window(P[i].dt, P[i].load);
                    memcpy(L[1], s1, sizeof s1); memcpy(L[2], s2, sizeof s2); g_pk[1] = p1; g_pk[2] = p2;
                } else window(P[i].dt, P[i].load);
            }
            check(0, false); check(1, r == 3 && i == 2); check(2, r == 5 && i == 4);
        }
}
int main(void)
{
    t = 0xFFF00000u; c.last = t;                            /* sắp quay vòng */
    for (int k = 0; k < 200000; k++) {
        pass(rnd_n(170000));
        if (rnd_n(2)) isr(0); else (void)cpu_switch(&c, t, cpu_task_slot(rnd_n(20)));
    }
    (void)cpu_switch(&c, t, c.cur);                         /* chốt phần đang dở */
    CHECK(el > 3ull << 32); CHECK_EQ(cpu_total(&c), el);
    uint32_t sum = 0;
    for (uint32_t i = 0; i < CPU_SLOTS; i++) { CHECK_EQ(c.acc[i], want[i]); sum += cpu_x100(c.acc[i], cpu_total(&c)); }
    CHECK(sum >= 10000 - CPU_SLOTS && sum <= 10000 + CPU_SLOTS);
    CHECK_EQ(cpu_task_slot(15), 15); CHECK_EQ(cpu_task_slot(16), 0); CHECK_EQ(cpu_task_slot(0xFFFFFFFFu), 0);
    CHECK_EQ(cpu_x100(0, 0), 0); CHECK_EQ(cpu_x100(1, 3), 3333); CHECK_EQ(cpu_x100(5, 5), 10000); CHECK_EQ(cpu_x100(1ull << 50, 1ull << 51), 5000);
    glue();
    return test_done("test_cpu_load");
}
