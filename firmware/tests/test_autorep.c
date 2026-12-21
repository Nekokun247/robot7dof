/* Test autorep.h: lịch gửi lại lệnh 0x11 (driver tự gửi vị trí). */
#include "test_common.h"
#include "autorep.h"

#define R   1000u
#define RS  10000u
#define RM  5u

static void test_basic(void)
{
    AutoRepJoint a; autorep_reset(&a, 0);
    /* offline: không gửi, không đếm */
    CHECK(!autorep_should_send(&a, 0, true, false, false, R, RS, RM));
    CHECK_EQ(a.fails, 0);
    /* online, chưa tự gửi: gửi ngay, rồi chờ R */
    CHECK(autorep_should_send(&a, 0, true, true, false, R, RS, RM));
    CHECK(!autorep_should_send(&a, 999, true, true, false, R, RS, RM));
    CHECK(autorep_should_send(&a, 1000, true, true, false, R, RS, RM));
    /* driver đã tự gửi: thôi gửi, xoá đếm */
    CHECK(!autorep_should_send(&a, 5000, true, true, true, R, RS, RM));
    CHECK_EQ(a.fails, 0);
    /* muốn tắt (want=0) mà driver vẫn gửi: gửi lệnh tắt */
    autorep_reset(&a, 6000);
    CHECK(autorep_should_send(&a, 6000, false, true, true, R, RS, RM));
    /* đã tắt (want=0, alive=0): không gửi */
    CHECK(!autorep_should_send(&a, 8000, false, true, false, R, RS, RM));
}

static void test_backoff(void)
{
    AutoRepJoint a; autorep_reset(&a, 0);
    uint32_t t = 0; int sends = 0;
    /* driver không bao giờ tự gửi (vd firmware cũ): RM lần cách R, sau đó cách RS */
    uint32_t last = 0; uint32_t gaps[12]; int ng = 0;
    for (t = 0; t < 70000u; t += 10u) {
        if (autorep_should_send(&a, t, true, true, false, R, RS, RM)) {
            if (sends > 0 && ng < 12) gaps[ng++] = t - last;
            last = t; sends++;
        }
    }
    CHECK(ng >= 8);
    for (int i = 0; i < ng; i++) CHECK_EQ(gaps[i], (i < (int)RM - 1) ? R : RS);
}

static void test_wrap(void)
{
    AutoRepJoint a; uint32_t t0 = 0xFFFFFF00u;
    autorep_reset(&a, t0);
    CHECK(autorep_should_send(&a, t0, true, true, false, R, RS, RM));
    CHECK(!autorep_should_send(&a, t0 + 500u, true, true, false, R, RS, RM));   /* qua mốc 0 */
    CHECK(autorep_should_send(&a, t0 + 1000u, true, true, false, R, RS, RM));
}

static void test_fail_saturate(void)
{
    AutoRepJoint a; autorep_reset(&a, 0);
    for (uint32_t i = 0; i < 400u; i++) (void)autorep_should_send(&a, i * RS, true, true, false, R, RS, RM);
    CHECK_EQ(a.fails, 255);
}

/* ---- v0.25.1: autotrip_step ---- */
#define W 1000u
#define N 3u

/* Chạy mô phỏng: errs_at[k] = số lỗi mới trong giây k (gọi mỗi 5 ms như PollTask). Trả về giây đầu tiên tắt, -1 nếu không. */
static int sim_trip(const uint32_t *errs_at, int secs, bool auto_on, uint32_t t0, uint32_t e0)
{
    AutoTrip t = {0};
    uint32_t e = e0;
    for (uint32_t ms = 0; ms < (uint32_t)secs * 1000u; ms += 5u) {
        if (ms % 1000u == 500u) e += errs_at[ms / 1000u];       /* lỗi rơi giữa giây */
        if (autotrip_step(&t, t0 + ms, e, auto_on, W, N)) return (int)(ms / 1000u);
    }
    return -1;
}

static void test_trip(void)
{
    /* Loạt lỗi một lần lúc bắt đầu (như số đo 22/12: 16..20 lỗi) -> không tắt */
    uint32_t burst[10] = { 20, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
    CHECK_EQ(sim_trip(burst, 10, true, 0, 0), -1);
    /* Loạt lỗi rất lớn, kể cả rải qua 2 cửa sổ -> không tắt */
    uint32_t burst2[10] = { 200, 200, 0, 0, 0, 0, 0, 0, 0, 0 };
    CHECK_EQ(sim_trip(burst2, 10, true, 0, 0), -1);
    /* Lỗi đều mỗi giây (dù chỉ 1 lỗi) -> tắt ở cửa sổ thứ 3 */
    uint32_t steady[10] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };
    int k = sim_trip(steady, 10, true, 0, 0);
    CHECK(k >= 2 && k <= 3);
    /* Tự gửi đang tắt -> không bao giờ "tắt" */
    CHECK_EQ(sim_trip(steady, 10, false, 0, 0), -1);
    /* Xen kẽ (lỗi, sạch) -> không tắt */
    uint32_t alt[10] = { 5, 0, 5, 0, 5, 0, 5, 0, 5, 0 };
    CHECK_EQ(sim_trip(alt, 10, true, 0, 0), -1);
    /* Bộ đếm ms và bộ đếm lỗi đều quay vòng */
    CHECK(sim_trip(steady, 10, true, 0xFFFFF000u, 0xFFFFFFF0u) >= 2);
    CHECK_EQ(sim_trip(burst, 10, true, 0xFFFFF000u, 0xFFFFFFF0u), -1);
    /* Sau khi tắt, streak về 0: phải thêm 3 cửa sổ nữa mới tắt lại */
    AutoTrip t = {0};
    uint32_t e = 0, trips = 0;
    for (uint32_t ms = 0; ms < 10000u; ms += 5u) {
        if (ms % 1000u == 500u) e++;
        if (autotrip_step(&t, ms, e, true, W, N)) trips++;
    }
    CHECK_EQ(trips, 3u);
}

int main(void)
{
    test_basic(); test_backoff(); test_wrap(); test_fail_saturate(); test_trip();
    return test_done("test_autorep");
}
