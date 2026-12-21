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

int main(void)
{
    test_basic(); test_backoff(); test_wrap(); test_fail_saturate();
    return test_done("test_autorep");
}
