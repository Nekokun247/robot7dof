/* v0.34: phép tính lệnh hãm (stop_plan.h) */
#include <math.h>
#include "test_common.h"
#include "../App/Inc/app_config.h"
#include "../App/Inc/stop_plan.h"

#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

int main(void)
{
    StopRef r[6] = { { 10, 24 }, { 0, -12 }, { 5, 0 }, { 0, 0.1f }, { 1, 3 }, { 0, 6 } };
    static const float A[6] = { 120, 120, 120, 120, 180, 180 };
    float T = stop_time_s(r, 6, A, 0.15f, 0.5f); NEAR(T, 0.2, 1e-5);
    { StopRef w[6] = { { 0, 24 }, [5] = { 0, 54 } }; NEAR(stop_time_s(w, 6, A, 0.15f, 0.5f), 0.3, 1e-5); }
    /* mọi khớp chạy đủ nhanh dừng cùng lúc: a = v / T; đích = quãng hãm + quãng dư */
    StopCmd c = stop_joint(r[0], T, 0.01f, -90, 90); NEAR(c.acc, 120, 1e-3); NEAR(c.tgt, 10 + 0.24 + 2.4, 1e-3); CHECK(c.vel > 24 && c.vel < 26);
    c = stop_joint(r[1], T, 0.01f, -90, 90); NEAR(c.acc, 60, 1e-3); NEAR(c.tgt, -0.12 - 1.2, 1e-3);
    c = stop_joint(r[2], T, 0.01f, -90, 90); NEAR(c.tgt, 5, 1e-6); CHECK(c.acc >= STOP_A_MIN_DPS2 && c.vel > 0);
    c = stop_joint(r[3], T, 0.01f, -90, 90); NEAR(c.tgt, 0, 1e-6);
    c = stop_joint(r[4], T, 0.01f, -90, 90); NEAR(c.acc, STOP_A_MIN_DPS2, 1e-6); NEAR(c.tgt, 1 + 0.03 + 9.0 / 40, 1e-4);     /* chậm: hãm theo mức tối thiểu */
    /* kẹp thời gian */
    r[0].v = 90; NEAR(stop_time_s(r, 6, A, 0.15f, 0.5f), 0.5, 1e-6); r[0].v = r[1].v = r[4].v = r[5].v = 0; NEAR(stop_time_s(r, 6, A, 0.15f, 0.5f), 0.15, 1e-6);
    /* giới hạn khớp: không vượt ra; đang đứng ngoài giới hạn (chưa homing) thì không bị kéo ngược */
    NEAR(stop_joint((StopRef){ 89, 30 }, 0.25f, 0.01f, -90, 90).tgt, 90, 1e-6);
    NEAR(stop_joint((StopRef){ 95, 0 }, 0.25f, 0.01f, -90, 90).tgt, 95, 1e-6);
    NEAR(stop_joint((StopRef){ 95, 30 }, 0.25f, 0.01f, -90, 90).tgt, 95, 1e-6);
    CHECK(stop_joint((StopRef){ 95, -30 }, 0.25f, 0.01f, -90, 90).tgt <= 95);
    /* hình thang: vị trí, tốc độ liên tục ở mọi thời điểm, khớp với tích phân số */
    for (int k = 0; k < 2; k++) {
        StopProf p = { true, 3, k ? -20.0f : 20.0f, 0.3f, k ? 0.6f : 1.0f }; float left; double x = 3, dt = 1e-4; StopRef q = { 0, 0 };
        for (double t = 0; t < p.T - 1e-3; t += dt) {
            CHECK(stop_prof_at(&p, (float)t, &q, &left)); NEAR(q.x, x, 5e-3); x += (double)q.v * dt;
            CHECK((left > 0) == (t > (double)(p.T - p.ta) - 1e-6) || fabs(t - (double)(p.T - p.ta)) < 1e-3); CHECK(fabsf(q.v) <= 20.0001f);
        }
        NEAR(x, 3 + (double)(p.v * (p.T - p.ta)), 1e-2); CHECK(!stop_prof_at(&p, p.T, &q, &left)); CHECK_EQ(left == 0, 1);
        p.on = false; CHECK(!stop_prof_at(&p, 0.1f, &q, &left));
    }
    StopProf j7 = { true, 0, 10, 0, 2 }; StopRef q; float l; CHECK(stop_prof_at(&j7, 1.0f, &q, &l)); NEAR(q.x, 10, 1e-5); NEAR(q.v, 10, 1e-6); CHECK(l == 0);
    /* cấu hình: thời gian hãm + chốt phải ngắn hơn thời gian bridge kiên nhẫn chờ (PATIENCE_S = 1.5 s) */
    CHECK(ROBOT_STOP_MIN_MS <= ROBOT_STOP_MAX_MS); CHECK(ROBOT_STOP_MAX_MS + ROBOT_STOP_LOCK_MS <= 1000);
    return test_done("test_stop_plan");
}
