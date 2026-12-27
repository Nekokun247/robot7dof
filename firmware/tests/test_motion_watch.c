/* Test motion_watch.h: phát hiện lệnh chạy bị driver bỏ qua. */
#include "test_common.h"
#include "motion_watch.h"

static void test_no_motion(void)
{
    MotionWatch w; mw_arm(&w, 1000, 100, 800, 50);
    CHECK_EQ(mw_eval(&w, 500, 1000, 480, false), 0);    /* trong thời gian ân hạn */
    CHECK_EQ(mw_eval(&w, 950, 1003, 880, false), 0);    /* hết ân hạn nhưng số đọc cũ hơn t0+grace */
    CHECK_EQ(mw_eval(&w, 960, 1003, 905, false), 1);    /* số đọc mới, không chạy -> lỗi */
    CHECK_EQ(w.armed, 0);
    CHECK_EQ(mw_eval(&w, 2000, 1003, 1990, false), 0);  /* đã báo 1 lần, không báo lại */
}

static void test_moved(void)
{
    MotionWatch w; mw_arm(&w, -500, 0, 800, 50);
    CHECK_EQ(mw_eval(&w, 50, -560, 45, false), 0);      /* đi 60 (chiều âm) -> thôi theo dõi */
    CHECK_EQ(w.armed, 0);
    CHECK_EQ(mw_eval(&w, 5000, -560, 4990, false), 0);  /* dừng lâu sau đó: không phải lỗi */
    mw_arm(&w, 0, 0, 800, 50);
    CHECK_EQ(mw_eval(&w, 900, 49, 890, false), 1);      /* 49 < 50 */
    mw_arm(&w, 0, 0, 800, 50);
    CHECK_EQ(mw_eval(&w, 900, 50, 890, false), 0);      /* đúng ngưỡng = đã chạy */
}

static void test_busy_and_edges(void)
{
    MotionWatch w; mw_arm(&w, 0, 0, 800, 50);
    CHECK_EQ(mw_eval(&w, 900, 0, 890, true), 0);        /* driver báo bận -> thôi */
    CHECK_EQ(w.armed, 0);
    mw_arm(&w, 0, 0, 800, 0);                           /* min_move 0 -> 1 */
    CHECK_EQ(w.min_move, 1);
    /* cực trị: không tràn khi hiệu vượt int32 */
    mw_arm(&w, INT32_MIN, 0, 800, 50);
    CHECK_EQ(mw_eval(&w, 900, INT32_MAX, 890, false), 0);
    /* bộ đếm ms quay vòng */
    mw_arm(&w, 7, 0xFFFFFF00u, 800, 50);
    CHECK_EQ(mw_eval(&w, 0xFFFFFF00u + 500u, 7, 0xFFFFFF00u + 490u, false), 0);
    CHECK_EQ(mw_eval(&w, 0xFFFFFF00u + 900u, 7, 0xFFFFFF00u + 850u, false), 1);
    /* chưa arm: luôn 0 */
    MotionWatch z = {0};
    CHECK_EQ(mw_eval(&z, 100000, 0, 99990, false), 0);
}

static void test_random(void)
{
    /* Ngẫu nhiên: lỗi chỉ khi |pos-pos0| < min_move, đã qua grace, số đọc đủ mới, không bận */
    for (int i = 0; i < 200000; i++) {
        MotionWatch w;
        int32_t p0 = (int32_t)rnd() / 2; uint32_t t0 = rnd(), g = rnd_n(2000), mm = 1 + rnd_n(100);
        mw_arm(&w, p0, t0, g, mm);
        int32_t d = (int32_t)rnd_n(200) - 100; uint32_t dt = rnd_n(4000), pt = rnd_n(4000); bool busy = rnd_n(4) == 0;
        int r = mw_eval(&w, t0 + dt, p0 + d, t0 + pt, busy);
        uint32_t ad = (uint32_t)(d < 0 ? -d : d);
        int exp = (ad < mm && !busy && dt >= g && pt >= g) ? 1 : 0;
        CHECK_EQ(r, exp);
    }
}

int main(void)
{
    test_no_motion(); test_moved(); test_busy_and_edges(); test_random();
    return test_done("test_motion_watch");
}
