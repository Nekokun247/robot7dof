/* v0.27: test bộ nhận biết "home xong" / "tới đích" (App/Inc/done_detect.h). */
#include "test_common.h"
#include "../App/Inc/done_detect.h"

#define OK_ORG 0x03u            /* Enc_Rdy, Cal_Rdy */
#define SF     0x07u            /* + đang home */
#define CF     0x0Bu            /* + home hỏng */
#define EN     0x01u

/* chạy một bước đọc: vị trí rồi cờ, cách nhau 25 ms */
static uint8_t step(DoneDetect *d, uint32_t *t, int32_t pos, uint8_t org, uint8_t mot)
{
    uint8_t e = dd_on_pos(d, pos, *t);
    *t += 25; e |= dd_on_flags(d, org, mot, *t); *t += 25;
    return e;
}

static void test_home(uint32_t t)
{
    DoneDetect d = {0};
    /* chưa từng thấy cờ đang home: đứng yên, cờ sạch bao lâu cũng KHÔNG kết luận */
    dd_start_home(&d, t);
    for (int i = 0; i < 400; i++) CHECK_EQ(step(&d, &t, 1000, OK_ORG, EN), 0);
    /* bình thường: chạy với SF, driver đặt lại toạ độ (nhảy về 0) lúc xong */
    dd_start_home(&d, t); int32_t p = 90000; uint8_t e = 0;
    for (int i = 0; i < 40; i++) { p -= 1500; CHECK_EQ(step(&d, &t, p, SF, EN), 0); }
    uint32_t t_clear = t; int n = 0;
    while (!e && n++ < 20) e = step(&d, &t, 3, OK_ORG, EN);
    CHECK_EQ(e, DD_EV_HOME); CHECK(t - t_clear >= DD_STILL_MS); CHECK(t - t_clear <= 300u);
    CHECK_EQ(d.st & (DD_ST_HOME_SF | DD_ST_HOME_DET | DD_ST_HOME_NOTE), DD_ST_HOME_SF | DD_ST_HOME_DET);
    CHECK_EQ(step(&d, &t, 3, OK_ORG, EN), 0);           /* chỉ báo một lần */
    dd_note(&d, DD_HOME); CHECK(d.st & DD_ST_HOME_EARLY); /* 9F tới sau kết luận -> ghi lại */
    /* hỏng / mất lực / bảo vệ kẹt / còn chạy: không kết luận */
    const uint8_t bad[][2] = { { CF, EN }, { OK_ORG, 0 }, { OK_ORG, EN | DD_MF_PROT }, { SF, EN } };
    for (int k = 0; k < 4; k++) {
        dd_start_home(&d, t);
        for (int i = 0; i < 5; i++) step(&d, &t, i * 1000, SF, EN);
        for (int i = 0; i < 200; i++) CHECK_EQ(step(&d, &t, 5000, bad[k][0], bad[k][1]), 0);
    }
    dd_start_home(&d, t);                                /* cờ hết nhưng motor còn trôi */
    for (int i = 0; i < 5; i++) step(&d, &t, i * 1000, SF, EN);
    for (int i = 0; i < 200; i++) CHECK_EQ(step(&d, &t, i * 30, OK_ORG, EN), 0);
    dd_start_home(&d, t);                                /* cờ chớp 1 lần rồi lại đang home */
    for (int i = 0; i < 100; i++) CHECK_EQ(step(&d, &t, 77, (i % 2) ? SF : OK_ORG, EN), 0);
    /* driver khởi động lại giữa lúc home: mất dữ liệu 600 ms, quay lại với cờ sạch, đứng yên */
    dd_start_home(&d, t);
    for (int i = 0; i < 5; i++) step(&d, &t, i * 1000, SF, EN);
    t += 600;
    for (int i = 0; i < 200; i++) CHECK_EQ(step(&d, &t, 0, OK_ORG, EN), 0);
    CHECK_EQ(d.mode, DD_OFF);
}

/* chạy tới đích theo dốc thẳng; trả về thời gian (ms) từ lúc tới đích tới lúc kết luận, -1 = không kết luận.
 * *early = kết luận khi còn cách đích > 1° */
static int run_move(uint32_t *t, int32_t from, int32_t to, int32_t upd, int32_t final_err, uint8_t mot_end, int delay, int *early)
{
    DoneDetect d = {0}; int32_t p = from; uint32_t reach = 0; *early = 0;
    dd_start_move(&d, to, from, *t);
    for (int i = 0; i < 4000; i++) {
        if (i >= delay && p != to) { int32_t r = to - p; p = (r > upd) ? p + upd : (r < -upd) ? p - upd : to; }
        if (p == to && !reach) reach = *t;
        uint8_t e = step(&d, t, p == to ? to + final_err : p, OK_ORG, p == to ? mot_end : EN);
        if (e) { if (p != to) *early = 1; CHECK_EQ(e, DD_EV_MOVE); return (int)(*t - reach); }
        if (reach && *t - reach > 3000u) return -1;
    }
    return -1;
}

static void test_move(uint32_t t)
{
    int early;
    static const int32_t off[] = { -15000, 33000, 28000, -21000, 8925, -8775, 150, -150, 60, 45 };
    for (int k = 0; k < 10; k++)
        for (int e = -8; e <= 8; e += 4)
            for (int dl = 0; dl < 30; dl += 7) {          /* khởi động trễ tới 1.5 s vẫn không kết luận sớm */
                int r = run_move(&t, 1234, 1234 + off[k], 500, e, EN | DD_MF_REACHED, dl, &early);
                CHECK(r >= 0 && r <= 300); CHECK_EQ(early, 0);
            }
    CHECK(run_move(&t, 0, 30000, 500, 95, EN, 0, &early) >= 0);                       /* lệch 0.95°: tới */
    CHECK_EQ(run_move(&t, 0, 30000, 500, 150, EN, 0, &early), -1);                    /* lệch 1.5°, driver không báo tới */
    CHECK(run_move(&t, 0, 30000, 500, 150, EN | DD_MF_REACHED, 0, &early) >= 0);      /* driver cũng báo tới */
    CHECK_EQ(run_move(&t, 0, 30000, 500, 700, EN | DD_MF_REACHED, 0, &early), -1);    /* quá 5° */
    /* lệnh bị bỏ qua: motor đứng ở điểm đầu, cờ "tới đích" còn từ lệnh trước -> không bao giờ kết luận */
    for (int32_t q = 45; q <= 33000; q += 1 + q / 7) {
        DoneDetect d = {0}; dd_start_move(&d, q, 0, t);
        for (int i = 0; i < 60; i++) CHECK_EQ(step(&d, &t, (int32_t)rnd_n(5) - 2, OK_ORG, EN | DD_MF_REACHED), 0);
    }
    /* kẹt giữa đường */
    DoneDetect d = {0}; dd_start_move(&d, 30000, 0, t);
    for (int i = 0; i < 100; i++) CHECK_EQ(step(&d, &t, i < 20 ? i * 1000 : 20000, OK_ORG, EN | DD_MF_REACHED), 0);
    /* đích ở biên int32: không tràn */
    dd_start_move(&d, INT32_MAX, INT32_MIN, t); CHECK_EQ(step(&d, &t, INT32_MIN, OK_ORG, EN), 0);
    /* 9F của lệnh khác không được ghi nhầm; 9F đúng lúc */
    dd_start_move(&d, 1000, 0, t); dd_note(&d, DD_HOME); CHECK_EQ(d.st & DD_ST_HOME_NOTE, 0);
    dd_note(&d, DD_MOVE); CHECK_EQ(d.st & (DD_ST_MOVE_NOTE | DD_ST_MOVE_EARLY), DD_ST_MOVE_NOTE);
    dd_stop(&d); d.st = 0; dd_note(&d, DD_MOVE); CHECK_EQ(d.st, 0);
}

int main(void)
{
    test_home(1000); test_move(1000);
    test_home(0xFFFFF000u); test_move(0xFFFFF000u);      /* thời gian quay vòng */
    return test_done("test_done_detect");
}
