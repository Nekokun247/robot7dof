/* Test can_sched.h: khoá theo driver + kế hoạch đọc sau mỗi lô lệnh (v0.26). */
#include "test_common.h"
#include "can_sched.h"

static void test_lock_reply(void)
{
    TxLock l = {0};
    bool to, wa;
    uint32_t T = txlock_ticks(3);
    CHECK_EQ(T, 4u);
    CHECK(!txlock_check(&l, 100, T, &to)); CHECK(!to);          /* chưa khoá */
    CHECK(!txlock_release(&l, &wa)); CHECK(!wa);                /* khung tự phát */
    txlock_set(&l, 100, false);
    CHECK(txlock_check(&l, 100, T, &to)); CHECK(!to);
    CHECK(txlock_check(&l, 103, T, &to)); CHECK(!to);           /* 3 tick: có thể mới 2.x ms -> còn khoá */
    CHECK(txlock_release(&l, &wa)); CHECK(wa);                  /* trả lời -> mở */
    CHECK(!txlock_check(&l, 103, T, &to)); CHECK(!to);
    CHECK(!txlock_release(&l, &wa)); CHECK(!wa);                /* khung thứ hai: tự phát */
    /* hết giờ: báo một lần */
    txlock_set(&l, 200, false);
    CHECK(!txlock_check(&l, 204, T, &to)); CHECK(to);
    CHECK(!txlock_check(&l, 205, T, &to)); CHECK(!to);
    CHECK(!txlock_release(&l, &wa)); CHECK(!wa);                /* trả lời muộn = tự phát */
}

static void test_lock_quiet(void)
{
    TxLock l = {0};
    bool to, wa;
    uint32_t T = txlock_ticks(3);
    txlock_set(&l, 50, true);
    CHECK(txlock_release(&l, &wa)); CHECK(!wa);                 /* khung trong khoảng yên lặng: được chờ, không mở */
    CHECK(txlock_check(&l, 53, T, &to)); CHECK(!to);
    CHECK(!txlock_check(&l, 54, T, &to)); CHECK(!to);           /* hết giờ yên lặng: không phải bất thường */
    CHECK(!txlock_release(&l, &wa));
    /* khoá trả lời ghi đè khoá yên lặng và ngược lại */
    txlock_set(&l, 60, true);
    txlock_set(&l, 61, false);
    CHECK(txlock_release(&l, &wa)); CHECK(wa);
}

static void test_lock_wrap(void)
{
    TxLock l = {0};
    bool to;
    uint32_t T = txlock_ticks(3);
    txlock_set(&l, 0xFFFFFFFEu, false);
    CHECK(txlock_check(&l, 0xFFFFFFFFu, T, &to));
    CHECK(txlock_check(&l, 0x00000001u, T, &to)); CHECK(!to);   /* 3 tick qua mốc 0 */
    CHECK(!txlock_check(&l, 0x00000002u, T, &to)); CHECK(to);   /* 4 tick */
    /* khoá rất cũ (không ai kiểm tra lâu) vẫn được coi là hết giờ */
    txlock_set(&l, 1000, false);
    CHECK(!txlock_check(&l, 1000u + 86400000u, T, &to)); CHECK(to);
}

static void test_plan(void)
{
    CHECK_EQ(pb_reads_per_cycle(10, 6, 20), 3);
    CHECK_EQ(pb_reads_per_cycle(20, 6, 20), 6);
    CHECK_EQ(pb_reads_per_cycle(100, 6, 20), 6);
    CHECK_EQ(pb_reads_per_cycle(15, 6, 20), 6);    /* 5 khớp/nhịp sẽ cho khoảng đọc 30 ms */
    CHECK_EQ(pb_reads_per_cycle(5, 6, 20), 2);
    CHECK_EQ(pb_reads_per_cycle(7, 6, 20), 3);
    CHECK_EQ(pb_reads_per_cycle(1, 6, 20), 1);
    CHECK_EQ(pb_reads_per_cycle(4, 6, 20), 2);     /* k = 5 -> ceil(6/5) */
    CHECK_EQ(pb_reads_per_cycle(0, 6, 20), 6);
    CHECK_EQ(pb_reads_per_cycle(10, 0, 20), 0);
    CHECK_EQ(pb_window_ms(10), 25); CHECK_EQ(pb_window_ms(20), 45); CHECK_EQ(pb_window_ms(100), 205);
    CHECK_EQ(pb_window_ms(1000), 255);             /* không tràn u8 */
    CHECK_EQ(pb_flags_every(10, 6, 120), 2);
    CHECK_EQ(pb_flags_every(20, 6, 120), 1);
    CHECK_EQ(pb_flags_every(100, 6, 120), 1);
    CHECK_EQ(pb_flags_every(0, 6, 120), 1);

    /* Mọi dt hợp lệ (10..100 ms): mỗi khớp có số đọc vị trí sau tối đa max(gap, dt) (xoay vòng đều) */
    const uint8_t addrs[6] = { 1, 2, 3, 4, 5, 6 };
    for (uint32_t dt = 1; dt <= 100; dt++) {
        uint8_t rp = 0, rf = 0, np = pb_reads_per_cycle(dt, 6, 20);
        uint16_t fe = pb_flags_every(dt, 6, 120);
        uint32_t last_pos[7] = {0}, last_flag[7] = {0}, max_gap = 0, max_fgap = 0;
        for (uint32_t cyc = 1; cyc <= 600; cyc++) {
            PbRead out[PB_MAX_READS];
            uint8_t k = pb_build(&rp, &rf, np, (cyc % fe) == 0, addrs, 6, out);
            CHECK(k <= 7);
            for (uint8_t i = 0; i < k; i++) {
                uint32_t t = cyc * dt, *lp = (out[i].code == 0x36) ? last_pos : last_flag;
                uint32_t *mg = (out[i].code == 0x36) ? &max_gap : &max_fgap;
                if (cyc > 20 && t - lp[out[i].addr] > *mg) *mg = t - lp[out[i].addr];
                lp[out[i].addr] = t;
            }
        }
        uint32_t want = (dt > 20) ? dt : 20;
        CHECK(max_gap <= want);
        CHECK(max_fgap <= ((dt * 6 > 120) ? dt * 6 : 120 + dt * 6));
    }
    /* biên: rr ngoài dải, n_pos > n, danh sách không tràn */
    uint8_t rp = 200, rf = 99;
    PbRead out[PB_MAX_READS];
    uint8_t k = pb_build(&rp, &rf, 50, true, addrs, 6, out);
    CHECK_EQ(k, 7);
    CHECK_EQ(out[0].addr, 1); CHECK_EQ(out[5].addr, 6); CHECK_EQ(out[6].code, 0x3C);
    CHECK_EQ(pb_build(&rp, &rf, 3, true, addrs, 0, out), 0);
}

int main(void)
{
    test_lock_reply(); test_lock_quiet(); test_lock_wrap(); test_plan();
    return test_done("test_can_sched");
}
