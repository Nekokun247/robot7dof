/* v0.29: bảng luật motion_gate.h trên MỌI tổ hợp trạng thái, và bộ phát hiện mất nguồn power_mark.h. */
#include "test_common.h"
#include "../App/Inc/motion_gate.h"
#include "../App/Inc/power_mark.h"

static void gate_all(void)
{
    static const uint8_t sets[] = { 0x3F, 0x3E, 0x1F, 0x2F, 0x04, 0x00 };
    for (int seq = 0; seq < 2; seq++) for (int park = 0; park < 2; park++) for (int tr = 0; tr < 2; tr++) for (int j7 = 0; j7 < 2; j7++)
    for (int ua = 0; ua < 2; ua++) for (int es = 0; es < 2; es++) for (int stp = 0; stp < 2; stp++)
    for (unsigned a = 0; a < 6; a++) for (unsigned d = 0; d < 6; d++) for (unsigned h = 0; h < 6; h++) {
        const MgIn in = { seq, park, tr, es, ua, stp, j7, sets[a], sets[d], sets[h] };
        for (int act = MG_A_TRAJ; act <= MG_A_SERVO_J7; act++)
            for (unsigned mask = 0; mask < 128; mask += (act == MG_A_MOVE) ? 1 : 127) {
                MgOut o = mg_check(&in, (MgAct)act, (uint8_t)mask);
                /* 0. v0.35: E-STOP đứng trên mọi luật, chỉ còn bật / nhả lực */
                if (es && act != MG_A_ENABLE) { CHECK_EQ(o.reason, MG_R_ESTOP); continue; }
                /* 0b. v0.35.1: chưa nhấn nút lần nào: không homing, không về 0, không quỹ đạo; jog và lệnh từng khớp như thường */
                if (ua && (act == MG_A_SEQ_HOME || act == MG_A_SEQ_PARK)) { CHECK_EQ(o.reason, MG_R_ESTOP); continue; }
                if (ua && act == MG_A_TRAJ) { CHECK(o.reason != MG_R_NONE); continue; }
                CHECK(o.reason != MG_R_ESTOP);
                /* 1. chuỗi homing / park đang giữ quyền: không ai khác được gì */
                if (seq) { CHECK_EQ(o.reason, MG_R_SEQ); continue; }
                CHECK(o.reason != MG_R_SEQ);
                bool ok = o.reason == MG_R_NONE;
                /* 1b. v0.34: đang hãm sau STOP: chỉ nhận homing / về 0 / bật tắt lực */
                bool pass = act == MG_A_SEQ_HOME || act == MG_A_SEQ_PARK || act == MG_A_ENABLE;
                CHECK_EQ(o.reason == MG_R_STOPPING, stp && !pass);
                if (stp && !pass) continue;
                /* 2. quỹ đạo: được KHI VÀ CHỈ KHI mọi điều kiện đủ */
                if (act == MG_A_TRAJ) CHECK_EQ(ok, sets[a] == 0x3F && sets[d] == 0x3F && sets[h] == 0x3F && j7);
                /* 3. từ chối vì khớp nào thì khớp đó phải thật sự thiếu điều kiện, và phải có tên khớp */
                if (o.reason == MG_R_OFFLINE)   CHECK_EQ(o.joints, 0x3F & ~sets[a]);
                if (o.reason == MG_R_DIR)       CHECK(o.joints && !(o.joints & sets[d]));
                if (o.reason == MG_R_NOT_HOMED) CHECK_EQ(o.joints, 0x3F & ~sets[h]);
                if (o.reason == MG_R_J7)        CHECK_EQ(o.joints, MG_J7);
                /* 4. MOVE: chạy nhanh chỉ khi mọi khớp bước trong mask đã homing và toạ độ tin được */
                if (act == MG_A_MOVE) {
                    unsigned m = mask & 0x3F;
                    CHECK_EQ(ok, (m & ~sets[d]) == 0);
                    if (ok) CHECK_EQ(o.slow, (m & ~(unsigned)(sets[h] & sets[a])) != 0);
                }
                /* 5. đang có quỹ đạo: không đổi toạ độ, không lệnh thô, không giành J7 */
                if (act == MG_A_SET_ZERO || act == MG_A_RAW || act == MG_A_SERVO_J7) CHECK_EQ(o.reason, tr ? MG_R_TRAJ : MG_R_NONE);
                if (act == MG_A_SEQ_PARK) CHECK_EQ(ok, sets[h] == 0x3F);
                if (act == MG_A_SEQ_HOME || act == MG_A_HOME_ONE || act == MG_A_ENABLE) CHECK(ok);
            }
        /* trạng thái báo cho PC phải khớp với bảng luật */
        MgState st = mg_state(&in);
        CHECK(st >= MG_S_NO_DRIVER && st <= MG_S_RUN);
        CHECK_EQ(st == MG_S_HOMING || st == MG_S_PARKING, seq);
        if (st == MG_S_READY && !stp && !es && !ua && sets[d] == 0x3F && j7) CHECK_EQ(mg_check(&in, MG_A_TRAJ, 0x7F).reason, MG_R_NONE);
        if (st == MG_S_UNHOMED || st == MG_S_NO_DRIVER) CHECK(mg_check(&in, MG_A_TRAJ, 0x7F).reason != MG_R_NONE);
    }
}

static void raw_class(void)
{
    static const uint8_t stop_read[] = { 0xFE, 0x9C, 0x0E, 0xF3, 0x36, 0x3A, 0x3B, 0x3C, 0x1A, 0x1F, 0x22, 0x42, 0x43, 0x4C, 0x50, 0x11 };
    for (unsigned i = 0; i < sizeof stop_read; i++) CHECK_EQ(mg_raw_class(stop_read[i]), 0);
    static const uint8_t mv[] = { 0xFD, 0xFB, 0xFC, 0xCD, 0xCB, 0xF1, 0xF5, 0xF6, 0xFF, 0xAA, 0xC5, 0xC6 };
    for (unsigned i = 0; i < sizeof mv; i++) CHECK_EQ(mg_raw_class(mv[i]), MG_RAW_MOTION);
    CHECK_EQ(mg_raw_class(0x9A), MG_RAW_MOTION | MG_RAW_COORD);
    CHECK_EQ(mg_raw_class(0x06), MG_RAW_MOTION | MG_RAW_COORD);
    CHECK_EQ(mg_raw_class(0x0A), MG_RAW_COORD);
    CHECK_EQ(mg_raw_class(0x08), MG_RAW_COORD);
    CHECK_EQ(mg_raw_class(0x48), MG_RAW_COORD);
}

static void power_mark(void)
{
    PwrMark m; pm_off(&m);
    CHECK_EQ(pm_on_flags(&m, 0x03), PM_EV_NONE);                       /* không theo dõi: cờ 0 không nghĩa là gì */
    CHECK(!pm_tick(&m, 99999));
    pm_start(&m, 1000);
    CHECK_EQ(pm_on_flags(&m, 0x03), PM_EV_NONE); CHECK_EQ(m.st, PM_WAIT);   /* đọc trước khi driver xử lý lệnh 50 */
    CHECK(!pm_tick(&m, 1000 + PM_RETRY_MS - 1)); CHECK(pm_tick(&m, 1000 + PM_RETRY_MS));
    CHECK_EQ(pm_on_flags(&m, 0x83), PM_EV_NONE); CHECK_EQ(m.st, PM_ARMED);
    CHECK_EQ(pm_on_flags(&m, 0x03), PM_EV_REREAD);                     /* một lần chưa đủ */
    CHECK_EQ(pm_on_flags(&m, 0x83), PM_EV_NONE);
    CHECK_EQ(pm_on_flags(&m, 0x03), PM_EV_REREAD); CHECK_EQ(pm_on_flags(&m, 0x01), PM_EV_LOST);
    CHECK_EQ(m.st, PM_OFF); CHECK_EQ(pm_on_flags(&m, 0x01), PM_EV_NONE);    /* chỉ báo một lần */
    pm_start(&m, 0xFFFFFF00u);                                         /* bộ đếm ms quay vòng */
    uint32_t t = 0xFFFFFF00u; unsigned sent = 1;
    for (int i = 0; i < 10000; i += 8) if (pm_tick(&m, t + (uint32_t)i)) sent++;
    CHECK_EQ(sent, PM_TRIES); CHECK_EQ(m.st, PM_UNSUP);
    CHECK_EQ(pm_on_flags(&m, 0x80), PM_EV_NONE); CHECK_EQ(m.st, PM_ARMED);  /* hoá ra có hỗ trợ */
    pm_start(&m, 0); pm_reject(&m); CHECK_EQ(m.st, PM_UNSUP);
    pm_start(&m, 0); (void)pm_on_flags(&m, 0x80); pm_reject(&m); CHECK_EQ(m.st, PM_ARMED);
}

int main(void) { gate_all(); raw_class(); power_mark(); return test_done("test_motion_gate"); }
