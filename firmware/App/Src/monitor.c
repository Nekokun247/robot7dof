/**
 * @file    monitor.c
 * @brief   v0.30: sai số bám + hộp đen (xem monitor.h). Chỉ đo và ghi.
 *
 *  Mon_Service chỉ được gọi từ MỘT task (PollTask). Vùng găng ở đây chỉ để chép dữ liệu, không tính toán bên trong.
 */
#include "monitor.h"
#include "motion.h"
#include "track.h"
#include "traj.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include <string.h>

_Static_assert(TRK_JOINTS == NUM_STEPPERS, "track.h và app_config.h khác số khớp");

/* ------------------------------ sai số bám ------------------------------ */
/* --- task traj ghi, PollTask đọc: luôn trong vùng găng --- */
static TrkPath     s_path;
static uint16_t    s_sess;                            /* +1 mỗi quỹ đạo */
static TickType_t  s_seen0[NUM_STEPPERS];             /* số đọc đang có lúc bắt đầu: đã cũ, không tính */
static int32_t     s_cmd_q[NUM_JOINTS];
static TickType_t  s_cmd_t;
static bool        s_cmd_valid;
/* --- chỉ PollTask --- */
enum { RUN_NONE, RUN_ACTIVE, RUN_TAIL };              /* TAIL: đã phát hết, còn theo dõi tới khi robot đứng yên */
static TrkAcc      s_acc;
static TrkView     s_view;
static uint16_t    s_acc_sess;
static uint8_t     s_run, s_dt, s_flags;              /* s_flags: RF_* của quỹ đạo đang theo dõi */
static TickType_t  s_tail_t0, s_seen[NUM_STEPPERS];

#define RF_MOVED     0x01u
#define RF_LAG_EDGE  0x02u
#define RF_STALL     0x04u
#define RF_SILENT    0x08u
typedef struct { uint16_t n; uint8_t end, dt, flags; TrkReport r; } Report;
static Report      s_rep;                             /* PollTask ghi, pcRx đọc: trong vùng găng */

static uint32_t ms_of(TickType_t t) { return (uint32_t)(t * portTICK_PERIOD_MS); }

static void finish_report(uint8_t end, TickType_t now)
{
    static Report w;                                  /* chỉ PollTask; static để không tốn stack */
    trk_report(&s_acc, ms_of(now), &w.r);
    w.n = (uint16_t)(s_rep.n + 1u);
    if (w.n == 0) w.n = 1;                            /* 0 = chưa có */
    w.end   = end;
    w.dt    = s_dt;
    w.flags = (uint8_t)(s_flags | (w.r.lag_ms != TRK_LAG_NONE ? RF_MOVED : 0u) | (w.r.lag_edge ? RF_LAG_EDGE : 0u));
    s_run = RUN_NONE;
    taskENTER_CRITICAL();
    s_rep = w;
    if (s_sess == s_acc_sess) s_cmd_valid = false;    /* chưa có quỹ đạo mới */
    taskEXIT_CRITICAL();
}

/* ------------------------------ hộp đen --------------------------------- */
static RecItem          s_rec[MON_REC_LEN];
static uint16_t         s_rec_hi, s_rec_n;            /* chỗ ghi kế tiếp, số bản ghi */
static volatile uint8_t s_rec_st, s_rec_why, s_rec_joints, s_rec_gen, s_rec_missed;
static TickType_t       s_rec_trig, s_rec_next;

/* Gọi trong vùng găng. Ghi lại từ đầu: khoảng thời gian bị đóng băng là lỗ hổng, không để dữ liệu hai bên lỗ hổng nằm chung */
static void rec_arm(void)
{
    if (s_rec_st == REC_ST_FROZEN) s_rec_n = 0;
    s_rec_st = REC_ST_RUN;
    s_rec_why = REC_NONE;
    s_rec_missed = 0;
}

void Mon_Trigger(RecReason why, uint8_t joints)
{
    taskENTER_CRITICAL();
    /* Đang giữ một sự cố: sự cố ĐẦU TIÊN là thứ cần xem, chỉ đếm các sự cố sau. Đang giữ một thao tác thường: sự cố được ưu tiên. */
    bool busy = s_rec_st != REC_ST_RUN;
    if (busy && (!REC_IS_FAULT(why) || REC_IS_FAULT(s_rec_why))) {
        if (REC_IS_FAULT(why) && s_rec_missed < 0xFFu) s_rec_missed++;
    } else {
        rec_arm();
        s_rec_why    = (uint8_t)why;
        s_rec_joints = joints;
        s_rec_trig   = xTaskGetTickCount();
        s_rec_gen++;
        s_rec_st     = (why == REC_MANUAL) ? REC_ST_FROZEN : REC_ST_POST;
    }
    taskEXIT_CRITICAL();
}

bool Mon_FaultPending(void) { return s_rec_st != REC_ST_RUN && REC_IS_FAULT(s_rec_why); }

static uint8_t sat8(uint32_t v) { return (uint8_t)(v > 255u ? 255u : v); }
static int16_t sat16(int32_t v) { return (int16_t)(v > 32767 ? 32767 : v < -32767 ? -32767 : v); }

static uint8_t stall_mask(void)
{
    uint8_t m = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (Zdt_State(g_joint_cfg[j].addr)->motor_flags & (ZDT_MF_STALL | ZDT_MF_STALL_PROT)) m |= (uint8_t)(1u << j);
    return m;
}

static void rec_sample(TickType_t now)                /* chỉ PollTask */
{
    RecItem r;
    TrajStatus ts;
    Traj_GetStatus(&ts);
    r.t_ms    = ms_of(now);
    r.point   = (uint16_t)ts.played;
    r.state   = (uint8_t)((Motion_TlmByte() & 0x0Fu) | (ts.state << 4));
    r.cmd_age = Mon_CmdAge();
    taskENTER_CRITICAL();
    for (uint8_t j = 0; j < NUM_JOINTS; j++) r.q_cmd[j] = s_cmd_valid ? sat16(s_cmd_q[j]) : (int16_t)REC_NO_CMD;
    taskEXIT_CRITICAL();
    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
        uint32_t age;
        r.q_meas[j] = sat16(Robot_JointSample(j, &age));
        r.age[j]    = sat8(age);
    }
    r.stall  = stall_mask();
    r.online = Robot_OnlineMask();
    r.grip   = sat8(Servo_GetPwm(SERVO_ID_GRIPPER) / 10u);
    taskENTER_CRITICAL();
    if (s_rec_st != REC_ST_FROZEN) {                  /* có thể vừa bị đóng băng (REC_MANUAL) */
        s_rec[s_rec_hi] = r;
        s_rec_hi = (uint16_t)((s_rec_hi + 1u) % MON_REC_LEN);
        if (s_rec_n < MON_REC_LEN) s_rec_n++;
    }
    taskEXIT_CRITICAL();
}

static void rec_service(TickType_t now)
{
    if (s_rec_st == REC_ST_FROZEN) { s_rec_next = now; return; }
    if ((int32_t)(now - s_rec_next) >= 0) {
        s_rec_next += pdMS_TO_TICKS(MON_REC_MS);
        if ((int32_t)(now - s_rec_next) >= 0) s_rec_next = now + pdMS_TO_TICKS(MON_REC_MS);   /* bị trễ: không ghi dồn */
        rec_sample(now);
    }
    taskENTER_CRITICAL();
    if (s_rec_st == REC_ST_POST && (TickType_t)(now - s_rec_trig) < 0x80000000u &&
        (TickType_t)(now - s_rec_trig) >= pdMS_TO_TICKS(MON_POST_MS)) s_rec_st = REC_ST_FROZEN;
    taskEXIT_CRITICAL();
}

/* ------------------------------ task traj ------------------------------- */
void Mon_TrajBegin(uint16_t dt_ms)
{
    int32_t    q0[NUM_STEPPERS];
    TickType_t seen[NUM_STEPPERS];
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        int32_t raw;
        (void)Zdt_PosSnapshot(g_joint_cfg[j].addr, &raw, &seen[j]);
        q0[j] = Robot_MotorReadToJoint(j, raw);
    }
    TickType_t now = xTaskGetTickCount();
    taskENTER_CRITICAL();
    trk_path_begin(&s_path, ms_of(now), dt_ms, q0);
    memcpy(s_seen0, seen, sizeof s_seen0);
    s_cmd_valid = false;
    s_sess++;
    if (s_rec_st != REC_ST_RUN && !REC_IS_FAULT(s_rec_why)) rec_arm();
    taskEXIT_CRITICAL();
}

void Mon_TrajPoint(TickType_t now, const int32_t q[NUM_JOINTS])
{
    taskENTER_CRITICAL();
    trk_point(&s_path, ms_of(now), q);
    memcpy(s_cmd_q, q, sizeof s_cmd_q);
    s_cmd_t = now;
    s_cmd_valid = true;
    taskEXIT_CRITICAL();
}

uint8_t Mon_CmdAge(void)
{
    taskENTER_CRITICAL();
    uint32_t a = s_cmd_valid ? ms_of(xTaskGetTickCount() - s_cmd_t) : 255u;
    taskEXIT_CRITICAL();
    return sat8(a);
}

/* ------------------------------ PollTask -------------------------------- */
static void track_service(TickType_t now)
{
    taskENTER_CRITICAL();
    uint16_t sess = s_sess;
    taskEXIT_CRITICAL();
    if (sess != s_acc_sess) {                         /* quỹ đạo mới. Quỹ đạo trước còn trong đoạn đuôi thì chốt luôn */
        if (s_run != RUN_NONE) finish_report(s_run == RUN_TAIL ? TRAJ_DONE : TRAJ_ABORTED, now);
        taskENTER_CRITICAL();
        trk_acc_begin(&s_acc, &s_path);
        memcpy(s_seen, s_seen0, sizeof s_seen);
        s_acc_sess = s_sess;
        s_dt = (uint8_t)s_path.dt;
        taskEXIT_CRITICAL();
        s_flags = 0;
        s_run = RUN_ACTIVE;
    }
    if (s_run == RUN_NONE) return;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        int32_t raw; TickType_t t;
        if (!Zdt_PosSnapshot(g_joint_cfg[j].addr, &raw, &t)) continue;
        bool fresh = (t != s_seen[j]);
        if (!fresh && !s_acc.pend[j].valid) continue;
        taskENTER_CRITICAL();
        bool same = (s_sess == s_acc_sess);
        if (same) trk_view(&s_path, &s_acc, j, &s_view);
        taskEXIT_CRITICAL();
        if (!same) return;                            /* quỹ đạo mới vừa bắt đầu: xử lý ở vòng sau */
        if (fresh) { s_seen[j] = t; trk_meas(&s_acc, &s_view, j, ms_of(t), Robot_MotorReadToJoint(j, raw)); }
        else       trk_flush(&s_acc, &s_view, j, false);
    }

    /* Hai dấu hiệu bất thường: ghi lại, mỗi loại một lần cho một quỹ đạo. KHÔNG dừng robot (v0.31). */
    if (s_run == RUN_ACTIVE) {
        uint8_t silent = 0, stall = stall_mask();
        for (uint8_t j = 0; j < NUM_STEPPERS; j++)
            if (Zdt_PosAgeMs(g_joint_cfg[j].addr) > MOTION_POS_FRESH_MS) silent |= (uint8_t)(1u << j);
        if (stall && !(s_flags & RF_STALL))   { s_flags |= RF_STALL;  Mon_Trigger(REC_STALL, stall); }
        if (silent && !(s_flags & RF_SILENT)) { s_flags |= RF_SILENT; Mon_Trigger(REC_SILENT, silent); }
    }

    TrajStatus ts;
    Traj_GetStatus(&ts);
    if (s_run == RUN_ACTIVE) {
        if (ts.state == TRAJ_FILL || ts.state == TRAJ_RUN || ts.state == TRAJ_STARVED) return;
        if (ts.state == TRAJ_DONE) { trk_close(&s_acc, ms_of(now)); s_run = RUN_TAIL; s_tail_t0 = now; }
        else finish_report(TRAJ_ABORTED, now);        /* bị dừng giữa chừng: sau lệnh dừng không còn đường để so */
    } else if ((TickType_t)(now - s_tail_t0) >= pdMS_TO_TICKS(MON_TAIL_MS)) {
        finish_report(TRAJ_DONE, now);
    }
}

void Mon_Service(void)
{
    TickType_t now = xTaskGetTickCount();
    track_service(now);
    rec_service(now);
}

/* ------------------------------ báo cho PC ------------------------------ */
static uint8_t *p16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *p32(uint8_t *p, uint32_t v) { p = p16(p, (uint16_t)v); return p16(p, (uint16_t)(v >> 16)); }

/* MON_REPORT_LEN byte, little-endian (PC: pc_tool.parse_traj_report):
 *  u8 layout = 1 | u16 số thứ tự báo cáo | u8 kết thúc (TRAJ_DONE / TRAJ_ABORTED) | u8 dt_ms | u32 thời gian (ms)
 *  u8 tau chung (ms, 255 = chuyển động quá nhỏ) | u8 cờ: bit0 có chuyển động, bit1 tau chạm mép, bit2 có báo kẹt, bit3 có khớp im lặng
 *  6 x { u16 số mẫu | u16 sai số thô max | u16 lệch đường max | u16 lệch đường rms | i16 sai số cuối | u8 tau riêng (ms)
 *        u8 khoảng đọc dài nhất (ms) | u16 điểm lúc lệch max }                                        (góc: 0.01° khớp) */
bool Mon_BuildReport(uint8_t *out)
{
    Report w;
    taskENTER_CRITICAL();
    w = s_rep;
    taskEXIT_CRITICAL();
    if (w.n == 0) return false;
    uint8_t *p = out;
    *p++ = 1; p = p16(p, w.n); *p++ = w.end; *p++ = w.dt; p = p32(p, w.r.dur_ms); *p++ = w.r.lag_ms; *p++ = w.flags;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        const TrkJointRep *q = &w.r.j[j];
        p = p16(p, q->n); p = p16(p, q->max_raw); p = p16(p, q->max_comp); p = p16(p, q->rms_comp);
        p = p16(p, (uint16_t)q->final_err); *p++ = q->lag_ms; *p++ = q->gap_ms; p = p16(p, q->idx);
    }
    return true;
}

/* MON_INFO_LEN byte: u8 layout = 1 | u8 trạng thái REC_ST_* | u8 lý do | u8 khớp | u32 lúc xảy ra (ms) | u32 bây giờ (ms)
 *  u16 số bản ghi | u8 độ dài bản ghi | u8 chu kỳ ghi (ms) | u8 lần đóng băng | u8 số sự cố sau đó chưa ghi được */
void Mon_RecInfo(uint8_t *out)
{
    taskENTER_CRITICAL();
    uint8_t *p = out;
    *p++ = 1; *p++ = s_rec_st; *p++ = s_rec_st == REC_ST_RUN ? (uint8_t)REC_NONE : s_rec_why; *p++ = s_rec_joints;
    p = p32(p, ms_of(s_rec_trig)); p = p32(p, ms_of(xTaskGetTickCount()));
    p = p16(p, s_rec_n); *p++ = REC_ITEM_LEN; *p++ = MON_REC_MS; *p++ = s_rec_gen; *p++ = s_rec_missed;
    taskEXIT_CRITICAL();
}

uint8_t Mon_RecRead(uint16_t from, uint8_t max_items, uint8_t *out, uint8_t *gen)
{
    uint8_t k = 0;
    taskENTER_CRITICAL();
    *gen = s_rec_gen;
    if (s_rec_st == REC_ST_FROZEN)
        for (; k < max_items && (uint32_t)from + k < s_rec_n; k++) {
            uint32_t i = ((uint32_t)s_rec_hi + MON_REC_LEN - s_rec_n + from + k) % MON_REC_LEN;     /* 0 = cũ nhất */
            memcpy(out + (size_t)k * REC_ITEM_LEN, &s_rec[i], REC_ITEM_LEN);
        }
    taskEXIT_CRITICAL();
    return k;
}

void Mon_RecClear(void)
{
    taskENTER_CRITICAL();
    rec_arm();
    taskEXIT_CRITICAL();
}
