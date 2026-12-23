/**
 * @file    traj.c
 * @brief   Bộ đệm quỹ đạo + task phát lại đúng nhịp (xem traj.h).
 *
 *  Một nhà sản xuất (task pcRx: Traj_Push) - một người tiêu thụ (task traj).
 *  s_head chỉ do pcRx tăng, s_tail chỉ do traj tăng; cả hai là bộ đếm tăng dần
 *  (vị trí trong mảng = đếm % TRAJ_BUF_LEN). Huỷ (Traj_Abort) có thể đến từ task khác:
 *  chỉ đổi trạng thái + tăng s_gen trong vùng găng, task traj tự dừng ở nhịp kế tiếp.
 *  Việc gửi lệnh CAN của một điểm nằm trong mutex của lớp robot (Robot_TrajSendPoint),
 *  còn Robot_Stop gọi Traj_Abort khi đang giữ chính mutex đó -> không thể có lệnh FB
 *  nào lọt ra sau lệnh dừng.
 */
#include "traj.h"
#include "main.h"          /* CMSIS: __DMB */
#include "FreeRTOS.h"
#include "task.h"
#include "app_main.h"
#include "motion.h"
#include "monitor.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "pc_link.h"       /* v0.21: PcLink_LastRxTick cho watchdog liên lạc */
#include "app_time.h"      /* v0.24: đo nhịp thật */
#include "traj_shape.h"    /* v0.31: làm mượt + gửi đích trước */
#include <string.h>

#define TASK_PRIO_TRAJ  (tskIDLE_PRIORITY + 4)

typedef struct {
    int32_t  q[NUM_JOINTS];
    uint16_t grip;
} TrajPt;

static TrajPt            s_buf[TRAJ_BUF_LEN];
static volatile uint32_t s_head, s_tail;          /* bộ đếm tăng dần */
static volatile uint8_t  s_state = TRAJ_IDLE;
static volatile bool     s_end;
static volatile uint32_t s_gen;                    /* đổi mỗi lần BEGIN / ABORT */
static uint16_t          s_dt_ms = 20, s_gain = TRAJ_VEL_GAIN_X100;
static uint8_t           s_mode = TRAJ_MODE_DEFAULT, s_look = TRAJ_LOOKAHEAD_DEFAULT, s_fb = TRAJ_FB_PCT_DEFAULT;
static uint8_t           s_prefill = 4;
static volatile uint32_t s_next_index, s_played, s_underruns, s_late;
static int32_t           s_last_q[NUM_JOINTS];     /* điểm nhận gần nhất (để kiểm tra tốc độ) */
static bool              s_have_last;
static TaskHandle_t      s_task;
/* v0.21: an toàn trực tuyến (SAFETY_CFG). Ghi từ pcRx (16/8 bit, nguyên tử trên Cortex-M4), đọc ở task traj. */
static volatile uint16_t s_wd_ms;
static volatile uint8_t  s_vlim_pct = 100, s_safe_flags;
static volatile uint32_t s_halts, s_sls_ticks;
static volatile uint8_t  s_halt_reason;
static int32_t           s_sent_q[NUM_JOINTS];     /* điểm đã gửi gần nhất (SLS) */
static bool              s_have_sent;

/* v0.23 TRAJ_SCALE: hệ số thời gian r (Q16, 0..1) — mỗi nhịp chỉ số nguồn tăng r, điểm ra nội suy giữa điểm vừa lấy
 * (s_cur) và điểm kế tiếp trong bộ đệm. r tiến về s_rate_target tối đa s_rate_step mỗi nhịp (giới hạn gia tốc dọc đường).
 * r = 1: y hệt v0.22 (mỗi nhịp lấy và phát đúng 1 điểm). r = 0: đứng yên TRÊN đường, bộ đệm giữ nguyên. */
#define RATE_ONE  65536u
static volatile uint32_t s_rate_target = RATE_ONE, s_rate_step = RATE_ONE;     /* pcRx ghi, traj đọc */
static volatile uint32_t s_rate = RATE_ONE;                                     /* chỉ task traj ghi */
static uint32_t          s_frac;                                                /* Q16, chỉ task traj */
static TrajPt            s_cur;
static bool              s_have_cur;
/* v0.31: làm mượt + gửi đích trước (chỉ chế độ 3; tắt sau mỗi BEGIN, PC bật bằng TRAJ_BEGIN 10 byte). Chỉ task traj dùng s_hist, s_tgt. */
static volatile uint8_t  s_smooth, s_lead_pct;
static int32_t           s_hist[SHAPE_H_MAX][NUM_STEPPERS];                     /* các điểm đã lấy ra TRƯỚC s_cur, mới nhất ở [0] */
static uint8_t           s_hist_n;
static int32_t           s_hist7[SHAPE_H_MAX];                                  /* v0.31.1: như s_hist, cho J7 */
static int32_t           s_tgt[NUM_STEPPERS];                                   /* đích đã gửi gần nhất (0.001°) */
static bool              s_have_tgt;
static volatile bool     s_cut;                                                 /* phiên bị cắt giữa chừng: không kéo về điểm cuối */
static inline bool r_is_zero(void) { return s_rate == 0u && s_rate_target == 0u; }

/* v0.24: thống kê nhịp (chỉ task traj ghi; đọc/xoá trong vùng găng) */
static CycleStats        s_cs;

void Traj_GetCycleStats(CycleStats *o)
{
    taskENTER_CRITICAL();
    *o = s_cs;
    taskEXIT_CRITICAL();
}

void Traj_ClearCycleStats(void)
{
    taskENTER_CRITICAL();
    cs_reset(&s_cs);
    taskEXIT_CRITICAL();
}

/* ------------------------------ tiện ích -------------------------------- */
static int32_t rd32le(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

static int32_t iabs(int32_t v) { return v < 0 ? -v : v; }

/* Quãng đường tối đa cho phép giữa 2 điểm liên tiếp (0.01°): vmax x dt x hệ số kiểm tra */
static int32_t max_step_cdeg(uint8_t j)
{
    uint32_t vmax = (j < NUM_STEPPERS) ? g_joint_cfg[j].vmax_x10dps : g_j7_cfg.vmax_x10dps;
    /* v[0.1°/s] x dt[ms] / 100 = 0.01° */
    uint32_t step = vmax * s_dt_ms / 100u;
    return (int32_t)(step * TRAJ_VEL_CHECK_X100 / 100u) + 2;
}

static void wake_task(void) { if (s_task) xTaskNotifyGive(s_task); }

/* ------------------------------ API ------------------------------------- */
RbStatus Traj_Begin(uint16_t dt_ms, uint8_t prefill, uint16_t vel_gain_x100,
                    uint8_t mode, uint8_t look, uint8_t fb_pct)
{
    if (mode > 3 || look > TRAJ_LOOKAHEAD_MAX || fb_pct > 100) return RB_ERR_PARAM;
    if (look == 0 && dt_ms > 0) {                             /* tự tính: nhìn trước ~TRAJ_LOOK_MS */
        uint32_t n = (TRAJ_LOOK_MS + dt_ms - 1) / dt_ms + 1;
        look = (uint8_t)((n > TRAJ_LOOKAHEAD_MAX) ? TRAJ_LOOKAHEAD_MAX : n);
    }
    if (dt_ms < TRAJ_DT_MIN_MS || dt_ms > TRAJ_DT_MAX_MS) return RB_ERR_PARAM;
    if (prefill == 0 || prefill > TRAJ_BUF_LEN / 2) return RB_ERR_PARAM;
    if (vel_gain_x100 == 0) vel_gain_x100 = TRAJ_VEL_GAIN_X100;
    if (vel_gain_x100 < 100 || vel_gain_x100 > 200) return RB_ERR_PARAM;

    /* v0.29: mọi điều kiện của robot (homing, driver, chiều, J7) nằm ở motion_gate.h. Giữ khoá tới khi phiên đã mở. */
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_TRAJ, 0x7F, NULL);
    if (st == RB_OK && !Robot_PrepareTraj(mode)) st = RB_ERR_PARAM;   /* chế độ 3 mà chưa STREAM_SETUP */
    if (st != RB_OK) { Robot_Unlock(); return st; }

    taskENTER_CRITICAL();
    s_gen++;
    s_head = s_tail = 0;
    s_end = false;
    s_dt_ms = dt_ms;
    s_prefill = prefill;
    s_gain = vel_gain_x100;
    s_mode = mode;
    s_look = look;
    s_fb   = fb_pct;
    s_next_index = 0;
    s_played = 0;
    s_have_last = false;
    s_have_sent = false;
    s_wd_ms = 0;                           /* v0.21: mỗi quỹ đạo mới bắt đầu với an toàn trực tuyến TẮT */
    s_vlim_pct = 100;
    s_safe_flags = 0;
    s_rate_target = RATE_ONE;              /* v0.23: mỗi quỹ đạo mới bắt đầu ở tốc độ đầy đủ */
    s_rate_step = RATE_ONE;
    s_smooth = 0;                          /* v0.31 */
    s_lead_pct = 0;
    s_cut = false;
    s_state = TRAJ_FILL;
    taskEXIT_CRITICAL();
    Robot_Unlock();
    wake_task();
    return RB_OK;
}

/* v0.31: gọi ngay sau Traj_Begin, cùng task pcRx với Traj_Push nên chưa có điểm nào được phát. */
RbStatus Traj_SetShape(uint8_t smooth, uint8_t lead_pct)
{
    if (smooth > SHAPE_H_MAX || lead_pct > TRAJ_LEAD_MAX_PCT || (lead_pct && !smooth)) return RB_ERR_PARAM;
    if ((smooth || lead_pct) && s_mode != 3) return RB_ERR_PARAM;
    if (s_state != TRAJ_FILL) return RB_ERR_PARAM;
    s_lead_pct = lead_pct;
    s_smooth = smooth;
    return RB_OK;
}

#define TRAJ_PUSH_MAX   ((PC_MAX_PAYLOAD - 4) / TRAJ_PT_WIRE_BYTES)      /* 3 điểm mỗi khung */
RbStatus Traj_Push(uint32_t first_index, const uint8_t *wire, uint8_t n)
{
    uint8_t st = s_state;
    if (st != TRAJ_FILL && st != TRAJ_RUN && st != TRAJ_STARVED) return RB_ERR_PARAM;
    if (s_end) return RB_ERR_PARAM;
    if (first_index > s_next_index) return RB_ERR_PARAM;          /* thiếu điểm: PC gửi lại từ next */

    uint32_t skip = s_next_index - first_index;                   /* điểm trùng (PC gửi lại) */
    if (skip >= n) { wake_task(); return RB_OK; }
    if (n > TRAJ_PUSH_MAX) return RB_ERR_LEN;

    /* v0.32: kiểm HẾT các điểm mới của gói rồi mới nhận. Trước đây điểm đứng trước điểm hỏng vẫn vào bộ đệm và được phát, nên
     * câu trả lời "bị từ chối" không đúng với việc robot làm. Bộ đệm sắp đầy thì vẫn nhận được bao nhiêu hay bấy nhiêu. */
    TrajPt  pts[TRAJ_PUSH_MAX];
    int32_t last[NUM_JOINTS];
    bool    have_last = s_have_last;
    memcpy(last, s_last_q, sizeof last);
    for (uint32_t i = skip; i < n; i++) {
        TrajPt pt;
        const uint8_t *p = &wire[i * TRAJ_PT_WIRE_BYTES];
        for (uint8_t j = 0; j < NUM_JOINTS; j++) pt.q[j] = rd32le(&p[4 * j]);
        pt.grip = (uint16_t)(p[NUM_JOINTS * 4] | (p[NUM_JOINTS * 4 + 1] << 8));

        /* kiểm tra: giới hạn khớp, nhảy cóc so với điểm trước (hoặc vị trí hiện tại ở điểm đầu) */
        bool bad = false;
        for (uint8_t j = 0; j < NUM_JOINTS && !bad; j++) {
            if (!Robot_InLimit(j, pt.q[j])) { bad = true; break; }
            if (have_last) {
                if (iabs(pt.q[j] - last[j]) > max_step_cdeg(j)) bad = true;
            } else {
                int32_t tol = (j < NUM_STEPPERS) ? TRAJ_START_TOL_CDEG : TRAJ_START_TOL_J7_CDEG;
                if (iabs(pt.q[j] - Robot_JointCdeg(j)) > tol) bad = true;
            }
        }
        if (pt.grip != 0 && (pt.grip < GRIPPER_MIN_US || pt.grip > GRIPPER_MAX_US)) bad = true;
        if (bad) return RB_ERR_LIMIT;
        pts[i] = pt;
        memcpy(last, pt.q, sizeof last);
        have_last = true;
    }

    RbStatus res = RB_OK;
    for (uint32_t i = skip; i < n; i++) {
        if (s_head - s_tail >= TRAJ_BUF_LEN) { res = (i == skip) ? RB_ERR_BUSY : RB_OK; break; }
        s_buf[s_head % TRAJ_BUF_LEN] = pts[i];
        memcpy(s_last_q, pts[i].q, sizeof s_last_q);
        s_have_last = true;
        __DMB();                                 /* dữ liệu điểm ghi xong trước khi công bố */
        s_head++;
        s_next_index++;
    }
    wake_task();
    return res;
}

RbStatus Traj_End(void)
{
    uint8_t st = s_state;
    if (st == TRAJ_DONE) return RB_OK;            /* TRAJ_END gửi lại (trả lời lần trước bị mất) */
    if (st != TRAJ_FILL && st != TRAJ_RUN && st != TRAJ_STARVED) return RB_ERR_PARAM;
    s_end = true;
    wake_task();
    return RB_OK;
}

void Traj_Abort(void)
{
    taskENTER_CRITICAL();
    if (s_state == TRAJ_FILL || s_state == TRAJ_RUN || s_state == TRAJ_STARVED) s_state = TRAJ_ABORTED;
    s_gen++;
    taskEXIT_CRITICAL();
    wake_task();
}

RbStatus Traj_SetSafety(uint16_t wd_ms, uint8_t vlim_pct, uint8_t flags)
{
    if (!Traj_Active()) return RB_ERR_PARAM;
    if (wd_ms != 0 && (wd_ms < TRAJ_WD_MIN_MS || wd_ms > TRAJ_WD_MAX_MS)) return RB_ERR_PARAM;
    if (vlim_pct < TRAJ_VLIM_MIN_PCT || vlim_pct > 100) return RB_ERR_PARAM;
    taskENTER_CRITICAL();
    s_wd_ms = wd_ms;
    s_vlim_pct = vlim_pct;
    s_safe_flags = flags;
    taskEXIT_CRITICAL();
    return RB_OK;
}

/* v0.22 TRAJ_TRIM: gọi từ task pcRx (cùng task với Traj_Push - người duy nhất ghi s_head), nên lùi s_head ở đây không
 * tranh chấp với nhà sản xuất. Task traj chỉ lấy điểm trong vùng găng (pop) nên không lấy được điểm đã bỏ. window() /
 * j7_ahead() đọc trước không khoá: trong tối đa 1 nhịp có thể còn nhìn thấy điểm vừa bỏ - dữ liệu vẫn hợp lệ (chưa bị
 * ghi đè vì chỉ pcRx ghi, và nó đang ở đây), chỉ làm cửa sổ tốc độ của nhịp đó rộng hơn một chút. */
RbStatus Traj_Trim(uint16_t keep, uint8_t flags, TrajTrim *o)
{
    RbStatus st = RB_OK;
    taskENTER_CRITICAL();
    if (!Traj_Active()) {
        st = RB_ERR_PARAM;
    } else {
        uint32_t avail = s_head - s_tail;
        uint32_t k = (keep < avail) ? keep : avail;
        uint32_t drop = avail - k;
        s_head -= drop;
        s_next_index -= drop;
        if (k >= 1) {
            memcpy(s_last_q, s_buf[(s_head - 1) % TRAJ_BUF_LEN].q, sizeof s_last_q);
            s_have_last = true;
        } else if (s_have_sent) {
            memcpy(s_last_q, s_sent_q, sizeof s_last_q);
            s_have_last = true;
        } else {
            s_have_last = false;                 /* chưa phát điểm nào: điểm kế tiếp so với vị trí hiện tại */
        }
        memcpy(o->q_last, s_last_q, sizeof o->q_last);
        if (k >= 2)                       memcpy(o->q_prev, s_buf[(s_head - 2) % TRAJ_BUF_LEN].q, sizeof o->q_prev);
        else if (k == 1 && s_have_sent)   memcpy(o->q_prev, s_sent_q, sizeof o->q_prev);
        else                              memcpy(o->q_prev, s_last_q, sizeof o->q_prev);
        s_end = (flags & TRAJ_TRIM_END) != 0;
        s_cut = s_end && (s_cut || drop > 0u);       /* v0.31: cắt giữa đường, robot dừng ở quãng hãm tự nhiên */
        o->kept = (uint16_t)k;
    }
    o->state = s_state;
    o->next_index = s_next_index;
    o->played = s_played;
    taskEXIT_CRITICAL();
    if (st == RB_OK) wake_task();
    return st;
}

/* v0.23 TRAJ_SCALE: đặt đích hệ số thời gian (‰) và thời gian dốc cho cả quãng 0 <-> 1000 ‰ (0 = tức thì). Gọi từ pcRx. */
RbStatus Traj_SetScale(uint16_t permille, uint16_t ramp_ms, TrajScaleInfo *o)
{
    RbStatus st = RB_OK;
    if (permille > 1000 || ramp_ms > TRAJ_SCALE_RAMP_MAX_MS) st = RB_ERR_PARAM;
    else if (!Traj_Active()) st = RB_ERR_PARAM;
    else {
        uint32_t dt = s_dt_ms ? s_dt_ms : 20u;
        uint32_t step = (ramp_ms == 0) ? RATE_ONE : (uint32_t)(((uint64_t)RATE_ONE * dt) / ramp_ms);
        if (step < 1u) step = 1u;
        taskENTER_CRITICAL();
        s_rate_step = step;
        s_rate_target = (uint32_t)(((uint64_t)RATE_ONE * permille + 500u) / 1000u);
        taskEXIT_CRITICAL();
    }
    Traj_GetScale(o);
    return st;
}

void Traj_GetScale(TrajScaleInfo *o)
{
    o->state = s_state;
    o->rate_permille = (uint16_t)(((uint64_t)s_rate * 1000u + RATE_ONE / 2u) / RATE_ONE);
    o->target_permille = (uint16_t)(((uint64_t)s_rate_target * 1000u + RATE_ONE / 2u) / RATE_ONE);
    o->played = s_played;
    o->fill = (uint8_t)(s_head - s_tail);
}

void Traj_GetSafety(TrajSafety *o)
{
    o->wd_ms = s_wd_ms;
    o->vlim_pct = s_vlim_pct;
    o->flags = s_safe_flags;
    o->halts = s_halts;
    o->last_reason = s_halt_reason;
    o->sls_ticks = s_sls_ticks;
}

/* Dừng có điều khiển từ chính task traj: bỏ mọi điểm đang chờ (s_tail do task này giữ) và coi như END. Đích của
 * driver vẫn là điểm vừa phát -> driver tự giảm tốc theo gia tốc F1 (chế độ 3) / FB về điểm cuối (chế độ 1, 2). */
static void halt_from_task(uint32_t gen, uint8_t reason)
{
    taskENTER_CRITICAL();
    if (s_gen == gen) {
        s_tail = s_head;
        s_end = true;
        s_cut = true;
        s_halts++;
        s_halt_reason = reason;
    }
    taskEXIT_CRITICAL();
    if (reason == TRAJ_HALT_LINK_LOST) Mon_Trigger(REC_LINK_LOST, 0);           /* v0.30 */
}

/* SLS: kéo điểm về trong giới hạn vlim% x vmax x dt so với điểm đã gửi trước (chỉ khi phiên trực tuyến / vlim < 100) */
static void sls_clamp(TrajPt *pt)
{
    uint8_t vl = s_vlim_pct;
    if (!s_have_sent || (vl >= 100 && !(s_safe_flags & TRAJ_SAFE_ONLINE))) return;
    bool hit = false;
    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
        uint32_t vmax = (j < NUM_STEPPERS) ? g_joint_cfg[j].vmax_x10dps : g_j7_cfg.vmax_x10dps;
        int32_t lim = (int32_t)(vmax * s_dt_ms / 100u * vl / 100u) + 1;       /* 0.01° */
        int32_t d = pt->q[j] - s_sent_q[j];
        if (d > lim)       { pt->q[j] = s_sent_q[j] + lim; hit = true; }
        else if (d < -lim) { pt->q[j] = s_sent_q[j] - lim; hit = true; }
    }
    if (hit) s_sls_ticks++;
}

bool Traj_Active(void)
{
    uint8_t st = s_state;
    return st == TRAJ_FILL || st == TRAJ_RUN || st == TRAJ_STARVED;
}

void Traj_GetStatus(TrajStatus *s)
{
    s->state      = s_state;
    s->fill       = (uint8_t)(s_head - s_tail);
    s->capacity   = TRAJ_BUF_LEN;
    s->dt_ms      = s_dt_ms;
    s->next_index = s_next_index;
    s->played     = s_played;
    s->underruns  = s_underruns;
    s->late_ticks = s_late;
    s->mode       = s_mode;
    s->look       = s_look;
    s->fb_pct     = s_fb;
}

/* ------------------------------ task phát lại ---------------------------- */
static bool pop(uint32_t gen, TrajPt *out)
{
    bool got = false;
    taskENTER_CRITICAL();
    if (s_gen == gen && s_head != s_tail) {
        *out = s_buf[s_tail % TRAJ_BUF_LEN];
        s_tail++;
        got = true;
    }
    taskEXIT_CRITICAL();
    return got;
}

/* Điểm kế tiếp trong bộ đệm (không lấy ra) */
static bool peek(uint32_t gen, TrajPt *out)
{
    bool got = false;
    taskENTER_CRITICAL();
    if (s_gen == gen && s_head != s_tail) {
        *out = s_buf[s_tail % TRAJ_BUF_LEN];
        got = true;
    }
    taskEXIT_CRITICAL();
    return got;
}

/* Cửa sổ nhìn trước: min/max từng khớp bước của pt và (look - 1) điểm kế tiếp đang chờ trong bộ đệm.
 * Chỉ đọc (không lấy ra); s_head chỉ tăng nên các ô đọc được không bị ghi đè trong lúc đọc. */
static void window(uint32_t gen, const TrajPt *pt, int32_t wmin[NUM_STEPPERS], int32_t wmax[NUM_STEPPERS])
{
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) wmin[j] = wmax[j] = pt->q[j];
    taskENTER_CRITICAL();
    if (s_gen == gen) {
        uint32_t avail = s_head - s_tail;
        uint32_t n = (s_look > 1) ? (uint32_t)(s_look - 1) : 0;
        if (n > avail) n = avail;
        for (uint32_t k = 0; k < n; k++) {
            const TrajPt *p = &s_buf[(s_tail + k) % TRAJ_BUF_LEN];
            for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
                if (p->q[j] < wmin[j]) wmin[j] = p->q[j];
                if (p->q[j] > wmax[j]) wmax[j] = p->q[j];
            }
        }
    }
    taskEXIT_CRITICAL();
}

/* J7 (v0.19, "bám đuổi"): đích = điểm ở trước LEAD (hoặc điểm cuối đang có trong bộ đệm),
 * T tỉ lệ theo số điểm thực có; lệnh gửi mỗi PERIOD (xem SERVO_STREAM_* trong app_config.h). */
static void j7_ahead(uint32_t gen, const TrajPt *pt)
{
    const ServoCfg *c = Servo_GetCfg();
    uint32_t dt = s_dt_ms ? s_dt_ms : 20u;
    uint32_t period = (c->period_ms + dt / 2u) / dt;
    if (period < 1) period = 1;
    if (period > 50) period = 50;
    uint32_t lead = (c->lead_ms + dt / 2u) / dt;
    if (lead < period) lead = period;
    if (lead > TRAJ_BUF_LEN - 1) lead = TRAJ_BUF_LEN - 1;
    uint32_t tms = c->t_ms ? c->t_ms : c->lead_ms;
    int32_t  v = pt->q[J7_INDEX];
    uint32_t k = 0;
    bool scaled = (s_rate < RATE_ONE) || (s_rate_target < RATE_ONE);   /* v0.23: đang chậm / dừng -> J7 không đi trước */
    taskENTER_CRITICAL();
    if (s_gen == gen && !scaled) {
        uint32_t avail = s_head - s_tail;
        k = (lead < avail) ? lead : avail;
        if (k) v = s_buf[(s_tail + k - 1) % TRAJ_BUF_LEN].q[J7_INDEX];
        /* v0.31.1: bộ đệm ngắn hơn LEAD mà quỹ đạo CHƯA hết (trực tuyến: ~70 ms so với 200 ms). Trước đây đích và T bị rút ngắn
         * theo: J7 chạy tới rồi đứng chờ lệnh sau, 10 lần/s. Nay kéo dài theo tốc độ đang có để J7 còn đang chạy khi lệnh sau tới. */
        uint32_t span = k + s_hist_n;
        if (!s_end && k < lead && span >= 3u) {
            int32_t v0 = s_hist_n ? s_hist7[s_hist_n - 1] : s_cur.q[J7_INDEX];
            v += (int32_t)((int64_t)(v - v0) * (int32_t)(lead - k) / (int32_t)span);
            if (v < g_j7_cfg.min_cdeg) v = g_j7_cfg.min_cdeg;
            if (v > g_j7_cfg.max_cdeg) v = g_j7_cfg.max_cdeg;
            k = lead;
        }
    }
    taskEXIT_CRITICAL();
    uint32_t t = k ? tms * k / lead : dt;          /* gần cuối quỹ đạo: đích gần hơn -> T ngắn lại */
    if (t > 9999u) t = 9999u;
    Robot_TrajSetJ7Ahead(v, (uint16_t)t, (uint8_t)period);
}

/* v0.31: khớp bình phương tối thiểu quanh điểm nguồn thứ `off` sau s_cur (0 hoặc 1). Thiếu điểm phía trước vì PC chưa gửi: thu hẹp
 * cửa sổ đối xứng. Thiếu vì đã hết quỹ đạo (END): điểm cuối kéo dài mãi, robot sẽ đứng ở đó. */
static void shape_at(uint32_t gen, uint32_t off, ShapePt o[NUM_STEPPERS])
{
    int32_t w[NUM_STEPPERS][2 * SHAPE_H_MAX + 1];
    uint8_t h = s_smooth;
    taskENTER_CRITICAL();
    uint32_t avail = (s_gen == gen) ? s_head - s_tail : 0;
    bool     end = s_end;
    if (off > avail) off = avail;
    if (!end && avail - off < h) h = (uint8_t)(avail - off);
    for (int32_t m = -(int32_t)h; m <= (int32_t)h; m++) {
        int32_t k = (int32_t)off + m;                     /* 0 = s_cur, > 0: trong bộ đệm, < 0: đã phát */
        const int32_t *q = s_cur.q;
        if (k > 0 && avail > 0)          q = s_buf[(s_tail + ((uint32_t)k < avail ? (uint32_t)k : avail) - 1u) % TRAJ_BUF_LEN].q;
        else if (k < 0 && s_hist_n > 0)  q = s_hist[(-k <= s_hist_n) ? -k - 1 : s_hist_n - 1];
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) w[j][m + h] = q[j];
    }
    taskEXIT_CRITICAL();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        o[j] = shape_fit(w[j], h, s_dt_ms);
        if (h == 0 && s_hist_n > 0)                       /* sát lúc hụt điểm: v theo các điểm đã phát, đừng coi như đã dừng */
            o[j].v = shape_div((int64_t)(s_cur.q[j] - s_hist[s_hist_n - 1][j]) * 10000, (int64_t)s_hist_n * s_dt_ms);
    }
}

/* Đích gửi driver cho điểm ra ở (s_cur, s_frac), 0.001° khớp */
static void shape_targets(uint32_t gen, const TrajPt *pt)
{
    ShapePt a[NUM_STEPPERS], b[NUM_STEPPERS];
    shape_at(gen, 0, a);
    if (s_frac) shape_at(gen, 1, b);
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        int32_t x = a[j].x, v = a[j].v;
        if (s_frac) {
            x += (int32_t)(((int64_t)(b[j].x - x) * (int64_t)s_frac) >> 16);
            v += (int32_t)(((int64_t)(b[j].v - v) * (int64_t)s_frac) >> 16);
        }
        v = (int32_t)(((int64_t)v * (int64_t)s_rate) >> 16);
        int32_t raw = pt->q[j] * 10;                      /* SLS vừa kéo điểm lại: đi theo điểm đã kéo */
        if (x - raw > TRAJ_SHAPE_DEV_MAX) x = raw + TRAJ_SHAPE_DEV_MAX;
        if (raw - x > TRAJ_SHAPE_DEV_MAX) x = raw - TRAJ_SHAPE_DEV_MAX;
        int32_t t = x + shape_lead(v, Robot_StreamAccDps2(j), s_lead_pct);
        if (s_have_tgt) t = shape_guard(t, s_tgt[j], v, s_dt_ms);
        int32_t lo = g_joint_cfg[j].min_cdeg * 10, hi = g_joint_cfg[j].max_cdeg * 10;
        s_tgt[j] = (t < lo) ? lo : (t > hi) ? hi : t;
    }
    s_have_tgt = true;
    Robot_TrajSetTarget(s_tgt);
}

static void hist_push(void)
{
    memmove(&s_hist[1], &s_hist[0], sizeof s_hist - sizeof s_hist[0]);
    memcpy(&s_hist[0], s_cur.q, sizeof s_hist[0]);
    memmove(&s_hist7[1], &s_hist7[0], sizeof s_hist7 - sizeof s_hist7[0]);
    s_hist7[0] = s_cur.q[J7_INDEX];
    if (s_hist_n < SHAPE_H_MAX) s_hist_n++;
}

static void set_state_if(uint32_t gen, uint8_t st)
{
    taskENTER_CRITICAL();
    if (s_gen == gen) s_state = st;
    taskEXIT_CRITICAL();
}

static void TrajTask(void *arg)
{
    (void)arg;
    for (;;) {
        App_Heartbeat(APP_HB_TRAJ);
        if (s_state != TRAJ_FILL) {                       /* nghỉ tới khi có BEGIN */
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
            continue;
        }
        uint32_t gen = s_gen;

        /* chờ đủ điểm đệm (hoặc END với quỹ đạo ngắn hơn số điểm đệm) */
        while (s_gen == gen && s_state == TRAJ_FILL) {
            App_Heartbeat(APP_HB_TRAJ);
            uint32_t fill = s_head - s_tail;
            if (fill >= s_prefill || (s_end && fill > 0)) {
                TrajParams tp = { s_dt_ms, s_gain, s_mode, s_look, s_fb };
                Robot_TrajStart(&tp);                     /* lấy vị trí hiện tại làm điểm xuất phát */
                set_state_if(gen, TRAJ_RUN);
                break;
            }
            if (s_end && fill == 0) { set_state_if(gen, TRAJ_DONE); break; }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
        }
        if (s_gen != gen || s_state != TRAJ_RUN) continue;

        const TickType_t period = pdMS_TO_TICKS(s_dt_ms);
        const uint32_t nominal_us = (uint32_t)s_dt_ms * 1000u;
        Traj_ClearCycleStats();                           /* v0.24: số liệu nhịp của phiên này */
        Zdt_ClearPosGapMax();                             /* và tuổi số đọc vị trí lớn nhất */
        TickType_t wake = xTaskGetTickCount();
        bool first = true;
        s_have_cur = false;
        s_have_tgt = false;
        s_hist_n = 0;
        s_frac = 0;
        s_rate = s_rate_target;
        while (s_gen == gen && (s_state == TRAJ_RUN || s_state == TRAJ_STARVED)) {
            if (!first) {
                vTaskDelayUntil(&wake, period);
                if ((TickType_t)(xTaskGetTickCount() - wake) > pdMS_TO_TICKS(2)) s_late++;
            }
            first = false;
            uint32_t c_wake = AppTime_Cyc();              /* v0.24: thời điểm thức dậy thật */
            taskENTER_CRITICAL();
            cs_period(&s_cs, c_wake, AppTime_CycPerUs(), nominal_us, TRAJ_CYCLE_TOL_US);
            taskEXIT_CRITICAL();
            App_Heartbeat(APP_HB_TRAJ);

            /* v0.21: watchdog liên lạc (chỉ khi PC bật bằng SAFETY_CFG) */
            uint16_t wd = s_wd_ms;
            if (wd && !s_end) {
                TickType_t rx = PcLink_LastRxTick();
                if (rx != 0 && (TickType_t)(xTaskGetTickCount() - rx) > pdMS_TO_TICKS(wd))
                    halt_from_task(gen, TRAJ_HALT_LINK_LOST);
            }

            /* v0.23: hệ số thời gian tiến về đích theo dốc */
            {
                uint32_t tgt = s_rate_target, stp = s_rate_step, r = s_rate;
                if (r < tgt)      r = (tgt - r > stp) ? r + stp : tgt;
                else if (r > tgt) r = (r - tgt > stp) ? r - stp : tgt;
                s_rate = r;
            }
            if (s_end && r_is_zero()) {                   /* END + đã dừng hẳn trên đường (TRAJ_SCALE 0): xong */
                set_state_if(gen, TRAJ_DONE);
                Robot_TrajFinish();
                break;
            }
            bool popped = false;
            if (!s_have_cur) {
                if (pop(gen, &s_cur)) { s_have_cur = true; s_frac = 0; popped = true; }
            } else {
                /* v0.30.1: s_frac = RATE_ONE nghĩa là đã tới hạn điểm kế tiếp mà bộ đệm đang trống. Không cộng thêm lúc chờ:
                 * v0.23..v0.30.0 cộng tiếp thành 2 x RATE_ONE, lấy điểm ra xong vẫn còn RATE_ONE nên bị coi là "hết điểm", và mọi
                 * điểm sau đó bị lấy ra mà không gửi (hụt MỘT lần là robot đứng yên tới hết phiên, vẫn báo DONE). */
                if (s_frac < RATE_ONE) s_frac += s_rate;
                if (s_frac >= RATE_ONE) {                 /* r ≤ 1: tối đa 1 điểm mỗi nhịp */
                    TrajPt b;
                    if (pop(gen, &b)) { hist_push(); s_cur = b; s_frac -= RATE_ONE; popped = true; }
                }
            }
            if (!s_have_cur || s_frac >= RATE_ONE) {      /* không còn điểm để tiến tới */
                if (s_have_cur) s_frac = RATE_ONE;
                if (s_gen != gen) break;
                if (s_end) {                              /* phát xong */
                    if (!s_cut && s_have_cur) Robot_TrajSettle(s_cur.q, s_have_tgt);   /* v0.31: chốt đúng điểm cuối */
                    set_state_if(gen, TRAJ_DONE);
                    Robot_TrajFinish();
                    break;
                }
                if (s_state == TRAJ_RUN) {               /* hết điểm giữa chừng: giữ nguyên tại chỗ */
                    set_state_if(gen, TRAJ_STARVED);
                    s_underruns++;
                }
                continue;
            }
            TrajPt pt = s_cur;
            if (s_frac != 0) {                            /* nội suy tới điểm kế tiếp (chỉ khi r < 1) */
                TrajPt b;
                if (!peek(gen, &b)) {                     /* điểm kế tiếp vừa bị cắt (TRIM) / chưa tới */
                    if (s_gen != gen) break;
                    if (!popped) continue;                /* giữ nguyên (không lùi về s_cur), chờ điểm */
                    b = s_cur;                            /* vừa lấy s_cur (ở PHÍA TRƯỚC điểm ra trước): phát nó */
                }
                for (uint8_t j = 0; j < NUM_JOINTS; j++)
                    pt.q[j] = s_cur.q[j] + (int32_t)(((int64_t)(b.q[j] - s_cur.q[j]) * (int64_t)s_frac) >> 16);
            }
            if (!popped) pt.grip = 0;                     /* lệnh gripper chỉ phát 1 lần, lúc lấy điểm ra */
            if (s_state == TRAJ_STARVED) set_state_if(gen, TRAJ_RUN);
            int32_t wmin[NUM_STEPPERS], wmax[NUM_STEPPERS];
            if (s_rate < RATE_ONE || s_rate_target < RATE_ONE) {   /* đang chậm / dừng: đích FB = chính điểm ra */
                for (uint8_t j = 0; j < NUM_STEPPERS; j++) wmin[j] = wmax[j] = pt.q[j];
            } else {
                window(gen, &pt, wmin, wmax);
            }
            sls_clamp(&pt);
            j7_ahead(gen, &pt);
            if (s_smooth) shape_targets(gen, &pt);        /* v0.31 */
            if (!Robot_TrajSendPoint(pt.q, wmin, wmax, pt.grip, c_wake)) break;   /* bị huỷ */
            {
                uint32_t work = AppTime_Cyc() - c_wake;
                taskENTER_CRITICAL();
                cs_work(&s_cs, work, AppTime_CycPerUs());
                taskEXIT_CRITICAL();
            }
            memcpy(s_sent_q, pt.q, sizeof s_sent_q);
            s_have_sent = true;
            if (popped) s_played++;                       /* v0.23: đếm điểm LẤY khỏi bộ đệm (như v0.22 khi r = 1) */
        }
        (void)Zdt_PostCycleEnd();                         /* v0.26.1: đọc ngay vị trí cuối, PollTask đọc lại */
    }
}

void Traj_Init(void)
{
    cs_reset(&s_cs);
    TaskHandle_t h;
    configASSERT(xTaskCreate(TrajTask, "traj", 640, NULL, TASK_PRIO_TRAJ, &h) == pdPASS);
    s_task = h;
    App_TrackTask(h);
}
