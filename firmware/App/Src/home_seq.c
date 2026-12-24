/**
 * @file    home_seq.c
 * @brief   Nút START / E-STOP (tự giữ) + chuỗi homing + chuỗi về 0 (park).
 */
#include "home_seq.h"
#include "traj.h"
#include "motion_watch.h"
#include "app_config.h"
#include "app_main.h"
#include "zdt_can.h"
#include "robot.h"
#include "motion.h"
#include "zl_servo.h"
#include "pc_link.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#define TASK_PRIO_HOME      (tskIDLE_PRIORITY + 2)
#define HOME_TICK_MS        10

static TaskHandle_t          s_task;
static volatile HomeSeqState s_state = HS_IDLE;
static volatile uint8_t      s_joint;
static volatile bool         s_running;       /* đang chạy homing HOẶC park */
static volatile bool         s_parking;       /* đang chạy park */
static volatile bool         s_start_req;     /* yêu cầu homing */
static volatile bool         s_park_req;      /* yêu cầu park */
static volatile bool         s_abort_req;

/* ------------------------------ nút --------------------------------------- */
/* Chân START_BTN (User Label trong CubeMX), Input, Pull-up: đóng = mức 0 */
static bool button_raw(void)
{
#ifdef START_BTN_Pin
    return HAL_GPIO_ReadPin(START_BTN_GPIO_Port, START_BTN_Pin) == GPIO_PIN_RESET;
#else
    return false;                       /* chưa khai báo chân: chỉ điều khiển được từ PC */
#endif
}

static bool          s_btn_on;          /* trạng thái đã lọc nhiễu: true = đang nhấn */
static bool          s_btn_wait;        /* mức mới đang chờ đủ lâu */
static TickType_t    s_btn_t0;
static volatile bool s_estop;           /* v0.35: khoá mọi chuyển động */
static bool          s_was_emergency;   /* lần nhả gần nhất robot đang chạy: lần nhấn kế tiếp chỉ mở khoá */

static volatile bool s_unarmed;         /* v0.35.1: nút nhả từ lúc cấp nguồn, chưa nhấn lần nào: cho jog */
static bool          s_press_seen;      /* đang CHỜ mà nút vừa được nhấn, đã xử lý phần dừng */

/* Có motor nào đang quay không, theo vị trí ĐỌC VỀ: gồm cả lệnh thô của homing_tool */
static bool          s_moving;
static void watch_motion(void)
{
    static TickType_t t0; static int32_t p0[NUM_STEPPERS];
    TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - t0) < pdMS_TO_TICKS(100)) return;
    bool mv = false;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        int32_t p = Zdt_State(g_joint_cfg[j].addr)->pos_raw, d = p - p0[j];
        if (d > BTN_MOVE_CDEG * ZDT_POS_READ_SCALE / 100 || d < -BTN_MOVE_CDEG * ZDT_POS_READ_SCALE / 100) mv = true;
        p0[j] = p;
    }
    s_moving = mv;
    t0 = now;
}

/* Khoá rồi dừng tất cả. Trả về: lúc đó robot có đang chạy không */
static bool lock_and_stop(void)
{
    bool moving = s_running || s_moving || Traj_Active();
    s_estop = true;                     /* TRƯỚC khi dừng: lệnh nào tới sau đều bị từ chối, không lọt vào giữa */
    Robot_Stop(0xFF);                   /* huỷ luôn homing / về 0 và các yêu cầu đang chờ */
    moving = moving || Robot_Stopping();                    /* Stopping: vừa hãm một lệnh MOVE */
    if (moving) Motion_NoteStop(MG_R_ESTOP, 0);
    return moving;
}

static void on_button_edge(bool pressed)
{
    if (!pressed) {
        s_was_emergency = lock_and_stop();
    } else {
        if (s_moving && !s_running) s_was_emergency = lock_and_stop();       /* ai đó vừa jog trong lúc nút đang được giữ */
        bool home = !s_was_emergency && !Motion_AllHomed();
        s_was_emergency = false;
        s_unarmed = false;
        s_estop = false;
        if (home) s_start_req = true;
    }
}

/* Đổi trạng thái khi mức mới giữ đủ lâu. Đo bằng đồng hồ, không đếm nhịp: task có thể bị đánh thức sớm. */
static void scan_button(void)
{
#ifdef START_BTN_Pin
    bool raw = button_raw();
    if (raw == s_btn_on) {
        s_btn_wait = false;
        if (s_press_seen) { s_press_seen = false; s_was_emergency = false; s_estop = false; }     /* nhấn chưa đủ lâu: quay lại CHỜ */
        return;
    }
    TickType_t now = xTaskGetTickCount();
    if (!s_btn_wait) { s_btn_wait = true; s_btn_t0 = now; return; }
    /* v0.35.1: đang CHỜ mà nhấn nút: đang jog thì dừng ngay và khoá tới khi biết đây là nhấn thật (START_HOLD_MS) */
    if (raw && s_unarmed && !s_press_seen && (TickType_t)(now - s_btn_t0) >= pdMS_TO_TICKS(ESTOP_OPEN_MS)) {
        s_press_seen = true;
        s_was_emergency = lock_and_stop();
        if (!s_was_emergency) s_estop = false;          /* đứng yên: là nhấn START bình thường, đừng để PC thấy một lần E-STOP giả */
    }
    if ((TickType_t)(now - s_btn_t0) < pdMS_TO_TICKS(raw ? START_HOLD_MS : ESTOP_OPEN_MS)) return;
    s_btn_wait = false;
    s_btn_on   = raw;
    s_press_seen = false;
    on_button_edge(raw);
#endif
}

/* Ngủ 1 nhịp và quét công tắc (dùng trong mọi vòng chờ) */
static void tick(void)
{
    App_Heartbeat(APP_HB_HOME);
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(HOME_TICK_MS));
    watch_motion();
    scan_button();
}

/* ------------------------------ báo cáo --------------------------------- */
static void report(HomeSeqState st, uint8_t joint, HomeSeqError err)
{
    s_state = st;
    uint8_t e[3] = { (uint8_t)st, joint, (uint8_t)err };
    PcLink_Post(PC_EVT_HOME_SEQ, 0, e, sizeof e);
}

/* ------------------------------ chờ ------------------------------------- */
/* check(): 1 = xong, -1 = lỗi (đặt *err), 0 = chưa xong.
 * wait_for trả về: 1 xong, 0 quá giờ, -1 lỗi, -2 bị huỷ. */
typedef int (*CheckFn)(uint8_t addr, HomeSeqError *err);

static int wait_for(CheckFn check, uint8_t addr, uint32_t timeout_ms, HomeSeqError *err)
{
    TickType_t t0 = xTaskGetTickCount();
    for (;;) {
        if (s_abort_req) return -2;
        int r = check(addr, err);
        if (r != 0) return r;
        if ((xTaskGetTickCount() - t0) >= pdMS_TO_TICKS(timeout_ms)) return 0;
        tick();
    }
}

/* Chờ ms mili-giây, vẫn theo dõi lệnh huỷ. Trả về false nếu bị huỷ. */
static bool delay_abortable(uint32_t ms)
{
    TickType_t t0 = xTaskGetTickCount();
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(ms)) {
        if (s_abort_req) return false;
        tick();
    }
    return !s_abort_req;
}

/* ---- v0.25: phát hiện nhanh lệnh không được thực hiện ----
 * Driver ở Response = Reached không gửi E2 khi từ chối FD (đã thử trên J4, 21/12/2026), nên lệnh bù lệch /
 * park bị bỏ qua trước đây chỉ lộ ra khi hết giờ. s_mw theo dõi vị trí motor sau khi gửi FD (xem motion_watch.h).
 * Homing (9A) (v0.27): cũng dùng, với thời gian chờ dài MW_HOME_GRACE_MS và cờ "đang home" tính là đang chạy. Khớp
 * nằm sẵn ở công tắc thì driver trả 9A 12/22 (manual 4.1.2) -> homed ngay. Ngoài ra với 9A dùng cờ Org_CF (0x3B bit3, "homing failed",
 * manual 5.4.4) đọc SAU lúc gửi lệnh: bắt được cả khi driver tự hết O_Tmo mà không gửi 9E. */
#define HOME_FLAG_FRESH_MS   300u   /* cờ đọc sau mốc gửi 9A + chừng này mới được tin (driver đã xử lý lệnh) */
#define MW_GRACE_MS          800u   /* chờ motor bắt đầu chạy sau FD; xem mw_arm_move() */
#define MW_HOME_GRACE_MS     3000u  /* v0.27: sau 9A mà không chạy, không cờ "đang home", không trả lời xong */
#define MW_MIN_MOVE_MAX      50u    /* 0.5° trục motor: nhỏ hơn nhiều so với mọi lần bù lệch / park, lớn hơn nhiễu */
#define MW_MIN_DIST          10u    /* quãng đường < 0.1° trục motor: không theo dõi */

static MotionWatch s_mw;
static TickType_t  s_cmd_tick;      /* lúc gửi lệnh đang chờ (9A / FD) */

static inline uint32_t tick_ms(TickType_t t) { return (uint32_t)t * portTICK_PERIOD_MS; }

/* Ghi mốc trước khi gửi FD. dist_motor: quãng đường dự kiến, đơn vị số đọc 0x36 (0.01° trục motor). */
static void mw_arm_move(uint8_t addr, uint32_t dist_motor)
{
    const ZdtMotorState *s = Zdt_State(addr);
    s_cmd_tick = xTaskGetTickCount();
    mw_disarm(&s_mw);
    if (!s->pos_valid || dist_motor < MW_MIN_DIST) return;           /* không đủ dữ kiện: chỉ dùng thời gian chờ */
    uint32_t mm = dist_motor / 2u;
    if (mm > MW_MIN_MOVE_MAX) mm = MW_MIN_MOVE_MAX;
    /* Thời gian để đi được mm ở mức tăng tốc nhỏ nhất đang dùng (J1 park: 18 °/s² khớp = 900 °/s² motor):
     * t = sqrt(2*0.5°/900) ≈ 33 ms; tốc độ nhỏ nhất (bù lệch J5/J6, 15 RPM motor = 90 °/s): 0.5° ≈ 6 ms.
     * MW_GRACE_MS = 800 ms gấp > 20 lần, đủ cho cả độ trễ CAN và tuổi số đọc vị trí (≤ 60 ms khi polling). */
    mw_arm(&s_mw, s->pos_raw, tick_ms(s_cmd_tick), MW_GRACE_MS, mm);
}

/* v0.27: s->homed / s->reached được đặt bởi 9F của driver HOẶC bởi bộ nhận biết trong zdt_can.c (done_detect.h),
 * nên chuỗi này chạy với mọi chế độ Response có xác nhận lệnh 0A (đã thử: Reached, Both; Receive theo manual). */
static int check_homed(uint8_t addr, HomeSeqError *err)
{
    const ZdtMotorState *s = Zdt_State(addr);
    if (s->homed) return 1;
    if (s->home_failed) { *err = HS_ERR_HOME_FAIL; return -1; }
    if (s->last_code == 0x9A && (s->last_status == ZDT_ST_PARAM_ERR || s->last_status == ZDT_ST_FORMAT_ERR)) {
        *err = HS_ERR_REJECTED; return -1;
    }
    /* v0.25: cờ Org_CF đọc sau khi driver đã nhận 9A */
    TickType_t ft = s->flags_tick;
    if ((int32_t)(ft - (s_cmd_tick + pdMS_TO_TICKS(HOME_FLAG_FRESH_MS))) >= 0 &&
        ((s->org_flags & (ZDT_OF_HOMING | ZDT_OF_HOME_FAIL)) == ZDT_OF_HOME_FAIL ||
         (s->motor_flags & ZDT_MF_STALL_PROT))) {          /* v0.27: bảo vệ kẹt đã ngắt lực motor */
        *err = HS_ERR_HOME_FAIL; return -1;
    }
    /* v0.27: driver không báo xong, không báo "đang home", motor cũng không nhúc nhích trong MW_HOME_GRACE_MS:
     * không có căn cứ nào để coi là đã home -> báo lỗi (trước đây phải chờ hết home_timeout_s). */
    if (mw_eval(&s_mw, tick_ms(xTaskGetTickCount()), s->pos_raw, tick_ms(s->pos_tick), Zdt_HomeBusySeen(addr))) {
        *err = HS_ERR_NO_MOTION; return -1;
    }
    return 0;
}

static int check_reached(uint8_t addr, HomeSeqError *err)
{
    const ZdtMotorState *s = Zdt_State(addr);
    if (s->reached) return 1;
    if (s->last_code == 0xFD && (s->last_status == ZDT_ST_PARAM_ERR || s->last_status == ZDT_ST_FORMAT_ERR)) {
        *err = HS_ERR_REJECTED; return -1;
    }
    if (mw_eval(&s_mw, tick_ms(xTaskGetTickCount()), s->pos_raw, tick_ms(s->pos_tick), false)) {
        *err = HS_ERR_NO_MOTION; return -1;
    }
    return 0;
}

static int check_zero_ack(uint8_t addr, HomeSeqError *err)
{
    const ZdtMotorState *s = Zdt_State(addr);
    if (s->last_code != 0x0A) return 0;
    if (s->last_status == ZDT_ST_OK) return 1;
    *err = HS_ERR_ZERO;
    return -1;
}

static void stop_all(uint8_t addr, bool homing)
{
    if (s_joint == 7) Servo_Stop(SERVO_ID_J7);
    if (homing && addr) Zdt_HomeAbort(addr);  /* 9C: thoát chế độ home của khớp đang chạy */
    Zdt_Stop(ZDT_BROADCAST, false);           /* FE: dừng mọi motor */
}

/* ------------------------------ homing ---------------------------------- */
/* Tốc độ trục motor khi chạy bù lệch, đơn vị 0.1 RPM */
static uint16_t offset_motor_rpm_x10(uint8_t j)
{
#if HOME_OFFSET_RPM_AT_JOINT
    uint32_t v = (uint32_t)HOME_OFFSET_RPM_X10 * g_joint_cfg[j].gear;
    return (uint16_t)((v > ZDT_VEL_MAX_X10) ? ZDT_VEL_MAX_X10 : v);
#else
    (void)j;
    return HOME_OFFSET_RPM_X10;
#endif
}

/* Thời gian dự kiến của lần chạy bù lệch, x2 + 3 s dự phòng.
 * góc motor [°] = |off| / 100 ; tốc độ [°/s] = rpm_x10 / 10 * 6
 * => t[ms] = |off| * 50 / (3 * rpm_x10)                                      */
static uint32_t offset_timeout_ms(uint8_t j, int32_t off_motor_cdeg)
{
    uint64_t a = (uint64_t)((off_motor_cdeg < 0) ? -off_motor_cdeg : off_motor_cdeg);
    uint64_t t = a * 50u / (3u * offset_motor_rpm_x10(j));
    return (uint32_t)(t * 2u + 3000u);
}

/* Góc trục motor [0.01°] -> đơn vị lệnh vị trí của driver */
static int32_t motor_cdeg_to_cmd(int32_t motor_cdeg)
{
    return (int32_t)((int64_t)motor_cdeg * ZDT_POS_CMD_SCALE / 100);
}

/* Đưa J7 về 0°. min_ms: không nhanh hơn chừng này. false = bị huỷ. */
static bool j7_to_zero(uint32_t min_ms, uint8_t st)
{
    s_joint = 7;
    report((HomeSeqState)st, 7, HS_ERR_NONE);
    int32_t  cur = Robot_JointCdeg(J7_INDEX);
    uint32_t d   = (uint32_t)((cur < 0) ? -cur : cur);
    uint32_t v   = (uint32_t)g_j7_cfg.vmax_x10dps * PARK_SPEED_PCT / 100u;
    if (v < 1u) v = 1u;
    uint32_t t = d * 100u / v;                    /* d[0.01°] * 100 / v[0.1°/s] = ms */
    if (t < min_ms) t = min_ms;
    if (t > 9999u) t = 9999u;
    Robot_SeqMoveJ7(0, (uint16_t)t);
    return delay_abortable(t + 300u);
}

static void run_homing(void)
{
    static const uint8_t order[NUM_STEPPERS] = HOME_ORDER;
    HomeSeqError err = HS_ERR_NONE;
    uint8_t addr = 0;
    int r;

    s_joint = 0;                              /* s_running / s_parking: take_request() đã đặt */
    Motion_ClearHomed(MG_STEPPERS);
    Robot_ClaimForSequence();                 /* v0.29: huỷ quỹ đạo đang chạy, dừng mọi motor trước */
    report(HS_DELAY, 0, HS_ERR_NONE);

    /* 1. chờ người vận hành lùi ra */
    if (!delay_abortable(HOME_START_DELAY_MS)) goto aborted;

#if HOME_J7_FIRST
    /* v0.29: J7 về 0 TRƯỚC khi các khớp bước chạy, để tay homing ở đúng tư thế cổ tay như từ trước tới nay (trước đây J7
     * được đưa về 0 ngay lúc khởi động). J7 không trả lời thì bỏ qua: homing 6 khớp bước vẫn đúng, còn quỹ đạo sẽ bị
     * từ chối với lý do J7. */
    if (Servo_Usable(SERVO_ID_J7)) {
        if (!j7_to_zero(HOME_J7_MIN_MS, HS_HOMING)) goto aborted;
        report(HS_JOINT_DONE, 7, HS_ERR_NONE);
    }
#endif

    for (uint8_t k = 0; k < NUM_STEPPERS; k++) {
        uint8_t j = order[k];
        if (j >= NUM_STEPPERS) continue;
        const JointCfg *c = &g_joint_cfg[j];
        addr    = c->addr;
        s_joint = (uint8_t)(j + 1);

        if (!Zdt_IsOnline(addr)) { err = HS_ERR_OFFLINE; goto failed; }

        /* 2-3. về home */
        report(HS_HOMING, s_joint, HS_ERR_NONE);
        Zdt_Enable(addr, true, false);
        vTaskDelay(pdMS_TO_TICKS(20));
        Zdt_ClearStatus(addr);
        s_cmd_tick = xTaskGetTickCount();
        mw_disarm(&s_mw);
        if (Zdt_State(addr)->pos_valid)
            mw_arm(&s_mw, Zdt_State(addr)->pos_raw, tick_ms(s_cmd_tick), MW_HOME_GRACE_MS, MW_MIN_MOVE_MAX);
        Zdt_Home(addr, c->home_mode, false);
        r = wait_for(check_homed, addr, (uint32_t)c->home_timeout_s * 1000u, &err);
        if (r == -2) goto aborted;
        if (r == 0)  { err = HS_ERR_TIMEOUT; goto failed; }
        if (r < 0)   goto failed;

        /* 4. bù lệch (chạy tương đối từ vị trí home) */
        if (c->home_offset_motor_cdeg != 0) {
            if (!delay_abortable(HOME_SETTLE_MS)) goto aborted;   /* chờ khớp ổn định sau home */
            report(HS_OFFSET, s_joint, HS_ERR_NONE);
            uint16_t am = Robot_JointAccToMotor(j, c->acc_default_dps2);
            Zdt_ClearReached(addr);
            Zdt_ClearStatus(addr);
            mw_arm_move(addr, (uint32_t)((c->home_offset_motor_cdeg < 0) ? -c->home_offset_motor_cdeg
                                                                          : c->home_offset_motor_cdeg));
            Zdt_MoveTrap(addr, motor_cdeg_to_cmd(c->home_offset_motor_cdeg), am, am,
                         offset_motor_rpm_x10(j), ZDT_MODE_REL_NOW, false);
            r = wait_for(check_reached, addr, offset_timeout_ms(j, c->home_offset_motor_cdeg), &err);
            if (r == -2) goto aborted;
            if (r == 0)  { err = HS_ERR_TIMEOUT; goto failed; }
            if (r < 0)   goto failed;
            if (!delay_abortable(HOME_ZERO_DELAY_MS)) goto aborted;  /* chờ khớp đứng yên rồi mới đặt 0 */
        }

        /* 5. đặt vị trí hiện tại = 0 motor */
        report(HS_ZERO, s_joint, HS_ERR_NONE);
        Zdt_ClearStatus(addr);
        Zdt_ZeroPosition(addr);
        r = wait_for(check_zero_ack, addr, HOME_ZERO_ACK_MS, &err);
        if (r == -2) goto aborted;
        if (r <= 0)  { if (r == 0) err = HS_ERR_ZERO; goto failed; }
        Motion_SetHomed(j);                   /* v0.29: từ đây driver này mất nguồn là bị phát hiện */

        report(HS_JOINT_DONE, s_joint, HS_ERR_NONE);
    }

    s_joint = 0;
    report(HS_DONE, 0, HS_ERR_NONE);
    s_running = false;
    return;

failed:
    stop_all(addr, true);
    report(HS_FAILED, s_joint, err);
    s_running = false;
    return;

aborted:
    stop_all(addr, true);
    report(HS_ABORTED, s_joint, HS_ERR_NONE);
    s_running = false;
}

/* ------------------------------ park (về 0) ----------------------------- */
static void run_park(void)
{
    static const uint8_t order[NUM_STEPPERS] = PARK_ORDER;
    HomeSeqError err = HS_ERR_NONE;
    uint8_t addr = 0;
    int r;

    s_joint = 0;
    report(HS_PARK_START, 0, HS_ERR_NONE);

    /* dừng chuyển động đang dở (vd đang stream) trước khi về 0 */
    Robot_ClaimForSequence();
    if (!delay_abortable(300)) goto aborted;

    for (uint8_t k = 0; k < NUM_STEPPERS; k++) {
        uint8_t j = order[k];
        if (j >= NUM_STEPPERS) continue;
        const JointCfg *c = &g_joint_cfg[j];
        addr    = c->addr;
        s_joint = (uint8_t)(j + 1);

        if (!Zdt_IsOnline(addr)) { err = HS_ERR_OFFLINE; goto failed; }

        int32_t cur = Robot_JointCdeg(j);
        uint32_t d  = (uint32_t)((cur < 0) ? -cur : cur);
        if (d > PARK_TOL_CDEG) {
            report(HS_PARK_MOVE, s_joint, HS_ERR_NONE);
            uint32_t v = (uint32_t)c->vmax_x10dps * PARK_SPEED_PCT / 100u;       /* 0.1 °/s */
            uint32_t a = (uint32_t)c->acc_default_dps2 * PARK_SPEED_PCT / 100u;  /* °/s² */
            if (v < 1u) v = 1u;
            if (a < 1u) a = 1u;
            uint16_t am = Robot_JointAccToMotor(j, (uint16_t)a);
            Zdt_ClearReached(addr);
            Zdt_ClearStatus(addr);
            mw_arm_move(addr, d * c->gear);                /* góc khớp [0.01°] x tỉ số truyền = góc motor [0.01°] */
            Zdt_MoveTrap(addr, Robot_JointToMotorCmd(j, 0), am, am,
                         Robot_JointVelToMotor(j, (uint16_t)v), ZDT_MODE_ABS, false);
            /* t[ms] = d[0.01°]*100/v[0.1°/s] + thời gian tăng tốc v/a; x2 + 3 s */
            uint32_t t = d * 100u / v + v * 100u / a;
            r = wait_for(check_reached, addr, t * 2u + 3000u, &err);
            if (r == -2) goto aborted;
            if (r == 0)  { err = HS_ERR_TIMEOUT; goto failed; }
            if (r < 0)   goto failed;
        }
        report(HS_JOINT_DONE, s_joint, HS_ERR_NONE);
    }

#if PARK_J7
    {
        int32_t cur = Robot_JointCdeg(J7_INDEX);
        if (((cur < 0) ? -cur : cur) > PARK_TOL_CDEG && !j7_to_zero(0, HS_PARK_MOVE)) goto aborted;
        s_joint = 7;
        report(HS_JOINT_DONE, 7, HS_ERR_NONE);
    }
#endif

    s_joint = 0;
    report(HS_PARK_DONE, 0, HS_ERR_NONE);
    s_running = false;
    s_parking = false;
    return;

failed:
    stop_all(addr, false);
    report(HS_FAILED, s_joint, err);
    s_running = false;
    s_parking = false;
    return;

aborted:
    stop_all(addr, false);
    report(HS_ABORTED, s_joint, HS_ERR_NONE);
    s_running = false;
    s_parking = false;
}

/* ------------------------------ task ------------------------------------ */
/* Nhận một yêu cầu: chuyển "đang chờ" -> "đang chạy" trong một bước. Trước v0.29 cờ yêu cầu được xoá trước rồi mới đặt
 * s_running; STOP (task pcRx, ưu tiên cao hơn) rơi đúng vào giữa thì không thấy gì để huỷ và chuỗi vẫn khởi động. */
static bool take_request(volatile bool *req, bool parking)
{
    taskENTER_CRITICAL();
    bool got = *req;
    if (got) {
        s_running   = true;
        s_parking   = parking;
        s_abort_req = false;
        *req        = false;
    }
    taskEXIT_CRITICAL();
    return got;
}

static void btn_sync(void)
{
#ifdef START_BTN_Pin
    s_btn_on = button_raw();
    s_unarmed = !s_btn_on;                             /* nhả sẵn: CHỜ, không khoá, để còn jog được */
    s_estop   = false;
#endif
}

static void HomeTask(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(ZDT_BOOT_DELAY_MS + 500));   /* chờ driver online */

    /* Lấy trạng thái nút lúc khởi động làm mốc: đang nhấn sẵn thì KHÔNG tự homing - phải nhả rồi nhấn lại. */
    btn_sync();

    for (;;) {
        if (take_request(&s_start_req, false)) {
            run_homing();
            s_state = HS_IDLE;
        } else if (take_request(&s_park_req, true)) {
            run_park();
            s_state = HS_IDLE;
        }
        tick();
    }
}

/* ------------------------------ API ------------------------------------- */
void HomeSeq_Init(void)
{
    btn_sync();
    TaskHandle_t h;
    configASSERT(xTaskCreate(HomeTask, "home", 384, NULL, TASK_PRIO_HOME, &h) == pdPASS);
    s_task = h;
    App_TrackTask(h);
}

/* Yêu cầu từ PC. Xin quyền và đặt cờ yêu cầu trong cùng một lần giữ khoá: từ lúc nhả khoá, HomeSeq_IsRunning() đã là true
 * nên không quỹ đạo nào mở được nữa. Quỹ đạo ĐANG chạy thì không cản homing: run_homing() huỷ nó trước. */
static RbStatus request(MgAct act, volatile bool *req)
{
    Robot_Lock();
    RbStatus st = Motion_Check(act, 0x7F, NULL);
    if (st == RB_OK) *req = true;
    Robot_Unlock();
    if (st == RB_OK && s_task) xTaskNotifyGive(s_task);
    return st;
}

RbStatus HomeSeq_Request(void)     { return request(MG_A_SEQ_HOME, &s_start_req); }
RbStatus HomeSeq_RequestPark(void) { return request(MG_A_SEQ_PARK, &s_park_req); }

void HomeSeq_Abort(void)
{
    taskENTER_CRITICAL();
    s_start_req = false;
    s_park_req  = false;
    bool run = s_running;
    if (run) s_abort_req = true;
    taskEXIT_CRITICAL();
    if (run && s_task) xTaskNotifyGive(s_task);
}

bool         HomeSeq_IsRunning(void) { return s_running || s_start_req || s_park_req; }
bool         HomeSeq_IsParking(void) { return s_parking || s_park_req; }
bool         HomeSeq_Unarmed(void)   { return s_unarmed; }
bool         HomeSeq_EStop(void)     { return s_estop; }
HomeSeqState HomeSeq_State(void)     { return s_state; }
uint8_t      HomeSeq_Joint(void)     { return s_joint; }
