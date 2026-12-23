/**
 * @file    robot.c
 */
#include "robot.h"
#include "can_sched.h"
#include "traj.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "app_main.h"
#include "home_seq.h"
#include "motion.h"
#include "monitor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include <string.h>

/* ====================== BẢNG CẤU HÌNH KHỚP ================================
 * gear: J1–J3 1:50, J4 1:30, J5–J6 1:15 (hộp số; J5 thêm đai 1:1)
 * Giới hạn lấy từ bảng giới hạn khớp q (chưa cộng offset DH).
 * dir: chiều khớp so với chiều dương CW của motor. Driver đặt Dir = CCW thì firmware tự đảo (không sửa ở đây).
 * zero_offset: KIỂM CHỨNG trên robot thật trước khi chạy biên độ lớn.
 * imax_ma: điền theo dòng định mức từng motor (L28/L40/L48/L60).
 * ======================================================================== */
const JointCfg g_joint_cfg[NUM_STEPPERS] = {
/*   addr gear dir   min_cdeg  max_cdeg  vmax(0.1°/s) acc(°/s²) imax  zero  home_mode home_off(motor) timeout(s) */
    { 1,  50,  +1,   -9000,    9000,     400,         60,       3000, 0,    3,    -15000,             60 },  /* J1: CCW 150°    (khớp 3.00°) */
    { 2,  50,  +1,   -2000,    11500,    400,         60,       3000, 0,    3,     33000,             60 },  /* J2: CW 330°     (khớp 6.60°) */
    { 3,  50,  +1,   -4000,    12000,    500,         90,       3000, 0,    3,     28000,             60 },  /* J3: CW 280°     (khớp 5.60°) */
    { 4,  30,  +1,   -12000,   6500,     600,         120,      3000, 0,    3,    -23850,             45 },  /* J4: CCW 238.5°  (khớp 7.95°) */
    { 5,  15,  +1,   -12000,   12000,    900,         180,      3000, 0,    3,      8925,             30 },  /* J5: CW 89.25°   (khớp 5.95°) */
    { 6,  15,  +1,   -18000,   6500,     900,         180,      3000, 0,    3,     -8775,             30 },  /* J6: CCW 87.75°  (khớp 5.85°) */
};
/* vmax: J1/J2 40°/s = 333 RPM motor, J3 50°/s = 417 RPM, J4 60°/s = 300 RPM, J5/J6 90°/s = 225 RPM */
/* vmax/acc chọn theo tải: J1 (quán tính cả tay) và J2 (mô-men trọng lực lớn nhất)
 * chậm nhất để motor làm việc ở vùng mô-men cao; cổ tay nhanh hơn và tăng tốc mạnh hơn.
 * Đây là mức trần: chốt lại sau khi tính mô-men từ khối lượng các khâu (README mục 9). */
/* home_mode = 3: về home bằng công tắc/cảm biến tiệm cận nối chân En của driver
 *               (menu P_Pul = ESI_RCO). Hướng, tốc độ, timeout home của CHÍNH DRIVER
 *               đặt trong menu driver (O_Dir, O_Vel, O_Tmo_Ms) - xem README.
 * home_offset_motor_cdeg: sau khi home xong, TRỤC MOTOR quay thêm góc này (tương đối,
 *               đo trước hộp số, không nhân tỉ số truyền, không theo dir của khớp)
 *               rồi đặt vị trí motor = 0. Góc khớp tại đó = zero_offset_cdeg.     */

/* J7: servo 270°, 1 us = 0.135°, xung J7_CENTER_US = góc khớp 0 */
const ServoJointCfg g_j7_cfg = { SERVO_ID_J7, +1, J7_CENTER_US, -12500, 12500, 900 /* 90°/s */ };

#define STEPPER_MASK    0x3Fu
#define J7_BIT          (1u << 6)
#define GRIP_BIT        (1u << 7)

static SemaphoreHandle_t s_mtx;
static volatile bool    s_stream_ready;
static uint16_t         s_stream_acc[NUM_STEPPERS];      /* v0.31: gia tốc F1 đang đặt, °/s² khớp */
static int32_t          s_tgt_mdeg[NUM_STEPPERS];        /* v0.31: đích đã làm mượt + gửi trước */
static bool             s_tgt_valid;
static volatile TickType_t s_last_stream_tick;
static int32_t          s_j7_last_cdeg;
static bool             s_j7_last_valid;

/* ------------------------------ đổi đơn vị ------------------------------ */
/* Chiều của giá trị đọc 0x36 so với lệnh FD.
 * Lệnh FD: byte hướng tuyệt đối (00 = CW) -> chiều lệnh chỉ phụ thuộc dir trong bảng.
 * Đọc 0x36: theo chiều dương ở menu Dir của driver -> driver Dir = CCW thì đọc về ngược dấu.
 * (Bản v0.10/v0.11 đảo cả lệnh lẫn đọc nên hai cái triệt tiêu nhau: sai, đã sửa ở v0.12.)        */
static int32_t read_sign(uint8_t j)
{
    return (Zdt_ReadSign(g_joint_cfg[j].addr) < 0) ? -1 : 1;      /* v0.27: một nguồn duy nhất, zdt_can.c */
}

bool Robot_DirKnown(uint8_t mask)
{
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if ((mask & (1u << j)) && Zdt_ReadSign(g_joint_cfg[j].addr) == 0) return false;
    return true;
}

int32_t Robot_JointToMotorCmd(uint8_t j, int32_t joint_cdeg)
{
    const JointCfg *c = &g_joint_cfg[j];
    int64_t v = (int64_t)(joint_cdeg - c->zero_offset_cdeg) * c->gear * c->dir * ZDT_POS_CMD_SCALE;
    return (int32_t)(v / 100);
}

/* v0.31: như trên, góc khớp 0.001° (làm tròn): motor có độ phân giải 0.01° trục motor = 0.0002..0.0007° khớp */
static int32_t mdeg_to_motor(uint8_t j, int32_t mdeg)
{
    const JointCfg *c = &g_joint_cfg[j];
    int64_t v = (int64_t)(mdeg - c->zero_offset_cdeg * 10) * c->gear * c->dir * ZDT_POS_CMD_SCALE;
    return (int32_t)((v >= 0 ? v + 500 : v - 500) / 1000);
}

/* Góc khớp TƯƠNG ĐỐI -> đơn vị lệnh motor (không trừ zero_offset) */
int32_t Robot_JointRelToMotor(uint8_t j, int32_t joint_cdeg)
{
    const JointCfg *c = &g_joint_cfg[j];
    int64_t v = (int64_t)joint_cdeg * c->gear * c->dir * ZDT_POS_CMD_SCALE;
    return (int32_t)(v / 100);
}

int32_t Robot_MotorReadToJoint(uint8_t j, int32_t raw)
{
    const JointCfg *c = &g_joint_cfg[j];
    int64_t den = (int64_t)ZDT_POS_READ_SCALE * c->gear * c->dir * read_sign(j);
    return (int32_t)((int64_t)raw * 100 / den) + c->zero_offset_cdeg;
}

/* v [0.1 °/s khớp] -> [0.1 RPM motor] = v * gear / 6 */
uint16_t Robot_JointVelToMotor(uint8_t j, uint16_t vel_x10dps)
{
    uint32_t v = (uint32_t)vel_x10dps * g_joint_cfg[j].gear / 6u;
    return (uint16_t)((v > ZDT_VEL_MAX_X10) ? ZDT_VEL_MAX_X10 : v);
}

/* a [°/s² khớp] -> [RPM/s motor] = a * gear / 6 */
uint16_t Robot_JointAccToMotor(uint8_t j, uint16_t acc_dps2)
{
    uint32_t a = (uint32_t)acc_dps2 * g_joint_cfg[j].gear / 6u;
    if (a == 0) a = 1;
    return (uint16_t)((a > ZDT_ACC_MAX) ? ZDT_ACC_MAX : a);
}

/* 1 us = 0.135° = 13.5 cdeg  =>  us = cdeg * 2 / 27 */
uint16_t Robot_J7CdegToPwm(int32_t cdeg)
{
    int32_t d = cdeg * g_j7_cfg.dir * 2;
    d = (d >= 0) ? (d + 13) / 27 : (d - 13) / 27;
    int32_t us = (int32_t)g_j7_cfg.center_us + d;
    if (us < SERVO_US_MIN) us = SERVO_US_MIN;
    if (us > SERVO_US_MAX) us = SERVO_US_MAX;
    return (uint16_t)us;
}

int32_t Robot_J7PwmToCdeg(uint16_t pwm)
{
    return ((int32_t)pwm - (int32_t)g_j7_cfg.center_us) * 27 / 2 * g_j7_cfg.dir;
}

/* ------------------------------ kiểm tra -------------------------------- */
static bool in_limit(uint8_t j, int32_t cdeg)
{
    if (j < NUM_STEPPERS) return cdeg >= g_joint_cfg[j].min_cdeg && cdeg <= g_joint_cfg[j].max_cdeg;
    return cdeg >= g_j7_cfg.min_cdeg && cdeg <= g_j7_cfg.max_cdeg;
}

static uint16_t j7_time_ms(int32_t target, uint16_t vel_x10dps)
{
    if (vel_x10dps == 0 || vel_x10dps > g_j7_cfg.vmax_x10dps) vel_x10dps = g_j7_cfg.vmax_x10dps;
    int32_t from = s_j7_last_valid ? s_j7_last_cdeg
                                   : Robot_J7PwmToCdeg(Servo_GetPwm(SERVO_ID_J7) ? Servo_GetPwm(SERVO_ID_J7)
                                                                                   : g_j7_cfg.center_us);
    int32_t d = target - from;
    if (d < 0) d = -d;
    /* t[ms] = d[0.01°] / (v[0.1°/s]) * 100 */
    uint32_t t = (uint32_t)d * 100u / vel_x10dps;
    return (uint16_t)((t > 9999u) ? 9999u : t);
}

void Robot_Lock(void)   { xSemaphoreTake(s_mtx, portMAX_DELAY); }
void Robot_Unlock(void) { xSemaphoreGive(s_mtx); }

/* v0.29: khớp chưa homing chỉ được chạy chậm: giới hạn khớp không có nghĩa khi gốc toạ độ chưa đúng */
static uint32_t slow_cap(uint32_t v, bool slow)
{
    if (!slow) return v;
    v = v * UNHOMED_JOG_PCT / 100u;
    return v ? v : 1u;
}

/* Lệnh chuyển động mới / dừng / home huỷ mọi chế độ quỹ đạo (STREAM cũ và TRAJ có bộ đệm) */
static void cancel_motion_streams(void)
{
    s_stream_ready = false;
    Traj_Abort();
}

/* ------------------------------ lệnh ------------------------------------ */
void Robot_Init(void)
{
    s_mtx = xSemaphoreCreateMutex();
    configASSERT(s_mtx);
    /* giới hạn xung cho phần hiệu chỉnh servo (không được bù vượt giới hạn) */
    uint16_t a = Robot_J7CdegToPwm(g_j7_cfg.min_cdeg), b = Robot_J7CdegToPwm(g_j7_cfg.max_cdeg);
    Servo_SetLimits(SERVO_ID_J7, (a < b) ? a : b, (a < b) ? b : a);
    Servo_SetLimits(SERVO_ID_GRIPPER, GRIPPER_MIN_US, GRIPPER_MAX_US);
    s_stream_ready  = false;
    s_j7_last_valid = false;
}

static RbStatus Robot_MoveJoints_impl(uint8_t mask, const int32_t pos[NUM_JOINTS],
                          const uint16_t vel[NUM_JOINTS], const uint16_t acc[NUM_STEPPERS], bool slow)
{
    for (uint8_t j = 0; j < NUM_JOINTS; j++)
        if ((mask & (1u << j)) && !in_limit(j, pos[j])) return RB_ERR_LIMIT;

    cancel_motion_streams();                       /* lệnh FD huỷ chế độ stream / quỹ đạo */
    bool ok = true;
    bool any_stepper = false;

    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        if (!(mask & (1u << j))) continue;
        const JointCfg *c = &g_joint_cfg[j];
        uint16_t vcap = (uint16_t)slow_cap(c->vmax_x10dps, slow), acap = (uint16_t)slow_cap(c->acc_default_dps2, slow);
        uint16_t v  = (vel[j] == 0 || vel[j] > vcap) ? vcap : vel[j];
        uint16_t a  = (acc[j] == 0 || (slow && acc[j] > acap)) ? acap : acc[j];
        uint16_t am = Robot_JointAccToMotor(j, a);
        Zdt_ClearReached(c->addr);
        ok &= Zdt_MoveTrap(c->addr, Robot_JointToMotorCmd(j, pos[j]), am, am,
                           Robot_JointVelToMotor(j, v), ZDT_MODE_ABS, true /* chờ FF */);
        any_stepper = true;
    }
    if (any_stepper) ok &= Zdt_SyncStart();        /* tất cả khớp bắt đầu cùng lúc */

    if (mask & J7_BIT) {
        uint16_t t = j7_time_ms(pos[J7_INDEX], vel[J7_INDEX]);
        ok &= Servo_Move(g_j7_cfg.id, Robot_J7CdegToPwm(pos[J7_INDEX]), t);
        s_j7_last_cdeg  = pos[J7_INDEX];
        s_j7_last_valid = true;
    }
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_StreamSetup_impl(const uint16_t vel[NUM_STEPPERS], const uint16_t acc[NUM_STEPPERS])
{
    Traj_Abort();
    bool ok = true;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        const JointCfg *c = &g_joint_cfg[j];
        uint16_t v  = (vel[j] == 0 || vel[j] > c->vmax_x10dps) ? c->vmax_x10dps : vel[j];
        uint16_t a  = (acc[j] == 0) ? c->acc_default_dps2 : acc[j];
        uint16_t am = Robot_JointAccToMotor(j, a);
        s_stream_acc[j] = a;
        /* sync = 1: các lệnh FC sau đó được driver giữ lại, chờ lệnh FF */
        ok &= Zdt_FastSetup(c->addr, am, am, Robot_JointVelToMotor(j, v),
                            ZDT_MODE_ABS, true, c->imax_ma);
    }
    s_stream_ready = ok;
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_StreamPoint_impl(const int32_t pos[NUM_JOINTS], uint16_t j7_time)
{
    if (!s_stream_ready) return RB_ERR_PARAM;
    for (uint8_t j = 0; j < NUM_JOINTS; j++)
        if (!in_limit(j, pos[j])) return RB_ERR_LIMIT;

    bool ok = true;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        ok &= Zdt_FastPos(g_joint_cfg[j].addr, Robot_JointToMotorCmd(j, pos[j]));
    ok &= Zdt_SyncStart();
    s_last_stream_tick = xTaskGetTickCount();
    if (s_last_stream_tick == 0) s_last_stream_tick = 1;
    /* J7 qua "hộp thư": chỉ giữ điểm mới nhất, gửi ngay, không hiệu chỉnh giữa chừng */
    ok &= Servo_StreamTarget(g_j7_cfg.id, Robot_J7CdegToPwm(pos[J7_INDEX]), j7_time);
    s_j7_last_cdeg  = pos[J7_INDEX];
    s_j7_last_valid = true;
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_Enable_impl(uint8_t mask, bool en)
{
    bool ok = true;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (mask & (1u << j)) ok &= Zdt_Enable(g_joint_cfg[j].addr, en, false);
    if (mask & J7_BIT)   ok &= Servo_Torque(SERVO_ID_J7, en);
    if (mask & GRIP_BIT) ok &= Servo_Torque(SERVO_ID_GRIPPER, en);
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_Stop_impl(uint8_t mask)
{
    bool ok = true;
    cancel_motion_streams();                       /* đang giữ mutex: điểm quỹ đạo không thể lọt ra sau FE */
    if ((mask & STEPPER_MASK) == STEPPER_MASK) {
        ok &= Zdt_Stop(ZDT_BROADCAST, false);      /* 1 khung, mọi driver dừng cùng lúc */
    } else {
        for (uint8_t j = 0; j < NUM_STEPPERS; j++)
            if (mask & (1u << j)) ok &= Zdt_Stop(g_joint_cfg[j].addr, false);
    }
    if (mask & J7_BIT)   ok &= Servo_Stop(SERVO_ID_J7);
    if (mask & GRIP_BIT) ok &= Servo_Stop(SERVO_ID_GRIPPER);
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_Home_impl(uint8_t mask, uint8_t mode)
{
    if (mode > 4) return RB_ERR_PARAM;           /* 9A: chế độ 00..04 */
    bool ok = true;
    cancel_motion_streams();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (mask & (1u << j)) ok &= Zdt_Home(g_joint_cfg[j].addr, mode, false);
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_SetZero_impl(uint8_t mask)
{
    bool ok = true;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (mask & (1u << j)) ok &= Zdt_ZeroPosition(g_joint_cfg[j].addr);
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_ClearProtect_impl(uint8_t mask)
{
    bool ok = true;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (mask & (1u << j)) ok &= Zdt_ClearProtect(g_joint_cfg[j].addr);
    return ok ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_ServoMove_impl(uint8_t id, uint16_t pwm_us, uint16_t time_ms)
{
    if (id >= NUM_SERVOS || pwm_us < SERVO_US_MIN || pwm_us > SERVO_US_MAX) return RB_ERR_PARAM;
    if (id == SERVO_ID_J7) {                      /* kiểm tra giới hạn J7 theo xung (tránh lỗi làm tròn) */
        uint16_t a = Robot_J7CdegToPwm(g_j7_cfg.min_cdeg);
        uint16_t b = Robot_J7CdegToPwm(g_j7_cfg.max_cdeg);
        uint16_t lo = (a < b) ? a : b, hi = (a < b) ? b : a;
        if (pwm_us < lo || pwm_us > hi) return RB_ERR_LIMIT;
        int32_t cdeg = Robot_J7PwmToCdeg(pwm_us);
        if (cdeg < g_j7_cfg.min_cdeg) cdeg = g_j7_cfg.min_cdeg;
        if (cdeg > g_j7_cfg.max_cdeg) cdeg = g_j7_cfg.max_cdeg;
        s_j7_last_cdeg  = cdeg;
        s_j7_last_valid = true;
    }
    if (id == SERVO_ID_GRIPPER && (pwm_us < GRIPPER_MIN_US || pwm_us > GRIPPER_MAX_US))
        return RB_ERR_LIMIT;                      /* gripper: tối đa 2300 us */
    return Servo_Move(id, pwm_us, time_ms) ? RB_OK : RB_ERR_BUSY;
}

static RbStatus Robot_ServoTorque_impl(uint8_t id, bool on)
{
    if (id >= NUM_SERVOS) return RB_ERR_PARAM;
    return Servo_Torque(id, on) ? RB_OK : RB_ERR_BUSY;
}


/* ------------------------------ di chuyển đồng bộ ------------------------
 * Mọi khớp trong mask bắt đầu và về đích CÙNG LÚC, đường đi trong không gian
 * khớp là đường thẳng (đúng quỹ đạo mà máy tính đã kiểm tra va chạm).
 *
 * Mỗi khớp i chạy profile hình thang: tăng tốc trong ta, chạy đều, giảm tốc trong ta.
 *   v_i = d_i / (T - ta),  a_i = v_i / ta   =>  thời gian của mọi khớp đều = T
 * Ràng buộc: v_i <= V_i, a_i <= A_i (vmax/acc trong bảng x speed_pct).
 * Với ta cho trước, T nhỏ nhất = max_i [ ta + d_i / min(V_i, A_i*ta) ];
 * firmware quét ta để tìm T nhỏ nhất, rồi kéo dài nếu có min_time_ms.          */
#define SYNC_TA_STEPS   64
#define SYNC_TA_MIN_S   0.02f
#define SYNC_D_MIN_DEG  0.005f          /* quãng đường nhỏ hơn: coi như đứng yên */

typedef struct { float d, V, A; } SyncAxis;

static float min_f(float a, float b) { return (a < b) ? a : b; }

static float sync_time(const SyncAxis *ax, float ta)
{
    float T = 2.0f * ta;
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (ax[i].d <= 0.0f) continue;
        float v = min_f(ax[i].V, ax[i].A * ta);
        float t = ta + ax[i].d / v;
        if (t > T) T = t;
    }
    return T;
}

static int32_t j7_current_cdeg(void)
{
    if (s_j7_last_valid) return s_j7_last_cdeg;
    uint16_t pwm = Servo_GetPwm(SERVO_ID_J7);
    return Robot_J7PwmToCdeg(pwm ? pwm : g_j7_cfg.center_us);
}

static RbStatus Robot_MoveJointsSync_impl(uint8_t mask, const int32_t pos[NUM_JOINTS],
                                          uint8_t speed_pct, uint16_t min_time_ms, uint32_t *out_ms, bool slow)
{
    if (speed_pct == 0 || speed_pct > 100) return RB_ERR_PARAM;
    if (slow && speed_pct > UNHOMED_JOG_PCT) speed_pct = UNHOMED_JOG_PCT;    /* T trả về cho PC là thời gian thật */
    for (uint8_t j = 0; j < NUM_JOINTS; j++)
        if ((mask & (1u << j)) && !in_limit(j, pos[j])) return RB_ERR_LIMIT;

    SyncAxis ax[NUM_JOINTS];
    memset(ax, 0, sizeof ax);
    const float scale = (float)speed_pct / 100.0f;
    float ta_max = SYNC_TA_MIN_S;

    for (uint8_t j = 0; j < NUM_JOINTS; j++) {
        if (!(mask & (1u << j))) continue;
        int32_t cur;
        if (j < NUM_STEPPERS) {
            uint8_t addr = g_joint_cfg[j].addr;
            if (!Zdt_IsOnline(addr) || !Zdt_State(addr)->pos_valid || !Zdt_State(addr)->drv_flags_valid)
                return RB_ERR_OFFLINE;
            cur      = Robot_JointCdeg(j);
            ax[j].V  = (float)g_joint_cfg[j].vmax_x10dps / 10.0f * scale;
            ax[j].A  = (float)g_joint_cfg[j].acc_default_dps2 * scale;
        } else {
            cur      = j7_current_cdeg();
            ax[j].V  = (float)g_j7_cfg.vmax_x10dps / 10.0f * scale;
            ax[j].A  = 1.0e6f;                 /* servo nội suy tuyến tính: không ràng buộc ta */
        }
        int32_t dd = pos[j] - cur;
        float d = (float)((dd < 0) ? -dd : dd) / 100.0f;
        ax[j].d = (d < SYNC_D_MIN_DEG) ? 0.0f : d;
        if (ax[j].d > 0.0f && j < NUM_STEPPERS && ax[j].V / ax[j].A > ta_max) ta_max = ax[j].V / ax[j].A;
    }

    /* quét ta tìm T nhỏ nhất */
    float best_T = 1.0e9f, best_ta = SYNC_TA_MIN_S;
    for (int k = 0; k <= SYNC_TA_STEPS; k++) {
        float ta = SYNC_TA_MIN_S + (ta_max - SYNC_TA_MIN_S) * (float)k / (float)SYNC_TA_STEPS;
        float T  = sync_time(ax, ta);
        if (T < best_T) { best_T = T; best_ta = ta; }
    }
    float T = best_T, ta = best_ta;
    float t_min = (float)min_time_ms / 1000.0f;
    if (t_min > T) {                           /* kéo dài: giữ tỉ lệ ta/T => v, a đều nhỏ hơn */
        ta *= t_min / T;
        T   = t_min;
    }

    cancel_motion_streams();
    bool ok = true, any_stepper = false;

    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        if (!(mask & (1u << j)) || ax[j].d <= 0.0f) continue;
        const JointCfg *c = &g_joint_cfg[j];
        float v = ax[j].d / (T - ta);          /* °/s khớp */
        float a = v / ta;                      /* °/s² khớp */
        /* -> motor: 0.1 RPM = v * gear * 10 / 6 ;  RPM/s = a * gear / 6 */
        uint32_t vm = (uint32_t)(v * (float)c->gear * 10.0f / 6.0f + 0.5f);
        uint32_t am = (uint32_t)(a * (float)c->gear / 6.0f + 0.5f);
        if (vm < 1u) vm = 1u;
        if (vm > ZDT_VEL_MAX_X10) vm = ZDT_VEL_MAX_X10;
        if (am < 1u) am = 1u;
        if (am > ZDT_ACC_MAX) am = ZDT_ACC_MAX;
        Zdt_ClearReached(c->addr);
        ok &= Zdt_MoveTrap(c->addr, Robot_JointToMotorCmd(j, pos[j]), (uint16_t)am, (uint16_t)am,
                           (uint16_t)vm, ZDT_MODE_ABS, true /* chờ FF */);
        any_stepper = true;
    }
    if (any_stepper) ok &= Zdt_SyncStart();

    uint32_t t_ms = (uint32_t)(T * 1000.0f + 0.5f);
    if ((mask & J7_BIT) && ax[J7_INDEX].d > 0.0f) {
        ok &= Servo_Move(g_j7_cfg.id, Robot_J7CdegToPwm(pos[J7_INDEX]),
                         (uint16_t)((t_ms > 9999u) ? 9999u : t_ms));   /* servo giới hạn T <= 9999 ms */
        s_j7_last_cdeg  = pos[J7_INDEX];
        s_j7_last_valid = true;
    }
    if (out_ms) *out_ms = t_ms;
    return ok ? RB_OK : RB_ERR_BUSY;
}

/* ------------------------------ quỹ đạo có bộ đệm (traj.c) ------------------------------
 * Đơn vị trong phần này: "đơn vị lệnh motor" (0.01° trục motor, đã nhân tỉ số truyền).
 * Vị trí ước lượng giữ ở dạng x1000 (milli-đơn vị) để cộng dồn tốc độ không bị sai số làm tròn.
 *
 * Mô hình motor dùng cho ước lượng: nhận FB(đích, v) -> chạy với đúng tốc độ v về phía đích,
 * tới đích thì đứng. Mỗi nhịp:
 *   D  = điểm kế tiếp - vị trí ước lượng (+ phần bù vòng kín đang rải)
 *   v  = |D| / dt (đơn vị 0.1 RPM, làm tròn; phần dư tự sang nhịp sau vì ước lượng cộng đúng v đã gửi)
 *   đích = điểm xa nhất theo chiều của D trong cửa sổ nhìn trước -> motor không tới đích giữa chừng.
 * 0.1 RPM = 0.6 °/s = 60 đơn vị/s -> trong dt ms đi được v*60*dt milli-đơn vị. */
#define TRAJ_U_PER_V_MS   60          /* milli-đơn vị / (0.1 RPM * ms) */

typedef struct {
    TickType_t t0;                    /* lúc bắt đầu đoạn (gửi FF) */
    int64_t    s0;                    /* vị trí ước lượng đầu đoạn (milli) */
    int32_t    tgt;                   /* đích đã gửi (đơn vị) */
    int32_t    vel;                   /* tốc độ có dấu, 0.1 RPM */
} TrajSeg;

typedef struct {
    int64_t    s;                     /* vị trí ước lượng (milli-đơn vị) */
    int32_t    last_tgt;              /* lệnh gửi gần nhất (để khỏi gửi trùng) */
    uint16_t   last_v;
    bool       sent;
    int32_t    bucket;                /* phần bù vòng kín còn chờ rải (đơn vị) */
    TickType_t last_pos_tick;         /* số đọc 0x36 đã dùng gần nhất */
    TrajSeg    h[TRAJ_HIST_LEN];
    uint8_t    hn, hi;                /* số đoạn trong lịch sử, vị trí ghi kế tiếp */
    int32_t    last_q_m;              /* điểm cuối đã phát (đơn vị) */
    int32_t    m_legacy;              /* chế độ 0: đích đã gửi */
} TrajAx;

static TrajAx     s_tax[NUM_STEPPERS];
static TrajParams s_tp;
static TrajTrack  s_track;
static uint16_t   s_traj_j7_pwm, s_traj_grip;
static int32_t    s_j7_ahead;
static uint16_t   s_j7_t;
static uint8_t    s_j7_period, s_j7_cnt;
static bool       s_j7_sent;

void Robot_TrajSetJ7Ahead(int32_t cdeg, uint16_t t_ms, uint8_t period)
{
    s_j7_ahead = cdeg; s_j7_t = t_ms; s_j7_period = period;
}
static volatile uint32_t s_traj_tx_fail;

bool Robot_InLimit(uint8_t j, int32_t cdeg) { return in_limit(j, cdeg); }

bool Robot_PrepareTraj(uint8_t mode)
{
    if (mode == 3) return s_stream_ready;    /* chế độ 3 dùng F1 đã đặt bằng STREAM_SETUP ngay trước đó */
    s_stream_ready = false;                  /* chế độ FB/FD không dùng chung với F1/FC */
    return true;
}

/* vị trí đọc về (0x36) đổi sang đơn vị lệnh motor */
static int32_t meas_motor(uint8_t j)
{
    int64_t raw = Zdt_State(g_joint_cfg[j].addr)->pos_raw;
    return (int32_t)(raw * ZDT_POS_CMD_SCALE / ZDT_POS_READ_SCALE * read_sign(j));
}

static int32_t i32abs(int32_t v) { return v < 0 ? -v : v; }

void Robot_TrajStart(const TrajParams *p)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    s_tp = *p;
    if (s_tp.look < 1) s_tp.look = 1;
    if (s_tp.look > TRAJ_LOOKAHEAD_MAX) s_tp.look = TRAJ_LOOKAHEAD_MAX;
    memset(&s_track, 0, sizeof s_track);
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        TrajAx *a = &s_tax[j];
        memset(a, 0, sizeof *a);
        int32_t m = meas_motor(j);                                   /* xuất phát từ vị trí thực */
        a->s = (int64_t)m * 1000;
        a->last_q_m = m;
        a->m_legacy = Robot_JointToMotorCmd(j, Robot_JointCdeg(j));
        a->last_pos_tick = Zdt_State(g_joint_cfg[j].addr)->pos_tick; /* chỉ dùng số đọc MỚI */
    }
    s_traj_j7_pwm = 0;
    s_j7_cnt = 0; s_j7_sent = false; s_j7_period = 0;
    s_traj_grip   = 0;
    s_tgt_valid   = false;                           /* v0.31 */
    Mon_TrajBegin(s_tp.dt_ms);                       /* v0.30: đo sai số bám của phiên này */
    xSemaphoreGive(s_mtx);
}

/* Tốc độ FB (0.1 RPM trục motor) để đi hết d (đơn vị lệnh) trong dt_ms, nhân hệ số gain/100 (chế độ 0) */
uint16_t Robot_TrajVelX10(uint8_t j, int32_t d, uint16_t dt_ms, uint16_t gain_x100)
{
    uint64_t ad = (uint64_t)((d < 0) ? -(int64_t)d : d);
    /* độ/s = ad / SCALE * 1000 / dt ; RPM = độ/s / 6 ; x10 ; x gain/100 */
    uint64_t v = ad * 1000u * 10u * gain_x100 / ((uint64_t)ZDT_POS_CMD_SCALE * dt_ms * 6u * 100u);
    uint32_t cap = (uint32_t)Robot_JointVelToMotor(j, g_joint_cfg[j].vmax_x10dps) * 2u;
    if (cap > ZDT_VEL_MAX_X10) cap = ZDT_VEL_MAX_X10;
    if (v < TRAJ_VMIN_X10) v = TRAJ_VMIN_X10;
    if (v > cap) v = cap;
    return (uint16_t)v;
}

/* Vị trí ước lượng (milli) tại thời điểm t, theo lịch sử các đoạn đã phát. false nếu t quá cũ. */
static bool est_at(const TrajAx *a, TickType_t t, int64_t *out)
{
    for (uint8_t k = 0; k < a->hn; k++) {
        const TrajSeg *g = &a->h[(a->hi + TRAJ_HIST_LEN - 1 - k) % TRAJ_HIST_LEN];   /* mới -> cũ */
        int32_t dt_tick = (int32_t)(t - g->t0);
        if (dt_tick < 0) continue;
        int64_t ms   = (int64_t)dt_tick * 1000 / configTICK_RATE_HZ;
        int64_t adv  = (int64_t)(g->vel < 0 ? -g->vel : g->vel) * TRAJ_U_PER_V_MS * ms;
        int64_t room = (int64_t)g->tgt * 1000 - g->s0;
        int64_t aroom = room < 0 ? -room : room;
        if (adv > aroom) adv = aroom;
        *out = g->s0 + (room < 0 ? -adv : adv);
        return true;
    }
    return false;
}

/* Bù vòng kín: so số đọc 0x36 mới nhất với vị trí ước lượng ở đúng thời điểm đọc */
static void traj_feedback(uint8_t j, TickType_t now)
{
    TrajAx *a = &s_tax[j];
    const ZdtMotorState *zs = Zdt_State(g_joint_cfg[j].addr);
    TickType_t pt = zs->pos_tick;
    if (pt == a->last_pos_tick) return;                       /* chưa có số đọc mới */
    a->last_pos_tick = pt;
    if ((int32_t)(now - pt) > (int32_t)pdMS_TO_TICKS(TRAJ_FB_MAX_AGE_MS)) return;

    int64_t est;
    if (!est_at(a, pt, &est)) return;
    int32_t err  = (int32_t)((est + (est >= 0 ? 500 : -500)) / 1000) - meas_motor(j);   /* + = motor đang chậm phía + */
    int32_t gear_u = (int32_t)g_joint_cfg[j].gear;            /* 0.01° khớp = gear đơn vị motor */
    int32_t err_cdeg = err / gear_u;
    s_track.last_err_cdeg[j] = (int16_t)((err_cdeg > 32767) ? 32767 : (err_cdeg < -32767 ? -32767 : err_cdeg));
    int32_t ae = i32abs(err_cdeg);
    if (ae > s_track.max_err_cdeg) { s_track.max_err_cdeg = (uint16_t)(ae > 65535 ? 65535 : ae); s_track.max_err_joint = j; }

    if (s_tp.fb_pct == 0 || s_tp.mode == 0) return;
    if (ae < TRAJ_FB_DEADBAND_CDEG || ae > TRAJ_FB_MAX_CDEG) { a->bucket = 0; return; }
    a->bucket = (int32_t)((int64_t)err * s_tp.fb_pct / 100);  /* thay (không cộng dồn): số đọc đã gồm phần bù trước */
    s_track.fb_count++;
}

static bool traj_send_axis(uint8_t j, const int32_t q[NUM_JOINTS], const int32_t wmin[NUM_STEPPERS],
                           const int32_t wmax[NUM_STEPPERS], TickType_t now)
{
    const JointCfg *c = &g_joint_cfg[j];
    TrajAx *a = &s_tax[j];
    const uint16_t dt = s_tp.dt_ms;

    if (s_tp.mode == 3) {                                     /* ---- FC như v0.13, MCU canh nhịp ---- */
        if (!s_stream_ready) return false;
        bool ok = Zdt_FastPos(c->addr, s_tgt_valid ? mdeg_to_motor(j, s_tgt_mdeg[j]) : Robot_JointToMotorCmd(j, q[j]));
        if (!ok) s_traj_tx_fail++;
        return true;                                          /* v0.13 gửi đủ 6 khớp mỗi điểm */
    }

    if (s_tp.mode == 0) {                                     /* ---- v0.14 nguyên bản ---- */
        int32_t m = Robot_JointToMotorCmd(j, q[j]);
        int32_t d = m - a->m_legacy;
        a->last_q_m = m;
        if (d == 0) return false;
        bool ok = Zdt_DirectPos(c->addr, m, Robot_TrajVelX10(j, d, dt, s_tp.gain_x100), ZDT_MODE_ABS, true);
        if (!ok) s_traj_tx_fail++;
        a->m_legacy = m;
        return true;
    }

    traj_feedback(j, now);

    /* rải phần bù: dời vị trí ước lượng về phía vị trí thật */
    if (a->bucket != 0) {
        int32_t take = a->bucket / TRAJ_FB_SPREAD;
        if (take == 0) take = a->bucket;
        a->bucket -= take;
        a->s -= (int64_t)take * 1000;
    }

    int32_t qm = Robot_JointToMotorCmd(j, q[j]);
    int32_t m1 = Robot_JointToMotorCmd(j, wmin[j]);
    int32_t m2 = Robot_JointToMotorCmd(j, wmax[j]);
    int32_t lo = (m1 < m2) ? m1 : m2, hi = (m1 < m2) ? m2 : m1;  /* dir âm làm đảo min/max */
    a->last_q_m = qm;

    int64_t D  = (int64_t)qm * 1000 - a->s;                   /* milli */
    int64_t aD = D < 0 ? -D : D;
    int64_t den = (int64_t)TRAJ_U_PER_V_MS * dt;
    int64_t v  = (aD + den / 2) / den;
    uint32_t cap = (uint32_t)Robot_JointVelToMotor(j, c->vmax_x10dps) * 2u;
    if (cap > ZDT_VEL_MAX_X10) cap = ZDT_VEL_MAX_X10;
    if (v > (int64_t)cap) { v = cap; s_track.vcap_count++; }

    int32_t tgt;
    if (v == 0) {                                             /* gần như đứng yên: giữ tại điểm này */
        v = 1;
        tgt = qm;
    } else if (D > 0) {
        tgt = (hi > qm) ? hi : qm;
    } else {
        tgt = (lo < qm) ? lo : qm;
    }

    /* cập nhật mô hình: chạy v trong dt, không vượt đích */
    int64_t adv  = v * den;
    int64_t room = (int64_t)tgt * 1000 - a->s;
    int64_t aroom = room < 0 ? -room : room;
    TrajSeg *g = &a->h[a->hi];
    g->t0 = now; g->s0 = a->s; g->tgt = tgt; g->vel = (int32_t)((room < 0) ? -v : v);
    a->hi = (uint8_t)((a->hi + 1) % TRAJ_HIST_LEN);
    if (a->hn < TRAJ_HIST_LEN) a->hn++;
    if (adv > aroom) adv = aroom;
    a->s += (room < 0) ? -adv : adv;

    if (a->sent && a->last_tgt == tgt && a->last_v == (uint16_t)v) return false;   /* y hệt lệnh trước */
    bool ok;
    if (s_tp.mode == 2) {
        uint32_t am = (uint32_t)Robot_JointAccToMotor(j, c->acc_default_dps2) * TRAJ_FD_ACC_MULT;
        if (am > ZDT_ACC_MAX) am = ZDT_ACC_MAX;
        ok = Zdt_MoveTrap(c->addr, tgt, (uint16_t)am, (uint16_t)am, (uint16_t)v, ZDT_MODE_ABS, true);
    } else {
        ok = Zdt_DirectPos(c->addr, tgt, (uint16_t)v, ZDT_MODE_ABS, true);
    }
    if (!ok) s_traj_tx_fail++;
    a->sent = true; a->last_tgt = tgt; a->last_v = (uint16_t)v;
    return true;
}

void Robot_TrajSetTarget(const int32_t tgt_mdeg[NUM_STEPPERS])      /* chỉ task traj */
{
    memcpy(s_tgt_mdeg, tgt_mdeg, sizeof s_tgt_mdeg);
    s_tgt_valid = true;
}

/* Gọi TRƯỚC khi phiên chuyển sang DONE: Traj_Active() trong mutex bảo đảm không có lệnh chạy nào lọt ra sau STOP */
void Robot_TrajSettle(const int32_t q[NUM_JOINTS], bool steppers)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (Traj_Active()) {
        uint16_t pwm = Robot_J7CdegToPwm(q[J7_INDEX]);
        if (pwm != s_traj_j7_pwm && Servo_StreamTarget(SERVO_ID_J7, pwm, TRAJ_J7_SETTLE_MS)) s_traj_j7_pwm = pwm;
    }
    if (steppers && Traj_Active() && s_stream_ready) {
        bool ok = true;
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) ok &= Zdt_FastPos(g_joint_cfg[j].addr, Robot_JointToMotorCmd(j, q[j]));
        ok &= Zdt_SyncStart();
        if (!ok) s_traj_tx_fail++;
    }
    xSemaphoreGive(s_mtx);
}

uint16_t Robot_StreamAccDps2(uint8_t j) { return s_stream_acc[j]; }

static uint32_t s_pb_cyc;                           /* v0.26: đếm nhịp để rải lệnh đọc cờ */

bool Robot_TrajSendPoint(const int32_t q[NUM_JOINTS], const int32_t wmin[NUM_STEPPERS],
                         const int32_t wmax[NUM_STEPPERS], uint16_t grip, uint32_t t0_cyc)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (!Traj_Active()) { xSemaphoreGive(s_mtx); return false; }   /* bị STOP trong lúc chờ mutex */

    bool ok = true, any = false;
    TickType_t now = xTaskGetTickCount();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        any |= traj_send_axis(j, q, wmin, wmax, now);
    /* v0.26: lịch đọc vị trí / cờ ngay sau lô (MCU là bên khởi xướng duy nhất trên bus, xem can_sched.h) */
    uint8_t  pb_pos   = pb_reads_per_cycle(s_tp.dt_ms, NUM_STEPPERS, ZDT_PB_POS_GAP_MS);
    uint16_t pb_every = pb_flags_every(s_tp.dt_ms, NUM_STEPPERS, ZDT_PB_FLAGS_MS);
    bool     pb_flags = (++s_pb_cyc % pb_every) == 0u;
    uint8_t  pb_win   = pb_window_ms(s_tp.dt_ms);
    if (any) ok &= Zdt_SyncStartBatch(t0_cyc, pb_pos, pb_flags, pb_win);   /* mọi khớp nhận lệnh mới cùng lúc (v0.25) */
    else     ok &= Zdt_PostCycleReads(pb_pos, pb_flags, pb_win);

    if (s_j7_period == 0) {                         /* không có thông tin nhìn trước: mỗi điểm một lệnh */
        uint16_t pwm = Robot_J7CdegToPwm(q[J7_INDEX]);
        if (pwm != s_traj_j7_pwm) {
            uint32_t t = (uint32_t)s_tp.dt_ms * TRAJ_J7_TIME_PCT / 100u;
            ok &= Servo_StreamTarget(SERVO_ID_J7, pwm, (uint16_t)t);
            s_traj_j7_pwm = pwm;
        } else {
            Servo_StreamKeepAlive(SERVO_ID_J7);
        }
    } else if (s_j7_cnt == 0) {                     /* v0.19: mỗi PERIOD, đích = điểm ở trước LEAD, T = s_j7_t */
        uint16_t pwm = Robot_J7CdegToPwm(s_j7_ahead);
        uint16_t t = (s_j7_t > s_tp.dt_ms) ? s_j7_t : s_tp.dt_ms;
        if (!s_j7_sent || pwm != s_traj_j7_pwm) {
            ok &= Servo_StreamTarget(SERVO_ID_J7, pwm, t);
            s_traj_j7_pwm = pwm;
            s_j7_sent = true;
        } else {
            Servo_StreamKeepAlive(SERVO_ID_J7);
        }
        /* bus servo rảnh tới lệnh J7 kế tiếp: cho phép đọc gripper ngay trong khe này */
        Servo_StreamSlot((uint16_t)(s_tp.dt_ms * s_j7_period));
    } else {
        /* v0.19 (sửa lỗi): giữ trạng thái "đang quỹ đạo" ở MỌI điểm. Trước đây chỉ làm ở nhịp lệnh;
         * với chu kỳ 200 ms (= SERVO_STREAM_HOLD_MS) task servo có lúc tưởng quỹ đạo đã hết, chen
         * PRAD + lệnh hiệu chỉnh vào giữa các lệnh J7 -> J7 báo đỏ, khựng, nhận lệnh hỏng. */
        Servo_StreamKeepAlive(SERVO_ID_J7);
    }
    if (s_j7_period) s_j7_cnt = (uint8_t)((s_j7_cnt + 1u) % s_j7_period);
    s_j7_last_cdeg  = q[J7_INDEX];
    s_j7_last_valid = true;
    if (grip != 0 && grip != s_traj_grip) {
        ok &= Servo_Move(SERVO_ID_GRIPPER, grip, TRAJ_GRIP_TIME_MS);
        s_traj_grip = grip;
    }
    if (!ok) s_traj_tx_fail++;
    Mon_TrajPoint(now, q);                          /* v0.30 */
    xSemaphoreGive(s_mtx);
    return true;
}

/* Phát xong: chốt mọi khớp bước đúng điểm cuối (xoá sai lệch còn lại), J7 hiệu chỉnh một lần */
void Robot_TrajFinish(void)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    if (s_tp.mode == 1 || s_tp.mode == 2) {
        bool ok = true;
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
            const JointCfg *c = &g_joint_cfg[j];
            TrajAx *a = &s_tax[j];
            uint16_t vs = Robot_JointVelToMotor(j, TRAJ_SETTLE_X10DPS);
            if (a->sent && a->last_v > vs) vs = a->last_v;          /* không hãm gấp nếu còn đang chạy nhanh */
            if (vs < 1) vs = 1;
            Zdt_ClearReached(c->addr);
            ok &= Zdt_DirectPos(c->addr, a->last_q_m, vs, ZDT_MODE_ABS, true);
        }
        ok &= Zdt_SyncStart();
        if (!ok) s_traj_tx_fail++;
    }
    xSemaphoreGive(s_mtx);
    Servo_StreamEnd(SERVO_ID_J7);                  /* hiệu chỉnh J7 một lần ở điểm cuối */
}

uint32_t Robot_TrajTxFailCount(void) { return s_traj_tx_fail; }
void     Robot_TrajGetTrack(TrajTrack *t) { *t = s_track; }

/* ------------------------------ API có khoá ------------------------------
 * Lệnh có thể đến từ task pcRx, home, poll và từ watchdog (task tlm): mutex đảm bảo một lệnh nhiều khớp được đưa vào
 * hàng đợi CAN liền mạch, không xen kẽ. v0.29: việc xin quyền (Motion_Check, bảng luật ở motion_gate.h) nằm TRONG mutex,
 * cùng với việc thực hiện: chuỗi homing không thể chiếm quyền vào giữa. */
RbStatus Robot_MoveJoints(uint8_t mask, const int32_t pos[NUM_JOINTS], const uint16_t vel[NUM_JOINTS], const uint16_t acc[NUM_STEPPERS])
{
    bool slow;
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_MOVE, mask, &slow);
    if (st == RB_OK) st = Robot_MoveJoints_impl(mask, pos, vel, acc, slow);
    Robot_Unlock();
    return st;
}

RbStatus Robot_MoveJointsSync(uint8_t mask, const int32_t pos[NUM_JOINTS], uint8_t speed_pct,
                              uint16_t min_time_ms, uint32_t *out_ms)
{
    bool slow;
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_MOVE, mask, &slow);
    if (st == RB_OK) st = Robot_MoveJointsSync_impl(mask, pos, speed_pct, min_time_ms, out_ms, slow);
    Robot_Unlock();
    return st;
}

RbStatus Robot_StreamSetup(const uint16_t vel[NUM_STEPPERS], const uint16_t acc[NUM_STEPPERS])
{
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_TRAJ, 0x7F, NULL);
    if (st == RB_OK) st = Robot_StreamSetup_impl(vel, acc);
    Robot_Unlock();
    return st;
}

RbStatus Robot_StreamPoint(const int32_t pos[NUM_JOINTS], uint16_t j7_time)
{
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_TRAJ, 0x7F, NULL);
    if (st == RB_OK) st = Robot_StreamPoint_impl(pos, j7_time);
    Robot_Unlock();
    return st;
}

RbStatus Robot_Enable(uint8_t mask, bool en)
{
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_ENABLE, mask, NULL);
    if (st == RB_OK) st = Robot_Enable_impl(mask, en);
    Robot_Unlock();
    return st;
}

RbStatus Robot_Stop(uint8_t mask)
{
    if (Traj_Active() || HomeSeq_IsRunning()) Mon_Trigger(REC_STOP, 0);   /* v0.30: dừng khi đang đứng yên thì không có gì để xem */
    HomeSeq_Abort();                                   /* STOP luôn huỷ chuỗi homing, không cần xin quyền */
    Robot_Lock();
    RbStatus st = Robot_Stop_impl(mask);
    Robot_Unlock();
    return st;
}

/* Chuỗi homing / về 0 (task home) nhận quyền chuyển động: HomeSeq_IsRunning() đã là true nên mọi lệnh khác bị từ chối kể
 * từ đây; huỷ quỹ đạo đang chạy và dừng mọi motor trước khi chuỗi gửi lệnh đầu tiên. Trước v0.29 homing không làm việc
 * này: các điểm còn trong bộ đệm tiếp tục được gửi tới driver đang home. */
void Robot_ClaimForSequence(void)
{
    Robot_Lock();
    if (Traj_Active()) Motion_NoteStop(MG_R_SEQ, 0);
    cancel_motion_streams();
    Zdt_Stop(ZDT_BROADCAST, false);
    Servo_StreamEnd(SERVO_ID_J7);
    Robot_Unlock();
}

RbStatus Robot_Home(uint8_t mask, uint8_t mode)
{
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_HOME_ONE, mask, NULL);
    if (st == RB_OK) st = Robot_Home_impl(mask, mode);
    if (st != RB_ERR_HOMING && st != RB_ERR_PARAM) Motion_ClearHomed(mask & STEPPER_MASK);   /* 9A đặt lại gốc của driver, chưa có bù lệch */
    Robot_Unlock();
    return st;
}

RbStatus Robot_SetZero(uint8_t mask)
{
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_SET_ZERO, mask, NULL);
    if (st == RB_OK) {
        Motion_ClearHomed(mask & STEPPER_MASK);        /* gốc toạ độ không còn là gốc của homing */
        st = Robot_SetZero_impl(mask);
    }
    Robot_Unlock();
    return st;
}

/* Lệnh thô từ PC. Lệnh đọc / dừng: gửi thẳng như trước. Lệnh làm motor chạy hoặc đổi toạ độ: phải xin quyền. */
RbStatus Robot_ZdtRaw(uint8_t addr, const uint8_t *bytes, uint8_t len)
{
    uint8_t cls = mg_raw_class(bytes[0]);
    if (cls == 0) return Zdt_SendRaw(addr, bytes, len, pdMS_TO_TICKS(10)) ? RB_OK : RB_ERR_BUSY;
    uint8_t mask = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (addr == ZDT_BROADCAST || g_joint_cfg[j].addr == addr) mask |= (uint8_t)(1u << j);
    Robot_Lock();
    RbStatus st = Motion_Check(MG_A_RAW, mask, NULL);
    if (st == RB_OK) {
        if (cls & MG_RAW_COORD) Motion_ClearHomed(mask);
        st = Zdt_SendRaw(addr, bytes, len, pdMS_TO_TICKS(10)) ? RB_OK : RB_ERR_BUSY;
    }
    Robot_Unlock();
    return st;
}

RbStatus Robot_ClearProtect(uint8_t mask)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    RbStatus st = Robot_ClearProtect_impl(mask);
    xSemaphoreGive(s_mtx);
    return st;
}

RbStatus Robot_Gripper(uint8_t state, uint16_t time_ms)
{
    static const uint16_t us[3] = { GRIPPER_OPEN_US, GRIPPER_CLOSE_US, GRIPPER_NORMAL_US };
    if (state > 2) return RB_ERR_PARAM;
    return Robot_ServoMove(SERVO_ID_GRIPPER, us[state], time_ms ? time_ms : GRIPPER_MOVE_MS);
}

/* Gripper: luôn được (kể cả khi quỹ đạo / homing chạy). J7 là một khớp: chỉ khi không ai khác đang điều khiển nó. */
RbStatus Robot_ServoMove(uint8_t id, uint16_t pwm_us, uint16_t time_ms)
{
    Robot_Lock();
    RbStatus st = (id == SERVO_ID_J7) ? Motion_Check(MG_A_SERVO_J7, J7_BIT, NULL) : RB_OK;
    if (st == RB_OK) st = Robot_ServoMove_impl(id, pwm_us, time_ms);
    Robot_Unlock();
    return st;
}

/* Chỉ cho task home, khi chuỗi homing / về 0 đang giữ quyền */
RbStatus Robot_SeqMoveJ7(int32_t cdeg, uint16_t time_ms)
{
    Robot_Lock();
    RbStatus st = Robot_ServoMove_impl(SERVO_ID_J7, Robot_J7CdegToPwm(cdeg), time_ms);
    Robot_Unlock();
    return st;
}

RbStatus Robot_ServoTorque(uint8_t id, bool on)
{
    xSemaphoreTake(s_mtx, portMAX_DELAY);
    RbStatus st = Robot_ServoTorque_impl(id, on);
    xSemaphoreGive(s_mtx);
    return st;
}

/* ------------------------------ trạng thái ------------------------------ */
bool Robot_StreamActive(void) { return s_stream_ready; }

bool Robot_IsStreaming(void)
{
    if (Traj_Active()) return true;                /* quỹ đạo có bộ đệm đang chạy */
    TickType_t t = s_last_stream_tick;
    return s_stream_ready && t != 0 &&
           (xTaskGetTickCount() - t) < pdMS_TO_TICKS(ZDT_STREAM_HOLD_MS);
}

int32_t Robot_JointCdeg(uint8_t j)
{
    if (j < NUM_STEPPERS) return Robot_MotorReadToJoint(j, Zdt_State(g_joint_cfg[j].addr)->pos_raw);
    uint16_t pwm = Servo_GetPwm(SERVO_ID_J7);
    return pwm ? Robot_J7PwmToCdeg(pwm) : 0;
}

/* v0.30: góc khớp kèm tuổi của ĐÚNG số đọc đó. J7: vị trí là trung vị các lần đọc / ước lượng khi servo đang chạy (zl_servo.c),
 * tuổi tính từ lần servo trả lời gần nhất. */
int32_t Robot_JointSample(uint8_t j, uint32_t *age_ms)
{
    if (j >= NUM_STEPPERS) { *age_ms = Servo_PosAgeMs(SERVO_ID_J7); return Robot_JointCdeg(j); }
    int32_t raw; TickType_t t;
    bool ok = Zdt_PosSnapshot(g_joint_cfg[j].addr, &raw, &t);
    *age_ms = ok ? (uint32_t)(xTaskGetTickCount() - t) * portTICK_PERIOD_MS : 0xFFFFFFFFu;
    return Robot_MotorReadToJoint(j, raw);
}

uint8_t Robot_ReachedMask(void)
{
    uint8_t m = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (Zdt_State(g_joint_cfg[j].addr)->reached) m |= (uint8_t)(1u << j);
    return m;
}

uint8_t Robot_HomedMask(void)
{
    uint8_t m = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (Zdt_State(g_joint_cfg[j].addr)->homed) m |= (uint8_t)(1u << j);
    return m;
}

uint8_t Robot_OnlineMask(void)
{
    uint8_t m = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (Zdt_IsOnline(g_joint_cfg[j].addr)) m |= (uint8_t)(1u << j);
    if (Servo_IsOnline(SERVO_ID_J7))      m |= J7_BIT;
    if (Servo_IsOnline(SERVO_ID_GRIPPER)) m |= GRIP_BIT;
    return m;
}

static uint8_t *w16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *w32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
    return p + 4;
}

/* Telemetry (little-endian), 92 byte (64 + 16 v0.14 + 4 v0.18 + 8 v0.30):
 *  u32 tick_ms | u8 online_mask | u8 sys_flags | u8 reached_mask | u8 homed_mask
 *  6 x { i32 joint_cdeg | u8 motor_flags | u8 org_flags | u8 last_code | u8 last_status }
 *  i32 j7_cdeg | u16 pwm_servo0 | u16 pwm_servo1
 *  sys_flags: bit0 stream sẵn sàng, bit1 đã từng bus-off, bit2 có khung CAN bị bỏ,
 *             bit3 watchdog PC đã kích, bit4 đang stream (polling đã giảm),
 *             bit5 đang chạy chuỗi homing/park, bit6 đã homing thành công cả 6 khớp,
 *             bit7 đang về 0 (park)                                              */
uint8_t Robot_BuildState(uint8_t *out)
{
    uint8_t *p = out, age[NUM_JOINTS];
    TickType_t t0 = xTaskGetTickCount();
    p = w32(p, (uint32_t)(t0 * portTICK_PERIOD_MS));
    *p++ = Robot_OnlineMask();
    *p++ = (uint8_t)((s_stream_ready ? 0x01 : 0) | (Zdt_BusOffCount() ? 0x02 : 0) |
                     (Zdt_TxDropCount() ? 0x04 : 0) | (App_PcWatchdogTripped() ? 0x08 : 0) |
                     (Robot_IsStreaming() ? 0x10 : 0) | (HomeSeq_IsRunning() ? 0x20 : 0) |
                     (Motion_AllHomed() ? 0x40 : 0) | (HomeSeq_IsParking() ? 0x80 : 0));
    *p++ = Robot_ReachedMask();
    *p++ = Robot_HomedMask();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        const ZdtMotorState *s = Zdt_State(g_joint_cfg[j].addr);
        /* v0.30: tuổi tính theo ĐÚNG mốc tick của gói này; số đọc vừa tới sau mốc đó thì tuổi = 0 */
        int32_t raw; TickType_t tp;
        bool ok = Zdt_PosSnapshot(g_joint_cfg[j].addr, &raw, &tp);
        int32_t a = (int32_t)(t0 - tp);
        age[j] = (!ok || a > 255) ? 255u : (uint8_t)(a < 0 ? 0 : a);
        p = w32(p, (uint32_t)Robot_MotorReadToJoint(j, raw));
        *p++ = s->motor_flags;
        *p++ = s->org_flags;
        *p++ = s->last_code;
        *p++ = s->last_status;
    }
    p = w32(p, (uint32_t)Robot_JointCdeg(J7_INDEX));
    p = w16(p, Servo_GetPwm(0));
    p = w16(p, Servo_GetPwm(1));
    /* ---- phần mở rộng (v0.14, 16 byte): quỹ đạo có bộ đệm + chẩn đoán ---- */
    TrajStatus ts;
    Traj_GetStatus(&ts);
    *p++ = ts.state;
    *p++ = ts.fill;
    p = w16(p, (uint16_t)((ts.underruns > 0xFFFFu) ? 0xFFFFu : ts.underruns));
    p = w32(p, ts.played);
    p = w32(p, ts.next_index);
    p = w16(p, Servo_GetCmd(SERVO_ID_J7));          /* xung J7 đã ra lệnh gần nhất */
    *p++ = App_ResetCause();
    *p++ = (uint8_t)((APP_WATCHDOG_ENABLE ? 0x01 : 0) | (Zdt_State(g_joint_cfg[0].addr)->drv_flags_valid ? 0x02 : 0) |
                     (Mon_FaultPending() ? 0x04 : 0));          /* v0.30: hộp đen đang giữ một sự cố chưa đọc */
    /* ---- phần mở rộng (v0.18, 4 byte): gripper ---- */
    *p++ = Servo_GripState(SERVO_ID_GRIPPER);       /* GRIP_ST_* (zl_servo.h) */
    p = w16(p, Servo_GetCmd(SERVO_ID_GRIPPER));     /* xung gripper đã ra lệnh */
    *p++ = Motion_TlmByte();                        /* v0.29: trạng thái chuyển động + vì sao chưa chạy được quỹ đạo */
    /* ---- phần mở rộng (v0.30, 8 byte): tuổi số đọc J1..J7 (ms, 255 = từ 255 trở lên / chưa có) | ms từ điểm quỹ đạo gần nhất */
    uint32_t a7 = Servo_PosAgeMs(SERVO_ID_J7);
    age[J7_INDEX] = (uint8_t)(a7 > 255u ? 255u : a7);
    memcpy(p, age, NUM_JOINTS); p += NUM_JOINTS;
    *p++ = Mon_CmdAge();
    return (uint8_t)(p - out);
}
