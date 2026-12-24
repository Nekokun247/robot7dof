/**
 * @file    motion.c
 */
#include "motion.h"
#include "app_config.h"
#include "home_seq.h"
#include "monitor.h"
#include "traj.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "FreeRTOS.h"
#include "task.h"

static volatile uint8_t s_homed;               /* bit j: homing + bù lệch + đặt 0 đã xong, driver chưa mất nguồn từ đó */

typedef struct { uint16_t n; uint32_t t_ms; uint8_t act, reason, joints; } Note;
static Note s_rej, s_stop;                     /* lần từ chối / lần firmware tự dừng gần nhất */

static uint32_t now_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

static void note(Note *n, uint8_t act, uint8_t reason, uint8_t joints)
{
    taskENTER_CRITICAL();
    if (n->n < 0xFFFFu) n->n++;
    n->t_ms = now_ms();
    n->act = act; n->reason = reason; n->joints = joints;
    taskEXIT_CRITICAL();
}

static MgIn snapshot(void)
{
    MgIn in = { 0 };
    in.seq     = HomeSeq_IsRunning();
    in.parking = HomeSeq_IsParking();
    in.traj    = Traj_Active();
    in.stopping = Robot_Stopping();
    in.estop   = HomeSeq_EStop();
    in.unarmed = HomeSeq_Unarmed();
#if TRAJ_REQUIRE_J7
    in.j7_ok   = Servo_Usable(SERVO_ID_J7);
#else
    in.j7_ok   = true;
#endif
    in.homed   = s_homed;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        uint8_t addr = g_joint_cfg[j].addr, bit = (uint8_t)(1u << j);
        const ZdtMotorState *s = Zdt_State(addr);
        if (Zdt_IsOnline(addr) && s->pos_valid && !s->coord_check && Zdt_PosAgeMs(addr) <= MOTION_POS_FRESH_MS) in.online |= bit;
        if (Zdt_ReadSign(addr) != 0) in.dir_known |= bit;
    }
    return in;
}

static RbStatus to_status(uint8_t reason)      /* mã trả lời đã có từ trước v0.29: PC cũ vẫn hiểu */
{
    switch (reason) {
    case MG_R_NONE:      return RB_OK;
    case MG_R_SEQ:       return RB_ERR_HOMING;
    case MG_R_TRAJ:
    case MG_R_STOPPING:  return RB_ERR_BUSY;
    case MG_R_NOT_HOMED: return RB_ERR_NOT_HOMED;
    case MG_R_ESTOP:     return RB_ERR_ESTOP;
    default:             return RB_ERR_OFFLINE;
    }
}

RbStatus Motion_Check(MgAct act, uint8_t mask, bool *slow)
{
    MgIn  in = snapshot();
    MgOut o  = mg_check(&in, act, mask);
    if (slow) *slow = o.slow;
    if (o.reason != MG_R_NONE) note(&s_rej, (uint8_t)act, o.reason, o.joints);
    return to_status(o.reason);
}

/* ------------------------------ gốc toạ độ ------------------------------ */
void Motion_SetHomed(uint8_t j)
{
    if (j >= NUM_STEPPERS) return;
    Zdt_PowerMark(g_joint_cfg[j].addr);        /* trước: từ đây driver mất nguồn là bị phát hiện */
    taskENTER_CRITICAL();
    s_homed |= (uint8_t)(1u << j);
    taskEXIT_CRITICAL();
}

void Motion_ClearHomed(uint8_t mask)
{
    taskENTER_CRITICAL();
    s_homed &= (uint8_t)~mask;
    taskEXIT_CRITICAL();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (mask & (1u << j)) Zdt_PowerUnmark(g_joint_cfg[j].addr);
}

uint8_t Motion_HomedMask(void) { return s_homed; }
bool    Motion_AllHomed(void)  { return s_homed == MG_STEPPERS; }

void Motion_NoteStop(MgReason why, uint8_t joints)
{
    note(&s_stop, 0, (uint8_t)why, joints);
    Mon_Trigger(why == MG_R_POWER_LOST ? REC_POWER_LOST : why == MG_R_ESTOP ? REC_STOP : REC_SEQ, joints);     /* v0.30: hộp đen */
}

void Motion_Service(void)
{
    Robot_StopService();                                           /* v0.34: hãm xong thì chốt bằng FE */
    uint8_t lost = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        uint8_t addr = g_joint_cfg[j].addr, bit = (uint8_t)(1u << j);
        if (Zdt_PowerService(addr)) lost |= bit;                   /* driver báo đã mất nguồn */
        /* Driver chưa / không hỗ trợ cờ mất nguồn: mất liên lạc quá ZDT_ONLINE_TIMEOUT_MS là không còn cách nào biết
         * gốc toạ độ có đúng không -> coi như mất. Có cờ thì chờ nó trả lời lại rồi mới kết luận. */
        else if ((s_homed & bit) && Zdt_PowerState(addr) != PM_ARMED && !Zdt_IsOnline(addr)) lost |= bit;
    }
    lost &= s_homed;
    if (!lost) return;
    Motion_ClearHomed(lost);
    Motion_NoteStop(MG_R_POWER_LOST, lost);
    /* Lệnh vị trí tuyệt đối tới driver vừa khởi động lại không còn nghĩa. Dừng cả robot, giữ mô-men (FE); gripper không bị
     * đụng tới để khỏi rơi vật. Huỷ luôn chuỗi homing / park nếu đang chạy. v0.34: dừng tức thì, không hãm êm. */
    Robot_StopNow((uint8_t)(MG_STEPPERS | MG_J7));
}

/* ------------------------------ báo cho PC ------------------------------ */
uint8_t Motion_TlmByte(void)
{
    MgIn in = snapshot();
    return (uint8_t)((uint8_t)mg_state(&in) | (uint8_t)(mg_check(&in, MG_A_TRAJ, 0x7F).reason << 4));
}

static uint8_t *p16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *p32(uint8_t *p, uint32_t v) { p = p16(p, (uint16_t)v); return p16(p, (uint16_t)(v >> 16)); }

/* MOTION_STATUS_LEN byte, little-endian (PC: pc_tool.parse_motion_status):
 *  u8 layout = 1 | u8 fw_minor | u8 fw_patch | u32 uptime_ms
 *  u8 state (MgState) | u8 homed | u8 online | u8 mark_armed | u8 mark_unsup      (bit j = J(j+1))
 *  u8 block_reason | u8 block_joints           vì sao quỹ đạo CHƯA chạy được ngay lúc này (0 = sẵn sàng)
 *  u16 rej_n | u8 rej_act | u8 rej_reason | u8 rej_joints | u32 rej_t_ms          lần từ chối gần nhất
 *  u16 stop_n | u8 stop_reason | u8 stop_joints | u32 stop_t_ms                   lần firmware tự dừng / huỷ quỹ đạo  */
uint8_t Motion_BuildStatus(uint8_t *out)
{
    MgIn  in = snapshot();
    MgOut b  = mg_check(&in, MG_A_TRAJ, 0x7F);
    Note  r, s;
    taskENTER_CRITICAL();
    r = s_rej; s = s_stop;
    taskEXIT_CRITICAL();
    uint8_t armed = 0, unsup = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        uint8_t st = Zdt_PowerState(g_joint_cfg[j].addr);
        if (st == PM_ARMED) armed |= (uint8_t)(1u << j);
        if (st == PM_UNSUP) unsup |= (uint8_t)(1u << j);
    }
    uint8_t *p = out;
    *p++ = 1;
    *p++ = FW_VERSION_MINOR; *p++ = FW_VERSION_PATCH;
    p = p32(p, now_ms());
    *p++ = (uint8_t)mg_state(&in);
    *p++ = in.homed; *p++ = in.online; *p++ = armed; *p++ = unsup;
    *p++ = b.reason; *p++ = b.joints;
    p = p16(p, r.n); *p++ = r.act; *p++ = r.reason; *p++ = r.joints; p = p32(p, r.t_ms);
    p = p16(p, s.n); *p++ = s.reason; *p++ = s.joints; p = p32(p, s.t_ms);
    return (uint8_t)(p - out);
}
