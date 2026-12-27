/**
 * @file    robot.h
 * @brief   Lớp điều khiển khớp: đổi đơn vị khớp <-> motor, kiểm tra giới hạn,
 *          gửi lệnh đồng bộ cho 6 stepper + servo J7 + gripper.
 *
 *  Mọi hàm lệnh (Robot_Move..., Stop, Home...) đều có mutex, gọi được từ nhiều task.
 *
 *  Đơn vị phía máy tính:
 *    - góc khớp      : 0.01°   (int32)
 *    - vận tốc khớp  : 0.1 °/s (uint16)
 *    - gia tốc khớp  : °/s^2   (uint16)
 */
#ifndef ROBOT_H
#define ROBOT_H

#include "app_config.h"
#include <stdbool.h>
#include <stdint.h>

#define NUM_JOINTS          7       /* J1..J7 */
#define J7_INDEX            6

typedef enum {
    RB_OK = 0,
    RB_ERR_LEN,
    RB_ERR_PARAM,
    RB_ERR_LIMIT,
    RB_ERR_BUSY,
    RB_ERR_UNKNOWN,
    RB_ERR_OFFLINE,
    RB_ERR_HOMING,      /* đang chạy chuỗi homing/park: chỉ nhận STOP, CLEAR_PROTECT, lệnh servo */
    RB_ERR_NOT_HOMED,   /* chưa homing thành công: không nhận quỹ đạo (v0.29) và lệnh về 0 */
    RB_ERR_ESTOP        /* v0.35: nút E-STOP đang nhả */
} RbStatus;

void     Robot_Init(void);

/* mask: bit0..5 = J1..J6, bit6 = J7 */
RbStatus Robot_MoveJoints(uint8_t mask, const int32_t pos_cdeg[NUM_JOINTS],
                          const uint16_t vel_x10dps[NUM_JOINTS],
                          const uint16_t acc_dps2[NUM_STEPPERS]);
/* Di chuyển ĐỒNG BỘ: mọi khớp trong mask bắt đầu và về đích cùng lúc.
 * speed_pct: 1..100 (% của vmax/acc trong bảng); min_time_ms: thời gian tối thiểu (0 = nhanh nhất).
 * out_ms: thời gian chuyển động T đã tính. Cần vị trí hiện tại hợp lệ (driver online). */
RbStatus Robot_MoveJointsSync(uint8_t mask, const int32_t pos_cdeg[NUM_JOINTS], uint8_t speed_pct,
                              uint16_t min_time_ms, uint32_t *out_ms);
RbStatus Robot_StreamSetup(const uint16_t vel_x10dps[NUM_STEPPERS],
                           const uint16_t acc_dps2[NUM_STEPPERS]);

RbStatus Robot_Enable(uint8_t mask, bool en);
RbStatus Robot_Stop(uint8_t mask);        /* v0.34: đang chạy thì hãm êm (<= ROBOT_STOP_MAX_MS) rồi chốt; gọi lại khi đang hãm: vô hại */
RbStatus Robot_StopNow(uint8_t mask);     /* FE ngay: driver mất nguồn, sắp nhảy vào bootloader */
bool     Robot_Stopping(void);
void     Robot_StopService(void);         /* gọi đều (<= 20 ms) */
RbStatus Robot_Home(uint8_t mask, uint8_t mode);
RbStatus Robot_SetZero(uint8_t mask);
RbStatus Robot_ClearProtect(uint8_t mask);
RbStatus Robot_ServoMove(uint8_t id, uint16_t pwm_us, uint16_t time_ms);
/* Gripper theo trạng thái: 0 = mở (GRIPPER_OPEN_US), 1 = đóng (GRIPPER_CLOSE_US), 2 = bình thường
 * (GRIPPER_NORMAL_US); time_ms = 0 -> GRIPPER_MOVE_MS */
RbStatus Robot_Gripper(uint8_t state, uint16_t time_ms);
RbStatus Robot_ServoTorque(uint8_t id, bool on);

/* v0.29: xem motion.h. Robot_Lock chỉ dành cho traj.c / home_seq.c / motion.c: giữ quyền từ lúc hỏi tới lúc thực hiện */
void     Robot_Lock(void);
void     Robot_Unlock(void);
void     Robot_ClaimForSequence(void);    /* task home nhận quyền: huỷ quỹ đạo, dừng mọi motor */
RbStatus Robot_SeqMoveJ7(int32_t cdeg, uint16_t time_ms);
RbStatus Robot_ZdtRaw(uint8_t addr, const uint8_t *bytes, uint8_t len);
int32_t  Robot_JointCdeg(uint8_t j);       /* góc khớp đọc về (0.01°) */
int32_t  Robot_JointSample(uint8_t j, uint32_t *age_ms);   /* v0.30: kèm tuổi (ms) của đúng số đọc đó; 0xFFFFFFFF = chưa có */
uint8_t  Robot_OnlineMask(void);
uint8_t  Robot_ReachedMask(void);          /* bit j: khớp j đã nhận 9F kể từ lệnh gần nhất */
uint8_t  Robot_HomedMask(void);           /* bit0..5 stepper, bit6 servo J7, bit7 gripper */
uint8_t  Robot_BuildState(uint8_t *out);   /* đóng gói telemetry (80 byte), trả về số byte */
#define  ROBOT_STATE_MAX  95      /* + 1 byte trạng thái của GET_STATE = PC_MAX_PAYLOAD */

/* Dùng bởi traj.c (quỹ đạo có bộ đệm) */
bool     Robot_InLimit(uint8_t j, int32_t cdeg);
bool     Robot_StreamReady(void);          /* F1 đã được đặt bằng STREAM_SETUP (giữ Robot_Lock khi gọi) */
void     Robot_TrajStart(uint16_t dt_ms);
/* Gửi một điểm (0.01°) tới 6 driver + J7 + gripper; false nếu quỹ đạo đã bị huỷ.
 * t0_cyc (v0.25): lúc task traj thức dậy ở nhịp này (DWT), để đo độ trễ cả lô lệnh tới khi FF vào FIFO phát */
bool     Robot_TrajSendPoint(const int32_t q_cdeg[NUM_JOINTS], uint16_t grip_us, uint32_t t0_cyc);
void     Robot_TrajFinish(void);
/* v0.31: đích 6 khớp bước cho điểm kế tiếp (0.001°), gọi ngay trước Robot_TrajSendPoint */
void     Robot_TrajSetTarget(const int32_t tgt_mdeg[NUM_STEPPERS]);
void     Robot_TrajSetRef(const int32_t x_mdeg[NUM_JOINTS], const int32_t v_mdps[NUM_JOINTS]);   /* v0.34: điểm + tốc độ của nhịp sắp gửi, cho STOP êm */
/* Chốt đúng điểm cuối, gọi khi phiên còn mở: J7 (nếu lệnh cuối là điểm kéo dài), và 6 khớp bước nếu đang gửi đích trước */
void     Robot_TrajSettle(const int32_t q_cdeg[NUM_JOINTS], bool steppers);
uint16_t Robot_StreamAccDps2(uint8_t j);   /* gia tốc F1 đang đặt trong driver, °/s² khớp */
/* J7: điểm quỹ đạo ở trước `steps` nhịp (traj.c gọi ngay trước Robot_TrajSendPoint); period = số nhịp giữa 2 lệnh J7 */
/* J7 trong quỹ đạo (v0.19): đích cdeg (điểm ở trước LEAD), thời gian chạy t_ms, gửi mỗi period điểm */
void     Robot_TrajSetJ7Ahead(int32_t cdeg, uint16_t t_ms, uint8_t period);
uint32_t Robot_TrajTxFailCount(void);

/* Đổi đơn vị (dùng chung, có thể test riêng) */
int32_t  Robot_JointToMotorCmd(uint8_t j, int32_t joint_cdeg);
int32_t  Robot_MotorReadToJoint(uint8_t j, int32_t raw);
uint16_t Robot_JointVelToMotor(uint8_t j, uint16_t vel_x10dps);
uint16_t Robot_JointAccToMotor(uint8_t j, uint16_t acc_dps2);
uint16_t Robot_J7CdegToPwm(int32_t cdeg);
int32_t  Robot_J7PwmToCdeg(uint16_t pwm);

#endif
