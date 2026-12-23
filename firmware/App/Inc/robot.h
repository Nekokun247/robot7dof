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
    RB_ERR_NOT_HOMED    /* chưa homing thành công: không nhận quỹ đạo (v0.29) và lệnh về 0 */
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
RbStatus Robot_StreamPoint(const int32_t pos_cdeg[NUM_JOINTS], uint16_t j7_time_ms);

RbStatus Robot_Enable(uint8_t mask, bool en);
RbStatus Robot_Stop(uint8_t mask);
RbStatus Robot_Home(uint8_t mask, uint8_t mode);
RbStatus Robot_SetZero(uint8_t mask);
RbStatus Robot_ClearProtect(uint8_t mask);
RbStatus Robot_ServoMove(uint8_t id, uint16_t pwm_us, uint16_t time_ms);
/* Gripper theo trạng thái: 0 = mở (GRIPPER_OPEN_US), 1 = đóng (GRIPPER_CLOSE_US), 2 = bình thường
 * (GRIPPER_NORMAL_US); time_ms = 0 -> GRIPPER_MOVE_MS */
RbStatus Robot_Gripper(uint8_t state, uint16_t time_ms);
RbStatus Robot_ServoTorque(uint8_t id, bool on);

bool     Robot_StreamActive(void);        /* đã STREAM_SETUP, sẵn sàng nhận điểm */
bool     Robot_IsStreaming(void);         /* có điểm stream trong ZDT_STREAM_HOLD_MS gần nhất */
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
typedef struct {
    uint16_t dt_ms;
    uint16_t gain_x100;     /* chỉ chế độ 0 */
    uint8_t  mode;          /* 0 = FB v0.14, 1 = FB nhìn trước, 2 = FD nhìn trước, 3 = F1/FC như v0.13 */
    uint8_t  look;          /* số điểm nhìn trước 1..TRAJ_LOOKAHEAD_MAX */
    uint8_t  fb_pct;        /* bù vòng kín 0..100 % (chế độ 1, 2) */
} TrajParams;

typedef struct {
    uint16_t max_err_cdeg;  /* sai lệch bám lớn nhất (kỳ vọng - đọc về) trong lần chạy, 0.01° khớp */
    uint8_t  max_err_joint; /* khớp có sai lệch lớn nhất (0..5) */
    uint16_t fb_count;      /* số lần áp dụng bù vòng kín */
    uint16_t vcap_count;    /* số lần tốc độ bị chặn ở 2 x vmax (motor không theo kịp quỹ đạo) */
    int16_t  last_err_cdeg[NUM_STEPPERS];   /* sai lệch gần nhất từng khớp */
} TrajTrack;

bool     Robot_InLimit(uint8_t j, int32_t cdeg);
bool     Robot_PrepareTraj(uint8_t mode);  /* giữ Robot_Lock khi gọi. Chế độ 0-2: huỷ STREAM (F1/FC); chế độ 3: cần STREAM_SETUP trước */
void     Robot_TrajStart(const TrajParams *p);   /* lấy vị trí thực hiện tại làm điểm xuất phát */
/* q: điểm phát ở nhịp này; wmin/wmax: nhỏ nhất / lớn nhất của từng khớp bước trong cửa sổ nhìn trước
 * (gồm cả q). false nếu quỹ đạo đã bị huỷ. */
/* t0_cyc (v0.25): lúc task traj thức dậy ở nhịp này (DWT), để đo độ trễ cả lô lệnh tới khi FF vào FIFO phát */
bool     Robot_TrajSendPoint(const int32_t q_cdeg[NUM_JOINTS], const int32_t wmin[NUM_STEPPERS],
                             const int32_t wmax[NUM_STEPPERS], uint16_t grip_us, uint32_t t0_cyc);
void     Robot_TrajFinish(void);
/* v0.31: đích 6 khớp bước cho điểm kế tiếp (0.001°), gọi ngay trước Robot_TrajSendPoint; chỉ chế độ 3 */
void     Robot_TrajSetTarget(const int32_t tgt_mdeg[NUM_STEPPERS]);
/* Chốt đúng điểm cuối, gọi khi phiên còn mở: J7 (nếu lệnh cuối là điểm kéo dài), và 6 khớp bước nếu đang gửi đích trước */
void     Robot_TrajSettle(const int32_t q_cdeg[NUM_JOINTS], bool steppers);
uint16_t Robot_StreamAccDps2(uint8_t j);   /* gia tốc F1 đang đặt trong driver, °/s² khớp */
/* J7: điểm quỹ đạo ở trước `steps` nhịp (traj.c gọi ngay trước Robot_TrajSendPoint); period = số nhịp giữa 2 lệnh J7 */
/* J7 trong quỹ đạo (v0.19): đích cdeg (điểm ở trước LEAD), thời gian chạy t_ms, gửi mỗi period điểm */
void     Robot_TrajSetJ7Ahead(int32_t cdeg, uint16_t t_ms, uint8_t period);
uint16_t Robot_TrajVelX10(uint8_t j, int32_t d_motor, uint16_t dt_ms, uint16_t gain_x100);
uint32_t Robot_TrajTxFailCount(void);
void     Robot_TrajGetTrack(TrajTrack *t);

/* Đổi đơn vị (dùng chung, có thể test riêng) */
int32_t  Robot_JointToMotorCmd(uint8_t j, int32_t joint_cdeg);
int32_t  Robot_JointRelToMotor(uint8_t j, int32_t joint_cdeg);
int32_t  Robot_MotorReadToJoint(uint8_t j, int32_t raw);
bool     Robot_DirKnown(uint8_t mask);           /* đã đọc được chiều driver (1A) của mọi khớp trong mask */
uint16_t Robot_JointVelToMotor(uint8_t j, uint16_t vel_x10dps);
uint16_t Robot_JointAccToMotor(uint8_t j, uint16_t acc_dps2);
uint16_t Robot_J7CdegToPwm(int32_t cdeg);
int32_t  Robot_J7PwmToCdeg(uint16_t pwm);

#endif
