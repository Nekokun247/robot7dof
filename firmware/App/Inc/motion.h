/**
 * @file    motion.h
 * @brief   v0.29: điều phối chuyển động - nơi duy nhất trả lời "ai được ra lệnh cho robot lúc này" (motion_gate.h) và giữ
 *          sự thật "khớp nào đã homing, gốc toạ độ còn đúng không" (power_mark.h).
 *
 *  Quy tắc gọi: Motion_Check() phải gọi khi đang giữ mutex của lớp robot (Robot_Lock), và lệnh phải được đưa vào hàng đợi
 *  CAN trước khi nhả mutex. Mọi hàm khác gọi được từ task bất kỳ.
 */
#ifndef MOTION_H
#define MOTION_H

#include "motion_gate.h"
#include "robot.h"

/* Xin quyền. RB_OK = được (slow != NULL: *slow = chỉ được chạy ở tốc độ jog chậm). Từ chối thì được ghi lại cho PC. */
RbStatus Motion_Check(MgAct act, uint8_t mask, bool *slow);

void     Motion_SetHomed(uint8_t j);           /* khớp j (0..5) vừa đặt 0 xong: đánh dấu + đặt cờ mất nguồn trên driver */
void     Motion_ClearHomed(uint8_t mask);      /* gốc toạ độ của các khớp này không còn đúng */
uint8_t  Motion_HomedMask(void);
bool     Motion_AllHomed(void);

void     Motion_NoteStop(MgReason why, uint8_t joints);   /* firmware tự dừng / huỷ quỹ đạo: ghi lý do cho PC */
void     Motion_Service(void);                 /* PollTask gọi mỗi vòng: driver mất nguồn -> bỏ homing, dừng robot */

uint8_t  Motion_TlmByte(void);                 /* telemetry byte 83: 4 bit thấp MgState, 4 bit cao lý do chưa chạy được */
#define  MOTION_STATUS_LEN  31
uint8_t  Motion_BuildStatus(uint8_t *out);     /* trả lời lệnh MOTION_STATUS (0x2D) */

#endif /* MOTION_H */
