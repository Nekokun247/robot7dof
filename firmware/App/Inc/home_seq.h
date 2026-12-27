/**
 * @file    home_seq.h
 * @brief   Nút START / E-STOP (loại tự giữ) + chuỗi homing + chuỗi về 0 (park).
 *
 *  Nút NO nối chân START_BTN với GND, nên nhả nút, đứt dây hay tuột giắc đều là E-STOP (v0.35):
 *    NHẢ (mở liên tục ESTOP_OPEN_MS)   -> dừng mọi chuyển động (đang chạy: hãm êm; đang homing / về 0: dừng ngay), rồi KHOÁ: không ai
 *                                         ra lệnh chuyển động được, kể cả PC. Motor vẫn giữ lực. Không bao giờ làm robot chạy.
 *    NHẤN (đóng liên tục START_HOLD_MS) -> mở khoá, và:
 *        chưa homing, lần nhả trước robot đang ĐỨNG YÊN  -> chạy chuỗi homing
 *        lần nhả trước là dừng khẩn (robot ĐANG CHẠY)    -> chỉ mở khoá. Muốn homing thì nhả rồi nhấn lại
 *        đã homing                                        -> chỉ mở khoá
 *  Lúc cấp nguồn robot không bao giờ tự chạy. Nút đang NHẤN sẵn: không khoá. Đang NHẢ sẵn: CHỜ (v0.35.1), tới lần nhấn đầu tiên:
 *    - được jog từ PC (15 % tốc độ vì chưa homing) để đưa tay về tư thế chờ homing; chưa được homing từ PC, chưa được chạy quỹ đạo
 *    - nút đang nhả nên không nhả ra để dừng được: NHẤN lúc robot đang chạy là dừng (30 ms), không homing
 *  Máy tính cũng điều khiển được bằng lệnh HOME_SEQ (1 homing, 2 park, 0 huỷ) khi nút đang nhấn.
 *  Đây là dừng bằng phần mềm trên MCU: không cần PC, nhưng cần MCU và bus CAN còn sống. Không thay được cầu dao cắt nguồn.
 *
 *  Park: dừng chuyển động đang dở, rồi lần lượt từng khớp theo PARK_ORDER chạy
 *  tuyệt đối về góc khớp 0 (tốc độ = PARK_SPEED_PCT % vmax/acc), chờ "FD + 9F",
 *  cuối cùng J7 về 0° (nếu PARK_J7). Gripper không bị điều khiển.
 *
 *  "Đã homing chưa" do motion.c giữ (Motion_AllHomed), không phải ở đây: có thể mất hiệu lực sau khi homing xong.
 *
 *  Homing (thứ tự HOME_ORDER, mặc định J4, J6, J2 rồi J1, J3, J5):
 *
 *  Trình tự (lần lượt theo HOME_ORDER, khớp sau chỉ chạy khi khớp trước xong):
 *    0. (v0.29) Huỷ quỹ đạo đang chạy, dừng mọi motor (Robot_ClaimForSequence).
 *    1. Chờ HOME_START_DELAY_MS, rồi đưa J7 về 0° (HOME_J7_FIRST; bỏ qua nếu J7 không trả lời).
 *    2. Enable driver, gửi 9A (chế độ home_mode của khớp).
 *    3. Chờ home xong: "9A + 9F" / 12 / 22 của driver, hoặc (v0.27) MCU kết luận từ cờ Org_SF + motor đứng yên
 *       (done_detect.h) khi driver không gửi 9F (Response = Receive). Lỗi: 9E, E2/EE, không chạy, quá giờ.
 *    4. Nếu home_offset_motor_cdeg != 0: chờ HOME_SETTLE_MS (3 s), rồi trục motor quay tương đối
 *       đúng góc đó (FD, mode 02, HOME_OFFSET_RPM_X10), chờ "FD + 9F" hoặc motor đứng yên ở đích.
 *    5. Gửi 0A: vị trí hiện tại = 0 motor (= zero_offset_cdeg của khớp), rồi đặt cờ mất nguồn trên driver (v0.29).
 *  Có lỗi ở bất kỳ bước nào: huỷ home (9C), dừng mọi motor, báo lỗi về PC.
 *  Lệnh STOP từ máy tính huỷ chuỗi bất cứ lúc nào.
 */
#ifndef HOME_SEQ_H
#define HOME_SEQ_H

#include "robot.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    HS_IDLE = 0,
    HS_DELAY,        /* đã kích, đang chờ HOME_START_DELAY_MS */
    HS_HOMING,       /* khớp đang về home (9A) */
    HS_OFFSET,       /* khớp đang chạy bù lệch */
    HS_ZERO,         /* đang đặt lại vị trí 0 (0A) */
    HS_JOINT_DONE,   /* một khớp xong (sự kiện) */
    HS_DONE,         /* cả 6 khớp xong */
    HS_FAILED,
    HS_ABORTED,
    HS_PARK_START,   /* bắt đầu về 0 */
    HS_PARK_MOVE,    /* một khớp đang về 0 */
    HS_PARK_DONE     /* mọi khớp đã về 0 */
} HomeSeqState;

typedef enum {
    HS_ERR_NONE = 0,
    HS_ERR_OFFLINE,      /* driver không phản hồi */
    HS_ERR_TIMEOUT,      /* quá home_timeout_s / thời gian bù lệch */
    HS_ERR_HOME_FAIL,    /* driver báo 9E */
    HS_ERR_REJECTED,     /* driver báo E2/EE (sai tham số, đang bảo vệ...) */
    HS_ERR_ZERO,         /* không nhận được xác nhận lệnh 0A */
    HS_ERR_NOT_HOMED,    /* (không còn dùng từ v0.29: từ chối trả thẳng bằng RbStatus) */
    HS_ERR_BUSY,         /* (không còn dùng từ v0.29) */
    HS_ERR_NO_MOTION     /* v0.25: lệnh chạy đã gửi nhưng motor không nhúc nhích (driver bỏ qua lệnh / bị kẹt);
                          * với Response = Reached driver không báo E2 nên trước đây chỉ lộ ra khi hết giờ */
} HomeSeqError;

void HomeSeq_Init(void);           /* tạo task, gọi trong App_Init */
RbStatus HomeSeq_Request(void);      /* bắt đầu homing (từ PC). RB_ERR_HOMING: đang chạy một chuỗi */
RbStatus HomeSeq_RequestPark(void);  /* về 0 (từ PC). RB_ERR_NOT_HOMED: chưa homing */
void HomeSeq_Abort(void);          /* huỷ (gọi từ Robot_Stop) */

bool         HomeSeq_IsRunning(void);       /* đang chạy homing HOẶC park */
bool         HomeSeq_IsParking(void);
bool         HomeSeq_Unarmed(void);         /* v0.35.1: chưa nhấn nút lần nào từ lúc cấp nguồn */
bool         HomeSeq_EStop(void);           /* v0.35: nút đang nhả, mọi chuyển động bị khoá */
HomeSeqState HomeSeq_State(void);
uint8_t      HomeSeq_Joint(void);          /* khớp đang xử lý: 1..6, 0 = không */

#endif
