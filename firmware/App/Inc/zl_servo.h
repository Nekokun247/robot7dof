/**
 * @file    zl_servo.h
 * @brief   Servo bus Zhongling (ZP series) qua USART2, giao thức chuỗi ASCII:
 *          "#000P1500T1000!"  (ID 3 chữ số, xung 4 chữ số us, thời gian 4 chữ số ms)
 *
 *  Task Servo tuần tự: gửi lệnh trong hàng đợi, khi rảnh thì luân phiên đọc
 *  vị trí (#iiiPRAD!) từng servo và chờ phản hồi "#iiiPdddd!".
 */
#ifndef ZL_SERVO_H
#define ZL_SERVO_H

#include "app_config.h"
#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define SERVO_BROADCAST_ID  255
#define SERVO_RAW_MAX       48

typedef void (*ServoReplyHook)(const char *s, uint8_t len);

void     Servo_Init(void);
void     Servo_SetReplyHook(ServoReplyHook hook);

bool     Servo_Move(uint8_t id, uint16_t pwm_us, uint16_t time_ms);
bool     Servo_Torque(uint8_t id, bool on);           /* PULR / PULK */
bool     Servo_Stop(uint8_t id);                       /* PDST */
bool     Servo_SendRaw(const char *s, uint8_t len);    /* chuỗi ASCII bất kỳ */

uint16_t Servo_GetPwm(uint8_t id);                     /* trung vị các lần đọc gần nhất; 0 nếu chưa đọc được */
uint16_t Servo_GetPwmLast(uint8_t id);                 /* lần đọc cuối cùng (chưa lọc) */
uint32_t Servo_PosAgeMs(uint8_t id);                   /* v0.30: ms từ lần servo trả lời gần nhất; 0xFFFFFFFF = chưa có */
uint16_t Servo_GetCmd(uint8_t id);                     /* xung đã ra lệnh gần nhất (0 = chưa) */

/* Điểm quỹ đạo: "hộp thư" giữ điểm MỚI NHẤT, task servo gửi ngay (không xếp hàng sau lệnh khác,
 * không hiệu chỉnh). Hết điểm quá SERVO_STREAM_HOLD_MS (hoặc gọi Servo_StreamEnd) -> hiệu chỉnh 1 lần. */
bool     Servo_StreamTarget(uint8_t id, uint16_t pwm_us, uint16_t time_ms);
void     Servo_StreamEnd(uint8_t id);
void     Servo_StreamKeepAlive(uint8_t id);                /* giữ "đang quỹ đạo" khi J7 đứng yên */
/* robot.c gọi ngay sau mỗi lệnh J7 của quỹ đạo: bus rảnh quiet_ms tới lệnh kế tiếp -> task servo
 * được đọc gripper trong khe này (không bao giờ chen vào lúc J7 sắp nhận lệnh) */
void     Servo_StreamSlot(uint16_t quiet_ms);
uint32_t Servo_SlotReads(void);

/* Trạng thái gripper suy ra từ lệnh gần nhất + vị trí đọc về */
enum {
    GRIP_ST_UNKNOWN = 0,    /* offline / chưa đọc được */
    GRIP_ST_MOVING  = 1,    /* đang chạy (chưa hết thời gian + ổn định) */
    GRIP_ST_OPEN    = 2,    /* mở hoàn toàn (GRIPPER_OPEN_US) */
    GRIP_ST_CLOSED  = 3,    /* đóng hoàn toàn, KHÔNG có vật */
    GRIP_ST_NORMAL  = 4,    /* bình thường (GRIPPER_NORMAL_US) */
    GRIP_ST_HOLDING = 5,    /* đang đóng nhưng dừng sớm: KẸP ĐƯỢC VẬT */
    GRIP_ST_OTHER   = 6,    /* đứng đúng lệnh, nhưng lệnh không phải 3 trạng thái trên */
    GRIP_ST_BLOCKED = 7,    /* không tới được đích khi đang mở / không rõ lý do */
};
uint8_t  Servo_GripState(uint8_t id);
uint32_t Servo_TimeoutCount(void);                     /* số lần đọc vị trí không có trả lời */
uint32_t Servo_TrimCount(void);
bool     Servo_IsOnline(uint8_t id);
bool     Servo_IsLost(uint8_t id);                     /* v0.28: >= SERVO_LOST_MISSES lần đọc liền không trả lời. Chỉ tính lúc servo
                                                        * đáng lẽ đứng yên (đang chạy, servo có thể im lặng mà vẫn chạy đúng) */
bool     Servo_Usable(uint8_t id);                     /* v0.28.1: đã từng trả lời và không ở trạng thái chết */

/* v0.28: sức khoẻ bus servo (LINK_DIAG trang 6) */
typedef struct {
    uint32_t reads_ok, reads_miss;     /* số lần PRAD có / không trả lời */
    uint32_t lost_ms_max;              /* lần mất liên lạc dài nhất (kể cả lần đang mất) */
    uint32_t reply_max_us, reply_mean_us; /* từ lúc phát PRAD tới lúc nhận đủ trả lời (gồm thời gian truyền ~1.7 ms) */
    uint16_t miss_run;                 /* số lần liên tiếp không trả lời hiện tại */
    uint16_t lost_n;                   /* số lần mất liên lạc (>= SERVO_OFFLINE_MISSES) */
    uint16_t resend;                   /* v0.28.1: số lần gửi lại vì servo không nhúc nhích */
    uint16_t stream_miss;              /* v0.28.1: số lần không trả lời trong lúc servo đang chạy (không tính là mất) */
} ServoHealth;
typedef struct {
    uint32_t frames, echo_bad;         /* khung MCU đã phát; khung không thấy / sai echo */
    uint32_t reinit, late;             /* số lần khởi tạo lại USART2; trả lời tới khi không ai chờ */
    uint8_t  rx_level, echo_on;        /* mức chân RX lúc này (rảnh = 1); kiểm tra echo đang bật */
    ServoHealth s[NUM_SERVOS];
} ServoBusHealth;
void     Servo_GetHealth(ServoBusHealth *o);
void     Servo_ClearHealth(void);
/* Giới hạn xung của từng servo: lệnh move và phần hiệu chỉnh đều bị kẹp trong khoảng này */
void     Servo_SetLimits(uint8_t id, uint16_t min_us, uint16_t max_us);

/* ---- v0.19: cấu hình chỉnh được khi đang chạy (lệnh PC SERVO_CFG 0x26), không lưu flash ---- */
#define SERVO_CFG_ECHO      0x01    /* kiểm tra echo + gửi lại lệnh hỏng */
#define SERVO_CFG_LEARN     0x02    /* học phần bù theo chiều */
typedef struct {
    uint16_t period_ms;     /* J7 trong quỹ đạo: chu kỳ gửi lệnh           (20..500)        */
    uint16_t lead_ms;       /* J7 trong quỹ đạo: đích ở trước bao xa       (period..1000)   */
    uint16_t t_ms;          /* J7 trong quỹ đạo: T của lệnh, 0 = bằng lead (0, 20..1500)    */
    uint8_t  trim_mask;     /* bit0 J7, bit1 gripper                                          */
    uint8_t  trim_tol_us;   /* 1..20                                                          */
    uint8_t  trim_max_us;   /* 0..60                                                          */
    uint8_t  flags;         /* SERVO_CFG_*                                                    */
} ServoCfg;
const ServoCfg *Servo_GetCfg(void);
bool     Servo_SetCfg(const ServoCfg *c);              /* false nếu giá trị ngoài khoảng */
/* Báo cáo cho PC: cfg (10 B) + echo_ok, echo_bad, resend, trim, trim_block, read_timeout, uart_err
 * (7 x u32) + echo_on (u8) + bias J7 xuống/lên, gripper xuống/lên (4 x i8)  = 43 byte */
#define SERVO_REPORT_LEN    43
uint8_t  Servo_BuildReport(uint8_t *out);

/* ---- v0.20: nhật ký sự kiện servo (RAM, vòng 32 mục) ---- */
enum {
    SVEV_OFFLINE = 1,   /* a = xung lệnh, b = lần đọc cuối                         */
    SVEV_ONLINE  = 2,   /* a = thời gian mất liên lạc (ms, tối đa 32767), b = vị trí đọc */
    SVEV_RESTORE = 3,   /* tự gửi lại lệnh cuối: a = xung lệnh, b = vị trí đọc       */
    SVEV_FOLLOW  = 4,   /* không bám lệnh (trong quỹ đạo): a = xung lệnh lúc đó, b = vị trí đọc */
    SVEV_BLOCKED = 5,   /* sau khi chạy xong còn lệch > SERVO_TRIM_BLOCK_US: a = đích, b = vị trí */
    SVEV_TXFAIL  = 6,   /* lệnh vẫn hỏng sau khi gửi lại: a = xung lệnh, b = số lần gửi  */
    SVEV_ECHOOFF = 7,   /* không thấy echo -> tắt kiểm tra echo                       */
    SVEV_REINIT  = 8,   /* v0.28: mất echo liên tiếp -> khởi tạo lại USART2: a = mức chân RX lúc đó, b = lần thứ mấy */
    SVEV_LOST    = 9,   /* v0.28: SERVO_LOST_MISSES lần đọc liền không trả lời: a = khung MCU vẫn có echo (1/0), b = 1 nếu CẢ HAI servo cùng chết */
    SVEV_RESEND  = 11,  /* v0.28.1: servo không nhúc nhích sau lệnh -> gửi lại: a = đích, b = vị trí */
    SVEV_NORESTORE = 10,/* v0.28: sống lại sau khi mất quá lâu, không tự chạy về lệnh cũ: a = lệnh cũ, b = vị trí đọc */
};
typedef struct { uint32_t t_ms; uint8_t id, type; int16_t a, b; } ServoEvt;
/* Đóng gói cho PC: u32 now_ms, u8 tổng số sự kiện đã ghi (bão hòa 255), u8 số mục trả về (<= 8),
 * rồi các mục từ cũ tới mới bắt đầu ở thứ tự `from` (0 = cũ nhất còn giữ): u32 t, u8 id, u8 type,
 * i16 a, i16 b (10 B). clear: xóa nhật ký sau khi đọc. */
uint8_t  Servo_BuildLog(uint8_t from, bool clear, uint8_t *out);

/* Gọi từ callback HAL */
void     Servo_UartRxEvent(uint16_t pos);
void     Servo_UartTxCplt(void);
void     Servo_UartError(void);
UART_HandleTypeDef *Servo_Huart(void);

/* v0.24: bộ đếm lỗi UART của bus servo (LINK_DIAG) */
#include "uart_dma.h"
void Servo_GetUartStats(UartDmaStats *s);
void Servo_ClearUartStats(void);

#endif
