/**
 * @file    power_mark.h
 * @brief   v0.29: phát hiện driver ZDT đã mất nguồn / khởi động lại, bằng cờ Oac_TF của chính driver. Thuần C.
 *
 *  Manual X42S V1.1.0: 5.6.3 lệnh "50 01" đặt cờ = 1; mất nguồn rồi có lại thì cờ tự về 0. 5.5.15: cờ là bit 7 của byte
 *  trạng thái motor (3A / 3C) - byte mà MCU vốn đã đọc định kỳ, nên không tốn thêm băng thông CAN. Cờ không được lưu vào
 *  bộ nhớ của driver (không phải ghi cấu hình).
 *
 *  Vì sao cần: gốc toạ độ do homing đặt mất khi driver mất nguồn, nhưng MCU vẫn tưởng "đã homing". Chỉ nhìn "mất liên
 *  lạc > 1 s" là không đủ: sụt nguồn ngắn không bị thấy, còn lỏng dây CAN (nguồn vẫn còn) lại bị bắt homing oan.
 *
 *  Chỉ kết luận MẤT khi đã từng thấy cờ = 1 rồi thấy cờ = 0 ở PM_CONFIRM lần đọc liền nhau. Driver không nhận lệnh 50
 *  -> PM_UNSUP, người dùng module dựa vào mất liên lạc (motion.c).
 */
#ifndef POWER_MARK_H
#define POWER_MARK_H

#include <stdbool.h>
#include <stdint.h>

#define PM_FLAG        0x80u         /* Oac_TF trong byte trạng thái motor */
#define PM_CONFIRM     2u
#define PM_RETRY_MS    500u          /* > 2 lần đọc cờ khi rảnh (50 ms) và khi chạy quỹ đạo (~120 ms) */
#define PM_TRIES       4u

typedef enum { PM_OFF = 0, PM_WAIT, PM_ARMED, PM_UNSUP } PmState;
typedef enum { PM_EV_NONE = 0, PM_EV_REREAD, PM_EV_LOST } PmEvent;

typedef struct {
    uint8_t  st;                     /* PmState */
    uint8_t  miss;
    uint8_t  tries;
    uint32_t t_ms;                   /* lúc gửi "50 01" gần nhất */
} PwrMark;

static inline void pm_off(PwrMark *m)   { m->st = PM_OFF; m->miss = 0; m->tries = 0; }
static inline void pm_start(PwrMark *m, uint32_t now_ms) { m->st = PM_WAIT; m->miss = 0; m->tries = 1; m->t_ms = now_ms; }
static inline void pm_reject(PwrMark *m) { if (m->st == PM_WAIT) m->st = PM_UNSUP; }      /* driver trả E2 / EE */

/* Mỗi lần nhận byte trạng thái motor */
static inline PmEvent pm_on_flags(PwrMark *m, uint8_t motor_flags)
{
    bool set = (motor_flags & PM_FLAG) != 0;
    if (m->st == PM_WAIT || m->st == PM_UNSUP) {
        if (set) { m->st = PM_ARMED; m->miss = 0; }
        return PM_EV_NONE;
    }
    if (m->st != PM_ARMED) return PM_EV_NONE;
    if (set) { m->miss = 0; return PM_EV_NONE; }
    if (++m->miss < PM_CONFIRM) return PM_EV_REREAD;
    pm_off(m);
    return PM_EV_LOST;
}

/* Gọi định kỳ. true = cần gửi lại "50 01" */
static inline bool pm_tick(PwrMark *m, uint32_t now_ms)
{
    if (m->st != PM_WAIT || (uint32_t)(now_ms - m->t_ms) < PM_RETRY_MS) return false;
    if (m->tries >= PM_TRIES) { m->st = PM_UNSUP; return false; }
    m->tries++;
    m->t_ms = now_ms;
    return true;
}

#endif /* POWER_MARK_H */
