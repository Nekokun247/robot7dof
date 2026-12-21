/**
 * @file    autorep.h
 * @brief   v0.25: quyết định khi nào gửi lại lệnh "driver tự gửi vị trí" (0x11) cho một khớp.
 *          Mã thuần, test trên máy tính bằng firmware/tests/test_autorep.c.
 *
 *  Gọi autorep_should_send() mỗi lần ghé khớp đó (want = cấu hình muốn driver tự gửi, alive = đang thấy driver
 *  tự gửi):
 *   - driver offline: không làm gì;
 *   - want == alive (đúng như mong muốn): không làm gì, xoá số lần thất bại;
 *   - ngược lại (muốn bật mà chưa thấy báo cáo, hoặc muốn tắt mà driver vẫn gửi): gửi lệnh 0x11 với chu kỳ
 *     mong muốn (0 = tắt), nhưng không dày hơn retry_ms; sau retry_max lần liền vẫn chưa đúng thì giãn ra
 *     retry_slow_ms (driver không hỗ trợ / firmware cũ: chỉ tốn 1 khung mỗi retry_slow_ms).
 *  So sánh thời gian bằng hiệu có dấu nên đúng khi bộ đếm ms quay vòng.
 */
#ifndef AUTOREP_H
#define AUTOREP_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t next_try_ms;   /* sớm nhất được gửi lại */
    uint8_t  fails;         /* số lần gửi liền mà vẫn chưa thấy báo cáo */
} AutoRepJoint;

/* Đặt lại (khi đổi cấu hình): cho phép gửi ngay lần ghé tới */
static inline void autorep_reset(AutoRepJoint *a, uint32_t now_ms)
{
    a->next_try_ms = now_ms;
    a->fails = 0;
}

static inline bool autorep_should_send(AutoRepJoint *a, uint32_t now_ms, bool want, bool online, bool alive,
                                       uint32_t retry_ms, uint32_t retry_slow_ms, uint8_t retry_max)
{
    if (!online) return false;
    if (want == alive) { a->fails = 0; return false; }
    if ((int32_t)(now_ms - a->next_try_ms) < 0) return false;
    if (a->fails < 255u) a->fails++;
    a->next_try_ms = now_ms + ((a->fails >= retry_max) ? retry_slow_ms : retry_ms);
    return true;
}

/* ---- v0.25.1: bảo vệ "tự tắt khi lỗi CAN kéo dài" ----
 * Số đo trên robot (22/12/2026, soak --hold 2 phút với auto 0 / 10 / 20): mỗi lần bắt đầu giữ tư thế có MỘT
 * loạt 16..20 lỗi CAN rồi bus sạch suốt 2 phút, xảy ra cả khi TẮT tự gửi. Bảo vệ v0.25 (> 20 lỗi trong 1 s hoặc
 * TEC >= 96 tại mốc kiểm tra) đã tắt nhầm chế độ tự gửi vì loạt lỗi này.
 * Cách mới: chỉ tắt khi có lỗi trong nwin cửa sổ window_ms LIÊN TIẾP trong lúc đang bật tự gửi. Một loạt lỗi
 * ngắn chạm tối đa 2 cửa sổ (nếu rơi đúng mốc), nên không làm tắt; lỗi do tự gửi gây ra (xảy ra đều theo chu kỳ
 * báo cáo) thì có mặt ở mọi cửa sổ. Không dùng TEC tức thời: TEC chỉ phản ánh vài trăm khung gần nhất. */
typedef struct {
    uint32_t t0_ms;     /* đầu cửa sổ hiện tại */
    uint32_t e0;        /* tổng lỗi lúc đầu cửa sổ */
    uint8_t  streak;    /* số cửa sổ liên tiếp có lỗi */
    uint8_t  init;
} AutoTrip;

/* err_total: bộ đếm lỗi chỉ tăng (cho phép quay vòng u32). Trả về true khi phải tắt tự gửi. */
static inline bool autotrip_step(AutoTrip *t, uint32_t now_ms, uint32_t err_total, bool auto_on,
                                 uint32_t window_ms, uint8_t nwin)
{
    if (!t->init) { t->init = 1; t->t0_ms = now_ms; t->e0 = err_total; t->streak = 0; return false; }
    if ((uint32_t)(now_ms - t->t0_ms) < window_ms) return false;
    bool bad = (uint32_t)(err_total - t->e0) != 0u;
    t->t0_ms = now_ms;
    t->e0 = err_total;
    if (!auto_on || !bad) { t->streak = 0; return false; }
    if (t->streak < 255u) t->streak++;
    if (t->streak >= nwin) { t->streak = 0; return true; }
    return false;
}

#endif /* AUTOREP_H */
