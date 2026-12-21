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

#endif /* AUTOREP_H */
