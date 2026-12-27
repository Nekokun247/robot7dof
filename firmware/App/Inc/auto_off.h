/**
 * @file    auto_off.h
 * @brief   Khi nào gửi lệnh TẮT chế độ "driver tự gửi vị trí" (0x11, chu kỳ 0) cho một driver.
 *          Mã thuần, test trên máy tính bằng firmware/tests/test_auto_off.c.
 *
 *  Driver tự gửi thì va chạm cùng ID với lệnh của MCU (xem can_sched.h), nên không driver nào được phép tự gửi:
 *   - lần đầu (lúc khởi động): gửi cho mọi driver đang online;
 *   - về sau: chỉ gửi khi THẤY driver đó đang tự gửi, không dày hơn retry_ms.
 *  v0.33: thay autorep.h (v0.25: bật / tắt / tự tắt khi lỗi). So sánh thời gian bằng hiệu có dấu: đúng khi ms quay vòng.
 */
#ifndef AUTO_OFF_H
#define AUTO_OFF_H

#include <stdbool.h>
#include <stdint.h>

typedef struct { uint32_t next_ms; } AutoOff;

static inline bool auto_off_should_send(AutoOff *a, uint32_t now_ms, bool first, bool online, bool talking, uint32_t retry_ms)
{
    if (!online) { if (first) a->next_ms = now_ms; return false; }
    if (!first && (!talking || (int32_t)(now_ms - a->next_ms) < 0)) return false;
    a->next_ms = now_ms + retry_ms;
    return true;
}

#endif /* AUTO_OFF_H */
