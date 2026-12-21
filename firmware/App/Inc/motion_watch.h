/**
 * @file    motion_watch.h
 * @brief   v0.25: phát hiện nhanh lệnh chuyển động bị driver bỏ qua (homing / bù lệch / park).
 *          Mã thuần, test trên máy tính bằng firmware/tests/test_motion_watch.c.
 *
 *  Vì sao: với Response = Reached (giảm tải CAN), driver ZDT KHÔNG còn báo E2 khi từ chối lệnh FD / 9A
 *  (đã thử trên robot 21/12/2026). Trước đây lệnh bị từ chối chỉ lộ ra khi hết thời gian chờ (tới 60 s).
 *
 *  Cách làm: lúc gửi lệnh, ghi vị trí motor pos0. Sau grace_ms, nếu có một số đọc vị trí MỚI (lấy sau mốc
 *  t0 + grace_ms) mà motor vẫn chưa đi được min_move, và driver không báo cờ "đang chạy" (vd. cờ homing)
 *  -> coi như lệnh không được thực hiện. Thấy motor chuyển động (hoặc cờ bận) lần nào là thôi theo dõi.
 *  Không có số đọc mới (driver offline) thì không kết luận: để thời gian chờ thông thường xử lý.
 */
#ifndef MOTION_WATCH_H
#define MOTION_WATCH_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int32_t  pos0;
    uint32_t t0_ms;
    uint32_t grace_ms;
    uint32_t min_move;      /* đơn vị của số đọc vị trí (0.01° trục motor) */
    uint8_t  armed;
} MotionWatch;

static inline void mw_arm(MotionWatch *w, int32_t pos0, uint32_t now_ms, uint32_t grace_ms, uint32_t min_move)
{
    w->pos0 = pos0; w->t0_ms = now_ms; w->grace_ms = grace_ms; w->min_move = min_move ? min_move : 1u; w->armed = 1;
}

static inline void mw_disarm(MotionWatch *w) { w->armed = 0; }

/* pos: số đọc vị trí mới nhất, pos_ms: lúc nhận số đọc đó; busy: driver báo đang chạy (cờ đã đọc SAU t0).
 * Trả về 1 = KHÔNG thấy chuyển động (lệnh bị bỏ qua); 0 = chưa kết luận / đã thấy chuyển động. */
static inline int mw_eval(MotionWatch *w, uint32_t now_ms, int32_t pos, uint32_t pos_ms, bool busy)
{
    if (!w->armed) return 0;
    int64_t d = (int64_t)pos - (int64_t)w->pos0;
    if (d < 0) d = -d;
    if ((uint64_t)d >= w->min_move || busy) { w->armed = 0; return 0; }     /* đã chạy */
    if ((uint32_t)(now_ms - w->t0_ms) < w->grace_ms) return 0;
    if ((int32_t)(pos_ms - (w->t0_ms + w->grace_ms)) < 0) return 0;          /* chưa có số đọc đủ mới */
    w->armed = 0;
    return 1;
}

#endif /* MOTION_WATCH_H */
