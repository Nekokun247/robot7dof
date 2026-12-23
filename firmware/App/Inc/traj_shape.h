/**
 * @file    traj_shape.h
 * @brief   v0.31: làm mượt điểm quỹ đạo và tính đích gửi trước cho driver (chế độ 3, F1/FC). Không phụ thuộc phần cứng.
 *
 *  Driver chạy hình thang tới từng điểm FC nên chỉ giữ được tốc độ v khi đích còn cách nó đúng quãng hãm v²/(2a), a = gia tốc F1.
 *  Gửi thẳng điểm quỹ đạo thì driver phải tụt lại đúng quãng đó (đo trên robot 23/12/2026: sai số thô = v²/(2a) + 0.019·v, khớp
 *  tới ~0.01° ở 4 mức gia tốc). Gửi đích = điểm + v²/(2a) thì hết phần tụt, nên hạ được gia tốc F1. Nhấp nhô tốc độ giữa hai
 *  điểm là a·dt/2: gia tốc F1 thấp hơn bao nhiêu thì rung và ồn giảm bấy nhiêu.
 *
 *  Điểm trên dây tròn 0.01°, tức 1 °/s ở dt 10 ms, nên v và vị trí lấy từ khớp bình phương tối thiểu (Savitzky-Golay bậc 2) trên
 *  2h + 1 điểm quanh điểm đang phát, đơn vị 0.001°.
 */
#ifndef TRAJ_SHAPE_H
#define TRAJ_SHAPE_H

#include <stdint.h>

#define SHAPE_H_MAX        4        /* nửa cửa sổ lớn nhất: 9 điểm */
#define SHAPE_LEAD_MAX     15000    /* 0.001°: trần quãng gửi trước (robot chỉ tụt lại như cũ nếu chạm trần) */
#define SHAPE_BACK_DPS     2        /* °/s: đích lùi NGƯỢC chiều chạy không nhanh hơn mức này */

typedef struct { int32_t x, v; } ShapePt;           /* 0.001° ; 0.001°/s */

static inline int32_t shape_div(int64_t a, int64_t b)       /* chia làm tròn, b > 0 */
{
    return (int32_t)((a >= 0) ? (a + b / 2) / b : -((-a + b / 2) / b));
}

/* q: 2h + 1 điểm (0.01°) cách đều dt_ms, điểm đang phát ở giữa. h = 0: giữ nguyên vị trí, v = 0. */
static inline ShapePt shape_fit(const int32_t *q, uint8_t h, uint16_t dt_ms)
{
    ShapePt o = { q[h] * 10, 0 };
    if (h == 0 || dt_ms == 0) return o;
    int32_t H = h, k = 3 * H * H + 3 * H - 1;
    int64_t sx = 0, sv = 0, s2 = 0;
    for (int32_t m = -H; m <= H; m++) {
        int32_t d = q[H + m] - q[H];                /* so với điểm giữa: số nhỏ, không tràn */
        sx += (int64_t)(3 * (k - 5 * m * m)) * d;
        sv += (int64_t)m * d;
        s2 += (int64_t)m * m;
    }
    o.x += shape_div(sx * 10, (int64_t)(2 * H - 1) * (2 * H + 1) * (2 * H + 3));
    o.v = shape_div(sv * 10 * 1000, s2 * dt_ms);
    return o;
}

/* Quãng gửi trước (0.001°) = ±v²/(2a) · pct/100. a: °/s² khớp. */
static inline int32_t shape_lead(int32_t v, uint32_t acc_dps2, uint8_t pct)
{
    if (acc_dps2 == 0 || pct == 0) return 0;
    int64_t l = (int64_t)v * v / (2000LL * acc_dps2) * pct / 100;       /* (0.001°/s)² / (0.001°/s²) = 0.001° */
    if (l > SHAPE_LEAD_MAX) l = SHAPE_LEAD_MAX;
    return (int32_t)(v < 0 ? -l : l);
}

/* Quỹ đạo hãm gấp hơn khả năng của driver (dừng khẩn, hết điểm): đích không được giật lùi về phía sau robot, driver sẽ quay đầu.
 * Cho nó đứng tại chỗ dừng tự nhiên rồi trôi về với tốc độ thấp. */
static inline int32_t shape_guard(int32_t t, int32_t prev, int32_t v, uint16_t dt_ms)
{
    int32_t d = t - prev, lim = SHAPE_BACK_DPS * (int32_t)dt_ms;
    if ((d > 0 && v > 0) || (d < 0 && v < 0)) return t;
    if (d > lim)  return prev + lim;
    if (d < -lim) return prev - lim;
    return t;
}

#endif
