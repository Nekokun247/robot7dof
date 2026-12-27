/**
 * @file    stop_plan.h
 * @brief   v0.34: tính lệnh hãm khi STOP. Thuần C, không giữ trạng thái.
 *
 *  Mọi khớp dừng CÙNG LÚC sau T, nên a_j = |v_j| / T: tay máy đi tiếp gần đúng hướng đang chạy thay vì mỗi khớp dừng một lúc.
 *  Đích hãm = chỗ đang đứng + quãng hãm v²/(2a) + một ít dư (lead). Dư thì driver chạy đều thêm vài ms rồi mới hãm; thiếu thì driver
 *  không kịp dừng, vượt qua đích và quay đầu.
 */
#ifndef STOP_PLAN_H
#define STOP_PLAN_H

#include <math.h>
#include <stdbool.h>

#define STOP_V_MIN_DPS   0.3f        /* chậm hơn mức này coi như đứng yên */
#define STOP_A_MIN_DPS2  20.0f       /* khớp chạy rất chậm: dừng sớm hơn các khớp khác, đừng bò */
#define STOP_V_MARGIN    1.05f       /* trần tốc độ của lệnh hãm: đủ cho sai số, không để driver tăng tốc trong quãng dư */

typedef struct { float x, v; } StopRef;               /* °, °/s: đường ra lệnh ngay lúc này */
typedef struct { float tgt, acc, vel; } StopCmd;      /* °, °/s², °/s (trần) */

/* Một khớp đang chạy lệnh hình thang đi một mạch (MOVE_JOINTS / MOVE_SYNC) */
typedef struct { bool on; float x0, v, ta, T; } StopProf;           /* v có dấu; ta = thời gian tăng = giảm tốc */

static inline float stop_time_s(const StopRef *r, int n, const float *a_max, float t_min, float t_max)
{
    float T = t_min;
    for (int j = 0; j < n; j++) {
        float t = fabsf(r[j].v) / a_max[j];
        if (t > T) T = t;
    }
    return (T > t_max) ? t_max : T;
}

static inline StopCmd stop_joint(StopRef r, float T, float lead_s, float lo, float hi)
{
    StopCmd c = { r.x, STOP_A_MIN_DPS2, 2.0f };
    float s = fabsf(r.v);
    if (s >= STOP_V_MIN_DPS) {
        c.acc = s / T;
        if (c.acc < STOP_A_MIN_DPS2) c.acc = STOP_A_MIN_DPS2;
        c.vel = s * STOP_V_MARGIN + 0.5f;
        c.tgt = r.x + r.v * lead_s + (r.v < 0.0f ? -1.0f : 1.0f) * s * s / (2.0f * c.acc);
    }
    if (c.tgt < lo) c.tgt = (r.x < lo) ? r.x : lo;     /* chưa homing: có thể đang đứng ngoài giới hạn, đừng kéo ngược lại */
    if (c.tgt > hi) c.tgt = (r.x > hi) ? r.x : hi;
    return c;
}

/* Trạng thái ở giây t của lệnh hình thang. false = đã xong. *left > 0: đang ở đoạn giảm tốc cuối, tự đứng sau chừng đó giây. */
static inline bool stop_prof_at(const StopProf *p, float t, StopRef *r, float *left)
{
    *left = 0.0f;
    if (!p->on || t >= p->T) return false;
    float rem = p->T - t;
    if (t < p->ta && t < rem) { r->v = p->v * t / p->ta; r->x = p->x0 + 0.5f * r->v * t; }
    else if (rem > p->ta)     { r->v = p->v;             r->x = p->x0 + p->v * (t - 0.5f * p->ta); }
    else {
        r->v  = p->v * rem / p->ta;
        r->x  = p->x0 + p->v * (p->T - p->ta) - 0.5f * r->v * rem;
        *left = rem;
    }
    return true;
}

#endif /* STOP_PLAN_H */
