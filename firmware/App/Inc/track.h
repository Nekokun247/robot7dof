/**
 * @file    track.h
 * @brief   v0.30: đo sai số bám của quỹ đạo: vị trí đọc về so với đường đã ra lệnh. Thuần C (không HAL, không FreeRTOS);
 *          test: tests/test_track.c. Chỉ đo, không tham gia điều khiển.
 *
 *  Đường ra lệnh q_cmd(t): các điểm đã gửi tới driver, nối thẳng, điểm k ở đúng thời điểm nó được gửi. Trước điểm đầu và sau
 *  điểm cuối: đứng yên. Số đọc q_meas lấy ở t_m (lúc CAN nhận trả lời 0x36).
 *
 *  Robot thật luôn đi sau lệnh một khoảng trễ. Trễ thuần không làm robot rời khỏi đường (mọi khớp cùng trễ như nhau), nên có
 *  hai con số khác nghĩa:
 *    - sai số thô  e_raw  = q_meas(t_m) - q_cmd(t_m): gồm cả phần do trễ, tỉ lệ với tốc độ;
 *    - sai số bám  e_comp = q_meas(t_m) - q_cmd(t_m - tau): lệch khỏi ĐƯỜNG. Đây là e_bám mà CBF cần.
 *  tau chưa biết trước, nên tính cùng lúc cho TRK_LAGS giá trị; cuối quỹ đạo chọn tau làm tổng bình phương sai số của CẢ 6
 *  khớp nhỏ nhất (một tau chung: khớp nào trễ khác các khớp kia thì phần khác đó là lệch đường thật).
 *
 *  Hụt điểm (STARVED): driver đứng ở điểm cuối cùng đã nhận, nên khoảng trống dài hơn 1.5 nhịp được hiểu là ĐỨNG YÊN rồi mới đi
 *  tiếp trong nhịp cuối, không phải đi đều suốt khoảng trống.
 *
 *  Một số đọc ở giữa hai điểm chỉ xét được khi điểm sau đã gửi -> giữ lại một số đọc chờ cho mỗi khớp.
 */
#ifndef TRACK_H
#define TRACK_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define TRK_JOINTS     6
#define TRK_HIST       32            /* số điểm lệnh nhớ lại: 320 ms ở dt 10 ms, dư cho tau lớn nhất + tuổi số đọc */
/* Bước tau quyết định sàn của phép đo: tau lệch nửa bước ở 40 °/s thành sai số giả 40 x 1 ms = 0.04° (bước 5 ms: 0.1°) */
#define TRK_LAG_STEP   2u            /* ms */
#define TRK_LAGS       76            /* tau = 0, 2, ... 150 ms */
#define TRK_MOVED_CDEG 200           /* chưa khớp nào đi quá 2° thì không đủ để ước lượng tau */
#define TRK_LAG_NONE   0xFFu

/* Hai phần tách rời để phần tính toán không cần khoá:
 *   TrkPath  đường ra lệnh. Task traj ghi (vài chục lệnh máy, trong vùng găng).
 *   TrkAcc   số liệu tích luỹ. Chỉ PollTask dùng. Trước khi tính, PollTask chép phần của MỘT khớp ra TrkView (vùng găng ngắn) rồi
 *            tính trên bản chép: ~5500 lệnh máy mỗi số đọc, không được phép giữ ngắt / task traj lâu như vậy. */
typedef struct {
    uint32_t t[TRK_HIST];
    int32_t  q[TRK_HIST][TRK_JOINTS];
    uint32_t idx[TRK_HIST];          /* chỉ số điểm (từ 0) */
    uint32_t points;                 /* số điểm đã gửi */
    uint32_t put;                    /* số lần ghi vào lịch sử (điểm + mốc đứng yên) */
    uint32_t dt, t0;                 /* nhịp, lúc bắt đầu (ms) */
    int32_t  q0[TRK_JOINTS];
    bool     moved;
} TrkPath;

typedef struct {                     /* đường của một khớp, theo thứ tự cũ -> mới */
    uint32_t t[TRK_HIST], idx[TRK_HIST];
    int32_t  q[TRK_HIST], q0;
    uint32_t put;
    uint8_t  n;
} TrkView;

typedef struct { uint32_t t; int32_t q; bool valid; } TrkPend;

typedef struct {
    bool     open;                   /* còn có thể có điểm mới */
    bool     moved;
    uint32_t t0, points;
    TrkPend  pend[TRK_JOINTS];
    uint32_t t_last[TRK_JOINTS];     /* mốc số đọc gần nhất (để đo khoảng cách giữa hai số đọc) */
    int32_t  last_meas[TRK_JOINTS], q_end[TRK_JOINTS];
    uint16_t cnt[TRK_JOINTS], gap_max[TRK_JOINTS];
    float    sse[TRK_JOINTS][TRK_LAGS];
    uint16_t emax[TRK_JOINTS][TRK_LAGS];
    uint16_t imax[TRK_JOINTS][TRK_LAGS];     /* chỉ số điểm lệnh (16 bit thấp) lúc sai số lớn nhất */
} TrkAcc;

typedef struct {
    uint16_t n, max_raw, max_comp, rms_comp;    /* số mẫu; 0.01° khớp */
    int16_t  final_err;                         /* số đọc cuối - điểm cuối */
    uint8_t  lag_ms;                            /* tau riêng của khớp (để biết khớp nào trễ khác) */
    uint8_t  gap_ms;                            /* khoảng dài nhất giữa hai số đọc (chạm trần 255) */
    uint16_t idx;                               /* điểm lệnh lúc max_comp */
} TrkJointRep;

typedef struct {
    uint8_t     lag_ms;                         /* tau chung; TRK_LAG_NONE = chuyển động quá nhỏ, không ước lượng được */
    bool        lag_edge;                       /* tau chạm mép 150 ms: giá trị thật có thể lớn hơn */
    uint32_t    points, dur_ms;
    TrkJointRep j[TRK_JOINTS];
} TrkReport;

static inline uint16_t trk_u16(float v) { return v >= 65535.0f ? 65535u : (uint16_t)(v + 0.5f); }

/* ---------------- đường ra lệnh (task traj) ---------------- */
static inline void trk_path_begin(TrkPath *k, uint32_t t, uint32_t dt_ms, const int32_t q0[TRK_JOINTS])
{
    k->points = k->put = 0;
    k->t0 = t;
    k->dt = dt_ms ? dt_ms : 1u;
    k->moved = false;
    memcpy(k->q0, q0, sizeof k->q0);
}

static inline void trk_put(TrkPath *k, uint32_t t, uint32_t idx, const int32_t *q)
{
    uint32_t i = k->put++ % TRK_HIST;
    k->t[i] = t;
    k->idx[i] = idx;
    for (int j = 0; j < TRK_JOINTS; j++) k->q[i][j] = q[j];
}

/* Một điểm vừa được gửi tới driver ở thời điểm t (q: 6 phần tử đầu là J1..J6) */
static inline void trk_point(TrkPath *k, uint32_t t, const int32_t *q)
{
    if (k->put) {
        uint32_t l = (k->put - 1u) % TRK_HIST;
        if (t - k->t[l] > k->dt + k->dt / 2u)                /* đã đứng yên ở điểm trước tới t - dt */
            trk_put(k, t - k->dt, k->idx[l], k->q[l]);
    }
    for (int j = 0; j < TRK_JOINTS; j++) {
        int32_t d = q[j] - k->q0[j];
        if (d > TRK_MOVED_CDEG || d < -TRK_MOVED_CDEG) k->moved = true;
    }
    trk_put(k, t, k->points++, q);
}

/* ---------------- số liệu tích luỹ (PollTask) ---------------- */
static inline void trk_acc_begin(TrkAcc *a, const TrkPath *k)
{
    memset(a, 0, sizeof *a);
    a->t0 = k->t0;
    a->open = true;
    for (int j = 0; j < TRK_JOINTS; j++) { a->t_last[j] = k->t0; a->last_meas[j] = a->q_end[j] = k->q0[j]; }
}

/* Trong vùng găng: chép đường của khớp j ra v, và số điểm / điểm cuối vào a */
static inline void trk_view(const TrkPath *k, TrkAcc *a, int j, TrkView *v)
{
    v->put = k->put;
    v->n   = (uint8_t)(k->put < TRK_HIST ? k->put : TRK_HIST);
    v->q0  = k->q0[j];
    uint32_t i = (k->put - v->n) % TRK_HIST;
    for (uint32_t m = 0; m < v->n; m++) {
        v->t[m] = k->t[i]; v->idx[m] = k->idx[i]; v->q[m] = k->q[i][j];
        i = (i + 1u) % TRK_HIST;
    }
    a->points = k->points;
    a->moved  = k->moved;
    if (v->n) a->q_end[j] = v->q[v->n - 1u];
}

/* Xét một số đọc cho mọi tau. Tau tăng thì t lùi dần nên chỉ duyệt lịch sử một lượt. */
static inline void trk_eval(TrkAcc *a, const TrkView *v, int j, uint32_t tm, int32_t qm)
{
    int i = (int)v->n - 1;                                  /* điểm muộn nhất có t[i] <= t */
    for (int l = 0; l < TRK_LAGS; l++) {
        uint32_t t = tm - (uint32_t)l * TRK_LAG_STEP;
        while (i >= 0 && (int32_t)(t - v->t[i]) < 0) i--;
        float    qc;
        uint32_t ix = 0;
        if (i < 0) {                                        /* trước điểm cũ nhất còn nhớ */
            qc = (v->put <= TRK_HIST) ? (float)v->q0 : (float)v->q[0];
            if (v->n) ix = v->idx[0];
        } else {
            qc = (float)v->q[i];
            ix = v->idx[i];
            if (i + 1 < (int)v->n) {
                uint32_t h = v->t[i + 1] - v->t[i];
                if (h) qc += (float)(v->q[i + 1] - v->q[i]) * ((float)(t - v->t[i]) / (float)h);
            }
        }
        float e = (float)qm - qc;
        a->sse[j][l] += e * e;
        uint16_t ae = trk_u16(e < 0.0f ? -e : e);
        if (ae > a->emax[j][l]) { a->emax[j][l] = ae; a->imax[j][l] = (uint16_t)ix; }
    }
    if (a->cnt[j] < 0xFFFFu) a->cnt[j]++;
}

/* Xét số đọc chờ nếu đường ra lệnh đã phủ tới. force: xét luôn (coi như đứng yên ở điểm mới nhất) */
static inline void trk_flush(TrkAcc *a, const TrkView *v, int j, bool force)
{
    TrkPend *p = &a->pend[j];
    if (!p->valid) return;
    bool covered = v->n != 0u && (int32_t)(v->t[v->n - 1u] - p->t) >= 0;
    if (!covered && a->open && !force) return;
    p->valid = false;
    trk_eval(a, v, j, p->t, p->q);
}

/* Số đọc MỚI của khớp j (người gọi chỉ đưa mỗi số đọc một lần) */
static inline void trk_meas(TrkAcc *a, const TrkView *v, int j, uint32_t tm, int32_t qm)
{
    if ((int32_t)(tm - a->t0) < 0) return;
    uint32_t gap = tm - a->t_last[j];
    if (a->open && gap > a->gap_max[j]) a->gap_max[j] = (uint16_t)(gap > 0xFFFFu ? 0xFFFFu : gap);
    a->t_last[j] = tm;
    a->last_meas[j] = qm;
    trk_flush(a, v, j, true);
    a->pend[j] = (TrkPend){ tm, qm, true };
    trk_flush(a, v, j, false);
}

/* Không còn điểm mới: từ đây đường ra lệnh đứng yên ở điểm cuối (số đọc đang chờ được xét ở lần trk_flush kế). gap_max chỉ tính
 * tới lúc này: robot đứng thì vị trí được đọc thưa hơn, không nói lên điều gì về lúc chạy. */
static inline void trk_close(TrkAcc *a, uint32_t now)
{
    if (!a->open) return;
    a->open = false;
    for (int j = 0; j < TRK_JOINTS; j++) {                  /* khớp im lặng tới tận cuối */
        uint32_t g = now - a->t_last[j];
        if ((int32_t)g > 0 && g > a->gap_max[j]) a->gap_max[j] = (uint16_t)(g > 0xFFFFu ? 0xFFFFu : g);
    }
}

static inline void trk_report(TrkAcc *a, uint32_t now, TrkReport *r)
{
    trk_close(a, now);
    memset(r, 0, sizeof *r);
    r->points = a->points;
    r->dur_ms = now - a->t0;
    int best = 0;
    float bs = 0.0f;
    for (int l = 0; l < TRK_LAGS; l++) {
        float s = 0.0f;
        for (int j = 0; j < TRK_JOINTS; j++) if (a->cnt[j]) s += a->sse[j][l] / (float)a->cnt[j];
        if (l == 0 || s < bs) { bs = s; best = l; }
    }
    if (!a->moved) best = 0;
    r->lag_ms = a->moved ? (uint8_t)((uint32_t)best * TRK_LAG_STEP) : (uint8_t)TRK_LAG_NONE;
    r->lag_edge = a->moved && best == TRK_LAGS - 1;
    for (int j = 0; j < TRK_JOINTS; j++) {
        TrkJointRep *o = &r->j[j];
        int own = 0;
        for (int l = 1; l < TRK_LAGS; l++) if (a->sse[j][l] < a->sse[j][own]) own = l;
        int32_t fe = a->last_meas[j] - a->q_end[j];
        o->n         = a->cnt[j];
        o->max_raw   = a->emax[j][0];
        o->max_comp  = a->emax[j][best];
        o->rms_comp  = a->cnt[j] ? trk_u16(sqrtf(a->sse[j][best] / (float)a->cnt[j])) : 0u;
        o->final_err = (int16_t)(fe > 32767 ? 32767 : fe < -32767 ? -32767 : fe);
        o->lag_ms    = (uint8_t)((uint32_t)own * TRK_LAG_STEP);
        o->gap_ms    = (uint8_t)(a->gap_max[j] > 255u ? 255u : a->gap_max[j]);
        o->idx       = a->imax[j][best];
    }
}

#endif /* TRACK_H */
