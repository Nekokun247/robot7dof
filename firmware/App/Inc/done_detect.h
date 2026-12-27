/**
 * @file    done_detect.h
 * @brief   v0.27: nhận biết "home xong" / "tới đích" từ cờ và vị trí ĐỌC VỀ, không cần driver tự gửi 9F.
 *          Mã thuần, test trên máy tính bằng firmware/tests/test_done_detect.c.
 *
 *  Vì sao: khung 9F do driver tự gửi dùng đúng ID mà MCU dùng để ra lệnh cho nó, nên va chạm với lệnh quỹ đạo
 *  (robot 22/12/2026: 348 lỗi bit1, 1305 khung tự phát). Response = Receive tắt 9F, nhưng homing / về 0 /
 *  homing_tool đang chờ 9F. Bộ này cho kết luận tương đương. Response = Both / Reached vẫn dùng 9F như trước;
 *  bộ này khi đó chạy song song và ghi lại có khớp với 9F không (DD_ST_*), để kiểm chứng trước khi đổi Response.
 *
 *  Home xong (9A), cần ĐỦ các điều kiện:
 *   - đã thấy cờ Org_SF (đang home) = 1 sau lệnh. Bắt buộc: manual 5.4.4 nói Org_SF = Org_CF = 0 xuất hiện CẢ khi
 *     rảnh LẪN khi home xong, nên chỉ thấy 0 thì không kết luận được gì. Kết luận sai = đặt sai gốc 0 của khớp;
 *   - rồi >= DD_CLEAR_N lần đọc cờ liên tiếp có Org_SF = 0, Org_CF = 0, motor còn được cấp lực, không bị bảo vệ kẹt;
 *   - motor đứng yên >= DD_STILL_MS tính từ sau khi cờ Org_SF xoá.
 *  Tới đích (FD): motor đứng yên >= DD_STILL_MS và cách đích <= tol; hoặc driver báo cờ Prf_TF (tới đích) và cách
 *   đích <= wide (phòng khi cửa sổ "tới đích" trong driver được đặt rộng hơn 1°). Cả hai mức luôn <= nửa quãng
 *   đường (trừ quãng < 0.4°), nên không thể kết luận khi motor chưa chạy.
 *  Mất dữ liệu > DD_LOST_MS (driver khởi động lại vì sụt áp, đứt dây): BỎ theo dõi, không kết luận; bên chờ sẽ hết giờ.
 *
 *  Đơn vị vị trí: số đọc 0x36 (0.01° trục motor). Thời gian ms, quay vòng đúng.
 */
#ifndef DONE_DETECT_H
#define DONE_DETECT_H

#include <stdbool.h>
#include <stdint.h>

#define DD_STILL_MS     100u    /* >= 2 chu kỳ đọc 50 ms */
#define DD_STILL_UNITS  20      /* 0.2° trục motor (0.004° ở khớp J1-J3) */
#define DD_TOL_UNITS    100u    /* 1.0°: cửa sổ "tới đích" mặc định của driver là 0.8° */
#define DD_WIDE_UNITS   500u    /* 5.0°, chỉ dùng khi driver cũng báo Prf_TF */
#define DD_TOL_MIN      20u
#define DD_CLEAR_N      2u
#define DD_LOST_MS      400u    /* phải dài hơn nhiều so với chu kỳ đọc lúc không phát quỹ đạo (ZDT_POLL_PERIOD_MS 50 ms) */

/* Bit cờ (trùng ZDT_MF_* / ZDT_OF_* trong zdt_can.h, có kiểm tra lúc biên dịch ở zdt_can.c) */
#define DD_MF_ENABLED   0x01u
#define DD_MF_REACHED   0x02u
#define DD_MF_PROT      0x08u
#define DD_OF_HOMING    0x04u
#define DD_OF_FAIL      0x08u

/* Kết quả của dd_on_* */
#define DD_EV_HOME      0x01u
#define DD_EV_MOVE      0x02u

/* Trạng thái để chẩn đoán (LINK_DIAG trang 5). Bit 0..2: lần home gần nhất; 4..5: lần FD gần nhất;
 * 3 và 6 giữ lại tới khi bị xoá. */
#define DD_ST_HOME_SF     0x01u /* đã thấy Org_SF = 1 */
#define DD_ST_HOME_DET    0x02u /* bộ này kết luận home xong */
#define DD_ST_HOME_NOTE   0x04u /* driver báo xong (9A 9F / 12 / 22) */
#define DD_ST_HOME_EARLY  0x08u /* bộ này kết luận TRƯỚC khi driver báo 9F */
#define DD_ST_MOVE_DET    0x10u
#define DD_ST_MOVE_NOTE   0x20u /* driver báo FD 9F */
#define DD_ST_MOVE_EARLY  0x40u
#define DD_ST_STICKY      (DD_ST_HOME_EARLY | DD_ST_MOVE_EARLY)

typedef enum { DD_OFF = 0, DD_HOME, DD_MOVE } DdMode;

typedef struct {
    uint8_t  mode;          /* DdMode: đang chờ kết luận gì */
    uint8_t  open;          /* DdMode: lệnh nào còn hiệu lực (9F tới lúc này là của lệnh đó) */
    uint8_t  clear_n;       /* số lần liên tiếp đọc cờ "hết home, không lỗi" */
    uint8_t  prf;           /* lần đọc cờ gần nhất (sau lệnh) có Prf_TF */
    uint8_t  ref_ok;        /* đã có mốc đứng yên */
    uint8_t  st;            /* DD_ST_* */
    int32_t  target;
    uint32_t tol, wide;
    int32_t  ref, pos;      /* vị trí mốc đứng yên, vị trí mới nhất */
    uint32_t ref_ms, pos_ms, seen_ms;
} DoneDetect;

static inline void dd_stop(DoneDetect *d) { d->mode = DD_OFF; d->open = DD_OFF; }

static inline void dd_start_(DoneDetect *d, DdMode m, uint32_t now)
{
    d->mode = (uint8_t)m; d->open = (uint8_t)m;
    d->clear_n = 0; d->prf = 0; d->ref_ok = 0;
    d->seen_ms = now;
}

/* Gọi ngay khi XẾP HÀNG lệnh 9A (có thể vài ms trước khi gửi): quên lần home trước, kể cả bit "đã thấy đang home",
 * để bên chờ không đọc nhầm kết quả cũ trong khoảng đó. */
static inline void dd_forget_home(DoneDetect *d)
{
    dd_stop(d);
    d->st &= (uint8_t)~(DD_ST_HOME_SF | DD_ST_HOME_DET | DD_ST_HOME_NOTE);
}

static inline void dd_start_home(DoneDetect *d, uint32_t now)
{
    dd_forget_home(d);
    dd_start_(d, DD_HOME, now);
}

/* target: đích theo thang số đọc 0x36; cur: vị trí lúc ra lệnh (để suy ra quãng đường) */
static inline void dd_start_move(DoneDetect *d, int32_t target, int32_t cur, uint32_t now)
{
    dd_start_(d, DD_MOVE, now);
    d->st &= (uint8_t)~(DD_ST_MOVE_DET | DD_ST_MOVE_NOTE);
    int64_t q = (int64_t)target - cur;
    uint64_t half = (uint64_t)(q < 0 ? -q : q) / 2u;
    d->target = target;
    d->tol  = half < DD_TOL_MIN ? DD_TOL_MIN : half < DD_TOL_UNITS  ? (uint32_t)half : DD_TOL_UNITS;
    d->wide = half < DD_TOL_MIN ? DD_TOL_MIN : half < DD_WIDE_UNITS ? (uint32_t)half : DD_WIDE_UNITS;
}

/* Driver báo hoàn thành (9F, hoặc 12/22 với 9A) */
static inline void dd_note(DoneDetect *d, DdMode m)
{
    if (d->open != (uint8_t)m) return;
    if (m == DD_HOME) d->st |= (uint8_t)(DD_ST_HOME_NOTE | ((d->st & DD_ST_HOME_DET) ? DD_ST_HOME_EARLY : 0u));
    else              d->st |= (uint8_t)(DD_ST_MOVE_NOTE | ((d->st & DD_ST_MOVE_DET) ? DD_ST_MOVE_EARLY : 0u));
}

/* false = mất dữ liệu quá lâu, đã bỏ theo dõi */
static inline bool dd_alive_(DoneDetect *d, uint32_t now)
{
    if ((uint32_t)(now - d->seen_ms) > DD_LOST_MS) { dd_stop(d); return false; }
    d->seen_ms = now;
    return true;
}

static inline uint8_t dd_eval_(DoneDetect *d)
{
    if (!d->ref_ok || (uint32_t)(d->pos_ms - d->ref_ms) < DD_STILL_MS) return 0;
    if (d->mode == DD_HOME) {
        if (!(d->st & DD_ST_HOME_SF) || d->clear_n < DD_CLEAR_N) return 0;
        d->mode = DD_OFF;
        d->st |= DD_ST_HOME_DET;
        return DD_EV_HOME;
    }
    int64_t e = (int64_t)d->pos - d->target;
    if (e < 0) e = -e;
    if ((uint64_t)e > d->tol && !(d->prf && (uint64_t)e <= d->wide)) return 0;
    d->mode = DD_OFF;
    d->st |= DD_ST_MOVE_DET;
    return DD_EV_MOVE;
}

/* Một số đọc vị trí mới */
static inline uint8_t dd_on_pos(DoneDetect *d, int32_t pos, uint32_t now)
{
    if (d->mode == DD_OFF || !dd_alive_(d, now)) return 0;
    int64_t m = (int64_t)pos - d->ref;
    if (!d->ref_ok || m > DD_STILL_UNITS || m < -DD_STILL_UNITS) { d->ref = pos; d->ref_ms = now; d->ref_ok = 1; }
    d->pos = pos; d->pos_ms = now;
    return dd_eval_(d);
}

/* Một lần đọc cờ 0x3C mới (cờ home + cờ motor) */
static inline uint8_t dd_on_flags(DoneDetect *d, uint8_t org, uint8_t mot, uint32_t now)
{
    if (d->mode == DD_OFF || !dd_alive_(d, now)) return 0;
    d->prf = (mot & DD_MF_REACHED) ? 1u : 0u;
    if (d->mode == DD_HOME) {
        if (org & DD_OF_HOMING) { d->st |= DD_ST_HOME_SF; d->clear_n = 0; return 0; }
        if ((org & DD_OF_FAIL) || !(mot & DD_MF_ENABLED) || (mot & DD_MF_PROT)) { d->clear_n = 0; return 0; }
        if (!(d->st & DD_ST_HOME_SF)) return 0;
        if (d->clear_n == 0) d->ref_ok = 0;             /* đứng yên chỉ tính từ sau khi hết home */
        if (d->clear_n < 255u) d->clear_n++;
    }
    return dd_eval_(d);
}

#endif /* DONE_DETECT_H */
