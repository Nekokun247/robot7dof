/**
 * @file    can_sched.h
 * @brief   v0.26: lập lịch bus CAN để MCU là bên khởi xướng duy nhất. Mã thuần, test trên máy tính bằng
 *          firmware/tests/test_can_sched.c.
 *
 *  Vì sao (số đo 22/12/2026, nhật ký lỗi v0.25.1): giao thức CAN của ZDT dùng MỘT ID cho cả hai chiều
 *  ((addr << 8) | gói). Nếu MCU bắt đầu một khung tới driver k đúng lúc driver k cũng phát (trả lời / tự gửi),
 *  hai node cùng thắng phân xử rồi lệch ở DLC/dữ liệu -> lỗi bit, cả hai phát lại cùng lúc, lặp tới khi MCU vào
 *  Error Passive (16 lần, bus bị chặn vài ms). Đã ghi được: 16 lỗi bit1, khung MCU 0x400 (đọc cờ 0x3C, driver 4).
 *
 *  Phương án B:
 *   1. Tắt driver tự gửi (ZDT_AUTO_POS_MS = 0): driver chỉ phát khi được hỏi (trừ thông báo "tới đích" muộn).
 *   2. Khoá theo từng driver (TxLock): sau khi gửi một lệnh tới driver k, không gửi gì thêm tới k cho tới khi
 *      nhận được khung từ k hoặc hết thời gian chờ. Lệnh broadcast khoá mọi driver.
 *   3. Đọc vị trí theo lịch, ngay sau mỗi lô lệnh quỹ đạo (sau một khoảng trễ cố định để mọi phản hồi của lô đã
 *      xong), đủ dày để mỗi khớp có số đọc mới sau tối đa ZDT_PB_POS_GAP_MS.
 *
 *  Thời gian dùng tick FreeRTOS (ms, quay vòng sau 49 ngày) chứ không dùng DWT (quay vòng sau 25 s): một khoá
 *  không ai kiểm tra trong > 25 s sẽ bị hiểu sai nếu dùng DWT. So sánh bằng hiệu không dấu -> đúng khi quay vòng.
 */
#ifndef CAN_SCHED_H
#define CAN_SCHED_H

#include <stdbool.h>
#include <stdint.h>

/* ---------------------------- khoá theo driver ----------------------------
 * Hai loại khoá:
 *  - CHỜ TRẢ LỜI (quiet = 0): đặt sau một lệnh unicast. Mở ngay khi nhận đủ một khung trả lời từ driver đó; hết giờ
 *    thì mở và báo timed_out (lệnh đọc luôn có trả lời -> hết giờ là bất thường; lệnh điều khiển có thể không có
 *    trả lời, tuỳ Response của driver).
 *  - YÊN LẶNG (quiet = 1): đặt cho mọi driver sau một lệnh broadcast. Không biết driver nào sẽ trả lời và trả lời
 *    mấy khung, nên giữ nguyên cả khoảng thời gian, khung nhận được không mở khoá, hết giờ không bị coi là bất
 *    thường. */
typedef struct {
    uint32_t t_set;     /* tick lúc đặt khoá */
    uint8_t  await;     /* 1 = đang khoá */
    uint8_t  quiet;     /* 1 = khoá yên lặng (broadcast) */
} TxLock;

/* Số tick phải trôi qua để chắc chắn đã chờ ĐỦ lock_ms (khoá đặt giữa một tick nên cần thêm 1 tick). */
static inline uint32_t txlock_ticks(uint32_t lock_ms) { return lock_ms + 1u; }

static inline void txlock_set(TxLock *l, uint32_t now, bool quiet)
{
    l->t_set = now;
    l->await = 1;
    l->quiet = quiet ? 1u : 0u;
}

/* Nhận đủ một khung trả lời từ driver. Trả về true nếu MCU đang chờ khung từ driver này (khoá chờ trả lời hoặc
 * khoảng yên lặng sau broadcast), false nếu không (khung tự phát / tới sau khi hết giờ). Chỉ khoá chờ trả lời mới
 * được mở; *was_await = true khi đúng là khung được chờ (để đo độ trễ trả lời). */
static inline bool txlock_release(TxLock *l, bool *was_await)
{
    *was_await = false;
    if (!l->await) return false;
    if (l->quiet) return true;
    l->await = 0;
    *was_await = true;
    return true;
}

/* v0.27: nhận được một gói chưa phải gói cuối của trả lời đang chờ: driver còn phát tiếp, tính lại giờ chờ. */
static inline void txlock_refresh(TxLock *l, uint32_t now)
{
    if (l->await && !l->quiet) l->t_set = now;
}

/* true = còn khoá. Khi hết giờ: mở khoá; *timed_out = true nếu đó là khoá chờ trả lời (một lần). */
static inline bool txlock_check(TxLock *l, uint32_t now, uint32_t ticks, bool *timed_out)
{
    *timed_out = false;
    if (!l->await) return false;
    if ((uint32_t)(now - l->t_set) >= ticks) {
        *timed_out = (l->quiet == 0u);
        l->await = 0;
        l->quiet = 0;
        return false;
    }
    return true;
}

/* ----------------------- kế hoạch đọc sau mỗi lô lệnh ---------------------- */
/* Số khớp cần đọc vị trí mỗi nhịp để, khi xoay vòng, mỗi khớp có số đọc mới sau tối đa max(gap_ms, dt_ms):
 * được phép k = floor(gap / dt) nhịp giữa 2 lần đọc một khớp (ít nhất 1) -> cần ceil(n / k) khớp mỗi nhịp.
 * (ceil(n * dt / gap) là SAI khi không chia hết: dt 15, n 6 -> 5 khớp/nhịp, khoảng đọc thành 30 ms.)
 * dt = 0 hoặc gap = 0 -> n (an toàn: đọc hết). dt 10 -> 3; dt 11..20 -> 6; dt 5 -> 2. */
static inline uint8_t pb_reads_per_cycle(uint32_t dt_ms, uint8_t n, uint32_t gap_ms)
{
    if (n == 0u) return 0u;
    if (dt_ms == 0u || gap_ms == 0u) return n;
    uint32_t k = gap_ms / dt_ms;
    if (k < 1u) return n;
    uint32_t r = ((uint32_t)n + k - 1u) / k;
    if (r < 1u) r = 1u;
    if (r > n) r = n;
    return (uint8_t)r;
}

/* Đọc cờ 1 khớp mỗi bao nhiêu nhịp để mỗi khớp có cờ mới sau khoảng flags_ms: max(1, flags_ms / (n * dt)). */
static inline uint16_t pb_flags_every(uint32_t dt_ms, uint8_t n, uint32_t flags_ms)
{
    if (n == 0u || dt_ms == 0u) return 1u;
    uint32_t e = flags_ms / ((uint32_t)n * dt_ms);
    if (e < 1u) e = 1u;
    if (e > 1000u) e = 1000u;
    return (uint16_t)e;
}

/* v0.26.1: sau lô gần nhất bao lâu thì coi là quỹ đạo đã ngừng phát và PollTask đọc lại (hụt điểm, bị huỷ...).
 * 2 nhịp + 5 ms: nhịp trễ một lần không làm PollTask chen vào. v0.26 dùng cố định 150 ms nên sau khi quỹ đạo dừng
 * không ai đọc vị trí trong 150 ms (đo trên robot: khoảng đọc 192 ms). */
static inline uint8_t pb_window_ms(uint32_t dt_ms)
{
    uint32_t w = 2u * dt_ms + 5u;
    return (uint8_t)(w > 255u ? 255u : w);
}

#define PB_MAX_READS 12u

typedef struct {
    uint8_t addr;
    uint8_t code;       /* 0x36 vị trí, 0x3C cờ */
} PbRead;

/* Lập danh sách đọc cho một nhịp: n_pos khớp đọc vị trí (xoay vòng *rr_pos), thêm 1 khớp đọc cờ nếu flags
 * (xoay vòng *rr_flags). addrs[0..n-1] = địa chỉ driver. Trả về số mục ghi vào out (<= PB_MAX_READS). */
static inline uint8_t pb_build(uint8_t *rr_pos, uint8_t *rr_flags, uint8_t n_pos, bool flags,
                               const uint8_t *addrs, uint8_t n, PbRead *out)
{
    uint8_t k = 0;
    if (n == 0u) return 0u;
    if (n_pos > n) n_pos = n;
    if (*rr_pos >= n) *rr_pos = 0;
    if (*rr_flags >= n) *rr_flags = 0;
    for (uint8_t i = 0; i < n_pos && k < PB_MAX_READS; i++) {
        out[k].addr = addrs[*rr_pos];
        out[k].code = 0x36;
        k++;
        *rr_pos = (uint8_t)((*rr_pos + 1u) % n);
    }
    if (flags && k < PB_MAX_READS) {
        out[k].addr = addrs[*rr_flags];
        out[k].code = 0x3C;
        k++;
        *rr_flags = (uint8_t)((*rr_flags + 1u) % n);
    }
    return k;
}

#endif /* CAN_SCHED_H */
