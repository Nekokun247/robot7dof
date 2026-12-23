/**
 * @file    traj.h
 * @brief   Quỹ đạo có bộ đệm, phát lại đúng nhịp trên MCU (thay cho STREAM_POINT do PC canh giờ).
 *
 *  Máy tính / ROS2 gửi trước các điểm đã lấy mẫu đều (dt cố định) kèm số thứ tự.
 *  Task "traj" trên MCU phát từng điểm đúng chu kỳ dt bằng vTaskDelayUntil, nên giờ giấc
 *  không còn phụ thuộc Windows/WSL/USB.
 *
 *  v0.15: mỗi nhịp, mỗi khớp bước nhận FB với đích = điểm xa nhất trong cửa sổ nhìn trước
 *  và tốc độ = tích phân chính xác để tới đúng điểm kế tiếp sau dt (xem robot.c), cộng phần
 *  bù vòng kín theo vị trí đọc về. Motor không còn tới đích rồi phanh ở từng điểm.
 *  Lệnh y hệt lệnh trước thì không gửi lại (giảm tải CAN).
 */
#ifndef TRAJ_H
#define TRAJ_H

#include <stdint.h>
#include <stdbool.h>
#include "app_config.h"
#include "robot.h"

typedef enum {
    TRAJ_IDLE = 0,      /* chưa bắt đầu / đã xong từ lâu */
    TRAJ_FILL,          /* đã BEGIN, đang chờ đủ số điểm đệm trước khi chạy */
    TRAJ_RUN,           /* đang phát */
    TRAJ_STARVED,       /* hết điểm nhưng chưa END: robot giữ ở điểm cuối, chạy tiếp khi có điểm */
    TRAJ_DONE,          /* đã phát hết sau END */
    TRAJ_ABORTED        /* bị STOP / lệnh chuyển động khác / homing huỷ */
} TrajState;

/* 1 điểm trên đường truyền: 7 x i32 góc khớp (0.01°) + u16 xung gripper (0 = giữ nguyên) */
#define TRAJ_PT_WIRE_BYTES  (NUM_JOINTS * 4 + 2)

typedef struct {
    uint8_t  state;
    uint8_t  fill;          /* số điểm đang chờ trong bộ đệm */
    uint8_t  capacity;
    uint16_t dt_ms;
    uint32_t next_index;    /* số thứ tự điểm tiếp theo MCU chờ nhận */
    uint32_t played;        /* số điểm đã phát (điểm đang chạy = played - 1) */
    uint32_t underruns;     /* số lần hết điểm giữa chừng */
    uint32_t late_ticks;    /* số nhịp bị trễ > 2 ms (task không kịp chạy) */
    uint8_t  mode, look, fb_pct;
} TrajStatus;

void     Traj_Init(void);

/* Bắt đầu quỹ đạo mới. dt_ms: 10..100; prefill: số điểm đệm trước khi chạy (1..TRAJ_BUF_LEN/2);
 * vel_gain_x100: hệ số tốc độ FB của chế độ 0 (100..200, 0 = mặc định TRAJ_VEL_GAIN_X100);
 * mode: 0 FB v0.14, 1 FB nhìn trước, 2 FD nhìn trước; look: 1..TRAJ_LOOKAHEAD_MAX (0 = tự tính
 * theo TRAJ_LOOK_MS); fb_pct: 0..100. */
/* v0.31: làm mượt (nửa cửa sổ 0..4 điểm, 0 = tắt) và gửi đích trước theo quãng hãm (0..120 %, cần smooth > 0). Chỉ chế độ 3.
 * Gọi ngay sau Traj_Begin, trước điểm đầu tiên; mỗi Traj_Begin đặt lại về tắt. Xem traj_shape.h. */
RbStatus Traj_SetShape(uint8_t smooth, uint8_t lead_pct);
RbStatus Traj_Begin(uint16_t dt_ms, uint8_t prefill, uint16_t vel_gain_x100,
                    uint8_t mode, uint8_t look, uint8_t fb_pct);

/* Nạp n điểm (định dạng đường truyền, little-endian) bắt đầu từ số thứ tự first_index.
 * Điểm trùng (index < next) bị bỏ qua; thiếu điểm (index > next) -> RB_ERR_PARAM.
 * Mọi điểm phải nằm trong giới hạn khớp và không vượt tốc độ khớp so với điểm trước. */
RbStatus Traj_Push(uint32_t first_index, const uint8_t *wire, uint8_t n);

RbStatus Traj_End(void);          /* không còn điểm nào nữa: phát hết bộ đệm rồi dừng */
void     Traj_Abort(void);        /* huỷ ngay (không gửi lệnh CAN; người gọi tự dừng motor) */
bool     Traj_Active(void);       /* FILL / RUN / STARVED */
void     Traj_GetStatus(TrajStatus *s);

/* v0.21: an toàn cho điều khiển trực tuyến (xem TRAJ_WD_* trong app_config.h) */
#define TRAJ_SAFE_ONLINE     0x01         /* cờ: phiên trực tuyến */
#define TRAJ_HALT_LINK_LOST  1            /* lý do dừng: quá wd_ms không có khung từ PC */
typedef struct {
    uint16_t wd_ms;                       /* 0 = tắt */
    uint8_t  vlim_pct;                    /* 100 = không giới hạn thêm */
    uint8_t  flags;
    uint32_t halts;                       /* số lần dừng có điều khiển do watchdog */
    uint8_t  last_reason;
    uint32_t sls_ticks;                   /* số nhịp có khớp bị SLS kéo chậm */
} TrajSafety;

RbStatus Traj_SetSafety(uint16_t wd_ms, uint8_t vlim_pct, uint8_t flags);
void     Traj_GetSafety(TrajSafety *s);

/* v0.22: cắt bộ đệm (TRAJ_TRIM) - chuyển từ quỹ đạo nạp trước sang điều khiển trực tuyến mà không dừng robot */
#define TRAJ_TRIM_END   0x01
typedef struct {
    uint8_t  state;
    uint32_t next_index, played;
    uint16_t kept;
    int32_t  q_last[NUM_JOINTS];             /* điểm cuối còn trong bộ đệm (hoặc điểm vừa phát nếu giữ 0 điểm) */
    int32_t  q_prev[NUM_JOINTS];             /* điểm ngay trước nó (PC suy ra vận tốc = (last - prev) / dt) */
} TrajTrim;
RbStatus Traj_Trim(uint16_t keep, uint8_t flags, TrajTrim *o);

/* v0.23: hệ số thời gian phát lại (TRAJ_SCALE) - chậm lại / dừng NGAY trên quỹ đạo đang đệm, đường đi giữ nguyên.
 * permille 0..1000 (1000 = bình thường), ramp_ms: thời gian đổi cả quãng 0 <-> 1000 ‰ (0 = tức thì, tối đa
 * TRAJ_SCALE_RAMP_MAX_MS). Mỗi quỹ đạo mới (BEGIN) bắt đầu ở 1000 ‰. */
typedef struct {
    uint8_t  state;
    uint16_t rate_permille;                  /* hệ số đang áp dụng */
    uint16_t target_permille;
    uint32_t played;
    uint8_t  fill;
} TrajScaleInfo;
RbStatus Traj_SetScale(uint16_t permille, uint16_t ramp_ms, TrajScaleInfo *o);
void     Traj_GetScale(TrajScaleInfo *o);

/* v0.24: nhịp thật của vòng phát quỹ đạo, đo bằng DWT (cycle_stats.h). Đặt lại mỗi khi một quỹ đạo bắt đầu
 * chạy (FILL -> RUN), nên luôn là số liệu của phiên gần nhất. Chu kỳ lệch khỏi dt quá TRAJ_CYCLE_TOL_US
 * được đếm vào late. work = thời gian từ lúc thức dậy tới khi gửi xong lệnh của nhịp đó vào hàng đợi. */
#include "cycle_stats.h"
#define TRAJ_CYCLE_TOL_US   1000u
void     Traj_GetCycleStats(CycleStats *o);
void     Traj_ClearCycleStats(void);

#endif /* TRAJ_H */
