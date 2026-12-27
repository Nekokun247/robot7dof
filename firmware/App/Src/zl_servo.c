/**
 * @file    zl_servo.c
 *
 * v0.19:
 *  - Mỗi lệnh di chuyển / dừng / lực được kiểm tra bằng echo của bus 1 dây; echo sai hoặc mất
 *    (nhiễu, va chạm) -> gửi lại ngay. Servo không có checksum nên lệnh hỏng trước đây có thể làm
 *    servo chạy tới vị trí sai.
 *  - Hiệu chỉnh vòng ngoài cho cả gripper (bỏ qua khi kẹp vật), học phần bù theo chiều chạy,
 *    hoãn khi đang chạy quỹ đạo (không đọc PRAD chen giữa lệnh J7).
 *  - Cấu hình chỉnh được khi đang chạy (Servo_SetCfg).
 *  KHÔNG dùng lệnh PSCK để "bám" vị trí: PSCK ghi lại gốc 0 vào bộ nhớ servo (xem README).
 */
#include "zl_servo.h"
#include "uart_dma.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "app_main.h"
#include "app_time.h"
#include <string.h>

extern UART_HandleTypeDef huart2;

#define TASK_PRIO_SERVO     (tskIDLE_PRIORITY + 3)
#define SERVO_REQ_QLEN      8
#define SERVO_LINE_MAX      32
#define SERVO_EST_HOLD_MS   300u
#define SERVO_RX_PORT       GPIOA            /* USART2_RX = PA3 (usart.c do CubeMX sinh) */
#define SERVO_RX_PIN        GPIO_PIN_3

typedef enum { SREQ_MOVE, SREQ_TORQUE, SREQ_STOP, SREQ_RAW } SReqType;

typedef struct {
    uint8_t  type;
    uint8_t  id;
    uint8_t  on;
    uint8_t  raw_len;
    uint16_t pwm;
    uint16_t time;
    char     raw[SERVO_RAW_MAX];
} ServoReq;

static UartDma         s_uart;
static uint8_t         s_rx_dma[128];
static uint8_t         s_tx_buf[64];
static QueueHandle_t   s_reqq;
static ServoReplyHook  s_hook;

static volatile uint16_t   s_pwm[NUM_SERVOS];            /* lần đọc gần nhất */
static volatile TickType_t s_last_rx[NUM_SERVOS];
static uint16_t            s_hist[NUM_SERVOS][SERVO_FB_MEDIAN];   /* các lần đọc gần nhất */
static uint8_t             s_hist_n[NUM_SERVOS], s_hist_i[NUM_SERVOS];
static volatile uint16_t   s_pwm_med[NUM_SERVOS];        /* trung vị -> báo góc (telemetry) */

/* Khi đang nhận điểm quỹ đạo, bus chỉ dành cho lệnh di chuyển (không PRAD): góc báo về là góc ƯỚC LƯỢNG
 * theo lệnh (servo tự nội suy tuyến tính trong T), và trạng thái online giữ như lúc bắt đầu. */
typedef struct { uint16_t from, to; TickType_t t0; uint16_t T; bool valid; } MoveEst;
static MoveEst             s_est[NUM_SERVOS];
static bool                s_online_snap[NUM_SERVOS];

/* Lệnh move gần nhất của từng servo (để nhận biết trạng thái gripper) */
static volatile TickType_t s_mv_t0[NUM_SERVOS];         /* lúc gửi lệnh (0 = chưa có lệnh) */
static volatile uint16_t   s_mv_T[NUM_SERVOS];          /* thời gian chạy của lệnh */
static volatile uint8_t    s_rx_after[NUM_SERVOS];      /* số lần đọc được SAU khi lệnh chạy xong */

/* Khe trống trên bus khi chạy quỹ đạo (robot.c báo sau mỗi lệnh J7) */
static volatile TickType_t s_slot_t;
static volatile uint16_t   s_slot_quiet_ms;             /* còn bao lâu mới tới lệnh J7 kế tiếp */
static TickType_t          s_grip_last_read;
static bool                s_grip_stream_read;          /* đã đọc gripper trong quỹ đạo này */
static volatile uint32_t   s_slot_reads;

/* ---- cấu hình chạy (v0.19) ---- */
static ServoCfg s_cfg = {
    SERVO_STREAM_PERIOD_MS, SERVO_STREAM_LEAD_MS, SERVO_STREAM_T_MS,
    SERVO_TRIM_MASK, SERVO_TRIM_TOL_US, SERVO_TRIM_MAX_US,
    (SERVO_ECHO_VERIFY ? SERVO_CFG_ECHO : 0) | (SERVO_TRIM_LEARN ? SERVO_CFG_LEARN : 0)
};

/* ---- kiểm tra echo ---- */
static struct {
    char             line[SERVO_LINE_MAX];
    uint8_t          len;
    volatile uint8_t st;            /* 0 không chờ, 1 đang chờ, 2 echo đúng, 3 echo sai */
} s_vfy;
static uint8_t           s_echo_on = 1;               /* 0: mạch không có echo (tự phát hiện) */
static volatile uint32_t s_echo_ok, s_echo_bad, s_resend, s_trim_block;

/* ---- v0.20: nhật ký sự kiện + theo dõi mất liên lạc / không bám lệnh ---- */
static ServoEvt          s_log[SERVO_LOG_LEN];
static uint8_t           s_log_head, s_log_n, s_log_total;
static volatile uint8_t  s_miss[NUM_SERVOS];           /* số lần đọc liền không trả lời */
static TickType_t        s_miss_t0[NUM_SERVOS];
static volatile uint8_t  s_restore[NUM_SERVOS];        /* cần gửi lại lệnh cuối */
static uint8_t           s_follow_bad[NUM_SERVOS];
/* ---- v0.28: kỷ luật bus + sức khoẻ ---- */
static TickType_t        s_bus_last;                   /* tick cuối cùng bus còn (có thể) bận: MCU phát hoặc có byte tới */
static int8_t            s_expect = -1;                /* đang chờ trả lời PRAD của servo này */
static uint8_t           s_nobus;                      /* số khung liền không thấy echo */
static TickType_t        s_reinit_t;
static uint32_t          s_reinit_gap = SERVO_REINIT_MIN_MS;
static volatile uint32_t s_frames, s_fr_bad, s_reinit_n, s_late;
static volatile uint32_t s_rd_ok[NUM_SERVOS], s_rd_miss[NUM_SERVOS], s_lost_ms_max[NUM_SERVOS], s_rp_max[NUM_SERVOS];
static volatile uint64_t s_rp_sum[NUM_SERVOS];
static volatile uint16_t s_lost_n[NUM_SERVOS], s_mv_resend[NUM_SERVOS], s_stream_miss[NUM_SERVOS];
static TickType_t        s_move_tick;                  /* lúc phát lệnh di chuyển gần nhất (0 = chưa có) */
static volatile uint8_t  s_nomove[NUM_SERVOS];         /* lệnh gần nhất: servo sống nhưng không nhúc nhích */
static TickType_t        s_next_probe[NUM_SERVOS];     /* servo đã chết: lần thăm dò kế tiếp */
static TickType_t        s_follow_logged[NUM_SERVOS];

static void log_ev(uint8_t id, uint8_t type, int32_t a, int32_t b)
{
    if (a > 32767) a = 32767;
    if (a < -32768) a = -32768;
    if (b > 32767) b = 32767;
    if (b < -32768) b = -32768;
    taskENTER_CRITICAL();
    ServoEvt *e = &s_log[s_log_head];
    e->t_ms = (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
    e->id = id; e->type = type; e->a = (int16_t)a; e->b = (int16_t)b;
    s_log_head = (uint8_t)((s_log_head + 1u) % SERVO_LOG_LEN);
    if (s_log_n < SERVO_LOG_LEN) s_log_n++;
    if (s_log_total < 255) s_log_total++;
    taskEXIT_CRITICAL();
}

static void note_move(uint8_t id, uint16_t t_ms)
{
    if (id >= NUM_SERVOS) return;
    TickType_t now = xTaskGetTickCount();
    s_mv_t0[id] = now ? now : 1;
    s_mv_T[id]  = t_ms;
    s_rx_after[id] = 0;
}

static uint16_t median_u16(const uint16_t *v, uint8_t n)
{
    uint16_t a[16];
    if (n == 0) return 0;
    if (n > 16) n = 16;
    for (uint8_t i = 0; i < n; i++) {                       /* sắp xếp chèn (n nhỏ) */
        uint16_t x = v[i];
        int8_t k = (int8_t)i - 1;
        while (k >= 0 && a[k] > x) { a[k + 1] = a[k]; k--; }
        a[k + 1] = x;
    }
    return a[n / 2];
}

/* Bộ ghép dòng "#....!" */
static char    s_line[SERVO_LINE_MAX];
static uint8_t s_line_len;
static uint32_t s_lines;                               /* v0.28: số dòng đã nhận, không tính echo */
static bool    s_in_line;

/* ------------------------------ định dạng ------------------------------- */
static char *put_dec(char *p, uint32_t v, uint8_t width)
{
    for (int i = width - 1; i >= 0; i--) { p[i] = (char)('0' + v % 10u); v /= 10u; }
    return p + width;
}

/* "#iii" + suffix  */
static uint8_t build_cmd(char *out, uint8_t id, const char *suffix)
{
    char *p = out;
    *p++ = '#';
    p = put_dec(p, id, 3);
    size_t n = strlen(suffix);
    memcpy(p, suffix, n);
    p += n;
    return (uint8_t)(p - out);
}

static uint8_t build_move(char *out, uint8_t id, uint16_t pwm, uint16_t t)
{
    char *p = out;
    if (pwm < SERVO_US_MIN) pwm = SERVO_US_MIN;
    if (pwm > SERVO_US_MAX) pwm = SERVO_US_MAX;
    if (t > 9999) t = 9999;
    *p++ = '#';
    p = put_dec(p, id, 3);
    *p++ = 'P';
    p = put_dec(p, pwm, 4);
    *p++ = 'T';
    p = put_dec(p, t, 4);
    *p++ = '!';
    return (uint8_t)(p - out);
}

/* ------------------------------ phân tích phản hồi ---------------------- */
static bool is_digit(char c) { return c >= '0' && c <= '9'; }

/* Trả về true nếu là phản hồi vị trí hợp lệ "#iiiPdddd!" (dòng không gồm '#','!') */
static bool parse_position(const char *s, uint8_t n, uint8_t *id, uint16_t *pwm)
{
    /* dạng: iiiPdddd  (8 ký tự). Echo của lệnh gửi đi ("000PRAD", "000P1500T1000")
     * sẽ không khớp nên tự động bị loại. */
    if (n != 8 || s[3] != 'P') return false;
    for (int i = 0; i < 3; i++) if (!is_digit(s[i])) return false;
    for (int i = 4; i < 8; i++) if (!is_digit(s[i])) return false;
    *id  = (uint8_t)((s[0] - '0') * 100 + (s[1] - '0') * 10 + (s[2] - '0'));
    *pwm = (uint16_t)((s[4] - '0') * 1000 + (s[5] - '0') * 100 + (s[6] - '0') * 10 + (s[7] - '0'));
    return true;
}

static bool s_box_active(uint8_t id);
/* Xử lý 1 dòng hoàn chỉnh; trả về id nếu là phản hồi vị trí, -1 nếu không */
static int handle_line(const char *s, uint8_t n)
{
    uint8_t  id;
    uint16_t pwm;
    int ret = -1;
    if (parse_position(s, n, &id, &pwm) && id < NUM_SERVOS) {
        s_pwm[id]     = pwm;
        s_last_rx[id] = xTaskGetTickCount();
        if (s_expect != (int8_t)id) s_late++;             /* v0.28: trả lời muộn, không còn ai chờ */
        /* v0.28: trong quỹ đạo servo đang chạy và chỉ được đọc ~400 ms một lần: trung vị 5 số đọc cũ là vị trí của hơn
         * 1 s trước. Chỉ lấy số đọc mới nhất. */
        if (s_box_active(id)) s_hist_n[id] = 0;
        if (s_hist_n[id] == 0) s_hist_i[id] = 0;
        s_hist[id][s_hist_i[id]] = pwm;
        s_hist_i[id] = (uint8_t)((s_hist_i[id] + 1u) % SERVO_FB_MEDIAN);
        if (s_hist_n[id] < SERVO_FB_MEDIAN) s_hist_n[id]++;
        s_pwm_med[id] = median_u16(s_hist[id], s_hist_n[id]);
        if (!s_box_active(id)) s_est[id].valid = false;   /* đã có số đọc thật mới (trong quỹ đạo giữ ước lượng) */
        if (s_mv_t0[id] && (int32_t)(s_last_rx[id] - (s_mv_t0[id] + pdMS_TO_TICKS(s_mv_T[id]))) >= 0 &&
            s_rx_after[id] < 255) s_rx_after[id]++;
        ret = id;
    }
    if (s_vfy.st == 1 && n == s_vfy.len)                 /* dòng cùng độ dài với lệnh vừa gửi = echo */
        s_vfy.st = (memcmp(s, s_vfy.line, n) == 0) ? 2 : 3;   /* 2 đúng, 3 SAI (nhiễu / va chạm) */
    if (!(n == s_vfy.len && memcmp(s, s_vfy.line, n) == 0)) s_lines++;
    if (s_hook) s_hook(s, n);
    return ret;
}

/* Đọc dữ liệu đến, trả về id của phản hồi vị trí đầu tiên nhận được (hoặc -1) */
static int pump_rx(TickType_t timeout)
{
    uint8_t buf[32];
    int got = -1;
    size_t n = UartDma_Read(&s_uart, buf, sizeof buf, timeout);
    if (n) { TickType_t t = xTaskGetTickCount(); if ((int32_t)(t - s_bus_last) > 0) s_bus_last = t; }
    for (size_t i = 0; i < n; i++) {
        char c = (char)buf[i];
        if (c == '#') { s_in_line = true; s_line_len = 0; continue; }
        if (!s_in_line) continue;
        if (c == '!') {
            s_in_line = false;
            int r = handle_line(s_line, s_line_len);
            if (r >= 0 && got < 0) got = r;
            continue;
        }
        if (s_line_len < SERVO_LINE_MAX) s_line[s_line_len++] = c;
        else s_in_line = false;                 /* dòng quá dài -> bỏ */
    }
    return got;
}

static uint32_t frame_ms(uint8_t n)                      /* thời gian phát n byte (10 bit/byte), làm tròn lên */
{
    uint32_t b = s_uart.huart->Init.BaudRate;
    return ((uint32_t)n * 10000u + b - 1u) / b;
}

/* v0.28: chờ bus yên ĐỦ SERVO_BUS_GAP_MS (tick 1 ms nên cần hiệu > GAP). Byte tới trong lúc chờ (trả lời muộn) kéo dài
 * thời gian chờ; giới hạn 30 ms để nhiễu liên tục không khoá bus mãi. */
static void bus_wait_quiet(void)
{
    TickType_t t0 = xTaskGetTickCount();
    while ((int32_t)(xTaskGetTickCount() - s_bus_last) <= (int32_t)pdMS_TO_TICKS(SERVO_BUS_GAP_MS) &&
           (xTaskGetTickCount() - t0) < pdMS_TO_TICKS(30)) pump_rx(1);
}

static void send_str(const char *s, uint8_t n)
{
    bus_wait_quiet();
    s_frames++;
    s_bus_last = xTaskGetTickCount() + pdMS_TO_TICKS(frame_ms(n));
    /* Không chặn: chép vào bộ đệm DMA rồi trả về ngay (chỉ chờ nếu lần trước chưa xong) */
    UartDma_Write(&s_uart, (const uint8_t *)s, n, UartDma_TxTimeout(&s_uart, sizeof s_tx_buf));
}

/* ------------------------------ hiệu chỉnh ------------------------------ */
/* Manual servo không có lệnh "bám setpoint". Firmware tự làm vòng ngoài:
 * hết thời gian chạy + SETTLE -> đọc vị trí -> nếu lệch > TOL, gửi lại lệnh
 * cmd += (target - thực tế), giới hạn |cmd - target| <= MAX_US, tối đa MAX_ITER lần.
 * Lệnh mới / STOP / nhả lực sẽ huỷ lần hiệu chỉnh đang chờ.                   */
typedef struct {
    bool       pending;
    uint8_t    iter;
    int8_t     dir;         /* chiều chạy tới đích: +1 xung tăng, -1 xung giảm, 0 không rõ */
    uint16_t   target;      /* setpoint người dùng yêu cầu */
    uint16_t   cmd;         /* xung đã gửi thực tế (target + phần bù) */
    uint16_t   from;        /* v0.28.1: vị trí đọc về lúc ra lệnh; 0 = không kiểm tra "không nhúc nhích" */
    uint16_t   time;        /* v0.28.1: T của lệnh, để gửi lại y hệt */
    uint8_t    resend;
    TickType_t due;         /* thời điểm kiểm tra tiếp theo */
} Trim;

static Trim     s_trim[NUM_SERVOS];
static uint16_t s_lim_min[NUM_SERVOS] = { SERVO_US_MIN, SERVO_US_MIN };
static uint16_t s_lim_max[NUM_SERVOS] = { SERVO_US_MAX, SERVO_US_MAX };
static volatile uint32_t s_trim_count[NUM_SERVOS];   /* số lần đã bù (xem trong Live Watch) */
static int8_t            s_bias[NUM_SERVOS][2];       /* phần bù đã học: [0] chiều giảm, [1] chiều tăng */
static uint16_t          s_last_target[NUM_SERVOS];   /* đích gần nhất (để biết chiều chạy) */
static int8_t            s_stream_dir[NUM_SERVOS];    /* chiều của điểm quỹ đạo gần nhất */
static uint8_t           s_stream_requeue[NUM_SERVOS];

/* "Hộp thư" điểm quỹ đạo: chỉ giữ điểm mới nhất (ghi đè), task gửi ngay khi thức dậy */
typedef struct {
    volatile uint16_t   pwm, time;
    volatile uint8_t    pending;    /* có điểm mới chưa gửi */
    volatile uint8_t    active;     /* đang nhận điểm quỹ đạo (không hiệu chỉnh, đọc vị trí thưa) */
    volatile TickType_t last;       /* lúc nhận điểm gần nhất */
} StreamBox;

static StreamBox         s_box[NUM_SERVOS];
static bool s_box_active(uint8_t id) { return id < NUM_SERVOS && s_box[id].active; }
static volatile uint16_t s_cmd[NUM_SERVOS];          /* xung đã ra lệnh gần nhất (setpoint) */
static volatile uint32_t s_timeouts;
static TaskHandle_t      s_task;

static bool box_pending(void)
{
    for (int i = 0; i < NUM_SERVOS; i++) if (s_box[i].pending) return true;
    return false;
}

static bool box_streaming(void)
{
    for (int i = 0; i < NUM_SERVOS; i++) if (s_box[i].active) return true;
    return false;
}

static uint16_t clamp_us(uint8_t id, int32_t v)
{
    if (v < s_lim_min[id]) v = s_lim_min[id];
    if (v > s_lim_max[id]) v = s_lim_max[id];
    return (uint16_t)v;
}

/* Chuẩn bị hiệu chỉnh cho lệnh tới target; trả về xung nên gửi (target + phần bù đã học theo chiều).
 * dir_hint != 0: dùng chiều này (cuối quỹ đạo) thay vì so với đích trước. */
static uint16_t trim_arm(uint8_t id, uint16_t target, uint16_t time_ms, bool use_bias, int8_t dir_hint)
{
    if (id >= NUM_SERVOS) return target;
    Trim *t = &s_trim[id];
    int8_t dir = dir_hint;
    if (dir == 0 && s_last_target[id]) {
        int32_t d = (int32_t)target - (int32_t)s_last_target[id];
        dir = (d >= SERVO_TRIM_LEARN_STEP) ? 1 : (d <= -SERVO_TRIM_LEARN_STEP) ? -1 : 0;
    }
    s_last_target[id] = target;
    bool on = (s_cfg.trim_mask & (1u << id)) != 0;
    uint16_t cmd = target;
    if (on && use_bias && dir && (s_cfg.flags & SERVO_CFG_LEARN))
        cmd = clamp_us(id, (int32_t)target + s_bias[id][dir > 0]);
    t->pending = on;
    t->iter    = 0;
    t->dir     = dir;
    t->target  = target;
    t->cmd     = cmd;
    t->from    = 0;                                       /* process_request đặt cho lệnh thường */
    t->time    = time_ms;
    t->resend  = 0;
    s_nomove[id] = 0;
    t->due     = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)time_ms + SERVO_TRIM_SETTLE_MS);
    return cmd;
}

/* trung bình trượt 1/2 phần bù đã dùng khi tới đích thành công */
static void trim_learn(uint8_t id, const Trim *t)
{
    if (!t->dir || !(s_cfg.flags & SERVO_CFG_LEARN)) return;
    int8_t *b = &s_bias[id][t->dir > 0];
    int32_t off = (int32_t)t->cmd - (int32_t)t->target;
    int32_t v = (int32_t)*b + off;                       /* trung bình trượt 1/2: hội tụ sau 2-3 lần */
    v = (v >= 0) ? (v + 1) / 2 : -((-v + 1) / 2);
    if (v >  (int32_t)s_cfg.trim_max_us) v =  s_cfg.trim_max_us;
    if (v < -(int32_t)s_cfg.trim_max_us) v = -(int32_t)s_cfg.trim_max_us;
    *b = (int8_t)v;
}

static void trim_cancel(uint8_t id)
{
    if (id < NUM_SERVOS) s_trim[id].pending = false;
    else if (id == SERVO_BROADCAST_ID) for (int i = 0; i < NUM_SERVOS; i++) s_trim[i].pending = false;
}

/* servo có lần hiệu chỉnh đến hạn sớm nhất; -1 nếu không có */
static int trim_next(TickType_t now, TickType_t *due)
{
    int best = -1;
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!s_trim[i].pending) continue;
        if (best < 0 || (int32_t)(s_trim[i].due - s_trim[best].due) < 0) best = i;
    }
    if (best >= 0) *due = s_trim[best].due;
    (void)now;
    return best;
}

/* v0.28.2: cửa sổ im lặng khi gripper chạy. Trả về số tick còn lại, 0 = không im lặng. *t0: lúc bắt đầu cửa sổ gần nhất */
static TickType_t grip_quiet_left(TickType_t now, TickType_t *t0, TickType_t *len)
{
    TickType_t a, w;
    taskENTER_CRITICAL();
    a = s_mv_t0[SERVO_ID_GRIPPER]; w = pdMS_TO_TICKS((uint32_t)s_mv_T[SERVO_ID_GRIPPER] + SERVO_GRIP_QUIET_MS);
    taskEXIT_CRITICAL();
    if (t0) *t0 = a;
    if (len) *len = w;
    if (!SERVO_GRIP_QUIET_MS || a == 0 || (now - a) >= w) return 0;
    return w - (now - a);
}

static bool online_raw(uint8_t id)
{
    if (id >= NUM_SERVOS || s_last_rx[id] == 0) return false;
    /* trong (và ngay sau) cửa sổ im lặng không có lần đọc nào: xét theo lúc cửa sổ bắt đầu, không coi là mất liên lạc */
    TickType_t now = xTaskGetTickCount(), t0, len;
    (void)grip_quiet_left(now, &t0, &len);
    if (SERVO_GRIP_QUIET_MS && t0 && s_miss[id] == 0 && (now - t0) < len + pdMS_TO_TICKS(SERVO_ONLINE_TIMEOUT_MS) &&
        ((int32_t)(s_last_rx[id] - t0) >= 0 || (t0 - s_last_rx[id]) < pdMS_TO_TICKS(SERVO_ONLINE_TIMEOUT_MS))) return true;
    return (xTaskGetTickCount() - s_last_rx[id]) < pdMS_TO_TICKS(SERVO_ONLINE_TIMEOUT_MS);
}

static uint16_t est_now(uint8_t id)
{
    const MoveEst *e = &s_est[id];
    uint32_t el = (uint32_t)(xTaskGetTickCount() - e->t0) * portTICK_PERIOD_MS;
    if (e->T == 0 || el >= e->T) return e->to;
    return (uint16_t)((int32_t)e->from + ((int32_t)e->to - (int32_t)e->from) * (int32_t)el / (int32_t)e->T);
}

/* ------------------------------ task ------------------------------------ */
static char s_out[SERVO_RAW_MAX + 8];

/* id và xung trong khung "#iiiPxxxx..." (để ghi nhật ký) */
static int atoi_id(const char *f)
{
    if (f[0] != '#' || f[1] < '0' || f[1] > '9') return 0xFF;
    return (f[1] - '0') * 100 + (f[2] - '0') * 10 + (f[3] - '0');
}
static int32_t frame_pwm(const char *f, uint8_t n)
{
    if (n < 9 || f[4] != 'P' || f[5] < '0' || f[5] > '9') return 0;
    return (f[5] - '0') * 1000 + (f[6] - '0') * 100 + (f[7] - '0') * 10 + (f[8] - '0');
}

/* v0.28: kết quả echo của một khung MCU. Mất echo liên tiếp = MCU không phát được / không nghe được bus (không phải lỗi
 * của servo) -> khởi tạo lại hẳn USART2 + DMA, giãn dần nếu không khỏi. */
static void note_echo(bool ok)
{
    if (ok) { s_nobus = 0; s_reinit_gap = SERVO_REINIT_MIN_MS; return; }
    s_fr_bad++;
    if (s_nobus < 255) s_nobus++;
    if (!s_echo_ok || s_nobus < SERVO_BUS_FAIL_N) return;          /* mạch chưa từng có echo: không kết luận */
    TickType_t now = xTaskGetTickCount();
    if (s_reinit_t && (now - s_reinit_t) < pdMS_TO_TICKS(s_reinit_gap)) return;
    int lvl = (HAL_GPIO_ReadPin(SERVO_RX_PORT, SERVO_RX_PIN) == GPIO_PIN_SET) ? 1 : 0;
    s_reinit_n++;
    log_ev(0xFF, SVEV_REINIT, lvl, (int32_t)s_reinit_n);
    if (s_reinit_t && s_reinit_gap < 8000u) s_reinit_gap *= 2u;
    s_reinit_t = now ? now : 1;
    s_nobus = 0;
    s_in_line = false;
    (void)UartDma_Reinit(&s_uart);
}

/* Phát một khung và (nếu bật) chờ echo của chính nó. Echo sai / không có -> gửi lại tối đa
 * SERVO_TX_RETRY lần (retry = true). stream_id < NUM_SERVOS: thôi gửi lại khi đã có điểm quỹ đạo
 * mới hơn cho servo đó (điểm mới thay thế điểm hỏng). Trả về false nếu cuối cùng vẫn hỏng. */
static bool tx_frame(const char *f, uint8_t n, bool retry, uint8_t stream_id)
{
    bool verify = (s_cfg.flags & SERVO_CFG_ECHO) && s_echo_on && n >= 3 && (uint8_t)(n - 2u) <= SERVO_LINE_MAX;
    if (frame_pwm(f, n)) { TickType_t mt = xTaskGetTickCount() + pdMS_TO_TICKS(frame_ms(n)); s_move_tick = mt ? mt : 1; }
    if (n >= 3 && (uint8_t)(n - 2u) <= SERVO_LINE_MAX) { memcpy(s_vfy.line, f + 1, (uint8_t)(n - 2u)); s_vfy.len = (uint8_t)(n - 2u); }
    if (!verify) { send_str(f, n); pump_rx(pdMS_TO_TICKS(2)); return true; }
    for (uint8_t a = 0; ; a++) {
        s_vfy.st = 0;
        send_str(f, n);                                  /* có thể chờ bus yên; byte tới lúc đó không phải echo */
        s_vfy.st = 1;
        TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(frame_ms(n) + SERVO_ECHO_WAIT_MS);
        while (s_vfy.st == 1 && (int32_t)(end - xTaskGetTickCount()) > 0) pump_rx(pdMS_TO_TICKS(1));
        bool ok = (s_vfy.st == 2);
        s_vfy.st = 0;
        note_echo(ok);
        if (ok) { s_echo_ok++; return true; }
        s_echo_bad++;
        if (s_echo_ok == 0 && s_echo_bad >= SERVO_ECHO_AUTO_OFF) {             /* không có echo */
            s_echo_on = 0; log_ev(0xFF, SVEV_ECHOOFF, 0, 0); return true;
        }
        if (!retry || a >= SERVO_TX_RETRY) {
            if (retry) log_ev((uint8_t)atoi_id(f), SVEV_TXFAIL, frame_pwm(f, n), a + 1);
            return false;
        }
        if (stream_id < NUM_SERVOS && s_box[stream_id].pending) return false;          /* có điểm mới hơn */
        s_resend++;                                      /* gửi lại ngay: servo mới chạy sai ~2 ms */
    }
}

/* v0.29: J7 đã bị STOP, hoặc servo đã được nhả lực: lệnh cuối không còn hiệu lực, servo có mất rồi có lại liên lạc cũng không
 * được tự chạy về nó. Gripper bị STOP thì KHÔNG tính: STOP dừng tay robot, còn tự kẹp lại sau khi chớp nguồn là thứ giữ cho
 * vật khỏi rơi. */
static bool s_stopped[NUM_SERVOS];

static bool all_missing(void)
{
    for (int i = 0; i < NUM_SERVOS; i++) if (s_miss[i] < SERVO_OFFLINE_MISSES) return false;
    return true;
}

/* Servo vừa trả lời lại sau khi mất liên lạc */
static void servo_back(uint8_t id, uint16_t pos)
{
    uint32_t dur = (uint32_t)(xTaskGetTickCount() - s_miss_t0[id]) * portTICK_PERIOD_MS;
    log_ev(id, SVEV_ONLINE, (int32_t)dur, pos);
    if (dur > s_lost_ms_max[id]) s_lost_ms_max[id] = dur;
    int32_t d = (int32_t)pos - (int32_t)s_cmd[id];
    if (!s_cmd[id] || s_stopped[id] || (d <= SERVO_TRIM_BLOCK_US && d >= -SERVO_TRIM_BLOCK_US)) return;
    if (dur <= SERVO_RESTORE_MAX_MS) { s_restore[id] = 1; return; }
    /* v0.28: mất lâu rồi mới sống lại: robot / vật / người có thể đã ở chỗ khác. Không tự chạy; coi vị trí hiện tại là
     * lệnh, PC phải ra lệnh mới. */
    log_ev(id, SVEV_NORESTORE, s_cmd[id], pos);
    s_cmd[id] = pos;
    trim_cancel(id);
    s_est[id].valid = false;
    s_mv_t0[id] = 0;
}

/* Đọc vị trí 1 servo, chờ phản hồi tối đa SERVO_REPLY_TIMEOUT_MS.
 * v0.28: KHÔNG bỏ dở khi có điểm quỹ đạo tới (trước đây bỏ sau 6 ms rồi phát đè lên câu trả lời); kiểm tra echo của
 * chính lệnh PRAD để phân biệt "MCU không phát / nghe được bus" với "servo im lặng". */
static bool read_position(uint8_t id, uint16_t *pwm)
{
    pump_rx(0);                                      /* bỏ dữ liệu cũ còn sót */
    uint8_t n = build_cmd(s_out, id, "PRAD!");
    bool verify = (s_cfg.flags & SERVO_CFG_ECHO) && s_echo_on;
    memcpy(s_vfy.line, s_out + 1, (uint8_t)(n - 2u));
    s_vfy.len = (uint8_t)(n - 2u);
    s_expect = (int8_t)id;
    send_str(s_out, n);
    s_vfy.st = verify ? 1 : 0;
    uint32_t c0 = AppTime_Cyc();
    TickType_t t0 = xTaskGetTickCount();
    TickType_t t_end = t0 + pdMS_TO_TICKS(frame_ms(n) + SERVO_REPLY_TIMEOUT_MS);
    bool got = false;
    while (!got && (int32_t)(t_end - xTaskGetTickCount()) > 0) got = (pump_rx(pdMS_TO_TICKS(2)) == id);
    bool echo = (s_vfy.st == 2);
    s_vfy.st = 0;
    s_expect = -1;
    if (verify) note_echo(echo || got);
    if (id >= NUM_SERVOS) return got;
    if (got) {
        *pwm = s_pwm[id];
        uint32_t us = AppTime_CycToUs(AppTime_Cyc() - c0);
        taskENTER_CRITICAL();
        s_rd_ok[id]++; s_rp_sum[id] += us;
        if (us > s_rp_max[id]) s_rp_max[id] = us;
        taskEXIT_CRITICAL();
        bool back = s_miss[id] >= SERVO_OFFLINE_MISSES;
        s_miss[id] = 0;
        if (back) servo_back(id, *pwm);
        return true;
    }
    /* v0.28.1: servo đang chạy có thể không trả lời mà vẫn chạy đúng (J7 trong quỹ đạo, robot 22/12): không kết luận gì,
     * sẽ đọc lại khi lệnh đã xong. */
    if (s_box_active(id) || (s_mv_t0[id] && (int32_t)(t0 - (s_mv_t0[id] + pdMS_TO_TICKS((uint32_t)s_mv_T[id] + 100u))) < 0)) {
        if (s_stream_miss[id] < 0xFFFFu) s_stream_miss[id]++;
        return false;
    }
    s_timeouts++;
    s_rd_miss[id]++;
    if (s_miss[id] == 0) s_miss_t0[id] = t0;
    if (s_miss[id] < 255) s_miss[id]++;
    if (s_miss[id] == SERVO_OFFLINE_MISSES) {
        if (s_lost_n[id] < 0xFFFFu) s_lost_n[id]++;
        log_ev(id, SVEV_OFFLINE, s_cmd[id], s_pwm[id]);
    }
    if (s_miss[id] == SERVO_LOST_MISSES) log_ev(id, SVEV_LOST, echo, all_missing());
    if (s_miss[id] >= SERVO_LOST_MISSES) {
        s_next_probe[id] = xTaskGetTickCount() + pdMS_TO_TICKS(SERVO_LOST_POLL_MS);
        trim_cancel(id);                             /* đừng bù cho servo đã chết: mỗi lần bù chiếm bus ~0.2 s */
    }
    return false;
}

bool Servo_Usable(uint8_t id) { return id < NUM_SERVOS && s_last_rx[id] != 0 && s_miss[id] < SERVO_LOST_MISSES; }
bool Servo_IsLost(uint8_t id) { return id < NUM_SERVOS && s_miss[id] >= SERVO_LOST_MISSES; }

/* Servo đã chết: chưa tới lượt thăm dò kế tiếp */
static bool probe_wait(uint8_t id)
{
    return Servo_IsLost(id) && (int32_t)(s_next_probe[id] - xTaskGetTickCount()) > 0;
}

/* Đọc n lần liên tiếp, trả trung vị (lọc nhiễu của PRAD). false nếu đọc được < n/2 + 1 lần */
static bool read_position_median(uint8_t id, uint8_t n, uint16_t *pwm)
{
    uint16_t v[16];
    uint8_t  got = 0;
    if (n > 16) n = 16;
    for (uint8_t i = 0; i < n; i++) {
        if (box_pending() || uxQueueMessagesWaiting(s_reqq) > 0) return false;   /* có việc mới: nhường */
        if (read_position(id, &v[got])) got++;
    }
    if (got < n / 2 + 1) return false;
    *pwm = median_u16(v, got);
    return true;
}

static void do_trim(uint8_t id)
{
    Trim *t = &s_trim[id];
    uint16_t actual;
    if (Servo_IsLost(id)) { t->pending = false; return; }
    if (!read_position_median(id, SERVO_TRIM_READS, &actual)) {
        bool interrupted = box_pending() || uxQueueMessagesWaiting(s_reqq) > 0;
        t->due = xTaskGetTickCount() + pdMS_TO_TICKS(interrupted ? 20 : SERVO_TRIM_SETTLE_MS);
        if (!interrupted && ++t->iter > SERVO_TRIM_MAX_ITER) t->pending = false;   /* không đọc được */
        return;
    }
    int32_t err = (int32_t)t->target - (int32_t)actual;
    int32_t ae  = err < 0 ? -err : err;
    if (ae <= s_cfg.trim_tol_us) { trim_learn(id, t); t->pending = false; return; }   /* đã tới đích */
    int32_t moved = (int32_t)actual - (int32_t)t->from;
    if (ae > SERVO_TRIM_BLOCK_US && t->from && moved <= SERVO_NOMOVE_US && moved >= -SERVO_NOMOVE_US) {
        if (t->resend < SERVO_MOVE_RESEND) {         /* v0.28.1: lệnh không tới servo (nhiễu): gửi lại y hệt */
            t->resend++;
            if (s_mv_resend[id] < 0xFFFFu) s_mv_resend[id]++;
            log_ev(id, SVEV_RESEND, t->target, actual);
            note_move(id, t->time);
            tx_frame(s_out, build_move(s_out, id, t->cmd, t->time), true, 0xFF);
            t->due = xTaskGetTickCount() + pdMS_TO_TICKS((uint32_t)t->time + SERVO_TRIM_SETTLE_MS);
            return;
        }
        s_nomove[id] = 1;                            /* sống, nhận lệnh nhiều lần mà không chạy: KHÔNG phải đang kẹp vật */
    }
    if (ae > SERVO_TRIM_BLOCK_US) {                  /* bị chặn (kẹp vật / vướng): không ép thêm */
        s_trim_block++;
        if (id != SERVO_ID_GRIPPER || t->target < GRIPPER_CLOSE_US - GRIPPER_GRASP_US)  /* kẹp vật thì bình thường */
            log_ev(id, SVEV_BLOCKED, t->target, actual);
        t->pending = false;
        return;
    }
    if (t->iter >= SERVO_TRIM_MAX_ITER) { t->pending = false; return; }

    int32_t mx  = s_cfg.trim_max_us;
    int32_t cmd = (int32_t)t->cmd + err;
    if (cmd > (int32_t)t->target + mx) cmd = t->target + mx;
    if (cmd < (int32_t)t->target - mx) cmd = t->target - mx;
    if ((uint16_t)cmd == t->cmd) { t->pending = false; return; }   /* đã bù tối đa, không đổi được nữa */
    t->cmd = clamp_us(id, cmd);
    t->iter++;
    s_trim_count[id]++;
    tx_frame(s_out, build_move(s_out, id, t->cmd, SERVO_TRIM_STEP_MS), true, 0xFF);
    t->due = xTaskGetTickCount() + pdMS_TO_TICKS(SERVO_TRIM_STEP_MS + SERVO_TRIM_SETTLE_MS);
}

static void process_request(const ServoReq *rq)
{
    ServoReq r = *rq;
    uint8_t n = 0;
    switch (r.type) {
    case SREQ_MOVE: {
        uint16_t cmd;
        r.pwm = clamp_us(r.id < NUM_SERVOS ? r.id : 0, r.pwm);
        if (r.id < NUM_SERVOS) {
            s_box[r.id].active = 0; s_box[r.id].pending = 0; s_cmd[r.id] = r.pwm; s_stopped[r.id] = false;
            /* v0.28.1: bus không có echo nên không biết lệnh có tới servo không; so với vị trí trước lệnh. Chỉ khi servo
             * đang đứng đúng lệnh trước (gripper đang kẹp vật thì "không nhúc nhích" là bình thường). */
            uint16_t was = s_pwm_med[r.id], prev = s_last_target[r.id];
            int32_t  dp = (int32_t)was - (int32_t)prev, dm = (int32_t)r.pwm - (int32_t)was;
            cmd = trim_arm(r.id, r.pwm, r.time, true, 0);   /* cộng sẵn phần bù đã học theo chiều */
            if (was && !s_miss[r.id] && (!prev || (dp <= SERVO_TRIM_BLOCK_US && dp >= -SERVO_TRIM_BLOCK_US)) &&
                (dm > SERVO_TRIM_BLOCK_US || dm < -SERVO_TRIM_BLOCK_US)) s_trim[r.id].from = was;
        } else {
            cmd = r.pwm;
        }
        note_move(r.id, r.time);
        n = build_move(s_out, r.id, cmd, r.time);
        break;
    }
    case SREQ_TORQUE:
        n = build_cmd(s_out, r.id, r.on ? "PULR!" : "PULK!");
        trim_cancel(r.id);
        if (r.id < NUM_SERVOS && !r.on) s_stopped[r.id] = true;
        break;
    case SREQ_STOP:
        n = build_cmd(s_out, r.id, "PDST!");
        trim_cancel(r.id);
        if (r.id < NUM_SERVOS) { s_box[r.id].active = 0; s_box[r.id].pending = 0; if (r.id == SERVO_ID_J7) s_stopped[r.id] = true; }
        break;
    case SREQ_RAW:
        memcpy(s_out, r.raw, r.raw_len); n = r.raw_len;
        break;
    default: break;
    }
    if (!n) return;
    /* lệnh do PC tự soạn (RAW, vd. PSCK/PVER) không gửi lại tự động, chỉ kiểm tra */
    tx_frame(s_out, n, r.type != SREQ_RAW, 0xFF);
    /* lệnh move không có phản hồi; các lệnh khác trả "#OK!" / dữ liệu -> đọc (chuyển cho PC nếu bật) */
    if (r.type != SREQ_MOVE) {
        /* v0.28: chờ tới khi có trả lời THẬT (cụm đầu nhận được có thể chỉ là echo), để không phát đè lên nó */
        TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(SERVO_REPLY_TIMEOUT_MS);
        uint32_t l0 = s_lines;
        while (s_lines == l0 && (int32_t)(end - xTaskGetTickCount()) > 0) pump_rx(pdMS_TO_TICKS(2));
    }
}

/* Thứ tự ưu tiên mỗi vòng:
 *   0) điểm quỹ đạo trong hộp thư (gửi ngay, chỉ điểm mới nhất)
 *   1) lệnh thường trong hàng đợi (move / torque / stop / raw)
 *   2) hết điểm quỹ đạo -> hiệu chỉnh 1 lần ở đích
 *   3) hiệu chỉnh tới hạn
 *   4) đọc vị trí định kỳ (thưa hơn khi đang nhận điểm quỹ đạo)
 *   5) ngủ tới việc kế tiếp; Servo_* đánh thức task ngay khi có lệnh / điểm mới   */
/* Khe trống: vừa có lệnh J7 (<= 5 ms trước), lệnh kế tiếp còn đủ xa, không có lệnh nào đang chờ,
 * và tới lượt đọc gripper */
static TickType_t s_j7_slot_last;
static bool       s_j7_stream_read;

/* v0.28.1: đã đủ lâu sau lệnh di chuyển gần nhất để hỏi vị trí (s_move_tick = lúc khung lệnh phát xong) */
static bool read_allowed(TickType_t now)
{
    return s_move_tick == 0 || (int32_t)(now - s_move_tick) >= (int32_t)pdMS_TO_TICKS(SERVO_READ_AFTER_MOVE_MS);
}

/* Khe trống có dùng được không (chưa xét tới lượt servo nào) */
static bool slot_free(TickType_t now)
{
    TickType_t st = s_slot_t;
    if (st == 0 || (now - st) > pdMS_TO_TICKS(SERVO_READ_AFTER_MOVE_MS + 15)) return false;
    if (!read_allowed(now) || grip_quiet_left(now, NULL, NULL)) return false;
    if ((uint32_t)s_slot_quiet_ms < (uint32_t)(now - st) * portTICK_PERIOD_MS + SERVO_REPLY_TIMEOUT_MS + 20u) return false;
    return !(box_pending() || uxQueueMessagesWaiting(s_reqq) > 0);
}

/* v0.20: J7 cũng được đọc ở khe trống, thưa hơn gripper (các khe còn lại vẫn dành cho gripper) */
static bool j7_slot_due(TickType_t now)
{
    return !s_j7_stream_read || (now - s_j7_slot_last) >= pdMS_TO_TICKS(SERVO_J7_SLOT_POLL_MS);
}

/* Sau khi đọc J7 trong quỹ đạo: so với vị trí lệnh (nội suy), cho phép trễ ~150 ms theo vận tốc */
static void j7_follow_check(uint16_t pos)
{
    const MoveEst *e = &s_est[SERVO_ID_J7];
    if (!e->valid) return;
    int32_t ref = est_now(SERVO_ID_J7);
    int32_t v_lag = 0;
    if (e->T) { v_lag = ((int32_t)e->to - (int32_t)e->from) * 150 / (int32_t)e->T; if (v_lag < 0) v_lag = -v_lag; }
    int32_t err = (int32_t)pos - ref;
    if (err < 0) err = -err;
    if (err > SERVO_FOLLOW_ERR_US + v_lag) {
        TickType_t now = xTaskGetTickCount();
        if (++s_follow_bad[SERVO_ID_J7] >= 2 &&
            (s_follow_logged[SERVO_ID_J7] == 0 || (now - s_follow_logged[SERVO_ID_J7]) > pdMS_TO_TICKS(2000))) {
            log_ev(SERVO_ID_J7, SVEV_FOLLOW, ref, pos);
            s_follow_logged[SERVO_ID_J7] = now ? now : 1;
        }
    } else {
        s_follow_bad[SERVO_ID_J7] = 0;
    }
}

static bool grip_slot_ok(TickType_t now)
{
    TickType_t st = s_slot_t;
    /* v0.19: lệnh J7 có chờ echo (~2-5 ms) nên cho phép khe "cũ" tới 15 ms, miễn còn đủ thời gian yên */
    if (st == 0 || (now - st) > pdMS_TO_TICKS(SERVO_READ_AFTER_MOVE_MS + 15)) return false;
    if (!read_allowed(now) || grip_quiet_left(now, NULL, NULL)) return false;
    if ((uint32_t)s_slot_quiet_ms < (uint32_t)(now - st) * portTICK_PERIOD_MS + SERVO_REPLY_TIMEOUT_MS + 20u) return false;
    if (box_pending() || uxQueueMessagesWaiting(s_reqq) > 0) return false;
    bool fast = s_mv_t0[SERVO_ID_GRIPPER] &&
                (now - s_mv_t0[SERVO_ID_GRIPPER]) < pdMS_TO_TICKS(s_mv_T[SERVO_ID_GRIPPER] + GRIPPER_POLL_FAST_MS);
    TickType_t per = pdMS_TO_TICKS(fast ? 0 : GRIPPER_POLL_STREAM_MS);
    return !s_grip_stream_read || (now - s_grip_last_read) >= per;
}

static void ServoTask(void *arg)
{
    (void)arg;
    ServoReq r;
    uint8_t  poll_id = 0;
    TickType_t next_poll = xTaskGetTickCount();

    UartDma_Start(&s_uart);

    for (;;) {
        App_Heartbeat(APP_HB_SERVO);
        UartDma_Service(&s_uart);                        /* v0.24: DMA RX đã dừng (lỗi) thì khởi động lại */
        TickType_t now = xTaskGetTickCount();

        /* 0) điểm quỹ đạo */
        bool sent = false;
        if (box_pending() && !box_streaming()) {         /* bắt đầu quỹ đạo: chụp trạng thái online */
            for (uint8_t k = 0; k < NUM_SERVOS; k++) { s_online_snap[k] = online_raw(k); s_follow_bad[k] = 0; }
            s_grip_stream_read = false;
            s_j7_stream_read = false;
        }
        for (uint8_t id = 0; id < NUM_SERVOS; id++) {
            if (!s_box[id].pending) continue;
            taskENTER_CRITICAL();
            uint16_t pwm = s_box[id].pwm, t = s_box[id].time;
            s_box[id].pending = 0;
            s_box[id].active  = 1;
            taskEXIT_CRITICAL();
            pwm = clamp_us(id, pwm);
            trim_cancel(id);
            {
                MoveEst *e = &s_est[id];
                uint16_t from = e->valid ? est_now(id) : (s_pwm_med[id] ? s_pwm_med[id] : pwm);
                e->from = from; e->to = pwm; e->t0 = xTaskGetTickCount(); e->T = t; e->valid = true;
            }
            if (s_cmd[id] && pwm != s_cmd[id]) s_stream_dir[id] = (pwm > s_cmd[id]) ? 1 : -1;
            s_cmd[id] = pwm;
            s_stopped[id] = false;
            note_move(id, t);
            if (tx_frame(s_out, build_move(s_out, id, pwm, t), true, id)) {
                s_stream_requeue[id] = 0;
            } else if (s_stream_requeue[id] < 3) {
                /* vẫn hỏng sau SERVO_TX_RETRY lần gửi lại và chưa có điểm mới: đặt lại vào hộp thư,
                 * vòng sau gửi tiếp (không để J7 giữ lệnh sai tới tận nhịp lệnh kế tiếp) */
                taskENTER_CRITICAL();
                if (!s_box[id].pending) { s_box[id].pwm = pwm; s_box[id].time = t; s_box[id].pending = 1; }
                taskEXIT_CRITICAL();
                s_stream_requeue[id]++;
            }
            sent = true;
        }
        if (sent) continue;

        /* 1) lệnh thường */
        if (xQueueReceive(s_reqq, &r, 0) == pdTRUE) { process_request(&r); continue; }

        /* 2) hết điểm quỹ đạo -> hiệu chỉnh 1 lần ở đích */
        uint32_t hold = 2u * s_cfg.period_ms + 50u;
        if (hold < SERVO_STREAM_HOLD_MS) hold = SERVO_STREAM_HOLD_MS;
        for (uint8_t id = 0; id < NUM_SERVOS; id++) {
            if (s_box[id].active && (now - s_box[id].last) > pdMS_TO_TICKS(hold)) {
                s_box[id].active = 0;
                s_hist_n[id] = 0;                           /* v0.28: bỏ số đọc lúc còn đang chạy */
                /* lệnh cuối có thể còn đang chạy (T dài): chờ hết T rồi mới đo */
                int32_t rem = (int32_t)(s_mv_t0[id] + pdMS_TO_TICKS(s_mv_T[id]) - now);
                uint16_t rem_ms = rem > 0 ? (uint16_t)((uint32_t)rem * portTICK_PERIOD_MS) : 0;
                s_last_target[id] = 0;                      /* chiều lấy theo quỹ đạo, không theo lệnh trước */
                trim_arm(id, s_cmd[id], rem_ms, false, s_stream_dir[id]);
                s_stream_dir[id] = 0;
            }
        }

        /* v0.28.2: gripper đang chạy: bus im lặng, chỉ còn điểm quỹ đạo J7 và lệnh của PC (đã xử lý ở trên) */
        TickType_t quiet = box_streaming() ? 0 : grip_quiet_left(now, NULL, NULL);
        if (quiet) {
            next_poll = now + quiet;
            ulTaskNotifyTake(pdTRUE, quiet > pdMS_TO_TICKS(100) ? pdMS_TO_TICKS(100) : quiet);
            continue;
        }

        /* 3) hiệu chỉnh tới hạn */
        /* v0.20: servo vừa trả lời lại sau khi mất liên lạc mà đứng xa vị trí lệnh -> gửi lại lệnh cuối */
        for (uint8_t id = 0; id < NUM_SERVOS; id++) {
            if (!s_restore[id]) continue;
            s_restore[id] = 0;
            if (s_box[id].active || !s_cmd[id] || s_stopped[id]) continue;   /* trong quỹ đạo: điểm kế tiếp sẽ sửa */
            log_ev(id, SVEV_RESTORE, s_cmd[id], s_pwm[id]);
            uint16_t c = trim_arm(id, s_cmd[id], SERVO_RESTORE_MS, false, 0);
            note_move(id, SERVO_RESTORE_MS);
            tx_frame(s_out, build_move(s_out, id, c, SERVO_RESTORE_MS), true, 0xFF);
        }

        /* (không hiệu chỉnh khi J7 đang nhận điểm quỹ đạo: PRAD sẽ chen vào lệnh J7 - để sau) */
        bool streaming = box_streaming();
        TickType_t trim_due = now;
        int tid = streaming ? -1 : trim_next(now, &trim_due);
        if (tid >= 0 && (int32_t)(trim_due - now) <= 0) { do_trim((uint8_t)tid); continue; }

        /* 4) đọc vị trí định kỳ */
        TickType_t step = pdMS_TO_TICKS((streaming ? SERVO_POLL_PERIOD_STREAM_MS : SERVO_POLL_PERIOD_MS)
                                        / NUM_SERVOS);
        if (streaming) {
            /* bus 1 dây chỉ dành cho lệnh di chuyển: một lần đọc PRAD bị lệnh J7 chen ngang làm hỏng
             * CẢ câu trả lời (chấm J7 chuyển đỏ) LẪN lệnh di chuyển (J7 đứng im rồi lao tới).
             * Ngoại lệ: đọc GRIPPER (đứng yên nên trả lời nhanh) trong khe trống ngay sau lệnh J7. */
            next_poll = now + step;
            if (slot_free(now) && j7_slot_due(now) && !probe_wait(SERVO_ID_J7)) {      /* v0.20: J7 (thưa) */
                uint16_t pos;
                s_j7_slot_last = now;
                s_j7_stream_read = true;
                s_slot_t = 0;
                s_slot_reads++;
                if (read_position(SERVO_ID_J7, &pos)) j7_follow_check(pos);
                continue;
            }
            if (grip_slot_ok(now) && !probe_wait(SERVO_ID_GRIPPER)) {
                uint16_t dummy;
                s_grip_last_read = now;
                s_grip_stream_read = true;
                s_slot_t = 0;                            /* mỗi khe chỉ đọc 1 lần */
                s_slot_reads++;
                read_position(SERVO_ID_GRIPPER, &dummy);
                continue;
            }
        } else if ((int32_t)(next_poll - now) <= 0 && !read_allowed(now)) {
            next_poll = s_move_tick + pdMS_TO_TICKS(SERVO_READ_AFTER_MOVE_MS);
        } else if ((int32_t)(next_poll - now) <= 0) {
            next_poll = now + step;
            uint16_t dummy;
            if (!probe_wait(poll_id)) read_position(poll_id, &dummy);
            poll_id = (uint8_t)((poll_id + 1u) % NUM_SERVOS);
            continue;
        }

        /* 5) ngủ */
        TickType_t wake = next_poll;
        if (tid >= 0 && (int32_t)(trim_due - wake) < 0) wake = trim_due;
        if (streaming && (int32_t)((now + pdMS_TO_TICKS(20)) - wake) < 0) wake = now + pdMS_TO_TICKS(20);
        if (streaming && s_slot_t && !read_allowed(now)) {      /* v0.28.1: thức đúng lúc khe đọc mở */
            TickType_t w = s_move_tick + pdMS_TO_TICKS(SERVO_READ_AFTER_MOVE_MS);
            if ((int32_t)(w - wake) < 0) wake = w;
        }
        TickType_t dly = ((int32_t)(wake - now) > 0) ? (wake - now) : 0;
        if (dly > pdMS_TO_TICKS(100)) dly = pdMS_TO_TICKS(100);
        if (dly) ulTaskNotifyTake(pdTRUE, dly);
    }
}

/* ------------------------------ API ------------------------------------- */
void Servo_Init(void)
{
    UartDma_Init(&s_uart, &huart2, s_rx_dma, sizeof s_rx_dma, s_tx_buf, sizeof s_tx_buf, 256);
    s_reqq = xQueueCreate(SERVO_REQ_QLEN, sizeof(ServoReq));
    configASSERT(s_reqq);
    TaskHandle_t h;
    configASSERT(xTaskCreate(ServoTask, "servo", 384, NULL, TASK_PRIO_SERVO, &h) == pdPASS);
    s_task = h;
    App_TrackTask(h);
}

void Servo_SetReplyHook(ServoReplyHook hook) { s_hook = hook; }

static bool post(const ServoReq *r)
{
    bool ok = xQueueSend(s_reqq, r, pdMS_TO_TICKS(10)) == pdTRUE;
    if (s_task) xTaskNotifyGive(s_task);           /* đánh thức task ngay */
    return ok;
}

bool Servo_StreamTarget(uint8_t id, uint16_t pwm_us, uint16_t time_ms)
{
    if (id >= NUM_SERVOS) return false;
    taskENTER_CRITICAL();
    s_box[id].pwm     = pwm_us;
    s_box[id].time    = time_ms;
    s_box[id].last    = xTaskGetTickCount();
    s_box[id].pending = 1;
    taskEXIT_CRITICAL();
    if (s_task) xTaskNotifyGive(s_task);
    return true;
}

void Servo_StreamEnd(uint8_t id)
{
    if (id >= NUM_SERVOS) return;
    /* v0.20: lùi đủ xa so với thời gian giữ thực tế (max(HOLD, 2 x period + 50)) để kết thúc ngay */
    s_box[id].last = xTaskGetTickCount() - pdMS_TO_TICKS(SERVO_STREAM_HOLD_MS + 2u * s_cfg.period_ms + 51u);
    if (s_task) xTaskNotifyGive(s_task);
}

uint16_t Servo_GetCmd(uint8_t id)  { return (id < NUM_SERVOS) ? s_cmd[id] : 0; }
uint32_t Servo_TimeoutCount(void)  { return s_timeouts; }
uint32_t Servo_TrimCount(void)     { uint32_t n = 0; for (int i = 0; i < NUM_SERVOS; i++) n += s_trim_count[i]; return n; }

bool Servo_Move(uint8_t id, uint16_t pwm_us, uint16_t time_ms)
{
    ServoReq r = { .type = SREQ_MOVE, .id = id, .pwm = pwm_us, .time = time_ms };
    return post(&r);
}

bool Servo_Torque(uint8_t id, bool on)
{
    ServoReq r = { .type = SREQ_TORQUE, .id = id, .on = on ? 1 : 0 };
    return post(&r);
}

bool Servo_Stop(uint8_t id)
{
    ServoReq r = { .type = SREQ_STOP, .id = id };
    return post(&r);
}

bool Servo_SendRaw(const char *s, uint8_t len)
{
    if (len == 0 || len > SERVO_RAW_MAX) return false;
    ServoReq r = { .type = SREQ_RAW, .raw_len = len };
    memcpy(r.raw, s, len);
    return post(&r);
}

/* Trung vị các lần đọc gần nhất (ổn định, dùng để báo góc). Servo_GetPwmLast: lần đọc cuối. */
uint16_t Servo_GetPwm(uint8_t id)
{
    if (id >= NUM_SERVOS) return 0;
    /* Trong / ngay sau quỹ đạo chưa có số đọc mới: vị trí ước lượng theo lệnh. v0.28: chỉ trong thời gian lệnh còn chạy
     * + SERVO_EST_HOLD_MS, và chỉ khi servo còn trả lời. Trước đây ước lượng giữ MÃI: J7 chết thì firmware vẫn báo J7
     * đã ở đúng đích, PC tưởng quỹ đạo thành công. */
    MoveEst e;
    taskENTER_CRITICAL(); e = s_est[id]; taskEXIT_CRITICAL();
    if (e.valid && (s_box_active(id) || s_miss[id] < SERVO_OFFLINE_MISSES) &&
        (s_box_active(id) || (xTaskGetTickCount() - e.t0) <= pdMS_TO_TICKS((uint32_t)e.T + SERVO_EST_HOLD_MS))) return est_now(id);
    return s_pwm_med[id];
}
uint16_t Servo_GetPwmLast(uint8_t id) { return (id < NUM_SERVOS) ? s_pwm[id] : 0; }
uint32_t Servo_PosAgeMs(uint8_t id)
{
    TickType_t t = (id < NUM_SERVOS) ? s_last_rx[id] : 0;       /* đọc mốc trước (như Zdt_PosAgeMs) */
    return t ? (uint32_t)(xTaskGetTickCount() - t) * portTICK_PERIOD_MS : 0xFFFFFFFFu;
}

bool Servo_IsOnline(uint8_t id)
{
    if (id >= NUM_SERVOS) return false;
    if (box_streaming()) {
        /* gripper vẫn được đọc ở khe trống: online theo lần đọc gần nhất (nới thời gian) */
        if (id == SERVO_ID_GRIPPER && s_grip_stream_read)
            return online_raw(id) || (s_last_rx[id] && (xTaskGetTickCount() - s_last_rx[id]) <
                                                       pdMS_TO_TICKS(GRIPPER_POLL_STREAM_MS * 3 + 200));
        /* v0.28.1: J7 giữ trạng thái lúc bắt đầu (im lặng khi đang chạy không phải là chết) */
        return s_online_snap[id];
    }
    return online_raw(id);
}

void Servo_StreamSlot(uint16_t quiet_ms)
{
    s_slot_quiet_ms = quiet_ms;
    s_slot_t = xTaskGetTickCount() ? xTaskGetTickCount() : 1;
    if (s_task) xTaskNotifyGive(s_task);
}

uint32_t Servo_SlotReads(void) { return s_slot_reads; }

/* trung vị của k lần đọc gần nhất */
static uint16_t recent_median(uint8_t id, uint8_t k)
{
    uint16_t v[SERVO_FB_MEDIAN];
    uint8_t n = s_hist_n[id];
    if (k > n) k = n;
    for (uint8_t i = 0; i < k; i++)
        v[i] = s_hist[id][(s_hist_i[id] + SERVO_FB_MEDIAN - 1u - i) % SERVO_FB_MEDIAN];
    return median_u16(v, k);
}

uint8_t Servo_GripState(uint8_t id)
{
    if (id >= NUM_SERVOS || !Servo_IsOnline(id) || s_hist_n[id] == 0) return GRIP_ST_UNKNOWN;
    TickType_t now = xTaskGetTickCount();
    uint16_t cmd = s_cmd[id];
    int32_t pos;
    if (s_mv_t0[id] == 0 || cmd == 0) {              /* chưa có lệnh từ lúc khởi động: theo vị trí */
        pos = s_pwm_med[id];
        cmd = (uint16_t)pos;
    } else {
        if ((int32_t)(now - (s_mv_t0[id] + pdMS_TO_TICKS(s_mv_T[id] + GRIPPER_SETTLE_MS))) < 0 ||
            s_rx_after[id] < 2)
            return GRIP_ST_MOVING;
        pos = recent_median(id, s_rx_after[id] < 3 ? s_rx_after[id] : 3);
    }
    int32_t err = (int32_t)cmd - pos;                /* + : chưa tới, phía ĐÓNG (xung tăng) */
    int32_t ae = err < 0 ? -err : err;
    if (ae <= GRIPPER_TOL_US) {
        int32_t d;
        d = (int32_t)cmd - GRIPPER_OPEN_US;   if ((d < 0 ? -d : d) <= GRIPPER_TOL_US) return GRIP_ST_OPEN;
        d = (int32_t)cmd - GRIPPER_CLOSE_US;  if ((d < 0 ? -d : d) <= GRIPPER_TOL_US) return GRIP_ST_CLOSED;
        d = (int32_t)cmd - GRIPPER_NORMAL_US; if ((d < 0 ? -d : d) <= GRIPPER_TOL_US) return GRIP_ST_NORMAL;
        return GRIP_ST_OTHER;
    }
    if (s_trim[id].pending && s_trim[id].from) return GRIP_ST_MOVING;   /* v0.28.1: còn đang xác minh servo có nhận lệnh không */
    if (s_nomove[id]) return GRIP_ST_BLOCKED;                            /* không hề nhúc nhích: không phải kẹp được vật */
    if (err > GRIPPER_GRASP_US) return GRIP_ST_HOLDING;   /* đang đóng mà bị chặn: kẹp được vật */
    return GRIP_ST_BLOCKED;
}

void Servo_StreamKeepAlive(uint8_t id)
{
    if (id < NUM_SERVOS && s_box[id].active) s_box[id].last = xTaskGetTickCount();
}

uint8_t Servo_BuildLog(uint8_t from, bool clear, uint8_t *out)
{
    uint8_t *p = out;
    uint32_t now = (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
    taskENTER_CRITICAL();
    for (int i = 0; i < 4; i++) *p++ = (uint8_t)(now >> (8 * i));
    *p++ = s_log_total;
    uint8_t cnt = 0;
    uint8_t *pc = p++;
    uint8_t oldest = (uint8_t)((s_log_head + SERVO_LOG_LEN - s_log_n) % SERVO_LOG_LEN);
    for (uint8_t k = from; k < s_log_n && cnt < 8; k++, cnt++) {
        const ServoEvt *e = &s_log[(oldest + k) % SERVO_LOG_LEN];
        for (int i = 0; i < 4; i++) *p++ = (uint8_t)(e->t_ms >> (8 * i));
        *p++ = e->id; *p++ = e->type;
        *p++ = (uint8_t)e->a; *p++ = (uint8_t)((uint16_t)e->a >> 8);
        *p++ = (uint8_t)e->b; *p++ = (uint8_t)((uint16_t)e->b >> 8);
    }
    *pc = cnt;
    if (clear) { s_log_n = 0; s_log_total = 0; }
    taskEXIT_CRITICAL();
    return (uint8_t)(p - out);
}

const ServoCfg *Servo_GetCfg(void) { return &s_cfg; }

bool Servo_SetCfg(const ServoCfg *c)
{
    if (c->period_ms < 20 || c->period_ms > 500) return false;
    if (c->lead_ms < c->period_ms || c->lead_ms > 1000) return false;
    if (c->t_ms != 0 && (c->t_ms < 20 || c->t_ms > 1500)) return false;
    if (c->trim_mask > 0x03 || c->trim_tol_us < 1 || c->trim_tol_us > 20 || c->trim_max_us > 60) return false;
    if (c->flags & ~(SERVO_CFG_ECHO | SERVO_CFG_LEARN)) return false;
    taskENTER_CRITICAL();
    s_cfg = *c;
    if (c->flags & SERVO_CFG_ECHO) s_echo_on = 1;    /* bật lại: thử phát hiện echo từ đầu */
    taskEXIT_CRITICAL();
    if (c->flags & SERVO_CFG_ECHO) { s_echo_ok = 0; s_echo_bad = 0; }
    for (int i = 0; i < NUM_SERVOS; i++) {
        if (!(c->trim_mask & (1u << i))) s_trim[i].pending = false;
        if (!(c->flags & SERVO_CFG_LEARN)) { s_bias[i][0] = s_bias[i][1] = 0; }
    }
    return true;
}

static uint8_t *w16le(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *w32le(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); return p + 4; }

uint8_t Servo_BuildReport(uint8_t *out)
{
    uint8_t *p = out;
    p = w16le(p, s_cfg.period_ms); p = w16le(p, s_cfg.lead_ms); p = w16le(p, s_cfg.t_ms);
    *p++ = s_cfg.trim_mask; *p++ = s_cfg.trim_tol_us; *p++ = s_cfg.trim_max_us; *p++ = s_cfg.flags;
    p = w32le(p, s_echo_ok);
    p = w32le(p, s_echo_bad);
    p = w32le(p, s_resend);
    p = w32le(p, Servo_TrimCount());
    p = w32le(p, s_trim_block);
    p = w32le(p, s_timeouts);
    p = w32le(p, s_uart.err_count);
    *p++ = s_echo_on;
    *p++ = (uint8_t)s_bias[0][0]; *p++ = (uint8_t)s_bias[0][1];
    *p++ = (uint8_t)s_bias[1][0]; *p++ = (uint8_t)s_bias[1][1];
    return (uint8_t)(p - out);
}

void Servo_GetHealth(ServoBusHealth *o)
{
    memset(o, 0, sizeof *o);
    TickType_t now = xTaskGetTickCount();
    taskENTER_CRITICAL();
    o->frames = s_frames; o->echo_bad = s_fr_bad; o->reinit = s_reinit_n; o->late = s_late;
    o->echo_on = s_echo_on && (s_cfg.flags & SERVO_CFG_ECHO);
    for (int i = 0; i < NUM_SERVOS; i++) {
        ServoHealth *h = &o->s[i];
        h->reads_ok = s_rd_ok[i]; h->reads_miss = s_rd_miss[i];
        h->reply_max_us = s_rp_max[i];
        h->reply_mean_us = s_rd_ok[i] ? (uint32_t)(s_rp_sum[i] / s_rd_ok[i]) : 0u;
        h->miss_run = s_miss[i]; h->lost_n = s_lost_n[i];
        h->resend = s_mv_resend[i]; h->stream_miss = s_stream_miss[i];
        h->lost_ms_max = s_lost_ms_max[i];
        if (s_miss[i] >= SERVO_OFFLINE_MISSES) {
            uint32_t d = (uint32_t)(now - s_miss_t0[i]) * portTICK_PERIOD_MS;
            if (d > h->lost_ms_max) h->lost_ms_max = d;
        }
    }
    taskEXIT_CRITICAL();
    o->rx_level = (HAL_GPIO_ReadPin(SERVO_RX_PORT, SERVO_RX_PIN) == GPIO_PIN_SET) ? 1 : 0;
}

void Servo_ClearHealth(void)
{
    taskENTER_CRITICAL();
    s_frames = s_fr_bad = s_reinit_n = s_late = 0;
    for (int i = 0; i < NUM_SERVOS; i++) {
        s_rd_ok[i] = s_rd_miss[i] = s_lost_ms_max[i] = s_rp_max[i] = 0;
        s_rp_sum[i] = 0; s_lost_n[i] = 0; s_mv_resend[i] = s_stream_miss[i] = 0;
    }
    taskEXIT_CRITICAL();
}

void Servo_GetUartStats(UartDmaStats *st) { UartDma_GetStats(&s_uart, st); }
void Servo_ClearUartStats(void)            { UartDma_ClearStats(&s_uart); }

void Servo_UartRxEvent(uint16_t pos) { UartDma_OnRxEvent(&s_uart, pos); }
void Servo_UartTxCplt(void)          { UartDma_OnTxCplt(&s_uart); }
void Servo_UartError(void)           { UartDma_OnError(&s_uart); }
UART_HandleTypeDef *Servo_Huart(void){ return &huart2; }

void Servo_SetLimits(uint8_t id, uint16_t min_us, uint16_t max_us)
{
    if (id >= NUM_SERVOS) return;
    s_lim_min[id] = (min_us < SERVO_US_MIN) ? SERVO_US_MIN : min_us;
    s_lim_max[id] = (max_us > SERVO_US_MAX) ? SERVO_US_MAX : max_us;
}
