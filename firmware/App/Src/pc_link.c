/**
 * @file    pc_link.c
 */
#include "pc_link.h"
#include "uart_dma.h"
#include "robot.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "home_seq.h"
#include "motion.h"
#include "monitor.h"
#include "task.h"
#include "queue.h"
#include "app_main.h"
#include "traj.h"
#include "pc_frame.h"      /* v0.24: bộ tách khung có tìm lại header + lọc khung lặp */
#include <string.h>

extern UART_HandleTypeDef huart1;

#define TASK_PRIO_PC_RX     (tskIDLE_PRIORITY + 3)
#define TASK_PRIO_PC_TX     (tskIDLE_PRIORITY + 2)
#define PC_TXQ_LEN          24
#define PC_TX_BATCH         512     /* mỗi lần DMA gửi tối đa 512 byte (~5.6 ms ở 921600) */
#define PC_FRAME_MAX        (PC_MAX_PAYLOAD + 7)

#define FWD_ZDT             0x01
#define FWD_SERVO           0x02

typedef struct {
    uint8_t cmd;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[PC_MAX_PAYLOAD];
} PcMsg;

static UartDma           s_uart;
static uint8_t           s_rx_dma[256];
static uint8_t           s_tx_batch[2][PC_TX_BATCH];   /* bộ đệm đôi cho DMA TX */
static QueueHandle_t     s_txq;
static volatile uint16_t s_tlm_period = PC_TELEMETRY_DEFAULT_MS;
static volatile uint8_t  s_forward;
static volatile TickType_t s_last_rx;
static PcfParser         s_parser;                     /* v0.24: chỉ task pcRx dùng */
#if PC_DUP_GUARD
static PcfDupGuard       s_dup;
static bool              s_dup_open;                   /* v0.32: lệnh đang xử lý nằm trong lịch sử -> giữ câu trả lời của nó */
#endif
static volatile uint32_t s_replayed;                   /* v0.32: số câu trả lời gửi lại cho khung PC gửi lại */
static volatile uint32_t s_txq_drop;                   /* v0.24: gói MCU -> PC bỏ vì hàng đợi đầy */
static uint8_t           s_tlm_seq;                    /* v0.24: chỉ task tlm ghi */
/* v0.24: mốc của bộ đếm khung khi LINK_DIAG xoá (GET_DIAG vẫn báo số tích luỹ từ lúc khởi động) */
typedef struct { uint32_t ok, crc, len, skip, stale, dup, txq; } FrameBase;
static FrameBase         s_fbase;
static uint32_t          s_replayed0;

/* ------------------------------ tiện ích -------------------------------- */
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint8_t *wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }
static uint8_t *wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); return p + 4; }

uint32_t PcLink_CrcErrors(void) { return s_parser.crc_err; }
uint32_t PcLink_FramesOk(void)  { return s_parser.frames_ok; }

/* Khối trạng thái ngắn trả kèm TRAJ_POINTS / TRAJ_END: state, fill, next_index, played */
static uint8_t traj_short(uint8_t *o)
{
    TrajStatus ts;
    Traj_GetStatus(&ts);
    uint8_t *p = o;
    *p++ = ts.state;
    *p++ = ts.fill;
    p = wr32(p, ts.next_index);
    p = wr32(p, ts.played);
    return (uint8_t)(p - o);
}
static int32_t  rd32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24));
}

/* ------------------------------ gửi ------------------------------------- */
bool PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    if (len > PC_MAX_PAYLOAD) return false;
    PcMsg m;
    m.cmd = cmd; m.seq = seq; m.len = len;
    if (len) memcpy(m.payload, payload, len);
    if (xQueueSend(s_txq, &m, 0) == pdTRUE) return true;   /* không chặn: đầy thì bỏ */
    s_txq_drop++;
    return false;
}

bool PcLink_PostTelemetry(const uint8_t *payload, uint8_t len)
{
    return PcLink_Post(PC_EVT_TELEMETRY, s_tlm_seq++, payload, len);   /* SEQ tăng cả khi bị bỏ -> PC thấy lỗ */
}

/* ---------------- v0.24: LINK_DIAG (0x2B) ----------------
 * Trang 0 (đường truyền), 90 byte:
 *   u8 page=0 | u8 layout=1 | u32 uptime_ms | u32 baud
 *   UART PC : u32 ore, fe, ne, pe, dma, rx_restarts, rx_restart_fail, rx_overflow, rx_bad_event, rx_bytes
 *   khung PC: u32 frames_ok, crc_err, len_err, skipped_bytes, stale, dup_dropped, txq_drop
 *   UART servo: u16 ore, fe, ne, rx_restarts      CAN: u16 rx_q_drop, rx_fifo_lost      (u16 bão hoà 65535)
 * Trang 1 (nhịp + tuổi dữ liệu), 70 byte:
 *   u8 page=1 | u8 layout=1 | u32 uptime_ms | u8 traj_state | u16 dt_ms
 *   nhịp traj (phiên gần nhất): u32 n, min_us, max_us, mean_us, late(>±1 ms), work_max_us
 *   u16 tuổi vị trí hiện tại J1..J6 (ms, 0xFFFF = chưa có) | u16 khoảng cách lớn nhất giữa 2 số đọc J1..J6 (ms)
 *   CAN lệnh điều khiển: u32 lat_max_us, late(>2 ms), sent | u8 txq_peak
 * Trang 2 (v0.25: bus CAN), 42 byte:
 *   u8 page=2 | u8 layout=1 | u32 uptime_ms
 *   lô lệnh quỹ đạo (task traj thức dậy -> FF vào FIFO phát): u32 n, max_us, mean_us, late(> ZDT_BATCH_LATE_US)
 *   driver tự gửi vị trí: u8 cfg_ms, u8 alive_mask, u32 số lệnh 0x11 đã gửi, u8 số lần tự tắt vì lỗi CAN
 *   lỗi CAN: u32 err_total (cộng dồn CEL), u8 tec, rec, tec_max, rec_max, u8 psr_seen (bit0 warning, bit1 passive,
 *   bit2 bus-off), u32 busoff (tích luỹ từ khởi động, không xoá)
 * Trang 3 (v0.25.1: nhật ký lỗi giao thức CAN, ghi trong ngắt), 56 byte:
 *   u8 page=3 | u8 layout=1 | u32 uptime_ms | u8 fw_patch | u8 have_first
 *   u32 số ngắt lỗi | u16 đếm theo LEC 0..7 (8 x u16)
 *   bản ghi đầu tiên, bản ghi gần nhất, mỗi bản 14 byte:
 *     u32 t_ms | u32 tx_id (0xFFFFFFFF = không có khung chờ phát) | u8 lec | u8 act | u8 tec | u8 rec | u8 code | u8 pend
 * Trang 4 (v0.26: lập lịch bus, MCU là bên khởi xướng duy nhất), 52 byte:
 *   u8 page=4 | u8 layout=1 | u32 uptime_ms
 *   u32 defer_n, defer_max_us (lệnh phải chờ vì driver đích đang khoá)
 *   u32 timeout_read, timeout_ctl (hết giờ chờ trả lời: lệnh đọc / lệnh điều khiển)
 *   u32 reply_n, reply_max_us, reply_mean_us
 *   u32 unsol_n | u8 unsol_addr | u8 unsol_code (khung driver tự phát)
 *   u32 pb_cycles, pb_reads, pb_drop (lịch đọc sau lô)
 * Trang 5 (v0.27: chế độ Response của driver + kiểm chứng bộ nhận biết hoàn thành), 30 byte:
 *   u8 page=5 | u8 layout=1 | u32 uptime_ms
 *   6 x { u8 Response (0 None, 1 Receive, 2 Reached, 3 Both, 4 Other, 0xFF chưa đọc được)
 *         u8 DD_ST_* (done_detect.h) | u16 cửa sổ "tới đích" của driver, 0.1° trục motor }
 * Trang 6 (v0.28: sức khoẻ bus servo J7 + gripper), 80 byte (v0.28.0: 72, không có 2 trường cuối mỗi servo):
 *   u8 page=6 | u8 layout=1 | u32 uptime_ms
 *   u32 khung MCU phát, khung mất / sai echo, số lần khởi tạo lại USART2, trả lời muộn | u8 mức chân RX | u8 echo_on
 *   2 x { u32 đọc được, u32 không trả lời, u32 lần mất dài nhất (ms), u32 trả lời max, trung bình (us),
 *         u16 số lần liên tiếp không trả lời, u16 số lần mất liên lạc,
 *         u16 gửi lại vì không nhúc nhích, u16 không trả lời khi chạy quỹ đạo }
 * Trang 7 (v0.32: độ bền), 32 byte:
 *   u8 page=7 | u8 layout=1 | u32 uptime_ms | u8 fw_minor | u8 fw_patch
 *   u32 câu trả lời đã gửi lại cho khung PC gửi lại
 *   STOP: u32 số FE đã gửi, us lần cuối, us lớn nhất (từ lúc yêu cầu tới FIFO phát), lệnh cũ bị bỏ, số lần phải thử lại
 * clear = 1: xoá bộ đếm của trang đó SAU khi đóng gói (GET_DIAG không bị ảnh hưởng). */
#define LINK_DIAG_LAYOUT  1u
static uint8_t *w16s(uint8_t *p, uint32_t v) { if (v > 0xFFFFu) v = 0xFFFFu; p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); return p + 2; }

static uint8_t auto_alive_mask(void)
{
    uint8_t m = 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (Zdt_AutoPosAlive(g_joint_cfg[j].addr)) m |= (uint8_t)(1u << j);
    return m;
}

static uint8_t build_link_diag(uint8_t page, bool clear, uint8_t *o)
{
    uint8_t *q = o;
    *q++ = page;
    *q++ = LINK_DIAG_LAYOUT;
    q = wr32(q, (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    if (page == 0) {
        UartDmaStats u, sv;
        UartDma_GetStats(&s_uart, &u);
        Servo_GetUartStats(&sv);
        ZdtCanStats cs;
        Zdt_GetCanStats(&cs);
        q = wr32(q, s_uart.huart->Init.BaudRate);
        q = wr32(q, u.ore); q = wr32(q, u.fe); q = wr32(q, u.ne); q = wr32(q, u.pe); q = wr32(q, u.dma);
        q = wr32(q, u.restarts); q = wr32(q, u.restart_fail); q = wr32(q, u.rx_overflow); q = wr32(q, u.bad_event);
        q = wr32(q, u.rx_bytes);
        FrameBase now = { s_parser.frames_ok, s_parser.crc_err, s_parser.len_err, s_parser.skipped, s_parser.stale,
#if PC_DUP_GUARD
                          s_dup.hits,
#else
                          0,
#endif
                          s_txq_drop };
        q = wr32(q, now.ok - s_fbase.ok);     q = wr32(q, now.crc - s_fbase.crc); q = wr32(q, now.len - s_fbase.len);
        q = wr32(q, now.skip - s_fbase.skip); q = wr32(q, now.stale - s_fbase.stale);
        q = wr32(q, now.dup - s_fbase.dup);   q = wr32(q, now.txq - s_fbase.txq);
        q = w16s(q, sv.ore); q = w16s(q, sv.fe); q = w16s(q, sv.ne); q = w16s(q, sv.restarts);
        q = w16s(q, cs.rx_q_drop); q = w16s(q, cs.rx_fifo_lost);
        if (clear) {
            UartDma_ClearStats(&s_uart);
            Servo_ClearUartStats();
            Zdt_ClearCanStats(ZDT_CLR_RX);
            s_fbase = now;
        }
    } else if (page == 6) {
        ServoBusHealth h;
        Servo_GetHealth(&h);
        q = wr32(q, h.frames); q = wr32(q, h.echo_bad); q = wr32(q, h.reinit); q = wr32(q, h.late);
        *q++ = h.rx_level; *q++ = h.echo_on;
        for (int i = 0; i < NUM_SERVOS; i++) {
            const ServoHealth *s = &h.s[i];
            q = wr32(q, s->reads_ok); q = wr32(q, s->reads_miss); q = wr32(q, s->lost_ms_max);
            q = wr32(q, s->reply_max_us); q = wr32(q, s->reply_mean_us);
            q = wr16(q, s->miss_run); q = wr16(q, s->lost_n);
            q = wr16(q, s->resend); q = wr16(q, s->stream_miss);
        }
        if (clear) Servo_ClearHealth();
    } else if (page == 7) {
        ZdtStopStats ss;
        Zdt_GetStopStats(&ss);
        *q++ = FW_VERSION_MINOR; *q++ = FW_VERSION_PATCH;
        q = wr32(q, s_replayed - s_replayed0);
        q = wr32(q, ss.n); q = wr32(q, ss.last_us); q = wr32(q, ss.max_us); q = wr32(q, ss.dropped); q = wr32(q, ss.retry);
        if (clear) { Zdt_ClearStopStats(); s_replayed0 = s_replayed; }
    } else if (page == 5) {
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
            const ZdtMotorState *s = Zdt_State(g_joint_cfg[j].addr);
            *q++ = s->cfg_valid ? s->resp_mode : 0xFFu;
            *q++ = Zdt_DoneStatus(g_joint_cfg[j].addr);
            q = wr16(q, s->cfg_valid ? s->inpos_x10 : 0u);
        }
        if (clear) Zdt_ClearDoneStatus();
    } else if (page == 4) {
        ZdtSchedStats ss;
        Zdt_GetSchedStats(&ss);
        q = wr32(q, ss.defer_n);
        q = wr32(q, ss.defer_max_us);
        q = wr32(q, ss.timeout_read);
        q = wr32(q, ss.timeout_ctl);
        q = wr32(q, ss.reply_n);
        q = wr32(q, ss.reply_max_us);
        q = wr32(q, ss.reply_mean_us);
        q = wr32(q, ss.unsol_n);
        *q++ = ss.unsol_addr;
        *q++ = ss.unsol_code;
        q = wr32(q, ss.pb_cycles);
        q = wr32(q, ss.pb_reads);
        q = wr32(q, ss.pb_drop);
        if (clear) Zdt_ClearSchedStats();
    } else if (page == 3) {
        ZdtCanErrLog lg;
        Zdt_GetCanErrLog(&lg);
        *q++ = FW_VERSION_PATCH;
        *q++ = lg.have_first;
        q = wr32(q, lg.irq_total);
        for (int i = 0; i < 8; i++) q = wr16(q, lg.lec_cnt[i]);
        const ZdtCanErrRec *rr[2] = { &lg.first, &lg.last };
        for (int k = 0; k < 2; k++) {
            q = wr32(q, rr[k]->t_ms);
            q = wr32(q, rr[k]->tx_id);
            *q++ = rr[k]->lec; *q++ = rr[k]->act; *q++ = rr[k]->tec; *q++ = rr[k]->rec;
            *q++ = rr[k]->code; *q++ = rr[k]->pend;
        }
        if (clear) Zdt_ClearCanErrLog();
    } else if (page == 2) {
        ZdtCanStats cs;
        Zdt_GetCanStats(&cs);
        q = wr32(q, cs.batch_n);
        q = wr32(q, cs.batch_max_us);
        q = wr32(q, cs.batch_mean_us);
        q = wr32(q, cs.batch_late);
        *q++ = Zdt_AutoMs();
        *q++ = auto_alive_mask();
        q = wr32(q, cs.auto_sends);
        *q++ = Zdt_AutoTrips();
        q = wr32(q, cs.err_total);
        *q++ = cs.tec; *q++ = cs.rec; *q++ = cs.tec_max; *q++ = cs.rec_max;
        *q++ = cs.psr_seen;
        q = wr32(q, Zdt_BusOffCount());
        if (clear) Zdt_ClearCanStats(ZDT_CLR_BUS);
    } else {
        TrajStatus ts;
        Traj_GetStatus(&ts);
        CycleStats c;
        Traj_GetCycleStats(&c);
        ZdtCanStats cs;
        Zdt_GetCanStats(&cs);
        *q++ = ts.state;
        q = w16s(q, ts.dt_ms);
        q = wr32(q, c.n);
        q = wr32(q, c.n ? c.min_us : 0u);
        q = wr32(q, c.max_us);
        q = wr32(q, cs_mean_us(&c));
        q = wr32(q, c.late);
        q = wr32(q, c.work_max_us);
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) q = w16s(q, Zdt_PosAgeMs(g_joint_cfg[j].addr));
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) q = w16s(q, Zdt_State(g_joint_cfg[j].addr)->pos_gap_max_ms);
        q = wr32(q, cs.ctl_lat_max_us);
        q = wr32(q, cs.ctl_lat_late);
        q = wr32(q, cs.ctl_sent);
        *q++ = cs.txq_peak;
        if (clear) {
            Traj_ClearCycleStats();
            Zdt_ClearPosGapMax();
            Zdt_ClearCanStats(ZDT_CLR_CTL);
        }
    }
    return (uint8_t)(q - o);
}

static void reply(uint8_t cmd, uint8_t seq, uint8_t status, const uint8_t *extra, uint8_t n)
{
    uint8_t p[PC_MAX_PAYLOAD];
    if (n > PC_MAX_PAYLOAD - 1) n = PC_MAX_PAYLOAD - 1;
    p[0] = status;
    if (n) memcpy(&p[1], extra, n);
#if PC_DUP_GUARD
    if (s_dup_open) pcf_dup_store(&s_dup, p, (uint8_t)(n + 1u));
#endif
    PcLink_Post((uint8_t)(cmd | 0x80u), seq, p, (uint8_t)(n + 1u));
}

/* Đóng một khung vào out, trả về số byte */
static uint16_t encode_frame(const PcMsg *m, uint8_t *out)
{
    out[0] = 0xAA; out[1] = 0x55; out[2] = m->len; out[3] = m->cmd; out[4] = m->seq;
    memcpy(&out[5], m->payload, m->len);
    uint16_t crc = pcf_crc16_ccitt(&out[2], (size_t)m->len + 3u, 0xFFFFu);
    out[5 + m->len] = (uint8_t)crc;
    out[6 + m->len] = (uint8_t)(crc >> 8);
    return (uint16_t)(m->len + 7u);
}

/* Task gửi duy nhất của USART1.
 *  - Lấy hết gói đang chờ trong queue, đóng liền nhau vào một bộ đệm -> 1 lần DMA.
 *  - Bộ đệm đôi: trong lúc DMA đẩy bộ đệm A, task đã đóng gói tiếp vào bộ đệm B.
 *    Chỉ chờ DMA khi cần khởi động lần truyền kế tiếp. */
static void PcTxTask(void *arg)
{
    (void)arg;
    PcMsg   m;
    uint8_t cur = 0;
    const TickType_t wait_prev = UartDma_TxTimeout(&s_uart, PC_TX_BATCH);

    for (;;) {
        if (xQueueReceive(s_txq, &m, portMAX_DELAY) != pdTRUE) continue;
        uint8_t *buf = s_tx_batch[cur];
        uint16_t n = encode_frame(&m, buf);

        /* gộp thêm các gói đang chờ, miễn còn đủ chỗ cho một khung lớn nhất */
        while (n + PC_FRAME_MAX <= PC_TX_BATCH && xQueueReceive(s_txq, &m, 0) == pdTRUE) {
            n = (uint16_t)(n + encode_frame(&m, &buf[n]));
        }

        UartDma_StartTx(&s_uart, buf, n, wait_prev);   /* chỉ chờ nếu lần trước chưa xong */
        cur ^= 1u;                                     /* lần sau đóng gói vào bộ đệm kia */
    }
}

/* ------------------------------ xử lý lệnh ------------------------------ */
static void dispatch(uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len)
{
    RbStatus st = RB_OK;

    switch (cmd) {
    case PC_CMD_PING: {                 /* trả: ver_major, ver_minor, 6 x u16 phiên bản driver */
        uint8_t v[2 + 2 * NUM_STEPPERS];
        v[0] = FW_VERSION_MAJOR;
        v[1] = FW_VERSION_MINOR;
        for (int j = 0; j < NUM_STEPPERS; j++) {
            uint16_t fw = Zdt_State(g_joint_cfg[j].addr)->fw_ver;
            v[2 + 2 * j] = (uint8_t)fw;
            v[3 + 2 * j] = (uint8_t)(fw >> 8);
        }
        reply(cmd, seq, RB_OK, v, sizeof v);
        return;
    }
    case PC_CMD_GET_DIAG: {
        uint8_t d[PC_MAX_PAYLOAD - 1];
        reply(cmd, seq, RB_OK, d, App_BuildDiag(d));
        return;
    }
    case PC_CMD_LINK_DIAG: {            /* v0.24: [u8 page [, u8 clear]] */
        if (len < 1 || len > 2) { st = RB_ERR_LEN; break; }
        if (p[0] > 7) { st = RB_ERR_PARAM; break; }
        uint8_t d[PC_MAX_PAYLOAD - 1];
        reply(cmd, seq, RB_OK, d, build_link_diag(p[0], len == 2 && p[1] != 0, d));
        return;
    }
    case PC_CMD_MOTION_STATUS: {        /* v0.29 */
        if (len != 0) { st = RB_ERR_LEN; break; }
        uint8_t d[MOTION_STATUS_LEN];
        reply(cmd, seq, RB_OK, d, Motion_BuildStatus(d));
        return;
    }
    case PC_CMD_TRAJ_REPORT: {          /* v0.30 */
        if (len != 0) { st = RB_ERR_LEN; break; }
        uint8_t d[MON_REPORT_LEN];
        if (!Mon_BuildReport(d)) { st = RB_ERR_PARAM; break; }
        reply(cmd, seq, RB_OK, d, sizeof d);
        return;
    }
    case PC_CMD_REC: {                  /* v0.30: hộp đen */
        if (len < 1 || len != (p[0] == 1 ? 3 : 1)) { st = RB_ERR_LEN; break; }
        if (p[0] > 3) { st = RB_ERR_PARAM; break; }
        if (p[0] == 1) {
            enum { kItems = (PC_MAX_PAYLOAD - 1 - 3) / REC_ITEM_LEN };
            uint8_t d[3 + kItems * REC_ITEM_LEN];
            uint8_t n = Mon_RecRead(rd16(&p[1]), kItems, &d[3], &d[2]);
            d[0] = p[1]; d[1] = p[2];
            reply(cmd, seq, RB_OK, d, (uint8_t)(3u + n * REC_ITEM_LEN));
            return;
        }
        if (p[0] == 2) Mon_RecClear();
        if (p[0] == 3) Mon_Trigger(REC_MANUAL, 0);
        uint8_t d[MON_INFO_LEN];
        Mon_RecInfo(d);
        reply(cmd, seq, RB_OK, d, sizeof d);
        return;
    }
    case PC_CMD_CAN_CFG: {              /* v0.25: [] đọc / [u8 auto_ms] đặt */
        if (len > 1) { st = RB_ERR_LEN; break; }
        if (len == 1) {
            uint8_t ms = p[0];
            if (ms != 0 && (ms < ZDT_AUTO_POS_MIN_MS || ms > ZDT_AUTO_POS_MAX_MS)) { st = RB_ERR_PARAM; break; }
            if (Traj_Active()) { st = RB_ERR_BUSY; break; }   /* không đổi nguồn số đọc vị trí giữa quỹ đạo */
            Zdt_AutoConfigure(ms);
        }
        uint8_t d[2] = { Zdt_AutoMs(), auto_alive_mask() };
        reply(cmd, seq, RB_OK, d, sizeof d);
        return;
    }
    case PC_CMD_SERVO_CFG: {            /* 0 B = đọc; 10 B = đặt rồi đọc */
        if (len != 0 && len != 10) { st = RB_ERR_LEN; break; }
        if (len == 10) {
            if (Traj_Active()) { st = RB_ERR_BUSY; break; }   /* không đổi giữa quỹ đạo */
            ServoCfg c = { rd16(&p[0]), rd16(&p[2]), rd16(&p[4]), p[6], p[7], p[8], p[9] };
            if (!Servo_SetCfg(&c)) { st = RB_ERR_PARAM; break; }
        }
        uint8_t o[SERVO_REPORT_LEN];
        reply(cmd, seq, RB_OK, o, Servo_BuildReport(o));
        return;
    }
    case PC_CMD_SERVO_LOG: {            /* [u8 from [, u8 clear]] */
        if (len > 2) { st = RB_ERR_LEN; break; }
        uint8_t o[6 + 8 * 10];
        reply(cmd, seq, RB_OK, o, Servo_BuildLog(len ? p[0] : 0, len == 2 && p[1], o));
        return;
    }
    case PC_CMD_GET_TASKS: {
        uint8_t d[PC_MAX_PAYLOAD - 1];
        reply(cmd, seq, RB_OK, d, App_BuildTaskNames(d, sizeof d));
        return;
    }
    case PC_CMD_TRAJ_BEGIN: {           /* u16 dt_ms | u8 prefill | u16 gain_x100 [| u8 mode | u8 look | u8 fb_pct [| u8 smooth | u8 lead_pct]] */
        if (len != 5 && len != 8 && len != 10) { st = RB_ERR_LEN; break; }
        if (len >= 8) st = Traj_Begin(rd16(p), p[2], rd16(&p[3]), p[5], p[6], p[7]);
        else          st = Traj_Begin(rd16(p), p[2], rd16(&p[3]), TRAJ_MODE_DEFAULT,
                                      TRAJ_LOOKAHEAD_DEFAULT, TRAJ_FB_PCT_DEFAULT);
        if (st == RB_OK && len == 10) {                  /* v0.31 */
            st = Traj_SetShape(p[8], p[9]);
            if (st != RB_OK) Traj_Abort();
        }
        uint8_t o[2] = { TRAJ_BUF_LEN, (PC_MAX_PAYLOAD - 4) / TRAJ_PT_WIRE_BYTES };
        reply(cmd, seq, (uint8_t)st, o, sizeof o);
        return;
    }
    case PC_CMD_TRAJ_POINTS: {          /* u32 first_index | n x điểm */
        uint8_t o[10];
        if (len < 4 + TRAJ_PT_WIRE_BYTES || (len - 4) % TRAJ_PT_WIRE_BYTES != 0) {
            reply(cmd, seq, RB_ERR_LEN, o, traj_short(o));
            return;
        }
        uint32_t first = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        st = Traj_Push(first, &p[4], (uint8_t)((len - 4) / TRAJ_PT_WIRE_BYTES));
        reply(cmd, seq, (uint8_t)st, o, traj_short(o));   /* luôn kèm next_index để PC đồng bộ lại */
        return;
    }
    case PC_CMD_SAFETY_CFG: {           /* v0.21: [u16 wd_ms, u8 vlim_pct, u8 flags] hoặc rỗng = chỉ đọc */
        if (len != 0 && len != 4) { st = RB_ERR_LEN; break; }
        st = (len == 4) ? Traj_SetSafety(rd16(p), p[2], p[3]) : RB_OK;
        TrajSafety sf;
        Traj_GetSafety(&sf);
        uint8_t o[13] = { (uint8_t)sf.wd_ms, (uint8_t)(sf.wd_ms >> 8), sf.vlim_pct, sf.flags,
                          (uint8_t)sf.halts, (uint8_t)(sf.halts >> 8), (uint8_t)(sf.halts >> 16), (uint8_t)(sf.halts >> 24),
                          sf.last_reason,
                          (uint8_t)sf.sls_ticks, (uint8_t)(sf.sls_ticks >> 8), (uint8_t)(sf.sls_ticks >> 16),
                          (uint8_t)(sf.sls_ticks >> 24) };
        reply(cmd, seq, (uint8_t)st, o, sizeof o);
        return;
    }
    case PC_CMD_TRAJ_TRIM: {            /* v0.22: [u16 keep, u8 flags] */
        if (len != 3) { st = RB_ERR_LEN; break; }
        TrajTrim tt;
        memset(&tt, 0, sizeof tt);
        st = Traj_Trim(rd16(p), p[2], &tt);
        uint8_t o[1 + 4 + 4 + 2 + 8 * NUM_JOINTS], *q = o;
        *q++ = tt.state;
        q = wr32(q, tt.next_index);
        q = wr32(q, tt.played);
        *q++ = (uint8_t)tt.kept; *q++ = (uint8_t)(tt.kept >> 8);
        for (uint8_t j = 0; j < NUM_JOINTS; j++) q = wr32(q, (uint32_t)tt.q_last[j]);
        for (uint8_t j = 0; j < NUM_JOINTS; j++) q = wr32(q, (uint32_t)tt.q_prev[j]);
        reply(cmd, seq, (uint8_t)st, o, (uint8_t)(q - o));
        return;
    }
    case PC_CMD_TRAJ_SCALE: {           /* v0.23: [u16 permille, u16 ramp_ms] hoặc rỗng = chỉ đọc */
        TrajScaleInfo si;
        if (len == 4)      st = Traj_SetScale(rd16(p), rd16(&p[2]), &si);
        else if (len == 0) { Traj_GetScale(&si); st = RB_OK; }
        else               { st = RB_ERR_LEN; Traj_GetScale(&si); }
        uint8_t o[1 + 2 + 2 + 4 + 1], *q = o;
        *q++ = si.state;
        *q++ = (uint8_t)si.rate_permille;   *q++ = (uint8_t)(si.rate_permille >> 8);
        *q++ = (uint8_t)si.target_permille; *q++ = (uint8_t)(si.target_permille >> 8);
        q = wr32(q, si.played);
        *q++ = si.fill;
        reply(cmd, seq, (uint8_t)st, o, (uint8_t)(q - o));
        return;
    }
    case PC_CMD_TRAJ_END: {
        uint8_t o[10];
        st = Traj_End();
        reply(cmd, seq, (uint8_t)st, o, traj_short(o));
        return;
    }
    case PC_CMD_TRAJ_STATUS: {
        TrajStatus ts;
        Traj_GetStatus(&ts);
        TrajTrack tk;
        Robot_TrajGetTrack(&tk);
        uint8_t o[21 + 3 + 7 + 2 * NUM_STEPPERS + 4], *q = o;
        *q++ = ts.state; *q++ = ts.fill; *q++ = ts.capacity;
        *q++ = (uint8_t)ts.dt_ms; *q++ = (uint8_t)(ts.dt_ms >> 8);
        q = wr32(q, ts.next_index);
        q = wr32(q, ts.played);
        q = wr32(q, ts.underruns);
        q = wr32(q, ts.late_ticks);
        /* v0.15: chế độ + thống kê bám quỹ đạo */
        *q++ = ts.mode; *q++ = ts.look; *q++ = ts.fb_pct;
        *q++ = (uint8_t)tk.max_err_cdeg; *q++ = (uint8_t)(tk.max_err_cdeg >> 8);
        *q++ = tk.max_err_joint;
        *q++ = (uint8_t)tk.fb_count;   *q++ = (uint8_t)(tk.fb_count >> 8);
        *q++ = (uint8_t)tk.vcap_count; *q++ = (uint8_t)(tk.vcap_count >> 8);
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
            *q++ = (uint8_t)tk.last_err_cdeg[j]; *q++ = (uint8_t)((uint16_t)tk.last_err_cdeg[j] >> 8);
        }
        q = wr32(q, Robot_TrajTxFailCount());
        reply(cmd, seq, RB_OK, o, (uint8_t)(q - o));
        return;
    }
    case PC_CMD_GET_STATE: {
        uint8_t s[ROBOT_STATE_MAX];
        uint8_t n = Robot_BuildState(s);
        reply(cmd, seq, RB_OK, s, n);
        return;
    }
    case PC_CMD_SET_TELEMETRY:
        if (len != 2) { st = RB_ERR_LEN; break; }
        s_tlm_period = rd16(p);
        break;

    case PC_CMD_ENABLE:
        if (len != 2) { st = RB_ERR_LEN; break; }
        st = Robot_Enable(p[0], p[1] != 0);
        break;

    case PC_CMD_MOVE_JOINTS: {          /* mask | 7 x i32 pos | 7 x u16 vel | 6 x u16 acc */
        if (len != 1 + 7 * 4 + 7 * 2 + 6 * 2) { st = RB_ERR_LEN; break; }
        int32_t  pos[NUM_JOINTS];
        uint16_t vel[NUM_JOINTS], acc[NUM_STEPPERS];
        const uint8_t *q = &p[1];
        for (int i = 0; i < NUM_JOINTS; i++)   { pos[i] = rd32(q); q += 4; }
        for (int i = 0; i < NUM_JOINTS; i++)   { vel[i] = rd16(q); q += 2; }
        for (int i = 0; i < NUM_STEPPERS; i++) { acc[i] = rd16(q); q += 2; }
        st = Robot_MoveJoints(p[0], pos, vel, acc);
        break;
    }
    case PC_CMD_MOVE_SYNC: {            /* mask | 7 x i32 pos | u8 speed_pct | u16 min_time_ms */
        if (len != 1 + 7 * 4 + 1 + 2) { st = RB_ERR_LEN; break; }
        int32_t pos[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) pos[i] = rd32(&p[1 + 4 * i]);
        uint32_t t_ms = 0;
        st = Robot_MoveJointsSync(p[0], pos, p[29], rd16(&p[30]), &t_ms);
        uint8_t t[4] = { (uint8_t)t_ms, (uint8_t)(t_ms >> 8), (uint8_t)(t_ms >> 16), (uint8_t)(t_ms >> 24) };
        reply(cmd, seq, (uint8_t)st, t, 4);    /* trả về thời gian chuyển động T (ms) */
        return;
    }
    case PC_CMD_STOP:
        if (len != 1) { st = RB_ERR_LEN; break; }
        st = Robot_Stop(p[0]);
        break;

    case PC_CMD_HOME:
        if (len != 2) { st = RB_ERR_LEN; break; }
        st = Robot_Home(p[0], p[1]);
        break;

    case PC_CMD_SET_ZERO:
        if (len != 1) { st = RB_ERR_LEN; break; }
        st = Robot_SetZero(p[0]);
        break;

    case PC_CMD_CLEAR_PROTECT:
        if (len != 1) { st = RB_ERR_LEN; break; }
        st = Robot_ClearProtect(p[0]);
        break;

    case PC_CMD_STREAM_SETUP: {         /* 6 x u16 vel | 6 x u16 acc */
        if (len != 24) { st = RB_ERR_LEN; break; }
        uint16_t vel[NUM_STEPPERS], acc[NUM_STEPPERS];
        for (int i = 0; i < NUM_STEPPERS; i++) { vel[i] = rd16(&p[2 * i]); acc[i] = rd16(&p[12 + 2 * i]); }
        st = Robot_StreamSetup(vel, acc);
        break;
    }
    case PC_CMD_STREAM_POINT: {         /* 7 x i32 pos | u16 j7_time_ms */
        if (len != 30) { st = RB_ERR_LEN; break; }
        int32_t pos[NUM_JOINTS];
        for (int i = 0; i < NUM_JOINTS; i++) pos[i] = rd32(&p[4 * i]);
        st = Robot_StreamPoint(pos, rd16(&p[28]));
        break;
    }
    case PC_CMD_SERVO_MOVE:             /* id | u16 pwm | u16 time */
        if (len != 5) { st = RB_ERR_LEN; break; }
        st = Robot_ServoMove(p[0], rd16(&p[1]), rd16(&p[3]));
        break;

    case PC_CMD_GRIPPER:                /* u8 state [| u16 time_ms] */
        if (len != 1 && len != 3) { st = RB_ERR_LEN; break; }
        st = Robot_Gripper(p[0], len == 3 ? rd16(&p[1]) : 0);
        break;

    case PC_CMD_SERVO_TORQUE:
        if (len != 2) { st = RB_ERR_LEN; break; }
        st = Robot_ServoTorque(p[0], p[1] != 0);
        break;

    case PC_CMD_ZDT_RAW:                /* addr | code + params (không gồm 6B) */
        if (len < 2 || len > ZDT_CMD_MAX + 1) { st = RB_ERR_LEN; break; }
        st = Robot_ZdtRaw(p[0], &p[1], (uint8_t)(len - 1u));   /* v0.29: lệnh làm motor chạy phải xin quyền */
        break;

    case PC_CMD_SERVO_RAW:              /* chuỗi ASCII, ví dụ "#000PVER!" */
        if (len < 1 || len > SERVO_RAW_MAX) { st = RB_ERR_LEN; break; }
        st = Servo_SendRaw((const char *)p, len) ? RB_OK : RB_ERR_BUSY;
        break;

    case PC_CMD_HOME_SEQ:               /* 1 = homing, 2 = về 0, 0 = huỷ */
        if (len != 1) { st = RB_ERR_LEN; break; }
        if (p[0] == 1) {
            st = HomeSeq_Request();
        } else if (p[0] == 2) {
            st = HomeSeq_RequestPark();
        } else {
            Robot_Stop(0xFF);          /* huỷ = dừng tất cả */
        }
        break;

    case PC_CMD_BOOTLOADER:             /* "BOOT": chống gửi nhầm */
        if (len != 4 || memcmp(p, "BOOT", 4) != 0) { st = RB_ERR_PARAM; break; }
        HomeSeq_Abort();
        Robot_Stop(0xFF);
        App_RequestBootloader();        /* defaultTask nhảy sau khi gói trả lời đã gửi xong */
        break;

    case PC_CMD_SET_FORWARD:
        if (len != 1) { st = RB_ERR_LEN; break; }
        s_forward = p[0];
        break;

    default:
        st = RB_ERR_UNKNOWN;
        break;
    }
    reply(cmd, seq, (uint8_t)st, NULL, 0);
}

/* ------------------------------ nhận ------------------------------------ */
#if PC_DUP_GUARD
/* Lệnh được phép lặp lại (chỉ đọc, hoặc lặp lại vô hại như STOP): không qua bộ lọc khung lặp */
static bool dup_exempt(uint8_t cmd, uint8_t len)
{
    switch (cmd) {
    case PC_CMD_PING: case PC_CMD_GET_STATE: case PC_CMD_SET_TELEMETRY: case PC_CMD_GET_DIAG:
    case PC_CMD_GET_TASKS: case PC_CMD_TRAJ_STATUS: case PC_CMD_LINK_DIAG: case PC_CMD_SET_FORWARD:
    case PC_CMD_STOP: case PC_CMD_SERVO_LOG: case PC_CMD_MOTION_STATUS:
    case PC_CMD_TRAJ_REPORT: case PC_CMD_REC:
        return true;
    case PC_CMD_SERVO_CFG: case PC_CMD_SAFETY_CFG: case PC_CMD_TRAJ_SCALE: case PC_CMD_CAN_CFG:
        return len == 0;                               /* dạng chỉ đọc */
    default:
        return false;
    }
}
#endif

/* Gọi bởi bộ tách khung (trong task pcRx) với mỗi khung đúng CRC */
static void on_frame(void *ctx, uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len, uint16_t crc)
{
    (void)ctx; (void)crc;
#if PC_DUP_GUARD
    if (cmd == PC_CMD_PING) {
        pcf_dup_clear(&s_dup);                         /* PC mở kết nối mới: SEQ bắt đầu lại */
    } else if (!dup_exempt(cmd, len) &&
               pcf_dup_check(&s_dup, cmd, seq, len, crc, (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS))) {
        /* v0.32: không thực thi lại, chỉ gửi lại câu trả lời cũ. PC gửi lại nghĩa là PC còn sống: tính cho watchdog. */
        const PcfDupEntry *e = &s_dup.e[s_dup.last];
        s_last_rx = xTaskGetTickCount();
        if (e->rep_len && PcLink_Post((uint8_t)(cmd | 0x80u), seq, e->rep, e->rep_len)) s_replayed++;
        return;
    } else {
        s_dup_open = !dup_exempt(cmd, len);
    }
#endif
    s_last_rx = xTaskGetTickCount();
    dispatch(cmd, seq, p, len);
#if PC_DUP_GUARD
    s_dup_open = false;
#endif
}

static void PcRxTask(void *arg)
{
    (void)arg;
    uint8_t in[64];

    UartDma_Start(&s_uart);

    for (;;) {
        /* v0.24: chờ tối đa PCF_IDLE_MS. Im lặng mà bộ tách còn khung dở dang -> header đó là giả, tìm lại;
         * đồng thời kiểm tra DMA RX còn chạy không (khởi động lại nếu đã dừng do lỗi). */
        size_t n = UartDma_Read(&s_uart, in, sizeof in, pdMS_TO_TICKS(PCF_IDLE_MS));
        if (n > 0) {
            pcf_feed(&s_parser, in, n, on_frame, NULL);
        } else {
            if (s_parser.n > 0) pcf_idle(&s_parser, on_frame, NULL);
        }
        UartDma_Service(&s_uart);                     /* v0.25: mỗi vòng (đếm cờ lỗi nhận + kiểm tra DMA RX) */
    }
}

/* ------------------------------ hook ------------------------------------ */
static void on_zdt_resp(uint8_t addr, const uint8_t *buf, uint8_t len)
{
    if (s_forward & FWD_ZDT) {
        uint8_t p[PC_MAX_PAYLOAD];
        if (len > PC_MAX_PAYLOAD - 1) len = PC_MAX_PAYLOAD - 1;
        p[0] = addr;
        memcpy(&p[1], buf, len);
        PcLink_Post(PC_EVT_ZDT_RESP, 0, p, (uint8_t)(len + 1u));
    }
    /* Sự kiện quan trọng: tới đích / về home xong / lỗi */
    if (len == 3 && buf[0] != 0x3A && buf[0] != 0x3B && buf[0] != 0x1A) {
        uint8_t st = buf[1];
        if (st == ZDT_ST_DONE || st == ZDT_ST_PARAM_ERR || st == ZDT_ST_FORMAT_ERR || st == ZDT_ST_HOME_FAIL) {
            uint8_t e[3] = { addr, buf[0], st };
            PcLink_Post(PC_EVT_ZDT_STATUS, 0, e, 3);
        }
    }
}

/* v0.27: MCU tự nhận biết lệnh đã xong (driver không gửi 9F): báo cho PC bằng đúng sự kiện như khi có 9F, để các công
 * cụ đang chờ nó (homing_tool.py) chạy như cũ. Không chuyển tiếp vào ZDT_RESP vì đó là dữ liệu thô của driver. */
static void on_zdt_done(uint8_t addr, uint8_t code)
{
    uint8_t e[3] = { addr, code, ZDT_ST_DONE };
    PcLink_Post(PC_EVT_ZDT_STATUS, 0, e, 3);
}

static void on_servo_reply(const char *s, uint8_t len)
{
    if (s_forward & FWD_SERVO) PcLink_Post(PC_EVT_SERVO_RESP, 0, (const uint8_t *)s, len);
}

/* ------------------------------ API ------------------------------------- */
void PcLink_Init(void)
{
    /* v0.24: PC_UART_BAUD (app_config.h) là giá trị duy nhất; nếu usart.c do CubeMX sinh khác thì cấu hình lại.
     * Gọi trước khi scheduler chạy và trước khi bắt đầu nhận DMA. */
    if (huart1.Init.BaudRate != PC_UART_BAUD) {
        huart1.Init.BaudRate = PC_UART_BAUD;
        if (HAL_UART_Init(&huart1) != HAL_OK) Error_Handler();
    }
    pcf_init(&s_parser, PC_MAX_PAYLOAD);
#if PC_DUP_GUARD
    pcf_dup_init(&s_dup, PC_DUP_WINDOW_MS);
#endif
    UartDma_Init(&s_uart, &huart1, s_rx_dma, sizeof s_rx_dma, NULL, 0, 512);
    s_txq = xQueueCreate(PC_TXQ_LEN, sizeof(PcMsg));
    configASSERT(s_txq);
    Zdt_SetRespHook(on_zdt_resp);
    Zdt_SetDoneHook(on_zdt_done);
    Servo_SetReplyHook(on_servo_reply);
    TaskHandle_t h;
    configASSERT(xTaskCreate(PcRxTask, "pcRx", 512, NULL, TASK_PRIO_PC_RX, &h) == pdPASS);
    App_TrackTask(h);
    configASSERT(xTaskCreate(PcTxTask, "pcTx", 384, NULL, TASK_PRIO_PC_TX, &h) == pdPASS);
    App_TrackTask(h);
}

uint16_t   PcLink_TelemetryPeriod(void) { return s_tlm_period; }
TickType_t PcLink_LastRxTick(void)      { return s_last_rx; }

void PcLink_UartRxEvent(uint16_t pos) { UartDma_OnRxEvent(&s_uart, pos); }
void PcLink_UartTxCplt(void)          { UartDma_OnTxCplt(&s_uart); }
void PcLink_UartError(void)           { UartDma_OnError(&s_uart); }
UART_HandleTypeDef *PcLink_Huart(void){ return &huart1; }
