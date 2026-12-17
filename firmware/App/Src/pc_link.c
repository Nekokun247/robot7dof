/**
 * @file    pc_link.c
 */
#include "pc_link.h"
#include "uart_dma.h"
#include "robot.h"
#include "zdt_can.h"
#include "zl_servo.h"
#include "home_seq.h"
#include "task.h"
#include "queue.h"
#include "app_main.h"
#include "traj.h"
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

/* ------------------------------ tiện ích -------------------------------- */
static uint16_t crc16_ccitt(const uint8_t *d, uint32_t n, uint16_t crc)
{
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++) crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint8_t *wr32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); return p + 4; }

static volatile uint32_t s_crc_err, s_frames_ok;
uint32_t PcLink_CrcErrors(void) { return s_crc_err; }
uint32_t PcLink_FramesOk(void)  { return s_frames_ok; }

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
    return xQueueSend(s_txq, &m, 0) == pdTRUE;     /* không chặn: đầy thì bỏ */
}

static void reply(uint8_t cmd, uint8_t seq, uint8_t status, const uint8_t *extra, uint8_t n)
{
    uint8_t p[PC_MAX_PAYLOAD];
    if (n > PC_MAX_PAYLOAD - 1) n = PC_MAX_PAYLOAD - 1;
    p[0] = status;
    if (n) memcpy(&p[1], extra, n);
    PcLink_Post((uint8_t)(cmd | 0x80u), seq, p, (uint8_t)(n + 1u));
}

/* Đóng một khung vào out, trả về số byte */
static uint16_t encode_frame(const PcMsg *m, uint8_t *out)
{
    out[0] = 0xAA; out[1] = 0x55; out[2] = m->len; out[3] = m->cmd; out[4] = m->seq;
    memcpy(&out[5], m->payload, m->len);
    uint16_t crc = crc16_ccitt(&out[2], (uint32_t)m->len + 3u, 0xFFFF);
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
    case PC_CMD_TRAJ_BEGIN: {           /* u16 dt_ms | u8 prefill | u16 gain_x100 [| u8 mode | u8 look | u8 fb_pct] */
        if (len != 5 && len != 8) { st = RB_ERR_LEN; break; }
        if (len == 8) st = Traj_Begin(rd16(p), p[2], rd16(&p[3]), p[5], p[6], p[7]);
        else          st = Traj_Begin(rd16(p), p[2], rd16(&p[3]), TRAJ_MODE_DEFAULT,
                                      TRAJ_LOOKAHEAD_DEFAULT, TRAJ_FB_PCT_DEFAULT);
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
        st = Zdt_SendRaw(p[0], &p[1], (uint8_t)(len - 1u), pdMS_TO_TICKS(10)) ? RB_OK : RB_ERR_BUSY;
        break;

    case PC_CMD_SERVO_RAW:              /* chuỗi ASCII, ví dụ "#000PVER!" */
        if (len < 1 || len > SERVO_RAW_MAX) { st = RB_ERR_LEN; break; }
        st = Servo_SendRaw((const char *)p, len) ? RB_OK : RB_ERR_BUSY;
        break;

    case PC_CMD_HOME_SEQ:               /* 1 = homing, 2 = về 0, 0 = huỷ */
        if (len != 1) { st = RB_ERR_LEN; break; }
        if (p[0] == 1) {
            st = HomeSeq_Request() ? RB_OK : RB_ERR_HOMING;
        } else if (p[0] == 2) {
            HomeSeqError e = HomeSeq_RequestPark();
            st = (e == HS_ERR_NONE) ? RB_OK : (e == HS_ERR_NOT_HOMED ? RB_ERR_NOT_HOMED : RB_ERR_HOMING);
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
typedef enum { S_H1, S_H2, S_LEN, S_CMD, S_SEQ, S_PAY, S_C1, S_C2 } PState;

static void PcRxTask(void *arg)
{
    (void)arg;
    uint8_t  in[64];
    uint8_t  fr[PC_MAX_PAYLOAD + 3];       /* LEN CMD SEQ PAYLOAD */
    uint8_t  idx = 0, need = 0, crc_lo = 0;
    PState   s = S_H1;

    UartDma_Start(&s_uart);

    for (;;) {
        size_t n = UartDma_Read(&s_uart, in, sizeof in, portMAX_DELAY);
        for (size_t i = 0; i < n; i++) {
            uint8_t b = in[i];
            switch (s) {
            case S_H1:  if (b == 0xAA) s = S_H2; break;
            case S_H2:  s = (b == 0x55) ? S_LEN : (b == 0xAA ? S_H2 : S_H1); break;
            case S_LEN:
                if (b > PC_MAX_PAYLOAD) { s = S_H1; break; }
                fr[0] = b; need = b; idx = 1; s = S_CMD; break;
            case S_CMD: fr[idx++] = b; s = S_SEQ; break;
            case S_SEQ: fr[idx++] = b; s = need ? S_PAY : S_C1; break;
            case S_PAY: fr[idx++] = b; if (--need == 0) s = S_C1; break;
            case S_C1:  crc_lo = b; s = S_C2; break;
            case S_C2: {
                uint16_t rx  = (uint16_t)(crc_lo | (b << 8));
                uint16_t crc = crc16_ccitt(fr, idx, 0xFFFF);
                if (rx == crc) {
                    s_last_rx = xTaskGetTickCount();
                    s_frames_ok++;
                    dispatch(fr[1], fr[2], &fr[3], fr[0]);
                } else {
                    s_crc_err++;
                }
                s = S_H1;
                break;
            }
            }
        }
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

static void on_servo_reply(const char *s, uint8_t len)
{
    if (s_forward & FWD_SERVO) PcLink_Post(PC_EVT_SERVO_RESP, 0, (const uint8_t *)s, len);
}

/* ------------------------------ API ------------------------------------- */
void PcLink_Init(void)
{
    UartDma_Init(&s_uart, &huart1, s_rx_dma, sizeof s_rx_dma, NULL, 0, 512);
    s_txq = xQueueCreate(PC_TXQ_LEN, sizeof(PcMsg));
    configASSERT(s_txq);
    Zdt_SetRespHook(on_zdt_resp);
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
