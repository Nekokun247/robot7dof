#include "pc_link.h"
#include "app_main.h"
#include "co.h"
#include "robot_runtime.h"
#include "home_run.h"
#include "ros_motion.h"
#include "commission.h"
#include "traj_rx.h"
#include "app_config.h"
#define FW_STR_(x) #x
#define FW_STR(x) FW_STR_(x)
#define FW_TEXT FW_STR(FW_VERSION_MAJOR) "." FW_STR(FW_VERSION_MINOR) "." FW_STR(FW_VERSION_PATCH) FW_VERSION_SUFFIX
#include "queue.h"
#include "task.h"
#include "uart_dma.h"
#include "zl_servo.h"
#include <string.h>

extern UART_HandleTypeDef huart1;

#define TASK_PRIO_PC_RX (tskIDLE_PRIORITY + 3)
#define TASK_PRIO_PC_TX (tskIDLE_PRIORITY + 3)
#define PC_TXQ_LEN 24
#define PC_TX_BATCH 512 /* mỗi lần DMA gửi tối đa 512 byte (~11.1 ms ở 460800) */
#define PC_FRAME_MAX (PC_MAX_TX_PAYLOAD + 7)

typedef struct
{
    uint8_t cmd;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[PC_MAX_TX_PAYLOAD];
} PcMsg;

static UartDma s_uart;
static uint8_t s_rx_dma[256];
static uint8_t s_tx_batch[2][PC_TX_BATCH]; /* bộ đệm đôi cho DMA TX */
static QueueHandle_t s_txq;
static volatile TickType_t s_last_rx;
static uint32_t s_telemetry_drops; /* CAN task is the sole writer */
static volatile uint32_t s_tx_failed_frames;

/* ------------------------------ tiện ích -------------------------------- */
static uint16_t crc16_ccitt(const uint8_t *d, uint32_t n, uint16_t crc)
{
    while (n--)
    {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}
static volatile uint32_t s_crc_err, s_frames_ok;
uint32_t PcLink_CrcErrors(void) { return s_crc_err; }
uint32_t PcLink_FramesOk(void) { return s_frames_ok; }
/* ------------------------------ gửi ------------------------------------- */
bool PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    if (len > PC_MAX_TX_PAYLOAD)
        return false;
    PcMsg m;
    m.cmd = cmd;
    m.seq = seq;
    m.len = len;
    if (len)
        memcpy(m.payload, payload, len);
    if (xQueueSend(s_txq, &m, 0) == pdTRUE)
        return true;
    if (cmd == PC_TELEMETRY_CMD)
        s_telemetry_drops++;
    return false;
}

void PcLink_ReportTxDiag(uint8_t *out)
{
    const uint32_t values[] = {s_telemetry_drops, s_uart.tx_timeouts,
                               s_uart.tx_start_errors, s_uart.hal_errors,
                               s_tx_failed_frames};
    for (unsigned i = 0; i < sizeof values / sizeof values[0]; i++)
        putle(out + 4 * i, values[i], 4);
}

static void reply(uint8_t cmd, uint8_t seq, uint8_t status, const uint8_t *extra, uint8_t n)
{
    uint8_t p[PC_MAX_PAYLOAD];
    if (n > PC_MAX_PAYLOAD - 1)
        n = PC_MAX_PAYLOAD - 1;
    p[0] = status;
    if (n)
        memcpy(&p[1], extra, n);
    PcLink_Post((uint8_t)(cmd | 0x80u), seq, p, (uint8_t)(n + 1u));
}

/* Đóng một khung vào out, trả về số byte */
static uint16_t encode_frame(const PcMsg *m, uint8_t *out)
{
    out[0] = 0xAA;
    out[1] = 0x55;
    out[2] = m->len;
    out[3] = m->cmd;
    out[4] = m->seq;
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
    PcMsg m;
    uint8_t cur = 0;
    const TickType_t wait_prev = UartDma_TxTimeout(&s_uart, PC_TX_BATCH);

    for (;;)
    {
        if (xQueueReceive(s_txq, &m, portMAX_DELAY) != pdTRUE)
            continue;
        uint8_t *buf = s_tx_batch[cur];
        uint16_t n = encode_frame(&m, buf);
        unsigned frame_count = 1;

        /* gộp thêm các gói đang chờ, miễn còn đủ chỗ cho một khung lớn nhất */
        while (n + PC_FRAME_MAX <= PC_TX_BATCH && xQueueReceive(s_txq, &m, 0) == pdTRUE)
        {
            n = (uint16_t)(n + encode_frame(&m, &buf[n]));
            frame_count++;
        }

        if (!UartDma_StartTx(&s_uart, buf, n, wait_prev))
            s_tx_failed_frames += frame_count;
        cur ^= 1u;                                   /* lần sau đóng gói vào bộ đệm kia */
    }
}

static void dispatch(uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t len)
{
    uint8_t b[96];
#if CO_ROS2
    uint8_t n=0;
    if(cmd==4 && !len){
        reply(cmd,seq,OK,(const uint8_t *)FW_TEXT,sizeof(FW_TEXT)-1);
        return;
    }
    if(!len && (cmd==0x3b || cmd==0x39 || cmd==14)){
        n=cmd==0x3b?port_drive_report(b,false):
          cmd==0x39?port_probe_report(b):port_group_report(b);
        reply(cmd,seq,OK,b,n);
        return;
    }
    uint8_t status=port_ros_command(cmd,p,len,b,&n);
    reply(cmd,seq,status,b,n);
#else
    if (cmd == 1 && !len)
        reply(cmd, seq, OK, (const uint8_t *)"CO01", 4);
    else if (cmd == 2 && !len)
        reply(cmd, seq, OK, b, port_report(b));
    else if (cmd == 3 && !len)
        reply(cmd, seq, OK, b, App_BuildDiag(b));
    else if (cmd == 4 && !len)
        reply(cmd, seq, OK, (const uint8_t *)FW_TEXT, sizeof(FW_TEXT)-1);
    else if (cmd == 0x41 && len == 1) {
        uint8_t n=port_robot_page(p[0],b);
        reply(cmd,seq,n?OK:LOCKED,b,n);
    }
    else if (cmd == 5 && !len)
        reply(cmd, seq, port_scan_start(), NULL, 0);
    else if (cmd == 6 && len == 2) {
        uint8_t n = port_scan_page(p[0], p[1], b);
        reply(cmd, seq, n ? OK : INVALID, b, n);
    }
    else if (cmd == 7 && !len) {
        taskENTER_CRITICAL();
        const uint32_t v[] = {s_uart.ore, s_uart.fe, s_uart.ne, s_uart.pe,
            s_uart.dma_errors, s_uart.rx_restart_errors, s_uart.rx_overflow,
            s_crc_err, s_frames_ok};
        for (unsigned i = 0; i < sizeof v / sizeof v[0]; ++i)
            putle(b + 4 * i, v[i], 4);
        taskEXIT_CRITICAL();
        reply(cmd, seq, OK, b, sizeof v);
    }
    else if (cmd == 8 && !len) {
        uint8_t n=port_hold_report(b);
        reply(cmd,seq,OK,b,n);
    }
    else if (cmd == 9 && !len) {
        uint8_t n=port_post_report(b);
        reply(cmd,seq,OK,b,n);
    }
    else if (cmd == 10 && !len) {
        uint8_t n=port_session_report(b);
        reply(cmd,seq,OK,b,n);
    }
    else if (cmd == 11 && !len) {
        uint8_t n=port_phase_report(b);
        reply(cmd,seq,OK,b,n);
    }
#if CO_PDO_PROBE
#if CO_HOME_WIRE
#if CO_FEEDBACK_WINDOW
    else if (cmd==0x38 && len==3 && !memcmp(p,"T22",3))
        reply(cmd,seq,port_probe_start(2),NULL,0);
#endif
    else if (cmd==0x38 && len==4 && !memcmp(p,"T20C",4))
        reply(cmd,seq,port_probe_start(true),NULL,0);
#endif
    else if (cmd==0x38 && len==3 && !memcmp(p,CO_HOME_WIRE?"T20":CO_CSP_MODEL?"T13":CO_TRAJ_SHADOW?"T12":"T10",3))
        reply(cmd,seq,port_probe_start(false),NULL,0);
#elif CO_GROUP_BENCH
#if CO_GROUP_BENCH == 3
    else if (cmd==0x38 && len==5 && !memcmp(p,"HOME",4) && p[4]==installed_mask && installed_mask)
#else
    else if (cmd==0x38 && len==4 && !memcmp(p,CO_GROUP_BENCH==1?"T11A":"T11B",4))
#endif
        reply(cmd,seq,port_probe_start(false),NULL,0);
    else if ((cmd==0x3b || cmd==0x12) && !len) {
        uint8_t n=port_drive_report(b,cmd==0x12);
        reply(cmd,seq,OK,b,n);
    }
#endif
#if CO_PDO_PROBE || CO_GROUP_BENCH
#if CO_HOME_WIRE
    else if (cmd==0x39 && len==1) {
        uint8_t n=port_wire_page(p[0],b);
        reply(cmd,seq,n?OK:LOCKED,b,n);
    }
#endif
    else if (cmd==0x39 && !len) {
        uint8_t n=port_probe_report(b);
        reply(cmd,seq,OK,b,n);
    }
#endif
#if CO_CSP_MODEL
    else if (cmd==0x3e && len==1) {
        uint8_t n=port_probe_trace_page(p[0],b);
        reply(cmd,seq,n?OK:LOCKED,b,n);
    }
#endif
#if CO_TRAJ_SHADOW
    else if (cmd==0x34 || cmd==0x35 || cmd==0x36 || cmd==0x3c || (CO_CSP_MODEL && cmd==0x3d) || cmd==0x12) {
        uint8_t n=0;
        uint8_t status=port_shadow_receive(cmd,p,len,b,&n);
        reply(cmd,seq,status,b,n);
    }
#endif
#if CO_TRAJ_RX
    else if ((cmd>=0x34 && cmd<=0x37) || cmd==0x12 || cmd==0x3a) {
        static TrajRx receiver;
        uint8_t n=0;
        uint8_t status=traj_receive(&receiver,cmd,p,len,b,&n);
        reply(cmd,seq,status,b,n);
    }
#endif
#if CO_HOME_AUDIT
    else if (cmd==0x3f) {
        uint8_t n=0;
        uint8_t status=port_home_audit(p,len,b,&n);
        reply(cmd,seq,status,b,n);
    }
#endif
    else if (cmd == 13 && len == 3 && !memcmp(p,"T09",3))
        reply(cmd,seq,port_group_start(),NULL,0);
    else if (cmd == 14 && !len) {
        uint8_t n=port_group_report(b);
        reply(cmd,seq,OK,b,n);
    }
    else if (cmd == 12 && len == 1) {
        uint8_t n=port_trace_page(p[0],b);
        reply(cmd,seq,n?OK:LOCKED,b,n);
    }
    else
        reply(cmd, seq, port_cmd(cmd, seq, p, len), NULL, 0);
#endif
}
/* ------------------------------ nhận ------------------------------------ */
typedef enum
{
    S_H1,
    S_H2,
    S_LEN,
    S_CMD,
    S_SEQ,
    S_PAY,
    S_C1,
    S_C2
} PState;

static void PcRxTask(void *arg)
{
    (void)arg;
    uint8_t in[64];
    uint8_t fr[PC_MAX_PAYLOAD + 3]; /* LEN CMD SEQ PAYLOAD */
    uint8_t idx = 0, need = 0, crc_lo = 0;
    PState s = S_H1;

    UartDma_Start(&s_uart);

    for (;;)
    {
        size_t n = UartDma_Read(&s_uart, in, sizeof in, portMAX_DELAY);
        for (size_t i = 0; i < n; i++)
        {
            uint8_t b = in[i];
            switch (s)
            {
            case S_H1:
                if (b == 0xAA)
                    s = S_H2;
                break;
            case S_H2:
                s = (b == 0x55) ? S_LEN : (b == 0xAA ? S_H2 : S_H1);
                break;
            case S_LEN:
                if (b > PC_MAX_PAYLOAD)
                {
                    s = S_H1;
                    break;
                }
                fr[0] = b;
                need = b;
                idx = 1;
                s = S_CMD;
                break;
            case S_CMD:
                fr[idx++] = b;
                s = S_SEQ;
                break;
            case S_SEQ:
                fr[idx++] = b;
                s = need ? S_PAY : S_C1;
                break;
            case S_PAY:
                fr[idx++] = b;
                if (--need == 0)
                    s = S_C1;
                break;
            case S_C1:
                crc_lo = b;
                s = S_C2;
                break;
            case S_C2:
            {
                uint16_t rx = (uint16_t)(crc_lo | (b << 8));
                uint16_t crc = crc16_ccitt(fr, idx, 0xFFFF);
                if (rx == crc)
                {
                    s_last_rx = xTaskGetTickCount();
                    s_frames_ok++;
                    dispatch(fr[1], fr[2], &fr[3], fr[0]);
                }
                else
                {
                    s_crc_err++;
                }
                s = S_H1;
                break;
            }
            }
        }
    }
}
void PcLink_Init(void)
{
    UartDma_Init(&s_uart, &huart1, s_rx_dma, sizeof s_rx_dma, NULL, 0, 512);
    s_txq = xQueueCreate(PC_TXQ_LEN, sizeof(PcMsg));
    configASSERT(s_txq);
    TaskHandle_t h;
    configASSERT(xTaskCreate(PcRxTask, "pcRx", 512, NULL, TASK_PRIO_PC_RX, &h) == pdPASS);
    App_TrackTask(h);
    configASSERT(xTaskCreate(PcTxTask, "pcTx", 448, NULL, TASK_PRIO_PC_TX, &h) == pdPASS);
    App_TrackTask(h);
}
TickType_t PcLink_LastRxTick(void) { return s_last_rx; }

void PcLink_UartRxEvent(uint16_t pos) { UartDma_OnRxEvent(&s_uart, pos); }
void PcLink_UartTxCplt(void) { UartDma_OnTxCplt(&s_uart); }
void PcLink_UartError(void) { UartDma_OnError(&s_uart); }
UART_HandleTypeDef *PcLink_Huart(void) { return &huart1; }
