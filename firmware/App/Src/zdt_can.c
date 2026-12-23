/**
 * @file    zdt_can.c
 */
#include "zdt_can.h"
#include "main.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "app_main.h"
#include "app_time.h"
#include "autorep.h"
#include "can_sched.h"
#include "done_detect.h"
#include "motion_gate.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;

#define ZDT_CHECKSUM        0x6B
#define CAN_TXQ_LEN         32      /* hàng đợi LỆNH ĐIỀU KHIỂN (ưu tiên cao) */
#define CAN_POLLQ_LEN       16      /* hàng đợi LỆNH ĐỌC định kỳ (ưu tiên thấp) */
#define CAN_RXQ_LEN         48      /* số KHUNG chờ xử lý */
#define REASM_BUF           64

#define TASK_PRIO_CAN_RX    (tskIDLE_PRIORITY + 5)
#define TASK_PRIO_CAN_TX    (tskIDLE_PRIORITY + 4)

typedef struct {
    uint8_t  addr;
    uint8_t  len;
    uint8_t  data[ZDT_CMD_MAX];
    uint32_t t_cyc;             /* v0.24: lúc vào hàng đợi (DWT), để đo độ trễ phát */
    uint32_t t_batch;           /* v0.25: lúc task traj thức dậy (chỉ với lệnh có batch = 1) */
    uint8_t  batch;             /* v0.25: 1 = FF cuối lô lệnh của một nhịp quỹ đạo */
    uint8_t  pb_pos;            /* v0.26: sau lệnh này, lên lịch đọc vị trí pb_pos khớp (0 = không) */
    uint8_t  pb_flags;          /* v0.26: ... và đọc cờ 1 khớp */
    uint8_t  pb_win_ms;         /* v0.26.1: PollTask nghỉ bao lâu kể từ lịch này; 0 = không nghỉ (cuối phiên) */
    uint16_t epoch;             /* v0.32: số lần STOP của địa chỉ này lúc tạo lệnh; cũ hơn s_epoch = xếp trước STOP -> bỏ */
} ZdtCmd;

/* v0.32: STOP không đi qua hàng đợi. Trước đây FE xếp sau mọi lệnh đang chờ (mô phỏng: tới 18 ms với F1 x 6 + 3 lô điểm), bị
 * TỪ CHỐI khi hàng đợi đầy, và mất hẳn nếu bus đang chết. Giờ mỗi địa chỉ có một ô yêu cầu, CanTxTask xem trước hàng đợi:
 *  - Không cắt giữa một lô đồng bộ đang gửi dở (FC x 6 rồi FF): driver giữ lại lệnh chờ FF, và FF bất kỳ sau này sẽ làm nó chạy
 *    (manual 5.3.16; manual không nói FE có xoá lệnh đang giữ). Gửi nốt lô (~2 ms) rồi FE.
 *  - Lệnh làm motor chạy được tạo TRƯỚC STOP mà chưa gửi thì bỏ; lệnh tạo sau STOP gửi bình thường.
 *  - Gửi FE không được (bus chết) thì giữ yêu cầu và thử lại; trong lúc đó mọi lệnh chuyển động bị bỏ, nên khi bus sống lại
 *    robot không chạy theo lệnh cũ. */
#define STOP_BATCH_MAX_MS   10u                                 /* lô dở không xong trong chừng này: FE đi ngay */
static volatile uint16_t s_epoch[ZDT_MAX_ADDR + 1];             /* [0] = lệnh broadcast */
static volatile uint32_t s_stop_req, s_abort_req;               /* bit 0 = FE broadcast, bit a = FE / 9C tới driver a */
static volatile uint32_t s_stop_cyc;                            /* lúc có yêu cầu đang chờ (đo độ trễ) */
static volatile TickType_t s_stop_tick;
static bool              s_sync_open;                           /* chỉ CanTxTask: có driver đang giữ lệnh chờ FF */
static volatile ZdtStopStats s_stop_st;

/* v0.26.1: MỌI lệnh phải được tạo qua hàm này. v0.26 khai báo ZdtCmd rồi gán từng trường, bỏ sót pb_pos/pb_flags ở
 * Zdt_SendRaw nên mỗi lệnh mang giá trị rác -> lên lịch đọc thừa (robot 22/12: 84048 lịch cho 12012 lô). */
static void cmd_init(ZdtCmd *c, uint8_t addr)
{
    memset(c, 0, sizeof *c);
    c->addr = addr;
    c->t_cyc = AppTime_Cyc();
    if (addr <= ZDT_MAX_ADDR) c->epoch = s_epoch[addr];
}

#define ZDT_ADDR_MARKER     0xFFu   /* v0.26: mục hàng đợi không gửi khung nào, chỉ mang lịch đọc (pb_*) */

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanFrame;

typedef struct {
    uint8_t buf[REASM_BUF];
    uint8_t len;
    uint8_t expect;
    uint8_t next_pkt;
    uint8_t active;
} Reasm;

static QueueHandle_t     s_txq;          /* lệnh điều khiển */
static QueueHandle_t     s_pollq;        /* lệnh đọc định kỳ */
static QueueHandle_t     s_rxq;
static TaskHandle_t      s_tx_task;
static SemaphoreHandle_t s_tx_free;
static volatile uint8_t  s_busoff_flag;
static volatile uint32_t s_busoff_count;
static volatile uint32_t s_tx_drop;
static volatile uint32_t s_rx_q_drop, s_rx_fifo_lost;               /* v0.24 */
static volatile uint32_t s_ctl_lat_max_us, s_ctl_lat_late, s_ctl_sent;
static volatile uint8_t  s_txq_peak;
/* v0.25 */
static volatile uint32_t s_batch_n, s_batch_max_us, s_batch_late;
static volatile uint64_t s_batch_sum_us;
static volatile uint32_t s_err_total, s_auto_sends;   /* s_err_total chỉ tăng (cửa sổ bảo vệ dùng); xoá = dời mốc */
static volatile uint32_t s_err_base;
static volatile uint8_t  s_tec, s_rec, s_tec_max, s_rec_max, s_psr_seen;
static volatile uint8_t  s_auto_ms = ZDT_AUTO_POS_MS;
static volatile bool     s_auto_force = true;          /* gửi cấu hình cho mọi driver ở lần service đầu */
static AutoRepJoint      s_ar[ZDT_MAX_ADDR + 1];       /* chỉ PollTask (Zdt_AutoService) dùng */
static volatile uint8_t  s_auto_trips;                 /* số lần tự tắt vì lỗi CAN */
static AutoTrip          s_trip;                       /* cửa sổ đếm lỗi của bảo vệ (chỉ PollTask dùng) */

/* v0.26: MCU là bên khởi xướng duy nhất (App/Inc/can_sched.h) */
static TxLock            s_lock[ZDT_MAX_ADDR + 1];     /* đặt: CanTxTask; mở: CanRxTask; mọi truy cập trong critical */
static uint32_t          s_lock_cyc[ZDT_MAX_ADDR + 1]; /* DWT lúc đặt khoá chờ trả lời (đo độ trễ trả lời) */
static volatile uint32_t s_defer_n, s_defer_max_us;    /* lệnh phải chờ khoá: số lần, thời gian chờ lớn nhất */
static volatile uint32_t s_to_read, s_to_ctl;          /* hết giờ chờ trả lời: lệnh đọc (bất thường) / lệnh điều khiển */
static volatile uint32_t s_reply_n, s_reply_max_us;
static volatile uint64_t s_reply_sum_us;
static volatile uint32_t s_unsol_n;                    /* khung driver tự phát (không có lệnh nào đang chờ) */
static volatile uint8_t  s_unsol_addr, s_unsol_code;
static volatile uint32_t s_pb_cycles, s_pb_reads, s_pb_drop;
static volatile TickType_t s_pb_last_tick;             /* lần lên lịch gần nhất (PollTask đọc); 0 = không có */
static volatile uint8_t  s_pb_win_ms;                  /* v0.26.1: cửa sổ PollTask nghỉ sau lần đó */
/* trạng thái lịch đọc: chỉ CanTxTask dùng */
static PbRead            s_pb_list[PB_MAX_READS];
static uint8_t           s_pb_n, s_pb_i, s_pb_rr_pos, s_pb_rr_flags;
static TickType_t        s_pb_t0;

/* v0.25.1: ghi lại lỗi giao thức CAN ngay trong ngắt (xem HAL_FDCAN_ErrorCallback) */
static volatile uint32_t s_perr_irq;                   /* số ngắt PEA (lỗi giao thức, pha phân xử = cả khung CAN 2.0) */
static volatile uint16_t s_lec_cnt[8];                 /* theo mã LEC 0..7 */
static ZdtCanErrRec      s_perr_first, s_perr_last;
static volatile uint8_t  s_perr_have_first;

/* Cộng CEL (8 bit, tự xoá khi đọc ECR) vào tổng lỗi. Gọi được từ ngắt và từ task (task phải che ngắt). */
static inline uint32_t cel_accum(void)
{
    uint32_t ecr = hfdcan1.Instance->ECR;
    s_err_total += (ecr & FDCAN_ECR_CEL_Msk) >> FDCAN_ECR_CEL_Pos;
    return ecr;
}
static ZdtMotorState     s_state[ZDT_MAX_ADDR + 1];
static Reasm             s_reasm[ZDT_MAX_ADDR + 1];
static ZdtRespHook       s_hook;
static ZdtDoneHook       s_done_hook;
static DoneDetect        s_dd[ZDT_MAX_ADDR + 1];       /* v0.27: đặt ở CanTxTask, xét ở CanRxTask; mọi truy cập trong critical */
_Static_assert(DD_MF_ENABLED == ZDT_MF_ENABLED && DD_MF_REACHED == ZDT_MF_REACHED && DD_MF_PROT == ZDT_MF_STALL_PROT &&
               DD_OF_HOMING == ZDT_OF_HOMING && DD_OF_FAIL == ZDT_OF_HOME_FAIL, "done_detect.h lệch zdt_can.h");

/* v0.29: Mark/Unmark từ task home, pcRx, poll; xét ở CanRxTask; mọi truy cập trong critical */
static PwrMark           s_pm[ZDT_MAX_ADDR + 1];
static volatile uint8_t  s_pm_lost[ZDT_MAX_ADDR + 1], s_pm_reread[ZDT_MAX_ADDR + 1];
_Static_assert(PM_FLAG == ZDT_MF_POWER_MARK, "power_mark.h lệch zdt_can.h");

static const uint32_t kDlc[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};

/* ------------------------------ tiện ích -------------------------------- */
static inline void put_be16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static inline void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);  p[3] = (uint8_t)v;
}
static inline uint16_t get_be16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }
static inline uint32_t get_be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static inline uint32_t abs32(int32_t v) { return (v < 0) ? (uint32_t)(-(int64_t)v) : (uint32_t)v; }

/* ------------------------------ phần cứng ------------------------------- */
static void can_hw_start(void)
{
    FDCAN_FilterTypeDef f = {0};
    /* Chỉ nhận khung mở rộng có ID < 0x10000 (Addr <= 255) vào FIFO0 */
    f.IdType       = FDCAN_EXTENDED_ID;
    f.FilterIndex  = 0;
    f.FilterType   = FDCAN_FILTER_MASK;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = 0x00000000u;      /* ID mẫu */
    f.FilterID2    = 0x1FFF0000u;      /* mặt nạ: các bit 16..28 phải = 0 */
    configASSERT(HAL_FDCAN_ConfigFilter(&hfdcan1, &f) == HAL_OK);

    configASSERT(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                 FDCAN_REJECT, FDCAN_REJECT,
                 FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) == HAL_OK);

    configASSERT(HAL_FDCAN_ActivateNotification(&hfdcan1,
                 FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
                 FDCAN_IT_TX_FIFO_EMPTY | FDCAN_IT_BUS_OFF |
                 FDCAN_IT_ARB_PROTOCOL_ERROR,     /* v0.25.1: ghi mã lỗi + khung đang phát (HAL_FDCAN_ErrorCallback) */
                 0) == HAL_OK);

    configASSERT(HAL_FDCAN_Start(&hfdcan1) == HAL_OK);
}

static bool can_tx_frame(uint32_t id, const uint8_t *d, uint8_t n)
{
    FDCAN_TxHeaderTypeDef h = {0};
    h.Identifier          = id;
    h.IdType              = FDCAN_EXTENDED_ID;
    h.TxFrameType         = FDCAN_DATA_FRAME;
    h.DataLength          = kDlc[n];
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch       = FDCAN_BRS_OFF;
    h.FDFormat            = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    h.MessageMarker       = 0;

    /* Đợi tối đa ~20 ms cho tới khi có chỗ trong TX FIFO phần cứng (3 phần tử) */
    for (int i = 0; i < 10; i++) {
        if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0) {
            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, (uint8_t *)d) == HAL_OK) {
                return true;
            }
        }
        xSemaphoreTake(s_tx_free, pdMS_TO_TICKS(2));
    }
    s_tx_drop++;
    return false;
}

/* ------------------------------ ngắt HAL -------------------------------- */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) s_rx_fifo_lost++;   /* v0.24: FIFO phần cứng đã tràn */
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u) return;

    BaseType_t woken = pdFALSE;
    FDCAN_RxHeaderTypeDef rh;
    uint8_t  raw[64];
    CanFrame f;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0u) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rh, raw) != HAL_OK) break;
        if (rh.IdType != FDCAN_EXTENDED_ID) continue;
        uint32_t dlc = rh.DataLength;
        if (dlc > 0xFu) dlc >>= 16;         /* tương thích HAL cũ (DLC dịch trái 16 bit) */
        if (dlc > 8u)   dlc = 8u;
        f.id  = rh.Identifier;
        f.dlc = (uint8_t)dlc;
        memcpy(f.data, raw, 8);
        if (xQueueSendFromISR(s_rxq, &f, &woken) != pdTRUE) s_rx_q_drop++;   /* v0.24: trước đây mất lặng lẽ */
    }
    portYIELD_FROM_ISR(woken);
}

void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan)
{
    (void)hfdcan;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_tx_free, &woken);      /* cho can_tx_frame đang chờ chỗ trống */
    if (s_tx_task) vTaskNotifyGiveFromISR(s_tx_task, &woken);  /* cho lệnh poll đang chờ FIFO trống */
    portYIELD_FROM_ISR(woken);
}

/* v0.25.1: lỗi giao thức CAN (PEA). Chạy trong ngắt, ngay khi FDCAN phát hiện lỗi, nên PSR.LEC/ACT còn là của
 * lỗi này: LEC bị ghi đè thành 0 khi khung kế tiếp (thường là chính khung phát lại, sau ≥ 20 bit) thành công, và
 * thành 7 khi PSR được đọc. Khung đang phát = phần tử ở chỉ số lấy ra (TFGI) của Tx FIFO, nếu còn chờ trong TXBRP
 * (fdcan.c: TxFifoQueueMode = FIFO; khung bị lỗi được phát lại nên vẫn còn chờ).
 * Lưu ý HAL: hfdcan->ErrorCode chỉ được HAL cộng dồn, không tự xoá, và HAL gọi ErrorCallback ở MỌI ngắt khi
 * ErrorCode != 0. Vì vậy chỉ xử lý khi cờ PEA có trong ErrorCode rồi xoá cờ đó. */
#define FDCAN_TXEL_SIZE   (18u * 4u)     /* RM0440: phần tử Tx buffer của FDCAN trên G4 = 18 word (cùng SRAMCAN_TFQ_SIZE của HAL) */
void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan != &hfdcan1) return;
    uint32_t ec = hfdcan->ErrorCode;
    if ((ec & HAL_FDCAN_ERROR_PROTOCOL_ARBT) == 0u) return;
    hfdcan->ErrorCode = ec & ~HAL_FDCAN_ERROR_PROTOCOL_ARBT;

    uint32_t psr = hfdcan->Instance->PSR;             /* đọc trước: LEC của lỗi này */
    uint32_t ecr = cel_accum();
    uint8_t  lec = (uint8_t)((psr & FDCAN_PSR_LEC_Msk) >> FDCAN_PSR_LEC_Pos);
    s_perr_irq++;
    if (s_lec_cnt[lec] < 0xFFFFu) s_lec_cnt[lec]++;

    ZdtCanErrRec r;
    r.t_ms = (uint32_t)(xTaskGetTickCountFromISR() * portTICK_PERIOD_MS);
    r.lec  = lec;
    r.act  = (uint8_t)((psr & FDCAN_PSR_ACT_Msk) >> FDCAN_PSR_ACT_Pos);
    r.tec  = (uint8_t)((ecr & FDCAN_ECR_TEC_Msk) >> FDCAN_ECR_TEC_Pos);
    r.rec  = (uint8_t)((ecr & FDCAN_ECR_REC_Msk) >> FDCAN_ECR_REC_Pos);
    r.pend = (uint8_t)(hfdcan->Instance->TXBRP & 0x7u);
    r.tx_id = 0xFFFFFFFFu;
    r.code = 0;
    uint32_t gi = (hfdcan->Instance->TXFQS & FDCAN_TXFQS_TFGI_Msk) >> FDCAN_TXFQS_TFGI_Pos;
    if (gi < 3u && (r.pend & (1u << gi))) {
        const volatile uint32_t *el = (const volatile uint32_t *)(hfdcan->msgRam.TxFIFOQSA + gi * FDCAN_TXEL_SIZE);
        uint32_t t0 = el[0];
        r.tx_id = (t0 & (1u << 30)) ? (t0 & 0x1FFFFFFFu) : ((t0 >> 18) & 0x7FFu);   /* T0: XTD bit 30 */
        r.code  = (uint8_t)(el[2] & 0xFFu);                                           /* byte dữ liệu đầu */
    }
    if (!s_perr_have_first) { s_perr_first = r; s_perr_have_first = 1; }
    s_perr_last = r;
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    (void)hfdcan;
    if (ErrorStatusITs & FDCAN_IT_BUS_OFF) {
        s_busoff_flag = 1;
        s_busoff_count++;
    }
}

static uint8_t build_read(uint8_t code, uint8_t *b);

/* ------------------------------ khoá theo driver (v0.26) ----------------- */
#define kLockTicks (ZDT_REPLY_LOCK_MS + 1u)          /* = txlock_ticks(ZDT_REPLY_LOCK_MS) */

/* true = driver addr đang khoá (CanTxTask gọi trước khi gửi tới addr). Hết giờ chờ trả lời được đếm ở đây (một
 * lần), phân theo loại lệnh đã đặt khoá. */
static uint8_t s_lock_is_read[ZDT_MAX_ADDR + 1];

static bool addr_locked_count(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return false;
    bool timed_out;
    taskENTER_CRITICAL();
    bool l = txlock_check(&s_lock[addr], (uint32_t)xTaskGetTickCount(), kLockTicks, &timed_out);
    taskEXIT_CRITICAL();
    if (timed_out) { if (s_lock_is_read[addr]) s_to_read++; else s_to_ctl++; }
    return l;
}

/* v0.30: lệnh NHIỀU KHUNG (F1, FD, CD) tới driver k chờ các driver có ID CAO HƠN k trả lời xong. Khung của MCU tới ID thấp luôn
 * thắng phân xử, nên một chuỗi lệnh nhiều khung J1..J6 (3-5 ms) giữ bus đủ lâu để khoá chờ của J5 / J6 hết hạn trong khi câu trả
 * lời của chúng còn đang đợi bus; MCU gửi tiếp tới đúng driver đó -> hai bên cùng ID. Driver ID thấp hơn thì tự thắng phân xử nên
 * không cần chờ; các chuỗi lệnh đều đi từ J1 tới J6 nên bình thường không tốn thêm thời gian. Lô quỹ đạo (FC, 1 khung) không chờ. */
static bool higher_pending(const ZdtCmd *c)
{
    if (c->len < 8u) return false;                     /* mã + 7 byte (gồm 6B) = 1 khung */
    bool any = false;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        uint8_t a = g_joint_cfg[j].addr;
        if (a > c->addr && addr_locked_count(a)) any = true;
    }
    return any;
}

/* Đặt khoá TRƯỚC khi đưa lệnh vào FIFO phát: CanRxTask (ưu tiên cao hơn) có thể nhận trả lời ngay sau khi khung
 * cuối được phát; nếu khoá đặt sau, trả lời có thể tới trước và bị tính là khung tự phát. Gửi lỗi -> lock_cancel. */
static void lock_before_send(const ZdtCmd *c)
{
    uint32_t now = (uint32_t)xTaskGetTickCount();
    if (c->addr == ZDT_BROADCAST) {                    /* broadcast: khoảng yên lặng cho mọi driver */
        for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
            uint8_t a = g_joint_cfg[j].addr;
            if (a > ZDT_MAX_ADDR) continue;
            (void)addr_locked_count(a);                /* đếm hết giờ của khoá cũ (nếu có) trước khi ghi đè */
            taskENTER_CRITICAL();
            txlock_set(&s_lock[a], now, true);
            taskEXIT_CRITICAL();
        }
        return;
    }
    if (c->addr > ZDT_MAX_ADDR) return;
    (void)addr_locked_count(c->addr);
    s_lock_is_read[c->addr] = (c->len == 1u);          /* lệnh đọc = 1 byte mã (build_read): luôn có trả lời */
    taskENTER_CRITICAL();
    txlock_set(&s_lock[c->addr], now, false);
    s_lock_cyc[c->addr] = AppTime_Cyc();
    taskEXIT_CRITICAL();
}

/* CanRxTask: đã nhận đủ một khung trả lời từ addr. */
static void lock_cancel(const ZdtCmd *c)
{
    if (c->addr == ZDT_BROADCAST || c->addr > ZDT_MAX_ADDR) return;   /* khoảng yên lặng tự hết, vô hại */
    taskENTER_CRITICAL();
    s_lock[c->addr].await = 0;
    s_lock[c->addr].quiet = 0;
    taskEXIT_CRITICAL();
}

static void lock_on_rx(uint8_t addr, uint8_t code)
{
    bool was_await, expected;
    uint32_t t0 = 0;
    taskENTER_CRITICAL();
    expected = txlock_release(&s_lock[addr], &was_await);
    if (was_await) t0 = s_lock_cyc[addr];
    taskEXIT_CRITICAL();
    if (was_await) {
        uint32_t us = AppTime_CycToUs(AppTime_Cyc() - t0);
        taskENTER_CRITICAL();
        s_reply_n++;
        s_reply_sum_us += us;
        if (us > s_reply_max_us) s_reply_max_us = us;
        taskEXIT_CRITICAL();
        if (s_tx_task) xTaskNotifyGive(s_tx_task);     /* CanTxTask có thể đang chờ khoá này */
    }
    if (!expected) { s_unsol_n++; s_unsol_addr = addr; s_unsol_code = code; }
}

/* ---------------- v0.27: nhận biết hoàn thành (App/Inc/done_detect.h) ---------------- */
static const int8_t s_read_sign_cfg[NUM_STEPPERS] = ZDT_READ_SIGN;

/* Chiều của số đọc 0x36 so với chiều lệnh; 0 = chưa biết (chưa đọc được 1A) */
int Zdt_ReadSign(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return 0;
    for (uint8_t j = 0; j < NUM_STEPPERS; j++)
        if (g_joint_cfg[j].addr == addr && s_read_sign_cfg[j] != 0) return s_read_sign_cfg[j];
    if (!s_state[addr].drv_flags_valid) return 0;
    return (s_state[addr].drv_flags & ZDT_DF_MOTDIR_CCW) ? -1 : 1;
}

static void dd_cancel(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return;
    taskENTER_CRITICAL();
    dd_stop(&s_dd[addr]);
    taskEXIT_CRITICAL();
}

/* CanTxTask, sau lock_before_send, NGAY TRƯỚC khi gửi: driver không còn nợ trả lời nào, nên mọi số đọc nhận được từ
 * đây đều được hỏi SAU lệnh này. Xem được cả lệnh thô từ PC (homing_tool). */
static void dd_on_tx(const ZdtCmd *c)
{
    const uint8_t *b = c->data;
    switch (b[0]) {
    case 0x9A: case 0x9C: case 0xFD: case 0xFE: case 0xF3: case 0x0A:
    case 0xF1: case 0xF5: case 0xF6: case 0xFB: case 0xFC: case 0xCB: case 0xCD: break;
    default: return;                                            /* lệnh đọc, FF, cấu hình: không ảnh hưởng */
    }
    if (c->addr == ZDT_BROADCAST) {
        for (uint8_t a = 0; a <= ZDT_MAX_ADDR; a++) dd_cancel(a);
        return;
    }
    if (c->addr > ZDT_MAX_ADDR) return;
    ZdtMotorState *s = &s_state[c->addr];
    DoneDetect *d = &s_dd[c->addr];
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    int sg = Zdt_ReadSign(c->addr);

    taskENTER_CRITICAL();
    dd_stop(d);
    if (b[0] == 0x9A) {
        s->homed = 0;                                           /* lệnh thô không qua Zdt_Home */
        dd_start_home(d, now);
    } else if (b[0] == 0xFD && c->len >= 14u && s->pos_valid && sg != 0 &&
               (b[12] == ZDT_MODE_ABS || b[12] == ZDT_MODE_REL_NOW)) {
        int64_t t = (int64_t)get_be32(&b[8]) * ZDT_POS_READ_SCALE / ZDT_POS_CMD_SCALE * sg;
        if (b[1]) t = -t;
        if (b[12] == ZDT_MODE_REL_NOW) t += s->pos_raw;
        if (t >= INT32_MIN && t <= INT32_MAX) {
            s->reached = 0;
            dd_start_move(d, (int32_t)t, s->pos_raw, now);
        }
    }
    taskEXIT_CRITICAL();
}

/* CanRxTask: bộ nhận biết vừa kết luận. Driver đã tự báo 9F rồi thì không báo lần nữa. */
static void dd_done(uint8_t addr, uint8_t ev)
{
    ZdtMotorState *s = &s_state[addr];
    if (ev & DD_EV_HOME) {
        if (s->homed) return;
        s->homed = 1;
        if (s_done_hook) s_done_hook(addr, 0x9A);
    } else if (ev & DD_EV_MOVE) {
        if (s->reached) return;
        s->reached = 1;
        if (s_done_hook) s_done_hook(addr, 0xFD);
    }
}

/* ------------------------------ task TX --------------------------------- */
/* Gửi một lệnh: chia gói [code][7 byte], gói sau lặp lại code, ID = (addr<<8)|pkt */
static bool send_cmd(const ZdtCmd *c)
{
    /* v0.25: lệnh đọc vị trí -> trả lời 0x36 kế tiếp là "được hỏi"; 0x36 không có lệnh chờ = driver tự gửi */
    if (c->len == 1 && c->data[0] == 0x36 && c->addr <= ZDT_MAX_ADDR) s_state[c->addr].pos_req_pending = 1;
    uint8_t full[ZDT_CMD_MAX + 1];
    uint8_t fr[8];
    memcpy(full, c->data, c->len);
    full[c->len] = ZDT_CHECKSUM;
    uint8_t total = (uint8_t)(c->len + 1u);
    uint8_t pos = 1, pkt = 0;

    do {
        uint8_t n = (uint8_t)(total - pos);
        if (n > 7u) n = 7u;
        fr[0] = full[0];
        memcpy(&fr[1], &full[pos], n);
        pos = (uint8_t)(pos + n);
        if (!can_tx_frame(((uint32_t)c->addr << 8) | pkt, fr, (uint8_t)(n + 1u))) return false;
        pkt++;
    } while (pos < total);
    /* v0.30: khoá được đặt TRƯỚC khi khung đầu vào FIFO; khi bus bận, chờ chỗ trong FIFO có thể mất vài ms và ăn hết thời gian
     * chờ trả lời: khoá hết hạn, MCU gửi lệnh kế tới driver vẫn còn nợ câu trả lời của lệnh này. Tính lại từ lúc khung cuối đã
     * vào FIFO. Trả lời đã tới rồi thì khoá đã mở, lệnh này không đặt lại. */
    if (c->addr != ZDT_BROADCAST && c->addr <= ZDT_MAX_ADDR) {
        taskENTER_CRITICAL();
        txlock_refresh(&s_lock[c->addr], (uint32_t)xTaskGetTickCount());
        taskEXIT_CRITICAL();
    }
    return true;
}

/* Lập lịch 2 mức:
 *  1. Lệnh điều khiển (s_txq) luôn được gửi trước, ngay khi có.
 *  2. Lệnh đọc (s_pollq) chỉ được đưa vào phần cứng khi TX FIFO (3 chỗ) TRỐNG HẲN,
 *     nên một lệnh điều khiển tới sau chỉ phải chờ tối đa 1 khung đọc (~0.2 ms).
 *  Task ngủ bằng task notification: bên gửi và ngắt "TX FIFO empty" đánh thức nó. */
#define kPbDelayTicks (ZDT_PB_DELAY_MS + 1u)        /* đủ ZDT_PB_DELAY_MS dù lên lịch giữa tick */

/* v0.26: lên lịch đọc sau một lô (hoặc nhịp không có lô). Lịch cũ chưa xong thì bỏ phần còn lại. */
static void pb_schedule(uint8_t n_pos, bool flags, uint8_t win_ms)
{
    uint8_t addrs[NUM_STEPPERS];
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) addrs[j] = g_joint_cfg[j].addr;
    if (s_pb_i < s_pb_n) s_pb_drop += (uint32_t)(s_pb_n - s_pb_i);
    s_pb_n = pb_build(&s_pb_rr_pos, &s_pb_rr_flags, n_pos, flags, addrs, NUM_STEPPERS, s_pb_list);
    s_pb_i = 0;
    s_pb_t0 = xTaskGetTickCount();
    s_pb_win_ms = win_ms;
    s_pb_last_tick = (win_ms == 0u) ? 0u : (s_pb_t0 ? s_pb_t0 : 1u);   /* 0 = trả việc đọc cho PollTask ngay */
    s_pb_cycles++;
}

/* Lệnh có cờ đồng bộ: driver giữ lại chờ FF. FC theo cờ của F1, firmware luôn đặt F1 với sync = 1. */
static bool cmd_waits_ff(const ZdtCmd *c)
{
    const uint8_t *b = c->data;
    switch (b[0]) {
    case 0xFC:            return true;
    case 0xFB: case 0xCB: return c->len > 9u && b[9] != 0u;
    case 0xFD: case 0xCD: return c->len > 13u && b[13] != 0u;
    case 0xF6:            return c->len > 6u && b[6] != 0u;
    case 0x9A:            return c->len > 2u && b[2] != 0u;
    default:              return false;
    }
}

/* Gửi một yêu cầu 9C / FE đang chờ. true = đã gửi hoặc đang chờ khoá; false = bus không nhận (yêu cầu còn nguyên). */
static bool stop_service(void)
{
    uint8_t a = 0;
    bool abort_home = false;
    uint32_t ab = s_abort_req, st = s_stop_req;
    if (ab) {                                          /* 9C trước FE, như thứ tự cũ của home_seq.c */
        abort_home = true;
        for (a = 1; a <= ZDT_MAX_ADDR && !(ab & (1uL << a)); a++) { }
    } else if (!(st & 1u)) {
        for (a = 1; a <= ZDT_MAX_ADDR && !(st & (1uL << a)); a++) { }
    }
    if (a > ZDT_MAX_ADDR) { s_abort_req = 0; return true; }
    if (a != ZDT_BROADCAST && addr_locked_count(a)) { ulTaskNotifyTake(pdTRUE, 1); return true; }

    uint32_t took, t0 = s_stop_cyc;
    ZdtCmd c;
    cmd_init(&c, a);
    taskENTER_CRITICAL();                              /* xoá TRƯỚC khi gửi: STOP mới tới giữa chừng sẽ được gửi thêm lần nữa */
    if (abort_home) { took = 1uL << a; s_abort_req &= ~took; }
    else            { took = a ? (1uL << a) : s_stop_req; s_stop_req &= ~took; }
    taskEXIT_CRITICAL();
    if (abort_home) { c.len = 2; c.data[0] = 0x9C; c.data[1] = 0x48; }
    else            { c.len = 3; c.data[0] = 0xFE; c.data[1] = 0x98; c.data[2] = 0; }
    lock_before_send(&c);
    dd_on_tx(&c);
    if (!send_cmd(&c)) {
        lock_cancel(&c);
        taskENTER_CRITICAL();
        if (abort_home) s_abort_req |= took; else s_stop_req |= took;
        s_stop_st.retry++;
        taskEXIT_CRITICAL();
        return false;
    }
    if (a == ZDT_BROADCAST) s_sync_open = false;
    if (!abort_home) {
        uint32_t us = AppTime_CycToUs(AppTime_Cyc() - t0);
        taskENTER_CRITICAL();
        s_stop_st.n++;
        s_stop_st.last_us = us;
        if (us > s_stop_st.max_us) s_stop_st.max_us = us;
        taskEXIT_CRITICAL();
    }
    return true;
}

static void CanTxTask(void *arg)
{
    (void)arg;
    ZdtCmd c;
    bool deferring = false;
    bool stop_failed = false;                          /* v0.32: FE vừa không gửi được: cho hàng đợi chạy một vòng rồi thử lại */
    uint32_t defer_t0 = 0;

    for (;;) {
        /* v0.25: lỗi giao thức CAN. CEL (8 bit) tự xoá khi đọc -> chỉ đọc ở đây và cộng dồn. */
        {
            taskENTER_CRITICAL();                              /* ngắt lỗi CAN cũng đọc ECR (CEL tự xoá khi đọc) */
            uint32_t ecr = cel_accum();
            taskEXIT_CRITICAL();
            /* PSR: chỉ lấy EW/EP/BO. Đọc PSR làm LEC = 7; LEC của từng lỗi do ngắt PEA lấy (HAL_FDCAN_ErrorCallback). */
            uint32_t psr = hfdcan1.Instance->PSR;
            uint8_t tec = (uint8_t)((ecr & FDCAN_ECR_TEC_Msk) >> FDCAN_ECR_TEC_Pos);
            uint8_t rec = (uint8_t)((ecr & FDCAN_ECR_REC_Msk) >> FDCAN_ECR_REC_Pos);
            s_tec = tec; s_rec = rec;
            if (tec > s_tec_max) s_tec_max = tec;
            if (rec > s_rec_max) s_rec_max = rec;
            s_psr_seen |= (uint8_t)(((psr & FDCAN_PSR_EW) ? 1u : 0u) | ((psr & FDCAN_PSR_EP) ? 2u : 0u) |
                                    ((psr & FDCAN_PSR_BO) ? 4u : 0u));
        }
        if (s_busoff_flag) {
            /* Bus-off: phần cứng đặt INIT=1. Xoá INIT để bắt đầu quá trình phục hồi. */
            s_busoff_flag = 0;
            CLEAR_BIT(hfdcan1.Instance->CCCR, FDCAN_CCCR_INIT);
        }

        UBaseType_t waiting = uxQueueMessagesWaiting(s_txq);
        if (waiting > s_txq_peak) s_txq_peak = (uint8_t)waiting;
        /* 0. v0.32: STOP. Lô dở thì gửi nốt lô trước (phần còn lại của lô đang ở đầu hàng đợi). */
        bool dead = stop_failed;                              /* vòng này: bus không nhận FE */
        stop_failed = false;
        if ((s_stop_req | s_abort_req) && !dead &&
            !(s_sync_open && waiting > 0u && (TickType_t)(xTaskGetTickCount() - s_stop_tick) < pdMS_TO_TICKS(STOP_BATCH_MAX_MS))) {
            stop_failed = !stop_service();
            continue;
        }
        if (xQueuePeek(s_txq, &c, 0) == pdTRUE) {             /* 1. điều khiển (giữ đúng thứ tự hàng đợi) */
            if (c.len > 0u && c.addr <= ZDT_MAX_ADDR && (mg_raw_class(c.data[0]) & MG_RAW_MOTION)) {
                uint32_t req = s_stop_req;
                bool old = c.epoch != s_epoch[c.addr];        /* tạo trước một STOP của driver này */
                if (req && !dead && !s_sync_open) continue;   /* STOP vừa tới sau lần xem ở trên */
                bool finishing = s_sync_open && (req & (1u | (1uL << c.addr)));   /* đang gửi nốt lô trước khi FE */
                if (dead || (old && !finishing)) {
                    (void)xQueueReceive(s_txq, &c, 0);
                    s_stop_st.dropped++;
                    deferring = false;
                    if (dead) s_sync_open = false;
                    continue;
                }
            }
            bool unicast = (c.len > 0u && c.addr != ZDT_BROADCAST && c.addr != ZDT_ADDR_MARKER);
            if (unicast && (addr_locked_count(c.addr) || higher_pending(&c))) {   /* v0.26: driver đích đang (có thể) phát */
                if (!deferring) { deferring = true; defer_t0 = AppTime_Cyc(); }
                ulTaskNotifyTake(pdTRUE, 1);                   /* RX mở khoá sẽ đánh thức; không thì 1 tick */
                continue;
            }
            (void)xQueueReceive(s_txq, &c, 0);
            if (deferring) {
                uint32_t dus = AppTime_CycToUs(AppTime_Cyc() - defer_t0);
                s_defer_n++;
                if (dus > s_defer_max_us) s_defer_max_us = dus;
                deferring = false;
            }
            bool sent = false;
            if (c.len > 0u && c.addr != ZDT_ADDR_MARKER) {
                lock_before_send(&c);
                dd_on_tx(&c);
                sent = send_cmd(&c);
                if (!sent) lock_cancel(&c);
                if (c.data[0] == 0xFF && c.addr == ZDT_BROADCAST) s_sync_open = false;
                else if (sent && cmd_waits_ff(&c)) s_sync_open = true;
            }
            if (sent) {                                        /* v0.24: đo độ trễ hàng đợi + FIFO */
                uint32_t now = AppTime_Cyc();
                uint32_t us = AppTime_CycToUs(now - c.t_cyc);
                if (us > s_ctl_lat_max_us) s_ctl_lat_max_us = us;
                if (us > ZDT_CTL_LATE_US) s_ctl_lat_late++;
                s_ctl_sent++;
                if (c.batch) {                                 /* v0.25: cả lô của nhịp quỹ đạo */
                    uint32_t bu = AppTime_CycToUs(now - c.t_batch);
                    taskENTER_CRITICAL();                  /* nhất quán với Get/ClearCanStats (u64 không nguyên tử) */
                    s_batch_n++;
                    s_batch_sum_us += bu;
                    if (bu > s_batch_max_us) s_batch_max_us = bu;
                    if (bu > ZDT_BATCH_LATE_US) s_batch_late++;
                    taskEXIT_CRITICAL();
                }
            }
            if (c.pb_pos || c.pb_flags) pb_schedule(c.pb_pos, c.pb_flags != 0u, c.pb_win_ms);   /* v0.26: lịch đọc sau lô */
            continue;
        }
        if (s_pb_i < s_pb_n) {                                 /* 2. v0.26: đọc theo lịch sau lô quỹ đạo */
            if ((uint32_t)(xTaskGetTickCount() - s_pb_t0) < kPbDelayTicks) {
                ulTaskNotifyTake(pdTRUE, 1);
                continue;
            }
            const PbRead *r = &s_pb_list[s_pb_i];
            if (r->code == 0x36 && Zdt_AutoPosAlive(r->addr)) { s_pb_i++; continue; }   /* thử nghiệm CAN_CFG > 0 */
            if (addr_locked_count(r->addr)) { ulTaskNotifyTake(pdTRUE, 1); continue; }
            ZdtCmd rc;
            cmd_init(&rc, r->addr);
            rc.len = build_read(r->code, rc.data);
            s_pb_i++;
            lock_before_send(&rc);
            if (send_cmd(&rc)) s_pb_reads++; else lock_cancel(&rc);
            continue;
        }
        /* 3. đọc định kỳ (PollTask). v0.26: không chen vào lúc quỹ đạo chạy (lệnh đọc cũ còn trong hàng đợi chờ tới
         * khi quỹ đạo dừng), để không khoá một driver ngay trước lô lệnh kế tiếp. */
        if (!Zdt_PostBatchActive() && xQueuePeek(s_pollq, &c, 0) == pdTRUE) {
            if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) >= 3u && !addr_locked_count(c.addr) &&
                xQueueReceive(s_pollq, &c, 0) == pdTRUE) {
                lock_before_send(&c);
                if (!send_cmd(&c)) lock_cancel(&c);
                continue;
            }
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));        /* chờ FIFO trống / khoá mở / lệnh mới */
            continue;
        }
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));           /* không có việc: ngủ */
    }
}

/* ------------------------------ task RX --------------------------------- */
/* Tổng số byte phản hồi (gồm mã lệnh + dữ liệu + 6B, không gồm địa chỉ) */
static uint8_t resp_expected_len(const uint8_t *d, uint8_t dlc)
{
    switch (d[0]) {
    case 0x42: case 0x43:            /* byte thứ 2 = tổng số byte (gồm cả địa chỉ) */
        if (dlc >= 2 && d[1] >= 3 && d[1] <= REASM_BUF) return (uint8_t)(d[1] - 1);
        break;
    case 0x32: case 0x33: case 0x34: case 0x36: case 0x37: return 7;
    case 0x4D: return 16;
    case 0x22: return 17;
    case 0x21: return 19;            /* PID của firmware X */
    default: break;
    }
    return dlc;
}

/* v0.29: byte trạng thái motor (3A / 3C) vừa nhận */
static void on_motor_flags(uint8_t addr, uint8_t mf)
{
    ZdtMotorState *s = &s_state[addr];
    s->motor_flags = mf;
    s->flags_tick  = xTaskGetTickCount();
    taskENTER_CRITICAL();
    PmEvent ev = pm_on_flags(&s_pm[addr], mf);
    if (ev == PM_EV_LOST)        s_pm_lost[addr] = 1;
    else if (ev == PM_EV_REREAD) s_pm_reread[addr] = 1;         /* chưa chắc: Zdt_PowerService đọc lại ngay */
    else                         s->coord_check = 0;            /* cờ còn nguyên, hoặc khớp không được theo dõi */
    if (ev == PM_EV_LOST)        s->coord_check = 1;            /* chặn quỹ đạo mới tới khi Motion_Service xử lý xong */
    taskEXIT_CRITICAL();
}

static void handle_response(uint8_t addr, const uint8_t *b, uint8_t len)
{
    if (len < 2 || b[len - 1] != ZDT_CHECKSUM) return;

    ZdtMotorState *s = &s_state[addr];
    if (s->last_rx_tick != 0 && !Zdt_IsOnline(addr)) s->coord_check = 1;
    s->last_rx_tick = xTaskGetTickCount();
    uint8_t code = b[0];
    bool unsolicited = false;

    switch (code) {
    case 0x36:                                   /* vị trí thực */
        if (len >= 7) {
            uint32_t v = get_be32(&b[2]);
            TickType_t now = xTaskGetTickCount();
            unsolicited = (s->pos_req_pending == 0);  /* v0.25: không có lệnh đọc chờ = driver tự gửi */
            s->pos_req_pending = 0;
            if (unsolicited) s->auto_tick = now;
            if (s->pos_valid) {                      /* v0.24: khoảng cách giữa 2 số đọc (tuổi lớn nhất) */
                uint32_t gap = (uint32_t)(now - s->pos_tick) * portTICK_PERIOD_MS;
                if (gap > s->pos_gap_max_ms) s->pos_gap_max_ms = gap;
            }
            s->pos_raw   = b[1] ? -(int32_t)v : (int32_t)v;
            s->pos_valid = 1;
            s->pos_tick  = now;
            taskENTER_CRITICAL();
            uint8_t ev = dd_on_pos(&s_dd[addr], s->pos_raw, (uint32_t)(now * portTICK_PERIOD_MS));
            taskEXIT_CRITICAL();
            if (ev) dd_done(addr, ev);
        }
        break;
    case 0x35:                                   /* tốc độ thực */
        if (len >= 5) {
            uint16_t v = get_be16(&b[2]);
            s->vel_x10 = b[1] ? -(int16_t)v : (int16_t)v;
        }
        break;
    case 0x3A: if (len >= 3) on_motor_flags(addr, b[1]); break;
    case 0x3B: if (len >= 3) { s->org_flags   = b[1]; s->flags_tick = xTaskGetTickCount(); } break;
    case 0x3C:
        if (len >= 4) {
            s->org_flags = b[1];
            on_motor_flags(addr, b[2]);
            taskENTER_CRITICAL();
            uint8_t ev = dd_on_flags(&s_dd[addr], b[1], b[2], (uint32_t)(s->flags_tick * portTICK_PERIOD_MS));
            taskEXIT_CRITICAL();
            if (ev) dd_done(addr, ev);
        }
        break;
    case 0x42:   /* v0.27: cấu hình driver, X firmware (manual 5.8.3), b[n] = byte B(n+2). Chỉ tin khi độ dài, số tham
                  * số, tốc độ CAN (07 = 500k: đang nói chuyện được) và kiểu checksum (00 = 6B) đều đúng như mong đợi. */
        if (len == 36 && b[1] == 0x25 && b[2] == 0x18 && b[22] == 0x07 && b[23] == 0x00 && b[24] <= 4u) {
            s->resp_mode = b[24];
            s->inpos_x10 = get_be16(&b[33]);
            s->cfg_valid = 1;
        }
        break;
    case 0x1F: if (len >= 6) s->fw_ver = get_be16(&b[1]); break;
    case 0x1A:   /* [1A][cờ][6B] hoặc [1A][cờ cao][cờ thấp][6B]: bit0..7 luôn là byte ngay trước 6B */
        if (len >= 3) { s->drv_flags = b[len - 2]; s->drv_flags_valid = 1; }
        break;
    case 0x11:   /* v0.25: xác nhận cấu hình tự gửi. Không ghi đè last_code/last_status: lệnh 0x11 có thể được gửi
                  * lại bất cứ lúc nào (Zdt_AutoService) và không được che phản hồi 0A / FD / 9A mà homing đang chờ. */
        if (len == 3 && (b[1] == ZDT_ST_PARAM_ERR || b[1] == ZDT_ST_FORMAT_ERR)) s->err_count++;
        break;
    case 0x50:   /* v0.29: xác nhận đặt cờ mất nguồn. Như 0x11: không ghi đè last_code / last_status */
        if (len == 3 && (b[1] == ZDT_ST_PARAM_ERR || b[1] == ZDT_ST_FORMAT_ERR)) {
            s->err_count++;
            taskENTER_CRITICAL(); pm_reject(&s_pm[addr]); taskEXIT_CRITICAL();
        }
        break;
    default:
        if (len == 3) {                          /* phản hồi trạng thái [code][st][6B] */
            uint8_t st = b[1];
            s->last_code   = code;
            s->last_status = st;
            if (code == 0x9A) {
                /* 9F: home xong; 12/22: đã ở sẵn điểm home/công tắc đã kích, motor không chạy */
                if (st == ZDT_ST_DONE || st == ZDT_ST_HOME_AT_ZERO || st == ZDT_ST_HOME_LIMIT)
                {
                    s->homed = 1;
                    taskENTER_CRITICAL(); dd_note(&s_dd[addr], DD_HOME); taskEXIT_CRITICAL();
                } else if (st == ZDT_ST_HOME_FAIL)
                    s->home_failed = 1;
            } else if (st == ZDT_ST_DONE) {
                s->reached = 1;
                if (code == 0xFD) { taskENTER_CRITICAL(); dd_note(&s_dd[addr], DD_MOVE); taskEXIT_CRITICAL(); }
            }
            if (st == ZDT_ST_PARAM_ERR || st == ZDT_ST_FORMAT_ERR || st == ZDT_ST_HOME_FAIL) {
                s->err_count++;
                if (code == 0x9A || code == 0xFD) dd_cancel(addr);   /* v0.27: lệnh bị từ chối / home hỏng */
            }
        }
        break;
    }
    /* v0.25: báo cáo vị trí tự gửi (100 khung/s mỗi driver) không chuyển cho hook (chuyển tiếp về PC) */
    if (s_hook && !unsolicited) s_hook(addr, b, len);
}

static void rx_process(const CanFrame *f)
{
    uint8_t addr = (uint8_t)((f->id >> 8) & 0xFFu);
    uint8_t pkt  = (uint8_t)(f->id & 0xFFu);
    if (f->dlc < 1 || addr > ZDT_MAX_ADDR) return;

    Reasm *r = &s_reasm[addr];
    if (pkt == 0) {
        r->len    = 0;
        r->active = 1;
        r->expect = resp_expected_len(f->data, f->dlc);
        r->buf[r->len++] = f->data[0];
    } else if (!r->active || pkt != r->next_pkt || f->data[0] != r->buf[0]) {
        r->active = 0;                          /* mất gói -> bỏ */
        return;
    }
    uint8_t n = (uint8_t)(f->dlc - 1u);
    if ((uint16_t)r->len + n > REASM_BUF) { r->active = 0; return; }
    memcpy(&r->buf[r->len], &f->data[1], n);
    r->len = (uint8_t)(r->len + n);
    r->next_pkt = (uint8_t)(pkt + 1u);

    /* Gói cuối: DLC < 8, hoặc đã đủ số byte mong đợi */
    if (f->dlc < 8u || r->len >= r->expect) {
        r->active = 0;
        lock_on_rx(addr, r->buf[0]);               /* v0.26: mở khoá chờ trả lời TRƯỚC khi xử lý (đánh thức TX sớm) */
        handle_response(addr, r->buf, r->len);
    } else {
        taskENTER_CRITICAL();                      /* v0.27: trả lời nhiều gói (0x42 = 5 gói) chưa xong: khoá tính lại */
        txlock_refresh(&s_lock[addr], (uint32_t)xTaskGetTickCount());
        taskEXIT_CRITICAL();
    }
}

static void CanRxTask(void *arg)
{
    (void)arg;
    CanFrame f;
    can_hw_start();                 /* khởi động sau khi scheduler đã chạy */
    for (;;) {
        if (xQueueReceive(s_rxq, &f, portMAX_DELAY) == pdTRUE) rx_process(&f);
    }
}

/* ------------------------------ API ------------------------------------- */
void Zdt_Init(void)
{
    s_txq     = xQueueCreate(CAN_TXQ_LEN, sizeof(ZdtCmd));
    s_pollq   = xQueueCreate(CAN_POLLQ_LEN, sizeof(ZdtCmd));
    s_rxq     = xQueueCreate(CAN_RXQ_LEN, sizeof(CanFrame));
    s_tx_free = xSemaphoreCreateBinary();
    configASSERT(s_txq && s_pollq && s_rxq && s_tx_free);

    TaskHandle_t h;
    configASSERT(xTaskCreate(CanRxTask, "canRx", 384, NULL, TASK_PRIO_CAN_RX, &h) == pdPASS);
    App_TrackTask(h);
    configASSERT(xTaskCreate(CanTxTask, "canTx", 256, NULL, TASK_PRIO_CAN_TX, &h) == pdPASS);
    s_tx_task = h;
    App_TrackTask(h);
}

void Zdt_SetRespHook(ZdtRespHook hook) { s_hook = hook; }
void Zdt_SetDoneHook(ZdtDoneHook hook) { s_done_hook = hook; }

uint8_t Zdt_DoneStatus(uint8_t addr) { return addr <= ZDT_MAX_ADDR ? s_dd[addr].st : 0u; }

void Zdt_ClearDoneStatus(void)
{
    taskENTER_CRITICAL();
    for (uint8_t a = 0; a <= ZDT_MAX_ADDR; a++) s_dd[a].st &= (uint8_t)~DD_ST_STICKY;
    taskEXIT_CRITICAL();
}

bool Zdt_HomeBusySeen(uint8_t addr) { return (Zdt_DoneStatus(addr) & DD_ST_HOME_SF) != 0u; }

bool Zdt_HomeWaitBusy(uint8_t addr)
{
    return addr <= ZDT_MAX_ADDR && s_dd[addr].mode == DD_HOME && !(s_dd[addr].st & DD_ST_HOME_SF);
}

bool Zdt_SendRaw(uint8_t addr, const uint8_t *bytes, uint8_t len, TickType_t wait)
{
    if (len == 0 || len > ZDT_CMD_MAX) return false;
    ZdtCmd c;
    cmd_init(&c, addr);
    c.len  = len;
    memcpy(c.data, bytes, len);
    if (xQueueSend(s_txq, &c, wait) != pdTRUE) return false;
    xTaskNotifyGive(s_tx_task);
    return true;
}

static bool send(uint8_t addr, const uint8_t *b, uint8_t n)
{
    return Zdt_SendRaw(addr, b, n, pdMS_TO_TICKS(10));
}

bool Zdt_Enable(uint8_t addr, bool enable, bool sync)
{
    uint8_t b[] = { 0xF3, 0xAB, enable ? 1 : 0, sync ? 1 : 0 };
    return send(addr, b, sizeof b);
}

bool Zdt_MoveTrap(uint8_t addr, int32_t pos, uint16_t acc, uint16_t dec,
                  uint16_t vmax_x10, uint8_t mode, bool sync)
{
    uint8_t b[14];
    if (vmax_x10 > ZDT_VEL_MAX_X10) vmax_x10 = ZDT_VEL_MAX_X10;
    b[0] = 0xFD;
    b[1] = (pos < 0) ? 1 : 0;            /* 00 = CW (+), 01 = CCW (-) */
    put_be16(&b[2], acc);
    put_be16(&b[4], dec);
    put_be16(&b[6], vmax_x10);
    put_be32(&b[8], abs32(pos));
    b[12] = mode;
    b[13] = sync ? 1 : 0;
    return send(addr, b, sizeof b);
}

bool Zdt_MoveTrapLimI(uint8_t addr, int32_t pos, uint16_t acc, uint16_t dec,
                      uint16_t vmax_x10, uint8_t mode, bool sync, uint16_t imax_ma)
{
    uint8_t b[16];
    if (vmax_x10 > ZDT_VEL_MAX_X10) vmax_x10 = ZDT_VEL_MAX_X10;
    if (imax_ma > 5000) imax_ma = 5000;
    b[0] = 0xCD;
    b[1] = (pos < 0) ? 1 : 0;
    put_be16(&b[2], acc);
    put_be16(&b[4], dec);
    put_be16(&b[6], vmax_x10);
    put_be32(&b[8], abs32(pos));
    b[12] = mode;
    b[13] = sync ? 1 : 0;
    put_be16(&b[14], imax_ma);
    return send(addr, b, sizeof b);
}

bool Zdt_Velocity(uint8_t addr, int16_t vel_x10, uint16_t acc, bool sync)
{
    uint8_t b[7];
    uint16_t v = (uint16_t)((vel_x10 < 0) ? -vel_x10 : vel_x10);
    if (v > ZDT_VEL_MAX_X10) v = ZDT_VEL_MAX_X10;
    b[0] = 0xF6;
    b[1] = (vel_x10 < 0) ? 1 : 0;
    put_be16(&b[2], acc);
    put_be16(&b[4], v);
    b[6] = sync ? 1 : 0;
    return send(addr, b, sizeof b);
}

bool Zdt_FastSetup(uint8_t addr, uint16_t acc, uint16_t dec, uint16_t vmax_x10,
                   uint8_t mode, bool sync, uint16_t imax_ma)
{
    uint8_t b[11];                /* F1 acc(2) dec(2) vmax(2) mode sync imax(2) */
    if (vmax_x10 > ZDT_VEL_MAX_X10) vmax_x10 = ZDT_VEL_MAX_X10;
    if (imax_ma > 5000) imax_ma = 5000;
    b[0] = 0xF1;
    put_be16(&b[1], acc);
    put_be16(&b[3], dec);
    put_be16(&b[5], vmax_x10);
    b[7] = mode;
    b[8] = sync ? 1 : 0;
    put_be16(&b[9], imax_ma);
    return send(addr, b, sizeof b);
}

bool Zdt_FastPos(uint8_t addr, int32_t pos)
{
    uint8_t b[5];
    b[0] = 0xFC;
    put_be32(&b[1], (uint32_t)pos);      /* int32 có dấu, bù 2 */
    return send(addr, b, sizeof b);
}

/* FB - vị trí trực tiếp, giới hạn tốc độ (X): không có dốc tăng/giảm tốc của driver.
 * Dùng khi phát quỹ đạo đã lấy mẫu dày: tốc độ mỗi điểm do quỹ đạo quyết định. */
bool Zdt_DirectPos(uint8_t addr, int32_t pos, uint16_t vmax_x10, uint8_t mode, bool sync)
{
    uint8_t b[10];                       /* FB dir vel(2) pos(4) mode sync; 6B do module thêm */
    if (vmax_x10 > ZDT_VEL_MAX_X10) vmax_x10 = ZDT_VEL_MAX_X10;
    b[0] = 0xFB;
    b[1] = (pos < 0) ? 1 : 0;            /* 00 = CW (+), 01 = CCW (-) */
    put_be16(&b[2], vmax_x10);
    put_be32(&b[4], abs32(pos));
    b[8] = mode;
    b[9] = sync ? 1 : 0;
    return send(addr, b, sizeof b);
}

bool Zdt_SyncStart(void)
{
    uint8_t b[] = { 0xFF, 0x66 };
    return send(ZDT_BROADCAST, b, sizeof b);
}

bool Zdt_SyncStartBatch(uint32_t t0_cyc, uint8_t pb_pos, bool pb_flags, uint8_t pb_win_ms)
{
    ZdtCmd c;
    cmd_init(&c, ZDT_BROADCAST);
    c.len = 2;
    c.data[0] = 0xFF; c.data[1] = 0x66;
    c.t_batch = t0_cyc;
    c.batch = 1;
    c.pb_pos = pb_pos;
    c.pb_flags = pb_flags ? 1u : 0u;
    c.pb_win_ms = pb_win_ms;
    if (xQueueSend(s_txq, &c, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    xTaskNotifyGive(s_tx_task);
    return true;
}

bool Zdt_PostCycleEnd(void) { return Zdt_PostCycleReads(NUM_STEPPERS, false, 0u); }

bool Zdt_PostCycleReads(uint8_t pb_pos, bool pb_flags, uint8_t pb_win_ms)
{
    if (pb_pos == 0u && !pb_flags) return true;
    ZdtCmd c;
    cmd_init(&c, ZDT_ADDR_MARKER);                  /* không gửi khung nào */
    c.pb_pos = pb_pos;
    c.pb_flags = pb_flags ? 1u : 0u;
    c.pb_win_ms = pb_win_ms;
    if (xQueueSend(s_txq, &c, pdMS_TO_TICKS(10)) != pdTRUE) return false;
    xTaskNotifyGive(s_tx_task);
    return true;
}

bool Zdt_PostBatchActive(void)
{
    TickType_t t = s_pb_last_tick;
    return t != 0 && (TickType_t)(xTaskGetTickCount() - t) < pdMS_TO_TICKS(s_pb_win_ms);
}

void Zdt_GetSchedStats(ZdtSchedStats *o)
{
    taskENTER_CRITICAL();
    o->defer_n = s_defer_n;
    o->defer_max_us = s_defer_max_us;
    o->timeout_read = s_to_read;
    o->timeout_ctl = s_to_ctl;
    o->reply_n = s_reply_n;
    o->reply_max_us = s_reply_max_us;
    o->reply_mean_us = s_reply_n ? (uint32_t)(s_reply_sum_us / s_reply_n) : 0u;
    o->unsol_n = s_unsol_n;
    o->unsol_addr = s_unsol_addr;
    o->unsol_code = s_unsol_code;
    o->pb_cycles = s_pb_cycles;
    o->pb_reads = s_pb_reads;
    o->pb_drop = s_pb_drop;
    taskEXIT_CRITICAL();
}

void Zdt_ClearSchedStats(void)
{
    taskENTER_CRITICAL();
    s_defer_n = 0; s_defer_max_us = 0; s_to_read = 0; s_to_ctl = 0;
    s_reply_n = 0; s_reply_max_us = 0; s_reply_sum_us = 0;
    s_unsol_n = 0; s_unsol_addr = 0; s_unsol_code = 0;
    s_pb_cycles = 0; s_pb_reads = 0; s_pb_drop = 0;
    taskEXIT_CRITICAL();
}

bool Zdt_SetPosReport(uint8_t addr, uint16_t ms)
{
    uint8_t b[] = { 0x11, 0x18, 0x36, (uint8_t)(ms >> 8), (uint8_t)ms };   /* manual 5.5.1: Addr 11 18 36 ms_H ms_L 6B */
    return send(addr, b, sizeof b);
}

bool Zdt_Stop(uint8_t addr, bool sync)
{
    if (sync) {                                /* dừng chờ FF: là một phần của lô đồng bộ, đi theo hàng đợi */
        uint8_t b[] = { 0xFE, 0x98, 1 };
        return send(addr, b, sizeof b);
    }
    if (addr > ZDT_MAX_ADDR) return false;
    taskENTER_CRITICAL();
    if (!s_stop_req) { s_stop_cyc = AppTime_Cyc(); s_stop_tick = xTaskGetTickCount(); }
    if (addr == ZDT_BROADCAST) {
        for (uint8_t a = 0; a <= ZDT_MAX_ADDR; a++) s_epoch[a]++;
        s_stop_req = 1u;                       /* gồm cả các yêu cầu từng driver đang chờ */
    } else {
        s_epoch[addr]++;
        if (!(s_stop_req & 1u)) s_stop_req |= 1uL << addr;
    }
    taskEXIT_CRITICAL();
    xTaskNotifyGive(s_tx_task);
    return true;                               /* v0.32: không bao giờ bị từ chối */
}

void Zdt_GetStopStats(ZdtStopStats *o)
{
    taskENTER_CRITICAL();
    o->n = s_stop_st.n; o->last_us = s_stop_st.last_us; o->max_us = s_stop_st.max_us;
    o->dropped = s_stop_st.dropped; o->retry = s_stop_st.retry;
    taskEXIT_CRITICAL();
}

void Zdt_ClearStopStats(void)
{
    taskENTER_CRITICAL();
    s_stop_st.n = 0; s_stop_st.last_us = 0; s_stop_st.max_us = 0; s_stop_st.dropped = 0; s_stop_st.retry = 0;
    taskEXIT_CRITICAL();
}

bool Zdt_Home(uint8_t addr, uint8_t mode, bool sync)
{
    uint8_t b[] = { 0x9A, mode, sync ? 1 : 0 };
    ZdtMotorState *s = &s_state[addr <= ZDT_MAX_ADDR ? addr : 0];
    taskENTER_CRITICAL();               /* v0.27: lần home cũ không được kết luận xen vào giữa lúc xếp hàng và lúc gửi */
    if (addr <= ZDT_MAX_ADDR) dd_forget_home(&s_dd[addr]);
    s->homed = 0;
    s->home_failed = 0;
    taskEXIT_CRITICAL();
    return send(addr, b, sizeof b);
}

bool Zdt_HomeAbort(uint8_t addr)
{
    if (addr == ZDT_BROADCAST || addr > ZDT_MAX_ADDR) return false;
    taskENTER_CRITICAL();
    if (!s_stop_req && !s_abort_req) s_stop_tick = xTaskGetTickCount();
    s_abort_req |= 1uL << addr;                /* v0.32: cùng đường ưu tiên với FE, gửi trước FE */
    taskEXIT_CRITICAL();
    xTaskNotifyGive(s_tx_task);
    return true;
}

static bool send_power_mark(uint8_t addr)
{
    uint8_t b[] = { 0x50, 0x01 };                                /* manual 5.6.3: Addr 50 01 6B */
    return send(addr, b, sizeof b);
}

void Zdt_PowerMark(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return;
    taskENTER_CRITICAL();
    pm_start(&s_pm[addr], (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    s_pm_lost[addr] = 0; s_pm_reread[addr] = 0;
    s_state[addr].coord_check = 0;
    taskEXIT_CRITICAL();
    (void)send_power_mark(addr);                                 /* hàng đợi đầy: Zdt_PowerService gửi lại */
}

void Zdt_PowerUnmark(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return;
    taskENTER_CRITICAL();
    pm_off(&s_pm[addr]);
    s_pm_lost[addr] = 0; s_pm_reread[addr] = 0;
    s_state[addr].coord_check = 0;
    taskEXIT_CRITICAL();
}

uint8_t Zdt_PowerState(uint8_t addr) { return (addr <= ZDT_MAX_ADDR) ? s_pm[addr].st : (uint8_t)PM_OFF; }

bool Zdt_PowerService(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return false;
    taskENTER_CRITICAL();
    bool resend = pm_tick(&s_pm[addr], (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS));
    bool reread = s_pm_reread[addr] != 0, lost = s_pm_lost[addr] != 0;
    s_pm_reread[addr] = 0;
    s_pm_lost[addr] = 0;
    taskEXIT_CRITICAL();
    if (resend) (void)send_power_mark(addr);
    if (reread) (void)Zdt_PollReq(addr, 0x3C);
    return lost;
}

bool Zdt_ZeroPosition(uint8_t addr)
{
    uint8_t b[] = { 0x0A, 0x6D };
    return send(addr, b, sizeof b);
}

bool Zdt_ClearProtect(uint8_t addr)
{
    uint8_t b[] = { 0x0E, 0x52 };
    return send(addr, b, sizeof b);
}

bool Zdt_SetHeartbeat(uint8_t addr, uint32_t ms, bool store)
{
    uint8_t b[7];
    b[0] = 0x68; b[1] = 0x38; b[2] = store ? 1 : 0;
    put_be32(&b[3], ms);
    return send(addr, b, sizeof b);
}

static uint8_t build_read(uint8_t code, uint8_t *b)
{
    b[0] = code;
    if (code == 0x43) { b[1] = 0x7A; return 2; }   /* đọc trạng thái hệ thống */
    if (code == 0x42) { b[1] = 0x6C; return 2; }   /* đọc cấu hình driver */
    return 1;
}

bool Zdt_ReadReq(uint8_t addr, uint8_t code)
{
    uint8_t b[2];
    return send(addr, b, build_read(code, b));
}

bool Zdt_PollReq(uint8_t addr, uint8_t code)
{
    ZdtCmd c;
    cmd_init(&c, addr);
    c.len  = build_read(code, c.data);
    if (xQueueSend(s_pollq, &c, 0) != pdTRUE) return false;   /* đầy -> bỏ lượt, không chặn */
    xTaskNotifyGive(s_tx_task);
    return true;
}

const ZdtMotorState *Zdt_State(uint8_t addr)
{
    return &s_state[(addr <= ZDT_MAX_ADDR) ? addr : 0];
}

bool Zdt_IsOnline(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR || s_state[addr].last_rx_tick == 0) return false;
    return (xTaskGetTickCount() - s_state[addr].last_rx_tick) < pdMS_TO_TICKS(ZDT_ONLINE_TIMEOUT_MS);
}

void Zdt_ClearReached(uint8_t addr)
{
    dd_cancel(addr);                    /* v0.27: như Zdt_Home */
    if (addr <= ZDT_MAX_ADDR) s_state[addr].reached = 0;
}

void Zdt_ClearStatus(uint8_t addr)
{
    if (addr <= ZDT_MAX_ADDR) { s_state[addr].last_code = 0; s_state[addr].last_status = 0; }
}

uint32_t Zdt_BusOffCount(void) { return s_busoff_count; }
uint32_t Zdt_TxDropCount(void) { return s_tx_drop; }

/* ---- v0.25: driver tự gửi vị trí ---- */
bool Zdt_AutoPosAlive(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR) return false;
    TickType_t t = s_state[addr].auto_tick;
    return t != 0 && (TickType_t)(xTaskGetTickCount() - t) <= pdMS_TO_TICKS(ZDT_AUTO_STALE_MS);
}

void Zdt_AutoConfigure(uint8_t ms)
{
    taskENTER_CRITICAL();
    s_auto_ms = ms;
    s_auto_force = true;
    taskEXIT_CRITICAL();
}

uint8_t Zdt_AutoTrips(void) { return s_auto_trips; }

void Zdt_GetCanErrLog(ZdtCanErrLog *o)
{
    taskENTER_CRITICAL();                              /* che ngắt FDCAN (ưu tiên 5) khi chép bản ghi nhiều byte */
    o->irq_total = s_perr_irq;
    for (int i = 0; i < 8; i++) o->lec_cnt[i] = s_lec_cnt[i];
    o->have_first = s_perr_have_first;
    o->first = s_perr_first;
    o->last  = s_perr_last;
    taskEXIT_CRITICAL();
}

void Zdt_ClearCanErrLog(void)
{
    taskENTER_CRITICAL();
    s_perr_irq = 0;
    for (int i = 0; i < 8; i++) s_lec_cnt[i] = 0;
    s_perr_have_first = 0;
    memset(&s_perr_first, 0, sizeof s_perr_first);
    memset(&s_perr_last, 0, sizeof s_perr_last);
    taskEXIT_CRITICAL();
}

uint8_t Zdt_AutoMs(void) { return s_auto_ms; }

void Zdt_AutoService(void)
{
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    /* Bảo vệ: lỗi CAN kéo dài khi đang bật tự gửi -> tắt (ZDT_AUTO_TRIP_* trong app_config.h, autotrip_step) */
    if (autotrip_step(&s_trip, now, s_err_total, s_auto_ms != 0, ZDT_AUTO_TRIP_WINDOW_MS, ZDT_AUTO_TRIP_WINDOWS)) {
        Zdt_AutoConfigure(0);
        if (s_auto_trips < 255u) s_auto_trips++;
    }
    taskENTER_CRITICAL();                            /* đọc + xoá cùng lúc: không mất yêu cầu của CAN_CFG (task PC) */
    uint8_t  ms  = s_auto_ms;
    bool force = s_auto_force;
    s_auto_force = false;
    taskEXIT_CRITICAL();
    for (uint8_t j = 0; j < NUM_STEPPERS; j++) {
        uint8_t addr = g_joint_cfg[j].addr;
        if (addr > ZDT_MAX_ADDR) continue;
        AutoRepJoint *a = &s_ar[addr];
        bool online = Zdt_IsOnline(addr);
        bool send_now;
        if (force) {                                 /* đổi cấu hình / khởi động: gửi cho mọi driver đang online */
            autorep_reset(a, now);
            send_now = online;
            if (online) a->next_try_ms = now + ZDT_AUTO_RETRY_MS;
        } else {
            send_now = autorep_should_send(a, now, ms != 0, online, Zdt_AutoPosAlive(addr),
                                           ZDT_AUTO_RETRY_MS, ZDT_AUTO_RETRY_SLOW_MS, ZDT_AUTO_RETRY_MAX);
        }
        if (send_now && Zdt_SetPosReport(addr, ms)) s_auto_sends++;
    }
}

/* ---- v0.24: chẩn đoán ---- */
uint32_t Zdt_PosAgeMs(uint8_t addr)
{
    if (addr > ZDT_MAX_ADDR || !s_state[addr].pos_valid) return 0xFFFFFFFFu;
    TickType_t t = s_state[addr].pos_tick;      /* v0.30: đọc mốc TRƯỚC; đọc sau thì CanRxTask có thể cập nhật giữa chừng -> tuổi âm */
    return (uint32_t)(xTaskGetTickCount() - t) * portTICK_PERIOD_MS;
}

bool Zdt_PosSnapshot(uint8_t addr, int32_t *raw, TickType_t *tick)
{
    *raw = 0; *tick = 0;
    if (addr > ZDT_MAX_ADDR) return false;
    taskENTER_CRITICAL();
    *raw  = s_state[addr].pos_raw;
    *tick = s_state[addr].pos_tick;
    bool ok = s_state[addr].pos_valid != 0u;
    taskEXIT_CRITICAL();
    return ok;
}

void Zdt_ClearPosGapMax(void)
{
    for (uint32_t a = 0; a <= ZDT_MAX_ADDR; a++) s_state[a].pos_gap_max_ms = 0;
}

void Zdt_GetCanStats(ZdtCanStats *o)
{
    o->rx_q_drop = s_rx_q_drop;
    o->rx_fifo_lost = s_rx_fifo_lost;
    o->ctl_lat_max_us = s_ctl_lat_max_us;
    o->ctl_lat_late = s_ctl_lat_late;
    o->ctl_sent = s_ctl_sent;
    o->txq_peak = s_txq_peak;
    taskENTER_CRITICAL();
    uint32_t bn = s_batch_n;
    uint64_t bs = s_batch_sum_us;
    o->batch_max_us = s_batch_max_us;
    o->batch_late = s_batch_late;
    taskEXIT_CRITICAL();
    o->batch_n = bn;
    o->batch_mean_us = bn ? (uint32_t)(bs / bn) : 0u;
    o->err_total = s_err_total - s_err_base;
    o->tec = s_tec; o->rec = s_rec; o->tec_max = s_tec_max; o->rec_max = s_rec_max;
    o->psr_seen = s_psr_seen;
    o->auto_sends = s_auto_sends;
}

void Zdt_ClearCanStats(uint8_t which)
{
    taskENTER_CRITICAL();
    if (which & ZDT_CLR_RX)  { s_rx_q_drop = 0; s_rx_fifo_lost = 0; }
    if (which & ZDT_CLR_CTL) { s_ctl_lat_max_us = 0; s_ctl_lat_late = 0; s_ctl_sent = 0; s_txq_peak = 0; }
    if (which & ZDT_CLR_BUS) {
        s_batch_n = 0; s_batch_max_us = 0; s_batch_sum_us = 0; s_batch_late = 0;
        s_err_base = s_err_total; s_tec_max = s_tec; s_rec_max = s_rec; s_psr_seen = 0; s_auto_sends = 0;
    }
    taskEXIT_CRITICAL();
}
