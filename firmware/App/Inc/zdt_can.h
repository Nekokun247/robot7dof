/**
 * @file    zdt_can.h
 * @brief   Giao tiếp driver ZDT_X42S (firmware X) qua FDCAN1, chế độ Classic CAN,
 *          khung mở rộng 29-bit, ID = (Addr << 8) | Packet, checksum 0x6B.
 *
 *  - Lệnh được đưa vào 1 trong 2 hàng đợi: điều khiển (ưu tiên cao) hoặc đọc định
 *    kỳ (ưu tiên thấp). Task CanTx tự chia gói (1 byte mã lệnh + 7 byte dữ liệu)
 *    và gửi liên tiếp để các gói của một lệnh không bị xen kẽ.
 *  - Task CanRx ghép gói phản hồi, cập nhật bảng trạng thái từng motor.
 */
#ifndef ZDT_CAN_H
#define ZDT_CAN_H

#include "app_config.h"
#include "FreeRTOS.h"
#include "power_mark.h"
#include <stdbool.h>
#include <stdint.h>

#define ZDT_MAX_ADDR        8       /* bảng trạng thái cho địa chỉ 0..8 */
#define ZDT_CMD_MAX         40      /* mã lệnh + tham số (chưa gồm 0x6B) */
#define ZDT_BROADCAST       0

/* Mã trạng thái trong phản hồi 3 byte: [code][status][6B] */
#define ZDT_ST_OK           0x02
#define ZDT_ST_HOME_AT_ZERO 0x12
#define ZDT_ST_HOME_LIMIT   0x22
#define ZDT_ST_PARAM_ERR    0xE2
#define ZDT_ST_FORMAT_ERR   0xEE
#define ZDT_ST_HOME_FAIL    0x9E
#define ZDT_ST_DONE         0x9F

/* Chế độ chuyển động của lệnh vị trí */
#define ZDT_MODE_REL_LAST   0x00    /* tương đối so với đích trước */
#define ZDT_MODE_ABS        0x01    /* tuyệt đối so với gốc toạ độ */
#define ZDT_MODE_REL_NOW    0x02    /* tương đối so với vị trí thực */

/* Bit của cờ trạng thái motor (lệnh 0x3A/0x3C) */
#define ZDT_MF_ENABLED      0x01
#define ZDT_MF_REACHED      0x02
#define ZDT_MF_STALL        0x04
#define ZDT_MF_STALL_PROT   0x08
#define ZDT_MF_POWER_MARK   0x80    /* Oac_TF: đặt bằng lệnh 50, tự về 0 khi driver mất nguồn (power_mark.h) */
/* Bit của cờ trạng thái về home (lệnh 0x3B/0x3C) */
#define ZDT_OF_ENC_RDY      0x01
#define ZDT_OF_CAL_RDY      0x02
#define ZDT_OF_HOMING       0x04
#define ZDT_OF_HOME_FAIL    0x08
#define ZDT_OF_OVERTEMP     0x10
#define ZDT_OF_OVERCURR     0x20

/* Bit của cờ trạng thái driver (lệnh 0x1A) */
#define ZDT_DF_MOTDIR_CCW   0x10    /* menu Dir = CCW: chiều dương của driver (lệnh + encoder) là CCW */

typedef struct {
    volatile int32_t    pos_raw;        /* vị trí đọc về (0x36), đơn vị theo ZDT_POS_READ_SCALE */
    volatile int16_t    vel_x10;        /* tốc độ (0x35), 0.1 RPM */
    volatile uint8_t    motor_flags;    /* 0x3A / 0x3C */
    volatile uint8_t    org_flags;      /* 0x3B / 0x3C */
    volatile uint8_t    last_code;      /* mã lệnh của phản hồi trạng thái gần nhất */
    volatile uint8_t    last_status;    /* 02 / E2 / EE / 9F / 9E ... */
    volatile uint8_t    reached;        /* đã nhận "FD/FC + 9F" kể từ lần xoá gần nhất, hoặc (v0.27)
                                           MCU thấy motor đứng yên ở đích của lệnh FD (done_detect.h) */
    volatile uint8_t    homed;          /* đã nhận "9A + 9F" hoặc "9A + 12/22" (đang ở sẵn điểm home),
                                           hoặc (v0.27) MCU kết luận từ cờ 0x3C + vị trí */
    volatile uint8_t    home_failed;    /* đã nhận "9A + 9E" (home thất bại, vd quá thời gian) */
    volatile uint8_t    pos_valid;      /* đã đọc được vị trí ít nhất 1 lần */
    volatile uint16_t   fw_ver;         /* 0x1F */
    volatile uint8_t    drv_flags;      /* 0x1A: bit4 = chiều dương motor (MotDir) là CCW */
    volatile uint8_t    drv_flags_valid;/* đã đọc được 0x1A */
    volatile uint32_t   err_count;      /* số phản hồi E2/EE/9E */
    volatile TickType_t last_rx_tick;
    volatile TickType_t pos_tick;       /* lúc nhận số đọc vị trí 0x36 gần nhất */
    volatile uint32_t   pos_gap_max_ms; /* v0.24: khoảng cách lớn nhất giữa 2 số đọc 0x36 liên tiếp (xoá được) */
    volatile uint8_t    pos_req_pending;/* v0.25: đã gửi lệnh đọc 0x36, chờ trả lời */
    volatile TickType_t auto_tick;      /* v0.25: lúc nhận số đọc 0x36 do driver TỰ GỬI (không có lệnh đọc chờ) */
    volatile TickType_t flags_tick;     /* v0.25: lúc nhận cờ 0x3A/0x3B/0x3C gần nhất */
    volatile uint8_t    cfg_valid;      /* v0.27: đã đọc được cấu hình 0x42 */
    volatile uint8_t    resp_mode;      /* v0.27: Response: 0 None, 1 Receive, 2 Reached, 3 Both, 4 Other */
    volatile uint16_t   inpos_x10;      /* v0.27: cửa sổ "tới đích" của driver, 0.1° trục motor */
    volatile uint8_t    coord_check;    /* v0.29: vừa có lại liên lạc sau khi mất > ZDT_ONLINE_TIMEOUT_MS, chưa đọc được cờ
                                           mất nguồn: chưa biết gốc toạ độ còn đúng không */
} ZdtMotorState;

/* Hàm móc: gọi trong task CanRx mỗi khi ghép xong 1 phản hồi.
 * buf = [code][data...][6B] (không có địa chỉ). Không được chặn lâu. */
typedef void (*ZdtRespHook)(uint8_t addr, const uint8_t *buf, uint8_t len);
/* v0.27: MCU tự nhận biết lệnh code (0x9A / 0xFD) đã hoàn thành mà driver không gửi 9F (Response = Receive).
 * Gọi trong task CanRx. */
typedef void (*ZdtDoneHook)(uint8_t addr, uint8_t code);

void Zdt_Init(void);                 /* tạo queue + task, gọi trước khi scheduler chạy */
void Zdt_SetRespHook(ZdtRespHook hook);
void Zdt_SetDoneHook(ZdtDoneHook hook);

/* Gửi lệnh thô: bytes = mã lệnh + tham số (KHÔNG gồm 0x6B, module tự thêm) */
bool Zdt_SendRaw(uint8_t addr, const uint8_t *bytes, uint8_t len, TickType_t wait);

/* ---- Lệnh điều khiển (firmware X) ---- */
bool Zdt_Enable(uint8_t addr, bool enable, bool sync);                         /* F3 */
bool Zdt_MoveTrap(uint8_t addr, int32_t pos, uint16_t acc, uint16_t dec,
                  uint16_t vmax_x10, uint8_t mode, bool sync);                 /* FD */
bool Zdt_MoveTrapLimI(uint8_t addr, int32_t pos, uint16_t acc, uint16_t dec,
                      uint16_t vmax_x10, uint8_t mode, bool sync, uint16_t imax_ma); /* CD */
bool Zdt_Velocity(uint8_t addr, int16_t vel_x10, uint16_t acc, bool sync);     /* F6 */
bool Zdt_FastSetup(uint8_t addr, uint16_t acc, uint16_t dec, uint16_t vmax_x10,
                   uint8_t mode, bool sync, uint16_t imax_ma);                 /* F1 */
bool Zdt_FastPos(uint8_t addr, int32_t pos);                                   /* FC */
bool Zdt_DirectPos(uint8_t addr, int32_t pos, uint16_t vmax_x10, uint8_t mode, bool sync); /* FB */
bool Zdt_SyncStart(void);                                                      /* 00 FF 66 */
/* v0.25: FF cuối lô lệnh của một nhịp quỹ đạo; t0_cyc = lúc task traj thức dậy (DWT) -> đo độ trễ cả lô.
 * v0.26: pb_pos / pb_flags = lịch đọc sau lô (số khớp đọc vị trí, có đọc cờ 1 khớp không), xem can_sched.h. */
/* v0.26.1: pb_win_ms = PollTask nghỉ đọc bao lâu kể từ lô này (pb_window_ms) */
bool Zdt_SyncStartBatch(uint32_t t0_cyc, uint8_t pb_pos, bool pb_flags, uint8_t pb_win_ms);
/* v0.26: nhịp quỹ đạo không có lô lệnh (chế độ 1/2 khi không khớp nào đổi): vẫn lên lịch đọc như sau một lô */
bool Zdt_PostCycleReads(uint8_t pb_pos, bool pb_flags, uint8_t pb_win_ms);
/* v0.26.1: phiên quỹ đạo kết thúc (xong / huỷ): đọc ngay vị trí cả 6 khớp và cho PollTask đọc lại */
bool Zdt_PostCycleEnd(void);
/* v0.26: đang có lịch đọc sau lô (có lô / nhịp trong pb_win_ms gần nhất): PollTask không đọc */
bool Zdt_PostBatchActive(void);

typedef struct {
    uint32_t defer_n, defer_max_us;    /* lệnh phải chờ vì driver đích đang khoá */
    uint32_t timeout_read, timeout_ctl;/* hết giờ chờ trả lời: lệnh đọc (bất thường) / lệnh điều khiển */
    uint32_t reply_n, reply_max_us, reply_mean_us;   /* từ lúc đưa lệnh vào FIFO phát tới lúc nhận đủ trả lời */
    uint32_t unsol_n;                  /* khung driver tự phát (không có lệnh nào đang chờ) */
    uint8_t  unsol_addr, unsol_code;   /* khung tự phát gần nhất */
    uint32_t pb_cycles, pb_reads, pb_drop;
} ZdtSchedStats;
void Zdt_GetSchedStats(ZdtSchedStats *o);
void Zdt_ClearSchedStats(void);
/* FE. v0.32: sync = false đi đường ưu tiên, trước mọi lệnh đang chờ; luôn trả true. Lệnh chuyển động tới driver đó (addr 0: mọi
 * driver) đã xếp hàng trước STOP bị bỏ. */
bool Zdt_Stop(uint8_t addr, bool sync);
typedef struct {
    uint32_t n;             /* số khung FE đã gửi */
    uint32_t last_us, max_us;   /* từ lúc gọi Zdt_Stop tới khi FE vào FIFO phát */
    uint32_t dropped;       /* lệnh chuyển động bị bỏ vì xếp trước STOP / bus chết */
    uint32_t retry;         /* lần gửi FE / 9C không được, đã thử lại */
} ZdtStopStats;
void Zdt_GetStopStats(ZdtStopStats *o);
void Zdt_ClearStopStats(void);
bool Zdt_Home(uint8_t addr, uint8_t mode, bool sync);                          /* 9A */
bool Zdt_HomeAbort(uint8_t addr);                                              /* 9C */
/* v0.29: phát hiện driver mất nguồn (power_mark.h). Mark: gửi 50 01 và bắt đầu theo dõi; Unmark: thôi theo dõi (không gửi
 * gì). Service: gọi định kỳ từ một task, gửi lại 50 nếu cần; trả về true ĐÚNG MỘT LẦN khi driver vừa bị kết luận đã mất
 * nguồn từ lúc Mark. */
void    Zdt_PowerMark(uint8_t addr);
void    Zdt_PowerUnmark(uint8_t addr);
uint8_t Zdt_PowerState(uint8_t addr);                                          /* PmState */
bool    Zdt_PowerService(uint8_t addr);
bool Zdt_ZeroPosition(uint8_t addr);                                           /* 0A */
bool Zdt_ClearProtect(uint8_t addr);                                           /* 0E */
bool Zdt_SetHeartbeat(uint8_t addr, uint32_t ms, bool store);                  /* 68 */
bool Zdt_SetPosReport(uint8_t addr, uint16_t ms);                              /* 11 18 36: tự gửi vị trí, 0 = tắt */
bool Zdt_ReadReq(uint8_t addr, uint8_t code);   /* đọc, ưu tiên CAO: 0x1F,0x35,0x36,0x3A,0x3C,0x42,0x43... */
bool Zdt_PollReq(uint8_t addr, uint8_t code);   /* đọc định kỳ, ưu tiên THẤP: chỉ gửi khi TX FIFO trống */

/* ---- Trạng thái ---- */
const ZdtMotorState *Zdt_State(uint8_t addr);
bool  Zdt_IsOnline(uint8_t addr);
void  Zdt_ClearReached(uint8_t addr);
int   Zdt_ReadSign(uint8_t addr);          /* v0.27: +1 / -1; 0 = chưa đọc được chiều driver (1A) */
uint8_t Zdt_DoneStatus(uint8_t addr);      /* v0.27: DD_ST_* (done_detect.h) */
void  Zdt_ClearDoneStatus(void);           /* xoá các bit cộng dồn */
bool  Zdt_HomeBusySeen(uint8_t addr);      /* v0.27: đã thấy cờ "đang home" kể từ lệnh 9A gần nhất */
bool  Zdt_HomeWaitBusy(uint8_t addr);      /* v0.27: vừa gửi 9A, chưa thấy cờ "đang home" -> cần đọc cờ dày */
void  Zdt_ClearStatus(uint8_t addr);       /* xoá last_code/last_status trước khi chờ một phản hồi mới */
uint32_t Zdt_BusOffCount(void);
uint32_t Zdt_TxDropCount(void);

/* ---- v0.24: chẩn đoán (LINK_DIAG) ---- */
uint32_t Zdt_PosAgeMs(uint8_t addr);       /* tuổi số đọc vị trí hiện tại (ms); 0xFFFFFFFF = chưa có */
bool     Zdt_PosSnapshot(uint8_t addr, int32_t *raw, TickType_t *tick);   /* v0.30: vị trí và ĐÚNG mốc của nó; false = chưa có */
void     Zdt_ClearPosGapMax(void);
/* ---- v0.25: driver tự gửi vị trí (xem ZDT_AUTO_* trong app_config.h) ---- */
bool     Zdt_AutoPosAlive(uint8_t addr);   /* đang nhận báo cáo tự gửi trong ZDT_AUTO_STALE_MS gần nhất */
void     Zdt_AutoConfigure(uint8_t ms);    /* đổi chu kỳ (0 = tắt); áp dụng cho cả 6 driver ở lần Zdt_AutoService kế */
uint8_t  Zdt_AutoMs(void);
uint8_t  Zdt_AutoTrips(void);              /* số lần firmware tự tắt chế độ tự gửi vì lỗi CAN (ZDT_AUTO_TRIP_*) */

/* ---- v0.25.1: nhật ký lỗi giao thức CAN (ghi trong ngắt PEA) ---- */
typedef struct {
    uint32_t t_ms;      /* thời điểm (ms từ khởi động) */
    uint32_t tx_id;     /* ID khung MCU đang phát lúc lỗi; 0xFFFFFFFF = không có khung chờ phát */
    uint8_t  lec;       /* PSR.LEC: 0 không lỗi, 1 stuff, 2 form, 3 ACK, 4 bit1, 5 bit0, 6 CRC, 7 không đổi */
    uint8_t  act;       /* PSR.ACT: 0 đồng bộ, 1 rảnh, 2 đang nhận, 3 đang phát */
    uint8_t  tec, rec;  /* bộ đếm lỗi ngay sau lỗi */
    uint8_t  code;      /* byte dữ liệu đầu của khung đang phát (mã lệnh ZDT) */
    uint8_t  pend;      /* TXBRP: các phần tử Tx FIFO đang chờ */
} ZdtCanErrRec;

typedef struct {
    uint32_t     irq_total;
    uint16_t     lec_cnt[8];
    uint8_t      have_first;
    ZdtCanErrRec first, last;
} ZdtCanErrLog;

void Zdt_GetCanErrLog(ZdtCanErrLog *o);
void Zdt_ClearCanErrLog(void);
/* Gọi định kỳ (PollTask): gửi 0x11 cho driver nào chưa đúng trạng thái mong muốn (có giới hạn tần suất) */
void     Zdt_AutoService(void);

typedef struct {
    uint32_t rx_q_drop;         /* khung nhận bị bỏ vì hàng đợi canRx đầy */
    uint32_t rx_fifo_lost;      /* khung bị mất trong FIFO phần cứng (FDCAN báo RF0L) */
    uint32_t ctl_lat_max_us;    /* độ trễ lớn nhất: lệnh điều khiển vào hàng đợi -> khung cuối vào FIFO phát */
    uint32_t ctl_lat_late;      /* số lệnh điều khiển có độ trễ > ZDT_CTL_LATE_US */
    uint32_t ctl_sent;          /* số lệnh điều khiển đã đưa vào FIFO phát */
    uint8_t  txq_peak;          /* số lệnh điều khiển chờ nhiều nhất trong hàng đợi */
    /* v0.25 */
    uint32_t batch_n;           /* số lô lệnh quỹ đạo đã đo */
    uint32_t batch_max_us;      /* độ trễ lớn nhất: task traj thức dậy -> FF cuối lô vào FIFO phát */
    uint32_t batch_mean_us;
    uint32_t batch_late;        /* số lô trễ hơn ZDT_BATCH_LATE_US */
    uint32_t err_total;         /* tổng lỗi giao thức CAN (bộ đếm CEL của FDCAN: va chạm, lỗi bit, CRC, ACK...) */
    uint8_t  tec, rec;          /* bộ đếm lỗi phát / nhận hiện tại */
    uint8_t  tec_max, rec_max;
    uint8_t  psr_seen;          /* bit0 đã vào Warning, bit1 đã vào Error Passive, bit2 đã Bus-off */
    uint32_t auto_sends;        /* số lệnh 0x11 đã gửi */
} ZdtCanStats;
#define ZDT_CTL_LATE_US     2000u
void     Zdt_GetCanStats(ZdtCanStats *s);
#define ZDT_CLR_RX      0x01            /* xoá rx_q_drop, rx_fifo_lost */
#define ZDT_CLR_CTL     0x02            /* xoá độ trễ lệnh điều khiển, ctl_sent, txq_peak */
#define ZDT_CLR_BUS     0x04            /* v0.25: xoá thống kê lô lệnh, lỗi CAN, số lệnh 0x11 */
void     Zdt_ClearCanStats(uint8_t which);

#endif /* ZDT_CAN_H */
