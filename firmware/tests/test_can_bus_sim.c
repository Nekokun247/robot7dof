/* v0.26.1: chạy NGUYÊN App/Src/zdt_can.c trên máy tính với bus CAN mô phỏng: phân xử theo ID, FIFO phát 3 khung,
 * 6 driver ZDT trả lời bằng đúng ID của lệnh, phát hiện va chạm cùng ID (hai node bắt đầu cùng ID khi bus rảnh).
 * Biên dịch với -ftrivial-auto-var-init=pattern: biến cục bộ chưa gán mang giá trị rác cố định, nên trường bị bỏ sót
 * trong ZdtCmd lộ ra ngay (lỗi thật của v0.26 mà test hàm riêng lẻ không bắt được).
 * GIẢ ĐỊNH của mô hình: driver trả lời sau 150..900 µs (đo trên robot: trung bình 800, lớn nhất 2296 µs tính cả lệnh
 * và khung trả lời); không mô phỏng khung lỗi / phát lại sau va chạm, chỉ đếm va chạm. */
#include <setjmp.h>
#include <string.h>
#include "test_common.h"
#include "../App/Src/zdt_can.c"

/* ---------------- hàng đợi / thời gian giả ---------------- */
struct StubQueue { uint8_t *mem; size_t item, len, head, n; };
static uint32_t g_us;                 /* thời gian mô phỏng */
static uint32_t g_end_us;
static int      g_notify;
static jmp_buf  g_done;
static void sim_until(uint32_t t, int stop_on_notify);
#ifdef SIM_EMBED
static bool sim_other_task(void);
static uint32_t sim_other_sleep(TickType_t ticks);
static void sim_task_created(void (*f)(void *), const char *n);
static void sim_step(void);
#endif

FDCAN_GlobalTypeDef g_regs;
FDCAN_HandleTypeDef hfdcan1 = { .Instance = &g_regs };
StubCoreDebug g_stub_cd; StubDwt g_stub_dwt; uint32_t SystemCoreClock = 1000000u;
#ifndef SIM_EMBED                    /* test_home_seq_sim.c nhúng file này và tự định nghĩa bảng khớp, task home, driver */
const JointCfg g_joint_cfg[NUM_STEPPERS] = { {.addr=1},{.addr=2},{.addr=3},{.addr=4},{.addr=5},{.addr=6} };
#endif
void App_TrackTask(TaskHandle_t h) { (void)h; }
void stub_assert(int ok, const char *w) { if (!ok) { fprintf(stderr, "configASSERT %s\n", w); abort(); } }
TickType_t xTaskGetTickCount(void) { return g_us / 1000u; }
BaseType_t xTaskNotifyGive(TaskHandle_t t) { (void)t; g_notify = 1; return pdPASS; }
void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *w) { (void)t; (void)w; g_notify = 1; }
uint32_t ulTaskNotifyTake(BaseType_t c, TickType_t ticks)
{
    (void)c;
#ifdef SIM_EMBED
    if (sim_other_task()) return sim_other_sleep(ticks);
#endif
    if (!g_notify) sim_until((g_us / 1000u + ticks) * 1000u, 1);
    int n = g_notify; g_notify = 0;
    return (uint32_t)n;
}
BaseType_t xTaskCreate(void (*f)(void *), const char *n, unsigned s, void *a, unsigned p, TaskHandle_t *h)
{
    (void)f; (void)n; (void)s; (void)a; (void)p; *h = &g_us;
#ifdef SIM_EMBED
    sim_task_created(f, n);
#endif
    return pdPASS;
}
QueueHandle_t xQueueCreate(UBaseType_t len, size_t item)
{
    QueueHandle_t q = calloc(1, sizeof *q);
    q->mem = calloc(len, item ? item : 1); q->len = len; q->item = item;
    return q;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *it, TickType_t w)
{
    (void)w;
    if (q->n == q->len) return pdFALSE;
    memcpy(q->mem + ((q->head + q->n) % q->len) * q->item, it, q->item); q->n++;
    return pdTRUE;
}
BaseType_t xQueueSendFromISR(QueueHandle_t q, const void *it, BaseType_t *w) { (void)w; return xQueueSend(q, it, 0); }
BaseType_t xQueuePeek(QueueHandle_t q, void *it, TickType_t w)
{ (void)w; if (!q->n) return pdFALSE; memcpy(it, q->mem + q->head * q->item, q->item); return pdTRUE; }
BaseType_t xQueueReceive(QueueHandle_t q, void *it, TickType_t w)
{ if (!xQueuePeek(q, it, w)) return pdFALSE; q->head = (q->head + 1) % q->len; q->n--; return pdTRUE; }
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) { return q->n; }
SemaphoreHandle_t xSemaphoreCreateBinary(void) { return xQueueCreate(1, 0); }
BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t s, BaseType_t *w) { (void)w; if (s->n) return pdFALSE; s->n = 1; return pdTRUE; }
BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t w)
{ if (!s->n) sim_until((g_us / 1000u + w) * 1000u, 2); if (!s->n) return pdFALSE; s->n = 0; return pdTRUE; }

/* ---------------- bus CAN ---------------- */
typedef struct { uint32_t id; uint8_t n, d[8]; uint32_t t_ready; } Fr;
static Fr g_fifo[3]; static int g_fifo_n;                 /* FIFO phát của MCU */
static Fr g_drv[7][8]; static int g_drv_n[7];             /* khung chờ phát của từng driver */
static Fr g_cur; static int g_cur_src = -1; static uint32_t g_cur_end;   /* -1 rảnh, 0 MCU, 1..6 driver */
static int g_case; static int g_collisions, g_ff, g_fc, g_r36, g_r3c, g_silent_mask;
static int g_ack_fc = 1;                                  /* driver có trả "FC 02" không (Response Both / Receive) */
static int g_notify_9f;                                   /* driver tự gửi "FD 9F" khi tới đích (Response Both / Reached) */
static int g_n9f;
/* v0.32: nhật ký khung MCU đã phát xong, bus chết (không ai ACK), lệnh từ task khác tới ở thời điểm bất kỳ */
typedef struct { uint32_t t; uint8_t addr, pkt, d[8]; } BusRec;
static BusRec g_log[4096]; static int g_log_n, g_bus_dead;
static void (*g_at_fn)(void); static uint32_t g_at_us;
static uint32_t frame_us(uint8_t n) { return 2u * (67u + 8u * n + (54u + 8u * n) / 10u); }   /* 500 kbit/s, có bit nhồi TB */

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{ (void)h; (void)a; (void)b; (void)c; (void)d; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t i, uint32_t b) { (void)h; (void)i; (void)b; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { (void)h; return (uint32_t)(3 - g_fifo_n); }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t f) { (void)h; (void)f; return 0; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t f, FDCAN_RxHeaderTypeDef *r, uint8_t *d)
{ (void)h; (void)f; (void)r; (void)d; return HAL_ERROR; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *t, uint8_t *d)
{
    (void)h;
    if (g_fifo_n == 3) return HAL_ERROR;
    Fr *f = &g_fifo[g_fifo_n++];
    f->id = t->Identifier; f->n = (uint8_t)t->DataLength; f->t_ready = g_us;
    memcpy(f->d, d, f->n);
    return HAL_OK;
}
static void drv_push_at(int a, const uint8_t *d, uint8_t n, uint32_t dly)
{
    CHECK(g_drv_n[a] < 8);
    if (g_drv_n[a] >= 8) return;
    Fr *f = &g_drv[a][g_drv_n[a]++];
    f->id = (uint32_t)a << 8; f->n = n; memcpy(f->d, d, n);
    f->t_ready = g_us + dly;
}
static void drv_push(int a, const uint8_t *d, uint8_t n) { drv_push_at(a, d, n, 150u + rnd_n(750u)); }
/* v0.27: lúc motor chạm đích không liên quan gì tới nhịp lệnh của MCU -> khung 9F ở thời điểm bất kỳ */
static uint32_t g_9f_at[7];
static void drv_9f_step(void)
{
    static const uint8_t r[] = { 0xFD, 0x9F, 0x6B };
    for (int a = 1; a <= 6; a++)
        if (g_9f_at[a] && g_us >= g_9f_at[a] && g_drv_n[a] < 7) { g_9f_at[a] = 0; g_n9f++; drv_push_at(a, r, 3, 0); }
}
#ifdef SIM_EMBED
static void drv_rx(const Fr *f);
#else
static void drv_rx(const Fr *f)                            /* driver nhận khung của MCU */
{
    int a = (int)(f->id >> 8);
    if (a == 0) { if (f->d[0] == 0xFF) g_ff++; return; }
    if (a > 6 || (f->id & 0xFFu)) return;                  /* gói sau của lệnh nhiều khung: không trả lời riêng */
    if (g_silent_mask >> a & 1) return;
    if (f->d[0] == 0x36) { const uint8_t r[] = { 0x36, 0, 0, 0, 1, 2, 0x6B }; g_r36++; drv_push(a, r, 7); }
    else if (f->d[0] == 0x3C) { const uint8_t r[] = { 0x3C, 3, 3, 0x6B }; g_r3c++; drv_push(a, r, 4); }
    else if (f->d[0] == 0x1A) { const uint8_t r[] = { 0x1A, 0x05, 0x6B }; drv_push(a, r, 3); }
    else if (f->d[0] == 0x42) { const uint8_t r[] = { 0x42, 0xE2, 0x6B }; drv_push(a, r, 3); }   /* driver không hỗ trợ */
    else if (f->d[0] == 0xFC) { const uint8_t r[] = { 0xFC, 2, 0x6B }; g_fc++; if (g_ack_fc) drv_push(a, r, 3);
        if (g_notify_9f && !g_9f_at[a] && rnd_n(100u) < 10u) g_9f_at[a] = g_us + 2000u + rnd_n(30000u); }   /* ~10 % số điểm */
}
#endif
static void bus_try_start(void)
{
    if (g_cur_src >= 0 || g_bus_dead) return;
    int win = -1; uint32_t id = 0xFFFFFFFFu;
    if (g_fifo_n) { win = 0; id = g_fifo[0].id; }
    for (int a = 1; a <= 6; a++)
        if (g_drv_n[a] && g_drv[a][0].t_ready <= g_us) {
            if (win == 0 && g_drv[a][0].id == id) { g_collisions++; if (getenv("VC")) printf("VC t=%u a=%d mcu=%02X drv=%02X rdy=%u fifo_rdy=%u case=%d\n",(unsigned)g_us,a,g_fifo[0].d[0],g_drv[a][0].d[0],(unsigned)g_drv[a][0].t_ready,(unsigned)g_fifo[0].t_ready,g_case); }        /* MCU và driver cùng ID, cùng lúc */
            if (g_drv[a][0].id < id) { win = a; id = g_drv[a][0].id; }
        }
    if (win < 0) return;
    g_cur_src = win; g_cur = win ? g_drv[win][0] : g_fifo[0];
    g_cur_end = g_us + frame_us(g_cur.n);
}
static void bus_finish(void)
{
    int src = g_cur_src; Fr f = g_cur;
    g_cur_src = -1;
    if (src == 0) {
        memmove(g_fifo, g_fifo + 1, sizeof(Fr) * 2); g_fifo_n--;
        if (g_log_n < (int)(sizeof g_log / sizeof g_log[0])) {
            BusRec *l = &g_log[g_log_n++];
            l->t = g_us; l->addr = (uint8_t)(f.id >> 8); l->pkt = (uint8_t)f.id; memcpy(l->d, f.d, 8);
        }
        drv_rx(&f);
        if (g_fifo_n == 0) HAL_FDCAN_TxFifoEmptyCallback(&hfdcan1);
    } else {
        memmove(g_drv[src], g_drv[src] + 1, sizeof(Fr) * 7); g_drv_n[src]--;
        CanFrame cf = { .id = f.id, .dlc = f.n }; memcpy(cf.data, f.d, f.n);
        rx_process(&cf);                                    /* CanRxTask ưu tiên cao hơn: chạy ngay */
    }
}

/* ---------------- task traj + PollTask giả ---------------- */
static uint32_t g_dt = 10000, g_traj_from, g_traj_to, g_next_traj, g_next_poll; static int g_poll_j, g_poll_r, g_ended;
static uint32_t g_batches, g_cyc_cnt;
static int g_stall_from = -1, g_stall_to = -1;              /* hụt điểm: các nhịp không gửi lô */
static bool traj_on(void) { return g_us >= g_traj_from && g_us < g_traj_to; }
static void traj_step(void)
{
    int k = (int)((g_us - g_traj_from) / g_dt);
    if (k >= g_stall_from && k < g_stall_to) return;
    uint32_t t0 = g_us;
    for (uint8_t a = 1; a <= 6; a++) {
        uint8_t b[] = { 0xFC, 0, 0, 0, 1 };                 /* 6 byte cả 6B, 1 khung như FC thật */
        CHECK(Zdt_SendRaw(a, b, sizeof b, 0));
    }
    uint8_t np = pb_reads_per_cycle(g_dt / 1000u, 6, ZDT_PB_POS_GAP_MS);
    bool fl = (++g_cyc_cnt % pb_flags_every(g_dt / 1000u, 6, ZDT_PB_FLAGS_MS)) == 0u;
    CHECK(Zdt_SyncStartBatch(t0, np, fl, pb_window_ms(g_dt / 1000u)));
    g_batches++;
}
static void poll_step(void)                                 /* như PollTask trong app_main.c */
{
    uint8_t a = (uint8_t)(1 + g_poll_j);
    if (!Zdt_PostBatchActive()) {
        Zdt_PollReq(a, 0x36); Zdt_PollReq(a, 0x3C);
        if (!Zdt_State(a)->drv_flags_valid) Zdt_PollReq(a, 0x1A);
        for (uint8_t k = 1; k <= 6; k++) if (Zdt_HomeWaitBusy(k)) Zdt_PollReq(k, 0x3C);
        if (g_poll_j == 0 && g_poll_r % ZDT_CFG_READ_DIV == 0) {
            uint32_t k = (uint32_t)g_poll_r / ZDT_CFG_READ_DIV;
            uint8_t ca = (uint8_t)(1u + k % 6u);
            if (!Zdt_State(ca)->cfg_valid || (k / 6u) % 8u == 0) Zdt_PollReq(ca, 0x42);
        }
    }
    if (++g_poll_j == 6) { g_poll_j = 0; g_poll_r++; }
    g_next_poll = g_us + (traj_on() ? ZDT_POLL_PERIOD_ONLINE_MS : ZDT_POLL_PERIOD_MS) / 6u * 1000u;
}
static void sim_until(uint32_t t, int stop)                 /* 1: dừng khi có notify, 2: khi có chỗ FIFO */
{
    if (t <= g_us) t = g_us + 1;
    while (g_us < t) {
        /* Chỉ dừng khi CanTxTask đang ngủ và không còn việc: cắt ngang giữa lúc gửi sẽ làm mất một lệnh (lỗi của test) */
        if (g_us >= g_end_us && stop == 1 && !s_txq->n && s_pb_i >= s_pb_n && (!g_fifo_n || g_bus_dead)) longjmp(g_done, 1);
        g_us++; g_stub_dwt.CYCCNT = g_us;
        if (g_cur_src >= 0 && g_us >= g_cur_end) bus_finish();
        if (g_us == g_next_traj) { if (traj_on()) { traj_step(); g_next_traj += g_dt; } }
        if (!g_ended && g_us >= g_traj_to) { g_ended = 1; (void)Zdt_PostCycleEnd(); }
        if (g_us == g_next_poll) poll_step();
        if (g_at_fn && g_us == g_at_us) { void (*fn)(void) = g_at_fn; g_at_fn = NULL; fn(); }
        drv_9f_step();
#ifdef SIM_EMBED
        sim_step();
#endif
        bus_try_start();
        if ((stop == 1 && g_notify) || (stop == 2 && s_tx_free->n)) return;
    }
}
static void sim_run(uint32_t ms)
{
    g_end_us = g_us + ms * 1000u;
    if (!setjmp(g_done)) CanTxTask(NULL);
}
static void traj_plan(uint32_t dt_ms, uint32_t dur_ms)
{
    g_dt = dt_ms * 1000u; g_traj_from = (g_us / 1000u + 20u) * 1000u; g_next_traj = g_traj_from;
    g_traj_to = g_traj_from + dur_ms * 1000u; g_ended = 0;
}
#ifndef SIM_EMBED
/* Nhảy đồng hồ để đổi pha PollTask / traj: chỉ khi bus đã rảnh, nếu không thì khung đang chờ của driver "treo" qua lúc
 * nhảy, quá hạn khoá và sinh va chạm giả (test v0.26.1 mắc lỗi này, chỉ lộ ra với vài hạt ngẫu nhiên). */
static void phase_jump(uint32_t us)
{
    g_next_poll = 0xFFFFFFFFu; sim_run(15u); sim_until(g_us + 5000u, 0);      /* CanTxTask đứng, driver gửi nốt */
    for (int a = 1; a <= 6; a++) CHECK_EQ(g_drv_n[a], 0);
    g_us += us; g_next_poll = g_us + 1000u;
}
static uint32_t gap_max(void)
{ uint32_t m = 0; for (int a = 1; a <= 6; a++) if (s_state[a].pos_gap_max_ms > m) m = s_state[a].pos_gap_max_ms; return m; }

static void run_case(uint32_t dt, int ack, uint32_t phase_us)
{
    g_ack_fc = ack; g_stall_from = g_stall_to = -1;
    sim_run(100u);
    phase_jump(phase_us);                                   /* đổi pha giữa PollTask và traj */
    traj_plan(dt, 1500);
    sim_run(120u);                                          /* qua lúc chuyển chế độ */
    Zdt_ClearPosGapMax(); Zdt_ClearSchedStats(); Zdt_ClearCanStats(0xFF);
    uint32_t b0 = g_batches;
    sim_run(1300u);                                         /* giữa quỹ đạo */
    ZdtSchedStats st; ZdtCanStats cs; Zdt_GetSchedStats(&st); Zdt_GetCanStats(&cs);
    uint32_t nb = g_batches - b0, want = dt > 20 ? dt : 20;
    CHECK(st.pb_cycles + 1 >= nb && st.pb_cycles <= nb + 1);            /* đúng 1 lịch mỗi lô (v0.26: 7) */
    CHECK_EQ(st.pb_drop, 0);
    CHECK(gap_max() <= want + 4u);
    CHECK_EQ(st.timeout_read, 0);
    CHECK(cs.batch_max_us < ZDT_BATCH_LATE_US);
    Zdt_ClearPosGapMax();
    sim_run(500u);                                          /* kết thúc quỹ đạo rồi rảnh */
    uint32_t end_gap = gap_max();
    CHECK(end_gap <= want + 50u);
    if (phase_us == 0) printf("  dt %3u ms, FC %s trả lời: khoảng đọc sau khi dừng %u ms, va chạm %d\n",
                              (unsigned)dt, ack ? "có" : "không", (unsigned)end_gap, g_collisions);
}

/* ---------------- v0.32: STOP ----------------
 * Mỗi lệnh chuyển động mang số thứ tự trong 4 byte vị trí nên biết được trên bus là lệnh xếp TRƯỚC hay SAU STOP. */
static uint32_t g_no, g_stop_no, g_stop_t; static bool g_stop_ok; static uint8_t g_stop_addr;
static void put_fc(uint8_t a) { uint32_t n = ++g_no; uint8_t b[] = { 0xFC, (uint8_t)(n >> 24), (uint8_t)(n >> 16), (uint8_t)(n >> 8), (uint8_t)n }; (void)Zdt_SendRaw(a, b, sizeof b, 0); }
static void put_batch(void) { for (uint8_t a = 1; a <= 6; a++) put_fc(a); (void)Zdt_SyncStartBatch(g_us, 0, false, 0); }
static void put_setup(void) { for (uint8_t a = 1; a <= 6; a++) (void)Zdt_FastSetup(a, 1000, 1000, 10000, ZDT_MODE_ABS, true, 0); }
static void do_stop(void) { g_stop_t = g_us; g_stop_no = g_no; g_stop_ok = Zdt_Stop(g_stop_addr, false); }
static int log_find(int from, uint8_t addr, uint8_t code)
{ for (int i = from; i < g_log_n; i++) if (g_log[i].addr == addr && g_log[i].d[0] == code && g_log[i].pkt == 0) return i; return -1; }
static uint32_t fc_no(const BusRec *l) { return (uint32_t)l->d[1] << 24 | (uint32_t)l->d[2] << 16 | (uint32_t)l->d[3] << 8 | l->d[4]; }

static void stop_begin(void)
{ g_traj_from = g_traj_to = 0; g_ended = 1; g_next_traj = 0; g_stall_from = g_stall_to = -1; g_stop_addr = 0; sim_run(50u); phase_jump(rnd_n(3000u)); g_log_n = 0; g_no = 0; }

static void test_stop(void)
{
    uint32_t worst = 0;
    g_ack_fc = 1; g_notify_9f = 0; g_collisions = 0;
    g_case = 1;
    /* 1. Hàng đợi đang có F1 x 6 (12 khung) và 3 lô điểm; STOP tới ở thời điểm bất kỳ */
    for (int k = 0; k < 300; k++) {
        stop_begin();
        put_setup(); put_batch(); put_batch(); put_batch();
        g_at_fn = do_stop; g_at_us = g_us + 1u + rnd_n(16000u);
        sim_run(60u);
        CHECK(g_stop_ok);
        int fe = log_find(0, 0, 0xFE);
        CHECK(fe >= 0);
        if (fe < 0) continue;
        uint32_t lat = g_log[fe].t - g_stop_t;
        if (lat > worst) worst = lat;
        int fc = 0, ff = 0;
        for (int i = 0; i < fe; i++) { fc += g_log[i].d[0] == 0xFC && g_log[i].addr; ff += g_log[i].d[0] == 0xFF && !g_log[i].addr; }
        CHECK_EQ(fc, 6 * ff);                                /* không cắt giữa lô: driver không giữ lại điểm chờ FF */
        for (int i = fe + 1; i < g_log_n; i++) CHECK(!(g_log[i].d[0] == 0xFC || g_log[i].d[0] == 0xFF || g_log[i].d[0] == 0xF1));
    }
    printf("  STOP khi hàng đợi có 25 lệnh: tới bus chậm nhất %u us\n", (unsigned)worst);
    CHECK(worst < 8000u);

    g_case = 2;
    /* 2. Hàng đợi ĐẦY: STOP không được bị từ chối */
    stop_begin();
    while (Zdt_SendRaw(1, (const uint8_t[]){ 0xFC, 0, 0, 0, 9 }, 5, 0)) { }
    do_stop();
    CHECK(g_stop_ok);
    sim_run(200u);
    CHECK(log_find(0, 0, 0xFE) >= 0);

    g_case = 3;
    /* 3. Lệnh xếp SAU STOP phải được gửi đủ, đúng thứ tự, sau FE */
    stop_begin();
    put_batch(); do_stop(); put_setup(); put_batch();
    sim_run(60u);
    { int fe = log_find(0, 0, 0xFE), f1 = log_find(0, 1, 0xF1), n = 0;
      CHECK(fe >= 0 && f1 > fe);
      for (int i = fe + 1; i < g_log_n; i++) if (g_log[i].d[0] == 0xFC && g_log[i].addr) { CHECK(fc_no(&g_log[i]) > g_stop_no); n++; }
      CHECK_EQ(n, 6); }

    g_case = 4;
    /* 4. Dừng MỘT khớp: các khớp kia vẫn nhận điểm đã xếp, khớp bị dừng thì không */
    stop_begin();
    put_batch(); g_stop_addr = 3; do_stop();
    sim_run(60u);
    { int fe = log_find(0, 3, 0xFE), c3 = log_find(fe < 0 ? 0 : fe, 3, 0xFC);
      CHECK(fe >= 0); CHECK_EQ(c3, -1); CHECK(log_find(0, 5, 0xFC) >= 0); }

    int nc = g_collisions;
    g_case = 5;
    /* 5. Bus chết (driver mất nguồn, đứt dây) rồi sống lại: FE vẫn ra; không có lệnh cũ nào chạy sau đó. full = 1: FIFO phần cứng
     * đã kẹt đầy trước khi có STOP. (FIFO phần cứng giữ tối đa 3 khung đã nạp, chúng ra khi bus sống lại nhưng thiếu FF.) */
    for (int full = 0; full <= 1; full++) {
        ZdtStopStats ss;
        stop_begin(); Zdt_ClearStopStats();
        g_bus_dead = 1;
        put_batch(); if (full) sim_run(8u);
        do_stop(); put_batch();
        sim_run(400u);
        g_bus_dead = 0;
        sim_run(100u);
        int fe = log_find(0, 0, 0xFE);
        CHECK(fe >= 0);
        int old = 0, ff = 0;
        for (int i = fe < 0 ? 0 : fe; i < g_log_n; i++) {
            old += g_log[i].d[0] == 0xFC && g_log[i].addr && fc_no(&g_log[i]) <= g_stop_no;
            ff += g_log[i].d[0] == 0xFF && !g_log[i].addr;
        }
        CHECK_EQ(old, 0); CHECK_EQ(ff, 0);
        Zdt_GetStopStats(&ss);
        if (full) CHECK(ss.retry > 0);
        CHECK(ss.dropped > 0);
        put_batch(); sim_run(30u);                           /* bus sống lại: lệnh mới chạy bình thường */
        CHECK(log_find(fe, 0, 0xFF) > fe);
    }

    g_collisions = nc;                                       /* bus chết lâu hơn khoá chờ trả lời: va chạm lúc sống lại không tính */
    g_case = 6;
    /* 6. 9C (thoát home) vẫn đi trước FE như cũ */
    stop_begin();
    (void)Zdt_Home(2, 3, false); sim_run(5u);
    (void)Zdt_HomeAbort(2); do_stop(); sim_run(30u);
    { int c = log_find(0, 2, 0x9C), fe = log_find(0, 0, 0xFE); CHECK(c >= 0 && fe > c); }
    CHECK_EQ(g_collisions, 0);

    /* 7. Trộn ngẫu nhiên lô điểm, F1, STOP toàn bộ / từng khớp ở mọi thời điểm. So với bản chép tay: sau FE toàn bộ không còn
     * điểm nào có số thứ tự <= số lúc STOP; mọi điểm xếp sau STOP cuối cùng đều tới đủ. */
    g_case = 7;
    stop_begin();
    for (int k = 0; k < 4000; k++) {
        if (k % 40 == 0) { sim_run(60u); g_log_n = 0; }
        uint32_t r = rnd_n(100u), no0 = g_no;
        if (r < 45u) { if (uxQueueMessagesWaiting(s_txq) + 7u <= CAN_TXQ_LEN) put_batch(); }
        else if (r < 55u) { if (uxQueueMessagesWaiting(s_txq) + 6u <= CAN_TXQ_LEN) put_setup(); }
        else if (r < 75u) {
            g_stop_addr = 0; do_stop();
            bool more = rnd_n(2u) && uxQueueMessagesWaiting(s_txq) + 7u <= CAN_TXQ_LEN;
            if (more) put_batch();
            sim_run(70u);
            int fe = -1; for (int i = 0; i < g_log_n; i++) if (g_log[i].d[0] == 0xFE && !g_log[i].addr && g_log[i].t >= g_stop_t) { fe = i; break; }
            CHECK(fe >= 0);
            int n = 0;
            for (int i = fe + 1; fe >= 0 && i < g_log_n; i++) if (g_log[i].d[0] == 0xFC && g_log[i].addr) { CHECK(fc_no(&g_log[i]) > no0); n++; }
            CHECK_EQ(n, more ? 6 : 0);
        } else if (r < 85u) { g_stop_addr = (uint8_t)(1u + rnd_n(6u)); do_stop(); }
        else sim_run(rnd_n(8u));
    }
    sim_run(100u);
    CHECK_EQ(uxQueueMessagesWaiting(s_txq), 0); CHECK_EQ(s_stop_req, 0); CHECK(!s_sync_open);
}

int main(int argc, char **argv)
{
    if (argc > 1) g_rng = (uint32_t)atoi(argv[1]) * 2654435761u + 1u;      /* hạt ngẫu nhiên khác: ./test_can_bus_sim 7 */
    Zdt_Init();
    g_us = 1000; g_next_poll = 2000; g_traj_from = g_traj_to = 0; g_ended = 1;
    sim_run(200);
    const uint32_t dts[] = { 10, 20, 50 };
    for (int i = 0; i < 3; i++)
        for (int ack = 0; ack <= 1; ack++)
            for (uint32_t ph = 0; ph < 8000u; ph += 1000u) run_case(dts[i], ack, ph + (ph ? rnd_n(900) : 0));
    CHECK_EQ(g_collisions, 0);

    /* Hụt điểm 30 nhịp giữa phiên: PollTask phải tự đọc lại */
    phase_jump(10); traj_plan(10, 1000); g_stall_from = 40; g_stall_to = 70;
    sim_run(200u); Zdt_ClearPosGapMax(); sim_run(900u);
    printf("  hụt điểm 300 ms: khoảng đọc max %u ms\n", (unsigned)gap_max());
    CHECK(gap_max() <= 80u);

    /* Driver 4 im lặng (mất nguồn): 5 driver kia và lô lệnh không bị chặn */
    g_silent_mask = 1 << 4; g_stall_from = g_stall_to = -1;
    sim_run(100u); phase_jump(0); traj_plan(10, 1500); sim_run(200u);
    Zdt_ClearPosGapMax(); Zdt_ClearSchedStats(); Zdt_ClearCanStats(0xFF); sim_run(1200u);
    ZdtSchedStats st; ZdtCanStats cs; Zdt_GetSchedStats(&st); Zdt_GetCanStats(&cs);
    uint32_t m = 0; for (int a = 1; a <= 6; a++) if (a != 4 && s_state[a].pos_gap_max_ms > m) m = s_state[a].pos_gap_max_ms;
    printf("  driver 4 im lặng: khoảng đọc 5 khớp kia %u ms, lô trễ max %u us, hết giờ đọc %u\n",
           (unsigned)m, (unsigned)cs.batch_max_us, (unsigned)st.timeout_read);
    /* Khoá của lệnh đọc tới driver im lặng có thể kéo sang đầu lô kế tiếp: lô trễ thêm tối đa một khoá (4 ms) */
    CHECK(m <= 30u); CHECK(cs.batch_max_us < ZDT_BATCH_LATE_US + (ZDT_REPLY_LOCK_MS + 1u) * 1000u); CHECK(st.timeout_read > 0);
    CHECK_EQ(g_collisions, 0);
    g_silent_mask = 0;

    /* v0.27: tái hiện lỗi trên robot 22/12 (348 lỗi bit1 khi chạy quỹ đạo thật): driver tự gửi "FD 9F" khi chạm từng
     * điểm. Khoá của MCU không chặn được vì khung này không trả lời lệnh nào. Response = Receive: không có 9F. */
    static const struct { const char *name; int ack, n9f; } resp[] = { { "Both", 1, 1 }, { "Reached", 0, 1 }, { "Receive", 1, 0 } };
    for (int i = 0; i < 3; i++) {
        g_ack_fc = resp[i].ack; g_notify_9f = resp[i].n9f; g_collisions = 0; g_n9f = 0;
        sim_run(100u); phase_jump(0); traj_plan(10, 60000); sim_run(200u);
        Zdt_ClearSchedStats(); sim_run(60000u);
        Zdt_GetSchedStats(&st);
        printf("  Response = %-7s: 60 s quỹ đạo, 9F %d khung, tự phát (firmware đếm) %u, va chạm %d\n", resp[i].name, g_n9f,
               (unsigned)st.unsol_n, g_collisions);
        if (resp[i].n9f) CHECK(g_collisions > 0);
        else { CHECK_EQ(g_collisions, 0); CHECK_EQ(st.unsol_n, 0); CHECK_EQ(st.timeout_ctl, 0); }
        g_notify_9f = 0; memset(g_9f_at, 0, sizeof g_9f_at);
    }
    test_stop();
    return test_done("test_can_bus_sim");
}
#endif /* SIM_EMBED */
