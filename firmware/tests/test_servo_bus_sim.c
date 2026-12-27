/* v0.28: chạy NGUYÊN App/Src/zl_servo.c với bus servo 1 dây mô phỏng (115200, echo, 2 servo) và một "robot.c" giả phát
 * quỹ đạo J7 + lệnh gripper như thật. Đo đúng những thứ không thấy được trên robot:
 *  - va chạm: MCU bắt đầu phát khi servo đang / sắp trả lời;
 *  - khoảng nghỉ giữa hai khung liền nhau trên bus;
 *  - servo chết thì firmware có báo thật không, sống lại thì có hồi phục không, UART MCU hỏng thì có tự khởi tạo lại không.
 * Mạch thật (sơ đồ 22/12/2026): cổng nhận bị khoá khi MCU phát mức 0 -> MCU KHÔNG thấy echo (g_echo = 0).
 * J7 thật không trả lời PRAD gửi ngay sau lệnh của nó / khi đang chạy quỹ đạo (servo-log 22/12) -> g_deaf_us, g_mute_moving.
 * GIẢ ĐỊNH: thời gian servo trả lời không có trong manual và chưa đo trên robot -> quét 0.3 .. 15 ms. */
#include <setjmp.h>
#include <string.h>
#include "test_common.h"
#include "../App/Src/zl_servo.c"

/* ---------------- FreeRTOS giả ---------------- */
struct StubQueue { uint8_t *mem; size_t item, len, head, n; };
static uint32_t g_us, g_end_us; static int g_notify; static jmp_buf g_done;
static void sim_step(void);
UART_HandleTypeDef huart2 = { { 115200u } };
void App_TrackTask(TaskHandle_t h) { (void)h; }
void App_Heartbeat(AppHb id) { (void)id; }
void stub_assert(int ok, const char *w) { if (!ok) { fprintf(stderr, "configASSERT %s\n", w); abort(); } }
TickType_t xTaskGetTickCount(void) { return g_us / 1000u; }
BaseType_t xTaskNotifyGive(TaskHandle_t t) { (void)t; g_notify = 1; return pdPASS; }
static void adv(uint32_t t) { while (g_us < t) sim_step(); }
void vTaskDelay(TickType_t t) { adv((g_us / 1000u + t) * 1000u); }
uint32_t ulTaskNotifyTake(BaseType_t c, TickType_t ticks)
{
    (void)c; uint32_t t = (g_us / 1000u + ticks) * 1000u;
    if (g_us >= g_end_us) longjmp(g_done, 1);
    while (!g_notify && g_us < t) { if (g_us >= g_end_us) longjmp(g_done, 1); sim_step(); }   /* run() dừng đúng giờ cả khi task đang ngủ dài */
    int n = g_notify; g_notify = 0; return (uint32_t)n;
}
BaseType_t xTaskCreate(void (*f)(void *), const char *n, unsigned s, void *a, unsigned p, TaskHandle_t *h)
{ (void)f; (void)n; (void)s; (void)a; (void)p; *h = &g_us; return pdPASS; }
QueueHandle_t xQueueCreate(UBaseType_t len, size_t item)
{ QueueHandle_t q = calloc(1, sizeof *q); q->mem = calloc(len, item); q->len = len; q->item = item; return q; }
BaseType_t xQueueSend(QueueHandle_t q, const void *it, TickType_t w)
{ (void)w; if (q->n == q->len) return pdFALSE; memcpy(q->mem + ((q->head + q->n) % q->len) * q->item, it, q->item); q->n++; return pdTRUE; }
BaseType_t xQueueReceive(QueueHandle_t q, void *it, TickType_t w)
{ (void)w; if (!q->n) return pdFALSE; memcpy(it, q->mem + q->head * q->item, q->item); q->head = (q->head + 1) % q->len; q->n--; return pdTRUE; }
UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) { return q->n; }

/* ---------------- bus 1 dây + servo ---------------- */
#define BYTE_US 87u
typedef struct { char d[64]; int n; uint32_t t0; int src; } Burst;      /* src: -1 MCU, 0/1 servo */
static Burst g_cur; static int g_busy; static uint32_t g_cur_end; static int g_bad;
static char  g_rx[256]; static int g_rx_n; static uint32_t g_rx_ready;  /* RX của MCU: giao cả cụm khi bus rảnh 1 byte (IDLE) */
typedef struct { int alive, pend; uint32_t t_reply; double pos; int from, to; uint32_t t0, T; int n_move, n_read; int glitch; } Sv;
static Sv S[2];
static uint32_t g_lat_lo = 300, g_lat_hi = 1500, g_last_end; static int g_last_src = -1;
static uint32_t g_coll, g_minus_gap, g_gap_min = 1000000, g_gap_pwm, g_frames; static int g_tx_dead, g_line_stuck, g_reinit, g_echo;
static uint32_t g_deaf_us = 2000, g_moved_us[2]; static int g_mute_moving, g_drop[2], g_block = 9999;
static double sv_pos(Sv *s) { uint32_t e = g_us - s->t0; return s->T == 0 || e >= s->T * 1000u ? s->to : s->from + (double)(s->to - s->from) * e / (s->T * 1000.0); }
static void bus_begin(const char *d, int n, int src)
{
    if (g_busy) { g_bad = 1; g_coll++; return; }                        /* hai bên cùng phát */
    uint32_t gap = g_us - g_last_end;
    if (g_last_src != -2) { if (gap < g_gap_min && src == -1) g_gap_min = gap; if (src == -1 && gap >= 500u && gap <= 2500u) g_gap_pwm++; }
    memcpy(g_cur.d, d, (size_t)n); g_cur.n = n; g_cur.t0 = g_us; g_cur.src = src; g_bad = 0; g_busy = 1;
    g_cur_end = g_us + (uint32_t)n * BYTE_US; g_frames++;
}
static void sv_hear(int i, const char *f, int n)
{
    Sv *s = &S[i];
    if (!s->alive || n < 6 || f[0] != '#' || f[n - 1] != '!' || f[3] - '0' != i) return;
    if (!memcmp(f + 4, "PRAD", 4)) {
        if (g_us - g_moved_us[i] < g_deaf_us || (g_mute_moving && g_us - s->t0 < s->T * 1000u)) return;
        s->pend = 1; s->n_read++; s->t_reply = g_us + g_lat_lo + rnd_n(g_lat_hi - g_lat_lo); return; }
    if (f[4] == 'P' && f[5] >= '0' && f[5] <= '9') {
        int p = atoi(f + 5) , T = atoi(f + 10);
        if (g_drop[i]) { g_drop[i]--; return; }
        if (i == 1 && p > g_block) p = g_block;              /* gripper gặp vật */
        g_moved_us[i] = g_us;
        s->from = (int)sv_pos(s); s->to = p; s->t0 = g_us; s->T = (uint32_t)T; s->n_move++;
    } else if (!memcmp(f + 4, "PUL", 3) || !memcmp(f + 4, "PDST", 4)) s->pend = 2, s->t_reply = g_us + g_lat_lo + rnd_n(g_lat_hi - g_lat_lo);
}
static void traj_hook(void);
static void sim_step(void)
{
    g_us++; g_stub_dwt.CYCCNT = g_us;
    if (g_busy && g_us >= g_cur_end) {
        g_busy = 0; g_last_end = g_us; g_last_src = g_cur.src;
        if (!g_line_stuck && !(g_cur.src == -1 && !g_echo)) {
            if (g_bad) for (int i = g_cur.n / 2; i < g_cur.n; i++) g_cur.d[i] ^= 0x15;
            if (g_rx_n + g_cur.n < 256) { memcpy(g_rx + g_rx_n, g_cur.d, (size_t)g_cur.n); g_rx_n += g_cur.n; }
            g_rx_ready = g_us + BYTE_US;
        }
        if (!g_line_stuck && g_cur.src == -1 && !g_bad) for (int i = 0; i < 2; i++) sv_hear(i, g_cur.d, g_cur.n);
    }
    for (int i = 0; i < 2; i++) {
        Sv *s = &S[i];
        if (s->pend && g_us >= s->t_reply) {
            char b[24]; int n = s->pend == 1 ? sprintf(b, "#%03dP%04d!", i, (int)sv_pos(s)) : sprintf(b, "#OK!");
            s->pend = 0; bus_begin(b, n, i);
        }
    }
    traj_hook();
}
/* ---------------- lớp UartDma giả ---------------- */
void UartDma_Init(UartDma *u, UART_HandleTypeDef *h, uint8_t *a, uint16_t b, uint8_t *c, uint16_t d, size_t e)
{ (void)a; (void)b; (void)c; (void)e; u->huart = h; u->tx_size = d; }
void UartDma_Start(UartDma *u) { (void)u; }
void UartDma_Service(UartDma *u) { (void)u; }
TickType_t UartDma_TxTimeout(const UartDma *u, uint16_t len) { (void)u; return len * 10000u / 115200u + 5u; }
bool UartDma_Write(UartDma *u, const uint8_t *d, uint16_t n, TickType_t w)
{
    (void)u; (void)w;
    if (g_tx_dead) return false;
    while (g_busy && g_cur.src == -1) sim_step();                        /* chờ DMA lần trước */
    for (int i = 0; i < 2; i++) if (S[i].pend) g_minus_gap++;             /* servo còn nợ trả lời mà MCU đã phát */
    bus_begin((const char *)d, n, -1);
    return true;
}
size_t UartDma_Read(UartDma *u, uint8_t *b, size_t max, TickType_t w)
{
    (void)u; uint32_t t = (g_us / 1000u + w) * 1000u;
    while (!(g_rx_n && g_us >= g_rx_ready) && w && g_us < t) sim_step();
    if (!g_rx_n || g_us < g_rx_ready) return 0;
    size_t n = (size_t)g_rx_n < max ? (size_t)g_rx_n : max;
    memcpy(b, g_rx, n); memmove(g_rx, g_rx + n, (size_t)g_rx_n - n); g_rx_n -= (int)n;
    adv(g_us + 60u);                                                      /* thời gian CPU / chuyển task */
    return n;
}
void UartDma_GetStats(const UartDma *u, UartDmaStats *s) { (void)u; memset(s, 0, sizeof *s); }
void UartDma_ClearStats(UartDma *u) { (void)u; }
void UartDma_OnRxEvent(UartDma *u, uint16_t p) { (void)u; (void)p; }
void UartDma_OnTxCplt(UartDma *u) { (void)u; }
void UartDma_OnError(UartDma *u) { (void)u; }
GPIO_PinState HAL_GPIO_ReadPin(void *p, uint16_t n) { (void)p; (void)n; return GPIO_PIN_SET; }
StubCoreDebug g_stub_cd; StubDwt g_stub_dwt; uint32_t SystemCoreClock = 1000000u;
bool UartDma_Reinit(UartDma *u) { (void)u; g_reinit++; g_tx_dead = 0; return true; }

/* ---------------- robot.c giả: J7 mỗi 5 điểm 20 ms, gripper ở giữa và cuối ---------------- */
static uint32_t g_t0, g_t1, g_next; static int g_k, g_grip_us = 1500; static int g_ended = 1;
static void traj_start(uint32_t ms) { g_t0 = g_next = g_us + 1000u; g_t1 = g_us + ms * 1000u; g_k = 0; g_ended = 0; }
static void traj_hook(void)
{
    if (g_ended || g_us != g_next) return;
    if (g_us >= g_t1) { g_ended = 1; Servo_StreamEnd(0); g_grip_us = g_grip_us == 1500 ? 2200 : 1500; Servo_Move(1, (uint16_t)g_grip_us, 400); return; }
    if (g_k % 5 == 0) {
        double ph = (double)(g_us - g_t0) / (g_t1 - g_t0);
        Servo_StreamTarget(0, (uint16_t)(1200 + 600 * (ph < .5 ? 2 * ph : 2 - 2 * ph)), 200);
        Servo_StreamSlot(100);
    } else Servo_StreamKeepAlive(0);
    g_k++; g_next += 20000u;
}
static void run(uint32_t ms) { g_end_us = g_us + ms * 1000u; if (!setjmp(g_done)) ServoTask(NULL); }
static void clr(void) { g_coll = g_minus_gap = g_gap_pwm = g_frames = 0; g_gap_min = 1000000; }

int main(int argc, char **argv)
{
    if (argc > 1) g_rng = (uint32_t)atoi(argv[1]) * 2654435761u + 1u;
    for (int i = 0; i < 2; i++) { S[i].alive = 1; S[i].to = 1500; }
    g_us = 1000; g_last_end = 0; Servo_Init(); run(500);
    static const uint32_t lat[][2] = { { 300, 1500 }, { 1000, 5000 }, { 5000, 9000 }, { 9000, 15000 } };
    for (int k = 0; k < 4; k++) {
        g_lat_lo = lat[k][0]; g_lat_hi = lat[k][1]; run(300); clr();
        for (int c = 0; c < 12; c++) { run(200 + rnd_n(60)); traj_start(3000); run(3000 + 1500); }
        printf("  servo trả lời %4.1f..%4.1f ms: %5u khung, va chạm %u, phát khi servo còn nợ trả lời %u, nghỉ ngắn nhất %u us, nghỉ 0.5-2.5 ms %u lần\n",
               g_lat_lo / 1e3, g_lat_hi / 1e3, g_frames, g_coll, g_minus_gap, g_gap_min, g_gap_pwm);
        CHECK_EQ(g_coll, 0); CHECK_EQ(g_minus_gap, 0); CHECK(g_gap_min >= SERVO_BUS_GAP_MS * 1000u); CHECK_EQ(g_gap_pwm, 0);
    }

    /* --- như robot thật: J7 chạy đúng nhưng KHÔNG trả lời khi đang chạy quỹ đạo --- */
    g_lat_lo = 500; g_lat_hi = 2000; run(1000); Servo_ClearHealth(); ServoBusHealth h;
    g_mute_moving = 1; for (int c = 0; c < 5; c++) { traj_start(3900); run(3000); CHECK(!Servo_IsLost(0)); CHECK(Servo_IsOnline(0)); run(1500);
                                                     CHECK(Servo_IsOnline(0)); CHECK(Servo_Usable(0)); }
    Servo_GetHealth(&h); CHECK(h.s[0].stream_miss >= 15); CHECK_EQ(h.s[0].lost_n, 0); CHECK_EQ(h.s[1].lost_n, 0);
    g_mute_moving = 0;
    /* J7 chỉ "điếc" 2..15 ms sau lệnh: đọc trễ 20 ms nên phải đọc được trong quỹ đạo */
    static const uint32_t deaf[] = { 2000, 8000, 15000 };
    for (int k = 0; k < 3; k++) { g_deaf_us = deaf[k]; Servo_ClearHealth(); traj_start(3000); run(4500); Servo_GetHealth(&h);
        printf("  J7 điếc %2u ms sau lệnh: không trả lời trong quỹ đạo %u lần\n", deaf[k] / 1000u, h.s[0].stream_miss); CHECK_EQ(h.s[0].stream_miss, 0); CHECK_EQ(h.s[0].reads_miss, 0); }
    g_deaf_us = 2000;
    /* --- lệnh gripper bị mất trên bus --- */
    Servo_Move(1, 1800, 400); run(2000); Servo_ClearHealth(); g_drop[1] = 1; Servo_Move(1, 2148, 400); run(700);
    CHECK_EQ(Servo_GripState(1), GRIP_ST_MOVING); run(1500);
    Servo_GetHealth(&h); CHECK_EQ(h.s[1].resend, 1); CHECK_EQ((int)sv_pos(&S[1]), 2148); CHECK_EQ(Servo_GripState(1), GRIP_ST_OTHER);
    Servo_Move(1, 1800, 400); run(2000); g_drop[1] = 9; Servo_Move(1, 2148, 400); run(3500);
    CHECK_EQ(Servo_GripState(1), GRIP_ST_BLOCKED);                     /* v0.27 báo "ĐANG KẸP VẬT" ở đây */
    g_drop[1] = 0; Servo_Move(1, 1800, 400); run(2000);
    g_block = 2000; Servo_ClearHealth(); Servo_Move(1, 2148, 400); run(2000); CHECK_EQ(Servo_GripState(1), GRIP_ST_HOLDING);
    Servo_Move(1, 2300, 400); run(2500); CHECK_EQ(Servo_GripState(1), GRIP_ST_HOLDING);      /* siết thêm khi đang kẹp */
    Servo_GetHealth(&h); CHECK_EQ(h.s[1].resend, 0); g_block = 9999; Servo_Move(1, 1500, 400); run(2000);

    /* --- v0.28.2: gripper chạy: bus chỉ có đúng 1 khung lệnh, không servo nào bị coi là mất, xong thì đọc lại ngay --- */
    for (int c = 0; c < 20; c++) {
        Servo_Move(0, c & 1 ? 1700 : 1600, 300); run(rnd_n(700));      /* J7 có thể đang chờ bù khi gripper bắt đầu */
        run(400); Servo_ClearHealth(); int r0 = S[0].n_read + S[1].n_read;
        Servo_Move(1, c & 1 ? 1500 : 2100, 800); run(30); clr();
        for (int k = 0; k < 40; k++) { run(20); CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1)); }
        CHECK_EQ(g_frames, 0); CHECK(S[0].n_read + S[1].n_read - r0 <= 2);
        for (int k = 0; k < 18; k++) { run(70);   /* run() khởi động lại task: cần đủ lâu để đọc cả hai servo */ CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1)); }
        CHECK(Servo_GripState(1) != GRIP_ST_MOVING && Servo_GripState(1) != GRIP_ST_UNKNOWN);
        Servo_GetHealth(&h); CHECK_EQ(h.s[0].reads_miss + h.s[1].reads_miss, 0); CHECK_EQ(g_coll, 0);
    }
    /* chết ĐÚNG lúc gripper chạy: phải báo chết ngay sau cửa sổ im lặng */
    Servo_Move(1, 2100, 800); run(200); S[0].alive = S[1].alive = 0; run(1400);
    CHECK(!Servo_IsOnline(0)); CHECK(!Servo_IsOnline(1)); CHECK(Servo_IsLost(0)); CHECK(Servo_IsLost(1));
    for (int i = 0; i < 2; i++) { S[i].alive = 1; S[i].to = (int)sv_pos(&S[i]); S[i].T = 0; }
    run(3000); Servo_Move(1, 1500, 400); Servo_Move(0, 1600, 300); run(2500); CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1));

    /* --- cả hai servo chết giữa quỹ đạo (giữ nguyên vị trí lúc chết) --- */
    Servo_ClearHealth(); traj_start(3000); run(1000);
    int p7 = (int)sv_pos(&S[0]);
    for (int i = 0; i < 2; i++) { S[i].alive = 0; S[i].to = (int)sv_pos(&S[i]); S[i].T = 0; S[i].pend = 0; }
    run(2300);                                                         /* quỹ đạo vừa xong ~0.3 s */
    uint32_t td = g_us; while (!Servo_IsLost(0) && g_us - td < 3000000u) run(20);
    printf("  J7 chết giữa quỹ đạo: kết luận %u ms sau khi quỹ đạo xong\n", (g_us - td) / 1000u + 300u);
    CHECK(Servo_IsLost(0)); CHECK(g_us - td <= 700000u + (400u + SERVO_GRIP_QUIET_MS) * 1000u);   /* gồm cửa sổ im lặng của gripper */
    run(3000);
    printf("  J7 thật %d us, firmware báo %u us; online J7 %d gripper %d\n", p7, Servo_GetPwm(0), Servo_IsOnline(0), Servo_IsOnline(1));
    int e = p7 - Servo_GetPwm(0); CHECK(e < 90 && e > -90);           /* số đọc thật cuối cùng, không phải đích */
    CHECK(!Servo_IsOnline(0)); CHECK(!Servo_IsOnline(1)); CHECK(!Servo_Usable(0)); CHECK(Servo_IsLost(1));
    CHECK_EQ(Servo_GripState(1), GRIP_ST_UNKNOWN);
    clr(); run(5000); CHECK(g_frames <= 24u);                          /* thăm dò thưa: ~2 x 2 khung/s */
    Servo_GetHealth(&h); CHECK_EQ(h.reinit, 0); CHECK(h.s[0].lost_ms_max > 4000u);
    /* sống lại sau khi mất lâu: không tự chạy */
    for (int i = 0; i < 2; i++) { S[i].alive = 1; S[i].n_move = 0; }
    run(3000); CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1)); CHECK_EQ(S[0].n_move, 0); CHECK_EQ(S[1].n_move, 0);
    Servo_Move(0, 1700, 300); run(1500); CHECK(sv_pos(&S[0]) >= 1697 && sv_pos(&S[0]) <= 1703);
    /* mất ngắn (servo tự khởi động lại, về 1485): tự gửi lại lệnh cuối như v0.20 */
    S[0].alive = 0; run(500); S[0].alive = 1; S[0].to = 1485; S[0].T = 0; run(2500);
    CHECK(sv_pos(&S[0]) >= 1697 && sv_pos(&S[0]) <= 1703);
    /* v0.29: J7 đã bị STOP thì chớp nguồn / lỏng dây không được làm nó tự chạy về lệnh cũ; lệnh mới thì chạy lại bình thường */
    Servo_Move(0, 1900, 3000); run(700); Servo_Stop(0); run(3500);   /* hết thời gian của lệnh cũ: trong lúc đó không đếm đọc hụt */
    Servo_ClearHealth();
    S[0].alive = 0; run(500); S[0].alive = 1; S[0].to = 1485; S[0].T = 0; S[0].n_move = 0; run(3000); CHECK_EQ(S[0].n_move, 0);
    Servo_GetHealth(&h); CHECK_EQ(h.s[0].lost_n, 1);                   /* firmware phải thật sự thấy J7 mất, nếu không test này vô nghĩa */
    Servo_Move(0, 1700, 300); run(1500); CHECK(sv_pos(&S[0]) >= 1697 && sv_pos(&S[0]) <= 1703);
    S[0].alive = 0; run(500); S[0].alive = 1; S[0].to = 1485; S[0].T = 0; run(2500); CHECK(sv_pos(&S[0]) >= 1697 && sv_pos(&S[0]) <= 1703);
    /* gripper đang giữ vật, STOP rồi chớp nguồn (servo tự về 1800): phải tự kẹp lại */
    Servo_Move(1, 2148, 400); run(2000); Servo_Stop(1); run(500); Servo_ClearHealth();
    S[1].alive = 0; run(500); S[1].alive = 1; S[1].to = 1800; S[1].T = 0; run(2500); CHECK(sv_pos(&S[1]) >= 2140);
    Servo_GetHealth(&h); CHECK_EQ(h.s[1].lost_n, 1);
    Servo_Move(1, 1500, 400); run(2000);
    /* --- chỉ với mạch CÓ echo: bật kiểm tra echo --- */
    { ServoCfg c = *Servo_GetCfg(); c.flags |= SERVO_CFG_ECHO; g_echo = 1; CHECK(Servo_SetCfg(&c)); Servo_Move(0, 1600, 200); run(1500); }
    /* --- UART của MCU kẹt: không phát được khung nào -> tự khởi tạo lại --- */
    Servo_ClearHealth(); g_reinit = 0; g_tx_dead = 1; run(1000);
    CHECK_EQ(g_reinit, 1); CHECK_EQ(g_tx_dead, 0); run(500); CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1));
    /* --- dây bus bị giữ cứng (chập / servo giữ dây): khởi tạo lại có giãn dần, không quay vòng --- */
    g_line_stuck = 1; g_reinit = 0; run(20000); printf("  dây bus kẹt 20 s: khởi tạo lại USART2 %d lần\n", g_reinit);
    CHECK(g_reinit >= 3 && g_reinit <= 8); CHECK(!Servo_IsOnline(0));
    Servo_GetHealth(&h); CHECK(h.echo_bad > 0);
    g_line_stuck = 0; run(3000); CHECK(Servo_IsOnline(0)); CHECK(Servo_IsOnline(1));
    return test_done("test_servo_bus_sim");
}
