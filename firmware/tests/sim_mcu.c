/* v0.32: STM32 ẢO. Chạy nguyên pc_link.c + pc_frame.c + motion.c + monitor.c + robot.c + traj.c + home_seq.c + zdt_can.c (mã thật,
 * bus CAN và 6 driver mô phỏng), nói chuyện với phần mềm PC thật qua một cổng nối tiếp ảo (pty), theo thời gian thực.
 * Mục đích: thử bridge Python với đường truyền hỏng thật ở mức byte (robot7dof_bridge/test/test_lossy_link.py).
 * Biên dịch: xem đầu test_lossy_link.py. Chạy: ./sim_mcu [hạt ngẫu nhiên]  -> in đường dẫn cổng, rồi đọc lệnh từ stdin:
 *   loss <tới MCU> <tới PC>   xác suất mỗi KHUNG bị hỏng một byte (0..1)
 *   cut <ms>                  đứt cả hai chiều chừng đó
 *   cutrx <ms> / cuttx <ms>   chỉ chiều PC -> MCU / MCU -> PC
 *   j7 <ms>                   servo J7 không trả lời chừng đó
 *   can <ms>                  bus CAN chết chừng đó
 *   stat                      in một dòng JSON
 * Servo, UART thật, FreeRTOS thật KHÔNG có ở đây: thời gian phản ứng chỉ gần đúng. */
#define SIM_MCU
#include "test_motion_sim.c"
#define s_txq pc_s_txq                                       /* trùng tên với biến tĩnh của zdt_can.c (cùng một đơn vị dịch ở đây) */
#include "../App/Src/pc_link.c"
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

UART_HandleTypeDef huart1 = { .Init = { PC_UART_BAUD } };
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) { (void)h; return HAL_OK; }
void Error_Handler(void) { abort(); }
void   UartDma_Init(UartDma *u, UART_HandleTypeDef *h, uint8_t *a, uint16_t b, uint8_t *c, uint16_t d, size_t e)
{ u->huart = h; (void)a; (void)b; (void)c; (void)d; (void)e; }
void   UartDma_Start(UartDma *u) { (void)u; }
size_t UartDma_Read(UartDma *u, uint8_t *b, size_t m, TickType_t t) { (void)u; (void)b; (void)m; (void)t; return 0; }
void   UartDma_Service(UartDma *u) { (void)u; }
bool   UartDma_StartTx(UartDma *u, const uint8_t *b, uint16_t n, TickType_t w) { (void)u; (void)b; (void)n; (void)w; return true; }
TickType_t UartDma_TxTimeout(const UartDma *u, uint16_t n) { (void)u; (void)n; return 10; }
void   UartDma_OnRxEvent(UartDma *u, uint16_t p) { (void)u; (void)p; }
void   UartDma_OnTxCplt(UartDma *u) { (void)u; }
void   UartDma_OnError(UartDma *u) { (void)u; }
void   UartDma_GetStats(const UartDma *u, UartDmaStats *s) { (void)u; memset(s, 0, sizeof *s); }
void   UartDma_ClearStats(UartDma *u) { (void)u; }
void   Servo_GetUartStats(UartDmaStats *s) { memset(s, 0, sizeof *s); }
void   Servo_ClearUartStats(void) { }
void   Servo_GetHealth(ServoBusHealth *o) { memset(o, 0, sizeof *o); }
void   Servo_ClearHealth(void) { }
bool   Servo_SetCfg(const ServoCfg *c) { g_scfg = *c; return true; }
uint8_t Servo_BuildReport(uint8_t *o) { memset(o, 0, SERVO_REPORT_LEN); return SERVO_REPORT_LEN; }
uint8_t Servo_BuildLog(uint8_t f, bool c, uint8_t *o) { (void)f; (void)c; memset(o, 0, 6); return 6; }
bool   Servo_SendRaw(const char *s, uint8_t n) { (void)s; (void)n; return true; }
void   Servo_SetReplyHook(ServoReplyHook h) { (void)h; }
uint8_t App_BuildDiag(uint8_t *o) { o[0] = 0; return 1; }
uint8_t App_BuildTaskNames(uint8_t *o, uint8_t m) { (void)m; o[0] = 'x'; return 1; }
uint8_t Cpu_BuildReport(uint8_t *o, uint8_t sc, bool c) { (void)c; (void)sc; memset(o, 0, 21); o[9] = 4; o[18] = 0; return 21; }
void   App_RequestBootloader(void) { }

static double frand(void) { return rnd_n(1000000u) / 1e6; }
static uint64_t now_us(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u; }
static double p_rx, p_tx;
static uint32_t cut_rx, cut_tx, j7_until, can_until, n_cmd[64], n_exec_grip;
static bool before(uint32_t t) { return t && (int32_t)(t - g_us) > 0; }

int main(int argc, char **argv)
{
    if (argc > 1) g_rng = (uint32_t)atoi(argv[1]) * 2654435761u + 1u;
    setvbuf(stdout, NULL, _IOLBF, 0);
    int fd = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) { perror("pty"); return 1; }
    int keep = open(ptsname(fd), O_RDWR | O_NOCTTY);         /* giữ một đầu mở: PC mở lại nhiều lần được */
    struct termios ti; tcgetattr(keep, &ti); cfmakeraw(&ti); tcsetattr(keep, TCSANOW, &ti);
    fcntl(0, F_SETFL, O_NONBLOCK);

    sem_init(&g_back, 0, 0);
    for (int a = 1; a <= 6; a++) {
        g_sw[a] = 1000.0 * a; g_resp[a] = 1; D[a].dir = (a == 4 || a == 6) ? -1 : 1; D[a].of = 3; D[a].mf = 1; D[a].phys = D[a].org = g_sw[a] + 9000;
    }
    Robot_Init(); Zdt_Init(); HomeSeq_Init(); Traj_Init(); PcLink_Init();
    for (int i = 0; i < 2; i++) { sem_init(&g_t[i].go, 0, 0); pthread_create(&g_t[i].th, NULL, thread_main, (void *)(intptr_t)i); }
    g_us = 1000; g_next_poll = 2000; g_traj_from = g_traj_to = 0; g_ended = 1; g_ack_fc = 0;
    sim_run(3000); scatter();
    if (!home_ok()) { printf("HOMING HỎNG\n"); return 1; }    /* chạy nhanh hơn thời gian thực */
    printf("PORT %s\n", ptsname(fd));

    uint64_t t0 = now_us(); uint32_t s0 = g_us, tlm = g_us; double late_max = 0;
    for (;;) {
        uint8_t in[512]; ssize_t n = read(fd, in, sizeof in);
        if (n > 0) {
            for (ssize_t i = 0; i + 5 < n; i++)
                if (in[i] == 0xAA && in[i + 1] == 0x55) {
                    n_cmd[in[i + 3] & 63]++;
                    if (frand() < p_rx) in[i + 2 + rnd_n(4)] ^= 0x41;
                }
            if (!before(cut_rx)) pcf_feed(&s_parser, in, (size_t)n, on_frame, NULL);
            else pcf_reset(&s_parser);
        }
        g_j7_ok = !before(j7_until); g_bus_dead = before(can_until);
        uint32_t want = s0 + (uint32_t)(now_us() - t0);
        int32_t lag = (int32_t)(want - g_us);
        if (lag > 0) sim_run(lag > 3000 ? 3u : 1u);
        else { struct pollfd pf = { fd, POLLIN, 0 }; poll(&pf, 1, 1); }
        if (lag / 1000.0 > late_max) late_max = lag / 1000.0;
        if (s_tlm_period && (int32_t)(g_us - tlm) >= s_tlm_period * 1000) {
            uint8_t b[ROBOT_STATE_MAX]; tlm = g_us; PcLink_PostTelemetry(b, Robot_BuildState(b));
        }
        PcMsg m; uint8_t f[PC_FRAME_MAX];
        while (xQueueReceive(s_txq, &m, 0) == pdTRUE) {
            uint16_t k = encode_frame(&m, f);
            if (frand() < p_tx) f[2 + rnd_n(k - 2u)] ^= 0x21;
            if (!before(cut_tx)) (void)!write(fd, f, k);
        }
        char line[128]; ssize_t c = read(0, line, sizeof line - 1);
        if (c == 0) return 0;                                 /* chương trình thử đã thoát */
        if (c > 0) {
            line[c] = 0;
            for (char *l = strtok(line, "\n"); l; l = strtok(NULL, "\n")) {
                double x, y; unsigned ms;
                if (sscanf(l, "loss %lf %lf", &x, &y) == 2) { p_rx = x; p_tx = y; }
                else if (sscanf(l, "cut %u", &ms) == 1) cut_rx = cut_tx = g_us + ms * 1000u;
                else if (sscanf(l, "cutrx %u", &ms) == 1) cut_rx = g_us + ms * 1000u;
                else if (sscanf(l, "cuttx %u", &ms) == 1) cut_tx = g_us + ms * 1000u;
                else if (sscanf(l, "btn %u", &ms) == 1) g_btn = (int)ms;        /* v0.35: 1 = nút đang nhấn, 0 = E-STOP */
                else if (sscanf(l, "j7 %u", &ms) == 1) j7_until = g_us + ms * 1000u;
                else if (sscanf(l, "can %u", &ms) == 1) can_until = g_us + ms * 1000u;
                else if (!strncmp(l, "stat", 4)) {
                    ZdtStopStats ss; Zdt_GetStopStats(&ss); TrajStatus ts; Traj_GetStatus(&ts); TrajSafety sf; Traj_GetSafety(&sf);
                    printf("{\"replayed\":%u,\"dup\":%u,\"crc\":%u,\"grip_moves\":%u,\"stops\":%u,\"stop_max_us\":%u,\"played\":%u,"
                           "\"underruns\":%u,\"halts\":%u,\"lag_max_ms\":%.1f,\"q\":[%.2f,%.2f,%.2f,%.2f,%.2f,%.2f]}\n",
                           s_replayed, s_dup.hits, s_parser.crc_err, g_sv_moves[1], ss.n, ss.max_us, ts.played, ts.underruns, sf.halts, late_max,
                           q_true(1) / 100, q_true(2) / 100, q_true(3) / 100, q_true(4) / 100, q_true(5) / 100, q_true(6) / 100);
                    late_max = 0;
                }
            }
        }
    }
}
