/* v0.29: chạy NGUYÊN motion.c + robot.c + traj.c + home_seq.c + zdt_can.c cùng lúc, với bus CAN mô phỏng và 6 driver có motor
 * (sim_zdt_driver.h). Task traj và home chạy trong luồng riêng nhưng chỉ một luồng chạy tại một thời điểm, nên lặp lại được.
 * "PC" là hàm main: gọi đúng các hàm mà pc_link.c gọi, xen giữa các khoảng sim_run().
 * Câu hỏi duy nhất của bài thử: có lúc nào hai nguồn cùng ra lệnh cho robot, hay robot chạy khi gốc toạ độ không tin được?
 * -DOLD_FW: biên dịch với mã v0.28.2 để chứng minh bài thử bắt được lỗi cũ (xem CHANGES_v0.29.md). */
#define _GNU_SOURCE
#define SIM_EMBED
#include <math.h>
#include <pthread.h>
#include <semaphore.h>
#include "test_can_bus_sim.c"
#include "../App/Inc/robot.h"
#include "../App/Inc/traj.h"
#include "../App/Inc/home_seq.h"
#include "../App/Inc/zl_servo.h"
#include "../App/Inc/app_main.h"
#include "../App/Inc/pc_link.h"
#ifndef OLD_FW
#include "../App/Inc/motion.h"
#include "../App/Inc/monitor.h"
#else
#define UNHOMED_JOG_PCT 15
#define MOTION_POS_FRESH_MS 500u
static void    Motion_Service(void) { }
static uint8_t Motion_HomedMask(void) { return HomeSeq_DoneOk() ? 0x3F : 0; }
static uint8_t Zdt_PowerState(uint8_t a) { (void)a; return 0; }
enum { PM_OFF, PM_WAIT, PM_ARMED, PM_UNSUP };
static RbStatus Robot_ZdtRaw(uint8_t a, const uint8_t *b, uint8_t n) { return Zdt_SendRaw(a, b, n, 10) ? RB_OK : RB_ERR_BUSY; }
#endif

/* ---------------- các task của firmware ---------------- */
typedef struct { void (*fn)(void *); pthread_t th; sem_t go; uint32_t wake; } Task;
static Task g_t[2]; static sem_t g_back;                    /* [0] traj (ưu tiên cao hơn), [1] home */
static __thread int t_me = -1;
static bool sim_other_task(void) { return t_me >= 0; }
static uint32_t other_sleep_until(uint32_t us) { Task *t = &g_t[t_me]; t->wake = us; sem_post(&g_back); sem_wait(&t->go); return 0; }
static uint32_t sim_other_sleep(TickType_t n) { return other_sleep_until((g_us / 1000u + (n ? n : 1u)) * 1000u); }
void vTaskDelay(TickType_t n) { (void)sim_other_sleep(n); }
void vTaskDelayUntil(TickType_t *w, TickType_t p) { *w += p; if ((int32_t)(*w - g_us / 1000u) > 0) other_sleep_until(*w * 1000u); }
static void *thread_main(void *a) { t_me = (int)(intptr_t)a; sem_wait(&g_t[t_me].go); g_t[t_me].fn(NULL); return NULL; }
static void sim_task_created(void (*f)(void *), const char *n)
{ if (!strcmp(n, "traj")) g_t[0].fn = f; else if (!strcmp(n, "home")) g_t[1].fn = f; }
SemaphoreHandle_t xSemaphoreCreateMutex(void) { SemaphoreHandle_t s = xQueueCreate(1, 0); s->n = 1; return s; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { CHECK_EQ(s->n, 0); s->n = 1; return pdTRUE; }     /* nhả đúng một lần */

#include "sim_zdt_driver.h"

/* ---------------- servo J7 + gripper giả ---------------- */
static uint16_t g_sv_cmd[2]; static double g_sv_pos[2] = { 1620.0, 1800.0 }; static bool g_j7_ok = true;
static unsigned g_sv_moves[2], g_sv_stop[2]; static double g_sv_rate[2];
static ServoCfg g_scfg = { 100, 200, 0, 3, 3, 15, 0 };
const ServoCfg *Servo_GetCfg(void) { return &g_scfg; }
bool Servo_Usable(uint8_t id) { return id || g_j7_ok; }
bool Servo_IsOnline(uint8_t id) { return Servo_Usable(id); }
uint32_t Servo_PosAgeMs(uint8_t id) { (void)id; return 40; }
uint16_t Servo_GetPwm(uint8_t id) { return (uint16_t)(g_sv_pos[id] + 0.5); }
uint16_t Servo_GetCmd(uint8_t id) { return g_sv_cmd[id]; }
static bool sv_go(uint8_t id, uint16_t p, uint16_t t)
{ double d = p - g_sv_pos[id]; g_sv_cmd[id] = p; g_sv_rate[id] = (d < 0 ? -d : d) / (t ? t : 1) + 1e-3; return true; }
bool Servo_Move(uint8_t id, uint16_t p, uint16_t t) { g_sv_moves[id]++; return sv_go(id, p, t); }
bool Servo_StreamTarget(uint8_t id, uint16_t p, uint16_t t) { return sv_go(id, p, t); }
bool Servo_Torque(uint8_t id, bool on) { (void)id; (void)on; return true; }
bool Servo_Stop(uint8_t id) { g_sv_stop[id]++; g_sv_cmd[id] = (uint16_t)(g_sv_pos[id] + 0.5); return true; }
void Servo_StreamEnd(uint8_t id) { (void)id; }
void Servo_StreamKeepAlive(uint8_t id) { (void)id; }
void Servo_StreamSlot(uint16_t q) { (void)q; }
uint8_t Servo_GripState(uint8_t id)
{
    (void)id;
#ifdef SIM_MCU                                              /* sim_mcu.c: bridge thật cần trạng thái gripper như firmware báo */
    if (!g_sv_cmd[1] || fabs(g_sv_cmd[1] - g_sv_pos[1]) > 1.0) return g_sv_cmd[1] ? 1 : 4;
    return g_sv_cmd[1] == 1500 ? 2 : g_sv_cmd[1] == 2300 ? 3 : g_sv_cmd[1] == 1800 ? 4 : 6;
#else
    return 0;
#endif
}
void Servo_SetLimits(uint8_t id, uint16_t a, uint16_t b) { (void)id; (void)a; (void)b; }
static struct { bool on; uint32_t n, still; double lo, hi; } g_j7v;      /* tốc độ J7 mỗi ms (µs xung / ms) */
static void servo_step(void)
{
    double p0 = g_sv_pos[0];
    for (int i = 0; i < 2; i++) {
        if (!g_sv_cmd[i]) continue;
        double e = g_sv_cmd[i] - g_sv_pos[i], s = g_sv_rate[i];
        g_sv_pos[i] += e > s ? s : e < -s ? -s : e;
    }
    if (g_j7v.on) {
        double v = fabs(g_sv_pos[0] - p0); g_j7v.n++; if (v < 1e-9) g_j7v.still++;
        if (v < g_j7v.lo) g_j7v.lo = v; if (v > g_j7v.hi) g_j7v.hi = v;
    }
}

/* ---------------- phần còn lại ---------------- */
static int g_ev_state, g_ev_joint, g_ev_err, g_btn = 1, g_btn0;             /* v0.35: 1 = nút đang nhấn (mở khoá) */
#ifndef SIM_MCU                                             /* sim_mcu.c dùng pc_link.c thật */
bool PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t n)
{ (void)seq; (void)n; if (cmd == PC_EVT_HOME_SEQ) { g_ev_state = p[0]; if (p[0] == HS_FAILED) { g_ev_joint = p[1]; g_ev_err = p[2]; } } return true; }
TickType_t PcLink_LastRxTick(void) { return g_us / 1000u; }
#endif
void App_Heartbeat(AppHb id) { (void)id; }
bool App_PcWatchdogTripped(void) { return false; }
uint8_t App_ResetCause(void) { return 0; }
GPIO_PinState HAL_GPIO_ReadPin(void *port, uint16_t pin) { (void)port; (void)pin; return g_btn ? GPIO_PIN_RESET : GPIO_PIN_SET; }

/* BẤT BIẾN, kiểm ở mỗi mili-giây mô phỏng:
 *  A. chuỗi homing / park đang chạy thì không driver nào nhận FC (chỉ quỹ đạo gửi FC)
 *  B. phiên quỹ đạo đang mở thì cả 6 khớp đã homing */
static unsigned g_fc_before, g_viol_a, g_viol_b, g_viol_c; static uint32_t g_off_since; static uint32_t g_seq_since;
static unsigned fc_total(void) { unsigned n = 0; for (int a = 1; a <= 6; a++) n += D[a].nfc; return n; }
static void invariants(void)
{
    if (!HomeSeq_IsRunning()) g_seq_since = 0;
    else {
        if (!g_seq_since) g_seq_since = g_us;
        if (g_us - g_seq_since > 40000u) { if (fc_total() != g_fc_before) g_viol_a++; }       /* 40 ms: lô đang nằm trong hàng đợi */
    }
    g_fc_before = fc_total();
    if (Traj_Active() && Motion_HomedMask() != 0x3F) g_viol_b++;
    /*  C. nút E-STOP đang nhả quá 0.75 s (30 ms lọc + hãm tối đa 0.6 s): không motor nào chạy, không phiên nào mở */
    if (g_btn) g_off_since = 0; else if (!g_off_since) g_off_since = g_us;
    else if (g_us - g_off_since > 750000u) { bool mv = Traj_Active(); for (int a = 1; a <= 6; a++) mv |= D[a].moving; if (mv) g_viol_c++; }
}
#ifndef OLD_FW
/* v0.30: "sự thật" để đối chiếu với báo cáo của MCU: vị trí THẬT của motor mỗi ms, không qua CAN, không làm tròn */
static double g_truth[8000][6]; static uint32_t g_truth_t0, g_truth_n; static bool g_truth_on;
static void track_truth(void)
{
    if (!g_truth_on || g_truth_n >= 8000) return;
    for (int a = 1; a <= 6; a++) g_truth[g_truth_n][a - 1] = (D[a].phys - g_zero_phys[a]) / g_joint_cfg[a - 1].gear;
    g_truth_n++;
}
#endif
static void sim_step(void)
{
    drv_motor_step();
    if (g_us % 1000u) return;
    servo_step();
    for (int i = 0; i < 2; i++)
        if (g_t[i].fn && g_us >= g_t[i].wake) { sem_post(&g_t[i].go); sem_wait(&g_back); }
    if (g_us % 8000u == 0) Motion_Service();                /* PollTask */
#ifndef OLD_FW
    if (g_us % 5000u == 0) Mon_Service();
    track_truth();
#endif
    invariants();
}

/* ---------------- "PC" ---------------- */
static double q_true(int a) { return (D[a].phys - g_zero_phys[a]) / g_joint_cfg[a - 1].gear; }     /* góc khớp thật so với gốc 0 (0.01°) */
static double vmax_seen[7], g_pp[7];
static void run_ms(uint32_t ms)                             /* chạy và ghi tốc độ khớp lớn nhất (°/s) */
{
    for (uint32_t i = 0; i < ms; i += 10) {
        for (int a = 1; a <= 6; a++) g_pp[a] = D[a].phys;
        uint32_t t0 = g_us; sim_run(10);
        for (int a = 1; a <= 6; a++) {
            double v = fabs(D[a].phys - g_pp[a]) / g_joint_cfg[a - 1].gear / 100.0 / ((g_us - t0) * 1e-6);
            if (v > vmax_seen[a]) vmax_seen[a] = v;
        }
    }
}
static bool any_moving(void) { for (int a = 1; a <= 6; a++) if (D[a].moving) return true; return false; }
static const uint16_t kV[6] = { 0 }, kA[6] = { 0 };
/* Như traj_runner.py: mỗi lệnh chờ trả lời rồi mới gửi lệnh kế (vài ms qua UART + USB), nên F1 đã xong từ lâu khi FC đầu tiên đi */
static RbStatus traj_open(void)
{
    RbStatus s = Robot_StreamSetup(kV, kA); if (s) return s;
    sim_run(4); s = Traj_Begin(20, 5); if (!s) sim_run(6);
    return s;
}
/* Phát một quỹ đạo: mọi khớp đi amp * sin² trong n điểm; dừng sau stop_ms (0 = tới hết). Trả về số điểm đã gửi */
static int32_t g_base[7];
static uint32_t g_sent;
static uint32_t traj_feed2(int32_t amp_cdeg, uint32_t n, uint32_t stop_ms, bool more)      /* more: gửi tiếp quỹ đạo đang dở */
{
    uint32_t sent = more ? g_sent : 0, t0 = g_us; bool ended = false;
    if (!more) for (int j = 0; j < 7; j++) g_base[j] = Robot_JointCdeg((uint8_t)j);
    while (Traj_Active() && (!stop_ms || g_us - t0 < stop_ms * 1000u)) {
        while (sent < n) {
            uint8_t w[TRAJ_PT_WIRE_BYTES] = { 0 };
            double s = sin(3.14159265 * sent / (n - 1)); s *= s;
            for (int j = 0; j < 7; j++) { int32_t q = g_base[j] + (int32_t)lround(amp_cdeg * s); memcpy(w + 4 * j, &q, 4); }
            if (Traj_Push(sent, w, 1) != RB_OK) break;
            sent++;
        }
        if (sent == n && !ended) { ended = true; Traj_End(); }
        sim_run(10);
    }
    g_sent = sent;
    return sent;
}
static uint32_t traj_feed(int32_t amp, uint32_t n, uint32_t stop_ms) { return traj_feed2(amp, n, stop_ms, false); }
static uint8_t traj_state(void) { TrajStatus s; Traj_GetStatus(&s); return s.state; }
static void home_wait(void) { for (int i = 0; i < 12000 && HomeSeq_IsRunning(); i++) sim_run(10); }
static bool home_ok(void) { CHECK_EQ((int)HomeSeq_Request(), RB_OK); home_wait(); sim_run(1200); return Motion_HomedMask() == 0x3F; }
static void scatter(void)                                   /* tay ở tư thế bất kỳ trước khi homing */
{ for (int a = 1; a <= 6; a++) { g_zeroed = 0; D[a].phys = g_sw[a] + 18000.0 + rnd_n(30000); D[a].moving = 0; } sim_run(400); }

#ifndef OLD_FW
typedef struct { uint8_t state, homed, online, armed, unsup, block, bj; uint16_t rn; uint8_t ra, rr, rj; uint16_t sn; uint8_t sr, sj; } St;
static St status(void)
{
    uint8_t b[MOTION_STATUS_LEN + 1]; memset(b, 0xA5, sizeof b);
    CHECK_EQ(Motion_BuildStatus(b), MOTION_STATUS_LEN); CHECK_EQ(b[MOTION_STATUS_LEN], 0xA5);
    CHECK_EQ(b[0], 1); CHECK_EQ(b[1], FW_VERSION_WIRE); CHECK_EQ(b[2], FW_VERSION_PATCH);
    St s = { b[7], b[8], b[9], b[10], b[11], b[12], b[13], (uint16_t)(b[14] | b[15] << 8), b[16], b[17], b[18],
             (uint16_t)(b[23] | b[24] << 8), b[25], b[26] };
    CHECK_EQ(Motion_TlmByte(), s.state | s.block << 4);
    return s;
}
#endif

/* ---------------- các tình huống ---------------- */
static void s_boot(void)
{
    sim_run(4000);
    for (int a = 1; a <= 6; a++) { CHECK_EQ(D[a].nfd + D[a].nfc + D[a].n9a, 0); CHECK_EQ(D[a].n50, 0); }
    CHECK_EQ(g_sv_moves[0] + g_sv_moves[1], 0);
    CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
    CHECK_EQ(Robot_StreamSetup(kV, kA), RB_ERR_NOT_HOMED);
    CHECK_EQ(traj_state(), TRAJ_IDLE);
    CHECK_EQ((int)HomeSeq_RequestPark(), RB_ERR_NOT_HOMED);
#ifndef OLD_FW
    St s = status();
    CHECK_EQ(s.state, MG_S_UNHOMED); CHECK_EQ(s.online, 0x3F); CHECK_EQ(s.block, MG_R_NOT_HOMED); CHECK_EQ(s.bj, 0x3F);
    CHECK_EQ(s.rn, 3); CHECK_EQ(s.ra, MG_A_SEQ_PARK); CHECK_EQ(s.rr, MG_R_NOT_HOMED); CHECK_EQ(s.sn, 0);
#endif
    printf("  khởi động: đứng yên, quỹ đạo bị từ chối vì chưa homing\n");
}
static void s_jog_unhomed(void)
{
    int32_t q[7]; uint32_t T = 0;
    for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j);
    double p1 = D[1].phys; q[0] += 600; memset(vmax_seen, 0, sizeof vmax_seen);
    CHECK_EQ(Robot_MoveJointsSync(0x01, q, 100, 0, &T), RB_OK); run_ms(T + 400);
    CHECK(fabs(D[1].phys - p1 - 600.0 * 50) < 20); CHECK(vmax_seen[1] <= 6.1); CHECK(T >= 1000);
    uint16_t v[7] = { 0 }, ac[6] = { 0 }; q[4] += 1500; memset(vmax_seen, 0, sizeof vmax_seen);
    CHECK_EQ(Robot_MoveJoints(0x10, q, v, ac), RB_OK); run_ms(2500);
    CHECK(vmax_seen[5] <= 13.6); CHECK(vmax_seen[5] > 5);
    printf("  jog khi chưa homing: J1 ≤ 6 °/s, J5 ≤ 13.5 °/s\n");
}
static void s_homing(void)
{
    unsigned m0 = g_sv_moves[0], gm = g_sv_moves[1]; g_sv_pos[0] = 1700; scatter();
    CHECK_EQ((int)HomeSeq_Request(), RB_OK);
    unsigned h0 = D[4].n9a;
    for (int i = 0; i < 1500 && D[4].n9a == h0; i++) sim_run(10);
    CHECK_EQ(g_sv_moves[0], m0 + 1); CHECK(fabs(g_sv_pos[0] - J7_CENTER_US) < 1.0);           /* J7 đã về 0 trước khi J4 chạy */
    CHECK_EQ(traj_open(), RB_ERR_HOMING);
    home_wait(); sim_run(1200);
    CHECK_EQ(Motion_HomedMask(), 0x3F); CHECK_EQ(g_sv_moves[1], gm);
    for (int a = 1; a <= 6; a++) {
        CHECK(fabs(g_zero_phys[a] - g_sw[a] - g_joint_cfg[a - 1].home_offset_motor_cdeg) <= 1.0);
        CHECK_EQ(Zdt_PowerState((uint8_t)a), PM_ARMED); CHECK_EQ(D[a].n50, 1);
    }
#ifndef OLD_FW
    St s = status(); CHECK_EQ(s.state, MG_S_READY); CHECK_EQ(s.block, 0); CHECK_EQ(s.armed, 0x3F); CHECK_EQ(s.unsup, 0);
#endif
    printf("  homing: J7 về 0 trước, 6 khớp đúng gốc, cờ mất nguồn đã đặt trên 6 driver\n");
}
static void s_traj_normal(void)
{
    double b[7]; for (int a = 1; a <= 6; a++) b[a] = q_true(a);
    unsigned c0 = fc_total();
    CHECK_EQ(traj_open(), RB_OK);
#ifndef OLD_FW
    CHECK_EQ(status().state, MG_S_RUN);
#endif
    CHECK_EQ(traj_feed(1500, 150, 0), 150); CHECK_EQ(traj_state(), TRAJ_DONE); CHECK_EQ(fc_total() - c0, 6 * 150);
    sim_run(500);
    for (int a = 1; a <= 6; a++) CHECK(fabs(q_true(a) - b[a]) <= 1.5);
    int32_t q[7]; uint32_t T; for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j);
    q[0] += 2000; memset(vmax_seen, 0, sizeof vmax_seen);
    CHECK_EQ(Robot_MoveJointsSync(0x01, q, 100, 0, &T), RB_OK); run_ms(T + 400); CHECK(vmax_seen[1] > 20);   /* đã homing: tốc độ đầy đủ */
    q[0] -= 2000; Robot_MoveJointsSync(0x01, q, 100, 0, &T); sim_run(T + 400);
}
static void s_during_traj(void)
{
    static const uint8_t fd[] = { 0xFD, 0, 0, 50, 0, 50, 0, 50, 0, 0, 1, 0, 1, 0 }, rd[] = { 0x36 }, z[] = { 0x0A, 0x6D };
    unsigned gm = g_sv_moves[1], jm = g_sv_moves[0];
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 400, 700);
    CHECK_EQ(Robot_SetZero(0x04), RB_ERR_BUSY); CHECK_EQ(Robot_ZdtRaw(3, fd, sizeof fd), RB_ERR_BUSY);
    CHECK_EQ(Robot_ZdtRaw(3, z, 2), RB_ERR_BUSY); CHECK_EQ(Robot_ZdtRaw(3, rd, 1), RB_OK);
    CHECK_EQ(Robot_ServoMove(SERVO_ID_J7, 1500, 500), RB_ERR_BUSY); CHECK_EQ(g_sv_moves[0], jm);
    CHECK_EQ(Robot_ServoMove(SERVO_ID_GRIPPER, 2000, 400), RB_OK); CHECK_EQ(g_sv_moves[1], gm + 1);
    CHECK(Traj_Active()); CHECK_EQ(Motion_HomedMask(), 0x3F);
    CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK_EQ(traj_state(), TRAJ_ABORTED); sim_run(650); CHECK(!any_moving());
    CHECK_EQ(Motion_HomedMask(), 0x3F);                     /* STOP không làm mất homing */
}
/* Homing từ PC khi quỹ đạo đang chạy: đúng tình huống lỗi của v0.28.2 */
static void s_home_during_traj(void)
{
    CHECK_EQ(traj_open(), RB_OK);
    unsigned a0 = g_viol_a;
    traj_feed(1000, 400, 900); CHECK_EQ((int)HomeSeq_Request(), RB_OK);
    traj_feed(1000, 400, 1000);
    CHECK(!Traj_Active()); CHECK_EQ(traj_state(), TRAJ_ABORTED); CHECK(!any_moving()); CHECK_EQ(traj_open(), RB_ERR_HOMING);
    unsigned c = fc_total(); home_wait(); sim_run(1200);
    CHECK_EQ(fc_total(), c); CHECK_EQ(g_viol_a, a0); CHECK_EQ(Motion_HomedMask(), 0x3F);
    for (int a = 1; a <= 6; a++) CHECK(fabs(g_zero_phys[a] - g_sw[a] - g_joint_cfg[a - 1].home_offset_motor_cdeg) <= 1.0);
#ifndef OLD_FW
    St s = status(); CHECK_EQ(s.sr, MG_R_SEQ);
#endif
    printf("  homing khi quỹ đạo đang chạy (PC): %u lệnh FC lọt sang chuỗi homing\n", g_viol_a - a0);
    CHECK_EQ((int)HomeSeq_RequestPark(), RB_OK); home_wait(); CHECK_EQ(g_ev_state, HS_PARK_DONE);
    for (int a = 1; a <= 6; a++) CHECK(fabs(q_true(a)) <= PARK_TOL_CDEG + 1); CHECK_EQ(Motion_HomedMask(), 0x3F);
}
static void s_stop_vs_homing(void)
{
    unsigned n = 0;
    for (uint32_t d = 0; d <= 30000; d += (d < 40 ? 1 : 700 + rnd_n(1500))) {     /* STOP ở mọi pha của chuỗi, dày ở lúc bắt đầu */
        if (d >= 40) scatter();
        CHECK_EQ((int)HomeSeq_Request(), RB_OK); if (d) sim_run(d);
        CHECK_EQ(Robot_Stop(0xFF), RB_OK); sim_run(80);
        CHECK(!HomeSeq_IsRunning()); CHECK(!any_moving());
        double p[7]; for (int a = 1; a <= 6; a++) p[a] = D[a].phys;
        unsigned h = 0; for (int a = 1; a <= 6; a++) h += D[a].n9a;
        if (d < 40) sim_run(300); else sim_run(3500);
        for (int a = 1; a <= 6; a++) { CHECK(D[a].phys == p[a]); h -= D[a].n9a; } CHECK_EQ(h, 0);
        CHECK(Motion_HomedMask() != 0x3F || d == 0); n++;
    }
    CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
    printf("  STOP ở %u thời điểm của chuỗi homing: luôn dừng, không tự chạy lại\n", n);
    scatter(); CHECK(home_ok());
}
/* Driver a mất nguồn off_ms giữa quỹ đạo */
static void s_power_loss(int a, uint32_t off_ms)
{
    unsigned gs = g_sv_stop[1], gm = g_sv_moves[1];
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1500, 2000, 800);
    drv_power_cut(a, off_ms); uint32_t t0 = g_us;
    traj_feed2(1500, 2000, 8000, true);
    uint32_t t = (g_us - t0) / 1000u; bool stopped = !Traj_Active(); sim_run(60);
    CHECK(stopped); CHECK_EQ(traj_state(), TRAJ_ABORTED); CHECK(!any_moving());
    CHECK_EQ(Motion_HomedMask(), 0x3F & ~(1 << (a - 1)));
    CHECK_EQ(g_sv_stop[1], gs); CHECK_EQ(g_sv_moves[1], gm);                      /* gripper không bị đụng: không rơi vật */
    CHECK(t <= off_ms + 300);
    sim_run(300); CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
#ifndef OLD_FW
    St s = status(); CHECK_EQ(s.block, MG_R_NOT_HOMED); CHECK_EQ(s.bj, 1 << (a - 1)); CHECK_EQ(s.sr, MG_R_POWER_LOST); CHECK_EQ(s.sj, 1 << (a - 1));
#endif
    printf("  J%d mất nguồn %u ms giữa quỹ đạo: robot dừng sau %u ms, J%d cần homing lại\n", a, (unsigned)off_ms, (unsigned)t, a);
    Robot_Stop(0x7F); scatter(); CHECK(home_ok());
}
static void s_cable(void)
{
    drv_cable_cut(2, 2500); sim_run(1500);
    CHECK_EQ(traj_open(), RB_ERR_OFFLINE);
#ifndef OLD_FW
    CHECK_EQ(status().bj, 2);
#endif
    CHECK_EQ(Motion_HomedMask(), 0x3F);
    unsigned ok_early = 0, seen = 0;
    for (int i = 0; i < 1500; i++) {                        /* ngay khi có lại liên lạc: phải đọc được cờ rồi mới cho chạy */
        sim_run(1);
        if (Zdt_IsOnline(2)) {
            seen = 1;
            bool verified = Zdt_State(2)->flags_tick * 1000u >= D[2].dead_until;
            if (traj_open() == RB_OK) { if (!verified) ok_early++; Robot_Stop(0x3F); }
        }
    }
    CHECK(seen); CHECK_EQ(ok_early, 0); CHECK_EQ(Motion_HomedMask(), 0x3F); D[2].cable = 0;
    CHECK_EQ(traj_open(), RB_OK); traj_feed(800, 60, 0); CHECK_EQ(traj_state(), TRAJ_DONE);
    drv_power_cut(5, 3000);
    for (int i = 0; i < 4000; i++) { sim_run(1); if (g_us > D[5].dead_until - 3000000u + (MOTION_POS_FRESH_MS + 60u) * 1000u && traj_open() == RB_OK) { ok_early++; Robot_Stop(0x3F); } }
    CHECK_EQ(ok_early, 0);                                  /* không có khe nào giữa lúc driver sống lại và lúc biết nó đã mất nguồn */
    CHECK_EQ(Motion_HomedMask(), 0x2F); CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
    printf("  lỏng dây CAN 2.5 s (còn điện): giữ homing; mất điện 3 s lúc rảnh: đòi homing lại\n");
    scatter(); CHECK(home_ok());
}
static void s_no_mark(int kind)                             /* driver không hỗ trợ lệnh 50: 1 = trả E2, 2 = im lặng */
{
    D[3].no_mark = kind; D[3].mark = 0; scatter(); CHECK(home_ok()); sim_run(3000);
    CHECK_EQ(Zdt_PowerState(3), PM_UNSUP); CHECK_EQ(Motion_HomedMask(), 0x3F);
    CHECK_EQ(traj_open(), RB_OK); traj_feed(800, 60, 0); CHECK_EQ(traj_state(), TRAJ_DONE);     /* vẫn dùng bình thường */
    drv_quiet(3, 2000); sim_run(2500); CHECK_EQ(Motion_HomedMask(), 0x3B);      /* mất liên lạc > 1 s: không còn cách nào biết */
    D[3].no_mark = 0; scatter(); CHECK(home_ok()); CHECK_EQ(Zdt_PowerState(3), PM_ARMED);
}
static void s_coord_commands(void)
{
    static const uint8_t z[] = { 0x0A, 0x6D };
    CHECK_EQ(Robot_SetZero(0x02), RB_OK); CHECK_EQ(Motion_HomedMask(), 0x3D); CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
    CHECK_EQ(Robot_Home(0x01, 3), RB_OK); CHECK_EQ(Motion_HomedMask(), 0x3C); sim_run(8000);
    CHECK_EQ(Robot_ZdtRaw(6, z, 2), RB_OK); CHECK_EQ(Motion_HomedMask(), 0x1C);
    g_j7_ok = false; scatter(); CHECK(home_ok()); CHECK_EQ(traj_open(), RB_ERR_OFFLINE);       /* J7 chết: homing 6 khớp vẫn được */
#ifndef OLD_FW
    CHECK_EQ(status().block, MG_R_J7);
#endif
    g_j7_ok = true; CHECK_EQ(traj_open(), RB_OK); Robot_Stop(0x7F); sim_run(50);
}
#ifndef OLD_FW
/* ---------------- v0.30: đo và ghi ---------------- */
typedef struct { uint16_t n; uint8_t end, dt, lag, fl; uint32_t dur; struct { uint16_t n, raw, comp, rms; int16_t fin; uint8_t lag, gap; uint16_t idx; } j[6]; } Rep;
static uint16_t r16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t r32(const uint8_t *p) { return r16(p) | (uint32_t)r16(p + 2) << 16; }
static Rep report(void)
{
    uint8_t b[MON_REPORT_LEN + 1]; memset(b, 0xA5, sizeof b); Rep r; memset(&r, 0, sizeof r);
    CHECK(Mon_BuildReport(b)); CHECK_EQ(b[MON_REPORT_LEN], 0xA5); CHECK_EQ(b[0], 1);
    r.n = r16(b + 1); r.end = b[3]; r.dt = b[4]; r.dur = r32(b + 5); r.lag = b[9]; r.fl = b[10];
    for (int k = 0; k < 6; k++) { const uint8_t *p = b + 11 + 14 * k;
        r.j[k].n = r16(p); r.j[k].raw = r16(p + 2); r.j[k].comp = r16(p + 4); r.j[k].rms = r16(p + 6); r.j[k].fin = (int16_t)r16(p + 8);
        r.j[k].lag = p[10]; r.j[k].gap = p[11]; r.j[k].idx = r16(p + 12); }
    return r;
}
typedef struct { uint8_t st, why, jn, len, per, gen, miss; uint32_t t, now; uint16_t n; } Inf;
static Inf rinfo(void)
{
    uint8_t b[MON_INFO_LEN + 1]; b[MON_INFO_LEN] = 0xA5; Mon_RecInfo(b); CHECK_EQ(b[MON_INFO_LEN], 0xA5); CHECK_EQ(b[0], 1);
    Inf i = { b[1], b[2], b[3], b[14], b[15], b[16], b[17], r32(b + 4), r32(b + 8), r16(b + 12) }; return i;
}
static RecItem g_rec[MON_REC_LEN];
static uint16_t rec_dump(void)                              /* như PC: 2 bản ghi mỗi lần */
{
    uint16_t n = 0; uint8_t gen, k, g0 = rinfo().gen;
    while ((k = Mon_RecRead(n, 2, (uint8_t *)&g_rec[n], &gen)) != 0) { CHECK_EQ(gen, g0); n = (uint16_t)(n + k); }
    for (int i = 1; i < n; i++) CHECK(g_rec[i].t_ms > g_rec[i - 1].t_ms);
    return n;
}
/* Quỹ đạo sin², dt ms, so báo cáo với sự thật tính độc lập: lệch lớn nhất giữa vị trí motor thật và đường ra lệnh lùi tau */
static void s_track(uint16_t dt, int32_t amp, uint32_t n)
{
    int32_t base[6]; CHECK_EQ(Robot_StreamSetup(kV, kA), RB_OK); sim_run(4); CHECK_EQ(Traj_Begin(dt, 5), RB_OK); sim_run(6);
    for (int j = 0; j < 6; j++) base[j] = Robot_JointCdeg((uint8_t)j);
    uint32_t c0 = fc_total(); g_truth_on = true; g_truth_n = 0; g_truth_t0 = 0;
    (void)c0; CHECK_EQ(traj_feed(amp, n, 0), n); CHECK_EQ(traj_state(), TRAJ_DONE); uint16_t n0 = report().n; sim_run(MON_TAIL_MS + 40); g_truth_on = false;
    Rep r = report(); CHECK_EQ(r.n, (uint16_t)(n0 + 1)); CHECK_EQ(r.end, TRAJ_DONE); CHECK_EQ(r.dt, dt); CHECK_EQ(r.fl, 1);
    CHECK(r.dur >= (n - 1) * dt + MON_TAIL_MS && r.dur <= (n + 1) * dt + MON_TAIL_MS + 20);
    /* sự thật: thử mọi tau (1 ms) và mọi mốc bắt đầu, lấy cặp khớp nhất -> tau thật, lệch max thật */
    double best = 1e18, em[6] = { 0 }; int bt = 0;
    for (int sh = 0; sh < 400; sh++) {
        double sse = 0, e6[6] = { 0 };
        for (uint32_t i = 0; i < g_truth_n; i += 3) {
            double u = ((double)i - sh) / (double)((n - 1) * dt); u = u < 0 ? 0 : u > 1 ? 1 : u; double s = sin(3.14159265 * u); s *= s;
            for (int j = 0; j < 6; j++) { double e = g_truth[i][j] - base[j] - amp * s; sse += e * e; if (fabs(e) > e6[j]) e6[j] = fabs(e); }
        }
        if (sse < best) { best = sse; bt = sh; memcpy(em, e6, sizeof em); }
    }
    (void)bt;
    double vmax = amp * 3.14159265 / ((n - 1) * dt), wr = 0, wt = 0;            /* 0.01°/ms */
    for (int j = 0; j < 6; j++) {
        CHECK(r.j[j].n * (dt < 20 ? 20u : dt) + 80u >= (n - 1) * dt); CHECK(r.j[j].gap <= (dt < 20 ? 20 : dt) + 25); CHECK(abs(r.j[j].fin) <= 2);
        CHECK(fabs(r.j[j].comp - em[j]) <= vmax * 2.5 + 3.0);                    /* nửa bước tau 1 ms + 1 ms tick + làm tròn */
        CHECK(fabs(r.j[j].raw - vmax * r.lag) <= vmax * 10.0 + 4.0);
        if (r.j[j].comp > wr) wr = r.j[j].comp;
        if (em[j] > wt) wt = em[j];
    }
    CHECK(abs(r.lag - (25 + dt / 2)) <= 8);                  /* mô hình driver trong bài thử: bám bậc nhất 25 ms, đích đổi theo bậc mỗi dt (trễ thêm dt / 2) */
    printf("  sai số bám dt %u ms: tau %u ms, lệch đường max %.2f° (sự thật %.2f°), thô %.2f°\n", dt, r.lag, wr / 100, wt / 100, r.j[0].raw / 100.0);
}
/* v0.30.1: PC gửi điểm chậm nên bộ đệm hụt (chế độ trực tuyến 10 ms, đệm 2 điểm; hoặc PC khựng giữa quỹ đạo nạp trước). Mọi điểm gửi
 * sau đó vẫn phải tới driver, mỗi điểm đúng một lần. v0.23..v0.30.0: hụt MỘT lần là không điểm nào được gửi nữa, vẫn báo DONE. */
static void push1(uint32_t i, int32_t q0, int32_t q)
{
    uint8_t w[TRAJ_PT_WIRE_BYTES] = { 0 };
    for (int j = 0; j < 7; j++) { int32_t v = (j == 6) ? Robot_JointCdeg(6) : g_base[j] + (j == 0 ? q : q0); memcpy(w + 4 * j, &v, 4); }
    CHECK_EQ(Traj_Push(i, w, 1), RB_OK);
}
static void s_underrun(uint16_t dt, uint8_t prefill, uint32_t gap_every, uint32_t gap_ms, uint16_t permille)
{
    enum { N = 240 }; TrajStatus st; TrajScaleInfo si;
    double b1 = q_true(1), b2 = q_true(2);
    for (int j = 0; j < 7; j++) g_base[j] = Robot_JointCdeg((uint8_t)j);
    CHECK_EQ(Robot_StreamSetup(kV, kA), RB_OK); sim_run(4); CHECK_EQ(Traj_Begin(dt, prefill), RB_OK);
    if (dt == 10) CHECK_EQ(Traj_SetSafety(150, 100, TRAJ_SAFE_ONLINE), RB_OK);
    if (permille != 1000) CHECK_EQ(Traj_SetScale(permille, 0, &si), RB_OK);
    unsigned c0 = fc_total();
    for (uint32_t i = 0; i < N; i++) {
        push1(i, 0, (int32_t)(i * 1500 / (N - 1)));
        if (i + 1 >= prefill) sim_run((uint32_t)dt * 1000u / permille + (permille < 1000 ? 1u : 0u));
        if (gap_every && i % gap_every == gap_every - 1) sim_run(gap_ms);      /* hụt điểm */
    }
    CHECK_EQ(Traj_End(), RB_OK); sim_run(1200);
    Traj_GetStatus(&st); CHECK_EQ(st.state, TRAJ_DONE); CHECK_EQ(st.played, N); CHECK_EQ(st.fill, 0);
    if (permille == 1000) CHECK_EQ(fc_total() - c0, 6 * N);                    /* mỗi điểm đúng một lô lệnh */
    CHECK(fabs(q_true(1) - b1 - 1500) <= 2.0); CHECK(fabs(q_true(2) - b2) <= 1.5);     /* tới đích thật */
    printf("  hụt điểm: dt %u ms, đệm %u, tốc độ %u ‰: hụt %u lần, %u/%d điểm được phát, J1 đi %.2f°/15.00°\n",
           dt, prefill, permille, (unsigned)st.underruns, (unsigned)st.played, N, (q_true(1) - b1) / 100);
    int32_t q[7]; uint32_t T; for (int j = 0; j < 7; j++) q[j] = g_base[j];
    Robot_MoveJointsSync(0x01, q, 100, 0, &T); sim_run(T + 400);
}
/* v0.31: gửi đích trước theo quãng hãm, driver mô phỏng chạy hình thang thật. So hai lần chạy cùng một đường, tắt / bật. */
static void s_shape(uint16_t dt, int32_t amp, uint32_t n, uint32_t gap_every, uint16_t permille)
{
    double dev[2]; unsigned lag[2]; g_trap = 1;
    for (int on = 0; on < 2; on++) {
        TrajScaleInfo si; int32_t base[6]; double b[6];
        CHECK_EQ(Robot_StreamSetup(kV, kA), RB_OK); sim_run(4); CHECK_EQ(Robot_StreamAccDps2(3), 120);
        CHECK_EQ(Traj_Begin(dt, 5), RB_OK); if (on) CHECK_EQ(Traj_SetShape(4, 100), RB_OK); sim_run(6);
        if (permille != 1000) CHECK_EQ(Traj_SetScale(permille, 200, &si), RB_OK);
        for (int j = 0; j < 6; j++) { base[j] = Robot_JointCdeg((uint8_t)j); b[j] = q_true(j + 1); }
        unsigned c0 = fc_total();
        if (gap_every) {
            for (int j = 0; j < 7; j++) g_base[j] = Robot_JointCdeg((uint8_t)j);
            int32_t A = on ? -amp : amp;                    /* lần hai đi ngược về chỗ cũ */
            for (uint32_t i = 0; i < n; i++) {
                double u = (double)i / (n - 1); int32_t q = (int32_t)lround(A * u * u * u * (10 - 15 * u + 6 * u * u)); push1(i, q, q);
                if (i >= 5) sim_run(dt); if (i % gap_every == gap_every - 1) sim_run(120);
            }
            CHECK_EQ(Traj_End(), RB_OK); sim_run(1500);
            for (int j = 0; j < 6; j++) CHECK(fabs(q_true(j + 1) - base[j] - A) <= 1.0);
        } else {
            CHECK_EQ(traj_feed(amp, n, 0), n); sim_run(MON_TAIL_MS + 40);
            for (int j = 0; j < 6; j++) CHECK(fabs(q_true(j + 1) - base[j]) <= 1.0);
        }
        (void)b; CHECK_EQ(traj_state(), TRAJ_DONE);
        if (permille == 1000) CHECK_EQ(fc_total() - c0, 6 * n + (on ? 6 : 0));   /* bật: thêm một lô chốt điểm cuối */
        Rep r = report(); lag[on] = r.lag; dev[on] = 0;
        for (int j = 0; j < 6; j++) { CHECK(abs(r.j[j].fin) <= 1); if (r.j[j].comp > dev[on]) dev[on] = r.j[j].comp; }
    }
    if (permille == 1000 && !gap_every) { CHECK(dev[1] <= dev[0] * 0.5 + 1); CHECK(lag[1] + 10 < lag[0]); }
    printf("  gửi đích trước dt %u ms, %u ‰%s: lệch đường %.2f° -> %.2f°, trễ %u -> %u ms\n", dt, permille, gap_every ? ", có hụt điểm" : "", dev[0] / 100, dev[1] / 100, lag[0], lag[1]);
    g_trap = 0;
}
/* v0.31.1: J7 khi bộ đệm chỉ có `depth` điểm 10 ms (trực tuyến). Đoạn chạy đều phải không có lúc nào đứng, và dừng đúng đích. */
static void s_j7_online(uint32_t depth)
{
    enum { N = 400 }; uint32_t i = 0, t0 = g_us / 1000u;
    for (int j = 0; j < 7; j++) g_base[j] = Robot_JointCdeg((uint8_t)j);
    CHECK_EQ(Robot_StreamSetup(kV, kA), RB_OK); sim_run(4); CHECK_EQ(Traj_Begin(10, 2), RB_OK);
    CHECK_EQ(Traj_SetSafety(150, 100, TRAJ_SAFE_ONLINE), RB_OK);
    int32_t q7 = 0; memset(&g_j7v, 0, sizeof g_j7v); g_j7v.lo = 1e9;
    for (uint32_t t; (t = g_us / 1000u - t0) < N * 10u + 100u; ) {
        TrajStatus st; Traj_GetStatus(&st);
        while (i < N && st.fill < depth) {                                       /* 0.5 s tăng tốc, đều 5 °/s, 0.5 s hãm */
            double x = i * 0.01, T = N * 0.01, s = x < .5 ? x * x : x < T - .5 ? x - .25 : T - .5 - (T - x) * (T - x);
            uint8_t w[TRAJ_PT_WIRE_BYTES] = { 0 }; for (int j = 0; j < 7; j++) { int32_t q = g_base[j] + (j == 6 ? (int32_t)lround(500 * s) : 0); if (j == 6) q7 = q; memcpy(w + 4 * j, &q, 4); }
            CHECK_EQ(Traj_Push(i++, w, 1), RB_OK); Traj_GetStatus(&st);
        }
        g_j7v.on = t > 1000 && t < 3200; sim_run(2);
    }
    g_j7v.on = false; CHECK(g_j7v.n > 2000); sim_run(200); CHECK_EQ(Traj_End(), RB_OK); sim_run(300); CHECK_EQ(traj_state(), TRAJ_DONE);
    CHECK(fabs(g_sv_pos[0] - Robot_J7CdegToPwm(q7)) <= 1.0);
    printf("  J7 trực tuyến, đệm %u điểm: đứng yên %u %% thời gian lúc chạy đều, tốc độ %.1f..%.1f °/s (đặt 5.0)\n", depth, (unsigned)(g_j7v.still * 100 / g_j7v.n), g_j7v.lo * 135, g_j7v.hi * 135);
    CHECK_EQ(g_j7v.still, 0); CHECK(g_j7v.hi * 135 < 7.5); CHECK(g_j7v.lo * 135 > 3.0);
}
/* STOP và mất liên lạc khi đang gửi đích trước: STOP thì không lệnh chạy nào ra nữa; mất liên lạc thì robot hãm tại chỗ, không quay đầu */
static void s_shape_stop(void)
{
    g_trap = 1; uint8_t bad = 0;
    CHECK_EQ(Traj_SetShape(4, 100), RB_ERR_PARAM);                              /* chưa có phiên */
    CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(5, 100), RB_ERR_PARAM); CHECK_EQ(Traj_SetShape(0, 100), RB_ERR_PARAM); CHECK_EQ(Traj_SetShape(4, 121), RB_ERR_PARAM);
    CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 1300); CHECK_EQ(Robot_Stop(0xFF), RB_OK); sim_run(5);
    unsigned c0 = fc_total(); sim_run(500); CHECK_EQ(fc_total(), c0); for (int a = 1; a <= 6; a++) D[a].vel1 = 0;
    CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 1300);
    TrajTrim tt; CHECK_EQ(Traj_Trim(0, TRAJ_TRIM_END, &tt), RB_OK);             /* cắt sạch bộ đệm lúc đang chạy nhanh */
    double p[7], v0 = 0; for (int a = 1; a <= 6; a++) p[a] = q_true(a);
    for (int i = 0; i < 150; i++) { sim_run(10); for (int a = 1; a <= 6; a++) { double q = q_true(a), v = (q - p[a]) / 10; if (v > v0) v0 = v; if (v < -0.45) bad = 1; p[a] = q; } }
    CHECK(!bad); CHECK(v0 > 0.5); CHECK_EQ(traj_state(), TRAJ_DONE);             /* 0.01°/ms = 10 °/s: có chạy nhanh thật, lùi không quá 4.5 °/s */
    g_trap = 0;
}
/* v0.34: STOP êm. Driver mô phỏng chạy hình thang thật và KHÔNG trễ (khắt khe nhất: đích hãm dễ bị quá gần nhất). Đo trên motor thật
 * mỗi ms: gia tốc lớn nhất (khoảng 10 ms), thời gian tới lúc đứng, quãng đi thêm, có quay đầu không, lệch khỏi đường đang đi. */
typedef struct { double acc, ms, more, back; int moving; } Brk;
static double g_v0[7];
static Brk brake_watch(uint32_t ms, int resend)
{
    enum { W = 10 }; Brk r = { 0 }; double p0[7];
    for (int a = 1; a <= 6; a++) p0[a] = q_true(a);
    g_truth_n = 0; g_truth_on = true;                       /* ghi trong sim_step, đúng mỗi ms */
    if (resend) for (int k = 0; k < 3; k++) { sim_run(k ? 40 : 2); CHECK_EQ(Robot_Stop(0xFF), RB_OK); }       /* bridge gửi STOP lặp lại */
    while (g_truth_n < ms) sim_run(5);
    g_truth_on = false; uint32_t n = ms;
    for (int a = 1; a <= 6; a++) {
        double dir = g_v0[a] < 0 ? -1 : 1, top = 0;
        for (uint32_t i = 0; i + 2 * W < n; i++) {
            double ac = fabs(g_truth[i + 2 * W][a - 1] - 2 * g_truth[i + W][a - 1] + g_truth[i][a - 1]) / (W * W) * 1e4;     /* 0.01°/ms² -> °/s² */
            if (ac > r.acc) r.acc = ac;
        }
        for (uint32_t i = 0; i < n; i++) {
            double m = (g_truth[i][a - 1] - p0[a]) * dir / 100.0;
            if (m > top) top = m;
            if (top - m > r.back && fabs(g_v0[a]) > 1.0) r.back = top - m;
            if (m > r.more) r.more = m;
            if (i && fabs(g_truth[i][a - 1] - g_truth[i - 1][a - 1]) > 0.02 && i > r.ms) r.ms = i;                   /* > 0.2 °/s */
        }
    }
    r.moving = any_moving(); return r;
}
static void v_now(void) { double p[7]; for (int a = 1; a <= 6; a++) p[a] = q_true(a); uint32_t t0 = g_us; sim_run(4); for (int a = 1; a <= 6; a++) g_v0[a] = (q_true(a) - p[a]) / (g_us - t0) * 1e4; }
static void s_soft_stop(uint16_t dt, uint32_t depth, uint16_t acc, int32_t amp, uint32_t n, uint8_t smooth, int trials)
{
    g_trap = 1; Brk w = { 0 }; double vm = 0; uint16_t ac[6]; for (int j = 0; j < 6; j++) ac[j] = acc;
    { int32_t q[7] = { 0 }; uint32_t T; CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 100, 0, &T), RB_OK); sim_run(T + 300); }
    int hard = 0;
    for (int k = 0; k < trials; k++) {
        for (int j = 0; j < 7; j++) g_base[j] = Robot_JointCdeg((uint8_t)j);
        CHECK_EQ(Robot_StreamSetup(kV, ac), RB_OK); sim_run(4); CHECK_EQ(Traj_Begin(dt, 2), RB_OK); if (smooth) CHECK_EQ(Traj_SetShape(smooth, 100), RB_OK);
        uint32_t i = 0, stop = 60 + rnd_n(n * dt * 8 / 10), t0 = g_us / 1000u;
        while (g_us / 1000u - t0 < stop) {
            TrajStatus st; Traj_GetStatus(&st);
            while (i < n && st.fill < depth) {
                uint8_t b[TRAJ_PT_WIRE_BYTES] = { 0 }; double s = sin(3.14159265 * i / (n - 1)); s *= s;
                for (int j = 0; j < 7; j++) { int32_t q = g_base[j] + (int32_t)lround(amp * s * (1.0 - 0.13 * j) * (j >= 3 ? -1 : 1)); memcpy(b + 4 * j, &q, 4); }
                CHECK_EQ(Traj_Push(i++, b, 1), RB_OK); Traj_GetStatus(&st);
            }
            sim_run(1 + rnd_n(3));
        }
        v_now(); for (uint32_t us = rnd_n(20); us; us--) sim_run(0);
        unsigned fe = 0; for (int a = 1; a <= 6; a++) if (fabs(g_v0[a]) > vm) vm = fabs(g_v0[a]);
        ZdtStopStats s0, s1; Zdt_GetStopStats(&s0);
        CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK(!Traj_Active());
        if (!Robot_Stopping()) {      /* đường dự phòng đã thiết kế: hàng đợi CAN đầy đúng lúc STOP -> FE ngay (đo: ~0.2 % số lần, có từ v0.34) */
            CHECK(++hard <= 1); sim_run(700); for (int a = 1; a <= 6; a++) CHECK(!D[a].moving);
            int32_t qh[7]; uint32_t Th; for (int j = 0; j < 7; j++) qh[j] = g_base[j]; CHECK_EQ(Robot_MoveJointsSync(0x7F, qh, 100, 0, &Th), RB_OK); sim_run(Th + 200);
            continue;
        }
        unsigned c0 = fc_total();
        CHECK_EQ(traj_open(), RB_ERR_BUSY); CHECK_EQ(status().block, MG_R_STOPPING); CHECK_EQ(Robot_ServoMove(SERVO_ID_J7, 1500, 500), RB_ERR_BUSY);
        Zdt_GetStopStats(&s1); CHECK_EQ(s1.n, s0.n);                          /* chưa có FE nào */
        Brk r = brake_watch(700, 1); (void)fe;
        Zdt_GetStopStats(&s1); CHECK_EQ(s1.n, s0.n + 1); CHECK(!Robot_Stopping()); CHECK(!r.moving);
        CHECK(fc_total() - c0 <= 6);                                          /* chỉ lô đang gửi dở */
        if (r.acc > w.acc) w.acc = r.acc; if (r.ms > w.ms) w.ms = r.ms; if (r.more > w.more) w.more = r.more; if (r.back > w.back) w.back = r.back;
        double p[7]; for (int a = 1; a <= 6; a++) p[a] = q_true(a); sim_run(400); for (int a = 1; a <= 6; a++) CHECK(q_true(a) == p[a]);
        CHECK_EQ(Motion_HomedMask(), 0x3F); CHECK_EQ(status().block, 0);
        int32_t q[7]; uint32_t T; for (int j = 0; j < 7; j++) q[j] = g_base[j]; CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 100, 0, &T), RB_OK); sim_run(T + 200);
    }
    printf("  STOP êm dt %u ms, đệm %u, F1 %u °/s², tới %.0f °/s: hãm lớn nhất %.0f °/s², đứng sau %.0f ms, đi thêm %.2f°, quay đầu %.3f°\n", dt, depth, acc, vm, w.acc, w.ms, w.more, w.back);
    CHECK(w.acc <= (smooth ? 170 : 300)); CHECK(w.ms <= 480); CHECK(w.back <= (smooth ? 0.05 : 0.15));       /* không làm mượt: tốc độ ước lượng thô hơn; bridge không dùng */
    g_trap = 0;
}
/* STOP giữa lệnh MOVE (jog, GUI), lúc hụt điểm, lúc hàng đợi CAN đầy, và các sự cố xảy ra TRONG lúc đang hãm */
static void s_soft_other(void)
{
    g_trap = 1; Brk w = { 0 }; int soft = 0, n = 0; int32_t q[7]; uint32_t T;
    for (int k = 0; k < 60; k++) {
        for (int j = 0; j < 7; j++) q[j] = (k & 1) ? 0 : 1500 + 100 * j;
        uint16_t v[7] = { 0 }, ac[6] = { 0 }; if (k % 4 >= 2) { CHECK_EQ(Robot_MoveJoints(0x7F, q, v, ac), RB_OK); T = 900; } else CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 40 + (uint8_t)rnd_n(61), 0, &T), RB_OK);
        sim_run(20 + rnd_n(T)); v_now(); CHECK_EQ(Robot_Stop(0x7F), RB_OK); n++; soft += Robot_Stopping();
        Brk r = brake_watch(700, 1); CHECK(!r.moving); CHECK(!Robot_Stopping());
        if (r.acc > w.acc) w.acc = r.acc; if (r.ms > w.ms) w.ms = r.ms; if (r.more > w.more) w.more = r.more; if (r.back > w.back) w.back = r.back;
    }
    printf("  STOP giữa lệnh MOVE: %d/%d lần hãm êm, hãm lớn nhất %.0f °/s², đứng sau %.0f ms, đi thêm %.2f°, quay đầu %.3f°\n", soft, n, w.acc, w.ms, w.more, w.back);
    CHECK(soft >= n * 3 / 4); CHECK(w.acc <= 190); CHECK(w.ms <= 520); CHECK(w.back <= 0.05);
    /* hai lệnh MOVE nối nhau khi đang chạy: không biết chắc tốc độ -> FE như cũ */
    for (int j = 0; j < 7; j++) q[j] = 2000; CHECK_EQ(Robot_MoveJointsSync(0x3F, q, 100, 0, &T), RB_OK); sim_run(200);
    for (int j = 0; j < 7; j++) q[j] = 2500; CHECK_EQ(Robot_MoveJointsSync(0x3F, q, 100, 0, &T), RB_OK); sim_run(200);
    CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK(!Robot_Stopping()); sim_run(30); CHECK(!any_moving());
    /* hụt điểm: driver đang tự hãm về đích cuối, STOP không được đẩy nó đi thêm */
    for (int gap = 30; gap <= 230; gap += 40) {
        CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 700);
        TrajTrim tt; CHECK_EQ(Traj_Trim(0, 0, &tt), RB_OK); sim_run((uint32_t)gap); v_now(); CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK(!Traj_Active());
        Brk r = brake_watch(700, 1); CHECK(!r.moving); CHECK(r.back <= 0.05); CHECK(r.more <= 3.5); if (gap > 60) CHECK(r.acc <= 130);
    }
    /* hàng đợi CAN đầy: không chờ được thì FE ngay, và không lệnh hãm dở dang nào còn sót lại */
    CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 700);
    { static const uint8_t rd[] = { 0x36 }; while (uxQueueMessagesWaiting(s_txq) < CAN_TXQ_LEN - 3) CHECK(Zdt_SendRaw(1, rd, 1, 0)); }
    CHECK_EQ(Robot_Stop(0xFF), RB_OK); sim_run(700); CHECK(!any_moving()); CHECK(!Traj_Active()); CHECK(!Robot_Stopping());
    /* driver mất nguồn trong lúc hãm: dừng tức thì, không chờ */
    for (int k = 0; k < 2; k++) {
        CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 900); CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK(Robot_Stopping()); sim_run(10);
        if (k == 0) { CHECK_EQ(Robot_StopNow(0xFF), RB_OK); CHECK(!Robot_Stopping()); sim_run(10); CHECK(!any_moving()); sim_run(100); }
        else { drv_power_cut(2, 60); sim_run(700); CHECK(!any_moving()); CHECK(!Robot_Stopping()); CHECK_EQ(Motion_HomedMask(), 0x3D); }
    }
    g_trap = 0; for (int a = 1; a <= 6; a++) { D[a].vel1 = 0; D[a].acc = 0; }
    scatter(); CHECK(home_ok());
    /* homing gọi trong lúc hãm: chuỗi nhận quyền, tự dừng hẳn mọi motor trước */
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1500, 200, 900); CHECK_EQ(Robot_Stop(0xFF), RB_OK); sim_run(20); CHECK_EQ((int)HomeSeq_Request(), RB_OK);
    sim_run(60); CHECK(!Robot_Stopping()); home_wait(); sim_run(1200); CHECK_EQ(Motion_HomedMask(), 0x3F);
}
/* v0.35: một nút vừa START vừa E-STOP */
static void btn(int on) { g_btn = on; sim_run(on ? START_HOLD_MS + 60 : ESTOP_OPEN_MS + 25); }
static void locked(void)                                    /* nút đang nhả: mọi đường ra lệnh đều bị từ chối */
{
    static const uint8_t fd[] = { 0xFD, 0, 0, 50, 0, 50, 0, 50, 0, 0, 1, 0, 1, 0 };
    int32_t q[7]; uint32_t T; uint16_t v[7] = { 0 }, ac[6] = { 0 }; for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j);
    unsigned g = g_sv_moves[1], h = 0, h1 = 0; for (int a = 1; a <= 6; a++) h += D[a].n9a + D[a].nfd + D[a].nfc;
    CHECK(HomeSeq_EStop()); CHECK_EQ(status().block, MG_R_ESTOP);
    CHECK_EQ(traj_open(), RB_ERR_ESTOP); CHECK_EQ(Robot_MoveJoints(1, q, v, ac), RB_ERR_ESTOP); CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 50, 0, &T), RB_ERR_ESTOP);
    CHECK_EQ((int)HomeSeq_Request(), RB_ERR_ESTOP); CHECK_EQ((int)HomeSeq_RequestPark(), RB_ERR_ESTOP); CHECK_EQ(Robot_Home(1, 3), RB_ERR_ESTOP);
    CHECK_EQ(Robot_ZdtRaw(3, fd, sizeof fd), RB_ERR_ESTOP); CHECK_EQ(Robot_ServoMove(SERVO_ID_J7, 1500, 500), RB_ERR_ESTOP);
    CHECK_EQ(Robot_ServoMove(SERVO_ID_GRIPPER, 2000, 400), RB_ERR_ESTOP); CHECK_EQ(Robot_Gripper(1, 0), RB_ERR_ESTOP);
    CHECK_EQ(Robot_Enable(0x3F, true), RB_OK); CHECK_EQ(Robot_Stop(0xFF), RB_OK);
    sim_run(900); CHECK(!any_moving()); CHECK(!HomeSeq_IsRunning()); CHECK_EQ(g_sv_moves[1], g);
    for (int a = 1; a <= 6; a++) h1 += D[a].n9a + D[a].nfd + D[a].nfc; CHECK_EQ(h1, h);
}
/* v0.35.1: cấp nguồn với nút NHẢ: jog về tư thế chờ, dừng jog bằng cách nhấn, rồi START */
static void s_wait_pose(void)
{
    static const uint8_t raw[] = { 0xFD, 0, 0, 50, 0, 50, 2, 0, 0, 0, 0x4E, 0x20, 2, 0 };     /* homing_tool: motor +200°, tương đối */
    int32_t q[7]; uint32_t T; double p;
    sim_run(4000); CHECK(!any_moving()); CHECK(HomeSeq_Unarmed()); CHECK(!HomeSeq_EStop()); CHECK_EQ(status().block, MG_R_NOT_HOMED);
    CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED); CHECK_EQ((int)HomeSeq_Request(), RB_ERR_ESTOP); CHECK_EQ((int)HomeSeq_RequestPark(), RB_ERR_ESTOP);
    /* jog bằng MOVE_SYNC (GUI) và lệnh thô (homing_tool), chậm; gripper, J7 */
    for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j);
    p = D[2].phys; q[1] += 400; memset(vmax_seen, 0, sizeof vmax_seen);
    CHECK_EQ(Robot_MoveJointsSync(0x02, q, 100, 0, &T), RB_OK); run_ms(T + 300); CHECK(fabs(D[2].phys - p - 400.0 * 50) < 20); CHECK(vmax_seen[2] <= 6.1);
    p = D[4].phys; CHECK_EQ(Robot_ZdtRaw(4, raw, sizeof raw), RB_OK); sim_run(4000); CHECK(fabs(D[4].phys - p) > 19000);
    CHECK_EQ(Robot_ServoMove(SERVO_ID_J7, 1500, 500), RB_OK); CHECK_EQ(Robot_ServoMove(SERVO_ID_GRIPPER, 1800, 400), RB_OK); sim_run(600);
    /* nhấn lúc đang jog (cả hai kiểu): dừng nhanh, KHÔNG homing; chạm rồi nhả: dừng, quay lại chờ, jog tiếp được */
    for (int k = 0; k < 4; k++) {
        for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j);
        q[1] += (k & 1) ? -1500 : 1500; q[3] = Robot_JointCdeg(3);
        if (k < 2) CHECK_EQ(Robot_MoveJointsSync(0x02, q, 100, 0, &T), RB_OK); else CHECK_EQ(Robot_ZdtRaw(4, raw, sizeof raw), RB_OK);
        sim_run(k < 2 ? 900 : 300); CHECK(any_moving());
        g_btn = 1; sim_run(60); CHECK(HomeSeq_EStop()); sim_run(640); CHECK(!any_moving()); CHECK_EQ(Robot_MoveJointsSync(0x02, q, 50, 0, &T), RB_ERR_ESTOP);
        if (k != 3) { g_btn = 0; sim_run(60); CHECK(!HomeSeq_EStop()); CHECK(HomeSeq_Unarmed()); sim_run(1500); CHECK(!any_moving()); }
    }
    sim_run(3500); CHECK(!HomeSeq_Unarmed()); CHECK(!HomeSeq_EStop()); CHECK(!HomeSeq_IsRunning()); CHECK(!any_moving());     /* giữ luôn: mở khoá thôi */
    for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j); q[1] += 300;                                               /* nút đang nhấn: vẫn jog được */
    CHECK_EQ(Robot_MoveJointsSync(0x02, q, 100, 0, &T), RB_OK); sim_run(T + 300);
    btn(0); locked(); btn(1); CHECK(HomeSeq_IsRunning()); home_wait(); sim_run(1200); CHECK_EQ(Motion_HomedMask(), 0x3F);
    CHECK_EQ(traj_open(), RB_OK); traj_feed(800, 60, 0); CHECK_EQ(traj_state(), TRAJ_DONE);
    btn(0); locked(); btn(1); CHECK_EQ(status().block, 0);
    printf("  cấp nguồn với nút nhả: jog được, nhấn lúc đang jog là dừng, nhấn lúc đứng yên là homing\n");
}
static void s_estop(void)
{
    /* đứng yên, đã homing: nhả = khoá; nhấn = mở khoá, KHÔNG homing lại */
    CHECK_EQ(Motion_HomedMask(), 0x3F); btn(0); locked(); btn(1); CHECK(!HomeSeq_EStop()); sim_run(3000); CHECK(!HomeSeq_IsRunning());
    CHECK_EQ(Motion_HomedMask(), 0x3F); CHECK_EQ(status().block, 0);
    /* giữa quỹ đạo, ở pha bất kỳ: hãm êm, giữ homing, chạy lại được sau khi nhấn */
    uint32_t worst = 0; g_trap = 1; double acc = 0;
    for (int k = 0; k < 12; k++) {
        CHECK_EQ(traj_open(), RB_OK); CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(1500, 200, 500 + rnd_n(2500));
        g_btn = 0; uint32_t t0 = g_us; while (Traj_Active() && g_us - t0 < 200000u) sim_run(1);
        if (g_us - t0 > worst) worst = g_us - t0;
        CHECK(!Traj_Active()); CHECK_EQ(traj_state(), TRAJ_ABORTED); v_now(); Brk r = brake_watch(700, 0); CHECK(!r.moving); if (r.acc > acc) acc = r.acc;
        CHECK_EQ(status().sr, MG_R_ESTOP); if (k == 0) locked();
        btn(1); sim_run(2500); CHECK(!HomeSeq_IsRunning()); CHECK_EQ(Motion_HomedMask(), 0x3F);
        int32_t q[7] = { 0 }; uint32_t T; CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 100, 0, &T), RB_OK); sim_run(T + 200);
    }
    CHECK(worst <= 60000u); CHECK(acc <= 190); g_trap = 0; for (int a = 1; a <= 6; a++) { D[a].vel1 = 0; D[a].acc = 0; }
    /* giữa lệnh MOVE */
    { int32_t q[7]; uint32_t T; for (int j = 0; j < 7; j++) q[j] = 1500; CHECK_EQ(Robot_MoveJointsSync(0x7F, q, 50, 0, &T), RB_OK); sim_run(300); btn(0); sim_run(700); CHECK(!any_moving()); locked(); btn(1); }
    /* giữa homing, ở pha bất kỳ: dừng ngay; lần nhấn đầu chỉ mở khoá, nhả rồi nhấn lại mới homing */
    for (int k = 0; k < 8; k++) {
        scatter(); CHECK_EQ((int)HomeSeq_Request(), RB_OK); sim_run(k ? 2500 + rnd_n(25000) : 100);
        btn(0); sim_run(60); CHECK(!any_moving()); CHECK(!HomeSeq_IsRunning()); Motion_ClearHomed(0x04); locked();
        btn(1); sim_run(3000); CHECK(!HomeSeq_IsRunning()); CHECK(!any_moving()); CHECK_EQ(traj_open(), RB_ERR_NOT_HOMED);
    }
    btn(0); locked(); btn(1); CHECK(HomeSeq_IsRunning()); home_wait(); sim_run(1200); CHECK_EQ(Motion_HomedMask(), 0x3F);
    /* giữa lúc về 0 */
    { int32_t q[7]; uint32_t T; for (int j = 0; j < 7; j++) q[j] = 2000; Robot_MoveJointsSync(0x7F, q, 100, 0, &T); sim_run(T + 300); }
    CHECK_EQ((int)HomeSeq_RequestPark(), RB_OK); sim_run(900); btn(0); sim_run(60); CHECK(!any_moving()); CHECK(!HomeSeq_IsRunning()); btn(1); sim_run(2500); CHECK(!any_moving());
    /* nhiễu / dội tiếp điểm ngắn hơn ngưỡng: không dừng */
    CHECK_EQ(traj_open(), RB_OK); g_sent = 0; traj_feed(1000, 300, 500);
    for (int k = 0; k < 40; k++) { g_btn = 0; sim_run(1 + rnd_n(15)); g_btn = 1; sim_run(12 + rnd_n(20)); traj_feed2(1000, 300, 15, true); }
    CHECK(!HomeSeq_EStop()); traj_feed2(1000, 300, 0, true); CHECK_EQ(traj_state(), TRAJ_DONE);
    /* chạm nhầm lúc đang khoá: nhấn chưa đủ 1 s thì chưa mở */
    btn(0); sim_run(700); g_btn = 1; sim_run(START_HOLD_MS - 100); CHECK(HomeSeq_EStop()); g_btn = 0; sim_run(100); CHECK(HomeSeq_EStop()); btn(1); CHECK(!HomeSeq_EStop());
    printf("  E-STOP: từ lúc nhả nút tới lúc huỷ quỹ đạo lâu nhất %u ms, hãm lớn nhất %.0f °/s²\n", worst / 1000u, acc);
}
static void s_recorder(void)
{
    Mon_RecClear(); CHECK_EQ(rinfo().st, REC_ST_RUN); CHECK_EQ(Mon_RecRead(0, 2, (uint8_t *)g_rec, &(uint8_t){ 0 }), 0);       /* đang ghi: không cho đọc */
    CHECK_EQ(Robot_Stop(0xFF), RB_OK); CHECK_EQ(rinfo().st, REC_ST_RUN);        /* STOP lúc đứng yên: không đóng băng */

    /* STOP giữa quỹ đạo -> đóng băng sau 1 s; dữ liệu khớp với thật; quỹ đạo mới tự ghi lại */
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1500, 400, 4600); uint32_t ts = g_us / 1000u; Robot_Stop(0xFF);
    CHECK_EQ(rinfo().st, REC_ST_POST); CHECK_EQ(rinfo().why, REC_STOP); CHECK(!Mon_FaultPending()); sim_run(1100);
    Inf i = rinfo(); CHECK_EQ(i.st, REC_ST_FROZEN); CHECK_EQ(i.t, ts); CHECK_EQ(i.len, sizeof(RecItem)); CHECK_EQ(i.n, MON_REC_LEN);
    CHECK_EQ(rec_dump(), MON_REC_LEN);
    uint32_t span = g_rec[MON_REC_LEN - 1].t_ms - g_rec[0].t_ms; CHECK(span >= 5000 && span <= 5400);
    CHECK(g_rec[MON_REC_LEN - 1].t_ms >= ts + 960 && g_rec[MON_REC_LEN - 1].t_ms <= ts + 1010);
    unsigned run = 0;
    for (int k = 0; k < (int)MON_REC_LEN; k++) {
        const RecItem *q = &g_rec[k]; bool in = (q->state >> 4) == TRAJ_RUN && q->q_cmd[0] != REC_NO_CMD;
        if (q->t_ms > ts + 5) { CHECK_EQ(q->q_cmd[0], REC_NO_CMD); CHECK_EQ(q->cmd_age, 255); }
        if (!in) continue;
        run++; CHECK(q->cmd_age <= 21); CHECK_EQ(q->state & 15, MG_S_RUN);
        for (int j = 0; j < 6; j++) { CHECK(q->age[j] <= 45); CHECK(abs(q->q_cmd[j] - q->q_meas[j]) <= 150); }
        CHECK_EQ(q->age[6], 40); CHECK_EQ(q->stall, 0); CHECK_EQ(q->grip, 180);
    }
    CHECK(run > 120);
    Rep r = report(); CHECK_EQ(r.end, TRAJ_ABORTED);
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 100, 600); CHECK_EQ(rinfo().st, REC_ST_RUN);

    /* driver báo kẹt giữa quỹ đạo: ghi lại nhưng KHÔNG dừng (v0.30 chỉ quan sát) */
    D[3].mf |= ZDT_MF_STALL; traj_feed2(1000, 100, 0, true); CHECK_EQ(traj_state(), TRAJ_DONE); D[3].mf &= (uint8_t)~ZDT_MF_STALL;
    i = rinfo(); CHECK_EQ(i.why, REC_STALL); CHECK_EQ(i.jn, 4); CHECK(Mon_FaultPending()); sim_run(1500); CHECK_EQ(rinfo().st, REC_ST_FROZEN);
    CHECK_EQ(report().fl, 1 | 4); CHECK_EQ(Motion_HomedMask(), 0x3F);
    /* sự cố chưa đọc: giữ qua quỹ đạo mới, STOP và sự cố sau */
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 200, 900); drv_cable_cut(2, 900); traj_feed2(1000, 200, 0, true); CHECK_EQ(traj_state(), TRAJ_DONE);
    CHECK_EQ(rinfo().why, REC_STALL); CHECK_EQ(rinfo().miss, 1); CHECK_EQ(rinfo().gen, i.gen); D[2].cable = 0; sim_run(1000);
    CHECK_EQ(report().fl & 8, 8); CHECK_EQ(report().j[1].gap, 255);
    Mon_RecClear(); CHECK(!Mon_FaultPending());
    /* mất CAN 900 ms (còn điện) là sự cố đầu: lý do IM LẶNG, đúng khớp */
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 200, 900); drv_cable_cut(2, 900); traj_feed2(1000, 200, 0, true); D[2].cable = 0;
    CHECK_EQ(rinfo().why, REC_SILENT); CHECK_EQ(rinfo().jn, 2); sim_run(1500); Mon_RecClear();
    /* sự cố ghi đè một lần STOP đang giữ */
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 200, 500); Robot_Stop(0xFF); sim_run(1200); CHECK_EQ(rinfo().why, REC_STOP);
    Mon_Trigger(REC_POWER_LOST, 1); CHECK_EQ(rinfo().why, REC_POWER_LOST); CHECK_EQ(rinfo().st, REC_ST_POST); sim_run(1100); CHECK_EQ(rinfo().st, REC_ST_FROZEN); Mon_RecClear();
    sim_run(2000); Mon_Trigger(REC_MANUAL, 0); CHECK_EQ(rinfo().st, REC_ST_FROZEN); { uint16_t n = rec_dump(); CHECK(n >= 96 && n <= 102); } Mon_RecClear();
    printf("  hộp đen: %u bản ghi, %u ms; kẹt / im lặng được ghi, robot không bị dừng\n", (unsigned)MON_REC_LEN, (unsigned)span);
}
/* STREAM_SETUP ở pha bất kỳ so với việc đọc vị trí định kỳ. v0.29: ~1 % số lần có va chạm cùng ID (J5 / J6 chờ bus quá lâu) */
static void s_setup_vs_poll(void)
{
    int c0 = g_collisions; uint32_t worst = 0;
    for (int k = 0; k < 700; k++) {
        sim_run(20 + rnd_n(30)); for (uint32_t us = rnd_n(1000); us; us--) sim_run(0);
        CHECK_EQ(Robot_StreamSetup(kV, kA), RB_OK); uint32_t t0 = g_us;
        while (uxQueueMessagesWaiting(s_txq)) sim_run(1);
        if (g_us - t0 > worst) worst = g_us - t0;
    }
    printf("  STREAM_SETUP 700 lần ở pha ngẫu nhiên: va chạm %d, gửi xong lâu nhất %u ms\n", g_collisions - c0, (unsigned)(worst / 1000u));
    CHECK_EQ(g_collisions, c0); CHECK(worst <= 12000u);
}
static void s_telemetry(void)
{
    uint8_t b[ROBOT_STATE_MAX + 1]; memset(b, 0xA5, sizeof b);
    for (int k = 0; k < 400; k++) {
        sim_run(1 + rnd_n(9)); CHECK_EQ(Robot_BuildState(b), 92); CHECK_EQ(b[92], 0xA5);
        for (int j = 0; j < 6; j++) CHECK_EQ(b[84 + j], g_us / 1000u - Zdt_State((uint8_t)(j + 1))->pos_tick);
        CHECK_EQ(b[90], 40); CHECK_EQ(b[91], 255);
    }
    CHECK_EQ(traj_open(), RB_OK); traj_feed(1000, 100, 600); Robot_BuildState(b); CHECK(b[91] <= 20); Robot_Stop(0x7F); sim_run(650);
}
#endif
/* PC gửi lệnh ngẫu nhiên, driver ngẫu nhiên mất nguồn: các bất biến phải giữ */
static void s_fuzz(int steps)
{
    unsigned done = 0;
    /* Va chạm CAN: 0 ở mọi tình huống. Tới v0.29, lệnh nhiều khung (F1, FD) có thể giữ bus đúng lúc J5 / J6 chờ trả lời (8 lần trong
     * 24 hạt x 150 lệnh); v0.30: higher_pending() trong zdt_can.c. */
    for (int k = 0; k < steps; k++) {
        int32_t q[7]; uint32_t T; static const uint8_t z[] = { 0x0A, 0x6D };
        sim_run(12);                                        /* PC cần > 10 ms để biết quỹ đạo đã xong (TRAJ_STATUS mỗi 20 ms) */
        for (int j = 0; j < 7; j++) q[j] = Robot_JointCdeg((uint8_t)j) + (int32_t)rnd_n(400) - 200;
        switch (Motion_HomedMask() != 0x3F && !rnd_n(3) ? 12u : rnd_n(13)) {
        case 0: case 1: case 2: case 3: if (traj_open() == RB_OK) { if (rnd_n(2)) CHECK_EQ(Traj_SetShape(4, 100), RB_OK); traj_feed(600, 100, rnd_n(3) ? 0 : 200 + rnd_n(1500)); if (traj_state() == TRAJ_DONE) done++; } break;
        case 4: case 5: HomeSeq_Request(); break;
        case 6: HomeSeq_RequestPark(); break;
        case 7: g_ev_state = 0; Robot_Stop(rnd_n(2) ? 0xFF : 0x3F); CHECK(!Traj_Active());
                sim_run(60); for (int i = 0; i < 60 && Robot_Stopping(); i++) sim_run(10);      /* v0.34: hãm êm, tối đa 0.6 s */
                sim_run(20); CHECK(!Robot_Stopping()); CHECK(!any_moving() || HomeSeq_IsRunning()); CHECK(!Traj_Active());
                CHECK(!HomeSeq_IsRunning() || g_ev_state == HS_DELAY || g_ev_state == HS_PARK_START);   /* công tắc vừa đổi SAU lệnh STOP */
                break;
        case 8: Robot_MoveJointsSync((uint8_t)rnd_n(128), q, 1 + (uint8_t)rnd_n(100), 0, &T); break;
        case 9: if (!rnd_n(3)) drv_power_cut(1 + (int)rnd_n(6), 50 + rnd_n(2500)); break;
        case 10: if (!rnd_n(3)) Robot_ZdtRaw((uint8_t)(1 + rnd_n(6)), z, 2); break;
        case 11: g_btn = !g_btn; break;
        case 12: if (Motion_HomedMask() != 0x3F) { if (!g_btn) btn(1); HomeSeq_Request(); } home_wait(); break;
        }
        sim_run(rnd_n(4) ? rnd_n(400) : rnd_n(6000));
    }
    btn(1); Robot_Stop(0xFF); sim_run(5000); Robot_Stop(0xFF); sim_run(100); scatter(); CHECK(home_ok());
    CHECK_EQ(traj_open(), RB_OK); traj_feed(500, 50, 0); CHECK_EQ(traj_state(), TRAJ_DONE);    /* robot vẫn dùng được */
    printf("  ngẫu nhiên %d lệnh: %u quỹ đạo chạy hết, vi phạm A %u, B %u, C %u, va chạm CAN %d\n", steps, done, g_viol_a, g_viol_b, g_viol_c, g_collisions);
    CHECK_EQ(g_collisions, 0);
}

#ifndef SIM_MCU
int main(int argc, char **argv)
{
    int seed = argc > 1 ? atoi(argv[1]) : 0;
    if (seed) g_rng = (uint32_t)seed * 2654435761u + 1u;
    sem_init(&g_back, 0, 0);
    for (int a = 1; a <= 6; a++) {
        g_sw[a] = 1000.0 * a; g_resp[a] = 1; D[a].dir = (a == 4 || a == 6) ? -1 : 1; D[a].of = 3; D[a].mf = 1; D[a].phys = D[a].org = g_sw[a] + 9000;
    }
    if (argc > 2 && !strcmp(argv[2], "cho")) { g_btn = 0; g_btn0 = 1; }        /* nút nhả từ lúc cấp nguồn */
    Robot_Init(); Zdt_Init(); HomeSeq_Init(); Traj_Init();
    for (int i = 0; i < 2; i++) { CHECK(g_t[i].fn != NULL); sem_init(&g_t[i].go, 0, 0); pthread_create(&g_t[i].th, NULL, thread_main, (void *)(intptr_t)i); }
    g_us = 1000; g_next_poll = 2000; g_traj_from = g_traj_to = 0; g_ended = 1; g_ack_fc = 0;
    if (g_btn0) {
        if (seed & 1) s_wait_pose();
        else { sim_run(3000); scatter(); g_btn = 1; for (int i = 0; i < START_HOLD_MS + 60; i++) { sim_run(1); CHECK(!HomeSeq_EStop()); } CHECK(HomeSeq_IsRunning()); home_wait(); sim_run(1200); CHECK_EQ(Motion_HomedMask(), 0x3F); }      /* quy trình thường ngày */
        int rc = test_done("test_motion_sim (nút nhả lúc cấp nguồn)"); fflush(NULL); _Exit(rc);
    }
    if (!seed) {
        s_boot(); s_jog_unhomed(); s_homing(); s_traj_normal(); s_during_traj();
        s_home_during_traj(); s_stop_vs_homing();
        s_power_loss(3, 300); s_power_loss(1, 60); s_power_loss(6, 1800); s_cable(); s_no_mark(1); s_no_mark(2); s_coord_commands();
#ifndef OLD_FW
        s_track(20, 1500, 150); s_track(10, 2000, 200); s_track(40, 1500, 90); s_underrun(10, 2, 0, 0, 1000); s_underrun(10, 2, 40, 60, 1000); s_underrun(20, 5, 100, 400, 1000); s_underrun(20, 5, 60, 200, 500);
        s_shape(20, 1500, 200, 0, 1000); s_shape(10, 1500, 400, 0, 1000); s_shape(20, 1500, 200, 0, 500); s_shape(20, 1500, 200, 45, 1000); s_shape_stop(); s_soft_stop(20, 58, 60, 2500, 200, 4, 25); s_soft_stop(20, 58, 180, 2500, 150, 4, 25); s_soft_stop(10, 8, 120, 2500, 300, 4, 25); s_soft_stop(20, 58, 120, 2500, 150, 0, 25); s_soft_other(); s_estop(); s_j7_online(7); s_j7_online(3);
        s_recorder(); s_telemetry(); s_setup_vs_poll();
#endif
    } else { sim_run(3000); scatter(); CHECK(home_ok()); }
    s_fuzz(argc > 2 ? atoi(argv[2]) : 60);
    CHECK_EQ(g_viol_a, 0); CHECK_EQ(g_viol_b, 0); CHECK_EQ(g_viol_c, 0);
    int rc = test_done("test_motion_sim");
    fflush(NULL); _Exit(rc);
}
#endif /* SIM_MCU */
