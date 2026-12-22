/* v0.27: chạy NGUYÊN home_seq.c + zdt_can.c với bus CAN mô phỏng và 6 driver có motor, ở cả ba chế độ Response
 * (Receive: không 9F; Reached: không xác nhận lệnh chuyển động; Both), kèm các kiểu hỏng. home_seq.c chạy trong một luồng
 * riêng nhưng chỉ một luồng chạy tại một thời điểm (chuyển tay bằng semaphore), nên kết quả lặp lại được.
 * GIẢ ĐỊNH của mô hình driver (theo manual 4.1.2, 5.4.4 và mô phỏng sẵn có trong sim_link.py; CHƯA đo trên robot):
 *  Org_SF = 1 trong lúc home; home xong thì đặt toạ độ = 0; Receive giữ 02 / 12 / E2 và bỏ 9F. */
#define _GNU_SOURCE
#define SIM_EMBED
#include <pthread.h>
#include <semaphore.h>
#include "test_can_bus_sim.c"
#include "../App/Inc/home_seq.h"
#include "../App/Inc/pc_link.h"
#include "../App/Inc/robot.h"

/* như bảng trong robot.c (gear, bù lệch) */
const JointCfg g_joint_cfg[NUM_STEPPERS] = {
    { 1, 50, 1, -9000, 9000, 400, 60, 3000, 0, 3, -15000, 60 }, { 2, 50, 1, -2000, 11500, 400, 60, 3000, 0, 3, 33000, 60 },
    { 3, 50, 1, -4000, 12000, 500, 90, 3000, 0, 3, 28000, 60 }, { 4, 30, 1, -12000, 6500, 600, 120, 3000, 0, 3, -23850, 45 },
    { 5, 15, 1, -12000, 12000, 900, 180, 3000, 0, 3, 8925, 30 }, { 6, 15, 1, -18000, 6500, 900, 180, 3000, 0, 3, -8775, 30 } };
const ServoJointCfg g_j7_cfg = { 0, 1, 1500, -12500, 12500, 900 };

/* ---------------- luồng home ---------------- */
static void (*g_home_fn)(void *);
static pthread_t g_th; static sem_t g_go, g_back;
static __thread bool t_home;
static uint32_t g_home_wake;
static bool sim_other_task(void) { return t_home; }
static uint32_t sim_other_sleep(TickType_t ticks)
{ g_home_wake = (g_us / 1000u + (ticks ? ticks : 1u)) * 1000u; sem_post(&g_back); sem_wait(&g_go); return 0; }
void vTaskDelay(TickType_t t) { (void)sim_other_sleep(t); }
static void *home_thread(void *a) { t_home = true; sem_wait(&g_go); g_home_fn(a); return NULL; }
static void sim_task_created(void (*f)(void *), const char *n) { if (!strcmp(n, "home")) g_home_fn = f; }

/* ---------------- driver + motor ---------------- */
typedef struct {
    double phys, vel, tgt, v;       /* góc trục THẬT (0.01°, chiều lệnh), tốc độ, đích, tốc độ đặt (0.01°/s) */
    double org;                     /* gốc toạ độ của driver */
    int moving, homing, dir;        /* dir = +1 / -1: menu Dir */
    uint8_t of, mf; uint32_t t_start, dead_until;
    uint8_t rx[24]; int rn;
} Drv;
static Drv D[7];
static double g_sw[7];              /* vị trí công tắc home (thật) */
static int g_resp[7];               /* 1 Receive, 2 Reached, 3 Both */
enum { F_NONE, F_FD_REJECT, F_HOME_FAIL, F_REBOOT, F_NO_SF, F_IGNORE_9A, F_FAIL_NO_CF };
static int g_fault, g_fault_ax;
static double g_zero_phys[7]; static int g_zero_moving, g_zeroed;
static int ack(int a) { return g_resp[a] == 1 || g_resp[a] == 3; }
static int note(int a) { return g_resp[a] >= 2; }
static void rep3(int a, uint8_t c, uint8_t s) { const uint8_t r[] = { c, s, 0x6B }; drv_push(a, r, 3); }
static void cmd_done(int a)
{
    Drv *d = &D[a]; const uint8_t *b = d->rx;
    int bad = (g_fault_ax == a) ? g_fault : F_NONE;
    switch (b[0]) {
    case 0x36: {
        double p = (d->phys - d->org) * d->dir; uint32_t v = (uint32_t)(p < 0 ? -p + .5 : p + .5);
        const uint8_t r[] = { 0x36, p < 0, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0x6B };
        drv_push(a, r, 7); break; }
    case 0x3C: { const uint8_t r[] = { 0x3C, d->of, d->mf, 0x6B }; drv_push(a, r, 4); break; }
    case 0x1A: { const uint8_t r[] = { 0x1A, (uint8_t)(0x05 | (d->dir < 0 ? 0x10 : 0)), 0x6B }; drv_push(a, r, 3); break; }
    case 0x42: {        /* ví dụ trong manual 5.8.4, chỉ thay byte Response */
        uint8_t m[36] = { 0x42, 0x25, 0x18, 0, 1, 1, 2, 2, 0, 0x10, 1, 0, 0, 0x04, 0xB0, 0x0B, 0x80, 0x0B, 0xB8, 0x03, 0xE8,
                          5, 7, 0, (uint8_t)g_resp[a], 0, 1, 0, 8, 0x08, 0x98, 0x07, 0xD0, 0, 8, 0x6B };
        uint32_t t0 = 300u + rnd_n(500u);
        for (int k = 0, p = 1; p < 36; k++) {
            uint8_t f[8] = { 0x42 }; int n = 36 - p > 7 ? 7 : 36 - p; memcpy(f + 1, m + p, (size_t)n); p += n;
            drv_push_at(a, f, (uint8_t)(n + 1), t0 + (uint32_t)k * 400u);
            g_drv[a][g_drv_n[a] - 1].id |= (uint32_t)k;
        }
        break; }
    case 0xF3: d->mf |= 1; if (ack(a)) rep3(a, 0xF3, 2); break;
    case 0x9A:
        if (bad == F_IGNORE_9A) { if (ack(a)) rep3(a, 0x9A, 2); break; }
        if (d->phys == g_sw[a]) { if (ack(a)) rep3(a, 0x9A, 0x12); break; }
        d->homing = 1; d->moving = 1; d->tgt = g_sw[a]; d->v = 30000.0; d->mf &= (uint8_t)~2;
        d->of = (bad == F_NO_SF) ? 3 : 7; d->t_start = g_us + 5000u;
        if (ack(a)) rep3(a, 0x9A, 2);
        break;
    case 0xFD: {
        if (bad == F_FD_REJECT) { if (ack(a)) rep3(a, 0xFD, 0xE2); break; }
        double p = (double)(((uint32_t)b[8] << 24) | ((uint32_t)b[9] << 16) | ((uint32_t)b[10] << 8) | b[11]); if (b[1]) p = -p;
        d->tgt = b[12] == 1 ? d->org + p : d->phys + p; d->v = ((b[6] << 8) | b[7]) * 60.0;
        d->moving = 1; d->homing = 0; d->mf &= (uint8_t)~2; d->t_start = g_us + 3000u;
        if (ack(a)) rep3(a, 0xFD, 2);
        break; }
    case 0x0A:
        g_zeroed |= 1 << a; if (d->moving) g_zero_moving++;
        d->org = d->phys; g_zero_phys[a] = d->phys; rep3(a, 0x0A, 2); break;
    case 0x9C: d->homing = 0; d->moving = 0; d->of = 3; if (ack(a)) rep3(a, 0x9C, 2); break;
    case 0xFE: d->moving = 0; if (ack(a)) rep3(a, 0xFE, 2); break;
    case 0x11: rep3(a, 0x11, 2); break;
    default: break;
    }
}
static void drv_rx(const Fr *f)
{
    int a = (int)(f->id >> 8), k = (int)(f->id & 0xFF);
    if (a > 6) return;
    if (a == 0) { if (f->d[0] == 0xFE) for (int i = 1; i <= 6; i++) { D[i].moving = 0; if (ack(i)) rep3(i, 0xFE, 2); } return; }
    Drv *d = &D[a];
    if (g_us < d->dead_until) return;
    if (k == 0) { d->rx[0] = f->d[0]; d->rn = 1; }
    for (int i = 1; i < f->n && d->rn < 24; i++) d->rx[d->rn++] = f->d[i];
    if (f->n < 8 || d->rn == 15) cmd_done(a);                /* FD = 15 byte: gói cuối 7+7 -> DLC 8 */
}
static void sim_step(void)
{
    if (g_us % 100u == 0)
        for (int a = 1; a <= 6; a++) {
            Drv *d = &D[a];
            int bad = (g_fault_ax == a) ? g_fault : F_NONE;
            if (!d->moving || g_us < d->t_start || g_us < d->dead_until) continue;
            double e = d->tgt - d->phys, s = d->v * 1e-4, vmax = (e < 0 ? -e : e) * 0.004 + 0.05;   /* hãm dần về đích */
            if (s > vmax) s = vmax;
            if (d->homing && (bad == F_HOME_FAIL || bad == F_REBOOT || bad == F_FAIL_NO_CF) && g_us > d->t_start + 400000u) {
                d->homing = d->moving = 0;
                if (bad == F_HOME_FAIL) d->of = 0x0B;
                else if (bad == F_FAIL_NO_CF) { d->of = 3; d->mf = 0x08; }     /* bảo vệ kẹt: mất lực */
                else { d->of = 3; d->mf = 1; d->org = d->phys; d->dead_until = g_us + 700000u; g_drv_n[a] = 0; }
                continue;
            }
            if (e > s) d->phys += s; else if (e < -s) d->phys -= s;
            else {
                d->phys = d->tgt; d->moving = 0; d->mf |= 2;
                if (d->homing) { d->homing = 0; d->of = 3; d->org = d->phys; if (note(a)) rep3(a, 0x9A, 0x9F); }
                else if (note(a)) rep3(a, 0xFD, 0x9F);
            }
        }
    if (g_home_fn && g_us % 1000u == 0 && g_us >= g_home_wake) { sem_post(&g_go); sem_wait(&g_back); }
}

/* ---------------- phần còn lại của firmware ---------------- */
static int g_ev_state, g_ev_joint, g_ev_err, g_done_joints; static uint32_t g_ev_us;
bool PcLink_Post(uint8_t cmd, uint8_t seq, const uint8_t *p, uint8_t n)
{
    (void)seq; (void)n;
    if (cmd == PC_EVT_HOME_SEQ) { g_ev_state = p[0]; g_ev_us = g_us; if (p[0] == HS_JOINT_DONE) g_done_joints++;
                                  if (p[0] == HS_FAILED) { g_ev_joint = p[1]; g_ev_err = p[2]; } }
    return true;
}
static int g_soft_done; static void on_done(uint8_t a, uint8_t c) { (void)a; (void)c; g_soft_done++; }
void App_Heartbeat(AppHb id) { (void)id; }
void Robot_CancelStream(void) { }
RbStatus Robot_ServoMove(uint8_t id, uint16_t p, uint16_t t) { (void)id; (void)p; (void)t; return RB_OK; }
uint16_t Robot_J7CdegToPwm(int32_t c) { (void)c; return 1500; }
uint16_t Robot_JointAccToMotor(uint8_t j, uint16_t a) { return (uint16_t)(a * g_joint_cfg[j].gear / 6u); }
uint16_t Robot_JointVelToMotor(uint8_t j, uint16_t v) { return (uint16_t)((uint32_t)v * g_joint_cfg[j].gear / 6u); }
int32_t Robot_JointToMotorCmd(uint8_t j, int32_t c) { return c * g_joint_cfg[j].gear; }
int32_t Robot_JointCdeg(uint8_t j)
{ return j < 6 ? Zdt_State(g_joint_cfg[j].addr)->pos_raw * Zdt_ReadSign(g_joint_cfg[j].addr) / g_joint_cfg[j].gear : 0; }

static void run_until_end(uint32_t max_s)
{
    g_ev_state = 0;
    for (uint32_t i = 0; i < max_s * 10u; i++) {
        sim_run(100u);
        if (g_ev_state == HS_DONE || g_ev_state == HS_FAILED || g_ev_state == HS_ABORTED || g_ev_state == HS_PARK_DONE) break;
    }
}
static void setup(int resp, int fault, int ax)
{
    g_fault = fault; g_fault_ax = ax; g_zeroed = 0; g_zero_moving = 0; g_soft_done = 0; g_done_joints = 0; g_ev_err = 0; g_ev_joint = 0;
    for (int a = 1; a <= 6; a++) {
        g_resp[a] = resp ? resp : 1 + (a + (int)rnd_n(3)) % 3;
        D[a].of = 3; D[a].mf |= 1; D[a].moving = D[a].homing = 0;
        D[a].phys = g_sw[a] + 18000.0 + rnd_n(30000);
    }
    sim_run(300u); Zdt_ClearDoneStatus();
}
static int32_t off_of(int a) { return g_joint_cfg[a - 1].home_offset_motor_cdeg; }

static void good_case(int resp, const char *name)
{
    setup(resp, F_NONE, 0);
    uint32_t t0 = g_us; CHECK(HomeSeq_Request()); run_until_end(120);
    CHECK_EQ(g_ev_state, HS_DONE); CHECK_EQ(g_done_joints, 6); CHECK_EQ(g_zeroed, 0x7E); CHECK_EQ(g_zero_moving, 0);
    double worst = 0;
    for (int a = 1; a <= 6; a++) {                           /* gốc 0 THẬT phải đúng = công tắc + bù lệch */
        double e = g_zero_phys[a] - (g_sw[a] + off_of(a)); if (e < 0) e = -e;
        if (e > worst) worst = e;
        CHECK(e <= 1.0);
        uint8_t st = Zdt_DoneStatus((uint8_t)a);
        CHECK((st & (DD_ST_HOME_SF | DD_ST_HOME_DET | DD_ST_MOVE_DET)) == (DD_ST_HOME_SF | DD_ST_HOME_DET | DD_ST_MOVE_DET));
        CHECK_EQ(st & DD_ST_STICKY, 0);
        CHECK_EQ((st & DD_ST_HOME_NOTE) != 0, note(a)); CHECK_EQ((st & DD_ST_MOVE_NOTE) != 0, note(a));
        CHECK(Zdt_State((uint8_t)a)->cfg_valid); CHECK_EQ(Zdt_State((uint8_t)a)->inpos_x10, 8);
        if (resp) CHECK_EQ(Zdt_State((uint8_t)a)->resp_mode, resp);
    }
    double th = (g_us - t0) / 1e6;
    for (int a = 1; a <= 6; a++) D[a].phys = g_zero_phys[a] + ((int)rnd_n(2) ? 1.0 : -1.0) * (600.0 + rnd_n(40000));   /* tay ở chỗ khác */
    D[2].phys = g_zero_phys[2] + 3.0;                        /* J2 đã ở 0: phải bỏ qua */
    sim_run(300u); t0 = g_us; CHECK_EQ(HomeSeq_RequestPark(), HS_ERR_NONE); run_until_end(120);
    CHECK_EQ(g_ev_state, HS_PARK_DONE);
    for (int a = 1; a <= 6; a++) { double e = D[a].phys - g_zero_phys[a]; CHECK(e <= 3.0 && e >= -3.0); CHECK_EQ(D[a].moving, 0); }
    printf("  %-8s homing %.1f s, park %.1f s, lệch gốc 0 max %.3f° motor, MCU tự kết luận %d lần\n", name, th, (g_us - t0) / 1e6,
           worst / 100.0, g_soft_done);
    if (resp == 1) CHECK(g_soft_done >= 12);
    if (resp == 3) CHECK_EQ(g_soft_done, 0);
}
static void bad_case(int resp, int fault, int err, double max_s, const char *name)
{
    setup(resp, fault, 2);                                   /* J2: khớp thứ 3 trong HOME_ORDER */
    CHECK(HomeSeq_Request()); g_ev_state = 0;
    while (g_done_joints < 2 && g_ev_state != HS_FAILED) sim_run(20u);
    uint32_t t0 = g_us; run_until_end(120);
    printf("  Response %d, %-34s lỗi %d ở J%d sau %.1f s\n", resp, name, g_ev_err, g_ev_joint, (g_us - t0) / 1e6);
    CHECK_EQ(g_ev_state, HS_FAILED); CHECK_EQ(g_ev_joint, 2); CHECK_EQ(g_ev_err, err);
    CHECK_EQ(g_zeroed & 4, 0);                               /* KHÔNG BAO GIỜ đặt 0 cho khớp hỏng */
    CHECK((g_us - t0) / 1e6 <= max_s);
    for (int a = 1; a <= 6; a++) CHECK_EQ(D[a].moving, 0);
    D[2].dead_until = 0;
}

int main(int argc, char **argv)
{
    if (argc > 1) g_rng = (uint32_t)atoi(argv[1]) * 2654435761u + 1u;
    sem_init(&g_go, 0, 0); sem_init(&g_back, 0, 0);
    for (int a = 1; a <= 6; a++) { g_sw[a] = 100000.0 * a; g_resp[a] = 1; D[a].dir = (a == 4 || a == 6) ? -1 : 1; D[a].of = 3; D[a].mf = 1; D[a].phys = g_sw[a] + 9000; }
    Zdt_Init(); Zdt_SetDoneHook(on_done); HomeSeq_Init();
    CHECK(g_home_fn != NULL); pthread_create(&g_th, NULL, home_thread, NULL);
    g_us = 1000; g_next_poll = 2000; g_traj_from = g_traj_to = 0; g_ended = 1; g_ack_fc = 0;
    sim_run(ZDT_BOOT_DELAY_MS + 800u);

    g_collisions = 0; good_case(1, "Receive"); CHECK_EQ(g_collisions, 0);          /* Both / Reached: 9F vẫn có thể va chạm */
    good_case(2, "Reached"); good_case(3, "Both"); good_case(0, "lẫn lộn");
    bad_case(1, F_FD_REJECT,  HS_ERR_REJECTED,  8, "FD bị từ chối (E2)");
    bad_case(2, F_FD_REJECT,  HS_ERR_NO_MOTION, 8, "FD bị từ chối (không báo)");
    bad_case(1, F_HOME_FAIL,  HS_ERR_HOME_FAIL, 3, "home hỏng (cờ Org_CF)");
    bad_case(1, F_IGNORE_9A,  HS_ERR_NO_MOTION, 5, "nhận 9A nhưng không chạy");
    bad_case(1, F_NO_SF,      HS_ERR_TIMEOUT,  65, "driver không bao giờ báo đang home");
    bad_case(1, F_REBOOT,     HS_ERR_TIMEOUT,  65, "driver khởi động lại giữa lúc home");
    bad_case(1, F_FAIL_NO_CF, HS_ERR_HOME_FAIL, 3, "bảo vệ kẹt giữa lúc home");
    int rc = test_done("test_home_seq_sim");
    fflush(NULL); _Exit(rc);                                 /* luồng home còn ngủ: không cần dọn */
}
