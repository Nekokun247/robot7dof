/* v0.27: chạy NGUYÊN home_seq.c + zdt_can.c với bus CAN mô phỏng và 6 driver có motor, ở cả ba chế độ Response
 * (Receive: không 9F; Reached: không xác nhận lệnh chuyển động; Both), kèm các kiểu hỏng. home_seq.c chạy trong một luồng
 * riêng nhưng chỉ một luồng chạy tại một thời điểm (chuyển tay bằng semaphore), nên kết quả lặp lại được.
 * Mô hình driver và các giả định của nó: sim_zdt_driver.h. */
#define _GNU_SOURCE
#define SIM_EMBED
#include <pthread.h>
#include <semaphore.h>
#include "test_can_bus_sim.c"
#include "../App/Inc/home_seq.h"
#include "../App/Inc/pc_link.h"
#include "../App/Inc/robot.h"
#include "../App/Inc/motion.h"
#include "../App/Inc/zl_servo.h"

/* như bảng trong robot.c (gear, bù lệch) */
const JointCfg g_joint_cfg[NUM_STEPPERS] = {
    { 1, 50, 1, -9000, 9000, 400, 60, 3000, 0, 3, -15000, 60 }, { 2, 50, 1, -2000, 11500, 400, 60, 3000, 0, 3, 33000, 60 },
    { 3, 50, 1, -4000, 12000, 500, 90, 3000, 0, 3, 28000, 60 }, { 4, 30, 1, -12000, 6500, 600, 120, 3000, 0, 3, -21000, 45 },
    { 5, 15, 1, -12000, 12000, 900, 180, 3000, 0, 3, 8925, 30 }, { 6, 15, 1, -18000, 6500, 900, 180, 3000, 0, 3, -8775, 30 } };
const ServoJointCfg g_j7_cfg = { 0, 1, 1485, -12500, 12500, 900 };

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

#include "sim_zdt_driver.h"
static void sim_step(void)
{
    drv_motor_step();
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
/* Lớp robot / motion rút gọn: ở đây chỉ thử home_seq.c + zdt_can.c. Bản đầy đủ chạy trong test_motion_sim.c */
static uint8_t g_homed; static int g_claims, g_j7_moves;
void Robot_Lock(void) { }
void Robot_Unlock(void) { }
void Robot_ClaimForSequence(void) { g_claims++; Zdt_Stop(ZDT_BROADCAST, false); }
RbStatus Robot_SeqMoveJ7(int32_t c, uint16_t t) { CHECK_EQ(c, 0); CHECK(t >= HOME_J7_MIN_MS); g_j7_moves++; return RB_OK; }
RbStatus Motion_Check(MgAct a, uint8_t m, bool *s)
{ (void)m; if (s) *s = false; return HomeSeq_IsRunning() ? RB_ERR_HOMING : (a == MG_A_SEQ_PARK && g_homed != 0x3F) ? RB_ERR_NOT_HOMED : RB_OK; }
void Motion_SetHomed(uint8_t j) { g_homed |= (uint8_t)(1u << j); }
void Motion_ClearHomed(uint8_t m) { g_homed &= (uint8_t)~m; }
bool Motion_AllHomed(void) { return g_homed == 0x3F; }
bool Servo_Usable(uint8_t id) { (void)id; return true; }
bool Traj_Active(void) { return false; }
bool Robot_Stopping(void) { return false; }
RbStatus Robot_Stop(uint8_t m) { (void)m; HomeSeq_Abort(); return RB_OK; }
void Motion_NoteStop(MgReason why, uint8_t j) { (void)why; (void)j; }
bool Servo_Stop(uint8_t id) { (void)id; return true; }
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
    uint32_t t0 = g_us; g_j7_moves = 0; CHECK_EQ(HomeSeq_Request(), RB_OK); run_until_end(120);
    CHECK_EQ(g_ev_state, HS_DONE); CHECK_EQ(g_done_joints, 7); CHECK_EQ(g_j7_moves, 1); CHECK(Motion_AllHomed()); CHECK_EQ(g_zeroed, 0x7E); CHECK_EQ(g_zero_moving, 0);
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
    sim_run(300u); t0 = g_us; CHECK_EQ(HomeSeq_RequestPark(), RB_OK); run_until_end(120);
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
    CHECK_EQ(HomeSeq_Request(), RB_OK); g_ev_state = 0;
    while (g_done_joints < 3 && g_ev_state != HS_FAILED) sim_run(20u);
    uint32_t t0 = g_us; run_until_end(120);
    printf("  Response %d, %-34s lỗi %d ở J%d sau %.1f s\n", resp, name, g_ev_err, g_ev_joint, (g_us - t0) / 1e6);
    CHECK_EQ(g_ev_state, HS_FAILED); CHECK_EQ(g_ev_joint, 2); CHECK_EQ(g_ev_err, err);
    CHECK(!Motion_AllHomed());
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
