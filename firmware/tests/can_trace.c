/* v0.33: GHI CHUỖI LỆNH. Chạy nguyên firmware (như sim_mcu.c) theo thời gian ẢO, "PC" gửi đúng các khung mà bridge gửi, in ra mọi khung
 * CAN mà MCU phát (kèm thời điểm µs), mọi lệnh servo, mọi câu trả lời cho PC. Lặp lại được từng byte.
 * Dùng để chứng minh một bản dọn mã không đổi cách robot chạy: tests/compare_can.sh <commit cũ>.
 * Chỉ dùng giao thức PC, không gọi hàm nội bộ nào mới, nên chép sang mã nguồn bản cũ vẫn biên dịch được (từ v0.32).
 * KHÔNG có ở đây: PollTask thật của app_main.c (bài thử tự hỏi vòng theo cùng nhịp), task servo thật. */
#define main sim_mcu_main
#include "sim_mcu.c"
#undef main

static uint8_t g_seq = 1, g_rep[PC_MAX_PAYLOAD]; static int g_rep_n; static uint16_t g_sv_last[2]; static double g_rate_last[2];
static void drain(int want_cmd, int want_seq)
{
    for (int i = 0; i < g_log_n; i++) {
        printf("C %u %u.%u", g_log[i].t, g_log[i].addr, g_log[i].pkt);
        for (int k = 0; k < 8; k++) printf(" %02X", g_log[i].d[k]);
        putchar('\n');
    }
    g_log_n = 0;
    for (int s = 0; s < 2; s++)
        if (g_sv_cmd[s] != g_sv_last[s] || g_sv_rate[s] != g_rate_last[s]) {
            g_sv_last[s] = g_sv_cmd[s]; g_rate_last[s] = g_sv_rate[s]; printf("S %u %d %u %.4f\n", g_us, s, g_sv_cmd[s], g_sv_rate[s]);
        }
    PcMsg m;
    while (xQueueReceive(s_txq, &m, 0) == pdTRUE) {
        if (m.cmd != PC_EVT_ZDT_STATUS) {
            printf("R %u %02X", g_us, m.cmd);
            for (int k = 0; k < m.len; k++) printf(" %02X", m.payload[k]);
            putchar('\n');
        }
        if (m.cmd == (want_cmd | 0x80) && m.seq == want_seq) { g_rep_n = m.len; memcpy(g_rep, m.payload, m.len); }
    }
}
static void run(uint32_t ms) { while (ms--) { sim_run(1); drain(-1, 0); } }
/* một lệnh và câu trả lời của nó; đi về tốn 2 ms như đo trên robot */
static int req(uint8_t cmd, const void *p, uint8_t n)
{
    uint8_t f[PC_FRAME_MAX]; PcMsg m = { 0 }; m.cmd = cmd; m.seq = ++g_seq; m.len = n; if (n) memcpy(m.payload, p, n);
    uint16_t k = encode_frame(&m, f);
    printf("P %u %02X %u\n", g_us, cmd, n);
    g_rep_n = -1; pcf_feed(&s_parser, f, k, on_frame, NULL); drain(cmd, g_seq); run(2);
    CHECK(g_rep_n >= 1); return g_rep_n >= 1 ? g_rep[0] : -1;
}
#define REQ(cmd, ...) req(cmd, (uint8_t[]){ __VA_ARGS__ }, sizeof((uint8_t[]){ __VA_ARGS__ }))
static int setup(int vscale, int ascale)
{
    uint8_t b[24];
    for (int j = 0; j < 6; j++) { uint16_t v = (uint16_t)(g_joint_cfg[j].vmax_x10dps * vscale / 100), a = (uint16_t)(g_joint_cfg[j].acc_default_dps2 * ascale / 100); memcpy(b + 2 * j, &v, 2); memcpy(b + 12 + 2 * j, &a, 2); }
    return req(PC_CMD_STREAM_SETUP, b, 24);
}
/* điểm i của n: mỗi khớp một biên độ riêng, đường trơn đi rồi về */
static int32_t g_q0[7]; static const int kAmp[7] = { 1500, 900, -1200, 1700, -2500, 2000, 1600 };
static void pt(uint8_t *o, uint32_t i, uint32_t n, uint16_t grip)
{
    double u = (double)i / (n - 1), s = sin(3.14159265358979 * u); s *= s;
    for (int j = 0; j < 7; j++) { int32_t q = g_q0[j] + (int32_t)lround(kAmp[j] * s); memcpy(o + 4 * j, &q, 4); }
    memcpy(o + 28, &grip, 2);
}
static uint32_t rep32(int at) { uint32_t v; memcpy(&v, g_rep + at, 4); return v; }
static void go0(void) { uint8_t m[32] = { 0x7F }; m[29] = 100; CHECK_EQ(req(PC_CMD_MOVE_SYNC, m, 32), 0); run(rep32(1) + 300); }
typedef struct { uint16_t dt; uint8_t prefill, begin_len, smooth, lead, ahead; uint32_t n, stall_at, stall_ms, stop_at, trim_at, scale_at; int wd, stop_ph, noend; } Sc;
static void traj(const char *name, Sc c)
{
    printf("# %s\n", name); go0();
    for (int j = 0; j < 7; j++) g_q0[j] = Robot_JointCdeg((uint8_t)j);
    CHECK_EQ(setup(130, 300), 0);
    uint8_t b[10] = { (uint8_t)c.dt, 0, c.prefill, 0, 0, 3, 0, 60, c.smooth, c.lead }; if (c.begin_len == 7) b[7] = 0;
    CHECK_EQ(req(PC_CMD_TRAJ_BEGIN, b, c.begin_len), 0);
    if (c.wd) CHECK_EQ(REQ(PC_CMD_SAFETY_CFG, (uint8_t)c.wd, (uint8_t)(c.wd >> 8), 100, 1), 0);
    uint32_t i = 0; bool cut = false;
    for (int guard = 0; guard < 20000; guard++) {
        REQ(PC_CMD_TRAJ_STATUS); uint8_t st = g_rep[1], fill = g_rep[2]; uint32_t played = rep32(10);
        if (st == TRAJ_DONE || st == TRAJ_ABORTED || st == TRAJ_IDLE) break;
        if (c.stop_at && played >= c.stop_at) { for (int k = 0; k < c.stop_ph * 100; k++) sim_run(0); CHECK_EQ(REQ(PC_CMD_STOP, 0xFF), 0); run(300); c.stop_at = 0; continue; }
        if (c.scale_at && played >= c.scale_at) { CHECK_EQ(REQ(PC_CMD_TRAJ_SCALE, 0, 0, 0xFA, 0), 0); run(700); CHECK_EQ(REQ(PC_CMD_TRAJ_SCALE, 0xE8, 3, 0xFA, 0), 0); c.scale_at = 0; }
        if (c.trim_at && played >= c.trim_at) { CHECK_EQ(REQ(PC_CMD_TRAJ_TRIM, 3, 0, 1), 0); c.trim_at = 0; cut = true; }
        if (c.stall_at && i >= c.stall_at) { c.stall_at = 0; run(c.stall_ms); continue; }
        while (!cut && i < c.n && fill + 3 <= c.ahead) {
            uint8_t w[4 + 90]; uint8_t k = (uint8_t)(c.n - i < 3 ? c.n - i : 3); memcpy(w, &i, 4);
            for (uint8_t m = 0; m < k; m++) pt(w + 4 + 30 * m, i + m, c.n, i + m == 20 ? 2000 : i + m == 60 ? 1500 : 0);
            int r = req(PC_CMD_TRAJ_POINTS, w, (uint8_t)(4 + 30 * k)); CHECK_EQ(r, 0); if (r) { guard = 20000; break; }
            i += k; fill = (uint8_t)(fill + k);
            if (i == c.n && !c.noend) CHECK_EQ(REQ(PC_CMD_TRAJ_END), 0);
        }
        run(c.dt / 2);
    }
    run(600); REQ(PC_CMD_TRAJ_STATUS); REQ(PC_CMD_GET_STATE);
}

int main(int argc, char **argv)
{
    const bool with_stop = !(argc > 1 && !strcmp(argv[1], "khong-stop"));       /* v0.34 đổi cách dừng: so phần còn lại với bản cũ */
    static char obuf[1 << 16]; setvbuf(stdout, obuf, _IOFBF, sizeof obuf);
    sem_init(&g_back, 0, 0);
    for (int a = 1; a <= 6; a++) { g_sw[a] = 1000.0 * a; g_resp[a] = 1; D[a].dir = (a == 4 || a == 6) ? -1 : 1; D[a].of = 3; D[a].mf = 1; D[a].phys = D[a].org = g_sw[a] + 9000; }
    Robot_Init(); Zdt_Init(); HomeSeq_Init(); Traj_Init(); PcLink_Init();
    for (int i = 0; i < 2; i++) { sem_init(&g_t[i].go, 0, 0); pthread_create(&g_t[i].th, NULL, thread_main, (void *)(intptr_t)i); }
    g_us = 1000; g_next_poll = 2000; g_traj_from = g_traj_to = 0; g_ended = 1; g_ack_fc = 0;
    printf("# khoi dong\n"); run(3000);
    { uint8_t b[24] = { 0 }; CHECK_EQ(req(PC_CMD_STREAM_SETUP, b, 24), RB_ERR_NOT_HOMED); }
    printf("# homing\n"); CHECK_EQ(REQ(PC_CMD_HOME_SEQ, 1), 0); for (int i = 0; i < 120000 && HomeSeq_IsRunning(); i++) run(1); run(1200);
    CHECK_EQ(Motion_HomedMask(), 0x3F);
    printf("# move\n");
    for (int k = 0; k < 2; k++) {
        uint8_t m[32] = { 0x7F }; for (int j = 0; j < 7; j++) { int32_t q = k ? 0 : 700 + 200 * j; memcpy(m + 1 + 4 * j, &q, 4); } m[29] = 60; CHECK_EQ(req(PC_CMD_MOVE_SYNC, m, 32), 0); run(2500);
        uint8_t v[55] = { 0x15 }; for (int j = 0; j < 7; j++) { int32_t q = k ? 0 : 900; memcpy(v + 1 + 4 * j, &q, 4); } CHECK_EQ(req(PC_CMD_MOVE_JOINTS, v, 55), 0); run(2500);
    }
    traj("nap truoc 20 ms, lam muot + gui truoc", (Sc){ 20, 10, 10, 4, 100, 58, 200, .wd = 0 });
    traj("nap truoc 20 ms, BEGIN 8 byte", (Sc){ 20, 5, 8, 0, 0, 58, 150, .wd = 0 });
    traj("nap truoc 20 ms, BEGIN 5 byte", (Sc){ 20, 5, 5, 0, 0, 58, 100, .wd = 0 });
    traj("nap truoc 40 ms", (Sc){ 40, 5, 10, 4, 100, 40, 80, .wd = 0 });
    traj("truc tuyen 10 ms", (Sc){ 10, 2, 10, 4, 100, 9, 400, .wd = 300 });
    traj("truc tuyen 10 ms, may tinh khung 150 ms", (Sc){ 10, 2, 10, 4, 100, 9, 400, .wd = 300, .stall_at = 150, .stall_ms = 150 });
    traj("truc tuyen 10 ms, mat lien lac 500 ms", (Sc){ 10, 2, 10, 4, 100, 9, 400, .wd = 300, .stall_at = 150, .stall_ms = 500 });
    traj("nap truoc, hut diem", (Sc){ 20, 5, 10, 4, 100, 20, 200, .stall_at = 90, .stall_ms = 900 });
    traj("nap truoc, TRIM + END", (Sc){ 20, 5, 10, 4, 100, 58, 200, .trim_at = 70 });
    traj("nap truoc, SCALE 0 roi 1000", (Sc){ 20, 5, 10, 4, 100, 58, 200, .scale_at = 70 });
    traj("tro ve", (Sc){ 20, 5, 10, 4, 100, 58, 100, .wd = 0 });
    for (int ph = 0; with_stop && ph < 24; ph++) { char t[40]; snprintf(t, sizeof t, "STOP pha %d", ph); traj(t, (Sc){ ph & 1 ? 10 : 20, 5, 10, 4, 100, 20, 120, .stop_at = 25 + (uint32_t)ph, .stop_ph = 7 * ph }); }
    printf("# lenh roi\n");
    REQ(PC_CMD_ENABLE, 0x3F, 1); run(50); REQ(PC_CMD_GRIPPER, 1); run(900); REQ(PC_CMD_GRIPPER, 0, 0x90, 1); run(600); REQ(PC_CMD_CLEAR_PROTECT, 0x3F); run(50);
    REQ(PC_CMD_ZDT_RAW, 2, 0x36); run(20); REQ(PC_CMD_SERVO_MOVE, 0, 0xDC, 5, 0xF4, 1); run(700); REQ(PC_CMD_MOTION_STATUS); REQ(PC_CMD_TRAJ_REPORT);
    printf("# park\n"); CHECK_EQ(REQ(PC_CMD_HOME_SEQ, 2), 0); for (int i = 0; i < 60000 && HomeSeq_IsRunning(); i++) run(1); run(500);
    fflush(NULL);
    if (g_collisions) fprintf(stderr, "va chạm CAN: %d\n", g_collisions);
    _Exit(g_fail || g_collisions ? 1 : 0);
}
