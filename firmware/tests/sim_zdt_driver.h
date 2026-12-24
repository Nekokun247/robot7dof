/* Mô hình 6 driver ZDT X42S có motor, dùng chung cho test_home_seq_sim.c và test_motion_sim.c. Nhúng SAU test_can_bus_sim.c
 * (SIM_EMBED). GIẢ ĐỊNH của mô hình (theo manual 4.1.2, 5.4.4, 5.5.15, 5.6.3; CHƯA đo trên robot): Org_SF = 1 trong lúc home;
 * home xong thì đặt toạ độ = 0; Receive giữ 02 / 12 / E2 và bỏ 9F. */
#include <math.h>
/* ---------------- driver + motor ---------------- */
typedef struct {
    double phys, vel, tgt, v;       /* góc trục THẬT (0.01°, chiều lệnh), tốc độ, đích, tốc độ đặt (0.01°/s) */
    double org;                     /* gốc toạ độ của driver */
    int moving, homing, dir;        /* dir = +1 / -1: menu Dir */
    uint8_t of, mf; uint32_t t_start, dead_until;
    uint8_t rx[24]; int rn;
    /* v0.29 */
    int mark, no_mark;              /* cờ Oac_TF; no_mark: 1 = trả E2 cho lệnh 50, 2 = im lặng */
    double f1a, vel1;               /* v0.31: gia tốc F1 (0.01°/s²), tốc độ hiện tại khi g_trap = 1 */
    int fd_pend; double acc, fd_tgt, fd_v, fd_a;    /* v0.34, chỉ khi g_trap = 1: gia tốc đang dùng; lệnh FD đang chờ FF */
    int f1, fc_pend; double f1v, fc_tgt;    /* F1 đã đặt; điểm FC đang chờ FF */
    int cable;                      /* 1: đứt CAN nhưng vẫn có điện (dead_until tính cả motor), motor chạy tiếp */
    unsigned n9a, nfc, nfd, n50;    /* số lệnh đã nhận */
} Drv;
static Drv D[7];
static int g_trap;                  /* 1: lệnh FC chạy hình thang thật với gia tốc F1 (đo trên robot 23/12/2026) */
static double g_sw[7];              /* vị trí công tắc home (thật) */
static int g_resp[7];               /* 1 Receive, 2 Reached, 3 Both */
enum { F_NONE, F_FD_REJECT, F_HOME_FAIL, F_REBOOT, F_NO_SF, F_IGNORE_9A, F_FAIL_NO_CF };
static int g_fault, g_fault_ax;
static double g_zero_phys[7]; static int g_zero_moving, g_zeroed;
static int ack(int a) { return g_resp[a] == 1 || g_resp[a] == 3; }
static int note(int a) { return g_resp[a] >= 2; }
static void rep3(int a, uint8_t c, uint8_t s) { const uint8_t r[] = { c, s, 0x6B }; drv_push(a, r, 3); }
/* Mất nguồn ms mili-giây rồi có lại. GIẢ ĐỊNH: toạ độ của driver bắt đầu lại từ chỗ đang đứng; trục đứng yên. Cờ Oac_TF về
 * 0 (manual 5.6.3), F1 mất. */
static void drv_quiet(int a, uint32_t ms)
{
    D[a].dead_until = g_us + ms * 1000u; D[a].rn = 0;
    g_drv_n[a] = (g_cur_src == a) ? 1 : 0;                  /* khung đang nằm trên bus: để nó chạy nốt */
}
static void drv_power_cut(int a, uint32_t ms)
{
    Drv *d = &D[a];
    d->moving = d->homing = d->mark = d->f1 = d->fc_pend = d->fd_pend = d->cable = 0; d->vel1 = 0;
    d->of = 3; d->mf = 1; d->org = d->phys;
    drv_quiet(a, ms);
}
static void drv_cable_cut(int a, uint32_t ms) { D[a].cable = 1; drv_quiet(a, ms); }     /* chỉ mất CAN, vẫn có điện */
static void fd_go(Drv *d)
{ d->fd_pend = 0; d->tgt = d->fd_tgt; d->v = d->fd_v; d->acc = d->fd_a; d->moving = 1; d->homing = 0; d->mf &= (uint8_t)~2; d->t_start = g_us; }
static void cmd_done(int a)
{
    Drv *d = &D[a]; const uint8_t *b = d->rx;
    int bad = (g_fault_ax == a) ? g_fault : F_NONE;
    switch (b[0]) {
    case 0x36: {
        double p = (d->phys - d->org) * d->dir; uint32_t v = (uint32_t)(p < 0 ? -p + .5 : p + .5);
        const uint8_t r[] = { 0x36, p < 0, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v, 0x6B };
        drv_push(a, r, 7); break; }
    case 0x3C: { const uint8_t r[] = { 0x3C, d->of, (uint8_t)(d->mf | (d->mark ? 0x80 : 0)), 0x6B }; drv_push(a, r, 4); break; }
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
    case 0x50:
        d->n50++;
        if (d->no_mark == 2) break;
        if (d->no_mark == 1) { rep3(a, 0x50, 0xE2); break; }
        d->mark = b[1]; rep3(a, 0x50, 2); break;
    case 0xF1: d->f1 = 1; d->f1v = ((b[5] << 8) | b[6]) * 60.0; d->f1a = ((b[1] << 8) | b[2]) * 600.0; if (ack(a)) rep3(a, 0xF1, 2); break;
    case 0xFC:                                              /* GIẢ ĐỊNH: chưa F1 (vd vừa khởi động lại) thì bỏ qua */
        d->nfc++;
        if (d->f1) { d->fc_tgt = (double)(int32_t)(((uint32_t)b[1] << 24) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 8) | b[4]); d->fc_pend = 1; }
        if (ack(a)) rep3(a, 0xFC, 2);
        break;
    case 0x9A:
        d->n9a++;
        if (bad == F_IGNORE_9A) { if (ack(a)) rep3(a, 0x9A, 2); break; }
        if (d->phys == g_sw[a]) { if (ack(a)) rep3(a, 0x9A, 0x12); break; }
        d->homing = 1; d->moving = 1; d->tgt = g_sw[a]; d->v = 30000.0; d->mf &= (uint8_t)~2;
        d->of = (bad == F_NO_SF) ? 3 : 7; d->t_start = g_us + 5000u;
        if (ack(a)) rep3(a, 0x9A, 2);
        break;
    case 0xFD: {
        d->nfd++;
        if (bad == F_FD_REJECT) { if (ack(a)) rep3(a, 0xFD, 0xE2); break; }
        double p = (double)(((uint32_t)b[8] << 24) | ((uint32_t)b[9] << 16) | ((uint32_t)b[10] << 8) | b[11]); if (b[1]) p = -p;
        if (g_trap) {                                       /* v0.34: FD chạy hình thang với gia tốc của chính nó, chờ FF nếu có cờ */
            d->fd_tgt = b[12] == 1 ? d->org + p : d->phys + p; d->fd_v = ((b[6] << 8) | b[7]) * 60.0; d->fd_a = ((b[4] << 8) | b[5]) * 600.0;
            d->fd_pend = 1; if (!b[13]) fd_go(d);
            if (ack(a)) rep3(a, 0xFD, 2);
            break;
        }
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
    if (a == 0) {
        for (int i = 1; i <= 6; i++) {
            Drv *d = &D[i];
            if (g_us < d->dead_until) continue;
            if (f->d[0] == 0xFE) { d->moving = 0; d->vel1 = 0; d->fc_pend = d->fd_pend = 0; if (ack(i)) rep3(i, 0xFE, 2); }
            if (f->d[0] == 0xFF && d->fd_pend) fd_go(d);
            if (f->d[0] == 0xFF && d->fc_pend) {
                d->acc = d->f1a;
                d->fc_pend = 0; d->tgt = d->org + d->fc_tgt; d->v = d->f1v; d->moving = 1; d->homing = 0; d->mf &= (uint8_t)~2; d->t_start = g_us;
            }
        }
        return;
    }
    Drv *d = &D[a];
    if (g_us < d->dead_until) return;
    if (k == 0) { d->rx[0] = f->d[0]; d->rn = 1; }
    for (int i = 1; i < f->n && d->rn < 24; i++) d->rx[d->rn++] = f->d[i];
    if (f->n < 8 || d->rn == 15) cmd_done(a);                /* FD = 15 byte: gói cuối 7+7 -> DLC 8 */
}
static void drv_motor_step(void)
{
    if (g_us % 100u == 0)
        for (int a = 1; a <= 6; a++) {
            Drv *d = &D[a];
            int bad = (g_fault_ax == a) ? g_fault : F_NONE;
            if (!d->moving || g_us < d->t_start || (g_us < d->dead_until && !d->cable)) continue;
            if (g_trap && d->acc > 0 && !d->homing) {
                double e1 = d->tgt - d->phys, vd = sqrt(2 * d->acc * fabs(e1)), m = d->acc * 1e-4;
                if (vd > d->v) vd = d->v;
                if (e1 < 0) vd = -vd;
                double dv = vd - d->vel1; d->vel1 += dv > m ? m : dv < -m ? -m : dv;
                d->phys += d->vel1 * 1e-4;
                if (fabs(e1) < 0.5 && fabs(d->vel1) < 2 * m) { d->phys = d->tgt; d->vel1 = 0; d->moving = 0; d->mf |= 2; }
                continue;
            }
            double e = d->tgt - d->phys, s = d->v * 1e-4, vmax = (e < 0 ? -e : e) * 0.004 + 0.05;   /* hãm dần về đích */
            if (s > vmax) s = vmax;
            if (d->homing && (bad == F_HOME_FAIL || bad == F_REBOOT || bad == F_FAIL_NO_CF) && g_us > d->t_start + 400000u) {
                d->homing = d->moving = 0;
                if (bad == F_HOME_FAIL) d->of = 0x0B;
                else if (bad == F_FAIL_NO_CF) { d->of = 3; d->mf = 0x08; }     /* bảo vệ kẹt: mất lực */
                else { d->of = 3; d->mf = 1; drv_power_cut(a, 700u); }
                continue;
            }
            if (e > s) d->phys += s; else if (e < -s) d->phys -= s;
            else {
                d->phys = d->tgt; d->moving = 0; d->mf |= 2;
                if (d->homing) { d->homing = 0; d->of = 3; d->org = d->phys; if (note(a)) rep3(a, 0x9A, 0x9F); }
                else if (note(a) && !d->f1) rep3(a, 0xFD, 0x9F);
            }
        }
}
