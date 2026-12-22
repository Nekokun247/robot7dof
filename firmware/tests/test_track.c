/* track.h: so với lời giải biết trước. "Robot" = đường ra lệnh đi trễ tau + độ lệch đường cố ý, đọc ở thời điểm bất kỳ. */
#include "test_common.h"
#include "../App/Inc/track.h"

static double amp[6] = { 3000, -2000, 2500, 4000, -5000, 1500 };
static double path(int j, double t, double T)                /* 0.01°; sin² để đi và về, vận tốc 0 ở hai đầu */
{ if (t < 0) t = 0; if (t > T) t = T; double s = sin(3.14159265358979 * t / T); return 100.0 * j + amp[j] * s * s; }

typedef struct { uint32_t dt, T, read_ms; double tau[6], off[6], noise; uint32_t gap_at, gap_ms; uint32_t t0; } Cfg;
/* Như monitor.c: chép đường của một khớp ra rồi mới tính */
typedef struct { TrkPath p; TrkAcc a; TrkView v; } Track;
static Track K;
static void t_begin(Track *k, uint32_t t, uint32_t dt, const int32_t *q0) { memset(&k->p, 0xA5, sizeof k->p); trk_path_begin(&k->p, t, dt, q0); trk_acc_begin(&k->a, &k->p); }
static void t_flush(Track *k) { for (int j = 0; j < 6; j++) { trk_view(&k->p, &k->a, j, &k->v); trk_flush(&k->a, &k->v, j, false); } }
static void t_meas(Track *k, int j, uint32_t t, int32_t q) { trk_view(&k->p, &k->a, j, &k->v); trk_meas(&k->a, &k->v, j, t, q); }
static void t_close(Track *k, uint32_t t) { t_flush(k); trk_close(&k->a, t); t_flush(k); }
static void t_report(Track *k, uint32_t t, TrkReport *r) { t_close(k, t); trk_report(&k->a, t, r); }
/* off[j]: J(j) lệch đường, chỉ trong khoảng giữa 40 % .. 60 % thời gian (đo max, không đổi tau) */
static TrkReport play(const Cfg *c)
{
    int32_t q0[6], q[7]; TrkReport r;
    for (int j = 0; j < 6; j++) q0[j] = (int32_t)lround(path(j, 0, c->T));
    t_begin(&K, c->t0, c->dt, q0);
    uint32_t next[6]; for (int j = 0; j < 6; j++) next[j] = 3u + (uint32_t)j;
    double shift = 0;                                       /* thời gian đã mất vì hụt điểm */
    uint32_t k = 0, n = c->T / c->dt + 1u, tend = c->T + c->gap_ms;
    uint32_t next_pt = 0;
    for (uint32_t t = 0; t <= tend + 300u; t++) {
        if (k < n && t == next_pt) {
            for (int j = 0; j < 6; j++) q[j] = (int32_t)lround(path(j, k * c->dt, c->T));
            q[6] = 0; trk_point(&K.p, c->t0 + t, q); k++;
            next_pt += c->dt; if (c->gap_ms && k == c->gap_at) next_pt += c->gap_ms;
        }
        if (k == n) t_close(&K, c->t0 + t);
        for (int j = 0; j < 6; j++) if (t == next[j]) {
            next[j] += c->read_ms;
            double s = (double)t - c->tau[j];               /* thời gian trên quỹ đạo, có tính chỗ đứng yên */
            if (c->gap_ms) { double g0 = (c->gap_at - 1) * c->dt, g1 = g0 + c->gap_ms; if (s > g1) s -= c->gap_ms; else if (s > g0) s = g0; }
            double p = path(j, s, c->T), u = s / c->T;
            if (u > 0.4 && u < 0.6) p += c->off[j];
            if (c->noise > 0) p += (rnd_n(2001) / 1000.0 - 1.0) * c->noise;
            t_meas(&K, j, c->t0 + t, (int32_t)lround(p));
        }
        (void)shift;
    }
    t_report(&K, c->t0 + tend + 300u, &r);
    return r;
}

int main(void)
{
    /* 1. trễ thuần, chung cho 6 khớp: tau đúng tới nửa bước, lệch đường ~ 0 dù sai số thô lớn */
    for (uint32_t dt = 10; dt <= 40; dt += 10) for (int tau = 0; tau <= 150; tau += 15) {
        uint32_t rd = dt < 20 ? 20 : dt;                                       /* firmware: tối đa 1 số đọc mỗi nhịp (can_sched.h) */
        Cfg c = { .dt = dt, .T = 3000, .read_ms = rd, .t0 = 0xFFFFF000u + (uint32_t)tau };     /* đồng hồ ms quay vòng giữa chừng */
        for (int j = 0; j < 6; j++) c.tau[j] = tau;
        TrkReport r = play(&c);
        CHECK(abs((int)r.lag_ms - tau) <= 2); CHECK_EQ(r.points, 3000 / dt + 1); CHECK_EQ(r.dur_ms, 3300);
        CHECK_EQ(r.lag_edge, r.lag_ms == 150);
        for (int j = 0; j < 6; j++) {
            double vmax = fabs(amp[j]) * 3.14159265 / 3000.0;                    /* 0.01°/ms */
            CHECK(r.j[j].max_comp <= vmax * 1.6 + 3); CHECK(fabs(r.j[j].max_raw - vmax * tau) <= vmax * 1.6 + 3);
            CHECK(abs((int)r.j[j].lag_ms - tau) <= 2); CHECK_EQ(r.j[j].final_err, 0); CHECK(r.j[j].n >= 3000 / rd); CHECK_EQ(r.j[j].gap_ms, rd);
        }
    }
    /* 2. J3 lệch đường 1.20° ở giữa: báo đúng khớp, đúng cỡ, đúng chỗ; các khớp khác không bị ảnh hưởng */
    { Cfg c = { .dt = 20, .T = 4000, .read_ms = 20, .t0 = 77 }; for (int j = 0; j < 6; j++) c.tau[j] = 35; c.off[2] = 120;
      TrkReport r = play(&c); CHECK(abs((int)r.lag_ms - 35) <= 2);
      CHECK(abs((int)r.j[2].max_comp - 120) <= 15); CHECK(r.j[2].idx >= 80 && r.j[2].idx <= 122);
      for (int j = 0; j < 6; j++) if (j != 2) CHECK(r.j[j].max_comp <= 20);
      printf("  J3 lệch 1.20°: đo %.2f° ở điểm %u, tau chung %u ms\n", r.j[2].max_comp / 100.0, r.j[2].idx, r.lag_ms); }
    /* 3. một khớp trễ hơn hẳn: tau riêng cho biết khớp nào; phần chênh hiện ra thành lệch đường */
    { Cfg c = { .dt = 20, .T = 3000, .read_ms = 20, .t0 = 5 }; for (int j = 0; j < 6; j++) c.tau[j] = 30; c.tau[4] = 80;
      TrkReport r = play(&c); CHECK(abs((int)r.j[4].lag_ms - 80) <= 2); CHECK(abs((int)r.j[0].lag_ms - 30) <= 2); CHECK(r.j[4].max_comp > 50); }
    /* 4. nhiễu ±0.05°: tau vẫn đúng, rms cỡ nhiễu */
    { Cfg c = { .dt = 10, .T = 2000, .read_ms = 20, .t0 = 1, .noise = 5 }; for (int j = 0; j < 6; j++) c.tau[j] = 45;
      TrkReport r = play(&c); CHECK(abs((int)r.lag_ms - 45) <= 5); for (int j = 0; j < 6; j++) CHECK(r.j[j].rms_comp <= 20); }
    /* 5. hụt điểm 400 ms: robot đứng yên đúng chỗ thì KHÔNG bị tính là lệch */
    { Cfg c = { .dt = 20, .T = 3000, .read_ms = 20, .t0 = 9, .gap_at = 50, .gap_ms = 400 }; for (int j = 0; j < 6; j++) c.tau[j] = 25;
      TrkReport r = play(&c); CHECK(abs((int)r.lag_ms - 25) <= 5); for (int j = 0; j < 6; j++) CHECK(r.j[j].max_comp <= 25); }
    /* 6. gần như đứng yên: không bịa ra tau */
    { double s[6]; memcpy(s, amp, sizeof s); for (int j = 0; j < 6; j++) amp[j] = 100;
      Cfg c = { .dt = 20, .T = 1000, .read_ms = 20, .t0 = 3 }; TrkReport r = play(&c); CHECK_EQ(r.lag_ms, TRK_LAG_NONE); CHECK_EQ(r.lag_edge, false);
      memcpy(amp, s, sizeof amp); }
    /* 7. khớp không trả lời lần nào: n = 0, khoảng trống bão hoà; không điểm nào: không chia cho 0 */
    { int32_t q0[6] = { 0 }, q[7] = { 0 }; TrkReport r; t_begin(&K, 100, 20, q0);
      for (uint32_t i = 0; i < 40; i++) { q[0] = (int32_t)i * 40; trk_point(&K.p, 100 + i * 20, q); t_meas(&K, 0, 105 + i * 20, q[0]); }
      t_report(&K, 1200, &r); CHECK_EQ(r.j[1].n, 0); CHECK_EQ(r.j[1].gap_ms, 255); CHECK_EQ(r.j[1].max_comp, 0); CHECK_EQ(r.j[0].n, 40);
      t_begin(&K, 5, 20, q0); t_report(&K, 5, &r); CHECK_EQ(r.points, 0); CHECK_EQ(r.lag_ms, TRK_LAG_NONE);
      t_begin(&K, 5, 20, q0); t_meas(&K, 0, 9, 50); t_report(&K, 5, &r); CHECK_EQ(r.j[0].max_raw, 50); }
    /* 8. số đọc cũ hơn lúc bắt đầu bị bỏ */
    { int32_t q0[6] = { 0 }; TrkReport r; t_begin(&K, 100, 20, q0); t_meas(&K, 0, 99, 9999); t_report(&K, 200, &r); CHECK_EQ(r.j[0].n, 0); }
    printf("  bộ nhớ: %zu byte\n", sizeof(Track));
    return test_done("test_track");
}
