/* traj_shape.h (v0.31): khớp bình phương tối thiểu so với đa thức biết trước, quãng gửi trước, và vòng kín với mô hình driver hình thang
 * (mô hình này khớp số đo trên robot 23/12/2026: sai số thô = v²/(2a) + 0.019·v). */
#include "test_common.h"
#include <math.h>
#include <stdbool.h>
#include "../App/Inc/traj_shape.h"

static void t_fit(void)
{
    for (int h = 0; h <= SHAPE_H_MAX; h++)
        for (int dt = 10; dt <= 40; dt += 10)
            for (int k = 0; k < 400; k++) {                 /* x = c + v t + a t²/2: vị trí và vận tốc ở giữa phải đúng, trừ làm tròn */
                double c = (k * 37 % 24000) - 12000, v = (k * 53 % 18000) - 9000.0, a = (k * 71 % 36000) - 18000.0;     /* 0.01° */
                int32_t q[9];
                for (int m = -h; m <= h; m++) { double t = m * dt * 1e-3; q[h + m] = (int32_t)lround(c + v * t + a * t * t / 2); }
                ShapePt p = shape_fit(q, (uint8_t)h, (uint16_t)dt);
                CHECK(fabs(p.x - c * 10) <= 11);
                if (h) CHECK(fabs(p.v - v * 10) <= 0.5 * 10 * 1000 / dt * (h == 1 ? 1.0 : 0.6) + 2); else CHECK_EQ(p.v, 0);
            }
    int32_t s[9]; for (int i = 0; i < 9; i++) s[i] = -12345;                    /* đứng yên: đúng tuyệt đối */
    ShapePt p = shape_fit(s, 4, 20); CHECK_EQ(p.x, -123450); CHECK_EQ(p.v, 0);
}
static void t_lead(void)
{
    CHECK_EQ(shape_lead(20000, 60, 100), 3333); CHECK_EQ(shape_lead(-20000, 60, 100), -3333);     /* 20 °/s, 60 °/s²: 3.33° */
    CHECK_EQ(shape_lead(20000, 60, 50), 1666); CHECK_EQ(shape_lead(20000, 60, 0), 0); CHECK_EQ(shape_lead(20000, 0, 100), 0);
    CHECK_EQ(shape_lead(90000, 60, 100), SHAPE_LEAD_MAX); CHECK_EQ(shape_lead(-2000000, 1, 120), -SHAPE_LEAD_MAX);
    CHECK_EQ(shape_guard(100, 0, 5, 10), 100); CHECK_EQ(shape_guard(-100, 0, -5, 10), -100);       /* cùng chiều: tự do */
    CHECK_EQ(shape_guard(-100, 0, 5, 10), -20); CHECK_EQ(shape_guard(100, 0, 0, 20), 40); CHECK_EQ(shape_guard(-7, 0, 5, 10), -7);
}
typedef struct { double dev, ripple, over; } Res;
/* Một khớp đi amp (°) trong T s theo bậc 5, điểm tròn 0.01°, driver gia tốc thật a·da. lệch = so với đường lùi `lag` tốt nhất */
static Res loop(double amp, double T, int dt, uint32_t acc, double da, int h, int pct, double tstop)
{
    static double X[60000], R[60000]; static int32_t q[4000];
    int n = (int)(T * 1000) / dt + 1, N = 0; Res o = { 1e9, 0, 0 };
    for (int k = 0; k < n; k++) {
        double t = k * dt * 1e-3, u; if (tstop > 0 && t > tstop) t = tstop;     /* tstop: quỹ đạo đứng khựng giữa chừng */
        u = t / T; q[k] = (int32_t)lround(100 * amp * u * u * u * (10 - 15 * u + 6 * u * u));
    }
    double x = 0, v = 0, tgt = 0, a = acc * da, vlo = 0, vhi = 0; int32_t prev = 0, back = 0; bool have = false;
    int half = (n - 1) * dt / 2;
    for (int ms = 0; ms < (n - 1) * dt + 1500; ms++) {
        if (ms % dt == 0) {
            int k = ms / dt; int32_t w[9];
            for (int m = -h; m <= h; m++) { int i = k + m; w[h + m] = q[i < 0 ? 0 : i >= n ? n - 1 : i]; }
            ShapePt p = shape_fit(w, (uint8_t)h, (uint16_t)dt); if (k >= n) { p.x = q[n - 1] * 10; p.v = 0; }
            int32_t t = p.x + shape_lead(p.v, acc, (uint8_t)pct); if (have && pct) t = shape_guard(t, prev, p.v, (uint16_t)dt);
            if (have && prev - t > back) back = prev - t;
            prev = t; have = true; tgt = t * 1e-3;
        }
        for (int i = 0; i < 20; i++) {
            double e = tgt - x, vd = sqrt(2 * a * fabs(e)), m = a * 5e-5; if (e < 0) vd = -vd;
            double d = vd - v; v += d > m ? m : d < -m ? -m : d; x += v * 5e-5;
            if (ms >= half - 60 && ms < half + 60) { if (ms == half - 60 && i == 0) vlo = vhi = v; if (v < vlo) vlo = v; if (v > vhi) vhi = v; }
        }
        double u = ms * 1e-3 / T; if (u > 1) u = 1;
        X[N] = x; R[N++] = amp * u * u * u * (10 - 15 * u + 6 * u * u); if (x - amp > o.over) o.over = x - amp;
    }
    for (int l = 0; l < 200 && tstop <= 0; l++) { double e = 0; for (int i = l; i < N; i++) e = fmax(e, fabs(X[i] - R[i - l])); if (e < o.dev) o.dev = e; }
    o.ripple = vhi - vlo; if (tstop > 0) { o.dev = fabs(x - q[n - 1] * 0.01); o.over = back * 1e-3; }
    return o;
}
int main(void)
{
    t_fit(); t_lead();
    const struct { double amp, T; uint32_t acc; } J[] = { { 40, 4, 60 }, { 15, 3, 60 }, { 30, 3, 120 }, { 33, 3, 180 }, { 10, 4, 90 } };
    for (unsigned i = 0; i < sizeof J / sizeof *J; i++) {
        Res old = loop(J[i].amp, J[i].T, 20, J[i].acc * 3, 1, 0, 0, 0), one = loop(J[i].amp, J[i].T, 20, J[i].acc, 1, 0, 0, 0),
            nw = loop(J[i].amp, J[i].T, 20, J[i].acc, 1, 4, 100, 0), hf = loop(J[i].amp, J[i].T, 20, J[i].acc / 2, 1, 4, 100, 0);
        printf("  đi %2.0f° trong %.0f s, a bảng %3u: lệch đường / nhấp nhô tốc độ: ×3 cũ %.2f° / %.1f, ×1 cũ %.2f° / %.1f, ×1 mới %.2f° / %.1f, ×0.5 mới %.2f° / %.1f °/s\n",
               J[i].amp, J[i].T, J[i].acc, old.dev, old.ripple, one.dev, one.ripple, nw.dev, nw.ripple, hf.dev, hf.ripple);
        CHECK(nw.dev <= 0.05); CHECK(nw.dev <= one.dev * 0.5); CHECK(nw.over <= 0.02); CHECK(nw.ripple <= old.ripple * 0.45); CHECK(hf.dev <= 0.06); CHECK(hf.over <= 0.03);
        for (int s = -1; s <= 1; s += 2) {                                      /* gia tốc thật lệch 10 %: vẫn hơn cách cũ, không vọt lố */
            Res e = loop(J[i].amp, J[i].T, 20, J[i].acc, 1 + 0.1 * s, 4, 100, 0); CHECK(e.dev <= one.dev * 0.5 + 0.05); CHECK(e.over <= 0.05);
        }
        Res on = loop(J[i].amp, J[i].T, 10, 120, 1, 4, 100, 0); CHECK(on.dev <= 0.05); CHECK(on.over <= 0.02);
        Res st = loop(J[i].amp, J[i].T, 20, J[i].acc, 1, 4, 100, J[i].T / 2);    /* đường khựng ở tốc độ đỉnh: đích lùi ≤ 2 °/s, cuối cùng về đúng chỗ */
        CHECK(st.over <= 0.0401);
    }
    return test_done("test_traj_shape");
}
