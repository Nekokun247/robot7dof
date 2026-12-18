#include "co.h"
#include "commission.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static Frame sent[7];
static unsigned n;
static bool accept = true;
bool port_send(const Frame *f, unsigned len)
{
    assert(len <= 7);
    memcpy(sent, f, len * sizeof *f);
    n = len;
    return accept;
}
#if CO_ARM
static uint32_t t;
static void setup(Master *m, uint8_t job, int32_t v)
{
    *m = (Master){0};
    uint8_t p[9] = {'A', 'R', 'M', '!', 2};
    putle(p + 5, v, 4);
    assert(co_request(m, job, 11, p, job == TRACK ? (v == 1 ? 5 : 4) : 9, t) == OK);
    int sw = 0x40;
    for (unsigned i = 0; i < 250 && m->phase == SETUP; i++)
    {
        n = 0;
        co_tick(m, ++t);
        if (!n || sent[0].id < 0x600)
        {
            sw = 0x40;
            continue;
        }
        Frame f = sent[0];
        f.id -= 128;
        unsigned idx = getle(f.d + 1, 2);
        if (f.d[0] == 0x40)
        {
            int x = 0;
            f.d[0] = 0x4f;
            switch (idx)
            {
            case 0x2002:
                x = limits[m->node - 1].rpm;
                f.d[0] = 0x4b;
                break;
            case 0x6041:
                x = sw;
                f.d[0] = 0x4b;
                break;
            case 0x6061:
                x = m->mode;
                break;
            case 0x6064:
                f.d[0] = 0x43;
                x = -21;
                break;
            case 0x60c2:
                x = 10;
                break;
            default:
                assert(0);
            }
            putle(f.d + 4, x, 4);
        }
        else
        {
            if (idx == 0x6040)
                sw = f.d[4] == 6 ? 0x21 : f.d[4] == 7 ? 0x23 : 0x27;
            if (idx == 0x607a)
                assert((int32_t)getle(f.d + 4, 4) == (job == TRACK ? -21 : v));
            f.d[0] = 0x60;
        }
        co_rx(m, &f, t);
    }
    assert(m->phase == (job == TRACK ? HOLD : RUN));
    assert(n && sent[n - 1].id == 0x80);
}
static void feedback(Master *m, uint16_t sw)
{
    for (int i = 0; i < 6; i++)
        if (m->mask & (1u << i))
        {
            Frame f = {0x181 + i, 3, {sw, sw >> 8, m->mode}};
            co_rx(m, &f, t);
            f = (Frame){.id = 0x281 + i, .len = 8};
            putle(f.d, m->a[i].ref, 4);
            co_rx(m, &f, t);
        }
}
static void cycle(Master *m, uint16_t sw)
{
    feedback(m, sw);
    co_tick(m, t += 10);
}
#endif
int main(void)
{
    Master m = {0};
    uint8_t key[] = "ARM!";
    assert(counts(0, 360) == 25600 && counts(0, -360) == -25600);
#if CO_ARM
    setup(&m, TRACK, 1);
    assert(m.mask == 2 && n == 2 && sent[0].id == 0x302);
    cycle(&m, 0x27);
    assert(m.phase == HOLD);
    setup(&m, TRACK, 0);
    assert(n == 7);
    for (int i = 0; i < 6; i++)
        assert(sent[i].id == 0x301 + i && sent[i].d[4] == 15 &&
               (int32_t)getle(sent[i].d, 4) == -21);
    uint8_t q[24] = {0};
    feedback(&m, 0x27);
    putle(q + 20, INT32_MIN, 4);
    assert(co_request(&m, SAMPLE, 1, q, 24, t) == LIMIT && !m.buffered);
    putle(q + 20, 0, 4);
    assert(!co_request(&m, SAMPLE, 255, q, 24, t));
    cycle(&m, 0x27);
    assert(m.a[0].ref == 0 && m.phase == RUN);
    assert(co_request(&m, SAMPLE, 12, q, 24, t) == SEQUENCE);
    assert(!co_request(&m, SAMPLE, 0, q, 24, t));
    cycle(&m, 0x27);
    cycle(&m, 0x27);
    assert(m.phase == HOLD && m.expired && n == 7);
    assert(!co_request(&m, OFF, 0, NULL, 0, t));
    cycle(&m, 0x27);
    assert(sent[0].d[0] == 7);
    cycle(&m, 0x23);
    assert(m.phase == IDLE);
    setup(&m, TRACK, 0);
    co_tick(&m, t += 10);
    assert(m.error == FEEDBACK);
    setup(&m, TRACK, 0);
    Frame fault = {0x81, 8, {3, 255}};
    co_rx(&m, &fault, t);
    assert(m.error == DRIVE && m.a[0].emcy == 0xff03);
    setup(&m, TRACK, 0);
    co_tick(&m, t += 12);
    assert(m.error == LATE);
    setup(&m, TRACK, 0);
    feedback(&m, 0x27);
    m.a[1].actual = 3000;
    co_tick(&m, t += 10);
    assert(m.error == FOLLOW);
    setup(&m, TRACK, 0);
    accept = false;
    cycle(&m, 0x27);
    assert(m.error == BUS);
    accept = true;
    setup(&m, TRACK, 0);
    feedback(&m, 0x27);
    for (int k = 0; k < 6; k++)
        putle(q + 4 * k, 0, 4);
    assert(!co_request(&m, SAMPLE, 1, q, 24, t));
    cycle(&m, 0x27);
    for (int k = 0; k < 6; k++)
        putle(q + 4 * k, 42, 4);
    assert(!co_request(&m, SAMPLE, 2, q, 24, t));
    cycle(&m, 0x27);
    assert(!co_request(&m, STOP, 0, NULL, 0, t));
    cycle(&m, 0x27);
    assert(m.phase == BRAKE && m.a[0].delta == 0 && m.a[4].delta > 0);
    cycle(&m, 0x27);
    assert(m.phase == HOLD && !m.expired && n == 7);
    for (unsigned k = 0; k < 10000; k++)
        cycle(&m, 0x27);
    assert(m.phase == HOLD && !m.error);
    setup(&m, POINT, 22);
    assert(!co_request(&m, STOP, 0, NULL, 0, t));
    cycle(&m, 0x27);
    cycle(&m, 0x27);
    assert(m.phase == HOLD && getle(sent[0].d, 2) == 0x10f);
    setup(&m, POINT, 22);
    assert(sent[0].d[0] == 31);
    cycle(&m, 0x1027);
    assert(sent[0].d[0] == 15);
    cycle(&m, 0x427);
    assert(m.phase == HOLD);
    setup(&m, JOG, -3);
    assert(sent[0].id == 0x402 && (int32_t)getle(sent[0].d, 4) == -3);
    for (int i = 0; i < 12; i++)
        cycle(&m, 0x27);
    assert(m.expired && getle(sent[0].d, 4) == 0);
    setup(&m, HOME, -2);
    cycle(&m, 0x1427);
    assert(m.phase == HOLD);
    m = (Master){0};
    assert(!co_request(&m, TRACK, 1, key, 4, t));
    co_tick(&m, t++);
    co_tick(&m, t++);
    Frame abort = {0x581, 8, {0x80, 0x41, 0x60, 0, 1, 0, 0, 6}};
    co_rx(&m, &abort, t);
    assert(m.abort_code == 0x6000001 && m.error == SDO_ABORT);
    m = (Master){0};
    t = UINT32_MAX - 10;
    assert(!co_request(&m, TRACK, 1, key, 4, t));
    co_tick(&m, t++);
    co_tick(&m, t++);
    co_tick(&m, t += 80);
    assert(m.error == TIMEOUT);
    puts("PASS simulated CSP/PP/PV/HM, faults, limits, timeouts, wraparound");
#else
    assert(co_request(&m, TRACK, 1, key, 4, 0) == LOCKED);
    co_tick(&m, 0);
    assert(!n);
    puts("PASS default lock");
#endif
}
