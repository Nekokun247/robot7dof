#include "co.h"
#include "commission.h"
#include <stdlib.h>
#include <string.h>
// Mechanical limits carried forward from v0.23. Confirm sign and zero in CANopen coordinates.
const Limits limits[AXES] = {{-9000, 9000, 50, 333, 60, 1},    {-2000, 11500, 50, 333, 60, 1},
                             {-4000, 12000, 50, 417, 90, 1},   {-12000, 6500, 30, 300, 120, 1},
                             {-12000, 12000, 15, 225, 180, 1}, {-18000, 6500, 15, 225, 180, 1}};
uint32_t getle(const uint8_t *d, unsigned n)
{
    uint32_t v = 0;
    while (n)
        v = (v << 8) | d[--n];
    return v;
}
void putle(uint8_t *d, uint32_t v, unsigned n)
{
    while (n--)
    {
        *d++ = (uint8_t)v;
        v >>= 8;
    }
}
int32_t counts(unsigned j, int32_t cd)
{
    int64_t x = (int64_t)cd * limits[j].gear * limits[j].sign * 51200;
    return (int32_t)((x + (x < 0 ? -18000 : 18000)) / 36000);
}
static bool within(unsigned j, int64_t x)
{
    x *= limits[j].sign;
    return x >= counts(j, limits[j].min_cd) * limits[j].sign &&
           x <= counts(j, limits[j].max_cd) * limits[j].sign;
}
static int accel(unsigned j) { return (limits[j].acc_deg * limits[j].gear * 51200) / 3600000; }
static bool admissible(unsigned j, const Axis *a, int32_t x)
{
    int64_t v = (int64_t)x - a->ref;
    int64_t speed = llabs(v), dec = accel(j);
    // Reserve travel for a discrete braking ramp, including one cycle's margin.
    return within(j, x) && speed <= limits[j].rpm * 51200 / 6000 && llabs(v - a->delta) <= dec &&
           within(j, x + v * (speed / dec + 2) / 2);
}
static Frame control(unsigned id, uint16_t word)
{
    Frame f = {.id = 0x200 + id, .len = 2};
    putle(f.d, word, 2);
    return f;
}
void co_fault(Master *m, uint8_t cause)
{
    if (m->phase == FAULT)
        return;
    m->error = cause;
    m->phase = FAULT;
    m->pending = false;
    m->buffered = false;
}
static void send_frames(Master *m, const Frame *f, unsigned n)
{
    if (!port_send(f, n))
        co_fault(m, BUS);
}
// Exactly one expedited SDO in flight. Never advance on an unrelated response.
static void sdo(Master *m, uint16_t idx, uint8_t sub, uint8_t size, bool write, uint32_t v,
                uint32_t now)
{
    Frame f = {.id = 0x600 + m->node, .len = 8};
    f.d[0] = write ? 0x23 + 4 * (4 - size) : 0x40;
    putle(f.d + 1, idx, 2);
    f.d[3] = sub;
    if (write)
        putle(f.d + 4, v, size);
    m->index = idx;
    m->sub = sub;
    m->expected = write ? 0x60 : 0x43 + 4 * (4 - size);
    m->pending = true;
    m->pending_at = now;
    send_frames(m, &f, 1);
}
enum Step
{
    START_NODE,
    CHECK,
    SPEED_CHECK,
    SELECT,
    DISPLAY,
    PERIOD,
    VERIFY,
    POSITION,
    SEED,
    PROFILE_V,
    PROFILE_A,
    PROFILE_D,
    TARGET,
    SHUT,
    READY,
    SWITCH,
    ON,
    ENABLE,
    ENABLED,
    NEXT,
    RECHECK,
    BEGIN
};
static void configure(Master *m, uint32_t now)
{
    unsigned i = m->node - 1;
    switch (m->step)
    {
    case START_NODE:
    {
        Frame f = {0, 2, {1, m->node}};
        m->step++;
        send_frames(m, &f, 1);
        break;
    }
    case CHECK:
        sdo(m, 0x6041, 0, 2, false, 0, now);
        break;
    case SPEED_CHECK:
        sdo(m, 0x2002, 5, 2, false, 0, now);
        break;
    case SELECT:
        sdo(m, 0x6060, 0, 1, true, m->mode, now);
        break;
    case DISPLAY:
        sdo(m, 0x6061, 0, 1, false, 0, now);
        break;
    case PERIOD:
        sdo(m, 0x60c2, 1, 1, true, PERIOD_MS, now);
        break;
    case VERIFY:
        sdo(m, 0x60c2, 1, 1, false, 0, now);
        break;
    case POSITION:
        sdo(m, 0x6064, 0, 4, false, 0, now);
        break;
    case SEED:
        sdo(m, 0x607a, 0, 4, true, m->a[i].ref, now);
        break;
    case PROFILE_V:
        sdo(m, 0x6081, 0, 4, true, CO_PP_SPEED, now);
        break;
    case PROFILE_A:
        sdo(m, 0x6083, 0, 4, true, CO_RAMP, now);
        break;
    case PROFILE_D:
        sdo(m, 0x6084, 0, 4, true, CO_RAMP, now);
        break;
    case TARGET:
        if (m->mode == HM)
            sdo(m, 0x6098, 0, 1, true, m->value, now);
        else if (m->mode == PV)
            sdo(m, 0x60ff, 0, 4, true, 0, now);
        else
            sdo(m, 0x607a, 0, 4, true, m->value, now);
        break;
    case SHUT:
    case SWITCH:
    case ENABLE:
        sdo(m, 0x6040, 0, 2, true, m->step == SHUT ? 6 : m->step == SWITCH ? 7 : 15, now);
        break;
    case READY:
    case ON:
    case ENABLED:
        sdo(m, 0x6041, 0, 2, false, 0, now);
        break;
    case NEXT:
        if (m->mode == CSP && m->mask == ALL_AXES && m->node < AXES)
        {
            m->node++;
            m->step = START_NODE;
            break;
        }
        if (m->mode == CSP)
        {
            if (m->mask == ALL_AXES)
                m->node = 1;
            m->step = RECHECK;
            break;
        }
        m->step = BEGIN;
        break;
    case RECHECK:
        sdo(m, 0x6064, 0, 4, false, 0, now);
        break;
    case BEGIN:
        m->phase = m->mode == CSP ? HOLD : RUN;
        m->started = now;
        m->last_pc = now;
        m->last_cycle = now - PERIOD_MS;
        break;
    }
}
static void response(Master *m, const Frame *f)
{
    const uint8_t *d = f->d;
    if (!m->pending || f->id != 0x580 + m->node || f->len != 8 || getle(d + 1, 2) != m->index ||
        d[3] != m->sub)
        return;
    m->pending = false;
    if (d[0] == 0x80)
    {
        m->abort_code = getle(d + 4, 4);
        co_fault(m, SDO_ABORT);
        return;
    }
    if (d[0] != m->expected)
    {
        co_fault(m, MODE_ERROR);
        return;
    }
    unsigned j = m->node - 1;
    uint32_t v = getle(d + 4, 4);
    switch (m->step)
    {
    case CHECK:
        if ((v & 0x4f) != 0x40 && (v & 0x6f) != 0x21 && (v & 0x6f) != 0x23)
        {
            co_fault(m, DRIVE);
            return;
        }
        break;
    case SPEED_CHECK:
        if (getle(d + 4, 2) != limits[j].rpm)
        {
            co_fault(m, LIMIT);
            return;
        }
        break;
    case DISPLAY:
        if (d[4] != m->mode)
        {
            co_fault(m, MODE_ERROR);
            return;
        }
        if (m->mode != CSP)
        {
            m->step = m->mode == HM ? TARGET : POSITION;
            return;
        }
        break;
    case VERIFY:
        if (d[4] != PERIOD_MS)
        {
            co_fault(m, MODE_ERROR);
            return;
        }
        break;
    case RECHECK:
        if (llabs((int64_t)(int32_t)v - m->a[j].ref) > 32)
        {
            co_fault(m, FOLLOW);
            return;
        }
        if (m->mask == ALL_AXES && m->node < AXES)
        {
            m->node++;
            return;
        }
        break;
    case POSITION:
        if (!within(j, (int32_t)v))
        {
            co_fault(m, LIMIT);
            return;
        }
        m->a[j].actual = m->a[j].ref = (int32_t)v;
        if (m->mode == PV)
        {
            m->step = PROFILE_A;
            return;
        }
        if (m->mode == PP)
        {
            m->step = PROFILE_V;
            return;
        }
        break;
    case SEED:
        m->step = SHUT;
        return;
    case READY:
    case ON:
    case ENABLED:
    {
        uint16_t state = v & 0x6f;
        if (v & 8)
        {
            co_fault(m, DRIVE);
            return;
        }
        if (state != (m->step == READY ? 0x21 : m->step == ON ? 0x23 : 0x27))
            return;
        // All six axes wait in Switched On until the first joint RPDO2 batch.
        if (m->step == ON && m->mode == CSP)
        {
            m->step = NEXT;
            return;
        }
        break;
    }
    default:
        break;
    }
    m->step++;
}
void co_rx(Master *m, const Frame *f, uint32_t now)
{
    (void)now;
    unsigned n = f->id & 127u;
    if (n < 1 || n > AXES || f->len > 8)
        return;
    unsigned j = n - 1, bit = 1u << j;
    Axis *a = &m->a[j];
    const uint8_t *d = f->d;
    switch (f->id - n)
    {
    case 0x580:
        response(m, f);
        return;
    case 0x80:
        if (f->len == 8)
        {
            a->emcy = getle(d, 2);
            if (a->emcy && (m->mask & bit))
                co_fault(m, DRIVE);
        }
        return;
    case 0x700:
        if (f->len == 1 && d[0] != 5 && (m->mask & bit) && m->phase != SETUP)
            co_fault(m, DRIVE);
        return;
    case 0x180:
        if (f->len != 3)
            return;
        a->sw = getle(d, 2);
        a->mode = d[2];
        if (!(m->mask & bit) || !m->cycle_sent)
            return;
        if ((a->sw & 8) || a->mode != m->mode)
        {
            co_fault(m, DRIVE);
            return;
        }
        m->seen1 |= bit;
        break;
    case 0x280:
        if (f->len != 8)
            return;
        a->actual = (int32_t)getle(d, 4);
        a->velocity = (int32_t)getle(d + 4, 4);
        if (m->cycle_sent)
            m->seen2 |= bit;
        break;
    }
}
uint8_t co_request(Master *m, uint8_t job, uint8_t seq, const uint8_t *p, uint8_t len, uint32_t now)
{
    if (!CO_ARM || m->phase == FAULT)
        return LOCKED;
    if (job == STOP && !len)
    {
        if (m->phase == SETUP)
            co_fault(m, INTERLOCK);
        else if (m->phase == RUN)
        {
            m->phase = BRAKE;
            m->buffered = false;
        }
        return OK;
    }
    if (job == OFF && !len && m->phase == HOLD)
    {
        if (m->cycles < 2)
            return BUSY;
        for (unsigned j = 0; j < AXES; j++)
            if ((m->mask >> j & 1) && llabs(m->a[j].velocity) > 2)
                return BUSY;
        m->phase = DISARM;
        m->started = now;
        return OK;
    }
    if (job == KEEP && !len && m->phase == RUN && m->mode != CSP)
    {
        if (seq != (uint8_t)(m->seq + 1))
            return SEQUENCE;
        m->seq = seq;
        m->last_pc = now;
        return OK;
    }
    if (job == SAMPLE && p && len == 24 && m->mode == CSP && (m->phase == RUN || m->phase == HOLD))
    {
        if (!m->cycles)
            return BUSY;
        if (m->buffered || m->expired)
            return BUSY;
        if (m->stream && seq != (uint8_t)(m->seq + 1))
            return SEQUENCE;
        int32_t q[AXES];
        for (unsigned j = 0; j < AXES; j++)
        {
            if (!(m->mask & (1u << j)))
            {
                q[j] = 0;
                continue;
            }
            if ((m->a[j].sw & 0x6f) != 0x27)
                return BUSY;
            q[j] = (int32_t)getle(p + 4 * j, 4);
            if (!admissible(j, &m->a[j], q[j]))
                return LIMIT;
        }
        memcpy(m->next, q, sizeof q);
        m->buffered = m->stream = true;
        m->phase = RUN;
        m->seq = seq;
        m->last_pc = now;
        return OK;
    }
    if (m->phase != IDLE)
        return BUSY;
    if (!p || len < 4 || memcmp(p, "ARM!", 4))
        return INVALID;
    uint8_t mode = CSP, node = 1;
    int32_t value = 0;
    if (job == TRACK)
    {
        if (len == 5 && p[4] >= 1 && p[4] <= 6)
            node = p[4];
        else if (len != 4)
            return INVALID;
    }
    else
    {
        if (!CO_PROFILE || len != 9 || p[4] < 1 || p[4] > 6)
            return LOCKED;
        node = p[4];
        value = (int32_t)getle(p + 5, 4);
        switch (job)
        {
        case POINT:
            if (!CO_PP_SPEED || !CO_RAMP || !within(node - 1, value))
                return LIMIT;
            mode = PP;
            break;
        case JOG:
            if (!CO_RAMP || !CO_JOG_MAX || !value || llabs(value) > CO_JOG_MAX)
                return LIMIT;
            mode = PV;
            break;
        case HOME:
            if (value > -1 || value < -5)
                return INVALID;
            if (value != CO_HOME_METHOD)
                return LOCKED;
            mode = HM;
            break;
        default:
            return INVALID;
        }
    }
    *m = (Master){.job = job,
                  .phase = SETUP,
                  .node = node,
                  .mask = mode == CSP && len == 4 ? ALL_AXES : 1u << (node - 1),
                  .mode = mode,
                  .started = now,
                  .value = value,
                  .seq = seq};
    return OK;
}
static void csp(Master *m, Frame *f, unsigned *jcount)
{
    if (m->phase == RUN && !m->buffered)
    {
        m->phase = BRAKE;
        m->expired = true;
    }
    bool moving = false;
    for (unsigned j = 0; j < AXES; j++)
    {
        if (!(m->mask & (1u << j)))
            continue;
        Axis *a = &m->a[j];
        if (m->phase == RUN)
        {
            a->delta = m->next[j] - a->ref;
            a->ref = m->next[j];
        }
        else if (m->phase == BRAKE)
        {
            int d = accel(j);
            a->delta = a->delta > d ? a->delta - d : a->delta < -d ? a->delta + d : 0;
            a->ref += a->delta;
            moving |= a->delta != 0;
        }
        Frame *t = &f[(*jcount)++];
        *t = (Frame){.id = 0x301 + j, .len = 6, .d = {0, 0, 0, 0, 15, 0}};
        putle(t->d, a->ref, 4);
    }
    m->buffered = false;
    if (m->phase == BRAKE && !moving)
    {
        m->phase = HOLD;
        m->stream = false;
    }
}
// Profile modes are single-axis commissioning operations. Rising edge on bit 4
// must be followed by a fresh acknowledge before interpreting target reached.
static void profile(Master *m, Frame *f, unsigned *n, uint32_t now)
{
    Axis *a = &m->a[m->node - 1];
    if (m->phase != HOLD && now - m->started > 60000)
    {
        co_fault(m, TIMEOUT);
        return;
    }
    if (m->phase == RUN && now - m->last_pc > 100)
    {
        m->phase = BRAKE;
        m->expired = true;
    }
    if (m->mode == PV)
    {
        unsigned j = m->node - 1;
        if (!within(j, (int64_t)a->actual + (m->value > 0 ? 5120 : -5120)))
            m->phase = BRAKE;
        Frame *v = &f[(*n)++];
        *v = (Frame){.id = 0x400 + m->node, .len = 4};
        if (m->phase == RUN)
            putle(v->d, m->value, 4);
        if (m->phase == BRAKE && m->cycles && llabs(a->velocity) <= 2)
            m->phase = HOLD;
    }
    else
    {
        if (m->mode == HM && (a->sw & 0x2000))
        {
            co_fault(m, DRIVE);
            return;
        }
        if (m->phase == RUN && m->cycles && (a->sw & 0x1000))
            m->stream = true;
        if (m->stream && (a->sw & 0x400) && (m->mode == HM || !(a->sw & 0x1000)))
            m->phase = HOLD;
        uint16_t cw = 15;
        if (m->phase == BRAKE || m->halted)
        {
            m->halted = true;
            cw |= 0x100;
        }
        else if (m->phase == RUN && (!m->stream || m->mode == HM))
            cw |= 16;
        f[(*n)++] = control(m->node, cw);
        if (m->phase == BRAKE && m->cycles && llabs(a->velocity) <= 2)
            m->phase = HOLD;
    }
}
void co_tick(Master *m, uint32_t now)
{
    if (m->phase == IDLE || m->phase == FAULT)
        return;
    if (m->phase == SETUP)
    {
        if (now - m->started > 2500 || (m->pending && now - m->pending_at >= 80))
        {
            co_fault(m, TIMEOUT);
            return;
        }
        if (!m->pending)
            configure(m, now);
        if (m->phase != HOLD && m->phase != RUN)
            return;
    }
    uint32_t dt = now - m->last_cycle;
    if (dt < PERIOD_MS)
        return;
    if (dt > PERIOD_MS + 1)
    {
        co_fault(m, LATE);
        return;
    }
    if (m->cycle_sent)
    {
        if ((m->seen1 & m->mask) != m->mask || (m->seen2 & m->mask) != m->mask)
        {
            co_fault(m, FEEDBACK);
            return;
        }
        bool off = true;
        for (unsigned j = 0; j < AXES; j++)
            if (m->mask & (1u << j))
            {
                Axis *a = &m->a[j];
                if ((a->sw & 0x6f) != 0x23)
                    off = false;
                if (m->phase != DISARM && (a->sw & 0x6f) != 0x27)
                {
                    co_fault(m, DRIVE);
                    return;
                }
                if (m->mode == CSP && llabs((int64_t)a->actual - a->ref) > CO_FOLLOW_COUNTS)
                {
                    co_fault(m, FOLLOW);
                    return;
                }
                if (m->mode != HM && !within(j, a->actual))
                {
                    co_fault(m, LIMIT);
                    return;
                }
            }
        if (m->phase == DISARM && off)
        {
            *m = (Master){0};
            return;
        }
    }
    Frame f[AXES + 1];
    unsigned n = 0;
    if (m->phase == DISARM)
    {
        if (now - m->started > 100)
        {
            co_fault(m, TIMEOUT);
            return;
        }
        for (unsigned j = 0; j < AXES; j++)
            if (m->mask & (1u << j))
                f[n++] = control(j + 1, 7);
    }
    else if (m->mode == CSP)
        csp(m, f, &n);
    else
        profile(m, f, &n, now);
    if (m->phase == FAULT)
        return;
    f[n++] = (Frame){.id = 0x80};
    m->seen1 = m->seen2 = 0;
    m->cycle_sent = true;
    m->cycles++;
    m->last_cycle = now;
    send_frames(m, f, n);
}
