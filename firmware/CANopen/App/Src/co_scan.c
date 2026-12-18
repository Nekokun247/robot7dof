#include "co_scan.h"

const ScanObject scan_objects[SCAN_OBJECTS] = {
    {0x1000,0,4}, {0x1017,0,2},
    {0x1018,1,4}, {0x1018,2,4}, {0x1018,3,4}, {0x1018,4,4},
    {0x6041,0,2}, {0x6061,0,1}, {0x6064,0,4}, {0x606c,0,4},
    {0x60c2,1,1}, {0x60c2,2,1}, {0x2002,5,2},
    {0x1400,1,4}, {0x1400,2,1}, {0x1401,1,4}, {0x1401,2,1},
    {0x1402,1,4}, {0x1402,2,1}, {0x1800,1,4}, {0x1800,2,1},
    {0x1801,1,4}, {0x1801,2,1},
    {0x1600,0,1}, {0x1600,1,4}, {0x1601,0,1}, {0x1601,1,4}, {0x1601,2,4},
    {0x1602,0,1}, {0x1602,1,4}, {0x1a00,0,1}, {0x1a00,1,4}, {0x1a00,2,4},
    {0x1a01,0,1}, {0x1a01,1,4}, {0x1a01,2,4},
};

bool scan_read_frame(const Frame *f)
{
    if (f->id < 0x601 || f->id > 0x606 || f->len != 8 ||
        f->d[0] != 0x40 || getle(f->d + 4, 4) != 0)
        return false;
    for (unsigned i = 0; i < SCAN_OBJECTS; ++i)
        if (getle(f->d + 1, 2) == scan_objects[i].index && f->d[3] == scan_objects[i].sub)
            return true;
    return false;
}

bool scan_start(Scan *s, uint32_t now)
{
    /* One scan per boot prevents late replies from a previous pass matching a new one. */
    if (s->state != SCAN_IDLE)
        return false;
    s->state = SCAN_RUNNING;
    s->last_send = now - SCAN_INTERVAL_MS;
    return true;
}

uint16_t scan_ok_count(const Scan *s)
{
    uint16_t count=0;
    for(unsigned j=0;j<AXES;j++)
        for(unsigned i=0;i<SCAN_OBJECTS;i++)
            if(s->result[j][i].status==SCAN_OK) count++;
    return count;
}

static void finish(Scan *s, uint8_t status, uint32_t value, uint32_t now)
{
    s->result[s->node][s->object] = (ScanEntry){value, status};
    s->pending = false;
    if (++s->object == SCAN_OBJECTS) {
        s->object = 0;
        if (++s->node == AXES) {
            s->state = SCAN_DONE;
            s->completed_at = now;
        }
    }
}

static void halt(Scan *s, uint32_t now)
{
    s->result[s->node][s->object].status = SCAN_BUS;
    s->pending = false;
    s->state = SCAN_ABORTED;
    s->completed_at = now;
}

void scan_tick(Scan *s, uint32_t now, bool bus_fault, bool (*send)(const Frame *, unsigned))
{
    if (s->state != SCAN_RUNNING)
        return;
    if (bus_fault) {
        halt(s, now);
        return;
    }
    if (s->pending) {
        if (now - s->sent_at >= SCAN_TIMEOUT_MS)
            finish(s, SCAN_TIMEOUT, 0, now);
        return;
    }
    if (now - s->last_send < SCAN_INTERVAL_MS)
        return;
    const ScanObject *o = &scan_objects[s->object];
    Frame f = {.id = 0x601 + s->node, .len = 8, .d = {0x40}};
    putle(f.d + 1, o->index, 2);
    f.d[3] = o->sub;
    if (!send(&f, 1)) {
        halt(s, now);
        return;
    }
    s->last_send = s->sent_at = now;
    s->pending = true;
}

void scan_rx(Scan *s, const Frame *f, uint32_t now)
{
    if (s->state != SCAN_RUNNING || !s->pending ||
        now - s->sent_at >= SCAN_TIMEOUT_MS ||
        f->id != 0x581 + s->node || f->len != 8)
        return;
    const ScanObject *o = &scan_objects[s->object];
    if (getle(f->d + 1, 2) != o->index || f->d[3] != o->sub)
        return;
    if (f->d[0] == 0x80)
        finish(s, SCAN_SDO_ABORT, getle(f->d + 4, 4), now);
    else if (f->d[0] == 0x43 + 4 * (4 - o->size))
        finish(s, SCAN_OK, getle(f->d + 4, o->size), now);
    else
        finish(s, SCAN_FORMAT, f->d[0], now);
}
