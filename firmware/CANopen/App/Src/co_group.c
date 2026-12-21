#include "commission.h"
#include "co_group.h"
#include "co_hold.h"

/* A batch cannot reach port_send. Drive controlwords stay zero even in SIL.
 * Times relative to batch start include full frame transmission. */
bool group_plan(GroupBatch *b, uint32_t epoch, const int32_t target[AXES])
{
    if (!epoch || (b->epoch && !b->sealed) || epoch != b->epoch + 1u)
        return false;
    b->epoch = epoch;
    b->sealed = false;
    b->complete = 0;
    for (unsigned j=0; j<AXES; ++j) {
        b->rpdo[j] = (Frame){.id=0x301+j, .len=6};
        putle(b->rpdo[j].d, (uint32_t)target[j], 4);
    }
    return true;
}

bool group_complete(GroupBatch *b, uint32_t epoch, unsigned node, unsigned elapsed_us)
{
    if (!epoch || epoch!=b->epoch || b->sealed || node<1 || node>AXES ||
        elapsed_us>GROUP_LEAD_US-GROUP_GUARD_US) return false;
    unsigned bit=1u<<(node-1);
    if (b->complete & bit) return false;
    b->complete |= bit;
    return true;
}

bool group_seal(GroupBatch *b, uint32_t epoch, unsigned elapsed_us)
{
    if (!epoch || epoch!=b->epoch || b->sealed || b->complete!=ALL_AXES ||
        elapsed_us!=GROUP_LEAD_US) return false;
    b->sync=(Frame){.id=0x80};
    b->sealed=true;
    return true;
}

static void fail(Group *g, uint8_t why)
{
    g->state=G_FAIL;
    g->error=why;
    g->pending=false;
}

void group_rx(Group *g, const Frame *f, uint32_t now)
{
    if (g->state!=G_RUN && g->state!=G_SCAN) return;
#if CO_GROUP_BENCH || CO_HOME_WIRE
    /* No other NMT/SYNC producer or live PDO traffic during preflight. */
    unsigned base=f->id & ~127u;
    if (f->id==0 || f->id==0x80 || (base>=0x180 && base<=0x500)) {
        g->detail=f->id;
        fail(g,INTERLOCK);
        return;
    }
#endif
    if ((f->id>=0x601 && f->id<=0x606) ||
        (f->id>=0x701 && f->id<=0x706 && (f->len!=1 || f->d[0]!=127))) {
        g->node=f->id & 127u;
        g->index=0;
        g->detail=f->id;
        fail(g,INTERLOCK);
        return;
    }
    if (f->id>=0x81 && f->id<=0x86) {
        g->node=f->id-0x80;
        g->index=0;
        fail(g, DRIVE);
        return;
    }
    if (g->state!=G_RUN || f->id<0x581 || f->id>0x586) return;
    uint32_t age=now-g->sent;
    if (!g->pending || f->id!=0x580+g->node || f->len!=8 ||
        getle(f->d+1,2)!=g->index || f->d[3]) { fail(g,FEEDBACK); return; }
    if (age>=PERIOD_MS) { fail(g,TIMEOUT); return; }
    bool status=g->index==0x6041;
    if (f->d[0]!=(status ? 0x4b : 0x43)) {
        g->detail=getle(f->d+4,4);
        fail(g,f->d[0]==0x80 ? SDO_ABORT : FEEDBACK);
        return;
    }
    unsigned j=g->node-1;
    if (status) {
        g->sw[j]=getle(f->d+4,2);
        if ((g->sw[j]&0x4f)!=0x40) { fail(g,DRIVE); return; }
    } else {
        g->position[j]=(int32_t)getle(f->d+4,4);
        int64_t d=(int64_t)g->position[j]-g->seed[j];
        uint32_t distance=(uint32_t)(d<0 ? -d : d);
        if (distance>g->drift[j]) g->drift[j]=distance;
        ++g->samples[j];
    }
    if (age>g->max_ms) g->max_ms=age;
    ++g->replies;
    g->pending=false;
}

void group_tick(Group *g, const Scan *s, uint32_t now, bool healthy,
                bool (*send)(const Frame *, unsigned))
{
    if (g->state!=G_SCAN && g->state!=G_RUN) return;
    if (!healthy) { fail(g,BUS); return; }
    if (g->state==G_SCAN) {
        if (s->state==SCAN_RUNNING) return;
        if (s->state!=SCAN_DONE) { fail(g,BUS); return; }
        for (unsigned j=0;j<AXES;j++) {
            for (unsigned k=0;k<SCAN_OBJECTS;k++) {
                const ScanEntry *e=&s->result[j][k];
                /* Local operation proves standstill from fresh cyclic position samples,
                 * not a single raw velocity value with unverified scaling. */
                bool valid=CO_LOCAL_HOME && scan_objects[k].index==0x606c;
                if (e->status!=SCAN_OK || (!valid && !hold_preflight_value(j+1,k,e->value))) {
                    g->node=j+1;
                    g->index=scan_objects[k].index;
                    g->sub=scan_objects[k].sub;
                    g->detail=e->value;
                    fail(g,e->status==SCAN_OK ? INTERLOCK : FEEDBACK);
                    return;
                }
#if CO_HOME_WIRE
                if(scan_objects[k].index==0x6061 && e->value!=CSP){
                    g->node=j+1;
                    g->index=0x6061;
                    g->detail=e->value;
                    fail(g,MODE_ERROR);
                    return;
                }
#endif
                if (scan_objects[k].index==0x6064) {
                    g->seed[j]=(int32_t)e->value;
                    g->position[j]=g->seed[j];
                }
            }
        }
#if CO_LOCAL_HOME
        /* Boot hold uses the validated OD scan and a fresh seed read in
         * drive setup. The T09 timed diagnostic stays in the bench build. */
        g->state=G_DONE;
        return;
#else
        g->state=G_RUN;
        g->next=now+PERIOD_MS;
#endif
    }
    if ((int32_t)(now-g->next)<0) return;
    if (now!=g->next) { fail(g,LATE); return; }
    if (g->pending) { fail(g,TIMEOUT); return; }
    if (g->cycles==GROUP_CYCLES) { g->state=G_DONE; return; }

    /* Model six worst-case 6-byte frames at 500 kbit/s, one common SYNC.
     * The only live traffic here is one whitelisted SDO upload per slot. */
    uint32_t epoch=g->cycles+1u;
    /* RAM only: common quintic clock, independent signed raw excursions,
     * 512 ticks out, 88 HOLD, 512 back, 88 HOLD. */
    static const int32_t amplitude[AXES]={256,-224,192,-160,128,-96};
    uint32_t k=epoch<=600 ? epoch : epoch<=1112 ? 1112-epoch : 0;
    int32_t offset=(int32_t)motion_offset(PROFILE_QUINTIC,k);
    int32_t target[AXES];
    for (unsigned j=0;j<AXES;j++) {
        int64_t q=(int64_t)g->seed[j]+(amplitude[j]*offset)/(int32_t)MOTION_COUNTS;
        if (q<INT32_MIN || q>INT32_MAX) { g->node=j+1; fail(g,LIMIT); return; }
        target[j]=(int32_t)q;
    }
    if (!group_plan(&g->batch,epoch,target)) { fail(g,SEQUENCE); return; }
    for (unsigned n=1;n<=AXES;n++)
        if (!group_complete(&g->batch,epoch,n,n*230u)) { fail(g,LATE); return; }
    if (!group_seal(&g->batch,epoch,GROUP_LEAD_US)) { fail(g,SEQUENCE); return; }
    g->node=1+g->cycles%AXES;
    g->index=(g->cycles/AXES)%2 ? 0x6064 : 0x6041;
    Frame read={.id=0x600+g->node,.len=8,.d={0x40}};
    putle(read.d+1,g->index,2);
    if (!send(&read,1)) { fail(g,BUS); return; }
    g->sent=now;
    g->pending=true;
    ++g->cycles;
    g->next+=PERIOD_MS;
}

uint8_t group_report(const Group *g, uint8_t *out)
{
    uint8_t *p=out;
    *p++=g->state; *p++=g->error; *p++=g->node; *p++=g->sub;
    putle(p,g->index,2); p+=2;
    putle(p,g->cycles,2); p+=2;
    putle(p,g->replies,2); p+=2;
    putle(p,g->max_ms,2); p+=2;
    for (unsigned j=0;j<AXES;j++) {
        putle(p,g->sw[j],2); p+=2;
        putle(p,g->samples[j],2); p+=2;
        putle(p,(uint32_t)g->position[j],4); p+=4;
        putle(p,g->drift[j],4); p+=4;
    }
    putle(p,g->detail,4); p+=4;
    return (uint8_t)(p-out);
}
