#include "home_audit.h"
#include <string.h>
/* First and last three objects bracket the group inventory. Read by object,
 * across all six nodes, no write, no NMT change, no retries. All OD widths
 * taken from checked-in ZDT-X.eds. Vendor flags are observations only. */
enum { SW0, VEL0, POS0, POS1=33, VEL1, SW1 };
const ScanObject home_audit_objects[HOME_AUDIT_COUNT]={
    {0x6041,0,2},{0x606c,0,4},{0x6064,0,4},
    {0x1018,1,4},{0x1018,2,4},{0x1018,3,4},{0x1018,4,4},
    {0x6502,0,4},{0x6061,0,1},{0x6098,0,1},{0x6099,1,4},{0x6099,2,4},
    {0x2001,5,1},{0x2001,6,1},{0x2001,7,1},{0x2001,8,1},{0x2001,9,1},
    {0x2004,2,1},{0x2004,3,1},{0x2004,4,2},{0x2004,5,4},{0x2004,10,1},
    {0x60fd,0,4},{0x2009,5,1},{0x2009,6,1},{0x605a,0,2},{0x603f,0,2},
    {0x607a,0,4},{0x6080,0,4},{0x2002,5,2},{0x60c2,1,1},{0x60c2,2,1},{0x2004,11,4},
    {0x6064,0,4},{0x606c,0,4},{0x6041,0,2}
};
/* 6063 and both window objects are optional corroborating evidence.
 * The other nine reads are mandatory. Bracket all six axes. */
const ScanObject home_direction_objects[HOME_DIRECTION_COUNT]={
    {0x6041,0,2},{0x606c,0,4},{0x6064,0,4},
    {0x603f,0,2},{0x6061,0,1},{0x2001,9,1},
    {0x6063,0,4},{0x6067,0,4},{0x2002,11,2},
    {0x6064,0,4},{0x606c,0,4},{0x6041,0,2}
};
static unsigned object_count(const HomeAudit *s)
{
    return s->direction?HOME_DIRECTION_COUNT:HOME_AUDIT_COUNT;
}
/* T16 replaces the four T14 identity slots (all zero on installed drives).
 * Keep all other slots, storage and UART page lengths unchanged. */
static const ScanObject preflight_extra[]={
    {0x2003,7,1},{0x6063,0,4},{0x6067,0,4},{0x2002,11,2}
};
/* ABI 4 uses the T16 interlocks and replaces slots 3..6 and 12. */
static const ScanObject transport_extra[]={
    {0x6040,0,2},{0x6081,0,4},{0x6083,0,4},{0x6084,0,4},{0x6060,0,1}
};
static const ScanObject *object_at(const HomeAudit *s,unsigned i)
{
    if(s->transport && i==12) return &transport_extra[4];
    if(s->transport && i>=3 && i<=6) return &transport_extra[i-3];
    if(s->preflight && i>=3 && i<=6) return &preflight_extra[i-3];
    return s->direction?&home_direction_objects[i]:&home_audit_objects[i];
}
static bool optional_direction(unsigned i){return i>=6 && i<=8;}
static void fail(HomeAudit *s,uint8_t why,uint32_t now)
{
    s->state=HA_FAIL;s->reason=why;s->pending=false;s->completed=now;
}
bool home_audit_start(HomeAudit *s,uint32_t now)
{
    if(s->state!=HA_IDLE) return false;
    memset(s,0,sizeof *s);s->state=HA_RUN;s->started=now;
    s->last_send=now-SCAN_INTERVAL_MS;
    return true;
}
bool home_preflight_start(HomeAudit *s,uint32_t now)
{
    if(!home_audit_start(s,now)) return false;
    s->preflight=true;
    return true;
}
bool home_transport_audit_start(HomeAudit *s,uint32_t now)
{
    if(!home_preflight_start(s,now)) return false;
    s->transport=true;
    return true;
}
bool home_audit_start_repeat(HomeAudit *s,uint32_t now)
{
    if(s->state!=HA_IDLE && (s->state!=HA_DONE || !s->repeatable || s->direction || s->aborts)) return false;
    memset(s,0,sizeof *s);s->state=HA_RUN;s->repeatable=true;s->started=now;
    s->last_send=now-SCAN_INTERVAL_MS;return true;
}
bool home_direction_start(HomeAudit *s,uint32_t now)
{
    /* Optional aborts in this profile are explicitly recorded, but do not
     * block another snapshot. A mandatory abort faults the session. */
    if(s->state!=HA_IDLE && (s->state!=HA_DONE || !s->repeatable || !s->direction)) return false;
    memset(s,0,sizeof *s);s->state=HA_RUN;s->repeatable=true;s->direction=true;
    s->started=now;s->last_send=now-SCAN_INTERVAL_MS;return true;
}
bool home_audit_allowed(const HomeAudit *s,const Frame *f)
{
    if(s->state!=HA_RUN || !s->pending || s->object>=object_count(s) || s->node>=AXES)
        return false;
    const ScanObject *o=object_at(s,s->object);
    return f->id==0x601+s->node && f->len==8 && f->d[0]==0x40 &&
        getle(f->d+1,2)==o->index && f->d[3]==o->sub && !getle(f->d+4,4);
}
void home_audit_tick(HomeAudit *s,uint32_t now,bool healthy,bool idle,bool (*send)(const Frame *))
{
    if(s->state==HA_DONE && (s->repeatable || s->preflight)){if(!healthy)fail(s,HOME_AUDIT_INTERLOCK,now);return;}
    if(s->state!=HA_RUN) return;
    if(!healthy){fail(s,HOME_AUDIT_INTERLOCK,now);return;}
    if(now-s->started>=(s->direction?6000u:15000u) || (s->pending && now-s->sent>=SCAN_TIMEOUT_MS)){
        fail(s,HOME_AUDIT_TIMEOUT,now);return;
    }
    if(s->pending || !idle || now-s->last_send<SCAN_INTERVAL_MS) return;
    const ScanObject *o=object_at(s,s->object);
    Frame f={.id=0x601+s->node,.len=8,.d={0x40,0,0,o->sub}};
    putle(f.d+1,o->index,2);
    s->pending=true;s->sent=s->last_send=now;
    if(!send(&f)) fail(s,HOME_AUDIT_BUS,now);
}
void home_audit_rx(HomeAudit *s,const Frame *f,uint32_t now)
{
    if(s->state!=HA_RUN && !(s->state==HA_DONE && (s->repeatable || s->preflight))) return;
    if(f->id==0 || f->id==0x80 || (f->id>=0x601 && f->id<=0x606) ||
        (f->id>=0x181 && f->id<=0x186) || (f->id>=0x281 && f->id<=0x286) ||
        (f->id>=0x201 && f->id<=0x206) || (f->id>=0x301 && f->id<=0x306) ||
        (f->id>=0x401 && f->id<=0x406) || (f->id>=0x81 && f->id<=0x86)) {
        fail(s,HOME_AUDIT_INTERLOCK,now);return;
    }
    if(f->id>=0x701 && f->id<=0x706) {
        if(f->len!=1 || f->d[0]!=127) fail(s,HOME_AUDIT_INTERLOCK,now);
        return;
    }
    if(f->id<0x581 || f->id>0x586){
        if(s->repeatable || s->preflight) fail(s,HOME_AUDIT_INTERLOCK,now);
        return;
    }
    if(!s->pending || now-s->sent>=SCAN_TIMEOUT_MS || f->id!=0x581+s->node || f->len!=8){
        fail(s,HOME_AUDIT_FORMAT,now);return;
    }
    const ScanObject *o=object_at(s,s->object);
    if(getle(f->d+1,2)!=o->index || f->d[3]!=o->sub){fail(s,HOME_AUDIT_FORMAT,now);return;}
    ScanEntry *e=&s->result[s->node][s->object];
    if(f->d[0]==0x80){
        *e=(ScanEntry){getle(f->d+4,4),SCAN_SDO_ABORT};s->aborts++;
        /* Optional inventory objects may be unsupported; bracket evidence may not. */
        if(s->direction?!optional_direction(s->object):(s->object<=POS0 || s->object>=POS1)){fail(s,HOME_AUDIT_FORMAT,now);return;}
    } else if(f->d[0]==0x43+4*(4-o->size)) {
        *e=(ScanEntry){getle(f->d+4,o->size),SCAN_OK};
        unsigned last=object_count(s)-1u;
        if(((s->direction && s->object==3) || (s->preflight && s->object==26)) && e->value){fail(s,HOME_AUDIT_INTERLOCK,now);return;}
        if(((s->object==SW0 || s->object==last) && (e->value&0x6f)!=0x40) ||
           ((s->object==VEL0 || s->object==last-1u) && e->value)){
            fail(s,HOME_AUDIT_MOTION,now);return;
        }
        if(s->object==last-2u){
            int64_t diff=(int64_t)(int32_t)e->value-(int32_t)s->result[s->node][POS0].value;
            if(diff>4 || diff< -4){fail(s,HOME_AUDIT_MOTION,now);return;}
        }
    } else { *e=(ScanEntry){f->d[0],SCAN_FORMAT};fail(s,HOME_AUDIT_FORMAT,now);return; }
    s->replies++;s->pending=false;
    if(++s->node==AXES){
        s->node=0;
        if(++s->object==object_count(s)){s->state=HA_DONE;s->completed=now;}
    }
}
uint8_t home_audit_report(const HomeAudit *s,uint8_t *out)
{
    out[0]=s->transport?4:s->preflight?3:s->direction?2:1;out[1]=s->state;out[2]=s->reason;out[3]=s->node+1;out[4]=s->object;
    out[5]=s->pending;out[6]=(uint8_t)object_count(s);out[7]=AXES;
    putle(out+8,s->replies,2);putle(out+10,s->aborts,2);
    putle(out+12,s->started,4);putle(out+16,s->completed,4);
    return 20;
}
uint8_t home_audit_page(const HomeAudit *s,uint8_t node,uint8_t page,uint8_t *out)
{
    unsigned first=(unsigned)page*HOME_AUDIT_PAGE;
    if((s->state!=HA_DONE && s->state!=HA_FAIL) || node<1 || node>AXES || first>=object_count(s)) return 0;
    unsigned n=object_count(s)-first;
    if(n>HOME_AUDIT_PAGE) n=HOME_AUDIT_PAGE;
    out[0]=s->transport?4:s->preflight?3:s->direction?2:1;out[1]=node;out[2]=page;out[3]=(uint8_t)n;
    for(unsigned i=0;i<n;i++){
        const ScanObject *o=object_at(s,first+i);const ScanEntry *e=&s->result[node-1][first+i];
        uint8_t *p=out+4+9*i;putle(p,o->index,2);p[2]=o->sub;p[3]=o->size;p[4]=e->status;putle(p+5,e->value,4);
    }
    return (uint8_t)(4+9*n);
}
