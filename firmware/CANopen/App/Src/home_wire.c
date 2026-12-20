#include "pdo_probe.h"
#if CO_HOME_WIRE
#include "home_upload.h"

/* One unique (index,node) per session. Never retry an ambiguous response.
 * Slots 1,21,...,941 reserve 6 ms from burst start for paired feedback. */
static const ScanObject objects[HW_OBJECTS]={
    {0x6040,0,2},{0x6060,0,1},{0x6061,0,1},{0x6098,0,1},
    {0x6081,0,4},{0x6083,0,4},{0x6084,0,4},{0x603f,0,2}
};
_Static_assert((HW_READS-1)*20+1<=PROBE_CYCLES,"T20 schedule exceeds probe");

/* Final gate before HAL. The restoration path remains available on fault. */
bool hw_allow_tx(Probe *p,const Frame *f,bool event,uint8_t marker,uint16_t can_now)
{
    if(!f->id)
        return !event && f->len==2 && p->sent<AXES && f->d[1]==p->sent+1 &&
            ((p->state==P_START && !p->error && f->d[0]==1) ||
             (p->state==P_RESTORE && f->d[0]==0x80));
    if(!event || p->state!=P_RUN || p->error || marker!=(uint8_t)p->cycles) return false;
    if(f->id==0x80) return p->phase==P_SYNC && !f->len && p->sent==AXES;
    if(p->phase==P_BURST && p->sent<AXES)
        return f->id==0x301+p->sent && f->len==6 && !getle(f->d+4,2) &&
            getle(f->d,4)==(uint32_t)p->target[p->sent];
    HomeWire *w=&p->wire;
    uint32_t age=(uint16_t)(can_now-p->stamp)*2u;
    if(p->phase!=P_FEEDBACK || w->queued>=HW_READS || w->epoch!=p->cycles ||
       p->rx1!=ALL_AXES || p->rx2!=ALL_AXES || w->queued!=w->replies ||
       f->id!=0x601+w->queued%AXES || f->len!=8 || f->d[0]!=0x40 ||
       getle(f->d+1,3)!=objects[w->queued/AXES].index || getle(f->d+4,4) ||
       age<=w->last_pdo || age>=6000u) return false;
    w->queue_age=age;
    return true;
}

void hw_service(Probe *p,uint32_t now,bool idle,ProbeTx tx)
{
    HomeWire *w=&p->wire;
    if(now==p->next){
        if(p->cycles && (p->phase!=P_FEEDBACK || p->rx1!=ALL_AXES || p->rx2!=ALL_AXES)){
            probe_fault(p,FEEDBACK,0);return;
        }
        unsigned due=(p->cycles+19u)/20u;
        if(due>HW_READS) due=HW_READS;
        if(w->replies!=due) probe_fault(p,TIMEOUT,w->request.id);
        return;
    }
    if(now!=p->next-4u || w->queued>=HW_READS || p->cycles!=1u+20u*w->queued) return;
    if(!idle || p->phase!=P_FEEDBACK || p->rx1!=ALL_AXES || p->rx2!=ALL_AXES ||
       w->queued!=w->replies || w->confirmed!=w->queued){
        probe_fault(p,FEEDBACK,0);
        return;
    }
    const ScanObject *o=&objects[w->queued/AXES];
    w->request=home_upload(w->queued%AXES,o->index);
    w->index=o->index;
    w->width=o->size;
    w->epoch=p->cycles;
    w->queue_age=0;
    if(!tx(&w->request,true,(uint8_t)p->cycles)) probe_fault(p,BUS,w->request.id);
    else w->queued++;
}

void hw_event(Probe *p,uint16_t id,uint8_t len,uint16_t stamp)
{
    HomeWire *w=&p->wire;
    uint32_t age=(uint16_t)(stamp-p->stamp)*2u;
    if(p->phase!=P_FEEDBACK || w->epoch!=p->cycles || w->queued!=w->confirmed+1 ||
       id!=w->request.id || len!=8){
        probe_fault(p,SEQUENCE,id);
        return;
    }
    if(!w->queue_age || age<w->queue_age || age<=w->last_pdo || age>=6000u){probe_fault(p,LATE,id);return;}
    w->tx_age=age;
    if(age>w->max_tx) w->max_tx=age;
    w->confirmed++;
}

void hw_receive(Probe *p,const Frame *f,uint16_t stamp)
{
    HomeWire *w=&p->wire;
    uint32_t age=(uint16_t)(stamp-p->stamp)*2u;
    if(p->state!=P_RUN || p->phase!=P_FEEDBACK || w->epoch!=p->cycles ||
       w->confirmed!=w->replies+1 || w->replies>=HW_READS){
        probe_fault(p,SEQUENCE,f->id);
        return;
    }
    if(age<=w->tx_age || age>=PERIOD_MS*1000u-GROUP_LEAD_US){
        probe_fault(p,LATE,f->id);
        return;
    }
    uint32_t v=0;
    uint8_t status=home_decode_upload(&w->request,f,w->width,&v);
    if(status!=OK){
        if(status==SDO_ABORT) w->abort_code=v;
        probe_fault(p,status,f->id);
        return;
    }
    w->values[w->replies%AXES][w->replies/AXES]=v;
    if(age>w->max_rx) w->max_rx=age;
    if(age-w->tx_age>w->max_roundtrip) w->max_roundtrip=age-w->tx_age;
    w->replies++;
    switch(w->index){
    case 0x6040: case 0x603f: if(v) probe_fault(p,DRIVE,f->id);break;
    case 0x6060: case 0x6061: if(v!=CSP) probe_fault(p,MODE_ERROR,f->id);break;
    case 0x6098: if(v!=252) probe_fault(p,INTERLOCK,f->id);break;
    default: if(!v) probe_fault(p,LIMIT,f->id);break;
    }
}

/* Immutable once the existing NMT restore sequence reaches DONE/FAIL. */
uint8_t hw_page(const Probe *p,uint8_t page,uint8_t *out)
{
    if((p->state!=P_DONE && p->state!=P_FAIL) || page>AXES+1u) return 0;
    const HomeWire *w=&p->wire;
    out[0]=1;
    out[1]=page;
    if(page==AXES+1u){
        out[2]=w->fault_rx;
        out[3]=w->follow_flags;
        putle(out+4,w->fault_epoch,2);
        putle(out+6,w->fault_stamp,2);
        putle(out+8,w->fault_frame.id,2);
        out[10]=w->fault_frame.len;
        out[11]=w->fault_sw_valid;
        putle(out+12,w->fault_sw,2);
        putle(out+14,(uint32_t)w->fault_target,4);
        for(unsigned i=0;i<8;i++) out[18+i]=w->fault_frame.d[i];
        return 26;
    }
    if(page){
        for(unsigned i=0;i<HW_OBJECTS;i++) putle(out+2+4*i,w->values[page-1][i],4);
        return 2+4*HW_OBJECTS;
    }
    out[2]=w->queued;
    out[3]=w->confirmed;
    out[4]=w->replies;
    out[5]=p->state;
    putle(out+6,w->epoch,2);
    putle(out+8,w->index,2);
    putle(out+10,w->max_tx,2);
    putle(out+12,w->max_rx,2);
    putle(out+14,w->max_roundtrip,2);
    putle(out+16,w->max_drift,2);
    putle(out+18,w->abort_code,4);
    return 22;
}
#endif
