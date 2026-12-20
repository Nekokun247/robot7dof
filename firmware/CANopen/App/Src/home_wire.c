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
#if CO_FEEDBACK_WINDOW
_Static_assert(FQ_EPOCHS==PROBE_CYCLES,"T22 trace/probe epoch mismatch");
#endif

/* All operations bounded; no division, allocation or new CAN frames.
 * Includes the first rejected but well-formed TPDO2 in statistics. */
static uint32_t raw_distance(int32_t a,int32_t b)
{
    int64_t d=(int64_t)a-b;
    return (uint32_t)(d<0 ? -d : d);
}

bool hw_feedback(Probe *p,unsigned j,int32_t pos,int32_t vel)
{
    HomeWire *w=&p->wire;
    HwFeedback *s=&w->feedback[j];
    uint32_t drift=raw_distance(pos,p->target[j]);
    if(!s->samples){
        s->pos_min=s->pos_max=pos;
        s->vel_min=s->vel_max=vel;
    } else {
        uint32_t step=raw_distance(pos,s->pos_last);
        if(step>s->max_step) s->max_step=step;
    }
    s->samples++;
    s->pos_last=pos;
    if(pos<s->pos_min) s->pos_min=pos;
    if(pos>s->pos_max) s->pos_max=pos;
    if(vel<s->vel_min) s->vel_min=vel;
    if(vel>s->vel_max) s->vel_max=vel;
    if(drift>s->max_drift) s->max_drift=drift;
    if(vel){
        if(!s->first_nonzero) s->first_nonzero=p->cycles;
        s->last_nonzero=p->cycles;
        if(vel>0) s->positive++; else s->negative++;
        if(++s->run>s->max_run) s->max_run=s->run;
    } else s->run=0;
    bool velocity_stop=vel!=0 && (!w->characterize || vel< -1 || vel>1 ||
                         (w->characterize==1 && (s->run>1 || s->positive+s->negative>HW_CHAR_BUDGET)));
    if(drift>4 || velocity_stop){
        /* Keep old fault bits as raw predicates, including concurrent causes. */
        if(!p->error) w->follow_flags=(drift>4?1u:0u)|(vel?2u:0u);
        return false;
    }
#if CO_FEEDBACK_WINDOW
    if(w->characterize==2 &&
       !fq_sample(&w->qualification,p->cycles,j,(int64_t)pos-p->target[j],vel)){
        probe_fault(p,SEQUENCE,(uint16_t)(0x281+j));
        return false;
    }
#endif
    if(drift>w->max_drift) w->max_drift=(uint16_t)drift;
    return true;
}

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
    if(p->state!=P_DONE && p->state!=P_FAIL) return 0;
    const HomeWire *w=&p->wire;
    if(page>AXES+8u){
#if CO_FEEDBACK_WINDOW
        if(w->characterize==2) return fq_page(&w->qualification,page,out);
#endif
        return 0;
    }
    out[0]=1;
    out[1]=page;
    if(page==8){
        out[2]=w->characterize;
        out[3]=w->characterize==2?0:HW_CHAR_BUDGET;
        out[4]=1; /* max isolated raw magnitude */
        out[5]=w->characterize==2?0:1; /* 0 means not a diagnostic stop */
        return 6;
    }
    if(page>=9){
        const HwFeedback *s=&w->feedback[page-9];
        const uint16_t values[]={s->samples,s->positive,s->negative,s->max_run,
                                 s->first_nonzero,s->last_nonzero};
        const uint32_t raw[]={(uint32_t)s->pos_min,(uint32_t)s->pos_max,
            (uint32_t)s->pos_last,(uint32_t)s->vel_min,(uint32_t)s->vel_max,
            s->max_step,s->max_drift};
        for(unsigned i=0;i<6;i++) putle(out+2+i*2,values[i],2);
        for(unsigned i=0;i<7;i++) putle(out+14+i*4,raw[i],4);
        return 42;
    }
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
