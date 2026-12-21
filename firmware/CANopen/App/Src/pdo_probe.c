#include "pdo_probe.h"
#include "group_drive.h"
#include "traj_shadow.h"

void probe_fault(Probe *p, uint8_t why, uint16_t id)
{
    if (!p->error) {
        p->failed_state=p->state;
        p->error=why;
        p->fault_id=id;
#if CO_CSP_MODEL
        p->failed_phase=p->phase;
        p->fault_cycle=p->cycles;
#endif
    }
}

static void send_axis(Probe *p, ProbeTx tx)
{
    /* At most one outstanding frame. T10 always leaves both controlword bytes zero. */
    if (p->sent>=AXES) { probe_fault(p,SEQUENCE,0); return; }
    Frame f={.id=0x301+p->sent,.len=6};
    putle(f.d,(uint32_t)p->target[p->sent],4);
#if CO_GROUP_BENCH
#if CO_GROUP_BENCH == 3
    if(!bench.configured || p->error || p->control!=drive_control(bench.stage)){
        probe_fault(p,INTERLOCK,f.id);return;
    }
#if CO_LOCAL_HOME
    f.d[4]=bench.stage==H_SESSION_HOLD?hr_control(&bench.run,p->sent,p->control):p->control;
    if(bench.stage==H_SESSION_HOLD && bench.run.axis==p->sent &&
       bench.run.phase==HR_CANCEL && bench.run.mode[p->sent]==PP)
        f.d[5]=1; /* PP Halt, controlword bit 8 */
#else
    f.d[4]=hr_control(&bench.run,p->sent,p->control);
#endif
#else
    if (!bench.configured || p->error || p->control!=drive_control(bench.stage) ||
        (CO_GROUP_BENCH==1 && p->target[p->sent]!=bench.axis[p->sent].ref) ||
        p->target[p->sent]!=hold_target(&bench.axis[p->sent])) {
        probe_fault(p,INTERLOCK,f.id);
        return;
    }
    f.d[4]=p->control;
#endif
#endif
    if (!tx(&f,true,(uint8_t)p->cycles)) probe_fault(p,BUS,f.id);
}

static void restore(Probe *p, uint32_t now)
{
    p->state=P_RESTORE;
    p->since=now;
    p->sent=0;
    p->heartbeat=0;
}

void probe_tick(Probe *p, uint32_t now, uint32_t anchor, bool healthy, bool idle, ProbeTx tx)
{
    if (p->state==P_IDLE || p->state>=P_DONE) return;
    if (!healthy) probe_fault(p,BUS,0);
#if CO_GROUP_BENCH
    if (drive_service(&bench,p,now,idle,tx)) return;
#endif
    if (p->state<P_RESTORE) {
        if (!CO_LOCAL_HOME && now-p->keep>=500) probe_fault(p,TIMEOUT,0);
        if (p->error) restore(p,now);
    }
    if (p->state!=P_RUN && now-p->since>=2500) {
        probe_fault(p,TIMEOUT,0);
        if (p->state>=P_RESTORE) { p->state=P_FAIL; return; }
#if CO_GROUP_BENCH
        return;
#endif
        restore(p,now);
    }
    if (p->state==P_START || p->state==P_RESTORE) {
        if (!idle) return;
        bool start=p->state==P_START;
        if (p->sent<AXES) {
            Frame nmt={.id=0,.len=2,.d={start?1:0x80,p->sent+1}};
            if (tx(&nmt,false,0)) p->sent++;
            else {
                probe_fault(p,BUS,0);
                if (!start) p->state=P_FAIL;
            }
        } else {
            p->heartbeat=0;
            p->state=start?P_OPERATIONAL:P_PREOP;
            p->since=now;
        }
        return;
    }
    if (p->state==P_PREOP) {
        if (p->heartbeat==ALL_AXES) {
            p->restored=true;
            p->state=p->error?P_FAIL:P_DONE;
        }
        return;
    }
    if (p->state==P_OPERATIONAL) {
        if (p->heartbeat!=ALL_AXES) return;
        p->state=P_RUN;
        p->next=now;
    }
#if CO_HOME_WIRE
    hw_service(p,now,idle,tx);
    if(p->error) return;
#endif
    if ((int32_t)(now-p->next)<0) return;
    if (p->next!=now || !idle) { probe_fault(p,LATE,0); return; }
    if (p->cycles) {
        if (p->phase!=P_FEEDBACK || p->rx1!=ALL_AXES || p->rx2!=ALL_AXES) {
            probe_fault(p,FEEDBACK,0);
            return;
        }
#if CO_FEEDBACK_WINDOW
        if(p->wire.characterize==2 && !fq_commit(&p->wire.qualification,p->cycles)){
            probe_fault(p,SEQUENCE,0);return;
        }
#endif
        p->paired++;
#if CO_TRAJ_SHADOW
        if (!shadow_tick(&shadow)) { probe_fault(p,SEQUENCE,0); return; }
#endif
    }
#if CO_GROUP_BENCH
    if (drive_step(&bench,p,now)) {
        if (!p->error && bench.finished) restore(p,now);
        return;
    }
#else
    if (p->cycles==PROBE_CYCLES) {
#if CO_TRAJ_SHADOW
        if (shadow.state!=SH_DONE) {
            shadow_abort(&shadow,SH_INCOMPLETE);
            probe_fault(p,SEQUENCE,0);
        }
#endif
        restore(p,now);
        return;
    }
#endif
    p->next+=PERIOD_MS;
    p->cycles++;
    p->sent=p->rx1=p->rx2=0;
    p->phase=P_BURST;
    p->due=anchor+GROUP_LEAD_US;
    send_axis(p,tx);
}

void probe_compare(Probe *p, uint32_t us, bool idle, ProbeTx tx)
{
    if (p->state!=P_RUN || p->error) return;
    uint32_t late=us-p->due;
    if (p->phase!=P_BURST || p->sent!=AXES || !idle || late>SYNC_COMPARE_LATE_US) {
        probe_fault(p,LATE,0x80);
        return;
    }
    if (late>p->max_late) p->max_late=late;
    p->phase=P_SYNC;
    Frame sync={.id=0x80};
    if (!tx(&sync,true,(uint8_t)p->cycles)) probe_fault(p,BUS,0x80);
}

void probe_event(Probe *p, uint16_t id, uint8_t len, uint8_t marker, uint16_t stamp,
                 uint32_t us, SyncStats *stats, ProbeTx tx)
{
    if (p->error) return;
    if (p->state!=P_RUN || marker!=(uint8_t)p->cycles) { probe_fault(p,SEQUENCE,id); return; }
#if CO_HOME_WIRE
    if(id>=0x601 && id<=0x606){hw_event(p,id,len,stamp);return;}
#endif
    if (p->phase==P_BURST && p->sent<AXES && id==0x301+p->sent && len==6) {
        uint32_t remaining=p->due-us;
        if (remaining<GROUP_GUARD_US || remaining>GROUP_LEAD_US) {
            probe_fault(p,LATE,id);
            return;
        }
        if (p->sent) {
            uint32_t spacing=(uint16_t)(stamp-p->last)*2u;
            if (!spacing || spacing>GROUP_LEAD_US) {
                probe_fault(p,SEQUENCE,id);
                return;
            }
        } else p->first=stamp;
        p->last=stamp;
        p->rpdo++;
        if (++p->sent<AXES) send_axis(p,tx);
        return;
    }
    if (p->phase!=P_SYNC || id!=0x80 || len) { probe_fault(p,FEEDBACK,id); return; }
#if CO_CSP_MODEL
    uint32_t previous_periods=stats->periods;
    uint16_t previous_stamp=stats->previous_stamp;
#endif
    sync_observe(stats,stamp,us);
    uint32_t gap=(uint16_t)(stamp-p->last)*2u;
    uint32_t span=(uint16_t)(stamp-p->first)*2u;
    /* A frame already on the wire can defer SYNC even with highest
     * priority. Local operation permits one classical CAN frame of
     * arbitration delay at 500 kbit/s. Keep the RPDO guard and feedback
     * deadlines, and retain the tighter diagnostic thresholds. */
    const unsigned arbitration=CO_LOCAL_HOME?270u:0u;
    if (span>GROUP_LEAD_US+100+arbitration || gap<GROUP_GUARD_US || gap>=span ||
        stats->excluded || (stats->periods && (stats->min_us+arbitration<SYNC_PERIOD_MIN_US ||
        stats->max_us>SYNC_PERIOD_MAX_US+arbitration))) {
#if CO_CSP_MODEL
        if (stats->periods!=previous_periods)
            p->fault_period_us=(uint32_t)(uint16_t)(stamp-previous_stamp)*2u;
#endif
        probe_fault(p,LATE,id);
        return;
    }
    if (!p->min_gap || gap<p->min_gap) p->min_gap=gap;
    if (span>p->max_span) p->max_span=span;
#if CO_HOME_WIRE
    p->wire.last_pdo=0;
#endif
    p->stamp=stamp;
    p->phase=P_FEEDBACK;
}

static void process_rx(Probe *p, const Frame *f, uint16_t stamp)
{
    unsigned id=f->id, node=id & 127u, base=id-node;
    if (id==0 || id==0x80) { probe_fault(p,INTERLOCK,id); return; }
#if CO_HOME_WIRE
    if(p->error && p->state<P_RESTORE) return;
    if(!node || node>AXES || (base!=0x700 && base!=0x180 && base!=0x280 && base!=0x580)){
        probe_fault(p,INTERLOCK,id);return;
    }
    if(base==0x580){hw_receive(p,f,stamp);return;}
#endif
    if (!node || node>AXES) return;
    unsigned j=node-1, bit=1u<<j;
    if (base==0x700) {
        if (f->len!=1 || (f->d[0]!=5 && f->d[0]!=127)) { probe_fault(p,DRIVE,id); return; }
        if (p->state==P_RUN && f->d[0]!=5) probe_fault(p,DRIVE,id);
        if (p->state==P_OPERATIONAL || p->state==P_PREOP) {
            if (f->d[0]==(p->state==P_PREOP?127:5)) p->heartbeat|=bit;
            else p->heartbeat&=~bit;
        }
        return;
    }
#if CO_GROUP_BENCH
    if (base==0x500 || base==0x380 || base==0x480) {
        probe_fault(p,INTERLOCK,id);
        return;
    }
#endif
    if (base==0x80 || base==0x600 || base==0x200 || base==0x300 || base==0x400) {
        probe_fault(p,INTERLOCK,id);
        return;
    }
    if (base!=0x180 && base!=0x280) return;
    uint32_t age=(uint16_t)(stamp-p->stamp)*2u;
    if (p->state!=P_RUN || p->phase!=P_FEEDBACK || !age || age>=10000-GROUP_LEAD_US) {
        probe_fault(p,FEEDBACK,id);
        return;
    }
#if CO_HOME_WIRE
    if(age<=p->wire.last_pdo){probe_fault(p,FEEDBACK,id);return;}
    p->wire.last_pdo=age;
#endif
    if (age>p->max_feedback) p->max_feedback=age;
    if (base==0x180) {
        if (f->len!=3 || (p->rx1&bit)) { probe_fault(p,FEEDBACK,id); return; }
        p->sw[j]=getle(f->d,2);
#if CO_HOME_WIRE
        if(f->d[2]!=CSP){probe_fault(p,MODE_ERROR,id);return;}
#endif
#if CO_GROUP_BENCH
#if CO_GROUP_BENCH == 3
        bench.run.mode[j]=f->d[2];
        #if CO_LOCAL_HOME
        /* HM bit 13 is the homing result, not necessarily a CiA 402
         * fault. Let the local owner abort HOME while retaining CSP. */
        if((p->sw[j]&8) || ((p->sw[j]&0x2000) &&
           !(f->d[2]==HM && j==bench.run.axis && bench.run.phase!=HR_IDLE && bench.run.phase!=HR_HOLD)) ||
           (f->d[2]!=CSP && f->d[2]!=HM &&
            !(f->d[2]==PP && j==bench.run.axis && bench.run.phase!=HR_IDLE && bench.run.phase!=HR_HOLD))) probe_fault(p,DRIVE,id);
#else
        if((p->sw[j]&0x2008) || (f->d[2]!=CSP && f->d[2]!=HM)) probe_fault(p,DRIVE,id);
#endif
#else
        if (f->d[2]!=CSP || (p->sw[j]&8)) probe_fault(p,DRIVE,id);
#endif
#else
        if ((p->sw[j]&0x4f)!=0x40) probe_fault(p,DRIVE,id);
#endif
        p->rx1|=bit;
    } else {
        if (f->len!=8 || (p->rx2&bit)) { probe_fault(p,FEEDBACK,id); return; }
#if CO_GROUP_BENCH
        p->actual[j]=(int32_t)getle(f->d,4);
        p->velocity[j]=(int32_t)getle(f->d+4,4);
#endif
#if CO_HOME_WIRE
        if(!hw_feedback(p,j,(int32_t)getle(f->d,4),(int32_t)getle(f->d+4,4))){
            probe_fault(p,FOLLOW,id);
            return;
        }
#endif
        p->rx2|=bit;
    }
    if ((p->rx1&p->rx2&bit) && p->pairs[j]<UINT16_MAX) p->pairs[j]++;
}

void probe_rx(Probe *p, const Frame *f, uint16_t stamp)
{
#if CO_HOME_WIRE
    uint8_t previous=p->error;
#endif
    process_rx(p,f,stamp);
#if CO_HOME_WIRE
    if (!previous && p->error) {
        HomeWire *w=&p->wire;
        w->fault_rx=1;
        w->fault_epoch=p->cycles;
        w->fault_stamp=stamp;
        w->fault_frame.id=f->id;
        w->fault_frame.len=f->len;
        for (unsigned i=0;i<f->len && i<8;i++) w->fault_frame.d[i]=f->d[i];
        unsigned node=f->id&127u;
        if (node && node<=AXES) {
            unsigned j=node-1;
            w->fault_target=p->target[j];
            if (p->state==P_RUN && p->phase==P_FEEDBACK && (p->rx1&(1u<<j))) {
                w->fault_sw_valid=1;
                w->fault_sw=p->sw[j];
            }
        }
    }
#endif
}

uint8_t probe_pack(const Probe *p, const SyncStats *stats, uint8_t *out)
{
    uint8_t head[]={p->state,p->error,p->failed_state,p->phase,p->restored,p->rx1,p->rx2,p->heartbeat};
    unsigned n=0;
    for (unsigned i=0;i<sizeof head;i++) out[n++]=head[i];
    uint32_t values[]={p->cycles,p->paired,p->rpdo,stats->events,stats->periods,stats->min_us,
        stats->max_us,p->min_gap,p->max_span,p->max_feedback,p->max_late,p->fault_id};
    for (unsigned i=0;i<sizeof values/sizeof values[0];i++,n+=4) putle(out+n,values[i],4);
    for (unsigned j=0;j<AXES;j++,n+=4) {
        putle(out+n,p->pairs[j],2);
        putle(out+n+2,p->sw[j],2);
    }
    return n;
}
