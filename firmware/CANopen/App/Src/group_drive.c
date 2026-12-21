#include "group_drive.h"
#include "commission.h"
#include <stdlib.h>

#if CO_GROUP_BENCH
GroupDrive bench;
enum { CHECK, MODE_W, MODE_R, PERIOD_W, PERIOD_R, EXP_R, POS, VEL,
       SEED_W, SEED_R, VERIFY,
#if CO_GROUP_BENCH == 3
       METHOD, ORIGIN, DIR, SPEED, TIME, AUTO_HOME, FAST, SLOW, PIN_MODE, SYSTEM_DIR, ERROR_CODE,
#endif
#if CO_LOCAL_HOME
       PV_WRITE, PV_READ, PA_WRITE, PA_READ, PD_WRITE, PD_READ,
#endif
       STEPS };
typedef struct { uint16_t index; uint8_t sub, command, reply; } Transfer;
static const Transfer setup[STEPS]={
    {0x6041,0,0x40,0x4b}, {0x6060,0,0x2f,0x60}, {0x6061,0,0x40,0x4f},
    {0x60c2,1,0x2f,0x60}, {0x60c2,1,0x40,0x4f}, {0x60c2,2,0x40,0x4f},
    {0x6064,0,0x40,0x43}, {0x606c,0,0x40,0x43}, {0x607a,0,0x23,0x60},
    {0x607a,0,0x40,0x43}, {0x6041,0,0x40,0x4b},
#if CO_GROUP_BENCH == 3
    {0x6098,0,0x40,0x4f},{0x2004,2,0x40,0x4f},{0x2004,3,0x40,0x4f},
    {0x2004,4,0x40,0x4b},{0x2004,5,0x40,0x43},{0x2004,10,0x40,0x4f},
    {0x6099,1,0x40,0x43},{0x6099,2,0x40,0x43},
    {0x2001,6,0x40,0x4f},{0x2001,9,0x40,0x4f},{0x603f,0,0x40,0x4b},
#if CO_LOCAL_HOME
    {0x6081,0,0x23,0x60},{0x6081,0,0x40,0x43},
    {0x6083,0,0x23,0x60},{0x6083,0,0x40,0x43},
    {0x6084,0,0x23,0x60},{0x6084,0,0x40,0x43},
#endif
#endif
};

#if CO_LOCAL_HOME
static uint32_t profile_value(unsigned j,unsigned index)
{
    return index==0x6081 ? home_legacy[j].offset_rpm*(uint32_t)CO_PP_V_PER_RPM :
                           home_legacy[j].offset_acc_rpm_s*(uint32_t)CO_PP_A_PER_RPM_S;
}
#endif

void drive_start(GroupDrive *g, Probe *p, uint32_t now)
{
    g->started=now;
    g->node=1;
    g->stage=H_CHECK;
    p->state=P_START;
    p->keep=p->since=now;
}

/* Never wait for one drive to acknowledge before disabling the others.
 * Recovery is best effort. Report only fresh disabled 6041 replies after ACK. */
static bool recover(GroupDrive *g, uint32_t now, bool idle, ProbeTx tx)
{
    if (!g->recovery) {
#if CO_GROUP_BENCH == 3
        g->run.homed=0;
        g->run.enabled=0;
#if CO_LOCAL_HOME
        g->run.parked=false;
#endif
        for(unsigned j=0;j<AXES;j++)g->run.zero[j]=0;
#endif
        g->recovery=1;
        g->recovery_at=now;
        g->fault_stage=g->stage;
        g->disabled=0;
        g->pending=false;
    }
    uint32_t elapsed=now-g->recovery_at;
    if (elapsed>=RECOVERY_TIMEOUT_MS || g->disabled==ALL_AXES) {
        g->recovery=14;
        return false;
    }
    if (!idle || g->recovery>12 || (g->recovery>6 && elapsed<30)) return true;
    unsigned node=(g->recovery-1)%AXES+1;
    Frame f={.id=0x600+node,.len=8,.d={0x2b,0x40,0x60}};
    if (g->recovery>6) { f.d[0]=0x40; f.d[1]=0x41; }
    if (tx(&f,false,0)) ++g->recovery;
    return true;
}

bool drive_service(GroupDrive *g, Probe *p, uint32_t now, bool idle, ProbeTx tx)
{
    if (p->state>=P_RESTORE) return false;
    bool expired=now-g->started>=30000u;
#if CO_LOCAL_HOME
    expired=false; /* HOME application timeout is handled with controlled HOLD. */
#elif CO_GROUP_BENCH == 3
    expired=g->run.phase!=HR_HOLD && now-g->started>=500000u;
#endif
    if ((!CO_LOCAL_HOME && now-p->keep>=HOLD_KEEP_MS) || expired)
        probe_fault(p,TIMEOUT,0);
    if (p->error) return recover(g,now,idle,tx);
#if CO_GROUP_BENCH == 3
    if(g->configured){
        hr_slot(&g->run,p,now,idle,tx);
        return p->error!=0;
    }
#endif
    if (g->configured) return false;
    if (now-g->started>=4000 || (g->pending && now-g->sent>=100)) {
        probe_fault(p,TIMEOUT,0x580+g->node);
        return true;
    }
    if (g->pending || !idle || now-g->sent<5) return true;
    const Transfer *t=&setup[g->step];
    Frame f={.id=0x600+g->node,.len=8,.d={t->command,0,0,t->sub}};
    putle(f.d+1,t->index,2);
    if (g->step==MODE_W) f.d[4]=CSP;
    if (g->step==PERIOD_W) f.d[4]=PERIOD_MS;
    if (g->step==SEED_W) putle(f.d+4,(uint32_t)p->target[g->node-1],4);
#if CO_LOCAL_HOME
    if(g->step>=PV_WRITE && t->command==0x23)
        putle(f.d+4,profile_value(g->node-1,t->index),4);
#endif
    g->pending=true;
    g->sent=now;
    if (!tx(&f,false,0)) probe_fault(p,BUS,f.id);
    return true;
}

void drive_sdo(GroupDrive *g, Probe *p, const Frame *f, uint32_t now)
{
    unsigned node=f->id-0x580;
    if (node<1 || node>AXES || f->len!=8) { probe_fault(p,FEEDBACK,f->id); return; }
    unsigned index=getle(f->d+1,2), cmd=f->d[0];
    if (p->error) {
        if (!g->recovery || f->d[3]) return;
        unsigned bit=1u<<(node-1);
        if (index==0x6040 && cmd==0x60 && g->recovery>node) g->ack|=bit;
        if (index==0x6041 && cmd==0x4b && g->recovery>6+node && (g->ack&bit)
            && (f->d[4]&0x4f)==0x40) g->disabled|=bit;
        return;
    }
#if CO_GROUP_BENCH == 3
    if(g->configured){hr_ack(&g->run,p,f);return;}
#endif
    if (!g->pending || node!=g->node || now-g->sent>=100 || g->step>=STEPS) {
        probe_fault(p,FEEDBACK,f->id);
        return;
    }
    const Transfer *t=&setup[g->step];
    if (index!=t->index || f->d[3]!=t->sub || cmd!=t->reply) {
        probe_fault(p,cmd==0x80?SDO_ABORT:FEEDBACK,f->id);
        return;
    }
    unsigned j=node-1;
    int32_t q=(int32_t)getle(f->d+4,4);
    if (((g->step==CHECK || g->step==VERIFY) && (f->d[4]&0x4f)!=0x40) ||
        (g->step==MODE_R && f->d[4]!=CSP) || (g->step==PERIOD_R && f->d[4]!=10) ||
        (g->step==EXP_R && f->d[4]!=0xfd) || (g->step==VEL && q && !CO_LOCAL_HOME) ||
        (g->step==SEED_R && q!=p->target[j])) {
        probe_fault(p,DRIVE,f->id);
        return;
    }
#if CO_GROUP_BENCH == 3
    if(g->step>VERIFY){
        uint32_t v=getle(f->d+4,cmd==0x4f?1:cmd==0x4b?2:4);
        bool valid;
#if CO_LOCAL_HOME
        if(g->step>=PV_WRITE)
            valid=cmd==0x60 || v==profile_value(j,index);
        else
#endif
            valid=hr_setup(&g->run,j,index,t->sub,v);
        if(!valid){
#if CO_LOCAL_HOME
            /* A homing-only mismatch must not disable a valid CSP hold.
             * Actual drive error or offline automatic HOME remains a
             * boot interlock. Do not silently overwrite saved settings. */
            if(index!=0x603f && !(index==0x2004 && t->sub==10)){
                if(!g->run.config_bad){
                    g->run.config_node=j+1;g->run.config_index=index;
                    g->run.config_sub=t->sub;g->run.config_value=v;
                }
                g->run.config_bad|=1u<<j;
            } else
#endif
            {probe_fault(p,INTERLOCK,f->id);return;}
        }
    }
#endif
    if (g->step==POS) {
        if ((CO_GROUP_BENCH!=3 && !motion_reference_ok(node,q,-1)) ||
            (!CO_LOCAL_HOME && llabs((int64_t)q-p->target[j])>MOTION_ENDPOINT_ERROR)) {
            probe_fault(p,LIMIT,f->id);
            return;
        }
        p->target[j]=q;
        Hold *h=&g->axis[j];
        h->node=node;
        h->ref=h->position=q;
        h->profile=PROFILE_QUINTIC;
        h->direction=-1;
    }
    g->pending=false;
#if CO_LOCAL_HOME
    if(g->step==ERROR_CODE && (!CO_PP_V_PER_RPM || !CO_PP_A_PER_RPM_S)){
        if(!g->run.config_bad){
            g->run.config_node=j+1;
            g->run.config_index=!CO_PP_V_PER_RPM?0x6081:0x6083;
        }
        g->run.config_bad|=1u<<j;
        g->step=PD_READ;
    }
#endif
    if (++g->step==STEPS) {
        g->step=0;
        if (++g->node>AXES) {
            g->configured=true;
            g->stage=H_STATUS_R;
            p->since=now;
        }
    }
}

static void change(GroupDrive *g, uint8_t stage)
{
    g->stage=stage;
    g->age=0;
    g->reached=0;
}

uint8_t drive_control(uint8_t stage)
{
    switch(stage) {
    case H_SHUT: case H_READY: return 6;
    case H_SWITCH: case H_DISABLE: return 7;
    case H_ENABLE: case H_HOLD: case H_SESSION_HOLD: return 15;
    default: return 0;
    }
}

/* Invoked only after the transport validates all 12 frames for this epoch.
 * Keep the entire group at the same controlword until all six acknowledge. */
bool drive_step(GroupDrive *g, Probe *p, uint32_t now)
{
#if CO_GROUP_BENCH != 3
    (void)now;
#endif
    if (!p->cycles) { p->control=0; return false; }
#if CO_GROUP_BENCH == 3
    if(g->stage==H_SESSION_HOLD){
        if(!hr_step(&g->run,p,now)) return true;
        if(g->run.phase==HR_HOLD){
            if(g->held<UINT16_MAX) ++g->held;
            if(!CO_LOCAL_HOME && g->stop) change(g,H_DISABLE);
        }
        p->control=drive_control(g->stage);
        return false;
    }
#endif
    unsigned ready=0;
#if CO_LOCAL_HOME
    uint8_t waiting_node=0, moving_node=0;
    /* Operation is still disabled throughout these stages. Targets may
     * only be reseeded here, never after the first Enable Operation PDO. */
    const bool pre_enable=g->stage==H_STATUS_R || g->stage==H_SHUT ||
                          g->stage==H_SWITCH;
#endif
    uint8_t expected=0x40, previous=0x40;
    switch(g->stage) {
    case H_STATUS_R: break;
    case H_SHUT: expected=0x21; break;
    case H_SWITCH: previous=0x21; expected=0x23; break;
    case H_ENABLE: previous=0x23; expected=0x27; break;
    case H_HOLD: case H_SESSION_HOLD: previous=expected=0x27; break;
    case H_DISABLE: previous=0x27; expected=0x23; break;
    case H_READY: previous=0x23; expected=0x21; break;
    case H_VOLTAGE: previous=0x21; break;
    case H_POST_DISABLE: break;
    default: probe_fault(p,SEQUENCE,0); return true;
    }
    for (unsigned j=0;j<AXES;j++) {
        Hold *h=&g->axis[j];
        unsigned sw=p->sw[j]&0x6f;
#if CO_GROUP_BENCH == 3
        if(!(installed_mask&(1u<<j))){
            if(sw!=0x40){probe_fault(p,DRIVE,0x181+j);return true;}
            ready++;
        } else
#endif
        if (sw==expected) {
            ready++;
            g->reached|=1u<<j;
        } else if (sw!=previous || (g->reached&(1u<<j))) {
            probe_fault(p,DRIVE,0x181+j);
            return true;
        }
#if CO_LOCAL_HOME
        else if(!waiting_node) waiting_node=j+1;
#endif
#if CO_GROUP_BENCH == 3
        if(g->run.mode[j]!=CSP ||
#if CO_LOCAL_HOME
           (!pre_enable && llabs((int64_t)p->actual[j]-p->target[j])>CO_FOLLOW_COUNTS)
#else
           p->velocity[j] || llabs((int64_t)p->actual[j]-p->target[j])>4
#endif
           ){
            probe_fault(p,FOLLOW,0x281+j);return true;
        }
        if(g->stage==H_POST_DISABLE) h->post_stable++;
#else
        h->stage=g->stage;
        h->sw=p->sw[j];
        h->cycles=p->cycles;
        h->hold_cycles=g->moved;
        hold_sample(h,p->actual[j],p->velocity[j]);
        if (h->error) { probe_fault(p,h->error,0x281+j); return true; }
        if (g->stage!=H_HOLD && g->stage!=H_POST_DISABLE && g->stage!=H_VOLTAGE &&
            llabs((int64_t)h->position-h->sample_target)>MOTION_ENDPOINT_ERROR) {
            probe_fault(p,FOLLOW,0x281+j);
            return true;
        }
        if (g->stage==H_STATUS_R && (p->velocity[j] ||
            llabs((int64_t)h->position-h->ref)>MOTION_STANDSTILL_STEP_COUNTS)) {
            probe_fault(p,FOLLOW,0x281+j);
            return true;
        }
#endif
    }
#if CO_LOCAL_HOME
    if(pre_enable){
        /* drive_step receives a complete, correlated TPDO epoch. Use the
         * measured position instead of the older SDO seed. In Switch On,
         * compare with the previous PDO target (last observed position).
         * Reuse the existing 16-count transition bound as a one-epoch
         * movement check, not a 100 ms standstill test. */
        for(unsigned j=0;j<AXES;j++){
            if(g->stage==H_SWITCH && !moving_node &&
               llabs((int64_t)p->actual[j]-p->target[j])>MOTION_ENDPOINT_ERROR)
                moving_node=j+1;
            p->target[j]=p->actual[j];
        }
    }
#endif
    g->age++;
    if (ready<AXES) {
#if CO_LOCAL_HOME
        if (g->age>=10) probe_fault(p,TIMEOUT,0x180+waiting_node);
#else
        if (g->age>=10) probe_fault(p,TIMEOUT,0);
#endif
        return p->error!=0;
    }
    switch(g->stage) {
    case H_STATUS_R:
#if CO_LOCAL_HOME
        /* T27: proceed after the first valid PDO sample from all axes.
         * Do not require a de-energized arm to hold a fixed encoder count. */
        change(g,H_SHUT);
#else
        if(g->age>=10) change(g,CO_GROUP_BENCH==3?H_SESSION_HOLD:H_SHUT);
#endif
        break;
    case H_SHUT: change(g,H_SWITCH); break;
    case H_SWITCH:
#if CO_LOCAL_HOME
        /* All drives now acknowledge Switched On (operation disabled).
         * Keep the target seeded at actual while a large step is observed,
         * but retain the existing bounded transition deadline. */
        if(moving_node){
            if(g->age>=10) probe_fault(p,FOLLOW,0x280+moving_node);
            if(p->error)return true;
            break;
        }
        /* Freeze all six targets before sending 0x000F. Never follow
         * position feedback once any drive can execute that target.
         * H_ENABLE uses the same following bound as operational HOLD. */
#endif
        change(g,H_ENABLE);
        break;
    case H_ENABLE:
#if CO_LOCAL_HOME
        g->run.enabled=ALL_AXES;
#endif
        change(g,H_SESSION_HOLD);
        break;
    case H_SESSION_HOLD:
        g->held++;
        if (!g->stop && CO_GROUP_BENCH==2 && !g->moved && g->age>=200) change(g,H_HOLD);
        else if (g->age>=300 || (g->stop && g->age>=100)) change(g,H_DISABLE);
        break;
    case H_HOLD:
        if (g->stop) {
            for (unsigned j=0;j<AXES;j++) hold_brake_next(&g->axis[j],0);
            if (g->axis[0].stage==H_SESSION_HOLD) change(g,H_SESSION_HOLD);
        } else if (++g->moved==MOTION_QUINTIC_CYCLES) change(g,H_SESSION_HOLD);
        break;
    case H_DISABLE: change(g,H_READY); break;
    case H_READY:
        for (unsigned j=0;j<AXES;j++) g->axis[j].pre_disable_q=p->actual[j];
        change(g,H_VOLTAGE);
        break;
    case H_VOLTAGE: change(g,H_POST_DISABLE); break;
    case H_POST_DISABLE:
        if (g->age>=POST_CYCLES) {
            for (unsigned j=0;j<AXES;j++)
                if (g->axis[j].post_stable<POST_STABLE_CYCLES) {
                    probe_fault(p,POST_UNSTABLE,0x281+j);
                    return true;
                }
            g->disabled=ALL_AXES;
            g->finished=true;
            return true;
        }
        break;
    default: probe_fault(p,SEQUENCE,0); return true;
    }
    p->control=drive_control(g->stage);
#if CO_GROUP_BENCH == 3
    return false;
#endif
    for (unsigned j=0;j<AXES;j++) {
        Hold *h=&g->axis[j];
        h->stage=g->stage;
        h->hold_cycles=g->moved;
        int32_t q=hold_target(h);
        if (llabs((int64_t)q-p->target[j])>1) { probe_fault(p,LIMIT,0x301+j); return true; }
        p->target[j]=q;
    }
    return false;
}

uint8_t drive_report(const GroupDrive *g, const Probe *p, uint8_t *out)
{
    uint8_t *q=out;
    *q++=CO_LOCAL_HOME?4:CO_GROUP_BENCH;
#if CO_GROUP_BENCH == 3
    *q++=g->stage;
    *q++=installed_mask;*q++=g->run.homed;*q++=g->run.phase;*q++=g->run.axis+1;
    *q++=g->disabled;*q++=g->finished;
    putle(q,g->held,2);q+=2;
    for(unsigned j=0;j<AXES;j++){putle(q,(uint32_t)g->run.zero[j],4);q+=4;}
    *q++=hr_valid();
    return q-out;
#endif
    *q++=g->stage;
    *q++=g->node;
    *q++=g->step;
    *q++=g->disabled;
    *q++=g->ack;
    *q++=g->finished;
    *q++=g->fault_stage;
    putle(q,g->held,2); q+=2;
    putle(q,g->moved,2); q+=2;
    for (unsigned j=0;j<AXES;j++) {
        const Hold *h=&g->axis[j];
        putle(q,h->peak_tracking,4); q+=4;
        putle(q,h->session_peak_hold_error,4); q+=4;
        putle(q,h->post_peak_drift,4); q+=4;
    }
    *q++=g->stop;
    *q++=p->control;
    return q-out;
}
#endif
