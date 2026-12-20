#include "home_transport.h"
#if defined(T18_SIL) || CO_HOME_AUDIT
#include "co_group.h"
#include "sync_slot.h"
#include <string.h>

enum Step { IDLE_STEP, METHOD, VELOCITY, ACCEL, DECEL, CHANGE, DISPLAY, TARGET, CONTROL, HT_TRACK };
static bool fail(HomeTransport *t,uint8_t why)
{
    if(!t->error){
        t->error=why;
        t->pending=false;
        t->controller.stop_required=true;
        t->controller.home.homed=0;
        t->controller.state=HC_FAULT;
        t->controller.csp.state=SS_FAULT;
    }
    return false;
}

bool ht_open(HomeTransport *t,const HcConfig *cfg,const HcInput *start,const HtProfile profile[AXES])
{
    if(!t || t->error || t->controller.state!=HC_IDLE) return false;
    if(!profile) return fail(t,HT_CONFIG);
    for(unsigned j=0;j<AXES;j++){
        const HtProfile *p=&profile[j];
        if(!p->velocity || !p->accel || !p->decel || p->motor_rpm!=home_legacy[j].offset_rpm ||
           p->motor_acc!=home_legacy[j].offset_acc_rpm_s) return fail(t,HT_CONFIG);
    }
    if(!hc_open(&t->controller,cfg,start)) return fail(t,HT_POLICY);
    memcpy(t->profile,profile,sizeof t->profile);
    t->batch.session=start->session;
    t->batch.epoch=start->drive.feedback.epoch;
    return true;
}

static void read_od(HomeTransport *t,unsigned j,uint16_t index,uint8_t width,uint32_t expected)
{
    t->batch.sdo=(Frame){.id=0x601+j,.len=8,.d={0x40}};
    putle(t->batch.sdo.d+1,index,2);
    t->width=width;
    t->expected=expected;
}

static bool plan(HomeTransport *t,const HcRequest *r)
{
    unsigned j=r->intent.node-1u;
    if(j>=AXES || r->session!=t->batch.session) return fail(t,HT_ORDER);
    const HtProfile *p=&t->profile[j];
    if(r->generation!=t->generation){
        if(r->generation!=t->generation+1u) return fail(t,HT_ORDER);
        t->generation=r->generation;
        switch(r->phase){
        case HC_HM_ARM: t->stage=METHOD;break;
        case HC_PP_ARM:
            if(p->motor_rpm!=r->intent.rpm || p->motor_acc!=r->intent.acc_rpm_s)
                return fail(t,HT_CONFIG);
            t->stage=VELOCITY;break;
        case HC_SEED: t->stage=CHANGE;break;
        case HC_HM_START: case HC_PP_START: case HC_PP_RELEASE: t->stage=CONTROL;break;
        default:return fail(t,HT_ORDER);
        }
    }
    /* Bit 4 stays low across every mode change. Seed before switching to CSP.
     * Profile units are never inferred from RPM. Read only, reject mismatch. */
    Frame *axis=&t->batch.rpdo[j];
    if(r->mode!=HM) putle(axis->d,(uint32_t)r->intent.target,4);
    putle(axis->d+4,t->stage<=DISPLAY?15:r->control,2);
    switch(t->stage){
    case METHOD: read_od(t,j,0x6098,1,(uint8_t)r->intent.method);break;
    case VELOCITY: read_od(t,j,0x6081,4,p->velocity);break;
    case ACCEL: read_od(t,j,0x6083,4,p->accel);break;
    case DECEL: read_od(t,j,0x6084,4,p->decel);break;
    case CHANGE:
        t->batch.sdo=(Frame){.id=0x601+j,.len=8,.d={0x2f,0x60,0x60,0,r->mode}};
        break;
    case DISPLAY: read_od(t,j,0x6061,1,r->mode);break;
    case TARGET: read_od(t,j,0x607a,4,(uint32_t)r->intent.target);break;
    case CONTROL: read_od(t,j,0x6040,2,r->control);break;
    case HT_TRACK: break;
    default:return fail(t,HT_ORDER);
    }
    return true;
}

bool ht_begin(HomeTransport *t,const HcInput *live,HtBatch *out)
{
    if(!t || t->error) return false;
    HomeController *c=&t->controller;
    if(!out || t->pending || (c->state!=HC_HOME && c->state!=HC_ADOPT))
        return fail(t,HT_ORDER);
    if(!live || !live->drive.healthy || !live->drive.permit || !live->drive.lease ||
       !live->guard || live->verified!=ALL_AXES || live->session!=t->batch.session ||
       live->drive.feedback.epoch!=t->batch.epoch) return fail(t,HT_POLICY);
    t->batch.epoch++;
    t->batch.sdo=(Frame){0};
    t->sample=(CspObservation){0};
    t->rx1=t->rx2=t->last_age=0;
    t->synced=t->answered=false;
    for(unsigned j=0;j<AXES;j++){
        Frame *f=&t->batch.rpdo[j];
        *f=(Frame){.id=0x301+j,.len=6};
        putle(f->d,(uint32_t)c->seed[j],4);
        putle(f->d+4,15,2);
    }
    HcRequest r;
    if(hc_request(c,&r)){
        if(!plan(t,&r)) return false;
    } else {
        t->stage=IDLE_STEP;
        /* Preserve active PP target through zero settle. Never replay bit 4. */
        if(c->home.state==HS_ZERO_SETTLE)
            putle(t->batch.rpdo[c->home.axis].d,(uint32_t)c->home.offset_target,4);
    }
    *out=t->batch;
    t->pending=true;
    return true;
}

bool ht_sync(HomeTransport *t,uint32_t session,uint32_t epoch,uint8_t sent,
             uint32_t interval,uint32_t gap)
{
    if(!t || t->error) return false;
    if(!t->pending || t->synced || session!=t->batch.session || epoch!=t->batch.epoch ||
       sent!=ALL_AXES) return fail(t,HT_ORDER);
    if(interval<SYNC_PERIOD_MIN_US || interval>SYNC_PERIOD_MAX_US ||
       gap<GROUP_GUARD_US || gap>GROUP_LEAD_US) return fail(t,HT_TIMEOUT);
    t->synced=true;
    return true;
}

bool ht_rx(HomeTransport *t,uint32_t session,uint32_t epoch,uint16_t age,const Frame *f)
{
    if(!t || t->error) return false;
    if(!t->pending || !t->synced || !f || session!=t->batch.session || epoch!=t->batch.epoch ||
       !age || age<=t->last_age) return fail(t,HT_ORDER);
    if(age>=PERIOD_MS*1000u-GROUP_LEAD_US) return fail(t,HT_TIMEOUT);
    t->last_age=age;
    unsigned j=(f->id&127u)-1u;
    if(j>=AXES) return fail(t,HT_FRAME);
    unsigned bit=1u<<j;
    CspFeedback *v=&t->sample.feedback;
    if(f->id==0x181+j){
        if(f->len!=3 || (t->rx1&bit)) return fail(t,HT_FRAME);
        v->sw[j]=getle(f->d,2);v->mode[j]=f->d[2];t->rx1|=bit;
        if((v->sw[j]&0x6f)!=0x27 || (v->sw[j]&0x2000)) return fail(t,HT_POLICY);
    } else if(f->id==0x281+j){
        if(f->len!=8 || (t->rx2&bit)) return fail(t,HT_FRAME);
        v->actual[j]=(int32_t)getle(f->d,4);
        t->sample.velocity[j]=(int32_t)getle(f->d+4,4);
        t->rx2|=bit;
    } else {
        const Frame *q=&t->batch.sdo;
        if(t->rx1!=ALL_AXES || t->rx2!=ALL_AXES || !q->len || t->answered ||
           f->id+0x80!=q->id || f->len!=8 || memcmp(q->d+1,f->d+1,3))
            return fail(t,HT_FRAME);
        if(f->d[0]==0x80){
            t->abort_code=getle(f->d+4,4);
            return fail(t,HT_ABORT);
        }
        if(q->d[0]==0x2f){
            if(f->d[0]!=0x60 || getle(f->d+4,4)) return fail(t,HT_FRAME);
        } else {
            if(f->d[0]!=0x43+4*(4-t->width)) return fail(t,HT_FRAME);
            if(getle(f->d+4,t->width)!=t->expected) return fail(t,HT_MISMATCH);
        }
        t->answered=true;
    }
    return true;
}

bool ht_finish(HomeTransport *t,const HcInput *e)
{
    if(!t || t->error) return false;
    if(!t->pending || !e || e->session!=t->batch.session || e->drive.feedback.epoch!=t->batch.epoch ||
       e->node || e->applied) return fail(t,HT_ORDER);
    if(t->rx1!=ALL_AXES || t->rx2!=ALL_AXES || (t->batch.sdo.len && !t->answered))
        return fail(t,HT_TIMEOUT);
    HcInput in=*e;
    in.drive.feedback=t->sample.feedback;
    in.drive.feedback.epoch=t->batch.epoch;
    in.drive.feedback.paired=t->rx1&t->rx2;
    memcpy(in.drive.velocity,t->sample.velocity,sizeof in.drive.velocity);
    HcRequest r;
    if(hc_request(&t->controller,&r)){
        unsigned j=r.intent.node-1u;
        if(t->stage>=DISPLAY && in.drive.feedback.mode[j]!=r.mode) return fail(t,HT_MISMATCH);
        if(t->stage==CONTROL || t->stage==HT_TRACK){
            in.node=r.intent.node;
            in.applied=r.generation;
            t->stage=HT_TRACK;
        } else if(t->stage==METHOD) t->stage=CHANGE;
        else if(t->stage==DISPLAY && r.mode==HM) t->stage=CONTROL;
        else ++t->stage;
    }
    t->pending=false;
    if(!hc_tick(&t->controller,&in)) return fail(t,HT_POLICY);
    return true;
}
#endif
