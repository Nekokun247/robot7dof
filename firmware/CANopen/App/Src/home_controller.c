#include "home_controller.h"
#include <string.h>

enum { REACHED=0x400, ACK=0x1000, MODE_ERROR_BIT=0x2000 };
_Static_assert(PERIOD_MS==10,"T17 requires 10 ms");

bool hc_timeout_plan(unsigned j,uint32_t observed,uint32_t *plan)
{
    if(j>=AXES || !plan || observed<PERIOD_MS) return false;
    uint32_t cap=home_legacy[j].host_timeout_ms;
    *plan=observed<cap?observed:cap;
    return true;
}

static bool stop(HomeController *s,uint8_t reason,unsigned node)
{
    s->state=HC_FAULT;
    s->reason=reason;
    s->node=(uint8_t)node;
    s->stop_required=true;
    s->request.phase=HC_NONE;
    s->home.homed=0;
    s->csp.state=SS_FAULT;
    return false;
}

static void issue(HomeController *s,uint8_t phase,uint8_t mode,uint16_t control)
{
    ++s->request.generation;
    s->request.phase=phase;
    s->request.mode=mode;
    s->request.control=control;
}

static bool observe(HomeController *s,const HcInput *in,HomeObservation *o)
{
    if(!in || !in->session || in->session!=s->request.session || !in->guard ||
       in->verified!=ALL_AXES) return stop(s,HC_LINK,0);
    const CspObservation *d=&in->drive;
    const CspFeedback *f=&d->feedback;
    *o=(HomeObservation){.epoch=f->epoch,.paired=f->paired,.held=in->held,
        .healthy=d->healthy,.lease=d->lease,.permit=d->permit,.search_guard=in->guard};
    for(unsigned j=0;j<AXES;j++){
        const HomeAxisConfig *c=&s->config.home.axis[j];
        if(in->method[j]!=c->method || in->timeout_ms[j]!=c->drive_timeout_ms ||
           in->period[j]!=PERIOD_MS || in->exponent[j]!=-3)
            return stop(s,HC_CONFIG,j+1);
        uint8_t mode=f->mode[j];
        if((f->sw[j]&0x6f)!=0x27 || (f->sw[j]&MODE_ERROR_BIT))
            return stop(s,HC_STATUS,j+1);
        bool active=s->state==HC_HOME && s->home.axis==j &&
                    s->home.state>=HS_PREPARE && s->home.state<HS_DONE;
        if(!active){
            if(mode!=CSP || !(in->held&(1u<<j)) || in->target[j]!=s->seed[j])
                return stop(s,HC_STATUS,j+1);
        } else {
            /* Allow only the previous and requested modes during a switch. */
            switch(s->home.state){
            case HS_PREPARE: if(mode==CSP || mode==HM) break; return stop(s,HC_STATUS,j+1);
            case HS_SEARCH: case HS_SETTLE:
                if(mode==HM) break;
                return stop(s,HC_STATUS,j+1);
            case HS_OFFSET:
                if(mode==HM && s->request.phase==HC_PP_ARM) break;
                if(mode==PP) break;
                return stop(s,HC_STATUS,j+1);
            case HS_ZERO_SETTLE: case HS_HOLD_CONFIRM:
                if(mode==PP || (mode==CSP && s->home.state==HS_HOLD_CONFIRM)) break;
                return stop(s,HC_STATUS,j+1);
            default: return stop(s,HC_STATUS,j+1);
            }
        }
        if(active){
            int64_t step=(int64_t)f->actual[j]-s->previous[j];
            int64_t cap=s->config.home_step[j];
            if(step>cap || step< -cap) return stop(s,HC_STATUS,j+1);
            if((s->home.state==HS_PREPARE || s->home.state==HS_SEARCH) &&
               (f->actual[j]<s->config.search_lo[j] || f->actual[j]>s->config.search_hi[j]))
                return stop(s,HC_STATUS,j+1);
            if(s->home.state==HS_OFFSET){
                int64_t directed=s->home.offset_target>s->home.settled_raw?step:-step;
                if(directed< -(int64_t)c->settle_counts) return stop(s,HC_STATUS,j+1);
            }
        }
        if(active && s->request.phase==HC_PP_ARM){
            int64_t delta=(int64_t)f->actual[j]-s->home.settled_raw;
            if(d->velocity[j] || delta>c->settle_counts || delta<-(int64_t)c->settle_counts)
                return stop(s,HC_STATUS,j+1);
        }
        o->actual[j]=f->actual[j];
        if(!d->velocity[j]) o->stationary|=(uint8_t)(1u<<j);
    }
    return true;
}

bool hc_open(HomeController *s,const HcConfig *cfg,const HcInput *in)
{
    if(!s || s->state!=HC_IDLE) return false;
    if(!cfg || !in || in->applied || in->node) return stop(s,HC_CONFIG,0);
    s->config=*cfg;
    s->request.session=in->session;
    memcpy(s->seed,in->target,sizeof s->seed);
    memcpy(s->previous,in->drive.feedback.actual,sizeof s->previous);
    HomeObservation o;
    if(!observe(s,in,&o)) return false;
    if(!home_sequence_open(&s->home,&cfg->home,&o)) return stop(s,HC_POLICY,0);
    for(unsigned j=0;j<AXES;j++){
        const HomeAxisConfig *c=&cfg->home.axis[j];
        CspMap m={.num=c->counts_per_motor_rev*limits[j].gear,.den=36000,.sign=1};
        uint32_t v,a;
        if(cfg->search_lo[j]>=cfg->search_hi[j] || o.actual[j]<cfg->search_lo[j] ||
           o.actual[j]>cfg->search_hi[j] || !cfg->home_step[j] || cfg->home_step[j]>INT32_MAX ||
           s->seed[j]!=o.actual[j] || c->drive_timeout_ms<PERIOD_MS ||
           !csp_session_caps(&m,j,&v,&a) || !cfg->step[j] || cfg->step[j]>v ||
           !cfg->accel[j] || cfg->accel[j]>a || !cfg->feedback_step[j] ||
           cfg->feedback_step[j]>INT32_MAX || !cfg->follow[j] || cfg->follow[j]>INT32_MAX)
            return stop(s,HC_CONFIG,j+1);
    }
    s->state=HC_HOME;
    return true;
}

/* An owner must prove the mode, configuration and controlword were applied.
 * Reject stale completion flags. An active HM sample and an acknowledged PP
 * edge with a cleared target-reached bit are mandatory before completion. */
static bool response(HomeController *s,const HcInput *in,HomeObservation *o)
{
    HcRequest *r=&s->request;
    if(!in->applied && !in->node) return true;
    if(!r->phase || in->node!=r->intent.node || in->applied!=r->generation)
        return stop(s,HC_RESPONSE,in->node);
    unsigned j=s->home.axis;
    uint16_t sw=in->drive.feedback.sw[j];
    if(in->drive.feedback.mode[j]!=r->mode) return stop(s,HC_RESPONSE,j+1);
    if((r->mode==PP || r->mode==CSP) && in->target[j]!=r->intent.target)
        return stop(s,HC_RESPONSE,j+1);
    switch(r->phase){
    case HC_HM_ARM:
        if(sw&ACK) return stop(s,HC_RESPONSE,j+1);
        o->ack_token=r->intent.token;
        break;
    case HC_HM_START:
        if(!(sw&(ACK|REACHED))) s->running=true;
        if(!s->running && (sw&ACK)) return stop(s,HC_RESPONSE,j+1);
        if(s->running) o->ack_token=r->intent.token;
        if((sw&(ACK|REACHED))==(ACK|REACHED) && !in->drive.velocity[j]){
            if(in->limit_generation!=r->generation || !(in->limit_seen&(1u<<j))) return stop(s,HC_RESPONSE,j+1);
            o->done_token=r->intent.token;
        }
        break;
    case HC_PP_ARM:
        if(sw&ACK) return stop(s,HC_RESPONSE,j+1);
        issue(s,HC_PP_START,PP,0x3f);
        break;
    case HC_PP_START:
        if(sw&ACK){
            s->running=!(sw&REACHED);
            o->ack_token=r->intent.token;
            issue(s,HC_PP_RELEASE,PP,0x2f);
        }
        break;
    case HC_PP_RELEASE:
        if(!(sw&REACHED)) s->running=true;
        if(s->running && !(sw&ACK) && (sw&REACHED) && !in->drive.velocity[j])
            o->done_token=r->intent.token;
        break;
    case HC_SEED:
        if(in->held&(1u<<j)){
            s->seed[j]=r->intent.target;
            o->ack_token=r->intent.token;
        }
        break;
    default:return stop(s,HC_RESPONSE,j+1);
    }
    return true;
}

static bool adopt(HomeController *s,const HcInput *in)
{
    CspAdmission a={.calibrated=s->config.home.mapping,.homed=s->home.homed,.setup=in->verified};
    if(!home_sequence_maps(&s->home,a.map)) return stop(s,HC_HANDOFF,0);
    for(unsigned j=0;j<AXES;j++){
        /* Actual is the calibrated origin. Preserve the already applied HOLD
         * target even if quantization separates it from actual by one count. */
        a.seed[j]=s->seed[j];
        a.env[j]=(CspEnvelope){.max_step=s->config.step[j],.max_accel=s->config.accel[j],
            .max_feedback_step=s->config.feedback_step[j],.max_follow=s->config.follow[j]};
        if(!csp_map_bounds(&a.map[j],j,&a.env[j].lo,&a.env[j].hi))
            return stop(s,HC_HANDOFF,j+1);
    }
    if(!csp_session_adopt_hold(&s->csp,&a,&in->drive)) return stop(s,HC_HANDOFF,s->csp.axis);
    s->state=HC_ADOPT;
    return true;
}

bool hc_tick(HomeController *s,const HcInput *in)
{
    if(!s || (s->state!=HC_HOME && s->state!=HC_ADOPT)) return false;
    HomeObservation o;
    if(!observe(s,in,&o) || !response(s,in,&o)) return false;
    unsigned j=s->home.axis;
    uint32_t previous=s->home.token;
    if(!home_sequence_tick(&s->home,&o)) return stop(s,HC_POLICY,j+1);
    memcpy(s->previous,o.actual,sizeof s->previous);
    if(s->state==HC_ADOPT){
        if(!csp_session_tick_raw(&s->csp,&in->drive,CS_KEEP,NULL,NULL))
            return stop(s,HC_HANDOFF,s->csp.axis);
        if(s->csp.state==SS_ACTIVE) s->state=HC_READY;
        return true;
    }
    if(previous==s->home.token) return true;
    s->running=false;
    s->request.phase=HC_NONE;
    if(s->home.state==HS_DONE) return adopt(s,in);
    if(!home_sequence_command(&s->home,&s->request.intent)) return true;
    switch(s->request.intent.kind){
    case HI_PREPARE_HM:issue(s,HC_HM_ARM,HM,15);break;
    case HI_START_HM:issue(s,HC_HM_START,HM,31);break;
    case HI_OFFSET:issue(s,HC_PP_ARM,PP,0x2f);break;
    case HI_HOLD:issue(s,HC_SEED,CSP,15);break;
    default:return stop(s,HC_POLICY,j+1);
    }
    return true;
}

bool hc_request(const HomeController *s,HcRequest *out)
{
    if(!s || !out || s->state!=HC_HOME || !s->request.phase) return false;
    *out=s->request;
    return true;
}

bool hc_hold(const HomeController *s,uint16_t *cw,int32_t raw[AXES])
{
    return s && (s->state==HC_ADOPT || s->state==HC_READY) && csp_session_output(&s->csp,cw,raw);
}
