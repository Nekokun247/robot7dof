#include "csp_session.h"
#include <string.h>
#include <limits.h>

static int64_t diff(int32_t a,int32_t b){int64_t x=(int64_t)a-b;return x<0?-x:x;}
static bool fault(CspSession *s,uint8_t reason,unsigned axis)
{
    if(s->state!=SS_FAULT){
        s->state=SS_FAULT;s->reason=reason;s->axis=(uint8_t)axis;
        csp_fault(&s->ref,CS_EXTERNAL_FAULT,(uint8_t)axis);
    }
    return false;
}
static bool live(const CspObservation *o)
{
    return o && o->healthy && o->permit && o->lease && o->feedback.paired==ALL_AXES;
}
static void transition(CspSession *s,uint8_t state,uint16_t control)
{
    s->state=state;s->control=control;s->age=0;s->reached=0;
}
bool csp_session_caps(const CspMap *m,unsigned j,uint32_t *step,uint32_t *accel)
{
    static const uint8_t vmax_dps[AXES]={40,40,50,60,90,90};
    int32_t lo,hi;
    if(!step || !accel || step==accel || !csp_map_bounds(m,j,&lo,&hi)) return false;
    uint64_t v=(uint64_t)m->num*vmax_dps[j]/m->den;
    uint64_t a=(uint64_t)m->num*limits[j].acc_deg/(100u*m->den);
    if(!v || !a || v>INT32_MAX || a>INT32_MAX) return false;
    *step=(uint32_t)v;*accel=(uint32_t)a;return true;
}
static bool open_impl(CspSession *s,const CspAdmission *a,const CspObservation *o,bool adopt)
{
    if(!s || s->state!=SS_IDLE) return false;
    if(!a || a->calibrated!=ALL_AXES || a->homed!=ALL_AXES || a->setup!=ALL_AXES || !live(o))
        return fault(s,SR_ADMISSION,0);
    for(unsigned j=0;j<AXES;j++){
        const CspEnvelope *e=&a->env[j];int32_t lo,hi,q=o->feedback.actual[j];uint32_t vmax,amax;
        if(!csp_session_caps(&a->map[j],j,&vmax,&amax) ||
           !csp_map_bounds(&a->map[j],j,&lo,&hi) || e->lo<lo || e->hi>hi || e->lo>=e->hi ||
           !e->max_step || e->max_step>vmax || !e->max_accel || e->max_accel>amax ||
           !e->max_follow || e->max_follow>INT32_MAX || !e->max_feedback_step || e->max_feedback_step>INT32_MAX ||
           a->seed[j]<e->lo || a->seed[j]>e->hi)
            return fault(s,SR_ADMISSION,j+1);
        if((o->feedback.sw[j]&0x6f)!=(adopt?0x27:0x40) || o->feedback.mode[j]!=CSP || o->velocity[j] ||
           q<e->lo || q>e->hi || diff(q,a->seed[j])>e->max_follow || (adopt && diff(q,a->seed[j])>4))
            return fault(s,SR_FEEDBACK,j+1);
    }
    s->admission=*a;
    memcpy(s->target,a->seed,sizeof s->target);
    memcpy(s->previous,o->feedback.actual,sizeof s->previous);
    s->epoch=o->feedback.epoch;
    s->adopt_hold=adopt;
    transition(s,SS_CHECK,adopt?15:0);
    return true;
}
bool csp_session_open(CspSession *s,const CspAdmission *a,const CspObservation *o)
{
    return open_impl(s,a,o,false);
}
bool csp_session_adopt_hold(CspSession *s,const CspAdmission *a,const CspObservation *o)
{
    return open_impl(s,a,o,true);
}
static bool finish_enable(CspSession *s,const CspFeedback *f)
{
    if(!csp_open(&s->ref,s->admission.map,s->admission.env,ALL_AXES,f))
        return fault(s,SR_REFERENCE,s->ref.fault_axis);
    memcpy(s->ref.ref,s->target,sizeof s->target);
    transition(s,SS_ACTIVE,15);return true;
}
static bool tick_impl(CspSession *s,const CspObservation *o,uint8_t action,const int32_t sample[AXES],bool raw,uint8_t *action_result)
{
    if(action_result) *action_result=CS_FAILED;
    if(!s || s->state==SS_IDLE || s->state==SS_FAULT || s->state==SS_OFF) return false;
    if(!live(o)) return fault(s,SR_INTERLOCK,0);
    const CspFeedback *f=&o->feedback;
    if(f->epoch!=s->epoch+1u) return fault(s,SR_FEEDBACK,0);
    s->epoch=f->epoch;
    if(s->state==SS_ACTIVE){
        uint8_t result=raw?csp_step_raw(&s->ref,f,action,sample):csp_step(&s->ref,f,action,sample);
        if(action_result) *action_result=result;
        if(result==CS_FAILED) return fault(s,SR_REFERENCE,s->ref.fault_axis);
        if(s->ref.state==CS_OFF_PENDING){
            /* Only stationary proof; reject immediately if measured velocity nonzero.
             * Recovery owner is mandatory; no automatic resume. */
            for(unsigned j=0;j<AXES;j++) if(o->velocity[j]) return fault(s,SR_FEEDBACK,j+1);
            transition(s,SS_DISABLE,7);return true;
        }
        if(!csp_get_reference(&s->ref,s->target)) return fault(s,SR_REFERENCE,s->ref.fault_axis);
        /* CS_REJECTED does not mean fault; brake step may still be committed. */
        return true;
    }
    if(action!=CS_KEEP) return fault(s,SR_INTERLOCK,0); /* no queued commands across enable/disable */
    if(action_result) *action_result=CS_OK;
    uint16_t expected=0x40,previous=0x40;
    switch(s->state){
        case SS_CHECK: if(s->adopt_hold) expected=previous=0x27;break;
        case SS_SHUT: expected=0x21;break;
        case SS_SWITCH: previous=0x21;expected=0x23;break;
        case SS_ENABLE: previous=0x23;expected=0x27;break;
        case SS_DISABLE: previous=0x27;expected=0x23;break;
        case SS_READY: previous=0x23;expected=0x21;break;
        case SS_VOLTAGE: previous=0x21;break;
        default:return fault(s,SR_FEEDBACK,0);
    }
    for(unsigned j=0;j<AXES;j++){
        const CspEnvelope *e=&s->admission.env[j];int32_t q=f->actual[j];
        uint16_t sw=f->sw[j]&0x6f;unsigned bit=1u<<j;
        if(f->mode[j]!=CSP || o->velocity[j] || q<e->lo || q>e->hi ||
           diff(q,s->target[j])>e->max_follow || diff(q,s->previous[j])>e->max_feedback_step ||
           (s->state==SS_CHECK && s->adopt_hold && diff(q,s->target[j])>4) ||
           (sw!=expected && (sw!=previous || (s->reached&bit))))
            return fault(s,SR_FEEDBACK,j+1);
        if(sw==expected) s->reached|=bit;
    }
    memcpy(s->previous,f->actual,sizeof s->previous);
    ++s->age;
    if(s->reached!=ALL_AXES){
        if(s->age>=10) return fault(s,SR_TIMEOUT,0);
        return true;
    }
    switch(s->state){
        case SS_CHECK:
            if(s->age>=10){
                if(s->adopt_hold) return finish_enable(s,f);
                transition(s,SS_SHUT,6);
            }
            break;
        case SS_SHUT:transition(s,SS_SWITCH,7);break;
        case SS_SWITCH:transition(s,SS_ENABLE,15);break;
        case SS_ENABLE:return finish_enable(s,f);
        case SS_DISABLE:transition(s,SS_READY,6);break;
        case SS_READY:transition(s,SS_VOLTAGE,0);break;
        case SS_VOLTAGE:
            if(!csp_off_confirm(&s->ref,f)) return fault(s,SR_REFERENCE,s->ref.fault_axis);
            transition(s,SS_OFF,0);break;
        default:return fault(s,SR_FEEDBACK,0);
    }
    return true;
}
bool csp_session_tick(CspSession *s,const CspObservation *o,uint8_t action,const int32_t cd[AXES],uint8_t *result)
{
    return tick_impl(s,o,action,cd,false,result);
}
bool csp_session_tick_raw(CspSession *s,const CspObservation *o,uint8_t action,const int32_t raw[AXES],uint8_t *result)
{
    return tick_impl(s,o,action,raw,true,result);
}
bool csp_session_output(const CspSession *s,uint16_t *control,int32_t target[AXES])
{
    if(!s || !control || !target || s->state<SS_CHECK || s->state>=SS_OFF) return false;
    *control=s->control;memcpy(target,s->target,sizeof s->target);return true;
}
