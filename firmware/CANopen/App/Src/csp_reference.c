#include "csp_reference.h"
#include <limits.h>
#include <string.h>

static int64_t mag(int64_t x) { return x<0?-x:x; }
/* Bounds below keep all products well inside signed 64-bit range. */
static bool map_valid(const CspMap *m,unsigned j)
{
    return m && j<AXES && m->num && m->num<=INT32_MAX && m->den && m->den<=36000 &&
        (m->sign==1 || m->sign==-1) &&
        m->anchor_cd>=limits[j].min_cd && m->anchor_cd<=limits[j].max_cd;
}
static int64_t rounded(int64_t n,uint32_t d)
{
    return (n+(n<0?-(int64_t)(d/2):(int64_t)(d/2)))/d;
}
bool csp_map_forward(const CspMap *m,unsigned j,int32_t cd,int32_t *raw)
{
    if (!raw || !map_valid(m,j) || cd<limits[j].min_cd || cd>limits[j].max_cd) return false;
    int64_t n=((int64_t)cd-m->anchor_cd)*m->num*m->sign;
    int64_t q=m->anchor_raw+rounded(n,m->den);
    if (q<INT32_MIN || q>INT32_MAX) return false;
    *raw=(int32_t)q;
    return true;
}
bool csp_map_bounds(const CspMap *m,unsigned j,int32_t *lo,int32_t *hi)
{
    int32_t a,b;
    if (!lo || !hi || lo==hi || j>=AXES ||
        !csp_map_forward(m,j,limits[j].min_cd,&a) ||
        !csp_map_forward(m,j,limits[j].max_cd,&b) || a==b) return false;
    *lo=a<b?a:b; *hi=a<b?b:a;
    return true;
}
bool csp_map_inverse(const CspMap *m,unsigned j,int32_t raw,int32_t *cd)
{
    int32_t lo,hi;
    if (!cd || !csp_map_bounds(m,j,&lo,&hi) || raw<lo || raw>hi) return false;
    int64_t q=m->anchor_cd+rounded(((int64_t)raw-m->anchor_raw)*m->den*m->sign,m->num);
    if (q<limits[j].min_cd || q>limits[j].max_cd) return false;
    *cd=(int32_t)q;
    return true;
}

void csp_fault(CspReference *s,uint8_t reason,uint8_t axis)
{
    if (s->state!=CS_FAULT) { s->state=CS_FAULT; s->reason=reason; s->fault_axis=axis; }
}

static bool status_ok(const CspFeedback *f,unsigned j,uint16_t expected)
{
    return (f->sw[j]&0x6fu)==expected && (expected!=0x27u || f->mode[j]==CSP);
}
static bool envelope_ok(const CspEnvelope *e,int32_t lo,int32_t hi)
{
    return e->lo>=lo && e->hi<=hi && e->lo<e->hi &&
        e->max_step && e->max_step<=INT32_MAX &&
        e->max_accel && e->max_accel<=INT32_MAX &&
        e->max_follow && e->max_follow<=INT32_MAX &&
        e->max_feedback_step && e->max_feedback_step<=INT32_MAX;
}
bool csp_open(CspReference *s,const CspMap map[AXES],const CspEnvelope env[AXES],
              uint8_t calibrated,const CspFeedback *f)
{
    /* Fresh object only: FAULT/OFF cannot be reset via this entry point. */
    if (!s || s->state!=CS_IDLE) return false;
    if (!map || !env || !f || calibrated!=ALL_AXES || f->paired!=ALL_AXES) {
        csp_fault(s,CS_BAD_CONFIG,0); return false;
    }
    for (unsigned j=0;j<AXES;j++) {
        int32_t lo,hi;
        if (!csp_map_bounds(&map[j],j,&lo,&hi) || !envelope_ok(&env[j],lo,hi)) {
            csp_fault(s,CS_BAD_CONFIG,j+1); return false;
        }
        if (!status_ok(f,j,0x27) || f->actual[j]<env[j].lo || f->actual[j]>env[j].hi) {
            csp_fault(s,CS_BAD_FEEDBACK,j+1); return false;
        }
    }
    memcpy(s->map,map,sizeof s->map);
    memcpy(s->env,env,sizeof s->env);
    memcpy(s->ref,f->actual,sizeof s->ref);
    memcpy(s->actual,f->actual,sizeof s->actual);
    memset(s->delta,0,sizeof s->delta);
    s->epoch=f->epoch;
    s->reason=CS_NONE; s->fault_axis=0; s->state=CS_HOLD;
    return true;
}

/* Discrete distance from a proposed target until zero delta, with a
 * maximum acceleration-bounded decrement per future epoch. */
static int64_t braking(int64_t v,uint32_t a)
{
    int64_t speed=mag(v);
    if (!speed) return 0;
    int64_t n=(speed-1)/a;
    int64_t d=n*speed-(int64_t)a*n*(n+1)/2;
    return v<0?-d:d;
}
static bool candidate(const CspReference *s,unsigned j,int64_t q)
{
    const CspEnvelope *e=&s->env[j];
    if (q<e->lo || q>e->hi) return false;
    int64_t v=q-s->ref[j];
    if (mag(v)>e->max_step || mag(v-s->delta[j])>e->max_accel) return false;
    int64_t end=q+braking(v,e->max_accel);
    return end>=e->lo && end<=e->hi;
}
static bool feedback(CspReference *s,const CspFeedback *f)
{
    if (!f || f->paired!=ALL_AXES || f->epoch!=s->epoch+1u) {
        csp_fault(s,CS_BAD_FEEDBACK,0); return false;
    }
    for (unsigned j=0;j<AXES;j++) {
        const CspEnvelope *e=&s->env[j];
        if (!status_ok(f,j,0x27) || f->actual[j]<e->lo || f->actual[j]>e->hi ||
            mag((int64_t)f->actual[j]-s->ref[j])>e->max_follow ||
            mag((int64_t)f->actual[j]-s->actual[j])>e->max_feedback_step) {
            csp_fault(s,CS_BAD_FEEDBACK,j+1); return false;
        }
    }
    s->epoch=f->epoch;
    memcpy(s->actual,f->actual,sizeof s->actual);
    return true;
}
static uint8_t csp_step_impl(CspReference *s,const CspFeedback *f,uint8_t action,
                             const int32_t sample[AXES],bool raw)
{
    if (s->state==CS_FAULT) return CS_FAILED;
    if (s->state<CS_HOLD || s->state>=CS_OFF_PENDING) return CS_REJECTED;
    if (!feedback(s,f)) return CS_FAILED;
    uint8_t next=s->state, reason=s->reason, result=CS_OK;
    int32_t q[AXES];
    memcpy(q,s->ref,sizeof q);
    if (s->state==CS_BRAKE || action==CS_STOP || (s->state==CS_RUN && action==CS_KEEP)) {
        if (s->state!=CS_BRAKE) reason=action==CS_STOP?CS_STOPPED:CS_UNDERRUN;
        else if (action!=CS_KEEP && action!=CS_STOP) result=CS_REJECTED;
        next=CS_HOLD;
        for (unsigned j=0;j<AXES;j++) {
            int64_t v=s->delta[j], a=s->env[j].max_accel;
            v=v>a?v-a:v< -a?v+a:0;
            int64_t x=(int64_t)s->ref[j]+v;
            if (!candidate(s,j,x)) { csp_fault(s,CS_BAD_TARGET,j+1); return CS_FAILED; }
            q[j]=(int32_t)x;
            if (v) next=CS_BRAKE;
        }
    } else if ((action==CS_START && s->state==CS_HOLD) ||
               (action==CS_SAMPLE && s->state==CS_RUN)) {
        if (!sample) { csp_fault(s,CS_BAD_TARGET,0); return CS_FAILED; }
        for (unsigned j=0;j<AXES;j++) {
            if(raw) q[j]=sample[j];
            else if(!csp_map_forward(&s->map[j],j,sample[j],&q[j])) {
                csp_fault(s,CS_BAD_TARGET,j+1); return CS_FAILED;
            }
            if (!candidate(s,j,q[j])) {
                csp_fault(s,CS_BAD_TARGET,j+1); return CS_FAILED;
            }
        }
        next=CS_RUN; reason=CS_NONE;
    } else if (action==CS_END && s->state==CS_RUN) {
        /* Normal completion must hold the exact final reference, not overshoot it. */
        for (unsigned j=0;j<AXES;j++)
            if (!candidate(s,j,q[j])) { csp_fault(s,CS_BAD_END,j+1); return CS_FAILED; }
        next=CS_HOLD; reason=CS_NONE;
    } else if (action==CS_REQUEST_OFF && s->state==CS_HOLD) {
        /* The transport owner must perform and verify the CiA 402 disable
         * sequence. OFF_PENDING is not evidence torque was removed. */
        for (unsigned j=0;j<AXES;j++)
            if (f->actual[j]!=s->ref[j]) return CS_REJECTED;
        next=CS_OFF_PENDING;
    } else if (!(action==CS_KEEP && s->state==CS_HOLD)) {
        if (s->state==CS_RUN) {
            /* No valid new point; never retain a moving delta silently. */
            csp_fault(s,CS_BAD_TARGET,0); return CS_FAILED;
        }
        result=CS_REJECTED;
    }
    for (unsigned j=0;j<AXES;j++) {
        s->delta[j]=(int32_t)((int64_t)q[j]-s->ref[j]);
        s->ref[j]=q[j];
    }
    s->state=next; s->reason=reason;
    return result;
}
uint8_t csp_step(CspReference *s,const CspFeedback *f,uint8_t action,const int32_t cd[AXES])
{
    return csp_step_impl(s,f,action,cd,false);
}
uint8_t csp_step_raw(CspReference *s,const CspFeedback *f,uint8_t action,const int32_t raw[AXES])
{
    return csp_step_impl(s,f,action,raw,true);
}
bool csp_get_reference(const CspReference *s,int32_t raw[AXES])
{
    if (!raw || (s->state!=CS_HOLD && s->state!=CS_RUN && s->state!=CS_BRAKE)) return false;
    memcpy(raw,s->ref,sizeof s->ref);
    return true;
}
bool csp_off_confirm(CspReference *s,const CspFeedback *f)
{
    if (s->state!=CS_OFF_PENDING) return false;
    if (!f || f->paired!=ALL_AXES || !(f->epoch-s->epoch) || f->epoch-s->epoch>50u) {
        csp_fault(s,CS_BAD_FEEDBACK,0); return false;
    }
    for (unsigned j=0;j<AXES;j++) if (!status_ok(f,j,0x40)) {
        csp_fault(s,CS_BAD_FEEDBACK,j+1); return false;
    }
    s->epoch=f->epoch; s->state=CS_OFF;
    return true;
}
