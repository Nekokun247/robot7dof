#include "traj_shadow.h"
#include "app_config.h"
#include <string.h>

#if CO_TRAJ_SHADOW
Shadow shadow;
enum { RX_OK=0, RX_LEN=1, RX_PARAM=2, RX_LIMIT=3, RX_BUSY=4 };

static uint32_t fill(const Shadow *s) { return s->head-s->tail; }

static bool valid_point(const uint8_t *p)
{
    for (unsigned j=0;j<AXES;j++) {
        int32_t q=(int32_t)getle(p+4*j,4);
        if (q<limits[j].min_cd || q>limits[j].max_cd) return false;
    }
    int32_t q7=(int32_t)getle(p+24,4);
    uint32_t grip=getle(p+28,2);
    return q7>=-12500 && q7<=12500 &&
        (!grip || (grip>=GRIPPER_MIN_US && grip<=GRIPPER_MAX_US));
}

static void short_report(const Shadow *s, uint8_t *out, uint8_t *size)
{
    out[0]=s->state;
    out[1]=fill(s);
    putle(out+2,s->head,4);
    putle(out+6,s->tail,4);
    *size=10;
}

uint8_t shadow_receive(Shadow *s, uint8_t cmd, const uint8_t *p, uint8_t len,
                       uint8_t *out, uint8_t *size)
{
    *size=0;
    if (cmd==0x34) {
        if (len!=5 && len!=8) return RX_LEN;
        if (s->state!=SH_IDLE) return RX_BUSY; /* one session per fresh boot */
        uint32_t dt=getle(p,2), gain=getle(p+3,2);
        if (dt<10 || dt>100 || dt%10 || !p[2] || p[2]>SHADOW_CAP/2 ||
            (gain && (gain<100 || gain>200)) ||
            (len==8 && (p[5]>3 || p[6]>16 || p[7]>100))) return RX_PARAM;
#if CO_CSP_MODEL
        if (dt!=10) return RX_PARAM;
#endif
        s->dt=dt;
        s->prefill=p[2];
        s->state=SH_FILL;
        s->hash=SHADOW_HASH_INIT;
        s->min_fill=SHADOW_CAP;
        out[0]=SHADOW_CAP;
        out[1]=3;
        *size=2;
        return RX_OK;
    }
#if CO_CSP_MODEL
    if (cmd==0x3d) {
        if (len) return RX_LEN;
        *size=csp_model_report(&s->model,out);
        return RX_OK;
    }
#endif
    if (cmd==0x3c) {
        if (len) return RX_LEN;
        *size=shadow_report(s,out);
        return RX_OK;
    }
    if (cmd==0x12) {
        if (len) return RX_LEN;
        shadow_abort(s,SH_STOPPED);
        return RX_OK;
    }
    if (cmd==0x36) {
        if (len) return RX_LEN;
        if ((s->state!=SH_FILL && s->state!=SH_RUN && s->state!=SH_DONE) || !s->head)
            return RX_PARAM;
        s->ended=true;
        short_report(s,out,size);
        return RX_OK;
    }
    if (cmd!=0x35) return RX_PARAM;
    if (len<4+SHADOW_BYTES || len>4+3*SHADOW_BYTES || (len-4)%SHADOW_BYTES)
        return RX_LEN;
    if (s->state!=SH_FILL && s->state!=SH_RUN) return RX_PARAM;
    uint32_t first=getle(p,4), n=(len-4)/SHADOW_BYTES;
    /* Check before adding n, including UINT32_MAX and expired replay. */
    if (first>s->head || s->head-first>SHADOW_CAP || first>SHADOW_MAX_POINTS-n)
        return RX_PARAM;
    uint32_t end=first+n, added=end>s->head?end-s->head:0;
    if (s->ended && added) return RX_PARAM;
    if (added>SHADOW_CAP-fill(s)) return RX_BUSY;
    /* Validate all records before modifying any ring slot. Replay is
     * verifiable within the retained 64 received records. */
    for (unsigned i=0;i<n;i++) {
        const uint8_t *point=p+4+i*SHADOW_BYTES;
        uint32_t idx=first+i;
        if (idx<s->head) {
            if (memcmp(s->point[idx%SHADOW_CAP],point,SHADOW_BYTES)) return RX_PARAM;
        } else if (!valid_point(point)) return RX_LIMIT;
    }
    for (uint32_t idx=s->head;idx<end;idx++)
        memcpy(s->point[idx%SHADOW_CAP],p+4+(idx-first)*SHADOW_BYTES,SHADOW_BYTES);
    s->head+=added;
    if (fill(s)>s->peak_fill) s->peak_fill=fill(s);
    short_report(s,out,size);
    return RX_OK;
}

bool shadow_ready(const Shadow *s)
{
    return s->state==SH_FILL && fill(s)>=s->prefill;
}

void shadow_abort(Shadow *s, uint8_t reason)
{
    if (s->state!=SH_ABORT) {
        s->state=SH_ABORT;
        s->error=reason;
#if CO_CSP_MODEL
        csp_fault(&s->model.ref,CS_EXTERNAL_FAULT,0);
#endif
    }
}

/* Exactly one call per validated, completed 10 ms PDO epoch. A 20 ms
 * source point is consumed every second epoch. No interpolation or motor
 * reference is produced in this build. Hash covers the actual consumed bytes. */
bool shadow_tick(Shadow *s)
{
    if (s->state==SH_FILL) {
        if (!shadow_ready(s)) { shadow_abort(s,SH_INCOMPLETE); return false; }
        s->state=SH_RUN;
    }
    if (s->state!=SH_RUN && s->state!=SH_DONE) return false;
    s->ticks++;
    if (s->state==SH_DONE || (s->ended && !fill(s))) {
#if CO_CSP_MODEL
        if (!csp_model_tick(&s->model,NULL)) { shadow_abort(s,SH_MODEL); return false; }
#endif
        s->state=SH_DONE; s->hold++; return true;
    }
    if (s->skip) { s->skip--; return true; }
    if (!fill(s)) { shadow_abort(s,SH_UNDERRUN); return false; }
    const uint8_t *p=s->point[s->tail%SHADOW_CAP];
#if CO_CSP_MODEL
    if (!csp_model_tick(&s->model,p)) { shadow_abort(s,SH_MODEL); return false; }
#endif
    for (unsigned i=0;i<SHADOW_BYTES;i++) s->hash=(s->hash^p[i])*16777619u;
    s->tail++;
    if (fill(s)<s->min_fill) s->min_fill=fill(s);
    s->skip=s->dt/10-1;
    if (s->ended && !fill(s)) s->state=SH_DONE;
    return true;
}

uint8_t shadow_report(const Shadow *s, uint8_t *out)
{
    out[0]=s->state; out[1]=s->error; out[2]=s->dt; out[3]=s->prefill;
    const uint32_t v[]={s->head,s->tail,s->ticks,s->hold,s->peak_fill,s->min_fill,s->hash};
    for (unsigned i=0;i<sizeof v/sizeof v[0];i++) putle(out+4+4*i,v[i],4);
    return 4+sizeof v;
}
#endif
