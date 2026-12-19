#include "commission.h"
#if CO_CSP_MODEL
#include "csp_model.h"
#include <stddef.h>
bool csp_model_tick(CspModel *m,const uint8_t *point)
{
    CspFeedback f={.paired=ALL_AXES,.epoch=m->ticks};
    CspMap map[AXES];
    CspEnvelope env[AXES];
    int32_t cd[AXES], raw[AXES];
    for (unsigned j=0;j<AXES;j++) {
        f.sw[j]=0x27; f.mode[j]=CSP;
        f.actual[j]=m->ref.state==CS_IDLE?1000+100*(int32_t)j:m->ref.ref[j];
        if (point) cd[j]=(int32_t)getle(point+4*j,4);
    }
    if (m->ref.state==CS_IDLE) {
        if (!point) return false;
        for (unsigned j=0;j<AXES;j++) {
            map[j]=(CspMap){0,f.actual[j],10+j,1,j%2?-1:1};
            env[j]=(CspEnvelope){.max_step=5000,.max_accel=10000,.max_follow=1,.max_feedback_step=5000};
            if (!csp_map_bounds(&map[j],j,&env[j].lo,&env[j].hi)) return false;
        }
        if (!csp_open(&m->ref,map,env,ALL_AXES,&f)) return false;
        m->hash=2166136261u;
    }
    f.epoch++;
    uint8_t action=point?(m->ref.state==CS_HOLD?CS_START:CS_SAMPLE):
                         (m->ref.state==CS_RUN?CS_END:CS_KEEP);
    if (csp_step(&m->ref,&f,action,point?cd:NULL)!=CS_OK || !csp_get_reference(&m->ref,raw)) return false;
    for (unsigned j=0;j<AXES;j++) {
        uint8_t b[4];
        putle(b,(uint32_t)raw[j],4);
        for(unsigned i=0;i<4;i++) m->hash=(m->hash^b[i])*16777619u;
    }
    m->ticks++;
    if (point) m->samples++; else m->hold++;
    return true;
}
uint8_t csp_model_report(const CspModel *m,uint8_t *out)
{
    out[0]=m->ref.state; out[1]=m->ref.reason; out[2]=m->ref.fault_axis; out[3]=1;
    putle(out+4,m->ticks,4); putle(out+8,m->samples,4); putle(out+12,m->hold,4); putle(out+16,m->hash,4);
    for(unsigned j=0;j<AXES;j++) putle(out+20+4*j,(uint32_t)m->ref.ref[j],4);
    return 44;
}
#endif
