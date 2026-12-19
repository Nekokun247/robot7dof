#include "csp_reference.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
bool port_send(const Frame *f,unsigned n) { (void)f;(void)n; assert(0); return false; }
static CspMap maps[AXES];
static CspEnvelope env[AXES];
static CspFeedback f;
static CspReference s;
static void init(void)
{
    memset(&s,0,sizeof s); memset(&f,0,sizeof f);
    f.paired=ALL_AXES; f.epoch=UINT32_MAX;
    for(unsigned j=0;j<AXES;j++){
        maps[j]=(CspMap){100,1000+100*(int32_t)j,3,2,j%2?-1:1};
        assert(csp_map_bounds(&maps[j],j,&env[j].lo,&env[j].hi));
        env[j].max_step=20; env[j].max_accel=5; env[j].max_follow=2; env[j].max_feedback_step=20;
        f.actual[j]=maps[j].anchor_raw; f.sw[j]=0x27; f.mode[j]=CSP;
    }
}
static void open_ref(void) { assert(csp_open(&s,maps,env,ALL_AXES,&f)); }
static uint8_t step(uint8_t a,int32_t cd)
{
    int32_t q[AXES];
    f.epoch++;
    for(unsigned j=0;j<AXES;j++){ f.actual[j]=s.ref[j]; q[j]=cd; }
    return csp_step(&s,&f,a,q);
}
int main(void)
{
    init();
    for(unsigned j=0;j<AXES;j++){
        int32_t raw,cd;
        assert(csp_map_forward(&maps[j],j,101,&raw) && raw==maps[j].anchor_raw+maps[j].sign*2);
        assert(csp_map_inverse(&maps[j],j,raw,&cd) && cd==101);
        assert(!csp_map_forward(&maps[j],j,INT32_MAX,&raw));
    }
    CspMap bad={0,INT32_MAX,INT32_MAX,1,1}; int32_t a,b;
    assert(!csp_map_bounds(&bad,0,&a,&b));
    bad.den=0; assert(!csp_map_forward(&bad,0,0,&a));
    assert(!csp_open(&s,maps,env,31,&f) && s.state==CS_FAULT);
    assert(!csp_open(&s,maps,env,63,&f));
    init(); f.mode[5]=1; assert(!csp_open(&s,maps,env,63,&f) && s.fault_axis==6);
    init(); open_ref();
    assert(step(CS_START,102)==CS_OK && s.epoch==0 && s.state==CS_RUN);
    assert(step(CS_SAMPLE,107)==CS_OK && s.delta[0]==8);
    assert(step(CS_KEEP,0)==CS_OK && s.state==CS_BRAKE && s.delta[0]==3 && s.reason==CS_UNDERRUN);
    assert(step(CS_SAMPLE,100)==CS_REJECTED && s.state==CS_HOLD && s.delta[0]==0);
    assert(step(CS_SAMPLE,100)==CS_REJECTED);
    assert(step(CS_REQUEST_OFF,0)==CS_OK && s.state==CS_OFF_PENDING);
    assert(!csp_get_reference(&s,f.actual));
    f.epoch+=3; for(unsigned j=0;j<AXES;j++) f.sw[j]=0x240;
    assert(csp_off_confirm(&s,&f) && s.state==CS_OFF);
    assert(!csp_open(&s,maps,env,63,&f));
    init(); open_ref(); assert(step(CS_START,102)==CS_OK);
    assert(step(CS_END,0)==CS_OK && s.state==CS_HOLD);
    init(); open_ref(); assert(step(CS_START,102)==CS_OK); assert(step(CS_SAMPLE,107)==CS_OK);
    assert(step(CS_END,0)==CS_FAILED && s.reason==CS_BAD_END);
    init(); open_ref();
    int32_t q[AXES]={102,102,102,102,102,INT32_MAX}, before[AXES];
    memcpy(before,s.ref,sizeof before); f.epoch++;
    assert(csp_step(&s,&f,CS_START,q)==CS_FAILED && s.fault_axis==6);
    assert(!memcmp(before,s.ref,sizeof before) && !csp_get_reference(&s,before));
    init(); open_ref(); f.epoch+=2;
    assert(csp_step(&s,&f,CS_KEEP,NULL)==CS_FAILED);
    init(); open_ref(); f.epoch++; f.paired=31;
    assert(csp_step(&s,&f,CS_KEEP,NULL)==CS_FAILED);
    init(); open_ref(); f.epoch++; f.actual[4]+=3;
    assert(csp_step(&s,&f,CS_KEEP,NULL)==CS_FAILED && s.fault_axis==5);
    init(); env[0].hi=1013; open_ref();
    assert(step(CS_START,102)==CS_OK);
    assert(step(CS_SAMPLE,107)==CS_FAILED && s.fault_axis==1); /* braking reserve */
    puts("PASS CSP reference map, signed anchor, overflow, epoch wrap, gates, atomicity, stop, underrun, off, braking reserve");
}
