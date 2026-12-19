#include "csp_session.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static CspAdmission a;
static CspObservation o;
static CspSession s;
static uint8_t result;
static void init(void)
{
    memset(&s,0,sizeof s);memset(&a,0,sizeof a);memset(&o,0,sizeof o);
    a.calibrated=a.homed=a.setup=ALL_AXES;
    o.healthy=o.permit=o.lease=true;o.feedback.paired=ALL_AXES;o.feedback.epoch=UINT32_MAX-3;
    for(unsigned j=0;j<AXES;j++){
        a.map[j]=(CspMap){0,1000,10,1,j%2?-1:1};a.seed[j]=1000;
        assert(csp_map_bounds(&a.map[j],j,&a.env[j].lo,&a.env[j].hi));
        a.env[j].max_step=20;a.env[j].max_accel=5;a.env[j].max_follow=2;a.env[j].max_feedback_step=20;
        o.feedback.actual[j]=1000;o.feedback.sw[j]=0x240;o.feedback.mode[j]=CSP;
    }
}
static bool tick(uint16_t sw,uint8_t action,int32_t cd)
{
    int32_t q[AXES];
    o.feedback.epoch++;
    for(unsigned j=0;j<AXES;j++){o.feedback.sw[j]=sw;o.feedback.actual[j]=s.target[j];q[j]=1000+(j%2?-cd:cd);}
    return csp_session_tick_raw(&s,&o,action,q,&result);
}
static void check_output(uint16_t expected)
{
    uint16_t cw;int32_t target[AXES];
    assert(csp_session_output(&s,&cw,target) && cw==expected && !memcmp(target,s.target,sizeof target));
}
static void active(void)
{
    assert(csp_session_open(&s,&a,&o));check_output(0);
    for(unsigned i=0;i<10;i++) assert(tick(0x40,CS_KEEP,0));
    assert(s.state==SS_SHUT);check_output(6);
    assert(tick(0x21,CS_KEEP,0));check_output(7);
    assert(tick(0x23,CS_KEEP,0));check_output(15);
    assert(tick(0x27,CS_KEEP,0) && s.state==SS_ACTIVE && s.ref.state==CS_HOLD);
    check_output(15);
}
int main(void)
{
    init();uint32_t maxstep,maxacc;assert(csp_session_caps(&a.map[0],0,&maxstep,&maxacc) && maxstep==400 && maxacc==6);
    a.env[0].max_accel=7;assert(!csp_session_open(&s,&a,&o));
    init();a.homed=31;assert(!csp_session_open(&s,&a,&o) && s.state==SS_FAULT);
    init();a.env[5].max_step=0;assert(!csp_session_open(&s,&a,&o) && s.axis==6);
    init();o.velocity[0]=1;assert(!csp_session_open(&s,&a,&o) && s.axis==1);
    init();active();
    assert(tick(0x27,CS_START,5) && result==CS_OK && s.target[0]==1005 && s.target[1]==995);
    assert(tick(0x27,CS_SAMPLE,10) && result==CS_OK);
    assert(tick(0x27,CS_END,0) && result==CS_OK && s.ref.state==CS_HOLD && s.target[0]==1010);
    for(unsigned i=0;i<1000;i++) assert(tick(0x27,CS_KEEP,0));
    check_output(15);
    assert(tick(0x27,CS_REQUEST_OFF,0) && s.state==SS_DISABLE);check_output(7);
    assert(tick(0x23,CS_KEEP,0));check_output(6);
    assert(tick(0x21,CS_KEEP,0));check_output(0);
    assert(tick(0x40,CS_KEEP,0) && s.state==SS_OFF && s.ref.state==CS_OFF);
    uint16_t cw;int32_t q[AXES];assert(!csp_session_output(&s,&cw,q));assert(!csp_session_open(&s,&a,&o));
    init();active();assert(tick(0x27,CS_START,5));
    assert(tick(0x27,CS_SAMPLE,15));
    assert(tick(0x27,CS_KEEP,0) && s.ref.state==CS_BRAKE);
    assert(tick(0x27,CS_SAMPLE,0) && result==CS_REJECTED && s.ref.state==CS_HOLD);
    check_output(15);
    o.lease=false;assert(!tick(0x27,CS_KEEP,0) && s.state==SS_FAULT && !csp_session_output(&s,&cw,q));
    init();active();o.feedback.epoch++;assert(!tick(0x27,CS_KEEP,0) && s.reason==SR_FEEDBACK);
    init();assert(csp_session_open(&s,&a,&o));
    for(unsigned i=0;i<10;i++)assert(tick(0x40,CS_KEEP,0));
    for(unsigned i=0;i<9;i++)assert(tick(0x40,CS_KEEP,0));
    assert(!tick(0x40,CS_KEEP,0) && s.reason==SR_TIMEOUT);
    init();assert(csp_session_open(&s,&a,&o));
    for(unsigned i=0;i<10;i++)assert(tick(0x40,CS_KEEP,0));
    o.feedback.epoch++;o.feedback.sw[0]=0x21;
    assert(csp_session_tick(&s,&o,CS_KEEP,NULL,&result) && s.state==SS_SHUT);
    assert(!tick(0x40,CS_KEEP,0) && s.axis==1);
    init();active();o.feedback.epoch++;
    for(unsigned j=0;j<AXES;j++)q[j]=1;
    assert(!csp_session_tick(&s,&o,CS_START,q,&result) && s.reason==SR_REFERENCE);
    init();active();assert(tick(0x27,CS_START,5));assert(!tick(0x27,CS_SAMPLE,99999) && s.reason==SR_REFERENCE);
    init();for(unsigned j=0;j<AXES;j++)o.feedback.sw[j]=0x27;
    assert(csp_session_adopt_hold(&s,&a,&o));check_output(15);
    for(unsigned i=0;i<9;i++){assert(tick(0x27,CS_KEEP,0));check_output(15);assert(s.state==SS_CHECK);}
    assert(tick(0x27,CS_KEEP,0) && s.state==SS_ACTIVE);check_output(15);
    init();assert(!csp_session_adopt_hold(&s,&a,&o));
    init();for(unsigned j=0;j<AXES;j++)o.feedback.sw[j]=0x27;
    assert(csp_session_adopt_hold(&s,&a,&o));
    assert(!tick(0x40,CS_KEEP,0) && s.state==SS_FAULT);
    puts("PASS CSP group session full six-axis enable, indefinite HOLD, underrun brake, explicit OFF, interlocks, timeout, regression and atomic target gates");
}
