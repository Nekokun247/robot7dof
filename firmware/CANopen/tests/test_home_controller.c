#include "home_controller.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static HomeController s;
static HcInput in;
static HcConfig cfg;
static HcRequest r;
static CspFeedback *f=&in.drive.feedback;

static void init(void)
{
    s=(HomeController){0};
    cfg=(HcConfig){0};
    in=(HcInput){.session=17,.verified=63,.held=63,.guard=true};
    in.drive.healthy=in.drive.permit=in.drive.lease=true;
    f->epoch=UINT32_MAX-99;
    f->paired=63;
    cfg.home.mapping=cfg.home.method=cfg.home.limit=cfg.home.stop=63;
    cfg.home.corridor=cfg.home.timeout=63;
    const uint32_t expected[]={50000,50000,50000,45000,30000,30000};
    for(unsigned j=0;j<6;j++){
        assert(hc_timeout_plan(j,50000,&in.timeout_ms[j]) && in.timeout_ms[j]==expected[j]);
        cfg.home.axis[j]=(HomeAxisConfig){51200,j==5?-1:1,-4,expected[j],-100000,100000,4};
        cfg.search_lo[j]=-500;cfg.search_hi[j]=500;
        cfg.home_step[j]=500;
        cfg.step[j]=cfg.feedback_step[j]=10;
        cfg.accel[j]=1;
        cfg.follow[j]=4;
        in.period[j]=10;in.exponent[j]=-3;in.method[j]=-4;
        f->mode[j]=CSP;f->sw[j]=0x27;
    }
}
static bool tick(void)
{
    f->epoch++;
    bool ok=hc_tick(&s,&in);
    in.applied=in.node=0;
    return ok;
}
static void advance(unsigned n){while(n--)assert(tick());}
static void apply(unsigned phase,unsigned j,unsigned cw)
{
    HcRequest again;
    assert(hc_request(&s,&r) && hc_request(&s,&again));
    assert(r.phase==phase && r.intent.node==j+1 && r.control==cw);
    assert(r.session==in.session && r.generation==again.generation);
    in.applied=r.generation;in.node=j+1;
    f->mode[j]=r.mode;
    if(r.mode!=HM) in.target[j]=r.intent.target;
}
static void prepare(void)
{
    init();assert(hc_open(&s,&cfg,&in));advance(200);
    apply(HC_HM_ARM,3,15);
}
static void fail(void)
{
    uint16_t cw;int32_t raw[6];
    assert(!tick() && s.state==HC_FAULT && s.stop_required && !s.home.homed);
    assert(!hc_request(&s,&r) && !hc_hold(&s,&cw,raw) && !tick() && !hc_open(&s,&cfg,&in));
}
static void sequence(unsigned inject)
{
    init();assert(hc_open(&s,&cfg,&in));advance(200);
    const unsigned order[]={3,5,1,0,2,4};
    for(unsigned k=0;k<6;k++){
        unsigned j=order[k];
        in.held&=~(1u<<j);
        apply(HC_HM_ARM,j,15);assert(r.intent.method==-4);advance(1);
        apply(HC_HM_START,j,31);f->sw[j]=0x27;advance(1);
        apply(HC_HM_START,j,31);f->sw[j]=0x1427;f->actual[j]=100;
        in.limit_seen=1u<<j;in.limit_generation=r.generation;
        advance(1);assert(s.home.state==HS_SETTLE && !hc_request(&s,&r));
        advance(300);
        apply(HC_PP_ARM,j,47);f->sw[j]=0x427;
        if(inject==1){f->sw[j]|=0x1000;fail();return;}
        if(inject==2){in.target[j]++;fail();return;}
        advance(1);
        apply(HC_PP_START,j,63);f->sw[j]=0x1027;advance(1);
        int32_t start=f->actual[j];
        int32_t delta=r.intent.target-start;
        /* Piecewise linear SIL stimulus, not a motion profile. */
        int32_t steps=(int32_t)(((int64_t)(delta<0?-delta:delta)*6000+
                       51200*r.intent.rpm-1)/(51200*r.intent.rpm));
        for(int32_t i=1;i<steps;i++){
            apply(HC_PP_RELEASE,j,47);f->sw[j]=0x27;
            in.drive.velocity[j]=delta<0?-1:1;
            f->actual[j]=start+(int32_t)((int64_t)i*delta/steps);
            if(inject==3){f->actual[j]=r.intent.target;fail();return;}
            if(inject==4 && i==3){f->actual[j]=start;fail();return;}
            advance(1);
        }
        in.drive.velocity[j]=0;
        apply(HC_PP_RELEASE,j,47);f->sw[j]=0x427;f->actual[j]=r.intent.target;
        advance(201);
        apply(HC_SEED,j,15);f->sw[j]=0x27;in.held=63;
        if(inject==5){in.target[j]--;fail();return;}
        f->actual[j]++; /* HOLD target differs from measured zero */
        advance(1);
        assert(s.home.map[j].anchor_raw==f->actual[j]);
    }
    assert(s.state==HC_ADOPT && s.request.generation==36);
}
int main(void)
{
    uint32_t t;
    assert(!hc_timeout_plan(6,100,&t) && !hc_timeout_plan(0,0,&t));
    assert(hc_timeout_plan(4,20000,&t) && t==20000);
    init();in.period[0]=60;assert(!hc_open(&s,&cfg,&in) && s.reason==HC_CONFIG);
    init();in.timeout_ms[3]=50000;assert(!hc_open(&s,&cfg,&in) && s.node==4);
    init();cfg.home.mapping=0;assert(!hc_open(&s,&cfg,&in));
    prepare();in.node=1;fail();
    prepare();in.applied++;fail();
    prepare();f->sw[3]|=0x1000;fail();
    prepare();advance(1);apply(HC_HM_START,3,31);f->sw[3]=0x1427;fail();
    prepare();advance(1);apply(HC_HM_START,3,31);advance(1);
    apply(HC_HM_START,3,31);f->sw[3]=0x1427;in.limit_seen=8;in.limit_generation=1;fail();
    prepare();in.guard=false;fail();
    prepare();in.drive.lease=false;fail();
    prepare();in.session++;fail();
    prepare();f->sw[5]|=0x2000;fail();
    prepare();in.drive.feedback.paired=62;fail();
    prepare();f->epoch++;fail();
    prepare();in.node=in.applied=0;advance(99);fail();assert(s.home.error==HS_TIMEOUT);
    prepare();advance(1);apply(HC_HM_START,3,31);f->actual[3]=400;advance(1);
    apply(HC_HM_START,3,31);f->actual[3]=501;fail();
    for(unsigned k=1;k<=5;k++){sequence(k);assert(s.state==HC_FAULT);}
    sequence(0);advance(9);in.target[4]++;fail();
    sequence(0);advance(5);in.period[3]=60;fail();
    sequence(0);
    for(unsigned k=0;k<10;k++){
        uint16_t cw;int32_t raw[6];
        assert(s.state==HC_ADOPT && hc_hold(&s,&cw,raw) && cw==15);
        assert(!memcmp(raw,in.target,sizeof raw));
        advance(1);
    }
    assert(s.state==HC_READY && s.csp.state==SS_ACTIVE && s.csp.ref.state==CS_HOLD);
    assert(!hc_request(&s,&r) && !tick());
    puts("PASS T17 six-axis HM/PP edge sequence, readback, timeout caps, stale evidence, atomic HOLD adoption");
}
