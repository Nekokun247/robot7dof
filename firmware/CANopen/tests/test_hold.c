#include "co_hold.h"
#include <assert.h>
#include <stdio.h>
static Hold h;
static Frame sent[2];
static unsigned nsend;
static uint32_t now, epoch;
static uint8_t nmt;
static bool guard_drop,guard_bad,freeze;
static int32_t moving_velocity;
static int32_t seed=123;
static bool send(const Frame *f,unsigned n)
{
    assert(hold_tx_allowed(&h,f,n));
    nsend=n;sent[0]=f[0];if(n==2)sent[1]=f[1];
    return true;
}
bool port_send(const Frame *f,unsigned n){return send(f,n);}
static uint32_t value(uint16_t i,uint8_t s)
{
    switch(i){
    case 0x1000:return 402;
    case 0x1017:return 1000;
    case 0x6041:return 0x40;
    case 0x6061:return 8;
    case 0x6064:case 0x607a:return (uint32_t)seed;
    case 0x60c2:return s==2?0xfd:h.stage==H_PERIOD_R?10:60;
    case 0x2002:return limits[h.node-1].rpm;
    case 0x1400:case 0x1401:case 0x1402:return s==1?0x200+0x100*(i-0x1400)+h.node:255;
    case 0x1800:case 0x1801:return s==1?0x180+0x100*(i-0x1800)+h.node:1;
    case 0x1600:return s==0?1:0x60400010;
    case 0x1601:return s==0?2:s==1?0x607a0020:0x60400010;
    case 0x1602:return s==0?1:0x60ff0020;
    case 0x1a00:return s==0?2:s==1?0x60410010:0x60610008;
    case 0x1a01:return s==0?2:s==1?0x60640020:0x606c0020;
    default:return 0;
    }
}
static void step(bool permit,bool keep,bool feedback,bool wrong)
{
    ++now;nsend=0;
    if(keep && now%100==0)assert(hold_keep(&h,h.seq+1,now)==OK);
    hold_tick(&h,now,permit,ALL_AXES,nmt==127?ALL_AXES:ALL_AXES&~(1u<<(h.node-1)),nmt,false,true,epoch,send);
    if(nsend==1 && sent[0].id==0){nmt=sent[0].d[0]==1?5:127;}
    else if(nsend==1 && h.guard_pending && sent[0].id==0x600u+h.guard_node){
        if(h.cycle_pending) {
            assert(now-h.last_cycle>=HOLD_GUARD_SLOT_FIRST_MS);
            assert(now-h.last_cycle<=HOLD_GUARD_SLOT_LAST_MS);
        }
        Frame bad=sent[0];bad.d[0]=0x2b;assert(!hold_tx_allowed(&h,&bad,1));
        bad=sent[0];bad.id=0x600+h.node;assert(!hold_tx_allowed(&h,&bad,1));
        bad=sent[0];bad.d[1]=0x40;assert(!hold_tx_allowed(&h,&bad,1));
        if(!guard_drop){
            Frame r=sent[0];r.id-=0x80;r.d[0]=0x4b;
            putle(r.d+4,guard_bad?0x27:0x40,2);
            hold_rx(&h,&r,now,epoch);
        }
    }else if(nsend==1 && h.pending){
        Frame r=sent[0];r.id-=0x80;r.d[0]=h.expected;
        putle(r.d+4,wrong?99:value(h.index,h.sub),4);
        hold_rx(&h,&r,now,epoch);
    }else if(nsend==1 && sent[0].id==0x80){
        assert(h.stage==H_POST_DISABLE && h.disabled_observed);
        Frame bad={.id=0x300+h.node,.len=6};
        assert(!hold_tx_allowed(&h,&bad,1));
        Frame batch[2]={bad,sent[0]};assert(!hold_tx_allowed(&h,batch,2));
        ++epoch;
        if(feedback) {
            Frame a={.id=0x180+h.node,.len=3,.d={0x40,0,8}};
            Frame b={.id=0x280+h.node,.len=8};putle(b.d,(uint32_t)h.position,4);
            hold_rx(&h,&b,now,epoch);hold_rx(&h,&a,now,epoch);
        }
    }else if(nsend==2){
        assert((int32_t)getle(sent[0].d,4)==hold_target(&h));
        Frame bad[2]={sent[0],sent[1]};bad[0].d[0]++;
        assert(!hold_tx_allowed(&h,bad,2));
        bad[0]=sent[0];bad[0].id++;assert(!hold_tx_allowed(&h,bad,2));
        ++epoch;
        if(feedback){
            uint16_t cw=getle(sent[0].d+4,2);
            Frame a={.id=0x180+h.node,.len=3,.d={0,0,8}};
            putle(a.d,cw==6?0x21:cw==7?0x23:cw==15?0x27:0x40,2);
            Frame b={.id=0x280+h.node,.len=8};
            putle(b.d,wrong?(uint32_t)(hold_target(&h)+77):freeze?(uint32_t)seed:getle(sent[0].d,4),4);
            if(h.direction && h.stage==H_HOLD &&
               ((h.hold_cycles>=MOTION_DWELL && h.hold_cycles<MOTION_DWELL+motion_ramp(&h)) ||
                (h.hold_cycles>=2u*MOTION_DWELL+motion_ramp(&h) && h.hold_cycles<2u*MOTION_DWELL+2u*motion_ramp(&h))))
                putle(b.d+4,(uint32_t)moving_velocity,4);
            hold_rx(&h,&a,now,epoch-1);assert(h.seen==0);
            hold_rx(&h,&a,now,epoch);hold_rx(&h,&b,now,epoch);
        }
    }
}
static void init(uint8_t node)
{
    h=(Hold){0};now=epoch=0;nmt=127;guard_drop=guard_bad=freeze=false;seed=123;moving_velocity=0;
    assert(hold_start(&h,0,0,0)==INVALID);
    assert(hold_start(&h,node,254,0)==OK);
    assert(hold_keep(&h,0,0)==SEQUENCE);
    assert(hold_keep(&h,255,0)==OK);
    assert(hold_keep(&h,0,0)==OK);
}
static void reach(uint8_t target)
{
    for(unsigned i=0;i<1000&&h.stage!=target;i++)step(true,true,true,false);
    assert(h.stage==target);
}
static bool scan_send(const Frame *f,unsigned n)
{
    assert(n==1 && scan_read_frame(f));
    sent[0]=f[0];nsend=n;return true;
}
static uint8_t gate(const Scan *s,uint32_t t)
{
    return hold_admission(&h,s,t,true,true,ALL_AXES,ALL_AXES,false,true,true);
}
static void commission_then_hold(void)
{
    Scan s={0};h=(Hold){0};now=epoch=0;nmt=127;guard_drop=guard_bad=freeze=false;seed=123;moving_velocity=0;
    assert(gate(&s,0)==HA_READY);
    assert(hold_admission(&h,&s,0,false,true,ALL_AXES,ALL_AXES,false,true,true)==HA_LOCKED);
    assert(hold_admission(&h,&s,0,true,false,ALL_AXES,ALL_AXES,false,true,true)==HA_PERMIT);
    assert(hold_admission(&h,&s,0,true,true,1,ALL_AXES,false,true,true)==HA_HEARTBEAT);
    assert(hold_admission(&h,&s,0,true,true,ALL_AXES,1,false,true,true)==HA_PREOP);
    assert(hold_admission(&h,&s,0,true,true,ALL_AXES,ALL_AXES,true,true,true)==HA_BUS);
    assert(hold_admission(&h,&s,0,true,true,ALL_AXES,ALL_AXES,false,false,true)==HA_TX_BUSY);
    assert(hold_admission(&h,&s,0,true,true,ALL_AXES,ALL_AXES,false,true,false)==HA_NOT_IDLE);
    assert(scan_start(&s,0));
    assert(gate(&s,0)==HA_SCAN_RUNNING);
    for(unsigned j=0;j<AXES;j++) for(unsigned i=0;i<SCAN_OBJECTS;i++) {
        now=(j*SCAN_OBJECTS+i)*SCAN_INTERVAL_MS;
        nsend=0;scan_tick(&s,now,false,scan_send);
        assert(nsend==1 && s.pending && gate(&s,now)==HA_SCAN_RUNNING);
        Frame r=sent[0];r.id-=0x80;r.d[0]=0x43+4*(4-scan_objects[i].size);
        h.node=j+1;
        putle(r.d+4,value(scan_objects[i].index,scan_objects[i].sub),4);
        scan_rx(&s,&r,now+1);
    }
    h=(Hold){0};
    assert(s.state==SCAN_DONE && scan_ok_count(&s)==216);
    assert(gate(&s,s.completed_at)==HA_SCAN_QUIET);
    assert(gate(&s,s.completed_at+99)==HA_SCAN_QUIET);
    assert(gate(&s,s.completed_at+100)==HA_READY);
    Scan bad=s;bad.result[5][35].status=SCAN_TIMEOUT;
    assert(gate(&bad,s.completed_at+100)==HA_SCAN_ERRORS);
    bad=s;bad.state=SCAN_ABORTED;
    assert(gate(&bad,s.completed_at+100)==HA_SCAN_ABORTED);
    bad=s;bad.pending=true;assert(gate(&bad,s.completed_at+100)==HA_SCAN_RUNNING);
    bad=s;bad.completed_at=UINT32_MAX-49;
    assert(gate(&bad,49)==HA_SCAN_QUIET && gate(&bad,50)==HA_READY);
    now=s.completed_at+100;
    assert(hold_admission_status(gate(&s,now))==OK);
    assert(hold_start(&h,1,0,now)==OK);
    assert(gate(&s,now)==HA_PREVIOUS);
    /* Preserve the scan results and repeat the full independent HOLD preflight. */
    reach(H_HOLD);
    while(h.stage!=H_DONE && h.stage!=H_FAIL && now<120000)step(true,true,true,false);
    assert(h.stage==H_DONE&&h.hold_cycles==10000&&h.cycles==10006&&nmt==127&&h.guard_reads>=10000);
    assert(scan_ok_count(&s)==216 && s.state==SCAN_DONE && !scan_start(&s,now));
    puts("PASS commissioning -> quiet handoff -> full HOLD, scan result retention, blocked invalid states");
}
static void test_motion(void)
{
    for(uint8_t profile=PROFILE_LINEAR;profile<=PROFILE_QUINTIC;profile++)
    for(uint8_t node=1;node<=6;node++) for(int dir=-1;dir<=1;dir+=2) {
        init(node);h=(Hold){0};
        assert(motion_start(&h,node,0,now,0)==INVALID);
        assert(motion_start_profile(&h,node,0,now,dir,2)==INVALID);
        assert(motion_start_profile(&h,node,0,now,dir,profile)==OK);
        moving_velocity=3*dir;
        reach(H_HOLD);
        int32_t prev=seed, peak=0;
        while(h.stage!=H_DONE && h.stage!=H_FAIL && now<20000) {
            step(true,true,true,false);
            if(nsend==2) {
                int32_t t=(int32_t)getle(sent[0].d,4);
                int32_t x=(t-seed)*dir;
                assert(x>=0 && x<=(int32_t)MOTION_COUNTS);
                assert(t-prev>=-1 && t-prev<=1);
                if(x>peak)peak=x;
                prev=t;
            }
        }
        assert(h.stage==H_DONE && h.hold_cycles==motion_cycles(&h) && h.cycles==motion_cycles(&h)+6+POST_CYCLES && h.post_samples==POST_CYCLES && h.disabled_observed && h.profile_complete &&
               h.position==seed && peak==MOTION_COUNTS && nmt==127);
        assert(motion_start(&h,node,0,now,dir)==BUSY);
    }
    init(1);h=(Hold){0};seed=counts(0,limits[0].max_cd)-100;
    assert(!motion_reference_ok(1,seed,1));
    assert(motion_reference_ok(1,seed,-1));
    assert(!motion_reference_ok(1,INT32_MAX,1));
    assert(!motion_reference_ok(1,INT32_MIN,-1));
    assert(motion_start(&h,1,0,now,1)==OK);
    reach(H_FAIL);assert(h.error==LIMIT);
    init(1);h=(Hold){0};assert(motion_start(&h,1,0,now,1)==OK);
    reach(H_HOLD);freeze=true;for(unsigned i=0;i<3000 && h.stage!=H_FAIL;i++)step(true,true,true,false);assert(h.stage==H_FAIL);assert(h.error==NO_PROGRESS);
    init(1);h=(Hold){0};assert(motion_start(&h,1,0,now,-1)==OK);
    reach(H_HOLD);h.stop=true;step(true,true,true,false);
    assert(h.stage==H_FAIL&&h.error==INTERLOCK);
    puts("PASS T05 all nodes/directions, bounded 1-count steps, endpoints, limit margin, frozen encoder and STOP");
}
static void test_supervision(void)
{
    /* Emulate correlated TPDO2 samples at the same schedule phase as T05.
     * No assumption about the vendor raw-velocity scale. */
    for(unsigned scenario=0;scenario<5;scenario++) {
        init(1);h=(Hold){0};
        assert(motion_start(&h,1,0,now,1)==OK);
        h.stage=H_HOLD;h.hold_cycles=scenario==2?100+256+75:144;
        h.ref=3;h.cycles=148;h.sample_cycle=147;h.position=27;
        h.cycle_pending=true;h.sync_expected=148;
        Frame b={.id=0x281,.len=8};
        int32_t q=30,v=3;
        if(scenario==1)v=MOTION_VELOCITY_RAW+1;
        if(scenario==2){q=240;h.position=240;v=0;}
        if(scenario==3)q=36;
        if(scenario==4){h.hold_cycles=90;q=3;h.position=3;v=3;}
        putle(b.d,q,4);putle(b.d+4,v,4);
        hold_rx(&h,&b,10,148);
        const uint8_t errors[]={OK,VELOCITY_LIMIT,SETTLING_ERROR,POSITION_RATE,VELOCITY_LIMIT};
        assert(h.error==errors[scenario]);
        assert(h.sample_cycle==148 && h.sample_target==(scenario==2?259:scenario==4?3:48));
        if(!scenario)assert(h.stage==H_HOLD && h.sample_delta==3);
        else assert(h.stage==H_FAIL);
    }
    puts("PASS T05 failure replay: raw 3 accepted during ramp; rate/velocity/settling and standstill violations latched");
}
/* Captured 50 ramp samples from T05b 20261218_225939, cycles 104..153.
 * Replay the original paired position/raw velocity with exact target. */
static void test_t05b_capture(void)
{
    const int32_t q[]={3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,3,
        5,5,5,5,6,6,8,8,9,9,9,11,11,13,13,13,14,16,17,17,19,20,22,23,25,26,27,30,30,33,36,37,42};
    const int32_t v[]={0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
        1,1,0,0,0,0,0,0,0,0,0,1,1,1,1,0,0,2,2,1,0,2,2,2,1,0,1,3,2,2,4,2,4};
    _Static_assert(sizeof(q)==sizeof(v),"replay length");
    init(1);h=(Hold){0};assert(motion_start(&h,1,0,now,1)==OK);
    h.stage=H_HOLD;h.ref=3;h.position=3;h.sample_cycle=103;
    for(unsigned i=0;i<sizeof q/sizeof q[0];i++) {
        h.hold_cycles=100+i;h.cycles=104+i;h.sync_expected=h.cycles;
        h.seen=0;h.cycle_pending=true;
        Frame b={.id=0x281,.len=8};putle(b.d,q[i],4);putle(b.d+4,v[i],4);
        hold_rx(&h,&b,i*10,h.cycles);
        assert(h.stage==H_HOLD && h.error==OK && h.sample_target==4+(int32_t)i);
    }
    assert(h.peak_delta==5 && h.peak_tracking==23 && h.rate_sum<=MOTION_WINDOW_COUNTS);
    puts("PASS captured T05b 50-sample ramp replay through former POSITION_RATE fault (cycle 153)");
}
static void test_profiles_and_rate(void)
{
    assert(motion_offset(PROFILE_QUINTIC,0)==0);
    assert(motion_offset(PROFILE_QUINTIC,256)==128);
    assert(motion_offset(PROFILE_QUINTIC,512)==256);
    assert(motion_offset(PROFILE_QUINTIC,UINT32_MAX)==256);
    uint32_t prev=0;
    for(uint32_t k=1;k<=512;k++) {
        uint32_t x=motion_offset(PROFILE_QUINTIC,k);
        assert(x>=prev && x-prev<=1 && x<=256);prev=x;
        assert(x+motion_offset(PROFILE_QUINTIC,512-k)>=255 &&
               x+motion_offset(PROFILE_QUINTIC,512-k)<=257);
    }
    assert(motion_offset(PROFILE_QUINTIC,1)==0 && motion_offset(PROFILE_QUINTIC,511)==256);
    /* Oscillatory 4-count samples individually pass, absolute travel over
     * 100 ms fails even though signed net displacement is near zero. */
    init(1);h=(Hold){0};assert(motion_start(&h,1,0,now,1)==OK);
    h.stage=H_HOLD;h.ref=0;h.position=0;h.sample_cycle=100;
    for(unsigned i=0;i<10 && h.stage!=H_FAIL;i++) {
        h.hold_cycles=100+i;h.cycles=101+i;h.sync_expected=h.cycles;h.seen=0;h.cycle_pending=true;
        Frame b={.id=0x281,.len=8};putle(b.d,(i%2)?0:4,4);
        hold_rx(&h,&b,i*10,h.cycles);
    }
    assert(h.error==SUSTAINED_RATE && h.rate_sum==40);
    /* Standstill keeps original instantaneous position-step guard. */
    init(1);h=(Hold){0};assert(motion_start(&h,1,0,now,1)==OK);
    h.stage=H_HOLD;h.ref=0;h.sample_cycle=10;h.cycles=h.sync_expected=11;h.cycle_pending=true;
    Frame b={.id=0x281,.len=8};putle(b.d,5,4);hold_rx(&h,&b,10,11);
    assert(h.error==POSITION_RATE);
    puts("PASS quintic monotonic/endpoints/quantized step; sustained oscillation and standstill burst fault");
}
static void test_release(void)
{
    /* Both measured T05e release pairs, both arrival orders, and failure cases. */
    for(unsigned scenario=0;scenario<8;scenario++) {
        init(1);h=(Hold){0};assert(motion_start_profile(&h,1,0,0,-1,PROFILE_QUINTIC)==OK);
        h.stage=H_VOLTAGE;h.ref=scenario==0?6:2;
        h.position=h.pre_disable_q=scenario==0?6:3;
        h.cycles=h.sync_expected=1330;h.sample_cycle=1329;h.cycle_pending=true;
        h.profile_complete=true;
        Frame a={.id=0x181,.len=3,.d={0x40,2,8}};
        Frame b={.id=0x281,.len=8};
        putle(b.d,(uint32_t)(scenario==0?-3:scenario==2?-20:-9),4);
        putle(b.d+4,(uint32_t)-6,4);
        if(scenario==3)a.d[0]=0x21; /* not disabled: old guard applies */
        if(scenario==4)a.d[0]=0x48; /* fault */
        if(scenario==5)putle(b.d+4,9,4);
        if(scenario==0){hold_rx(&h,&a,0,1330);hold_rx(&h,&b,0,1330);}
        else {
            hold_rx(&h,&b,0,1330);assert(h.sample_cycle==1329 && !h.disabled_observed);
            hold_rx(&h,&a,0,1330);
        }
        if(scenario==2 || scenario==5){assert(h.error==POST_RELEASE && h.disabled_observed);continue;}
        if(scenario==3){assert(h.error==POSITION_RATE && !h.disabled_observed);continue;}
        if(scenario==4){assert(h.error==DRIVE && !h.disabled_observed);continue;}
        assert(h.error==OK && h.disabled_observed && h.release_warning && h.peak_delta==0);
        assert(h.sample_supervision==SUP_PASSIVE && h.post_peak_step==(scenario==0?9:12));
        h.last_cycle=0;h.stage_at=0;h.guard_mask=62;
        now=10;epoch=1330;nmt=5;nsend=0;
        hold_tick(&h,now,true,ALL_AXES,62,5,false,true,epoch,send);
        assert(h.stage==H_POST_DISABLE && nsend==1 && sent[0].id==0x80);
        if(scenario==6){hold_tick(&h,20,true,ALL_AXES,62,5,false,true,epoch+1,send);assert(h.error==FEEDBACK);continue;}
        if(scenario==7){hold_tick(&h,11,false,ALL_AXES,62,5,false,true,epoch,send);assert(h.error==INTERLOCK);continue;}
        ++epoch;b.d[4]=0;b.d[5]=0;b.d[6]=0;b.d[7]=0;
        hold_rx(&h,&a,now,epoch);hold_rx(&h,&b,now,epoch);
        for(unsigned i=0;i<800 && h.stage!=H_DONE && h.stage!=H_FAIL;i++)step(true,true,true,false);
        assert(h.stage==H_DONE && h.post_samples==POST_CYCLES && h.post_stable>=10);
        assert(h.post_travel==(scenario==0?9:12) && nmt==127);
    }
    /* Subsequent passive motion does not reuse the first-release allowance. */
    init(1);h.stage=H_POST_DISABLE;h.direction=1;h.disabled_observed=true;
    h.cycle_pending=true;h.cycles=h.sync_expected=2;h.sample_cycle=1;
    Frame a={.id=0x181,.len=3,.d={0x40,0,8}}, b={.id=0x281,.len=8};
    putle(b.d,5,4);hold_rx(&h,&a,0,2);hold_rx(&h,&b,0,2);
    assert(h.error==POST_RELEASE);
    init(1);h.stage=H_POST_DISABLE;h.direction=1;h.disabled_observed=true;
    h.cycle_pending=true;h.cycles=h.sync_expected=2;h.sample_cycle=1;
    a.d[0]=0x27;hold_rx(&h,&a,0,2);hold_rx(&h,&b,0,2);
    assert(h.error==DRIVE);
    /* Passive cumulative travel and insufficient final stability still fail. */
    init(1);h.stage=H_POST_DISABLE;h.direction=1;h.disabled_observed=true;
    h.cycle_pending=true;h.cycles=h.sync_expected=2;h.sample_cycle=1;
    h.post_travel=29;a.d[0]=0x40;putle(b.d,2,4);
    hold_rx(&h,&a,0,2);hold_rx(&h,&b,0,2);assert(h.error==POST_RELEASE);
    init(1);h.stage=H_POST_DISABLE;h.direction=1;h.disabled_observed=true;
    h.cycle_pending=true;h.cycles=h.sync_expected=2;h.sample_cycle=1;
    h.post_samples=POST_CYCLES-1;h.post_stable=0;h.guard_mask=62;
    putle(b.d,3,4);hold_rx(&h,&a,0,2);hold_rx(&h,&b,0,2);
    assert(h.error==OK && h.post_samples==POST_CYCLES && h.post_stable==0);
    hold_tick(&h,10,true,ALL_AXES,62,5,false,true,2,send);
    assert(h.error==POST_UNSTABLE);
    puts("PASS T05e 9/12-count release replay, both PDO orders, passive whitelist, limits, unconfirmed state, missing feedback and permit");
}
/* Exact T05f release feedback suffixes from node 1, both trials. */
static void test_t05f_replay(void)
{
    const int32_t q1[]={-6,-13},v1[]={-5,-8};
    const int32_t q2[]={-5,-8,-9,-11,-11,-11,-13,-13,-13,-13,-13,-13,-13,-13,-13,-13,-14};
    const int32_t v2[]={-4,-6,-3,-1,0,0,-1,-1,0,0,0,0,0,0,0,0,-1};
    for(unsigned trial=0;trial<2;trial++) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,0,-1)==OK);
        h.stage=H_VOLTAGE;h.ref=h.position=h.pre_disable_q=3;h.profile_complete=true;
        h.sample_cycle=1329;
        const int32_t *q=trial?q2:q1,*v=trial?v2:v1;
        unsigned n=trial?sizeof q2/sizeof q2[0]:sizeof q1/sizeof q1[0];
        for(unsigned i=0;i<n;i++) {
            h.stage=i?H_POST_DISABLE:H_VOLTAGE;h.cycles=h.sync_expected=1330+i;
            h.seen=0;h.cycle_pending=true;
            Frame a={.id=0x181,.len=3,.d={0x40,2,8}},b={.id=0x281,.len=8};
            putle(b.d,(uint32_t)q[i],4);putle(b.d+4,(uint32_t)v[i],4);
            hold_rx(&h,&a,i*10,h.cycles);hold_rx(&h,&b,i*10,h.cycles);
            if(i+1<n)assert(h.error==OK);
        }
        assert(h.error==POST_RELEASE && h.stage==H_FAIL && h.profile_complete);
        assert(h.cycles==(trial?1346:1331));
    }
    puts("PASS exact T05f release replay: cycle 1331/1346 failures preserved, no relaxed envelope");
}
static void test_brake(void)
{
    const unsigned stops[]={0,99,100,350,611,612,711,712,980,1223,1224,1323};
    for(int dir=-1;dir<=1;dir+=2) for(unsigned i=0;i<sizeof stops/sizeof *stops;i++) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,now,dir)==OK);
        reach(H_HOLD);
        while(h.hold_cycles<stops[i] && now<15000 && h.stage==H_HOLD)
            step(true,true,true,false);
        assert(h.hold_cycles==stops[i]);
        int32_t start=hold_target(&h);
        assert(session_action(&h,SESSION_BRAKE,h.seq+2,now)==SEQUENCE);
        assert(session_action(&h,SESSION_BRAKE,h.seq+1,now)==OK);
        assert(session_action(&h,SESSION_BRAKE,h.seq+1,now)==INTERLOCK);
        assert(hold_target(&h)==start);
        for(unsigned t=0;t<2500;t++) {
            step(true,true,true,false);
            assert(h.stage==H_HOLD || h.stage==H_SESSION_HOLD);
            if(nsend==2) assert(getle(sent[0].d+4,2)==15);
            int32_t delta=dir*(hold_target(&h)-start);
            assert(delta>=-10 && delta<=10);
            if(stops[i]==350) assert(delta>=0);
            else if(stops[i]==980) assert(delta<=0);
            else assert(delta==0);
        }
        assert(h.stage==H_SESSION_HOLD && h.session_stopped && !h.profile_complete);
        assert(h.session_completed==0 && h.session_hold_cycles>=100 && h.ref==seed);
        if(stops[i]==350 || stops[i]==980) assert(h.stop_target!=start);
        assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==LOCKED);
        assert(session_action(&h,SESSION_OFF,h.seq+1,now)==OK);
        reach(H_DONE);
        assert(h.position==h.stop_target && h.post_samples==50);
    }
    init(1);h=(Hold){0};assert(session_start(&h,1,0,now,1)==OK);
    reach(H_HOLD);
    assert(session_action(&h,SESSION_BRAKE,h.seq+1,now)==OK);
    for(unsigned t=0;t<20;t++) step(true,true,true,false);
    step(false,true,true,false);
    assert(h.stage==H_FAIL && h.error==INTERLOCK);
    puts("PASS T07 brake, dwell boundaries, retained target through OFF, permit loss");
}

static void test_continuous(void)
{
    for(int dir=-1;dir<=1;dir+=2) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,now,dir)==OK);
        h.continuous=true;reach(H_HOLD);
        while(now<CONT_TIMEOUT_MS && h.stage!=H_DONE && h.stage!=H_FAIL) {
            step(true,true,true,false);
            if(nsend==2 && !h.session_off) assert(getle(sent[0].d+4,2)==15);
            if(h.stage!=H_SESSION_HOLD || h.session_hold_cycles!=600 ||
               h.session_next || h.session_off) continue;
            assert(h.ref==seed && h.position==seed);
            if(h.session_completed<3) {
                assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==OK);
            } else {
                assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==LOCKED);
                assert(session_action(&h,SESSION_OFF,h.seq+1,now)==INTERLOCK);
                assert(session_action(&h,SESSION_STOP,h.seq+1,now)==OK);
                assert(session_action(&h,SESSION_OFF,h.seq+1,now)==OK);
            }
        }
        assert(h.stage==H_DONE && h.session_completed==3 && h.session_holds==3);
        assert(h.session_total_hold>=1800 && h.post_samples==50 && now>57000);
    }
    for(unsigned i=0;i<4;i++) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,0,1)==OK);
        h.continuous=true;h.stage=H_SESSION_HOLD;h.guard_mask=62;h.sw=0x27;
        h.session_hold_cycles=CONT_MAX_HOLD-1;
        h.cycle_pending=true;h.seen=3;h.sync_expected=1;
        if(i==0) hold_tick(&h,10,true,63,62,5,false,true,1,send);
        if(i==1) hold_tick(&h,500,true,63,62,5,false,true,1,send);
        if(i==2) {h.last_keep=70000;hold_tick(&h,70000,true,63,62,5,false,true,1,send);}
        if(i==3) {
            h.last_keep=55000;
            assert(session_action(&h,SESSION_NEXT,1,55000)==TIMEOUT && !h.session_next);
            continue;
        }
        assert(h.stage==H_FAIL && h.error==(i==1?INTERLOCK:TIMEOUT));
    }
    puts("PASS T08: 3 moves both directions, 6 s holds, explicit OFF, expiry, NEXT budget");
}
static void test_session(void)
{
    /* One enable sequence, two fixed profiles using the same original seed,
     * then explicit OFF. Every sample remains under the same watchdogs. */
    for(int dir=-1;dir<=1;dir+=2) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,now,dir)==OK);
        reach(H_HOLD);
        assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==INTERLOCK);
        assert(session_action(&h,SESSION_OFF,h.seq+1,now)==INTERLOCK);
        unsigned enables=0, disables=0;
        while(h.stage!=H_DONE && h.stage!=H_FAIL && now<40000) {
            step(true,true,true,false);
            if(nsend==2) {
                uint16_t cw=getle(sent[0].d+4,2);
                if(cw==15) enables++;
                else disables++;
            }
            if(h.stage==H_SESSION_HOLD) {
                assert(h.sw==0x27 && hold_target(&h)==seed);
                if(h.session_hold_cycles==99) assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==INTERLOCK);
                if(h.session_hold_cycles==100 && h.session_completed==1 && !h.session_next) {
                    assert(session_action(&h,SESSION_NEXT,h.seq+2,now)==SEQUENCE);
                    assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==OK);
                    assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==INTERLOCK);
                }
                if(h.session_hold_cycles==100 && h.session_completed==2 && !h.session_stopped) {
                    assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==LOCKED);
                    assert(session_action(&h,SESSION_STOP,h.seq+1,now)==OK);
                    assert(session_action(&h,SESSION_NEXT,h.seq+1,now)==LOCKED);
                }
                if(h.session_hold_cycles==110 && h.session_completed==2 && !h.session_off)
                    assert(session_action(&h,SESSION_OFF,h.seq+1,now)==OK);
            }
            if(h.session_completed<2 || !h.session_off) assert(disables==0);
        }
        assert(h.stage==H_DONE && h.session_completed==2 && h.session_holds==2 && h.session_off);
        assert(h.session_total_hold>=210 && h.post_samples==50 && h.session_peak_hold_error==0);
        assert(h.cycles==2*MOTION_QUINTIC_CYCLES+h.session_total_hold+6+POST_CYCLES);
        assert(disables==3 && enables>=2*MOTION_QUINTIC_CYCLES+210);
        assert(h.ref==seed && h.position==seed && nmt==127);
        assert(session_start(&h,1,0,now,dir)==BUSY);
    }
    /* Inject loss/stop/timeout at stationary HOLD without spending 13 s
     * per fault case; drive status and guard state are explicit. */
    for(unsigned scenario=0;scenario<7;scenario++) {
        init(1);h=(Hold){0};assert(session_start(&h,1,0,0,1)==OK);
        h.stage=H_SESSION_HOLD;h.ref=h.position=seed;h.sw=0x27;
        h.session_completed=1;h.session_hold_cycles=100;h.guard_mask=62;nmt=5;
        if(scenario==0) {hold_tick(&h,1,false,ALL_AXES,62,5,false,true,0,send);assert(h.error==INTERLOCK);}
        if(scenario==1) {hold_tick(&h,500,true,ALL_AXES,62,5,false,true,0,send);assert(h.error==INTERLOCK);}
        if(scenario==2) {h.last_keep=SESSION_TIMEOUT_MS;hold_tick(&h,SESSION_TIMEOUT_MS,true,ALL_AXES,62,5,false,true,0,send);assert(h.error==TIMEOUT);}
        if(scenario==3) {h.stage=H_HOLD;assert(session_action(&h,SESSION_STOP,1,0)==OK);hold_tick(&h,1,true,ALL_AXES,62,5,false,true,0,send);assert(h.error==INTERLOCK);}
        if(scenario==4) {h.session_hold_cycles=SESSION_MAX_HOLD-1;h.cycle_pending=true;h.seen=3;h.sync_expected=1;hold_tick(&h,10,true,ALL_AXES,62,5,false,true,1,send);assert(h.error==TIMEOUT);}
        if(scenario==5) {h.cycle_pending=true;h.cycles=h.sync_expected=1;h.sample_cycle=0;
            Frame b={.id=0x281,.len=8};putle(b.d,seed+17,4);hold_rx(&h,&b,0,1);assert(h.error==SETTLING_ERROR);}
        if(scenario==6) {h.session_off=true;assert(session_action(&h,SESSION_STOP,1,0)==OK);hold_tick(&h,1,true,ALL_AXES,62,5,false,true,0,send);assert(h.error==INTERLOCK);}
        assert(h.stage==H_FAIL);
    }
    puts("PASS bounded session: two profiles, no intermediate disable, STOP/OFF separation, HOLD bounds, expiry, permit, no rearm");
}
static void test_recovery(void)
{
    for(unsigned scenario=0;scenario<7;scenario++) {
        init(1);reach(H_HOLD);hold_fail(&h,FOLLOW);
        assert(h.recovery==R_WAIT_TX && h.error==FOLLOW);
        uint32_t start=now;
        hold_tick(&h,now,false,ALL_AXES,0,5,scenario==5,true,epoch,send);
        if(scenario==5){assert(h.recovery==R_UNCONFIRMED && !h.emergency_attempted);continue;}
        assert(h.recovery==R_WAIT_ACK && h.emergency_queued);
        Frame bogus={.id=0x581,.len=8,.d={0x4b,0x41,0x60,0,0x40}};
        hold_rx(&h,&bogus,now,epoch);assert(h.recovery==R_WAIT_ACK); /* stale read ignored */
        if(scenario==1) {
            hold_tick(&h,start+RECOVERY_TIMEOUT_MS,false,0,0,5,false,true,epoch,send);
            assert(h.recovery==R_UNCONFIRMED&&!h.recovery_sw_valid);continue;
        }
        Frame ack={.id=0x581,.len=8,.d={0x60,0x40,0x60,0}};
        if(scenario==2)ack.d[0]=0x80;
        hold_rx(&h,&ack,now+1,epoch);
        if(scenario==2){assert(h.recovery==R_UNCONFIRMED);continue;}
        assert(h.recovery==R_WAIT_READ);
        nsend=0;hold_tick(&h,now+1,false,0,0,5,false,true,epoch,send);assert(!nsend);
        hold_tick(&h,now+1+RECOVERY_SETTLE_MS,false,0,0,5,false,true,epoch,send);
        assert(h.recovery==R_WAIT_STATUS && sent[0].d[0]==0x40 && sent[0].d[1]==0x41);
        Frame bad=sent[0];bad.id++;assert(!hold_tx_allowed(&h,&bad,1));
        bad=sent[0];bad.d[0]=0x2b;assert(!hold_tx_allowed(&h,&bad,1));
        if(scenario==3) {
            hold_tick(&h,start+RECOVERY_TIMEOUT_MS,false,0,0,5,false,true,epoch,send);
            assert(h.recovery==R_UNCONFIRMED&&!h.recovery_sw_valid);continue;
        }
        if(scenario==4)bogus.d[4]=0x27;
        if(scenario==6)bogus.d[0]=0x80;
        hold_rx(&h,&bogus,now+2+RECOVERY_SETTLE_MS,epoch);
        assert(h.recovery==(scenario==0?R_CONFIRMED:R_UNCONFIRMED));
        assert(h.error==FOLLOW && h.stage==H_FAIL);
        assert(hold_start(&h,1,0,now)==BUSY);
        nsend=0;hold_tick(&h,now+300,false,0,0,5,false,true,epoch,send);assert(!nsend);
    }
    puts("PASS fault recovery: exact selected write ACK + status read, stale/abort/timeout/bus/unsafe status, no restart");
}
#include "co_group.h"
static void test_group(void)
{
    GroupBatch b={0};
    int32_t targets[AXES]={INT32_MIN,-12,0,14,15,INT32_MAX};
    assert(group_plan(&b,1,targets));
    assert(!group_plan(&b,2,targets));
    assert(!group_complete(&b,2,1,100));
    assert(!group_complete(&b,1,0,0));
    assert(!group_complete(&b,1,6,1701));
    for(unsigned j=0;j<AXES;j++) {
        assert(!group_seal(&b,1,2200));
        assert(group_complete(&b,1,j+1,230*(j+1)));
        assert(!group_complete(&b,1,j+1,230*(j+1)));
        assert((int32_t)getle(b.rpdo[j].d,4)==targets[j]);
        assert(!getle(b.rpdo[j].d+4,2) && b.rpdo[j].id==0x301+j);
    }
    assert(!group_seal(&b,1,2199) && group_seal(&b,1,2200));
    assert(!group_seal(&b,1,2200) && b.sync.id==0x80 && !b.sync.len);
    Scan s={.state=SCAN_DONE};
    for(unsigned j=0;j<AXES;j++) {
        h.node=j+1;
        for(unsigned k=0;k<SCAN_OBJECTS;k++)
            s.result[j][k]=(ScanEntry){value(scan_objects[k].index,scan_objects[k].sub),SCAN_OK};
    }
    h=(Hold){0};
#if CO_LOCAL_HOME
    /* T24: this exact raw velocity on J4 was rejected in v0.4.9. */
    s.result[3][9].value=2;
    s.result[3][8].value=2992;
    Group local={.state=G_SCAN};
    group_tick(&local,&s,1,true,scan_send);
    assert(local.state==G_DONE && !local.error && local.position[3]==2992);
    s.result[3][6].value=0x27;
    local=(Group){.state=G_SCAN};
    group_tick(&local,&s,1,true,scan_send);
    assert(local.state==G_FAIL && local.error==INTERLOCK && local.index==0x6041);
    puts("PASS T24 local scan accepts raw velocity 2, still rejects unsafe status");
    return;
#endif
    Group g={.state=G_SCAN};
    uint32_t start=UINT32_MAX-25;
    group_tick(&g,&s,start,true,scan_send);
    assert(g.state==G_RUN);
    Group copy=g;
    group_tick(&copy,&s,start+11,true,scan_send);
    assert(copy.error==LATE);
    copy=g;
    group_tick(&copy,&s,start+1,false,scan_send);
    assert(copy.error==BUS);
    for(unsigned i=1;i<=1200;i++){
        uint32_t t=start+10*i;
        group_tick(&g,&s,t,true,scan_send);
        assert(g.pending && g.batch.sealed && g.batch.epoch==i);
        assert(sent[0].id==0x601+(i-1)%6);
        if(i==512 || i==600){
            assert((int32_t)getle(g.batch.rpdo[0].d,4)==seed+256);
            assert((int32_t)getle(g.batch.rpdo[1].d,4)==seed-224);
        }
        if(i>=1112) assert((int32_t)getle(g.batch.rpdo[0].d,4)==seed);
        Frame f=sent[0];
        f.id-=0x80;
        bool status=((i-1)/6)%2==0;
        f.d[0]=status?0x4b:0x43;
        putle(f.d+4,status?0x240:seed,4);
        if(i==1) {
            copy=g;group_tick(&copy,&s,t+10,true,scan_send);assert(copy.error==TIMEOUT);
            copy=g;Frame bad=f;bad.id++;group_rx(&copy,&bad,t+1);assert(copy.error==FEEDBACK);
            copy=g;bad=f;bad.d[4]=0x27;group_rx(&copy,&bad,t+1);assert(copy.error==DRIVE);
            copy=g;bad=f;bad.d[0]=0x80;group_rx(&copy,&bad,t+1);assert(copy.error==SDO_ABORT);
        }
        group_rx(&g,&f,t+2);
        assert(!g.pending && !g.error);
    }
    group_tick(&g,&s,start+12010,true,scan_send);
    uint8_t buf[88];
    assert(g.state==G_DONE && g.replies==1200 && group_report(&g,buf)==88);
    for(unsigned j=0;j<AXES;j++) assert(g.samples[j]==100 && !g.drift[j]);
    s.result[5][6].value=0x27;
    g=(Group){.state=G_SCAN};
    group_tick(&g,&s,1,true,scan_send);
    assert(g.error==INTERLOCK && g.node==6 && g.index==0x6041);
    puts("PASS T09 six-axis shadow, read gate, rollover and fault injection");
}

int main(void)
{
    test_group();
    test_supervision();
    test_t05b_capture();
    test_profiles_and_rate();
    test_release();
    test_session();test_brake();test_continuous();
    test_t05f_replay();
    test_recovery();
    test_motion();
    commission_then_hold();
    init(1);reach(H_HOLD);
    while(h.stage!=H_DONE && h.stage!=H_FAIL && now<110000)step(true,true,true,false);
    assert(h.stage==H_DONE&&h.hold_cycles==10000&&h.cycles==10006&&nmt==127&&h.guard_reads>=10000);
    assert(hold_start(&h,1,0,now)==BUSY);
    for(uint8_t node=1;node<=6;++node){init(node);reach(H_HOLD);h.stop=true;reach(H_DONE);assert(h.hold_cycles<10000);}
    init(1);reach(H_PERIOD_R);while(h.stage!=H_FAIL)step(true,true,true,true);assert(h.stage==H_FAIL&&h.error==MODE_ERROR);
    step(true,false,false,false);assert(h.emergency_attempted&&h.emergency_queued);
    init(1);reach(H_HOLD);step(false,false,false,false);assert(h.stage==H_FAIL&&h.error==INTERLOCK&&!h.emergency_attempted);
    step(false,false,false,false);assert(h.emergency_attempted);
    init(1);reach(H_HOLD);while(h.stage!=H_FAIL)step(true,false,true,false);assert(h.error==INTERLOCK);
    init(1);reach(H_HOLD);while(h.stage!=H_FAIL)step(true,true,false,false);assert(h.error==FEEDBACK);
    init(1);reach(H_HOLD);while(h.stage!=H_FAIL)step(true,true,true,true);assert(h.error==FOLLOW);
    init(1);hold_tick(&h,1,true,3,ALL_AXES,127,false,true,0,send);assert(h.stage==H_FAIL&&!h.touched);
    init(1);guard_bad=true;step(true,true,true,false);assert(h.stage==H_FAIL&&!h.touched&&h.guard_fault_node==2);
    init(1);reach(H_HOLD);guard_bad=true;while(h.stage!=H_FAIL)step(true,true,true,false);
    assert(h.error==DRIVE&&h.guard_fault_node!=1);
    init(1);reach(H_HOLD);guard_drop=true;while(h.stage!=H_FAIL)step(true,true,true,false);
    assert(h.error==TIMEOUT&&h.guard_fault_node!=1);
    init(1);reach(H_HOLD);Frame hb={.id=0x702,.len=1,.d={5}};
    hold_rx(&h,&hb,now,epoch);assert(h.stage==H_FAIL&&h.guard_fault_node==2);
    init(1);reach(H_HOLD);Frame pdo={.id=0x182,.len=3,.d={0x27,0,8}};
    hold_rx(&h,&pdo,now,epoch);assert(h.stage==H_FAIL&&h.guard_fault_node==2);
    init(1);hold_tick(&h,1,true,ALL_AXES,ALL_AXES&~2u,127,false,true,0,send);
    assert(h.stage==H_FAIL&&!h.touched&&h.guard_fault_node==2);
    init(1);reach(H_HOLD);Frame foreign={.id=0x80,.len=0};
    hold_rx(&h,&foreign,now,epoch);assert(h.stage==H_FAIL&&h.error==INTERLOCK);
    puts("PASS six-node guard & single-node hold: 10000 cycles, all node selections, STOP, whitelist, stale PDO, missing feedback, drift, period mismatch, interlocks");
}
