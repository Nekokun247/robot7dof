#include "home_sequence.h"
#include "csp_session.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <limits.h>
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static HomeSequence s;
static HomeConfig c;
static HomeObservation o;
static void init(void)
{
    memset(&s,0,sizeof s);memset(&c,0,sizeof c);memset(&o,0,sizeof o);
    c.mapping=c.method=c.limit=c.stop=c.corridor=c.timeout=ALL_AXES;
    for(unsigned j=0;j<AXES;j++)c.axis[j]=(HomeAxisConfig){51200,j==5?-1:1,-4,25000,-100000,100000,4};
    o.paired=o.stationary=o.held=ALL_AXES;o.permit=o.lease=o.healthy=o.search_guard=true;
    o.epoch=UINT32_MAX-100;
}
static bool tick(void){o.epoch++;return home_sequence_tick(&s,&o);}
static void advance(unsigned n){while(n--)assert(tick());}
static HomeCommand command(unsigned kind,unsigned node)
{
    HomeCommand a,b;assert(home_sequence_command(&s,&a));assert(home_sequence_command(&s,&b));
    assert(a.kind==kind && a.node==node && a.token==b.token && a.target==b.target);return a;
}
static void start_search(void)
{
    assert(home_sequence_open(&s,&c,&o));advance(200);
    HomeCommand p=command(HI_PREPARE_HM,4);o.ack_token=p.token;assert(tick());
    assert(s.state==HS_SEARCH);
}
int main(void)
{
    CspMap maps[AXES];int32_t target,cd;
    /* Both signs are hypotheses, not installed calibration. Verify every
     * legal joint centidegree with a nonzero, signed software origin. */
    init();
    for(unsigned j=0;j<AXES;j++){
        for(int sign=-1;sign<=1;sign+=2){
            c.axis[j].motor_sign=sign;
            int32_t zero=sign*32123;
            assert(home_zero_map(&c.axis[j],j,zero,&maps[j]));
            for(int32_t q=limits[j].min_cd;q<=limits[j].max_cd;q++){
                assert(csp_map_forward(&maps[j],j,q,&target));
                assert(csp_map_inverse(&maps[j],j,target,&cd) && cd==q);
                if(q) assert((target>zero)==(q*sign*limits[j].sign>0));
            }
            assert(!csp_map_forward(&maps[j],j,limits[j].min_cd-1,&target));
            assert(!csp_map_forward(&maps[j],j,limits[j].max_cd+1,&target));
            c.axis[j].offset_lo=INT32_MIN;c.axis[j].offset_hi=INT32_MAX;
            assert(!home_zero_map(&c.axis[j],j,INT32_MAX,&maps[j]));
            assert(!home_zero_map(&c.axis[j],j,INT32_MIN,&maps[j]));
        }
    }
    puts("PASS exhaustive joint centidegree round-trip, both signs, nonzero anchors and overflow rejection");
    init();c.mapping=0;assert(!home_sequence_open(&s,&c,&o) && s.error==HS_CONFIG);
    init();c.axis[3].drive_timeout_ms=50000;assert(!home_sequence_open(&s,&c,&o));
    init();c.axis[5].motor_sign=0;assert(!home_sequence_open(&s,&c,&o));
    init();assert(home_offset_target(&c.axis[0],0,0,&target) && target==-21333);
    assert(home_offset_target(&c.axis[5],5,100,&target) && target==12580);
    c.axis[0].offset_lo=-10;assert(!home_offset_target(&c.axis[0],0,0,&target));
    init();assert(home_sequence_open(&s,&c,&o));assert(!home_sequence_maps(&s,maps));
    advance(199);assert(s.state==HS_DELAY);advance(1);
    const unsigned order[]={4,6,2,1,3,5};
    const int32_t offsets[]={-21333,46933,39822,-33920,12693,12480};
    for(unsigned i=0;i<AXES;i++){
        unsigned j=order[i]-1;HomeCommand p=command(HI_PREPARE_HM,j+1);
        assert(p.method==-4);o.ack_token=p.token;advance(1);
        p=command(HI_START_HM,j+1);
        /* Stale completion from previous intent cannot advance the next axis. */
        o.done_token=p.token-1;advance(1);assert(s.state==HS_SEARCH);
        o.ack_token=p.token;advance(1);
        o.actual[j]=1234; o.done_token=p.token;advance(1);assert(s.state==HS_SETTLE);
        advance(299);assert(s.state==HS_SETTLE);advance(1);
        p=command(HI_OFFSET,j+1);assert(p.target==1234+offsets[j]);
        assert(p.rpm==limits[j].gear && p.acc_rpm_s==limits[j].gear*limits[j].acc_deg/6);
        o.ack_token=p.token;o.done_token=p.token;o.actual[j]=p.target;advance(1);
        advance(200);p=command(HI_HOLD,j+1);assert(p.target==o.actual[j]);o.ack_token=p.token;advance(1);
    }
    assert(s.state==HS_DONE && s.homed==ALL_AXES && home_sequence_maps(&s,maps));
    for(unsigned j=0;j<AXES;j++){
        assert(csp_map_inverse(&maps[j],j,o.actual[j],&cd) && cd==0);
        assert(csp_map_forward(&maps[j],j,100,&target) && (j==5?target<o.actual[j]:target>o.actual[j]));
    }
    /* Hand off exactly the new coordinate maps/held setpoints to CSP.
     * Synthetic owner supplies the observed CSP mode and verified setup. */
    CspSession session={0};CspAdmission a={0};CspObservation co={0};
    a.calibrated=a.homed=a.setup=ALL_AXES;
    co.healthy=co.permit=co.lease=true;co.feedback.paired=ALL_AXES;co.feedback.epoch=o.epoch;
    for(unsigned j=0;j<AXES;j++){
        a.map[j]=maps[j];a.seed[j]=o.actual[j];
        assert(csp_map_bounds(&a.map[j],j,&a.env[j].lo,&a.env[j].hi));
        a.env[j].max_step=10;a.env[j].max_accel=1;
        a.env[j].max_feedback_step=10;a.env[j].max_follow=4;
        co.feedback.actual[j]=a.seed[j];co.feedback.sw[j]=0x27;co.feedback.mode[j]=CSP;
    }
    assert(csp_session_adopt_hold(&session,&a,&co));
    for(unsigned k=0;k<10;k++){
        uint16_t cw;int32_t raw[AXES];
        assert(csp_session_output(&session,&cw,raw) && cw==15 && !memcmp(raw,a.seed,sizeof raw));
        co.feedback.epoch++;assert(csp_session_tick_raw(&session,&co,CS_KEEP,NULL,NULL));
    }
    assert(session.state==SS_ACTIVE && session.ref.state==CS_HOLD);
    advance(100);o.actual[0]+=5;assert(!tick() && s.error==HS_POSITION && !home_sequence_maps(&s,maps));
    init();start_search();o.done_token=s.token;assert(!tick() && s.error==HS_ACK);
    init();start_search();o.ack_token=s.token;advance(2499);assert(!tick() && s.error==HS_TIMEOUT);
    init();start_search();advance(99);assert(!tick() && s.error==HS_TIMEOUT);
    init();start_search();o.actual[0]=5;assert(!tick() && s.error==HS_POSITION);
    init();start_search();o.search_guard=false;assert(!tick() && s.error==HS_LIVE);
    init();start_search();o.epoch++;assert(!tick() && s.error==HS_STALE);
    init();start_search();o.fault=1;assert(!tick() && s.error==HS_DRIVE);
    init();start_search();o.lease=false;assert(!tick() && s.error==HS_LIVE);
    init();start_search();o.ack_token=o.done_token=s.token;o.actual[3]=99999;advance(1);
    advance(300);o.actual[3]=INT32_MAX;assert(!tick() && s.error==HS_POSITION);
    HomeCommand none;assert(!home_sequence_command(&s,&none));assert(!home_sequence_open(&s,&c,&o));
    init();assert(home_sequence_open(&s,&c,&o));o.ack_token=s.token;
    assert(!tick() && s.error==HS_ACK);
    init();start_search();o.ack_token=o.done_token=s.token;o.actual[3]=99999;advance(1);
    o.actual[3]=100001;assert(!tick() && s.error==HS_POSITION);
    for(int sign=-1;sign<=1;sign+=2){
        init();c.axis[3].motor_sign=sign;start_search();
        o.ack_token=o.done_token=s.token;advance(301);
        assert(s.state==HS_OFFSET);
        o.actual[3]=sign*5;assert(!tick() && s.error==HS_POSITION);
        init();c.axis[3].motor_sign=sign;start_search();
        o.ack_token=o.done_token=s.token;advance(301);
        o.actual[3]=s.offset_target-sign*5;assert(!tick() && s.error==HS_POSITION);
    }
    init();c.axis[0].counts_per_motor_rev=8;
    assert(!home_offset_target(&c.axis[0],0,0,&target));
    assert(!home_sequence_open(&s,&c,&o) && s.error==HS_CONFIG);
    init();c.axis[5].offset_lo=-500;c.axis[5].offset_hi=500;
    assert(!home_sequence_open(&s,&c,&o) && s.error==HS_CONFIG);
    puts("PASS homing corridor during settle, wrong direction, overshoot, spurious ACK and unresolved offset");
    puts("PASS home sequence six-axis order, signed offset, soft zero, stale/missing ack, wrap, timeout, motion guards and no CAN I/O");
}
