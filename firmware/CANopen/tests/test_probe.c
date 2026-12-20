#include "pdo_probe.h"
#include "traj_rx.h"
#include "traj_shadow.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static Frame last;
static unsigned writes;
static uint8_t marker;
bool port_send(const Frame *f,unsigned n) { (void)f; (void)n; assert(0); return false; }
static bool send_frame(const Frame *f,bool event,uint8_t tag)
{
    if (!f->id) {
        assert(!event && f->len==2 && f->d[1]>=1 && f->d[1]<=6);
        assert(f->d[0]==1 || f->d[0]==0x80);
    } else if (f->id==0x80) assert(event && f->len==0);
#if CO_HOME_WIRE
    else if(f->id>=0x601 && f->id<=0x606) assert(event && f->len==8 && f->d[0]==0x40);
#endif
    else {
        assert(event && f->id>=0x301 && f->id<=0x306 && f->len==6);
        assert(getle(f->d+4,2)==0 && getle(f->d,4)==f->id);
    }
    last=*f;
    marker=tag;
    writes++;
    return true;
}
static void heartbeats(Probe *p,uint8_t state)
{
    for(unsigned n=1;n<=6;n++){
        Frame f={.id=0x700+n,.len=1,.d={state}};
        probe_rx(p,&f,0);
    }
}
#if CO_TRAJ_SHADOW
static void preload_shadow(void)
{
    uint8_t p[94]={10,0,10,0,0},out[32],n;
    assert(!shadow_receive(&shadow,0x34,p,5,out,&n));
    memset(p,0,sizeof p);
    for (unsigned i=0;i<30;i+=3) {
        putle(p,i,4);
        assert(!shadow_receive(&shadow,0x35,p,94,out,&n));
    }
}
static void refill_shadow(void)
{
    uint8_t p[94]={0},out[32],n;
    if (shadow.head<900 && shadow.head-shadow.tail<=27) {
        putle(p,shadow.head,4);
        assert(!shadow_receive(&shadow,0x35,p,94,out,&n));
        if (shadow.head==900) assert(!shadow_receive(&shadow,0x36,NULL,0,out,&n));
    }
}
#endif
#if CO_HOME_WIRE
#include "wire_cases.h"
#endif
#if CO_FEEDBACK_WINDOW
static Probe failed_t22;
#endif
static void test_bus(uint8_t characterize,bool late_activity)
{
#if CO_TRAJ_SHADOW
    preload_shadow();
#endif
    (void)late_activity;
    uint32_t t=UINT32_MAX-64;
    Probe p={.state=P_START,.since=t,.keep=t};
    SyncStats stats={0};
#if CO_HOME_WIRE
    p.wire.characterize=characterize;
#else
    (void)characterize;
    (void)late_activity;
#endif
    writes=0;
    for(unsigned j=0;j<6;j++) p.target[j]=0x301+j;
    for(unsigned i=0;i<7;i++) probe_tick(&p,t++,0,true,true,send_frame);
    assert(p.state==P_OPERATIONAL && writes==6);
    heartbeats(&p,5);
    for(unsigned i=0;i<PROBE_CYCLES;i++,t+=10){
        uint32_t us=t*1000u;
        uint16_t stamp=(uint16_t)(65000+i*5000);
        p.keep=t;
        probe_tick(&p,t,us,true,true,send_frame);
        assert(p.phase==P_BURST && !p.error);
#if CO_TRAJ_SHADOW
        refill_shadow();
#endif
        if (!i) {
            Probe bad=p;
            probe_compare(&bad,us+2200,true,send_frame);
            assert(bad.error==LATE && writes==7);
            bad=p;
            probe_event(&bad,0x301,6,marker+1,stamp,us,&stats,send_frame);
            assert(bad.error==SEQUENCE);
            bad=p;
            probe_event(&bad,0x301,6,marker,stamp,us+1701,&stats,send_frame);
            assert(bad.error==LATE);
            bad=p;
            Frame saved=last;
            uint8_t tag=marker;
            probe_tick(&bad,t+500,us,true,true,send_frame);
            assert(bad.error==TIMEOUT && bad.state==P_RESTORE && last.d[0]==0x80);
            for (unsigned q=1;q<=6;q++) probe_tick(&bad,t+500+q,us,true,true,send_frame);
            assert(bad.state==P_PREOP);
            probe_tick(&bad,t+3100,us,true,true,send_frame);
            assert(bad.state==P_FAIL && !bad.restored && bad.error==TIMEOUT);
            last=saved;
            marker=tag;
        }
        for(unsigned j=0;j<6;j++){
            assert(last.id==0x301+j);
#if CO_HOME_WIRE
            assert(hw_allow_tx(&p,&last,true,marker,stamp));
            Frame enable=last;
            enable.d[4]=15;
            assert(!hw_allow_tx(&p,&enable,true,marker,stamp));
#endif
            probe_event(&p,last.id,6,marker,stamp+j*115,us+(j+1)*230,&stats,send_frame);
        }
        assert(p.sent==6 && !p.error);
        probe_compare(&p,us+2200,true,send_frame);
        assert(last.id==0x80);
#if CO_HOME_WIRE
        assert(hw_allow_tx(&p,&last,true,marker,stamp));
#endif
#if CO_CSP_MODEL
        if (i==999) {
            Probe bad=p;
            SyncStats ss=stats;
            bad.first+=57; bad.last+=57; /* isolate period gate, valid RPDO span/gap */
            /* At compare on time, actual SOF 114 us late. Reproduce T13. */
            probe_event(&bad,0x80,0,marker,stamp+1157,us+2414,&ss,send_frame);
            assert(bad.error==LATE && bad.fault_id==0x80 && bad.fault_cycle==1000);
            assert(bad.failed_phase==P_SYNC && bad.fault_period_us==10114 && ss.max_us==10114);
            assert(bad.paired==999 && bad.rpdo==6000);
            probe_fault(&bad,FEEDBACK,0x281);
            assert(bad.error==LATE && bad.fault_id==0x80 && bad.fault_period_us==10114);
            puts("PASS T13 reproduced final 10114 us SOF interval: first fault latched, threshold unchanged");
        }
#endif
        probe_event(&p,0x80,0,marker,stamp+1100,us+2300,&stats,send_frame);
        for(unsigned j=0;j<6;j++) {
            Frame a={.id=0x181+j,.len=3,.d={0x40,2}}, b={.id=0x281+j,.len=8};
#if CO_HOME_WIRE
            a.d[2]=CSP;
            putle(b.d,p.target[j],4);
            Probe moving=p;
            moving.wire.characterize=false;
            Frame wrong=b;
            putle(wrong.d+4,1,4);
            probe_rx(&moving,&wrong,stamp+1300+j*200);
            assert(moving.error==FOLLOW && moving.wire.follow_flags==2);
            assert(moving.wire.fault_rx && !moving.wire.fault_sw_valid);
            assert(moving.wire.fault_epoch==i+1 && moving.wire.fault_frame.id==b.id);
            moving=p;
            moving.wire.characterize=false;
            wrong=b;
            putle(wrong.d,p.target[j]+5,4);
            probe_rx(&moving,&wrong,stamp+1300+j*200);
            assert(moving.error==FOLLOW && moving.wire.follow_flags==1);
            moving=p;
            moving.wire.characterize=false;
            probe_rx(&moving,&a,stamp+1250+j*200);
            putle(wrong.d+4,UINT32_MAX,4);
            probe_rx(&moving,&wrong,stamp+1300+j*200);
            assert(moving.wire.follow_flags==3 && moving.wire.fault_sw_valid);
            assert(moving.wire.fault_sw==0x240);
            probe_fault(&moving,BUS,0);
            assert(moving.error==FOLLOW && moving.fault_id==b.id);
            uint8_t page[32];
            assert(!hw_page(&moving,7,page));
            moving.state=P_FAIL;
            assert(hw_page(&moving,7,page)==26 && page[3]==3);
            assert(!memcmp(page+18,wrong.d,8));
#endif
            if(!i && !j){
                Probe bad=p;
                probe_rx(&bad,&a,stamp+1099);
                assert(bad.error==FEEDBACK);
                bad=p;
                a.d[0]=0x27;
                probe_rx(&bad,&a,stamp+1300);
                assert(bad.error==DRIVE);
                a.d[0]=0x40;
                bad=p;
                probe_tick(&bad,t+10,us+10000,true,true,send_frame);
                assert(bad.error==FEEDBACK);
            }
#if CO_HOME_WIRE
            if(characterize==1 && ((i==538 && j==1)||(i==928 && j==2))){
                putle(b.d,p.target[j]+1,4);
                putle(b.d+4,i==538?1:UINT32_MAX,4);
            }
#if CO_FEEDBACK_WINDOW
            /* Measured T20C event epochs/signs; other positions/epochs synthetic.
             * Also exercise a sustained 20-sample raw activity below envelope. */
            if(characterize==2){
                if(!late_activity && i==150 && j==2){
                    /* Real rejected sample on an otherwise valid prefix.
                     * Freeze the failure through the existing NMT recovery. */
                    Probe bad=p;
                    Frame rejected=b;
                    putle(rejected.d+4,2,4);
                    probe_rx(&bad,&a,stamp+1300+j*200);
                    probe_rx(&bad,&rejected,stamp+1400+j*200);
                    assert(bad.error==FOLLOW && bad.paired==150 &&
                           bad.wire.qualification.epochs==150 && bad.wire.feedback[j].samples==151);
                    Frame saved=last;uint8_t tag=marker;unsigned count=writes;
                    for(unsigned k=0;k<7;k++) probe_tick(&bad,t+7+k,0,true,true,send_frame);
                    assert(bad.state==P_PREOP);
                    heartbeats(&bad,127);
                    probe_tick(&bad,t+14,0,true,true,send_frame);
                    assert(bad.state==P_FAIL && bad.restored);
                    failed_t22=bad;last=saved;marker=tag;writes=count;
                }
                if((i==94 && j==1)||(j==3 && (late_activity?i>=980:i<20))) putle(b.d+4,1,4);
                if((i==149 || i==150) && j==2) putle(b.d+4,UINT32_MAX,4);
                if(j==2 && i==149) putle(b.d,p.target[j]+2,4);
            }
#endif
#endif
            probe_rx(&p,&a,stamp+1300+j*200);
            probe_rx(&p,&b,stamp+1400+j*200);
            Probe bad=p;
            probe_rx(&bad,&b,stamp+1400+j*200);
            assert(bad.error==FEEDBACK);
        }
#if CO_HOME_WIRE
        test_window(&p,t,stamp+1100,&stats);
#endif
    }
    for(unsigned i=0;i<8;i++) probe_tick(&p,t++,0,true,true,send_frame);
    assert(p.state==P_PREOP && !p.restored && last.d[0]==0x80);
    heartbeats(&p,127);
    probe_tick(&p,t,0,true,true,send_frame);
    uint8_t buf[80];
    assert(probe_pack(&p,&stats,buf)==80 && p.state==P_DONE && p.restored);
#if CO_HOME_WIRE
    assert(p.wire.replies==48 && p.wire.max_roundtrip==600);
    for(unsigned i=0;i<=14;i++){
        unsigned n=hw_page(&p,i,buf);
        assert(n==(i>=9?42:i==8?6:i==7?26:i?34:22));
        for(unsigned j=0;j<n;j++) printf("%02x",buf[j]);
        puts("");
    }
#if CO_FEEDBACK_WINDOW
    if(characterize==2){
        assert(p.wire.qualification.epochs==1000 && p.wire.qualification.group_tail==(late_activity?0:849));
        assert(p.wire.qualification.nonzero[3]==20 && p.wire.qualification.changes[2]==2);
        for(unsigned page=15;page<=99;page++){
            unsigned n=hw_page(&p,(uint8_t)page,buf);
            assert(n==(page==15?58:page==99?29:77));
            for(unsigned j=0;j<n;j++)printf("%02x",buf[j]);
            puts("");
        }
        assert(!hw_page(&p,100,buf));
    }else
#endif
    assert(!hw_page(&p,15,buf));
    for(unsigned j=0;j<AXES;j++){
        const HwFeedback *f=&p.wire.feedback[j];
        assert(f->samples==1000);
        assert(f->positive==(characterize==2 && j==3?20u:(unsigned)(characterize && j==1)));
        assert(f->negative==(characterize==2 && j==2?2u:(unsigned)(characterize && j==2)));
    }
    puts("PASS T20 correlated uploads, 48 TX/RX, abort, stale, duplicate, late, drift and restore");
#endif
    assert(p.paired==1000 && p.rpdo==6000 && stats.periods==999 && stats.min_us==10000);
    for(unsigned j=0;j<6;j++) assert(p.pairs[j]==1000);
#if CO_TRAJ_SHADOW
    assert(shadow.ticks==1000 && shadow.tail==900 && shadow.hold==100 && shadow.state==SH_DONE);
#if CO_CSP_MODEL
    assert(shadow.model.ticks==1000 && shadow.model.samples==900 && shadow.model.hold==100 && shadow.model.ref.state==CS_HOLD);
#endif
    puts("PASS T12 full PDO transport + ring consumer, all RPDO targets unchanged and controlword zero");
#endif
    puts("PASS T10 full IRQ sequence, stale/duplicate/missing TPDO, marker wrap, timeout and PRE-OP");
}
static void test_capture(void)
{
    TrajRx r={0};
    uint8_t data[94]={20,0,4,0,0}, out[96], n;
    assert(!traj_receive(&r,0x34,data,5,out,&n) && n==2 && out[0]==64);
    memset(data,0,4);
    putle(data+4,(uint32_t)-30,4);
    putle(data+32,1500,2);
    assert(!traj_receive(&r,0x35,data,94,out,&n) && n==10 && r.fill==3);
    assert(!traj_receive(&r,0x35,data,94,out,&n) && r.fill==3);
    data[4]++;
    assert(traj_receive(&r,0x35,data,94,out,&n)==2 && r.fill==3);
    data[4]--;
    assert(!traj_receive(&r,0x3a,data,1,out,&n) && n==30 && !memcmp(data+4,out,30));
    putle(data,UINT32_MAX,4);
    assert(traj_receive(&r,0x35,data,94,out,&n)==2);
    for(unsigned i=3;i<64;i++){
        putle(data,i,4);
        assert(!traj_receive(&r,0x35,data,34,out,&n));
    }
    putle(data,64,4);
    assert(traj_receive(&r,0x35,data,34,out,&n)==4);
    assert(!traj_receive(&r,0x36,data,0,out,&n) && r.ended);
    assert(!traj_receive(&r,0x37,data,0,out,&n) && n==47 && !getle(out+9,4));
    assert(!traj_receive(&r,0x12,data,0,out,&n) && !r.open);
    puts("PASS legacy TRAJ bounded capture, exact readback, retry, gap, overflow and STOP");
}
#if CO_HOME_WIRE
static void test_characterization_limits(void)
{
    Probe p={.state=P_RUN,.phase=P_FEEDBACK,.cycles=1};
    p.wire.characterize=true;
    assert(hw_feedback(&p,0,-1,-1));
    p.cycles++;
    assert(!hw_feedback(&p,0,-1,1)); /* direction reversal is still consecutive */
    assert(p.wire.feedback[0].max_run==2 && p.wire.follow_flags==2);
    p=(Probe){.cycles=1};
    p.wire.characterize=true;
    for(unsigned i=0;i<HW_CHAR_BUDGET;i++){
        assert(hw_feedback(&p,0,1,1));
        p.cycles++;
        assert(hw_feedback(&p,0,0,0));
        p.cycles++;
    }
    assert(!hw_feedback(&p,0,1,1));
    assert(p.wire.feedback[0].positive==11);
    p=(Probe){.cycles=1};p.wire.characterize=true;
    assert(!hw_feedback(&p,0,0,2));
    p=(Probe){.cycles=1};p.wire.characterize=true;
    assert(!hw_feedback(&p,0,5,1));
    assert(p.wire.follow_flags==3);
    p=(Probe){.cycles=1};p.wire.characterize=true;
    p.target[0]=INT32_MIN;
    assert(!hw_feedback(&p,0,INT32_MAX,INT32_MIN));
    assert(p.wire.feedback[0].max_drift==UINT32_MAX);
#if CO_FEEDBACK_WINDOW
    p=(Probe){.cycles=1};p.wire.characterize=2;
    assert(hw_feedback(&p,0,0,1));
    assert(!hw_feedback(&p,1,0,2) && p.wire.follow_flags==2);
    assert(!p.wire.qualification.epochs && p.wire.qualification.mask==1);
    p=(Probe){.cycles=1};p.wire.characterize=2;
    assert(!hw_feedback(&p,0,-5,0) && p.wire.follow_flags==1);
#endif
    puts("PASS T20C isolated raw samples, run/budget/magnitude/drift stops and signed extremes");
}
#endif
int main(void) {
    test_bus(false,false);
#if CO_HOME_WIRE
    test_bus(true,false);
#if CO_FEEDBACK_WINDOW
    test_bus(2,false);
    test_bus(2,true);
    for(unsigned page=0;page<=28;page++){
        uint8_t buf[80];unsigned n=hw_page(&failed_t22,(uint8_t)page,buf);
        assert(n);
        for(unsigned k=0;k<n;k++)printf("%02x",buf[k]);
        puts("");
    }
    puts("PASS T22 rejected raw sample preserves 150 complete epochs and PRE-OP");
#endif
    test_characterization_limits();
#endif
    test_capture();
}
