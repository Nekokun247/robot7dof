#include "group_drive.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static Frame sent;
static unsigned writes;
static bool tx(const Frame *f,bool e,uint8_t m){(void)e;(void)m;sent=*f;writes++;return true;}
static void scenario(unsigned fault)
{
    Probe p={0};SyncStats stats={0};bench=(GroupDrive){0};
    uint32_t now=UINT32_MAX-800;
    int32_t q[AXES], previous_target[AXES];uint8_t mode[AXES]={0};
    unsigned started=0, order=0, trigger=0, starts=0;
    (void)trigger;
    uint32_t delay_until=0;
    bool awaiting_ack=false;
    Frame reply={0};
#if CO_LOCAL_HOME
    unsigned pp_started=0;
    unsigned profile_written[3]={0}, profile_read[3]={0};
    /* Raw values independently derived from legacy offset settings and the
     * ZDT 10 RPM / 20 RPM/s configuration trace. */
    const uint32_t expected_v[]={500,500,500,300,150,150};
    const uint32_t expected_a[]={500,500,750,600,450,450};
    HomeSwitch sw;
    hr_switch_init(&sw,true,now);
    bool cancel_started=false, restarted=false;
    uint32_t release_at=0, completion_at=0;
#else
    unsigned hold_cycles=TEST_MASK==63?67000:50;
#endif
    for(unsigned j=0;j<AXES;j++) q[j]=previous_target[j]=p.target[j]=777;
#if CO_LOCAL_HOME
    /* T27 report: cold-start positions before the failed enable. Encoder
     * motion below is synthetic, not reconstructed from the snapshot. */
    const int32_t t27_positions[]={0,3,-2,81,0,0};
    for(unsigned j=0;j<AXES;j++)q[j]=previous_target[j]=t27_positions[j];
#endif
    assert(hr_valid());drive_start(&bench,&p,now);
    for(unsigned k=0;k<900000 && p.state<P_DONE;k++,now++){
        unsigned n=writes;
#if CO_LOCAL_HOME
        bool on=k<5000 || k>=5700;
        if(k<5700) assert(starts==0);
        if(((fault==1 && bench.run.phase==HR_SEARCH) ||
            (fault==14 && bench.run.phase==HR_OFFSET)) && !restarted &&
           bench.run.age>=20 && !cancel_started){
            cancel_started=true;
            release_at=k;
        }
        if(cancel_started && !restarted){
            on=false;
            if(k>release_at+700 && bench.run.phase==HR_IDLE){
                assert(!bench.run.homed && !bench.run.park_request && bench.run.enabled==63);
                restarted=true;
                order=0;
                starts=started=pp_started=0;
                on=true;
            }
        }
        if(fault>=2 && bench.run.home_error && bench.run.phase==HR_IDLE){
            assert(p.state==P_RUN && !p.error && bench.run.enabled==63 && !bench.run.homed);
            assert(bench.run.stop_inhibit && !bench.run.start_request);
            assert(bench.run.home_error==(fault==2?DRIVE:fault==3?LIMIT:fault==12?TIMEOUT:INTERLOCK));
            if(fault==12)assert(bench.run.fault_phase==HR_PP_ACK);
            else if(fault==15){
                assert(bench.run.config_bad==63 && !starts);
                for(unsigned i=0;i<3;i++)assert(!profile_written[i] && !profile_read[i]);
            }
            else if(fault==4 || fault==13)assert(bench.run.config_bad==8 && !starts);
            else assert(bench.run.fault_axis==4 && bench.run.fault_phase==HR_SEARCH);
            if(!completion_at)completion_at=k;
            if(k>completion_at+800)return; /* still held without automatic retry */
        }
        if(bench.run.phase==HR_HOLD){
            if(!completion_at) completion_at=k;
            on=false;
        }
        hr_switch_tick(&sw,&bench.run,on,now);
        if(completion_at && k>completion_at+800){
            assert(p.state==P_RUN && p.error==0 && bench.run.servo_request && pp_started==63);
            for(unsigned i=0;i<3;i++)
                assert(profile_written[i]==ALL_AXES && profile_read[i]==ALL_AXES);
            assert(bench.run.homed==63 && bench.run.enabled==63 && starts==63);
            assert(!fault || restarted);
            const int32_t expected[]={-21333,46933,39822,-33920,12693,-12480};
            for(unsigned j=0;j<6;j++) assert(bench.run.zero[j]==expected[j]);
            return;
        }
#else
        if(!(fault==6 && trigger))p.keep=now;
#endif
        if(awaiting_ack && now==delay_until){
            drive_sdo(&bench,&p,&reply,now);
            awaiting_ack=false;
        }
#if !CO_LOCAL_HOME
        if(bench.run.phase==HR_HOLD && bench.held && p.paired>hold_cycles+10000){
            bench.stop=true;
        }
#endif
        uint32_t us=now*1000u;
        probe_tick(&p,now,us,true,true,tx);
        if(p.state==P_OPERATIONAL || p.state==P_PREOP)
            for(unsigned j=0;j<6;j++){
                Frame f={.id=0x701+j,.len=1,.d={p.state==P_PREOP?127:5}};
                probe_rx(&p,&f,0);
            }
        if(writes==n || !sent.id)continue;
        if(sent.id>=0x601){
            unsigned j=sent.id-0x601,idx=getle(sent.d+1,2),sub=sent.d[3];
            Frame r=sent;r.id-=128;
            const RunAxis *a=&installed_home[j];
            if(r.d[0]==0x40){
                unsigned v=0;r.d[0]=0x43;
                switch(idx){
#if CO_LOCAL_HOME
                case 0x6081:v=expected_v[j];
                    assert(profile_written[0]&(1u<<j));
                    profile_read[0]|=1u<<j;
                    if(fault==13 && j==3)v++;
                    break;
                case 0x6083:case 0x6084:v=expected_a[j];
                    assert(profile_written[idx==0x6083?1:2]&(1u<<j));
                    profile_read[idx==0x6083?1:2]|=1u<<j;
                    break;
#endif
                case 0x6041:r.d[0]=0x4b;v=64;break;
                case 0x6061:r.d[0]=0x4f;v=mode[j];break;
                case 0x60c2:r.d[0]=0x4f;v=sub==1?10:253;break;
                case 0x6064:case 0x607a:v=q[j];break;
                case 0x6098:r.d[0]=0x4f;v=(CO_LOCAL_HOME && fault==4 && j==3)?251:252;break;
                case 0x6099:v=10*a->rpm;break;
                case 0x603f:r.d[0]=0x4b;break;
                case 0x2001:r.d[0]=0x4f;v=sub==6?2:a->system_dir;break;
                case 0x2004:
                    r.d[0]=sub==4?0x4b:sub==5?0x43:0x4f;
                    v=sub==2?3:sub==4?a->rpm:sub==5?50000:sub==3?a->origin_dir:0;
                    if(!CO_LOCAL_HOME && fault==1 && sub==5 && (TEST_MASK&(1u<<j))){v=0;trigger++;}
                    break;
                default:assert(idx==0x606c);
                    if(CO_LOCAL_HOME && j==3)v=2;
                }
                putle(r.d+4,v,4);
            }else{
                if(idx==0x6060){
                    mode[j]=r.d[4];
                    if(mode[j]==HM){
                        while(!(TEST_MASK&(1u<<home_order[order])))order++;
                        assert(home_order[order++]==j);
                        if(!CO_LOCAL_HOME && fault==2){trigger++;continue;}
                    }
                }else if(idx==0x6040 && sent.d[4]==31){
                    assert(mode[j]==HM && !(starts&(1u<<j)));
                    starts|=1u<<j;
#if CO_LOCAL_HOME
                }else if(idx==0x6081 || idx==0x6083 || idx==0x6084){
                    assert(CO_PP_V_PER_RPM && CO_PP_A_PER_RPM_S);
                    assert(sent.d[0]==0x23 && !sub);
                    assert(getle(sent.d+4,4)==(idx==0x6081?expected_v[j]:expected_a[j]));
                    profile_written[idx==0x6081?0:idx==0x6083?1:2]|=1u<<j;
#endif
                }else assert(idx==0x607a||idx==0x60c2||idx==0x6040);
                r.d[0]=0x60;putle(r.d+4,0,4);
                if(bench.configured && (idx==0x6060 || sent.d[4]==31)){
                    assert(!awaiting_ack);
                    awaiting_ack=true;delay_until=now+25;reply=r;
                    continue;
                }
            }
            drive_sdo(&bench,&p,&r,now);continue;
        }
        uint16_t stamp=us/2;
        unsigned cw[6];
        for(unsigned j=0;j<6;j++){
            assert(sent.id==0x301+j);
            cw[j]=getle(sent.d+4,2);
#if CO_LOCAL_HOME
            if(bench.stage==H_ENABLE && bench.age==0)
                assert((int32_t)getle(sent.d,4)==q[j]);
#endif
            if(!(TEST_MASK&(1u<<j)))assert(!cw[j]);
            if(cw[j]==31)assert(mode[j]==HM && j==bench.run.axis && (starts&(1u<<j)));
#if CO_LOCAL_HOME
            if(bench.stage==H_SESSION_HOLD) assert(cw[j]==15 || cw[j]==31 ||
                (mode[j]==PP && (cw[j]==47 || cw[j]==63)) || (bench.run.phase==HR_CANCEL && cw[j]==271));
#else
            if(bench.stage==H_SESSION_HOLD && j!=bench.run.axis)
                assert(cw[j]==((bench.run.homed&(1u<<j))?15:0));
#endif
            probe_event(&p,sent.id,6,p.cycles,stamp+110*j,us+220*(j+1),&stats,tx);
        }
        probe_compare(&p,us+2200,true,tx);assert(sent.id==0x80);
        probe_event(&p,0x80,0,p.cycles,stamp+1100,us+2300,&stats,tx);
        for(unsigned j=0;j<6;j++){
            unsigned sw=cw[j]>=15?0x237:cw[j]==7?0x223:cw[j]==6?0x221:0x240;
#if CO_LOCAL_HOME
            if(mode[j]==PP){
                if(cw[j]==63 && fault!=12){
                    assert(!(pp_started&(1u<<j)));
                    pp_started|=1u<<j;
                    sw|=0x1000;
                }
                if((pp_started&(1u<<j)) && cw[j]!=271){
                    int d=p.target[j]-q[j];
                    q[j]+=d>300?300:d< -300?-300:d;
                    if(q[j]==p.target[j])sw|=0x400;
                }
            }
#endif
            if(mode[j]==CSP){
#if CO_LOCAL_HOME
                if(cw[j]<15) {
                    /* An unpowered drive does not track any target. Add
                     * an independent 6-count per-epoch encoder variation
                     * (beyond the old 4-count standstill condition). */
                    q[j]+=p.cycles%2?6:-6;
                } else
#endif
                    q[j]=previous_target[j];
            }
            previous_target[j]=p.target[j];
            if(cw[j]==31){
                started|=1u<<j;
                if(fault==8){trigger++;probe_fault(&p,INTERLOCK,0);}
                if(fault==9){trigger++;sw=0x2237;}
                if(fault==10){trigger++;q[j]+=600*installed_home[j].search_sign;}
                if((!CO_LOCAL_HOME && fault==3) ||
                   (bench.run.age>=6 && fault!=11
#if CO_LOCAL_HOME
                    && (fault!=1 || restarted)
#endif
                   )){
                    sw=0x1637;q[j]=0;if(fault==3)trigger++;
                }else q[j]+=(fault==4?-1:1)*((CO_LOCAL_HOME || (!fault && TEST_MASK==63))?2:20)*installed_home[j].search_sign;
#if CO_LOCAL_HOME
                if(j==3 && bench.run.age<6){
                    /* Reproduce the real J4 starting count and stress
                     * the previously unverified direction/step gate. */
                    q[j]-=700;
                    if(bench.run.age==2)sw=0x1237;
                    if(fault==2)sw=0x2237;
                    if(fault==3)q[j]=bench.run.start+(int32_t)installed_home[j].travel+1;
                }
#endif
                if(fault==11){q[j]=bench.run.start;trigger++;}
                if(fault==4 || fault==6)trigger++;
                if(fault==5){trigger++;continue;}
            }
            if(bench.run.phase==HR_OFFSET && j==bench.run.axis && fault==7){q[j]+=100;trigger++;}
            Frame a={.id=0x181+j,.len=3,.d={sw,sw>>8,mode[j]}},b={.id=0x281+j,.len=8};
            putle(b.d,q[j],4);
            if(CO_LOCAL_HOME && j==3)putle(b.d+4,2,4);
            probe_rx(&p,&a,stamp+1300+j*200);probe_rx(&p,&b,stamp+1390+j*200);
        }
    }
#if CO_LOCAL_HOME
    fprintf(stderr,"local failure %u error %u id %x phase %u age %u stage %u, resumed %u\n",
            fault,p.error,p.fault_id,bench.run.phase,bench.run.age,bench.stage,restarted);
    assert(0);
#else
    if(!fault && p.error)fprintf(stderr,"failure %d id %x phase %d age %d stage %d\n",p.error,p.fault_id,bench.run.phase,bench.run.age,bench.stage);
    assert(p.restored && bench.disabled==63);
    if(fault && (!trigger || p.state!=P_FAIL || !p.error || bench.finished)) fprintf(stderr,"fault case %u trigger %u state %u error %u phase %u age %u\n",fault,trigger,p.state,p.error,bench.run.phase,bench.run.age);
    if(fault){
        assert(trigger && p.state==P_FAIL && p.error && !bench.finished);
        if(fault==11){
            assert(p.error==TIMEOUT && bench.run.age*PERIOD_MS==home_legacy[bench.run.axis].host_timeout_ms);
        }
        return;
    }
    assert(started==TEST_MASK && p.state==P_DONE && bench.finished && bench.run.homed==TEST_MASK);
    assert(bench.held && p.rpdo==6*p.paired && starts==TEST_MASK);
    if(TEST_MASK==63)assert(p.cycles>65535 && p.pairs[0]==65535 && bench.held==65535);
    const int32_t expected[]={-21333,46933,39822,-33920,12693,12480};
    for(unsigned j=0;j<6;j++)assert(bench.run.zero[j]==((TEST_MASK&(1u<<j))?expected[j]:0));
    uint8_t b[96];assert(drive_report(&bench,&p,b)==35 && b[34]==1);
#endif
}
#if CO_LOCAL_HOME
static void local_hm_evidence(void)
{
    HomeRun h={.phase=HR_ARM,.axis=3,.enabled=63};
    Probe p={.state=P_RUN,.cycles=1};
    for(unsigned j=0;j<AXES;j++){p.sw[j]=0x1237;h.mode[j]=CSP;}
    h.mode[3]=HM;h.timeout_ms[3]=1000;
    p.actual[3]=p.target[3]=16906;p.sw[3]=0x1637;
    assert(hr_step(&h,&p,0) && h.phase==HR_SEARCH && !h.running);
    h.start_sent=true;h.start_cycle=1;h.pending=h.requested=31;p.cycles=2;
    assert(hr_step(&h,&p,10) && h.phase==HR_SEARCH);
    Frame ack={.id=0x584,.len=8,.d={0x60,0x40,0x60}};
    hr_ack(&h,&p,&ack);
    assert(hr_step(&h,&p,20) && h.phase==HR_SEARCH && !h.running);
    p.sw[3]=0x1237;
    assert(hr_step(&h,&p,30) && h.phase==HR_SEARCH && !h.running);
    p.sw[3]=0x237;
    assert(hr_step(&h,&p,40) && h.running);
    p.sw[3]=0x1637;p.actual[3]=0;
    assert(hr_step(&h,&p,50) && h.phase==HR_SETTLE && !h.homed);

    /* Already on the sensor: initial attained clear, new ACK and fresh
     * attained may complete without seeing a large movement. */
    h=(HomeRun){.phase=HR_ARM,.axis=3,.enabled=63};
    p=(Probe){.state=P_RUN,.cycles=1};
    for(unsigned j=0;j<AXES;j++){p.sw[j]=0x1237;h.mode[j]=CSP;}
    h.mode[3]=HM;h.timeout_ms[3]=1000;p.sw[3]=0x237;
    assert(hr_step(&h,&p,0) && h.running);
    h.start_sent=true;h.start_cycle=1;h.pending=h.requested=31;
    p.cycles=2;p.sw[3]=0x1637;
    assert(hr_step(&h,&p,10) && h.phase==HR_SEARCH); /* no ACK yet */
    hr_ack(&h,&p,&ack);
    assert(hr_step(&h,&p,20) && h.phase==HR_SETTLE && !h.homed);

    /* A stale completed status never starts the offset; timing out is
     * an application failure, so active CSP axes remain enabled. */
    h.phase=HR_SEARCH;h.running=false;h.age=99;h.timeout_ms[3]=1000;
    assert(hr_step(&h,&p,1000) && h.phase==HR_CANCEL && h.home_error==TIMEOUT);
    assert(!p.error && h.enabled==63 && h.stop_inhibit);
    puts("PASS HM ACK, stale attained, partial flags, immediate sensor completion, timeout with control retained");
}
static void boot_window(void)
{
    Probe p={.cycles=1};
    GroupDrive g={.stage=H_STATUS_R,.configured=true};
    const int32_t initial[]={0,3,-2,81,0,0};
    for(unsigned j=0;j<AXES;j++){
        p.sw[j]=0x240;g.run.mode[j]=CSP;p.actual[j]=initial[j];
        p.target[j]=initial[j]-150;
    }
    p.velocity[3]=2; /* 606C raw is not a calibrated velocity guard. */
    assert(!drive_step(&g,&p,0) && g.stage==H_SHUT && p.control==6);
    assert(!memcmp(p.actual,p.target,sizeof p.target));
    /* Delay one status acknowledgement. Continue seeding measured
     * position while disabled, including noise beyond 4 counts. */
    for(unsigned j=0;j<AXES;j++)p.sw[j]=0x221;
    p.sw[3]=0x240;p.actual[3]+=12;
    assert(!drive_step(&g,&p,10) && g.stage==H_SHUT && p.control==6);
    assert(!memcmp(p.actual,p.target,sizeof p.target));
    p.sw[3]=0x221;p.actual[3]-=9;
    assert(!drive_step(&g,&p,20) && g.stage==H_SWITCH && p.control==7);
    assert(!memcmp(p.actual,p.target,sizeof p.target));
    for(unsigned j=0;j<AXES;j++)p.sw[j]=0x223;
    p.actual[3]+=1000; /* Boot must not wait on position precision. */
    assert(!drive_step(&g,&p,30) && g.stage==H_ENABLE && p.control==15);
    int32_t frozen[AXES];memcpy(frozen,p.target,sizeof frozen);
    assert(!memcmp(p.actual,frozen,sizeof frozen));
    /* Some axes enable earlier than others. Once 0xF was sent no target
     * may follow feedback even for the last axis awaiting acknowledgement. */
    for(unsigned j=0;j<AXES;j++)p.sw[j]=0x1237;
    p.sw[3]=0x223;p.actual[3]+=1000;
    assert(!drive_step(&g,&p,50) && g.stage==H_ENABLE && !g.run.enabled);
    assert(!memcmp(p.target,frozen,sizeof frozen));
    p.sw[3]=0x1237;
    assert(!drive_step(&g,&p,60) && g.run.enabled==ALL_AXES && g.stage==H_SESSION_HOLD);
    assert(!memcmp(p.target,frozen,sizeof frozen));
    assert(!drive_step(&g,&p,70) && !p.error && g.run.enabled==ALL_AXES);
    assert(!memcmp(p.target,frozen,sizeof frozen));
    /* Boot does not disarm on position error. Operational feedback and
     * state guards remain: a homed HOLD outside the gross bound faults. */
    g.run.phase=HR_HOLD;g.run.homed=ALL_AXES;
    p.actual[3]=frozen[3]+hr_follow_guard(3)+1;
    assert(drive_step(&g,&p,80) && p.error==FOLLOW && p.fault_id==0x284);

    /* Missing state transition and invalid mode/status still fail closed. */
    p=(Probe){.cycles=1};
    g=(GroupDrive){.stage=H_SHUT,.configured=true};
    for(unsigned j=0;j<AXES;j++){p.sw[j]=0x221;g.run.mode[j]=CSP;}
    p.sw[4]=0x240;
    for(unsigned i=0;i<10;i++)assert(drive_step(&g,&p,i*10)==(i==9));
    assert(p.error==TIMEOUT && p.fault_id==0x185 && !g.run.enabled);
    p=(Probe){.cycles=1};
    g=(GroupDrive){.stage=H_STATUS_R,.configured=true};
    for(unsigned j=0;j<AXES;j++){p.sw[j]=0x240;g.run.mode[j]=CSP;}
    g.run.mode[1]=HM;
    assert(drive_step(&g,&p,0) && p.error==FOLLOW && p.fault_id==0x282);
    g.run.mode[1]=CSP;p.error=0;p.sw[2]=0x8;
    assert(drive_step(&g,&p,0) && p.error==DRIVE && p.fault_id==0x183);

    /* An incomplete TPDO epoch cannot even advance to Shutdown. The
     * transport must keep the enable gate outside the drive state machine. */
    p=(Probe){.state=P_RUN,.cycles=1,.phase=P_FEEDBACK,.rx1=ALL_AXES,.rx2=ALL_AXES^8u};
    bench=(GroupDrive){.stage=H_STATUS_R,.configured=true};
    for(unsigned j=0;j<AXES;j++){
        p.sw[j]=0x240;bench.run.mode[j]=CSP;
    }
    const unsigned before=writes;
    probe_tick(&p,0,0,true,true,tx);
    assert(p.error==FEEDBACK && bench.stage==H_STATUS_R && !p.control && writes==before);

    puts("PASS boot: immediate enable with fresh seed, large disabled movement, frozen target, delayed ACK, missing TPDO and retained state guards");

}

static void local_arrival(void)
{
    const uint32_t expected[]={711,711,711,426,213,213};
    for(unsigned j=0;j<AXES;j++){
        assert(hr_position_tolerance(j)==expected[j]);
        HomeRun h={.phase=HR_ZERO,.axis=j,.enabled=ALL_AXES,.order=AXES};
        Probe p={.state=P_RUN};
        for(unsigned i=0;i<AXES;i++){p.sw[i]=0x1237;h.mode[i]=CSP;}
        h.mode[j]=PP;h.anchor=0;h.goal=p.target[j]=-10000;
        p.sw[j]=0x637;
        const int t=(int)expected[j];
        /* Valid target reached but synthetic jitter across >4 counts.
         * At the last dwell sample let the reached bit drop, and require
         * a new five-sample qualification inside the 0.1 degree band. */
        for(unsigned k=1;k<200;k++){
            p.actual[j]=h.goal+(k%2?20:-20);
            assert(hr_step(&h,&p,k*10) && h.phase==HR_ZERO);
        }
        p.sw[j]=0x237;
        assert(hr_step(&h,&p,2000) && h.phase==HR_ZERO && !h.stable);
        p.sw[j]=0x637;p.actual[j]=h.goal+t+1;
        assert(hr_step(&h,&p,2010) && h.phase==HR_ZERO && !h.stable);
        for(unsigned k=0;k<5;k++){
            p.actual[j]=h.goal+(k%2?20:-1);
            assert(hr_step(&h,&p,2020+k*10));
            assert(h.phase==(k==4?HR_MODE_CSP:HR_ZERO));
        }
        const int32_t anchor=p.target[j];
        assert(anchor==h.goal-1 && h.anchor==anchor && h.requested==CSP && !h.homed);
        h.mode[j]=CSP;
        assert(hr_step(&h,&p,2070) && h.phase==HR_MODE_CSP); /* ACK pending */
        h.requested=0;
        assert(hr_step(&h,&p,2080) && h.phase==HR_SEED);
        for(unsigned k=0;k<5;k++){
            p.actual[j]=anchor+(k%2?20:-20);
            assert(hr_step(&h,&p,2090+k*10));
            assert(p.target[j]==anchor);
            assert(h.homed==(k==4?1u<<j:0));
        }
        assert(h.phase==HR_HOLD && h.zero[j]==anchor && !p.error);

        /* Outside the tolerance cannot silently complete or claim HOME,
         * even if the target-reached bit is set. */
        h=(HomeRun){.phase=HR_ZERO,.axis=j,.enabled=ALL_AXES,.age=499,.goal=-10000};
        p=(Probe){.state=P_RUN};
        for(unsigned i=0;i<AXES;i++){p.sw[i]=0x1237;h.mode[i]=CSP;}
        h.mode[j]=PP;p.sw[j]=0x637;p.target[j]=h.goal;p.actual[j]=h.goal+t+1;
        assert(hr_step(&h,&p,5000) && h.phase==HR_CANCEL && h.home_error==SETTLING_ERROR);
        assert(!h.homed && !p.error && h.enabled==ALL_AXES);
    }
    assert(!hr_position_tolerance(AXES));
    puts("PASS all six 0.1 deg joint tolerances, noisy PP settling, fresh reached confirmation, frozen CSP zero, out-of-band timeout");
}

#endif
int main(void){
#if CO_LOCAL_HOME
    boot_window();
    local_hm_evidence();
    local_arrival();
    for(unsigned delay=0;delay<=500;delay+=250){
        Probe p={.state=P_RUN,.phase=P_SYNC,.first=5000,.last=5550};
        SyncStats stats={.valid=true,.previous_stamp=1100};
        probe_event(&p,0x80,0,0,6100+delay/2,12200+delay,&stats,tx);
        assert(p.error==(delay==500?LATE:OK));
    }
#if !CO_PP_V_PER_RPM || !CO_PP_A_PER_RPM_S
    scenario(15);
    puts("PASS uncalibrated profile inhibits HOME while maintaining boot HOLD");
#else
    scenario(0);
    scenario(1);
    scenario(2);
    scenario(3);
    scenario(4);
    scenario(12);
    scenario(13);
    scenario(14);
    puts("PASS X42S PP units 10/1, all six profile writes and readbacks, arm/ack/release, missed ACK and CSP handoff");
#endif
    puts("PASS local HM partial status, opposite raw direction, coarse step, homing error and gross travel cancellation, invalid HM profile boots HOLD");
    puts("PASS local HOME boot-held START suppression, full torque mask, debounce, release during HM, repeat and park without CAN disable");
#else
    for(unsigned i=0;i<=11;i++)scenario(i);
    printf("PASS HOME mask %u actual profile, delayed SDO ACK, sequential enable, raw rebase, ordered HM, CSP offset/HOLD, disable, timeout mismatch, ACK loss, stale done, direction, missing TPDO, lease, tracking, stop, HM error, step, search timeout\n",TEST_MASK);
#endif
}
