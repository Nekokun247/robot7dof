#include "group_drive.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static Frame sent;
static unsigned writes;
static bool tx(const Frame *f,bool event,uint8_t marker)
{
    (void)marker;
    assert(event==((f->id>=0x301 && f->id<=0x306) || f->id==0x80));
    sent=*f;
    writes++;
    return true;
}
bool port_send(const Frame *f,unsigned n) { (void)f;(void)n;assert(0);return false; }
static void heartbeat(Probe *p,uint8_t state)
{
    for(unsigned j=0;j<6;j++) {
        Frame f={.id=0x701+j,.len=1,.d={state}};
        probe_rx(p,&f,0);
    }
}
static void scenario(unsigned fault)
{
    Probe p={0};
    SyncStats stats={0};
    memset(&bench,0,sizeof bench);
    uint32_t now=UINT32_MAX-1000;
    drive_start(&bench,&p,now);
    unsigned disable=0;
    bool injected=false;
    int32_t minimum=0;
    for (unsigned k=0;k<30000 && p.state<P_DONE;k++,now++) {
        unsigned n=writes;
        if (!(fault==2 && injected)) p.keep=now;
        uint32_t us=now*1000u;
        probe_tick(&p,now,us,true,true,tx);
        if (p.state==P_OPERATIONAL) heartbeat(&p,5);
        if (p.state==P_PREOP) heartbeat(&p,127);
        if (writes==n) continue;
        if (sent.id>=0x601 && sent.id<=0x606) {
            Frame r=sent;
            r.id-=0x80;
            unsigned idx=getle(r.d+1,2);
            if (sent.d[0]!=0x40) {
                if (idx==0x6040) {assert(!getle(r.d+4,4));disable++;}
                else assert(idx==0x6060||idx==0x60c2||idx==0x607a);
                r.d[0]=0x60;
            } else {
                r.d[0]=idx==0x6041?0x4b:idx==0x6061||idx==0x60c2?0x4f:0x43;
                r.d[4]=idx==0x6041?0x40:idx==0x6061?8:idx==0x60c2?(r.d[3]==1?10:253):0;
                if (fault==3 && idx==0x6061 && !p.error) {r.d[4]=1;injected=true;}
                if (fault==3 && p.error && r.id==0x582) continue;
            }
            drive_sdo(&bench,&p,&r,now);
            continue;
        }
        if (!sent.id) continue;
        uint16_t stamp=(uint16_t)(us/2);
        for(unsigned j=0;j<6;j++) {
            assert(sent.id==0x301+j && getle(sent.d+4,2)==p.control);
            assert((int32_t)getle(sent.d,4)==p.target[j]);
            if (p.target[j]<minimum) minimum=p.target[j];
            probe_event(&p,sent.id,6,p.cycles,stamp+110*j,us+220*(j+1),&stats,tx);
        }
        probe_compare(&p,us+2200,true,tx);
        assert(sent.id==0x80);
        probe_event(&p,0x80,0,p.cycles,stamp+1100,us+2300,&stats,tx);
        for(unsigned j=0;j<6;j++) {
            uint8_t sw=p.control==15?0x27:p.control==7?0x23:p.control==6?0x21:0x40;
            if ((fault==7 || fault==8) && bench.stage==H_ENABLE) {
                if (j==5 && bench.age<2) sw=0x23;
                if (fault==7 && j==1 && bench.age==1) {sw=0x23;injected=true;}
            }
            Frame a={.id=0x181+j,.len=3,.d={sw,2,8}}, b={.id=0x281+j,.len=8};
            putle(b.d,p.target[j],4);
            if (p.control==15 && j==4 && !injected && fault && fault<=5) {
                if (fault==1) {injected=true;continue;}
                if (fault==2) injected=true;
                if (fault==4) {injected=true;putle(b.d,100,4);}
                if (fault==5) {injected=true;probe_fault(&p,INTERLOCK,0);}
            }
            probe_rx(&p,&a,stamp+1300+j*200);
            probe_rx(&p,&b,stamp+1390+j*200);
        }
        if (fault==6 && bench.moved==300) bench.stop=true;
    }
    assert(p.restored);
    uint8_t report[96];
    assert(drive_report(&bench,&p,report)==86);
    assert(report[0]==CO_GROUP_BENCH && report[4]==bench.disabled);
    assert(getle(report+8,2)==bench.held && getle(report+10,2)==bench.moved);
    if ((fault && fault<=5) || fault==7) {
        assert(injected && p.state==P_FAIL && p.error && disable==6);
        assert(bench.disabled==(fault==3?61:63));
    } else {
        assert(p.state==P_DONE && bench.finished && bench.disabled==63 && !p.error);
        unsigned overhead=p.cycles-bench.held-bench.moved;
        assert(overhead==(fault==6?187u:fault==8?68u:66u));
        assert(p.cycles==p.paired && p.rpdo==6*p.cycles && stats.events==p.cycles);
        if (CO_GROUP_BENCH==1) assert(!minimum && bench.held==300);
        else if (fault==6) assert(bench.stop && bench.moved==300 && minimum<0 && minimum>-256);
        else assert(bench.held==500 && bench.moved==1324 && minimum==-256 && !p.target[0]);
    }
}
int main(void)
{
    for(unsigned i=0;i<=5;i++) scenario(i);
    scenario(7);scenario(8);
    if (CO_GROUP_BENCH==2) scenario(6);
    printf("PASS T11 mode %d: SDO, paired states, watchdog, missing feedback, recovery, shutdown\n",CO_GROUP_BENCH);
}
