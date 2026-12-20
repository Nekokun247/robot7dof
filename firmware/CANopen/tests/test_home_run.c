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
    uint32_t delay_until=0;
    bool awaiting_ack=false;
    Frame reply={0};
    unsigned hold_cycles=TEST_MASK==63?67000:50;
    for(unsigned j=0;j<AXES;j++) q[j]=previous_target[j]=p.target[j]=777;
    assert(hr_valid());drive_start(&bench,&p,now);
    for(unsigned k=0;k<900000 && p.state<P_DONE;k++,now++){
        unsigned n=writes;
        if(!(fault==6 && trigger))p.keep=now;
        if(awaiting_ack && now==delay_until){
            drive_sdo(&bench,&p,&reply,now);
            awaiting_ack=false;
        }
        if(bench.run.phase==HR_HOLD && bench.held && p.paired>hold_cycles+10000){
            bench.stop=true;
        }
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
                case 0x6041:r.d[0]=0x4b;v=64;break;
                case 0x6061:r.d[0]=0x4f;v=mode[j];break;
                case 0x60c2:r.d[0]=0x4f;v=sub==1?10:253;break;
                case 0x6064:case 0x607a:v=q[j];break;
                case 0x6098:r.d[0]=0x4f;v=252;break;
                case 0x6099:v=10*a->rpm;break;
                case 0x603f:r.d[0]=0x4b;break;
                case 0x2001:r.d[0]=0x4f;v=sub==6?2:a->system_dir;break;
                case 0x2004:
                    r.d[0]=sub==4?0x4b:sub==5?0x43:0x4f;
                    v=sub==2?3:sub==4?a->rpm:sub==5?50000:sub==3?a->origin_dir:0;
                    if(fault==1 && sub==5 && (TEST_MASK&(1u<<j))){v=0;trigger++;}
                    break;
                default:assert(idx==0x606c);
                }
                putle(r.d+4,v,4);
            }else{
                if(idx==0x6060){
                    mode[j]=r.d[4];
                    if(mode[j]==HM){
                        while(!(TEST_MASK&(1u<<home_order[order])))order++;
                        assert(home_order[order++]==j);
                        if(fault==2){trigger++;continue;}
                    }
                }else if(idx==0x6040 && sent.d[4]==31){
                    assert(mode[j]==HM && !(starts&(1u<<j)));
                    starts|=1u<<j;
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
            if(!(TEST_MASK&(1u<<j)))assert(!cw[j]);
            if(cw[j]==31)assert(mode[j]==HM && j==bench.run.axis && (starts&(1u<<j)));
            if(bench.stage==H_SESSION_HOLD && j!=bench.run.axis)
                assert(cw[j]==((bench.run.homed&(1u<<j))?15:0));
            probe_event(&p,sent.id,6,p.cycles,stamp+110*j,us+220*(j+1),&stats,tx);
        }
        probe_compare(&p,us+2200,true,tx);assert(sent.id==0x80);
        probe_event(&p,0x80,0,p.cycles,stamp+1100,us+2300,&stats,tx);
        for(unsigned j=0;j<6;j++){
            unsigned sw=cw[j]>=15?0x237:cw[j]==7?0x223:cw[j]==6?0x221:0x240;
            if(mode[j]==CSP) q[j]=previous_target[j];
            previous_target[j]=p.target[j];
            if(cw[j]==31){
                started|=1u<<j;
                if(fault==8){trigger++;probe_fault(&p,INTERLOCK,0);}
                if(fault==9){trigger++;sw=0x2237;}
                if(fault==10){trigger++;q[j]+=600*installed_home[j].search_sign;}
                if(fault==3 || (bench.run.age>=6 && fault!=11)){
                    sw=0x1637;q[j]=0;if(fault==3)trigger++;
                }else q[j]+=(fault==4?-1:1)*((!fault && TEST_MASK==63)?2:20)*installed_home[j].search_sign;
                if(fault==11){q[j]=bench.run.start;trigger++;}
                if(fault==4 || fault==6)trigger++;
                if(fault==5){trigger++;continue;}
            }
            if(bench.run.phase==HR_OFFSET && j==bench.run.axis && fault==7){q[j]+=100;trigger++;}
            Frame a={.id=0x181+j,.len=3,.d={sw,sw>>8,mode[j]}},b={.id=0x281+j,.len=8};
            putle(b.d,q[j],4);
            probe_rx(&p,&a,stamp+1300+j*200);probe_rx(&p,&b,stamp+1390+j*200);
        }
    }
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
}
int main(void){
    for(unsigned i=0;i<=11;i++)scenario(i);
    printf("PASS HOME mask %u actual profile, delayed SDO ACK, sequential enable, raw rebase, ordered HM, CSP offset/HOLD, disable, timeout mismatch, ACK loss, stale done, direction, missing TPDO, lease, tracking, stop, HM error, step, search timeout\n",TEST_MASK);
}
