#include "home_transport.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static HomeTransport t;
static HtBatch b;
static HcInput in;
static HcConfig cfg;
static HtProfile profile[AXES];
static uint8_t mode[AXES];
static int32_t pos[AXES];
static unsigned changes, starts, offsets, reads;
enum Injection { GOOD, STALE, DUP, LATE_FRAME, MISSING, BAD_DLC, BAD_SESSION,
    ABORT_SDO, BAD_INDEX, BAD_NODE, BAD_WIDTH, NO_SDO, WRONG_VALUE, BAD_MODE,
    WRONG_PROFILE, WRONG_TARGET, WRONG_CW, REPEAT_SDO, NO_LEASE };

static void init(void)
{
    t=(HomeTransport){0};
    cfg=(HcConfig){0};
    in=(HcInput){.session=18,.verified=63,.held=63,.guard=true};
    in.drive.healthy=in.drive.permit=in.drive.lease=true;
    in.drive.feedback.paired=63;
    in.drive.feedback.epoch=UINT32_MAX-201;
    cfg.home.mapping=cfg.home.method=cfg.home.limit=cfg.home.stop=63;
    cfg.home.corridor=cfg.home.timeout=63;
    changes=starts=offsets=reads=0;
    for(unsigned j=0;j<6;j++){
        profile[j]=(HtProfile){100+j,200+j,300+j,home_legacy[j].offset_rpm,home_legacy[j].offset_acc_rpm_s};
        cfg.home.axis[j]=(HomeAxisConfig){51200,j==5?-1:1,-4,25000,-100000,100000,4};
        cfg.search_lo[j]=-1000;cfg.search_hi[j]=1000;
        cfg.home_step[j]=500;
        cfg.step[j]=cfg.feedback_step[j]=10;
        cfg.accel[j]=1;cfg.follow[j]=4;
        in.period[j]=10;in.exponent[j]=-3;in.method[j]=-4;in.timeout_ms[j]=25000;
        mode[j]=in.drive.feedback.mode[j]=CSP;in.drive.feedback.sw[j]=0x27;
        in.target[j]=pos[j]=in.drive.feedback.actual[j]=(int32_t)j-3;
    }
    assert(ht_open(&t,&cfg,&in,profile));
}

static bool cycle(enum Injection inject)
{
    assert(ht_begin(&t,&in,&b));
    assert(b.epoch==++in.drive.feedback.epoch && b.session==18);
    assert(ht_sync(&t,b.session,b.epoch,63,10000,600));
    unsigned j=t.controller.home.axis;
    unsigned phase=t.controller.request.phase;
    uint16_t age=100;
    for(unsigned i=0;i<AXES;i++){
        Frame *q=&b.rpdo[i];
        assert(q->id==0x301+i && q->len==6);
        int32_t target=(int32_t)getle(q->d,4);
        uint16_t cw=getle(q->d+4,2),sw=0x27;
        if(i!=j || t.controller.state==HC_ADOPT){
            assert(target==in.target[i] && cw==15 && mode[i]==CSP);
        }
        if(cw&16){
            assert(i==j);
            if(mode[i]==HM){
                assert(phase==HC_HM_START && cw==31);
                if(t.controller.running){
                    sw|=0x1400;
                    in.limit_seen=1u<<i;
                    in.limit_generation=t.controller.request.generation;
                    pos[i]=100;
                } else starts++;
            } else {
                assert(mode[i]==PP && phase==HC_PP_START && cw==63);
                offsets++;sw|=0x1000;
            }
        }
        int32_t velocity=0;
        if(i==j && phase==HC_PP_RELEASE){
            assert(mode[i]==PP && cw==47);
            int32_t d=target-pos[i];
            if(d>200 || d< -200){velocity=d>0?1:-1;pos[i]+=velocity*200;}
            else {pos[i]=target;sw|=0x400;}
        }
        in.target[i]=target;
        Frame a={.id=0x181+i,.len=3,.d={0,0,mode[i]}};
        Frame v={.id=0x281+i,.len=8};
        putle(a.d,sw,2);putle(v.d,(uint32_t)pos[i],4);putle(v.d+4,(uint32_t)velocity,4);
        if(inject==BAD_DLC) v.len=7;
        if(inject==LATE_FRAME) age=7800;
        if(!ht_rx(&t,b.session+(inject==BAD_SESSION),b.epoch-(inject==STALE),age,&a)) return false;
        if(inject==DUP) return ht_rx(&t,b.session,b.epoch,age+1,&a);
        if(!(inject==MISSING && i==5) && !ht_rx(&t,b.session,b.epoch,age+100,&v)) return false;
        age+=300;
    }
    if(b.sdo.len && inject!=NO_SDO){
        Frame q=b.sdo;
        assert(q.id==0x601+j && q.len==8 && !q.d[3]);
        Frame reply=q;reply.id-=0x80;
        uint16_t index=getle(q.d+1,2);
        if(q.d[0]==0x2f){
            assert(index==0x6060 && !(getle(b.rpdo[j].d+4,2)&16));
            assert((mode[j]==CSP && q.d[4]==HM) || (mode[j]==HM && q.d[4]==PP) ||
                   (mode[j]==PP && q.d[4]==CSP));
            if(inject!=BAD_MODE) mode[j]=q.d[4];
            changes++;reply.d[0]=0x60;putle(reply.d+4,0,4);
        } else {
            assert(q.d[0]==0x40 && !getle(q.d+4,4));
            reads++;
            unsigned width=4;uint32_t val=0;
            switch(index){
            case 0x6098:width=1;val=252;break;
            case 0x6061:width=1;val=mode[j];break;
            case 0x6040:width=2;val=getle(b.rpdo[j].d+4,2)+(inject==WRONG_CW);break;
            case 0x607a:val=(uint32_t)in.target[j]+(inject==WRONG_TARGET);break;
            case 0x6081:val=profile[j].velocity+(inject==WRONG_PROFILE);break;
            case 0x6083:val=profile[j].accel;break;
            case 0x6084:val=profile[j].decel;break;
            default:assert(0);
            }
            reply.d[0]=0x43+4*(4-width);
            putle(reply.d+4,val+(inject==WRONG_VALUE),width);
        }
        if(inject==ABORT_SDO){reply.d[0]=0x80;putle(reply.d+4,0x06020000,4);}
        if(inject==BAD_INDEX) reply.d[1]++;
        if(inject==BAD_NODE) reply.id++;
        if(inject==BAD_WIDTH) reply.d[0]=0x43;
        if(!ht_rx(&t,b.session,b.epoch,age,&reply)) return false;
        if(inject==REPEAT_SDO) return ht_rx(&t,b.session,b.epoch,age+100,&reply);
    }
    if(inject==NO_LEASE) in.drive.lease=false;
    return ht_finish(&t,&in);
}
int main(void)
{
    for(unsigned k=STALE;k<=NO_LEASE;k++){
        init();
        for(unsigned n=0;n<1000 && cycle(k);n++) assert(n<999);
        assert(t.error && t.controller.stop_required && !t.controller.home.homed);
        assert(!ht_begin(&t,&in,&b) && !ht_open(&t,&cfg,&in,profile));
        if(k==ABORT_SDO) assert(t.abort_code==0x06020000);
        if(k==WRONG_PROFILE || k==WRONG_TARGET) assert(!offsets && t.error==HT_MISMATCH);
    }
    init();assert(ht_begin(&t,&in,&b) && !ht_begin(&t,&in,&b) && t.error==HT_ORDER);
    init();
    init();in.guard=false;assert(!ht_begin(&t,&in,&b) && t.error==HT_POLICY);
    init();assert(ht_begin(&t,&in,&b) && !ht_sync(&t,18,b.epoch,62,10000,600));
    init();assert(ht_begin(&t,&in,&b) && !ht_sync(&t,18,b.epoch,63,10101,600));
    init();assert(ht_begin(&t,&in,&b) && !ht_sync(&t,18,b.epoch,63,10000,499));
    init();assert(ht_begin(&t,&in,&b) && !ht_rx(&t,18,b.epoch,10,&b.rpdo[0]));
    init();
    unsigned n=0;
    while(t.controller.state!=HC_READY){assert(++n<10000);assert(cycle(GOOD));}
    assert(changes==18 && starts==6 && offsets==6 && reads==90);
    assert(t.controller.home.homed==63 && t.controller.csp.state==SS_ACTIVE);
    assert(!memcmp(t.controller.csp.target,pos,sizeof pos));
    printf("PASS T18 SIL %u epochs, 18 mode changes, 90 SDO reads, 6 HM and 6 PP edges, fault latches\n",n);
}
