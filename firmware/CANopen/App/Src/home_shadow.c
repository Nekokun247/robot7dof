#include "home_shadow.h"
#if CO_HOME_AUDIT
#include "home_transport.h"
#include <string.h>

/* Virtual drive bank. No transmit callback, no physical permit and no export
 * of synthetic positions to the production master. One run per boot. */
static HomeTransport t;
static HtBatch b;
static HcInput in;
static HcConfig cfg;
static HtProfile profile[AXES];
static uint8_t mode[AXES];
static int32_t pos[AXES];
static uint32_t lease,last,epochs,peak_us,previous_us,min_interval,max_interval;
static uint16_t changes,starts,offsets,reads;
static uint8_t state,error,period_mask,timeout_mask;

bool hsh_queue(uint32_t now)
{
    if(state!=HSH_IDLE) return false;
    lease=now;
    state=HSH_QUEUED;
    return true;
}

static bool prepare(const HomeAudit *a)
{
    if(!a->transport || a->aborts || a->replies!=AXES*HOME_AUDIT_COUNT || a->pending)
        return false;
    /* Only the isolated model has these proofs. The installed drivers are
     * disabled. Simulate planned timeout caps and a 10 ms interpolation. */
    in.session=19;
    in.verified=in.held=in.drive.feedback.paired=ALL_AXES;
    in.guard=in.drive.healthy=in.drive.permit=in.drive.lease=true;
    cfg.home.mapping=cfg.home.method=cfg.home.limit=cfg.home.stop=ALL_AXES;
    cfg.home.corridor=cfg.home.timeout=ALL_AXES;
    for(unsigned j=0;j<AXES;j++){
        const ScanEntry *r=a->result[j];
        for(unsigned k=0;k<HOME_AUDIT_COUNT;k++)
            if(r[k].status!=SCAN_OK) return false;
        if(r[3].value || r[8].value!=CSP || r[12].value!=CSP || r[9].value!=252 ||
           r[21].value || !hc_timeout_plan(j,r[20].value,&in.timeout_ms[j])) return false;
        if(in.timeout_ms[j]!=r[20].value) timeout_mask|=1u<<j;
        if(r[30].value!=PERIOD_MS || r[31].value!=253) period_mask|=1u<<j;
        profile[j]=(HtProfile){r[4].value,r[5].value,r[6].value,
                               home_legacy[j].offset_rpm,home_legacy[j].offset_acc_rpm_s};
        /* Fixed test geometry from T18 SIL, never a motor calibration. */
        cfg.home.axis[j]=(HomeAxisConfig){51200,j==5?-1:1,-4,in.timeout_ms[j],-100000,100000,4};
        cfg.search_lo[j]=-1000;
        cfg.search_hi[j]=1000;
        cfg.home_step[j]=500;
        cfg.step[j]=cfg.feedback_step[j]=10;
        cfg.accel[j]=1;
        cfg.follow[j]=4;
        in.period[j]=PERIOD_MS;
        in.exponent[j]=-3;
        in.method[j]=-4;
        mode[j]=in.drive.feedback.mode[j]=CSP;
        in.drive.feedback.sw[j]=0x27;
        in.target[j]=pos[j]=in.drive.feedback.actual[j]=(int32_t)j-3;
    }
    return ht_open(&t,&cfg,&in,profile);
}

/* Logical SOF ages only. Real execution time is recorded separately. */
static bool epoch(void)
{
    if(!ht_begin(&t,&in,&b) || b.epoch!=++in.drive.feedback.epoch ||
       !ht_sync(&t,b.session,b.epoch,ALL_AXES,10000,600)) return false;
    unsigned j=t.controller.home.axis;
    unsigned phase=t.controller.request.phase;
    uint16_t age=100;
    for(unsigned i=0;i<AXES;i++){
        const Frame *q=&b.rpdo[i];
        if(q->id!=0x301+i || q->len!=6) return false;
        int32_t target=(int32_t)getle(q->d,4);
        uint16_t cw=getle(q->d+4,2),sw=0x27;
        if((i!=j || t.controller.state==HC_ADOPT) &&
           (target!=in.target[i] || cw!=15 || mode[i]!=CSP)) return false;
        if(cw&16){
            if(i!=j) return false;
            if(mode[i]==HM && phase==HC_HM_START && cw==31){
                if(t.controller.running){
                    sw|=0x1400;
                    in.limit_seen=1u<<i;
                    in.limit_generation=t.controller.request.generation;
                    pos[i]=100;
                } else starts++;
            } else if(mode[i]==PP && phase==HC_PP_START && cw==63){
                offsets++;
                sw|=0x1000;
            } else return false;
        }
        int32_t velocity=0;
        if(i==j && phase==HC_PP_RELEASE){
            if(mode[i]!=PP || cw!=47) return false;
            int64_t d=(int64_t)target-pos[i];
            if(d>200 || d< -200){
                velocity=d>0?1:-1;
                pos[i]+=velocity*200;
            } else {
                pos[i]=target;
                sw|=0x400;
            }
        }
        in.target[i]=target;
        Frame a={.id=0x181+i,.len=3,.d={0,0,mode[i]}};
        Frame v={.id=0x281+i,.len=8};
        putle(a.d,sw,2);
        putle(v.d,(uint32_t)pos[i],4);
        putle(v.d+4,(uint32_t)velocity,4);
        if(!ht_rx(&t,b.session,b.epoch,age,&a) ||
           !ht_rx(&t,b.session,b.epoch,age+100,&v)) return false;
        age+=300;
    }
    if(b.sdo.len){
        Frame q=b.sdo;
        if(j>=AXES || q.id!=0x601+j || q.len!=8 || q.d[3]) return false;
        Frame reply=q;
        reply.id-=0x80;
        uint16_t index=getle(q.d+1,2);
        if(q.d[0]==0x2f){
            if(index!=0x6060 || (getle(b.rpdo[j].d+4,2)&16) ||
               !((mode[j]==CSP && q.d[4]==HM) || (mode[j]==HM && q.d[4]==PP) ||
                 (mode[j]==PP && q.d[4]==CSP))) return false;
            mode[j]=q.d[4];
            changes++;
            reply.d[0]=0x60;
            putle(reply.d+4,0,4);
        } else {
            if(q.d[0]!=0x40 || getle(q.d+4,4)) return false;
            reads++;
            unsigned width=4;
            uint32_t val;
            switch(index){
            case 0x6098:width=1;val=(uint8_t)in.method[j];break;
            case 0x6061:width=1;val=mode[j];break;
            case 0x6040:width=2;val=getle(b.rpdo[j].d+4,2);break;
            case 0x607a:val=(uint32_t)in.target[j];break;
            case 0x6081:val=profile[j].velocity;break;
            case 0x6083:val=profile[j].accel;break;
            case 0x6084:val=profile[j].decel;break;
            default:return false;
            }
            reply.d[0]=0x43+4*(4-width);
            putle(reply.d+4,val,width);
        }
        if(!ht_rx(&t,b.session,b.epoch,age,&reply)) return false;
    }
    return ht_finish(&t,&in);
}

static void stop_shadow(uint8_t why)
{
    state=HSH_FAIL;
    error=why;
    t.controller.home.homed=0;
    t.controller.stop_required=true;
}

void hsh_tick(const HomeAudit *a,uint32_t now,bool healthy,uint32_t (*clock_us)(void))
{
    if(state==HSH_IDLE || state==HSH_FAIL) return;
    if(!healthy || !a || a->state!=HA_DONE || !clock_us){
        stop_shadow(HSH_GUARD);
        return;
    }
    if(state==HSH_DONE) return;
    if(now-lease>=500u){stop_shadow(HSH_LEASE);return;}
    if(state==HSH_RUNNING){
        if(now-last<PERIOD_MS) return;
        if(now-last!=PERIOD_MS || epochs>=5000u){stop_shadow(HSH_TIME);return;}
    }
    last=now;
    uint32_t start=clock_us();
    if(state==HSH_QUEUED){
        if(!prepare(a)){stop_shadow(HSH_CONFIG);return;}
        state=HSH_RUNNING;
    } else {
        uint32_t interval=start-previous_us;
        if(!epochs || interval<min_interval) min_interval=interval;
        if(interval>max_interval) max_interval=interval;
        if(interval<9900u || interval>10100u){stop_shadow(HSH_TIME);return;}
        if(!epoch()){stop_shadow(HSH_PROTOCOL);return;}
        epochs++;
        if(t.controller.state==HC_READY){
            if(changes!=18 || starts!=6 || offsets!=6 || reads!=90 ||
               t.controller.home.homed!=ALL_AXES || t.controller.csp.state!=SS_ACTIVE ||
               memcmp(t.controller.csp.target,pos,sizeof pos)){
                stop_shadow(HSH_RESULT);
                return;
            }
            state=HSH_DONE;
        }
    }
    previous_us=start;
    uint32_t elapsed=clock_us()-start;
    if(elapsed>peak_us) peak_us=elapsed;
    if(elapsed>=1000u) stop_shadow(HSH_TIME);
}

uint8_t hsh_report(uint32_t now,uint8_t *out)
{
    if(state==HSH_QUEUED || state==HSH_RUNNING){
        if(now-lease>=500u) stop_shadow(HSH_LEASE);
        else lease=now;
    }
    out[0]=1;
    out[1]=state;
    out[2]=error;
    out[3]=t.error;
    out[4]=t.controller.reason;
    out[5]=t.controller.home.homed;
    out[6]=period_mask;
    out[7]=timeout_mask;
    putle(out+8,epochs,4);
    putle(out+12,peak_us,4);
    putle(out+16,changes,2);
    putle(out+18,reads,2);
    putle(out+20,starts,2);
    putle(out+22,offsets,2);
    putle(out+24,min_interval,4);
    putle(out+28,max_interval,4);
    return 32;
}
#endif
