#include "home_run.h"
#if CO_GROUP_BENCH == 3
#include <stdlib.h>
#include <limits.h>
enum { RAMP=400, MODE_WAIT=10, ZERO_WAIT=300 };
static HomeAxisConfig config(unsigned j)
{
    const RunAxis *a=&installed_home[j];
    return (HomeAxisConfig){.counts_per_motor_rev=51200,.motor_sign=a->motor_sign,
        .method=-4,.drive_timeout_ms=home_legacy[j].host_timeout_ms,.offset_lo=a->offset_lo,
        .offset_hi=a->offset_hi,.settle_counts=a->settle};
}
bool hr_valid(void)
{
    if(!installed_mask || (installed_mask & ~ALL_AXES)) return false;
    for(unsigned j=0;j<AXES;j++) if(installed_mask&(1u<<j)){
        const RunAxis *a=&installed_home[j];
        HomeAxisConfig c=config(j);
        int32_t goal;
        if((a->search_sign!=1 && a->search_sign!=-1) || a->origin_dir>1 || a->system_dir>1 ||
           !a->travel || a->travel>INT32_MAX || !a->max_step || a->max_step>a->travel ||
           !a->rpm || a->rpm>home_legacy[j].offset_rpm ||
           !a->follow || a->follow<a->settle || a->follow>64 ||
           !home_offset_target(&c,j,0,&goal) || (int64_t)goal*a->search_sign>=0 ||
           (int64_t)a->max_step*8*RAMP < 15*llabs((int64_t)goal)+8*RAMP ||
           a->offset_lo> -a->settle || a->offset_hi<a->settle ||
           (int64_t)goal-a->follow<a->offset_lo || (int64_t)goal+a->follow>a->offset_hi)
            return false;
    }
    return true;
}
bool hr_setup(HomeRun *h,unsigned j,unsigned index,unsigned sub,uint32_t v)
{
    if(j>=AXES) return false;
    if(index==0x603f) return !v;
    if(!(installed_mask&(1u<<j))) return true;
    const RunAxis *a=&installed_home[j];
    if(index==0x2001) return sub==6?v==2:sub==9 && v==a->system_dir;
    if(index==0x6098) return v==252;
    if(index==0x6099) return v==10u*a->rpm;
    if(index!=0x2004) return false;
    switch(sub){
    case 2:return v==3;
    case 3:return v==a->origin_dir;
    case 4:return v==a->rpm;
    case 5:
        if(v<1000 || v>180000) return false;
        h->timeout_ms[j]=v<home_legacy[j].host_timeout_ms?v:home_legacy[j].host_timeout_ms;
        return true;
    case 10:return !v;
    default:return false;
    }
}

/* Schedule a single write after the current PDO exchange. Responses may
 * arrive in a later epoch. Do not retry a motion-triggering write. */
enum { REQUEST_START=31, REQUEST_MS=100 };
void hr_slot(HomeRun *h,Probe *p,uint32_t now,bool idle,ProbeTx tx)
{
    if(!h->requested || p->state!=P_RUN) return;
#if CO_LOCAL_HOME
    if(h->cancel_request && h->phase!=HR_CANCEL && !h->pending) return;
#endif
    if(now-h->request_at>=REQUEST_MS){
        probe_fault(p,TIMEOUT,0x601+h->axis);
        return;
    }
    uint32_t remaining=p->next-now;
    if(h->pending || remaining<2 || remaining>4 || !idle ||
       p->phase!=P_FEEDBACK || p->rx1!=ALL_AXES || p->rx2!=ALL_AXES) return;
    Frame f={.id=0x601+h->axis,.len=8,.d={0x2f,0x60,0x60,0,h->requested}};
    if(h->requested==REQUEST_START){
        f.d[0]=0x2b;
        f.d[1]=0x40;
    }
    h->pending=h->requested;
    if(!tx(&f,false,0)) probe_fault(p,BUS,f.id);
    else if(h->pending==REQUEST_START){
        h->start_sent=true;
        h->start_cycle=p->cycles;
    }
}

void hr_ack(HomeRun *h,Probe *p,const Frame *f)
{
    uint32_t index=h->pending==REQUEST_START?0x6040:0x6060;
    if(!h->pending || f->id!=0x581+h->axis || f->len!=8 || f->d[0]!=0x60 ||
       getle(f->d+1,3)!=index || getle(f->d+4,4)){
        probe_fault(p,f->d[0]==0x80?SDO_ABORT:FEEDBACK,f->id);
        return;
    }
    h->pending=h->requested=0;
}

uint8_t hr_control(const HomeRun *h,unsigned j,uint8_t group)
{
    unsigned bit=1u<<j;
    if(!(installed_mask&bit)) return 0;
    if(!(h->enabled&bit) && (group!=15 || j!=h->axis)) return 0;
    if(group!=15) return group;
    if(j==h->axis){
        switch(h->phase){
        case HR_SHUTDOWN: return 6;
        case HR_SWITCH_ON: return 7;
        case HR_ENABLE: return 15;
        case HR_SEARCH: if(h->start_sent) return 31; break;
        default: break;
        }
    }
    return h->enabled&bit?15:0;
}
static void enter(HomeRun *h,unsigned phase)
{
    h->phase=phase;h->age=h->stable=0;
}
static void next_axis(HomeRun *h,Probe *p,uint32_t now)
{
    (void)now;
    while(h->order<AXES){
        unsigned j=home_order[h->order++];
        if(!(installed_mask&(1u<<j))) continue;
        h->axis=j;
        h->running=false;
        h->start_sent=false;
        h->start=h->previous=p->actual[j];
        h->last_target_step=0;
#if CO_LOCAL_HOME
        h->requested=HM;
        h->request_at=now;
        enter(h,HR_MODE_HM);
#else
        enter(h,HR_SHUTDOWN);
#endif
        return;
    }
    enter(h,HR_HOLD);
}
/* 400^5 * 46933 fits int64. Evaluate once per epoch with one rounding. */
static int32_t ramp(int32_t from,int32_t to,int64_t k)
{
    const int64_t n=RAMP, den=n*n*n*n*n;
    int64_t num=k*k*k*(10*n*n-15*n*k+6*k*k)*((int64_t)to-from);
    return (int32_t)(from+(num+(num<0?-den/2:den/2))/den);
}
bool hr_step(HomeRun *h,Probe *p,uint32_t now)
{
    for(unsigned i=0;i<AXES;i++){
        bool active=h->phase!=HR_IDLE && h->phase!=HR_HOLD && i==h->axis;
        if(active) continue;
        unsigned tol=(installed_mask&(1u<<i))?
            (CO_LOCAL_HOME?installed_home[i].follow:installed_home[i].settle):4;
        unsigned state=h->enabled&(1u<<i)?0x27:0x40;
        if((p->sw[i]&0x6f)!=state || h->mode[i]!=CSP || llabs((int64_t)p->actual[i]-p->target[i])>tol ||
           (!CO_LOCAL_HOME && p->velocity[i])){probe_fault(p,FOLLOW,0x281+i);return false;}
    }
    if(h->phase==HR_IDLE){
#if CO_LOCAL_HOME
        if(h->cancel_request){
            h->cancel_request=false;
            h->start_request=false;
            h->age=0;
        }
        if(!h->start_request) return true;
        if(!h->age) h->home_started=now;
        if(++h->age>=200){
            h->start_request=false;
            h->homed=h->order=0;
            next_axis(h,p,now);
        }
#else
        if(++h->age>=200) next_axis(h,p,now);
#endif
        return true;
    }
#if CO_LOCAL_HOME
    if(h->phase==HR_HOLD && h->start_request && !h->cancel_request){
        h->age=0;
        enter(h,HR_IDLE);
        return true;
    }
    if(h->cancel_request){
        h->park_request=false;
        if(h->phase==HR_HOLD){
            h->cancel_request=false;
            return true;
        }
        if(h->phase!=HR_CANCEL){
            h->homed=0;
            h->cancel_requires_csp=h->mode[h->axis]==HM || h->pending==HM ||
                                  (h->phase==HR_MODE_HM && !h->requested);
            h->start_sent=false; /* clear bit 4 on the next RPDO */
            if(!h->pending) h->requested=0;
            enter(h,HR_CANCEL);
        }
    }
#endif
    if(h->phase==HR_HOLD) return true;
    unsigned j=h->axis;
    const RunAxis *a=&installed_home[j];
    int32_t q=p->actual[j];
    int64_t step=(int64_t)q-h->previous, delta=(int64_t)q-h->start;
    uint16_t flags=p->sw[j]&0x1400;
    /* The local HOME path uses bounded displacement and fixed position
     * windows. Raw velocity is retained for telemetry; its units and
     * zero-noise behaviour are not a reliable standstill predicate. */
    bool velocity_ok=CO_LOCAL_HOME || !p->velocity[j];
    bool quiet=velocity_ok && llabs(step)<=(CO_LOCAL_HOME?a->settle:0);
    h->previous=q;
    ++h->age;
    unsigned state=p->sw[j]&0x6f;
#if CO_LOCAL_HOME
    if(h->phase==HR_CANCEL){
        if(state!=0x27 || (h->mode[j]!=CSP && h->mode[j]!=HM) ||
           h->age>30) goto bad;
        /* The position counter may reset when the sensor fires during
         * cancellation. Only accept the reported completed-HM rebase. */
        if(llabs(step)>a->max_step &&
           !(h->mode[j]==HM && flags==0x1400 && llabs((int64_t)q)<=a->settle &&
             velocity_ok)) goto bad;
        /* While HM is winding down, preload the cyclic setpoint from fresh
         * TPDOs. Freeze that setpoint as soon as CSP is observed. */
        if(h->mode[j]==HM) p->target[j]=q;
        if(h->cancel_requires_csp && !h->requested){
            h->requested=CSP;
            h->request_at=now;
            h->cancel_requires_csp=false;
        }
        if(h->mode[j]==CSP && !h->requested && quiet &&
                  llabs((int64_t)q-p->target[j])<=a->settle){
            if(++h->stable>=5){
                h->cancel_request=false;
                enter(h,HR_IDLE);
            }
        } else h->stable=0;
        return true;
    }
#endif
    if(h->phase>=HR_SHUTDOWN){
        unsigned expected=h->phase==HR_SHUTDOWN?0x21:h->phase==HR_SWITCH_ON?0x23:0x27;
        unsigned previous=h->phase==HR_SHUTDOWN?0x40:h->phase==HR_SWITCH_ON?0x21:0x23;
        if(h->mode[j]!=CSP || !quiet || llabs((int64_t)q-p->target[j])>a->settle ||
           (state!=expected && state!=previous) || h->age>MODE_WAIT) goto bad;
        if(state==expected){
            if(h->phase==HR_ENABLE){
                h->enabled|=1u<<j;
                enter(h,HR_MODE_HM);
                h->requested=HM;
                h->request_at=now;
            } else enter(h,h->phase+1);
        }
        return true;
    }
    if(state!=0x27) goto bad;
    if(h->phase==HR_MODE_HM || h->phase==HR_MODE_CSP){
        unsigned old=h->phase==HR_MODE_HM?CSP:HM;
        unsigned wanted=old==HM?CSP:HM;
        if(h->age>2*MODE_WAIT || (h->mode[j]!=old && h->mode[j]!=wanted) ||
           llabs((int64_t)q-p->target[j])>(CO_LOCAL_HOME?a->follow:a->settle) || !velocity_ok) goto bad;
        if(!h->requested && h->mode[j]==wanted) enter(h,wanted==HM?HR_ARM:HR_SEED);
        return true;
    }
    if(h->mode[j]!=(h->phase<=HR_SETTLE?HM:CSP)) goto bad;
    switch(h->phase){
    case HR_ARM:
        if((CO_LOCAL_HOME && !quiet) || llabs(delta)>(CO_LOCAL_HOME?a->follow:a->settle) || !velocity_ok) goto bad;
        h->requested=REQUEST_START;
        h->request_at=now;
        enter(h,HR_SEARCH);
        break;
    case HR_SEARCH:
        if(h->age*PERIOD_MS>=h->timeout_ms[j]){probe_fault(p,TIMEOUT,0x181+j);return false;}
        if(!h->start_sent || h->start_cycle==p->cycles){
            if(!quiet) goto bad;
            break;
        }
        if(flags==0x1400){
            /* The attained bit must clear on a fresh epoch after the
             * start write before it can qualify as a new completion. */
            if(!h->running || h->requested || llabs((int64_t)q)>a->settle || !velocity_ok){
                if(h->age<=MODE_WAIT && velocity_ok &&
                   (quiet || (h->running && llabs((int64_t)q)<=a->settle))) break;
                goto bad;
            }
            p->target[j]=q;
            enter(h,HR_SETTLE);break;
        }
        if((flags&0x1000) || llabs(step)>a->max_step || llabs(delta)>a->travel ||
           delta*a->search_sign< -(int64_t)a->settle ||
           step*a->search_sign< -(int64_t)a->settle) goto bad;
        if(!(flags&0x1000)) h->running=true;
        break;
    case HR_SETTLE:
        if(llabs((int64_t)q)>a->settle || !velocity_ok) goto bad;
        if(h->age>=300){
            HomeAxisConfig c=config(j);
            if(!quiet || !home_offset_target(&c,j,q,&h->goal) ||
               (int64_t)h->goal-a->follow<a->offset_lo ||
               (int64_t)h->goal+a->follow>a->offset_hi) goto bad;
            h->anchor=p->target[j]=q;
            enter(h,HR_MODE_CSP);
            h->requested=CSP;
            h->request_at=now;
        }
        break;
    case HR_SEED: case HR_OFFSET: case HR_ZERO:
        if(q<a->offset_lo || q>a->offset_hi || llabs(step)>a->max_step ||
           llabs((int64_t)q-p->target[j])>a->follow+h->last_target_step) goto bad;
        if(h->phase==HR_SEED){
            if(!velocity_ok || llabs((int64_t)q-h->anchor)>a->settle) goto bad;
            if(h->age>=10) enter(h,HR_OFFSET);
        } else if(h->phase==HR_OFFSET){
            if(step*(h->goal>h->anchor?1:-1)< -(int64_t)a->settle) goto bad;
            int32_t target=ramp(h->anchor,h->goal,h->age);
            int64_t target_step=llabs((int64_t)target-p->target[j]);
            if(target_step>a->max_step || target_step>UINT16_MAX) goto bad;
            h->last_target_step=(uint16_t)target_step;
            p->target[j]=target;
            if(h->age==RAMP) enter(h,HR_ZERO);
        } else {
            h->last_target_step=0;
            bool stable=velocity_ok && llabs(step)<=(CO_LOCAL_HOME?a->settle:1) && llabs((int64_t)q-h->goal)<=a->settle;
            h->stable=stable?h->stable+1:0;
            if(h->stable>=200){
                HomeAxisConfig c=config(j);CspMap map;
                if(!home_zero_map(&c,j,q,&map)) goto bad;
                h->zero[j]=q;h->homed|=1u<<j;next_axis(h,p,now);
            } else if(h->age>=ZERO_WAIT) goto bad;
        }
        break;
    default:goto bad;
    }
    return true;
bad:
    probe_fault(p,FOLLOW,0x281+j);return false;
}
#if CO_LOCAL_HOME
void hr_switch_init(HomeSwitch *s, bool on, uint32_t now)
{
    *s=(HomeSwitch){.stable=on,.raw=on,.changed_at=now};
}

void hr_switch_tick(HomeSwitch *s, HomeRun *h, bool on, uint32_t now)
{
    if(on!=s->raw){
        s->raw=on;
        s->changed_at=now;
    }
    if(on==s->stable || now-s->changed_at<(on?1000u:500u)) return;
    s->stable=on;
    if(on){
        h->park_request=false;
        h->parked=false;
        h->stop_inhibit=false;
        h->start_request=true;
    } else {
        h->start_request=false;
        if(h->phase==HR_HOLD && h->homed==ALL_AXES && !h->stop_inhibit)
            h->park_request=true;
        else h->cancel_request=true;
    }
}
#endif
#endif
