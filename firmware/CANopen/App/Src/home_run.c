#include "home_run.h"
#if CO_GROUP_BENCH == 3
#include <stdlib.h>
#include <limits.h>
enum { RAMP=400, MODE_WAIT=10, ZERO_WAIT=300 };
static HomeAxisConfig config(unsigned j)
{
    const RunAxis *a=&installed_home[j];
    return (HomeAxisConfig){.counts_per_motor_rev=51200,.motor_sign=a->motor_sign,
        .method=-4,.drive_timeout_ms=a->timeout_ms,.offset_lo=a->offset_lo,
        .offset_hi=a->offset_hi,.settle_counts=a->settle};
}
bool hr_valid(void)
{
    if(!installed_mask || (installed_mask & ~ALL_AXES)) return false;
    for(unsigned j=0;j<AXES;j++) if(installed_mask&(1u<<j)){
        const RunAxis *a=&installed_home[j];
        HomeAxisConfig c=config(j);
        int32_t goal;
        if((a->search_sign!=1 && a->search_sign!=-1) || a->origin_dir>1 ||
           !a->travel || a->travel>INT32_MAX || !a->max_step || a->max_step>a->travel ||
           !a->rpm || a->rpm>home_legacy[j].offset_rpm || a->timeout_ms<1000 ||
           !a->follow || a->follow<a->settle || a->follow>64 ||
           !home_offset_target(&c,j,0,&goal) || (int64_t)goal*a->search_sign>=0 ||
           (int64_t)a->max_step*8*RAMP < 15*llabs((int64_t)goal)+8*RAMP ||
           a->offset_lo> -a->settle || a->offset_hi<a->settle ||
           (int64_t)goal-a->follow<a->offset_lo || (int64_t)goal+a->follow>a->offset_hi)
            return false;
    }
    return true;
}
bool hr_setup(unsigned j,unsigned index,unsigned sub,uint32_t v)
{
    if(j>=AXES) return false;
    if(index==0x603f) return !v;
    if(!(installed_mask&(1u<<j))) return true;
    const RunAxis *a=&installed_home[j];
    if(index==0x6098) return v==252;
    if(index==0x6099) return v==10u*a->rpm;
    if(index!=0x2004) return false;
    switch(sub){
    case 2:return v==3;
    case 3:return v==a->origin_dir;
    case 4:return v==a->rpm;
    case 5:return v==a->timeout_ms;
    case 10:return !v;
    default:return false;
    }
}

/* One mode download after a complete epoch, 4 ms before next RPDO.
 * No retry on lost ACK. TPDO mode must independently confirm the change. */
void hr_slot(HomeRun *h,Probe *p,uint32_t now,bool idle,ProbeTx tx)
{
    if(!h->requested || h->pending || p->state!=P_RUN || p->next-now!=4) return;
    if(!idle || p->phase!=P_FEEDBACK || p->rx1!=ALL_AXES || p->rx2!=ALL_AXES){
        probe_fault(p,LATE,0);return;
    }
    Frame f={.id=0x601+h->axis,.len=8,.d={0x2f,0x60,0x60,0,h->requested}};
    h->pending=h->requested;
    if(!tx(&f,false,0)) probe_fault(p,BUS,f.id);
}
void hr_ack(HomeRun *h,Probe *p,const Frame *f)
{
    if(!h->pending || f->id!=0x581+h->axis || f->len!=8 || f->d[0]!=0x60 ||
       getle(f->d+1,3)!=0x6060 || getle(f->d+4,4)){
        probe_fault(p,f->d[0]==0x80?SDO_ABORT:FEEDBACK,f->id);return;
    }
    h->pending=h->requested=0;
}
uint8_t hr_control(const HomeRun *h,unsigned j,uint8_t group)
{
    if(!(installed_mask&(1u<<j))) return 0;
    return h->phase==HR_SEARCH && j==h->axis ? 31 : group;
}
static void enter(HomeRun *h,unsigned phase)
{
    h->phase=phase;h->age=h->stable=0;
}
static void next_axis(HomeRun *h,Probe *p)
{
    while(h->order<AXES){
        unsigned j=home_order[h->order++];
        if(!(installed_mask&(1u<<j))) continue;
        h->axis=j;h->running=false;
        h->start=h->previous=p->actual[j];
        h->requested=HM;
        enter(h,HR_MODE_HM);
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
bool hr_step(HomeRun *h,Probe *p)
{
    if(h->pending || h->requested){probe_fault(p,TIMEOUT,0);return false;}
    for(unsigned i=0;i<AXES;i++){
        bool active=h->phase!=HR_IDLE && h->phase!=HR_HOLD && i==h->axis;
        if(active) continue;
        unsigned tol=(installed_mask&(1u<<i))?installed_home[i].settle:4;
        if(h->mode[i]!=CSP || llabs((int64_t)p->actual[i]-p->target[i])>tol ||
           p->velocity[i]){probe_fault(p,FOLLOW,0x281+i);return false;}
    }
    if(h->phase==HR_IDLE){if(++h->age>=200) next_axis(h,p);return true;}
    if(h->phase==HR_HOLD) return true;
    unsigned j=h->axis;
    const RunAxis *a=&installed_home[j];
    int32_t q=p->actual[j];
    int64_t step=(int64_t)q-h->previous, delta=(int64_t)q-h->start;
    uint16_t flags=p->sw[j]&0x1400;
    bool quiet=!p->velocity[j] && q==h->previous;
    h->previous=q;
    ++h->age;
    if(h->phase==HR_MODE_HM || h->phase==HR_MODE_CSP){
        unsigned old=h->phase==HR_MODE_HM?CSP:HM;
        unsigned wanted=old==HM?CSP:HM;
        if(h->age>MODE_WAIT || (h->mode[j]!=old && h->mode[j]!=wanted) ||
           llabs((int64_t)q-p->target[j])>a->settle || p->velocity[j]) goto bad;
        if(h->mode[j]==wanted) enter(h,wanted==HM?HR_ARM:HR_SEED);
        return true;
    }
    if(h->mode[j]!=(h->phase<=HR_SETTLE?HM:CSP)) goto bad;
    switch(h->phase){
    case HR_ARM:
        if((flags&0x1000) || llabs(delta)>a->settle || p->velocity[j]) goto bad;
        enter(h,HR_SEARCH);break;
    case HR_SEARCH:
        if(h->age*PERIOD_MS>=a->timeout_ms){probe_fault(p,TIMEOUT,0x181+j);return false;}
        if(flags==0x1400){
            /* A completed HM may rebase 6064 discontinuously. Only accept
             * after observing this search running and a near-zero result. */
            if(!h->running || llabs((int64_t)q)>a->settle || p->velocity[j]) goto bad;
            p->target[j]=q;
            enter(h,HR_SETTLE);break;
        }
        if((flags&0x1000) || llabs(step)>a->max_step || llabs(delta)>a->travel ||
           delta*a->search_sign< -(int64_t)a->settle ||
           step*a->search_sign< -(int64_t)a->settle) goto bad;
        if(!flags && delta*a->search_sign>a->settle) h->running=true;
        break;
    case HR_SETTLE:
        if(llabs((int64_t)q)>a->settle || p->velocity[j]) goto bad;
        if(h->age>=300){
            HomeAxisConfig c=config(j);
            if(!quiet || !home_offset_target(&c,j,q,&h->goal) ||
               (int64_t)h->goal-a->follow<a->offset_lo ||
               (int64_t)h->goal+a->follow>a->offset_hi) goto bad;
            h->anchor=p->target[j]=q;
            enter(h,HR_MODE_CSP);h->requested=CSP;
        }
        break;
    case HR_SEED: case HR_OFFSET: case HR_ZERO:
        if(q<a->offset_lo || q>a->offset_hi || llabs(step)>a->max_step ||
           llabs((int64_t)q-p->target[j])>a->follow) goto bad;
        if(h->phase==HR_SEED){
            if(p->velocity[j] || llabs((int64_t)q-h->anchor)>a->settle) goto bad;
            if(h->age>=10) enter(h,HR_OFFSET);
        } else if(h->phase==HR_OFFSET){
            if(step*(h->goal>h->anchor?1:-1)< -(int64_t)a->settle) goto bad;
            int32_t target=ramp(h->anchor,h->goal,h->age);
            if(llabs((int64_t)target-p->target[j])>a->max_step) goto bad;
            p->target[j]=target;
            if(h->age==RAMP) enter(h,HR_ZERO);
        } else {
            h->stable=quiet && llabs((int64_t)q-h->goal)<=a->settle?h->stable+1:0;
            if(h->stable>=200){
                HomeAxisConfig c=config(j);CspMap map;
                if(!home_zero_map(&c,j,q,&map)) goto bad;
                h->zero[j]=q;h->homed|=1u<<j;next_axis(h,p);
            } else if(h->age>=ZERO_WAIT) goto bad;
        }
        break;
    default:goto bad;
    }
    return true;
bad:
    probe_fault(p,FOLLOW,0x281+j);return false;
}
#endif
