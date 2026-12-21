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
/* T29: only the local PP correction on J6 was reversed. The stored
 * sensor search and the signed CSP joint map are independent. */
static bool offset_target(unsigned j,int32_t start,int32_t *goal)
{
    HomeAxisConfig c=config(j);
#if CO_LOCAL_HOME
    if(j==5)c.motor_sign=1;
#endif
    return home_offset_target(&c,j,start,goal);
}
bool hr_valid(void)
{
    if(!installed_mask || (installed_mask & ~ALL_AXES)) return false;
    for(unsigned j=0;j<AXES;j++) if(installed_mask&(1u<<j)){
        const RunAxis *a=&installed_home[j];
        int32_t goal;
        if((a->search_sign!=1 && a->search_sign!=-1) || a->origin_dir>1 || a->system_dir>1 ||
           !a->travel || a->travel>INT32_MAX || !a->max_step || a->max_step>a->travel ||
           !a->rpm || a->rpm>home_legacy[j].offset_rpm ||
           !a->follow || a->follow<a->settle || a->follow>64 ||
           !offset_target(j,0,&goal) ||
           ((CO_LOCAL_HOME && j==5)?goal>=0:(int64_t)goal*a->search_sign>=0) ||
           (int64_t)a->max_step*8*RAMP < 15*llabs((int64_t)goal)+8*RAMP ||
           a->offset_lo> -a->settle || a->offset_hi<a->settle ||
           (int64_t)goal-a->follow<a->offset_lo || (int64_t)goal+a->follow>a->offset_hi)
            return false;
#if CO_LOCAL_HOME
        const uint32_t tolerance=hr_position_tolerance(j);
        if(!tolerance || (int64_t)goal-tolerance<a->offset_lo ||
           (int64_t)goal+tolerance>a->offset_hi) return false;
#endif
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
#if CO_LOCAL_HOME
        case HR_PP_ARM: case HR_PP_RELEASE: case HR_OFFSET: case HR_ZERO: return 0x2f;
        case HR_PP_ACK: return 0x3f;
#endif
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
#if !CO_LOCAL_HOME
/* 400^5 * 46933 fits int64. Evaluate once per epoch with one rounding. */
static int32_t ramp(int32_t from,int32_t to,int64_t k)
{
    const int64_t n=RAMP, den=n*n*n*n*n;
    int64_t num=k*k*k*(10*n*n-15*n*k+6*k*k)*((int64_t)to-from);
    return (int32_t)(from+(num+(num<0?-den/2:den/2))/den);
}
#else
/* Local operation is different from the diagnostic bench: the drive owns
 * the sensor search, the STM32 owns the operation, the envelope and mode transitions.
 * Joint-output tolerance determines arrival. Gross following supervision
 * stays independent of arrival and is not used as a boot precision gate.
 * Application faults return to controlled HOLD; transport/drive faults
 * still go through the existing hard recovery. */
enum { LOCAL_MODE_MS=1000, LOCAL_SETTLE_MS=3000, LOCAL_SETTLE_TIMEOUT_MS=5000,
       LOCAL_ZERO_MS=2000, LOCAL_ZERO_TIMEOUT_MS=5000, LOCAL_CANCEL_MS=1500,
       LOCAL_CONFIRM_EPOCHS=5 };

uint32_t hr_position_tolerance(unsigned j)
{
    return j<AXES ? (51200u*(uint32_t)limits[j].gear)/3600u : 0;
}

uint32_t hr_follow_guard(unsigned j)
{
    uint32_t tolerance=hr_position_tolerance(j);
    return tolerance>CO_FOLLOW_COUNTS?tolerance:CO_FOLLOW_COUNTS;
}

static bool local_confirm(HomeRun *h,bool valid)
{
    if(!valid)h->stable=0;
    else if(h->stable<LOCAL_CONFIRM_EPOCHS)++h->stable;
    return h->stable>=LOCAL_CONFIRM_EPOCHS;
}

static bool local_window(HomeRun *h,int32_t q,unsigned tolerance,unsigned epochs)
{
    if(!h->stable || llabs((int64_t)q-h->stable_anchor)>tolerance){
        h->stable_anchor=q;
        h->stable=0;
    }
    if(h->stable<UINT16_MAX)++h->stable;
    return h->stable>=epochs;
}

static void local_cancel(HomeRun *h,Probe *p)
{
    unsigned j=h->axis;
    h->homed=0;
    h->park_request=false;
    h->parking=h->servo_request=false;
    h->cancel_requires_csp=h->pending!=CSP &&
        (h->mode[j]!=CSP || h->pending || (h->phase==HR_MODE_HM && !h->requested));
    h->start_sent=false;
    if(!h->pending) h->requested=0;
    /* Stop the CSP plan at the measured position, not the next point. */
    p->target[j]=p->actual[j];
    enter(h,HR_CANCEL);
}

static bool local_abort(HomeRun *h,Probe *p,uint8_t error)
{
    if(!h->home_error){
        unsigned j=h->axis;
        h->home_error=error;
        h->fault_axis=j+1;h->fault_phase=h->phase;
        h->fault_sw=p->sw[j];h->fault_age=h->age;
        h->fault_actual=p->actual[j];h->fault_target=p->target[j];
        h->fault_previous=h->previous;
    }
    h->start_request=false;h->park_request=false;h->stop_inhibit=true;
    h->cancel_request=true;
    local_cancel(h,p);
    return true;
}

static bool local_step(HomeRun *h,Probe *p,uint32_t now)
{
    /* No moving target on an inactive joint. A genuine loss of cyclic
     * tracking or of operation-enabled remains a hard fault. */
    for(unsigned i=0;i<AXES;i++){
        if(h->phase!=HR_IDLE && h->phase!=HR_HOLD && i==h->axis)continue;
        /* Before HOME, torque HOLD is not a positioning operation.
         * Still supervise actual drive state and fresh cyclic feedback.
         * Once HOME starts, keep the independent gross tracking guard. */
        const bool positioning=h->phase!=HR_IDLE || h->homed!=0;
        uint32_t bound=hr_follow_guard(i);
#if CO_ROS2
        /* During motion allow the two most recent commanded displacements
         * for transport/drive lag. This allowance decays to zero in HOLD. */
        if(h->phase==HR_HOLD)bound+=h->tracking[i][0]+h->tracking[i][1];
#endif
        if((p->sw[i]&0x6f)!=0x27 || h->mode[i]!=CSP ||
           !(h->enabled&(1u<<i)) ||
           (positioning && llabs((int64_t)p->actual[i]-p->target[i])>bound)){
            probe_fault(p,FOLLOW,0x281+i);return false;
        }
    }
    if(h->phase==HR_IDLE || h->phase==HR_HOLD){
        if(h->cancel_request){
            h->cancel_request=false;h->start_request=false;h->age=0;
        }
        /* Verify each learned zero before moving J7 for local park. */
        if(h->phase==HR_HOLD && h->park_request && !h->stop_inhibit){
            h->park_request=false;
            h->parking=true;
            h->order=h->age=0;
        }
        if(h->parking){
            if(h->start_request || h->stop_inhibit){
                h->parking=false;
                h->age=0;
            }else{
                if(++h->age<30)return true;
                while(h->order<AXES){
                    unsigned axis=h->order;
                    if(p->target[axis]!=h->zero[axis] ||
                       llabs((int64_t)p->actual[axis]-h->zero[axis])>hr_position_tolerance(axis)){
                        if(h->age>=330){
                            h->parking=false;h->home_error=SETTLING_ERROR;
                            h->fault_axis=axis+1;h->fault_phase=HR_HOLD;
                            h->stop_inhibit=true;
                        }
                        return true;
                    }
                    h->order++;
                }
                h->parking=false;h->servo_request=true;h->age=0;
                return true;
            }
        }
        if(!h->start_request || h->stop_inhibit)return true;
        if(h->config_bad){
            h->home_error=INTERLOCK;h->fault_axis=h->config_node;
            h->fault_phase=h->phase;
            h->start_request=false;h->stop_inhibit=true;
            return true;
        }
        if(h->phase==HR_HOLD)enter(h,HR_IDLE);
        if(!h->age){
            h->home_error=0;h->fault_axis=h->fault_phase=0;
            h->fault_sw=h->fault_age=0;
            h->fault_actual=h->fault_target=h->fault_previous=0;
            h->home_started=now;
        }
        if(++h->age>=200){
            h->start_request=false;h->homed=h->order=0;
            next_axis(h,p,now);
        }
        return true;
    }

    unsigned j=h->axis;
    const RunAxis *a=&installed_home[j];
    const uint32_t tolerance=hr_position_tolerance(j);
    const uint32_t guard=hr_follow_guard(j);
    int32_t q=p->actual[j];
    int64_t displacement=(int64_t)q-h->start;
    unsigned flags=p->sw[j]&0x1400;
    if((p->sw[j]&0x6f)!=0x27){
        probe_fault(p,DRIVE,0x181+j);return false;
    }
    if(h->cancel_request && h->phase!=HR_CANCEL)local_cancel(h,p);
    if(h->phase!=HR_CANCEL && now-h->home_started>=500000u)
        return local_abort(h,p,TIMEOUT);
    ++h->age;
    if(h->phase==HR_CANCEL){
        /* Drop the HM start bit and request CSP no matter whether the
         * sensor is reached during cancellation. While HM is still
         * displayed, reseed from the latest position; then freeze. */
        if(h->mode[j]!=CSP)p->target[j]=q;
        if(h->mode[j]==PP && h->cancel_requires_csp){
            /* Halt and wait for a stationary window before handing back
             * the actual position to CSP. */
            if(!local_window(h,q,a->follow,5)){
                if(h->age*PERIOD_MS>=LOCAL_CANCEL_MS){
                    probe_fault(p,TIMEOUT,0x181+j);return false;
                }
                return true;
            }
            h->stable=0;
        }
        if(h->cancel_requires_csp && !h->requested){
            h->requested=CSP;h->request_at=now;h->cancel_requires_csp=false;
        }
        if(h->mode[j]==CSP && !h->requested && !h->cancel_requires_csp &&
           llabs((int64_t)q-p->target[j])<=tolerance){
            if(local_confirm(h,true)){
                h->cancel_request=false;enter(h,HR_IDLE);
                return true;
            }
        } else h->stable=0;
        if(h->age*PERIOD_MS>=LOCAL_CANCEL_MS){
            probe_fault(p,TIMEOUT,0x181+j);return false;
        }
        return true;
    }

    if((h->mode[j]==HM || h->mode[j]==PP) && (p->sw[j]&0x2000))
        return local_abort(h,p,DRIVE);
    switch(h->phase){
    case HR_MODE_HM:
        if(h->age*PERIOD_MS>=LOCAL_MODE_MS)return local_abort(h,p,MODE_ERROR);
        if(h->mode[j]==CSP && llabs((int64_t)q-p->target[j])>guard)
            return local_abort(h,p,FOLLOW);
        if(h->mode[j]==HM && !h->requested)enter(h,HR_ARM);
        break;
    case HR_ARM:
        if(h->mode[j]!=HM)return local_abort(h,p,MODE_ERROR);
        /* A stale attained flag is not evidence of a new HOME. If it
         * was already clear before the start, immediate completion at
         * an already-active sensor is legitimate after SDO ACK. */
        h->start=h->previous=q;
        h->running=(flags&0x1000)==0;
        h->requested=REQUEST_START;h->request_at=now;
        enter(h,HR_SEARCH);
        break;
    case HR_SEARCH:
        if(h->mode[j]!=HM)return local_abort(h,p,MODE_ERROR);
        if(h->age*PERIOD_MS>=h->timeout_ms[j])
            return local_abort(h,p,TIMEOUT);
        p->target[j]=q; /* unused in HM, preseed for eventual CSP */
        /* Only gross travel is supervised here. Direction, acceleration
         * and sensor stop belong to the installed, offline HM profile.
         * A near-zero counter rebase may precede the attained status by
         * an epoch; it never qualifies completion on its own. */
        if(llabs(displacement)>a->travel &&
           !(h->start_sent && llabs((int64_t)q)<=a->follow))
            return local_abort(h,p,LIMIT);
        if(h->start_sent && h->start_cycle!=p->cycles){
            if(!(flags&0x1000))h->running=true;
            if(flags==0x1400 && h->running && !h->requested){
                enter(h,HR_SETTLE);break;
            }
        }
        break;
    case HR_SETTLE:
        if(h->mode[j]!=HM)return local_abort(h,p,MODE_ERROR);
        p->target[j]=q;
        if(local_confirm(h,llabs((int64_t)q)<=tolerance) &&
           h->age*PERIOD_MS>=LOCAL_SETTLE_MS){
            if(!offset_target(j,q,&h->goal) ||
               (int64_t)h->goal-tolerance<a->offset_lo ||
               (int64_t)h->goal+tolerance>a->offset_hi)
                return local_abort(h,p,LIMIT);
            h->anchor=p->target[j]=q;
            h->requested=PP;h->request_at=now;
            enter(h,HR_MODE_PP);
        }
        if(h->phase==HR_SETTLE && h->age*PERIOD_MS>=LOCAL_SETTLE_TIMEOUT_MS)
            return local_abort(h,p,SETTLING_ERROR);
        break;
    case HR_MODE_PP:
        if(h->age*PERIOD_MS>=LOCAL_MODE_MS)return local_abort(h,p,MODE_ERROR);
        if(llabs((int64_t)q-h->anchor)>tolerance)return local_abort(h,p,FOLLOW);
        if(h->mode[j]==PP && !h->requested){
            p->target[j]=h->goal;
            enter(h,HR_PP_ARM);
        }
        break;
    case HR_PP_ARM: case HR_PP_ACK: case HR_PP_RELEASE:
    case HR_OFFSET: case HR_ZERO:
        if(h->mode[j]!=PP)return local_abort(h,p,MODE_ERROR);
        /* The target is the endpoint, not a cyclic tracking reference. */
        if(q<a->offset_lo || q>a->offset_hi ||
           (int64_t)q<(int64_t)(h->anchor<h->goal?h->anchor:h->goal)-guard ||
           (int64_t)q>(int64_t)(h->anchor>h->goal?h->anchor:h->goal)+guard)
            return local_abort(h,p,LIMIT);
        if(h->phase==HR_PP_ARM || h->phase==HR_PP_ACK || h->phase==HR_PP_RELEASE){
            if(h->age*PERIOD_MS>=LOCAL_MODE_MS)return local_abort(h,p,TIMEOUT);
            if(h->phase==HR_PP_ARM){
                if(llabs((int64_t)q-h->anchor)>tolerance)return local_abort(h,p,FOLLOW);
                if(!(flags&0x1000))enter(h,HR_PP_ACK);
            }else if(h->phase==HR_PP_ACK){
                if(flags&0x1000)enter(h,HR_PP_RELEASE);
            }else if(!(flags&0x1000))enter(h,HR_OFFSET);
        }else if(h->phase==HR_OFFSET){
            if(h->age*PERIOD_MS>=LOCAL_SETTLE_TIMEOUT_MS)return local_abort(h,p,TIMEOUT);
            if((flags&0x400) && llabs((int64_t)q-h->goal)<=tolerance)
                enter(h,HR_ZERO);
        }else{
            if(local_confirm(h,(flags&0x400) && llabs((int64_t)q-h->goal)<=tolerance) &&
               h->age*PERIOD_MS>=LOCAL_ZERO_MS){
                h->anchor=p->target[j]=q;
                h->requested=CSP;h->request_at=now;
                enter(h,HR_MODE_CSP);
            }else if(h->age*PERIOD_MS>=LOCAL_ZERO_TIMEOUT_MS)
                return local_abort(h,p,SETTLING_ERROR);
        }
        break;
    case HR_MODE_CSP:
        if(h->age*PERIOD_MS>=LOCAL_MODE_MS)return local_abort(h,p,MODE_ERROR);
        if(llabs((int64_t)q-h->anchor)>guard)return local_abort(h,p,FOLLOW);
        if(h->mode[j]==CSP && !h->requested)enter(h,HR_SEED);
        break;
    case HR_SEED:
        if(h->mode[j]!=CSP)return local_abort(h,p,MODE_ERROR);
        if(llabs((int64_t)q-h->anchor)>guard)return local_abort(h,p,FOLLOW);
        if(local_confirm(h,llabs((int64_t)q-h->goal)<=tolerance &&
                          llabs((int64_t)q-h->anchor)<=tolerance)){
            HomeAxisConfig c=config(j);CspMap map;
            /* Keep the captured target immutable across the mode handoff. */
            if(!home_zero_map(&c,j,h->anchor,&map))return local_abort(h,p,LIMIT);
            h->zero[j]=h->anchor;h->homed|=1u<<j;
            next_axis(h,p,now);
        }else if(h->age*PERIOD_MS>=LOCAL_MODE_MS)return local_abort(h,p,SETTLING_ERROR);
        break;
    default:return local_abort(h,p,SEQUENCE);
    }
    if(h->axis==j)h->previous=q;
    return true;
}
#endif

bool hr_step(HomeRun *h,Probe *p,uint32_t now)
{
#if CO_LOCAL_HOME
    return local_step(h,p,now);
#else
    for(unsigned i=0;i<AXES;i++){
        bool active=h->phase!=HR_IDLE && h->phase!=HR_HOLD && i==h->axis;
        if(active) continue;
        unsigned tol=(installed_mask&(1u<<i))?
            installed_home[i].settle:4;
        unsigned state=h->enabled&(1u<<i)?0x27:0x40;
        if((p->sw[i]&0x6f)!=state || h->mode[i]!=CSP || llabs((int64_t)p->actual[i]-p->target[i])>tol ||
           p->velocity[i]){probe_fault(p,FOLLOW,0x281+i);return false;}
    }
    if(h->phase==HR_IDLE){
        if(++h->age>=200) next_axis(h,p,now);
        return true;
    }
    if(h->phase==HR_HOLD) return true;
    unsigned j=h->axis;
    const RunAxis *a=&installed_home[j];
    int32_t q=p->actual[j];
    int64_t step=(int64_t)q-h->previous, delta=(int64_t)q-h->start;
    uint16_t flags=p->sw[j]&0x1400;
    /* Diagnostic HOME retains its original sample gates. */
    bool velocity_ok=!p->velocity[j];
    bool quiet=velocity_ok && step==0;
    h->previous=q;
    ++h->age;
    unsigned state=p->sw[j]&0x6f;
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
           llabs((int64_t)q-p->target[j])>a->settle || !velocity_ok) goto bad;
        if(!h->requested && h->mode[j]==wanted) enter(h,wanted==HM?HR_ARM:HR_SEED);
        return true;
    }
    if(h->mode[j]!=(h->phase<=HR_SETTLE?HM:CSP)) goto bad;
    switch(h->phase){
    case HR_ARM:
        if(llabs(delta)>a->settle || !velocity_ok) goto bad;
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
            bool stable=velocity_ok && llabs(step)<=1 && llabs((int64_t)q-h->goal)<=a->settle;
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
#endif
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
        h->park_request=h->servo_request=false;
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
