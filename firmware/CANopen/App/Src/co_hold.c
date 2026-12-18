#include "co_hold.h"
#include <stdlib.h>

/* T04/T05 use a separate state machine; legacy multi-axis/profile code is not called. */
bool hold_active(const Hold *h) { return (h->stage > H_IDLE && h->stage < H_DONE) || h->stage==H_POST_DISABLE || h->stage==H_SESSION_HOLD; }
static bool cyclic_stage(const Hold *h) {
    return (h->stage>=H_SHUT && h->stage<=H_VOLTAGE) || h->stage==H_POST_DISABLE || h->stage==H_SESSION_HOLD;
}
static void stage(Hold *h, uint8_t next, uint32_t now) { h->stage = next; h->stage_at = now; }
/* Preflight reserves the complete excursion plus feedback tolerance, using
 * int64_t before narrowing. These are configured software limits, NOT
 * calibrated joint limits or an independent physical safety function. */
bool motion_reference_ok(uint8_t node,int32_t ref,int8_t direction)
{
    if(node<1 || node>AXES || (direction!=1 && direction!=-1)) return false;
    unsigned j=node-1;
    int64_t a=counts(j,limits[j].min_cd), b=counts(j,limits[j].max_cd);
    int64_t lo=a<b?a:b, hi=a>b?a:b;
    int64_t end=(int64_t)ref+direction*(int64_t)MOTION_COUNTS;
    return (int64_t)ref-HOLD_DRIFT_COUNTS>=lo && (int64_t)ref+HOLD_DRIFT_COUNTS<=hi &&
           end-HOLD_DRIFT_COUNTS>=lo && end+HOLD_DRIFT_COUNTS<=hi;
}
uint32_t motion_ramp(const Hold *h)
{
    return h->profile==PROFILE_QUINTIC?MOTION_QUINTIC_RAMP:MOTION_COUNTS;
}
uint32_t motion_cycles(const Hold *h) {return 3u*MOTION_DWELL+2u*motion_ramp(h);}
/* Integer quintic, round to nearest count. All intermediate products fit
 * uint64_t for N=512, D=256. k is clamped before polynomial evaluation.
 * N=512 makes peak continuous slope 0.9375 count/tick, so rounded adjacent
 * setpoints differ by <=1 count, including both transitions. */
uint32_t motion_offset(uint8_t profile,uint32_t k)
{
    if(profile==PROFILE_LINEAR) return k>MOTION_COUNTS?MOTION_COUNTS:k;
    if(profile!=PROFILE_QUINTIC) return 0;
    const uint64_t n=MOTION_QUINTIC_RAMP;
    if(k>=n) return MOTION_COUNTS;
    uint64_t x=k, den=n*n*n*n*n;
    /* Reorder positive terms so subtraction never underflows. */
    uint64_t num=MOTION_COUNTS*x*x*x*(10u*n*n+6u*x*x-15u*n*x);
    return (uint32_t)((num+den/2u)/den);
}
static int32_t profile_target(const Hold *h,uint32_t k)
{
    uint32_t offset=0, ramp=motion_ramp(h);
    if(k>=MOTION_DWELL) {
        k-=MOTION_DWELL;
        if(k<ramp) offset=motion_offset(h->profile,k+1);
        else if(k<ramp+MOTION_DWELL) offset=MOTION_COUNTS;
        else if(k<2u*ramp+MOTION_DWELL)
            offset=MOTION_COUNTS-motion_offset(h->profile,k-ramp-MOTION_DWELL+1);
    }
    return (int32_t)((int64_t)h->ref+h->direction*(int64_t)offset);
}
int32_t hold_target(const Hold *h)
{
    if(h->brake_tick) return h->stop_target;
    if(!h->direction || h->stage!=H_HOLD) return h->ref;
    return profile_target(h,h->hold_cycles);
}

/* Advance the original quintic clock at linearly decreasing rate.
 * Round integral(t) = t - t*t/(2*N). Clamp at the current ramp end
 * so a STOP during dwell never starts or reverses motion. */
static void brake_next(Hold *h,uint32_t now)
{
    if(h->brake_tick==BRAKE_TOTAL) {
        h->session_hold_cycles=0;
        stage(h,H_SESSION_HOLD,now);
        return;
    }
    uint32_t t=++h->brake_tick;
    if(t>BRAKE_TICKS) return;
    uint32_t k=h->hold_cycles;
    uint32_t advance=(2u*BRAKE_TICKS*t-t*t+BRAKE_TICKS)/(2u*BRAKE_TICKS);
    uint32_t span=MOTION_DWELL+MOTION_QUINTIC_RAMP;
    uint32_t end=k<span?span:2u*span;
    if(k%span<MOTION_DWELL) advance=0;
    if(k>=end) advance=0;
    else if(advance>=end-k) advance=end-k-1u;
    h->stop_target=profile_target(h,k+advance);
}

static uint8_t supervision(const Hold *h)
{
    if(!h->direction || h->stage!=H_HOLD) return SUP_STANDSTILL;
    if(h->brake_tick) {
        uint32_t span=MOTION_DWELL+MOTION_QUINTIC_RAMP;
        if(h->hold_cycles>=2u*span || h->hold_cycles<MOTION_DWELL ||
           (h->hold_cycles>=span+MOTION_DWELL-MOTION_SETTLE &&
            h->hold_cycles<span+MOTION_DWELL)) return SUP_STANDSTILL;
        if(h->brake_tick>BRAKE_TOTAL-MOTION_SETTLE) return SUP_STANDSTILL;
        if(h->brake_tick>BRAKE_TICKS) return SUP_SETTLING;
        if(h->hold_cycles%span<MOTION_DWELL) return SUP_SETTLING;
        return SUP_MOVING;
    }
    uint32_t k=h->hold_cycles, ramp=motion_ramp(h);
    if(k<MOTION_DWELL) return SUP_STANDSTILL;
    if((k>=MOTION_DWELL+ramp && k<2u*MOTION_DWELL+ramp) ||
       k>=2u*MOTION_DWELL+2u*ramp) {
        if((k>=2u*MOTION_DWELL+ramp-MOTION_SETTLE && k<2u*MOTION_DWELL+ramp) ||
           k>=motion_cycles(h)-MOTION_SETTLE) return SUP_STANDSTILL;
        return SUP_SETTLING;
    }
    return SUP_MOVING;
}
static uint8_t feedback_error(Hold *h,uint64_t error)
{
    if(error>HOLD_DRIFT_COUNTS) return FOLLOW;
    /* Only correlated consecutive TPDO2 samples enter the window. No
     * filtering of hard-limit violations; absolute travel catches oscillation. */
    if(h->direction) {
        uint32_t cap=h->sample_supervision==SUP_STANDSTILL?
                     MOTION_STANDSTILL_STEP_COUNTS:MOTION_MAX_STEP_COUNTS;
        if(h->sample_delta>cap) return POSITION_RATE;
        h->rate_sum-=h->rate_ring[h->rate_at];
        h->rate_ring[h->rate_at]=(uint8_t)h->sample_delta;
        h->rate_sum+=(uint16_t)h->sample_delta;
        h->rate_at=(h->rate_at+1u)%MOTION_WINDOW_SAMPLES;
        if(h->rate_n<MOTION_WINDOW_SAMPLES) h->rate_n++;
        if(h->rate_n==MOTION_WINDOW_SAMPLES && h->rate_sum>MOTION_WINDOW_COUNTS) return SUSTAINED_RATE;
    }
    int32_t ceiling=h->sample_supervision==SUP_STANDSTILL?HOLD_VELOCITY_RAW:MOTION_VELOCITY_RAW;
    if(llabs((int64_t)h->velocity)>ceiling) return VELOCITY_LIMIT;
    if(h->direction && h->stage==H_HOLD && h->sample_supervision==SUP_STANDSTILL) {
        uint32_t k=h->hold_cycles;
        if((h->brake_tick || k>=MOTION_DWELL-MOTION_SETTLE) && error>MOTION_ENDPOINT_ERROR) return SETTLING_ERROR;
    }
    if(h->stage==H_SESSION_HOLD && error>MOTION_ENDPOINT_ERROR) return SETTLING_ERROR;
    /* Stall only when moving with appreciable error in a consistent
     * direction. Require net progress toward the target, not jitter. */
    if(h->direction && h->sample_supervision==SUP_MOVING && error>MOTION_ENDPOINT_ERROR) {
        int8_t sign=h->sample_target>h->position?1:-1;
        if(sign!=h->progress_sign) {
            h->progress_sign=sign;h->progress_anchor=h->position;h->progress_age=0;
        } else if(sign*((int64_t)h->position-h->progress_anchor)>=MOTION_PROGRESS_COUNTS) {
            h->progress_anchor=h->position;h->progress_age=0;
        } else if(++h->progress_age>=MOTION_PROGRESS_CYCLES) return NO_PROGRESS;
    } else {h->progress_sign=0;h->progress_age=0;}
    return OK;
}
static uint16_t state(uint16_t sw) { return sw & 0x6f; }
/* Only classify the release after both PDOs from the same SYNC.
 * No change to guards before the drive reports exactly switch-on disabled. */
static bool release_pair(const Hold *h)
{
    return h->direction && (h->stage==H_VOLTAGE || h->stage==H_POST_DISABLE);
}
static void position_sample(Hold *h,int32_t q,int32_t v)
{
    h->sample_delta=h->sample_cycle?(uint32_t)llabs((int64_t)q-h->position):0;
    h->position=q;h->velocity=v;
    h->sample_cycle=h->cycles;h->sample_target=hold_target(h);
    h->sample_stage=h->stage;h->sample_supervision=supervision(h);
    uint32_t error=(uint32_t)llabs((int64_t)q-h->sample_target);
    if(release_pair(h) && state(h->sw)==0x40) {
        bool first=!h->disabled_observed;
        h->sample_supervision=SUP_PASSIVE;
        if(first) {h->disabled_observed=true;h->released_q=q;}
        uint32_t drift=(uint32_t)llabs((int64_t)q-h->pre_disable_q);
        uint32_t vel=(uint32_t)llabs((int64_t)v);
        if(drift>h->post_peak_drift) h->post_peak_drift=drift;
        if(h->sample_delta>h->post_peak_step) h->post_peak_step=h->sample_delta;
        if(vel>h->post_peak_velocity) h->post_peak_velocity=vel;
        /* Saturating accumulation: even INT32_MIN/MAX jumps fail closed. */
        if(UINT32_MAX-h->post_travel<h->sample_delta) h->post_travel=UINT32_MAX;
        else h->post_travel+=h->sample_delta;
        if(first && (h->sample_delta>MOTION_STANDSTILL_STEP_COUNTS || vel>HOLD_VELOCITY_RAW))
            h->release_warning=true;
        if(!first) {
            h->post_samples++;
            if(h->sample_delta<=2 && vel<=HOLD_VELOCITY_RAW) h->post_stable++;
            else h->post_stable=0;
        }
        if(drift>POST_DRIFT_COUNTS || error>POST_DRIFT_COUNTS ||
           h->sample_delta>(first?POST_DRIFT_COUNTS:MOTION_STANDSTILL_STEP_COUNTS) ||
           vel>MOTION_VELOCITY_RAW || h->post_travel>POST_TRAVEL_COUNTS)
            hold_fail(h,POST_RELEASE);
        return;
    }
    if(h->stage==H_POST_DISABLE) {hold_fail(h,DRIVE);return;}
    if(h->sample_delta>h->peak_delta) h->peak_delta=h->sample_delta;
    if(error>h->peak_tracking) h->peak_tracking=error;
    if(h->stage==H_SESSION_HOLD && error>h->session_peak_hold_error) h->session_peak_hold_error=error;
    uint8_t cause=feedback_error(h,error);
    if(cause!=OK) hold_fail(h,cause);
}
static uint8_t other_mask(const Hold *h) { return ALL_AXES & ~(1u<<(h->node-1)); }
static bool disabled(uint16_t sw) { return (sw & 0x4f)==0x40; }
/* Statusword only on non-selected nodes; never write or start them. */
static void guard_fault(Hold *h,uint8_t node,uint8_t error)
{
    h->guard_fault_node=node;
    hold_fail(h,error);
}
static void guard_send(Hold *h,uint32_t now,HoldSend send)
{
    do {h->guard_node=h->guard_node%AXES+1;} while(h->guard_node==h->node);
    Frame f={.id=0x600+h->guard_node,.len=8,.d={0x40,0x41,0x60,0,0,0,0,0}};
    h->guard_pending=true;h->guard_sent_at=now;
    if(!send(&f,1)) guard_fault(h,h->guard_node,BUS);
}
static void guard_response(Hold *h,const Frame *f,uint32_t now)
{
    if(!h->guard_pending || f->id!=0x580u+h->guard_node) return;
    if(f->len!=8 || getle(f->d+1,2)!=0x6041 || f->d[3]!=0) return;
    if(now-h->guard_sent_at>=HOLD_GUARD_TIMEOUT_MS) {
        guard_fault(h,h->guard_node,TIMEOUT);return;
    }
    h->guard_pending=false;
    if(f->d[0]!=0x4b) {
        if(f->d[0]==0x80) h->abort_code=getle(f->d+4,4);
        guard_fault(h,h->guard_node,f->d[0]==0x80?SDO_ABORT:MODE_ERROR);return;
    }
    unsigned j=h->guard_node-1;
    h->guard_sw[j]=getle(f->d+4,2);
    if(!disabled(h->guard_sw[j])) {guard_fault(h,h->guard_node,DRIVE);return;}
    h->guard_at[j]=now;h->guard_mask|=1u<<j;h->guard_reads++;
}


uint8_t hold_admission(const Hold *h,const Scan *s,uint32_t now,bool configured,
                       bool permit,uint8_t live,uint8_t preop,bool bus_fault,
                       bool tx_idle,bool master_idle)
{
    if(!configured) return HA_LOCKED;
    if(h->stage!=H_IDLE) return HA_PREVIOUS;
    if(bus_fault) return HA_BUS;
    if(!master_idle) return HA_NOT_IDLE;
    if(s->state==SCAN_ABORTED) return HA_SCAN_ABORTED;
    if(s->state==SCAN_RUNNING || s->pending) return HA_SCAN_RUNNING;
    if(s->state==SCAN_DONE) {
        /* DONE alone is not sufficient: a scan can finish with SDO errors. */
        if(scan_ok_count(s)!=AXES*SCAN_OBJECTS) return HA_SCAN_ERRORS;
        if(now-s->completed_at<HOLD_SCAN_QUIET_MS) return HA_SCAN_QUIET;
    } else if(s->state!=SCAN_IDLE) return HA_SCAN_UNKNOWN;
    if(!tx_idle) return HA_TX_BUSY;
    if(live!=ALL_AXES) return HA_HEARTBEAT;
    if(preop!=ALL_AXES) return HA_PREOP;
    if(!permit) return HA_PERMIT;
    return HA_READY;
}
uint8_t hold_admission_status(uint8_t reason)
{
    switch(reason) {
    case HA_READY: return OK;
    case HA_LOCKED: case HA_SCAN_ABORTED: case HA_SCAN_ERRORS: case HA_SCAN_UNKNOWN: return LOCKED;
    case HA_PREVIOUS: case HA_SCAN_RUNNING: case HA_SCAN_QUIET: case HA_TX_BUSY: case HA_NOT_IDLE: return BUSY;
    case HA_BUS: return BUS;
    default: return INTERLOCK;
    }
}

uint8_t hold_start(Hold *h, uint8_t node, uint8_t seq, uint32_t now)
{
    if (node < 1 || node > AXES) return INVALID;
    if (h->stage != H_IDLE) return BUSY; /* one run per boot, even after failure */
    *h = (Hold){.stage=H_CHECK, .node=node, .seq=seq, .started=now,
                .stage_at=now, .last_keep=now, .guard_sent_at=now-HOLD_GUARD_INTERVAL_MS};
    return OK;
}
uint8_t motion_start(Hold *h,uint8_t node,uint8_t seq,uint32_t now,int8_t direction)
{
    return motion_start_profile(h,node,seq,now,direction,PROFILE_LINEAR);
}
uint8_t motion_start_profile(Hold *h,uint8_t node,uint8_t seq,uint32_t now,int8_t direction,uint8_t profile)
{
    if((direction!=1 && direction!=-1) || profile>PROFILE_QUINTIC) return INVALID;
    uint8_t ret=hold_start(h,node,seq,now);
    if(ret==OK) {h->direction=direction;h->profile=profile;}
    return ret;
}
uint8_t session_start(Hold *h,uint8_t node,uint8_t seq,uint32_t now,int8_t direction)
{
    uint8_t ret=motion_start_profile(h,node,seq,now,direction,PROFILE_QUINTIC);
    if(ret==OK) h->session=true;
    return ret;
}
uint8_t session_action(Hold *h,uint8_t action,uint8_t seq,uint32_t now)
{
    if(!h->session || !hold_active(h)) return LOCKED;
    if(now-h->last_keep>=HOLD_KEEP_MS) return INTERLOCK;
    if(action==SESSION_BRAKE) {
        if(h->stage!=H_HOLD || h->profile!=PROFILE_QUINTIC || !h->cycle_pending ||
           h->session_stopped || h->stop || h->session_off || state(h->sw)!=0x27)
            return INTERLOCK;
        if(seq!=(uint8_t)(h->seq+1)) return SEQUENCE;
        /* Do not reinterpret the TPDO already in flight. */
        h->brake_requested=true;
        h->session_stopped=true;
        h->seq=seq;h->last_keep=now;
        return OK;
    }
    /* STOP outside the stationary session hold remains a latched abort.
     * BRAK is separately sequenced and never used for fault recovery. */
    if(action==SESSION_STOP && (h->stage!=H_SESSION_HOLD || h->session_off)) {
        h->stop=true;return OK;
    }
    if(h->stage!=H_SESSION_HOLD || h->session_off) return INTERLOCK;
    if(seq!=(uint8_t)(h->seq+1)) return SEQUENCE;
    if(action==SESSION_STOP) {
        h->session_next=false;h->session_stopped=true;
    } else {
        if(h->session_hold_cycles<SESSION_MIN_HOLD || h->session_next ||
           (h->sw&0x6f)!=0x27 || llabs((int64_t)h->position-hold_target(h))>MOTION_ENDPOINT_ERROR)
            return INTERLOCK;
        if(action==SESSION_NEXT) {
            if(h->session_stopped || h->session_completed>=(h->continuous?CONT_MAX_PROFILES:SESSION_MAX_PROFILES) ||
               !motion_reference_ok(h->node,h->ref,h->direction)) return LOCKED;
            /* Budget for a full round trip, minimum hold and shutdown.
             * A late NEXT must not start a move just before session expiry. */
            if(h->continuous && now-h->started >= CONT_TIMEOUT_MS-
               (MOTION_QUINTIC_CYCLES+SESSION_MIN_HOLD+POST_CYCLES)*10u-3000u)
                return TIMEOUT;
            h->session_next=true;
        } else if(action==SESSION_OFF) {
            if(!h->session_stopped) return INTERLOCK;
            h->session_off=true;
        } else return INVALID;
    }
    h->seq=seq;h->last_keep=now;
    return OK;
}
uint8_t hold_keep(Hold *h, uint8_t seq, uint32_t now)
{
    if (!hold_active(h)) return LOCKED;
    if (now-h->last_keep>=HOLD_KEEP_MS) return INTERLOCK;
    if (seq != (uint8_t)(h->seq+1)) return SEQUENCE;
    h->seq=seq; h->last_keep=now;
    return OK;
}
void hold_fail(Hold *h, uint8_t error)
{
    if (!hold_active(h)) return;
    h->error=error; h->stage=H_FAIL; h->recovery=h->touched?R_WAIT_TX:R_NOT_TOUCHED; h->pending=false; h->cycle_pending=false; h->guard_pending=false;
}

/* Verify the T03 EDS mapping and relevant limits again on the selected drive. */
bool hold_preflight_value(uint8_t node, unsigned o, uint32_t v)
{
    if (node<1 || node>AXES || o>=SCAN_OBJECTS) return false;
    const ScanObject *p=&scan_objects[o];
    switch (p->index) {
    case 0x1000: return v==402;
    case 0x1017: return v==1000;
    case 0x6041: return (v&0x4f)==0x40;
    case 0x606c: return v==0;
    case 0x60c2: return p->sub==2 ? v==0xfd : v>=1 && v<=100;
    case 0x2002: return v==limits[node-1].rpm;
    case 0x1400: case 0x1401: case 0x1402:
        return v==(p->sub==1 ? 0x200u+0x100u*(p->index-0x1400u)+node : 255u);
    case 0x1800: case 0x1801:
        return v==(p->sub==1 ? 0x180u+0x100u*(p->index-0x1800u)+node : 1u);
    case 0x1600: return v==(p->sub==0 ? 1u : 0x60400010u);
    case 0x1601: return v==(p->sub==0 ? 2u : p->sub==1 ? 0x607a0020u : 0x60400010u);
    case 0x1602: return v==(p->sub==0 ? 1u : 0x60ff0020u);
    case 0x1a00: return v==(p->sub==0 ? 2u : p->sub==1 ? 0x60410010u : 0x60610008u);
    case 0x1a01: return v==(p->sub==0 ? 2u : p->sub==1 ? 0x60640020u : 0x606c0020u);
    default: return true; /* identity, initial mode, initial position observed */
    }
}
static void sdo(Hold *h,uint16_t idx,uint8_t sub,uint8_t size,bool wr,uint32_t v,uint32_t now,HoldSend send)
{
    Frame f={.id=0x600+h->node,.len=8,.d={wr ? 0x23+4*(4-size) : 0x40}};
    putle(f.d+1,idx,2); f.d[3]=sub;
    if(wr) { putle(f.d+4,v,size); h->touched=true; }
    h->index=idx; h->sub=sub; h->expected=wr?0x60:0x43+4*(4-size);
    h->pending=true; h->sent_at=now;
    if(!send(&f,1)) hold_fail(h,BUS);
}
static void response(Hold *h,const Frame *f,uint32_t now)
{
    if(!h->pending || f->len!=8 || now-h->sent_at>=100 ||
       getle(f->d+1,2)!=h->index || f->d[3]!=h->sub) return;
    h->pending=false;
    if(f->d[0]==0x80) { h->abort_code=getle(f->d+4,4); hold_fail(h,SDO_ABORT); return; }
    if(f->d[0]!=h->expected) { hold_fail(h,MODE_ERROR); return; }
    uint32_t v=h->expected==0x60?0:getle(f->d+4,4-((h->expected>>2)&3));
    /* getle width for 0x43 (4), 0x47 (3), 0x4b (2), 0x4f (1). */
    if(h->stage==H_CHECK) {
        if(!hold_preflight_value(h->node,h->check,v)) { hold_fail(h,MODE_ERROR); return; }
        if(++h->check==SCAN_OBJECTS) stage(h,H_CHECK_STATUS,now);
        return;
    }
    switch(h->stage) {
    case H_MODE_R: if(v!=8) { hold_fail(h,MODE_ERROR); return; } break;
    case H_PERIOD_R: if(v!=10) { hold_fail(h,MODE_ERROR); return; } break;
    case H_EXP_R: if(v!=0xfd) { hold_fail(h,MODE_ERROR); return; } break;
    case H_POS_R: {
        unsigned j=h->node-1;
        int32_t q=(int32_t)v;
        int32_t lo=counts(j,limits[j].min_cd), hi=counts(j,limits[j].max_cd);
        if(q<(lo<hi?lo:hi)||q>(lo>hi?lo:hi)) {hold_fail(h,LIMIT); return;}
        if(h->direction && !motion_reference_ok(h->node,q,h->direction)) {hold_fail(h,LIMIT);return;}
        h->position=h->ref=q; break;
    }
    case H_VEL_R: if(v!=0) {hold_fail(h,FOLLOW); return;} break;
    case H_SEED_R: if((int32_t)v!=h->ref) {hold_fail(h,FOLLOW); return;} break;
    case H_CHECK_STATUS: case H_STATUS_R: if((v&0x4f)!=0x40) {hold_fail(h,DRIVE); return;} break;
    default: break;
    }
    stage(h,h->stage+1,now);
}
static bool foreign(const Frame *f)
{
    return f->id==0 || f->id==0x80 || (f->id>=0x601 && f->id<=0x606) ||
           (f->id>=0x201 && f->id<=0x206) || (f->id>=0x301 && f->id<=0x306) ||
           (f->id>=0x401 && f->id<=0x406);
}
static void recovery_rx(Hold *h,const Frame *f,uint32_t now)
{
    if(foreign(f)) {
        if(h->recovery!=R_NONE && h->recovery!=R_NOT_TOUCHED) h->recovery=R_UNCONFIRMED;
        return;
    }
    if(!h->recovery_clock_started || now-h->recovery_started>=RECOVERY_TIMEOUT_MS ||
       f->id!=0x580u+h->node || f->len!=8 || f->d[3]!=0) return;
    uint16_t idx=getle(f->d+1,2);
    if(h->recovery==R_WAIT_ACK && idx==0x6040) {
        h->recovery=f->d[0]==0x60?R_WAIT_READ:R_UNCONFIRMED;
        h->recovery_at=now;
    } else if(h->recovery==R_WAIT_STATUS && idx==0x6041) {
        if(f->d[0]==0x4b) {
            h->recovery_sw=getle(f->d+4,2);h->recovery_sw_valid=true;
            h->recovery=disabled(h->recovery_sw)?R_CONFIRMED:R_UNCONFIRMED;
        } else h->recovery=R_UNCONFIRMED;
    }
}
void hold_rx(Hold *h,const Frame *f,uint32_t now,uint32_t sync_count)
{
    if(h->stage==H_FAIL) {recovery_rx(h,f,now);return;}
    if(!hold_active(h)) return;
    /* Normal FDCAN mode has no local TX loopback. Foreign NMT/SYNC,
     * standard RPDOs or SDO requests indicate a competing master. */
    if(foreign(f)) {hold_fail(h,INTERLOCK);return;}
    if(f->id==0x580u+h->node) {response(h,f,now);return;}
    if(f->id>=0x581 && f->id<=0x586) {guard_response(h,f,now);return;}
    /* Other nodes must remain pre-operational; any unsolicited TPDO is unexpected. */
    for(uint8_t n=1;n<=AXES;n++) if(n!=h->node) {
        if((f->id==0x180u+n || f->id==0x280u+n) ||
           (f->id==0x80u+n && f->len==8 && getle(f->d,2))) {
            guard_fault(h,n,DRIVE);return;
        }
        if(f->id==0x700u+n && (f->len!=1 || f->d[0]!=127)) {
            guard_fault(h,n,DRIVE);return;
        }
    }
    if(f->id==0x80u+h->node && f->len==8 && getle(f->d,2)) {
        h->emcy=getle(f->d,2);hold_fail(h,DRIVE);return;
    }
    if(!h->cycle_pending || sync_count!=h->sync_expected) return;
    if(f->id==0x180u+h->node) {
        if(f->len!=3 || (h->seen&1)) {hold_fail(h,FEEDBACK);return;}
        h->sw=getle(f->d,2);h->mode=f->d[2];h->seen|=1;
        if((h->sw&8)||h->mode!=8) hold_fail(h,DRIVE);
    } else if(f->id==0x280u+h->node) {
        if(f->len!=8 || (h->seen&2)) {hold_fail(h,FEEDBACK);return;}
        int32_t q=(int32_t)getle(f->d,4),v=(int32_t)getle(f->d+4,4);
        h->seen|=2;
        if(release_pair(h)) {h->pair_q=q;h->pair_v=v;}
        else position_sample(h,q,v);
    }
    if(hold_active(h) && release_pair(h) && h->seen==3 &&
       (f->id==0x180u+h->node || f->id==0x280u+h->node))
        position_sample(h,h->pair_q,h->pair_v);
}
static uint16_t cw_for(uint8_t st)
{
    switch(st) {
    case H_SHUT: case H_READY:return 6;
    case H_SWITCH: case H_DISABLE:return 7;
    case H_ENABLE: case H_HOLD: case H_SESSION_HOLD:return 15;
    default:return 0;
    }
}
/* Second gate: selected node and exactly the internally scheduled target. */
bool hold_tx_allowed(const Hold *h,const Frame *f,unsigned n)
{
    if(h->node<1||h->node>AXES) return false;
    if(n==2 && ((h->stage>=H_SHUT && h->stage<=H_VOLTAGE) || (h->session && h->stage==H_SESSION_HOLD)))
        return f[0].id==0x300u+h->node && f[0].len==6 && (int32_t)getle(f[0].d,4)==hold_target(h) &&
            (!h->direction || (h->profile<=PROFILE_QUINTIC &&
              motion_reference_ok(h->node,h->ref,h->direction) &&
              (!h->sample_cycle || llabs((int64_t)hold_target(h)-h->sample_target)<=1))) &&
            getle(f[0].d+4,2)==cw_for(h->stage) && f[1].id==0x80 && f[1].len==0;
    if(n!=1) return false;
    if(f->id==0x80) return h->stage==H_POST_DISABLE && h->disabled_observed &&
        state(h->sw)==0x40 && h->cycle_pending && h->seen==0 && f->len==0;
    if(f->id==0 && f->len==2 && f->d[1]==h->node)
        return (f->d[0]==1 && h->stage==H_NMT_START)||(f->d[0]==0x80 && h->stage==H_NMT_PREOP);
    if(f->id!=0x600u+h->node) {
        return hold_active(h) && h->guard_pending && h->guard_node>=1 &&
               h->guard_node<=AXES && h->guard_node!=h->node &&
               f->id==0x600u+h->guard_node && f->len==8 &&
               f->d[0]==0x40 && getle(f->d+1,2)==0x6041 && f->d[3]==0 &&
               getle(f->d+4,4)==0;
    }
    if(f->len!=8) return false;
    uint32_t v=getle(f->d+4,4); uint16_t idx=getle(f->d+1,2);
    if(h->stage==H_FAIL)
        return h->touched && f->d[3]==0 && v==0 &&
            ((h->recovery==R_WAIT_ACK && f->d[0]==0x2b && idx==0x6040) ||
             (h->recovery==R_WAIT_STATUS && f->d[0]==0x40 && idx==0x6041));
    if(f->d[0]==0x40 && v==0 && h->pending && idx==h->index && f->d[3]==h->sub)
        return scan_read_frame(f)||(h->stage==H_SEED_R && idx==0x607a && f->d[3]==0);
    return (h->stage==H_MODE_W && idx==0x6060 && f->d[3]==0 && f->d[0]==0x2f && v==8) ||
           (h->stage==H_PERIOD_W && idx==0x60c2 && f->d[3]==1 && f->d[0]==0x2f && v==10) ||
           (h->stage==H_SEED_W && idx==0x607a && f->d[3]==0 && f->d[0]==0x23 && (int32_t)v==h->ref);
}
static void cyclic(Hold *h,uint32_t now,uint32_t sync_count,HoldSend send)
{
    if(h->cycle_pending) {
        uint32_t dt=now-h->last_cycle;
        if(dt<10) return;
        if(dt!=10) {hold_fail(h,LATE);return;}
        if(sync_count!=h->sync_expected||h->seen!=3) {hold_fail(h,FEEDBACK);return;}
        h->cycle_pending=false;
        uint16_t sw=state(h->sw);
        switch(h->stage) {
        case H_SHUT: if(sw==0x21) stage(h,H_SWITCH,now); else if(sw!=0x40) hold_fail(h,DRIVE);break;
        case H_SWITCH: if(sw==0x23) stage(h,H_ENABLE,now); else if(sw!=0x21) hold_fail(h,DRIVE);break;
        case H_ENABLE: if(sw==0x27) stage(h,H_HOLD,now); else if(sw!=0x23) hold_fail(h,DRIVE);break;
        case H_HOLD:
            if(sw!=0x27) {hold_fail(h,DRIVE);break;}
            if(h->brake_requested) {brake_next(h,now);break;}
            if(++h->hold_cycles>=(h->direction?motion_cycles(h):HOLD_CYCLES) || h->stop) {
                h->profile_complete=h->direction && h->hold_cycles==motion_cycles(h);
                if(h->session && h->profile_complete) {
                    h->session_completed++;h->session_hold_cycles=0;
                    stage(h,H_SESSION_HOLD,now);
                } else stage(h,H_DISABLE,now);
            }
            break;
        case H_SESSION_HOLD:
            if(!h->session || sw!=0x27) {hold_fail(h,DRIVE);break;}
            h->session_total_hold++;
            if(++h->session_hold_cycles==SESSION_MIN_HOLD) h->session_holds++;
            if(h->session_off) stage(h,H_DISABLE,now);
            else if(h->session_next) {
                h->session_next=false;h->profile_complete=false;h->hold_cycles=0;
                stage(h,H_HOLD,now);
            } else if(h->session_hold_cycles>=(h->continuous?CONT_MAX_HOLD:SESSION_MAX_HOLD)) hold_fail(h,TIMEOUT);
            break;
        case H_DISABLE: if(sw==0x23) stage(h,H_READY,now); else if(sw!=0x27) hold_fail(h,DRIVE);break;
        case H_READY: if(sw==0x21) stage(h,H_VOLTAGE,now); else if(sw!=0x23) hold_fail(h,DRIVE);break;
        case H_VOLTAGE:
            if(sw==0x40) stage(h,h->direction?H_POST_DISABLE:H_NMT_PREOP,now);
            else if(sw!=0x21) hold_fail(h,DRIVE);
            break;
        case H_POST_DISABLE:
            if(sw!=0x40) hold_fail(h,DRIVE);
            else if(h->post_samples==POST_CYCLES) {
                if(h->post_stable<POST_STABLE_CYCLES) hold_fail(h,POST_UNSTABLE);
                else stage(h,H_NMT_PREOP,now);
            }
            break;
        default:break;
        }
    }
    if(!cyclic_stage(h)) return;
    if(h->stage!=H_HOLD && h->stage!=H_SESSION_HOLD && now-h->stage_at>=(h->stage==H_POST_DISABLE?POST_CYCLES*10u+10u:100u)) {hold_fail(h,TIMEOUT);return;}
    Frame f[2]={{.id=0x300+h->node,.len=6},{.id=0x80,.len=0}};
    putle(f[0].d,(uint32_t)hold_target(h),4);putle(f[0].d+4,cw_for(h->stage),2);
    if(h->stage==H_VOLTAGE && h->direction) h->pre_disable_q=h->position;
    h->sync_expected=sync_count+1;h->seen=0;h->last_cycle=now;
    h->cycle_pending=true;h->cycles++;
    if(!(h->stage==H_POST_DISABLE?send(f+1,1):send(f,2))) hold_fail(h,BUS);
}
void hold_tick(Hold *h,uint32_t now,bool permit,uint8_t live,uint8_t preop,uint8_t nmt,bool bus_fault,bool tx_idle,
               uint32_t sync_count,HoldSend send)
{
    if(hold_active(h)) {
        if(bus_fault) hold_fail(h,BUS);
        else if(!permit || now-h->last_keep>=HOLD_KEEP_MS) hold_fail(h,INTERLOCK);
        else if(h->session && now-h->started>=(h->continuous?CONT_TIMEOUT_MS:SESSION_TIMEOUT_MS)) hold_fail(h,TIMEOUT);
        else if(live!=ALL_AXES) {
            for(uint8_t n=1;n<=AXES;n++) if(!(live&(1u<<(n-1)))) {
                guard_fault(h,n,FEEDBACK);break;
            }
        }
        else if((preop&other_mask(h))!=other_mask(h)) {
            for(uint8_t n=1;n<=AXES;n++) if(n!=h->node && !(preop&(1u<<(n-1)))) {
                guard_fault(h,n,DRIVE);break;
            }
        }
        else if(h->stage<=H_NMT_START && nmt!=127) hold_fail(h,DRIVE);
        else if(((h->stage>=H_SHUT && h->stage<=H_NMT_PREOP)||h->stage==H_POST_DISABLE||h->stage==H_SESSION_HOLD) && nmt!=5) hold_fail(h,DRIVE);
        else if(h->stop && (h->direction || h->stage<H_HOLD)) hold_fail(h,INTERLOCK);
        if(h->stage==H_FAIL) return; /* owner cancels queued traffic before next tick */
    }
    if(h->stage==H_FAIL) {
        if(h->recovery==R_NONE || h->recovery>=R_CONFIRMED) return;
        if(!h->recovery_clock_started) {
            h->recovery_clock_started=true;h->recovery_started=now;
        }
        if(bus_fault || now-h->recovery_started>=RECOVERY_TIMEOUT_MS) {
            h->recovery=R_UNCONFIRMED;return;
        }
        if(h->recovery==R_WAIT_TX && tx_idle) {
            Frame f={.id=0x600+h->node,.len=8,.d={0x2b,0x40,0x60,0,0,0,0,0}};
            h->recovery=R_WAIT_ACK;h->emergency_attempted=true;
            h->emergency_queued=send(&f,1);
            if(!h->emergency_queued) h->recovery=R_UNCONFIRMED;
        } else if(h->recovery==R_WAIT_READ && tx_idle && now-h->recovery_at>=RECOVERY_SETTLE_MS) {
            Frame f={.id=0x600+h->node,.len=8,.d={0x40,0x41,0x60,0,0,0,0,0}};
            h->recovery=R_WAIT_STATUS;
            if(!send(&f,1)) h->recovery=R_UNCONFIRMED;
        }
        return;
    }
    if(!hold_active(h)) return;
    if(h->guard_pending && now-h->guard_sent_at>=HOLD_GUARD_TIMEOUT_MS) {
        guard_fault(h,h->guard_node,TIMEOUT);return;
    }
    for(uint8_t n=1;n<=AXES;n++) if(n!=h->node && (h->guard_mask&(1u<<(n-1))) &&
        now-h->guard_at[n-1]>=HOLD_GUARD_MAX_AGE_MS) {
        guard_fault(h,n,FEEDBACK);return;
    }
    if(h->pending) {if(now-h->sent_at>=100) hold_fail(h,TIMEOUT);return;}
    if(h->stage<=H_NMT_START && now-h->started>5000) {hold_fail(h,TIMEOUT);return;}
    /* Initial guard checks must finish before any selected-node SDO or write.
     * During cyclic control, only use a spare slot after both PDOs have arrived,
     * at +3..4 ms, leave >=6 ms before the next RPDO; guard age and timeout unchanged. */
    bool cyclic_now=cyclic_stage(h);
    bool initial=h->guard_mask!=other_mask(h);
    bool due=now-h->guard_sent_at>=HOLD_GUARD_INTERVAL_MS;
    if(cyclic_now) {
        uint32_t offset=now-h->last_cycle;
        if(!h->guard_pending && due && tx_idle && h->cycle_pending && h->seen==3 &&
            offset>=HOLD_GUARD_SLOT_FIRST_MS && offset<=HOLD_GUARD_SLOT_LAST_MS) {guard_send(h,now,send);return;}
    } else {
        if(h->guard_pending) return;
        if(due && tx_idle) {guard_send(h,now,send);return;}
        if(initial) return;
    }
    switch(h->stage) {
    case H_CHECK: {
        const ScanObject *o=&scan_objects[h->check];sdo(h,o->index,o->sub,o->size,false,0,now,send);break;
    }
    case H_CHECK_STATUS:sdo(h,0x6041,0,2,false,0,now,send);break;
    case H_MODE_W:sdo(h,0x6060,0,1,true,8,now,send);break;
    case H_MODE_R:sdo(h,0x6061,0,1,false,0,now,send);break;
    case H_PERIOD_W:sdo(h,0x60c2,1,1,true,10,now,send);break;
    case H_PERIOD_R:sdo(h,0x60c2,1,1,false,0,now,send);break;
    case H_EXP_R:sdo(h,0x60c2,2,1,false,0,now,send);break;
    case H_POS_R:sdo(h,0x6064,0,4,false,0,now,send);break;
    case H_VEL_R:sdo(h,0x606c,0,4,false,0,now,send);break;
    case H_SEED_W:sdo(h,0x607a,0,4,true,(uint32_t)h->ref,now,send);break;
    case H_SEED_R:sdo(h,0x607a,0,4,false,0,now,send);break;
    case H_STATUS_R:sdo(h,0x6041,0,2,false,0,now,send);break;
    case H_NMT_START:case H_NMT_PREOP:{
        Frame f={.id=0,.len=2,.d={h->stage==H_NMT_START?1:0x80,h->node}};
        if(!send(&f,1)) hold_fail(h,BUS);else stage(h,h->stage+1,now);
        break;
    }
    case H_WAIT_OPERATIONAL:case H_WAIT_PREOP:
        if(nmt==(h->stage==H_WAIT_OPERATIONAL?5:127)) stage(h,h->stage==H_WAIT_OPERATIONAL?H_SHUT:H_DONE,now);
        else if(now-h->stage_at>=1800) hold_fail(h,TIMEOUT);
        break;
    default:cyclic(h,now,sync_count,send);break;
    }
}
