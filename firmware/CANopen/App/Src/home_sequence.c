#include "home_sequence.h"
#include <limits.h>
#include <string.h>

/* Old home_seq.c / robot.c: offset at 1 joint RPM, acceleration from joint
 * limit; motor RPM and RPM/s are physical units, NOT PP OD ramp units. */
const HomeLegacy home_legacy[AXES]={
    {-15000,60000,50,500},{33000,60000,50,500},{28000,60000,50,750},
    {-23850,45000,30,600},{8925,30000,15,450},{-8775,30000,15,450}
};
const uint8_t home_order[AXES]={3,5,1,0,2,4};
static int64_t distance(int32_t a,int32_t b)
{
    int64_t d=(int64_t)a-b;return d<0?-d:d;
}
/* Call only after validating scale and axis. Round once in motor units. */
static int64_t offset_delta(const HomeAxisConfig *c,unsigned j)
{
    int64_t n=(int64_t)home_legacy[j].offset_motor_cd*c->counts_per_motor_rev*c->motor_sign;
    return (n+(n<0?-18000:18000))/36000;
}
static bool axis_config(const HomeAxisConfig *c,unsigned j)
{
    if(!(c && j<AXES && c->counts_per_motor_rev &&
        (uint64_t)c->counts_per_motor_rev*limits[j].gear<=INT32_MAX &&
        (c->motor_sign==1 || c->motor_sign==-1) && c->method==-4 &&
        c->drive_timeout_ms && c->drive_timeout_ms<=home_legacy[j].host_timeout_ms &&
        c->offset_lo<c->offset_hi && c->settle_counts && c->settle_counts<=4)) return false;
    /* Reject unresolvable or impossible offsets before any search intent. */
    int64_t delta=offset_delta(c,j);
    int64_t span=delta<0?-delta:delta;
    return span>c->settle_counts && span<=(int64_t)c->offset_hi-c->offset_lo;
}
bool home_offset_target(const HomeAxisConfig *c,unsigned j,int32_t at,int32_t *target)
{
    if(!target || !axis_config(c,j) || at<c->offset_lo || at>c->offset_hi) return false;
    int64_t t=(int64_t)at+offset_delta(c,j);
    if(t<c->offset_lo || t>c->offset_hi) return false;
    *target=(int32_t)t;return true;
}
bool home_zero_map(const HomeAxisConfig *c,unsigned j,int32_t zero,CspMap *map)
{
    if(!map || !axis_config(c,j) || zero<c->offset_lo || zero>c->offset_hi) return false;
    CspMap m={.anchor_cd=0,.anchor_raw=zero,.num=c->counts_per_motor_rev*limits[j].gear,
              .den=36000,.sign=(int8_t)(c->motor_sign*limits[j].sign)};
    int32_t lo,hi;
    if(!csp_map_bounds(&m,j,&lo,&hi)) return false;
    *map=m;return true;
}
static bool fault(HomeSequence *s,uint8_t error)
{
    if(s->state!=HS_FAULT){s->state=HS_FAULT;s->error=error;s->homed=0;}
    return false;
}
static bool live(const HomeObservation *o)
{
    return o && o->paired==ALL_AXES && o->permit && o->lease && o->healthy && o->search_guard;
}
static void enter(HomeSequence *s,uint8_t state)
{
    s->state=state;s->entered=s->epoch;s->acked=false;
    /* A new token every transition; bounded by fixed six-axis sequence. */
    ++s->token;
}
bool home_sequence_open(HomeSequence *s,const HomeConfig *c,const HomeObservation *o)
{
    if(!s || s->state!=HS_IDLE) return false;
    if(!c || c->mapping!=HS_CONFIG_MASK || c->method!=HS_CONFIG_MASK ||
       c->limit!=HS_CONFIG_MASK || c->stop!=HS_CONFIG_MASK ||
       c->corridor!=HS_CONFIG_MASK || c->timeout!=HS_CONFIG_MASK)
        return fault(s,HS_CONFIG);
    for(unsigned j=0;j<AXES;j++) if(!axis_config(&c->axis[j],j)) return fault(s,HS_CONFIG);
    if(!live(o) || o->fault || o->stationary!=ALL_AXES || o->held!=ALL_AXES ||
       o->ack_token || o->done_token) return fault(s,HS_LIVE);
    memset(s,0,sizeof *s);s->config=*c;s->epoch=o->epoch;s->axis=home_order[0];
    memcpy(s->hold_raw,o->actual,sizeof s->hold_raw);
    enter(s,HS_DELAY);return true;
}
static bool stable(const HomeSequence *s,const HomeObservation *o,unsigned j,int32_t ref)
{
    return (o->stationary&(1u<<j)) &&
        distance(o->actual[j],ref)<=s->config.axis[j].settle_counts;
}
static bool timed_out(const HomeSequence *s,uint32_t ms)
{
    return s->epoch-s->entered>=ms/PERIOD_MS;
}
static uint32_t offset_timeout(unsigned j)
{
    uint32_t cd=(uint32_t)(home_legacy[j].offset_motor_cd<0?-home_legacy[j].offset_motor_cd:home_legacy[j].offset_motor_cd);
    /* Old formula, rounded up to the 10-ms epoch; includes acceleration margin. */
    uint32_t ms=(cd*5u+3u*home_legacy[j].offset_rpm-1u)/(3u*home_legacy[j].offset_rpm);
    return ((2u*ms+3000u+9u)/10u)*10u;
}
bool home_sequence_tick(HomeSequence *s,const HomeObservation *o)
{
    if(!s || s->state==HS_IDLE || s->state==HS_FAULT) return false;
    if(!live(o)) return fault(s,HS_LIVE);
    if(o->fault) return fault(s,HS_DRIVE);
    if(o->epoch!=s->epoch+1u) return fault(s,HS_STALE);
    s->epoch=o->epoch;
    unsigned j=s->axis;const HomeAxisConfig *c=&s->config.axis[j];
    for(unsigned i=0;i<AXES;i++) {
        /* The offset corridor applies from the switch through final HOLD,
         * including already homed axes while another drive is searching. */
        if(((s->homed&(1u<<i)) || (i==j && s->state>=HS_SETTLE)) &&
           (o->actual[i]<s->config.axis[i].offset_lo || o->actual[i]>s->config.axis[i].offset_hi))
            return fault(s,HS_POSITION);
        if((i!=j || s->state==HS_DELAY || s->state==HS_DONE) &&
           (!(o->held&(1u<<i)) || !stable(s,o,i,s->hold_raw[i])))
            return fault(s,HS_POSITION);
    }
    if((s->state==HS_DELAY || s->state==HS_SETTLE || s->state==HS_ZERO_SETTLE || s->state==HS_DONE)
       && (o->ack_token>=s->token || o->done_token>=s->token)) return fault(s,HS_ACK);
    if(s->state==HS_DONE) return true;
    /* Older tokens are discarded, never treated as a current response.
     * Future tokens and completion without a current ACK are impossible. */
    if(o->ack_token>s->token || o->done_token>s->token) return fault(s,HS_ACK);
    if(o->ack_token==s->token) s->acked=true;
    bool done=o->done_token==s->token;
    if(done && !s->acked) return fault(s,HS_ACK);
    switch(s->state){
    case HS_DELAY:
        if(timed_out(s,2000)) enter(s,HS_PREPARE);
        break;
    case HS_PREPARE:
        if(!stable(s,o,j,s->hold_raw[j])) return fault(s,HS_POSITION);
        if(timed_out(s,1000)) return fault(s,HS_TIMEOUT);
        if(s->acked) enter(s,HS_SEARCH);
        break;
    case HS_SEARCH:
        if(!s->acked && timed_out(s,1000)) return fault(s,HS_TIMEOUT);
        if(timed_out(s,c->drive_timeout_ms) || timed_out(s,home_legacy[j].host_timeout_ms))
            return fault(s,HS_TIMEOUT);
        if(done){
            s->settled_raw=o->actual[j];
            if(!stable(s,o,j,s->settled_raw) ||
               !home_offset_target(c,j,s->settled_raw,&s->offset_target)) return fault(s,HS_POSITION);
            enter(s,HS_SETTLE);
        }
        break;
    case HS_SETTLE:
        if(!stable(s,o,j,s->settled_raw)) return fault(s,HS_POSITION);
        if(timed_out(s,3000)) enter(s,HS_OFFSET);
        break;
    case HS_OFFSET:
        if(!s->acked && timed_out(s,1000)) return fault(s,HS_TIMEOUT);
        /* Bound motion to the directed switch-to-target segment, even
         * when the commissioned corridor is substantially wider. */
        int64_t sign=s->offset_target>s->settled_raw?1:-1;
        if(sign*((int64_t)o->actual[j]-s->settled_raw)<-(int64_t)c->settle_counts ||
           sign*((int64_t)o->actual[j]-s->offset_target)>c->settle_counts)
            return fault(s,HS_POSITION);
        if(timed_out(s,offset_timeout(j))) return fault(s,HS_TIMEOUT);
        if(done){
            if(!stable(s,o,j,s->offset_target)) return fault(s,HS_POSITION);
            s->settled_raw=o->actual[j];enter(s,HS_ZERO_SETTLE);
        }
        break;
    case HS_ZERO_SETTLE:
        if(!stable(s,o,j,s->settled_raw) || !stable(s,o,j,s->offset_target)) return fault(s,HS_POSITION);
        if(timed_out(s,2000)) enter(s,HS_HOLD_CONFIRM);
        break;
    case HS_HOLD_CONFIRM:
        if(!stable(s,o,j,s->settled_raw) || !stable(s,o,j,s->offset_target)) return fault(s,HS_POSITION);
        if(timed_out(s,1000)) return fault(s,HS_TIMEOUT);
        if(s->acked && (o->held&(1u<<j))){
            /* Software zero at verified actual, no 0x607C/NVM write. */
            if(!home_zero_map(c,j,o->actual[j],&s->map[j])) return fault(s,HS_POSITION);
            s->hold_raw[j]=o->actual[j];s->homed|=(uint8_t)(1u<<j);
            if(++s->order_index==AXES) enter(s,HS_DONE);
            else {s->axis=home_order[s->order_index];enter(s,HS_PREPARE);}
        }
        break;
    default:return fault(s,HS_CONFIG);
    }
    return true;
}
bool home_sequence_command(const HomeSequence *s,HomeCommand *cmd)
{
    if(!s || !cmd) return false;
    HomeCommand out={.node=(uint8_t)(s->axis+1),.token=s->token};
    switch(s->state){
    case HS_PREPARE:out.kind=HI_PREPARE_HM;out.method=s->config.axis[s->axis].method;break;
    case HS_SEARCH:out.kind=HI_START_HM;break;
    case HS_OFFSET:out.kind=HI_OFFSET;out.target=s->offset_target;
        out.rpm=home_legacy[s->axis].offset_rpm;out.acc_rpm_s=home_legacy[s->axis].offset_acc_rpm_s;break;
    case HS_HOLD_CONFIRM:out.kind=HI_HOLD;out.target=s->settled_raw;break;
    default:return false;
    }
    /* Repeated query returns the same token: owner must dispatch idempotently. */
    *cmd=out;return true;
}
bool home_sequence_maps(const HomeSequence *s,CspMap out[AXES])
{
    if(!s || !out || s->state!=HS_DONE || s->homed!=ALL_AXES) return false;
    memcpy(out,s->map,sizeof s->map);return true;
}
