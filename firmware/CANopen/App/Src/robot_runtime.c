#include "robot_runtime.h"
#include <stddef.h>

/* Reuse the original tables. Neither the sign in limits nor the bench
 * counts() conversion establishes a physical CANopen coordinate. */
bool robot_profile(unsigned j, RobotProfile *p)
{
    if (!p || j>=AXES) return false;
    *p=(RobotProfile){.node=j+1, .joint=&limits[j], .home=&home_legacy[j],
        .mechanics=EV_CANDIDATE, .position_scale=EV_CANDIDATE,
        .velocity_scale=EV_UNKNOWN, .polarity=EV_UNKNOWN,
        .method=EV_CANDIDATE, .stop=EV_UNKNOWN};
    return true;
}

static void latch(RobotRuntime *r, uint8_t why)
{
    r->phase=RR_FAULT;
    r->fault=why;
}

void robot_update(RobotRuntime *r, const Group *g, uint32_t now, uint8_t live,
                  uint8_t preop, uint8_t fault, bool diagnostic)
{
    if (r->observed && now-r->completed_ms>=500u) r->expired=true;
    if (r->phase==RR_FAULT) return;
    if (fault || g->state==G_FAIL || g->error) {
        latch(r,fault ? fault : g->error ? g->error : INTERLOCK);
        return;
    }
    if (r->phase==RR_BOOT) r->phase=RR_INITIALIZING;
    if (g->state==G_IDLE && r->phase==RR_INITIALIZING) return;
    if (live!=ALL_AXES || (!diagnostic && preop!=ALL_AXES)) {
        latch(r,INTERLOCK);
        return;
    }
    if (diagnostic) {
        if (r->phase!=RR_UNHOMED && r->phase!=RR_DIAGNOSTIC) latch(r,SEQUENCE);
        else r->phase=RR_DIAGNOSTIC;
        return;
    }
    if (r->phase==RR_DIAGNOSTIC) r->phase=RR_UNHOMED;
    if (r->phase!=RR_INITIALIZING || g->state!=G_DONE) return;
    if (g->pending || g->cycles!=GROUP_CYCLES || g->replies!=GROUP_CYCLES) {
        latch(r,FEEDBACK);
        return;
    }
    for (unsigned j=0;j<AXES;j++) {
        if (g->samples[j]!=GROUP_CYCLES/(2*AXES) || (g->sw[j]&0x4f)!=0x40) {
            latch(r,FEEDBACK);
            return;
        }
    }
    for (unsigned j=0;j<AXES;j++) {
        r->raw[j]=g->position[j];
        r->sw[j]=g->sw[j];
    }
    r->observed=ALL_AXES;
    r->completed_ms=now;
    r->phase=RR_UNHOMED;
}

/* Age of completed inventory, NOT the age of individual motor samples. */
bool robot_can_probe(const RobotRuntime *r, uint32_t now)
{
    return r->phase==RR_UNHOMED && !r->expired && !r->fault && r->observed==ALL_AXES &&
           now-r->completed_ms<500u;
}

uint8_t robot_page(const RobotRuntime *r, uint32_t now, unsigned page, uint8_t *out)
{
    if (!r || !out) return 0;
    if (page>=7) return robot_readiness_page(r,now,page,NULL,out);
    out[0]=1;
    out[1]=(uint8_t)page;
    if (!page) {
        out[2]=r->phase;
        out[3]=r->fault;
        out[4]=r->observed;
        out[5]=0; /* motion capabilities: none, including J7/gripper */
        putle(out+6,r->observed ? now-r->completed_ms : UINT32_MAX,4);
        for (unsigned j=0;j<AXES;j++) {
            putle(out+10+6*j,(uint32_t)r->raw[j],4);
            putle(out+14+6*j,r->sw[j],2);
        }
        return 10+6*AXES;
    }
    RobotProfile p;
    if (!robot_profile(page-1,&p)) return 0;
    out[2]=p.mechanics;
    out[3]=p.position_scale;
    out[4]=p.velocity_scale;
    out[5]=p.polarity;
    out[6]=p.method;
    out[7]=p.stop;
    putle(out+8,p.joint->gear,2);
    putle(out+10,(uint32_t)p.joint->min_cd,4);
    putle(out+14,(uint32_t)p.joint->max_cd,4);
    putle(out+18,(uint32_t)p.home->offset_motor_cd,4);
    putle(out+22,p.home->host_timeout_ms,4);
    putle(out+26,p.joint->rpm,2);
    putle(out+28,p.joint->acc_deg,2);
    out[30]=PERIOD_MS; /* requested schedule, never driver readback */
    return 31;
}

/* Single source for candidate/verified state: existing RobotProfile.
 * The additional fields intentionally remain UNKNOWN until commissioned. */
static uint16_t evidence_mask(const RobotProfile *p, uint8_t state)
{
    const uint8_t values[RC_FIELD_COUNT]={p->mechanics,p->position_scale,
        p->velocity_scale,p->polarity,p->method,p->stop};
    uint16_t mask=0;
    for(unsigned k=0;k<RC_FIELD_COUNT;k++)
        if(values[k]==state) mask|=(uint16_t)(1u<<k);
    return mask;
}

uint8_t robot_readiness_page(const RobotRuntime *r,uint32_t now,unsigned page,
                             const FeedbackWindow *h,uint8_t *out)
{
    if(!r || !out || page<7 || page>7+AXES) return 0;
    /* Reject partial/inconsistent summaries; no live freshness is imputed. */
    if(h){
        uint16_t min=FQ_EPOCHS;
        if(h->epochs!=FQ_EPOCHS || h->mask) h=NULL;
        else {
            for(unsigned j=0;j<AXES;j++){
                if(h->tail[j]<min) min=h->tail[j];
                if(h->tail[j]>h->epochs || h->changes[j]>=h->epochs ||
                   h->nonzero[j]>h->epochs){h=NULL;break;}
            }
            if(h && h->group_tail!=min) h=NULL;
        }
    }
    out[0]=1;out[1]=(uint8_t)page;
    if(page==7){
        uint8_t blocked=0, quiet=0;
        for(unsigned j=0;j<AXES;j++){
            RobotProfile p;
            if(!robot_profile(j,&p) || evidence_mask(&p,EV_VERIFIED)!=RC_REQUIRED)
                blocked|=(uint8_t)(1u<<j);
            if(h && h->tail[j]>=FQ_WINDOW) quiet|=(uint8_t)(1u<<j);
        }
        out[2]=r->phase;out[3]=r->fault;out[4]=r->observed;
        out[5]=robot_can_probe(r,now); /* inventory eligibility ONLY */
        out[6]=blocked;out[7]=quiet;
        out[8]=0;out[9]=0; /* homing-ready and motion capability ALWAYS zero */
        putle(out+10,h?h->epochs:0,2);
        putle(out+12,h?h->group_tail:0,2);
        return 14;
    }
    unsigned j=page-8;
    RobotProfile p;
    if(!robot_profile(j,&p)) return 0;
    putle(out+2,RC_REQUIRED,2);
    putle(out+4,evidence_mask(&p,EV_CANDIDATE),2);
    putle(out+6,evidence_mask(&p,EV_VERIFIED),2);
    putle(out+8,h?h->tail[j]:0,2);
    putle(out+10,h?h->changes[j]:0,2);
    putle(out+12,h?h->nonzero[j]:0,2);
    return 14;
}
