#include "robot_runtime.h"
#include <assert.h>
#include <stdio.h>
bool port_send(const Frame *f,unsigned n) { (void)f; (void)n; assert(0); return false; }

int main(void)
{
    RobotRuntime r={0};
    Group g={0};
    uint8_t b[48];
    assert(robot_page(&r,0,0,b)==46 && b[2]==RR_BOOT && !b[5]);
    robot_update(&r,&g,1,0,0,0,false);
    assert(r.phase==RR_INITIALIZING && !robot_can_probe(&r,1));
    g.state=G_DONE;
    g.cycles=g.replies=GROUP_CYCLES;
    for (unsigned j=0;j<AXES;j++) {
        assert(robot_page(&r,0,j+1,b)==31 && b[1]==j+1);
        assert(b[2]==EV_CANDIDATE && b[4]==EV_UNKNOWN && b[5]==EV_UNKNOWN);
        assert(getle(b+8,2)==limits[j].gear && getle(b+22,4)==home_legacy[j].host_timeout_ms);
        g.sw[j]=0x240;
        g.samples[j]=100;
        g.position[j]=-12;
    }
    assert(!robot_page(&r,0,14,b));
    assert(!robot_page(&r,0,256,b));
    assert(robot_page(&r,0,7,b)==14 && b[2]==RR_INITIALIZING &&
           b[4]==0 && b[5]==0 && b[6]==ALL_AXES && !b[7] && !b[8] && !b[9]);
    for(unsigned j=0;j<AXES;j++){
        assert(robot_page(&r,0,8+j,b)==14);
        assert(getle(b+2,2)==RC_REQUIRED && getle(b+4,2)==0x13 &&
               !getle(b+6,2) && !getle(b+8,2));
    }
    RobotRuntime bad=r;
    g.samples[5]--;
    robot_update(&bad,&g,2,63,63,0,false);
    assert(bad.phase==RR_FAULT && bad.fault==FEEDBACK && !bad.observed);
    g.samples[5]++;
    robot_update(&bad,&g,3,63,63,BUS,false);
    assert(bad.fault==FEEDBACK && !robot_can_probe(&bad,3));
    uint32_t t=UINT32_MAX-50;
    robot_update(&r,&g,t,63,63,0,false);
    assert(robot_can_probe(&r,t+499) && !robot_can_probe(&r,t+500));
    assert(robot_page(&r,t+40,0,b)==46 && b[2]==RR_UNHOMED && !b[5]);
    assert(getle(b+6,4)==40 && (int32_t)getle(b+10,4)==-12);
    assert(robot_page(&r,t+499,7,b)==14 && b[5] && !b[8] && !b[9]);
    assert(robot_page(&r,t+500,7,b)==14 && !b[5] && !b[8] && !b[9]);
    FeedbackWindow h={.epochs=FQ_EPOCHS,.group_tail=631};
    for(unsigned j=0;j<AXES;j++) h.tail[j]=1000;
    h.tail[2]=631; h.changes[2]=2;
    assert(robot_readiness_page(&r,t+11000,7,&h,b)==14 && !b[5] &&
           b[6]==63 && b[7]==63 && !b[8] && !b[9] && getle(b+12,2)==631);
    assert(robot_readiness_page(&r,t+11000,10,&h,b)==14 &&
           getle(b+8,2)==631 && getle(b+10,2)==2 && !getle(b+6,2));
    h.epochs--;
    assert(robot_readiness_page(&r,t+11000,7,&h,b)==14 && !b[7] && !getle(b+10,2));
    h.epochs++; h.group_tail=100;
    assert(robot_readiness_page(&r,t+11000,7,&h,b)==14 && !b[7]);
    h.tail[2]=100;
    assert(robot_readiness_page(&r,t+11000,7,&h,b)==14 && b[7]==59);
    RobotRuntime stale=r;
    robot_update(&stale,&g,t+500,63,63,0,false);
    assert(!robot_can_probe(&stale,t));
    robot_update(&r,&g,t+51,63,0,0,true);
    assert(r.phase==RR_DIAGNOSTIC && !robot_can_probe(&r,t+51));
    robot_update(&r,&g,t+52,63,63,0,false);
    assert(r.phase==RR_UNHOMED);
    robot_update(&r,&g,t+53,31,31,0,false);
    assert(r.phase==RR_FAULT && !robot_can_probe(&r,t+53));
    assert(robot_readiness_page(&r,t+53,7,&h,b)==14 && b[2]==RR_FAULT &&
           b[3]==INTERLOCK && !b[5] && !b[8] && !b[9]);
    puts("PASS locked runtime inventory, profiles, rollover, heartbeat and fault latch");
    puts("PASS readiness evidence bits, history only, incomplete/invalid summary, expired inventory, fault lock");
}
