#include "ros_motion.h"
#include "app_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static RosMotion r;
static HomeRun h;
static Probe p;
static RosOutput out;
static uint8_t b[96],n;
static uint32_t now;
static int32_t start[7];
static uint8_t rpc(uint8_t cmd,const uint8_t *data,uint8_t len)
{
    return rm_command(&r,cmd,data,len,b,&n,now,true,start);
}
static void begin(unsigned dt,unsigned prefill)
{
    r=(RosMotion){0};p=(Probe){.state=P_RUN};
    h=(HomeRun){.enabled=63,.homed=63,.phase=HR_HOLD};
    for(unsigned j=0;j<6;j++)p.actual[j]=p.target[j]=h.zero[j]=j==5?-12480:100;
    now=UINT32_MAX-64;
    uint8_t setup[]={dt,0,prefill,0,0,3,0,60};
    assert(rm_command(&r,0x34,setup,8,b,&n,now,false,start)==8);
    assert(!rpc(0x34,setup,8) && n==2 && b[0]==64 && b[1]==3);
    assert(rpc(0x34,setup,8)==4);
}
static void tick(void)
{
    now+=10;memcpy(p.actual,p.target,sizeof p.actual);
    rm_tick(&r,&h,&p,now,&out);
}
static void point(uint8_t *pt,int32_t q)
{
    for(unsigned j=0;j<7;j++)putle(pt+4*j,(uint32_t)q,4);
}
int main(void)
{
    uint8_t packet[94]={0},stop=255;
    begin(20,8);
    point(packet+4,0);point(packet+34,1);point(packet+64,2);
    putle(packet+92,1800,2);
    assert(!rpc(0x35,packet,94) && n==10 && r.next==3);
    assert(!rpc(0x35,packet,94) && r.next==3);
    packet[4]=1;assert(rpc(0x35,packet,94)==2 && r.next==3);packet[4]=0;
    tick();assert(r.state==RM_FILL && !r.played);
    assert(!rpc(0x36,NULL,0));
    for(unsigned i=0;i<6;i++){
        tick();assert(r.played==(i+1)/2);
        if(i==2)assert(p.target[0]==136 && p.target[5]==-12491);
    }
    assert(out.grip==1800 && out.j7==J7_CENTER_US);
    tick();assert(out.finish && r.state==RM_DONE);
    assert(!rpc(0x36,NULL,0) && b[0]==RM_DONE);
    for(unsigned j=0;j<6;j++)assert(rm_angle(&h,j,p.target[j])==2);
    assert(!rpc(0x37,NULL,0) && n==21 && b[0]==RM_DONE && getle(b+9,4)==3);
    puts("PASS ROS short path, prefill, retries, interpolation, J6 signed mapping, J7 and gripper");
    begin(10,2);
    memset(packet,0,sizeof packet);
    for(unsigned i=0;i<64;i++){
        putle(packet,i,4);point(packet+4,i);
        assert(!rpc(0x35,packet,34));
    }
    putle(packet,64,4);point(packet+4,64);assert(rpc(0x35,packet,34)==4);
    for(unsigned i=64;i<240;i++){
        tick();putle(packet,i,4);point(packet+4,i);
        assert(!rpc(0x35,packet,34) && r.next==i+1);
    }
    assert(!rpc(0x36,NULL,0));
    for(unsigned i=0;i<65;i++){tick();assert(!rpc(0x37,NULL,0));}
    assert(r.state==RM_DONE && r.played==240 && !r.underruns);
    puts("PASS ROS ring wrap, full queue, 10 ms, uint32 clock rollover and drain");
    begin(20,1);
    memset(packet,0,sizeof packet);point(packet+34,1);point(packet+64,INT32_MIN);
    assert(rpc(0x35,packet,94)==3 && r.next==0 && r.state==RM_ABORTED);
    begin(10,1);point(packet+34,50);
    assert(rpc(0x35,packet,64)==3 && !r.next);
    begin(10,1);point(packet+34,10);
    assert(rpc(0x35,packet,64)==3 && !r.next);
    begin(10,1);putle(packet+32,2301,2);
    assert(rpc(0x35,packet,34)==3 && !r.next);
    begin(10,1);memset(packet,0,sizeof packet);
    putle(packet,UINT32_MAX,4);assert(rpc(0x35,packet,94)==2 && !r.next);
    putle(packet,0,4);assert(!rpc(0x35,packet,94));
    tick();assert(!rpc(0x12,&stop,1));tick();
    assert(r.state==RM_ABORTED && r.played==1 && !out.j7);
    begin(10,1);assert(!rpc(0x35,packet,94));h.park_request=true;tick();
    assert(out.stop && r.state==RM_ABORTED && !r.played);
    begin(10,1);assert(!rpc(0x35,packet,94));now+=240;tick();
    assert(out.stop && r.state==RM_ABORTED && !r.played);
    begin(10,1);assert(!rpc(0x35,packet,34));tick();tick();
    assert(r.state==RM_STARVED && r.underruns==1);
    now+=140;assert(!rpc(0x37,NULL,0));now+=120;putle(packet,1,4);
    assert(rpc(0x35,packet,34)==2 && r.state==RM_ABORTED);
    puts("PASS ROS atomic rejection, limits, STOP, park, watchdog and late restart suppression");
}
