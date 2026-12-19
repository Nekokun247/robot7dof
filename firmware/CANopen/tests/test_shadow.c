#include "traj_shadow.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

bool port_send(const Frame *f,unsigned n) { (void)f;(void)n; assert(0); return false; }
static void point(uint8_t *p,unsigned i)
{
    for (unsigned j=0;j<7;j++)
        putle(p+4*j,(uint32_t)((int)(i%41)-20)*(j+1),4);
    putle(p+28,i%37?0:1800,2);
}
static uint8_t begin(Shadow *s,unsigned dt,unsigned prefill)
{
    uint8_t p[8]={dt,0,prefill,0,0,3,0,60},out[32],n;
    return shadow_receive(s,0x34,p,8,out,&n);
}
static uint8_t add(Shadow *s,unsigned first,unsigned count)
{
    uint8_t p[94],out[32],n;
    putle(p,first,4);
    for(unsigned i=0;i<count;i++) point(p+4+i*30,first+i);
    return shadow_receive(s,0x35,p,4+30*count,out,&n);
}
static void end(Shadow *s)
{
    uint8_t out[32],n;
    assert(!shadow_receive(s,0x36,NULL,0,out,&n) && n==10);
}
static uint32_t hash(unsigned count)
{
    uint32_t h=SHADOW_HASH_INIT;
    uint8_t p[30];
    for(unsigned i=0;i<count;i++) {
        point(p,i);
        for(unsigned j=0;j<30;j++) h=(h^p[j])*16777619u;
    }
    return h;
}
static void stream(void)
{
    Shadow s={0};
    assert(!begin(&s,10,32));
    for(unsigned i=0;i<60;i+=3) assert(!add(&s,i,3));
    assert(shadow_ready(&s));
    for(unsigned t=0;t<1000;t++) {
        assert(shadow_tick(&s));
        if(s.head<900 && s.head-s.tail<=57) {
            assert(!add(&s,s.head,3));
            assert(!add(&s,s.head-3,3)); /* lost reply */
            if(s.head==900) end(&s);
        }
    }
    assert(s.state==SH_DONE && !s.error && s.tail==900 && s.head==900);
    assert(s.ticks==1000 && s.hold==100 && s.peak_fill==60 && !s.min_fill && s.hash==hash(900));
    uint8_t out[32];
    assert(shadow_report(&s,out)==32 && getle(out+28,4)==s.hash);
#if CO_CSP_MODEL
    assert(s.model.ref.state==CS_HOLD && s.model.ticks==1000 && s.model.samples==900 && s.model.hold==100);
    uint8_t report[44],n;
    assert(!shadow_receive(&s,0x3d,NULL,0,report,&n) && n==44 && report[3]==1);
    assert(s.model.hash==MODEL_EXPECTED_HASH);
#endif
    puts("PASS T12 shadow 900 points/1000 epochs, ring rollover, replay and exact byte hash");
}
static void faults(void)
{
    Shadow s={0};
    assert(begin(&s,11,2)==2);
    assert(!begin(&s,20,2));
    assert(!add(&s,0,3));
    assert(shadow_tick(&s) && s.tail==1);
    assert(shadow_tick(&s) && s.tail==1);
    assert(shadow_tick(&s) && s.tail==2);
    end(&s);
    assert(shadow_tick(&s) && s.tail==2);
    assert(shadow_tick(&s) && s.tail==3 && s.state==SH_DONE);
    assert(shadow_tick(&s) && s.hold==1);
    assert(s.hash==hash(3));
    s=(Shadow){0};
    assert(!begin(&s,10,2));
    assert(!add(&s,0,2));
    assert(shadow_tick(&s) && shadow_tick(&s) && !shadow_tick(&s));
    assert(s.state==SH_ABORT && s.error==SH_UNDERRUN);
    shadow_abort(&s,SH_TRANSPORT); assert(s.error==SH_UNDERRUN);
    s=(Shadow){0};
    assert(!begin(&s,10,2) && !add(&s,0,1));
    assert(!shadow_tick(&s) && s.error==SH_INCOMPLETE);
    s=(Shadow){0}; assert(!begin(&s,10,1));
    for(unsigned i=0;i<63;i+=3) assert(!add(&s,i,3));
    Shadow before=s;
    assert(add(&s,63,2)==4 && !memcmp(&s,&before,sizeof s));
    assert(add(&s,UINT32_MAX,1)==2 && !memcmp(&s,&before,sizeof s));
    uint8_t p[64],out[32],n;
    putle(p,63,4); point(p+4,63); point(p+34,64);
    assert(shadow_tick(&s)); before=s;
    putle(p+34,INT32_MAX,4);
    assert(shadow_receive(&s,0x35,p,64,out,&n)==3 && !memcmp(&s,&before,sizeof s));
    putle(p,62,4); point(p+4,62); point(p+34,63); p[4]^=1;
    assert(shadow_receive(&s,0x35,p,64,out,&n)==2 && !memcmp(&s,&before,sizeof s));
    assert(!add(&s,63,2) && s.head==65);
    before=s;
    assert(add(&s,0,1)==2 && !memcmp(&s,&before,sizeof s)); /* overwritten replay */
    assert(!shadow_receive(&s,0x12,NULL,0,out,&n) && s.error==SH_STOPPED);
    assert(!shadow_tick(&s) && begin(&s,10,1)==4);
    puts("PASS T12 shadow 20 ms source timing, underflow, prefill, overflow, stale/conflict, limit atomicity, STOP");
}
int main(void) { stream();
#if !CO_CSP_MODEL
    faults();
#else
    (void)faults;
#endif
}
