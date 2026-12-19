#include "home_audit.h"
#include "co_hold.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static HomeAudit h;
static Frame request;
static unsigned writes;
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static bool send(const Frame *f)
{
    assert(home_audit_allowed(&h,f));request=*f;writes++;return true;
}
static void reset(uint32_t t){h=(HomeAudit){0};writes=0;assert(home_audit_start(&h,t));}
static Frame reply(uint32_t val)
{
    const ScanObject *o=h.direction?&home_direction_objects[h.object]:&home_audit_objects[h.object];
    Frame f={.id=(uint16_t)(request.id-0x80),.len=8,.d={0x43+4*(4-o->size),request.d[1],request.d[2],request.d[3]}};
    putle(f.d+4,val,o->size);return f;
}
int main(void)
{
    uint32_t t=UINT32_MAX-80;reset(t);
    for(unsigned i=0;i<HOME_AUDIT_COUNT;i++){
        for(unsigned n=0;n<AXES;n++){
            home_audit_tick(&h,t,true,true,send);
            assert(h.pending && request.id==0x601+n && h.object==i);
            Frame fake=request;fake.d[0]=0x2b;assert(!home_audit_allowed(&h,&fake));
            fake=request;fake.d[4]=1;assert(!home_audit_allowed(&h,&fake));
            uint32_t val=i==0 || i==35?0x240:i==2 || i==33?(uint32_t)(-100+(int)n):0;
            Frame f=reply(val);
            home_audit_rx(&h,&f,t+1);assert(!h.pending);
            t+=20;
        }
    }
    assert(h.state==HA_DONE && h.replies==216 && writes==216 && !h.aborts);
    assert(!home_audit_start(&h,t));assert(!home_audit_start_repeat(&h,t));
    uint8_t b[96];assert(home_audit_report(&h,b)==20 && getle(b+8,2)==216);
    assert(home_audit_page(&h,1,0,b)==76 && home_audit_page(&h,6,4,b)==40);
    assert(!home_audit_page(&h,0,0,b) && !home_audit_page(&h,1,5,b));
    reset(0);home_audit_tick(&h,0,true,true,send);home_audit_tick(&h,100,true,true,send);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_TIMEOUT && writes==1);
    Frame f=reply(0x40);home_audit_rx(&h,&f,101);assert(h.state==HA_FAIL);
    reset(0);home_audit_tick(&h,0,true,true,send);f=reply(0x27);home_audit_rx(&h,&f,1);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_MOTION);
    reset(0);home_audit_tick(&h,0,true,true,send);f=reply(0x40);f.id++;
    home_audit_rx(&h,&f,1);assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_FORMAT);
    reset(0);home_audit_tick(&h,0,true,true,send);f=reply(0x40);f.d[1]++;
    home_audit_rx(&h,&f,1);assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_FORMAT);
    reset(0);home_audit_tick(&h,0,true,true,send);f=reply(0x40);f.d[0]=0x80;
    home_audit_rx(&h,&f,1);assert(h.state==HA_FAIL && h.aborts==1);
    reset(0);h.object=9;home_audit_tick(&h,0,true,true,send);f=reply(0);f.d[0]=0x80;
    putle(f.d+4,0x06020000,4);home_audit_rx(&h,&f,1);
    assert(h.state==HA_RUN && h.aborts==1 && h.result[0][9].status==SCAN_SDO_ABORT && h.node==1);
    reset(0);h.object=33;h.result[0][2].value=(uint32_t)INT32_MAX;
    home_audit_tick(&h,0,true,true,send);f=reply((uint32_t)INT32_MIN);home_audit_rx(&h,&f,1);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_MOTION);
    reset(0);home_audit_tick(&h,0,false,true,send);assert(h.state==HA_FAIL && !writes);
    reset(0);f=(Frame){.id=0x701,.len=1,.d={5}};home_audit_rx(&h,&f,1);assert(h.state==HA_FAIL);
    reset(0);f=(Frame){.id=0x301,.len=6};home_audit_rx(&h,&f,1);assert(h.state==HA_FAIL);
    h=(HomeAudit){0};assert(home_audit_start_repeat(&h,0));
    assert(h.repeatable && !home_audit_start_repeat(&h,1));
    t=0;
    for(unsigned pass=0;pass<2;pass++){
        for(unsigned i=0;i<HOME_AUDIT_COUNT;i++)for(unsigned j=0;j<AXES;j++){
            home_audit_tick(&h,t,true,true,send);assert(h.pending);
            Frame r=reply(i==0 || i==35?0x40:i==2 || i==33?pass*123:0);
            home_audit_rx(&h,&r,t+1);t+=20;
        }
        assert(h.state==HA_DONE && h.replies==216 && h.repeatable);
        home_audit_tick(&h,t,true,true,send);assert(h.state==HA_DONE);
        if(!pass) assert(home_audit_start_repeat(&h,t));
    }
    f=(Frame){.id=0x701,.len=1,.d={0}};home_audit_rx(&h,&f,t);
    assert(h.state==HA_FAIL && !home_audit_start_repeat(&h,t+1));
    h=(HomeAudit){.state=HA_DONE,.repeatable=true};home_audit_tick(&h,t,false,true,send);
    assert(h.state==HA_FAIL);
    h=(HomeAudit){.state=HA_DONE,.repeatable=true};f=(Frame){.id=0x80,.len=0};
    home_audit_rx(&h,&f,t);assert(h.state==HA_FAIL);
    h=(HomeAudit){.state=HA_DONE,.repeatable=true};f=(Frame){.id=0x707,.len=1,.d={127}};
    home_audit_rx(&h,&f,t);assert(h.state==HA_FAIL);
    h=(HomeAudit){0};assert(home_direction_start(&h,100));assert(!home_direction_start(&h,100));
    t=100;writes=0;
    for(unsigned pass=0;pass<2;pass++){
        for(unsigned i=0;i<HOME_DIRECTION_COUNT;i++)for(unsigned j=0;j<AXES;j++){
            home_audit_tick(&h,t,true,true,send);assert(h.pending);
            Frame bad=request;bad.d[0]=0x23;assert(!home_audit_allowed(&h,&bad));
            bad=request;bad.d[4]=1;assert(!home_audit_allowed(&h,&bad));
            uint32_t val=i==0 || i==11?0x40:i==2 || i==9?pass*100:0;
            Frame r=reply(val);
            if(i==6 && j==0){r.d[0]=0x80;putle(r.d+4,0x06020000,4);}
            home_audit_rx(&h,&r,t+1);t+=20;
        }
        assert(h.state==HA_DONE && h.replies==72 && h.aborts==1 && h.direction);
        assert(home_audit_report(&h,b)==20 && b[0]==2 && b[6]==12);
        assert(home_audit_page(&h,1,0,b)==76 && b[0]==2);
        assert(home_audit_page(&h,1,1,b)==40 && !home_audit_page(&h,1,2,b));
        assert(!home_audit_start_repeat(&h,t) && !home_audit_start(&h,t));
        if(!pass)assert(home_direction_start(&h,t));
    }
    assert(writes==144);
    f=(Frame){.id=0x703,.len=1,.d={0}};home_audit_rx(&h,&f,t);
    assert(h.state==HA_FAIL && !home_direction_start(&h,t));
    h=(HomeAudit){0};assert(home_direction_start(&h,0));h.object=3;
    home_audit_tick(&h,0,true,true,send);f=reply(1);home_audit_rx(&h,&f,1);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_INTERLOCK);
    h=(HomeAudit){0};assert(home_direction_start(&h,0));h.object=5;
    home_audit_tick(&h,0,true,true,send);f=reply(0);f.d[0]=0x80;home_audit_rx(&h,&f,1);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_FORMAT);
    h=(HomeAudit){0};assert(home_direction_start(&h,0));h.object=9;
    home_audit_tick(&h,0,true,true,send);f=reply(5);home_audit_rx(&h,&f,1);
    assert(h.state==HA_FAIL && h.reason==HOME_AUDIT_MOTION);
    puts("PASS T15A 72-upload whitelist, repeated snapshot, optional abort, profile exclusion, reset/drift/fault gate");
    puts("PASS T15 two snapshot whitelist, reset/foreign SYNC/interlock continuity latch");
    puts("PASS T14 216 strictly read-only SDOs, signed/bracket checks, wrap, abort evidence, timeout, stale and foreign frames");
}
