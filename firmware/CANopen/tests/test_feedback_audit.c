#include "feedback_audit.h"
#include "home_upload.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
static FeedbackAudit s;
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static Frame request;
static unsigned sends;
static bool reject_send;
static bool send(const Frame *f)
{
    assert(fa_allowed(&s,f));
    assert(f->len==8 && f->d[0]==0x40 && !getle(f->d+4,4));
    Frame bad=*f;bad.d[0]=0x2b;assert(!fa_allowed(&s,&bad));
    bad=*f;bad.d[4]=1;assert(!fa_allowed(&s,&bad));
    bad=*f;bad.id=0;assert(!fa_allowed(&s,&bad));
    request=*f;sends++;
    return !reject_send;
}
static void reset(uint32_t now)
{
    memset(&s,0,sizeof s);sends=0;reject_send=false;
    assert(fa_start(&s,now));assert(!fa_start(&s,now));
}
static Frame response(unsigned k,uint32_t value)
{
    Frame r={.id=request.id-0x80,.len=8,.d={0}};
    r.d[0]=(uint8_t)(0x43+4*(4-fa_objects[k].size));
    memcpy(r.d+1,request.d+1,3);putle(r.d+4,value,fa_objects[k].size);
    return r;
}
static void dump(void)
{
    uint8_t buf[80];
    unsigned n=fa_report(&s,buf);
    for(unsigned k=0;k<n;k++)printf("%02x",buf[k]);
    puts("");
    for(unsigned i=0;i<(s.received+FA_FIELDS-1)/FA_FIELDS;i++){
        n=fa_page(&s,i,buf);assert(n>=12 && n<=60);
        for(unsigned k=0;k<n;k++)printf("%02x",buf[k]);
        puts("");
    }
}
static void run(bool failure)
{
    uint32_t start=UINT32_MAX-1000;
    reset(start);
    uint8_t buf[80];
    assert(!fa_page(&s,0,buf));
    for(unsigned i=0;i<FA_TOTAL;i++){
        uint32_t now=start+i*SCAN_INTERVAL_MS;
        unsigned k=i%FA_FIELDS, j=(i/FA_FIELDS)%AXES, round=i/(FA_FIELDS*AXES);
        fa_tick(&s,now,true,true,send);
        assert(s.pending && sends==i+1);
        assert(request.id==0x601+j && getle(request.d+1,2)==fa_objects[k].index);
        uint32_t raw=k==0 || k==6?0x240:k==3?(uint32_t)(INT32_MIN+j):
            k==4?(uint32_t)(-5+(int)j+(int)(round%2)):k==5?(uint32_t)(round%2?1:-1):0;
        if(failure && i==FA_FIELDS*AXES+4)raw=100;
        Frame r=response(k,raw);
        fa_rx(&s,&r,now+1);
        assert(s.received==i+1);
        if(failure && i==FA_FIELDS*AXES+4){assert(s.state==FA_FAIL && s.reason==FA_DRIFT);break;}
        assert(s.state==(i==FA_TOTAL-1?FA_DONE:FA_RUN));
    }
    assert(s.requests==s.received && s.anchor_mask==63);
    if(!failure)assert(s.state==FA_DONE && s.received==FA_TOTAL);
    assert(!fa_start(&s,start));assert(!fa_page(&s,FA_ROWS,buf));
    dump();
}
int main(void)
{
    run(false);run(true);
    reset(1);fa_tick(&s,1,true,true,send);fa_tick(&s,101,true,true,send);
    assert(s.state==FA_FAIL && s.reason==FA_TIMEOUT);
    reset(1);fa_tick(&s,1,true,true,send);Frame f=response(0,0x240);f.d[1]^=1;
    fa_rx(&s,&f,2);assert(s.reason==FA_FORMAT && !s.received);
    reset(1);fa_tick(&s,1,true,true,send);f=response(0,0x240);f.d[0]=0x80;putle(f.d+4,0x06020000,4);
    fa_rx(&s,&f,2);assert(s.reason==FA_ABORT && s.detail==0x06020000);
    reset(1);fa_tick(&s,1,true,true,send);f=response(0,0x27);
    fa_rx(&s,&f,2);assert(s.reason==FA_INTERLOCK && s.received==1);
    for(unsigned fail_slot=1;fail_slot<=6;fail_slot++){
        if(fail_slot>2 && fail_slot!=6) continue;
        reset(1);
        for(unsigned k=0;k<=fail_slot;k++){
            fa_tick(&s,1+k*20,true,true,send);
            f=response(k,k==fail_slot?(k==6?0x27:1):k==0?0x240:0);
            fa_rx(&s,&f,2+k*20);
        }
        assert(s.state==FA_FAIL && s.reason==FA_INTERLOCK && s.received==fail_slot+1);
        unsigned before=sends;
        fa_tick(&s,500,true,true,send);assert(sends==before);
    }
    reset(1);fa_tick(&s,1,true,true,send);f=response(0,0x240);f.len=7;
    fa_rx(&s,&f,2);assert(s.reason==FA_FORMAT && !s.received);
    reset(1);fa_tick(&s,1,true,true,send);f=response(0,0x240);fa_rx(&s,&f,2);
    fa_rx(&s,&f,3);assert(s.reason==FA_FORMAT && s.received==1);
    reset(1);f=(Frame){.id=0x701,.len=1,.d={5}};fa_rx(&s,&f,2);assert(s.reason==FA_INTERLOCK);
    reset(1);f=(Frame){.id=0x80,.len=0};fa_rx(&s,&f,2);assert(s.reason==FA_INTERLOCK);
    reset(1);fa_tick(&s,2,false,true,send);assert(s.reason==FA_INTERLOCK && !sends);
    reset(1);reject_send=true;fa_tick(&s,1,true,true,send);assert(s.reason==FA_BUS);
    reset(1);fa_tick(&s,60001,true,false,send);assert(s.reason==FA_TIMEOUT);
    puts("PASS T21 2016 uploads, signed observations, rollover, drift, timeout, abort, format, duplicate, foreign CAN, heartbeat, whitelist and no restart");
}
