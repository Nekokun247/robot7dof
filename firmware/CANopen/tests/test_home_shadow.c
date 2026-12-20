#include "home_shadow.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
static HomeAudit audit;
static uint32_t timer=0, cost=9;
static uint32_t clock_us(void){uint32_t value=timer;timer+=cost;return value;}
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;abort();}
static bool capture(const Frame *f){
    assert(home_audit_allowed(&audit,f));
    unsigned idx,sub,width,value;
    assert(scanf("%u%u%u%u",&idx,&sub,&width,&value)==4);
    assert(getle(f->d+1,2)==idx && f->d[3]==sub && f->d[0]==0x40);
    Frame reply=*f;
    reply.id-=0x80;
    reply.d[0]=0x43+4*(4-width);
    putle(reply.d+4,value,width);
    home_audit_rx(&audit,&reply,audit.sent+2);
    return true;
}
int main(int argc,char **argv)
{
    assert(argc==2);
    unsigned fault=atoi(argv[1]);
    uint32_t now=UINT32_MAX-5000;
    assert(home_transport_audit_start(&audit,now));
    for(unsigned i=0;i<216;i++,now+=20)
        home_audit_tick(&audit,now,true,true,capture);
    assert(audit.state==HA_DONE);
    if(fault==1) audit.result[3][12].value=6;
    if(fault==2) audit.result[2][4].value=0;
    if(fault==3) cost=1000;
    assert(hsh_queue(now) && !hsh_queue(now));
    uint8_t r[32];
    for(unsigned i=0;i<=41570;i++){
        if(fault==4 && i==10) continue;
        timer=UINT32_MAX-3u+i*1000u;
        if(fault==7 && i==10) timer+=101;
        hsh_tick(&audit,now+i,!(fault==5 && i==21),clock_us);
        if(i%100==0 && fault!=6) assert(hsh_report(now+i,r)==32);
    }
    assert(hsh_report(now+41570,r)==32 && !hsh_queue(now));
    if(fault){
        const unsigned why[]={0,HSH_CONFIG,HSH_CONFIG,HSH_TIME,HSH_TIME,HSH_GUARD,HSH_LEASE,HSH_TIME};
        assert(r[1]==HSH_FAIL && r[2]==why[fault] && !r[5]);
        return 0;
    }
    assert(r[1]==HSH_DONE && r[5]==63 && r[6]==63 && r[7]==56);
    assert(getle(r+8,4)==4157 && getle(r+12,4)==9);
    assert(fwrite(r,1,sizeof r,stdout)==sizeof r);
    hsh_tick(&audit,now+41571,false,clock_us);
    hsh_report(now+41571,r);
    assert(r[1]==HSH_FAIL && r[2]==HSH_GUARD && !r[5]);
}
