/* Drive the actual MCU audit scanner and serialize its pages for the host test. */
#include "home_audit.h"
#include <assert.h>
#include <stdio.h>
static HomeAudit audit;
static Frame request;
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
static bool capture(const Frame *f)
{
    assert(home_audit_allowed(&audit,f) && f->d[0]==0x40 && getle(f->d+4,4)==0);
    request=*f;
    Frame bad=*f;
    bad.d[0]=0x2f;
    assert(!home_audit_allowed(&audit,&bad));
    return true;
}
static void emit(const uint8_t *buf,unsigned n)
{
    assert(n && n<=76);
    for(unsigned i=0;i<n;i++) printf("%02x",buf[i]);
    puts("");
}
int main(int argc,char **argv)
{
    uint8_t buf[76];
    uint32_t now=UINT32_MAX-100;
    emit(buf,home_audit_report(&audit,buf));
    (void)argv;
    if(argc==2) assert(home_transport_audit_start(&audit,now));
    else assert(home_preflight_start(&audit,now));
    assert(!home_transport_audit_start(&audit,now));
    assert(!home_preflight_start(&audit,now));
    for(unsigned i=0;i<HOME_AUDIT_COUNT;i++){
        for(unsigned j=0;j<AXES;j++){
            home_audit_tick(&audit,now,true,true,capture);
            unsigned index,sub,width,v;
            assert(scanf("%u%u%u%u",&index,&sub,&width,&v)==4);
            assert(request.id==0x601+j && getle(request.d+1,2)==index && request.d[3]==sub);
            Frame f={.id=0x581+j,.len=8,.d={0x43+4*(4-width),request.d[1],request.d[2],sub}};
            putle(f.d+4,v,width);
            home_audit_rx(&audit,&f,now+2);
            assert(!audit.pending && audit.state!=HA_FAIL);
            now+=20;
        }
    }
    assert(audit.state==HA_DONE && audit.replies==216);
    assert(!home_audit_start_repeat(&audit,now) && !home_direction_start(&audit,now));
    emit(buf,home_audit_report(&audit,buf));
    for(unsigned j=1;j<=AXES;j++)
        for(unsigned p=0;p<5;p++) emit(buf,home_audit_page(&audit,j,p,buf));
    Frame reset={.id=0x701,.len=1};
    home_audit_rx(&audit,&reset,now);
    assert(audit.state==HA_FAIL && !home_preflight_start(&audit,now));
    emit(buf,home_audit_report(&audit,buf));
}
