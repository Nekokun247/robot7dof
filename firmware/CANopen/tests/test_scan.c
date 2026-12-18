#include "co_scan.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static Frame last;
static unsigned sends;
static bool allow_send = true;
static bool send(const Frame *f, unsigned n)
{
    assert(n == 1 && scan_read_frame(f));
    last = *f;
    sends++;
    return allow_send;
}
bool port_send(const Frame *f, unsigned n) { return send(f,n); }
static Frame response(uint8_t cmd, uint32_t value)
{
    Frame f = last;
    f.id -= 0x80;
    f.d[0] = cmd;
    putle(f.d+4,value,4);
    return f;
}
int main(void)
{
    Scan s = {0};
    assert(scan_start(&s, UINT32_MAX-5));
    assert(!scan_start(&s, 0));
    scan_tick(&s, UINT32_MAX-5, false, send);
    assert(s.pending && sends==1 && last.id==0x601);
    Frame f = response(0x43, 402);
    f.id++;
    scan_rx(&s,&f,0);
    assert(s.pending);
    f = response(0x43, 402);
    f.d[3]++;
    scan_rx(&s,&f,0);
    assert(s.pending);
    f = response(0x43, 402);
    scan_rx(&s,&f,0);
    assert(!s.pending && s.result[0][0].value==402);
    scan_tick(&s, 13, false, send);
    assert(sends==1);
    scan_tick(&s, 14, false, send);
    assert(sends==2);
    f=response(0x43, 1); /* wrong expedited size for heartbeat period */
    scan_rx(&s,&f,15);
    assert(s.result[0][1].status==SCAN_FORMAT);
    scan_tick(&s,34,false,send);
    f=response(0x80,0x06020000);
    scan_rx(&s,&f,35);
    assert(s.result[0][2].status==SCAN_SDO_ABORT && s.result[0][2].value==0x06020000);
    scan_tick(&s,54,false,send);
    f=response(0x43, 1);
    scan_rx(&s,&f,154);
    assert(s.pending);
    scan_tick(&s,154,false,send);
    assert(s.result[0][3].status==SCAN_TIMEOUT);
    scan_tick(&s,155,false,send);
    scan_rx(&s,&f,155); /* stale response cannot satisfy next object */
    assert(s.pending);
    scan_tick(&s,156,true,send);
    assert(s.state==SCAN_ABORTED && !s.pending && !scan_start(&s,157));
    assert(s.result[0][4].status==SCAN_BUS);
    Scan all={0};
    assert(scan_start(&all,0));
    unsigned start=sends;
    for (unsigned j=0;j<AXES;j++)
        for (unsigned i=0;i<SCAN_OBJECTS;i++) {
            uint32_t now=(j*SCAN_OBJECTS+i)*20;
            scan_tick(&all,now,false,send);
            assert(all.pending && last.id==0x601+j);
            assert(getle(last.d+1,2)==scan_objects[i].index && last.d[3]==scan_objects[i].sub);
            f=response(0x43+4*(4-scan_objects[i].size),0x12345678);
            scan_rx(&all,&f,now+1);
            assert(all.result[j][i].status==SCAN_OK);
        }
    assert(all.state==SCAN_DONE && sends-start==AXES*SCAN_OBJECTS);
    assert(!scan_start(&all,9000));
    f=last; f.d[0]=0x23; assert(!scan_read_frame(&f));
    f=last; f.d[4]=1; assert(!scan_read_frame(&f));
    f=last; f.id=0x80; assert(!scan_read_frame(&f));
    f=last; f.d[1]=0xff; assert(!scan_read_frame(&f));
    f=last; f.len=7; assert(!scan_read_frame(&f));
    Scan noack={0}; scan_start(&noack,0); allow_send=false;
    scan_tick(&noack,0,false,send);
    assert(noack.state==SCAN_ABORTED);
    puts("PASS read-only scan whitelist, all 216 reads, timeout, abort, malformed, unrelated, rollover, bus failure");
}
