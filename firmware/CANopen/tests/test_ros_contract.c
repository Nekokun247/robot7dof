/* Offline legacy UART trajectory ABI regression. No driver or HAL linked. */
#include "traj_rx.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { BEGIN=0x34, POINTS=0x35, END=0x36, STATUS=0x37, STOP_CMD=0x12, READBACK=0x3a };
_Static_assert(RX_BYTES==7*4+2, "legacy point size");
_Static_assert(RX_POINTS==64, "legacy buffer capacity");

/* The capture API must never send a CAN frame. */
bool port_send(const Frame *f, unsigned n)
{
    (void)f; (void)n;
    assert(!"unexpected CAN transmission from capture path");
    return false;
}

static void point(uint8_t *p, unsigned i)
{
    for (unsigned j=0; j<7; ++j) {
        int32_t q=(int32_t)(i*101+j*17+1);
        if ((i+j)&1) q=-q;
        putle(p+4*j,(uint32_t)q,4);
    }
    putle(p+28,i%3?0:1500+i,2);
}

static void unchanged(TrajRx *r, uint8_t cmd, uint8_t *p, uint8_t len)
{
    TrajRx before;
    memcpy(&before,r,sizeof before);
    uint8_t out[96], n=255;
    assert(traj_receive(r,cmd,p,len,out,&n)!=0);
    assert(n==0);
    assert(!memcmp(r,&before,sizeof before));
}

static void status(TrajRx *r, unsigned fill, unsigned dt)
{
    uint8_t out[96], n=0;
    assert(!traj_receive(r,STATUS,NULL,0,out,&n));
    assert(n==47 && out[0]==1 && out[1]==fill && out[2]==64);
    assert(getle(out+3,2)==dt && getle(out+5,4)==fill);
    assert(getle(out+9,4)==0); /* no played points in capture-only mode */
    assert(getle(out+13,4)==0 && getle(out+17,4)==0);
}

int main(void)
{
    TrajRx r={0};
    uint8_t out[96], n, data[96]={10,0,4,110,0,3,0,60};
    unchanged(&r,POINTS,data,34);
    unchanged(&r,END,data,0);
    for (unsigned i=0;i<96;i++)
        if(i!=5 && i!=8) unchanged(&r,BEGIN,data,i);
    data[0]=9; unchanged(&r,BEGIN,data,8);
    data[0]=101; unchanged(&r,BEGIN,data,8);
    data[0]=10; data[2]=0; unchanged(&r,BEGIN,data,8);
    data[2]=33; unchanged(&r,BEGIN,data,8);
    data[2]=4; data[5]=4; unchanged(&r,BEGIN,data,8);
    data[5]=3; data[6]=17; unchanged(&r,BEGIN,data,8);
    data[6]=0; data[7]=101; unchanged(&r,BEGIN,data,8);
    data[7]=60;
    assert(!traj_receive(&r,BEGIN,data,8,out,&n) && n==2 && out[0]==64 && out[1]==3);
    unchanged(&r,BEGIN,data,8);
    status(&r,0,10);
    assert(r.mode==3 && r.look==11 && r.fb==60);

    /* Full 100 Hz legacy source sequence (10 ms per point), every joint signed.
       Actual scheduling/serial timing is deliberately not simulated here. */
    for(unsigned first=0;first<63;first+=3) {
        putle(data,first,4);
        for(unsigned k=0;k<3;k++) point(data+4+k*RX_BYTES,first+k);
        assert(!traj_receive(&r,POINTS,data,94,out,&n));
        assert(n==10 && out[0]==1 && out[1]==first+3);
        assert(getle(out+2,4)==first+3 && getle(out+6,4)==0);
        assert(!traj_receive(&r,POINTS,data,94,out,&n) && r.fill==first+3);
        status(&r,first+3,10);
    }
    /* Overlap plus append accepted; conflict and capacity overflow do not mutate. */
    putle(data,62,4); point(data+4,62); point(data+34,63); point(data+64,64);
    unchanged(&r,POINTS,data,94);
    data[4]^=1; unchanged(&r,POINTS,data,64); data[4]^=1;
    assert(!traj_receive(&r,POINTS,data,64,out,&n) && r.fill==64);
    for(unsigned i=0;i<64;i++) {
        uint8_t ref[RX_BYTES]; point(ref,i); data[0]=i;
        assert(!traj_receive(&r,READBACK,data,1,out,&n) && n==RX_BYTES);
        assert(!memcmp(out,ref,RX_BYTES));
    }
    data[0]=64; unchanged(&r,READBACK,data,1);
    for(unsigned i=0;i<96;i++) if(i!=34 && i!=64 && i!=94) unchanged(&r,POINTS,data,i);
    putle(data,UINT32_MAX,4); unchanged(&r,POINTS,data,34);
    unchanged(&r,END,data,1); unchanged(&r,STOP_CMD,data,1);
    assert(!traj_receive(&r,END,NULL,0,out,&n) && r.ended);
    assert(!traj_receive(&r,END,NULL,0,out,&n) && r.ended);
    status(&r,64,10);
    putle(data,0,4); point(data+4,0); unchanged(&r,POINTS,data,34);
    assert(!traj_receive(&r,STOP_CMD,NULL,0,out,&n) && !r.open && !r.ended && !r.fill);
    data[0]=0; unchanged(&r,READBACK,data,1);
    memset(data,0,sizeof data); data[0]=100; data[2]=32;
    assert(!traj_receive(&r,BEGIN,data,5,out,&n));
    status(&r,0,100);
    puts("PASS ROS legacy TRAJ payload/ABI, full buffer, signed J1..J7, overlap, retry, bounds, END, STOP (capture only)");
}
