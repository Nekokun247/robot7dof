#include "traj_rx.h"
#include <string.h>

/* v0.23 payloads, bounded capture only. No consumer, no synthetic played
 * acknowledgements. 0x3a reads back one exact point for host verification. */
enum { RX_OK, RX_LEN, RX_PARAM, RX_LIMIT, RX_BUSY };
uint8_t traj_receive(TrajRx *r, uint8_t cmd, const uint8_t *p, uint8_t len,
                     uint8_t *out, uint8_t *size)
{
    *size=0;
    if (cmd==0x12) {
        if (len) return RX_LEN;
        r->open=false;
        r->ended=false;
        r->fill=0;
        return RX_OK;
    }
    if (cmd==0x34) {
        if (len!=5 && len!=8) return RX_LEN;
        if (r->open && !r->ended) return RX_BUSY;
        unsigned dt=getle(p,2);
        if (dt<10 || dt>100 || !p[2] || p[2]>RX_POINTS/2 ||
            (len==8 && (p[5]>3 || p[6]>16 || p[7]>100))) return RX_PARAM;
        r->dt=dt;
        r->prefill=p[2];
        r->gain=getle(p+3,2);
        r->mode=len==8?p[5]:3;
        r->look=len==8?p[6]:0;
        if (!r->look) r->look=(100+dt-1)/dt+1;
        r->fb=len==8?p[7]:60;
        r->open=true;
        r->ended=false;
        r->fill=0;
        out[0]=RX_POINTS;
        out[1]=3;
        *size=2;
        return RX_OK;
    }
    if (cmd==0x3a) {
        if (len!=1) return RX_LEN;
        if (!r->open || p[0]>=r->fill) return RX_PARAM;
        memcpy(out,r->points[p[0]],RX_BYTES);
        *size=RX_BYTES;
        return RX_OK;
    }
    if (cmd==0x37) {
        if (len) return RX_LEN;
        memset(out,0,47);
        out[0]=r->open;
        out[1]=r->fill;
        out[2]=RX_POINTS;
        putle(out+3,r->dt,2);
        putle(out+5,r->fill,4);
        out[21]=r->mode;
        out[22]=r->look;
        out[23]=r->fb;
        *size=47;
        return RX_OK;
    }
    if (!r->open) return RX_PARAM;
    if (cmd==0x35) {
        if (len<4+RX_BYTES || len>4+3*RX_BYTES || (len-4)%RX_BYTES) return RX_LEN;
        unsigned first=getle(p,4), count=(len-4)/RX_BYTES;
        if (first>r->fill || r->ended) return RX_PARAM;
        if (first+count>RX_POINTS) return RX_BUSY;
        for (unsigned i=0;i<count;i++) {
            const uint8_t *point=p+4+i*RX_BYTES;
            if (first+i<r->fill) {
                if (memcmp(r->points[first+i],point,RX_BYTES)) return RX_PARAM;
            } else {
                memcpy(r->points[r->fill++],point,RX_BYTES);
            }
        }
    } else if (cmd==0x36) {
        if (len) return RX_LEN;
        r->ended=true;
    } else return RX_PARAM;
    out[0]=1; /* FILL, including frozen capture */
    out[1]=r->fill;
    putle(out+2,r->fill,4);
    putle(out+6,0,4);
    *size=10;
    return RX_OK;
}
