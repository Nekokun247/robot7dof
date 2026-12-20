#pragma once
#include "co.h"

/* Shared by the virtual HomeTransport and the disabled FDCAN transport.
 * Expedited uploads only. Session, epoch and TX evidence belong to the owner. */
static inline Frame home_upload(unsigned axis,uint16_t index)
{
    Frame f={.id=0x601+axis,.len=8,.d={0x40}};
    putle(f.d+1,index,2);
    return f;
}

static inline uint8_t home_decode_upload(const Frame *q,const Frame *f,unsigned width,uint32_t *value)
{
    if(q->id<0x601 || q->id>0x606 || q->len!=8 || q->d[0]!=0x40 ||
       f->id+0x80!=q->id || f->len!=8 || getle(q->d+1,3)!=getle(f->d+1,3) ||
       (width!=1 && width!=2 && width!=4)) return FEEDBACK;
    if(f->d[0]==0x80){
        *value=getle(f->d+4,4);
        return SDO_ABORT;
    }
    if(f->d[0]!=0x43+4*(4-width)) return FEEDBACK;
    *value=getle(f->d+4,width);
    return OK;
}
