#include "feedback_audit.h"
#include "home_upload.h"

/* Bracket every row with SW. Controlword and error code are read,
 * not changed. Raw velocity is observed, never a motion authorization. */
const ScanObject fa_objects[FA_FIELDS]={
    {0x6041,0,2},{0x6040,0,2},{0x603f,0,2},{0x6063,0,4},
    {0x6064,0,4},{0x606c,0,4},{0x6041,0,2}
};
_Static_assert(FA_TOTAL<=UINT16_MAX,"T21 counter capacity");
_Static_assert(FA_DEADLINE_MS<=UINT16_MAX,"T21 timestamp capacity");
_Static_assert(FA_TOTAL*SCAN_INTERVAL_MS<FA_DEADLINE_MS,"T21 schedule exceeds deadline");

static unsigned field(const FeedbackAudit *s){return s->received%FA_FIELDS;}
static unsigned axis(const FeedbackAudit *s){return (s->received/FA_FIELDS)%AXES;}
static void fail(FeedbackAudit *s,uint8_t reason,uint16_t id,uint32_t detail,uint32_t now)
{
    if(s->state==FA_FAIL) return;
    s->state=FA_FAIL;s->reason=reason;s->fault_id=id;s->detail=detail;
    s->pending=false;s->completed=now;
}
bool fa_start(FeedbackAudit *s,uint32_t now)
{
    if(s->state!=FA_IDLE) return false;
    /* Static storage starts zeroed. No restart or long memset under IRQ mask. */
    s->state=FA_RUN;s->started=now;s->last_send=now-SCAN_INTERVAL_MS;
    return true;
}
bool fa_allowed(const FeedbackAudit *s,const Frame *f)
{
    if(s->state!=FA_RUN || !s->pending || s->received>=FA_TOTAL) return false;
    const ScanObject *o=&fa_objects[field(s)];
    return f->id==0x601+axis(s) && f->len==8 && f->d[0]==0x40 &&
        getle(f->d+1,3)==o->index && !getle(f->d+4,4);
}
void fa_tick(FeedbackAudit *s,uint32_t now,bool healthy,bool idle,bool (*send)(const Frame *))
{
    if(s->state!=FA_RUN && s->state!=FA_DONE) return;
    if(!healthy){fail(s,FA_INTERLOCK,0,0,now);return;}
    if(s->state==FA_DONE) return;
    if(now-s->started>=FA_DEADLINE_MS ||
       (s->pending && now-s->sent>=SCAN_TIMEOUT_MS)){
        fail(s,FA_TIMEOUT,(uint16_t)(0x581+axis(s)),fa_objects[field(s)].index,now);return;
    }
    if(s->pending || !idle || now-s->last_send<SCAN_INTERVAL_MS) return;
    Frame q=home_upload(axis(s),fa_objects[field(s)].index);
    s->pending=true;s->sent=s->last_send=now;
    if(!send(&q)){fail(s,FA_BUS,(uint16_t)q.id,0,now);return;}
    s->requests++;
}
void fa_rx(FeedbackAudit *s,const Frame *f,uint32_t now)
{
    if(s->state!=FA_RUN && s->state!=FA_DONE) return;
    if(f->id>=0x701 && f->id<=0x706){
        if(f->len!=1 || f->d[0]!=127) fail(s,FA_INTERLOCK,(uint16_t)f->id,0,now);
        return;
    }
    if(f->id<0x581 || f->id>0x586){
        fail(s,FA_INTERLOCK,(uint16_t)f->id,0,now);return;
    }
    if(s->state!=FA_RUN || !s->pending || s->received>=FA_TOTAL ||
       now-s->sent>=SCAN_TIMEOUT_MS || now-s->started>=FA_DEADLINE_MS){
        fail(s,FA_FORMAT,(uint16_t)f->id,0,now);return;
    }
    unsigned j=axis(s), k=field(s);
    const ScanObject *o=&fa_objects[k];
    Frame q=home_upload(j,o->index);
    uint32_t raw=0;
    uint8_t status=home_decode_upload(&q,f,o->size,&raw);
    if(status!=OK){
        fail(s,status==SDO_ABORT?FA_ABORT:FA_FORMAT,(uint16_t)f->id,
             status==SDO_ABORT?raw:o->index,now);return;
    }
    s->values[s->received]=raw;
    s->elapsed_ms[s->received]=(uint16_t)(now-s->started);
    s->received++;s->pending=false;
    if(((k==0 || k==6) && (raw&0x6fu)!=0x40u) ||
       ((k==1 || k==2) && raw)){
        fail(s,FA_INTERLOCK,(uint16_t)f->id,raw,now);return;
    }
    if(k==4){
        int32_t p=(int32_t)raw;
        if(!(s->anchor_mask&(1u<<j))){
            s->anchor[j]=p;s->anchor_mask|=1u<<j;
        }
        int64_t drift=(int64_t)p-s->anchor[j];
        if(drift>FA_DRIFT_LIMIT || drift< -(int64_t)FA_DRIFT_LIMIT){
            fail(s,FA_DRIFT,(uint16_t)f->id,raw,now);return;
        }
    }
    if(s->received==FA_TOTAL){s->state=FA_DONE;s->completed=now;}
}
/* Header ABI=1, only page contents frozen; post-DONE interlock can latch FAIL. */
uint8_t fa_report(const FeedbackAudit *s,uint8_t *out)
{
    out[0]=1;out[1]=s->state;out[2]=s->reason;out[3]=AXES;
    out[4]=FA_ROUNDS;out[5]=FA_FIELDS;out[6]=s->pending;out[7]=s->anchor_mask;
    putle(out+8,s->received,2);putle(out+10,s->requests,2);
    putle(out+12,s->started,4);putle(out+16,s->state>=FA_DONE?s->completed-s->started:0,4);
    putle(out+20,s->fault_id,2);putle(out+22,s->detail,4);
    return 26;
}
uint8_t fa_page(const FeedbackAudit *s,uint16_t row,uint8_t *out)
{
    if(s->state<FA_DONE || row>=FA_ROWS || row*FA_FIELDS>=s->received) return 0;
    unsigned n=s->received-row*FA_FIELDS;
    if(n>FA_FIELDS)n=FA_FIELDS;
    out[0]=1;putle(out+1,row,2);out[3]=(uint8_t)n;
    for(unsigned k=0;k<n;k++){
        putle(out+4+8*k,s->elapsed_ms[row*FA_FIELDS+k],4);
        putle(out+8+8*k,s->values[row*FA_FIELDS+k],4);
    }
    return (uint8_t)(4+8*n);
}
