#include "feedback_window.h"

_Static_assert(FQ_WINDOW<=FQ_EPOCHS,"quiet window exceeds trace");
_Static_assert(FQ_TRACE_PAGE+(FQ_EPOCHS-1)/FQ_PAGE_EPOCHS<=UINT8_MAX,"trace pages exceed ABI");
_Static_assert(5+FQ_PAGE_EPOCHS*AXES<=80,"trace exceeds probe UART buffer");

bool fq_sample(FeedbackWindow *s,uint16_t epoch,unsigned axis,int64_t delta,int32_t velocity)
{
    if(axis>=AXES || epoch!=s->epochs+1u || epoch>FQ_EPOCHS ||
       (s->mask&(1u<<axis)) || delta< -4 || delta>4 || velocity< -1 || velocity>1)
        return false;
    /* Lossless for the diagnostic envelope: 9 positions x 3 velocities. */
    s->current[axis]=(uint8_t)((delta+4)*3+velocity+1);
    s->mask|=1u<<axis;
    return true;
}
bool fq_commit(FeedbackWindow *s,uint16_t epoch)
{
    if(epoch!=s->epochs+1u || epoch>FQ_EPOCHS || s->mask!=ALL_AXES) return false;
    uint16_t group=epoch;
    for(unsigned j=0;j<AXES;j++){
        uint8_t code=s->current[j];
        uint8_t prev=epoch>1?s->trace[epoch-2][j]:code;
        if(code/3!=prev/3) s->changes[j]++;
        if(code%3!=1){s->nonzero[j]++;s->tail[j]=0;}
        else s->tail[j]=(epoch>1 && prev==code)?s->tail[j]+1u:1u;
        if(s->tail[j]>s->longest[j]) s->longest[j]=s->tail[j];
        if(s->tail[j]<group) group=s->tail[j];
        s->trace[epoch-1][j]=code;
    }
    s->epochs=epoch;s->mask=0;s->group_tail=group;
    if(group>s->group_max) s->group_max=group;
    return true;
}
uint8_t fq_page(const FeedbackWindow *s,uint8_t page,uint8_t *out)
{
    if(page<FQ_HEADER_PAGE) return 0;
    out[0]=1;out[1]=page;
    if(page==FQ_HEADER_PAGE){
        putle(out+2,FQ_WINDOW,2);putle(out+4,s->epochs,2);
        putle(out+6,s->group_tail,2);putle(out+8,s->group_max,2);
        for(unsigned j=0;j<AXES;j++){
            putle(out+10+8*j,s->tail[j],2);putle(out+12+8*j,s->longest[j],2);
            putle(out+14+8*j,s->changes[j],2);putle(out+16+8*j,s->nonzero[j],2);
        }
        return 10+8*AXES;
    }
    unsigned first=(page-FQ_TRACE_PAGE)*FQ_PAGE_EPOCHS;
    if(first>=s->epochs) return 0;
    unsigned n=s->epochs-first;
    if(n>FQ_PAGE_EPOCHS)n=FQ_PAGE_EPOCHS;
    putle(out+2,first+1,2);out[4]=(uint8_t)n;
    for(unsigned i=0;i<n;i++)for(unsigned j=0;j<AXES;j++)
        out[5+i*AXES+j]=s->trace[first+i][j];
    return (uint8_t)(5+n*AXES);
}
