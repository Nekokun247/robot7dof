#include "feedback_window.h"
#include <assert.h>
#include <limits.h>
#include <stdio.h>
#include <string.h>
static FeedbackWindow q;
bool port_send(const Frame *f,unsigned n){(void)f;(void)n;assert(0);return false;}
int main(void)
{
    assert(!fq_sample(&q,1,AXES,0,0));
    assert(!fq_sample(&q,1,0,5,0));
    assert(!fq_sample(&q,1,0,INT64_MIN,0));
    assert(!fq_sample(&q,1,0,0,INT32_MIN));
    assert(!fq_sample(&q,2,0,0,0));
    assert(!fq_commit(&q,1));
    for(unsigned epoch=1;epoch<=FQ_EPOCHS;epoch++){
        for(unsigned j=0;j<AXES;j++){
            int64_t delta=j==1 && epoch>=102?1:0;
            int32_t vel=j==2 && epoch>=900?1:0;
            assert(fq_sample(&q,epoch,j,delta,vel));
            assert(!fq_sample(&q,epoch,j,delta,vel));
            if(j<AXES-1)assert(!fq_commit(&q,epoch));
        }
        assert(fq_commit(&q,epoch));
        assert(!fq_commit(&q,epoch));
        if(epoch==100)assert(q.group_tail==100 && q.group_tail<FQ_WINDOW);
        if(epoch==101)assert(q.group_tail==FQ_WINDOW);
        if(epoch==102)assert(q.group_tail==1);
        if(epoch==899)assert(q.group_tail==798);
        if(epoch==900)assert(q.group_tail==0);
    }
    assert(q.group_max==798 && !q.group_tail && q.changes[1]==1 && q.nonzero[2]==101);
    assert(!fq_sample(&q,FQ_EPOCHS+1,0,0,0));
    uint8_t buf[80];
    assert(fq_page(&q,15,buf)==58 && fq_page(&q,99,buf)==29 && !fq_page(&q,100,buf));
    puts("PASS T22 independent raw window: missing/duplicate/stale epochs, range, exact 101 threshold, position-only change, persistent velocity and capacity");
}
