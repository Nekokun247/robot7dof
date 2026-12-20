#include "robot_runtime.h"
#include <assert.h>
#include <stdio.h>
bool port_send(const Frame *f,unsigned n) { (void)f;(void)n;assert(0);return false; }
static void pages(const RobotRuntime *r,uint32_t now,const FeedbackWindow *h)
{
    uint8_t b[48];
    for(unsigned p=7;p<=13;p++){
        unsigned n=robot_readiness_page(r,now,p,h,b);
        assert(n==14);
        for(unsigned i=0;i<n;i++) printf("%02x",b[i]);
        puts("");
    }
}
int main(void)
{
    RobotRuntime r={.phase=RR_UNHOMED,.observed=ALL_AXES,.completed_ms=10};
    FeedbackWindow h={0};
    pages(&r,20,NULL);
    for(unsigned epoch=1;epoch<=FQ_EPOCHS;epoch++){
        for(unsigned j=0;j<AXES;j++){
            unsigned code;
            assert(scanf("%u",&code)==1 && code<=26);
            assert(fq_sample(&h,epoch,j,(int)code/3-4,(int)code%3-1));
        }
        assert(fq_commit(&h,epoch));
    }
    pages(&r,12000,&h);
}
