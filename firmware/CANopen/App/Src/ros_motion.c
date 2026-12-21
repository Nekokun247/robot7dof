#include "ros_motion.h"
#if CO_ROS2
#include "app_config.h"
#include <stdlib.h>
#include <string.h>

/* RobotLink status bytes differ from the CAN commissioning protocol. */
enum { R_OK, R_LENGTH, R_PARAM, R_LIMIT, R_BUSY, R_UNKNOWN, R_OFFLINE, R_HOME, R_UNHOMED };
static const uint16_t vmax[7]={400,400,500,600,900,900,900}; /* 0.1 degree/s */
static int32_t angle(const uint8_t *point,unsigned j)
{
    return (int32_t)getle(point+4*j,4);
}
static int32_t divide(int64_t v,int32_t d)
{
    return (int32_t)((v+(v<0?-d/2:d/2))/d);
}
int32_t rm_angle(const HomeRun *h,unsigned j,int32_t raw)
{
    int64_t d=(int64_t)raw-h->zero[j];
    return divide(d*36000*installed_home[j].motor_sign*limits[j].sign,51200*limits[j].gear);
}
bool rm_active(const RosMotion *r)
{
    return r->state==RM_FILL || r->state==RM_RUN || r->state==RM_STARVED;
}
void rm_abort(RosMotion *r)
{
    if(rm_active(r))r->state=RM_ABORTED;
    r->substep=0;
}
static unsigned fill(const RosMotion *r)
{
    return rm_active(r)?r->next-r->played:0;
}
static void short_status(const RosMotion *r,uint8_t *out,uint8_t *n)
{
    out[0]=r->state;out[1]=fill(r);
    putle(out+2,r->next,4);putle(out+6,r->played,4);*n=10;
}
static bool valid_step(const RosMotion *r,const uint8_t *pt,int32_t tail[7],
                       int32_t delta[7],uint32_t index)
{
    unsigned grip=getle(pt+28,2);
    if(grip && (grip<GRIPPER_MIN_US || grip>GRIPPER_MAX_US))return false;
    for(unsigned j=0;j<7;j++){
        int32_t q=angle(pt,j);
        if(q<(j<6?limits[j].min_cd:-12500) || q>(j<6?limits[j].max_cd:12500))return false;
        int64_t step=(int64_t)q-tail[j];
        unsigned v=j<6?r->velocity[j]:vmax[j];
        unsigned a=j<6?r->accel[j]:360;
        /* First sample is the bridge's measured start. Account for J7
         * readback noise and centidegree rounding of adjacent samples. */
        if(!index){
            if(llabs(step)>(j<6?10:250))return false;
        }else{
            if(llabs(step)*10000>(int64_t)v*r->dt*r->percent+10000)return false;
            if(llabs(step-delta[j])*10000>(int64_t)a*r->dt*r->dt+20000)return false;
        }
        delta[j]=index?(int32_t)step:0;
        tail[j]=q;
    }
    return true;
}
static uint8_t append(RosMotion *r,const uint8_t *p,uint8_t len)
{
    if(len<4+RM_SIZE || len>4+3*RM_SIZE || (len-4)%RM_SIZE)return R_LENGTH;
    uint32_t first=getle(p,4),count=(len-4)/RM_SIZE;
    if(first>r->next || count>UINT32_MAX-first || r->next-first>RM_CAP)return R_PARAM;
    if(first+count>r->played && first+count-r->played>RM_CAP)return R_BUSY;
    int32_t tail[7],delta[7];
    memcpy(tail,r->tail,sizeof tail);memcpy(delta,r->delta,sizeof delta);
    for(unsigned i=0;i<count;i++){
        const uint8_t *pt=p+4+i*RM_SIZE;
        if(first+i<r->next){
            if(memcmp(pt,r->data[(first+i)%RM_CAP],RM_SIZE))return R_PARAM;
        }else if(!valid_step(r,pt,tail,delta,first+i))return R_LIMIT;
    }
    /* Commit only after the entire batch passes, including any retries. */
    for(unsigned i=0;i<count;i++)if(first+i>=r->next){
        memcpy(r->data[r->next%RM_CAP],p+4+i*RM_SIZE,RM_SIZE);
        ++r->next;
    }
    memcpy(r->tail,tail,sizeof tail);memcpy(r->delta,delta,sizeof delta);
    return R_OK;
}
uint8_t rm_command(RosMotion *r,uint8_t cmd,const uint8_t *p,uint8_t len,
                   uint8_t *out,uint8_t *n,uint32_t now,bool ready,const int32_t start[7])
{
    *n=0;
    if(rm_active(r) && now-r->last_rx>=r->watchdog)rm_abort(r);
    if(cmd==0x12){
        if(len!=1 || p[0]!=255)return R_PARAM;
        rm_abort(r);return R_OK;
    }
    if(cmd==0x37){
        if(len)return R_LENGTH;
        if(rm_active(r))r->last_rx=now;
        memset(out,0,21);out[0]=r->state;out[1]=fill(r);out[2]=RM_CAP;
        putle(out+3,r->dt,2);putle(out+5,r->next,4);putle(out+9,r->played,4);
        putle(out+13,r->underruns,4);*n=21;return R_OK;
    }
    if(!ready)return R_UNHOMED;
    if(cmd==0x16){
        if(len!=24)return R_LENGTH;
        if(rm_active(r))return R_BUSY;
        for(unsigned j=0;j<6;j++)if(!getle(p+2*j,2)||!getle(p+12+2*j,2))return R_PARAM;
        for(unsigned j=0;j<6;j++){
            unsigned v=getle(p+2*j,2),a=getle(p+12+2*j,2);
            r->velocity[j]=v<vmax[j]?v:vmax[j];
            r->accel[j]=a<limits[j].acc_deg?a:limits[j].acc_deg;
        }
        return R_OK;
    }
    if(cmd==0x34){
        if(rm_active(r))return R_BUSY;
        if(len!=5 && len!=8)return R_LENGTH;
        unsigned dt=getle(p,2);
        if((dt!=10 && dt!=20) || !p[2] || p[2]>32 ||
           (len==8 && (p[5]!=3 && p[5]!=1)))return R_PARAM;
        for(unsigned j=0;j<6;j++)if(len==5 || p[5]!=3 || !r->velocity[j]){
            r->velocity[j]=vmax[j];r->accel[j]=limits[j].acc_deg;
        }
        memcpy(r->from,start,sizeof r->from);memcpy(r->tail,start,sizeof r->tail);
        memset(r->delta,0,sizeof r->delta);
        r->next=r->played=r->underruns=r->substep=0;
        r->state=RM_FILL;r->dt=dt;r->prefill=p[2];r->ended=r->online=r->j7_pending=false;
        r->last_rx=now;r->watchdog=250;r->percent=100;
        out[0]=RM_CAP;out[1]=3;*n=2;return R_OK;
    }
    if(cmd==0x28){
        if(len && len!=4)return R_LENGTH;
        if(len){
            unsigned wd=getle(p,2);
            if(!rm_active(r) || wd<50 || wd>250 || p[2]>100 || p[3]>1)return R_PARAM;
            r->watchdog=wd;r->percent=p[2];r->online=p[3];r->last_rx=now;
            if(!r->percent)rm_abort(r);
        }
        memset(out,0,13);putle(out,r->watchdog,2);out[2]=r->percent;out[3]=r->online;*n=13;
        return R_OK;
    }
    if(cmd!=0x35 && cmd!=0x36)return R_UNKNOWN;
    uint8_t status=R_OK;
    if(cmd==0x36 && len)status=R_LENGTH;
    else if(cmd==0x36 && r->state==RM_DONE)status=R_OK;
    else if(!rm_active(r))status=R_PARAM;
    else if(cmd==0x36){
        if(!r->next)status=R_PARAM;
        else r->ended=true;
    }else if(r->ended)status=R_PARAM;
    else if(r->state==RM_STARVED && now-r->empty_at>=r->watchdog){
        rm_abort(r);status=R_PARAM;
    }else status=append(r,p,len);
    if(status==R_OK || status==R_BUSY)r->last_rx=now;
    if(status==R_LIMIT)rm_abort(r);
    short_status(r,out,n);return status;
}

/* Called once per complete, validated PDO epoch, before the next burst.
 * No direct CAN writes. The six references change as a single group. */
void rm_tick(RosMotion *r,HomeRun *h,Probe *p,uint32_t now,RosOutput *o)
{
    *o=(RosOutput){0};
    if(!rm_active(r))return;
    if(h->phase!=HR_HOLD || h->homed!=ALL_AXES || h->enabled!=ALL_AXES ||
       h->stop_inhibit || h->park_request || h->parking || h->start_request ||
       p->error || now-r->last_rx>=r->watchdog)goto abort;
    if(r->state==RM_FILL && !r->ended && fill(r)<r->prefill)return;
    if(!fill(r)){
        if(r->ended){
            /* An online END can arrive after the last point was drained. */
            if(r->j7_pending){
                o->j7=J7_CENTER_US+divide(2*r->from[6],27);
                o->duration=60;r->j7_pending=false;r->state=RM_RUN;
                return;
            }
            r->state=RM_DONE;o->finish=true;
        }else if(r->state!=RM_STARVED){
            r->state=RM_STARVED;r->underruns++;r->empty_at=now;
        }
        return;
    }
    const uint8_t *pt=r->data[r->played%RM_CAP];
    unsigned ticks=r->dt/PERIOD_MS;
    unsigned k=r->substep+1;
    int32_t next[6];
    for(unsigned j=0;j<6;j++){
        int32_t q=angle(pt,j);
        int64_t end=(int64_t)h->zero[j]+(int64_t)installed_home[j].motor_sign*counts(j,q);
        int64_t d=end-p->target[j];
        if(end<INT32_MIN || end>INT32_MAX)goto abort;
        if(llabs(d)>INT32_MAX)goto abort;
        next[j]=p->target[j]+divide(d,ticks-k+1);
        unsigned cap=(r->velocity[j]*r->percent+999)/1000+1;
        if(!r->played && cap<10)cap=10;
        if(llabs((int64_t)next[j]-p->target[j])>llabs(counts(j,cap))+1)goto abort;
    }
    memcpy(p->target,next,sizeof next);
    r->state=RM_RUN;r->substep=k;
    if(k==ticks){
        for(unsigned j=0;j<7;j++)r->from[j]=angle(pt,j);
        r->played++;r->substep=0;
        o->grip=getle(pt+28,2);
        /* The single-wire J7 bus has a different period from CAN SYNC. */
        r->j7_pending=true;
        if((r->played*r->dt)%60==0 || (r->ended && !fill(r))){
            o->j7=J7_CENTER_US+divide(2*r->from[6],27);
            o->duration=60;
            r->j7_pending=false;
            o->slot=fill(r)*r->dt>=60 || r->online;
        }
    }
    return;
abort:
    rm_abort(r);o->stop=true;
}
#endif
