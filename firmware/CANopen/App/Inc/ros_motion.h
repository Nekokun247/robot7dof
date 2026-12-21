#pragma once
#include "home_run.h"
#if CO_ROS2
enum RosState { RM_IDLE, RM_FILL, RM_RUN, RM_STARVED, RM_DONE, RM_ABORTED };
enum { RM_CAP=64, RM_SIZE=30, RM_TLM=84 };
typedef struct {
    uint8_t data[RM_CAP][RM_SIZE];
    uint32_t next,played,last_rx,underruns,empty_at;
    uint16_t dt,watchdog;
    uint8_t state,prefill,substep,percent;
    bool ended,online,j7_pending;
    int32_t from[7],tail[7],delta[7];
    uint16_t velocity[6],accel[6];
} RosMotion;
typedef struct {
    uint16_t j7,grip,duration;
    bool stop,finish,slot;
} RosOutput;
bool rm_active(const RosMotion *r);
void rm_abort(RosMotion *r);
uint8_t rm_command(RosMotion *r,uint8_t cmd,const uint8_t *p,uint8_t len,
                   uint8_t *out,uint8_t *n,uint32_t now,bool ready,const int32_t start[7]);
void rm_tick(RosMotion *r,HomeRun *h,Probe *p,uint32_t now,RosOutput *o);
int32_t rm_angle(const HomeRun *h,unsigned j,int32_t raw);
uint8_t port_ros_command(uint8_t cmd,const uint8_t *p,uint8_t len,uint8_t *out,uint8_t *n);
void port_ros_tick(HomeRun *h,Probe *p,uint32_t now);
#endif
