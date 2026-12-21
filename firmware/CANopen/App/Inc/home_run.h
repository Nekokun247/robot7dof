#pragma once
#include "pdo_probe.h"
#include "home_sequence.h"
#if CO_GROUP_BENCH == 3
/* Raw position before HM is relative to the current search start.
 * After HM the drive rebases to zero. Treat these as separate coordinates. */
typedef struct {
    int8_t search_sign, motor_sign;
    uint8_t origin_dir, system_dir;
    uint32_t travel, max_step;
    int32_t offset_lo, offset_hi;
    uint16_t rpm, follow, settle;
} RunAxis;
extern const RunAxis installed_home[AXES];
extern const uint8_t installed_mask;
enum RunPhase { HR_IDLE, HR_MODE_HM, HR_ARM, HR_SEARCH, HR_SETTLE,
                HR_MODE_CSP, HR_SEED, HR_OFFSET, HR_ZERO, HR_HOLD,
                HR_SHUTDOWN, HR_SWITCH_ON, HR_ENABLE, HR_CANCEL,
                HR_MODE_PP, HR_PP_ARM, HR_PP_ACK, HR_PP_RELEASE };
typedef struct {
    uint8_t phase, axis, order, homed, requested, pending, mode[AXES];
    uint16_t age, stable, last_target_step;
    uint8_t enabled;
    bool start_sent;
    uint32_t request_at, start_cycle, timeout_ms[AXES];
    bool running;
#if CO_LOCAL_HOME
    bool start_request, cancel_request, cancel_requires_csp;
    bool stop_inhibit, parked, park_request, parking, servo_request;
    uint32_t home_started;
#if CO_ROS2
    uint32_t tracking[AXES][2];
#endif
    int32_t stable_anchor;
    uint8_t config_bad, config_node, config_sub;
    uint16_t config_index;
    uint32_t config_value;
    uint8_t home_error, fault_axis, fault_phase;
    uint16_t fault_sw, fault_age;
    int32_t fault_actual, fault_target, fault_previous;
#endif
    int32_t start, previous, anchor, goal, zero[AXES];
} HomeRun;
#if CO_LOCAL_HOME
typedef struct {
    bool stable, raw;
    uint32_t changed_at;
} HomeSwitch;
/* 0.10 degree at the joint output, rounded down to whole motor counts. */
uint32_t hr_position_tolerance(unsigned j);
/* Supervision is not an arrival criterion; never tighten the old gross
 * following guard when the requested joint tolerance is smaller. */
uint32_t hr_follow_guard(unsigned j);
void hr_switch_init(HomeSwitch *s, bool on, uint32_t now);
void hr_switch_tick(HomeSwitch *s, HomeRun *h, bool on, uint32_t now);
#endif
bool hr_valid(void);
bool hr_setup(HomeRun *h,unsigned j,unsigned index,unsigned sub,uint32_t value);
void hr_slot(HomeRun *h,Probe *p,uint32_t now,bool idle,ProbeTx tx);
void hr_ack(HomeRun *h,Probe *p,const Frame *f);
bool hr_step(HomeRun *h,Probe *p,uint32_t now);
uint8_t hr_control(const HomeRun *h,unsigned j,uint8_t group);
#endif
