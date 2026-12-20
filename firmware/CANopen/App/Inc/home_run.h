#pragma once
#include "pdo_probe.h"
#include "home_sequence.h"
#if CO_GROUP_BENCH == 3
/* Raw position before HM is relative to the current search start.
 * After HM the drive rebases to zero. Treat these as separate coordinates. */
typedef struct {
    int8_t search_sign, motor_sign;
    uint8_t origin_dir;
    uint32_t travel, max_step, timeout_ms;
    int32_t offset_lo, offset_hi;
    uint16_t rpm, follow, settle;
} RunAxis;
extern const RunAxis installed_home[AXES];
extern const uint8_t installed_mask;
enum RunPhase { HR_IDLE, HR_MODE_HM, HR_ARM, HR_SEARCH, HR_SETTLE,
                HR_MODE_CSP, HR_SEED, HR_OFFSET, HR_ZERO, HR_HOLD };
typedef struct {
    uint8_t phase, axis, order, homed, requested, pending, mode[AXES];
    uint16_t age, stable;
    bool running;
    int32_t start, previous, anchor, goal, zero[AXES];
} HomeRun;
bool hr_valid(void);
bool hr_setup(unsigned j,unsigned index,unsigned sub,uint32_t value);
void hr_slot(HomeRun *h,Probe *p,uint32_t now,bool idle,ProbeTx tx);
void hr_ack(HomeRun *h,Probe *p,const Frame *f);
bool hr_step(HomeRun *h,Probe *p);
uint8_t hr_control(const HomeRun *h,unsigned j,uint8_t group);
#endif
