#pragma once
#include "pdo_probe.h"
#include "co_hold.h"
#include "home_run.h"

#if CO_GROUP_BENCH
/* T11 bench only. One shared CiA 402 transition, six independent guards. */
typedef struct {
    Hold axis[AXES];
#if CO_GROUP_BENCH == 3
    HomeRun run;
#endif
#if CO_LOCAL_HOME
    int32_t boot_anchor[AXES];
    uint8_t boot_stable;
#endif
    uint8_t node, step, stage, reached, disabled, ack, recovery, fault_stage;
    uint16_t age, held, moved;
    uint32_t started, sent, recovery_at;
    bool pending, configured, finished, stop;
} GroupDrive;
extern GroupDrive bench;
void drive_start(GroupDrive *g, Probe *p, uint32_t now);
bool drive_service(GroupDrive *g, Probe *p, uint32_t now, bool idle, ProbeTx tx);
void drive_sdo(GroupDrive *g, Probe *p, const Frame *f, uint32_t now);
uint8_t drive_control(uint8_t stage);
bool drive_step(GroupDrive *g, Probe *p, uint32_t now);
uint8_t drive_report(const GroupDrive *g, const Probe *p, uint8_t *out);
#endif
