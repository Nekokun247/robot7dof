#pragma once
#include "co.h"
#include "commission.h"
#include "sync_slot.h"
#include "telemetry_diag.h"
#include "co_group.h"
#include "home_wire.h"

#define PROBE_CYCLES 1000u
enum ProbeState { P_IDLE, P_START, P_OPERATIONAL, P_RUN, P_RESTORE, P_PREOP, P_DONE, P_FAIL };
enum ProbePhase { P_READY, P_BURST, P_SYNC, P_FEEDBACK };

typedef struct {
    uint8_t state, phase, error, failed_state, sent, heartbeat, rx1, rx2;
    uint32_t cycles, paired;
    uint16_t stamp, first, last, fault_id;
    uint32_t rpdo; /* six frames per cycle, HOME can exceed 10922 cycles */
#if CO_CSP_MODEL
    uint8_t failed_phase;
    uint16_t fault_cycle;
    uint32_t fault_period_us; /* actual interval on SYNC gate failure */
#endif
    uint16_t min_gap, max_span, max_feedback, max_late;
    uint16_t sw[AXES], pairs[AXES];
    int32_t target[AXES];
    uint32_t since, next, keep, due;
    bool restored;
#if CO_HOME_WIRE
    HomeWire wire;
#endif
#if CO_GROUP_BENCH
    int32_t actual[AXES], velocity[AXES];
    uint8_t control;
#endif
} Probe;

/* All callbacks serialized by BASEPRI. Only probe.c constructs wire frames. */
typedef bool (*ProbeTx)(const Frame *, bool, uint8_t);
void probe_tick(Probe *p, uint32_t now, uint32_t anchor, bool healthy, bool idle, ProbeTx tx);
void probe_event(Probe *p, uint16_t id, uint8_t len, uint8_t marker, uint16_t stamp,
                 uint32_t us, SyncStats *stats, ProbeTx tx);
void probe_compare(Probe *p, uint32_t us, bool idle, ProbeTx tx);
void probe_rx(Probe *p, const Frame *f, uint16_t stamp);
void probe_fault(Probe *p, uint8_t why, uint16_t id);
uint8_t probe_pack(const Probe *p, const SyncStats *stats, uint8_t *out);
#if CO_HOME_WIRE
bool hw_feedback(Probe *p,unsigned j,int32_t pos,int32_t vel);
bool hw_allow_tx(Probe *p,const Frame *f,bool event,uint8_t marker,uint16_t can_now);
void hw_service(Probe *p,uint32_t now,bool idle,ProbeTx tx);
void hw_event(Probe *p,uint16_t id,uint8_t len,uint16_t stamp);
void hw_receive(Probe *p,const Frame *f,uint16_t stamp);
uint8_t hw_page(const Probe *p,uint8_t page,uint8_t *out);
#endif
