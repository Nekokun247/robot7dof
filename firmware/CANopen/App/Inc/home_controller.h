#pragma once
#include "home_sequence.h"
#include "csp_session.h"

/* T17 SIL. No FDCAN, no UART endpoint. One instance per uninterrupted session.
 * All observations MUST be from one epoch. applied is a correlated readback
 * generation, never a CANopen field or a local transmit-complete indication. */
enum HcState { HC_IDLE, HC_HOME, HC_ADOPT, HC_READY, HC_FAULT };
enum HcReason { HC_OK, HC_CONFIG, HC_LINK, HC_STATUS, HC_RESPONSE, HC_POLICY, HC_HANDOFF };
enum HcPhase { HC_NONE, HC_HM_ARM, HC_HM_START, HC_PP_ARM, HC_PP_START,
               HC_PP_RELEASE, HC_SEED };
typedef struct {
    HomeConfig home;
    /* Commissioned raw bounds during search. Any coordinate reset outside
     * these bounds or the per-epoch step bound fails closed. */
    int32_t search_lo[AXES], search_hi[AXES];
    uint32_t home_step[AXES];
    /* Commissioned dynamic limits. Position bounds derived after zeroing. */
    uint32_t step[AXES], accel[AXES], feedback_step[AXES], follow[AXES];
} HcConfig;
typedef struct {
    CspObservation drive;
    uint32_t session, applied, limit_generation;
    uint8_t node, verified, held, limit_seen;
    bool guard;
    /* Verified configuration in the current session, invalidated on reset. */
    uint32_t timeout_ms[AXES];
    int8_t method[AXES], exponent[AXES];
    uint8_t period[AXES];
    int32_t target[AXES];
} HcInput;
typedef struct {
    HomeCommand intent;
    uint32_t session, generation;
    uint16_t control;
    uint8_t phase, mode;
} HcRequest;
typedef struct {
    HcConfig config;
    HomeSequence home;
    CspSession csp;
    HcRequest request;
    int32_t seed[AXES], previous[AXES];
    uint8_t state, reason, node;
    bool running, stop_required;
} HomeController;

/* Plan only. No writes. Require exact readback before accepting a session. */
bool hc_timeout_plan(unsigned j,uint32_t observed_ms,uint32_t *planned_ms);
bool hc_open(HomeController *s,const HcConfig *cfg,const HcInput *in);
bool hc_tick(HomeController *s,const HcInput *in);
/* Repeated reads of a generation are idempotent. Only consume after success.
 * Transport retains the last verified state through dwell and all passive holds. */
bool hc_request(const HomeController *s,HcRequest *out);
/* Available after adoption, including the ten stationary check epochs.
 * HC_READY is the point of ownership transfer to s->csp. */
bool hc_hold(const HomeController *s,uint16_t *cw,int32_t raw[AXES]);
