#pragma once
#include "csp_reference.h"
/* Transport-independent group enable/hold/run/disable supervisor.
 * Not a motor endpoint. Caller owns OD setup/read-back, home provenance,
 * independent stop path, heartbeat, lease and paired PDO timestamps. */
enum SessionState { SS_IDLE, SS_CHECK, SS_SHUT, SS_SWITCH, SS_ENABLE, SS_ACTIVE,
                    SS_DISABLE, SS_READY, SS_VOLTAGE, SS_OFF, SS_FAULT };
enum SessionReason { SR_NONE, SR_ADMISSION, SR_FEEDBACK, SR_INTERLOCK, SR_TIMEOUT, SR_REFERENCE };
typedef struct {
    CspMap map[AXES];
    CspEnvelope env[AXES];
    int32_t seed[AXES];
    uint8_t calibrated, homed, setup;
} CspAdmission;
typedef struct {
    CspFeedback feedback;
    int32_t velocity[AXES]; /* actual raw velocity; zero required at admission/off */
    bool healthy, permit, lease;
} CspObservation;
typedef struct {
    CspAdmission admission;
    CspReference ref;
    int32_t target[AXES], previous[AXES];
    uint32_t epoch;
    uint16_t control;
    uint8_t state, reason, axis, age, reached;
    bool adopt_hold;
} CspSession;
/* Legacy nominal mechanical ceilings expressed in calibrated raw counts per
 * epoch and raw counts per epoch squared. No inferred tracking limits. */
bool csp_session_caps(const CspMap *m,unsigned j,uint32_t *step,uint32_t *accel);
bool csp_session_open(CspSession *s,const CspAdmission *a,const CspObservation *o);
/* Adopt an already enabled CSP HOLD after home, without cycling torque.
 * Owner has read back every seed and retains transport ownership until
 * 10 complete stationary epochs have passed. No enable/disable transition. */
bool csp_session_adopt_hold(CspSession *s,const CspAdmission *a,const CspObservation *o);
/* Returns true for a healthy epoch, including rejected actions. The optional
 * result conveys action acceptance separately from transport health. */
bool csp_session_tick(CspSession *s,const CspObservation *o,uint8_t action,const int32_t cd[AXES],uint8_t *action_result);
bool csp_session_tick_raw(CspSession *s,const CspObservation *o,uint8_t action,const int32_t raw[AXES],uint8_t *action_result);
/* False in OFF/FAULT; not a claim that physical drive voltage is off. */
bool csp_session_output(const CspSession *s,uint16_t *control,int32_t target[AXES]);
