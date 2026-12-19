#pragma once
#include "co.h"

/* The drive's coordinate is NOT the legacy motor command coordinate.
 * All maps require an independently commissioned anchor and signed scale.
 * num/den is the magnitude of raw CANopen counts per joint centidegree. */
typedef struct {
    int32_t anchor_cd, anchor_raw;
    uint32_t num, den;
    int8_t sign;
} CspMap;
typedef struct {
    int32_t lo, hi;
    uint32_t max_step, max_accel, max_follow, max_feedback_step;
} CspEnvelope;
typedef struct {
    uint32_t epoch;
    uint8_t paired;
    int32_t actual[AXES];
    uint16_t sw[AXES];
    uint8_t mode[AXES];
} CspFeedback;
enum CspState { CS_IDLE, CS_HOLD, CS_RUN, CS_BRAKE, CS_OFF_PENDING, CS_OFF, CS_FAULT };
enum CspAction { CS_KEEP, CS_START, CS_SAMPLE, CS_END, CS_STOP, CS_REQUEST_OFF };
enum CspReason { CS_NONE, CS_BAD_CONFIG, CS_BAD_FEEDBACK, CS_BAD_TARGET, CS_UNDERRUN,
                 CS_STOPPED, CS_BAD_END, CS_EXTERNAL_FAULT };
enum CspResult { CS_OK, CS_REJECTED, CS_FAILED };
typedef struct {
    CspMap map[AXES];
    CspEnvelope env[AXES];
    int32_t ref[AXES], delta[AXES], actual[AXES];
    uint32_t epoch;
    uint8_t state, reason, fault_axis;
} CspReference;
bool csp_map_forward(const CspMap *m, unsigned j, int32_t cd, int32_t *raw);
bool csp_map_inverse(const CspMap *m, unsigned j, int32_t raw, int32_t *cd);
bool csp_map_bounds(const CspMap *m, unsigned j, int32_t *lo, int32_t *hi);
/* 10ms reference only. Caller must supply all-axis calibrated maps and
 * commissioned raw-unit dynamic limits. No implicit default or motor I/O. */
bool csp_open(CspReference *s, const CspMap map[AXES], const CspEnvelope env[AXES],
              uint8_t calibrated, const CspFeedback *f);
uint8_t csp_step(CspReference *s, const CspFeedback *f, uint8_t action,
                 const int32_t joint_cd[AXES]);
/* Raw samples already converted by commissioned resampler; same envelope,
 * feedback and group-atomic guards as centidegree input. */
uint8_t csp_step_raw(CspReference *s,const CspFeedback *f,uint8_t action,const int32_t raw[AXES]);
bool csp_get_reference(const CspReference *s, int32_t raw[AXES]);
bool csp_off_confirm(CspReference *s, const CspFeedback *f);
void csp_fault(CspReference *s, uint8_t reason, uint8_t axis);
