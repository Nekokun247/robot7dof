#pragma once
#include "co.h"
#include "commission.h"
#if CO_CSP_MODEL
#include "csp_model.h"
#endif
#define SHADOW_CAP 64u
#define SHADOW_BYTES 30u
#define SHADOW_MAX_POINTS 4096u
#define SHADOW_HASH_INIT 2166136261u

enum ShadowState { SH_IDLE=0, SH_FILL=1, SH_RUN=2, SH_DONE=4, SH_ABORT=5 };
enum ShadowError { SH_NONE, SH_UNDERRUN, SH_INCOMPLETE, SH_STOPPED, SH_TRANSPORT, SH_MODEL };
typedef struct {
    uint8_t point[SHADOW_CAP][SHADOW_BYTES];
    uint32_t head, tail, ticks, hold, peak_fill, min_fill, hash;
    uint8_t state, error, dt, prefill, skip;
    bool ended;
#if CO_CSP_MODEL
    CspModel model;
#endif
} Shadow;
/* Diagnostic-only consumer. Never outputs a motor reference or frame. */
extern Shadow shadow;
uint8_t shadow_receive(Shadow *s, uint8_t cmd, const uint8_t *p, uint8_t len,
                       uint8_t *out, uint8_t *size);
bool shadow_ready(const Shadow *s);
bool shadow_tick(Shadow *s);
void shadow_abort(Shadow *s, uint8_t reason);
uint8_t shadow_report(const Shadow *s, uint8_t *out);
