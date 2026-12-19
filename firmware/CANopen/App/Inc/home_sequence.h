#pragma once
#include "csp_reference.h"

/* Pure policy. NO CAN/OD writes; no mapping from unknown vendor flags.
 * Transport must independently establish physical search bounds, mapping,
 * limit polarity, method and stop path before admitting a sequence.
 * Every observation must be fresh, all axes, same 10-ms epoch. */
#define HS_CONFIG_MASK 63u
enum HomeSeqState { HS_IDLE, HS_DELAY, HS_PREPARE, HS_SEARCH, HS_SETTLE,
                    HS_OFFSET, HS_ZERO_SETTLE, HS_HOLD_CONFIRM, HS_DONE, HS_FAULT };
enum HomeSeqError { HS_OK, HS_CONFIG, HS_LIVE, HS_STALE, HS_DRIVE,
                    HS_TIMEOUT, HS_ACK, HS_POSITION };
enum HomeIntent { HI_NONE, HI_PREPARE_HM, HI_START_HM, HI_OFFSET, HI_HOLD };
typedef struct {
    int32_t offset_motor_cd;
    uint32_t host_timeout_ms;
    uint16_t offset_rpm, offset_acc_rpm_s;
} HomeLegacy;
extern const HomeLegacy home_legacy[AXES];
extern const uint8_t home_order[AXES]; /* zero-based */
typedef struct {
    uint32_t counts_per_motor_rev; /* commissioned, NOT default 51200 */
    int8_t motor_sign; /* raw increases for positive LEGACY motor command */
    int8_t method; /* only -4 candidate for this installation; verify first */
    uint32_t drive_timeout_ms;
    int32_t offset_lo, offset_hi; /* certified post-home corridor in raw coordinates */
    uint32_t settle_counts; /* independently commissioned tolerance, 1..4 */
} HomeAxisConfig;
typedef struct {
    HomeAxisConfig axis[AXES];
    uint8_t mapping, method, limit, stop, corridor, timeout; /* independently verified masks */
} HomeConfig;
typedef struct {
    uint32_t epoch;
    uint8_t paired, stationary, fault, held; /* held = drive owner confirms passive target HOLD */
    bool permit, lease, healthy, search_guard;
    int32_t actual[AXES];
    /* Acknowledgment is tagged with the current intent generation, only after
     * correlated drive readback. A start ACK requires the cleared->started
     * transition, not a cached attained bit. done is fresh completion evidence
     * for that same generation (HM attained/offset reached, not merely ACK). */
    uint32_t ack_token, done_token;
} HomeObservation;
typedef struct {
    uint8_t kind, node; /* node 1..6; zero when no action */
    uint32_t token;
    int32_t target; /* HI_OFFSET or HI_HOLD: absolute post-home raw */
    int8_t method;
    uint16_t rpm, acc_rpm_s;
} HomeCommand;
typedef struct {
    HomeConfig config;
    CspMap map[AXES];
    int32_t hold_raw[AXES], settled_raw, offset_target;
    uint32_t epoch, entered, token;
    uint8_t state, error, order_index, homed, axis;
    bool acked;
} HomeSequence;

/* Computes legacy motor-only offset and zero-anchored joint map using
 * independently established scale/sign. No truncation or double gearing. */
bool home_offset_target(const HomeAxisConfig *c,unsigned j,int32_t switch_raw,int32_t *target);
bool home_zero_map(const HomeAxisConfig *c,unsigned j,int32_t zero_raw,CspMap *map);
bool home_sequence_open(HomeSequence *s,const HomeConfig *c,const HomeObservation *o);
bool home_sequence_tick(HomeSequence *s,const HomeObservation *o);
bool home_sequence_command(const HomeSequence *s,HomeCommand *cmd);
/* The owner must continue HOLD and supervise feedback after DONE; the map
 * is valid for the current continuous coordinate session only. */
bool home_sequence_maps(const HomeSequence *s,CspMap out[AXES]);
