#pragma once
#include "co_scan.h"

#define HOLD_KEEP_MS 500u
#define HOLD_GUARD_INTERVAL_MS 10u
#define HOLD_GUARD_SLOT_FIRST_MS 3u
#define HOLD_GUARD_SLOT_LAST_MS 4u
#define HOLD_GUARD_TIMEOUT_MS 25u
#define HOLD_GUARD_MAX_AGE_MS 150u
#define HOLD_CYCLES 10000u
#define HOLD_DRIFT_COUNTS 64
#define HOLD_VELOCITY_RAW 2
/* Experimental raw-count guards, not calibrated physical safety limits.
 * Raw 606C cap unchanged. A one-cycle excursion of 5 counts occurred while
 * catching up in T05b. Keep hard cap and add an absolute-travel window. */
#define MOTION_VELOCITY_RAW 8
#define MOTION_MAX_STEP_COUNTS 8u
#define MOTION_STANDSTILL_STEP_COUNTS 4u
#define MOTION_WINDOW_SAMPLES 10u
#define MOTION_WINDOW_COUNTS 30u
#define MOTION_PROGRESS_CYCLES 25u
#define MOTION_PROGRESS_COUNTS 2
#define RECOVERY_TIMEOUT_MS 300u
#define RECOVERY_SETTLE_MS 20u
enum RecoveryState { R_NONE, R_WAIT_TX, R_WAIT_ACK, R_WAIT_READ, R_WAIT_STATUS,
                     R_CONFIRMED, R_UNCONFIRMED, R_NOT_TOUCHED };
enum Supervision { SUP_NONE, SUP_STANDSTILL, SUP_MOVING, SUP_SETTLING, SUP_PASSIVE };
/* Fixed raw-count excursion, no host-supplied target or speed. */
#define MOTION_COUNTS 256u
#define MOTION_DWELL 100u
#define MOTION_SETTLE 50u
#define MOTION_ENDPOINT_ERROR 16
/* Bench characterization only; not a calibrated physical safety envelope. */
#define POST_CYCLES 50u
#define POST_STABLE_CYCLES 10u
#define POST_DRIFT_COUNTS MOTION_ENDPOINT_ERROR
#define POST_TRAVEL_COUNTS 30u
/* Bounded bench session only, no indefinite energization or arbitrary targets. */
#define BRAKE_TICKS 20u
#define BRAKE_TOTAL (BRAKE_TICKS + MOTION_DWELL)
#define SESSION_MAX_PROFILES 2u
#define SESSION_MIN_HOLD 100u
#define SESSION_MAX_HOLD 500u
#define SESSION_TIMEOUT_MS 45000u
/* T08 only: three explicit moves with supervised, finite HOLD windows. */
#define CONT_MAX_PROFILES 3u
#define CONT_MAX_HOLD 800u
#define CONT_TIMEOUT_MS 70000u
#define MOTION_QUINTIC_RAMP 512u
#define MOTION_CYCLES (3u*MOTION_DWELL+2u*MOTION_COUNTS)
#define MOTION_QUINTIC_CYCLES (3u*MOTION_DWELL+2u*MOTION_QUINTIC_RAMP)
enum MotionProfile { PROFILE_LINEAR, PROFILE_QUINTIC };
enum HoldStage {
    H_IDLE, H_CHECK, H_CHECK_STATUS, H_MODE_W, H_MODE_R, H_PERIOD_W, H_PERIOD_R, H_EXP_R,
    H_POS_R, H_VEL_R, H_SEED_W, H_SEED_R, H_STATUS_R,
    H_NMT_START, H_WAIT_OPERATIONAL, H_SHUT, H_SWITCH, H_ENABLE,
    H_HOLD, H_DISABLE, H_READY, H_VOLTAGE, H_NMT_PREOP, H_WAIT_PREOP, H_DONE, H_FAIL, H_POST_DISABLE, H_SESSION_HOLD
};
typedef struct {
    uint8_t stage, node, check, error, seq, expected, sub, seen;
    uint16_t index, sw, emcy;
    uint32_t started, stage_at, last_keep, sent_at, last_cycle, sync_expected;
    uint32_t cycles, hold_cycles, abort_code, peak_tracking;
    uint32_t sample_cycle, sample_delta, peak_delta, recovery_started, recovery_at;
    uint8_t profile, rate_ring[MOTION_WINDOW_SAMPLES], rate_at, rate_n, progress_age;
    uint16_t rate_sum;
    int8_t progress_sign;
    int32_t progress_anchor;
    int32_t sample_target;
    uint16_t recovery_sw;
    uint8_t sample_stage, sample_supervision, recovery;
    bool recovery_sw_valid, recovery_clock_started;
    int32_t ref, position, velocity;
    int32_t pair_q, pair_v, pre_disable_q, released_q;
    uint32_t post_peak_drift, post_peak_step, post_travel, post_peak_velocity;
    uint8_t post_samples, post_stable;
    bool profile_complete, disabled_observed, release_warning;
    bool brake_requested;
    uint16_t brake_tick;
    int32_t stop_target;
    bool continuous, session, session_next, session_off, session_stopped;
    uint8_t session_completed, session_holds;
    uint16_t session_hold_cycles;
    uint32_t session_total_hold, session_peak_hold_error;
    int8_t direction; /* 0: HOLD; +/-1: bounded motion */
    uint8_t mode;
    uint8_t guard_node, guard_mask, guard_fault_node;
    bool guard_pending;
    uint16_t guard_sw[AXES];
    uint32_t guard_at[AXES], guard_sent_at, guard_reads;
    bool pending, cycle_pending, touched, stop, emergency_attempted, emergency_queued;
} Hold;
/* Shared by command admission and read-only diagnostics. */
enum HoldAdmission {
    HA_READY, HA_LOCKED, HA_PREVIOUS, HA_SCAN_RUNNING, HA_SCAN_ABORTED,
    HA_SCAN_ERRORS, HA_SCAN_QUIET, HA_TX_BUSY, HA_BUS, HA_HEARTBEAT,
    HA_PREOP, HA_PERMIT, HA_SCAN_UNKNOWN, HA_NOT_IDLE
};
#define HOLD_SCAN_QUIET_MS 100u
uint8_t hold_admission(const Hold *h,const Scan *s,uint32_t now,bool configured,
                       bool permit,uint8_t live,uint8_t preop,bool bus_fault,
                       bool tx_idle,bool master_idle);
uint8_t hold_admission_status(uint8_t reason);
typedef bool (*HoldSend)(const Frame *, unsigned);
uint8_t hold_start(Hold *h, uint8_t node, uint8_t seq, uint32_t now);
uint8_t motion_start(Hold *h, uint8_t node, uint8_t seq, uint32_t now, int8_t direction);
uint8_t motion_start_profile(Hold *h,uint8_t node,uint8_t seq,uint32_t now,int8_t direction,uint8_t profile);
enum SessionAction { SESSION_NEXT, SESSION_STOP, SESSION_OFF, SESSION_BRAKE };
uint8_t session_start(Hold *h,uint8_t node,uint8_t seq,uint32_t now,int8_t direction);
uint8_t session_action(Hold *h,uint8_t action,uint8_t seq,uint32_t now);
uint32_t motion_ramp(const Hold *h);
uint32_t motion_cycles(const Hold *h);
uint32_t motion_offset(uint8_t profile,uint32_t k);
int32_t hold_target(const Hold *h);
bool motion_reference_ok(uint8_t node, int32_t ref, int8_t direction);
bool hold_active(const Hold *h);
uint8_t hold_keep(Hold *h, uint8_t seq, uint32_t now);
void hold_fail(Hold *h, uint8_t error);
void hold_rx(Hold *h, const Frame *f, uint32_t now, uint32_t sync_count);
void hold_tick(Hold *h, uint32_t now, bool permit, uint8_t live, uint8_t preop, uint8_t nmt,
               bool bus_fault, bool tx_idle, uint32_t sync_count, HoldSend send);
bool hold_tx_allowed(const Hold *h, const Frame *f, unsigned n);
bool hold_preflight_value(uint8_t node, unsigned object, uint32_t value);

void hold_sample(Hold *h,int32_t q,int32_t v);
void hold_brake_next(Hold *h,uint32_t now);
