#pragma once
#include "home_controller.h"

/* Host and locked MCU simulation only. No peripheral callbacks. Frame arrays are logical
 * batches, never a schedule for transmitting on a live bus. */
#if defined(T18_SIL) || CO_HOME_AUDIT
enum HtError { HT_OK, HT_ORDER, HT_CONFIG, HT_FRAME, HT_TIMEOUT, HT_ABORT, HT_MISMATCH, HT_POLICY };
typedef struct {
    uint32_t velocity, accel, decel; /* independently certified OD raw values */
    uint16_t motor_rpm, motor_acc;
} HtProfile;
typedef struct {
    uint32_t session, epoch;
    Frame rpdo[AXES], sdo; /* one SDO after TPDO collection, len=0 if absent */
} HtBatch;
typedef struct {
    HomeController controller;
    HtProfile profile[AXES];
    HtBatch batch;
    CspObservation sample;
    uint32_t generation, expected, abort_code;
    uint16_t last_age;
    uint8_t stage, rx1, rx2, error, width;
    bool pending, synced, answered;
} HomeTransport;
/* Begin with a clean, independently verified CSP HOLD observation. */
bool ht_open(HomeTransport *t,const HcConfig *cfg,const HcInput *start,const HtProfile profile[AXES]);
bool ht_begin(HomeTransport *t,const HcInput *live,HtBatch *out);
/* Independent TX event collector supplies six confirmed RPDOs and SYNC. */
bool ht_sync(HomeTransport *t,uint32_t session,uint32_t epoch,uint8_t sent,
             uint32_t interval_us,uint32_t last_rpdo_gap_us);
/* Owner supplies a correlated SYNC epoch and elapsed microseconds since SOF.
 * Only TPDO1/2 and the single matching SDO response are accepted here. */
bool ht_rx(HomeTransport *t,uint32_t session,uint32_t epoch,uint16_t age_us,const Frame *frame);
/* Evidence supplies independent interlocks, target echoes and limit proof.
 * TPDO feedback and applied request IDs are derived by the transport. */
bool ht_finish(HomeTransport *t,const HcInput *evidence);
#endif
