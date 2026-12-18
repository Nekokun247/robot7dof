#pragma once
#include <stdint.h>
#include <stdbool.h>

/* TIM2 1 MHz; all deadlines are <2^31 us away. Bench single RPDO only.
 * Keep the SYNC request phase fixed for active/passive cycles. Arbitration
 * still affects actual SOF: measure it and fail closed on a late interval. */
#define SYNC_PHASE_US 700u
#define SYNC_RPDO_LEAD_US 350u
#define SYNC_ONLY_LEAD_US 50u
#define SYNC_COMPARE_LATE_US 50u
#define SYNC_PERIOD_MIN_US 9900u
#define SYNC_PERIOD_MAX_US 10100u
enum SyncSlotState { SLOT_IDLE, SLOT_ARMED, SLOT_WAIT_EVENT };
enum SyncSlotResult { SLOT_OK, SLOT_LATE, SLOT_MISSING, SLOT_BAD_EVENT };
typedef struct {
    uint32_t due, epoch;
    uint16_t rpdo_stamp;
    uint8_t state, marker;
    bool rpdo_required, rpdo_seen;
} SyncSlot;

static inline bool slot_arm(volatile SyncSlot *s,uint32_t now,uint32_t tick_anchor,
                            uint32_t epoch,bool rpdo)
{
    uint32_t due=tick_anchor+SYNC_PHASE_US;
    uint32_t lead=due-now;
    if(s->state!=SLOT_IDLE || lead>SYNC_PHASE_US ||
       lead<(rpdo?SYNC_RPDO_LEAD_US:SYNC_ONLY_LEAD_US)) return false;
    s->due=due;s->epoch=epoch;s->marker=(uint8_t)epoch;
    s->rpdo_required=rpdo;s->rpdo_seen=false;s->state=SLOT_ARMED;
    return true;
}
static inline bool slot_rpdo(volatile SyncSlot *s,uint8_t marker,uint16_t stamp)
{
    if(s->state!=SLOT_ARMED || !s->rpdo_required || s->rpdo_seen || s->marker!=marker) return false;
    s->rpdo_stamp=stamp;s->rpdo_seen=true;return true;
}
static inline uint8_t slot_release(volatile SyncSlot *s,uint32_t now,bool idle)
{
    if(s->state!=SLOT_ARMED) return SLOT_BAD_EVENT;
    if(now-s->due>SYNC_COMPARE_LATE_US) return SLOT_LATE;
    if(!idle || (s->rpdo_required && !s->rpdo_seen)) return SLOT_MISSING;
    s->state=SLOT_WAIT_EVENT;return SLOT_OK;
}
static inline bool slot_complete(volatile SyncSlot *s,uint8_t marker,uint16_t stamp,uint32_t *gap)
{
    if(s->state!=SLOT_WAIT_EVENT || marker!=s->marker) return false;
    *gap=s->rpdo_required?(uint32_t)(uint16_t)(stamp-s->rpdo_stamp)*2u:0;
    s->state=SLOT_IDLE;return true;
}
static inline void slot_cancel(volatile SyncSlot *s) {s->state=SLOT_IDLE;}
