#pragma once
#include <stdint.h>
#include <stdbool.h>

/* Diagnostic-only circular history. Writers are serialized by caller:
 * CAN ISR (priority 5), masked TIM2 ISR, or task critical section.
 * Never log payloads, allocate, transmit, or change admission here. */
#define CAN_TRACE_CAP 48u
#define CAN_TRACE_PAGE 4u
#define CAN_TRACE_RECORD_BYTES 20u
#define CAN_TRACE_HEADER_BYTES 4u
enum CanTraceKind {
    CT_ARM=1, CT_REQUEST, CT_TX_EVENT, CT_RX, CT_FAULT, CT_TERMINAL
};
enum CanTraceOrigin {
    CTO_NONE, CTO_ARM, CTO_COMPARE_ARM, CTO_PERMIT, CTO_COMPARE,
    CTO_EVENT_LOST, CTO_EVENT_READ, CTO_EVENT_TYPE, CTO_RPDO,
    CTO_SYNC, CTO_PERIOD, CTO_PERIOD_INVALID, CTO_UNEXPECTED_TX,
    CTO_FOREIGN, CTO_DRIVE
};
typedef struct {
    uint32_t tim2_us, cycle, aux;
    uint16_t id, stamp, can_now;
    uint8_t kind, detail;
} CanTraceRecord;
typedef struct {
    CanTraceRecord rec[CAN_TRACE_CAP];
    uint8_t next, count;
    bool frozen;
} CanTrace;
static inline void can_trace_add(CanTrace *t, CanTraceRecord r)
{
    if(t->frozen) return;
    t->rec[t->next]=r;
    if(++t->next==CAN_TRACE_CAP) t->next=0;
    if(t->count<CAN_TRACE_CAP) t->count++;
}
static inline const CanTraceRecord *can_trace_at(const CanTrace *t,unsigned i)
{
    if(i>=t->count) return 0;
    return &t->rec[(t->next+CAN_TRACE_CAP-t->count+i)%CAN_TRACE_CAP];
}
static inline void can_trace_freeze(CanTrace *t) {t->frozen=true;}
