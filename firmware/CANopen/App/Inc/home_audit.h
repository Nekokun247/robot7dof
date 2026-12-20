#pragma once
#include "co_scan.h"
/* Dedicated read-only inventory; no actuator, NMT or OD write path. */
#define HOME_AUDIT_COUNT 36u
#define HOME_AUDIT_PAGE 8u
#define HOME_DIRECTION_COUNT 12u
enum HomeAuditState { HA_IDLE, HA_RUN, HA_DONE, HA_FAIL };
enum HomeAuditReason { HOME_AUDIT_NONE, HOME_AUDIT_INTERLOCK, HOME_AUDIT_TIMEOUT, HOME_AUDIT_FORMAT, HOME_AUDIT_BUS, HOME_AUDIT_MOTION };
typedef struct {
    ScanEntry result[AXES][HOME_AUDIT_COUNT];
    uint32_t started, completed, last_send, sent;
    uint16_t replies, aborts;
    uint8_t state, reason, node, object;
    bool pending, repeatable, direction, preflight, transport;
} HomeAudit;
extern const ScanObject home_audit_objects[HOME_AUDIT_COUNT];
extern const ScanObject home_direction_objects[HOME_DIRECTION_COUNT];
bool home_audit_start(HomeAudit *s,uint32_t now);
/* T15 only: explicitly start another stationary snapshot, never after FAIL. */
bool home_audit_start_repeat(HomeAudit *s,uint32_t now);
/* T15A fast stationary snapshot; distinct report/page ABI, no writes. */
bool home_direction_start(HomeAudit *s,uint32_t now);
bool home_transport_audit_start(HomeAudit *s,uint32_t now);
bool home_preflight_start(HomeAudit *s,uint32_t now);
bool home_audit_allowed(const HomeAudit *s,const Frame *f);
void home_audit_tick(HomeAudit *s,uint32_t now,bool healthy,bool idle,bool (*send)(const Frame *));
void home_audit_rx(HomeAudit *s,const Frame *f,uint32_t now);
uint8_t home_audit_report(const HomeAudit *s,uint8_t *out);
uint8_t home_audit_page(const HomeAudit *s,uint8_t node,uint8_t page,uint8_t *out);
