#pragma once
#include "co_scan.h"

/* T21: exclusive, finite PRE-OP read-only acquisition. No motion evidence. */
#define FA_ROUNDS 48u
#define FA_FIELDS 7u
#define FA_ROWS (FA_ROUNDS*AXES)
#define FA_TOTAL (FA_ROWS*FA_FIELDS)
#define FA_DEADLINE_MS 60000u
#define FA_DRIFT_LIMIT 4u
enum FaState { FA_IDLE, FA_RUN, FA_DONE, FA_FAIL };
enum FaReason { FA_NONE, FA_INTERLOCK, FA_TIMEOUT, FA_FORMAT, FA_BUS, FA_ABORT, FA_DRIFT };
typedef struct {
    /* Separate arrays avoid padding and unaligned accesses. The observation
     * deadline is < 65536 ms; serialize timestamps as uint32 on UART. */
    uint32_t values[FA_TOTAL];
    uint16_t elapsed_ms[FA_TOTAL];
    int32_t anchor[AXES];
    uint32_t started, completed, last_send, sent, detail;
    uint16_t received, requests, fault_id;
    uint8_t state, reason, anchor_mask;
    bool pending;
} FeedbackAudit;
extern const ScanObject fa_objects[FA_FIELDS];
bool fa_start(FeedbackAudit *s,uint32_t now);
bool fa_allowed(const FeedbackAudit *s,const Frame *f);
void fa_tick(FeedbackAudit *s,uint32_t now,bool healthy,bool idle,bool (*send)(const Frame *));
void fa_rx(FeedbackAudit *s,const Frame *f,uint32_t now);
uint8_t fa_report(const FeedbackAudit *s,uint8_t *out);
uint8_t fa_page(const FeedbackAudit *s,uint16_t row,uint8_t *out);
