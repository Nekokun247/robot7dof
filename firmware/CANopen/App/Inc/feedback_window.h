#pragma once
#include "co.h"

/* T22 diagnostic-only discrete observations. No physical units, no motion
 * admission and no use of PRE-OP SDO timestamps as PDO epochs. */
#define FQ_EPOCHS 1000u
#define FQ_WINDOW 101u /* 100 inter-sample periods, nominally 1 s */
#define FQ_PAGE_EPOCHS 12u
#define FQ_HEADER_PAGE 15u
#define FQ_TRACE_PAGE 16u
typedef struct {
    uint8_t trace[FQ_EPOCHS][AXES], current[AXES], mask;
    uint16_t epochs, group_tail, group_max;
    uint16_t tail[AXES], longest[AXES], changes[AXES], nonzero[AXES];
} FeedbackWindow;

/* Accept exactly one bounded observation per axis and epoch. */
bool fq_sample(FeedbackWindow *s,uint16_t epoch,unsigned axis,int64_t delta,int32_t velocity);
/* Called only after all PDOs, status, SYNC, and scheduled SDO pass. */
bool fq_commit(FeedbackWindow *s,uint16_t epoch);
/* Terminal-only ownership is enforced by caller. */
uint8_t fq_page(const FeedbackWindow *s,uint8_t page,uint8_t *out);
