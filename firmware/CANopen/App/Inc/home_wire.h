#pragma once
#include "co.h"
#include "commission.h"
#if CO_FEEDBACK_WINDOW
#include "feedback_window.h"
#endif
#define HW_OBJECTS 8u
#define HW_READS (HW_OBJECTS*AXES)
/* Diagnostic observation limits, not physical standstill criteria. Only
 * T20C may continue on isolated +/-1 raw samples. */
#define HW_CHAR_BUDGET 10u
typedef struct {
    uint16_t samples, positive, negative, run, max_run, first_nonzero, last_nonzero;
    int32_t pos_min,pos_max,pos_last,vel_min,vel_max;
    uint32_t max_step,max_drift;
} HwFeedback;
typedef struct {
    uint8_t characterize; /* 0 strict, 1 T20C, 2 T22 */
#if CO_FEEDBACK_WINDOW
    FeedbackWindow qualification;
#endif
    HwFeedback feedback[AXES];
    Frame request;
    /* Only the first failing RX frame. No implied frame on timer/TX faults. */
    Frame fault_frame;
    int32_t fault_target;
    uint16_t fault_epoch, fault_stamp, fault_sw;
    uint8_t fault_rx, fault_sw_valid, follow_flags;
    uint16_t epoch,last_pdo,queue_age,index,tx_age,max_tx,max_rx,max_roundtrip,max_drift;
    uint32_t abort_code,values[AXES][HW_OBJECTS];
    uint8_t queued,confirmed,replies,width;
} HomeWire;
