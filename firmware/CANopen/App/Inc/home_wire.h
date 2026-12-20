#pragma once
#include "co.h"
#define HW_OBJECTS 8u
#define HW_READS (HW_OBJECTS*AXES)
typedef struct {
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
