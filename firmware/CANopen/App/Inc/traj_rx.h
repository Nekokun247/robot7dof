#pragma once
#include "co.h"
#define RX_POINTS 64u
#define RX_BYTES 30u
typedef struct {
    uint8_t points[RX_POINTS][RX_BYTES];
    uint8_t fill, prefill, mode, look, fb;
    uint16_t dt, gain;
    bool open, ended;
} TrajRx;
uint8_t traj_receive(TrajRx *r, uint8_t cmd, const uint8_t *p, uint8_t len,
                     uint8_t *out, uint8_t *size);
