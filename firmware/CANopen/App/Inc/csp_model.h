#pragma once
#include "csp_reference.h"
typedef struct {
    CspReference ref;
    uint32_t ticks, samples, hold, hash;
} CspModel;
/* Only for the disabled-drive shadow; synthetic feedback and coefficients. */
bool csp_model_tick(CspModel *m,const uint8_t *point);
uint8_t csp_model_report(const CspModel *m,uint8_t *out);
