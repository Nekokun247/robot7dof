#include "telemetry_diag.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    uint32_t last = 0;
    assert(telemetry_due(9, &last, 10) == 0);
    assert(telemetry_due(11, &last, 10) == 1 && last == 10);
    assert(telemetry_due(43, &last, 10) == 3 && last == 40);
    assert(telemetry_due(43, &last, 10) == 0);
    last = UINT32_MAX - 4;
    assert(telemetry_due(5, &last, 10) == 1 && last == 5);
    SyncStats s = {0};
    sync_observe(&s, 65000, UINT32_MAX - 4999);
    sync_observe(&s, (uint16_t)(65000 + 5000), 5000);
    assert(s.events == 2 && s.periods == 1 && s.min_us == 10000 && s.max_us == 10000);
    sync_observe(&s, (uint16_t)(65000 + 10010), 15020);
    assert(s.periods == 2 && s.max_us == 10020 && s.sum_us == 20020);
    sync_observe(&s, 500, 200000);
    assert(s.excluded == 1 && s.periods == 2);
    s.valid = false;
    sync_observe(&s, 5500, 210000);
    assert(s.periods == 2);
    puts("PASS diagnostic scheduler, rollover, SYNC period and long-gap exclusion");
}
