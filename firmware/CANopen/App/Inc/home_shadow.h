#pragma once
#include "home_audit.h"
#if CO_HOME_AUDIT
/* Single CAN task owner. UART queues a one-shot request and reads snapshots. */
enum ShadowHomeState { HSH_IDLE, HSH_QUEUED, HSH_RUNNING, HSH_DONE, HSH_FAIL };
enum ShadowHomeError { HSH_OK, HSH_GUARD, HSH_CONFIG, HSH_LEASE, HSH_TIME, HSH_PROTOCOL, HSH_RESULT };
bool hsh_queue(uint32_t now);
void hsh_tick(const HomeAudit *audit,uint32_t now,bool healthy,uint32_t (*clock_us)(void));
uint8_t hsh_report(uint32_t now,uint8_t *out);
#endif
