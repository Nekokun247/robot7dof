#pragma once
#include "co_scan.h"

#define GROUP_CYCLES 1200u
#define GROUP_LEAD_US 2200u
#define GROUP_GUARD_US 500u
enum GroupState { G_IDLE, G_SCAN, G_RUN, G_DONE, G_FAIL };
typedef struct {
    Frame rpdo[AXES], sync;
    uint32_t epoch;
    uint8_t complete;
    bool sealed;
} GroupBatch;

typedef struct {
    GroupBatch batch;
    uint32_t next, sent, detail;
    uint16_t cycles, replies, max_ms, index, sw[AXES], samples[AXES];
    int32_t seed[AXES], position[AXES];
    uint32_t drift[AXES];
    uint8_t state, error, node, sub;
    bool pending;
} Group;

bool group_plan(GroupBatch *b, uint32_t epoch, const int32_t target[AXES]);
bool group_complete(GroupBatch *b, uint32_t epoch, unsigned node, unsigned elapsed_us);
bool group_seal(GroupBatch *b, uint32_t epoch, unsigned elapsed_us);
void group_rx(Group *g, const Frame *f, uint32_t now);
void group_tick(Group *g, const Scan *s, uint32_t now, bool healthy,
                bool (*send)(const Frame *, unsigned));
uint8_t group_report(const Group *g, uint8_t *out);
