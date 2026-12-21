#pragma once
#include "co.h"

#define SCAN_PAGE_SIZE 8u
#if CO_LOCAL_HOME
#define SCAN_INTERVAL_MS 2u /* One correlated SDO at a time; no standstill wait. */
#else
#define SCAN_INTERVAL_MS 20u
#endif
#define SCAN_TIMEOUT_MS 100u
enum ScanState { SCAN_IDLE, SCAN_RUNNING, SCAN_DONE, SCAN_ABORTED };
enum ScanResult { SCAN_UNREAD, SCAN_OK, SCAN_TIMEOUT, SCAN_SDO_ABORT, SCAN_FORMAT, SCAN_BUS };
typedef struct { uint16_t index; uint8_t sub, size; } ScanObject;
typedef struct { uint32_t value; uint8_t status; } ScanEntry;
/* Fixed whitelist, same order on PC and MCU. */
#define SCAN_OBJECTS 36u
extern const ScanObject scan_objects[SCAN_OBJECTS];
typedef struct {
    ScanEntry result[AXES][SCAN_OBJECTS];
    uint32_t last_send, sent_at, completed_at;
    uint8_t state, node, object;
    bool pending;
} Scan;
uint16_t scan_ok_count(const Scan *s);
bool scan_start(Scan *s, uint32_t now);
void scan_tick(Scan *s, uint32_t now, bool bus_fault, bool (*send)(const Frame *, unsigned));
void scan_rx(Scan *s, const Frame *f, uint32_t now);
bool scan_read_frame(const Frame *f);
