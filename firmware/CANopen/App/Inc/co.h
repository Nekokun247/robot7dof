#pragma once
#include <stdbool.h>
#include <stdint.h>
#define AXES 6
#define PERIOD_MS 10
#define ALL_AXES 63u
enum Mode
{
    PP = 1,
    PV = 3,
    HM = 6,
    CSP = 8
};
enum Phase
{
    IDLE,
    SETUP,
    RUN,
    BRAKE,
    HOLD,
    DISARM,
    FAULT
};
enum Error
{
    OK,
    INVALID,
    LOCKED,
    BUSY,
    LIMIT,
    SEQUENCE,
    SDO_ABORT,
    TIMEOUT,
    DRIVE,
    BUS,
    FEEDBACK,
    INTERLOCK,
    LATE,
    FOLLOW,
    MODE_ERROR,
    VELOCITY_LIMIT,
    SETTLING_ERROR,
    POSITION_RATE,
    SUSTAINED_RATE,
    NO_PROGRESS,
    POST_RELEASE,
    POST_UNSTABLE
};
enum Job
{
    TRACK = 0x50,
    POINT,
    JOG,
    HOME,
    SAMPLE,
    STOP,
    OFF,
    KEEP,
    AUX
};
typedef struct
{
    uint16_t id;
    uint8_t len, d[8];
} Frame;
typedef struct
{
    int32_t min_cd, max_cd;
    uint16_t gear, rpm, acc_deg;
    int8_t sign;
} Limits;
extern const Limits limits[AXES];
typedef struct
{
    int32_t actual, velocity, ref, delta;
    uint16_t sw, emcy;
    uint8_t mode;
} Axis;
typedef struct
{
    Axis a[AXES];
    uint32_t pending_at, started, last_pc, last_cycle, abort_code, cycles;
    uint16_t index;
    uint8_t phase, error, mode, mask, node, step, sub, expected, seen1, seen2, seq, job;
    bool pending, cycle_sent, stream, expired;
    int32_t value, next[AXES];
    bool buffered, halted;
} Master;
uint32_t getle(const uint8_t *d, unsigned n);
void putle(uint8_t *d, uint32_t v, unsigned n);
int32_t counts(unsigned j, int32_t cd);
void co_rx(Master *m, const Frame *f, uint32_t now);
void co_tick(Master *m, uint32_t now);
void co_fault(Master *m, uint8_t cause);
uint8_t co_request(Master *m, uint8_t job, uint8_t seq, const uint8_t *p, uint8_t len,
                   uint32_t now);
bool port_send(const Frame *f, unsigned n);
void port_init(void);
uint8_t port_cmd(uint8_t job, uint8_t seq, const uint8_t *p, uint8_t len);
uint8_t port_report(uint8_t *p);

uint8_t port_home_audit(const uint8_t *p,uint8_t len,uint8_t *out,uint8_t *size);
uint8_t port_scan_start(void);
uint8_t port_scan_page(uint8_t node, uint8_t page, uint8_t *out);

uint8_t port_hold_report(uint8_t *out);
uint8_t port_post_report(uint8_t *out);
uint8_t port_session_report(uint8_t *out);
uint8_t port_phase_report(uint8_t *out);

uint8_t port_trace_page(uint8_t page,uint8_t *out);

uint8_t port_group_start(void);
uint8_t port_group_report(uint8_t *out);

uint8_t port_probe_start(bool characterize);
uint8_t port_wire_page(uint8_t page,uint8_t *out);
uint8_t port_probe_report(uint8_t *out);
uint8_t port_probe_trace_page(uint8_t page,uint8_t *out);
uint8_t port_shadow_receive(uint8_t cmd, const uint8_t *p, uint8_t len,
                            uint8_t *out, uint8_t *size);
uint8_t port_drive_report(uint8_t *out, bool stop);
