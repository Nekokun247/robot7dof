#pragma once
#include "co_group.h"
#include "home_sequence.h"
#include "feedback_window.h"

/* Single writer: CAN owner. No transmit callback or motion state in this ABI. */
enum RobotPhase { RR_BOOT, RR_INITIALIZING, RR_UNHOMED, RR_DIAGNOSTIC, RR_FAULT };
enum Evidence { EV_UNKNOWN, EV_CANDIDATE, EV_VERIFIED };
typedef struct {
    uint8_t node;
    const Limits *joint;
    const HomeLegacy *home;
    uint8_t mechanics, position_scale, velocity_scale, polarity, method, stop;
} RobotProfile;
typedef struct {
    uint8_t phase, fault, observed;
    bool expired;
    uint32_t completed_ms;
    int32_t raw[AXES];
    uint16_t sw[AXES];
} RobotRuntime;

bool robot_profile(unsigned axis, RobotProfile *profile);
void robot_update(RobotRuntime *r, const Group *g, uint32_t now, uint8_t live,
                  uint8_t preop, uint8_t fault, bool diagnostic);
bool robot_can_probe(const RobotRuntime *r, uint32_t now);
uint8_t robot_page(const RobotRuntime *r, uint32_t now, unsigned page, uint8_t *out);
uint8_t port_robot_page(uint8_t page, uint8_t *out);

/* Additional read-only RPC pages 7..13. Evidence bits are stable ABI.
 * Physical calibration never inferred from an inventory or raw window. */
enum CommissionField {
    RC_MECHANICS, RC_POSITION_SCALE, RC_VELOCITY_SCALE, RC_MOTOR_POLARITY,
    RC_HOME_METHOD, RC_STOP_PATH, RC_LIMIT_POLARITY, RC_SEARCH_CORRIDOR,
    RC_OFFSET_CORRIDOR, RC_TIMEOUT, RC_INTERPOLATION, RC_PROFILE_UNITS,
    RC_SETTLE_THRESHOLD, RC_FIELD_COUNT
};
#define RC_REQUIRED ((1u << RC_FIELD_COUNT)-1u)
/* history is optional and must be a completed, restored T22 observation.
 * It is historical even within the same boot, never a HomeObservation. */
uint8_t robot_readiness_page(const RobotRuntime *r, uint32_t now, unsigned page,
                             const FeedbackWindow *history, uint8_t *out);
