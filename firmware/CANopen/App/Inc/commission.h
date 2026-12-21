#pragma once
// A build must be commissioned before any motion is accepted.
#ifndef CO_ARM
#define CO_ARM 0
#endif
#ifndef CO_PROFILE
#define CO_PROFILE 0
#endif
#ifndef CO_HOME_METHOD
#define CO_HOME_METHOD 0
#endif
// Raw object units. Zero locks profile modes until bench verified.
#ifndef CO_PP_SPEED
#define CO_PP_SPEED 0
#endif
#ifndef CO_RAMP
#define CO_RAMP 0
#endif
#ifndef CO_JOG_MAX
#define CO_JOG_MAX 0
#endif
/* X42S PP units from ZDT configuration trace: 10 RPM -> 100,
 * 20 RPM/s -> 20 for both acceleration and deceleration.
 * Zero explicitly inhibits local HOME without changing boot HOLD. */
#ifndef CO_PP_V_PER_RPM
#define CO_PP_V_PER_RPM 10
#endif
#ifndef CO_PP_A_PER_RPM_S
#define CO_PP_A_PER_RPM_S 1
#endif
#define CO_FOLLOW_COUNTS 512
#ifndef CO_AUX
#define CO_AUX 0
#endif

#ifndef CO_LOCAL_HOME
#define CO_LOCAL_HOME 0
#endif
#ifndef CO_ROS2
#define CO_ROS2 0
#endif
#if CO_ROS2 && !CO_LOCAL_HOME
#error "ROS 2 requires the local HOME owner"
#endif
#ifndef CO_GROUP_BENCH
#define CO_GROUP_BENCH 0
#endif
#ifndef CO_PDO_PROBE
#define CO_PDO_PROBE 0
#endif
#ifndef CO_TRAJ_RX
#define CO_TRAJ_RX 0
#endif
#ifndef CO_TRAJ_SHADOW
#define CO_TRAJ_SHADOW 0
#endif
#if (CO_TRAJ_SHADOW != 0 && CO_TRAJ_SHADOW != 1) || (CO_TRAJ_SHADOW && !CO_PDO_PROBE)
#error "T12 shadow requires disabled-drive PDO probe"
#endif
#ifndef CO_HOLD_NODE
#define CO_HOLD_NODE 0
#endif
#if CO_HOLD_NODE < 0 || CO_HOLD_NODE > 6
#error "CO_HOLD_NODE must be 0..6"
#endif

#ifndef CO_MOTION_TEST
#define CO_MOTION_TEST 0
#endif
#if (CO_MOTION_TEST != 0 && CO_MOTION_TEST != 1) || (CO_MOTION_TEST && !CO_HOLD_NODE)
#error "CO_MOTION_TEST requires explicit bench node and 0/1 selection"
#endif

#if CO_GROUP_BENCH < 0 || CO_GROUP_BENCH > 3 || (CO_GROUP_BENCH && (CO_HOLD_NODE || CO_PDO_PROBE || CO_TRAJ_RX))
#error "Invalid six-drive bench configuration"
#endif
#if (CO_PDO_PROBE && CO_TRAJ_RX) || ((CO_PDO_PROBE || CO_TRAJ_RX) && CO_HOLD_NODE)
#error "Conflicting test builds"
#endif

#if CO_LOCAL_HOME && CO_GROUP_BENCH != 3
#error "CO_LOCAL_HOME requires CO_GROUP_BENCH=3"
#endif
#if CO_GROUP_BENCH == 3 && (CO_ARM || CO_PROFILE || CO_AUX)
#error "Exclusive HOME build required"
#endif
#ifndef CO_CSP_MODEL
#define CO_CSP_MODEL 0
#endif
#if (CO_CSP_MODEL != 0 && CO_CSP_MODEL != 1) || (CO_CSP_MODEL && (!CO_TRAJ_SHADOW || !CO_PDO_PROBE || CO_ARM || CO_AUX || CO_GROUP_BENCH || CO_HOLD_NODE || CO_TRAJ_RX))
#error "T13 CSP model requires exclusive disabled-drive shadow"
#endif

#ifndef CO_HOME_AUDIT
#define CO_HOME_AUDIT 0
#endif
#if (CO_HOME_AUDIT != 0 && CO_HOME_AUDIT != 1) || (CO_HOME_AUDIT && (CO_ARM || CO_AUX || CO_PROFILE || CO_GROUP_BENCH || CO_PDO_PROBE || CO_TRAJ_RX || CO_HOLD_NODE || CO_MOTION_TEST))
#error "T14, T15, T15A, T16, T18 and T19 home audit must be exclusive read-only build"
#endif

#ifndef CO_HOME_WIRE
#define CO_HOME_WIRE 0
#endif
#if (CO_HOME_WIRE != 0 && CO_HOME_WIRE != 1) || (CO_HOME_WIRE && (!CO_PDO_PROBE || CO_HOME_AUDIT || CO_GROUP_BENCH || CO_TRAJ_RX || CO_TRAJ_SHADOW || CO_CSP_MODEL || CO_HOLD_NODE || CO_ARM || CO_AUX || CO_PROFILE || CO_MOTION_TEST))
#error "T20 requires exclusive disabled PDO probe"
#endif

#ifndef CO_FEEDBACK_AUDIT
#define CO_FEEDBACK_AUDIT 0
#endif
#if (CO_FEEDBACK_AUDIT != 0 && CO_FEEDBACK_AUDIT != 1) || (CO_FEEDBACK_AUDIT && !CO_HOME_AUDIT)
#error "T21 requires exclusive read-only home audit base"
#endif

#ifndef CO_FEEDBACK_WINDOW
#define CO_FEEDBACK_WINDOW 0
#endif
#if (CO_FEEDBACK_WINDOW != 0 && CO_FEEDBACK_WINDOW != 1) || (CO_FEEDBACK_WINDOW && !CO_HOME_WIRE)
#error "T22 requires exclusive disabled PDO wire probe"
#endif
