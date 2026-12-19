# CANopen migration — ROS 2 compatibility and acceptance gates

Baseline: STM32 v0.3.2b, commit 39f3a56b032d9451b39934b1ac91a6fe7e8ad694.
The v0.3.2b baseline audit was an offline checkpoint. v0.3.3 adds an
opt-in disabled-drive shadow test without changing the baseline powered
test behavior. v0.3.4 adds a calibrated reference core and a synthetic
T13 consumer; legacy ROS bridge is still not a production motion endpoint.
v0.3.5 provides a transport-independent session supervisor and raw-count
reference interface, plus T14 read-only homing evidence. Resampling,
real feedback adapter and hardware owner are still pending.
This is not a declaration of ROS 2 or loaded-arm readiness.

## Architecture to preserve

ROS 2 Jazzy / existing robot application → UART → STM32G474 →
CANopen CiA 402 (six X42S drives, J1–J6). J7 and gripper remain on the
existing ZL servo bus (independent scheduling). ROS 2 owns the desired path
and timing; STM32 executes and validates setpoints, converts physical units,
and reports fresh measured state. The fixed quintic/linear bench profiles
are diagnostic stimuli, not replacements for the ROS 2 planner.

The 100 Hz period refers to STM32 CAN scheduling and the telemetry
publication target, not a guarantee that all seven physical measurements
are fresh every 10 ms. J7 feedback has separate latency/age requirements.

## Legacy contract audit

Compared with the old firmware's App/Inc/pc_link.h, App/Src/pc_link.c,
App/Src/robot.c (Robot_BuildState), and App/Src/traj.c (v0.23 protocol):

| Interface | Legacy | v0.3.2b | Integration requirement |
|---|---|---|---|
| UART | 921600 8N1; default telemetry every 50 ms | 460800 8N1; 100 Hz diagnostic telemetry | Select baud explicitly in host, preserve framing |
| Frame | AA55, length, cmd, seq, payload, CRC16-CCITT | Same framing; extended TX payload up to 208 bytes | Update parser limit only for CANopen; distinguish protocol versions |
| PING 0x01 | 14-byte data: firmware + driver versions | ASCII CO01 | Explicit version negotiation, no silent fallback |
| GET_STATE 0x02 / C0 | 84-byte state: angles in cdeg, flags, servo PWM, trajectory state | 95-byte state / 207-byte diagnostic telemetry, raw six-axis CAN values | Implement version-aware decoder; no casting or positional reuse of old state |
| 0x03 | Set telemetry period, u16 | Read diagnostic, empty payload | Resolve command collision explicitly |
| 0x34–0x37 | Buffered playback, fill/next/played, 64-point ring | Optional 64-point RAM capture only; played=0 | Preserve wire ABI; implement bounded consumer and truthful status |
| 0x28–0x2A | Online safety, trim, scale | Not implemented as legacy playback functions | Must implement required semantics before enabling existing online ROS control |
| STOP 0x12 | Stop/abort trajectory | Mode-specific bench/capture behavior | Production normal stop must be distinct from explicit drive OFF and faults |
| Home, limits, J7, gripper | Existing protocol and calibration | Full integration not commissioned | Validate sign, ratio, origin, travel, servo timing and feedback before allowing movement |

Host audit completed against gpt/main at
4976c271358386f72ed3dbc102792a0d6ad5a3df. The actual host sources are in
`robot7dof_bridge/robot7dof_bridge/`. See the host contract below.
Hardware execution is still unverified.
Some legacy payloads are already supported in the optional capture image,
but ACK means RAM acceptance only. Gain validation differs from legacy
(legacy gain defaults to 110 for 0 and requires 100..200); capture stores
metadata. BEGIN replay while open is rejected BUSY; POINTS replay after
END is rejected. Neither should be mistaken for a host-wide retry policy.
The capture build is mutually exclusive with powered tests.

## Actual ROS 2 host contract (gpt/main)

| Host source | Actual behavior | Migration implication |
|---|---|---|
| `config/bridge.yaml` | UART 921600, published joint states 50 Hz; buffered path sampled at 20 ms, online source points at 10 ms | Keep legacy defaults; explicit CANopen transport configuration and independent source/drive/telemetry rates |
| `pc_tool.py` | Legacy PING, telemetry, command/status codecs and UART RPC | Distinguish CO01 from legacy before any non-PING request; use separate versioned decoder |
| `robot_bridge.py` | Converts timed trajectory to degree-valued samples; both buffered `execute()` and online `servo_push()` | Keep high-level API, preserve timing/path; no second arbitrary trajectory law |
| `bridge_node.py` | FollowJointTrajectory, measured JointState, homed/freshness gating, gripper, home/park, cancel, trim/scale/handoff | Only publish validated measured data; never synthesize J7 or homed status |
| `traj_runner.py` | Mode 3 STREAM_SETUP then TRAJ_BEGIN, batches up to three indexed points, uses next_index/played and DONE; online sends SAFETY_CFG with 150 ms watchdog | Preserve flow control and distinct accepted/committed/completed state; online watchdog and limits mandatory for new backend |
| `online_exec.py`, `online_worker.py` | Online CBF/trajectory control through bridge's position setpoints | Existing online path is position-based, so CSP can preserve it; CSV can be a future explicit velocity API |

The legacy parser formerly accepted a 95/191/207-byte CANopen state as
a legacy state because it only required a minimum length. In combination
with the identical framing and overlapping command IDs, this is unsafe
for integration. The legacy RobotLink now sends PING first, checks the
known 14-byte legacy reply and rejects the CO01 identifier, unexpected
length, wrong reply command, missing status or unsuccessful PING.
It closes the port on startup failure and does not send other commands.
The legacy telemetry parser accepts only the documented 64/80/84-byte
layouts (including the 80-byte SimLink layout). These guards are not an
automatic protocol switch or a complete ROS hardware backend. They do not
guarantee safety if the device is replaced or reflashed mid-session.
The independent CANopen tools remain unchanged.

Host-only test (no ROS, serial hardware, or pyserial installation required):

    python3 robot7dof_bridge/test/test_uart_protocol_guard.py

v0.3.3 implements T12, an explicit CO01 diagnostic shadow backend running
with the T10 disabled PDO transport. This validates indexed buffered
consumption at 100 Hz, not physical execution. Next: calibrated group
state and conversion contract, then buffered powered CSP execution. A capability flag
must remain false until real playback, calibrated seven-axis feedback,
valid homing, limits, HOLD/STOP and watchdog are implemented. No fallback
from a failed new backend to legacy motion commands.

The user confirmed all motors are mounted on the arm (2026-12-19).
The existing T11A/B build remains for isolated unloaded motors only.
A revised assembled-arm qualification requires a separate review of
mechanical support, behavior on drive faults/reset/loss of torque,
per-joint limits and explicit admission. It is not sufficient to change
the confirmation flag, START, lease, or disable a guard. No additional
powered trial or reflash is requested by this checkpoint.

## Budget at 100 Hz

At 460800 baud, 8N1, each byte takes 10 wire bits: 46080 B/s per direction.
The 214-byte telemetry frame at 100 Hz takes 21400 B/s (46.44% of MCU TX).
A single 30-byte legacy point with a four-byte index and seven bytes of
framing takes 41 bytes; worst-case one packet per tick = 4100 B/s on MCU RX.
The corresponding 18-byte ACK (status + 10 data + frame overhead) adds
1800 B/s to TX, for a nominal total of 23200 B/s (50.35%) on TX.
These estimates exclude other commands, USB packet timing, CPU load,
DMA queuing and burst jitter. They are not measurements. Batching up
to three points reduces packet overhead; it must not change motion timing.
The CAN schedule must retain the existing six RPDO + SYNC + twelve TPDO
per epoch and the verified T10 phase/deadline checks.

## Gates (in order; avoid additional physical test iterations without cause)

1. T10 transport baseline: existing hardware reports three passing runs.
   Retain the current 10 ms schedule, no missing/duplicate epoch or CRC
   errors, and the existing 9900–10100 us SYNC period gate. Do not retest
   solely because offline tests/docs were added.
2. T11 powered group HOLD and bounded motion: current opt-in images require
   mechanical isolation, unloaded secured motors and independent cutoff.
   Do not use on an assembled, gravity-loaded arm. T10 transport PASS is
   not powered-group PASS; keep production locked until the risk and
   stop/hold behavior for the actual assembly are resolved.
3. Build the production group session with normal completion and normal
   STOP returning to controlled HOLD; separate explicit OFF. Fault and
   loss of communications require a system-specific safe-state analysis;
   retaining or removing torque is not universally safe. No automatic
   restart on stale/late packets.
4. ROS 2 integration: use the existing signed centidegree wire values
   with validated conversion to raw drive counts, preserve the actual
   ROS command contract, bounded buffering and prefill, reject the entire
   seven-axis point before commitment if any axis is invalid. Use one
   authoritative time base and truthful played/next/fill. Validate
   J7/gripper and homing separately. Avoid applying a second trajectory
   law over already timed ROS setpoints.
5. End-to-end acceptance: sustained 100 Hz SYNC/feedback and telemetry
   continuity during real ROS 2 workloads (suggest 10-minute controlled
   soak after staged qualification), per-axis tracked error and feedback
   age, no timeout/underrun/queue overflow/reset, measured UART-to-CAN
   latency and jitter distribution, STOP/HOLD/fault recovery and repeatable
   task-level accuracy. Compare equivalent trajectories/load/speed with
   legacy firmware before claiming improved control quality. Define
   numerical physical tracking error thresholds using measured mechanics
   and the task tolerance, not raw bench counts alone.

## New regression (no physical test required)

`sh tests/run.sh` includes `tests/test_ros_contract.c`.
It exercises the optional capture receiver with all seven signed position
fields and gripper, 10 ms source-point period metadata, exact 64-point
capacity, retry, conflicting overlap, atomic capacity rejection,
malformed lengths and metadata boundaries, END/status/STOP, no CAN
transmission, and readback byte equality. It does not measure timing,
execute trajectories, or prove actual ROS 2 connectivity.

## v0.3.3 T12

See the release section in README.md for the opt-in combined UART/PDO
qualification. Shadow accepted/played/hold counters are virtual, not joint
feedback. A legacy ROS motion node is not connected in this test.

## v0.3.6
Adds a transport-independent homing/coordinate policy and explicit already-enabled CSP HOLD adoption. No change to legacy ABI or host planner. T15 is read-only coordinate evidence; powered homing, physical calibration, verified stop path and actual ROS backend still pending. See HOME_COORDINATES.md.
