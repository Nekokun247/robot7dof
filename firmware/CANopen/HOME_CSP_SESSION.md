# v0.3.5 — Installed-drive homing inventory and calibrated CSP session

## Verified baseline
T13 v0.3.4a hardware capture 20261220_001658: 900/900 legacy records,
1000 paired PDO epochs, 100 HOLD epochs, reference hash 3766415542,
6000 RPDO and 12000 TPDO, maximum SYNC SOF period 10006 us,
six drives confirmed PRE-OP/disabled status, zero UART/CAN errors.
No change to T09–T13 PDO mapping, SYNC schedule, UART DMA or
legacy ROS packet framing. T13 was disabled-drive synthetic reference
execution, not loaded-arm tracking.

## Old homing contract (from Control_My_Robot/App/Src/home_seq.c,
robot.c and App/Inc/app_config.h)
The old sequence uses physical START, delay, one joint at a time,
driver-side wired-limit homing (proprietary mode 3), settling,
relative motor-angle offset, settling, then set zero.
Order: J4, J6, J2, J1, J3, J5.
Offsets are **motor** centidegrees, before gear ratio and independent
of the ROS/URDF joint direction. Do not send them as joint angles.

| Joint | Ratio | Joint travel (cdeg) | vmax (deg/s) | accel (deg/s²) | Old offset (motor cdeg) | Old timeout (s) |
|---|---:|---|---:|---:|---:|---:|
| J1 | 50 | -9000..9000 | 40 | 60 | -15000 | 60 |
| J2 | 50 | -2000..11500 | 40 | 60 | 33000 | 60 |
| J3 | 50 | -4000..12000 | 50 | 90 | 28000 | 60 |
| J4 | 30 | -12000..6500 | 60 | 120 | -23850 | 45 |
| J5 | 15 | -12000..12000 | 90 | 180 | 8925 | 30 |
| J6 | 15 | -18000..6500 | 90 | 180 | -8775 | 30 |

These are legacy nominal constraints, not a new hardware
commissioning certificate. EDS describes 0x6098 as -5..-1,
0x2004:2 as mode 0..4, 0x2001:9 as direction, 0x607A/6064
as position and 0x6067 window as 51200/revolution. Neither the EDS
nor the T13 synthetic model verifies on each installed joint the
Homing method corresponding to the wired-limit mode, the
polarity of digital inputs, actual origin continuity or
the signed raw-to-joint slope. The X42S manual V1.1.0 describes
proprietary mode 03 and En input, but this is not evidence that
a particular negative CANopen homing method selects it.
Do not use an unverified negative method, 0x2000 trigger,
0x2004:1 origin capture/store, 0x6040 start bit, or a raw relative
home offset on installed drives. No NVM write in this release.

## T14: read-only installed-drive inventory
Exclusive build CO_HOME_AUDIT=ON. Other scan/bench/PDO/trajectory
modes are blocked; fresh boot, PRE-OP all six, START released,
master IDLE and healthy, no concurrent CAN master. A fixed list
of 36 expedited SDO uploads across six nodes (216 total) checks:
* Disabled status, zero raw velocity, position before/after
  the group inventory; <=4 raw-count endpoint drift as the
  prior T09 stationary acceptance criterion (not continuous position proof).
* Identity, supported modes, mode display, 0x6098/0x6099.
* Vendor pulse/serial/enable/direction, origin mode/direction,
  speed, timeout, auto-home, raw single-turn origin.
* Raw digital inputs, home/limit flags, quick stop option,
  error code, target position, speed limits, interpolation period.
No flags interpreted as a verified homed/limit-safe indication.
No assumption of EDS defaults on real driver.
Each request is whitelisted by index/sub/length/zero payload and
active node, serialized by owner, read-only. No retries after
timeout/format/foreign traffic or motion evidence. Optional OD
abort is preserved and inventory continues, but the host reports
FAIL/incomplete. Data acquired before a fault remains readable.
RPC 0x3f: "T14!" starts once per boot; payload byte 0 reads status
(20 bytes <8B2H2I), bytes 1,node,page read terminal results (4-byte
header + up to 8 <HBBBI entries). No motion authorization.
T09 and T14 use different reports; no repetition of T09 required.

Run ONLY with stationary independently supported arm, drives
disabled, independent cutoff, single master and START released.
No change to wiring or repositioning of joints required.
If safe disabled conditions cannot be established, do not run.

    cmake --preset Release -B build/T14 -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T14
    # Flash build/T14/Robot_CANopen.elf and fresh boot.
    py tools/group_test.py COM5 --t14-home-audit

Send capture_t14_v035_*.json once, PASS or FAIL. PASS only means
complete stationary read-only acquisition; no automatic Home/Enable.

## Calibrated group session core
csp_session.c is a hardware-independent owner policy, tested natively.
Admission requires all six independently established map, home and
setup/readback masks, valid per-axis envelopes, current CSP mode,
disabled status, stationary raw velocity, actual in limits and
target seed in calibrated envelope. The future transport owner must
prove masks from fresh physical evidence, including homing origin
continuity, actual target readback and safe physical stop path.
It must not set masks from operator preference or T14 results alone.

Sequence: CHECK (10 complete stationary paired epochs) -> SHUT
(controlword 6) -> SWITCH (7) -> ENABLE (15) -> ACTIVE. Each transition
waits for all six drives, rejects regression of a confirmed node,
is bounded to ten paired epochs, and preserves the verified seed
without replacing real feedback with fake values. During ACTIVE,
the existing transactional reference engine runs at 10 ms, END and
STOP lead to continued HOLD (controlword 15). Explicit OFF from
stationary HOLD progresses 7 -> 6 -> 0 with paired statusword
confirmation. Fault, lease/permit loss, stale/missing feedback or
invalid transition suppresses the output; actual CiA recovery and
cutoff are responsibilities of the future hardware transport owner.
No motor I/O in this module; it is not connected to existing
T11 bench firmware, and not an automatic homing implementation.

The session enforces conservative raw step and acceleration ceilings
derived from calibrated slope and legacy 10 ms vmax/acc:
max_step=floor((N/D)*vmax_deg_s);
max_accel=floor((N/D)*acc_deg_s2/100).
Per-axis commissioned raw envelope must not exceed these. Legacy
cdeg quantization can exceed a full 10-ms acceleration step, especially
J1/J2 (0.6 cdeg/epoch²). Do not inflate the limits. A separate raw-count
sample API validates already-converted high-resolution samples with
the same atomic guard. A legacy 10/20-ms source resampler in raw
units, ROS feedback ABI adaptation, Homing executor and J7/gripper
coordination are pending. No change to ROS path planner, no invented
Quintic or Linear motion law.

## Validation
Native sanitizer and Python suite (tests/run.sh), source/EDS width
cross-check, 216-read whitelist, signed data, partial/failed page
capture, stale/duplicate/foreign traffic, time wrap, stationary
bracket, six-axis state transition, phase regression, timeout,
hold, raw-reference/quantized input, explicit OFF and interlocks.
ARM build, timing on target for T14, homing and physical stop
remain unverified. Default build and opt-in T14 remain LOCKED.
