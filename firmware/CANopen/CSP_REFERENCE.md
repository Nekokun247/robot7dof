# v0.3.4 — CSP reference engine

The old firmware's gear ratios (50,50,50,30,15,15), angle limits,
and nominal dynamic limits are useful constraints, not proof of
CANopen OD 0x6064/0x607A scaling, sign, or zero after homing.
The new reference engine deliberately does not use the provisional
51200 counts/revolution conversion in co.c. It is not routed to
the old profile path. No changes to motor parameters, wiring or
driver NVM are required by this release.

## Reference contract

Each joint needs an independently commissioned map:

    raw = anchor_raw + round((joint_cd - anchor_cd) * sign * num / den)

The signed slope is raw counts per joint centidegree, not motor RPM.
The engine uses integer rational arithmetic, checks int32 range and
legacy joint travel, and requires a calibrated mask of all six axes,
plus per-axis raw envelope (position, step/10ms, delta change/10ms,
following error and measured step). No default envelopes for hardware.
An external session owner must establish stationary, coherent feedback
and homing/coordinate validity before opening, then check the paired
PDO epoch, statusword, mode and feedback age. Reset/rehome invalidates
the owner calibration session unless origin continuity is established.
The reference is initialized from actual position to avoid a setpoint jump.
Each subsequent six-axis vector commits atomically only if every axis
passes unit conversion, travel, speed, acceleration and the discrete
reference braking reserve. The reserve is a kinematic constraint,
not proof of actual stopping distance or collision avoidance.

HOLD -> START -> RUN -> END -> HOLD (exact endpoint, if feasible).
STOP or missing next sample -> BRAKE -> HOLD (no automatic resumption).
An infeasible sample, missed/invalid feedback or infeasible END latches
FAULT and suppresses the output. OFF is separately requested from HOLD;
OFF_PENDING suppresses reference output and requires subsequent paired
disabled status within 50 epochs. The **future hardware owner** must
implement the actual coordinated CiA 402 stop/disable/recovery sequence,
including independent cutoff and feedback timeout. Neither OFF nor
FAULT in this module guarantees torque state. There is no physical output
in v0.3.4. Synthetic model executes only with disabled probe build.
CSP core uses native 10 ms samples only; interpolation of a slower legacy
ROS source, gain/scaling semantics, servo integration, and ROS status
adaptation are pending. No imposed quintic/linear path on ROS.

## Optional T13 (disabled drives only)

Only if the arm is stationary, independently supported, drives disabled,
one CAN master, START released, and independent cutoff available.
Do not run if these conditions cannot be established.

    cmake --preset Release -B build/T13 -DCO_PDO_PROBE=ON -DCO_TRAJ_SHADOW=ON -DCO_CSP_MODEL=ON -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T13
    # Flash build/T13/Robot_CANopen.elf; fresh boot.
    py tools/group_test.py COM5 --t13-model

T13 includes T09/T10/T12 gates. It integrates the 10 ms consumer
with a synthetic signed affine map, synthetic limits, and feedback
echoing previous reference. The 900 input points + 100 HOLD epochs must
produce raw-reference FNV-1a hash 3766415542. Report 0x3d is 44 bytes
(<4B4I6i): state, reason, fault axis, synthetic marker (1), ticks,
samples, hold, hash, last raw vector. No motion-enabled command is
introduced. T12 (CO_CSP_MODEL=OFF) retains its 10..100 ms source behavior.
The model does not measure plant tracking; the probe measures independent
CAN transport. Timing on STM32 including model arithmetic is unverified
until T13 is run. A failed T13 should be investigated, not repeatedly run.

## Offline calibration evidence (not authorization)

If independent measured angles and **existing** stationary standalone
T09 logs at three distinct poses are available, prepare a JSON with:

    {"poses":[
      {"capture":"pose_a.json","joint_cd":[...six measured values...],"uncertainty_cd":[...six integer uncertainties...]},
      {"capture":"pose_b.json","joint_cd":[...],"uncertainty_cd":[...]},
      {"capture":"pose_c.json","joint_cd":[...],"uncertainty_cd":[...]}
    ]}

Angles refer to legacy/URDF joint convention, with identical raw origin
and homing session for the three observations; the third pose is an
independent interior check, not part of the fit. Origin continuity and
measurement provenance must be verified externally. The tool rejects
insufficient calibration span, high uncertainty, drift, invalid T09,
bad bounds and excessive independent residual. The span checks are
offline data acceptance criteria, not instructions to move the robot.
Do not reposition an assembled arm with unsupported loads or by overriding
limits. If such data do not exist, agree a controlled calibration plan first.

    py tools/calibrate_csp.py observations.json

Output is a map candidate only, not a firmware config or motion authorization.
Raw rate limits, homing, joint direction, switch handling, backlash,
and group enable/stop need hardware confirmation. Do not flash a
powered T11 bench build onto an assembled loaded arm for this purpose.

## Verification

Native C sanitizer and Python suite: `sh tests/run.sh`.
C reference tests include signed nonzero anchor, arithmetic overflow,
epoch wrap, config and feedback rejection, atomic target rejection,
braking reserve, underrun, END and OFF. T13 integrates with the simulated
full PDO flow and independently checks nonzero raw reference digest.
Native tests cannot validate ARM timing, physical tracking, motor braking
or ROS end-to-end operation.
