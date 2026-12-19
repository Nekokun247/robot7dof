# v0.3.6 — Homing policy and coordinate handoff (LOCKED)

T14 capture 20261220_004722 on v0.3.5: PASS, 216/216 SDO uploads,
zero aborts, 4302 ms inventory, 513 telemetry frames with zero CRC/gaps,
zero missed ticks, CAN RX/TX errors, all six PRE-OP/disabled.
All 0x6502=0x3ED, 0x6061=8, 0x6098=-4 and 0x2004:2=3.
Driver Dir raw [1,1,1,1,1,0]; origin direction [0,1,1,0,1,1];
home speed motor RPM [50,50,50,30,15,15]; driver timeout 50000 ms
on every axis; velocity limits RPM [333,333,417,300,225,225].
Interpolation period 60 ms, exponent -3. Quick stop option 0.
No identity fields available (all zero). The test does not prove
negative-method behavior, position scale/sign, or a mechanically valid zero.

## Pure homing policy

home_sequence.c is a transport-independent, allocation-free state machine.
It is compiled as a source module but is NOT wired to the powered motor
owner or UART command dispatcher. T14/T15 and default firmware remain locked.
No new OD writes, no automatic START homing, no NVM writes. This is not
a production homing implementation; the CiA 402 transport owner must still
implement and validate correlated SDO/PDO handshakes, independent search
guards and stop/recovery policy. Existing experimental co.c and bench modes
are not the production owner.

Admission requires independent per-axis evidence of motor-coordinate sign
and scale, -4 method semantics, physical limit polarity/search envelope,
bounded post-home corridor, stop path, and verified timeout. The input
owner must have established stationary HOLD of all six axes, plus a fresh
paired feedback epoch, healthy transport, permit and lease. A T14/T15
PASS cannot establish these masks. The method -4 is a candidate only.
Driver 50 s timeout conflicts with old host 45/30 s on J4/5/6; the policy
rejects a driver timeout exceeding the old per-axis host ceiling.
No attempt to write the timeout in this release.

Old order J4/J6/J2/J1/J3/J5, 2 s initial delay, 3 s settling after
homing, 2 s after offset. Home offset motor cdeg
[-15000,33000,28000,-23850,8925,-8775], motor offset RPM
[50,50,50,30,15,15] (old 1 joint RPM), motor acceleration RPM/s
[500,500,750,600,450,450].
These data are legacy physical units; not unverified PP velocity/ramp units.

PREPARE_HM -> START_HM -> SETTLE -> OFFSET -> ZERO_SETTLE -> HOLD_CONFIRM.
Intent tokens are idempotent generation IDs, not CANopen transaction IDs.
Owner only ACKs matched mode/status and fresh start edge (not stale
homing-attained); completion token requires fresh attained or profile
target-reached evidence for same intent. The policy cannot infer these
from vendor status alone. Nonactive axes remain in stationary HOLD; all
fresh paired epochs and the independent search guard are mandatory.
No motion proposal after a fault; any generated maps invalidated.
The transport must physically stop on failure; suppression of proposals
does not confirm a stop or disable. The arm must remain mechanically
supported and independently protected during eventual commissioning.

Post-limit raw offset = round(offset_motor_cdeg * commissioned
counts_per_motor_rev * motor_sign / 36000). No double gear multiplication.
At verified settled end, the map is anchored at measured raw position
and joint 0 cdeg, with signed slope counts_per_motor_rev * gear / 36000.
No driver coordinate reset. Map lifetime ends on fault/reboot/rebase;
owner must preserve coordinate continuity and invalidate on reset.
No assumption that raw Dir equals motor sign. The nominal 51200 in
tests is synthetic, not an accepted physical calibration.

## CSP handoff

csp_session_adopt_hold() adds a separate, explicit entry for six axes
already enabled in CSP with freshly read back targets, calibrated maps
and established homing and setup masks. Requires 10 stationary paired
epochs, at most 4 raw counts from seed (and commissioned follow envelope),
then enters normal ACTIVE/HOLD without 0->6->7->15 or torque cycling.
Standard disabled admission is unchanged; END/STOP keep HOLD.
Home policy and CSP policy do not themselves dispatch CAN frames.
A future owner must maintain a single continuous target/feedback epoch
across this handoff, configure/read back 10 ms CSP period, handle J7
and gripper, and preserve the ROS packet contract.

## T15 — optional two-pose read-only coordinate evidence

**For v0.3.6a, prefer [T15A](T15A_DIRECTION.md): no angle measurements are required.** The original measured-angle test remains available only when independent angle data already exist.

Only run if two independently measured stationary poses can already
be established with the arm independently supported and drives disabled,
without unsafe manual manipulation or hardware alteration. If that is
not feasible, do not run; provide the manufacturer's confirmed CANopen
position-unit/direction and homing-method mapping instead. T15 itself
does not enable motors, request movement, write OD or require START.
Do not reboot/zero/reconfigure between snapshots; no external CAN master.

    cmake --preset Release -B build/T15 -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T15
    # Flash build/T15/Robot_CANopen.elf, fresh boot.
    py tools/group_test.py COM5 --t15-coordinate

The host requests independent J1..J6 signed joint angles in degrees
in ROS convention for each stationary pose, separated by spaces, '?'
for unknown. Enter q to cancel without issuing a motion command.
Do not enter angles inferred from the CANopen readings (circular).
The host continues UART checks while waiting (up to 10 minutes
per prompt). Only read-only SDO inventories are allowed; repeat
is explicit T15! and allowed only after clean completion, not after
T14 or FAIL. The MCU continues observing heartbeat/NMT/SYNC/SDO/EMCY
interlocks between snapshots; an observed reset, foreign traffic or
bus/interlock fault invalidates continuity. T15 rejects any observed standard data frame other than expected SDO replies and six PRE-OP heartbeats. Cannot detect all possible
external coordinate changes; single master and continuous power are mandatory.
Each inventory independently brackets stationary positions. Host compares
configuration, calculates signed raw delta and candidate scale where
independent delta >=1 degree and raw delta >8. Candidate is not a certified
calibration; unknown axes remain unknown. PASS means acquisition,
not home/motion authorization or proof of scale on all axes.
Send capture_t15_v036_*.json (PASS or FAIL).
T14 remains compatible and once-per-boot. Filter now includes the full standard-ID range, including NMT/SYNC,
for audit, addressing the previously excluded IDs 0 and 0x80.

## Validation and limits

Native ASan/UBSan suite exercises old T04–T14 policies, legacy ROS
trajectory ABI, coordinate bounds/sign, epoch wrap, stale completion,
missing ACK, timeout, fault/permit/lease/motion gates, six-axis order,
HOLD handoff, consecutive read-only snapshots, reset between snapshots,
and host candidate parsing. No hardware motion validation.
No change to the 100-Hz timer, UART DMA, PDO model, ROS bridge or
mechanical configuration. ARM build must still be confirmed on target
toolchain; do not infer a physical homing test from synthetic PASS.
