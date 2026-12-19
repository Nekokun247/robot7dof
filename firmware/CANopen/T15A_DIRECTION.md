# v0.3.6a — Practical installed-arm direction verification

**Recommended instead of T15 in v0.3.6.** No absolute angle, angle
difference, external gauge, new sensor, rewiring or motor removal.
T15A is read-only and does not command motion. Physical motion for data
collection is entirely independent of this firmware. Skip a joint rather
than forcing it or moving an unsupported arm; use an independent cutoff.
Do not hold START, run ROS 2 bridge, reset, zero, change configuration or
use another CAN master during the session.

## Build and run

    cmake --preset Release -B build/T15A -DCO_HOME_AUDIT=ON -DCO_PDO_PROBE=OFF -DCO_TRAJ_SHADOW=OFF -DCO_CSP_MODEL=OFF -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T15A

Flash build/T15A/Robot_CANopen.elf, fresh boot. At firmware/CANopen:

    py tools/group_test.py COM5 --t15a-direction

The arm must be independently supported and drives disabled. First
confirm a stationary baseline with Enter. Then for each J1..J6, the
terminal prompts for a change in the positive URDF joint direction and
then negative URDF joint direction. The angle and the exact return
position do not need to be known. The URDF direction is the right-hand
rule around the joint axis, not a universal CW/CCW view. Only if safe,
change the requested joint and confirm after it has stopped. Enter
means you independently know it changed in the requested direction.
? records unknown direction; s skips without moving; q cancels.
Do not guess direction. Invalid input can be re-entered without flashing.
No need to measure angles or move by a prescribed amount.

For an incomplete result, repeat only affected joints after a fresh boot:

    py tools/group_test.py COM5 --t15a-direction --joints 3 6

A full pass uses 13 snapshots (baseline + 2 per joint), each 72 SDO
uploads (12 OD entries x six nodes; about 1.44 s CAN schedule plus RPC
overhead, compared with 4.32 s for a full T14 inventory). A subset uses
1+2n snapshots. The tool polls UART/MCU continuity while waiting for
operator input, and reads encoder position only in stationary snapshots,
not continuously during repositioning. Firmware watches the CAN master
and six PRE-OP heartbeats between snapshots. A reset, unexpected
standard frame, bus/START interlock, malformed/late reply, mandatory
SDO abort, non-disabled status or movement during the snapshot bracket
latches failure; no unsafe autonomous retry.

Send just capture_t15a_v036a_*.json (PASS or FAIL). The report keeps raw
values and partial/unknown results. PASS means consistent bidirectional
operator-labelled sign for requested joints only. No map is confirmed.
Incidental cross-axis drift is recorded. If another axis is comparable
to the requested one (>= 1/4 gear-normalized displacement), reject
the direction as ambiguous. Otherwise report OK_WITH_DRIFT. This is
a diagnostic heuristic, not a claim of mechanical independence.
Minimum selected-axis raw change >32 counts; unselected changes <=8
are not meaningful against two 4-count stationary bracket tolerances.
A sign mismatch, insufficient motion, skip or unknown label cannot PASS
the selected joint; repeat that joint only if appropriate.

## Scale evidence without measuring mechanical angle

The supplied ZDT-X.eds labels 0x6067 Position window (51200 per
revolution) and vendor 0x2002:0B Position window (0.1 degree).
T15A optionally reads both, and 0x6063 Position actual internal value.
If both window values are supported and vendor window is nonzero,
report the candidate scale 3600*wire_window/vendor_window and compare
with nominal 51200 within one raw-count conversion tolerance.
Zero/zero or abort yields unknown. These are plausibility checks, not
proof that both entries alias the same value or that 0x6064 uses that
scale. 0x6063 units are not specified in the EDS; raw delta recorded
without inventing a conversion. Manual X42S V1.1.0 section 5.5.13
describes the proprietary 0x36 X position response in 0.1-degree units,
not CANopen 0x6064; old firmware has a different read-scale constant.
Neither is sufficient to establish the CANopen physical scale.
Manufacturer confirmation or an independent displacement reference is
still necessary before motion authorization. No use of segmented
0x2009:3 (64-bit) or new protocol writes in this patch.

T14 and original measured-angle T15 retain wire compatibility; T15A uses
the dedicated T15A token, version-2 report/page with count 12. Optional
abort on 6063/6067/2002:0B is preserved without failing the directional
capture. All other entries mandatory. Separate profiles cannot be
mixed without reboot. Firmware stays LOCKED; no change to PWM, timing,
PDO/SYNC, homing policy, motion limits or ROS packet contract.
