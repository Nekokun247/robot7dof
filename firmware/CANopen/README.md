# Robot_CANopen v0.1.5 — STM32G474VET6

**T04b — one motor CSP HOLD on six-node CAN (experimental)**. Default build is still locked.
T05b corrects the supervision of the fixed single-motor CSP excursion and adds latched fault diagnostics. See below before changing build flags.

## T03 compatibility (both builds, before HOLD)

**T03 — read-only commissioning**. Based on v0.1.1-test-460800 (T02:
60,000 frames / 600 s, zero host CRC errors and sequence gaps). The default CO_HOLD_NODE=0 image
is not a motion firmware. Keep power-stage isolation / independent E-stop,
hardware support and no other CAN master; a software lock is not a safety function.
An already enabled drive or external CAN master can still cause motion.

- USART1 460800 8N1, CAN Classic 500 kbit/s, USART2 unchanged.
- Telemetry C0 at 100 Hz, 207-byte payload / 214-byte frame (V3), V2 prefix retained plus correlated sample fields; no SYNC or PDO transmission in read-only commissioning.
- CO_ARM, CO_PROFILE, CO_AUX must be zero. Compile-time guard plus
  command rejection and CAN TX whitelist. In the locked build no NMT, SDO download, PDO, SYNC
  or servo motion requests accepted. Existing co.c motion logic remains
  for simulation/regression only.
- One read-only scan per boot, started by explicit host command; 36 objects
  x 6 nodes = 216 expedited SDO uploads, at most 50 requests/s and one
  outstanding. 100 ms response timeout, no retry, no segmented transfer.
  Bus fault or failed CAN enqueue aborts scan; no attempt to reconfigure driver.
- The primary 100 Hz telemetry is independent of the SDO scan. The scan
  results are stored separately, not copied into the legacy PDO fields:
  pos/vel/sw may still be zero or unverified unsolicited TPDO values.
- Heartbeat status/age, exact index/subindex, upload status and raw values
  available on demand; PC validates EDS defaults and prints observations.
- USART1 diagnostics split HAL ORE/FE/NE/PE/DMA, RX restart errors, stream
  overflow and received-frame CRC counters. These are retrieved separately
  so the 100 Hz frame size and legacy CSV do not grow.

## Build

CMake >=3.22, Ninja, arm-none-eabi-gcc + newlib nano.
The checked-in vendor archives contain necessary CubeMX libraries and are
restored on initial configure automatically.

    cmake --preset Release -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.1.5.bin

Use your local Cube/VS Code settings and check USART1 = 460800 before flashing.
Do not load a previous .elf/.bin. The current commit does not contain a new
binary: target cross-build must be done locally, see TESTS.txt.
Host regression on Linux/WSL: `sh tests/run.sh`.

## T03 test procedure

1. Reboot MCU with six X42S nodes (IDs 1–6), independent power-stage safety,
   no other master. Wait for heartbeat (flags 0x3f locked / 0xbf bench), no physical permit.
2. Run from project root (adjust COM port, choose new filenames):

    python -m pip install pyserial
    python tools/monitor.py COM5 --csv capture_locked_v015.csv --commission commission_v015.csv --duration 600 --quiet

   This starts the one-shot scan, polls the results and continues recording
   primary telemetry. It saves commission_v015.csv and commission_v015.uart.json
   (UART counters before and immediately after scan, not entire 600 s).
   Without --commission monitor remains passive. On communication failure
   inspect the console and retained capture; reboot before another scan.
3. Offline check (capture duration is approximately 600 s; accept boundary
   sampling difference via min-samples if necessary):

    python tools/analyze_capture.py capture_locked_v015.csv --min-samples 59900

Send the three files and console errors if any. Do not enable motion.

## What PASS means

- Six heartbeat states live (Operational/Pre-operational), all 216 expedited
  SDO reads OK; no driver fault / operation enabled from 6041;
  exact COB-ID, transmission-type and PDO map / map-count comparison against
  the supplied ZDT-X.eds; mismatches are recorded, not auto-corrected.
- 100 Hz telemetry no gaps/CRC/errors; static counters across the window
  (initial host discard and UART HAL error may be nonzero, but must not grow).
- MCU measured cycle within proposed +/-50 us (LOCKED test criterion);
  zero SYNC and motion cycles. Host timestamps only represent arrival.
- Interpolation period (60C2:01), mode display, position, velocity, heartbeat
  period, identity and motor speed limit are observations, not EDS-default
  pass/fail requirements. 60C2:02 is checked against EDS -3. Before motion,
  explicitly verify desired interpolation 10 ms and motor speed limits
  against configured axes; this image never changes them.
- T03 does not prove node ID uniqueness, physical drive safety, PDO delivery,
  motion tracking or real-time SYNC. A CAN logger is needed for TX verification.

See DIAGNOSTICS.md for protocol, fields and prior T02 baseline.

## T04b — fixed position bench test

**Do not use on the assembled arm or any gravity-loaded joint.** All six X42S remain connected
to CAN exactly as in T03 (IDs 1–6, all PRE-OP and switch-on disabled);
only the selected motor must be mechanically uncoupled and unloaded,
secured against movement. No other master. Keep
an independent physical power cutoff accessible. START is a software
permit, not a safety-rated E-stop; even fixed reference can cause movement
if the driver interprets units differently or its internal state differs.
Fault disable is best effort and cannot work on a dead CAN bus or MCU.

The test never accepts a user position, trajectory, torque or velocity.
It rechecks T03 mappings/limits, then sets CSP and interpolation period
10 ms (readback), captures encoder position and requires zero velocity,
seeds 607A with the captured value, and reads it back. It starts only the
selected node and advances CiA 402 state using status feedback. Each 10 ms
pair is one RPDO2 (fixed target + controlword) then SYNC. Both synchronous
TPDOs and a real SYNC TX event are required each cycle. Provisional raw
guards: |position-reference| <=64 counts, |velocity| <=2 raw units.
No PDO remapping, homing, parameter persistence or enable of other axes.
Before any selected-node setup, SDO-read 6041 on all five unselected nodes
and require switch-on disabled; repeat round-robin throughout T04b.
One poll every ~10 ms: during cyclic operation use only +3..5 ms after
RPDO/SYNC, once both selected TPDOs are received and TX idle. Timeout 25 ms,
maximum age 150 ms, any unexpected other-node heartbeat, TPDO1/2, EMCY,
unsafe/missing status or stale status aborts selected HOLD. This is
diagnostic supervision, not a safety interlock certified to prevent all
motion. Only selected node receives SDO writes, targeted NMT or RPDO.
SYNC is global, hence other nodes must stay PRE-OP. No other master.
The bench build also rejects observed foreign NMT/SYNC, common RPDO and
SDO requests during HOLD setup/run. This is not exhaustive master detection.
A fault of another node is not a command to disable it; cut power independently.
Additional nominal CAN load: 100 SDO requests/s + 100 responses/s, plus
400 cyclic frames/s and heartbeat. Budget ~16.4% of 500 kbit/s at a
conservative 135 bits/frame; real arbitration/retries/driver latency untested.
The period write changes runtime configuration; persistence across power
cycles depends on driver behavior. Verify on the next read-only scan.

T04b build example, only if node 1 is the isolated motor:
    
    cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=0
    cmake --build --preset Release

Check the CMakeCache.txt value before flashing the newly built ELF.
Start MCU and all six drivers in Pre-operational / switch-on disabled; if not,
do not proceed. For the default LOCKED image always explicitly configure
-DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 (CMake cache persists across builds).
Run (COM5 and node selected in the build must match):

    python tools/hold_test.py COM5 --node 1 --csv capture_hold_v015.csv --confirm-isolated-bench

Read-only T03 is supported on the bench build before HOLD. v0.1.3b permits
HOLD after a completed scan with all 216 SDO replies OK, a 100 ms quiet
interval following scan completion, idle CAN TX and all existing interlocks.
SCAN_RUNNING, SCAN_ABORTED and SCAN_DONE with any failed SDO are blocked.
Scan results remain available; no new scan or second HOLD attempt per boot.
HOLD repeats independent selected-node checks and other-node status checks;
216 successful reads alone do not establish correct values or safety. An assembled or gravity-loaded arm
should use only read-only commissioning until physical risks are assessed.

The host checks version/config, waits for stable six-node heartbeat and PRE-OP and
physical START held >=1 s, then sends an explicit HOLD request. Keep START
held until DONE; automatic stop after 10,000 confirmed HOLD cycles (~100 s).
KEEP every ~100 ms, watchdog 500 ms; release START, communication loss,
missing feedback, unexpected status, drift, EMCY, missed deadline latch
FAULT. On STOP or completion, verify CiA 402 0x23 -> 0x21 -> 0x40, then
targeted NMT Pre-operational and heartbeat 127. No restart without reboot.
On any fault or uncertainty cut power independently and inspect logs,
do not repeatedly retry. The host outputs capture_hold_v015.csv and
capture_hold_v015.hold.json. If the name already exists, the script chooses
an unused _r02, _r03, ... pair; --csv may be omitted for a timestamped name.
Explicit HOLD NACK is reported with the latched admission reason; no automatic
HOLD retry. Ambiguous ACK loss triggers the best-effort STOP/KEEP watchdog.
Ctrl+C is an abort, not a verified shutdown.

T04b PASS: 10,000 confirmed HOLD cycles, DONE, error=0, heartbeat 127,
final statusword switched-on-disabled, all other nodes PRE-OP and guarded
with fresh disabled status, no growing error/gap counters,
one SYNC TX event per transmitted cycle, measured 9.9–10.1 ms SYNC
periods, no raw follow-limit violations. Host PASS is provisional:
validate actual CAN frame order, period, target, TPDO correlation and
disable on a CAN logger, and actual stationary motor behavior. A failed
test must not be treated as proof of safe stop. Cross-build and hardware
T04b not run in the development environment.

## T05b — v0.1.5 fixed micro-excursion (CSP only)

The two later T04b hardware captures completed successfully; HOLD remains
available unchanged (except extended status and firmware version). T05
does **not** assume a verified joint zero, direction, load, homing or speed
unit. It is a motor-level test only. **Do not use on the assembled arm,
a coupled drivetrain or gravity-loaded joint.** No changes to electrical
wiring, CubeMX, CANopen maps, I/O or other drives are required. If the
selected motor cannot be mechanically isolated, stay with LOCKED T03 until
a separate assembled-arm risk assessment and commissioning plan exists.
Physical START (PB12) is not an E-stop. Keep an independent power cutoff
and keep people clear of the motor and any moving components.

Build only for the already-isolated motor (example node 1):

    cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
    cmake --build --preset Release

Both options must be explicitly set when changing builds; CMake caches
them. Verify the new ELF and build flags before flashing. Reboot MCU and
ensure all six drives are PRE-OP / switch-on disabled and no other master.
Use the same 460800 UART connection. Run one direction per boot:

    py tools/motion_test.py COM5 --node 1 --direction 1 --confirm-isolated-bench

Direction is a raw encoder-count sign, NOT a joint direction. Only run
the opposite direction after reviewing the first result, confirming
physical safe conditions, and rebooting. HOLD remains available using
hold_test.py with the v0.1.5 firmware; CO_MOTION_TEST=0 rejects MOVE.
The host never retries a START automatically.

Fixed schedule (100 Hz; position seed captured from 6064):
- dwell seed for 100 cycles (1 s);
- ramp one count per cycle for 256 cycles (2.56 s);
- dwell at seed +/-256 for 100 cycles (1 s);
- return one count per cycle for 256 cycles (2.56 s);
- dwell seed for 100 cycles (1 s).

812 confirmed profile cycles (8.12 s), plus CiA 402 setup/disable and
NMT confirmation. One count per cycle is 100 counts/s; if the existing
51200 counts/motor revolution convention is correct, excursion is 1.8
motor degrees, nominal ramp speed 0.117 rpm. This is not calibrated
joint travel or a general trajectory planner. In the v0.1.4 hardware T05
capture (20261218_224211), cycle 148 returned raw 606C=3 with position
30 counts and failed the old standstill guard. The supplied ZDT-X.eds
specifies signed 32-bit 606C but no physical scaling, and the supplied
X42S manual does not establish CANopen 606C units. Do NOT assume RPM.
v0.1.5 retains raw <=2 during HOLD, initial dwell, last 50 cycles of both
endpoint dwells and enable/disable. During ramps and the first 50 cycles
of endpoint dwells raw <=8 is a provisional bench plausibility threshold
(not a calibrated motor velocity limit). Separately require consecutive
correlated 6064 positions to differ by <=4 counts per 10 ms throughout
MOVE (400 counts/s in measured count space vs scheduled 100 counts/s).
The latter is an explicit conservative bound, not an independent safety
function and cannot detect inter-sample motion. Both thresholds are
experimental; any violation latches a fault. Do not tune blindly.
No change to commanded displacement, speed or test schedule.

The MCU reserves 64 counts of configured position margin at both
endpoints before enabling. Exactly one target schedule is permitted by
the second CAN TX gate; no arbitrary host position/velocity. Every
correlated cycle requires mode 8, expected statusword, position error
<=64 raw counts, encoder step <=4 counts during MOVE, and phase-specific
velocity limit. Last 50 cycles of each dwell require error <=16 counts.
Codes FOLLOW=13 (position tracking), VELOCITY_LIMIT=15 (raw plausibility),
SETTLING_ERROR=16 (dwell), POSITION_RATE=17 (encoder step). A frozen encoder cannot pass the
excursion. Five other nodes remain PRE-OP and are polled as in T04b.
STOP, release of START, loss of KEEP, fault or deadline miss during MOVE
latches FAIL, cancels pending traffic and attempts one selected-node
disable (6040=0), then only after matching SDO ACK and 20 ms interval
requests 6041 once. Overall diagnostic window 300 ms. No automatic
return, no re-enable, no NMT start, no writes to other nodes. A fresh
switch-on-disabled response is recorded separately; missing ACK, bad
status, timeout or bus fault is UNCONFIRMED. Neither an ACK nor a status
report establishes physical isolation/safe stop. Use independent cutoff
immediately on fault; never wait for the diagnostic sequence.
Normal completion returns to the seed then performs the T04b shutdown.
A return failure is a fault, never a request to increase travel.

T05 host PASS additionally requires 812 profile cycles, observed signed
excursion 240..320 counts, firmware correlated peak tracking <=64,
final sampled position within 64 counts of reference, observed commanded excursion 256 counts, peak encoder step <=4 counts, terminal DONE,
confirmed disabled statusword and all NMT Pre-operational. Existing
timing, guard and communication-counter checks remain mandatory. New CSV includes paired sample target, sample cycle and signed following error, delta counts, supervision and recovery state. JSON includes peak tracking, encoder step, equivalent ramp lag and sampled settling estimates when coverage is sufficient (not calibrated physical delay).
Output: capture_motion_v015_<timestamp>.csv and matching .motion.json.
Send both after the first attempt (PASS or FAIL). No need to repeat
T04b unless investigating regression. T05b is a repeat of the same command profile, not a faster or larger excursion. After testing, restore LOCKED
build using both flags =0. PP, PV, Homing, ROS2 commands and arbitrary
CSP setpoints remain unavailable.
