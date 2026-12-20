# Robot_CANopen v0.4.8 — STM32G474VET6

[v0.4.8 — Six-axis homing with the legacy sequence and CSP hold.](HOME_v048_vi.md)

[v0.4.7 — Isolated HOME and CSP offset, locked until configured (Vietnamese).](HOME_v047_vi.md)

[v0.4.6 — Axis commissioning and locked homing readiness (T23).](COMMISSIONING_v046_vi.md)

[v0.4.5 — T22 disabled PDO raw feedback window, no motion qualification.](FEEDBACK_v045_vi.md)

[v0.4.4 — T21 read-only PRE-OP feedback acquisition; motion locked.](FEEDBACK_v044_vi.md)

[v0.4.3 — Disabled feedback characterization (T20C), strict T20 retained, motion locked.](FEEDBACK_v043_vi.md)

[ v0.4.2 — Locked runtime, T09 inventory and first-fault T20 diagnostics. Motion remains locked.](RUNTIME_v042_vi.md)

[T20 disabled PDO and SDO timing](T20_HOME_WIRE_vi.md) uses targeted NMT, zero controlwords, SYNC and timestamped uploads. Motion stays locked.

[T19 locked MCU shadow](T19_HOME_SHADOW_vi.md) runs the virtual drive sequence on STM32 after read-only inventory. No motion authorization.

[T18 transport checks](T18_TRANSPORT_vi.md) combine a read-only device inventory with a separate host-only CANopen simulation. Motion remains LOCKED.

See [ROS 2 compatibility and acceptance gates](ROS2_COMPATIBILITY.md) for the offline migration audit and regression test. The historical v0.3.2b audit did not require a reflash.


## v0.3.5 — Installed drive homing inventory and calibrated CSP session

T13 v0.3.4a PASS on target. Preserve verified UART/CAN/PDO/SYNC.
Add independent six-axis session supervisor and high-resolution raw
reference API, plus T14 exclusive read-only installed-drive inventory.
No powered command path or automatic homing introduced. See
[HOME_CSP_SESSION.md](HOME_CSP_SESSION.md) for build, evidence, limits.

## v0.3.4a — T13 terminal timing fault diagnostics

The first hardware T13 reached 900/900 points but failed at the
1000th SYNC (10114 us actual SOF period). Preserve all timing gates
and motion locks. T13-only bounded trace captures the last 48 events
before recovery; the host stops refilling on semantic/MCU faults
and collects final reports even on FAIL. See [T13_TIMING.md](T13_TIMING.md).
No claim of physical jitter elimination or ARM timing verification.

## v0.3.4 — CSP reference core and coordinate calibration

Separate 10 ms six-axis reference engine, signed rational calibration,
atomic setpoint validation, discrete acceleration/braking checks,
HOLD/STOP/OFF_PENDING/FAULT semantics. T13 is an optional synthetic
reference consumer on the existing disabled-drive T12 transport.
Default remains LOCKED and no synthetic reference reaches hardware.
No ROS bridge, UART framing, CAN mapping, or servo changes.
See [CSP_REFERENCE.md](CSP_REFERENCE.md) for scope, calibration, and test.

## v0.3.3 — T12 simultaneous UART trajectory and CANopen shadow execution

Default remains LOCKED. Existing T09/T10/T11A/T11B and isolated single-node
builds retain their previous behavior. T12 is a separate opt-in **disabled-drive**
qualification, based on the T10 physical transport baseline. It preloads a
64-record indexed ring, then streams 900 synthetic seven-joint points and
gripper markers during 1000 verified 10 ms PDO epochs. The consumer is
called only on validated complete paired feedback; the source period can
be 10..100 ms in multiples of 10. It validates the carried-forward legacy
angle bounds, packet lengths, replay identity and ring capacity atomically;
it hashes the actual consumed bytes and reports queue occupancy, virtual
played count and errors. There is **no interpolation, setpoint conversion,
actuation, or ROS goal-success feedback** in this build. The synthetic
trajectory never reaches a motor. T10 RPDO targets remain the initial
measured raw values, controlword remains zero, and the servo bus is not used
for movement. This is not a powered group-motion qualification.

Test T12 only under the same disabled-drive conditions as T10: one CAN
master, all joints stationary and mechanically supported independently
of motor holding torque, drive disabled, independent cutoff, START released.
Do not run if support or disabled state cannot be established. No components
need to be removed to use this test if those conditions are already met.

    cmake --preset Release -B build/T12 -DCO_PDO_PROBE=ON -DCO_TRAJ_SHADOW=ON -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T12
    # Flash build/T12/Robot_CANopen.elf; fresh boot.
    py tools/group_test.py COM5 --t12-shadow

One T12 run includes T09 and the existing T10 timing/continuity gates; do
not rerun T10 first for this release. Save the automatically named
`capture_t12_v033_*.json`. Run once initially; if it fails, send the JSON
rather than retry. A full PASS additionally requires 900 accepted and
consumed records, 1000 shadow epochs, 100 post-completion epochs, exact
FNV-1a byte hash, no shadow error, and peak fill 60. The shadow lease is
still 500 ms via probe polling; shadow requests cannot renew it. The
legacy ROS bridge cannot connect to CO01 as a motion endpoint.

T12 RPC: 0x34 BEGIN (legacy 5/8-byte shape), 0x35 POINTS (1..3
legacy records), 0x36 END, 0x3c diagnostic report (32 bytes, <4B7I:
state,error,dt,prefill,accepted,played,ticks,hold,peak_fill,min_fill,hash),
0x12 abort (empty). 0x38 token T12 starts only after prefill and fresh
T09, 0x39 renews the transport lease. A fresh boot is required for each
session; all counters are virtual except the separate PDO timing report.
The 64-slot ring rejects stale replay outside retained history, conflicting
duplicates, gaps, bad lengths, out-of-range position fields and overflow.
Invalid writes never partially append. Starvation fails the run; no
automatic resume. T12 cannot coexist with the powered-test build flags.

## v0.3.2b — STM32 circular UART RX fix

Both T10 captures on host v0.3.2a ended at T09 cycle 1010 with
`Unexpected UART response`, zero CRC/gap counters and no SYNC events.
The bundled STM32G4 HAL can report a TC event and an IDLE event with the
same end-of-buffer position. The previous cursor reset to zero at TC,
so the repeated size callback delivered the entire DMA buffer again.
The new cursor retains the end sentinel, removing this reproducible
software defect on both USART1 and USART2. Logs lacked the unexpected
response bytes, so the physical runs cannot independently prove this
was their cause. The host now logs the expected and received frame,
RPC count and cumulative transmitted bytes and still rejects stale replies.

**Rebuild and flash v0.3.2b** (device and host both report 0.3.2b).
No CANopen timing, controlword, motion guard or pin changes. The
v0.3.2a host qualification remains active. Use the T10 build command
below and collect `capture_pdo_v032b_*.json` on fresh boots.

## v0.3.2a — host UART qualification patch

In the original host-only v0.3.2a patch, the STM32 image stayed at **0.3.2**. At that time, updating
`tools/group_test.py` is sufficient; no rebuild, reflash or wiring change.
This patch also accepts the previously supported T09/T10 firmware versions.

Before sending the first RPC, the script passively acquires the streaming
telemetry, then requires 100 consecutive valid samples (about 1 s) within
a 5 s deadline. Bytes rejected before the first valid telemetry frame are
recorded separately as acquisition diagnostics. Once aligned, any CRC
failure, discarded byte, missing/duplicate sample or sequence reset fails
qualification or aborts the test. The same parser buffer and sequence
continue through the first RPC and the entire run; nothing is flushed or
silently retried. Existing motion, timing and START gates stay unchanged.

- `host_version`: 0.3.2a; `version`: device firmware, normally 0.3.2.
- `uart_startup`: acquisition counters, alignment boundary, qualification
  result and first/last MCU sample sequence/tick.
- `uart`: counters from the first RPC onward; a PASS requires all error
  counters to be zero. `first_crc` identifies the pending command on bad CRC.
- `mcu_uart_before` and `mcu_uart_after`: command 0x07 MCU receive
  diagnostics, checked before starting T09 and after successful completion.
  Nonzero MCU error counters fail the run. They are not cleared by the host.
- A UART fault after acquisition stops polling immediately. The existing
  MCU lease policy remains active; on powered tests use the independent
  cutoff as documented below.

A startup CRC count is evidence of a rejected candidate, not proof of
electrical corruption or a partial frame. The patch does not repair
physical UART noise. Run T10 using the same command and save the new
`capture_pdo_v032a_*.json` files.

## T11 — powered six-drive bench qualification

Default builds stay LOCKED. T11A and T11B are separate opt-in images.
There is no ROS trajectory execution, homing, J7 or gripper actuation.
T11 disables torque at the end. Do not run it on an assembled arm or
gravity-loaded joints. Use only six mechanically isolated, secured,
unloaded motors with independent power cutoff and a single CAN master.
If this is not your setup, keep T11 off. Use T09 or T10 only under
their stated conditions. No rewiring or change to PB12 is required.

First repeat T10 on v0.3.2b with START released. Resolve any UART faults
after initial alignment, MCU UART errors or timing faults before powered work.

For each powered run start from a fresh boot, drives disabled and PRE-OP.
Keep START released until the script prompts during T09. Hold PB12 LOW
continuously until PASS. After a successful scan the script automatically
requests the selected powered test. On a fault, unexpected behavior or
loss of the host, use the independent cutoff immediately. Do not wait
for UART diagnostics or assume that PRE-OP removes torque.

    cmake --preset Release -B build/T11A -DCO_GROUP_BENCH=1 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
    cmake --build build/T11A
    # Flash build/T11A/Robot_CANopen.elf. T11A enables all six at measured position.
    py tools/group_test.py COM5 --t11-hold --confirm-isolated-bench

Review the T11A JSON before considering T11B. Only proceed after repeatable
HOLD and release on every motor. Check raw sign and travel for every node.
The test uses a fixed -256 encoder counts per motor, not joint angles.

    cmake --preset Release -B build/T11B -DCO_GROUP_BENCH=2 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
    cmake --build build/T11B
    # Flash build/T11B/Robot_CANopen.elf. Run separately with a fresh boot each time.
    py tools/group_test.py COM5 --t11-move --confirm-isolated-bench
    # Optional separate STOP trial. Stops short and does not return to origin.
    py tools/group_test.py COM5 --t11-move --stop-test --confirm-isolated-bench

### Timing, acceptance and failure handling

- T09 validates 216 objects and 1200 reads. T11 requires drift <=4 counts,
  START held >=1 s, a fresh scan (<500 ms after completion), and no MCU
  receive CRC increment. Command 0x38 requires the matching T11A/T11B token.
- Each drive gets 11 SDO transactions including CSP, 10 ms period, zero
  velocity, seed and status verification. These settings are not restored.
  After NMT Operational, 10 disabled cycles precede controlwords 6, 7, 15.
  Each transition waits for all six statuswords, up to 10 cycles.
- The T10 schedule and timing gates apply at 100 Hz. RPDO transmission
  type 255 permits asynchronous application. Sending six frames before
  one SYNC does not guarantee simultaneous actuation. An interrupted
  burst may already have affected some motors.
- T11A holds for 300 ticks. T11B holds 200 ticks, executes the 1324-tick
  T08 quintic round trip and holds another 300 ticks. STOP (0x12) during
  motion uses T08 braking then 100 hold ticks. Normal shutdown uses
  7, 6, 0, then 50 observation ticks with at least 10 stable at the end.
- Poll 0x39 to renew the 500 ms lease. Command 0x3B reads the 86-byte
  drive report without renewal. See tools/group_test.py for the layout.
  Legacy telemetry phase is not the T11 state. Inspect probe.error,
  fault_id, drive.fault_stage, node/step (SDO setup), held/moved, and
  per-axis peak tracking, hold and release drift in raw counts.
- Failure inhibits subsequent scheduled bursts. Firmware attempts 6040=0
  on every node, reads 6041 and requests PRE-OP. The ack and disabled
  masks on fault reflect replies, not physical torque. A stalled bus,
  reset or power loss can prevent recovery. Never rely on software STOP
  or the lease as an independent safety function. No automatic retries.
- PASS requires complete paired feedback, T10 timing limits, disabled
  mask 0x3F, fresh PRE-OP, clean telemetry and the selected test counts.
  Run sh tests/run.sh for native tests. These do not verify physical
  timing, electrical integrity, mechanical limits or watchdog behavior
  during MCU reset.

## T10 — physical PDO/SYNC timing with disabled drives

Default build is LOCKED. T10 is a distinct opt-in build. Its script first
runs T09 on the same boot. Only a fresh successful scan and read probe
permit the T10 command within 500 ms. Use a single CAN master, exactly the
six commissioned drives, independent cutoff, and mechanically supported,
stationary axes with drives already disabled. Leave START released.
NMT Operational permits PDO processing. The test sends actual targets
equal to the last T09 raw readings and controlword 0 (disable voltage).
Never depend on holding torque during this test. No SDO writes, enable,
mode changes, arbitrary host targets or commands to the ZL servo bus.

    cmake --preset Release -B build/T10 -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=ON -DCO_TRAJ_RX=OFF
    cmake --build build/T10
    # Flash build/T10/Robot_CANopen.elf, then from firmware/CANopen
    py tools/group_test.py COM5 --t10-disabled

One run per fresh boot. Allow about 30 s. Save capture_pdo_v032b_*.json.
Command 0x38 with ASCII T10 starts targeted NMT 1..6. A fresh heartbeat
from each node confirms Operational. Command 0x39 reads the 80-byte
snapshot and renews a 500 ms lease. Polling stops on UART failure.
The MCU attempts targeted PRE-OP on completion, fault or expiry. A missing
restored flag or interrupted capture leaves recovery unconfirmed.
Check all drive states before another trial. Do not retry on a live fault.

STM32G4 hardware TX FIFO depth is three. Each matching TX event triggers
the next frame, up to six. TIM2 compare at +2200 us requires all six TX
events by +1700 us, an idle transmitter and <=50 us compare lateness.
FDCAN SOF stamps use 2 us ticks. Each TPDO must arrive once per node
and type with a SOF after SYNC and before the next burst. The timing
test cannot establish drive-internal sampling simultaneity or accuracy
under torque. State codes 1..7 are START, wait Operational, RUN, restore,
wait PRE-OP, DONE, FAIL. Inspect failed_state, phase, fault_id (decimal
CAN ID), rx1/rx2 masks, per-axis pairs and statuswords. min_gap_us is
last RPDO SOF to SYNC SOF. max_span_us is first RPDO SOF to SYNC SOF.
A passing run requires 6000 RPDO, 1000 SYNC, 999 intervals in 9900..10100 us,
1000 paired sets per node, disabled status and fresh PRE-OP confirmation.
The T09-only command below performs no NMT changes.

## Legacy trajectory RX (independent optional RAM capture)

    cmake --preset Release -B build/RX -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=ON
    cmake --build build/RX

460800 8N1, CO01 framing. This diagnostic build captures up to 64 points
without playback. Legacy BEGIN 0x34 (5/8 bytes, dt 10..100 ms, prefill
1..32), POINTS 0x35 (u32 first + 1..3 records of 7 signed i32 centidegrees
and u16 gripper pulse, LE), END 0x36 and STATUS 0x37. Exact retries are
idempotent. Conflicting duplicates, gaps and overflowing packets are rejected
atomically. END freezes capture until BEGIN or STOP 0x12. Read back one
point using 0x3a with a zero-based u8 index. STATUS stays FILL, played=0,
tracking fields unused. Gain and mode are metadata only. No position,
velocity or homing validation for execution. Never treat capture ACK as
permission to send data to actuators. ROS 2 streaming, playback, J7 and
gripper actuation remain pending. Never link this capture to the PDO probe.

## T09 — six-axis scheduler in RAM and live read-only commissioning

T08 validated one isolated motor. T09 exercises six independent references
with a shared quintic clock in RAM. The real drives stay PRE-OP. The LOCKED
transmit gate accepts only whitelisted SDO uploads. No physical group SYNC,
RPDO, NMT, enable, interpolation write or powered group motion in this build.
The separate isolated T08 build remains available below.

Use a mechanically supported system with drives already disabled, an
independent cutoff, nodes 1..6 present and no other master. Do not rely on
motor torque for support. T09 cannot disable an already enabled drive.
From firmware/CANopen, build with the STM32 ARM toolchain and flash the ELF
from build/T09. Use one fresh MCU boot per trial. Leave START released.
Do not run another commissioning scan first.

    cmake --preset Release -B build/T09 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0
    cmake --build build/T09
    # After flashing Robot_CANopen.elf and closing other COM5 clients
    py tools/group_test.py COM5

Expect ~17 seconds and capture_group_v030_YYYYMMDD_HHMMSS.json. Keep the
JSON on failure. No automatic restart. The finite read sequence can finish
if the PC disconnects. Use the same script after a fresh boot for each run.

* Command 13 with ASCII T09 starts one scan and a bounded probe. Command 14
  reads an 88-byte little-endian snapshot (see tools/group_test.py).
  States 0 idle, 1 scan, 2 probe, 3 done, 4 failed. Errors use enum Error
  in App/Inc/co.h. Check node, index, sub and detail on failure. Detail
  contains the raw rejected scan value or SDO abort code when available.
* The MCU validates all 216 entries with T08 preflight rules per node.
  One outstanding upload every 10 ms, alternating six statusword reads
  and six position reads. Each object is sampled every 120 ms per node.
  Require 1200/1200 responses before the next slot, disabled status,
  PRE-OP heartbeats, clean timing, CAN and UART counters. max_ms is the
  largest task-observed response age in milliseconds, with 1 ms resolution.
  Position and peak_drift are raw observations relative to the scan seed.
  No calibrated mechanical drift limit is inferred. Discarded bytes during
  initial host synchronization are logged separately.
* RAM model uses 512 ticks out, 88 HOLD, 512 back, 88 HOLD with independent
  signed amplitudes. Six zero-controlword RPDO images precede a single
  modeled SYNC. A missing, duplicate, stale or late completion is rejected.
  The 2200 us lead and 500 us guard are design assumptions. T08 measured
  666–682 us from one RPDO SOF to SYNC, insufficient for a six-frame burst.
* 500 kbit/s Classic CAN standard IDs, including intermission and conservative
  stuffing. At 100 Hz the proposed group traffic uses at most
  6 × (115 + 85 + 135) + 55 = 2065 bits per 10 ms (41.3%) before heartbeat,
  SDO, contention and retries. Six RPDOs alone need up to 1380 us of wire
  time, leaving 320 us before the guard for queue refill and contention.
  T09 actually sends only one SDO pair per slot during the probe (up to
  5.4% plus heartbeat). UART 460800 8N1 carries 21400 B/s telemetry plus
  under 2100 B/s of polls/replies. No change to the C0 telemetry layout.

PASS covers read-only communication and simulated scheduling. Still to
measure before group enable: real TX FIFO refill, six SOF timestamps before
SYNC, paired TPDO freshness for all nodes, fault handling under load,
joint calibration and gravity support. No seventh-axis command path here.
Run sh tests/run.sh for native sanitizers, mocked UART and regression tests.

## T08 — bounded continuous CSP, one isolated unloaded motor

Default build remains read-only. No automatic enable at power-up. Do not run
on the assembled arm or use motor torque for gravity support. Keep all six
nodes present and PRE-OP, no other CAN master. Use a secured, mechanically
isolated unloaded motor, independent cutoff and the T03/T07b prerequisites.
START is a software permit only. Faults and expiry can remove torque.

From firmware/CANopen, build in a separate directory:

    cmake --preset Release -B build/T08 -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
    cmake --build build/T08

Flash the T08 image, then run once per boot:

    py tools/motion_test.py COM5 --node 1 --direction -1 --session --continuous --confirm-isolated-bench

Hold START when prompted through DONE. Use independent cutoff immediately on
fault or unsafe behavior. Three fixed 256-count quintic round trips (13.24 s
each) with 6 seconds of enabled HOLD after each. Two explicit NEXT requests,
no intermediate disable or reseed. Host latches stationary STOP then issues
OFF after another 10 samples. Expect ~58 s active plus setup and shutdown.
CONT allows 8 s maximum per HOLD and 70 s total. KEEP expires after 500 ms.
No indefinite mode, no change to the legacy SESS limits or motion envelope.
Use --session --stop-test without --continuous for T07b.

Read active_csp_result separately from post_disable_result and overall result.
POST_RELEASE still fails the full test. Peak and terminal CAN histories are
read after the run. See DIAGNOSTICS.md for trace validation. Retain the CSV
and motion.json even if the test fails. Native regression: sh tests/run.sh.

## T07b — CAN timing diagnosis with controlled stop (v0.2.1)

T07 on v0.2.0: one complete PASS; one LATE at cycle 800 (10,114 us
actual SYNC, compare lateness <=5 us); one POST_RELEASE (17 counts) after
successful STOP/HOLD. The v0.2.1 change moves the guard SDO window from
+3..5 ms to +3..4 ms relative to each 10-ms owner cycle. No change to 10-ms
guard cadence, 25-ms response timeout, 150-ms maximum guard age, 700-us
SYNC phase, 9,900..10,100-us actual period limits, RPDO lead or recovery.
External traffic can still delay CAN SOF, so this is not a proven fix for
the 10,114-us event. No heartbeat, driver, CubeMX or wiring changes.

The firmware keeps the most recent 48 CAN diagnostic records in statically
allocated RAM (960 bytes plus ring metadata). They record local monotonic
time, CAN clock, frame ID, request/actual TX event/RX SOF, cycle and fault
origin. The owner freezes the ring before recovery or on normal DONE.
GET_TRACE (0x0C) returns up to four records per page only after terminal.
The Python session test adds `can_trace` (raw records + reconstructed recent
SYNC periods and request-to-SOF delays) to its existing JSON. It never
polls this RPC during motion. Full T07b PASS requires matching terminal trace.
Early LATE leaves Controlled Stop, HOLD and Post Disable as NOT_RUN if
those phases were never reached. Actual faults remain FAIL.

## T07b — controlled session stop on one isolated, unloaded bench motor

Read-only by default. No auto-enable, no multi-axis operation or arbitrary targets.
Use only on a secured motor mechanically isolated from the arm with independent
cutoff and the existing T03/T06 preflight conditions. Otherwise stay locked.
Never rely on HOLD to support gravity loads. Permit loss, KEEP expiry, bus faults,
guard violations or timeout can remove torque. PB12 is a test permit only.

From firmware/CANopen, run native regression with `sh tests/run.sh`.
Use a separate build directory to avoid leaving motion flags in the default cache.

    cmake --preset Release -B build/T07b -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
    cmake --build build/T07b
    py tools/motion_test.py COM5 --node 1 --direction -1 --session --stop-test --confirm-isolated-bench

Flash the T07b image before the Python step. Hold physical START as prompted until
DONE. On unsafe behavior or fault use independent cutoff immediately. One run per boot.
The script starts one full fixed quintic round trip, holds, requests NEXT, then
requests BRAK during the second outbound ramp. The MCU slows the profile clock
over 20 commands, observes 100 fixed-target cycles and enters enabled HOLD.
The host observes at least 300 HOLD samples (~3 s) then explicitly requests OFF
for the isolated bench shutdown test. The target remains offset from the seed.
No automatic return or restart. Session limits remain 5 s per HOLD, 45 s total,
KEEP <500 ms. This is not an indefinite torque mode or a validated safety stop.
A session without --stop-test runs the original T06b regression. Single MOVE/QUIN
and legacy HOLD tests still perform their original automatic shutdown.

Acceptance requires exact second-ramp targets, a stationary endpoint, both HOLD
windows, all timing/guard checks and complete OFF including 50 passive samples.
A release fault remains FAIL even if timing is INCOMPLETE. See DIAGNOSTICS.md.

## Earlier bench tests and prerequisites

**T04b — one motor CSP HOLD on six-node CAN (experimental)**. Default build is still locked.
T05c adds bounded quintic motion, multi-layer supervision and characterization; fault diagnostics retained. See below before changing build flags.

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

    cmake --preset Release -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_GROUP_BENCH=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.3.3.bin

Use your local Cube/VS Code settings and check USART1 = 460800 before flashing.
Do not load a previous .elf/.bin. The current commit does not contain a new
binary: target cross-build must be done locally, see TESTS.txt.
Host regression on Linux/WSL: `sh tests/run.sh`.

## T03 test procedure

1. Reboot MCU with six X42S nodes (IDs 1–6), independent power-stage safety,
   no other master. Wait for heartbeat (flags 0x3f locked / 0xbf bench), no physical permit.
2. Run from project root (adjust COM port, choose new filenames):

    python -m pip install pyserial
    python tools/monitor.py COM5 --csv capture_locked_v016.csv --commission commission_v016.csv --duration 600 --quiet

   This starts the one-shot scan, polls the results and continues recording
   primary telemetry. It saves commission_v016.csv and commission_v016.uart.json
   (UART counters before and immediately after scan, not entire 600 s).
   Without --commission monitor remains passive. On communication failure
   inspect the console and retained capture; reboot before another scan.
3. Offline check (capture duration is approximately 600 s; accept boundary
   sampling difference via min-samples if necessary):

    python tools/analyze_capture.py capture_locked_v016.csv --min-samples 59900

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

    python tools/hold_test.py COM5 --node 1 --csv capture_hold_v016.csv --confirm-isolated-bench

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
do not repeatedly retry. The host outputs capture_hold_v016.csv and
capture_hold_v016.hold.json. If the name already exists, the script chooses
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

## T05c — v0.1.6 CSP motion characterization

**Isolated, secured, unloaded motor only.** All six CAN nodes remain connected
and other nodes remain Pre-operational / switch-on disabled. Do not run on
the assembled/coupled arm or gravity-loaded joint. If isolation is not
possible, use the default LOCKED read-only build until a separate
risk assessment and commissioning plan is established. Independent physical
power cutoff must be accessible; PB12 START is not a safety-rated E-stop.
Use independent cutoff immediately on a fault; do not wait for diagnostics.
No wiring, CubeMX, PDO mapping, speed limit configuration, or CAN bitrate
changes. No PP, PV, HM or external arbitrary targets.

Build only for the isolated node (example node 1):

    cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
    cmake --build --preset Release

Verify new ELF/build flags. Reboot with all six drives PRE-OP / disabled,
no other master. T05c default quintic:

    py tools/motion_test.py COM5 --node 1 --direction 1 --profile quintic --confirm-isolated-bench

Linear baseline with identical v0.1.4/v0.1.5 command schedule, if needed
after reviewing the first test and rebooting:

    py tools/motion_test.py COM5 --node 1 --direction 1 --profile linear --confirm-isolated-bench

Both profiles are fixed firmware-generated, one attempt per boot. Direction
is raw encoder sign, not calibrated joint direction. HOLD still available
using v0.3.2 hold_test.py. CO_MOTION_TEST=0 rejects MOVE and QUIN.

| Phase | Linear cycles | Quintic cycles |
|---|---:|---:|
| Initial dwell | 100 | 100 |
| Outward ramp | 256 | 512 |
| Outer dwell | 100 | 100 |
| Return ramp | 256 | 512 |
| Final dwell | 100 | 100 |
| Total | 812 (8.12 s) | 1324 (13.24 s) |

Both use 256 counts excursion relative to the captured 6064 seed, period
10 ms. Quintic p(s)=256*(10s^3-15s^4+6s^5), s=k/512, computed in uint64_t
with nearest integer rounding (no FPU needed), ramp time 5.12 s.
Continuous model peak speed = 1.875*256/5.12 = 93.75 counts/s;
peak acceleration = (10/sqrt(3))*256/5.12^2 = 56.4 counts/s^2.
Linear speed 100 counts/s. Firmware second TX gate checks exact fixed
setpoint and at most 1 count change versus last correlated target.
Discrete rounded setpoints have 0/1-count increments, are not a smooth
physical velocity/acceleration guarantee. Native tests verify all 512
quintic samples, symmetry to rounding precision and endpoints; no increase
in commanded excursion or peak setpoint increment.

T05b captured raw position steps: cycle 153, target 53, actual 42,
previous actual 37, raw 606C=4. The old 4-count hard threshold tripped
while tracking error decreased. v0.1.6 replay of cycles 104..153 passes.
This is NOT proof of physical safety or full trajectory completion.

Multi-layer supervision (experimental native-count bounds):
- Keep tracking error <=64 counts every correlated cycle, endpoint error
  <=16 in final 50 cycles of each dwell. Full travel + tolerance reserved
  within configured position bounds before enabling.
- Raw 606C plausibility <=8 in ramp/early endpoint settling, <=2 at
  standstill, unchanged. No known CANopen 606C scaling for this drive.
- Instantaneous absolute position step <=8 counts in ramp/settling and
  <=4 counts at standstill (the latter unchanged).
- Sliding 10 consecutive correlated sample steps: absolute travel sum
  <=30 counts/100 ms, so oscillation cannot hide behind zero net velocity.
- While moving, tracking error >16 counts in a consistent direction must
  produce >=2 counts of net progress toward target within 25 subsequent
  sample intervals (250 ms). Reset monitor when error enters band or sign
  changes. Frozen encoder/continued tracking error still aborts.
- Five other nodes: same read-only guarded PRE-OP and status checks,
  KEEP, START, one SYNC then correlated TPDOs; no periodic CAN growth.

The 8-count instantaneous and 30-count window bounds are provisional
bench decisions based on observed 5-count short step and catch-up motion,
not calibrated velocity/current limits. They deliberately remain bounded
and independent of command profile. No automatic adjustment/retry.
New codes SUSTAINED_RATE=18 and NO_PROGRESS=19; all prior error codes
unchanged. Any violation latches FAIL. Fault recovery exactly as v0.1.5:
cancel pending traffic, selected 6040=0 once, matching ACK, wait 20 ms,
read selected 6041 once, timeout overall 300 ms. No automatic return
on fault, no re-enable, no claim of mechanical safe stop. Normal completion
returns to seed, then T04b shutdown with selected NMT Pre-operational.

Host PASS requires matching selected profile and confirmed profile cycles,
observed signed excursion 240..320 counts and target excursion 256,
peak correlated tracking <=64, sampled final position within 64,
peak step <=8 and fully observed 10-step travel <=30, DONE and all
disabled/Pre-operational, existing timing/counter/guard checks.
CSV layout V3 unchanged, with paired target/actual and sample cycle.
JSON adds selected profile, observed onset (first nonzero command to
>=2 counts in requested direction), moving tracking RMS, peak sampled
100-ms absolute travel, RMS of 100-ms measured-vs-commanded velocity
in counts/s, endpoint settling estimates. Metrics omit windows with
missing samples. Equivalent peak lag is only reported for the linear
ramp, where error/command speed can be computed; it is not actuator-delay
calibration. No single value should be used as a CBF-QP delay model.

Output capture_motion_v016_<timestamp>.csv and .motion.json.
Review both before another run. No need to repeat T04b unless investigating
regression. On completion restore explicitly locked flags:
    cmake --preset Release -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_GROUP_BENCH=0 -DCO_PDO_PROBE=OFF -DCO_TRAJ_RX=OFF
    cmake --build --preset Release

## T05f — v0.1.7 state-aware release characterization

T05e (- quintic) completed all 1324 commanded profile cycles twice, then
failed at cycle 1330 (H_VOLTAGE): raw position 6 -> -3 and 3 -> -9,
raw 606C=-6, Statusword 0x0240. This is evidence of a transitory
feedback excursion at voltage disable, not proof of actual shaft motion
or of a safe stop. No further position samples existed in those files.

Only motion (MOVE/QUIN) changes; T04b HOLD behavior remains unchanged.
Enabled/transition monitoring retains the existing tracking/rate/velocity,
progress, and endpoint bounds. The voltage-disable sample is classified
as passive ONLY if both correlated TPDOs arrived and the Statusword
masked by 0x006f equals 0x0040 (no fault bit, mode 8). Before that,
normal limits apply, regardless of PDO arrival order.

After confirmed disabled, H_POST_DISABLE (26) sends **SYNC only** to
observe 50 further paired samples (500 ms, no selected RPDO or targets).
The other five nodes stay guarded PRE-OP/disabled. START, KEEP, bus,
deadline, heartbeat, foreign-master and feedback requirements remain.
Then request selected NMT PRE-OP, verify heartbeat, and finish.
A fault still latches and follows the preexisting best-effort one-shot
voltage disable/readback path; no re-enable and no automatic retry.

Provisional raw bench acceptance (not calibrated physical safety):
- First release step <=16 counts, raw |606C| <=8; report release_warning
  if step >4 or |606C| >2, even if the whole characterization passes.
- Throughout observation, |q-pre_disable_q| and |q-reference| <=16 counts,
  total absolute travel including release <=30 counts, raw |606C| <=8.
- Subsequent steps <=4 counts; final 10 consecutive samples require
  step <=2 and raw |606C| <=2. No automatic extension of the window.
- Missing/invalid paired PDO, unexpected state/NMT, excessive drift,
  instability, or lost permit fails. No relaxation while torque is enabled.

T05f uses the same build flags and isolated bench requirements as T05c.
Start with negative quintic, one attempt per reboot:

    py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --confirm-isolated-bench

Expected profile cycles 1324 (unchanged), normal total SYNC 1380;
linear 812 / 868. T04b 10000 / 10006 unchanged. The driver may fail to
produce TPDOs when disabled; if so the test must fail, not bypass feedback.
CSV captures passive samples, JSON separately records motion_result,
shutdown_result, post_disable_result and release_warning. PASS is a
bounded bench characterization, never certification of motor safety.
If WARNING, inspect post-release drift and settling even with PASS.

## T06a — v0.1.8 bounded persistent CSP session (opt-in)

**Isolated secured unloaded single motor only; independent physical cutoff
required. Not for an assembled, coupled or gravity-loaded robot.** Default
build stays LOCKED. No wiring, PDO mapping, UART/CAN bitrate changes.
T05f reproduced two release failures (cycle 1331: step 7 >4; cycle 1346:
drift 17 >16). These still FAIL in v0.1.8. No release guard relaxation.

Use the existing selected bench-node motion build. Example:

    cmake --preset Release -DCO_HOLD_NODE=1 -DCO_MOTION_TEST=1
    cmake --build --preset Release
    py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --session --confirm-isolated-bench

SESS explicitly starts one fixed quintic excursion (256 counts, 1324 cycles).
On completion, remain operation-enabled in H_SESSION_HOLD (27), sending
the immutable original seed with CW=15. No NMT start/disable between
profiles. After at least 100 completed correlated HOLD samples, NEXT is
permitted once for the same seed/direction/profile. The selected-node
TX whitelist, all existing motion guards, and five other nodes' pre-op
and disabled guard checks remain active, plus endpoint error <=16 in HOLD.
The host waits for 110 observed HOLD samples before NEXT/STOP, then at
least 120 on the second HOLD before OFF. STOP in stationary HOLD latches
no more profiles, keeps the current target and clears pending NEXT.
OFF is allowed only in verified stationary session HOLD after 100 samples;
it performs the existing H_DISABLE -> H_READY -> H_VOLTAGE -> H_POST_DISABLE
-> NMT PREOP sequence. A normal moving deceleration STOP is NOT implemented:
STOP outside session HOLD is the existing latched abort/recovery path,
never a motion resume. OFF during motion is rejected.
The ordinary T04 HOLD and T05 MOVE/QUIN paths remain unchanged.

At most two fixed profiles, maximum 500 cycles per session HOLD and
45 s per session (including admission), one session per boot.
Lost START/KEEP, guard failure, incorrect status, unexpected CAN master,
missed feedback or deadline, session/hold timeout: latched fault and
existing bounded emergency disable/readback ONLY. No automatic retry,
no indefinite torque, no arbitrary target or multiple selected nodes.
Maintain independent cutoff access and continuous START throughout.

T06a acceptance separates motion (both full profiles), session HOLD,
shutdown/post-disable, active SYNC timing and all-SYNC timing. Full PASS
requires ALL criteria. A release failure can coexist with motion/HOLD PASS;
neither constitutes physical safety. Keep raw 9784 us transition visible:
GET_SESSION logs active, first-passive transition, and subsequent passive
hardware TX timestamp intervals. No artificial padding CAN frames or
widening of timing tolerance. The timing-offset hypothesis must be
verified on hardware before correcting the scheduler. If the same release
failure persists, do not repeat to chase PASS; inspect the logs.

## T06b — v0.1.9 fixed-phase SYNC and drive lifecycle diagnostics

**Same mechanically isolated, secured, unloaded single-motor bench only.
Independent physical cutoff required.** Do not run on the assembled or
coupled robot, gravity-loaded axis, or without independent cutoff. LOCKED
default remains. No wiring, CubeMX pin/clock config, PDO mappings or bitrate
changes. TIM2 previously used as 1 MHz free-running timestamp now also uses
internal channel 1 compare (no GPIO). TIM7 retains the 1 ms owner wakeup.

T06a observed 9784 us at the first SYNC-only cycle in both trials. Active
and subsequent passive periods were within 9900..10100 us. This supports
the hypothesis that removing the RPDO advanced SYNC SOF by 216 us.
v0.1.9 separates TX requests:
- Every 10 ms owner cycle, stage and validate a single RPDO if required.
- Arm TIM2 compare at fixed TIM7-grid phase +700 us. Require >=350 us
  lead to queue RPDO, >=50 us for SYNC-only. Confirm exact RPDO TX event
  (matching cycle marker) and empty CAN TX before SYNC is requested.
- Compare releases SYNC only with valid cycle, permit, KEEP, no fault,
  <=50 us compare lateness. No catch-up or padding CAN frame.
- Track actual paired RPDO/SYNC hardware SOF timestamps. All measured
  SYNC intervals still require 9900..10100 us; violation now latches LATE
  immediately at next owner tick. A fixed request time does NOT guarantee
  fixed physical SOF under CAN arbitration. Real hardware validation needed.
- Missing/stale TX event, pending/busy CAN or invalid state inhibits
  the slot; fault cancels queued traffic and uses existing bounded
  emergency disable/readback. Phase failure never blocks recovery SDO.

Phase 700 us and lead/lateness values are provisional single-node bench
engineering choices; do not assume sufficient lead for six RPDOs.
All v0.1.8 motion and post-release thresholds remain. STOP while moving
still aborts; normal deceleration STOP, loaded/multi-axis operation are
deferred, not implemented. The 17-count release fault remains a fault.
The 16-count trial can pass only if all other criteria pass.
Report driver-reported disabled evidence separately from completed NMT
shutdown and post-release stability; no statusword proves physical safety.

Same session test command after updating/building v0.1.9:
    py tools/motion_test.py COM5 --node 1 --direction -1 --profile quintic --session --confirm-isolated-bench

Call it T06b. Keep START until terminal; use independent cutoff immediately
if abnormal. Do not retry automatically. A phase fault must fail the test,
even if the previous trajectory completed. Examine separate motion, HOLD,
driver-status, shutdown, post-release and timing results; overall PASS
still requires ALL original acceptance criteria plus phase diagnostics.

### v0.3.6
See [HOME_COORDINATES.md](HOME_COORDINATES.md) for the locked homing policy, CSP HOLD handoff and opt-in read-only T15 coordinate evidence. No motor actuation in T15.

### v0.3.6a
Use [T15A direction verification](T15A_DIRECTION.md) on installed arms without independent angular metrology. Short, read-only snapshots, selective retest, no actuation.
