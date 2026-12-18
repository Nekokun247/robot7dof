# Robot_CANopen v0.1.3 — STM32G474VET6

**T04 — isolated single-motor CSP HOLD (experimental)**. Default build is still locked.
See T04 below before changing build flags.

## T03 compatibility (default build only)

**T03 — read-only commissioning**. Based on v0.1.1-test-460800 (T02:
60,000 frames / 600 s, zero host CRC errors and sequence gaps). The default CO_HOLD_NODE=0 image
is not a motion firmware. Keep power-stage isolation / independent E-stop,
hardware support and no other CAN master; a software lock is not a safety function.
An already enabled drive or external CAN master can still cause motion.

- USART1 460800 8N1, CAN Classic 500 kbit/s, USART2 unchanged.
- Telemetry C0 at 100 Hz, 191-byte payload / 198-byte frame, identical CSV
  layout since v0.1.1; no SYNC or PDO transmission in this version.
- CO_ARM, CO_PROFILE, CO_AUX must be zero. Compile-time guard plus
  command rejection and CAN TX whitelist. No NMT, SDO download, PDO, SYNC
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

    cmake --preset Release -DCO_HOLD_NODE=0
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.1.3.bin

Use your local Cube/VS Code settings and check USART1 = 460800 before flashing.
Do not load a previous .elf/.bin. The current commit does not contain a new
binary: target cross-build must be done locally, see TESTS.txt.
Host regression on Linux/WSL: `sh tests/run.sh`.

## T03 test procedure

1. Reboot MCU with six X42S nodes (IDs 1–6), independent power-stage safety,
   no other master. Wait for heartbeat (flags 0x3f), no physical permit.
2. Run from project root (adjust COM port, choose new filenames):

    python -m pip install pyserial
    python tools/monitor.py COM5 --csv capture_locked_v012.csv --commission commission_v012.csv --duration 600 --quiet

   This starts the one-shot scan, polls the results and continues recording
   primary telemetry. It saves commission_v012.csv and commission_v012.uart.json
   (UART counters before and immediately after scan, not entire 600 s).
   Without --commission monitor remains passive. On communication failure
   inspect the console and retained capture; reboot before another scan.
3. Offline check (capture duration is approximately 600 s; accept boundary
   sampling difference via min-samples if necessary):

    python tools/analyze_capture.py capture_locked_v012.csv --min-samples 59900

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

## T04 — fixed position bench test

**Do not use on the assembled arm or any gravity-loaded joint.** Only one
X42S and its mechanically uncoupled unloaded motor on the bench, secured
against movement; disconnect other drives from CAN, no other master. Keep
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
The period write changes runtime configuration; persistence across power
cycles depends on driver behavior. Verify on the next read-only scan.

T04 build example, only if node 1 is the isolated motor:
    
    cmake --preset Release -DCO_HOLD_NODE=1
    cmake --build --preset Release

Check the CMakeCache.txt value before flashing the newly built ELF.
Start MCU and driver in Pre-operational / switch-on disabled; if not,
do not proceed. For the default LOCKED image always explicitly configure
-DCO_HOLD_NODE=0 (CMake cache persists across builds).
Run (COM5 and node selected in the build must match):

    python tools/hold_test.py COM5 --node 1 --csv capture_hold_v013.csv --confirm-isolated-bench

The host checks version/config, waits for stable isolated heartbeat and
physical START held >=1 s, then sends an explicit HOLD request. Keep START
held until DONE; automatic stop after 10,000 confirmed HOLD cycles (~100 s).
KEEP every ~100 ms, watchdog 500 ms; release START, communication loss,
missing feedback, unexpected status, drift, EMCY, missed deadline latch
FAULT. On STOP or completion, verify CiA 402 0x23 -> 0x21 -> 0x40, then
targeted NMT Pre-operational and heartbeat 127. No restart without reboot.
On any fault or uncertainty cut power independently and inspect logs,
do not repeatedly retry. The host outputs capture_hold_v013.csv and
capture_hold_v013.hold.json; Ctrl+C is an abort, not a verified shutdown.

T04 PASS: 10,000 confirmed HOLD cycles, DONE, error=0, heartbeat 127,
final statusword switched-on-disabled, no growing error/gap counters,
one SYNC TX event per transmitted cycle, measured 9.9–10.1 ms SYNC
periods, no raw follow-limit violations. Host PASS is provisional:
validate actual CAN frame order, period, target, TPDO correlation and
disable on a CAN logger, and actual stationary motor behavior. A failed
test must not be treated as proof of safe stop. Cross-build and hardware
T04 not run in the development environment.
