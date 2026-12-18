# Robot_CANopen v0.1.2 — STM32G474VET6

**T03 — read-only commissioning**. Based on v0.1.1-test-460800 (T02:
60,000 frames / 600 s, zero host CRC errors and sequence gaps). This image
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

    cmake --preset Release
    cmake --build --preset Release
    arm-none-eabi-objcopy -O binary build/Release/Robot_CANopen.elf Robot_CANopen_LOCKED_v0.1.2.bin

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
