# v0.3.4a T13 timing fault patch

## Evidence and scope
Capture capture_t13_v034_20261220_000227.json contains 900 consumed
points (hash 3029160592), shadow ticks 999, HOLD 99, final telemetry
1000 SYNC events and max actual SOF period 10114 us. Probe snapshot
was older (999 SYNC) than shadow abort. The firmware checks both
actual SOF period (9900..10100 us) and RPDO-to-SYNC span/gap; the
old capture lacks the final fault ID/phase/span and terminal model.
The period is out of spec; an exact physical blocking cause cannot
be established from that capture. No claim of a motor, MCU CPU,
CAN arbitration or driver defect without further evidence.

No loosened thresholds, retries, skipped epochs, phase change,
PDO layout, heartbeat period, drive setting, host ABI or CSP core
change. A request time does not imply CAN SOF time: even highest
priority traffic cannot preempt a frame already transmitting.
A phase tweak without evidence could shift a collision rather
than fix it. This is a diagnostic/failure-handling patch; the
physical timing violation may recur. No automatic movement.

## T13-only firmware additions
* First probe fault latches cycle and phase; a SYNC gate failure
  captures its measured period (0 if unavailable).
* Circular history (48 x 20-byte records) for RPDO/SYNC requests,
  arm due time, CAN TX events and RX frames. Each record has TIM2
  1-us time and sampled FDCAN timestamp counter; TX/RX event stamps
  are physical SOF timestamps. The request timestamp is sampled
  immediately BEFORE HAL queueing, not a hardware enqueue instant.
* History freezes before recovery on error, or at transition into
  restoration after normal completion. If restoration subsequently
  fails, the final probe report still carries that error; the
  timing trace intentionally excludes restoration traffic.
* Read-only RPC 0x3e, payload 1-byte page (0..11); reply uses existing
  trace layout (<4B header + up to four <IIIHHHBB records).
  Only accessible after probe P_DONE/P_FAIL; does not renew the lease.
  CT_FAULT: detail=first error, id=CAN ID, cycle=fault cycle,
  aux=(failed_state<<8)|failed_phase. CT_TERMINAL: end of timing
  capture, not confirmation of PRE-OP, aux=failing SOF interval (us).
  Record clock zero is valid at rollover; captured history is bounded,
  not a full bus analyzer. No added UART traffic during a normal epoch.

## Host changes
Recognized semantic or CRC-valid MCU rejection stops POINTS/END
refill; if the firmware did not already abort, host requests STOP.
Transport integrity loss fails closed without a retry; firmware lease
expires. If STOP rejected, observe read-only shadow until lease
expires; never renew an uncertain active lease. After terminal,
read probe, PRE-OP status, shadow, model, frozen trace, and MCU UART
diagnostics; log the first shadow failure separately from terminal.
Do not accept PASS with missing/invalid required T13 trace on v0.3.4a.
Existing T12/T10/T11/legacy versions remain supported.

## Run once on STM32
Only under established stationary disabled-drive conditions,
independent mechanical support/cutoff, single CAN master, START
released, as in T12/T13. If those conditions are not established,
do not run. No powered mode or hardware modifications.

    cmake --preset Release -B build/T13 -DCO_PDO_PROBE=ON -DCO_TRAJ_SHADOW=ON -DCO_CSP_MODEL=ON -DCO_GROUP_BENCH=0 -DCO_HOLD_NODE=0 -DCO_MOTION_TEST=0 -DCO_TRAJ_RX=OFF
    cmake --build build/T13
    # Flash build/T13/Robot_CANopen.elf; fresh boot.
    py tools/group_test.py COM5 --t13-model

Send capture_t13_v034a_*.json whether PASS or FAIL. No repeated T12
or T10 required. Native tests simulate an on-time compare with SOF
10114 us and reproduce asynchronous host reporting; actual timing,
trace instrumentation overhead, and MCU build remain to be verified
on the target (ARM toolchain unavailable in development environment).
