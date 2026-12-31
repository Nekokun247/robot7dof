# Vision v0.4.5 — RGB-D integration and reliability

Base: gpt/main d6e8cb4 (v0.4.4b). T02 300 s passed with 14.27 Hz
targets and 29.99 Hz obstacles. All three T03 runs failed: depth ingress
rejected nearly 100%, zero obstacles, no graspable target; the third
run also had a 7.97 s target gap. Input rejection is proven, but the
clock/SDK/USB/DDS root cause has not yet been measured.

## Changes

- Classify admission before conversion: accepted, too_old, future_stamp,
  invalid_stamp, disabled. Same input/output age limits and future tolerance;
  no retimestamping, no stale-result fallback, no changes to calibration,
  depth registration, FP16 TensorRT engine/schema or model.
- Measure signed ROS capture age (including negative values), monotonic
  callback interval, capture interval, ROS-vs-monotonic clock step,
  duplicates/backward stamps, completed gap and current silence. Bounded
  samples (256 per metric per heartbeat), cumulative counters, no new
  image subscriptions. The Fast and HD diagnostics refer to separate
  callbacks (or the lane guard drain when shared ingress is selected).
- Steady-clock one-second diagnostic heartbeat, state starting/no_input/
  no_fresh_input/recovering/healthy/disabled. After three advancing fresh
  frames state recovers; this is diagnostic only. Existing rate gates,
  temporal filter reset after gaps, freshness and scene/target guards
  retain their behavior. A healthy raw input does not authorize motion;
  no autonomous USB reset/device reboot or motor command is added.
- Benchmark includes ingress heartbeat samples, per-session counter
  deltas, latest state, system-wide UDP errors and socket buffers,
  applied-scene age and T03 integration checks. First/last heartbeat
  windows can overlap the measurement boundary; lifetime max gap in
  latest is not restricted to the benchmark. Counter deltas exclude
  first heartbeat; use event timestamps/driver CSV to correlate faults.
  UDP errors are host-wide, not proof of DDS loss. Missing metrics fail
  the T03 checks instead of allowing false PASS. The checks are for a
  300 s stationary single-target full-service run, not safety certification.
- Verified pinned OrbbecSDK_ROS2 submodule 0ea4ab68:
  gemini_e.launch.py exposes enable_frame_timestamp_csv and
  frame_timestamp_csv_file. Driver logs SDK system/device/global and
  sensor timestamps, frame indexes, SDK arrival and pre-publish intervals.
  The configured PID 0x0614 is an OpenNI device in pinned utils.cpp;
  the driver forces time_domain=system, so do not blindly override it
  with device/global or retimestamp images at the consumer. The new
  launch camera_timestamp_csv argument enables this existing trace only
  when a new file path is supplied; driver report reads it after shutdown.
- Optional camera_image_qos:=sensor_data switches only raw color/depth
  publishers from driver default to best-effort sensor-data QoS. This is
  a controlled mitigation experiment, not a default change. Reliable
  subscribers would be incompatible; inspect endpoints before trying.
- Keep hd_threads:=3, yolo_overlap:=true, depth_shared_ingress:=false.
  No changes to UART/CAN, STM32, planner, firmware or Unity interfaces.

## Build (direct gpt/main, no overlay)

Stop all camera/vision nodes and use a fresh terminal.

```bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
export YOLO_VENV="$HOME/venvs/yolo"
ros2 run robot7dof_vision vision_engine --version
```

Expected 0.4.5. Existing validated best_fp16_736x1280_raw_nms.engine
and JSON remain valid; no re-export, validation threshold change or
dependency installation necessary.

## T03-D1 — full services, control publisher QoS, stationary robot

Use same scene and services as last T03. Do NOT run pick/place or motion.
Stop old camera launch first. Terminal A (source install setup as above):

```bash
mkdir -p "$HOME/vision_bench"
TRACE="$HOME/vision_bench/T03_D1_$(date +%Y%m%d_%H%M%S)_orbbec.csv"
echo "$TRACE"
ros2 launch robot7dof_vision camera.launch.py \
  yolo:=true obstacles:=true yolo_backend:=trt hd_threads:=3 \
  yolo_overlap:=true depth_shared_ingress:=false capture_guard:=true \
  camera_image_qos:=default camera_timestamp_csv:="$TRACE"
```

Check driver logs for CSV logger enabled and current time domain.
Terminal B (source ROS workspace):

```bash
ros2 run robot7dof_vision vision_benchmark \
  --seconds 300 --warmup 5 --label T03_D1_v045 \
  --gpu --processes --expect-yolo --expect-obstacles
```

Do not use --images (adds high bandwidth subscriptions). Do not use
--camera-only for T03. After benchmark, stop camera in terminal A with
Ctrl-C so the driver CSV is flushed; then run in the same shell:

```bash
ros2 run robot7dof_vision vision_driver_report "$TRACE" --out "${TRACE%.csv}.json"
```

Send benchmark summary.json, driver trace JSON and preferably events.jsonl
and driver CSV if further correlation is needed. CSV contains startup
and warmup; use signed age and clock/gap diagnostics to interpret, not
as an exact same-window comparison.

Interpretation:
- SDK arrival <25 Hz / large arrival gaps: inspect camera/USB/usbipd,
  driver acquisition. Do not fix this by relaxing guards.
- SDK arrival good but publish gap/arrival-to-publish high: driver
  processing/publisher pressure; inspect image QoS and CPU.
- SDK publish good but callback gaps or signed age high: DDS delivery/
  executor/clock investigation; check UDP RcvbufErrors and rmem_max.
- Future/invalid stamp or ROS-vs-monotonic discontinuity: check clock
  domain and use_sim_time; do not overwrite capture stamps.
- Node ingress healthy but no valid output: investigate registration,
  freshness budget, pairing, TF, or scene application separately.

## Optional T03-D2 — QoS A/B only if D1 indicates downstream pressure

First inspect actual subscribers:
```bash
ros2 topic info -v /camera/color/image_raw
ros2 topic info -v /camera/depth/image_raw
```
If all required raw-image subscribers accept BEST_EFFORT, repeat D1
with camera_image_qos:=sensor_data, a new TRACE and label T03_D2_v045.
Otherwise leave default and send subscriber information. Keep all other
conditions identical. Do not change resolution, calibration, fps,
capture freshness or backend between D1 and D2.

## Proposed stationary T03 acceptance
Target >=12 Hz, obstacle >=25 Hz; P95 age <=250/100 ms; max receive
gap <=500 ms including window boundaries; stable/graspable and YOLO
depth available >=99%; world TF present, robot self-mask TF complete,
Scene Sync ok 100% and status >=4 Hz, CPU mean <=65%, 300 s no benchmark
errors. Actual report contains individual checks (T03 only). These
criteria do not guarantee physical accuracy or safe motion. After a
successful integrated/fault test, retain the existing physical accuracy
regression (<5 mm) before any motion demo. Use explicit --vision-gate on
for pick_place when vision-based obstacle avoidance is required; auto
can disable the gate when scene sync is absent at startup.

## Local validation
Offline unittest v0.4.x and benchmark regression; real ROS2, camera,
driver CSV capture, QoS interoperability, GPU, CPU overhead and physical
integration must be measured on target WSL2. No proven root-cause fix
is claimed until D1/D2 results.
