# Vision v0.4.3 — bounded live pipeline and depth hot path

Base: gpt/main db4a710 (v0.4.2). Same camera, calibration, model and
resolution as before. Do not change firmware, robot motion planner,
filter thresholds, decimation, nominal object geometry, or depth
registration projection/scatter.

## Evidence and decisions

60 s camera-only T01 v0.4.2, overlap=true/false respectively:
YOLO 11.18/7.58 Hz, target receive P95 306.70/306.94 ms, max output
gap 0.370/6.582 s; obstacle 29.98/27.47 Hz, P95 69.38/176.74 ms,
max gap 0.069/0.605 s; CPU 60.18/63.45%. Depth HD total mean
42.21/80.31 ms and Fast 18.20/28.65 ms. Overlap remains true.
These single runs do not establish causation or rule out WSL load changes.

## Implementation

- Depth registration: cache band slices and reuse one uint16 scratch
  for cross-band nearest-nonzero reduction; owned output independent
  of scratch. Exact v0.4.2 wrap/sentinel semantics. No change to
  projection, within-band scatter, offset, bias or either lane's grid.
- Hole fill: test neighbor-count eligibility before range checks;
  defer box sum until a fillable pixel exists. Identical thresholds,
  border modes and rounding; leave all spatial/temporal filters enabled.
- Color fit: reuse rotation within each score, in-place coarse mask
  distance operations. Same search candidate grid/score and thresholds.
- Image publishers retain only latest image (QoS BEST_EFFORT,
  KEEP_LAST depth=1, previously depth=5); CameraInfo/status unchanged.
- Live launch deadlines, from ORIGINAL capture timestamp (seconds):
  HD input 0.15 / output 0.22; Fast input 0.10 / output 0.15;
  color input 0.12 / output 0.16. HD/Fast reserve 25/12 ms at filter
  admission. Recheck after processing/packing, skip expired data,
  reset temporal state on rejected filter output. Catch malformed
  input/filter failures rather than killing the worker. New counters
  stale_input_skip, stale_register_skip, stale_filter_queue_skip,
  filter_budget_skip, stale_filter_output_skip and stale_output_skip
  as applicable; no empty obstacle/target message for an expired image.
  Older captures may be dropped sooner; under overload this deliberately
  trades throughput for fresher results. Not a real-time guarantee.
- RGB-D pairing: prefer skew <=20 ms, grace 35 ms when a better color
  may arrive; retain the original hard max_dt_s=120 ms for compatibility.
  Search all ready depth candidates and never discard an older good pair
  merely because a newer depth has no valid match. No reused color or
  depth. Reject stale ingress; reserve inference time by rejecting pairs
  older than 250 ms at start; target publish cutoff remains 350 ms and
  obstacle cutoff 200 ms. pair_relaxed_skew and inference_budget_skip
  identify tradeoffs. Previously published poses unchanged.
- Benchmark counts completed frame gaps over 250/500/1000 ms independent
  of receive age; node_metadata reports limits and image queue depth.
  Report capture age at inference and measurement start.
  Backend metadata distinguishes .pt model file from backend-reported
  flags rather than inferring engine internals.
- Keep HD4/Fast2, HD 15 Hz, full color camera rate and YOLO overlap.
  Optional color_rate:=24 for controlled CPU A/B; not the default.
  Full shared registration is deliberately deferred: fast decimates
  before projecting and uses independently calibrated/filtered geometry.
  TensorRT export/validation deferred; existing yolo_model path remains
  available. No model conversion performed remotely.

## Build in the primary workspace (fresh terminals, no overlay)

```bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_bridge robot7dof_vision --symlink-install
source install/setup.bash
ros2 pkg xml robot7dof_vision | grep '<version>'
```

Expected 0.4.3. ROS-free local tests (40 passing) and compileall.
OpenCV-dependent tests and ROS/actual camera/GPU execution are pending
on WSL. Run before motion:

```bash
cd ~/ros2_ws/src/robot7dof/robot7dof_vision
python3 -m unittest discover -s test -p test_v043.py
python3 -m unittest discover -s test -p test_v042.py
python3 -m unittest discover -s test -p test_v041.py
python3 -m unittest discover -s test -p test_benchmark_v040.py
python3 -m pytest -q test/test_yolo_pair.py test/test_color_pose.py test/test_preprocess.py ../robot7dof_bridge/test/test_pick_safety.py ../robot7dof_bridge/test/test_vision_scene_sync.py
```

## T01 static, identical lighting and objects, no robot motion, RViz/Unity closed

Terminal 1:
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true hd_threads:=4 yolo_overlap:=true
```

Terminal 2 after camera/model ready:
```bash
source ~/ros2_ws/install/setup.bash
cd ~/vision_bench
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T01_static_v043 --gpu --processes --expect-yolo --expect-obstacles --camera-only
```

Return summary.json and keep events.jsonl, especially if any output
gap >500 ms. Baseline comparison: no errors/duplicates, obstacle >=28 Hz
and P95 <=80 ms; target rate >=11.18 Hz, P95 improve vs 306.70 ms, max
gap <=300 ms goal; no 500 ms gaps, square yaw std <=1 degree. Goals:
YOLO >=15 Hz, P95 <=200 ms, CPU <=50%; evaluate observed drop counts and
freshness, not only successful frame timings. Compare CPU with same
WSL workload, not host Task Manager. If lower output rate or excessive
drops, repeat with only capture_guard:=false (preprocessing deadlines
disabled) or only yolo_fresh_pairing:=false (legacy matcher and
inference-start gate off, publisher freshness still active); change
one variable per run. These are diagnostics, not complete version
rollback. For offline/calibration replay, standalone preprocess nodes
default to disabled guards; launch capture_guard:=false when necessary.
No automatic lowering of resolution or threshold.

After PASS, test full system stationary with TF and scene sync,
disconnect/reconnect camera, check retained obstacles and VisionGate,
then controlled pick/place regression with independent stop available.
Maximum measured grasp error must remain <5 mm; stable output std is not
absolute accuracy. Camera-only benchmark does not prove safety.
