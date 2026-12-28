# Vision v0.4.1 — cadence, freshness and CPU

Basis: gpt/main 485d2ec4 (v0.4.0a), synchronized with claude/main c6cfb6ff.
T01 (camera only, 60 s): Fast 30.07 Hz; obstacle 23.12 Hz with 417/1803
rate_skip; obstacle JSON P95 age 68.22 ms and nominal jitter 36.19 ms;
YOLO 11.17 Hz, target JSON age P95 266.27 ms; Color Refinement mean
31.89 ms; Linux CPU mean 58.23%. Camera TF world valid, robot TF and
Planning Scene sync not tested.

## Changes

- Obstacle Detector: capture-time phase scheduler, not callback-arrival
  spacing. Nominal rate remains 30 Hz on the fast lane; handles small
  capture jitter, no catch-up on long gaps. Duplicate stamps and small
  backward stamps are counted and skipped. Unstamped frames still use
  monotonic arrival time with existing tracker behavior.
- YOLO: latest-only depth DDS subscription, newest matching RGB-D frames;
  wait until rate deadline **before** selecting a pair. Drop queued depth
  older than 250 ms from reception (not sensor wall-clock age). Do not use
  an already published color timestamp again. Keep existing nearest-stamp
  tolerance and grace. New counters pair_duplicate_*, pair_backward_*,
  pair_superseded_depth, pair_stale_depth, pair_reused_color_skip,
  pair_no_match, pair_clock_reset. pair_wait_ms measures depth receipt to
  selection (color receipt for color-only frames). This is not end-to-end
  age; use target JSON receive_age_ms for that.
- If no matched depth/measurer, publish color outlines only (no held
  graspable 3D targets). Reset smoothing on timestamp rewind or gap >0.5 s;
  after depth recovery, reconfirm stability via the existing smoother.
- Color refinement: cache coarse candidate geometry and batch the up-to-three
  independent peak searches; same candidate grid, scores, thresholds,
  per-peak convergence and 30 iterations. No change to nominal box size,
  calibration, depth threshold, or transform. OpenCV threads limited to 1
  in YOLO by default; cv_threads=0 leaves OpenCV automatic threads.
- Depth filtering: round/convert per band into a uint16 destination instead
  of joining and rounding an entire extra float image. Keep spatial/temporal
  filters, padding, calibration, and default bands (HD 4, Fast 2).
  Optional launch arguments hd_threads and fast_threads permit CPU A/B tests.
- Color Enhance: keep existing normalization/denoise parameters; profile
  convert_ms, normalize_ms, denoise_ms and publish_ms separately. YOLO now
  reports postprocess_ms (included in measure_ms). Do not sum overlapping
  timings. No new image subscribers.
- Benchmark: --camera-only makes the Planning Scene status optional for
  a camera-only test; without it --expect-obstacles retains the original
  full-system check. Record installed package version.
- No changes to camera calibration, geometry, ROS topic names/JSON formats,
  firmware, robot planning, hardware, YOLO model or inference image size.

## Build (main ROS workspace, no overlay)

Open fresh terminals; do NOT source vision040_overlay.

```bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_vision --symlink-install
source install/setup.bash
ros2 pkg prefix robot7dof_vision
ros2 pkg xml robot7dof_vision | grep '<version>'
```

Expected 0.4.1, prefix under ~/ros2_ws/install.

## Regression tests

```bash
cd ~/ros2_ws/src/robot7dof/robot7dof_vision
python3 -m unittest discover -s test -p test_v041.py
python3 -m unittest discover -s test -p test_benchmark_v040.py
python3 -m pytest -q test/test_yolo_pair.py test/test_color_pose.py test/test_preprocess.py
```

Local development performed 10 new and 9 baseline stdlib/NumPy tests
and compileall: PASS. Synthetic 1800-frame jitter input: old limiter
1319 accepted, new 1800 accepted (not an actual camera result).
Synthetic numerical search: batched and scalar candidates produce exactly
the same results on the tested objective functions; batched calls fewer.
OpenCV-dependent image regressions and ROS integration cannot be executed
in the development environment (no OpenCV/ROS/camera). Run the added tests
on WSL before motion trials; if they fail, report error and do not proceed
to robot motion.

## T01 v0.4.1 (same physical setup as baseline, robot stationary,
Unity/RViz/view closed; keep same camera/model/lighting/objects)

Terminal 1:
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true
```

Terminal 2:
```bash
source ~/ros2_ws/install/setup.bash
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T01_static_v041 --gpu --processes --expect-yolo --expect-obstacles --camera-only
```

Wait until camera background tracking and YOLO warmup are ready before
benchmark. Keep --images OFF. Return summary.json; keep events.jsonl
for investigating age outliers / pair counters. Baseline comparison:
obstacle >=25 Hz, goal 28–30; obstacle age P95 <=80 ms; jitter goal <=10 ms
(upstream Fast baseline P95 jitter 11.53 ms, so inspect source vs callback);
YOLO >=15 Hz, target age P95 <=150 ms; RGB-depth P95 <=40 ms; 0 duplicate
target/obstacle stamps, 0 errors, no missing expected camera streams.
CPU goal <=50% Linux average (stretch <=45%); don't compare Linux CPU
directly to Windows Task Manager. Check that target stability and the
measured grasp error (previous maximum 2.5 mm, thesis limit <5 mm)
remain acceptable during hardware regression.

If CPU remains high after baseline, separate A/B trial with hd_threads:=3
and otherwise exactly same launch. Compare HD output rate/age and grasp
repeatability before changing defaults. Do not reduce resolution or disable
depth filters without validation.

T01 does not validate robot masks, integration, or safety. After camera-only
regression, run full-system benchmark without --camera-only with robot TF
and scene sync active, check scene freshness/completeness before motion.
