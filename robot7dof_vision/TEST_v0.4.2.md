# Vision v0.4.2 — latency, freshness, stability

Base: gpt/main 3d111544 (v0.4.1). T01 v0.4.1 HD4: obstacle 30 Hz,
P95 age 68.06 ms; YOLO 11.43 Hz, P95 age 256.49 ms; Linux CPU 58.8%.
HD3: obstacle 29.72 Hz, age 127.17 ms; YOLO 10.13 Hz, age 307.74 ms;
CPU 58.95%; three target ages >500 ms, max 579.63 ms. Square yaw
alternated near -61 and +29 degrees. Keep HD4 / Fast2.

## Changes

- One model worker plus one CPU measurement worker; bounded single pending
  job, newest replaces old. Each job retains original RGB/depth pair.
  No concurrent access to model results; no relabeling delayed output.
  yolo_overlap:=false restores serial processing for A/B (startup).
- Target freshness 350 ms from oldest contributing capture; obstacle
  freshness 200 ms from depth capture at publisher. Skip expired results,
  never publish empty data simply because a frame expired.
  Scene input gate 250 ms; existing scene freshness 500 ms checks actual
  capture age and most recently applied snapshot, not only arrival time.
  Retain existing obstacles on stale stream; gate prevents subsequent
  pick_place steps when scene/status is stale. This is not a continuous
  emergency stop or a certified safety function. Use both updated packages.
- Confirmed nominal square color-fitted objects use 90-degree symmetry;
  retain nearest equivalent orientation within a track. Held absent
  targets are not graspable and must reconfirm stability on recovery.
  Rectangular targets retain their original symmetry; no guarantee of
  identical absolute branch across separate locks or restarts.
- HD capture-phase scheduling; reset temporal history across capture gaps
  and clock steps. Reuse depth LUT across bands and private temporal
  output, batch rotations and combine color remap channels. No reduction
  of resolution, filter settings, calibration or model size.
- Benchmark records backend/model format/device/FP16 and model timing,
  measurement_cpu_ms, measurement_queue_ms, oldest_capture_age_ms, plus
  stale_*_skip and measurement_slot_overwrite. infer_ms includes backend
  pipeline; measure_ms retains old definition including mask postprocess.
  Overlapped timings must not be added to infer throughput.

## Build — fresh terminals, no overlay

```bash
cd ~/ros2_ws/src/robot7dof
git switch gpt/main
git pull --ff-only origin gpt/main
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select robot7dof_bridge robot7dof_vision --symlink-install
source install/setup.bash
ros2 pkg prefix robot7dof_vision
ros2 pkg xml robot7dof_vision | grep '<version>'
```

Expected 0.4.2. Regression:
```bash
cd ~/ros2_ws/src/robot7dof/robot7dof_vision
python3 -m unittest discover -s test -p test_v042.py
python3 -m unittest discover -s test -p test_v041.py
python3 -m unittest discover -s test -p test_benchmark_v040.py
python3 -m pytest -q test/test_yolo_pair.py test/test_color_pose.py test/test_preprocess.py ../robot7dof_bridge/test/test_pick_safety.py ../robot7dof_bridge/test/test_vision_scene_sync.py
```
Local: 8 new + 10 v0.4.1 + 9 benchmark tests passed; compileall passed.
ROS/OpenCV/actual GPU and hardware verification pending on WSL. Do not
proceed to motion if tests fail.

## T01 — stationary, identical physical setup; Unity/RViz closed

Terminal 1:
```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true hd_threads:=4
```
Terminal 2 (after camera and model are ready):
```bash
source ~/ros2_ws/install/setup.bash
cd ~/vision_bench
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T01_static_v042 --gpu --processes --expect-yolo --expect-obstacles --camera-only
```
Return summary.json; retain events.jsonl. Proposed acceptance: obstacle
>=28 Hz, P95 <=80 ms; YOLO not below HD4 baseline (11.43 Hz), goal >=15 Hz;
target P95 improve vs 256.49 ms, goal <=200 ms; no duplicate stamps/errors,
no target age >500 ms, no persistent yaw branch toggling of confirmed
squares. CPU not worse than 58.8% under identical workload (goal <=50%).
Freshness cutoffs may reduce output rate under overload; compare drop
counts and age, not just FPS. CPU goal is not guaranteed: parallelism
can increase instantaneous CPU demand. If regression, repeat with
yolo_overlap:=false, unchanged other parameters.

After camera-only PASS, test full ROS stack stationary with camera TF,
robot TF and scene sync active, without --camera-only. Verify disconnect/
reconnect behavior (no new motion commands, old objects retained, gate
blocks stale status; new input and applied scene recover). Then controlled
grasp regression, max error <5 mm, with independent stop available.
No changes to STM32, UART/CAN or motion algorithm.
