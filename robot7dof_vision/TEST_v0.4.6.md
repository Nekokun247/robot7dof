# Vision v0.4.6 — T12 on ROS 2 Jazzy / WSL2

T11 showed raw depth at ~30 Hz with and without Bridge under low load.
T10B showed late input during full processing. Root cause under load remains
unconfirmed. This is an opt-in experiment, not a motion qualification.

## Behavior

* depth_isolated:=true takes precedence over depth_shared_ingress. One
  BEST_EFFORT KEEP_LAST(1) raw depth subscription, immutable reference fanout,
  separate single-threaded executors for receipt, Fast and HD, one pending
  image per lane. Each lane keeps its own registration, filter and age checks.
  The executors still share a process, GIL and CPU. No core pinning or RT policy.
* Default isolated HD3/Fast2. Limit native BLAS/OMP pools in processing nodes.
  Fast remains uncapped. Five consecutive pressure samples (input >=70 ms,
  rejected/non-advancing frame, or late filter output >85 ms) reduce the HD
  ceiling from configured rate to 12 then 8 Hz. A >500 ms input gap also
  lowers the ceiling on return. Restore one level per 60 advancing frames
  under 50 ms without overrun. These tuning values require T12 validation.
* Advisory /vision/depth_pressure (UInt8, 4 Hz) levels 0/1/2 cap color
  enhancement at configured/24/15 Hz, respecting lower user limits.
  Silence >500 ms selects 2. An expired advisory clears after one second.
  YOLO RGB-only fallback is limited to 5 Hz. Paired frames bypass this limit.
  Lower rates during overload can still fail integration acceptance.
* Age thresholds and stamps unchanged. No retransmission of old frames, no
  camera reset, no MCU commands, no changes to calibration or TRT engine.
  Automatic load recovery depends on renewed fresh input. If input remains
  stale, do not start motion. Keep motor motion disabled for these tests.

## Build once with previous launches stopped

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
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true \
  yolo_backend:=trt hd_threads:=3 fast_threads:=2 depth_isolated:=true \
  capture_guard:=true yolo_overlap:=true camera_image_qos:=default
```

## T12-A then T12-B

Same stationary target, camera, lighting and 2.5 m cable. No image viewer
or --images probe. Second terminal:

```bash
source ~/ros2_ws/install/setup.bash
ros2 topic info -v /camera/depth/image_raw
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T12A_isolated --camera-only --gpu --processes --expect-yolo --expect-obstacles
```

Expect only /depth_pipeline as raw depth subscriber. Check node_metadata
mode isolated and ingress_health for /depth_pipeline (callback age, Fast
100 ms threshold) vs both lane drains (HD 150 ms and Fast 100 ms).
Inspect raw_slot_overwrite, budget_reduce/restore, effective_hd_hz,
effective_color_hz and rgb_fallback_skip. Healthy: no sustained stale input,
Target >=12 Hz, obstacles >=25 Hz, P95 age <=250/100 ms respectively,
both max gaps <=500 ms, stable/graspable/depth >=99%, CPU mean <=65%.
No robot TF or scene requirement in A. If A fails, collect results first.

With the same camera running, start the T10B robot.launch.py services
without Unity, wait for TF and Scene Sync, then run:

```bash
ros2 run robot7dof_vision vision_benchmark --seconds 300 --warmup 5 \
  --label T12B_isolated_bridge --gpu --processes --expect-yolo --expect-obstacles
```

Require integration_checks.passed, including robot TF and scene OK 100%.
Return summary.json and events.jsonl for each. If B passes, repeat B with
Unity before considering any physical regression. If callback age is already
high, collect a driver trace per TEST_v0.4.5.md. If only drains are late,
inspect processing and scheduling. Compare against the same launch with
depth_isolated:=false depth_shared_ingress:=false hd_threads:=3 for the
v0.4.5 processing path. Stop the previous launch before switching.
