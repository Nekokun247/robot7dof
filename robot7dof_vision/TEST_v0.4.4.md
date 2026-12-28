# Vision v0.4.4 — TensorRT and optional shared depth ingress

Base: gpt/main a409d325 (v0.4.3). No bridge, firmware, motion planning,
calibration, filter threshold, camera resolution or depth geometry changes.
v0.4.3 T01 reference (one 60 s run): target 11.45 Hz, P95 291.64 ms,
max gap 289.81 ms; obstacles 30 Hz, P95 69.35 ms; CPU 60.80%,
square yaw std 0.324 degrees. Optimize throughput, CPU and freshness
before accuracy (previous physical maximum error ~2.5 mm, limit <5 mm).

## Changes

- Local TensorRT FP16 static batch-1 segmentation export (736x1280
  input for 720x1280 RGB, same 1280 max dimension). No export/download
  from ROS launch. GPU-specific artifact, no checkpoint overwrite.
- Explicit backend pt/trt/auto, startup warmup, metadata and checksums,
  runtime fingerprint and camera shape/threshold contract. Auto chooses
  managed engine only after passing validation, else PT/ONNX. Explicit
  TRT refuses invalid artifacts. Stale runtime or warmup fails visibly;
  use pt to roll back. Explicit legacy engine not certified, debug only.
- Offline parity validation vs same checkpoint in PyTorch FP16:
  at least 20 representative RGB images, at least 10 with detections;
  exact class mapping/count, one-to-one class/mask match, min mask IoU
  0.90, max mask centroid difference 2 px, max confidence delta 0.10.
  All frames must pass. Not ground truth, not a physical 3D accuracy test.
- Optional depth_shared_ingress:=true: one DDS raw-depth subscriber,
  independent bounded lane slots/executors and same HD/Fast output node
  names/topics/calibration/deadlines. Registration still independent,
  fast decimation unchanged. Default false; the shared process is a
  common failure domain and requires live A/B verification.
- Offline validation: 54 unittest cases (14 new and 40 regression),
  compileall. ROS, OpenCV tests and GPU/physical performance pending.

## Build directly in primary workspace, fresh terminals (no overlay)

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

Expected version 0.4.4.

## Stage A — Export and qualify engine locally, camera/robot stopped

```bash
ros2 run robot7dof_vision vision_engine export
ros2 run robot7dof_vision vision_engine validate --images /path/to/representative_rgb_images
```

Use original 1280x720 camera RGB images, held-out if available, with
diverse objects, rotations and lighting, plus negative backgrounds.
Replace the path with the actual directory. Default source is
~/.ros/robot7dof_vision/yolo/best.pt, output
best_fp16_736x1280.engine and .engine.json alongside it. Default
workspace=1 GiB is a TensorRT builder limit, not a total VRAM guarantee.
If export/validation fails, retain PT and report the exact error; do not
install arbitrary CUDA/TensorRT packages or relax thresholds to force PASS.
No overwrite on export; if re-export needed, move both old artifact and
manifest aside while stopped. Validation prints report and saves it in
the manifest. Keep it for review. Engine binary stays on target machine.

## Stage B — T01 camera-only, TRT alone

Keep same lighting, objects, resolution, WSL workload, RViz/Unity closed.
No robot motion. Terminal 1:

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch robot7dof_vision camera.launch.py yolo:=true obstacles:=true hd_threads:=4 yolo_overlap:=true yolo_backend:=trt depth_shared_ingress:=false
```

Terminal 2 once ready:

```bash
source ~/ros2_ws/install/setup.bash
cd ~/vision_bench
ros2 run robot7dof_vision vision_benchmark --seconds 60 --warmup 5 \
  --label T01_static_v044_trt --gpu --processes --expect-yolo --expect-obstacles --camera-only
```

Expect metadata selected_backend=tensorrt, engine_validated=true,
engine_input_hw=[736,1280]. FP16 export is requested, not a guarantee
that every TensorRT layer is FP16. Compare actual performance and drop
counts, not only timings of successfully published frames.

## Stage C — Optional T01 shared ingress, after B is stable

Restart terminal 1 launch with only depth_shared_ingress:=true; repeat
same benchmark, label T01_static_v044_trt_shared. If TRT blocked, separate
PT baseline and PT shared comparison are possible (yolo_backend:=pt).
Do not change both backend and ingress for a single A/B comparison.

Goals (not measured yet): target >=15 Hz, P95 <=200 ms, CPU <=50%;
no errors/duplicate timestamps, max gap <=300 ms, no >500 ms gaps,
obstacles >=28 Hz and P95 <=80 ms, square yaw std <=1 degree. Require
no regression in obstacle cadence, latency, freshness and loss. Keep
separate ingress if shared loses stability or provides negligible gain.

Rollback: yolo_backend:=pt depth_shared_ingress:=false keeps v0.4.3's
separate-lane topology and PyTorch; no model artifact deletion needed.
After camera-only PASS, full stationary stack with TF/scene sync, stale
data/camera disconnect check, then controlled pick/place regression with
independent stop available. Repeat physical error measurement (<5 mm).
Camera-only benchmarks do not prove collision safety or control timing.
