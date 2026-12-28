# Vision v0.4.4b — TensorRT backend consistency fix

Base gpt/main 6b01e4a (v0.4.4a). The original GPU validation found
PT end2end=false and TRT end2end=true, 8/60 repeatable failures
(3 missing objects, 1 duplicate, 4 confidence-only). This is a
mismatched inference head, not a controlled backend comparison.
YOLO26 nms=False explicitly selects one-to-one, while nms=None uses
raw one-to-many predictions and external NMS. See
https://docs.ultralytics.com/guides/end2end-detection/ .

## Implementation
- Export nms=None, static batch 1, same 736x1280 input and requested
  FP16. New artifact best_fp16_736x1280_raw_nms.engine, schema 2.
  Old .engine, .engine.json and best.pt are not overwritten.
- Qualify PT and TRT with explicit nms=None, max_det=1000,
  agnostic_nms=False, matching the observed current PT behavior.
  conf=.50, iou=.50, rect=False, retina_masks=False unchanged.
- After warmup verify actual backend end2end=false and NMS settings
  on both backends. Verify actual deserialized TensorRT I/O:
  static input [1,3,H,W], raw detection shape [1,4+nc+nm,N],
  segmentation prototypes [1,nm,h,w], floating-point dtype.
  Reject mismatched head, unknown state, end-to-end row layout,
  embedded NMS and legacy schema before activation. If validation
  preflight fails, manifest remains failed with reason.
- Runtime rechecks validated engine policy, I/O shapes/dtypes, class
  count and warmed backend settings; explicit engine cannot bypass
  gate. PT fallback's prediction behavior unchanged. No change to
  depth, calibration, smoothing, scene, firmware or motion planning.
- Report actual I/O types and best-effort engine inspector layer
  tensor formats, not a guarantee of per-layer compute precision.
  FP32 I/O does not imply FP32 internal arithmetic. If inspector
  metadata unavailable, report that transparently.
- Strict v0.4.4a mask/score/count thresholds unchanged. Keep existing
  failure diagnostics. Record frame-wise synchronized predict wall
  time, prediction order, optional Ultralytics stage timings and
  five slowest frames per backend for latency-spike investigation.
- 77 offline unittest cases passed (11 added including head mismatch
  integration, 66 previous with updated manifest fixtures). Syntax
  compileall passed. Actual export, TensorRT I/O inspection, GPU,
  ROS and camera bench must be verified on target.
- ROS version remains numeric 0.4.4; CLI --version identifies patch.

## Stage A — Build directly in gpt/main, no overlay
Stop camera/robot processes; use fresh terminal.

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

Expected 0.4.4b. Keep the installed TensorRT, ONNX, PyTorch, CUDA
and Ultralytics versions. No training or dependency upgrades.

## Stage B — Local export and validate
```bash
ros2 run robot7dof_vision vision_engine export
ros2 run robot7dof_vision vision_engine validate \
  --images /path/to/same/rgb_images \
  --limit 60 --conf 0.5 --iou 0.5 --probe-margin 0.10 \
  --diagnostic-dir "$HOME/vision_bench/v044b_parity"
```

Use exactly the original validation directory and sample selection.
Export defaults to new raw-NMS artifact, no overwrite on rerun.
Expected: both end2end=false; head_consistent=true;
validation.passed=true only if all 60 frames satisfy original
criteria. If any preflight or parity fails, preserve manifest and
terminal output and use PT; never lower the threshold just to PASS.

Send ~/.ros/robot7dof_vision/yolo/best_fp16_736x1280_raw_nms.engine.json.
The old artifact and report are preserved under their old names.

## Stage C — only after strict validation passes
Same T01-A as v0.4.4, yolo_backend:=trt and
depth_shared_ingress:=false, use new artifact automatically.
Label T01_static_v044b_trt. Review target/obstacle freshness,
CPU, gaps, latency spikes, and full stationary/physical regression
before motion. If needed rollback yolo_backend:=pt with separate
depth ingress. Do not infer physical accuracy from segmentation
parity or predict timings from previous mismatched-head run.
