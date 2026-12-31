# Vision v0.4.4a — TensorRT parity diagnostics

Base: gpt/main 1586849 (v0.4.4). ROS package version remains numeric
0.4.4 (same convention as v0.4.0a); verify the patch via
`ros2 run robot7dof_vision vision_engine --version` -> 0.4.4a.
No changes to live camera, detection threshold, depth, calibration,
planning, firmware, source checkpoint, or existing engine binary.

## Evidence
Original validation: 52/60 frames passed, 53 positive PT images,
81 matched instances. All 8 failed frames from s07; min IoU .92085,
max centroid delta 1.1688 px, max confidence delta .06837 on fully
matched strict frames only. PT mean/P95 15.33/20.48 ms; TRT
8.79/8.50 ms. Missing cause information prevents activation.

## Changes
- Original strict one-to-one matching, confidence .50, IoU .50
  (inference setting), mask IoU >= .90, centroid <= 2 px,
  score delta <= .10, and all-frame activation gate unchanged.
- Failed frames now list PT/TRT counts, class histograms, confidences,
  mask centroids/bounds/areas, maximal strict one-to-one match,
  unmatched detections, and best-overlap counterpart hints with
  violations. A hint is not proof of identity, and class histogram
  mismatch alone does not prove class confusion.
- After the normal timed pass, rerun failed frames at deployment
  confidence and at lower confidence (default .40; --probe-margin .10).
  The lower-threshold result and candidate threshold crossings are
  diagnostic only. A crossing requires same class and strict mask,
  centroid and confidence compatibility with a below-threshold
  prediction on the opposite backend. Not a proof of the root cause;
  threshold-dependent postprocessing can change predictions.
  Probe PASS or error cannot promote an original failed frame.
- Optional side-by-side mask overlays: green strict matched, red
  unmatched, with detection index, class and confidence. Images are
  generated on a deployment-threshold recheck after timing, not
  from the original failed prediction. Manifest states this explicitly.
  Each run gets a unique folder in --diagnostic-dir.
- Manifest includes count-pair histogram, reason counts, probe
  counts, original failure details, backend flags, latency p50/p95/
  p99/max, and explicit metric scope. Printed terminal report is
  abbreviated; full details are in the same engine.json.
- 66 ROS-free unittest cases passed (12 new, 54 regression).
  Physical GPU/ROS and OpenCV image rendering not tested here.

## Rebuild and rerun — no overlay, no re-export or dependency changes
Stop camera/robot nodes before validation. Use same image directory,
same image subset (limit 60), same model and engine as v0.4.4.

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

Keep a copy of the previous manifest if you want to compare reports.
Replace the image path below with the one used for original validation.

```bash
ros2 run robot7dof_vision vision_engine validate \
  --images /path/to/same/rgb_images \
  --limit 60 --conf 0.5 --iou 0.5 \
  --probe-margin 0.10 \
  --diagnostic-dir "$HOME/vision_bench/v044a_parity"
```

Send ~/.ros/robot7dof_vision/yolo/best_fp16_736x1280.engine.json.
If useful, keep diagnostic PNGs and send individual relevant images.
Exit 2 and passed=false are expected if any strict frame fails.
If recheck differs, note non-reproducibility. Do not use lower threshold
as a deployment validation or as evidence of ground-truth accuracy.
Use yolo_backend:=pt until strict validation passes and full camera-only
benchmark and physical regression are complete.
