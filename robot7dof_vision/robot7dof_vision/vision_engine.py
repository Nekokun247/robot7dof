"""Export and validate the user's local YOLO-seg checkpoint on the target GPU.

No network fetch, no automatic engine generation during ROS operation.
Run with the camera/robot launch stopped to free VRAM.
"""
import argparse
from collections import Counter
import gc
import json
import math
import os
from pathlib import Path
import shutil
import tempfile
import time

import numpy as np

from .engine_contract import (
    DEFAULT_ENGINE, SCHEMA, check_runtime, load_manifest, manifest_path,
    precision_kwargs, sha256, shape_hw, validate_header,
)
from .engine_parity import compare_frame
from .engine_diagnostics import diagnose_frame, threshold_probe
from .engine_backend import (POLICY, prediction_policy, backend_details, require_external_nms,
                             engine_io, precision_inspection, result_stage_ms)
from .yolo_env import import_yolo

PATCH_VERSION = "0.4.20"
DIRECTORY = Path.home() / ".ros/robot7dof_vision/yolo"


def runtime_fingerprint(device):
    import torch
    import tensorrt
    import ultralytics
    index = int(str(device).removeprefix("cuda:"))
    if index < 0 or not torch.cuda.is_available() or index >= torch.cuda.device_count():
        raise RuntimeError("CUDA GPU unavailable; use a valid device index")
    p = torch.cuda.get_device_properties(index)
    return dict(gpu=p.name, capability=[p.major, p.minor],
                tensorrt=tensorrt.__version__, ultralytics=ultralytics.__version__,
                torch=str(torch.__version__), cuda=str(torch.version.cuda))


def _runtime(device):
    # Prevent Ultralytics requirements auto-install where supported. User
    # installs compatible local dependencies explicitly, not from ROS launch.
    os.environ["YOLO_AUTOINSTALL"] = "false"
    YOLO = import_yolo()
    import torch
    from ultralytics.utils import DEFAULT_CFG_DICT
    return YOLO, torch, precision_kwargs(DEFAULT_CFG_DICT), runtime_fingerprint(device)


def _json_atomic(path, data):
    path = Path(path)
    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent,
                                     prefix=".vision-engine-", delete=False) as f:
        temp = Path(f.name)
        try:
            json.dump(data, f, ensure_ascii=False, indent=2, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        except BaseException:
            temp.unlink(missing_ok=True)
            raise
    try:
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def export(a):
    src, out = Path(a.model).expanduser().resolve(), Path(a.engine).expanduser().resolve()
    if not src.is_file() or src.suffix.lower() != ".pt" or out.suffix.lower() != ".engine":
        raise ValueError("require existing local .pt and output .engine")
    if out.exists() or manifest_path(out).exists():
        raise FileExistsError("output already exists; choose a new --engine path")
    hw = shape_hw(a.imgsz)
    if not math.isfinite(a.workspace) or a.workspace <= 0:
        raise ValueError("workspace must be positive GiB")
    YOLO, torch, fp, runtime = _runtime(a.device)
    out.parent.mkdir(parents=True, exist_ok=True)
    # Export a private local copy; do not overwrite best.pt, best.onnx, or
    # best.engine. Publish artifact only after complete export/header check.
    source_hash = sha256(src)
    with tempfile.TemporaryDirectory(prefix=".vision-export-", dir=out.parent) as folder:
        copy = Path(folder) / "checkpoint.pt"
        shutil.copy2(src, copy)
        if sha256(copy) != source_hash:
            raise RuntimeError("checkpoint changed during copy")
        model = YOLO(str(copy), task="segment")
        if model.task != "segment":
            raise ValueError("checkpoint is not a segmentation model")
        result = model.export(format="engine", imgsz=list(hw), batch=1, dynamic=False,
                              nms=None, device=int(a.device), workspace=a.workspace, **fp)
        artifact = Path(result)
        if not artifact.is_file() or artifact.suffix.lower() != ".engine":
            raise RuntimeError("export did not produce an engine file")
        validate_header(artifact, hw)
        data = dict(schema=SCHEMA, task="segment", precision="fp16", imgsz=list(hw),
                    inference_policy=POLICY,
                    source_path=str(src), source_sha256=source_hash,
                    engine_sha256=sha256(artifact), runtime=runtime,
                    validation={"passed": False, "reason": "not yet validated"})
        if sha256(src) != source_hash:
            raise RuntimeError("checkpoint changed during export")
        # Atomic no-clobber install. A missing manifest never activates engine.
        os.link(artifact, out)
        try:
            # Manifest creation is also no-clobber; atomically publish complete JSON.
            sidecar = Path(folder) / "manifest.json"
            _json_atomic(sidecar, data)
            os.link(sidecar, manifest_path(out))
        except BaseException:
            out.unlink(missing_ok=True)
            raise
        del model
        gc.collect()
        torch.cuda.empty_cache()
    print(f"Export complete: {out}\nManifest: {manifest_path(out)}\nRun validate before activation.")


def _images(folder, limit):
    folder = Path(folder).expanduser()
    if not folder.is_dir():
        raise FileNotFoundError(folder)
    files = sorted(p for p in folder.rglob("*") if p.is_file() and p.suffix.lower() in (".png", ".jpg", ".jpeg", ".bmp"))
    if len(files) < 20 or limit < 20:
        raise ValueError("need at least 20 representative validation images")
    if len(files) > limit:
        files = [files[i] for i in np.linspace(0, len(files)-1, limit).astype(int)]
    return files


def _instances(result, hw):
    import cv2
    if tuple(result.orig_shape) != tuple(hw):
        raise ValueError("prediction original image size mismatch")
    boxes = result.boxes
    if boxes is None or len(boxes) == 0:
        return []
    if result.masks is None:
        raise ValueError("segmentation masks missing")
    cls = boxes.cls.cpu().numpy()
    conf = boxes.conf.cpu().numpy()
    polys = result.masks.xy
    if len(cls) != len(conf) or len(cls) != len(polys):
        raise ValueError("box/mask counts differ")
    out = []
    for c, score, poly in zip(cls, conf, polys):
        if len(poly) < 3 or not np.isfinite(poly).all() or not np.isfinite(score):
            raise ValueError("invalid segmentation mask")
        m = np.zeros(hw, np.uint8)
        cv2.fillPoly(m, [np.rint(poly).astype(np.int32)], 1)
        if not m.any():
            raise ValueError("empty segmentation mask")
        out.append(dict(cls=int(c), conf=float(score), mask=m))
    return out


def _failure_image(img, ref, cand, detail, out):
    """Save original-threshold masks and confidence; never used for acceptance."""
    import cv2
    panels = []
    for title, instances, unmatched in (("PyTorch", ref, detail["unmatched_pt"]),
                                         ("TensorRT", cand, detail["unmatched_trt"])):
        panel = img.copy()
        for i, inst in enumerate(instances):
            mask = inst["mask"].astype(bool)
            color = (30, 30, 240) if i in unmatched else (30, 200, 30)
            panel[mask] = (panel[mask].astype(np.float32) * .6 + np.array(color) * .4).astype(np.uint8)
            y, x = np.nonzero(mask)
            if len(x):
                label = f'{i}:c{inst["cls"]} {inst["conf"]:.3f}'
                cv2.putText(panel, label, (int(x.min()), max(18, int(y.min())-3)),
                            cv2.FONT_HERSHEY_SIMPLEX, .55, color, 2, cv2.LINE_AA)
        cv2.rectangle(panel, (0, 0), (panel.shape[1]-1, 32), (0, 0, 0), -1)
        cv2.putText(panel, f"{title}: {len(instances)} detections", (10, 23),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (255,255,255), 2, cv2.LINE_AA)
        panels.append(panel)
    if not cv2.imwrite(str(out), np.concatenate(panels, axis=1)):
        raise OSError(f"cannot write diagnostic image: {out}")


def validate(a):
    import cv2
    engine = Path(a.engine).expanduser().resolve()
    src = Path(a.model).expanduser().resolve()
    data, hw = load_manifest(engine, src, require_pass=False)
    YOLO, torch, fp, runtime = _runtime(a.device)
    check_runtime(data["runtime"], runtime)
    paths = _images(a.images, a.limit)
    if not (0 <= a.conf <= 1 and 0 <= a.iou <= 1):
        raise ValueError("invalid conf/iou")
    if not 0 <= a.probe_margin <= .25:
        raise ValueError("probe-margin must be between 0 and 0.25")
    image_output = None
    if a.diagnostic_dir:
        parent = Path(a.diagnostic_dir).expanduser().resolve()
        parent.mkdir(parents=True, exist_ok=True)
        image_output = Path(tempfile.mkdtemp(prefix="vision-parity-", dir=parent))
    # Invalidate a previously passed report before a new validation run.
    data["validation"] = {"passed": False, "reason": "validation in progress"}
    _json_atomic(manifest_path(engine), data)
    pt, trt = YOLO(str(src), task="segment"), YOLO(str(engine), task="segment")
    args = dict(imgsz=list(hw), rect=False, conf=a.conf, iou=a.iou,
                retina_masks=False, device=int(a.device), verbose=False, **prediction_policy())
    raw_hw = (a.camera_height, a.camera_width)
    def run(model, img, kwargs, confidence=None):
        torch.cuda.synchronize(int(a.device))
        t = time.perf_counter()
        call_args = dict(args)
        if confidence is not None:
            call_args["conf"] = confidence
        r = model.predict(img, **call_args, **kwargs)[0]
        torch.cuda.synchronize(int(a.device))
        return r, (time.perf_counter()-t)*1000
    warm = np.zeros((*raw_hw, 3), np.uint8)
    for _ in range(5):
        run(pt, warm, fp)
        run(trt, warm, {})
    # Validate the warmed, actual backend rather than infer head from filename.
    contract = dict(pt=backend_details(pt), trt=backend_details(trt))
    try:
        require_external_nms(contract["pt"])
        require_external_nms(contract["trt"])
        tensors, actual_engine = engine_io(trt, hw)
        contract.update(engine_io=tensors, num_classes=len(trt.names))
    except (ValueError, AttributeError, RuntimeError, TypeError) as exc:
        data["validation"] = dict(passed=False, head_consistent=False, validator_version=PATCH_VERSION,
                                  reason=str(exc), backend_contract=contract)
        _json_atomic(manifest_path(engine), data)
        print(json.dumps(data["validation"], ensure_ascii=False, indent=2))
        return 2
    failures, pairs, times_pt, times_trt, positive = [], [], [], [], 0
    timed_frames = []
    failed_details, failed_paths = [], []
    candidate_positive = 0
    count_hist = Counter()
    input_root = Path(a.images).expanduser()
    # Time only the normal-threshold pass; probe runs later, never mixed into timing.
    for i, path in enumerate(paths):
        img = cv2.imread(str(path), cv2.IMREAD_COLOR)
        if img is None or img.shape[:2] != raw_hw:
            raise ValueError(f"validation needs original {raw_hw} images: {path}")
        # Alternate prediction order; identical padding/thresholds.
        if i % 2:
            r1, dt1 = run(trt, img, {})
            r0, dt0 = run(pt, img, fp)
        else:
            r0, dt0 = run(pt, img, fp)
            r1, dt1 = run(trt, img, {})
        timed_frames.append(dict(frame=str(path.relative_to(input_root)),
                                 first_backend="trt" if i % 2 else "pt",
                                 pt_ms=dt0, trt_ms=dt1,
                                 pt_stages_ms=result_stage_ms(r0), trt_stages_ms=result_stage_ms(r1)))
        ref, cand = _instances(r0, raw_hw), _instances(r1, raw_hw)
        positive += bool(ref)
        ok, metrics = compare_frame(ref, cand)
        candidate_positive += bool(cand)
        count_hist[(len(ref), len(cand))] += 1
        if not ok:
            relative = str(path.relative_to(input_root))
            failures.append(relative)
            detail = diagnose_frame(ref, cand)
            detail["frame"] = relative
            failed_details.append(detail)
            failed_paths.append(path)
        pairs.extend(metrics)
        times_pt.append(dt0)
        times_trt.append(dt1)
    # Inspect after timing so introspection is not included in latency samples.
    precision = precision_inspection(actual_engine)
    # Recheck actual settings after normal pass (probe changes only confidence).
    require_external_nms(backend_details(pt))
    require_external_nms(backend_details(trt))
    # Repeat failed frames at deployment and lower confidence only after timing.
    # A probe PASS NEVER promotes a failed strict validation.
    probe_conf = max(0.0, a.conf - a.probe_margin)
    if probe_conf < a.conf or image_output is not None:
        for index, (path, detail) in enumerate(zip(failed_paths, failed_details)):
            img = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if img is None or img.shape[:2] != raw_hw:
                detail["probe_error"] = "image unavailable or shape changed"
                continue
            try:
                r0, _ = run(pt, img, fp)
                r1, _ = run(trt, img, {})
                ref, cand = _instances(r0, raw_hw), _instances(r1, raw_hw)
                recheck_ok, _ = compare_frame(ref, cand)
                detail["deployment_recheck_passed"] = recheck_ok
                if image_output is not None:
                    out = image_output / f"failure_{index:04d}.png"
                    try:
                        _failure_image(img, ref, cand, diagnose_frame(ref, cand), out)
                        detail["comparison_image"] = str(out)
                        detail["comparison_image_scope"] = "deployment confidence recheck"
                    except (OSError, cv2.error) as exc:
                        detail["comparison_image_error"] = str(exc)
                if probe_conf < a.conf:
                    low0, _ = run(pt, img, fp, probe_conf)
                    low1, _ = run(trt, img, {}, probe_conf)
                    detail["confidence_probe"] = threshold_probe(
                        ref, cand, _instances(low0, raw_hw), _instances(low1, raw_hw),
                        a.conf, probe_conf)
            except Exception as exc:
                detail["probe_error"] = f"{type(exc).__name__}: {exc}"
    # Reject class-name mapping changes even when instance IDs match.
    names_ok = pt.names == trt.names
    passed = names_ok and positive >= 10 and not failures
    def latency(samples):
        return dict(mean_ms=float(np.mean(samples)), p50_ms=float(np.percentile(samples,50)),
                    p95_ms=float(np.percentile(samples,95)), p99_ms=float(np.percentile(samples,99)),
                    max_ms=float(np.max(samples)))
    report = dict(passed=bool(passed), images=len(paths), positive_images=positive,
                  failed_frames=failures, class_names_match=names_ok, matched_instances=len(pairs),
                  min_mask_iou=min((p["iou"] for p in pairs), default=None),
                  max_center_px=max((p["center_px"] for p in pairs), default=None),
                  max_conf_delta=max((p["conf_delta"] for p in pairs), default=None),
                  pt=latency(times_pt), trt=latency(times_trt), camera_shape=list(raw_hw),
                  conf=a.conf, iou=a.iou, retina_masks=False, min_iou=.90,
                  center_limit_px=2.0, conf_delta_limit=.10,
                  validator_version=PATCH_VERSION, head_consistent=True,
                  backend_contract=contract, precision_inspection=precision,
                  trt_positive_images=candidate_positive,
                  passed_frames=len(paths)-len(failures),
                  metric_scope="fully matched strict frames only",
                  diagnostics=dict(
                      backend_details={"pt":contract["pt"],"trt":contract["trt"]},
                      timed_frames=timed_frames,
                      top_latency_frames={k: sorted(timed_frames, key=lambda f:f[k+"_ms"],reverse=True)[:5] for k in ("pt","trt")},
                      timing_scope="synchronized predict wall time; stages reported by Ultralytics",
                      count_pairs=[dict(pt_count=p, trt_count=t, frames=n)
                                   for (p,t), n in sorted(count_hist.items())],
                      failure_reason_counts=dict(Counter(r for d in failed_details for r in d["reasons"])),
                      probe_conf=probe_conf if probe_conf < a.conf else None,
                      recheck_failures_reproduced=sum(d.get("deployment_recheck_passed") is False for d in failed_details),
                      probe_lower_pass_frames=sum(d.get("confidence_probe", {}).get("probe_passed") is True for d in failed_details),
                      probe_threshold_crossing_frames=sum(bool(d.get("confidence_probe", {}).get("threshold_crossing_candidates")) for d in failed_details),
                      failure_details=failed_details,
                      image_directory=str(image_output) if image_output else None))
    if sha256(src) != data["source_sha256"] or sha256(engine) != data["engine_sha256"]:
        raise RuntimeError("model changed during validation")
    data["validation"] = report
    _json_atomic(manifest_path(engine), data)
    # Keep the full diagnostics in the manifest instead of flooding terminal.
    brief = {k: v for k, v in report.items() if k != "diagnostics"}
    brief["diagnostics_summary"] = {k: v for k, v in report["diagnostics"].items() if k not in ("failure_details","timed_frames")}
    print(json.dumps(brief, ensure_ascii=False, indent=2, allow_nan=False))
    print(f"Full validation and failure details: {manifest_path(engine)}")
    return 0 if passed else 2


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--version", action="version", version=PATCH_VERSION)
    sub = p.add_subparsers(dest="action", required=True)
    for action in ("export", "validate"):
        q = sub.add_parser(action)
        q.add_argument("--model", default=str(DIRECTORY / "best.pt"))
        q.add_argument("--engine", default=str(DIRECTORY / DEFAULT_ENGINE))
        q.add_argument("--device", type=int, default=0)
        if action == "export":
            q.add_argument("--imgsz", type=int, nargs=2, default=[736,1280], metavar=("HEIGHT","WIDTH"))
            q.add_argument("--workspace", type=float, default=1.0)
        else:
            q.add_argument("--images", required=True)
            q.add_argument("--limit", type=int, default=60)
            q.add_argument("--camera-height", type=int, default=720)
            q.add_argument("--camera-width", type=int, default=1280)
            q.add_argument("--conf", type=float, default=.5)
            q.add_argument("--iou", type=float, default=.5)
            q.add_argument("--probe-margin", type=float, default=.10,
                           help="repeat failed frames below deployment confidence (0 disables; diagnostic only)")
            q.add_argument("--diagnostic-dir", help="optional parent directory for side-by-side failed-frame overlays")
    a = p.parse_args(argv)
    try:
        return (export(a) or 0) if a.action == "export" else validate(a)
    except Exception as exc:
        print(f"vision_engine: {type(exc).__name__}: {exc}", file=__import__("sys").stderr)
        print("No unvalidated managed engine is activated. Check GPU/runtime/dependencies and use PyTorch meanwhile.",
              file=__import__("sys").stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
