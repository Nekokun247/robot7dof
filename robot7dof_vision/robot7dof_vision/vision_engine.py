"""Export and validate the user's local YOLO-seg checkpoint on the target GPU.

No network fetch, no automatic engine generation during ROS operation.
Run with the camera/robot launch stopped to free VRAM.
"""
import argparse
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
from .yolo_env import import_yolo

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
                              nms=False, device=int(a.device), workspace=a.workspace, **fp)
        artifact = Path(result)
        if not artifact.is_file() or artifact.suffix.lower() != ".engine":
            raise RuntimeError("export did not produce an engine file")
        validate_header(artifact, hw)
        data = dict(schema=SCHEMA, task="segment", precision="fp16", imgsz=list(hw),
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
    # Invalidate a previously passed report before a new validation run.
    data["validation"] = {"passed": False, "reason": "validation in progress"}
    _json_atomic(manifest_path(engine), data)
    pt, trt = YOLO(str(src), task="segment"), YOLO(str(engine), task="segment")
    args = dict(imgsz=list(hw), rect=False, conf=a.conf, iou=a.iou,
                retina_masks=False, device=int(a.device), verbose=False)
    raw_hw = (a.camera_height, a.camera_width)
    def run(model, img, kwargs):
        torch.cuda.synchronize(int(a.device))
        t = time.perf_counter()
        r = model.predict(img, **args, **kwargs)[0]
        torch.cuda.synchronize(int(a.device))
        return r, (time.perf_counter()-t)*1000
    warm = np.zeros((*raw_hw, 3), np.uint8)
    for _ in range(5):
        run(pt, warm, fp)
        run(trt, warm, {})
    failures, pairs, times_pt, times_trt, positive = [], [], [], [], 0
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
        ref, cand = _instances(r0, raw_hw), _instances(r1, raw_hw)
        positive += bool(ref)
        ok, metrics = compare_frame(ref, cand)
        if not ok:
            failures.append(str(path.relative_to(Path(a.images).expanduser())))
        pairs.extend(metrics)
        times_pt.append(dt0)
        times_trt.append(dt1)
    # Reject class-name mapping changes even when instance IDs match.
    names_ok = pt.names == trt.names
    passed = names_ok and positive >= 10 and not failures
    def latency(samples):
        return dict(mean_ms=float(np.mean(samples)), p95_ms=float(np.percentile(samples,95)))
    report = dict(passed=bool(passed), images=len(paths), positive_images=positive,
                  failed_frames=failures, class_names_match=names_ok, matched_instances=len(pairs),
                  min_mask_iou=min((p["iou"] for p in pairs), default=None),
                  max_center_px=max((p["center_px"] for p in pairs), default=None),
                  max_conf_delta=max((p["conf_delta"] for p in pairs), default=None),
                  pt=latency(times_pt), trt=latency(times_trt), camera_shape=list(raw_hw),
                  conf=a.conf, iou=a.iou, retina_masks=False, min_iou=.90,
                  center_limit_px=2.0, conf_delta_limit=.10)
    if sha256(src) != data["source_sha256"] or sha256(engine) != data["engine_sha256"]:
        raise RuntimeError("model changed during validation")
    data["validation"] = report
    _json_atomic(manifest_path(engine), data)
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return 0 if passed else 2


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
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
