"""TensorRT deployment contract, independent of ROS, CUDA and Ultralytics.

Managed artifacts are local to the target GPU. A passing parity report is
not a physical grasp/accuracy certificate.
"""
import hashlib
import json
import math
from pathlib import Path

from .engine_backend import POLICY, require_external_nms, check_io_contract

DEFAULT_ENGINE = "best_fp16_736x1280_raw_nms.engine"
SCHEMA = 2


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(4 * 1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def manifest_path(engine):
    return Path(str(engine) + ".json")


def precision_kwargs(config):
    return {"quantize": 16} if "quantize" in config else {"half": True}


def shape_hw(value):
    if isinstance(value, int) and not isinstance(value, bool):
        value = [value, value]
    if (not isinstance(value, (list, tuple)) or len(value) != 2
            or any(type(x) is not int or x <= 0 or x % 32 for x in value)):
        raise ValueError("engine imgsz must be [height,width], positive multiples of 32")
    return tuple(value)


def engine_header(path):
    """Read only Ultralytics' bounded JSON prefix, not the binary engine."""
    with open(path, "rb") as f:
        raw = f.read(4)
        n = int.from_bytes(raw, "little")
        if len(raw) != 4 or not 2 <= n <= 1024 * 1024:
            raise ValueError("unrecognized Ultralytics engine metadata")
        buf = f.read(n)
        if len(buf) != n or not f.read(1):
            raise ValueError("truncated engine metadata or payload")
    data = json.loads(buf.decode("utf-8"))
    if not isinstance(data, dict):
        raise ValueError("invalid engine metadata")
    return data


def validate_header(path, expected=None, require_fp16=True):
    data = engine_header(path)
    hw = shape_hw(data.get("imgsz"))
    if expected is not None and hw != tuple(expected):
        raise ValueError(f"engine input {hw} != requested {tuple(expected)}")
    args = data.get("args", {})
    if not isinstance(args, dict):
        raise ValueError("invalid engine export args")
    if data.get("task") != "segment" or data.get("batch") != 1 or args.get("dynamic") is True:
        raise ValueError("require static batch-1 segmentation engine")
    # YOLO26 explicitly distinguishes None (raw one-to-many) from False
    # (one-to-one/end-to-end). Missing nms can mean exporter omitted None.
    if args.get("nms") is not None or data.get("end2end") is True or args.get("end2end") is True:
        raise ValueError("require raw one-to-many engine; export with nms=None")
    if require_fp16 and not (args.get("half") is True or
                              args.get("quantize") in (16, "16", "fp16", "w16a16")):
        raise ValueError("engine metadata does not confirm FP16 export request")
    return hw


def load_manifest(engine, source=None, require_pass=True):
    engine = Path(engine)
    data = json.loads(manifest_path(engine).read_text(encoding="utf-8"))
    if (not isinstance(data, dict) or data.get("schema") != SCHEMA
            or data.get("task") != "segment" or data.get("precision") != "fp16"
            or data.get("inference_policy") != POLICY
            or data.get("engine_sha256") != sha256(engine)):
        raise ValueError("manifest/engine or policy mismatch; export a new v0.4.4b raw-NMS engine")
    hw = validate_header(engine, shape_hw(data.get("imgsz")))
    if source is None:
        source = Path(data["source_path"])
    if sha256(source) != data.get("source_sha256"):
        raise ValueError("source checkpoint differs; export again")
    report = data.get("validation")
    if require_pass:
        if not (isinstance(report, dict) and report.get("passed") is True
                and report.get("images", 0) >= 20 and report.get("positive_images", 0) >= 10
                and report.get("matched_instances", 0) >= 10 and report.get("failed_frames") == []
                and report.get("class_names_match") is True):
            raise ValueError("engine parity validation has not passed")
        if report.get("head_consistent") is not True:
            raise ValueError("engine validation lacks matched detection heads")
        contract = report.get("backend_contract")
        if not isinstance(contract, dict):
            raise ValueError("missing backend contract")
        require_external_nms(contract.get("pt"))
        require_external_nms(contract.get("trt"))
        check_io_contract(contract.get("engine_io"), hw, contract.get("num_classes"))
        vals = [report.get(k) for k in ("min_mask_iou", "max_center_px", "max_conf_delta", "conf", "iou")]
        if not all(type(v) in (float, int) and math.isfinite(v) for v in vals):
            raise ValueError("invalid parity metrics")
        mi, mc, md, conf, iou = vals
        if not (.9 <= mi <= 1 and 0 <= mc <= 2 and 0 <= md <= .10 and 0 <= conf <= 1 and 0 <= iou <= 1):
            raise ValueError("parity thresholds not met")
        cam = report.get("camera_shape")
        if not (isinstance(cam, list) and len(cam) == 2 and all(type(v) is int and v > 0 for v in cam)
                and report.get("retina_masks") is False):
            raise ValueError("invalid validation input contract")
    return data, hw


def resolve_model(directory, backend="auto", explicit=""):
    """Never automatically activate a legacy/unvalidated engine.

    Auto chooses the managed validated artifact only; otherwise PT/ONNX.
    Explicit TRT requires an artifact; no silent fallback.
    """
    directory = Path(directory)
    backend = str(backend).lower()
    if backend not in ("auto", "pt", "trt"):
        raise ValueError("backend must be auto, pt or trt")
    if explicit:
        path = Path(explicit).expanduser()
        if (backend == "pt" and path.suffix.lower() != ".pt") or (backend == "trt" and path.suffix.lower() != ".engine"):
            raise ValueError("explicit model conflicts with requested backend")
        if not path.is_file():
            raise FileNotFoundError(path)
        if path.suffix.lower() == ".engine":
            load_manifest(path)
        return path
    engine = directory / DEFAULT_ENGINE
    if backend != "pt" and engine.is_file():
        try:
            load_manifest(engine, directory / "best.pt")
            return engine
        except (OSError, ValueError, KeyError, TypeError):
            if backend == "trt":
                raise
    if backend == "trt":
        raise FileNotFoundError(f"validated engine missing: {engine}")
    path = directory / "best.pt"
    if path.is_file() or backend == "pt":
        return path
    onnx = directory / "best.onnx"
    return onnx if onnx.is_file() else path


def check_runtime(expected, actual):
    """Conservative compatibility check; successful warmup is still required."""
    if not isinstance(expected, dict) or not expected:
        raise ValueError("missing engine runtime fingerprint")
    for key in ("gpu", "capability", "tensorrt", "ultralytics", "torch", "cuda"):
        if key not in expected or expected[key] != actual.get(key):
            raise ValueError(f"engine runtime mismatch: {key}; validate/export on this machine")
