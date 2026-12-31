"""Shared raw-head contract for export qualification and live inference.

No ROS/CUDA imports at module import. I/O tensor types do not establish
internal arithmetic precision; inspector information is best effort.
"""
from collections import Counter
import json

POLICY = "one_to_many_external_nms"
MAX_DET = 1000


def prediction_policy():
    # YOLO26 nms=False selects one-to-one, NOT raw one-to-many.
    return dict(nms=None, max_det=MAX_DET, agnostic_nms=False)


def backend_details(model):
    predictor = getattr(model, "predictor", None)
    backend = getattr(predictor, "model", None)
    args = getattr(predictor, "args", None)
    return dict(backend=type(backend).__name__,
                fp16=getattr(backend, "fp16", None),
                end2end=getattr(backend, "end2end", None),
                nms=getattr(args, "nms", "unknown"),
                max_det=getattr(args, "max_det", None),
                agnostic_nms=getattr(args, "agnostic_nms", None))


def require_external_nms(details):
    if (not isinstance(details, dict) or details.get("end2end") is not False
            or "nms" not in details or details["nms"] is not None
            or details.get("max_det") != MAX_DET
            or details.get("agnostic_nms") is not False):
        raise ValueError(f"expected raw one-to-many + external NMS after warmup: {details}")


def _dtype(value):
    return str(value).split(".")[-1].upper()


def check_io_contract(tensors, hw, num_classes):
    """Independent shape check for raw segmentation, not end-to-end rows."""
    if type(num_classes) is not int or num_classes < 1 or not isinstance(tensors, list):
        raise ValueError("invalid engine class count or I/O list")
    if any(not isinstance(t, dict) or not isinstance(t.get("name"), str)
           or t.get("mode") not in ("INPUT", "OUTPUT")
           or t.get("dtype") not in ("FLOAT", "HALF")
           or not isinstance(t.get("shape"), list)
           or any(type(d) is not int or d <= 0 for d in t["shape"]) for t in tensors):
        raise ValueError("require static floating-point TensorRT I/O")
    if len({t["name"] for t in tensors}) != len(tensors):
        raise ValueError("duplicate engine tensor name")
    ins = [t for t in tensors if t["mode"] == "INPUT"]
    outs = [t for t in tensors if t["mode"] == "OUTPUT"]
    if len(ins) != 1 or ins[0]["shape"] != [1, 3, *hw] or len(outs) != 2:
        raise ValueError("expected batch-1 RGB input and two segmentation outputs")
    det = [t["shape"] for t in outs if len(t["shape"]) == 3]
    proto = [t["shape"] for t in outs if len(t["shape"]) == 4]
    if (len(det) != 1 or len(proto) != 1 or det[0][0] != 1 or proto[0][0] != 1
            or det[0][1] != 4 + num_classes + proto[0][1]):
        raise ValueError(f"not raw one-to-many segmentation output: {outs}")
    return sorted(tensors, key=lambda t: t["name"])


def engine_io(model, hw):
    # Reuse the deserialized engine owned by the warmed predictor.
    backend = getattr(getattr(model, "predictor", None), "model", None)
    engine = getattr(getattr(backend, "context", None), "engine", None)
    if engine is None:
        raise ValueError("TensorRT execution context/engine unavailable")
    tensors = []
    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        tensors.append(dict(name=name, mode=_dtype(engine.get_tensor_mode(name)),
                            dtype=_dtype(engine.get_tensor_dtype(name)),
                            shape=[int(x) for x in engine.get_tensor_shape(name)]))
    return check_io_contract(tensors, hw, len(model.names)), engine


def precision_inspection(engine):
    """Report exposed layer tensor formats, not kernel arithmetic precision."""
    report = dict(scope="I/O and inspector tensor formats are not a proof of per-layer compute precision",
                  profiling_verbosity=str(getattr(engine, "profiling_verbosity", "unknown")))
    try:
        import tensorrt as trt
        inspector = engine.create_engine_inspector()
        data = json.loads(inspector.get_engine_information(trt.LayerInformationFormat.JSON))
        layers = data.get("Layers", []) if isinstance(data, dict) else []
        counts = Counter()
        for layer in layers:
            if not isinstance(layer, dict):
                continue
            for key in ("Inputs", "Outputs"):
                for tensor in layer.get(key, []) or []:
                    if isinstance(tensor, dict):
                        fmt = tensor.get("Format/Datatype", tensor.get("Datatype"))
                        if isinstance(fmt, str):
                            counts[fmt] += 1
        report.update(layer_count=len(layers), exposed_tensor_formats=dict(counts),
                      status="tensor_formats_available" if counts else "layer_precision_not_observable")
    except Exception as exc:
        report.update(status="layer_precision_not_observable", error=f"{type(exc).__name__}: {exc}")
    return report


def result_stage_ms(result):
    """Ultralytics reported stages; optional, not independently synchronized."""
    speed = getattr(result, "speed", None)
    if not isinstance(speed, dict):
        return {}
    import math
    return {k: float(v) for k, v in speed.items()
            if k in ("preprocess", "inference", "postprocess") and type(v) in (int, float)
            and math.isfinite(v) and v >= 0}
