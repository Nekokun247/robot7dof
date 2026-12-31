"""Offline tests of the raw one-to-many policy, metadata, I/O and export."""
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np

from robot7dof_vision.engine_contract import (
    SCHEMA, DEFAULT_ENGINE, POLICY, load_manifest, manifest_path, sha256,
    validate_header, resolve_model,
)
from robot7dof_vision.engine_backend import (
    prediction_policy, backend_details, require_external_nms,
    check_io_contract, engine_io, precision_inspection, result_stage_ms,
)
from robot7dof_vision import vision_engine


def tensors():
    return [dict(name="images",mode="INPUT",dtype="FLOAT",shape=[1,3,736,1280]),
            dict(name="output0",mode="OUTPUT",dtype="FLOAT",shape=[1,37,19320]),
            dict(name="output1",mode="OUTPUT",dtype="HALF",shape=[1,32,184,320])]


class BackendTests(unittest.TestCase):
    def test_policy_and_unknown_head(self):
        self.assertEqual(prediction_policy(), dict(nms=None,max_det=1000,agnostic_nms=False))
        good=dict(end2end=False,**prediction_policy())
        require_external_nms(good)
        for bad in (dict(good,end2end=True),dict(good,end2end=None),dict(good,nms=False),
                    dict(good,nms=True),dict(good,max_det=300),dict(good,agnostic_nms=True)):
            with self.assertRaises(ValueError): require_external_nms(bad)
        with self.assertRaises(ValueError): require_external_nms(backend_details(object()))

    def test_raw_layout_and_fp32_io(self):
        self.assertEqual(len(check_io_contract(tensors(),(736,1280),1)),3)
        e=tensors(); e[1]["shape"]=[1,1000,38]
        with self.assertRaises(ValueError): check_io_contract(e,(736,1280),1)
        e=tensors(); e[0]["shape"]=[1,3,-1,1280]
        with self.assertRaises(ValueError): check_io_contract(e,(736,1280),1)
        with self.assertRaises(ValueError): check_io_contract(tensors(),(736,1280),2)

    def test_engine_io_reads_actual_context(self):
        ts=tensors()
        m={t["name"]:t for t in ts}
        e=SimpleNamespace(num_io_tensors=3,get_tensor_name=lambda i:ts[i]["name"],
                          get_tensor_mode=lambda n:"TensorIOMode."+m[n]["mode"],
                          get_tensor_dtype=lambda n:"DataType."+m[n]["dtype"],
                          get_tensor_shape=lambda n:m[n]["shape"])
        mdl=SimpleNamespace(names={0:"obj"},predictor=SimpleNamespace(model=SimpleNamespace(context=SimpleNamespace(engine=e))))
        io, obj=engine_io(mdl,(736,1280))
        self.assertEqual(io,ts); self.assertIs(obj,e)

    def test_precision_not_inferred_from_io(self):
        report=precision_inspection(SimpleNamespace())
        self.assertEqual(report["status"],"layer_precision_not_observable")
        self.assertNotIn("fp16_confirmed",report)

    def test_stage_data_filters_bad_values(self):
        self.assertEqual(result_stage_ms(SimpleNamespace(speed={"inference":8.,"postprocess":np.nan,"preprocess":-1.,"other":4})),{"inference":8.})


class ArtifactTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.root=Path(self.tmp.name)
        self.src=self.root/"best.pt"; self.src.write_bytes(b"pt")
        self.engine=self.root/DEFAULT_ENGINE
        self.header=dict(task="segment",batch=1,imgsz=[736,1280],args=dict(nms=None,quantize=16,dynamic=False))
        self.write_header()
        policy=dict(end2end=False,**prediction_policy())
        self.report=dict(passed=True,images=20,positive_images=10,matched_instances=10,failed_frames=[],
                         class_names_match=True,min_mask_iou=.95,max_center_px=1.,max_conf_delta=.05,
                         conf=.5,iou=.5,retina_masks=False,camera_shape=[720,1280],head_consistent=True,
                         backend_contract=dict(pt=policy,trt=dict(policy),engine_io=tensors(),num_classes=1))
        self.write_manifest()

    def write_header(self):
        b=json.dumps(self.header).encode(); self.engine.write_bytes(len(b).to_bytes(4,"little")+b+b"engine")

    def write_manifest(self,schema=SCHEMA):
        manifest_path(self.engine).write_text(json.dumps(dict(schema=schema,task="segment",precision="fp16",
            inference_policy=POLICY,imgsz=[736,1280],source_path=str(self.src),source_sha256=sha256(self.src),
            engine_sha256=sha256(self.engine),validation=self.report)))

    def test_old_nms_false_and_embedded_nms_rejected(self):
        for nms in (False,True):
            self.header["args"]["nms"]=nms; self.write_header()
            with self.assertRaises(ValueError): validate_header(self.engine)
        self.header["args"]["nms"]=None
        self.header["end2end"]=True; self.write_header()
        with self.assertRaises(ValueError): validate_header(self.engine)

    def test_old_schema_no_activation(self):
        self.write_manifest(schema=1)
        self.assertEqual(resolve_model(self.root),self.src)
        with self.assertRaises(ValueError): resolve_model(self.root,"auto",str(self.engine))
        with self.assertRaises(ValueError): load_manifest(self.engine,require_pass=False)

    def test_missing_live_contract_or_mismatch_rejected(self):
        self.report["backend_contract"]["trt"]["end2end"]=True; self.write_manifest()
        with self.assertRaises(ValueError): load_manifest(self.engine)
        self.report["backend_contract"]["trt"]["end2end"]=False
        self.report["head_consistent"]=False; self.write_manifest()
        with self.assertRaises(ValueError): load_manifest(self.engine)

    def test_raw_validated_engine_auto_selected_and_old_retained(self):
        old=self.root/"best_fp16_736x1280.engine"; old.write_bytes(b"old")
        self.assertEqual(resolve_model(self.root), self.engine)
        self.assertEqual(old.read_bytes(), b"old")
        self.assertEqual(resolve_model(self.root,"pt"), self.src)

    def test_export_requests_none_and_keeps_old(self):
        target=self.root/"new.engine"
        old=self.root/"best_fp16_736x1280.engine";old.write_bytes(b"old")
        calls=[]
        header=self.header
        class Model:
            task="segment"
            def __init__(self,path,task): self.path=Path(path)
            def export(self,**kwargs):
                calls.append(kwargs)
                path=self.path.with_suffix(".engine")
                b=json.dumps(header).encode()
                path.write_bytes(len(b).to_bytes(4,"little")+b+b"engine")
                return str(path)
        fake_torch=SimpleNamespace(cuda=SimpleNamespace(empty_cache=lambda:None))
        a=SimpleNamespace(model=str(self.src),engine=str(target),imgsz=[736,1280],device=0,workspace=1.)
        with patch.object(vision_engine,"_runtime",return_value=(Model,fake_torch,{"quantize":16},{})):
            vision_engine.export(a)
        self.assertIsNone(calls[0]["nms"])
        self.assertEqual(calls[0]["quantize"],16)
        self.assertFalse(calls[0]["dynamic"])
        self.assertEqual(old.read_bytes(),b"old")
        d,_=load_manifest(target,require_pass=False)
        self.assertEqual(d["inference_policy"],POLICY)
        self.assertFalse(d["validation"]["passed"])


if __name__=="__main__":
    unittest.main()
