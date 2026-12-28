"""Offline tests for local TensorRT artifacts and shared depth configuration."""
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

from robot7dof_vision.engine_contract import (
    DEFAULT_ENGINE, SCHEMA, POLICY, check_runtime, engine_header, load_manifest,
    manifest_path, precision_kwargs, resolve_model, sha256, shape_hw,
    validate_header,
)
from robot7dof_vision.engine_parity import compare_frame
from robot7dof_vision.depth_ingress_config import lane_overrides
from robot7dof_vision.frame_schedule import LatestSlot


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.pt = self.root / "best.pt"
        self.pt.write_bytes(b"checkpoint")
        self.engine = self.root / DEFAULT_ENGINE
        self.header = dict(task="segment", batch=1, imgsz=[736,1280],
                           args={"dynamic":False,"quantize":16,"nms":None})
        self.write_header()
        self.report = dict(passed=True, images=20, positive_images=10,
                           matched_instances=10, failed_frames=[], class_names_match=True,
                           min_mask_iou=.95, max_center_px=1.5, max_conf_delta=.05,
                           conf=.5, iou=.5, retina_masks=False, camera_shape=[720,1280],
                           head_consistent=True,
                           backend_contract=dict(pt=dict(end2end=False,nms=None,max_det=1000,agnostic_nms=False),
                                                 trt=dict(end2end=False,nms=None,max_det=1000,agnostic_nms=False),
                                                 num_classes=1, engine_io=[
                                dict(name="images",mode="INPUT",dtype="FLOAT",shape=[1,3,736,1280]),
                                dict(name="output0",mode="OUTPUT",dtype="FLOAT",shape=[1,37,19320]),
                                dict(name="output1",mode="OUTPUT",dtype="FLOAT",shape=[1,32,184,320])]))
        self.write_manifest()

    def write_header(self):
        b = json.dumps(self.header).encode("utf-8")
        self.engine.write_bytes(len(b).to_bytes(4,"little")+b+b"fake-engine")

    def write_manifest(self):
        data = dict(schema=SCHEMA, task="segment", precision="fp16", imgsz=[736,1280], inference_policy=POLICY,
                    source_path=str(self.pt), source_sha256=sha256(self.pt),
                    engine_sha256=sha256(self.engine), validation=self.report)
        manifest_path(self.engine).write_text(json.dumps(data))

    def test_validated_auto_and_explicit_pt(self):
        self.assertEqual(resolve_model(self.root), self.engine)
        self.assertEqual(resolve_model(self.root,"pt"),self.pt)
        self.assertEqual(resolve_model(self.root,"trt"),self.engine)
        self.assertEqual(load_manifest(self.engine)[1], (736,1280))

    def test_unvalidated_never_auto_selected(self):
        self.report["passed"] = False
        self.write_manifest()
        self.assertEqual(resolve_model(self.root),self.pt)
        with self.assertRaises(ValueError):
            resolve_model(self.root,"trt")

    def test_tampered_engine_and_source(self):
        self.engine.write_bytes(self.engine.read_bytes()+b"x")
        self.assertEqual(resolve_model(self.root),self.pt)
        self.write_header()
        self.pt.write_bytes(b"retrained")
        with self.assertRaises(ValueError):
            load_manifest(self.engine)

    def test_header_shape_task_precision(self):
        self.assertEqual(validate_header(self.engine), (736,1280))
        self.header["args"]={"half":True,"dynamic":False}
        self.write_header()
        self.assertEqual(validate_header(self.engine),(736,1280))
        self.header["args"]["dynamic"]=True
        self.write_header()
        with self.assertRaises(ValueError):
            validate_header(self.engine)
        self.engine.write_bytes(b"broken")
        with self.assertRaises(ValueError):
            engine_header(self.engine)

    def test_false_parity_details_rejected(self):
        self.report["max_center_px"]=2.5
        self.write_manifest()
        with self.assertRaises(ValueError):
            load_manifest(self.engine)

    def test_precision_and_shape(self):
        self.assertEqual(precision_kwargs({"quantize":None}),{"quantize":16})
        self.assertEqual(precision_kwargs({}),{"half":True})
        for val in (None, [721,1280], [0,1280], [True,1280]):
            with self.assertRaises(ValueError):
                shape_hw(val)

    def test_runtime_mismatch(self):
        fp = dict(gpu="GPU",capability=[8,6],tensorrt="10",ultralytics="8",torch="2",cuda="12")
        check_runtime(fp,dict(fp))
        with self.assertRaises(ValueError):
            check_runtime(fp,dict(fp,tensorrt="11"))

    def test_legacy_engine_not_auto_selected(self):
        manifest_path(self.engine).unlink()
        (self.root/"best.engine").write_bytes(b"legacy")
        self.assertEqual(resolve_model(self.root),self.pt)


class ParityTests(unittest.TestCase):
    def inst(self, x=10, y=10, cls=0, conf=.8):
        m=np.zeros((80,80),bool)
        m[y:y+30,x:x+30]=True
        return dict(mask=m,cls=cls,conf=conf)

    def test_equal_and_reordered(self):
        a,b=self.inst(),self.inst(x=45,cls=1)
        ok, pairs=compare_frame([a,b],[b,a])
        self.assertTrue(ok)
        self.assertEqual(len(pairs),2)
        self.assertEqual(pairs[0]["iou"],1)

    def test_shift_missing_class_score(self):
        a=self.inst()
        self.assertTrue(compare_frame([a],[self.inst(x=11)])[0])
        for b in ([self.inst(x=15)],[],[self.inst(cls=1)],[self.inst(conf=.5)]):
            self.assertFalse(compare_frame([a],b)[0])
        self.assertTrue(compare_frame([],[])[0])

    def test_one_to_one_reject_duplicates(self):
        a,b=self.inst(),self.inst(x=45)
        self.assertFalse(compare_frame([a,b],[a,a])[0])


class IngressTests(unittest.TestCase):
    def test_lane_geometry_and_deadlines_unchanged(self):
        hd,fast=lane_overrides(register=True,inv_offset=.077,auto_offset=True,
                               hd_rate=15,hd_threads=4,fast_threads=2,
                               fast_decimate=2,capture_guard=True)
        self.assertEqual(hd["threads"],4)
        self.assertEqual(fast["threads"],2)
        self.assertEqual(fast["decimate"],2)
        self.assertEqual(hd["max_hz"],15.0)
        self.assertEqual(hd["output_max_age_s"],.22)
        self.assertEqual(fast["output_max_age_s"],.15)
        self.assertEqual(hd["inv_offset"],fast["inv_offset"])
        self.assertNotIn("decimate",hd)

    def test_guard_off_and_config_threads(self):
        hd,fast=lane_overrides(register=False,inv_offset=.077,auto_offset=False,
                               hd_rate=15,hd_threads=-1,fast_threads=2,
                               fast_decimate=2,capture_guard=False)
        self.assertNotIn("threads",hd)
        self.assertEqual(hd["input_max_age_s"],0)
        self.assertEqual(fast["filter_reserve_s"],0)

    def test_two_slots_independent_and_owned_reference(self):
        hd,fast=LatestSlot(),LatestSlot()
        frame0,frame1=object(),object()
        hd.put(frame0); fast.put(frame0)
        self.assertIs(fast.get(0),frame0)
        self.assertTrue(hd.put(frame1))
        fast.put(frame1)
        self.assertTrue(hd.pending())
        self.assertIs(hd.get(0),frame1)
        self.assertIs(fast.get(0),frame1)
        self.assertFalse(hd.pending())
        hd.close()
        self.assertFalse(hd.pending())


if __name__ == "__main__":
    unittest.main()
