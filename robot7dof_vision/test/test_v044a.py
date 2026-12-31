"""ROS/CUDA-free verification of diagnostics and the non-negotiable gate."""
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from robot7dof_vision.engine_contract import SCHEMA, POLICY, manifest_path, sha256, load_manifest
from robot7dof_vision.engine_diagnostics import diagnose_frame, threshold_probe
from robot7dof_vision.engine_parity import compare_frame
from robot7dof_vision import vision_engine


def inst(x=3, cls=0, conf=.8):
    a = np.zeros((64,64), np.uint8)
    a[3:33,x:x+30] = 1
    return dict(mask=a, cls=cls, conf=conf)


class DiagnosticsTests(unittest.TestCase):
    def test_missing_and_extra(self):
        d = diagnose_frame([inst()], [])
        self.assertEqual(d["unmatched_pt"], [0])
        self.assertEqual(d["unmatched_trt"], [])
        self.assertIn("count_mismatch", d["reasons"])
        self.assertEqual(d["pt_best_counterparts"][0]["violations"], ["no_counterpart"])
        self.assertEqual(diagnose_frame([], [inst()])["unmatched_trt"], [0])

    def test_class_mask_and_confidence_hints(self):
        for b, reason in [(inst(cls=1), "class_mismatch"),
                          (inst(x=15), "mask_iou"),
                          (inst(conf=.6), "confidence_delta")]:
            d = diagnose_frame([inst()], [b])
            self.assertIn(reason, d["pt_best_counterparts"][0]["violations"])
            self.assertEqual(d["strict_pairs"], [])
            json.dumps(d, allow_nan=False)

    def test_reordered_strict_match(self):
        a,b = inst(), inst(x=33, cls=1)
        d = diagnose_frame([a,b], [b,a])
        self.assertEqual(len(d["strict_pairs"]), 2)
        self.assertEqual(d["reasons"], [])

    def test_duplicate_not_many_to_one(self):
        a,b = inst(), inst(x=33)
        d = diagnose_frame([a,b], [a,a])
        self.assertEqual(len(d["strict_pairs"]), 1)
        self.assertEqual(len(d["unmatched_pt"]), 1)
        self.assertEqual(len(d["unmatched_trt"]), 1)
        self.assertFalse(compare_frame([a,b], [a,a])[0])

    def test_threshold_crossing_bidirectional(self):
        high, low = inst(conf=.52), inst(conf=.48)
        for ref, cand, lp, lt, direction in [
            ([high], [], [high], [low], "pt_above_trt_below"),
            ([], [high], [low], [high], "trt_above_pt_below")]:
            d = threshold_probe(ref, cand, lp, lt, .5, .4)
            self.assertFalse(d["deployment_recheck_passed"])
            self.assertTrue(d["probe_passed"])
            self.assertEqual(d["threshold_crossing_candidates"][0]["direction"], direction)

    def test_threshold_probe_reject_wrong_geometry_class_or_conf(self):
        for low in (inst(cls=1,conf=.48), inst(x=20,conf=.48), inst(conf=.3), inst(conf=.5)):
            d = threshold_probe([inst(conf=.52)], [], [inst(conf=.52)], [low], .5, .4)
            self.assertEqual(d["threshold_crossing_candidates"], [])

    def test_threshold_pairing_one_to_one(self):
        high,low = inst(conf=.52), inst(conf=.48)
        d = threshold_probe([high,high], [], [high,high], [low], .5,.4)
        self.assertEqual(len(d["threshold_crossing_candidates"]),1)

    def test_empty_and_invalid_mask_json(self):
        self.assertEqual(diagnose_frame([], [])["reasons"], [])
        a=inst(); a["mask"][:]=0
        d=diagnose_frame([a], [inst()])
        self.assertIn("center_delta", d["pt_best_counterparts"][0]["violations"])
        json.dumps(d, allow_nan=False)

    def test_strict_diagnostics_agree_with_original(self):
        rng=np.random.default_rng(44)
        for _ in range(25):
            ref=[inst(int(rng.integers(0,30)),int(rng.integers(0,2)), float(rng.uniform(.5,1))) for _ in range(3)]
            cand=[inst(int(rng.integers(0,30)),int(rng.integers(0,2)), float(rng.uniform(.5,1))) for _ in range(3)]
            d=diagnose_frame(ref,cand)
            self.assertEqual(not d["unmatched_pt"] and not d["unmatched_trt"], compare_frame(ref,cand)[0])


class ValidationIntegration(unittest.TestCase):
    def run_validation(self, mismatch=True, probe_failure=False, mismatched_head=False):
        with tempfile.TemporaryDirectory() as folder:
            base=Path(folder)
            src=base/"best.pt"; src.write_bytes(b"pt")
            engine=base/"best.engine"
            hdr=json.dumps(dict(task="segment",batch=1,imgsz=[736,1280],args=dict(dynamic=False,half=True))).encode()
            engine.write_bytes(len(hdr).to_bytes(4,"little")+hdr+b"engine")
            runtime=dict(gpu="gpu",capability=[8,6],tensorrt="10",ultralytics="8",torch="2",cuda="12")
            manifest_path(engine).write_text(json.dumps(dict(schema=SCHEMA,task="segment",precision="fp16",inference_policy=POLICY,
                imgsz=[736,1280],source_path=str(src),source_sha256=sha256(src),
                engine_sha256=sha256(engine),runtime=runtime,validation={"passed":False})))
            images=base/"images"; images.mkdir()
            for i in range(20):
                (images/f"{i:02}.png").touch()
            calls=[]
            class Model:
                names={0:"object"}
                def __init__(self,path,task):
                    self.trt=path.endswith(".engine")
                    self.predictor=SimpleNamespace(
                        model=SimpleNamespace(fp16=True,end2end=mismatched_head and self.trt),
                        args=SimpleNamespace(nms=None,max_det=1000,agnostic_nms=False))
                def predict(self,img,**kw):
                    calls.append((self.trt,int(img[0,0,0]),kw["conf"]))
                    if probe_failure and kw["conf"] < .5:
                        raise RuntimeError("simulated probe failure")
                    if mismatch and img[0,0,0]==1:
                        score=.48 if self.trt else .52
                    else:
                        score=.8
                    return [[inst(conf=score)] if score >= kw["conf"] else []]
            fake_torch=SimpleNamespace(cuda=SimpleNamespace(synchronize=lambda _:None))
            fake_cv2=SimpleNamespace(imread=lambda path, _:np.full((64,64,3),int(Path(path).stem),np.uint8),
                                     IMREAD_COLOR=1)
            args=SimpleNamespace(model=str(src),engine=str(engine),device=0,images=str(images),
                limit=60,camera_height=64,camera_width=64,conf=.5,iou=.5,probe_margin=.1,diagnostic_dir=None)
            tensors=[dict(name="images",mode="INPUT",dtype="FLOAT",shape=[1,3,736,1280]),
                     dict(name="output0",mode="OUTPUT",dtype="FLOAT",shape=[1,37,19320]),
                     dict(name="output1",mode="OUTPUT",dtype="FLOAT",shape=[1,32,184,320])]
            with patch.object(vision_engine,"engine_io",return_value=(tensors,object())), patch.dict(sys.modules, {"cv2":fake_cv2}), patch.object(vision_engine,"_runtime",
                    return_value=(Model,fake_torch,{"half":True},runtime)), patch.object(vision_engine,"_instances",
                    side_effect=lambda r,hw:r), contextlib.redirect_stdout(io.StringIO()):
                code=vision_engine.validate(args)
            report=json.loads(manifest_path(engine).read_text())["validation"]
            self.assertEqual(report["validator_version"], vision_engine.PATCH_VERSION)
            if mismatched_head:
                self.assertFalse(report["passed"])
                self.assertFalse(report["head_consistent"])
                self.assertEqual(code,2)
                self.assertEqual(len(calls),10)
                with self.assertRaises(ValueError):
                    load_manifest(engine)
                return
            self.assertTrue(report["head_consistent"])
            self.assertEqual(report["passed"], not mismatch)
            self.assertEqual(len(report["diagnostics"]["timed_frames"]),20)
            self.assertEqual(code, 2 if mismatch else 0)
            # Warmup plus exactly 20 timed images per backend before any probe.
            self.assertTrue(all(conf==.5 for _,_,conf in calls[:50]))
            if mismatch:
                with self.assertRaises(ValueError):
                    load_manifest(engine)
                self.assertEqual(report["failed_frames"], ["01.png"])
                detail=report["diagnostics"]["failure_details"][0]
                if probe_failure:
                    self.assertIn("simulated probe failure", detail["probe_error"])
                else:
                    self.assertTrue(detail["confidence_probe"]["probe_passed"])
                    self.assertEqual(report["diagnostics"]["probe_threshold_crossing_frames"],1)
            else:
                load_manifest(engine)
                self.assertEqual(len(calls),50)

    def test_mismatched_head_fails_before_capture(self):
        self.run_validation(mismatch=False,mismatched_head=True)

    def test_lower_threshold_pass_cannot_activate(self):
        self.run_validation()

    def test_probe_error_does_not_erase_strict_result(self):
        self.run_validation(probe_failure=True)

    def test_all_strict_pass_remains_eligible(self):
        self.run_validation(mismatch=False)


if __name__ == "__main__":
    unittest.main()
