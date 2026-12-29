"""RGB-D ingress and T03 regression tests without ROS or camera hardware."""
from collections import defaultdict
import csv
import json
import tempfile
from pathlib import Path
import unittest

from robot7dof_vision.capture_guard import CaptureGuard
from robot7dof_vision.ingress_health import IngressHealth
from robot7dof_vision.vision_benchmark import Stream, integration_checks, network_snapshot, network_delta
from robot7dof_vision.driver_trace import summarize, FIELDS


class IngressTests(unittest.TestCase):
    def test_reasons_preserve_guard(self):
        g=CaptureGuard(.1,.15)
        for stamp,reason in [(99.95,"accepted"),(100.02,"accepted"),(99.80,"too_old"),
                             (100.05,"future_stamp"),(0,"invalid_stamp"),(None,"invalid_stamp"),
                             (float("nan"),"invalid_stamp")]:
            self.assertEqual(g.reason(stamp,100.),reason)
            self.assertEqual(g.accepts(stamp,100.),reason=="accepted")
        self.assertEqual(g.reason(99.88,100,output=True,reserve_s=.04),"too_old")
        self.assertEqual(CaptureGuard().reason(0,0),"disabled")

    def test_all_depth_rejected_still_measures(self):
        h=IngressHealth(1)
        for i in range(31):
            t=1+i/30
            h.observe(100+i/30-.25,100+i/30,t,"too_old")
        s=h.snapshot(2)
        self.assertEqual(s["state"],"no_fresh_input")
        self.assertEqual(s["counts"]["too_old"],31)
        self.assertEqual(s["samples"]["signed_age_ms"],[250.]*31)
        self.assertIsNone(s["fresh_silence_ms"])
        self.assertFalse(h.snapshot(2.1)["samples"])
        json.dumps(s,allow_nan=False)

    def test_future_stamp_remains_signed(self):
        h=IngressHealth(1)
        h.observe(101,100,1,"future_stamp")
        self.assertEqual(h.snapshot(1)["samples"]["signed_age_ms"],[-1000.])

    def test_gap_and_recovery_without_retimestamp(self):
        h=IngressHealth(1)
        for i in range(3):
            h.observe(100+i*.04,100.04+i*.04,1+i*.04,"accepted")
        self.assertEqual(h.snapshot(1.1)["state"],"healthy")
        self.assertEqual(h.snapshot(8)["state"],"no_input")
        for i in range(3):
            h.observe(108+i*.04,108.04+i*.04,9+i*.04,"accepted")
            self.assertEqual(h.snapshot(9+i*.04)["state"],"healthy" if i==2 else "recovering")
        s=h.snapshot(9.09)
        self.assertEqual(s["counts"]["gap_over_1000ms"],1)
        self.assertGreater(s["max_completed_callback_gap_ms"],7000)

    def test_duplicate_does_not_mark_recovered(self):
        h=IngressHealth(0)
        for i in range(4):
            h.observe(100,100.02,i*.01,"accepted")
        s=h.snapshot(.04)
        self.assertNotEqual(s["state"],"healthy")
        self.assertEqual(s["counts"]["duplicate_stamp"],3)

    def test_offline_disabled_and_bounded_rows(self):
        h=IngressHealth(0,sample_cap=2)
        for i in range(4):
            h.observe(100+i,100+i,i,"disabled")
        s=h.snapshot(3)
        self.assertEqual(s["state"],"disabled")
        self.assertEqual(len(s["samples"]["signed_age_ms"]),2)
        self.assertEqual(s["counts"]["sample_overflow:signed_age_ms"],2)


class BenchmarkTests(unittest.TestCase):
    def test_color_only_is_fail_despite_good_hz(self):
        streams=defaultdict(Stream)
        for i in range(4000):
            t=i*.075
            streams["/targets/json"].event(t, {"receive_age_ms":190., "graspable":0,"stable":0,"world_tf":True})
            streams["/yolo_detector"].event(t, {"depth_available":False})
        for i in range(1500):
            streams["/vision_scene_sync/status"].event(i*.2,{"ok":False})
        streams["system"].sample("cpu_pct",55.)
        r=integration_checks(streams,300,300,expect_yolo=True,expect_obstacles=True,camera_only=False)
        self.assertFalse(r["passed"])
        self.assertTrue(r["checks"]["target_hz"]["passed"])
        self.assertFalse(r["checks"]["target_graspable_fraction"]["passed"])
        self.assertFalse(r["checks"]["scene_ok_fraction"]["passed"])
        self.assertFalse(r["checks"]["obstacle_hz"]["passed"])

    def test_healthy_and_tail_outage(self):
        streams=defaultdict(Stream)
        for i in range(9000):
            t=i/30
            streams["/obstacles/json"].event(t, {"receive_age_ms":65., "world_tf":True})
            streams["/obstacle_detector"].event(t,{"robot_tf_complete":True})
            if i%2==0:
                streams["/targets/json"].event(t,{"oldest_capture_age_ms":200.,"stable":1,"graspable":1,"world_tf":True})
                streams["/yolo_detector"].event(t,{"depth_available":True})
            if i%6==0:
                streams["/vision_scene_sync/status"].event(t,{"ok":True})
        streams["system"].sample("cpu_pct",55.)
        args=dict(expect_yolo=True,expect_obstacles=True,camera_only=False)
        self.assertTrue(integration_checks(streams,300,300,**args)["passed"])
        streams["/targets/json"].last_recv=292
        r=integration_checks(streams,300,300,**args)
        self.assertFalse(r["checks"]["target_max_gap_ms"]["passed"])

    def test_network_delta_is_global_and_reset_ignored(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"net";p.mkdir()
            (p/"snmp").write_text("Udp: InDatagrams RcvbufErrors\nUdp: 10 4\n")
            a=network_snapshot(d)
            self.assertEqual(a["udp"]["RcvbufErrors"],4)
            self.assertEqual(network_delta(a,{"udp":{"InDatagrams":20,"RcvbufErrors":2}}),{"InDatagrams":10})


class DriverTests(unittest.TestCase):
    def test_csv_missing_fields_and_gaps(self):
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/"sdk.csv"
            fields=[prefix+"_"+k for prefix in ("color","depth") for k in ("sdk_frame_index",*FIELDS)]
            with path.open("w",newline="") as f:
                writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader()
                writer.writerow({"depth_sdk_frame_index":1,"depth_arrival_steady_delta_us":33333})
                writer.writerow({"depth_sdk_frame_index":4,"depth_arrival_steady_delta_us":8000000,
                                 "depth_arrival_to_publish_steady_us":5000})
            s=summarize(path)["streams"]["depth"]
            self.assertEqual(s["rows_with_frame"],2)
            self.assertEqual(s["counts"]["index_gap"],1)
            self.assertEqual(s["counts"]["arrival_steady_delta_us_gap_over_1000ms"],1)
            self.assertEqual(s["metrics"]["arrival_to_publish_steady_ms"]["mean"],5.)
            self.assertEqual(s["missing_fields"]["sdk_delay_from_system_us"],2)


if __name__=="__main__":
    unittest.main()
