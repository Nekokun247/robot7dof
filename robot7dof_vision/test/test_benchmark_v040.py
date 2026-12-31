import json
import unittest
import tempfile
from pathlib import Path
from robot7dof_vision.vision_benchmark import Stream, Counters, percentiles, proc_snapshot, process_stat, process_snapshot, process_delta, ProcessStats


class BenchmarkTest(unittest.TestCase):
    def test_percentiles(self):
        s=percentiles([0,10,20,30,40])
        self.assertEqual(s["p50"],20)
        self.assertEqual(s["p95"],38)
        self.assertIsNone(percentiles([]))

    def test_rate_and_timestamp_faults(self):
        s=Stream()
        s.frame(1, 1_000_000_000, 1_010_000_000, {"tf":True})
        s.frame(1.1, 1_100_000_000, 1_150_000_000, {"tf":False})
        s.frame(1.2, 1_100_000_000, 1_900_000_000, {})
        s.frame(1.3, 1_000_000_000, 900_000_000, {})
        s.frame(1.4, 0, 1_400_000_000, {})
        t=s.summary(1,2,10)
        self.assertEqual(t["window_hz"],5)
        self.assertEqual(t["counts"],{"duplicate_stamp":1,"age_over_500ms":1,
                                     "backward_stamp":1,"invalid_clock_age":1,"missing_stamp":1})
        self.assertEqual(t["states"],{"tf=True":1,"tf=False":1})
        self.assertAlmostEqual(t["active_hz"],10)
        self.assertAlmostEqual(t["jitter_from_nominal_ms"]["max"],0)
        self.assertEqual(t["metrics"]["receive_age_ms"]["max"],800)
        json.dumps(t,allow_nan=False)

    def test_status_without_capture_stamp(self):
        s=Stream()
        s.event(1.0, {"ok":True})
        s.event(1.2, {"ok":False})
        s.event(1.4, {"age_s":0.2})
        t=s.summary(2.0, 2.0)
        self.assertEqual(t["frames"],3)
        self.assertAlmostEqual(t["active_hz"],5)
        self.assertAlmostEqual(t["last_output_age_s"],0.6)
        self.assertNotIn("missing_stamp",t["counts"])
        self.assertNotIn("receive_age_ms",t["metrics"])
        json.dumps(t,allow_nan=False)

    def test_legacy_missing_receive_times(self):
        s=Stream()
        s.n=3
        self.assertIsNone(s.summary(1)["active_hz"])
        self.assertIsNone(s.summary(1)["last_output_age_s"])

    def test_same_receive_time(self):
        s=Stream()
        s.event(1, {})
        s.event(1, {})
        self.assertIsNone(s.summary(1)["active_hz"])

    def test_process_stat_and_cpu(self):
        fields=["S"]+["0"]*21
        fields[11]="120"
        fields[12]="30"
        fields[17]="4"
        fields[19]="500"
        fields[21]="256"
        key, info=process_stat("123 (depth filter (fast)) "+" ".join(fields))
        self.assertEqual(key,(123,500))
        self.assertEqual(info["name"],"depth filter (fast)")
        self.assertEqual(info["ticks"],150)
        with tempfile.TemporaryDirectory() as d:
            pid_dir=Path(d)/"123"
            pid_dir.mkdir()
            (pid_dir/"stat").write_text("123 (depth filter (fast)) "+" ".join(fields))
            (pid_dir/"cmdline").write_bytes(b"python3\0--ros-args\0__node:=depth_filter_fast\0")
            snap=process_snapshot(d)
            self.assertIn("depth_filter_fast",snap[key]["name"])
        rows=process_delta({key:dict(info,ticks=0)}, {key:info,(123,501):info},1,100,4096)
        self.assertEqual(len(rows),1)
        self.assertEqual(rows[0]["cpu_core_pct"],150)
        self.assertEqual(rows[0]["rss_mib"],1)
        stats=ProcessStats()
        stats.update(rows)
        self.assertEqual(stats.summary()[0]["cpu_core_pct"]["mean"],150)
        json.dumps(stats.summary(),allow_nan=False)

    def test_bounded_samples(self):
        s=Stream(limit=2)
        for x in range(5):
            s.sample("x",x)
        self.assertEqual(s.summary(1)["metrics"]["x"]["n"],2)
        self.assertEqual(s.counts["sample_limit:x"],3)
        s.sample("x",float("nan"))
        self.assertEqual(len(s.samples["x"]),2)

    def test_counters_restart(self):
        c=Counters()
        c.observe("n","old",4,{"input":20})
        c.observe("n","old",6,{"input":25,"output":2})
        c.observe("n","new",1,{"input":1})
        self.assertEqual(c.summary()[0]["counter_delta"],{"input":5,"output":2})
        self.assertEqual(c.summary()[0]["telemetry_seq_gap_estimate"],1)
        self.assertEqual(c.summary()[1]["counter_delta"],{"input":0})

    def test_proc(self):
        prev, data=proc_snapshot(None)
        if prev:
            self.assertGreaterEqual(data["memory_used_mib"],0)


if __name__=="__main__":
    unittest.main()
