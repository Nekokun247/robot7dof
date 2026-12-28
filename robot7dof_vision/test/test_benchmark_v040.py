import json
import unittest
from robot7dof_vision.vision_benchmark import Stream, Counters, percentiles, proc_snapshot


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
