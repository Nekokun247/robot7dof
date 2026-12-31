"""Regression cases discovered by the independent re-review of T24 code."""
import json
from pathlib import Path
import runpy
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from robot7dof_vision.depth_budget import ObstacleWorkBudget
from robot7dof_vision.obstacles import Tracker
from robot7dof_vision.vision_benchmark import Stream, finalize_obstacle_trace
from robot7dof_vision.vision_diagnostics import PeakTrace
from robot7dof_vision.ros_utils import protect_startup_profile

box = runpy.run_path(str(Path(__file__).with_name("test_v0414.py")))["box"]


@pytest.mark.parametrize("tail,age", [(False, .140), (True, .165)])
def test_reserve_recovers_without_completed_frame(tail, age):
    b = ObstacleWorkBudget()
    b.observe(.3, .2)
    assert not b.accepts(age, .2, tail)
    admitted = []
    for i in range(30):
        if b.admit(age, .2, 1+i/30, tail):
            admitted.append(i)
            break
    assert admitted and 0 < admitted[0] < 15
    assert b.reserve(tail) >= (.020 if tail else .030) - 1e-12
    assert b.reserve(not tail) == pytest.approx(.070 if tail else .045)
    b.observe(.3, .2)
    assert not b.admit(age, .2, 10, tail)


@pytest.mark.parametrize("tail,limit_age", [(False,.171),(True,.181)])
def test_reserve_never_relaxes_below_floor_or_for_stale_capture(tail, limit_age):
    b=ObstacleWorkBudget()
    b.observe(.3,.2)
    for i in range(100):
        for age in (None, float("nan"), .201, limit_age):
            assert not b.admit(age,.2,i/30,tail)
    assert b.reserve(tail)==pytest.approx(.045 if tail else .070)
    for i in range(100):
        b.admit(.165 if tail else .14,.2,10+i/30,tail)
    assert b.reserve(tail)>=(.020 if tail else .030)-1e-12
    assert not b.admit(.201,.2,20,tail)


def test_coherent_evidence_cannot_survive_missed_observation():
    t=Tracker(confirm=2,reassociate=True,robust=True,efficient=True,coherent=True)
    for i in range(5):
        t.update([box(i*.015,edge=True)],i/30)
    tr=t.tracks[0]
    assert tr["coherent_delta"] is not None
    t.update([],5/30)
    assert "coherent_delta" not in tr and tr["miss"]==1
    t.update([box(.09,edge=True)],6/30)
    assert t.edge_coherent_updates==0
    t.update([box(.105,edge=True)],7/30)
    assert t.edge_coherent_updates==0
    t.update([box(.12,edge=True)],8/30)
    assert t.edge_coherent_updates==1
    t.reset_free()
    assert "coherent_delta" not in t.tracks[0]
    t.update([box(.135,edge=True)],9/30)
    assert t.edge_coherent_updates==0


def test_total_obstacle_silence_is_explicit(tmp_path):
    (tmp_path/"events.jsonl").write_text("")
    trace=PeakTrace()
    worst,report=finalize_obstacle_trace(trace,None,300.,tmp_path)
    assert worst is None and not report["complete"] and not report["valid_capture_coverage"]
    assert report["count"]==1 and report["received_results"]==0
    row=json.loads((tmp_path/report["file"]).read_text())
    assert row["gap_ms"]==300000 and row["previous_capture_ns"] is None
    assert row["next_capture_ns"] is None
    assert row["capture_chains"]=={}


def test_duplicate_capture_makes_sidecar_coverage_incomplete(tmp_path):
    (tmp_path/"events.jsonl").write_text("")
    trace=PeakTrace()
    stream=Stream()
    for elapsed in (.1,.35):
        stream.frame(elapsed,1_000_000_000,1_010_000_000,{})
        trace.update(elapsed,10,1_000_000_000)
    worst,report=finalize_obstacle_trace(trace,stream,.5,tmp_path)
    assert worst is None
    assert report["stamp_errors"]==1 and report["valid_age_samples"]==2
    assert not report["complete"] and report["count"]==1


def test_valid_trace_still_matches_peak_and_reports_complete(tmp_path):
    (tmp_path/"events.jsonl").write_text("")
    trace=PeakTrace()
    stream=Stream()
    for elapsed,stamp in ((.1,1_000_000_000),(.38,1_280_000_000)):
        stream.frame(elapsed,stamp,stamp+10_000_000,{})
        trace.update(elapsed,10,stamp)
    worst,report=finalize_obstacle_trace(trace,stream,.5,tmp_path)
    assert report["complete"] and report["count"]==1
    assert worst["worst"]["peak_ms"]==pytest.approx(290)


def test_startup_profile_guard_rejects_runtime_changes():
    callbacks=[]
    node=SimpleNamespace(add_on_set_parameters_callback=callbacks.append)
    with patch.dict("sys.modules",{"rcl_interfaces.msg":SimpleNamespace(SetParametersResult=SimpleNamespace)}):
        protect_startup_profile(node,("band_schedstat_every",))
    check=callbacks[0]
    for name in ("vision_v0417","vision_v0416","vision_v049","band_schedstat_every"):
        result=check([SimpleNamespace(name=name,value=True)])
        assert not result.successful and "restart" in result.reason
    assert check([SimpleNamespace(name="gamma",value=1.1)]).successful

def test_alternating_stale_frames_do_not_starve_viable_frames():
    b = ObstacleWorkBudget()
    b.observe(.3, .2)
    for i in range(30):
        if i % 2:
            old = b.reserve()
            assert not b.admit(.21, .2, i/30)
            assert b.reserve() == old
        elif b.admit(.14, .2, i/30):
            break
    else:
        pytest.fail("viable frames remain blocked after outlier")
