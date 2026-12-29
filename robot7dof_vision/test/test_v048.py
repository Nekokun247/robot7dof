import json
import numpy as np
import pytest
from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.vision_diagnostics import Tracks
from robot7dof_vision.driver_trace import compare_depth


@pytest.mark.parametrize("bands", [1,2,3])
@pytest.mark.parametrize("holes", [0., .035, .40])
def test_equal(bands, holes):
    spatial = pytest.importorskip("robot7dof_vision._spatial")
    from robot7dof_vision.preprocess import BandedDepthFilter
    rng = np.random.default_rng(48)
    a,b = [BandedDepthFilter(bands=bands) for _ in range(2)]
    b.spatial = spatial
    for i in range(15):
        shape = (83,109) if i < 10 else (95,133)
        d = rng.integers(648,653,shape,dtype=np.uint16)
        d[15:65,30:36] = 450+i
        d[rng.random(shape)<holes] = 0
        d[1:4,0:2] = 65535
        d[10,10] = 800
        if i == 5:
            for f in (a,b):
                f.p.fill_ksize = 3
                f.p.inv_offset = .077
                f.p.flying_rel = .025
                f.sync_params()
        if i == 8:
            a.reset()
            b.reset()
        np.testing.assert_array_equal(a.apply_mm(d), b.apply_mm(d))
        assert a.last_stats == b.last_stats


def test_buffers():
    m = pytest.importorskip("robot7dof_vision._spatial")
    d = np.zeros((8,8),np.uint16)
    with pytest.raises(ValueError):
        m.fill(d,8,9,3,.5,10)
    with pytest.raises(ValueError):
        m.clean(d,d,d,8,8)
    with pytest.raises(ValueError):
        m.fill(d,8,8,5,float('nan'),10)


def test_mixed_pressure_and_recovery():
    b = DepthBudget(True,True)
    for i in range(161):
        b.observe(i/25,i+1,True,.015)
        b.published(.09 if i%3==0 else .04)
    assert b.level == 3
    for i in range(161,270):
        b.observe(i/25,i+1,True,.015)
        b.published(.04)
    assert b.level == 2


def test_slow_source_alone():
    b = DepthBudget(True,True)
    for i in range(100):
        b.observe(i/10,i+1,True,.015)
        b.published(.04)
    assert b.level == 0
    for i in range(100,130):
        b.observe(i/10,i+1,True,.015)
        if i%2: b.overwritten()
        else: b.published(.04)
    assert b.level == 1


def test_tracks():
    t = Tracks()
    x = dict(id=5,is_moving=True,vel_world_mps=[.1,0,0])
    t.observe([x],1.)
    t.observe([dict(x,vel_world_mps=[.3,0,0])],1.05)
    t.observe([],1.1)
    t.observe([x,dict(x,id=6),dict(x,id=7,occluded=True)],1.15)
    assert t.summary()["max_velocity_step_mps"] == pytest.approx(.2)
    assert t.summary()["single_frame_ids"] == 1
    assert t.summary()["adjacent_pairs"] == 1


def test_driver_alignment(tmp_path):
    csv = tmp_path/"trace.csv"
    events = tmp_path/"events.jsonl"
    csv.write_text("depth_sdk_frame_index,depth_system_ts_sec,depth_arrival_to_publish_steady_us\n"
                   "1,1,20\n2,2,20\n3,2.5,30\n5,3,\n6,4,30\n")
    events.write_text("".join(json.dumps(dict(source="/depth_pipeline",data=dict(
        session="a",counts=dict(input=i),ingress=dict(ros_now_ns=i*10**9,
        use_sim_time=False,monotonic_s=i))))+"\n" for i in [2,3]))
    r = compare_depth(csv,events)
    assert (r["sdk_rows_hz"],r["raw_callback_hz"],r["sdk_missing_indices"]) == (2,1,1)
    csv.write_text(csv.read_text().replace("6,4,30","6,2.9,30").replace("5,3,","5,2.7,"))
    with pytest.raises(ValueError):
        compare_depth(csv,events)


def test_frozen_stamps_block_window_recovery():
    b = DepthBudget(True,True)
    for i in range(140):
        b.observe(i/25,1,True,.01)
        b.published(.02)
    assert b.level == 3 and b.cool == 0


def test_depth_rates_independent_of_output():
    from robot7dof_vision.vision_diagnostics import depth_rates
    from robot7dof_vision.vision_benchmark import Stream
    h = Stream()
    h.sample("callback_interval_ms", 40.)
    rates = depth_rates({"/depth_pipeline":h},{"/depth_filter_fast":{"window_hz":20}})
    assert rates["raw_active_hz"] == 25 and rates["/depth_filter_fast"] == 20
    assert depth_rates({}, {})["raw_active_hz"] is None
