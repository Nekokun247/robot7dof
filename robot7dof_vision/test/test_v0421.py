"""T28 deterministic regressions. Synthetic measurements in camera metres."""
from pathlib import Path
import runpy

import numpy as np
import pytest

from robot7dof_vision.depth_budget import FastSerialPolicy
from robot7dof_vision.obstacles import Tracker
from robot7dof_vision.preprocess import BandedDepthFilter

here = Path(__file__).parent
fixtures = runpy.run_path(str(here / 'test_v0419.py'))
sample, mask = fixtures['sample'], fixtures['mask']


def test_launch():
    launch = runpy.run_path(str(here / 'test_v046.py'))['LaunchTests']().launch
    kw = {f'vision_v04{i}': 'true' for i in range(9, 20)}
    kw.update(dynamic_obstacles='true', vision_v0421='true')
    with pytest.raises(RuntimeError, match='requires vision_v0420'):
        launch(**kw)
    nodes = launch(**kw, vision_v0420='true')
    for name in ('depth_pipeline', 'obstacle_detector', 'yolo_detector', 'color_enhance'):
        enabled = any(isinstance(p, dict) and p.get('vision_v0421')
                      for p in nodes[name]['parameters'])
        assert enabled == (name in ('depth_pipeline', 'obstacle_detector'))


@pytest.mark.parametrize('pressure,queue,age,ok', [
    (3,19.33,.05924,True), (2,1,.05,False), (3,34,.06,False),
    (3,0,.103,False), (3,0,-.01,False), (3,float('nan'),.05,False),
    (3,1,None,False), (3,1,float('nan'),False)])
def test_trial(pressure, queue, age, ok):
    policy = FastSerialPolicy(adaptive=True)
    policy.observe(False, 10.87, 35.08)
    assert policy.choose(pressure, queue, age) == ok
    assert not policy.choose(3, 1, .01)


def test_dense_and_failed_trials():
    p = FastSerialPolicy(adaptive=True)
    p.observe(False, 19, 60)
    assert not p.choose(3, 1, .01)
    p.observe(True, 10, 22)
    for _ in range(30):
        assert not p.choose(3, 1, .01)
        p.observe(False, 8, 35)
    p.observe(False, 8, 35)
    p.dropped()
    assert not p.choose(3, 1, .01)


def test_join_measurement_preserves_history():
    a, b = BandedDepthFilter(bands=2), BandedDepthFilter(bands=2)
    a.direct_mm = b.direct_mm = b.measure_work = b.trace_join = True
    rng = np.random.default_rng(421)
    for serial in (False, True, False, False):
        d = rng.integers(620, 700, (81,121), dtype=np.uint16)
        m = {}
        np.testing.assert_array_equal(a.apply_mm(d), b.apply_mm(d, metrics=m, serial=serial))
        assert ('band_join_offcpu_ms' in m) != serial
        if not serial:
            assert 0 <= m['band_join_offcpu_ms'] <= m['band_join_ms']


def simulate(xs, adaptive=True):
    tr = Tracker(default_dt=1/30, confirm=3, confirm_moving=2, reassociate=True,
                 robust=True, efficient=True, coherent=True, reliable=True,
                 recovery=True, guarded=True, adaptive=adaptive)
    velocities = []
    for i,x in enumerate(xs):
        tr.update([] if x is None else [sample(x)], i/30, mask)
        t = tr.tracks[0]
        assert t['p00']*t['p11'] >= t['p01']**2 - 1e-12
        velocities.append(t['v'][0])
    return tr, velocities


def test_full_view_outlier_and_return():
    xs = [.004*i for i in range(12)] + [.015,.053,.057,.061,.065,.069]
    tr,v = simulate(xs)
    assert len(tr.tracks) == 1 and len(simulate(xs,False)[0].tracks) > 1
    assert abs(v[12]) <= .181 and v[-1] == pytest.approx(.12, abs=.02)


def test_true_reversal():
    _, v = simulate([.015*i for i in range(12)] + [.165-.015*i for i in range(1,10)])
    assert v[11] > .4 and v[13] < -.35 and v[-1] < -.4


def test_full_view_stop_with_gap():
    xs = [.026*i for i in range(12)] + [None,None,.287]
    tr, v = simulate(xs)
    assert len(tr.tracks) == 1 and tr.tracks[0]['source'] == 'reacquired'
    assert v[-1] == 0 and len(simulate(xs,False)[0].tracks) == 2


@pytest.mark.parametrize('case', ['multiple', 'shape', 'mask', 'late'])
def test_recovery_rejects_ambiguous_stops(case):
    tr, _ = simulate([.026*i for i in range(12)] + [None,None])
    boxes = [sample(.287, 120. if case == 'shape' else 60.)]
    if case == 'multiple':
        boxes.append(sample(.288))
    tr.update(boxes, .6 if case == 'late' else 14/30, None if case == 'mask' else mask)
    assert all(t.get('source') != 'reacquired' for t in tr.tracks)


def test_pressure_before_tracking_preserves_deadline():
    from importlib.util import module_from_spec, spec_from_file_location
    from types import SimpleNamespace as NS
    from unittest.mock import MagicMock, patch
    from robot7dof_vision.depth_budget import ObstacleWorkBudget
    names = ('rclpy', 'rclpy.duration', 'rclpy.node', 'rclpy.qos', 'rclpy.time',
             'geometry_msgs.msg', 'sensor_msgs.msg', 'std_msgs.msg', 'visualization_msgs.msg')
    modules = {name: MagicMock() for name in names}
    modules['rclpy.node'].Node = object
    spec = spec_from_file_location('robot7dof_vision._test_t28',
                                   here.parent/'robot7dof_vision'/'obstacle_detector.py')
    mod = module_from_spec(spec)
    with patch.dict('sys.modules', modules):
        spec.loader.exec_module(mod)
    clock = NS(nanoseconds=100_120_000_000)
    node = NS(v0417=True, v0421=True, capture_max_age_s=.2, _work_budget=ObstacleWorkBudget(),
              get_clock=lambda: NS(now=lambda: clock), perf=MagicMock(), notify_pressure=MagicMock())
    header = NS(stamp=NS(sec=100, nanosec=0))
    admit = mod.ObstacleDetectorNode._deadline_admit
    assert admit(node, header)
    node.notify_pressure.assert_called_once_with(header, 0., reserve=node._work_budget.reserve())
    clock.nanoseconds += 65_000_000
    assert not admit(node, header, tail=True)
    assert node.perf.decision.call_args.args[1] == 'obstacle_track_budget_skip'
