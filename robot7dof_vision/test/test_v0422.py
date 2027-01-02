"""T29 focused lifecycle and Fast cadence tests, entirely ROS independent."""
from pathlib import Path
import runpy

import numpy as np
import pytest

from robot7dof_vision.depth_budget import DepthBudget
from robot7dof_vision.frame_schedule import CaptureRateGate
from robot7dof_vision.obstacles import Tracker
from robot7dof_vision.vision_diagnostics import Tracks

fixtures = runpy.run_path(str(Path(__file__).with_name('test_v0418.py')))
sample, mask = fixtures['sample'], fixtures['mask']


def tracker(on=True, **kwargs):
    return Tracker(confirm=3, confirm_moving=2, default_dt=1/30,
                   reassociate=True, robust=True, efficient=True, coherent=True,
                   reliable=True, recovery=True, guarded=True, adaptive=True,
                   lifecycle=on, **kwargs)


def test_launch_opt_in():
    launch = runpy.run_path(str(Path(__file__).with_name('test_v046.py')))['LaunchTests']().launch
    kw = {f'vision_v04{i}': 'true' for i in range(9, 21)}
    kw.update(dynamic_obstacles='true', vision_v0422='true')
    with pytest.raises(RuntimeError, match='requires vision_v0421'):
        launch(**kw)
    nodes = launch(**kw, vision_v0421='true')
    for name, node in nodes.items():
        enabled = any(isinstance(p, dict) and p.get('vision_v0422') for p in node.get('parameters', []))
        assert enabled == (name in ('depth_pipeline', 'obstacle_detector'))


def test_interrupted_hits_never_confirm():
    old, new = tracker(False), tracker()
    for i in range(12):
        obs = [sample()] if i % 2 == 0 else []
        legacy = old.update(obs, i/30, mask)
        assert not new.update(obs, i/30, mask)
    assert legacy
    for i in range(12, 15):
        out = new.update([sample()], i/30, mask)
        assert bool(out) == (i == 14)


def test_duplicate_and_gap_not_confirmation():
    tr = tracker()
    assert not tr.update([sample()], .01, mask)
    for stamp in (.01, .009, .2, .24):
        assert not tr.update([sample()], stamp, mask)
    assert tr.update([sample()], .28, mask)


def test_confirmed_moving_latches_through_stop_and_miss():
    tr = tracker()
    out = None
    for i, x in enumerate([0., .026]):
        out = tr.update([sample(x)], i/30, mask)
    assert out and tr.tracks[0]['confirmed']
    oid = out[0][0]
    for i in range(2, 6):
        out = tr.update([], i/30, mask)
        assert out and out[0][0] == oid
    assert not tr.tracks[0]['moving']


def test_verified_occlusion_and_real_removal_no_retired_identity():
    tr = tracker()
    full = np.ones_like(mask)
    empty = lambda sl: full[sl]
    unknown = lambda sl: mask[sl]
    for i in range(10):
        out = tr.update([sample()], i*.04, mask, unknown)
    oid = out[0][0]
    assert tr._verified(tr.tracks[0])
    for i in range(10, 15):
        out = tr.update([], i*.04, full, empty)
        assert out and out[0][0] == oid and out[0][1].occluded
    assert tr.update([], .60, mask, empty)
    assert not tr.update([], .64, mask, empty)
    assert tr.clear_expired == 1 and not tr._retired
    for i in range(17, 20):
        out = tr.update([sample()], i*.04, mask, unknown)
    assert out and out[0][0] != oid


def test_unknown_depth_is_not_empty_and_mask_reset_breaks_streak():
    tr = tracker()
    for i in range(2):
        assert not tr.update([sample()], i*.04, mask)
    tr.reset_free()
    assert not tr.update([sample()], .08, mask)
    for stamp in (.12,.16):
        out = tr.update([sample()], stamp, mask)
    assert out
    assert tr.update([], .20, None, lambda sl: np.ones_like(mask)[sl])
    assert tr.update([], .24, mask, lambda sl: mask[sl])


def test_cadence_advisory_never_charges_phase_or_indefinitely_defers():
    gate = CaptureRateGate(adaptive=True)
    assert gate.check(1., 10., 8, max_wait_s=.25, defer=True) is None
    assert gate.check(1.13, 10.13, 8, max_wait_s=.25, defer=True) == 'hd_fast_stall_skip'
    assert gate.last_admitted == 10.
    assert gate.check(1.13, 10.14, 8, max_wait_s=.25, defer=True) == 'duplicate_skip'
    assert gate.check(1.22, 10.22, 4, max_wait_s=.25, defer=True) is not None
    assert gate.check(1.26, 10.26, 4, max_wait_s=.25, defer=True) is None
    assert gate.check(1.30, 10.30, 4, max_wait_s=.25, defer=False) == 'rate_skip'


def test_fast_stall_active_only():
    b = DepthBudget(*([True]*14), lifecycle=True)
    assert not b.hd_stall(1.)
    b.last, b.last_output = 1.04, 1.
    assert not b.hd_stall(1.046)
    b.warning_until = 1.07
    assert b.hd_stall(1.046)
    assert b.hd_stall(1.068)
    assert not b.hd_stall(1.1)


def test_state_transition_diagnostics():
    diag = Tracks()
    def obj(moving, v):
        return dict(id=1, is_moving=moving, occluded=False, vel_world_mps=[v,0.,0.])
    for t, moving, v in [(1.,False,0.),(1.03,True,.6),(1.06,True,.7),(1.09,False,0.)]:
        diag.observe([obj(moving,v)],t)
    result = diag.summary()
    assert result['published_unique_ids'] == 1
    assert result['state_transition_pairs'] == 2
    assert result['max_transition_step_mps'] == pytest.approx(.7)
    assert result['max_velocity_step_mps'] == pytest.approx(.1)


def test_confirmed_shape_change_does_not_drop_measurement():
    tr = tracker()
    for i in range(6):
        out = tr.update([sample()], i*.04, mask)
    oid = out[0][0]
    # Sole changed measurement is not vetoed by the association preference.
    out = tr.update([sample(h=100.)], .24, mask)
    assert out and out[0][0] == oid
    assert tr.tracks[0]['source'] == 'shape_break'
    assert tr.tracks[0]['hit_streak'] == 1


def test_clear_baseline_not_lost_during_unverified_miss():
    tr = tracker(free_s=1.)
    # A hollow object's own box can contain mostly visible background.
    for i in range(3):
        tr.update([sample()], i*.04, mask)
    tr.tracks[0]['empty_baseline'] = .9
    assert not tr._verified(tr.tracks[0])
    for i in range(3, 5):
        out = tr.update([], i*.04, mask, lambda sl: np.ones_like(mask)[sl])
        assert out
    assert not tr.clear_expired


def test_legacy_gate_unchanged_and_reset_on_epoch():
    gate = CaptureRateGate(adaptive=True)
    assert gate.check(10., 1., 8, max_wait_s=.25) is None
    assert gate.check(10.14, 1.14, 8, max_wait_s=.25, defer=True) == 'hd_fast_stall_skip'
    assert gate.check(1., 1.17, 8, max_wait_s=.25, defer=True) is None
    assert not gate.deferred
    assert gate.check(1.03, 1.20, 8, max_wait_s=.25) == 'rate_skip'


def test_diagnostics_ignore_ambiguous_id():
    d = Tracks()
    one = dict(id=1, is_moving=False, occluded=False, vel_world_mps=[0.,0.,0.])
    two = dict(one, is_moving=True, vel_world_mps=[.5,0.,0.])
    d.observe([one], 1.)
    d.observe([two, dict(one, occluded=True)], 1.03)
    d.observe([two], 1.06)
    assert not d.summary()['state_transition_pairs']


def test_interrupted_tentative_restart_drops_inherited_motion():
    tr = tracker()
    assert not tr.update([sample()], 0., mask)
    assert not tr.update([], .033, mask)
    assert not tr.update([sample(.025)], .066, mask)
    t = tr.tracks[0]
    assert t['source'] == 'tentative_reacquired'
    assert not t['moving'] and not np.any(t['v'])
    assert t['hit_streak'] == 1
    assert t['p_raw'] == pytest.approx(t['p'])
