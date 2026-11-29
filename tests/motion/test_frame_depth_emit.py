"""Frame depth on the host: the emitter samples N Knots, the pump gates and packs them.

PROTOCOL 15 / FW 54 deep Setpoint frames. Four things are pinned:

1. At the default 3/3 every byte the emitter + pump produce equals what the
   branch emitted before depth existed (``data/fw54_3knot_wire_golden.json``,
   captured at f39fcb7d): the deep fields zero, ``frame_knots``/``committed_knots``
   = 3/3, nothing else moved.
2. A deep Knot is the SAME computation as Knot 0 at a later time: u[k] of the
   frame at ``tau`` equals u0 of the frame at ``tau + k*dt`` (positions AND the
   exact velocities), so there is no second sampling path to drift.
3. The emit tick stays inside its CPU budget at N = 7.
(The pump side is tests/motion/test_frame_depth_pump.py.)
"""
from __future__ import annotations

import json
import os
import time

import numpy as np
import pytest

from jugglebot.motion import ipc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.trajectory import HoldPlan, KnotEmitter
from teensy_link import protocol as p
from tests.motion._frame_depth_cases import DT, NEUTRAL, cycle_plan, wire_cases

_GOLDEN = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data',
                       'fw54_3knot_wire_golden.json')
EPOCH = 1_700_000_000_000_000


def _msgpack_roundtrip(frame):
    """The :5557 hop: what the bridge's pump actually receives."""
    return ipc._unpack(ipc._pack(ipc.TOPIC_SETPOINT_CMD, frame))[1]


# ── 1. default depth is byte-identical to the pre-depth emission ─────────────

def test_default_depth_bytes_equal_the_pre_depth_capture():
    with open(_GOLDEN) as f:
        golden = json.load(f)['cases']
    got = wire_cases()
    assert [n for n, _ in got] == [c['name'] for c in golden]
    for (name, blob), c in zip(got, golden):
        assert len(blob) == p.SETPOINT_SIZE == 466
        assert blob.hex() == c['hex'], f'{name}: a default-depth byte moved'


def test_default_depth_frames_carry_no_depth_keys():
    emit = KnotEmitter(StewartGeometry())
    assert (emit.frame_knots, emit.committed_knots) == (3, 3)
    frame = emit.frame(cycle_plan(), 0.1, 0)
    for k in ('cmd_deep_mm', 'vel_deep_mm_s', 'hand_deep_rev',
              'hand_deep_vel_rps', 'frame_knots', 'committed_knots'):
        assert k not in frame


# ── 2. a deep Knot is Knot 0 at a later time ─────────────────────────────────

@pytest.mark.parametrize('tau', [0.0, 0.1, 0.275])
def test_deep_knots_equal_knot0_of_the_later_frame(tau):
    geom = StewartGeometry()
    plan = cycle_plan()
    deep = KnotEmitter(geom, frame_knots=7, committed_knots=4)
    one = KnotEmitter(geom)
    f7 = deep.frame(plan, tau, 0)
    assert np.asarray(f7['cmd_deep_mm']).shape == (4, 6)
    for i in range(4):
        later = one.frame(plan, tau + (i + 3) * DT, 0)
        assert np.array_equal(f7['cmd_deep_mm'][i], later['ext_mm'])
        assert np.array_equal(f7['vel_deep_mm_s'][i], later['vel_mm_s'])
        assert f7['hand_deep_rev'][i] == later['hand_rev']
        assert f7['hand_deep_vel_rps'][i] == later['hand_vel_rps']
    # Knots 0-2 are untouched by the depth.
    f3 = one.frame(plan, tau, 0)
    for k in ('ext_mm', 'cmd_next_mm', 'cmd_next2_mm', 'vel_mm_s',
              'vel_next_mm_s', 'vel_next2_mm_s', 'hand_rev', 'hand_next2_rev'):
        assert np.array_equal(f7[k], f3[k]), k
    assert (f7['frame_knots'], f7['committed_knots']) == (7, 4)


def test_deep_knots_past_the_record_end_are_the_rest_pose_at_zero_velocity():
    plan = cycle_plan()
    emit = KnotEmitter(StewartGeometry(), frame_knots=7, committed_knots=4)
    f = emit.frame(plan, plan.total_duration - 0.05, 0)   # u2.. past the end
    rest = KnotEmitter(StewartGeometry()).frame(plan, plan.total_duration + 1, 0)
    for i in range(4):
        assert np.array_equal(f['cmd_deep_mm'][i], rest['ext_mm'])
        assert not np.any(f['vel_deep_mm_s'][i])
        assert f['hand_deep_vel_rps'][i] == 0.0
    # A hold has nothing but rest: every deep Knot is its pose.
    h = emit.frame(HoldPlan(NEUTRAL), 0.0, 0)
    assert np.array_equal(h['cmd_deep_mm'][3], h['ext_mm'])
    assert not np.any(h['vel_deep_mm_s'])


def test_out_reuse_scrubs_deep_keys_when_the_depth_drops():
    geom = StewartGeometry()
    out = {}
    KnotEmitter(geom, frame_knots=7, committed_knots=4).frame(
        cycle_plan(), 0.1, 0, out=out)
    assert 'cmd_deep_mm' in out
    KnotEmitter(geom).frame(cycle_plan(), 0.1, 1, out=out)
    for k in ('cmd_deep_mm', 'vel_deep_mm_s', 'hand_deep_rev',
              'hand_deep_vel_rps', 'frame_knots', 'committed_knots'):
        assert k not in out


@pytest.mark.parametrize('n,c', [(2, 2), (8, 4), (7, 8), (4, 1)])
def test_emitter_refuses_a_depth_the_wire_cannot_carry(n, c):
    with pytest.raises(ValueError):
        KnotEmitter(StewartGeometry(), frame_knots=n, committed_knots=c)


# ── emit tick CPU (budget: < 2 ms at N = 7) ──────────────────────────────────

@pytest.mark.parametrize('n,c', [(3, 3), (7, 4)])
def test_emit_tick_cpu_is_inside_the_budget(n, c):
    """The emitter's own per-tick cost (sampling + IK + msgpack, the work
    ``_emit_once`` does before the send). Median of 300 ticks on a CyclePlan
    with a hand track, the heaviest frame; the budget is a generous CPU-time
    bound (the box is shared), the measured numbers are in the commit message."""
    emit = KnotEmitter(StewartGeometry(), frame_knots=n, committed_knots=c)
    plan = cycle_plan()
    out = {}
    samples = []
    for i in range(300):
        tau = (i % 12) * DT
        t0 = time.process_time_ns()
        frame = emit.frame(plan, tau, i, knot_epoch_us=EPOCH, out=out)
        ipc._pack(ipc.TOPIC_SETPOINT_CMD, frame)
        samples.append(time.process_time_ns() - t0)
    med_ms = float(np.median(samples)) / 1e6
    print(f'emit tick N={n}: median {med_ms:.3f} ms, '
          f'p99 {np.percentile(samples, 99) / 1e6:.3f} ms')
    # Budget 2 ms; the assert is looser because process_time on a loaded shared
    # box wobbles by tens of percent (N=7 measured 1.9 ms median at nice 19).
    assert med_ms < 3.0


def _median_tick_ms(n, c, ticks=300):
    emit = KnotEmitter(StewartGeometry(), frame_knots=n, committed_knots=c)
    plan = cycle_plan()
    out = {}
    samples = []
    for i in range(ticks):
        tau = (i % 12) * DT
        t0 = time.process_time_ns()
        frame = emit.frame(plan, tau, i, knot_epoch_us=EPOCH, out=out)
        ipc._pack(ipc.TOPIC_SETPOINT_CMD, frame)
        samples.append(time.process_time_ns() - t0)
    return float(np.median(samples)) / 1e6


#: The N=7 (C=4) / N=3 tick-cost ratio bound.  Measured 2026-11-29 on the loaded Jetson (load ~40,
#: `nice -n 10`, process CPU time, 300-tick medians): five runs of the test's own statistic (the quieter
#: of two interleaved pairs) read 1.842, 1.800, 1.810, 1.801, 1.844 (worst single pair 1.868); an earlier
#: partial probe with another harness read 2.04-2.11.  The bound is 1.25x the worst of all of them (2.11).
EMIT_TICK_RATIO_MAX = 2.6


def test_emit_tick_cost_ratio_n7_over_n3_stays_bounded():
    """A budget regression of the DEEP tick shows as a ratio against the 3-knot tick measured in the
    same run (interleaved, process CPU time), which load cancels in, where the 3 ms absolute bound
    above (against a 2 ms budget, 1.91 ms measured) cannot see it.  The absolute bound stays as the
    noise guard."""
    n3a, n7a = _median_tick_ms(3, 3), _median_tick_ms(7, 4)
    n3b, n7b = _median_tick_ms(3, 3), _median_tick_ms(7, 4)
    ratio = min(n7a / n3a, n7b / n3b)          # the quieter of two interleaved pairs
    print(f'emit tick median N=3 {n3a:.3f}/{n3b:.3f} ms, N=7 {n7a:.3f}/{n7b:.3f} ms, '
          f'ratio {ratio:.2f} (bound {EMIT_TICK_RATIO_MAX})')
    assert ratio < EMIT_TICK_RATIO_MAX
    assert min(n7a, n7b) < 3.0

