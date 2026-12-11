"""The emitter's catch-up overrun rule (`emit_catch_up`, emitter-process.md Phase E0, 2026-12-11).

The REAL `TrajectoryNode._emitter_loop` runs on an injected clock (no wall-clock sleep: the
fake stop event's `wait` advances the clock), with `_emit_once` replaced by a recorder that
advances the clock by a scripted tick duration.  Pinned:

* flag OFF is the shipped skip rule, grid index for grid index (a literal sequence worked by
  hand from the pre-change loop: an overrun waits for `ceil(now)`, the overdue instants are
  never emitted);
* flag ON emits the NEWEST grid instant that has arrived at once (`floor(now)`), never one
  still ahead (BUG-110), stamps strictly increasing and on the grid, at most one overdue
  frame per overrun (the bound), and a catch-up is counted, never reported as a clean tick.

The twin check that decided the rule is tests/firmware/test_emit_catch_up_m4.py."""

from __future__ import annotations

import os

import pytest

from jugglebot import emit_tick_instruments as eti
from jugglebot import hardware_config as hw
from jugglebot import trajectory_node as tn
from jugglebot.motion.skills import solver_worker as sw

DT = float(hw.JB_TRAJ_KNOT_DT_S)
K0 = 40_000                                    # first grid index (clock origin, any large k)


class _Clock:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


class _Stop:
    """`threading.Event` stand-in whose wait advances the fake clock."""

    def __init__(self, clock):
        self.clock, self._set = clock, False

    def is_set(self):
        return self._set

    def set(self):
        self._set = True

    def clear(self):
        self._set = False

    def wait(self, dt):
        assert dt > 0
        self.clock.t += dt
        return self._set


class _NullPub:
    def send(self, frame):
        pass

    def close(self):
        pass


def _node(monkeypatch, catch_up):
    orig = tn.TrajectoryNode.declare_parameter

    def declare(self, name, default_value=None, *a, **kw):
        if name == 'emit_catch_up' and catch_up is not None:
            default_value = catch_up
        return orig(self, name, default_value, *a, **kw)
    monkeypatch.setattr(tn.TrajectoryNode, 'declare_parameter', declare)
    return tn.TrajectoryNode(start_emitter=False, command_pub_factory=_NullPub,
                             segment_solver=sw.InProcessSegmentSolver())


def _run(monkeypatch, catch_up, durations_ms, ti=None):
    """Run the loop for len(durations_ms) ticks; return [(grid index, wake - t_k in ms)]."""
    node = _node(monkeypatch, catch_up)
    clock = _Clock(K0 * DT)                    # starts ON grid index K0 (the loop runs its first tick at once)
    monkeypatch.setattr(tn.time, 'perf_counter', clock)
    node._emit_stop = _Stop(clock)
    node._tick_ins = ti
    out = []
    script = list(durations_ms)

    def emit_once(t_k, *, wake=None):
        out.append((t_k, wake))
        assert wake >= t_k - 1e-9, 'a frame was emitted before its grid instant'
        clock.t += script.pop(0) * 1e-3
        if not script:
            node._emit_stop.set()
    node._emit_once = emit_once
    node._emitter_loop()
    return node, [(int(round(t / DT)) - K0, (w - t) * 1e3) for t, w in out]


SEQ = [4, 45, 4, 60, 4, 120, 4, 30, 4, 20, 4]


def test_default_is_off_in_node_and_launch():
    node = tn.TrajectoryNode(start_emitter=False, segment_solver=sw.InProcessSegmentSolver())
    assert node._emit_catch_up is False
    launch = os.path.join(os.path.dirname(tn.__file__), '..', 'launch', 'jugglebot_launch.py')
    if not os.path.exists(launch):                      # source tree layout
        launch = os.path.join(os.path.dirname(__file__), '..', '..', 'ros_ws', 'src', 'jugglebot',
                              'launch', 'jugglebot_launch.py')
    text = open(launch).read()
    assert "'emit_catch_up', default_value='false'" in text
    assert "'emit_catch_up': PythonExpression" in text


def test_flag_off_is_the_shipped_skip_rule(monkeypatch):
    _, ev = _run(monkeypatch, False, SEQ)
    # worked by hand from the pre-change loop: 45 ms ends at +70 -> ceil 75 (index 3); 60 ms
    # ends at 160 -> 175 (7); 120 ms ends at 320 -> 325 (13); 30 ms ends at 380 -> 400 (16)
    assert [k for k, _ in ev] == [0, 1, 3, 4, 7, 8, 13, 14, 16, 17, 18]
    assert all(abs(late) < 1e-6 for _, late in ev)      # every tick woken ON its grid instant


def test_flag_on_sends_the_newest_overdue_instant_at_once(monkeypatch):
    node, ev = _run(monkeypatch, True, SEQ)
    assert [k for k, _ in ev] == [0, 1, 2, 3, 5, 6, 10, 11, 12, 13, 14]
    late = [round(x, 6) for _, x in ev]
    # 45 ms tick ends at +70: index 2 (50 ms) goes out 20 ms late; 60 ms -> 135: ONLY index 5
    # (125), 10 ms late, index 4 dropped; 120 ms -> 270: ONLY index 10 (250), 20 ms late, 7..9
    # dropped (the bound: one overdue frame per overrun); 30 ms -> 305: index 12 (300) 5 ms late.
    # Every other tick is on its grid instant.
    assert late == [0.0, 0.0, 20.0, 0.0, 10.0, 0.0, 20.0, 0.0, 5.0, 0.0, 0.0]
    assert node._emit_catch_ups == 4


@pytest.mark.parametrize('delay_ms', [5, 20, 30, 45, 60, 120])
@pytest.mark.parametrize('catch_up', [False, True])
def test_one_delayed_tick_invariants(monkeypatch, delay_ms, catch_up):
    _, ev = _run(monkeypatch, catch_up, [3, 3, delay_ms, 3, 3, 3])
    ks = [k for k, _ in ev]
    assert all(b > a for a, b in zip(ks, ks[1:]))        # strictly increasing, on the grid
    assert all(0.0 - 1e-6 <= late < DT * 1e3 for _, late in ev)   # never early, late < one Knot
    end = 2 * DT * 1e3 + delay_ms                        # the delayed tick (index 2) ends here, ms
    nxt = ks[3]
    if delay_ms < DT * 1e3:                              # no overrun: both rules identical
        assert nxt == 3 and abs(ev[3][1]) < 1e-6
    elif catch_up:                                       # newest arrived instant, at once
        assert nxt == int(end // (DT * 1e3)) and abs(ev[3][1] - (end - nxt * DT * 1e3)) < 1e-6
        assert sum(1 for _, late in ev if late > 1e-6) == 1     # ONE late frame per overrun
    else:                                                # skip: the next instant still ahead
        assert nxt == -(-int(end) // int(DT * 1e3)) and abs(ev[3][1]) < 1e-6


def test_catch_up_deadline_arithmetic():
    k = 1000
    nd = (k + 1) * DT
    assert tn._catch_up_deadline(nd, nd, DT) == nd                       # exactly due
    assert abs(tn._catch_up_deadline(nd, nd + 0.0249, DT) - nd) < 1e-12   # not yet the next
    assert abs(tn._catch_up_deadline(nd, nd + 0.0251, DT) - (k + 2) * DT) < 1e-12
    assert abs(tn._catch_up_deadline(nd, nd + 0.120, DT) - (k + 5) * DT) < 1e-12
    for t in (nd + 0.003, nd + 0.07, nd + 1.234):
        assert tn._catch_up_deadline(nd, t, DT) <= t + 1e-9                # never ahead
    # float noise: a deadline accumulated past the exact node keeps that node
    assert tn._catch_up_deadline(nd + 1e-13, nd + 0.001, DT) == nd + 1e-13
    assert tn._floor_to_grid(3 * DT, DT) == pytest.approx(3 * DT)


def test_catch_up_is_counted_by_the_instruments_and_warned(monkeypatch):
    ti = eti.EmitTickInstruments(schedstat_path='/nonexistent')
    node, _ = _run(monkeypatch, True, [4, 45, 4, 4], ti=ti)
    win = ti.drain_window()
    assert win[eti.W_CATCHUP] == 1
    assert win[eti.W_LATE] >= 19.9                       # the caught-up tick reads late, not clean
    assert 'catch-ups 1' in eti.format_window(win)
    assert 'catch-ups' not in eti.format_window([0.0] * eti._N)
    lines = []
    node.get_logger().warning = lambda m, *a, **k: lines.append(str(m))
    node._publish_status()
    assert any('emitter caught up 1 overdue grid frame' in m for m in lines)
    lines.clear()
    node._publish_status()                               # nothing new: no repeat
    assert not any('caught up' in m for m in lines)
