"""Emitter tick instruments and the emitter stall watchdog in trajectory_node
(2026-12-11): parameter plumbing, the heartbeat semantics, the wake-gap WARN
suffix and the throttled slow-tick line.  ROS 2 is mocked by tests/ros/conftest.py;
the arithmetic is pinned in tests/motion/test_emit_tick_instruments.py."""

from __future__ import annotations

import threading
import time

from jugglebot import emit_tick_instruments as eti
from jugglebot import trajectory_node as tn
from jugglebot.motion.skills import solver_worker as sw


def _params(monkeypatch, overrides):
    orig = tn.TrajectoryNode.declare_parameter

    def declare(self, name, default_value=None, *a, **kw):
        if name in overrides:
            default_value = overrides[name]
        return orig(self, name, default_value, *a, **kw)
    monkeypatch.setattr(tn.TrajectoryNode, 'declare_parameter', declare)


def _node(**kw):
    return tn.TrajectoryNode(start_emitter=False,
                             segment_solver=sw.InProcessSegmentSolver(), **kw)


def test_defaults_instruments_on_watchdog_off():
    node = _node()
    assert isinstance(node._tick_ins, eti.EmitTickInstruments)
    assert node._stall_wd is None
    assert not any(t.name == 'stall_watchdog' for t in threading.enumerate())


def test_instruments_param_off_leaves_no_instrument_and_says_so(monkeypatch):
    _params(monkeypatch, {'emitter_tick_instruments': False})
    node = _node()
    assert node._tick_ins is None
    lines = []
    node.get_logger().warning = lambda m, *a, **k: lines.append(str(m))
    node._max_emit_gap_s = 0.09
    node._publish_status()
    assert 'emitter wake gap 90 ms' in lines[0] and 'tick instruments off' in lines[0]


def test_stall_watchdog_param_starts_with_30ms_default_and_stops_on_shutdown(
        monkeypatch, tmp_path):
    _params(monkeypatch, {'stall_watchdog': True, 'stall_watchdog_dir': str(tmp_path)})
    node = _node()
    wd = node._stall_wd
    assert wd is not None and wd.running
    assert abs(wd.timeout_s - 0.03) < 1e-9 and wd.out_dir == str(tmp_path)
    assert wd.tag == 'trajectory_node'
    node.on_shutdown()
    assert not wd.running


def test_heartbeat_is_overdue_seconds_not_period_age(monkeypatch):
    node = _node()
    assert node._emit_hb_age_s() is None                  # loop not running
    now = time.perf_counter()
    node._emit_hb = (False, now + 10.0)                   # asleep, due in 10 s
    assert node._emit_hb_age_s() == 0.0                   # a normal sleep reads 0
    node._emit_hb = (False, now - 0.040)                  # 40 ms past the grid instant
    assert node._emit_hb_age_s() >= 0.040
    node._emit_hb = (True, now - 0.035)                   # 35 ms into one tick
    assert node._emit_hb_age_s() >= 0.035


def test_wake_gap_warn_carries_window_maxima_and_keeps_its_prefix():
    node = _node()
    ti = node._tick_ins
    ti.begin(1.0, 1.004)
    ti.t_lock0, ti.t_lock1 = 1.004, 1.0065
    ti.end()
    lines = []
    node.get_logger().warning = lambda m, *a, **k: lines.append(str(m))
    node._max_emit_gap_s = 0.050
    node._publish_status()
    assert len(lines) == 1 and lines[0].startswith('emitter wake gap 50 ms')
    assert 'late 4.0 ms' in lines[0] and 'plan_lock wait 2.5 ms' in lines[0]
    node._publish_status()                                # window reset: no repeat
    assert len(lines) == 1


def test_slow_tick_line_is_one_throttled_info_line_with_all_fields():
    node = _node()
    ti = node._tick_ins
    ti.slow_ms = 1.0
    for k in range(3):
        ti.begin(float(k), float(k))
        ti._clock = lambda: float(k) + 0.0001
        ti.end()                                          # tiny: not slow
    for k in range(3):
        ti.begin(10.0 + k, 10.0 + k)
        ti._clock = lambda: 10.0 + k + 0.030              # 30 ms ticks
        ti.end()
    infos = []
    node.get_logger().info = lambda m, *a, **kw: infos.append(str(m))
    node._publish_status()
    slow = [m for m in infos if m.startswith('EMIT_SLOW_TICK')]
    assert len(slow) == 1 and 'slow_in_window=3' in slow[0]
    assert 'run_delay_tick_ms=' in slow[0] and 'send_to_end_ms=' in slow[0]
    ti.begin(20.0, 20.0)
    ti._clock = lambda: 20.03
    ti.end()
    node._publish_status()                                # inside the 1 s throttle
    assert len([m for m in infos if m.startswith('EMIT_SLOW_TICK')]) == 1


def test_emit_once_marks_the_lock_wait_and_send_instants():
    sent = []
    node = tn.TrajectoryNode(start_emitter=False, command_pub_factory=lambda: None,
                             segment_solver=sw.InProcessSegmentSolver())
    ti = node._tick_ins
    ti.begin(5.0, 5.0)
    node._emit_once(5.0, wake=5.0)       # not streaming: returns after the lock
    assert ti.t_lock1 >= ti.t_lock0 > 0.0
    assert ti.t_pre_send == 0.0 and sent == []
