"""BUG-58 cures: gc_freeze (launch default ON since 2026-12-01) and cpu_partition (default OFF).

ROS 2 is mocked by tests/ros/conftest.py; the mock Node's declare_parameter
returns the default, so a test turns a flag on by wrapping it with overrides.
No wall-clock asserts (the Jetson is loaded)."""
from __future__ import annotations

import ast
import gc
import os
import pathlib

import pytest

from jugglebot import stream_tuning as st
from jugglebot import trajectory_node as tn
from jugglebot.motion.skills import solver_worker as sw

from tests.ros._bridge_harness import _build_paired_node, _teardown

LAUNCH = (pathlib.Path(__file__).resolve().parents[2] / 'ros_ws' / 'src'
          / 'jugglebot' / 'launch' / 'jugglebot_launch.py')


class _Spy:
    def __init__(self, monkeypatch):
        self.calls = []
        monkeypatch.setattr(os, 'sched_setaffinity',
                            lambda pid, cpus: self.calls.append(
                                ('aff', pid, set(cpus))))
        monkeypatch.setattr(gc, 'collect',
                            lambda *a: self.calls.append(('collect',)) or 0)
        monkeypatch.setattr(gc, 'freeze',
                            lambda: self.calls.append(('freeze',)))
        monkeypatch.setattr(gc, 'set_threshold',
                            lambda *t: self.calls.append(('thr',) + t))


def _override(monkeypatch, cls, **over):
    orig = cls.declare_parameter

    def declare(self, name, default_value=None, *a, **k):
        return orig(self, name, over.get(name, default_value), *a, **k)
    monkeypatch.setattr(cls, 'declare_parameter', declare)


def _logs(node):
    return getattr(node.get_logger(), 'msgs', None)


# ── pure helpers ───────────────────────────────────────────────

def test_parse_cpus_validates_against_cpu_count():
    assert st.parse_cpus('3, 1,1', ncpu=6) == [1, 3]
    assert st.parse_cpus([4, 5], ncpu=6) == [4, 5]
    for bad in ('', '6', '-1', 'x'):
        with pytest.raises(ValueError):
            st.parse_cpus(bad, ncpu=6)


def test_pin_process_fails_open():
    def boom(pid, cpus):
        raise OSError('nope')
    ok, txt = st.pin_process([0], setaffinity=boom, ncpu=6)
    assert not ok and 'nope' in txt
    ok, txt = st.pin_process([99], setaffinity=boom, ncpu=6)
    assert not ok and 'outside' in txt


def test_freeze_gc_order_and_thresholds(monkeypatch):
    spy = _Spy(monkeypatch)
    n, th = st.freeze_gc()
    assert [c[0] for c in spy.calls] == ['collect', 'freeze', 'thr']
    assert spy.calls[2] == ('thr',) + st.GC_THRESHOLDS
    assert isinstance(n, int)


def test_freeze_gc_real_does_not_disable():
    saved_th, was = gc.get_threshold(), gc.isenabled()
    try:
        st.freeze_gc()
        assert gc.isenabled() == was and gc.get_freeze_count() >= 0
        assert gc.get_threshold() == st.GC_THRESHOLDS
    finally:
        gc.unfreeze()
        gc.set_threshold(*saved_th)


# ── trajectory_node ────────────────────────────────────────────

def test_trajectory_flags_default_off_touch_nothing(monkeypatch):
    spy = _Spy(monkeypatch)
    node = tn.TrajectoryNode(start_emitter=False)
    try:
        assert spy.calls == []
        assert node._solver_cpus is None
    finally:
        node.destroy_node() if hasattr(node, 'destroy_node') else None


def test_trajectory_flags_on_pin_freeze_and_partition_worker(monkeypatch):
    spy = _Spy(monkeypatch)
    _override(monkeypatch, tn.Node, gc_freeze=True, cpu_partition=True)
    seen = {}

    class FakeSolver:
        def __init__(self, **kw):
            seen.update(kw)
            self.pid = None
    monkeypatch.setattr(tn, '_default_segment_solver_factory', FakeSolver)
    order = []
    monkeypatch.setattr(tn.TrajectoryNode, '_start_emitter',
                        lambda self: order.append(('emitter', len(spy.calls))))
    node = tn.TrajectoryNode(start_emitter=True)
    assert spy.calls[0] == ('aff', 0, {0, 1, 2, 3}), 'pin is the first act'
    assert [c[0] for c in spy.calls[1:]] == ['collect', 'freeze', 'thr']
    assert spy.calls[-1] == ('thr',) + st.GC_THRESHOLDS
    assert order == [('emitter', len(spy.calls))], 'emitter starts after both'
    assert seen['cpus'] == [4, 5]
    assert node._solver_cpus == [4, 5]


def test_trajectory_bad_cpus_fail_open(monkeypatch):
    spy = _Spy(monkeypatch)
    _override(monkeypatch, tn.Node, cpu_partition=True, stream_cpus=[0, 99])
    node = tn.TrajectoryNode(start_emitter=False)
    assert spy.calls == [] and node._solver_cpus is None


# ── bridge ─────────────────────────────────────────────────────

def test_bridge_flags_default_off_touch_nothing(monkeypatch):
    spy = _Spy(monkeypatch)
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        assert spy.calls == []
    finally:
        _teardown(teensy, client, node)


def test_bridge_flags_on_pin_first_then_freeze(monkeypatch):
    spy = _Spy(monkeypatch)
    from jugglebot import teensy_bridge_node as tbn
    _override(monkeypatch, tbn.Node, gc_freeze=True, cpu_partition=True)
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        assert spy.calls[0] == ('aff', 0, {0, 1, 2, 3})
        assert [c[0] for c in spy.calls[1:]] == ['collect', 'freeze', 'thr']
        assert getattr(node, '_sp_thread', None) is None, \
            'streaming thread not started before the freeze'
    finally:
        _teardown(teensy, client, node)


# ── worker ─────────────────────────────────────────────────────

def test_worker_argv_carries_cpus_and_main_applies_them(monkeypatch):
    spy = _Spy(monkeypatch)
    seen = {}
    monkeypatch.setattr(sw, 'apply_rt_policy',
                        lambda prio, cpus=sw.WORKER_RT_CPUS:
                        seen.update(prio=prio, cpus=tuple(cpus)) or
                        sw.SchedInfo('CFS', 0, 'unchanged', 'disabled'))
    monkeypatch.setattr(sw, 'worker_main', lambda fd, sched=None: 0)
    assert sw._main(['--fd', '3', '--cpus', '4,5']) == 0
    assert seen['cpus'] == (4, 5)
    assert ('aff', 0, {4, 5}) in spy.calls
    spy.calls.clear()
    assert sw._main(['--fd', '3']) == 0
    assert spy.calls == [] and seen['cpus'] == tuple(sw.WORKER_RT_CPUS)


def test_worker_class_stores_cpus():
    w = sw.WorkerSegmentSolver.__new__(sw.WorkerSegmentSolver)
    assert 'cpus' in sw.WorkerSegmentSolver.__init__.__code__.co_varnames


# ── launch ─────────────────────────────────────────────────────

def test_launch_exposes_both_args_gc_freeze_on_cpu_partition_off_and_passes_through():
    src = LAUNCH.read_text(encoding='utf-8')
    tree = ast.parse(src)
    defaults = {}
    for c in ast.walk(tree):
        if (isinstance(c, ast.Call) and getattr(c.func, 'id', '')
                == 'DeclareLaunchArgument' and c.args):
            for k in c.keywords:
                if k.arg == 'default_value' and isinstance(k.value, ast.Constant):
                    defaults[c.args[0].value] = k.value.value
    # gc_freeze is ON at launch since 2026-12-01 (owner); gc_freeze:=false turns it off
    assert defaults['gc_freeze'] == 'true'
    assert defaults['cpu_partition'] == 'false'
    # the probe is ON at launch since 2026-11-04 (owner; BUG-58 waits for a
    # LANE_REFUSED caught with it running)
    assert defaults['gc_probe'] == 'true'
    for flag in ('gc_freeze', 'cpu_partition'):
        # passed as a real bool, the gc_probe idiom (PythonExpression == 'true')
        assert src.count('\'%s\': PythonExpression' % flag) == 2, \
            'both trajectory_node and teensy_bridge_node get %s' % flag
        assert '%s_arg,' % flag in src


# ── bridge_gil_switch_interval_ms (FEAT-72 arm C, default 0 = off) ──────

class _SwitchSpy:
    """Stands in for sys.setswitchinterval / sys.getswitchinterval."""

    def __init__(self, start_s=0.005):
        self.now_s = start_s
        self.calls = []

    def set(self, s):
        self.calls.append(s)
        self.now_s = s

    def get(self):
        return self.now_s


def test_switch_interval_zero_calls_nothing():
    spy = _SwitchSpy()
    for off in (0, 0.0, '0'):
        outcome, ms, _ = st.apply_switch_interval(off, spy.set, spy.get)
        assert outcome == st.SWITCH_DEFAULT and ms == pytest.approx(5.0)
    assert spy.calls == []


@pytest.mark.parametrize('ms', [0.5, 1.0, 2.5, 5.0])
def test_switch_interval_in_range_is_applied(ms):
    spy = _SwitchSpy()
    outcome, in_force, _ = st.apply_switch_interval(ms, spy.set, spy.get)
    assert outcome == st.SWITCH_APPLIED
    assert spy.calls == [pytest.approx(ms / 1e3)]
    assert in_force == pytest.approx(ms)


@pytest.mark.parametrize('ms', [0.49, 0.001, -1.0, 5.01, 50.0, float('nan'),
                                float('inf'), None, 'fast'])
def test_switch_interval_out_of_range_leaves_the_default(ms):
    spy = _SwitchSpy()
    outcome, in_force, text = st.apply_switch_interval(ms, spy.set, spy.get)
    assert outcome == st.SWITCH_REJECTED and spy.calls == []
    assert in_force == pytest.approx(5.0) and text


def test_switch_interval_setter_raising_is_rejected():
    def boom(_s):
        raise ValueError('no')
    outcome, in_force, text = st.apply_switch_interval(1.0, boom, lambda: 0.005)
    assert outcome == st.SWITCH_REJECTED and in_force == pytest.approx(5.0)
    assert 'ValueError' in text


def test_switch_interval_real_round_trip():
    import sys
    saved = sys.getswitchinterval()
    try:
        outcome, in_force, _ = st.apply_switch_interval(1.0)
        assert outcome == st.SWITCH_APPLIED
        assert in_force == pytest.approx(1.0, rel=1e-6)
        assert sys.getswitchinterval() == pytest.approx(0.001, rel=1e-6)
    finally:
        sys.setswitchinterval(saved)


def test_bridge_switch_default_off_calls_nothing_and_adds_no_key():
    from tests.ros._bridge_harness import _link_kv
    spy = _SwitchSpy()
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        node._apply_gil_switch_interval(spy.set, spy.get)
        assert spy.calls == [] and node._gil_switch_ms is None
        kv = _link_kv(node)
        assert 'gil_switch_interval_ms' not in kv
        assert float(kv['tick_wall_s']) > 1.6e9   # the stall-phase tick stamp, every arm
    finally:
        _teardown(teensy, client, node)


def test_bridge_switch_on_applies_once_logs_and_reports(monkeypatch):
    from jugglebot import teensy_bridge_node as tbn
    from tests.ros._bridge_harness import _link_kv
    _override(monkeypatch, tbn.Node, bridge_gil_switch_interval_ms=1.0)
    spy = _SwitchSpy()
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        assert spy.calls == [], 'nothing at construction: main() applies it'
        seen = _record_log(monkeypatch, node)
        node._apply_gil_switch_interval(spy.set, spy.get)
        assert spy.calls == [pytest.approx(0.001)]
        assert _link_kv(node)['gil_switch_interval_ms'] == '1.000'
        assert [lv for lv, m in seen if 'bridge_gil_switch_interval_ms' in m] == ['info']
    finally:
        _teardown(teensy, client, node)


def test_bridge_switch_out_of_range_errors_and_reports_the_default(monkeypatch):
    from jugglebot import teensy_bridge_node as tbn
    from tests.ros._bridge_harness import _link_kv
    _override(monkeypatch, tbn.Node, bridge_gil_switch_interval_ms=0.1)
    spy = _SwitchSpy()
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        seen = _record_log(monkeypatch, node)
        node._apply_gil_switch_interval(spy.set, spy.get)
        assert spy.calls == []
        assert _link_kv(node)['gil_switch_interval_ms'] == '5.000'
        assert [lv for lv, m in seen if 'REJECTED' in m] == ['error']
    finally:
        _teardown(teensy, client, node)


def _record_log(monkeypatch, node):
    seen = []
    lg = node.get_logger()
    for lv in ('info', 'error'):
        monkeypatch.setattr(lg, lv, lambda m, _lv=lv, **k: seen.append((_lv, m)))
    return seen


class _FakeBridge:
    def __init__(self, order, interrupted=False):
        self._order = order
        self._boot_interrupted = interrupted

    def _apply_gil_switch_interval(self):
        self._order.append('switch')

    def on_shutdown(self):
        pass

    def destroy_node(self):
        pass


@pytest.mark.parametrize('interrupted', [False, True])
def test_bridge_main_applies_the_switch_before_the_executor(monkeypatch, interrupted):
    from jugglebot import teensy_bridge_node as tbn
    order = []

    class Exe:
        def __init__(self, *a, **k):
            order.append('executor')

        def add_node(self, n):
            pass

        def spin(self):
            order.append('spin')

        def shutdown(self):
            pass
    monkeypatch.setattr(tbn, 'TeensyBridgeNode', lambda: _FakeBridge(order, interrupted))
    monkeypatch.setattr(tbn, 'MultiThreadedExecutor', Exe)
    monkeypatch.setattr(tbn.rclpy, 'init', lambda args=None: None)
    monkeypatch.setattr(tbn.rclpy, 'shutdown', lambda: None)
    tbn.main()
    assert order == ([] if interrupted else ['switch', 'executor', 'spin'])


def test_launch_exposes_the_switch_default_zero_bridge_only():
    src = LAUNCH.read_text(encoding='utf-8')
    tree = ast.parse(src)
    defaults = {}
    for c in ast.walk(tree):
        if (isinstance(c, ast.Call) and getattr(c.func, 'id', '')
                == 'DeclareLaunchArgument' and c.args):
            for k in c.keywords:
                if k.arg == 'default_value' and isinstance(k.value, ast.Constant):
                    defaults[c.args[0].value] = k.value.value
    assert defaults['bridge_gil_switch_interval_ms'] == '0'
    assert float(defaults['bridge_gil_switch_interval_ms']) == 0.0
    # passed as a float (the stall_watchdog_timeout_s idiom), to the bridge only
    assert src.count("'bridge_gil_switch_interval_ms': PythonExpression(") == 1
    assert 'bridge_gil_switch_interval_ms_arg,' in src
