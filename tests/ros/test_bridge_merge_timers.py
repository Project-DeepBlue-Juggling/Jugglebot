"""FEAT-72 arm D: ``bridge_merge_timers`` (node default OFF, launch default ON since 2026-12-02) on teensy_bridge_node.

Off, the node must create exactly the timers it created before the switch existed, in the same
order (pinned literally below). On, the static default-group timers are merged per period by
``jugglebot.timer_merge`` and everything else is untouched.

ROS 2 is mocked by tests/ros/conftest.py: ``create_timer`` is recorded here, never run, and the
ticks are driven by hand. No wall-clock asserts.
"""
from __future__ import annotations

import ast
import pathlib
import time

import pytest

from jugglebot import teensy_bridge_node as tbn
from jugglebot import timer_merge as tm
import jugglebot.protocol_config as proto

from tests.ros._bridge_harness import _build_paired_node, _teardown

LAUNCH = (pathlib.Path(__file__).resolve().parents[2] / 'ros_ws' / 'src'
          / 'jugglebot' / 'launch' / 'jugglebot_launch.py')

# The create_timer sequence of teensy_bridge_node at main ea370bc2 (before the switch), with
# default parameters: (period, callback name, callback group attribute or None = node default).
MAIN_SEQUENCE = [
    (0.5, '_publish_platform_imu_status', '_imu_cbgroup'),
    (0.25, '_hand_fan_status_tick', None),
    (1.0 / proto.WAVE_INTENT_RATE_HZ, '_wave_intent_tick', '_wave_cbgroup'),
    (0.01, '_publish_robot_state', None),
    (0.01, '_publish_hand_telemetry', None),
    (0.1, '_publish_link_status', None),
    (0.1, '_publish_bb_heartbeat', None),
    (0.01, '_drain_cone_catch_events', None),
    (0.1, '_publish_cone_heartbeat', None),
    (0.01, '_drain_wave_record_events', None),
    (0.1, '_publish_wave_heartbeat', None),
    (1.0, '_publish_wave_diag', None),
    (0.01, '_publish_bb_axis_estimates', None),
    (0.01, '_publish_leg_cmd_executed', None),
    (1.0, '_publish_clock_diag', None),
    (1.0, '_publish_cache_diag', None),
    (1.0, '_publish_ring_diag', None),
    (0.5, '_publish_bb_odrive', None),
    (1.0, '_publish_profile', None),
    (1.0, '_publish_udp_diag', None),
    (1.0, '_health_check', None),
    (1.0, '_version_check_poll', '_blocking_rpc_cbgroup'),
    (1.0, '_bb_version_check_poll', '_blocking_rpc_cbgroup'),
]
#: Same, with gc_probe on: its 1 Hz default-group timer comes first.
MAIN_SEQUENCE_GC_PROBE = [(1.0, '_gc_probe_tick', None)] + MAIN_SEQUENCE


def _build(monkeypatch, **params):
    """A paired bridge node with ``params`` overriding declared defaults; returns the
    (teensy, client, node, calls) where calls = every create_timer as (period, callback, group)."""
    calls = []
    orig_ct = tbn.TeensyBridgeNode.create_timer
    orig_dp = tbn.Node.declare_parameter

    def rec(self, period, callback, *a, **kw):
        calls.append((period, callback, kw.get('callback_group')))
        return orig_ct(self, period, callback, *a, **kw)

    def declare(self, name, default_value=None, *a, **k):
        return orig_dp(self, name, params.get(name, default_value), *a, **k)
    monkeypatch.setattr(tbn.TeensyBridgeNode, 'create_timer', rec)
    monkeypatch.setattr(tbn.Node, 'declare_parameter', declare)
    if params.get('gc_probe'):
        from jugglebot import gc_probe as gcp
        monkeypatch.setattr(gcp.GcProbe, 'install', lambda self: None)
    teensy, client, node = _build_paired_node(boot_state_read=False)
    return teensy, client, node, calls


def _group_name(node, group):
    if group is None:
        return None
    names = [k for k, v in vars(node).items() if v is group]
    assert len(names) == 1, names
    return names[0]


def _as_named(node, calls):
    out = []
    for period, cb, group in calls:
        assert getattr(cb, '__self__', None) is node, cb     # a bound method of THIS node
        assert cb == getattr(node, cb.__name__)
        out.append((period, cb.__name__, _group_name(node, group)))
    return out


# ── pure: TimerMerge / RateDispatch ────────────────────────────

def test_merge_groups_exact_periods_in_first_registration_order():
    order = []
    m = tm.TimerMerge()
    for p, name in [(0.25, 'fan'), (0.01, 'a'), (0.1, 'b'), (0.01, 'c'), (1.0, 'd'),
                    (0.1, 'e'), (0.5, 'f'), (1.0, 'g'), (0.1 + 1e-12, 'h')]:
        m.add(p, lambda name=name: order.append(name))
    created = []
    assert m.build(lambda p, cb: created.append((p, cb))) == (6, 3, 3)
    assert [p for p, _ in created] == [0.25, 0.01, 0.1, 1.0, 0.5, 0.1 + 1e-12]
    for _, cb in created:
        cb()
    assert order == ['fan', 'a', 'c', 'b', 'e', 'd', 'g', 'f', 'h']
    # A period used once is a plain timer with the callback itself, not a dispatcher.
    assert not isinstance(created[0][1], tm.RateDispatch)
    assert isinstance(created[1][1], tm.RateDispatch)


def test_merge_refuses_late_registration_and_double_build():
    m = tm.TimerMerge()
    m.add(0.1, lambda: None)
    m.build(lambda p, cb: None)
    with pytest.raises(RuntimeError):
        m.add(0.1, lambda: None)
    with pytest.raises(RuntimeError):
        m.build(lambda p, cb: None)


def test_dispatch_exception_propagates_and_skips_the_rest_of_the_batch():
    ran = []

    def boom():
        ran.append('boom')
        raise ValueError('x')
    d = tm.RateDispatch(0.1, [lambda: ran.append('a'), boom, lambda: ran.append('c')])
    with pytest.raises(ValueError, match='x'):
        d()
    assert ran == ['a', 'boom']
    ran.clear()
    with pytest.raises(ValueError):    # the next fire runs from the top again
        d()
    assert ran == ['a', 'boom']


# ── switch OFF: today's timers, today's order ──────────────────

def test_switch_off_creates_mains_timers_in_mains_order(monkeypatch):
    teensy, client, node, calls = _build(monkeypatch)
    try:
        assert node._timer_merge is None
        assert _as_named(node, calls) == MAIN_SEQUENCE
    finally:
        _teardown(teensy, client, node)


def test_switch_off_with_gc_probe_matches_main(monkeypatch):
    teensy, client, node, calls = _build(monkeypatch, gc_probe=True)
    try:
        assert _as_named(node, calls) == MAIN_SEQUENCE_GC_PROBE
    finally:
        _teardown(teensy, client, node)


def _merge_log_lines(monkeypatch, **params):
    """Every log line of any severity that names the switch, during construction."""
    from tests.ros.conftest import MockLogger
    seen = []
    for lv in ('debug', 'info', 'warning', 'warn', 'error', 'fatal'):
        if not hasattr(MockLogger, lv):
            continue

        # records only (the mock's per-call-site severity rule would see this one site)
        def spy(self, msg, *a, _lv=lv, **k):
            if 'bridge_merge_timers' in str(msg):
                seen.append((_lv, str(msg)))
        monkeypatch.setattr(MockLogger, lv, spy)
    teensy, client, node, _calls = _build(monkeypatch, **params)
    _teardown(teensy, client, node)
    return seen


def test_switch_off_logs_nothing_about_merging(monkeypatch):
    assert _merge_log_lines(monkeypatch) == []


# ── switch ON ──────────────────────────────────────────────────

def _expected_on(main_seq):
    """What ON must create: the non-default-group timers unchanged and in place relative to
    each other, the default-group ones as one timer per period, members in main's order."""
    default = [(p, n) for p, n, g in main_seq if g is None]
    by = {}
    for p, n in default:
        by.setdefault(p, []).append(n)
    return by


@pytest.mark.parametrize('gc_probe', [False, True])
def test_switch_on_merges_default_group_timers_per_period(monkeypatch, gc_probe):
    main_seq = MAIN_SEQUENCE_GC_PROBE if gc_probe else MAIN_SEQUENCE
    teensy, client, node, calls = _build(monkeypatch, bridge_merge_timers=True, gc_probe=gc_probe)
    try:
        by = _expected_on(main_seq)
        built = []        # what the merge created, in creation order: (period, [names]) or plain
        own_group = []
        for period, cb, group in calls:
            if group is not None:
                own_group.append((period, cb, group))
            elif isinstance(cb, tm.RateDispatch):
                assert cb.period_s == period
                assert all(m.__self__ is node for m in cb.callbacks)
                built.append((period, [m.__name__ for m in cb.callbacks]))
            else:
                assert cb.__self__ is node
                built.append((period, [cb.__name__]))
        # one timer per distinct default-group period, in order of the period's first timer in
        # main; members in main's creation order; a lone period is a plain timer
        assert built == list(by.items())
        assert [p for p, ns in built if len(ns) > 1] == ([1.0, 0.01, 0.1] if gc_probe
                                                         else [0.01, 0.1, 1.0])
        assert [ns[0] for p, ns in built if len(ns) == 1] == [
            '_hand_fan_status_tick', '_publish_bb_odrive']
        # every timer in its own group: same period, callback and group, in main's order
        assert _as_named(node, own_group) == [t for t in main_seq if t[2] is not None]
        # the merged block is created after the IMU and Wave-intent timers and before the
        # blocking-RPC ones
        names = [cb.__name__ for _, cb, _ in calls]
        assert names[:2] == ['_publish_platform_imu_status', '_wave_intent_tick']
        assert names[-2:] == ['_version_check_poll', '_bb_version_check_poll']
        assert len(calls) == 2 + len(by) + 2
    finally:
        _teardown(teensy, client, node)


def test_switch_on_logs_one_info_line(monkeypatch):
    assert _merge_log_lines(monkeypatch, bridge_merge_timers=True) == [(
        'info', 'FEAT-72 bridge_merge_timers ON: 17 default-group timers merged into 3 '
                'dispatchers (periods 0.01, 0.1, 1 s); 2 left as plain timers')]


def test_switch_on_dispatch_exception_propagates_out_of_the_timer(monkeypatch):
    """A raising callback leaves the merged timer's callback (nothing catches it) and the rest
    of that batch does not run; the next fire starts from the top again."""
    ran = []

    def rec(name):
        return lambda self: ran.append(name)

    def boom(self):
        ran.append('cone')
        raise RuntimeError('cone')
    monkeypatch.setattr(tbn.TeensyBridgeNode, '_publish_link_status', rec('link'))
    monkeypatch.setattr(tbn.TeensyBridgeNode, '_publish_bb_heartbeat', rec('bb'))
    monkeypatch.setattr(tbn.TeensyBridgeNode, '_publish_cone_heartbeat', boom)
    monkeypatch.setattr(tbn.TeensyBridgeNode, '_publish_wave_heartbeat', rec('wave'))
    teensy, client, node, calls = _build(monkeypatch, bridge_merge_timers=True)
    try:
        d10 = [cb for p, cb, g in calls if isinstance(cb, tm.RateDispatch) and p == 0.1]
        assert len(d10) == 1
        for _ in range(2):
            ran.clear()
            with pytest.raises(RuntimeError, match='cone'):
                d10[0]()
            assert ran == ['link', 'bb', 'cone']
    finally:
        _teardown(teensy, client, node)


# ── both modes publish the same messages ───────────────────────

def _dump(o):
    if isinstance(o, (int, float, str, bool, type(None), bytes)):
        return o
    if isinstance(o, (list, tuple)):
        return [_dump(x) for x in o]
    if isinstance(o, dict):
        return {k: _dump(v) for k, v in o.items()}
    if hasattr(o, '__dict__'):
        return (type(o).__name__, {k: _dump(v) for k, v in vars(o).items()})
    return repr(o)


def _feed(node, k):
    """One deterministic RX step through the node's own frame callbacks (the probe's feed)."""
    from teensy_link import protocol as p
    hb = p.HeartbeatT2J(t_teensy_us=1000 * k, link_state=int(p.LinkState.UP),
                        bus1_health=int(p.BusHealth.OK), bus2_health=int(p.BusHealth.OK),
                        fault_state=0, flags=0, uptime_ms=3_600_000 + 100 * k,
                        lead_clamp_mask=0, max_dev_leg=0xFF)
    node._on_heartbeat_t2j(0, k, hb.pack(), None)
    for a in range(9):
        node._on_diagnostic(0, k, p.Diagnostic(axis_id=a).pack(), None)
    node._on_telemetry(0, k, p.Telemetry().pack(), None)


DEFAULT_GROUP = [n for _p, n, g in MAIN_SEQUENCE if g is None]


def _drive(monkeypatch, on, n_ticks):
    """Build a node, stop its transport (the client's own threads count and send on real time),
    then fire its default-group timers by hand for ``n_ticks`` 10 ms ticks on a clock frozen per
    tick, with an RX step every 5 ticks. A tick fires every timer whose period divides it, in
    the order the node created them. Returns ({topic: [message dumps]}, [(tick, callback name)]
    for every default-group callback run, [(tick, topic)] for every publish)."""
    k_now = [0]
    trace, pubs = [], []
    with monkeypatch.context() as mp:
        for name in DEFAULT_GROUP:          # log every run of a default-group callback
            orig = getattr(tbn.TeensyBridgeNode, name)

            def logged(self, _orig=orig, _name=name):
                trace.append((k_now[0], _name))
                return _orig(self)
            mp.setattr(tbn.TeensyBridgeNode, name, logged)
        teensy, client, node, calls = _build(mp, bridge_merge_timers=on)
        client.stop()
        teensy.stop()
        # The camera auto-record worker is a real daemon thread that reads the frozen clock
        # below and publishes camera/auto_record when its 1 Hz gate trips, which depends on
        # the box's uptime (real monotonic at its last publish vs the 1.0e6 s frozen clock).
        # Stop it so the run is deterministic whatever the monotonic origin.
        node._cam_auto_stop.set()
        node._cam_auto_thread.join(timeout=5.0)
        # Construction-time state that real time sets differently per build, made equal so
        # every remaining difference comes from the mode: the client's TX census (its
        # heartbeats before stop) and the Wave session id (start time in whole seconds).
        from teensy_link.client import LinkStats
        client.stats = LinkStats()
        node._wave_session_id = 1
        timers = [(p, cb) for p, cb, g in calls if g is None]
        clk = [1.0e6]
        for name in ('time', 'monotonic', 'perf_counter'):
            mp.setattr(time, name, lambda: clk[0])
        for name in ('time_ns', 'monotonic_ns', 'perf_counter_ns'):
            mp.setattr(time, name, lambda: int(clk[0] * 1e9))
        for topic, pub in node._publishers.items():
            pub.published.clear()
            real = pub.publish
            pub.publish = lambda m, _r=real, _t=topic: (pubs.append((k_now[0], _t)), _r(m))
        try:
            for k in range(1, n_ticks + 1):
                k_now[0] = k
                clk[0] = 1.0e6 + 0.01 * k
                if k % 5 == 1:
                    _feed(node, k)
                for period, cb in timers:      # a timer fires when its period divides the tick
                    if k % round(period / 0.01) == 0:
                        cb()
        finally:
            node._stow_on_shutdown = False
            node.on_shutdown()
    msgs = {t: [_dump(m) for m in pub.published] for t, pub in node._publishers.items()}
    return msgs, trace, pubs


def _per_tick(seq):
    by = {}
    for k, x in seq:
        by.setdefault(k, []).append(x)
    return by


def test_both_modes_publish_identical_messages(monkeypatch):
    off, off_trace, off_pubs = _drive(monkeypatch, False, 250)
    on, on_trace, on_pubs = _drive(monkeypatch, True, 250)
    # every topic, every message, field by field
    assert sorted(off) == sorted(on)
    diff = [t for t in off if off[t] != on[t]]
    assert diff == [], diff
    assert sum(len(v) for v in off.values()) > 250        # the drive really published
    # the same callbacks run on the same ticks, each once per fire of its period ...
    off_k, on_k = _per_tick(off_trace), _per_tick(on_trace)
    assert sorted(off_k) == sorted(on_k)
    for k in off_k:
        assert sorted(off_k[k]) == sorted(on_k[k]), k
        assert len(set(on_k[k])) == len(on_k[k]), k
    assert len(on_k[100]) == len(DEFAULT_GROUP)           # 1 s: every timer fires
    # ... and same-period callbacks keep main's order inside a tick
    period_of = {n: p for p, n, g in MAIN_SEQUENCE if g is None}
    for k in off_k:
        for per in set(period_of.values()):
            assert ([n for n in off_k[k] if period_of[n] == per]
                    == [n for n in on_k[k] if period_of[n] == per]), (k, per)
    # every publish lands on the same tick (the order across rates inside a tick may differ)
    off_p, on_p = _per_tick(off_pubs), _per_tick(on_pubs)
    assert {k: sorted(v) for k, v in off_p.items()} == {k: sorted(v) for k, v in on_p.items()}


# ── launch plumbing ────────────────────────────────────────────

def test_launch_exposes_the_switch_default_true_bridge_only():
    src = LAUNCH.read_text(encoding='utf-8')
    tree = ast.parse(src)
    defaults = {}
    for c in ast.walk(tree):
        if (isinstance(c, ast.Call) and getattr(c.func, 'id', '')
                == 'DeclareLaunchArgument' and c.args):
            for k in c.keywords:
                if k.arg == 'default_value' and isinstance(k.value, ast.Constant):
                    defaults[c.args[0].value] = k.value.value
    # ON at launch since 2026-12-02 (owner); bridge_merge_timers:=false turns it off
    assert defaults['bridge_merge_timers'] == 'true'
    assert src.count("'bridge_merge_timers': PythonExpression(") == 1
    assert '["\'", bridge_merge_timers, "\' == \'true\'"]' in src
    assert 'bridge_merge_timers_arg,' in src
    # the parameter sits in teensy_bridge_node's own Node(...) block, and only there
    from tests.ros.test_launch_nodes import _node_block
    assert "'bridge_merge_timers': PythonExpression(" in _node_block(src, 'teensy_bridge_node')


def test_node_declares_the_switch_default_false(monkeypatch):
    declared = {}
    orig = tbn.Node.declare_parameter

    def declare(self, name, default_value=None, *a, **k):
        declared[name] = default_value
        return orig(self, name, default_value, *a, **k)
    monkeypatch.setattr(tbn.Node, 'declare_parameter', declare)
    teensy, client, node = _build_paired_node(boot_state_read=False)
    try:
        assert declared['bridge_merge_timers'] is False
    finally:
        _teardown(teensy, client, node)
