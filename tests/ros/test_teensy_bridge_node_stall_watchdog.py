"""BUG-129: the bridge's ``stall_watchdog`` parameter starts the stall watchdog
only when true, feeds it the setpoint loop's age lock-free, and stops it in
``on_shutdown``.  ROS 2 is mocked by tests/ros/conftest.py; the module itself
is covered by tests/ros/test_stall_watchdog.py."""

from __future__ import annotations

import threading
import time

from tests.ros._bridge_harness import _build_paired_node, _teardown


def _params(monkeypatch, overrides):
    from jugglebot.teensy_bridge_node import TeensyBridgeNode
    orig = TeensyBridgeNode.declare_parameter

    def declare(self, name, default_value=None, *a, **kw):
        if name in overrides:
            default_value = overrides[name]
        return orig(self, name, default_value, *a, **kw)
    monkeypatch.setattr(TeensyBridgeNode, 'declare_parameter', declare)


def test_stall_watchdog_off_by_default_starts_nothing():
    teensy, client, node = _build_paired_node()
    try:
        assert node._stall_wd is None
        assert not any(t.name == 'stall_watchdog' for t in threading.enumerate())
    finally:
        _teardown(teensy, client, node)


def test_stall_watchdog_on_runs_and_on_shutdown_stops_it(monkeypatch, tmp_path):
    _params(monkeypatch, {'stall_watchdog': True, 'stall_watchdog_timeout_s': 0.2,
                          'stall_watchdog_dir': str(tmp_path)})
    teensy, client, node = _build_paired_node()
    wd = node._stall_wd
    try:
        assert wd is not None and wd.running
        assert wd.timeout_s == 0.2 and wd.out_dir == str(tmp_path)
    finally:
        _teardown(teensy, client, node)
    assert not wd.running


def test_setpoint_loop_age_is_none_unless_the_loop_runs():
    teensy, client, node = _build_paired_node()
    try:
        node._sp_thread = None
        assert node._setpoint_loop_age_s() is None
        stop = threading.Event()
        t = threading.Thread(target=stop.wait, name='fake_setpoint')
        t.start()
        try:
            node._sp_thread = t
            node._loop_gap.reset()
            assert node._setpoint_loop_age_s() is None        # no tick yet
            node._loop_gap.record(time.monotonic() - 0.5)
            age = node._setpoint_loop_age_s()
            assert age is not None and 0.5 <= age < 5.0
        finally:
            stop.set()
            t.join()
            node._sp_thread = None
    finally:
        _teardown(teensy, client, node)


def test_watchdog_on_during_normal_construction_reports_no_stall(monkeypatch, tmp_path):
    """The watchdog starts as the LAST statement of __init__ (BUG-129 audit): a node
    built the normal way, watchdog on, produces no report and no exception over
    several ticks, and the heartbeat never raised."""
    _params(monkeypatch, {'stall_watchdog': True, 'stall_watchdog_timeout_s': 0.2,
                          'stall_watchdog_dir': str(tmp_path)})
    teensy, client, node = _build_paired_node()
    wd = node._stall_wd
    try:
        assert wd is not None and wd.running
        for _ in range(8):
            wd.tick()
            time.sleep(0.05)
        assert wd.stalls == 0 and wd.reports == []
        assert wd._hb_failed is False
        assert node._setpoint_loop_age_s() is None
    finally:
        _teardown(teensy, client, node)


def test_stall_ring_drain_logs_one_info_line_per_event_with_the_event_time():
    teensy, client, node = _build_paired_node()
    try:
        lines = []

        class _L:
            def info(self, m, *a, **k): lines.append(m)
            def warning(self, *a, **k): pass
            def warn(self, *a, **k): pass
            def error(self, *a, **k): pass
            def debug(self, *a, **k): pass
        node.get_logger = lambda: _L()
        node._stall_ring._wall = lambda: 1795850001.234567
        assert node._stall_ring.threshold_s == 0.020
        node._stall_ring.observe(10.0, None)
        node._stall_ring.observe(10.047, 9.995)
        node._drain_stall_ring()
        assert lines == ['setpoint loop stall: gap 47.0 ms ending at 1795850001.234567 '
                         '(forward gap 52.0 ms)']
        node._drain_stall_ring()
        assert len(lines) == 1
    finally:
        _teardown(teensy, client, node)


class _Rec:
    def __init__(self):
        self.info_l, self.warn_l = [], []

    def info(self, m, *a, **k): self.info_l.append(m)
    def warning(self, m, *a, **k): self.warn_l.append(m)
    warn = warning
    def error(self, *a, **k): pass
    def debug(self, *a, **k): pass


def test_stall_ring_drain_caps_lines_per_tick_and_counts_the_remainder():
    teensy, client, node = _build_paired_node()
    try:
        rec = _Rec()
        node.get_logger = lambda: rec
        t = 10.0
        node._stall_ring.observe(t, None)
        for _ in range(20):
            t += 0.05
            node._stall_ring.observe(t, None)
        node._drain_stall_ring()
        stall = [m for m in rec.info_l if m.startswith('setpoint loop stall: gap')]
        assert len(stall) == 16
        assert rec.info_l[-1] == ('setpoint loop stall: 4 further event(s) not listed '
                                  '(cap 16 lines per tick)')
        node._drain_stall_ring()
        assert len(rec.info_l) == 17            # nothing left over
    finally:
        _teardown(teensy, client, node)


def test_a_raising_stall_ring_drain_cannot_skip_the_cover_warn():
    teensy, client, node = _build_paired_node()
    try:
        rec = _Rec()
        node.get_logger = lambda: rec

        def boom():
            raise RuntimeError('drain broke')
        node._drain_stall_ring = boom
        node._mpc_active = True
        now = time.monotonic()
        node._fwd_gap.record(now - 0.3)
        node._fwd_gap.record(now - 0.1)           # a 200 ms forward gap, inside the window
        node._update_gap_snapshot()
        assert any('exceeded the' in m and 'firmware STOP cover' in m for m in rec.warn_l)
    finally:
        _teardown(teensy, client, node)
