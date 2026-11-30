"""U6b (I-STREAM-3): the ``stream_forwarder`` flag of teensy_bridge_node.

Flag OFF (default): the in-process path is untouched: no child, a plain
``SetpointPump``, no new /link_status keys, the same datagram contents, the same drop
WARN text. Flag ON: the :5557 forwarding runs in ``teensy_link.stream_forwarder``; the
same datagram contents reach the (fake) Teensy, every forwarding-state mutation of the
node arrives as its edge message in order, the forwarder's stats feed /link_status and
the old keys, and its death while armed takes the node's existing silent-emitter path
(armed state left alone, ERROR logged, no respawn until the next arm).

No wall-clock assertion: every wait is a bounded poll on an observable condition.
"""

from __future__ import annotations

import errno
import os
import re
import signal
import threading
import time

import msgpack
import pytest
import zmq

from teensy_link import MsgType
from teensy_link import protocol as p
from teensy_link.setpoint_pump import SetpointPump
from teensy_link.stream_forwarder import drain_newest

from tests.ros._bridge_harness import (
    _build_paired_node, _link_kv, _teardown, _wait_until,
)


class _RecLogger:
    """Recording logger that keeps rclpy's per-call-site severity rule (Foxy)."""

    def __init__(self):
        self.rec = {'INFO': [], 'WARN': [], 'ERROR': []}
        self._sites = {}

    def _log(self, sev, msg, kw):
        import inspect
        fr = inspect.currentframe().f_back.f_back
        site = (fr.f_code.co_name, fr.f_code.co_filename, fr.f_lineno, fr.f_lasti)
        if self._sites.setdefault(site, (sev, frozenset(kw)))[0] != sev:
            raise ValueError('Logger severity cannot be changed between calls.')
        self.rec[sev].append(msg)

    def info(self, msg, **kw): self._log('INFO', msg, kw)
    def warning(self, msg, **kw): self._log('WARN', msg, kw)
    def warn(self, msg, **kw): self._log('WARN', msg, kw)
    def error(self, msg, **kw): self._log('ERROR', msg, kw)
    def debug(self, msg, **kw): pass


def _rec(node):
    node._logger = _RecLogger()
    return node._logger.rec


def _params(monkeypatch, overrides):
    from jugglebot.teensy_bridge_node import TeensyBridgeNode
    orig = TeensyBridgeNode.declare_parameter

    def declare(self, name, default_value=None, *a, **kw):
        if name in overrides:
            default_value = overrides[name]
        return orig(self, name, default_value, *a, **kw)
    monkeypatch.setattr(TeensyBridgeNode, 'declare_parameter', declare)


def _cmd(seq, base):
    return {'type': 'setpoint_cmd', 'seq': seq,
            'motor_rev': [base + 0.01 * i for i in range(6)],
            'vel_mm_s': [0.0] * 6, 'cmd_next_mm': [0.0] * 6,
            'knot_epoch_us': int(time.time() * 1e6)}


def _fields(sp):
    """Everything on the wire except the build-time stamp and the torque-FF ramp."""
    return (tuple(sp.u0), tuple(sp.u1), tuple(sp.u2), tuple(sp.v0), sp.flags)


class _Pub:
    def __init__(self):
        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.PUB)
        self.sock.bind('tcp://127.0.0.1:*')
        self.addr = self.sock.getsockopt(zmq.LAST_ENDPOINT).decode()

    def publish(self, cmd):
        self.sock.send_multipart([b'setpoint', msgpack.packb(cmd, use_bin_type=True)])

    def close(self):
        self.sock.close(0)
        self.ctx.term()


@pytest.fixture
def fwd_node(monkeypatch):
    pub = _Pub()
    _params(monkeypatch, {'stream_forwarder': True, 'stream_forwarder_sub_addr': pub.addr})
    teensy, client, node = _build_paired_node()
    try:
        yield teensy, client, node, pub
    finally:
        pid = node._fwd.pid if node._fwd is not None else None
        _teardown(teensy, client, node)
        pub.close()
        if pid is not None:
            with pytest.raises(ProcessLookupError):
                os.kill(pid, 0)         # clean shutdown leaves no child


def _record_sends(node):
    sent = []
    orig = node._fwd.send

    def send(t, **f):
        sent.append((t, f))
        return orig(t, **f)
    node._fwd.send = send
    return sent


def _setpoint_frames(teensy):
    return teensy.received(int(MsgType.SETPOINT))


# ── flag OFF ──────────────────────────────────────────────────────────────

def test_flag_off_is_the_in_process_path():
    teensy, client, node = _build_paired_node()
    try:
        assert node._fwd is None and node._stream_fwd_on is False
        assert type(node._sp_pump) is SetpointPump          # not the mirror
        kv = _link_kv(node)
        assert 'stream_forwarder' not in kv and not any(k.startswith('fwd_') for k in kv)
        # every forwarding hook is inert
        node._fwd_set_enabled(True)
        node._fwd_link(False)
        node._fwd_poll()
        node._fwd_shutdown()
        assert node._fwd is None
    finally:
        _teardown(teensy, client, node)


def test_flag_off_datagrams_match_an_independent_pump():
    teensy, client, node = _build_paired_node()
    try:
        node._set_mpc_active(True)
        cmds = [_cmd(i, 0.1 + 0.01 * i) for i in range(5)]
        for c in cmds:
            node._process_setpoint(c)
        got = teensy.wait_for(int(MsgType.SETPOINT), count=5, timeout=3.0)
        assert len(got) == 5
        ref = SetpointPump(**node._sp_pump_kw)
        for item, c in zip(got, cmds):
            exp, why = ref.build(c, 0)
            assert why is None
            sp = p.Setpoint.unpack(item.payload)
            assert _fields(sp) == _fields(p.Setpoint.unpack(exp.pack()))
            assert sp.torque_ff == p.Setpoint.unpack(exp.pack()).torque_ff
    finally:
        _teardown(teensy, client, node)


_DROP_TEXT = ('setpoint drain dropped 2 older frame(s) (newest-only forward): '
              'dropped seq 201..202, stamp 1700000000.500000, lag 12.0 ms at drain; '
              'forwarded seq 203, lag 4.0 ms; total 7 (3 more since the last such line)')


def test_flag_off_drop_warn_format_is_unchanged():
    teensy, client, node = _build_paired_node()
    try:
        rec = _rec(node)
        node._mpc_active = True

        class _Src:
            last_drops = 2
            drops_total = 7
            last_drop_wall_s = 1700000000.512
            last_drop_oldest = {'seq': 201, 'knot_epoch_us': 1700000000_400000}
            last_drop_newest = {'seq': 202, 'knot_epoch_us': 1700000000_500000}
        node._sp_drop_suppressed = 3
        node._note_setpoint_drops(_Src(), {'seq': 203, 'knot_epoch_us': 1700000000_508000},
                                  now=100.0)
        assert rec['WARN'][-1] == _DROP_TEXT
    finally:
        _teardown(teensy, client, node)


def test_twin_drains_agree_on_the_same_input_sequence():
    """``_SetpointCommandSource.recv_latest`` and ``stream_forwarder.drain_newest``
    are independent twins (the A/B needs both selectable); same input, same answer."""
    from jugglebot.teensy_bridge_node import _SetpointCommandSource

    frames = [{'seq': i, 'knot_epoch_us': 1000 + i} for i in range(5)]

    class _Sub:
        def __init__(self, items):
            self.items = list(items)

        def recv_multipart(self, flags=0):
            if not self.items:
                raise zmq.Again()
            return [b'setpoint', msgpack.packb(self.items.pop(0), use_bin_type=True)]

    for n in (0, 1, 2, 5):
        src = object.__new__(_SetpointCommandSource)
        src._zmq, src._msgpack, src._sub = zmq, msgpack, _Sub(frames[:n])
        src.drops_total = 0
        src.last_drops = 0
        src.last_drop_oldest = src.last_drop_newest = None
        src.last_drop_wall_s = 0.0
        latest = src.recv_latest()

        sub = _Sub(frames[:n])
        d = drain_newest(lambda: (None if not sub.items else
                                  msgpack.unpackb(sub.recv_multipart()[1], raw=False)))
        assert latest == d.latest
        assert src.last_drops == d.n_dropped
        if d.n_dropped:
            assert src.last_drop_oldest == d.oldest_dropped
            assert src.last_drop_newest == d.newest_dropped


# ── flag ON ───────────────────────────────────────────────────────────────

def test_flag_on_forwards_the_same_datagrams_and_orders_the_edges(fwd_node):
    teensy, client, node, pub = fwd_node
    assert node._fwd is not None and node._fwd.alive()
    assert node._sp_thread is None and node._sp_source is None
    sent = _record_sends(node)

    node._start_setpoint_output()       # flag on: no thread, no :5557 SUB in this node
    assert node._mpc_active and node._sp_thread is None and node._sp_source is None
    assert [t for t, _ in sent] == ['pump_reset', 'enable']

    cmds = [_cmd(10 + i, 0.1 + 0.01 * i) for i in range(4)]
    for c in cmds:                       # slow joiner: keep publishing until frames show up
        end = time.monotonic() + 10
        n0 = len(_setpoint_frames(teensy))
        while time.monotonic() < end and len(_setpoint_frames(teensy)) == n0:
            pub.publish(c)
            time.sleep(0.03)
    frames = _setpoint_frames(teensy)
    assert len(frames) >= 4
    assert all(f.msg_type == int(MsgType.SETPOINT) for f in frames)
    seqs = [f.seq for f in frames]
    assert seqs == sorted(seqs)          # the forwarder's own monotonic numbering
    ref = SetpointPump(**node._sp_pump_kw)
    expected = {}
    for c in cmds:
        exp, why = ref.build(c, 0)
        assert why is None
        expected[round(p.Setpoint.unpack(exp.pack()).u0[0], 4)] = _fields(
            p.Setpoint.unpack(exp.pack()))
    for f in frames:
        sp = p.Setpoint.unpack(f.payload)
        assert _fields(sp) == expected[round(sp.u0[0], 4)]

    # the stats reach /link_status; the old keys are populated from them
    assert _wait_until(lambda: (node._fwd_poll() or True)
                       and int(node._sp_pump.frames_built) >= 4, timeout=5.0)
    kv = _link_kv(node)
    assert kv['stream_forwarder'] == '1' and kv['fwd_alive'] == '1'
    assert int(kv['setpoints_sent']) >= 4
    assert kv['fwd_sched'] in ('OTHER', 'RR') or kv['fwd_sched'].startswith('FIFO')
    assert int(kv['fwd_seq']) >= 4 and kv['fwd_enabled'] == '1'
    for k in ('fwd_loop_gap_gt5', 'fwd_loop_gap_gt10', 'fwd_loop_gap_gt25',
              'fwd_loop_gap_gt50', 'fwd_loop_gap_max_ms', 'fwd_fwd_gap_max_ms',
              'fwd_lat_min_ms', 'fwd_lat_p50_ms', 'fwd_lat_max_ms', 'fwd_drops_total'):
        assert k in kv
    assert node._gap_snap[1].n > 0       # max_loop_gap_ms is fed by the forwarder's loop gaps
    assert node._last_accepted_u0 is not None   # /leg_setpoint_echo source (last_u0)

    # the remaining edges, in order
    del sent[:]
    node._sp_pump.restart_torque_ramp()
    node._sp_pump.set_hand_ff_gain(0.3)
    node._set_mpc_active(False)
    node._fwd_confirm_disabled()
    assert [t for t, _ in sent] == ['torque_ramp', 'hand_ff', 'disable']
    assert sent[1][1] == {'k': pytest.approx(0.3)}
    n_before = len(_setpoint_frames(teensy))
    pub.publish(_cmd(99, 0.1))
    time.sleep(0.2)
    assert len(_setpoint_frames(teensy)) == n_before     # disabled: nothing is sent


def test_link_loss_and_restore_edges(fwd_node):
    teensy, client, node, pub = fwd_node
    sent = _record_sends(node)
    node._dispatch_cold_start_reread = lambda *a, **k: True
    node._link_latch.first_heartbeat_seen = True
    node._link_age_us = lambda: 10 * 1_000_000          # stale
    node._health_check()
    assert [(t, f) for t, f in sent if t == 'link'] == [('link', {'allowed': False})]
    node._link_age_us = lambda: 1_000                   # fresh again
    node._health_check()
    assert [t for t, _ in sent] == ['link', 'pump_reset', 'link']   # reset BEFORE re-allowing
    assert sent[-1][1] == {'allowed': True}


def test_forwarder_stats_feed_drop_warn_and_stall_line(fwd_node):
    teensy, client, node, pub = fwd_node
    rec = _rec(node)
    node._mpc_active = True              # the WARN is armed-only (as in the in-process path)
    node._sp_drop_suppressed = 3
    stats = {'enabled': True, 'dropped_total': 7, 'forwarded_total': 0, 'forwarded': 0,
             'loop_gap': {'max_ms': 47.0, 'n': 10, 'gt5': 1, 'gt10': 1, 'gt25': 1, 'gt50': 0},
             'fwd_gap_max_ms': 30.0,
             'stalls': [[1795850001.234567, 47.0, 52.0]], 'stalls_lost': 0,
             'last_drop': {'n': 2, 'seq_first': 201, 'seq_last': 202,
                           'stamp_us': 1700000000_500000, 'lag_ms': 12.0,
                           'fwd_seq': 203, 'fwd_lag_ms': 4.0}}
    node._fwd_seen_dropped = 5           # delta 2 == last_drop['n']
    node._fwd_apply_stats(stats, 100.0)
    assert rec['WARN'][-1] == _DROP_TEXT
    assert ('forwarder loop stall: gap 47.0 ms ending at 1795850001.234567 '
            '(forward gap 52.0 ms)') in rec['INFO']
    assert node._gap_snap is not None
    node._fwd_win.clear()
    node._fwd_win.append((time.monotonic(), 47.0, 30.0, 10, 4))
    fwd, loop = node._fwd_gap_snapshot(time.monotonic())
    assert loop.max_ms == 47.0 and fwd.max_ms == 30.0 and fwd.n == 4


def test_forwarder_death_while_armed_takes_the_silent_emitter_path(fwd_node):
    teensy, client, node, pub = fwd_node
    rec = _rec(node)
    node._start_setpoint_output()
    fp = node._fwd
    old_pid = fp.pid
    os.kill(old_pid, signal.SIGKILL)
    assert _wait_until(lambda: (node._fwd_poll() or True) and node._fwd_dead_logged, timeout=5.0)
    errs = [m for m in rec['ERROR'] if 'EXITED' in m]
    assert errs and 'NOT respawning' in errs[0]
    # exactly today's behaviour when frames stop: still Armed, same process object, no respawn
    assert node._mpc_active is True and node._fwd is fp
    node._fwd_poll()
    assert node._fwd is fp
    assert _link_kv(node)['fwd_alive'] == '0'
    # next arm from a disarmed state respawns (and says so)
    node._set_mpc_active(False)
    ok, why = node._fwd_ensure_running()
    assert ok, why
    assert node._fwd is not fp and node._fwd.pid != old_pid and node._fwd.alive()
    assert any('respawning' in m for m in rec['WARN'])


def test_spawn_failure_with_the_flag_on_refuses_to_start(monkeypatch):
    _params(monkeypatch, {'stream_forwarder': True})
    import teensy_link.stream_forwarder as sf

    def boom(*a, **k):
        raise OSError('no exec')
    monkeypatch.setattr(sf, 'ForwarderProcess', boom)
    with pytest.raises(RuntimeError, match='could not be started'):
        _build_paired_node()


# ── audit fixes (2026-11-29) ───────────────────────────────────────────────
def _armed(fwd_node):
    teensy, client, node, pub = fwd_node
    node._start_setpoint_output()
    assert node._fwd_enabled_sent is True
    return node


def test_failed_disable_is_retried_each_tick_until_delivered(fwd_node):
    node = _armed(fwd_node)
    rec = _rec(node)
    fp = node._fwd
    real, fails, sent = fp.send, {'n': 2}, []

    def send(t, **f):
        if t == 'disable' and fails['n'] > 0:
            fails['n'] -= 1
            raise OSError(errno.EAGAIN, 'control socket send buffer full')
        sent.append(t)
        return real(t, **f)
    fp.send = send
    node._set_mpc_active(False)
    assert node._fwd_enabled_sent is True                 # NOT delivered: still owed
    assert any('disable' in m for m in rec['ERROR'])      # a failed edge is an ERROR naming it
    node._fwd_poll()                                       # retry 1 fails, retry 2 delivers
    assert node._fwd_enabled_sent is True
    node._fwd_poll()
    assert node._fwd_enabled_sent is False and 'disable' in sent
    assert fp.alive()
    node._fwd_poll()
    assert sent.count('disable') == 1                      # delivered once, not re-sent


def test_unreachable_forwarder_is_killed_when_disable_cannot_be_delivered(fwd_node):
    node = _armed(fwd_node)
    rec = _rec(node)
    fp = node._fwd

    def send(t, **f):
        raise OSError(errno.EAGAIN, 'control socket send buffer full')
    fp.send = send
    node._FWD_UNREACH_KILL_S = 0.0
    node._set_mpc_active(False)
    node._fwd_poll()
    node._fwd_poll()
    assert fp.wait(5.0)                                    # a dead forwarder is the safe state
    assert any('killing' in m and 'disable' in m for m in rec['ERROR'])


def test_failed_link_false_is_retried_while_the_link_is_not_allowed(fwd_node, monkeypatch):
    teensy, client, node, pub = fwd_node
    fp = node._fwd
    real, fails, sent = fp.send, {'n': 1}, []

    def send(t, **f):
        if t == 'link' and f.get('allowed') is False and fails['n'] > 0:
            fails['n'] -= 1
            raise OSError(errno.EAGAIN, 'full')
        sent.append((t, f))
        return real(t, **f)
    fp.send = send
    monkeypatch.setattr(node._link_latch, 'command_allowed', lambda: False)
    node._fwd_link(False)
    assert node._fwd_link_sent is not False
    node._fwd_poll()
    assert node._fwd_link_sent is False and ('link', {'allowed': False}) in sent


def test_stale_stats_do_not_restore_prev_pos_after_a_pump_reset(fwd_node):
    teensy, client, node, pub = fwd_node
    sent = _record_sends(node)
    pump = node._sp_pump
    u0_before = getattr(node, '_last_accepted_u0', None)
    pump.reset()
    assert sent[-1] == ('pump_reset', {'gen': 1})
    stale = {'reset_gen': 0, 'pump_prev_pos': [1.0] * 6, 'last_u0': [2.0] * 6,
             'forwarded_total': 5, 'enabled': False}
    node._fwd_apply_stats(stale, 1.0)
    assert pump._prev_pos is None
    assert getattr(node, '_last_accepted_u0', None) == u0_before
    fresh = dict(stale, reset_gen=1)
    node._fwd_apply_stats(fresh, 2.0)
    assert pump._prev_pos == [1.0] * 6
    assert node._last_accepted_u0 == (2.0,) * 6


def test_failed_pump_reset_send_does_not_blind_prev_pos_forever(fwd_node):
    teensy, client, node, pub = fwd_node
    node._fwd.send = lambda t, **f: (_ for _ in ()).throw(OSError(errno.EAGAIN, 'full'))
    node._sp_pump.reset()
    node._fwd_apply_stats({'reset_gen': 0, 'pump_prev_pos': [1.0] * 6}, 1.0)
    assert node._sp_pump._prev_pos == [1.0] * 6            # forwarder never reset: its value stands


def test_stats_state_is_taken_under_the_fwd_lock(fwd_node):
    teensy, client, node, pub = fwd_node
    done = {}

    def run(name, fn):
        fn()
        done[name] = True
    calls = {
        'apply': lambda: node._fwd_apply_stats({'forwarded_total': 0}, time.monotonic()),
        'snapshot': lambda: node._fwd_gap_snapshot(time.monotonic()),
        'status': lambda: node._fwd_link_status_values(),
    }
    with node._fwd_lock:
        ts = [threading.Thread(target=run, args=(k, v)) for k, v in calls.items()]
        for t in ts:
            t.start()
        time.sleep(0.2)
        assert done == {}, 'a reader/writer of the stats state ran without the lock: %r' % done
    for t in ts:
        t.join(5.0)
    assert set(done) == set(calls)


def test_stop_verdict_uses_the_forwarders_open_gap_with_the_flag_on(fwd_node, monkeypatch):
    """The in-process path judges the OPEN forward gap from _fwd_gap; with the flag on
    that tracker is never written, so the verdict took 0 ms for a 90 ms gap and could
    call a dead stream clean. Same gap, same verdict text (up to the printed ms)."""
    from teensy_link.gap_monitor import GapStats
    teensy, client, node, pub = fwd_node
    lines = []
    node.get_logger().warning = lambda m, *a, **k: lines.append(str(m))
    node._mpc_active = True
    node._gap_snap = (GapStats(40, 30.0, 25.0), GapStats(900, 10.0, 10.0))
    node._warn_on_sched_stop(1, now=100.0)
    node._fwd_apply_stats({'enabled': True, 'last_fwd_mono': time.monotonic() - 0.09}, 100.0)
    node._warn_on_sched_stop(2, now=102.0)
    assert len(lines) == 1 and 'Candidates: emitter gap' in lines[0] and 'host stream clean' not in lines[0]
    m = re.search(r'open (\d+\.\d)\)', lines[0])
    assert m and 90.0 <= float(m.group(1)) < 200.0
    # the same gap in-process (flag-off node) gives the same text
    from tests.ros._bridge_harness import _build_paired_node, _teardown
    monkeypatch.undo()                       # the reference node must be a flag-OFF node
    t2, c2, n2 = _build_paired_node(boot_state_read=False)
    try:
        ref = []
        n2.get_logger().warning = lambda mm, *a, **k: ref.append(str(mm))
        n2._mpc_active = True
        n2._gap_snap = (GapStats(40, 30.0, 25.0), GapStats(900, 10.0, 10.0))
        n2._warn_on_sched_stop(1, now=100.0)
        n2._fwd_gap.record(time.monotonic() - 0.09)
        n2._warn_on_sched_stop(2, now=102.0)
    finally:
        _teardown(t2, c2, n2)
    norm = lambda x: re.sub(r'open \d+\.\d', 'open N', x)
    assert norm(lines[0]) == norm(ref[0])


def test_stop_verdict_open_gap_is_zero_before_any_forward_and_after_arm_start(fwd_node):
    teensy, client, node, pub = fwd_node
    assert node._fwd_open_gap_ms(time.monotonic()) == 0.0
    node._fwd_apply_stats({'enabled': True, 'last_fwd_mono': time.monotonic() - 5.0}, 1.0)
    assert node._fwd_open_gap_ms(time.monotonic()) >= 5000.0
    node._start_setpoint_output()                          # a new arm starts a new open gap
    assert node._fwd_open_gap_ms(time.monotonic()) == 0.0


def test_stall_lines_overflow_and_missing_forward_gap_format(fwd_node):
    teensy, client, node, pub = fwd_node
    rec = _rec(node)
    node._fwd_apply_stats({'enabled': True, 'stalls': [[1795850001.5, 31.25, None]],
                           'stalls_lost': 3}, 1.0)
    assert 'forwarder loop stall: gap 31.2 ms ending at 1795850001.500000' in rec['INFO']
    assert 'forwarder loop stall: 3 older event(s) overwritten before they were logged' in rec['INFO']


def test_a_non_fifo_scheduling_class_is_a_warn_at_start(fwd_node):
    teensy, client, node, pub = fwd_node
    rec = _rec(node)
    node._fwd_stats = {'sched': 'OTHER'}
    node._fwd_log_started()
    assert any('NOT running SCHED_FIFO' in m and 'OTHER' in m for m in rec['WARN'])
    assert any(m.startswith('stream forwarder started') for m in rec['INFO'])
    rec['WARN'].clear()
    node._fwd_stats = {'sched': 'FIFO20'}
    node._fwd_log_started()
    assert not rec['WARN']


def test_respawn_at_arm_passes_no_pdeathsig_the_startup_spawn_keeps_it(monkeypatch):
    _params(monkeypatch, {'stream_forwarder': True})
    import teensy_link.stream_forwarder as sf
    kws = []
    real = sf.ForwarderProcess

    def spy(*a, **k):
        kws.append(dict(k))
        return real(*a, **k)
    monkeypatch.setattr(sf, 'ForwarderProcess', spy)
    teensy, client, node = _build_paired_node()
    try:
        assert kws[0].get('pdeathsig', True) is True
        old = node._fwd
        os.kill(old.pid, signal.SIGKILL)
        assert _wait_until(lambda: not old.alive(), timeout=5.0)
        node._set_mpc_active(False)
        ok, why = node._fwd_ensure_running()
        assert ok, why
        assert kws[1]['pdeathsig'] is False
    finally:
        _teardown(teensy, client, node)
