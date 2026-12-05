"""Stream forwarder (teensy_link/stream_forwarder.py): I-STREAM-3 and the forward path.

Deterministic: ephemeral ZMQ and UDP ports, polling with generous deadlines (never an
assertion on how fast the box is). No wall-clock-sensitive assertion, so no `serial`.
"""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import msgpack
import pytest
import zmq

from teensy_link import protocol as p
from teensy_link.setpoint_pump import SetpointPump
from teensy_link.stream_forwarder import (
    ForwarderProcess, LoopGapHistogram, drain_newest, percentile_min_p50_max,
    MSG_CONFIG, MSG_ENABLE, MSG_DISABLE, MSG_LINK, MSG_SHUTDOWN)

REPO = Path(__file__).resolve().parents[2]
_MM = (1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
PUMP_KW = dict(mm_to_rev=list(_MM), max_step_rev=0.3)


# ── I-STREAM-3: no rclpy ────────────────────────────────────────────────────

def test_import_does_not_pull_rclpy():
    """I-STREAM-3's test: importing the forwarder (and running its arg parser module
    scope) must leave rclpy and the ROS package out of sys.modules."""
    code = ("import sys; import teensy_link.stream_forwarder as m; "
            "bad=[k for k in sys.modules if k.split('.')[0] in "
            "('rclpy','jugglebot','numpy','rosidl_runtime_py')]; "
            "print('BAD', bad) if bad else print('CLEAN')")
    env = dict(os.environ, PYTHONPATH=str(REPO))
    out = subprocess.run([sys.executable, '-c', code], env=env, capture_output=True,
                         text=True, timeout=60, cwd='/')
    assert out.stdout.strip() == 'CLEAN', out.stdout + out.stderr


# ── pure helpers, injected clock ────────────────────────────────────────────

def test_loop_gap_histogram_bins_and_window():
    h = LoopGapHistogram()
    t = 100.0
    assert h.record(t) is None                       # first sample: no gap
    for gap_ms in (3.0, 7.0, 12.0, 30.0, 60.0):
        t += gap_ms / 1e3
        h.record(t)
    s = h.snapshot_and_reset()
    assert s['n'] == 5
    assert (s['gt5'], s['gt10'], s['gt25'], s['gt50']) == (4, 3, 2, 1)
    assert s['max_ms'] == pytest.approx(60.0)
    t += 0.002
    h.record(t)                                      # the previous time survives the reset
    s2 = h.snapshot_and_reset()
    assert s2['n'] == 1 and s2['max_ms'] == pytest.approx(2.0) and s2['gt5'] == 0


def test_loop_gap_restart_skips_the_disabled_period():
    h = LoopGapHistogram()
    h.record(1.0)
    h.restart()
    assert h.record(500.0) is None
    assert h.snapshot_and_reset()['n'] == 0


def test_drain_newest_counts_and_keeps_oldest_and_newest():
    frames = [{'seq': i} for i in (1, 2, 3, 4)]
    it = iter(frames)
    r = drain_newest(lambda: next(it, None))
    assert r.latest == {'seq': 4}
    assert r.n_dropped == 3
    assert r.oldest_dropped == {'seq': 1} and r.newest_dropped == {'seq': 3}
    r = drain_newest(lambda: None)
    assert r.latest is None and r.n_dropped == 0
    it = iter([{'seq': 9}])
    r = drain_newest(lambda: next(it, None))
    assert r.latest == {'seq': 9} and r.n_dropped == 0


def test_percentiles():
    assert percentile_min_p50_max([]) is None
    assert percentile_min_p50_max([3.0, 1.0, 2.0]) == (1.0, 2.0, 3.0)


# ── end to end: fake emitter + fake Teensy ──────────────────────────────────

def _cmd(seq, base):
    return {'type': 'setpoint_cmd', 'seq': seq,
            'motor_rev': [base + 0.01 * i for i in range(6)],
            'vel_mm_s': [0.0] * 6, 'cmd_next_mm': [0.0] * 6,
            'knot_epoch_us': int(time.time() * 1e6)}


class _Rig:
    def __init__(self, tmp_path):
        self.ctx = zmq.Context()
        self.pub = self.ctx.socket(zmq.PUB)
        self.pub.bind('tcp://127.0.0.1:*')
        self.addr = self.pub.getsockopt(zmq.LAST_ENDPOINT).decode()
        self.teensy = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.teensy.bind(('127.0.0.1', 0))
        self.teensy.settimeout(0.05)
        self.stall = str(tmp_path / 'stall.txt')
        self.fp = ForwarderProcess(sub_addr=self.addr,
                                   teensy_addr=('127.0.0.1', self.teensy.getsockname()[1]),
                                   stall_file=self.stall, sys_path=[str(REPO)])

    def publish(self, cmd):
        self.pub.send_multipart([b'setpoint', msgpack.packb(cmd, use_bin_type=True)])

    def publish_until_stats_show_sub(self):
        pass

    def recv_frames(self, wait_s=1.0):
        out, end = [], time.monotonic() + wait_s
        while time.monotonic() < end:
            try:
                out.append(self.teensy.recvfrom(4096)[0])
            except socket.timeout:
                if out:
                    break
        return out

    def wait_stats(self, pred, timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = self.fp.read_stats()
            if s and pred(s):
                return s
            time.sleep(0.02)
        raise AssertionError('stats never satisfied; last=%r' % (self.fp.last_stats,))

    def close(self):
        self.fp.kill()
        self.pub.close(0)
        self.teensy.close()
        self.ctx.term()


@pytest.fixture
def rig(tmp_path):
    r = _Rig(tmp_path)
    r.wait_stats(lambda s: True)                    # child is up and reporting
    # slow joiner: the SUB connected at child start; wait until a probe frame is seen
    # as discarded-while-disabled, so later publishes are not lost to the join.
    end = time.monotonic() + 15
    while time.monotonic() < end:
        r.publish(_cmd(0, 0.0))
        s = r.fp.read_stats()
        if s and s['discarded_disabled_total'] > 0:
            break
        time.sleep(0.02)
    else:
        raise AssertionError('SUB never joined')
    yield r
    r.close()


def _expected_wire(seq, cmd_list):
    """What the existing bridge path produces: SetpointPump.build + encode_frame."""
    pump = SetpointPump(**PUMP_KW)
    out = []
    for i, c in enumerate(cmd_list):
        sp, why = pump.build(c, 0)
        assert why is None
        out.append(p.Setpoint.unpack(sp.pack()))   # float32 round trip, as on the wire
    return out


def _decode(frame):
    msg_type, seq, payload = p.decode_frame(frame)[:3]
    return msg_type, seq, p.Setpoint.unpack(payload)


def test_end_to_end_gating_order_and_wire_bytes(rig):
    rig.fp.send(MSG_CONFIG, pump=PUMP_KW)
    rig.fp.send(MSG_LINK, allowed=True)
    # nothing is sent before ENABLE
    for i in range(3):
        rig.publish(_cmd(i, 0.1))
        time.sleep(0.03)
    assert rig.recv_frames(0.3) == []

    rig.fp.send(MSG_ENABLE)
    cmds = [_cmd(10 + i, 0.1 + 0.01 * i) for i in range(5)]
    got = []
    for c in cmds:
        rig.publish(c)
        got += rig.recv_frames(0.5)[:]
    assert len(got) == 5
    exp = _expected_wire(0, cmds)
    prev_seq = None
    for frame, e in zip(got, exp):
        mt, seq, sp = _decode(frame)
        assert mt == int(p.MsgType.SETPOINT)
        if prev_seq is not None:
            assert seq == (prev_seq + 1) & 0xFFFF
        prev_seq = seq
        assert sp.u0 == e.u0 and sp.u1 == e.u1 and sp.u2 == e.u2
        assert sp.v0 == e.v0 and sp.flags == e.flags and sp.torque_ff == e.torque_ff
        assert sp.t_origin_us > 0           # stamped at build time (wall clock)

    s = rig.wait_stats(lambda s: s['forwarded_total'] >= 5)
    assert s['enabled'] and s['link_allowed']
    assert s['lat_ms'] is not None or s['forwarded_total'] >= 5
    assert s['loop_gap']['n'] > 0 and 'gt10' in s['loop_gap']
    assert s['sched'] in ('OTHER',) or s['sched'].startswith(('FIFO', 'RR'))
    assert s['last_u0'] is not None and len(s['last_u0']) == p.NUM_LEGS

    # DISABLE: nothing more is sent
    rig.fp.send(MSG_DISABLE)
    rig.wait_stats(lambda s: not s['enabled'])
    rig.publish(_cmd(99, 0.1))
    assert rig.recv_frames(0.3) == []

    # link not allowed: nothing is sent either
    rig.fp.send(MSG_ENABLE)
    rig.fp.send(MSG_LINK, allowed=False)
    rig.wait_stats(lambda s: s['enabled'] and not s['link_allowed'])
    rig.publish(_cmd(100, 0.1))
    assert rig.recv_frames(0.3) == []

    rig.fp.send(MSG_SHUTDOWN)
    assert rig.fp.wait(10)


def test_newest_only_drain_counts_drop(rig):
    rig.fp.send(MSG_CONFIG, pump=PUMP_KW)
    rig.fp.send(MSG_LINK, allowed=True)
    rig.fp.send(MSG_ENABLE)
    rig.wait_stats(lambda s: s['enabled'] and s['link_allowed'])
    # Make two frames wait: stop the child with SIGSTOP, publish two, resume.
    # BUG-164: SIGSTOP freezes the WHOLE child, its ZMQ I/O thread included, so nothing
    # reaches the SUB queue while it is stopped (the pair waits in the kernel's TCP
    # buffer). After SIGCONT the I/O thread hands the frames over while the main loop
    # may already be draining, and under load (seen once, load average 19-23) the loop
    # forwards the older frame before the newer one is queued: two frames out, in order,
    # no drop counted, which the forwarder may legitimately do. So the round is repeated
    # until the counted outcome appears (at most 5 rounds; one round sufficed in every
    # run seen unloaded), and every round must forward its newest frame LAST.
    import signal
    counted = None
    for r in range(5):
        before = rig.wait_stats(lambda s: True)['dropped_total']
        old_seq, new_seq = 201 + 2 * r, 202 + 2 * r
        new_u = 0.21 + 0.02 * r
        os.kill(rig.fp.pid, signal.SIGSTOP)
        try:
            time.sleep(0.05)
            rig.publish(_cmd(old_seq, new_u - 0.01))
            rig.publish(_cmd(new_seq, new_u))
            time.sleep(0.1)                  # the pair is in the kernel buffer, not yet in ZMQ
        finally:
            os.kill(rig.fp.pid, signal.SIGCONT)
        frames = rig.recv_frames(1.0)
        assert 1 <= len(frames) <= 2
        _, _, sp = _decode(frames[-1])
        assert sp.u0[0] == pytest.approx(new_u, abs=1e-6)   # the newest is what went out last
        if len(frames) == 1:
            # one frame out: the older was drained and counted (the HWM of 2 cannot have
            # discarded it inside ZMQ, so an uncounted single frame fails here)
            counted = (rig.wait_stats(lambda s: s['dropped_total'] > before), old_seq, new_seq)
            break
    assert counted is not None, 'no round of 5 left both frames waiting together'
    s, old_seq, new_seq = counted
    assert s['last_drop']['seq_last'] == old_seq and s['last_drop']['n'] == 1
    assert s['last_drop']['fwd_seq'] == new_seq
    assert s['last_drop']['lag_ms'] is not None


def test_control_eof_exits_child(rig):
    rig.fp._sock.close()
    assert rig.fp.wait(10)


def test_parent_death_exits_child(tmp_path):
    """The spawning process dies while another process keeps the control socket's far end
    open, so EOF cannot be the cause: only PR_SET_PDEATHSIG / the getppid check can."""
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind('tcp://127.0.0.1:*')
    addr = pub.getsockopt(zmq.LAST_ENDPOINT).decode()
    script = tmp_path / 'spawner.py'
    script.write_text(
        "import os, sys, time\n"
        "sys.path.insert(0, %r)\n"
        "from teensy_link.stream_forwarder import ForwarderProcess\n"
        "fp = ForwarderProcess(sub_addr=%r, teensy_addr=('127.0.0.1', 9), sys_path=[%r])\n"
        "os.set_inheritable(fp._sock.fileno(), True)\n"
        "holder = os.posix_spawn('/bin/sleep', ['sleep', '60'], os.environ,\n"
        "    file_actions=[(os.POSIX_SPAWN_DUP2, fp._sock.fileno(), 77)])\n"
        "print(fp.pid, holder, flush=True)\n"
        "time.sleep(1.0)\n"          # let the child reach prctl
        "os._exit(0)\n" % (str(REPO), addr, str(REPO)))
    # The children inherit the pipes, so never wait for EOF: read one line, then the exit.
    sp = subprocess.Popen([sys.executable, str(script)], stdout=subprocess.PIPE,
                          stderr=subprocess.DEVNULL, text=True)
    child, holder = (int(x) for x in sp.stdout.readline().split())
    sp.wait(timeout=30)
    try:
        end = time.monotonic() + 10
        gone = False
        while time.monotonic() < end:
            try:
                state = Path('/proc/%d/stat' % child).read_text().rsplit(')', 1)[1].split()[0]
            except FileNotFoundError:
                gone = True
                break
            if state == 'Z':
                gone = True
                break
            time.sleep(0.05)
        assert gone, 'forwarder survived its parent'
    finally:
        for pid in (child, holder):
            try:
                os.kill(pid, 9)
            except ProcessLookupError:
                pass
        pub.close(0)
        ctx.term()


# ── audit fixes (2026-11-29): the control socket never blocks a caller ──────
def _bare_fp():
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    return ForwarderProcess._for_socket(a), b


def test_send_into_a_full_buffer_raises_oserror_and_never_blocks():
    fp, peer = _bare_fp()          # the peer never reads: the buffer fills
    try:
        t0 = time.monotonic()
        err = None
        for _ in range(100000):
            try:
                fp.send('hand_ff', k=1.0, pad='x' * 1000)
            except OSError as e:
                err = e
                break
        assert err is not None, 'a full socket buffer never surfaced'
        assert 'hand_ff' in str(err) and 'full' in str(err)
        assert time.monotonic() - t0 < 5.0
        assert fp._sock.gettimeout() == 0.0         # still non-blocking afterwards
    finally:
        fp._sock.close()
        peer.close()


def test_concurrent_send_and_drain_never_block():
    """The old send() flipped the shared socket to blocking, so a recv racing it could
    block (here: forever, the peer sends nothing). Every call is timed; join timeouts
    make a regression fail instead of hanging."""
    import threading
    fp, peer = _bare_fp()
    worst = {'send': 0.0, 'drain': 0.0}
    stop = threading.Event()

    def sender():
        while not stop.is_set():
            t0 = time.monotonic()
            try:
                fp.send('link', allowed=True)
            except OSError:
                pass
            worst['send'] = max(worst['send'], time.monotonic() - t0)

    def drainer():
        while not stop.is_set():
            t0 = time.monotonic()
            fp.drain_stats()
            worst['drain'] = max(worst['drain'], time.monotonic() - t0)

    ts = [threading.Thread(target=sender), threading.Thread(target=drainer),
          threading.Thread(target=drainer)]
    for t in ts:
        t.start()
    time.sleep(0.3)
    stop.set()
    for t in ts:
        t.join(5.0)
        assert not t.is_alive(), 'a control-socket call blocked'
    assert worst['send'] < 1.0 and worst['drain'] < 1.0, worst
    fp._sock.close()
    peer.close()


def test_drain_stats_reads_stats_and_sets_eof_on_close():
    fp, peer = _bare_fp()
    peer.send(msgpack.packb({'t': 'stats', 'x': 1}, use_bin_type=True))
    assert [m['x'] for m in fp.drain_stats()] == [1]
    peer.close()
    assert fp.drain_stats() == [] and fp.eof


# ── --no-pdeathsig ───────────────────────────────────────────────────────────
def _main_with_stubs(monkeypatch, argv):
    import teensy_link.stream_forwarder as sf
    calls = []
    monkeypatch.setattr(sf, 'set_pdeathsig', lambda *a, **k: calls.append('pdeathsig'))
    monkeypatch.setattr(sf, 'try_realtime', lambda prio: 'OTHER')

    class _Stub:
        def __init__(self, **kw):
            pass

        def run(self):
            return 0
    monkeypatch.setattr(sf, 'StreamForwarder', _Stub)
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        assert sf.main(['--fd', str(os.dup(a.fileno()))] + argv) == 0
    finally:
        a.close()
        b.close()
    return calls


def test_main_sets_pdeathsig_by_default_and_not_with_no_pdeathsig(monkeypatch):
    assert _main_with_stubs(monkeypatch, []) == ['pdeathsig']
    assert _main_with_stubs(monkeypatch, ['--no-pdeathsig']) == []


def test_forwarder_process_passes_no_pdeathsig_only_when_asked(monkeypatch):
    seen = []
    monkeypatch.setattr(os, 'posix_spawn', lambda py, argv, *a, **k: seen.append(list(argv)) or 4242)
    ForwarderProcess(sub_addr='tcp://127.0.0.1:1', teensy_addr=('127.0.0.1', 9),
                     sys_path=[str(REPO)])._sock.close()
    ForwarderProcess(sub_addr='tcp://127.0.0.1:1', teensy_addr=('127.0.0.1', 9),
                     sys_path=[str(REPO)], pdeathsig=False)._sock.close()
    assert '--no-pdeathsig' not in seen[0]
    assert '--no-pdeathsig' in seen[1]


# ── stats carry the reset generation, last-forward times and loop stalls ────
def _in_process_forwarder():
    from teensy_link.stream_forwarder import StreamForwarder
    a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    f = StreamForwarder(control=a, sub_addr='tcp://127.0.0.1:1', teensy_addr=('127.0.0.1', 9))
    return f, b


def _close_in_process(f, b):
    f._sub.close(0)
    f._ctx.term()
    f._ctl.close()
    f._udp.close()
    b.close()


def test_pump_reset_generation_is_echoed_in_stats():
    f, b = _in_process_forwarder()
    try:
        f._handle({'t': 'config', 'pump': PUMP_KW})
        f._handle({'t': 'pump_reset', 'gen': 7})
        f._send_stats()
        assert msgpack.unpackb(b.recv(65536), raw=False)['reset_gen'] == 7
    finally:
        _close_in_process(f, b)


def test_stats_report_the_last_forward_and_open_gap():
    f, b = _in_process_forwarder()
    try:
        f._send_stats()
        s = msgpack.unpackb(b.recv(65536), raw=False)
        assert s['last_fwd_mono'] is None and s['open_gap_ms'] is None
        f._last_fwd_mono, f._last_fwd_wall = time.monotonic() - 0.09, 1795850000.0
        f._send_stats()
        s = msgpack.unpackb(b.recv(65536), raw=False)
        assert s['last_fwd_wall'] == 1795850000.0
        assert 90.0 <= s['open_gap_ms'] < 1000.0
        assert s['open_gap_ms'] == pytest.approx((s['stats_mono'] - s['last_fwd_mono']) * 1e3)
    finally:
        _close_in_process(f, b)


def test_loop_stalls_are_recorded_with_their_end_time_bounded_and_cleared():
    from teensy_link.stream_forwarder import MAX_STALLS_PER_STATS
    f, b = _in_process_forwarder()
    try:
        f._last_fwd_mono = 100.0
        f._note_stall(1795850001.234567, 47.0, 100.052)
        f._send_stats()
        s = msgpack.unpackb(b.recv(65536), raw=False)
        (end, gap, fwd), = s['stalls']
        assert end == 1795850001.234567 and gap == 47.0 and fwd == pytest.approx(52.0)
        assert s['stalls_lost'] == 0
        for i in range(MAX_STALLS_PER_STATS + 5):
            f._note_stall(1.0 + i, 30.0, 100.0)
        f._send_stats()
        s = msgpack.unpackb(b.recv(65536), raw=False)
        assert len(s['stalls']) == MAX_STALLS_PER_STATS and s['stalls_lost'] == 5
        f._send_stats()
        s = msgpack.unpackb(b.recv(65536), raw=False)
        assert s['stalls'] == [] and s['stalls_lost'] == 0
    finally:
        _close_in_process(f, b)
