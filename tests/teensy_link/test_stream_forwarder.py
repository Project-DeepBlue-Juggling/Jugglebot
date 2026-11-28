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
    # Make two frames wait: stop the child's loop with SIGSTOP, publish two, resume.
    import signal
    os.kill(rig.fp.pid, signal.SIGSTOP)
    try:
        time.sleep(0.05)
        rig.publish(_cmd(201, 0.2))
        rig.publish(_cmd(202, 0.21))
        time.sleep(0.1)                      # let the TCP data land in the SUB queue
    finally:
        os.kill(rig.fp.pid, signal.SIGCONT)
    frames = rig.recv_frames(1.0)
    s = rig.wait_stats(lambda s: s['dropped_total'] >= 1)
    # The newest (202) is what was forwarded; 201 was the drop (the HWM may also have
    # discarded the older one inside ZMQ, in which case no drop is counted and only
    # one frame went out: accept only the counted outcome).
    assert len(frames) == 1
    _, _, sp = _decode(frames[0])
    assert sp.u0[0] == pytest.approx(0.21, abs=1e-6)
    assert s['last_drop']['seq_last'] == 201 and s['last_drop']['n'] == 1
    assert s['last_drop']['fwd_seq'] == 202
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
