"""tools/probes/bridge_stall_phase.py on synthetic input (FEAT-72 per-arm stall phase).

A synthetic launch log (stall lines in the bridge's own format) and a synthetic MCAP
with CDR DiagnosticStatus /link_status messages: the stall starts are placed by
construction, so the shares are known exactly.
"""
from __future__ import annotations

import importlib.util
import pathlib
import struct

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location(
    'bridge_stall_phase', ROOT / 'tools' / 'probes' / 'bridge_stall_phase.py')
bsp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bsp)

T0 = 1796028700.0      # a 2026-11-30 wall second; ticks at T0 + 0.1 k + 0.003
TICK_PHASE = 0.003
CB_MS = 12.0           # callback duration: recv = tick + 12 ms


def _cdr_str(buf: bytearray, s: str) -> None:
    while len(buf) % 4:
        buf.append(0)
    b = s.encode() + b'\x00'
    buf += struct.pack('<I', len(b)) + b


def encode_diag_status(level: int, name: str, kv) -> bytes:
    body = bytearray([level])
    _cdr_str(body, name)
    _cdr_str(body, '')
    _cdr_str(body, 'teensy')
    while len(body) % 4:
        body.append(0)
    body += struct.pack('<I', len(kv))
    for k, v in kv:
        _cdr_str(body, k)
        _cdr_str(body, v)
    return b'\x00\x01\x00\x00' + bytes(body)


def _stall_line(gap_ms: float, end: float, kind: str = 'setpoint') -> str:
    return ('%.7f [teensy_bridge_node-11] [INFO] [%.9f] [teensy_bridge_node]: %s loop stall: '
            'gap %.1f ms ending at %.6f (forward gap %.1f ms)\n'
            % (end + 0.08, end + 0.08, kind, gap_ms, end, gap_ms + 2))


def _write_bag(path: pathlib.Path, n_ticks: int, extra_kv=(), with_tick=True) -> None:
    from mcap.writer import Writer
    path.mkdir()
    with open(path / 'bag_0.mcap', 'wb') as f:
        w = Writer(f)
        w.start()
        sid = w.register_schema('diagnostic_msgs/msg/DiagnosticStatus', 'ros2msg', b'')
        cid = w.register_channel('/link_status', 'cdr', sid)
        oid = w.register_channel('/other', 'cdr', sid)
        for k in range(n_ticks):
            tick = T0 + 0.1 * k + TICK_PHASE
            kv = [('link_alive', '1')] + list(extra_kv)
            if with_tick:
                kv.append(('tick_wall_s', '%.6f' % tick))
            recv_ns = int(round((tick + CB_MS / 1e3) * 1e9))
            w.add_message(cid, log_time=recv_ns, data=encode_diag_status(0, 'link', kv),
                          publish_time=recv_ns)
            w.add_message(oid, log_time=recv_ns + 1000, data=encode_diag_status(0, 'x', []),
                          publish_time=recv_ns + 1000)
        w.finish()


def test_cdr_round_trip():
    kv = [('a', '1'), ('tick_wall_s', '1796028700.123456'), ('odd', 'xyz')]
    lvl, name, got = bsp.decode_diag_status(encode_diag_status(2, 'nm', kv))
    assert (lvl, name, got) == (2, 'nm', kv)


def test_parse_log_reads_both_stall_kinds_and_the_switch_line():
    lines = [_stall_line(25.3, T0 + 1.0), _stall_line(31.0, T0 + 2.0, 'forwarder'),
             'x [teensy_bridge_node-11] [INFO] [1] [teensy_bridge_node]: setpoint loop stall: '
             '3 further event(s) not listed (cap 16 lines per tick)\n',
             'x [teensy_bridge_node-11] [INFO] [1] [teensy_bridge_node]: FEAT-72 '
             'bridge_gil_switch_interval_ms ON: GIL switch interval set to 1.000 ms '
             '(in force 1.000 ms; Python default 5 ms)\n',
             'x [trajectory_node-3] [INFO] [1] [trajectory_node]: setpoint loop stall: '
             'gap 99.0 ms ending at 1.0\n']
    log = bsp.parse_log(lines)
    assert [s['kind'] for s in log['stalls']] == ['setpoint', 'forwarder']
    assert log['stalls'][0]['start'] == pytest.approx(T0 + 1.0 - 0.0253)
    assert log['switch_ms'] == 1.0


def test_share_in_window_edges():
    refs = np.array([10.0, 10.1, 10.2])
    starts = np.array([9.976, 9.9755, 9.9745, 10.0, 10.05, 10.199])
    # recv window [-25, 0): 9.976 and 9.9755 in, 9.9745 out, 10.0 out (d = 0), 10.199 in
    assert bsp.share_in_window(starts, refs, -0.025, 0.0) == 3
    # tick window [0, 25): 10.0 in; 10.05 out
    assert bsp.share_in_window(starts, refs, 0.0, 0.025) == 1
    assert bsp.share_in_window(np.array([]), refs, 0.0, 0.025) == 0


def test_end_to_end_on_a_synthetic_arm(tmp_path):
    n_ticks = 600                                   # 60 s
    lines = []
    # 40 stalls of 30 ms that start 2 ms after a tick (the GIL-contention shape) and
    # 20 of 22 ms that start 65 ms after a tick (away from it).
    for k in range(10, 50):
        start = T0 + 0.1 * k + TICK_PHASE + 0.002
        lines.append(_stall_line(30.0, start + 0.030))
    for k in range(100, 120):
        start = T0 + 0.1 * k + TICK_PHASE + 0.065
        lines.append(_stall_line(22.0, start + 0.022))
    lines.append(_stall_line(40.0, T0 + 500.0))     # after the bag: not counted
    log_path = tmp_path / 'launch.log'
    log_path.write_text(''.join(lines))
    bag = tmp_path / 'bag'
    _write_bag(bag, n_ticks, extra_kv=[('gil_switch_interval_ms', '1.000')])

    log = bsp.parse_log(log_path.read_text().splitlines())
    ls = bsp.read_link_status(str(bag))
    assert len(ls['recv']) == n_ticks and len(ls['tick']) == n_ticks
    res = bsp.analyse(log, ls, window_ms=25.0, min_gaps_ms=(20.0, 30.0), reps=50)
    r20, r30 = res['rows']
    assert (r20['n'], r20['n_outside_bag']) == (60, 1)
    # recv = tick + 12 ms: a start 2 ms after the tick is 10 ms before the publish (in);
    # 65 ms after the tick is 53 ms after the publish (out)
    assert r20['recv']['count'] == 40 and r20['tick']['count'] == 40
    assert r30['n'] == 40 and r30['recv']['share'] == 1.0 and r30['tick']['share'] == 1.0
    assert r30['recv']['p'] < 0.05 and r30['recv']['null_mean'] < 20
    assert r20['tick']['hist_10ms_after_ref'][0] == 40     # all within [0, 10) ms of a tick
    assert r20['tick']['hist_10ms_after_ref'][6] == 20
    assert bsp.arm_of(res) == 'forwarder off, GIL switch 1.000 ms'
    assert 'stalls >= 30 ms: 40' in bsp.render(res, 'C')


def test_older_bag_without_tick_stamps_falls_back_to_recv(tmp_path):
    bag = tmp_path / 'bag'
    _write_bag(bag, 100, extra_kv=[('stream_forwarder', '1')], with_tick=False)
    log = bsp.parse_log([_stall_line(30.0, T0 + 1.0 + TICK_PHASE + 0.032, 'forwarder')])
    res = bsp.analyse(log, bsp.read_link_status(str(bag)), reps=0)
    assert 'tick' not in res['rows'][0] and res['rows'][0]['recv']['count'] == 1
    assert bsp.arm_of(res) == 'forwarder on, GIL switch default'
    assert 'no tick_wall_s' in bsp.render(res, 'B')


def test_main_writes_json(tmp_path, capsys):
    bag = tmp_path / 'bag'
    _write_bag(bag, 50)
    log_path = tmp_path / 'launch.log'
    log_path.write_text(_stall_line(25.0, T0 + 1.0 + TICK_PHASE + 0.027))
    out = tmp_path / 'out'
    assert bsp.main([str(log_path), str(bag), '--reps', '10', '--label', 'A',
                     '--out', str(out)]) == 0
    files = list(out.glob('A_*.json'))
    assert len(files) == 1
    assert 'bridge stall phase [A]' in capsys.readouterr().out
