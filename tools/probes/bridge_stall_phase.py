#!/usr/bin/env python3
"""Bridge setpoint-loop stalls against the bridge's own 10 Hz /link_status tick (FEAT-72).

Question: what share of the bridge's loop stalls (``setpoint loop stall`` lines, or
``forwarder loop stall`` lines in arm B) START in the 25 ms before a /link_status
publish, i.e. while the node's 10 Hz timer callbacks run? 2026-11-30 (launch 2): 66 %
of 709 stalls >= 20 ms and 55 % of 65 stalls >= 30 ms against a uniform 25 %
(offline unit bridge-stall, the debrief's FEAT-72 progress note). Run it once per
FEAT-72 arm (A forwarder off, B forwarder on, C forwarder off with
``bridge_gil_switch_interval_ms:=1``); a fix of the GIL contention shows as the
share falling to the uniform expectation and the count falling.

Inputs: the launch's ``launch.log`` and its bag directory (MCAP). Two tick references:
  * ``recv``: the recorder's receive time of each /link_status message. It is the END
    of the ~590-line callback plus DDS delivery, so this is the reference the
    2026-11-30 numbers used: share of stall starts in [recv - window, recv).
  * ``tick``: the ``tick_wall_s`` key (wall time the callback STARTED, added
    2026-11-30 with ``bridge_gil_switch_interval_ms``); share of stall starts in
    [tick, tick + window). Absent in older bags: reported as such.
Both clocks are the Jetson's wall clock, as the stall line's ``ending at`` epoch.
Each share carries a shuffled-phase null (every stall start moved by U(-0.5, 0.5) s,
seeded), so a share is read against chance, not against a hope.

The launch log also names the arm: a ``bridge_gil_switch_interval_ms ON`` line or the
bag's ``gil_switch_interval_ms`` key (C), the bag's ``stream_forwarder`` key (B).

usage: python tools/probes/bridge_stall_phase.py <launch.log> <bag dir>
           [--window-ms 25] [--min-gap-ms 20 30] [--reps 2000] [--label A] [--out DIR]
Output: text on stdout and JSON under temp/probes/bridge_stall_phase/<label>_<ts>.json.
Test: tests/sim/test_bridge_stall_phase.py (synthetic log and MCAP).
Logbook: logbook/2026-11-30-bridge-gil-switch-interval-switch.md
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import re
import struct
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
TICK_PERIOD_S = 0.1   # the bridge's /link_status timer (teensy_bridge_node.py, 10 Hz)

_STALL = re.compile(r'\[teensy_bridge_node[^\]]*\].*?(setpoint|forwarder) loop stall: '
                    r'gap ([\d.]+) ms ending at ([\d.]+)')
_SWITCH_ON = re.compile(r'bridge_gil_switch_interval_ms ON: .*?in force ([\d.]+) ms')


def parse_log(lines) -> Dict:
    """Stall events and the switch line from launch-log lines."""
    stalls: List[Dict] = []
    switch_ms = None
    for raw in lines:
        m = _STALL.search(raw)
        if m:
            kind, gap, end = m.groups()
            g, e = float(gap), float(end)
            stalls.append({'kind': kind, 'gap_ms': g, 'end': e, 'start': e - g / 1e3})
            continue
        m = _SWITCH_ON.search(raw)
        if m:
            switch_ms = float(m.group(1))
    return {'stalls': stalls, 'switch_ms': switch_ms}


# ── CDR (little-endian) diagnostic_msgs/DiagnosticStatus ───────────────────────────────

def _cdr_string(buf: bytes, off: int) -> Tuple[str, int]:
    off = (off + 3) & ~3                     # align 4, relative to the CDR body
    n = struct.unpack_from('<I', buf, off)[0]
    off += 4
    s = buf[off:off + n].rstrip(b'\x00').decode('utf-8', 'replace')
    return s, off + n


def decode_diag_status(data: bytes) -> Tuple[int, str, List[Tuple[str, str]]]:
    """(level, name, [(key, value), ...]) of a CDR DiagnosticStatus (4-byte header first)."""
    body = data[4:]
    level = body[0]
    off = 1
    name, off = _cdr_string(body, off)
    _msg, off = _cdr_string(body, off)
    _hw, off = _cdr_string(body, off)
    off = (off + 3) & ~3
    count = struct.unpack_from('<I', body, off)[0]
    off += 4
    kv = []
    for _ in range(count):
        k, off = _cdr_string(body, off)
        v, off = _cdr_string(body, off)
        kv.append((k, v))
    return level, name, kv


def read_link_status(bag_dir: str, topic: str = '/link_status') -> Dict:
    """Receive times, tick_wall_s stamps and the arm keys of every /link_status message."""
    from mcap.reader import make_reader
    recv, tick = [], []
    keys = {'gil_switch_interval_ms': set(), 'stream_forwarder': set()}
    files = sorted(glob.glob(os.path.join(bag_dir, '*.mcap')))
    if not files:
        raise SystemExit('no .mcap file in %s' % bag_dir)
    for fn in files:
        with open(fn, 'rb') as f:
            for _schema, _ch, msg in make_reader(f).iter_messages(topics=[topic]):
                recv.append(msg.log_time / 1e9)
                try:
                    _lvl, _name, kv = decode_diag_status(msg.data)
                except (struct.error, IndexError):
                    continue
                d = dict(kv)
                if 'tick_wall_s' in d:
                    tick.append(float(d['tick_wall_s']))
                for k in keys:
                    if k in d:
                        keys[k].add(d[k])
    return {'recv': np.sort(np.array(recv)), 'tick': np.sort(np.array(tick)),
            'keys': {k: sorted(v) for k, v in keys.items()}}


# ── the statistic ───────────────────────────────────────────────────────────────────────

def share_in_window(starts: np.ndarray, refs: np.ndarray, lo_s: float, hi_s: float) -> int:
    """Count of starts s with some reference r such that lo_s <= s - r < hi_s
    (recv: [-window, 0), the start precedes the publish; tick: [0, window))."""
    if len(starts) == 0 or len(refs) == 0:
        return 0
    refs = np.sort(refs)
    hit = np.zeros(len(starts), dtype=bool)
    # the window spans < one period, so the two neighbouring references cover it
    i = np.searchsorted(refs, starts)
    for j in (i - 1, i, i + 1):
        jj = np.clip(j, 0, len(refs) - 1)
        d = starts - refs[jj]
        hit |= (d >= lo_s) & (d < hi_s)
    return int(hit.sum())


def shuffled_p(starts: np.ndarray, refs: np.ndarray, lo_s: float, hi_s: float, obs: int,
               reps: int, seed: int = 1) -> Tuple[float, float]:
    """(p, null mean): each start moved by U(-0.5, 0.5) s, the count recomputed."""
    rng = np.random.default_rng(seed)
    ge, tot = 0, 0
    for _ in range(reps):
        c = share_in_window(starts + rng.uniform(-0.5, 0.5, size=len(starts)), refs, lo_s, hi_s)
        ge += c >= obs
        tot += c
    return (ge + 1) / (reps + 1), tot / max(1, reps)


def phase_histogram(starts: np.ndarray, refs: np.ndarray, bin_ms: float = 10.0) -> List[int]:
    """Histogram of (start - preceding reference) over one period, ``bin_ms`` bins."""
    if len(starts) == 0 or len(refs) == 0:
        return []
    refs = np.sort(refs)
    i = np.clip(np.searchsorted(refs, starts, side='right') - 1, 0, len(refs) - 1)
    d = np.mod(starts - refs[i], TICK_PERIOD_S) * 1e3
    nb = int(round(TICK_PERIOD_S * 1e3 / bin_ms))
    h, _ = np.histogram(d, bins=nb, range=(0.0, TICK_PERIOD_S * 1e3))
    return [int(x) for x in h]


def analyse(log: Dict, ls: Dict, window_ms: float = 25.0,
            min_gaps_ms: Sequence[float] = (20.0, 30.0), reps: int = 2000) -> Dict:
    stalls = log['stalls']
    w = window_ms / 1e3
    out = {'window_ms': window_ms, 'uniform_share': w / TICK_PERIOD_S,
           'n_link_status': int(len(ls['recv'])), 'n_tick_stamps': int(len(ls['tick'])),
           'kinds': sorted({s['kind'] for s in stalls}),
           'arm_keys': ls['keys'], 'switch_ms_log': log['switch_ms'], 'rows': []}
    span = (ls['recv'][0], ls['recv'][-1]) if len(ls['recv']) else (0.0, -1.0)
    for mg in min_gaps_ms:
        st = np.array([s['start'] for s in stalls
                       if s['gap_ms'] >= mg and span[0] <= s['start'] <= span[1]])
        row = {'min_gap_ms': mg, 'n': int(len(st)),
               'n_outside_bag': int(sum(1 for s in stalls if s['gap_ms'] >= mg)) - int(len(st))}
        refs = [('recv', ls['recv'], -w, 0.0)]
        if len(ls['tick']) >= 0.9 * max(1, len(ls['recv'])):
            refs.append(('tick', ls['tick'], 0.0, w))
        for name, r, lo, hi in refs:
            c = share_in_window(st, r, lo, hi)
            p, null = shuffled_p(st, r, lo, hi, c, reps) if len(st) and reps else (None, None)
            row[name] = {'count': c, 'share': (c / len(st)) if len(st) else None,
                         'null_mean': null, 'p': p,
                         'window_rel_ms': [lo * 1e3, hi * 1e3],
                         'hist_10ms_after_ref': phase_histogram(st, r)}
        out['rows'].append(row)
    return out


def arm_of(res: Dict) -> str:
    k = res['arm_keys']
    fwd = '1' in k.get('stream_forwarder', [])
    sw = k.get('gil_switch_interval_ms') or ([] if res['switch_ms_log'] is None
                                             else ['%.3f' % res['switch_ms_log']])
    return '%s%s' % ('forwarder on' if fwd else 'forwarder off',
                     (', GIL switch %s ms' % ','.join(sw)) if sw else ', GIL switch default')


def render(res: Dict, label: str) -> str:
    lines = ['bridge stall phase [%s] (%s): %d /link_status, %d tick stamps, stall kinds %s'
             % (label, arm_of(res), res['n_link_status'], res['n_tick_stamps'],
                ','.join(res['kinds']) or '-')]
    if res['n_tick_stamps'] == 0:
        lines.append('  no tick_wall_s in this bag (older bridge): recv reference only')
    for row in res['rows']:
        lines.append('  stalls >= %.0f ms: %d (%d outside the bag)'
                     % (row['min_gap_ms'], row['n'], row['n_outside_bag']))
        for name in ('recv', 'tick'):
            r = row.get(name)
            if r is None:
                continue
            sh = 'n/a' if r['share'] is None else '%.0f%%' % (100 * r['share'])
            nm = 'n/a' if r['null_mean'] is None else '%.1f' % r['null_mean']
            pv = 'n/a' if r['p'] is None else '%.4f' % r['p']
            lines.append('    %-4s [%+.0f, %+.0f) ms: %d = %s (uniform %.0f%%, shuffled null %s, '
                         'p %s); 10 ms bins after the ref: %s'
                         % (name, r['window_rel_ms'][0], r['window_rel_ms'][1], r['count'], sh,
                            100 * res['uniform_share'], nm, pv, r['hist_10ms_after_ref']))
    return '\n'.join(lines)


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('launch_log')
    ap.add_argument('bag_dir')
    ap.add_argument('--window-ms', type=float, default=25.0)
    ap.add_argument('--min-gap-ms', type=float, nargs='+', default=[20.0, 30.0])
    ap.add_argument('--reps', type=int, default=2000)
    ap.add_argument('--label', default='arm')
    ap.add_argument('--out', default=os.path.join(REPO, 'temp', 'probes', 'bridge_stall_phase'))
    a = ap.parse_args(argv)
    with open(os.path.expanduser(a.launch_log), errors='replace') as f:
        log = parse_log(f)
    ls = read_link_status(os.path.expanduser(a.bag_dir))
    res = analyse(log, ls, a.window_ms, a.min_gap_ms, a.reps)
    res.update(label=a.label, launch_log=a.launch_log, bag_dir=a.bag_dir)
    print(render(res, a.label))
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, '%s_%s.json' % (a.label, time.strftime('%Y%m%d-%H%M%S')))
    with open(path, 'w') as f:
        json.dump(res, f, indent=1, default=lambda o: o.tolist() if hasattr(o, 'tolist') else str(o))
    print('json:', path)
    return 0


if __name__ == '__main__':
    sys.exit(main())
