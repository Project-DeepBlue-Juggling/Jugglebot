#!/usr/bin/env python3
"""Seed the learned human Catch's rows (I-LEARN-3) from extracted Throw records.

    python tools/human_catch_seed.py rows --records R.pkl --out ROWS.csv \
        [--aims-out AIMS.csv] [--truth-max-extrap-ms 30] [--min-truth-samples 20]
    python tools/human_catch_seed.py backtest --rows ROWS.csv --aims AIMS.csv \
        [--mode sequential|frozen] [--train-day 12-02] [--test-day 12-06] \
        [--heading-bw-deg 30] [--min-throws 3] [--truth-max-extrap-ms 30]

``rows`` writes the ``human_catch_v1.csv`` rows (``HumanCatchMemory``'s
header, ``source`` = ``bag``) and, with ``--aims-out``, one line per Throw
for scoring an aim (the logged aim minus the true crossing and the aim's
source revision), all in the schedule frame.  ``backtest`` replays a law over
those two files: learned in flown order from an empty file (``sequential``)
or learned on one day and applied frozen to another (``frozen``), and prints
how many aims fall within 35 / 45 / 55 mm.

**Input: per-Throw records**, a pickled list of dicts, one per human Throw,
as the 2026-12-06 probe's ``build.py`` made them from two bags'
``/human_throws``, ``/mocap_data`` (the ball's samples, associated by the
probe) and ``/robot_frame``: ``day``, ``key`` (track_id, flight_seq), ``t``,
``out`` (outcome), ``edge`` (aim clipped to the box edge: not scored),
``T``/``P`` (sample times s and world xyz mm), ``zp`` (Catch plane z,
world), ``gxy`` (the Fit's horizontal gravity), ``R``/``o`` (world -> Robot
frame rotation and origin), ``off`` (Robot -> schedule frame xy offset),
``aim_s`` (the logged aim, schedule frame) and ``revs`` (each revision's
``stamp``, ``t_last``, ``fs`` flight start, ``lt`` landing time, ``land_w``
logged Landing).  Reading a bag directly is NOT built here (the association
of markers to a ball is the probe's, and bags are not read on the loaded
box): that front end is the live writer's job in Unit 2, or a follow-up.

Each revision's Fit is re-run from the samples (gravity fixed, two passes,
12 mm residual gate, window flight start to the revision's last sample:
``FlightFit.fit``'s method, which reproduced the logged Landing to a median
1.1 mm on 999 revisions) to get its Landing, arrival velocity and window.
The true crossing is ``tracking.crossing_truth.CrossingTruth``.  Writes
only where ``--out`` says; never into ``temp/learn`` unless told to.
"""

from __future__ import annotations

import argparse
import csv
import os
import pickle
import sys

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_ROOT, 'ros_ws', 'src', 'jugglebot'))

from jugglebot.motion.skills import human_catch_learner as hcl  # noqa: E402
from jugglebot.tracking.crossing_truth import CrossingTruth, G_MMPS2  # noqa: E402

AIMS_HEADER = ['day', 't_abs_s', 'track_id', 'flight_seq', 'scored',
               'aim_err_x_mm', 'aim_err_y_mm', 'src_lg_s', 'src_span_s',
               'src_head_x', 'src_head_y', 'truth_extrap_ms', 'outcome']


def _lsfit(T, P, gxy):
    """``FlightFit.fit`` emulation: gravity fixed, two passes, 12 mm gate,
    t_ref = last sample.  Returns (p0, v0, t_ref)."""
    t_ref = T[-1]
    mask = np.ones(len(T), bool)
    for _ in range(2):
        tau = T[mask] - t_ref
        A = np.c_[np.ones_like(tau), tau]
        tg = P[mask].copy()
        tg[:, 2] += 0.5 * G_MMPS2 * tau ** 2
        tg[:, 0] -= 0.5 * gxy[0] * tau ** 2
        tg[:, 1] -= 0.5 * gxy[1] * tau ** 2
        C = np.linalg.lstsq(A, tg, rcond=None)[0]
        pred = C[0] + C[1] * tau[:, None]
        pred[:, 2] -= 0.5 * G_MMPS2 * tau ** 2
        pred[:, 0] += 0.5 * gxy[0] * tau ** 2
        pred[:, 1] += 0.5 * gxy[1] * tau ** 2
        keep = np.linalg.norm(P[mask] - pred, axis=1) <= 12.0
        if keep.all():
            break
        idx = np.nonzero(mask)[0]
        mask = np.zeros(len(T), bool)
        mask[idx[keep]] = True
    return C[0], C[1], t_ref


def _landing(p0, v0, zp, gxy):
    r = np.roots([-0.5 * G_MMPS2, v0[2], p0[2] - zp])
    r = r[np.isreal(r)].real
    r = r[r > 0]
    t = r.min()
    xy = np.array([p0[0] + v0[0] * t + 0.5 * gxy[0] * t * t,
                   p0[1] + v0[1] * t + 0.5 * gxy[1] * t * t])
    return xy, v0[:2] + gxy * t


def _cut(T, P, zp):
    o = np.argsort(T)
    T, P = T[o], P[o]
    desc = np.r_[False, np.diff(P[:, 2]) < 0]
    bad = np.nonzero(desc & (P[:, 2] < zp + 45.0))[0]
    k = bad[0] if bad.size else len(T)
    return T[:k], P[:k]


def throw_rows(L, *, max_extrap_ms=30.0, min_truth_samples=20):
    """``(rows, aim_line, truth)`` for one record: rows in the schedule
    frame; ``aim_line`` the scoring line (None without a usable truth or
    source revision); ``truth`` the ``CrossingResult``."""
    T, P = _cut(np.asarray(L['T'], float), np.asarray(L['P'], float),
                L['zp'])
    gxy = np.asarray(L['gxy'], float)
    ct = CrossingTruth(L['zp'], gxy, min_samples=min_truth_samples,
                       max_extrap_ms=max_extrap_ms)
    for t, p in zip(T, P):
        ct.add(t, p)
    tr = ct.result()
    if tr is None or tr.reason in ('SAMPLES', 'NO_CROSSING'):
        return [], None, tr
    R = np.asarray(L['R'], float)
    o = np.asarray(L['o'], float)
    off = np.asarray(L['off'], float)

    def rot(d):
        return (R.T @ np.r_[d[0], d[1], 0.0])[:2]

    def to_s(xy):
        return (R.T @ (np.r_[xy[0], xy[1], L['zp']] - o))[:2] - off

    truth_s = to_s(tr.xy)
    rows = []
    best = None
    for i, rv in enumerate(sorted(L['revs'], key=lambda r: r['stamp'])):
        i1 = np.searchsorted(T, rv['t_last'] + 1e-4)
        i0 = np.searchsorted(T, rv['fs'] - 1e-4)
        Tw, Pw = T[i0:i1], P[i0:i1]
        if len(Tw) < 8:
            continue
        p0, v0, _ = _lsfit(Tw, Pw, gxy)
        xy_w, vl_w = _landing(p0, v0, L['zp'], gxy)
        lg = float(rv['lt'] - Tw[-1])
        span = float(Tw[-1] - Tw[0])
        row = hcl.make_row(
            fit_xy=to_s(xy_w), truth_xy=truth_s, vel_xy=rot(vl_w), lg_s=lg,
            span_s=span, t_abs_s=tr.t_s, track_id=L['key'][0],
            flight_seq=L['key'][1], revision=i,
            truth_extrap_ms=tr.extrap_s * 1000.0, outcome=str(L.get('out', '')),
            source='bag')
        if row is None:
            continue
        rows.append(row)
        d = float(np.linalg.norm(to_s(np.asarray(rv['land_w'], float)[:2])
                                 - np.asarray(L['aim_s'], float)))
        if best is None or d < best[0]:
            best = (d, row)
    if not rows or tr.reason or best is None:
        return rows, None, tr
    src = best[1]
    err = np.asarray(L['aim_s'], float) - truth_s
    aim = [L['day'], '%.4f' % tr.t_s, '%d' % L['key'][0], '%d' % L['key'][1],
           '%d' % (0 if L.get('edge') else 1), '%.2f' % err[0],
           '%.2f' % err[1], '%.5f' % src.lg_s, '%.5f' % src.span_s,
           '%.6f' % src.head_x, '%.6f' % src.head_y,
           '%.2f' % (tr.extrap_s * 1000.0), str(L.get('out', ''))]
    return rows, aim, tr


def load_aims(path):
    with open(path, newline='') as f:
        rd = csv.reader(f)
        if next(rd) != AIMS_HEADER:
            raise ValueError('%s: not an aims file' % path)
        out = []
        for r in rd:
            out.append(dict(day=r[0], t=float(r[1]), key=(int(r[2]), int(r[3])),
                            scored=r[4] == '1',
                            err=np.array([float(r[5]), float(r[6])]),
                            lg=float(r[7]), span=float(r[8]),
                            head=np.array([float(r[9]), float(r[10])])))
    return sorted(out, key=lambda a: a['t'])


def _throw_of(rows, a):
    return [r for r in rows
            if (r.track_id, r.flight_seq) == a['key']
            and abs(r.t_abs_s - a['t']) < 1e-3]


def backtest(rows, aims, config, mode='sequential', day=None,
             train_day=None):
    """The aims' errors after the law's correction, schedule frame mm (an
    (n, 2) array).  ``sequential``: the Throws of ``day`` in flown order,
    each scored with the law fitted on the earlier ones, then learned.
    ``frozen``: the law fitted on ``train_day``'s Throws, applied to
    ``day``'s."""
    days = {a['key'] + (round(a['t'], 3),): a['day'] for a in aims}

    def day_of(r):
        return days.get((r.track_id, r.flight_seq, round(r.t_abs_s, 3)))
    test = [a for a in aims if a['day'] == day]
    E = []
    if mode == 'frozen':
        law = hcl.HumanCatchLaw.fit([r for r in rows if day_of(r) == train_day],
                                    config)
        for a in test:
            if a['scored']:
                dx, dy, _ = law.correction(a['lg'], a['span'], a['head'])
                E.append(a['err'] + (dx, dy))
        return np.asarray(E)
    learned = []
    for a in test:
        if a['scored']:
            law = hcl.HumanCatchLaw.fit(learned, config)
            dx, dy, _ = law.correction(a['lg'], a['span'], a['head'])
            E.append(a['err'] + (dx, dy))
        learned.extend(_throw_of(rows, a))
    return np.asarray(E)


def counts(E):
    r = np.hypot(E[:, 0], E[:, 1])
    return (int((r < 35).sum()), int((r < 45).sum()), int((r < 55).sum()),
            float(r.mean()))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    sub = ap.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('rows')
    a.add_argument('--records', required=True)
    a.add_argument('--out', required=True)
    a.add_argument('--aims-out')
    a.add_argument('--truth-max-extrap-ms', type=float, default=30.0)
    a.add_argument('--min-truth-samples', type=int, default=20)
    b = sub.add_parser('backtest')
    b.add_argument('--rows', required=True)
    b.add_argument('--aims', required=True)
    b.add_argument('--mode', choices=('sequential', 'frozen'),
                   default='sequential')
    b.add_argument('--day', required=True)
    b.add_argument('--train-day')
    for name, typ in (('cap_mm', float), ('min_throws', int),
                      ('ridge', float), ('heading_bw_deg', float),
                      ('truth_max_extrap_ms', float), ('row_gate_mm', float)):
        b.add_argument('--' + name.replace('_', '-'), type=typ,
                       default=getattr(hcl.LawConfig(), name))
    args = ap.parse_args(argv)
    if args.cmd == 'rows':
        with open(args.records, 'rb') as f:
            recs = pickle.load(f)
        recs = sorted(recs, key=lambda L: L['t'])
        if os.path.exists(args.out):
            raise SystemExit('%s exists: refusing to append to it' % args.out)
        mem = hcl.HumanCatchMemory(args.out)
        aims = []
        gated = {}
        for L in recs:
            rows, aim, tr = throw_rows(
                L, max_extrap_ms=args.truth_max_extrap_ms,
                min_truth_samples=args.min_truth_samples)
            reason = 'NONE' if tr is None else (tr.reason or 'OK')
            gated[reason] = gated.get(reason, 0) + 1
            if tr is not None and tr.reason == 'EXTRAP':
                rows = []      # gated truths give no rows
            mem.append(rows)
            if aim is not None:
                aims.append(aim)
        if args.aims_out:
            with open(args.aims_out, 'w', newline='') as f:
                w = csv.writer(f, lineterminator='\n')
                w.writerow(AIMS_HEADER)
                w.writerows(aims)
        print('%d Throws, truths %s; %d rows -> %s; %d aims'
              % (len(recs), gated, len(mem), args.out, len(aims)))
        return 0
    cfg = hcl.LawConfig(**{k: getattr(args, k) for k in (
        'cap_mm', 'min_throws', 'ridge', 'heading_bw_deg',
        'truth_max_extrap_ms', 'row_gate_mm')})
    rows = hcl.HumanCatchMemory(args.rows).rows
    E = backtest(rows, load_aims(args.aims), cfg, args.mode, args.day,
                 args.train_day)
    print('%s %s n=%d in35 %d in45 %d in55 %d |e| %.1f'
          % (args.mode, args.day, len(E), *counts(E)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
