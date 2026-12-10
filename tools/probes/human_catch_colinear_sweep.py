"""IDEA-34 evidence: which held attitude plans?  Plan every recorded human
lob the ``human_catch`` sim gate can replay, several ways, through the
executor's own install gate (``sim/human_catch_gate.py``), and report per arm:
planned / refused (by code), peak Leg acc and jerk against the Sitting
limits, peak Platform tilt rate, and the residual angle at the Catch between
the commanded Cup axis and the reversed arrival (against the plan-instant Fit
and, where the lob file has it, the final Fit).

Usage (repo root, the project venv)::

    python tools/probes/human_catch_colinear_sweep.py
    python tools/probes/human_catch_colinear_sweep.py --arms level,adaptive8

Arms: ``level`` (today, full Banking), ``level_b0`` (Banking off),
``held8`` (8 deg held Tilt toward az 36, ``fixed_tilt``, the best goal of
2026-12-09), ``adaptive8`` (the adaptive held Tilt, IDEA-34 / I-LEVEL-5,
from the 8 deg / az 36 prior) and ``adaptive0`` (adaptive from a Level
prior).  The adaptive arms replay each lob file IN ORDER as ONE Attempt:
every CATCH holds the attitude the previous RETURN REST ended at, from that
REST's terminal, and each RETURN REST (planned too, at the Sitting limits)
steps the attitude toward the running mean arrival (the final Fit where the
file has it).  The per-Throw colinear receive pin (``colinear``, 2026-12-10
morning, plans 1 of 103) was withdrawn with its switch; its numbers stay in
``logbook/2026-12-10-human-catch-colinear-cup.md``.  Lob sets:
``sim/human_catch_lobs_2026-11-30.json`` (27) and
``sim/human_catch_lobs_2026-12-09.json`` (103 planned Throws of the Sitting
of 2026-12-09, built for IDEA-34).

Outputs ``temp/probes/human_catch_colinear_sweep/<stamp>.json`` (per lob) and
``<stamp>.md`` (the per-arm table).  Scores PLANNING admissibility only:
there is no Cup-rim or bounce-out model, so nothing here says a colinear Cup
Catches more.  Logbooks: ``logbook/2026-12-10-human-catch-colinear-cup.md``,
``logbook/2026-12-10-human-catch-adaptive-held-tilt.md``.
"""
from __future__ import annotations

import argparse
import dataclasses
import datetime
import json
import os
import sys

import numpy as np

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)
from sim._paths import bootstrap_paths  # noqa: E402
bootstrap_paths()
from sim import human_catch_gate as g  # noqa: E402

LOB_FILES = ('sim/human_catch_lobs_2026-11-30.json',
             'sim/human_catch_lobs_2026-12-09.json')
ARMS = {
    'level': dict(),
    'level_b0': dict(banking_scale=0.0),
    'held8': dict(pretilt_deg=8.0, pretilt_az_deg=36.0, catch_mode='fixed',
                  with_return=False),
    'adaptive8': dict(pretilt_deg=8.0, pretilt_az_deg=36.0, adaptive=True),
    'adaptive0': dict(adaptive=True),
}
OUT_DIR = os.path.join(_ROOT, 'temp', 'probes', 'human_catch_colinear_sweep')


def _final_vels(path):
    with open(path) as fh:
        doc = json.load(fh)
    return {int(r['id']): r.get('final_vel_mm_s') for r in doc['lobs']}


def _tilt_rate_peak(gate, lob):
    """Re-plan the accepted CATCH on its own clock (as the gate's return
    path does) and read the peak tilt-vector rate, rad/s."""
    t_land = g.T_NOW + lob.plan_lead_s
    evt = g.hc.HumanThrowEvt(
        track_id=lob.id, flight_seq=0, revision=0,
        landing_mm=(float(lob.fit_xy[0]), float(lob.fit_xy[1]),
                    g.st.CATCH_CUP_Z_MM),
        landing_vel_mm_s=tuple(float(v) for v in lob.vel_mm_s),
        landing_time_s=t_land)
    aimed, _o, _e = gate.policy.edge_aim(gate.policy.drag_corrected(
        evt, lob.plan_lead_s))
    fixed = gate.held and gate.catch_mode == 'fixed'
    sched = g.sc.compile_human_catch(
        np.asarray(aimed.landing_mm, float), lob.vel_mm_s, t_land, g.T_NOW,
        g.DISPATCH_LOOKAHEAD_S, fixed_tilt=gate.tilt if fixed else None,
        banking_scale=gate.policy.banking_scale)
    sk = sched.skills[0]
    lp = sk.landing_prior
    t0 = float(sk.dispatch_s()) + float(sk.lead_s)
    term = g.ex.CatchTerminal(
        landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
        t_land_s=float(lp.t_land_abs_s) - t0,
        rest_site_mm=sk.site.rest_site_mm(), then_throw=None,
        receive_tilt=sk.receive_tilt, fixed_tilt=sk.fixed_tilt,
        banking_scale=gate.policy.banking_scale)
    seg = g.sg.plan_segment(g.sc.CATCH, gate.seed(), term, gate.cfg,
                            gate.limits, gate.geom)
    tilt = np.asarray(seg.plan.pose, float)[:, 3:5]
    dt = float(seg.plan.dt)
    rate = np.linalg.norm(np.diff(tilt, axis=0), axis=1) / dt
    pin = sk.fixed_tilt if sk.fixed_tilt is not None else sk.receive_tilt
    return float(rate.max()), float(np.degrees(np.max(np.linalg.norm(
        tilt, axis=1)))), pin


def run(arms, lob_files):
    rows = []
    for path in lob_files:
        full = os.path.join(_ROOT, path)
        lobs = g.load_lobs(full)
        finals = _final_vels(full)
        for arm in arms:
            kw = dict(ARMS[arm])
            if kw.get('adaptive'):
                kw['arrivals'] = {k: v for k, v in finals.items()
                                  if v is not None}
            gate = g.HumanCatchGate(limits=g.SITTING_LIMITS, **kw)
            for lob in lobs:
                r = gate.check(lob)
                rate = tmax = None
                pin = r.att if gate.adaptive else None
                if r.ok and not gate.adaptive:
                    try:
                        rate, tmax, pin = _tilt_rate_peak(gate, lob)
                    except Exception as exc:  # noqa: BLE001 -- report it
                        rate, tmax = None, None
                        print('replan %s %d: %s' % (arm, lob.id, exc))
                if pin is None:
                    pin = gate.tilt if gate.held else (0.0, 0.0)
                fv = finals.get(lob.id)
                rows.append(dict(
                    lobs=os.path.basename(path), arm=arm, id=lob.id,
                    code=r.code, margin=r.margin,
                    peaks=None if r.peaks is None else list(r.peaks),
                    tilt_rate_rad_s=rate, tilt_max_deg=tmax,
                    pin_deg=g.hc.tilt_deg_of(pin),
                    arrival_deg=g.hc.arrival_deg_from_vel(lob.vel_mm_s),
                    res_plan_deg=g.residual_deg(pin, lob.vel_mm_s),
                    res_final_deg=(None if fv is None
                                   else g.residual_deg(pin, fv)),
                    step_deg=r.step_deg,
                    ret=None if r.ret is None else [
                        r.ret[0], r.ret[1],
                        None if r.ret[2] is None else list(r.ret[2])]))
    return rows


def table(rows, limits=g.SITTING_LIMITS):
    out = ['| lobs | arm | n | planned | refused (codes) | median / max Leg acc '
           '(lim %g) | median / max Leg jerk (lim %g) | max tilt rate rad/s '
           '| max tilt deg | residual plan med/max | residual final med/max |'
           % (limits[1], limits[2]),
           '|---|---|---|---|---|---|---|---|---|---|---|']
    keys = []
    for r in rows:
        k = (r['lobs'], r['arm'])
        if k not in keys:
            keys.append(k)
    for k in keys:
        rs = [r for r in rows if (r['lobs'], r['arm']) == k]
        ok = [r for r in rs if r['code'] == 'OK']
        codes = {}
        for r in rs:
            if r['code'] != 'OK':
                codes[r['code']] = codes.get(r['code'], 0) + 1
        pk = np.array([r['peaks'] for r in ok]) if ok else None

        def mm(a, fmt='%.0f'):
            return ('-' if a is None or len(a) == 0
                    else (fmt + ' / ' + fmt) % (np.median(a), np.max(a)))
        rates = [r['tilt_rate_rad_s'] for r in ok
                 if r['tilt_rate_rad_s'] is not None]
        tmax = [r['tilt_max_deg'] for r in ok if r['tilt_max_deg'] is not None]
        rp = [r['res_plan_deg'] for r in rs if r['res_plan_deg'] is not None]
        rf = [r['res_final_deg'] for r in rs if r['res_final_deg'] is not None]
        out.append('| %s | %s | %d | %d | %s | %s | %s | %s | %s | %s | %s |' % (
            k[0].replace('human_catch_lobs_', '').replace('.json', ''), k[1],
            len(rs), len(ok),
            ', '.join('%s %d' % kv for kv in sorted(codes.items())) or '-',
            mm(None if pk is None else pk[:, 1]),
            mm(None if pk is None else pk[:, 2]),
            '-' if not rates else '%.2f' % max(rates),
            '-' if not tmax else '%.1f' % max(tmax),
            mm(rp, '%.1f'), mm(rf, '%.1f')))
    return '\n'.join(out)


def adaptive_table(rows):
    """Per adaptive arm: the residual's convergence (median over the first
    10, middle and last 10 Throws), the attitude steps the RETURN RESTs
    commanded and their Leg peaks."""
    out = ['| lobs | arm | residual final (plan) med: first 10 / rest / last '
           '10 | attitude first -> last (deg) | retilts | step med / max deg '
           '| RETURN REST codes | RETURN Leg acc / jerk max |',
           '|---|---|---|---|---|---|---|---|']
    keys = []
    for r in rows:
        k = (r['lobs'], r['arm'])
        if k not in keys and r.get('step_deg', None) is not None or (
                k not in keys and r['arm'].startswith('adaptive')):
            keys.append(k)
    for k in keys:
        rs = [r for r in rows if (r['lobs'], r['arm']) == k]

        def res(sub):
            v = [r['res_final_deg'] if r['res_final_deg'] is not None
                 else r['res_plan_deg'] for r in sub]
            return '-' if not v else '%.1f' % np.median(v)
        steps = [r['step_deg'] for r in rs if r['step_deg'] is not None]
        moved = [x for x in steps if x > 0.0]
        rets = [r['ret'] for r in rs if r['ret'] is not None]
        codes = {}
        for x in rets:
            codes[x[0]] = codes.get(x[0], 0) + 1
        pk = [x[2] for x in rets if x[2] is not None]
        out.append('| %s | %s | %s / %s / %s | %.1f -> %.1f | %d | %s | %s | '
                   '%s |' % (
                       k[0].replace('human_catch_lobs_', '').replace(
                           '.json', ''), k[1], res(rs[:10]), res(rs[10:-10]),
                       res(rs[-10:]), rs[0]['pin_deg'] or 0.0,
                       rs[-1]['pin_deg'] or 0.0, len(moved),
                       '-' if not moved else '%.2f / %.2f' % (
                           np.median(moved), max(moved)),
                       ', '.join('%s %d' % kv for kv in sorted(codes.items())),
                       '-' if not pk else '%.0f / %.0f' % (
                           max(p[1] for p in pk), max(p[2] for p in pk))))
    return '\n'.join(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arms', default=','.join(ARMS))
    ap.add_argument('--lobs', default=','.join(LOB_FILES))
    a = ap.parse_args(argv)
    rows = run(a.arms.split(','), a.lobs.split(','))
    os.makedirs(OUT_DIR, exist_ok=True)
    stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    with open(os.path.join(OUT_DIR, stamp + '.json'), 'w') as fh:
        json.dump(rows, fh, indent=0)
    md = table(rows)
    if any(r['arm'].startswith('adaptive') for r in rows):
        md += '\n\n' + adaptive_table(rows)
    with open(os.path.join(OUT_DIR, stamp + '.md'), 'w') as fh:
        fh.write(md + '\n')
    print(md)
    print('wrote %s/%s.{json,md}' % (OUT_DIR, stamp))
    return 0


if __name__ == '__main__':
    sys.exit(main())
