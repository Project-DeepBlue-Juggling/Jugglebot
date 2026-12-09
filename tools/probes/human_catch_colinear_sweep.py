"""IDEA-34 evidence: is the colinear Cup flyable?  Plan every recorded human
lob the ``human_catch`` sim gate can replay, several ways, through the
executor's own install gate (``sim/human_catch_gate.py``), and report per arm:
planned / refused (by code), peak Leg acc and jerk against the Sitting
limits, peak Platform tilt rate, and the residual angle at the Catch between
the commanded Cup axis and the reversed arrival (against the plan-instant Fit
and, where the lob file has it, the final Fit).

Usage (repo root, the project venv)::

    python tools/probes/human_catch_colinear_sweep.py
    python tools/probes/human_catch_colinear_sweep.py --arms level,colinear

Arms: ``level`` (today, full Banking), ``level_b0`` (Banking off),
``held8`` (8 deg held Tilt toward az 36, ``fixed_tilt``, the best goal of
2026-12-09), ``colinear`` (``compile_human_catch(colinear_cup=True)``, full
Banking) and ``colinear_b0`` (colinear, Banking off).  Lob sets:
``sim/human_catch_lobs_2026-11-30.json`` (27) and
``sim/human_catch_lobs_2026-12-09.json`` (103 planned Throws of the Sitting
of 2026-12-09, built for IDEA-34).

Outputs ``temp/probes/human_catch_colinear_sweep/<stamp>.json`` (per lob) and
``<stamp>.md`` (the per-arm table).  Scores PLANNING admissibility only:
there is no Cup-rim or bounce-out model, so nothing here says a colinear Cup
Catches more.  Logbook: ``logbook/2026-12-10-human-catch-colinear-cup.md``.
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
    'colinear': dict(colinear=True),
    'colinear_b0': dict(colinear=True, banking_scale=0.0),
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
        banking_scale=gate.policy.banking_scale,
        colinear_cup=gate.policy.colinear_cup)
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
            gate = g.HumanCatchGate(limits=g.SITTING_LIMITS, **ARMS[arm])
            for lob in lobs:
                r = gate.check(lob)
                rate = tmax = None
                pin = None
                if r.ok:
                    try:
                        rate, tmax, pin = _tilt_rate_peak(gate, lob)
                    except Exception as exc:  # noqa: BLE001 -- report it
                        rate, tmax = None, None
                        print('replan %s %d: %s' % (arm, lob.id, exc))
                if pin is None:
                    pin = gate.tilt if gate.held else (0.0, 0.0)
                    if gate.policy.colinear_cup:
                        pin = g.tg.tilt_to_receive(lob.vel_mm_s)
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
                                   else g.residual_deg(pin, fv))))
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
    with open(os.path.join(OUT_DIR, stamp + '.md'), 'w') as fh:
        fh.write(md + '\n')
    print(md)
    print('wrote %s/%s.{json,md}' % (OUT_DIR, stamp))
    return 0


if __name__ == '__main__':
    sys.exit(main())
