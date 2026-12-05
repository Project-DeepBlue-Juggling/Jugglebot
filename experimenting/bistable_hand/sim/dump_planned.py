"""Dump the PRODUCTION planner's Hand knots for both release shapes [planned, not measured].

Read-only on the repo: calls tools/probes/release_step_shape.plan_pair(apex) (columns-site self Throw,
release 860, hand limit 4500) with unified_cycle.RELEASE_ACC_STEP on (C-HAND-5 step, the default flown
since 2026-11-02) and off (the continuous shape FEAT-77 will A/B).  Run in the PDJ venv from anywhere:
    python dump_planned.py            -> planned_profiles.json (step), planned_profiles_continuous.json
Positions m along the slider, velocities m/s, 25 ms knots (cubic Hermite between knots).
"""
import sys, os, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'tools', 'probes'))
import release_step_shape as R
MM_PER_REV = 32.567
APEXES = [0.3, 0.5, 0.75, 0.95, 1.05, 1.35]


def seg_dict(seg, catch):
    pl = seg.plan
    d = dict(dt=float(pl.dt), kr=int(round(seg.meta.releases[0].t_s / pl.dt)),
             p=(np.asarray(pl.hand_rev) * MM_PER_REV * 1e-3).tolist(),
             v=(np.asarray(pl.hand_vel_rps) * MM_PER_REV * 1e-3).tolist())
    if catch:
        d['kl'] = int(pl.catch_k)
    return d


for step, name in ((True, 'planned_profiles.json'), (False, 'planned_profiles_continuous.json')):
    R.uc.RELEASE_ACC_STEP = step
    out = {}
    for ap in APEXES:
        try:
            s0, s1, T = R.plan_pair(ap)
        except Exception as e:
            print('refused', step, ap, str(e)[:100]); continue
        d = seg_dict(s1, True); d['T'] = float(T); d['throw'] = seg_dict(s0, False)
        out[str(ap)] = d
        print('step' if step else 'cont', ap, 'kr', d['throw']['kr'], 'kl', d['kl'], 'kr2', d['kr'], 'top %.3f rev' % (max(d['throw']['p']) / MM_PER_REV * 1e3))
    new = os.path.join(HERE, name)
    if step and os.path.exists(new):
        old = json.load(open(new))
        for k in out:
            if k in old:
                print('  vs stored', k, 'max |dp| mm', 1e3 * float(np.max(np.abs(np.array(old[k]['throw']['p']) - np.array(out[k]['throw']['p'])))) if len(old[k]['throw']['p']) == len(out[k]['throw']['p']) else 'length differs')
    json.dump(out, open(new, 'w'))
