"""Calibrate the bare-cup contact model against MEASURED Landings.

Replays every measured Landing (real Hand motion, real entry state) in the bare-cup sim for a grid of
cone restitution / friction and scores it against what the real cup did:
  catch   : sim seated at t*+0.24 s   vs   real Hand ball sensor (raw bit) held at t*+0.16..0.25 s
  rebound : max ball height above the seat after t*+12 ms (mm), on Landings the real cup caught
  seat    : time to first stay seated (ms)
Usage: python calibrate.py OUT.json N_MAX "e1,e2,..." "mu1,mu2,..." "damp1,.." "roll1,.." [since]   (roll 0 = off)
"""
import sys, json, os
import numpy as np
from multiprocessing import Pool
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'calib'))
import replay as RP
import real_stats as RS


BINS = ((0, 10), (10, 15), (15, 20), (20, 25), (25, 40))


def score(recs, res):
    by = {x['idx']: x for x in res}
    I = sorted(by)
    real = np.array([bool(recs[i]['raw_caught']) for i in I]); sim = np.array([by[i]['caught'] for i in I])
    rz = np.array([recs[i]['z_reb'] for i in I]); sz = np.array([by[i]['z_reb'] if by[i]['z_reb'] is not None else np.nan for i in I], float)
    rt = np.array([recs[i]['raw_t_seat'] for i in I]); stt = np.array([by[i].get('t_seat_first', np.nan) for i in I], float)
    both = real & sim
    er = np.array([recs[i]['entry_r'] for i in I])
    curve = [(float(real[(er >= lo) & (er < hi)].mean()), float(sim[(er >= lo) & (er < hi)].mean())) for lo, hi in BINS if ((er >= lo) & (er < hi)).any()]
    return dict(curve=curve, n=len(I), real=float(real.mean()), sim=float(sim.mean()), agree=float((real == sim).mean()),
                sim_given_real_caught=float(sim[real].mean()), sim_given_real_miss=float(sim[~real].mean()) if (~real).any() else np.nan,
                zreb_real=[float(v) for v in np.nanpercentile(rz[real], [50, 90])],
                zreb_sim=[float(v) for v in np.nanpercentile(sz[real & np.isfinite(sz)], [50, 90])] if (real & np.isfinite(sz)).any() else [np.nan, np.nan],
                tseat_real=float(np.nanmedian(rt[both])) if both.any() else np.nan,
                tseat_sim=float(np.nanmedian(stt[both])) if both.any() else np.nan)


if __name__ == '__main__':
    out, nmax = sys.argv[1], int(sys.argv[2])
    es, mus, dms, rolls = ([float(x) for x in sys.argv[k].split(',')] for k in (3, 4, 5, 6))
    recs = RS.load(sys.argv[7] if len(sys.argv) > 7 else '')
    ok = [i for i, r in enumerate(recs) if RS.usable(r)]
    rng = np.random.default_rng(1)
    if len(ok) > nmax:
        ok = sorted(rng.choice(ok, nmax, replace=False).tolist())
    sub = [recs[i] for i in ok]
    allres = {}
    with Pool(int(os.environ.get('NPROC', 4))) as pool:
        for e in es:
            for mu in mus:
                for dm in dms:
                    for ro in rolls:
                        kw = dict(e_cup=e, mu_cup=mu, damp_mult=dm)
                        kw.update({k: float(v) for k, v in (a.split('=') for a in os.environ.get('EXTRA', '').split())})
                        if ro > 0:
                            kw['roll_cup'] = ro
                        res = RP.run_all(sub, ['bare cup'], kw, pool)
                        sc = score(sub, res); allres['%g,%g,%g,%g' % (e, mu, dm, ro)] = sc
                        print('e %.2f mu %.2f damp x%-4g roll %.4f | n %d catch real %.3f sim %.3f agree %.3f | sim|real-caught %.3f sim|real-miss %.3f | z_reb real %.1f/%.1f sim %.1f/%.1f | seat real %.0f sim %.0f ms'
                              % (e, mu, dm, ro, sc['n'], sc['real'], sc['sim'], sc['agree'], sc['sim_given_real_caught'], sc['sim_given_real_miss'],
                                 *sc['zreb_real'], *sc['zreb_sim'], sc['tseat_real'] * 1e3, sc['tseat_sim'] * 1e3), flush=True)
                        print('      by entry offset 0-10/10-15/15-20/20-25/25-40 mm  real ' + ' '.join('%.2f' % c[0] for c in sc['curve']) + '  sim ' + ' '.join('%.2f' % c[1] for c in sc['curve']), flush=True)
    json.dump(allres, open(out, 'w'))
