"""Tolerance study [simulated]: O-ring force, strap stiffness, latch angle and rocker balance varied TOGETHER.

Each draw is one built hand:
  band_scale   per petal, N(1, 0.10) clipped to +-0.25   (O-ring force; the catalogue tolerance is about +-18 %)
  hinge_K      x lognormal(sigma 0.35)                  (TPU strap stiffness: print and material)
  past_dc_deg  nominal + N(0, latch_sd)                 (grub screw setting and wear)
  com_open[0]  + N(0, 0.5 mm), m_rocker x N(1, 0.04)    (rocker balance: print density, pin length)
  mu_rocker    U(0.5, 0.9)   (flap friction on the ball; the calibrated cone value is 0.8)
CATCH: the draw replays K measured Landings (same Landings for the nominal hand and the bare cup).
RELEASE: the draw throws on the planned profile, both release shapes, at the given Apexes, 8 ms drive lag,
         against the bare cup: added vertical and lateral launch velocity, and whether a petal touched.
Usage: python tolerance.py OUT.json N_DRAWS K_LANDINGS LATCH_DEG [key=value contact params] -- REC.pkl ...
"""
import sys, os, json
import numpy as np
from multiprocessing import Pool
import replay as RP
import throw_real as TR
from model import HandSim
from params import Params

APEX = (0.5, 0.95)
CONTACT = {}


def draw(seed, latch, latch_sd=0.7):
    rng = np.random.default_rng(seed)
    return dict(band=np.clip(rng.normal(1, 0.10, 3), 0.75, 1.25).tolist(), hinge_K=float(np.exp(rng.normal(0, 0.35))),
                past_dc=float(max(latch + rng.normal(0, latch_sd), 0.3)), com_dx=float(rng.normal(0, 0.5)),
                m_scale=float(rng.normal(1, 0.04)), mu_rocker=float(rng.uniform(0.5, 0.9)))


def build(d, contact):
    p0 = Params()
    p = Params(past_dc_deg=d['past_dc'], hinge_K=p0.hinge_K * d['hinge_K'],
               com_open=(p0.com_open[0] + d['com_dx'], p0.com_open[1]), m_rocker=p0.m_rocker * d['m_scale'],
               I_rocker=p0.I_rocker * d['m_scale'])
    kw = dict(contact); kw.update(breakaway=False, band_scale=d['band'], mu_rocker=d['mu_rocker'])
    return p, kw


def job(a):
    seed, latch, prs, contact, nominal = a
    d = draw(seed, latch) if not nominal else dict(band=[1, 1, 1], hinge_K=1.0, past_dc=latch, com_dx=0.0, m_scale=1.0, mu_rocker=contact.get('mu_rocker', 0.8))
    p, kw = build(d, contact)
    s = HandSim(p, **kw)
    rng = np.random.default_rng(seed + 7)
    c = []
    for i, pr in prs:
        o = RP.replay(s, pr, az=rng.uniform(0, 2 * np.pi))
        c.append((i, bool(o['caught']), int(o.get('n_latched', 0)), bool(o['lost'])))
    rel = {}
    for shape in ('step', 'continuous'):
        for ap in APEX:
            b = TR.throw_real(HandSim(p, petals=False, **{k: v for k, v in contact.items() if 'rocker' not in k}), ap, 0.008, shape=shape)
            r = TR.throw_real(HandSim(p, **kw), ap, 0.008, shape=shape)
            rel['%s,%g' % (shape, ap)] = dict(dvz=(r['vz'] - b['vz']) * 1e3, dvlat=(r['v_lat'] - b['v_lat']) * 1e3, peak=r['peak'])
    return dict(seed=seed, nominal=nominal, d=d, catch=c, rel=rel)


if __name__ == '__main__':
    out, nd, K, latch = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
    sep = sys.argv.index('--')
    contact = {k: float(v) for k, v in (a.split('=') for a in sys.argv[5:sep])}
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'calib'))
    import real_stats as RS
    recs = [r for r in (RP.load(sys.argv[sep + 1:]) if len(sys.argv) > sep + 1 else RS.load()) if RS.usable(r)]
    pick = np.random.default_rng(3).choice(len(recs), min(len(recs), 6 * K), replace=False)
    prs = [(int(i), RP.prepare(recs[i])) for i in sorted(pick)]
    prs = [(i, pr) for i, pr in prs if pr is not None]
    rng = np.random.default_rng(5)
    jobs = []
    for k in range(nd + 1):
        sel = [prs[j] for j in rng.choice(len(prs), min(K, len(prs)), replace=False)]
        jobs.append((1000 + k, latch, sel, contact, k == 0))
        if k > 0:
            jobs.append((1000 + k, latch, sel, contact, True))        # the nominal hand on the same Landings
    with Pool(int(os.environ.get('NPROC', 4))) as pool:
        res = pool.map(job, jobs, chunksize=1)
    json.dump(dict(latch=latch, contact=contact, res=res, real={i: bool(recs[i].get('raw_caught')) for i, _ in prs}), open(out, 'w'))
    dr = [r for r in res if not r['nominal']]; nm = [r for r in res if r['nominal']][1:]
    cr = lambda r: np.mean([c[1] for c in r['catch']]); lt = lambda r: np.mean([c[2] == 3 for c in r['catch'] if c[1]] or [np.nan])
    cd, cn = np.array([cr(r) for r in dr]), np.array([cr(r) for r in nm])
    print('latch %.1f deg, %d draws x %d Landings' % (latch, len(dr), K))
    print(' catch rate: nominal hand mean %.3f | toleranced mean %.3f, worst draw %.3f, p10 %.3f | paired difference mean %+.3f sd %.3f'
          % (cn.mean(), cd.mean(), cd.min(), np.percentile(cd, 10), (cd - cn).mean(), (cd - cn).std()))
    print(' all three petals latched when caught: nominal %.3f toleranced %.3f (worst draw %.3f)' % (np.nanmean([lt(r) for r in nm]), np.nanmean([lt(r) for r in dr]), np.nanmin([lt(r) for r in dr])))
    jam = lambda r: np.mean([(not c[1]) and (not c[3]) and 0 < c[2] for c in r['catch']])
    print(' ball held OFF the seat by a shut petal: nominal %.3f toleranced mean %.3f worst %.3f' % (np.mean([jam(r) for r in nm]), np.mean([jam(r) for r in dr]), np.max([jam(r) for r in dr])))
    for key in dr[0]['rel']:
        dv = np.array([r['rel'][key]['dvz'] for r in dr]); dl = np.array([r['rel'][key]['dvlat'] for r in dr]); pk = np.array([r['rel'][key]['peak'] for r in dr])
        print(' release %-16s: petal touched the ball in %3.0f %% of draws | added vz mean %+6.2f sd %5.2f min %+6.1f mm/s | added lateral mean %+5.2f sd %4.2f max %+5.1f mm/s'
              % (key, 100 * np.mean(pk > 0.01), dv.mean(), dv.std(), dv.min(), dl.mean(), dl.std(), dl.max()))
    # which parameter drives the catch rate
    X = np.array([[np.mean(r['d']['band']), np.ptp(r['d']['band']), np.log(r['d']['hinge_K']), r['d']['past_dc'], r['d']['com_dx'], r['d']['m_scale'], r['d']['mu_rocker']] for r in dr])
    for nm_, col in zip(('band mean', 'band spread', 'log hinge_K', 'latch deg', 'com dx', 'mass', 'mu_rocker'), X.T):
        dvs = np.array([r['rel']['step,0.5']['dvz'] for r in dr])
        print('   corr with %-11s: catch %+.2f   latched %+.2f   release dvz(step,0.5) %+.2f' % (nm_, np.corrcoef(col, cd)[0, 1],
              np.corrcoef(col, np.nan_to_num([lt(r) for r in dr], nan=1.0))[0, 1], np.corrcoef(col, dvs)[0, 1] if dvs.std() > 0 else 0))
