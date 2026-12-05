"""Monte-Carlo catch study: capture probability versus landing offset."""
import numpy as np, json, sys
from multiprocessing import Pool
from model import HandSim
from scenarios import catch
from params import Params

VARIANTS = {
    'bare cup':            dict(petals=False, pk={}),
    '3 petals breakaway':  dict(petals=True, pk={}),
    '4 petals breakaway':  dict(petals=True, pk=dict(n_petals=4)),
    '3 petals rigid': dict(petals=True, pk={}, breakaway=False),
    '4 petals rigid': dict(petals=True, pk=dict(n_petals=4), breakaway=False),
    'fixed funnel': dict(petals=True, pk={}, breakaway=False, fixed=True),   # same flaps frozen open, no paddles
}
R0 = list(range(0, 71, 5))
SIGMA = 18.4   # Rayleigh sigma of measured landing offset (mean 23 mm, p95 45 mm)  [repo logbook]

def run(args):
    name, e_cup, r0, seed = args
    v = VARIANTS[name]
    rng = np.random.default_rng(seed)
    az = rng.uniform(0, 2*np.pi)
    vr = rng.uniform(1.5, 2.7)
    sk = rng.uniform(0, 0.3); sa = rng.uniform(0, 2*np.pi)
    s = HandSim(Params(**v['pk']), petals=v['petals'], e_cup=e_cup, **({'breakaway': False} if v.get('breakaway') is False else {}), **({'fixed': True} if v.get('fixed') else {}))
    r = catch(s, r0, az, vr, (sk*np.cos(sa), sk*np.sin(sa)))
    return dict(name=name, e=e_cup, r0=r0, az=az, v=vr, skid=sk, result=r['result'], t_settle=float(r['t_settle']))

def weights():
    r = np.array(R0, float)
    w = r/SIGMA**2*np.exp(-r**2/(2*SIGMA**2)); w[0] = w[1]*0.25
    return w/w.sum()

if __name__ == '__main__':
    n = int(sys.argv[1]); out = sys.argv[2]
    names = sys.argv[3].split(';') if len(sys.argv) > 3 else list(VARIANTS)
    es = [float(x) for x in sys.argv[4].split(',')] if len(sys.argv) > 4 else [0.5]
    jobs = [(nm, e, float(r0), 7919*int(r0) + k) for e in es for nm in names for r0 in R0 for k in range(n)]
    with Pool() as pool:
        res = pool.map(run, jobs, chunksize=4)
    json.dump(res, open(out, 'w'))
    w = weights()
    for e in es:
        print('e_cup', e)
        print('  r0  ' + ' | '.join(f'{nm:>22s}' for nm in names))
        tot = {nm: 0.0 for nm in names}
        for i, r0 in enumerate(R0):
            row = []
            for nm in names:
                a = [x for x in res if x['e']==e and x['name']==nm and x['r0']==r0]
                c = sum(x['result']=='caught' for x in a)/len(a)
                u = sum(x['result']=='unsettled' for x in a)/len(a)
                tot[nm] += w[i]*c
                ts = np.nanmedian([x['t_settle'] for x in a]) if c > 0 else np.nan
                row.append(f'{c:5.2f} u{u:4.2f} t{ts*1e3:5.0f}ms')
            print(f' {r0:4d}  ' + ' | '.join(f'{x:>22s}' for x in row))
        print('  expected catch rate over measured landing scatter:', {k: round(v, 3) for k, v in tot.items()})
