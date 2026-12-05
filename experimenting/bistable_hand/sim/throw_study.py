"""Release precision study: kick map, scatter under petal mismatch, time histories."""
import numpy as np, json
from model import HandSim
from scenarios import throw
from params import Params

BRAKES = (12, 15, 20, 25, 30, 40, 50, 65, 100, 147)
JERKS = (1500, 3000, 6000, 12000, 25000)

def kick_map(**kw):
    s = HandSim(Params(), **kw)
    b = HandSim(Params(), petals=False)
    M = np.zeros((len(BRAKES), len(JERKS))); L = np.zeros_like(M); PK = np.zeros_like(M)
    for i, ab in enumerate(BRAKES):
        for j, J in enumerate(JERKS):
            r = throw(s, a_brake=ab, jerk=J); r0 = throw(b, a_brake=ab, jerk=J)
            M[i, j] = (r['dvz'] - r0['dvz']) * 1e3
            L[i, j] = r['v_lat'] * 1e3
            PK[i, j] = r['peak_rocker']
    return M, L, PK

def scatter(n=40, seed=1, **kw):
    rng = np.random.default_rng(seed)
    out = []
    for (ab, J) in ((147, 12000), (65, 6000), (30, 6000), (20, 3000)):
        for v in (2.44, 4.44, 5.64):
            dv, vl = [], []
            for k in range(n):
                sc = np.clip(rng.normal(1.0, 0.15, 3), 0.6, 1.4)
                s = HandSim(Params(), band_scale=sc, mu_rocker=float(rng.uniform(0.2, 0.6)), **kw)
                r = throw(s, a_brake=ab, jerk=J, v_rel=v, tilt_deg=float(rng.uniform(0, 0.3)))
                dv.append(r['dvz'] * 1e3); vl.append(r['v_lat'] * 1e3)
            b = HandSim(Params(), petals=False)
            r0 = throw(b, a_brake=ab, jerk=J, v_rel=v, tilt_deg=0.15)
            out.append(dict(brake=ab, jerk=J, v=v, dvz_mean=float(np.mean(dv) - r0['dvz'] * 1e3), dvz_sd=float(np.std(dv)),
                            vlat_mean=float(np.mean(vl)), vlat_sd=float(np.std(vl)), bare_vlat=float(r0['v_lat'] * 1e3)))
            print(out[-1], flush=True)
    return out

def histories(**kw):
    H = {}
    for name, (ab, J) in (('hard brake (15 g)', (147, 12000)), ('gentle brake (2 g)', (20, 3000))):
        s = HandSim(Params(), **kw); log = []
        r = throw(s, a_brake=ab, jerk=J, log=log, t_after=0.09)
        H[name] = dict(t=[l[0] for l in log], z=[float(l[1][2]) for l in log], q=[float(np.degrees(l[2][0])) for l in log],
                       a=[l[3] for l in log], f=[float(l[5][2]) for l in log], t_rel=r['t_rel'], dvz=r['dvz'] * 1e3)
    return H

def latch_sweep(**kw):
    import sys, os
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'design'))
    from planar import summary
    b = HandSim(Params(), petals=False)
    cases = ((15, 3000), (20, 3000), (30, 6000), (40, 6000), (65, 6000), (147, 12000))
    out = []
    for pd in (4.0, 3.0, 2.0, 1.0):
        p = Params(past_dc_deg=pd); pt, o = summary(p)
        s = HandSim(p, **kw)
        row = []
        for ab, J in cases:
            r = throw(s, a_brake=ab, jerk=J); r0 = throw(b, a_brake=ab, jerk=J)
            row.append((r['dvz'] - r0['dvz']) * 1e3)
        out.append(dict(past_dc=pd, tau_closed=o['tau_closed'], release_mN=o['release_force_0g'] * 1e3, dvz=row))
        print(out[-1], flush=True)
    return dict(cases=cases, rows=out)

if __name__ == '__main__':
    kw = dict(breakaway=False)
    M, L, PK = kick_map(**kw)
    print('dvz vs bare cup (mm/s); rows brake m/s2, cols jerk'); print(np.round(M, 1))
    print('peak rocker force on ball (N)'); print(np.round(PK, 3))
    sc = scatter(**kw)
    H = histories(**kw)
    LS = latch_sweep(**kw)
    json.dump(dict(brakes=BRAKES, jerks=JERKS, dvz=M.tolist(), vlat=L.tolist(), peak=PK.tolist(), scatter=sc, hist=H, latch=LS),
              open('throw_study.json', 'w'))
