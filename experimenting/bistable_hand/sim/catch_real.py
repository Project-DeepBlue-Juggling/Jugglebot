"""Catch study on the PLANNED production Catch-with-throw (Hand falls at 0.68 g, brakes,
dwells, launches).  Offsets r0 are CUP-relative.  A catch counts when the ball is seated
(within 2.5 mm of the seat) at the planned release; 'latched' additionally needs all petals shut.
Usage: python catch_real.py N out.json "variant;variant" e1,e2 [apex]"""
import sys, json
import numpy as np
from multiprocessing import Pool
from model import HandSim
from scenarios import DT
from params import Params, G
import real_profiles as RP

VAR = {
    'bare cup': dict(petals=False),
    'fixed funnel': dict(petals=True, breakaway=False, fixed=True),
    '3 petals': dict(petals=True, breakaway=False),
}
R0 = list(range(0, 66, 5))
APEX_PLAN = [0.95]


def catch_real(s, apex_ball, r0, az, v_lat, lat_az, dt_arr=0.0, log=None):
    """dt_arr: ball arrives this much later (+) than the planned Landing (s)"""
    a_fn, t_rel, t_end, t_land0, v_knots = RP.accel_fn(APEX_PLAN[0], 'steady')
    t_land = t_land0 + dt_arr
    v_ball = -np.sqrt(2 * G * apex_ball)
    # back-propagate the relative state from (z=0, v_ball - v_hand) at t_land to z_rel = 90 mm
    # hand velocity at the actual arrival instant (integrate planned accel from the Landing knot)
    v_hand_land = v_knots[int(round(t_land0 / 0.025))] + sum(a_fn(t_land0 + np.sign(dt_arr) * k * DT) for k in range(int(abs(dt_arr) / DT))) * DT * np.sign(dt_arr)
    z, v, t = 0.0, v_ball - v_hand_land, t_land
    while z < 0.090:
        t -= DT
        v -= (-G - a_fn(t)) * DT
        z -= v * DT
    vl = v_lat * np.array([np.cos(lat_az), np.sin(lat_az)])
    pos0 = np.array([r0 * np.cos(az), r0 * np.sin(az)]) - vl * (t_land - t) * 1e3
    s.reset((pos0[0], pos0[1], z * 1e3), (vl[0], vl[1], v))
    t0 = t
    t_seat = None; unseated_at = t0
    n = int((t_rel - t0) / DT)
    for i in range(n):
        t = t0 + i * DT
        s.step((0, 0, a_fn(t)))
        if i % 10 == 0:
            b = s.ball
            if b[2] < -70 or np.hypot(b[0], b[1]) > 120 or b[2] > 500:
                return dict(result='lost', t_seat=np.nan, latched=False)
            if np.linalg.norm(b) > 2.5:
                unseated_at = t
            if log is not None:
                log.append((t - t_land, b.copy(), s.q.copy()))
    seated = unseated_at < t_rel - 0.01
    latched = bool(s.n == 0 or s.fixed or np.all(s.q > -np.radians(1.5)))
    return dict(result='caught' if seated else 'unseated', t_seat=(unseated_at - t_land) if seated else np.nan,
                latched=latched, n_latched=int(np.sum(s.q > -np.radians(1.5))) if s.n else 0)


def run(a):
    name, e, r0, seed, apex = a
    APEX_PLAN[0] = apex
    rng = np.random.default_rng(seed)
    kw = VAR[name]
    s = HandSim(Params(), e_cup=e, **kw)
    r = catch_real(s, apex * rng.uniform(0.95, 1.05), max(r0 + rng.uniform(-2.5, 2.5), 0.0), rng.uniform(0, 2 * np.pi),
                   rng.uniform(0, 0.1), rng.uniform(0, 2 * np.pi), dt_arr=float(np.clip(rng.normal(0, 0.008), -0.02, 0.02)))
    r.update(name=name, e=e, r0=r0, apex=apex, t_seat=float(r['t_seat']))
    return r


def weights(sigma=18.4, clamp=0.0, n=200000, seed=0):
    """cup-relative offset histogram for Rayleigh site-relative scatter and an ideal re-aim clamped at `clamp` mm"""
    r = np.random.default_rng(seed).rayleigh(sigma, n)
    rc = np.maximum(r - clamp, 0.0)
    idx = np.clip(np.round(rc / 5).astype(int), 0, len(R0))      # last bin = beyond grid (counted as miss)
    return np.bincount(idx, minlength=len(R0) + 1) / n


if __name__ == '__main__':
    n = int(sys.argv[1]); out = sys.argv[2]
    names = sys.argv[3].split(';'); es = [float(x) for x in sys.argv[4].split(',')]
    apex = float(sys.argv[5]) if len(sys.argv) > 5 else 0.95
    jobs = [(nm, e, float(r0), 7919 * int(r0) + k, apex) for e in es for nm in names for r0 in R0 for k in range(n)]
    with Pool(6) as pool:
        res = pool.map(run, jobs, chunksize=4)
    json.dump(res, open(out, 'w'))
    for e in es:
        print(f'apex {apex} e_cup {e}: seated-at-release rate (petals: /latched-all-3) , median seat time ms')
        print('  r0 ' + ' | '.join(f'{nm:>20s}' for nm in names))
        C = {nm: [] for nm in names}
        for r0 in R0:
            row = []
            for nm in names:
                a = [x for x in res if x['e'] == e and x['name'] == nm and x['r0'] == r0]
                c = np.mean([x['result'] == 'caught' for x in a]); l = np.mean([x['result'] == 'caught' and x['latched'] for x in a])
                ts = np.nanmedian([x['t_seat'] for x in a]) if c > 0 else np.nan
                C[nm].append(c)
                row.append(f'{c:4.2f}/{l:4.2f} {ts*1e3:5.0f}')
            print(f' {r0:3d} ' + ' | '.join(f'{x:>20s}' for x in row))
        for cl in (0, 10, 20, 30):
            w = weights(clamp=cl)
            print(f'  expected rate, site scatter sigma 18.4, ideal re-aim clamp {cl:2d} mm:',
                  {nm: round(float(np.dot(w[:-1], C[nm])), 3) for nm in names})
