"""Replay MEASURED Landings in the hand-frame sim.

Each record (calib/landings.py) carries the ball's free-flight fit and the seat centre's real motion
(Mocap Platform frame + measured Hand position).  The sim starts with the ball 70 mm above the seat
on its measured relative path and applies the Hand's measured acceleration and tilt as the gravity
vector of the hand frame (frame rotation RATE is neglected: under 0.4 rad/s, < 0.5 mm over the approach).
Outcome is judged like the robot's: seated at t* + 0.20..0.24 s (a running Pattern re-throws at Dwell 0.27 s).

Usage: python replay.py OUT.json "variant;variant" [key=value ...] -- REC.pkl [REC.pkl ...]
"""
import sys, os, json, pickle
import numpy as np
from scipy.interpolate import UnivariateSpline
from multiprocessing import Pool
from model import HandSim
from scenarios import DT
from params import Params, G

VAR = {
    'bare cup': dict(petals=False),
    'fixed funnel': dict(petals=True, breakaway=False, fixed=True),
    '3 petals': dict(petals=True, breakaway=False),
}
Z0 = 70.0            # mm above the seat at the start of the replay
T_JUDGE = 0.24
SMOOTH_MM = 0.35     # smoothing-spline noise level for the Platform part of the seat track (mm rms)
HAND_V_SMOOTH = 1.5  # same for the measured Hand velocity (rev/s rms)


def prepare(r):
    """-> dict(t0, pos0 [mm], vel0 [m/s], tg [s], g [m/s^2, hand frame]) or None"""
    if r.get('status') != 'ok':
        return None
    t = r['seat_t'].astype(float); S = r['seat_w'].astype(float); Rh = r['Rh'].astype(float)
    ok = np.isfinite(S).all(1) & np.isfinite(Rh).all((1, 2))
    t, S, Rh = t[ok], S[ok], Rh[ok]
    k = np.r_[True, np.diff(t) > 1e-5]; t, S, Rh = t[k], S[k], Rh[k]
    m = (t > -0.2) & (t < T_JUDGE + 0.06)
    if m.sum() < 80 or t[m][0] > -0.12 or t[m][-1] < T_JUDGE or np.diff(t[m]).max() > 0.03:
        return None
    t, S, Rh = t[m], S[m], Rh[m]
    Bw, Ax = r['base_w'].astype(float)[ok][k][m], r['ax_w'].astype(float)[ok][k][m]
    tg = np.arange(t[0] + 0.01, t[-1] - 0.01, 0.001)
    # Platform part: Mocap only (0.2-0.4 mm noise at 300 Hz)
    Bs = np.c_[[UnivariateSpline(t, Bw[:, i], k=5, s=len(t) * SMOOTH_MM ** 2)(tg) for i in range(3)]].T
    Axs = np.c_[[UnivariateSpline(t, Ax[:, i], k=5, s=len(t) * 0.02 ** 2)(tg) for i in range(3)]].T
    # Hand part: smooth the measured VELOCITY (rev/s) and integrate; position fixes the constant
    ht_, hp_, hv_ = r['sens_t'].astype(float), r['hand_pos'].astype(float), r['hand_vel'].astype(float)
    hm = (ht_ > t[0] - 0.03) & (ht_ < t[-1] + 0.03)
    kk = np.r_[True, np.diff(ht_[hm]) > 1e-4]
    ht_, hp_, hv_ = ht_[hm][kk], hp_[hm][kk], hv_[hm][kk]
    if len(ht_) < 15 or np.diff(ht_).max() > 0.065:          # telemetry drops of 3-4 samples are bridged by the spline
        return None
    vs = UnivariateSpline(ht_, hv_, k=4, s=len(ht_) * HAND_V_SMOOTH ** 2)
    hi = vs.antiderivative()
    off = np.median(hp_ - hi(ht_))
    hs = hi(tg) + off
    Ss = Bs + hs[:, None] * Axs
    Vs = np.gradient(Ss, tg, axis=0) * 1e-3
    As = np.gradient(Vs, tg, axis=0)
    Ri = np.stack([np.stack([np.interp(tg, t, Rh[:, a, b]) for b in range(3)], -1) for a in range(3)], 1)   # (n,3,3)
    gw = np.array([0, 0, -G]) - As
    gh = np.einsum('nji,nj->ni', Ri, gw)
    cx, cy, cz = r['fit_w']; t0f = r['fit_t0']                              # fit is in (t - t_land_ann); t = t* + ...
    tt = tg - t0f
    B = np.c_[cx[0] + cx[1] * tt, cy[0] + cy[1] * tt, cz[0] + cz[1] * tt - 0.5 * G * 1e3 * tt ** 2]
    Bv = np.c_[np.full(len(tt), cx[1]), np.full(len(tt), cy[1]), cz[1] - G * 1e3 * tt] * 1e-3
    rel = np.einsum('nji,nj->ni', Ri, B - Ss)
    relv = np.einsum('nji,nj->ni', Ri, Bv - Vs)
    above = np.where((rel[:, 2] > Z0) & (tg < 0))[0]
    if not len(above):
        return None
    i0 = above[-1]
    return dict(t0=float(tg[i0]), pos0=rel[i0], vel0=relv[i0], tg=tg, g=gh, hs=hs, seat=Ss)


def replay(s, pr, az=0.0, log=None):
    c, sn = np.cos(az), np.sin(az)
    Rz = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
    s.reset(Rz @ pr['pos0'], Rz @ pr['vel0'])
    tg, g = pr['tg'], pr['g']
    n = int((T_JUDGE - pr['t0']) / DT)
    out = dict(caught=False, lost=False, t_seat=np.nan, z_reb=np.nan, r_max=0.0)
    zmax = -1e9; unseat = pr['t0']; first_touch = None; seat_since = None; t_seat_first = np.nan
    for i in range(n):
        t = pr['t0'] + i * DT
        if i % 20 == 0:
            k = min(np.searchsorted(tg, t), len(tg) - 1)
            gv = Rz @ g[k]
            a = (-gv[0], -gv[1], -G - gv[2])
        s.step(a)
        if i % 10 == 0:
            b = s.ball
            rr = float(np.hypot(b[0], b[1]))
            if b[2] < -70 or rr > 130 or b[2] > 500:
                out['lost'] = True
                break
            if first_touch is None and s.data.ncon > 0:
                first_touch = t
            if t > 0.012:
                zmax = max(zmax, b[2]); out['r_max'] = max(out['r_max'], rr)
            if np.linalg.norm(b) > 2.5:
                unseat = t; seat_since = None
            elif seat_since is None:
                seat_since = t
            if seat_since is not None and np.isnan(t_seat_first) and t - seat_since > 0.03:
                t_seat_first = seat_since
            if log is not None and i % 40 == 0:
                log.append((t, b.copy(), s.q.copy() if s.n else None))
    if not out['lost']:
        out['caught'] = bool(unseat < T_JUDGE - 0.04)
        out['t_seat'] = float(unseat) if out['caught'] else np.nan
        out['t_seat_first'] = float(t_seat_first)
        out['z_reb'] = float(zmax)
        if s.n and not s.fixed:
            out['n_latched'] = int(np.sum(s.q > -np.radians(1.5)))
    out['t_touch'] = first_touch
    return out


_P = {}


def run(a):
    name, idx, pr, kw, seed = a
    rng = np.random.default_rng(seed)
    pk = {k[2:]: v for k, v in kw.items() if k.startswith('p.')}
    hk = {k: v for k, v in kw.items() if not k.startswith('p.')}
    key = (name, json.dumps(kw, sort_keys=True))
    if key not in _P:
        _P.clear()
        _P[key] = HandSim(Params(**pk), **dict(VAR[name], **hk))
    o = replay(_P[key], pr, az=rng.uniform(0, 2 * np.pi))
    o.update(name=name, idx=idx)
    return o


def load(paths):
    recs = []
    for p in paths:
        recs += pickle.load(open(p, 'rb'))
    return recs


def run_all(recs, names, kw, pool, seed=0):
    prs = [(i, prepare(r)) for i, r in enumerate(recs)]
    jobs = [(nm, i, pr, kw, seed * 100003 + i) for nm in names for i, pr in prs if pr is not None]
    return pool.map(run, jobs, chunksize=8)


BINS = ((0, 10), (10, 15), (15, 20), (20, 25), (25, 30), (30, 40), (40, 60))


def report(recs, res, names):
    """catch rate by measured entry offset: the real cup next to each simulated variant on the SAME Landings"""
    idx = sorted(set(x['idx'] for x in res))
    er = np.array([recs[i]['entry_r'] for i in idx]); real = np.array([bool(recs[i]['raw_caught']) for i in idx])
    by = {nm: {x['idx']: x for x in res if x['name'] == nm} for nm in names}
    C = {nm: np.array([by[nm][i]['caught'] for i in idx]) for nm in names}
    print('entry mm      n   REAL cup | ' + ' | '.join('%13s' % nm for nm in names))
    for lo, hi in BINS + ((0, 60),):
        m = (er >= lo) & (er < hi)
        if m.sum():
            print('%3d-%-3d  %5d    %5.3f   | ' % (lo, hi, m.sum(), real[m].mean()) + ' | '.join('%13.3f' % C[nm][m].mean() for nm in names))
    for nm in names:
        c = C[nm]
        lost = np.array([by[nm][i]['lost'] for i in idx])
        lat = [by[nm][i].get('n_latched') for i in idx if by[nm][i]['caught'] and by[nm][i].get('n_latched') is not None]
        nl = [by[nm][i].get('n_latched') for i in idx if not by[nm][i]['caught'] and not by[nm][i]['lost'] and by[nm][i].get('n_latched') is not None]
        print('%-13s seated at t*+0.24 s %.3f | in the hand but NOT seated %.3f | left the hand %.3f | seated among real-caught %.3f, among real-missed %.3f (n %d)%s%s'
              % (nm, c.mean(), (~c & ~lost).mean(), lost.mean(), c[real].mean(), c[~real].mean(), (~real).sum(),
                 ' | all 3 latched when seated %.3f' % np.mean(np.array(lat) == 3) if lat else '',
                 ' | unseated with 1-2 petals shut %.3f of all' % (np.sum((np.array(nl) > 0) & (np.array(nl) < 3)) / len(idx)) if nl else ''))
    if len(names) > 1:
        ref = names[0]
        for nm in names[1:]:
            up = int(np.sum(C[nm] & ~C[ref])); dn = int(np.sum(~C[nm] & C[ref]))
            se = np.sqrt(up + dn) / len(idx)
            print('   %s vs %s: %+.3f (+%d / -%d Landings, paired s.e. %.3f)' % (nm, ref, (up - dn) / len(idx), up, dn, se))
        if len(names) > 2:
            up = int(np.sum(C[names[2]] & ~C[names[1]])); dn = int(np.sum(~C[names[2]] & C[names[1]]))
            print('   %s vs %s: %+.3f (+%d / -%d, paired s.e. %.3f)' % (names[2], names[1], (up - dn) / len(idx), up, dn, np.sqrt(up + dn) / len(idx)))
    return C, real, er


if __name__ == '__main__':
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'calib'))
    import real_stats as RS
    out = sys.argv[1]; names = sys.argv[2].split(';')
    sep = sys.argv.index('--')
    kw = {}
    for a in sys.argv[3:sep]:
        k, v = a.split('=')
        kw[k] = float(v)
    recs = [r for r in (load(sys.argv[sep + 1:]) if len(sys.argv) > sep + 1 else RS.load()) if RS.usable(r)]
    nsub = int(os.environ.get('NSUB', 0))
    if nsub and len(recs) > nsub:
        recs = [recs[i] for i in sorted(np.random.default_rng(2).choice(len(recs), nsub, replace=False))]
    with Pool(int(os.environ.get('NPROC', 4))) as pool:
        res = run_all(recs, names, kw, pool)
    json.dump(dict(kw=kw, res=res, entry_r=[float(r['entry_r']) for r in recs], real=[bool(r['raw_caught']) for r in recs],
                   self_throw=[bool(r['self_throw']) for r in recs], bag=[r['bag'] for r in recs]), open(out, 'w'))
    print('contact', kw, '| Landings replayed', len(set(x['idx'] for x in res)), 'of', len(recs))
    report(recs, res, names)
