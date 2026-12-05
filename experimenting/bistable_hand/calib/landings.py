"""Per-Landing hand-frame records from the extracted series [measured: Mocap + Hand telemetry].

Usage: python landings.py ../data/landings/<bag>.npz [...]   -> ../data/landings/<bag>_rec.pkl

For every announced Landing in the Hand (self Throw or Feed):
  * the Platform Mocap frame per 300 Hz frame (Kabsch, the repo probe's kabsch_all),
  * the SEAT CENTRE line in that frame, calibrated per bag from the ball marker while the Hand ball
    sensor reads held and settled, as a linear function of the measured Hand position,
  * the ball's free-flight fit (world, gravity fixed) on the way in, extrapolated to the instant t*
    it would reach the seat height: entry offset, closing speed, lateral speed in the HAND frame,
  * the ball track after contact in the hand frame (rebound, settle, seated or lost),
  * the Hand ball sensor around it,
  * the seat centre world track and frame rotation, for replaying the Hand's real motion in the sim.
Hand frame: z = Hand axis (direction the seat moves per Hand rev), origin = seated ball centre.
Timing: tools/probes/_bag_time.py conventions, exactly as release_settle_bag_probe.features().
"""
import sys, os, pickle
import numpy as np
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
sys.path[:0] = [os.path.join(REPO, 'tools', 'probes')]
import _bag_time as bt
from release_settle_bag_probe import kabsch_all

G = 9806.65


def prep(npz):
    D = np.load(npz, allow_pickle=True)
    cmd, ht, plat, unl, ann, clk = (D[k] for k in ['cmd', 'ht', 'plat', 'unl', 'ann', 'clk'])
    clk = clk[np.argsort(clk[:, 1])] if len(clk) else clk
    err_at = (lambda tj: np.interp(tj, clk[:, 1], clk[:, 2])) if len(clk) else (lambda tj: np.zeros_like(tj))
    cmd = cmd[np.unique(cmd[:, 1], return_index=True)[1]]
    ht = ht[np.argsort(ht[:, 0])]
    th, _ = bt.robot_state_bridge_time(ht[:, 1], ht[:, 0], ht[:, 8], ht[:, 9] > .5, cmd[:, 1], cmd[:, 0])
    ok = np.isfinite(th); ht, th = ht[ok], th[ok]
    o = np.argsort(th, kind='stable'); ht, th = ht[o], th[o]
    k = np.r_[True, np.diff(th) > 1e-6]; ht, th = ht[k], th[k]
    plat = plat.copy(); unl = unl.copy()
    plat[:, 0] = bt.mocap_time_on_bridge_clock(plat[:, 0], err_at(plat[:, 0]))
    unl[:, 0] = bt.mocap_time_on_bridge_clock(unl[:, 0], err_at(unl[:, 0]))
    unl = unl[np.argsort(unl[:, 0], kind='stable')]
    nl = len(D['plat_labels'])
    fr_t, fi = np.unique(plat[:, 0], return_inverse=True)
    P = np.full((len(fr_t), nl, 3), np.nan)
    P[fi, plat[:, 1].astype(int)] = plat[:, 2:5]
    full = np.isfinite(P).all((1, 2))
    tmpl = P[np.where(full)[0][0]]
    Rk, ck = kabsch_all(P, tmpl)
    return dict(bag=str(D['bag']), ht=ht, th=th, unl=unl, ann=ann, fr_t=fr_t, Rk=Rk, ck=ck)


def hand_at(S, t, delta=0.0):
    """measured Hand position (rev) at Mocap-clock time t; telemetry is read at t + delta (per-bag lag, see seat_line)"""
    from scipy.interpolate import CubicHermiteSpline
    if '_hs' not in S:
        S['_hs'] = CubicHermiteSpline(S['th'], S['ht'][:, 4], S['ht'][:, 5])
    tt = np.clip(np.asarray(t) + delta, S['th'][0], S['th'][-1])
    lin = np.interp(tt, S['th'], S['ht'][:, 4])
    j = np.clip(np.searchsorted(S['th'], tt), 1, len(S['th']) - 1)
    gap = S['th'][j] - S['th'][j - 1]
    return np.where(gap < 0.03, S['_hs'](tt), lin)


def frame_index(fr_t, t):
    i = np.clip(np.searchsorted(fr_t, t), 0, len(fr_t) - 1)
    i = np.where((i > 0) & (np.abs(fr_t[i - 1] - t) < np.abs(fr_t[i] - t)), i - 1, i)
    return i, np.abs(fr_t[i] - t) < 1e-4


def seat_line(S, lag0=0.013):
    """q(h) = q0 + q1 h: seated ball centre in the Platform frame vs Hand position (rev), and the
    telemetry-to-Mocap lag (S['delta']).  Uses every sample taken while the Hand ball sensor reads held:
    1. RANSAC line (direction within 25 deg of the Platform normal, 25-40 mm/rev) at a first-guess lag,
    2. lag by grid search: fast Hand motion with the ball held must stay on the line,
    3. final least squares on slow samples only (a ball still rolling is rejected by the 5 mm gate)."""
    ht, th, unl, fr_t, Rk, ck = S['ht'], S['th'], S['unl'], S['fr_t'], S['Rk'], S['ck']
    held = (ht[:, 7] > .5) & (ht[:, 11] > .5)
    tu = unl[:, 0]
    j = np.clip(np.searchsorted(th, tu), 1, len(th) - 1)
    fi, same = frame_index(fr_t, tu)
    m = held[j] & held[j - 1] & (np.abs(th[j] - tu) < 0.03) & (np.abs(th[j - 1] - tu) < 0.03) & same & np.isfinite(Rk[fi, 0, 0])
    Q = np.einsum('nji,nj->ni', Rk[fi[m]], unl[m, 1:4] - ck[fi[m]])
    ta = tu[m]
    slow = (np.abs(ht[j[m], 5]) < 15.0) & (np.abs(ht[j[m] - 1, 5]) < 15.0)
    h = hand_at(S, ta, lag0)
    rng = np.random.default_rng(0)
    sub = rng.choice(len(h), min(len(h), 8000), replace=False)
    hs, Qs = h[sub], Q[sub]
    best, B = -1, None
    for _ in range(6000):
        i, j2 = rng.integers(0, len(hs), 2)
        if abs(hs[i] - hs[j2]) < 1.5:
            continue
        b1 = (Qs[j2] - Qs[i]) / (hs[j2] - hs[i])
        nb = np.linalg.norm(b1)
        if not 25 < nb < 40 or b1[2] < 0.9 * nb:
            continue
        b0 = Qs[i] - b1 * hs[i]
        n_in = int((np.linalg.norm(Qs - b0 - np.outer(hs, b1), axis=1) < 6).sum())
        if n_in > best:
            best, B = n_in, np.array([b0, b1])
    if B is None:
        raise RuntimeError('no seat line')
    near = np.linalg.norm(Q - np.c_[np.ones(len(h)), h] @ B, axis=1) < 90
    Q, ta, slow = Q[near], ta[near], slow[near]
    bst = (1e9, lag0, B)
    for dl in np.arange(-0.010, 0.0401, 0.001):
        X = np.c_[np.ones(len(ta)), hand_at(S, ta, dl)]
        Bd = B
        for _ in range(2):
            rs = np.linalg.norm(Q - X @ Bd, axis=1)
            kk = rs < 12
            Bd = np.linalg.lstsq(X[kk], Q[kk], rcond=None)[0]
        sc = float(np.sqrt(np.mean(np.minimum(np.linalg.norm(Q - X @ Bd, axis=1), 12) ** 2)))
        if sc < bst[0]:
            bst = (sc, float(dl), Bd)
    S['delta'] = bst[1]
    B = bst[2]
    # direction and scale from the all-speed fit (wide Hand range); only the OFFSET from slow samples,
    # which often sit at one Hand height and cannot fix a slope
    q1 = B[1]
    nq = np.linalg.norm(q1)
    if not 31.5 < nq < 33.2:
        q1 = q1 / nq * 32.4                      # Mocap-scale value of GEOM_HAND_MM_PER_REV (32.567) seen on well-conditioned bags
    hsl = hand_at(S, ta[slow], S['delta'])
    D = Q[slow] - np.outer(hsl, q1)
    q0 = np.median(D, axis=0)
    for gate in (8, 5, 5):
        keep = np.linalg.norm(D - q0, axis=1) < gate
        q0 = D[keep].mean(0)
    res = np.linalg.norm(D - q0, axis=1)
    keep = res < 5
    return q0, q1, int(keep.sum()), float(np.sqrt(np.mean(res[keep] ** 2)))


def hand_frame(q1):
    z = q1 / np.linalg.norm(q1)
    x = np.array([1.0, 0, 0]) - z[0] * z; x /= np.linalg.norm(x)
    return np.c_[x, np.cross(z, x), z]            # columns: hand axes in the Platform frame


def landings(S, q0, q1):
    ht, th, unl, ann, fr_t, Rk, ck = S['ht'], S['th'], S['unl'], S['ann'], S['fr_t'], S['Rk'], S['ck']
    Hf = hand_frame(q1)
    hp = hand_at(S, fr_t, S['delta'])
    seat_w = ck + np.einsum('nij,nj->ni', Rk, q0 + np.outer(hp, q1))       # seat centre, world, per frame
    base_w = ck + Rk @ q0                                                  # seat at Hand position 0
    ax_w = Rk @ q1                                                         # seat travel per Hand rev, world
    Rh = Rk @ Hf                                                           # hand axes in world, per frame
    tu = unl[:, 0]
    fi, same = frame_index(fr_t, tu)
    rel = np.full((len(unl), 3), np.nan)
    ok = same & np.isfinite(Rk[fi, 0, 0])
    rel[ok] = np.einsum('nji,nj->ni', Rh[fi[ok]], unl[ok, 1:4] - seat_w[fi[ok]])
    A = ann[ann[:, 15] > .5]
    A = A[np.argsort(A[:, 0])]
    # one record per Throw: the LAST announcement with the same thrower and throw_time (within 0.3 s)
    keep = []
    for i in range(len(A)):
        if keep and A[keep[-1], 2] == A[i, 2] and abs(A[keep[-1], 9] - A[i, 9]) < 0.3:
            keep[-1] = i
        else:
            keep.append(i)
    out = []
    for a in A[keep]:
        tl, tthr = a[14], a[9]
        r = dict(bag=S['bag'], t_land_ann=tl, self_throw=bool(a[2] > .5), tof=a[10], ann_land=a[11:14].copy())
        u0, u1 = np.searchsorted(tu, [tl - 0.45, tl + 0.95])
        U = unl[u0:u1]; RL = rel[u0:u1]; t = U[:, 0]
        if len(U) < 30:
            r['status'] = 'no_mocap'; out.append(r); continue
        tau = t - tthr
        pred = a[3:6] + np.outer(tau, a[6:9]); pred[:, 2] -= 0.5 * G * tau ** 2
        fl = (RL[:, 2] > 55) & (t < tl + 0.05)                             # free flight: well above the seat
        sel = fl & (np.linalg.norm(U[:, 1:4] - pred, axis=1) < 200)
        co = None
        for gate in (80, 30, 10, 5):
            if sel.sum() < 15:
                break
            tt = t[sel] - tl
            X = np.c_[np.ones_like(tt), tt]
            cx = np.linalg.lstsq(X, U[sel, 1], rcond=None)[0]
            cy = np.linalg.lstsq(X, U[sel, 2], rcond=None)[0]
            cz = np.linalg.lstsq(X, U[sel, 3] + 0.5 * G * tt ** 2, rcond=None)[0]
            co = (cx, cy, cz)
            fit = np.c_[cx[0] + cx[1] * (t - tl), cy[0] + cy[1] * (t - tl), cz[0] + cz[1] * (t - tl) - 0.5 * G * (t - tl) ** 2]
            sel = fl & (np.linalg.norm(U[:, 1:4] - fit, axis=1) < gate)
        if co is None or sel.sum() < 15 or np.ptp(t[sel]) < 0.05:
            r['status'] = 'no_flight_fit'; r['n_fl'] = int(sel.sum()); out.append(r); continue
        cx, cy, cz = co
        r['n_fl'] = int(sel.sum()); r['fit_rms'] = float(np.sqrt(np.mean(np.sum((U[sel, 1:4] - fit[sel]) ** 2, 1))))
        r['t_last_fl'] = float(t[sel][-1] - tl)
        # t*: the fit reaches the seat height along the Hand axis, using the Hand's REAL motion
        f0, f1 = np.searchsorted(fr_t, [tl - 0.15, tl + 0.2])
        ft = fr_t[f0:f1]
        if len(ft) < 30 or not np.isfinite(seat_w[f0:f1, 0]).sum() > 0.8 * len(ft):
            r['status'] = 'no_platform'; out.append(r); continue
        fb = np.c_[cx[0] + cx[1] * (ft - tl), cy[0] + cy[1] * (ft - tl), cz[0] + cz[1] * (ft - tl) - 0.5 * G * (ft - tl) ** 2]
        frel = np.einsum('nji,nj->ni', Rh[f0:f1], fb - seat_w[f0:f1])
        good = np.isfinite(frel[:, 2])
        cross = np.where(good[:-1] & good[1:] & (frel[:-1, 2] > 0) & (frel[1:, 2] <= 0))[0]
        if not len(cross):
            r['status'] = 'no_crossing'; r['zrel_min'] = float(np.nanmin(frel[:, 2])); out.append(r); continue
        k = cross[0]
        w = frel[k, 2] / (frel[k, 2] - frel[k + 1, 2])
        ts = ft[k] + w * (ft[k + 1] - ft[k])
        ent = frel[k] + w * (frel[k + 1] - frel[k])
        # relative velocity at t*: slope of the fit-minus-seat track over the 40 ms before (free of contact)
        mm_ = good & (ft > ts - 0.045) & (ft <= ts + 1e-4)
        vrel = np.polyfit(ft[mm_] - ts, frel[mm_], 1)[0] if mm_.sum() > 6 else np.full(3, np.nan)
        kk = f0 + k
        r.update(status='ok', t_star=float(ts), dt_arr=float(ts - tl), entry=ent[:2].copy(), entry_r=float(np.hypot(ent[0], ent[1])),
                 vrel=vrel, tilt_deg=float(np.degrees(np.arccos(np.clip(Rh[kk, 2, 2], -1, 1)))),
                 axis_w=Rh[kk, :, 2].copy())
        # where the ball was 60 ms before t* (hand frame): start state for the sim replay
        # --- track after contact, hand frame
        i0 = np.where(sel)[0][-1]
        tr_t, tr_p = [t[i0]], [RL[i0]]
        vel = np.polyfit(t[sel][-6:] - t[i0], RL[sel][-6:], 1)[0] if sel.sum() >= 6 else np.zeros(3)
        j = i0 + 1
        while j < len(U):
            j1 = j
            while j1 < len(U) and t[j1] - t[j] < 1e-4:
                j1 += 1
            dt = t[j] - tr_t[-1]
            if dt > 0.06:
                break
            cand = RL[j:j1]
            pr = tr_p[-1] + vel * dt
            d = np.linalg.norm(cand - pr, axis=1)
            if np.isfinite(d).any() and np.nanmin(d) < 12 + 600 * dt:
                p = cand[np.nanargmin(d)]
                v_new = (p - tr_p[-1]) / dt
                vel = 0.5 * vel + 0.5 * v_new
                tr_t.append(t[j]); tr_p.append(p)
            j = j1
        tr_t = np.array(tr_t) - ts; tr_p = np.array(tr_p)
        r['track_t'] = tr_t.astype(np.float32); r['track'] = tr_p.astype(np.float32)
        # flight samples before contact, hand frame (for checking the sim's approach)
        r['fl_t'] = (t[sel] - ts).astype(np.float32); r['fl'] = RL[sel].astype(np.float32)
        # Hand ball sensor
        h0, h1 = np.searchsorted(th, [ts - 0.2 + S['delta'], ts + 0.9 + S['delta']])
        r['sens_t'] = (th[h0:h1] - S['delta'] - ts).astype(np.float32)
        r['sens'] = ((ht[h0:h1, 7] > .5) & (ht[h0:h1, 11] > .5)).astype(np.int8)
        r['sens_raw'] = (ht[h0:h1, 10] > .5).astype(np.int8)
        r['hand_pos'] = ht[h0:h1, 4].astype(np.float32); r['hand_vel'] = ht[h0:h1, 5].astype(np.float32)
        # seat motion for the replay (world), 300 Hz
        g0, g1 = np.searchsorted(fr_t, [ts - 0.25, ts + 0.9])
        r['seat_t'] = (fr_t[g0:g1] - ts).astype(np.float32); r['seat_w'] = seat_w[g0:g1].astype(np.float32)
        r['Rh'] = Rh[g0:g1].astype(np.float32)
        r['base_w'] = base_w[g0:g1].astype(np.float32); r['ax_w'] = ax_w[g0:g1].astype(np.float32)
        r['fit_w'] = np.array([cx, cy, cz]); r['fit_t0'] = float(tl - ts)
        out.append(r)
    return out


def classify(r, r_tol=5.0, z_tol=12.0, t_judge=0.24):
    """adds caught / t_settle / rebound measures.  Seated = within r_tol laterally (pure Mocap) and z_tol
    axially (z carries the Hand-telemetry interpolation error) of the seat.  Judged at t* + 0.20..0.24 s:
    a running Pattern re-throws at Dwell 0.27 s."""
    if r.get('status') != 'ok':
        return r
    t, p = r['track_t'], r['track']
    rl = np.hypot(p[:, 0], p[:, 1])
    seated = (rl < r_tol) & (np.abs(p[:, 2]) < z_tol)
    r['track_end'] = float(t[-1]) if len(t) else np.nan
    st_, s = r['sens_t'], r['sens']
    w = (st_ > 0.12) & (st_ < 0.26)
    r['sens_caught'] = bool(w.any() and s[w].mean() > 0.5)
    on = np.where((st_ > -0.05) & (s > 0))[0]
    r['sens_t_on'] = float(st_[on[0]]) if len(on) else np.nan
    # RAW bit (the debounced one lags by 100-240 ms, ball_possession.py): caught and seat time
    raw = r['sens_raw']
    w = (st_ > 0.16) & (st_ < 0.25)
    r['raw_caught'] = bool(w.sum() >= 3 and raw[w].mean() > 0.7)
    r['raw_t_seat'] = np.nan
    for i in np.where((st_ > -0.03) & (raw > 0))[0]:
        k = (st_ >= st_[i]) & (st_ <= st_[i] + 0.06)
        if raw[k].all():
            r['raw_t_seat'] = float(st_[i]); break
    j = (t > t_judge - 0.04) & (t <= t_judge)
    post = (t > 0) & (t <= t_judge)
    if j.sum() >= 4:
        r['caught'] = bool(seated[j].mean() > 0.8)
    else:
        r['caught'] = None                      # track lost before the judging window (occlusion or the ball left)
    r['t_settle'] = np.nan; r['z_reb'] = np.nan; r['r_max_post'] = np.nan
    if post.sum() >= 5:
        r['r_max_post'] = float(rl[post].max())
        zz = p[post, 2]
        k0 = int(np.argmax(t[post] > 0.012)) if (t[post] > 0.012).any() else 0
        r['z_reb'] = float(zz[k0:].max()) if len(zz[k0:]) else np.nan
        if r['caught']:
            un = t[post][~seated[post]]
            r['t_settle'] = float(un[-1]) if len(un) else 0.0
    return r


if __name__ == '__main__':
    for f in sys.argv[1:]:
        S = prep(f)
        q0, q1, n, rms = seat_line(S)
        recs = [classify(r) for r in landings(S, q0, q1)]
        for r in recs:
            r['seat_cal'] = (n, rms, float(np.linalg.norm(q1)), S['delta'])
        pickle.dump(recs, open(f.replace('.npz', '_rec.pkl'), 'wb'))
        ok = [r for r in recs if r['status'] == 'ok']
        from collections import Counter
        print(S['bag'], 'seat line n=%d rms=%.2f mm |q1|=%.2f mm/rev lag=%.0f ms' % (n, rms, np.linalg.norm(q1), S['delta'] * 1e3),
              dict(Counter(r['status'] for r in recs)), 'caught', dict(Counter(str(r.get('caught')) for r in ok)),
              'sens', dict(Counter(str(r.get('sens_caught')) for r in ok)), flush=True)
