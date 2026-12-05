"""Release study on the PLANNED production throw profile (stepped release).
Usage: python throw_real.py [out.json]"""
import sys, json
import numpy as np
from multiprocessing import Pool
from model import HandSim
from scenarios import rocker_force_on_ball, DT
from params import Params, G
import real_profiles as RP


def throw_real(s, apex, tau=0.0, tilt_deg=0.0, t_after=0.25, shape=None):
    a0, t_rel_cmd, t_end, _, _ = RP.accel_fn(apex, 'throw', shape)
    a_fn = RP.lagged(a0, tau, DT)
    s.reset((0, 0, 0), q=0.0 if s.n else None)
    tilt = np.radians(tilt_deg)
    v_hand = 0.0; t_rel = None; v_hand_rel = None
    imp = np.zeros(3); peak = 0.0; q_touch = None; out = None
    a_min = 0.0
    n = int(min(t_end, t_rel_cmd + t_after) / DT)
    for i in range(n):
        t = i * DT
        az = a_fn(t)
        if t_rel is None and t >= t_rel_cmd - 1e-9 and az <= -G:
            t_rel, v_hand_rel = t, v_hand
        s.step((G * np.sin(tilt), 0, az - G * (1 - np.cos(tilt))))
        v_hand += az * DT
        if t_rel is not None:
            a_min = min(a_min, az)
            if s.n:
                fr = rocker_force_on_ball(s)
                imp += fr * DT; peak = max(peak, float(np.linalg.norm(fr)))
            if out is None and s.data.ncon == 0 and s.ball[2] > 45:
                v_lab = s.ball_v + np.array([0, 0, v_hand])
                v_eq = v_lab + np.array([0, 0, G * (t - t_rel)])
                out = dict(vz=float(v_eq[2]), v_lat=float(np.hypot(v_eq[0], v_eq[1])), t_clear=t - t_rel)
                break
    if out is None:
        out = dict(vz=np.nan, v_lat=np.nan, t_clear=np.nan)
    out.update(peak=peak, imp_z=float(imp[2]), imp_lat=float(np.hypot(imp[0], imp[1])),
               q_end=[float(np.degrees(x)) for x in s.q] if s.n else [], a_before=float(a0(t_rel_cmd - 1e-4)),
               a_after=float(a0(t_rel_cmd + 1e-4)))
    return out


def case(args):
    apex, tau, pd, sc, mu, tilt = args
    p = Params(past_dc_deg=pd)
    b = throw_real(HandSim(p, petals=False), apex, tau, tilt)
    r = throw_real(HandSim(p, breakaway=False, band_scale=sc, mu_rocker=mu), apex, tau, tilt)
    return dict(apex=apex, tau=tau, past_dc=pd, dvz=(r['vz'] - b['vz']) * 1e3, dvlat=(r['v_lat'] - b['v_lat']) * 1e3,
                vlat=r['v_lat'] * 1e3, bare_vlat=b['v_lat'] * 1e3, peak=r['peak'], q_end=r['q_end'],
                a_before=r['a_before'], a_after=r['a_after'], nominal=sc is None)


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else 'throw_real.json'
    taus = (0.0, 0.003, 0.008, 0.015)
    jobs = [(ap, tau, pd, None, 0.3, 0.0) for pd in (4.0, 2.0) for ap in RP.APEXES for tau in taus]
    rng = np.random.default_rng(3)
    for ap in RP.APEXES:                       # mismatch scatter at latch 4 deg, 8 ms lag
        for k in range(16):
            jobs.append((ap, 0.008, 4.0, list(np.clip(rng.normal(1, .15, 3), .6, 1.4)), float(rng.uniform(.2, .6)),
                         float(rng.uniform(0, 0.3))))
    with Pool(4) as pool:
        res = pool.map(case, jobs)
    json.dump(res, open(out, 'w'))
    for pd in (4.0, 2.0):
        print(f'latch {pd} deg: dvz vs bare cup (mm/s) | peak petal force (N); cols = servo lag ms', [t * 1e3 for t in taus])
        for ap in RP.APEXES:
            rr = [x for x in res if x['nominal'] and x['apex'] == ap and x['past_dc'] == pd]
            print(f"  apex {ap:4.2f} a {rr[0]['a_before']:+6.1f} -> {rr[0]['a_after']:+7.1f} m/s2 | "
                  + ' '.join(f"{x['dvz']:7.2f}" for x in rr) + ' | ' + ' '.join(f"{x['peak']:5.2f}" for x in rr))
    print('mismatch scatter (latch 4, lag 8 ms): apex, dvz mean/sd, added lateral mean/sd (mm/s)')
    for ap in RP.APEXES:
        rr = [x for x in res if not x['nominal'] and x['apex'] == ap]
        print(f"  {ap:4.2f}  {np.mean([x['dvz'] for x in rr]):7.2f} {np.std([x['dvz'] for x in rr]):6.2f}   "
              f"{np.mean([x['dvlat'] for x in rr]):6.2f} {np.std([x['dvlat'] for x in rr]):6.2f}")
