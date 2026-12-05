"""Bench rig prediction [simulated]: a STATIONARY hand, ball delivered down a tilted tube.

The tube gives the ball the measured entry kinematics of a self Throw (closing 2.75 m/s, sideways 0.68 m/s:
a tube 14 deg from vertical) or of a Feed (4.1 / 0.89 m/s: 12 deg).  The hand does not move, so gravity is
a constant 1 g; on the robot the Hand is falling away and then braking.  The offset is defined exactly as
in the measured Landings: where the ball's straight path would cross the seat height, relative to the cup axis.
Direction: 'far' = offset in the direction the ball travels across the cup, 'near' = against it, 'cross' = sideways.

Usage: python rig.py OUT.json [n_per_cell] [key=value contact ...]
"""
import sys, os, json
import numpy as np
from multiprocessing import Pool
import replay as RP
from model import HandSim
from params import Params, G

KIN = {'self Throw': (2.75, 0.68), 'Feed': (4.10, 0.89)}
CELLS = [('centre', 0, 0)] + [('far', r, 0) for r in (10, 20, 30, 40)] + [('near', -r, 0) for r in (10, 20, 30)] + [('cross', 0, r) for r in (10, 20, 30)]
CONTACT = dict(e_cup=0.26, mu_cup=0.25, roll_cup=0.01, mu_rocker=0.25, e_rocker=0.26)
_S = {}


def synth(vz, vlat, ox, oy, rng):
    """a replay record for a static hand: ball starts Z0 above the seat on a straight path to (ox, oy, 0)"""
    vz = vz * rng.normal(1, 0.03); vl = vlat * rng.normal(1, 0.08)
    ox, oy = ox + rng.normal(0, 2.5), oy + rng.normal(0, 2.5)          # tube slop
    tf = RP.Z0 * 1e-3 / vz                                             # gravity over 70 mm is neglected in the aim
    pos0 = np.array([ox - vl * tf * 1e3, oy, RP.Z0])
    tg = np.arange(-tf - 0.002, RP.T_JUDGE + 0.05, 0.001)
    return dict(t0=float(-tf), pos0=pos0, vel0=np.array([vl, 0.0, -vz]), tg=tg, g=np.tile([0.0, 0.0, -G], (len(tg), 1)))


def job(a):
    name, kin, cell, n, seed, contact = a
    key = (name, json.dumps(contact, sort_keys=True))
    if key not in _S:
        _S.clear(); _S[key] = HandSim(Params(), **dict(RP.VAR[name], **contact))
    s = _S[key]; rng = np.random.default_rng(seed)
    vz, vl = KIN[kin]; res = []
    for _ in range(n):
        o = RP.replay(s, synth(vz, vl, cell[1], cell[2], rng), az=rng.uniform(0, 2 * np.pi))
        res.append((bool(o['caught']), bool(o['lost']), int(o.get('n_latched', -1))))
    return dict(name=name, kin=kin, cell=cell, res=res)


if __name__ == '__main__':
    out = sys.argv[1]; n = int(sys.argv[2]) if len(sys.argv) > 2 else 20
    contact = dict(CONTACT); contact.update({k: float(v) for k, v in (a.split('=') for a in sys.argv[3:])})
    names = ('bare cup', 'fixed funnel', '3 petals')
    jobs = [(nm, kin, c, n, 11 + 97 * i, contact) for nm in names for kin in KIN for i, c in enumerate(CELLS)]
    jobs.sort(key=lambda j: j[0])
    with Pool(int(os.environ.get('NPROC', 3))) as pool:
        R = pool.map(job, jobs, chunksize=len(CELLS) * len(KIN))
    json.dump(dict(contact=contact, n=n, res=R), open(out, 'w'))
    print('static hand on the rig, %d drops per cell, contact %s' % (n, contact))
    for kin in KIN:
        print('%s kinematics (closing %.2f, sideways %.2f m/s): seated at 0.24 s  [left the hand]' % ((kin,) + KIN[kin]))
        print('   offset mm        ' + '   '.join('%14s' % nm for nm in names))
        for c in CELLS:
            row = []
            for nm in names:
                r = next(x for x in R if x['name'] == nm and x['kin'] == kin and tuple(x['cell']) == c)['res']
                row.append('%5.2f  [%4.2f]' % (np.mean([x[0] for x in r]), np.mean([x[1] for x in r])))
            print('   %-6s %3d       ' % (c[0], abs(c[1]) + abs(c[2])) + '   '.join('%14s' % x for x in row))
