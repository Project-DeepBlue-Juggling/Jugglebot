"""Hand acceleration profiles taken from the PRODUCTION planner (planned, not measured).

planned_profiles.json is written by a read-only probe that calls the repo's
tools/probes/release_step_shape.plan_pair(apex) (columns-site self-throw, release 860,
hand limit 4500, stepped release C-HAND-5) and stores the Hand knots (25 ms grid,
cubic Hermite between knots) for the THROW-from-REST segment and the folded
CATCH-with-throw segment.  Positions in m along the slider, velocities m/s.
"""
import json, os
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
FILES = {'step': 'planned_profiles.json', 'continuous': 'planned_profiles_continuous.json'}
_CACHE = {}


def _load(shape=None):
    """shape: 'step' (C-HAND-5, the default flown since 2026-11-02) or 'continuous' (FEAT-77's other arm);
    None reads $HAND_PROFILES (a file name) or the step file."""
    name = FILES[shape] if shape else os.environ.get('HAND_PROFILES', FILES['step'])
    if name not in _CACHE:
        _CACHE[name] = json.load(open(os.path.join(_HERE, name)))
    return _CACHE[name]


_D = _load()
APEXES = sorted(float(k) for k in _D)


def _seg(apex, which, shape=None):
    D = _load(shape)
    d = D[str(apex)] if str(apex) in D else D[repr(float(apex))]
    return d['throw'] if which == 'throw' else d


def accel_fn(apex, which='throw', shape=None):
    """returns a(t) [m/s^2], t_release [s], t_end [s], and (catch only) t_land."""
    s = _seg(apex, which, shape)
    p, v, h = np.array(s['p']), np.array(s['v']), s['dt']
    a_r = (-6 * p[:-1] + 6 * p[1:]) / h ** 2 + (-4 * v[:-1] - 2 * v[1:]) / h   # at knot i, right side
    a_l = (6 * p[:-1] - 6 * p[1:]) / h ** 2 + (2 * v[:-1] + 4 * v[1:]) / h     # at knot i+1, left side
    n = len(a_r)

    def a(t):
        i = min(max(int(t / h), 0), n - 1)
        u = min(max(t / h - i, 0.0), 1.0)
        return a_r[i] * (1 - u) + a_l[i] * u
    return a, s['kr'] * h, n * h, (s.get('kl', 0) * h), v


def lagged(a, tau, dt):
    """first-order servo lag on acceleration (stand-in for the Hand drive not following a step)"""
    if tau <= 0:
        return a
    st = {'y': None, 't': -1.0}

    def f(t):
        x = a(t)
        if st['y'] is None:
            st['y'] = x
        else:
            st['y'] += (x - st['y']) * (1 - np.exp(-dt / tau))
        return st['y']
    return f
