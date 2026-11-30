"""The ``human_catch`` Pattern's sim gate (IDEA-16, PWAY-11 P3): replay the
recorded lobs' plan-instant Fits through the executor's own install gate.

Usage (from the repo root, the project venv)::

    python sim/human_catch_gate.py                          # level, today
    python sim/human_catch_gate.py --pretilt-deg 8          # held pre-tilt
    python sim/human_catch_gate.py --limits 600,8000,200000,4500

What it does, per recorded lob (``sim/human_catch_lobs_2026-11-30.json``,
27 lobs of the Sitting of 2026-11-30 with bag-side numbers): the Landing the
policy saw at the plan instant, through the policy's own aim rules
(:meth:`HumanCatchPolicy.drag_corrected` with ``--drag-k``, default 0,
then :meth:`HumanCatchPolicy.edge_aim`, the 35 mm edge aim), compiled by ``schedule.compile_human_catch`` at the lob's
recorded plan lead, then checked by ``executor.check_segment`` from REST at
the wait Site -- the same call ``install_segment`` makes, at the Sitting
limits given.  It scores PLANNING admissibility and the Leg peaks only: there
is no Cup-rim skid or bounce-out model (unmodelled, so nothing here says a
tilted Cup Catches more), and no Tracker (the Fit is the recorded one).

``--pretilt-deg`` > 0 is the static pre-tilt of report section 3 step 1: the
seed REST holds the attitude ``tilt_to_receive`` of a nominal arrival
``pretilt_deg`` off vertical whose Cup axis leans toward ``--pretilt-az-deg``
(the thrower's side), clamped at ``tilt_geometry.MAX_TILT_DEG``; the seed's
Platform xy is the wait Site.  ``--catch-mode receive`` (default) pins the
CATCH's touch-down attitude at that tilt (``CatchTerminal.receive_tilt``) and
lets the planner move and bank freely in between, settling level;
``--catch-mode held`` is the reload's held-axis branch
(``CatchTerminal.hold_tilt``, rest on ``segments.hold_axis_site``), which
refuses ``CATCH_AXIS`` for every recorded lob (2026-12-01: its capture move
takes at most 46 mm of lateral slide; a lob is 20-200 mm from the wait Site).  Cost of ACQUIRING the attitude (the 1.0 s pre-tilt REST) is not
in this per-lob number; it happens once while WAITING.
"""
from __future__ import annotations

import argparse
import contextlib
import dataclasses
import json
import math
import os
import sys
from typing import List, Optional, Tuple

import numpy as np

if __name__ == '__main__':
    _repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    if _repo_root not in sys.path:
        sys.path.insert(0, _repo_root)
    from sim._paths import bootstrap_paths
    bootstrap_paths()

from jugglebot.motion.geometry import StewartGeometry                 # noqa: E402
from jugglebot.motion.skills import admissible as adm                 # noqa: E402
from jugglebot.motion.skills import executor as ex                    # noqa: E402
from jugglebot.motion.skills import human_catch as hc                 # noqa: E402
from jugglebot.motion.skills import nominate as nom                   # noqa: E402
from jugglebot.motion.skills import schedule as sc                    # noqa: E402
from jugglebot.motion.skills import segments as sg                    # noqa: E402
from jugglebot.motion.skills import sites as st                       # noqa: E402
from jugglebot.motion.trajectory import tilt_geometry as tg           # noqa: E402

LOBS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         'human_catch_lobs_2026-11-30.json')
#: ``skill_node._DISPATCH_LOOKAHEAD_S`` (1 / 40 Hz tick + one 25 ms knot).
DISPATCH_LOOKAHEAD_S = 0.05
T_NOW = 100.0
WAIT_XY = (-50.0, 0.0)
#: The live Sitting limits of the brief: Leg vel / acc / jerk, Hand acc.
SITTING_LIMITS = (600.0, 5200.0, 200000.0, 4500.0)


@dataclasses.dataclass(frozen=True)
class Lob:
    id: int
    goal: int
    outcome: str
    plan_lead_s: float
    fit_xy: np.ndarray        # schedule frame, mm
    vel_mm_s: np.ndarray
    truth_xy: Optional[np.ndarray]


@dataclasses.dataclass(frozen=True)
class LobResult:
    id: int
    code: str                 # OK | MARGIN | the refusal code
    margin: float
    peaks: Optional[Tuple[float, float, float]]   # Leg vel, acc, jerk
    aim_xy: np.ndarray
    edge: bool
    aim_err_mm: Optional[float]    # |aim - truth| (the final Fit)
    residual_deg: float            # Cup axis vs reverse arrival

    @property
    def ok(self) -> bool:
        return self.code == 'OK'


def load_lobs(path: str = LOBS_PATH, wait_xy=WAIT_XY) -> List[Lob]:
    with open(path) as fh:
        doc = json.load(fh)
    w = np.asarray(wait_xy, dtype=float)
    out = []
    for r in doc['lobs']:
        truth = r.get('truth_from_wait_mm')
        out.append(Lob(int(r['id']), int(r['goal']), str(r['outcome']),
                       float(r['plan_lead_s']),
                       w + np.asarray(r['fit_from_wait_mm'], dtype=float),
                       np.asarray(r['vel_mm_s'], dtype=float),
                       None if truth is None else w + np.asarray(truth, float)))
    return out


def pretilt(angle_deg: float, azimuth_deg: float) -> Tuple[float, float]:
    """(rx, ry) rad of the static pre-tilt: ``tilt_to_receive`` of a nominal
    arrival ``angle_deg`` off vertical travelling AWAY from ``azimuth_deg``
    (so the Cup axis leans toward it), clamped at ``MAX_TILT_DEG``."""
    a = math.radians(float(angle_deg))
    if a <= 0.0:
        return (0.0, 0.0)
    az = math.radians(float(azimuth_deg) + 180.0)
    v = np.array([math.sin(a) * math.cos(az), math.sin(a) * math.sin(az),
                  -math.cos(a)])
    rx, ry = tg.tilt_to_receive(v, max_tilt_deg=tg.MAX_TILT_DEG)
    return (float(rx), float(ry))


def residual_deg(tilt, vel) -> float:
    """Angle between the Cup axis at ``tilt`` and the reverse arrival."""
    axis = tg.cup_axis(float(tilt[0]), float(tilt[1]))
    rev = -np.asarray(vel, dtype=float) / float(np.linalg.norm(vel))
    return float(np.degrees(np.arccos(np.clip(axis @ rev, -1.0, 1.0))))


@contextlib.contextmanager
def _capture_reports():
    """Spy on ``admissible.margin`` (read by the executor at call time) to
    see the gated plan's Leg peaks without a second copy of the check."""
    box = []
    real = adm.margin

    def spy(report, limits, frac=adm.MARGIN_FRAC):
        box.append(report)
        return real(report, limits, frac)
    adm.margin = spy
    try:
        yield box
    finally:
        adm.margin = real


class HumanCatchGate:
    """One configuration of the gate; :meth:`check` scores one lob."""

    def __init__(self, *, limits=SITTING_LIMITS, wait_xy=WAIT_XY,
                 pretilt_deg: float = 0.0, pretilt_az_deg: float = 36.0,
                 catch_mode: str = 'receive', drag_k: float = 0.0):
        if catch_mode not in ('receive', 'held'):
            raise ValueError('catch_mode is receive or held, got %r'
                             % (catch_mode,))
        self.catch_mode = catch_mode
        self.geom = StewartGeometry()
        self.limits = nom.sitting_limits(*limits)
        self.cfg = sg.SegmentConfig(planner_mode='pose')
        self.wait_xy = np.asarray(wait_xy, dtype=float)
        self.tilt = pretilt(pretilt_deg, pretilt_az_deg)
        self.held = bool(np.hypot(*self.tilt) > 0.0)
        self.policy = hc.HumanCatchPolicy(home_xy_mm=tuple(self.wait_xy),
                                          landing_drag_k=drag_k)

    def seed(self):
        site = st.Site('W', np.array([self.wait_xy[0], self.wait_xy[1],
                                      st.CATCH_CUP_Z_MM]))
        state = nom.rest_state(site.rest_site_mm())
        if not self.held:
            return state
        pose = np.array(state.pose, dtype=float)
        pose[3], pose[4] = self.tilt
        return type(state).at_rest(pose, state.hand_rev)

    def check(self, lob: Lob) -> LobResult:
        t_land = T_NOW + lob.plan_lead_s
        evt = hc.HumanThrowEvt(
            track_id=lob.id, flight_seq=0, revision=0,
            landing_mm=(float(lob.fit_xy[0]), float(lob.fit_xy[1]),
                        st.CATCH_CUP_Z_MM),
            landing_vel_mm_s=tuple(float(v) for v in lob.vel_mm_s),
            landing_time_s=t_land)
        aimed, _outside, edge = self.policy.edge_aim(
            self.policy.drag_corrected(evt, lob.plan_lead_s))
        aim = np.asarray(aimed.landing_mm, dtype=float)
        sched = sc.compile_human_catch(aim, lob.vel_mm_s, t_land, T_NOW,
                                       DISPATCH_LOOKAHEAD_S)
        sk = sched.skills[0]
        lp = sk.landing_prior
        rest = sk.site.rest_site_mm()
        hold, receive = None, sk.receive_tilt
        if self.held and self.catch_mode == 'held':
            rest = sg.hold_axis_site(lp.pos_mm, self.tilt, float(rest[2]))
            hold, receive = self.tilt, None
        elif self.held:
            receive = self.tilt
        term = ex.CatchTerminal(
            landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
            t_land_s=float(lp.t_land_abs_s), rest_site_mm=rest,
            then_throw=None, hold_tilt=hold, receive_tilt=receive)
        with _capture_reports() as box:
            res = ex.check_segment(None, self.seed(), sc.CATCH, term,
                                   sk.dispatch_s(), cfg=self.cfg,
                                   limits=self.limits, geom=self.geom,
                                   reserve_fresh_lead=True)
        rep = box[-1] if box else None
        peaks = None if rep is None else (
            float(rep.peak_leg_vel_mmps), float(rep.peak_leg_acc_mmps2),
            float(rep.peak_leg_jerk_mmps3))
        margin = float(res.margin)
        if res.planned:
            code = 'OK' if margin >= 0.0 else 'MARGIN'
        else:
            code = str(res.code)
        err = (None if lob.truth_xy is None
               else float(np.linalg.norm(aim[:2] - lob.truth_xy)))
        return LobResult(lob.id, code, margin, peaks, aim[:2], bool(edge),
                         err, residual_deg(self.tilt, lob.vel_mm_s))

    def run(self, lobs) -> List[LobResult]:
        return [self.check(lob) for lob in lobs]


def summarise(results: List[LobResult]) -> dict:
    ok = [r for r in results if r.ok]
    pk = np.array([r.peaks for r in ok]) if ok else np.zeros((0, 3))
    errs = [r.aim_err_mm for r in results if r.aim_err_mm is not None]
    codes = {}
    for r in results:
        codes[r.code] = codes.get(r.code, 0) + 1
    return dict(
        n=len(results), codes=codes,
        peak_max=tuple(float(v) for v in pk.max(axis=0)) if len(pk) else None,
        peak_median=(tuple(float(v) for v in np.median(pk, axis=0))
                     if len(pk) else None),
        aim_in35=(float(np.mean(np.array(errs) < 35.0)) if errs else None),
        aim_err_median=float(np.median(errs)) if errs else None,
        residual_median=float(np.median([r.residual_deg for r in results])))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--lobs', default=LOBS_PATH)
    ap.add_argument('--limits', default=','.join('%g' % v
                                                  for v in SITTING_LIMITS),
                    help='Leg vel,acc,jerk and Hand acc')
    ap.add_argument('--pretilt-deg', type=float, default=0.0)
    ap.add_argument('--pretilt-az-deg', type=float, default=36.0)
    ap.add_argument('--drag-k', type=float, default=0.0,
                    help='HumanCatchPolicy landing_drag_k')
    ap.add_argument('--catch-mode', choices=('receive', 'held'),
                    default='receive')
    a = ap.parse_args(argv)
    lim = tuple(float(v) for v in a.limits.split(','))
    gate = HumanCatchGate(limits=lim, pretilt_deg=a.pretilt_deg,
                          pretilt_az_deg=a.pretilt_az_deg,
                          catch_mode=a.catch_mode, drag_k=a.drag_k)
    res = gate.run(load_lobs(a.lobs))
    print('id    code           margin  vel   acc     jerk    aim (x, y)  '
          'edge  aim_err  residual_deg')
    for r in res:
        pk = ('%5.0f %6.0f %7.0f' % r.peaks) if r.peaks else '-' * 20
        print('%-5d %-14s %6.2f  %s  (%4.0f, %4.0f) %-5s %6s  %5.1f' % (
            r.id, r.code, r.margin, pk, r.aim_xy[0], r.aim_xy[1], r.edge,
            '-' if r.aim_err_mm is None else '%.0f' % r.aim_err_mm,
            r.residual_deg))
    print(json.dumps(summarise(res)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
