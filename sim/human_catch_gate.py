"""The ``human_catch`` Pattern's sim gate (IDEA-16, PWAY-11 P3): replay the
recorded lobs' plan-instant Fits through the executor's own install gate.

Usage (from the repo root, the project venv)::

    python sim/human_catch_gate.py                          # level, today
    python sim/human_catch_gate.py --pretilt-deg 8          # held pre-tilt
    python sim/human_catch_gate.py --limits 600,8000,200000,4500
    python sim/human_catch_gate.py --banking-scale 0      # no Banking
    python sim/human_catch_gate.py --banking-ladder       # 1.0, 0.5, 0.0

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

``--banking-scale S`` plans the level Catch with ``S`` of the planner's default
Banking (``HumanCatchPolicy.banking_scale``, ``CatchTerminal.banking_scale``);
``--banking-ladder`` walks ``HumanCatchPolicy.banking_rungs()`` (1.0, 0.5, 0.0
of it) on a refusal and takes the first rung that plans (IDEA-32 / TKT-119);
each lob reports the rung it took and every solve's wall time on this box
(``time.perf_counter`` around ``check_segment``), summarised as
``solve_ms`` (one solve) and ``walk_ms`` (the whole walk).

``--pretilt-deg`` > 0 is the static pre-tilt of report section 3 step 1: the
seed REST holds the attitude ``tilt_to_receive`` of a nominal arrival
``pretilt_deg`` off vertical whose Cup axis leans toward ``--pretilt-az-deg``
(the thrower's side), clamped at ``tilt_geometry.MAX_TILT_DEG``.  The seed is
the terminal of the planned pre-tilt REST (level wait rest -> the same cup Site
at the tilt over ``schedule.PRETILT_S``), so the CUP sits at the wait Site and
the Platform centroid carries the lever-arm shift (2026-12-01: the first cut
tilted the pose in place, which put the cup off the wait Site).
``--catch-mode fixed`` is the constant-attitude Catch
(``schedule.compile_human_catch(fixed_tilt=...)``,
``unified_cycle.CycleGoals.fixed_tilt``): the attitude held from the wait pose
through touch-down and the rest terminal, translation free; with it each lob
also plans the RETURN REST (the Catch's terminal -> the wait Site at the tilt,
``HumanCatchPolicy.return_s``), and :meth:`HumanCatchGate.bracket` scores the
pre-tilt REST and the closing level REST once.  ``--catch-mode receive`` pins the
CATCH's touch-down attitude at that tilt (``CatchTerminal.receive_tilt``) and
lets the planner move and bank freely in between, settling level;
``--catch-mode held`` is the reload's held-axis branch
(``CatchTerminal.hold_tilt``, rest on ``segments.hold_axis_site``), which
refuses ``CATCH_AXIS`` for every recorded lob (2026-12-01: its capture move
takes at most 46 mm of lateral slide; a lob is 20-200 mm from the wait Site).
``--adaptive`` (IDEA-34, ``HumanCatchPolicy.adaptive_tilt``, I-LEVEL-5)
replays the lobs IN ORDER as one Attempt: each CATCH holds the policy's
current attitude (``fixed_tilt``) from the seed the previous RETURN REST left
(the seam identity), each Throw's arrival joins the running mean, and each
planned CATCH's RETURN REST ends at the attitude ``begin_return`` steps to
(refused, it is rolled back and re-planned once at the previous attitude, as
the node does: I-LEVEL-5 Rollback);
``--pretilt-deg`` / ``--pretilt-az-deg`` are then the prior.
Axis rest is the DEFAULT (2026-12-11; ``--no-axis-rest`` turns it off,
``--axis-rest`` is still accepted): it rests each tilted CATCH on the Cup
axis line through its touch-down (``compile_human_catch(axis_rest=True)``,
``executor.catch_rest_site_mm``) instead of at the Landing xy; each planned
CATCH reports its Platform centroid slide after touch-down
(:func:`centroid_slide`).  Cost of ACQUIRING the attitude (the 1.0 s pre-tilt REST) is not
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
import time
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
from jugglebot.motion import unified_cycle as uc                      # noqa: E402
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
    #: ``--catch-mode fixed``: the RETURN REST (code, margin, peaks)
    ret: Optional[tuple] = None
    #: The Banking ladder (IDEA-32): the planning rung's scale (None when no
    #: rung planned), every rung tried ``(scale, code)`` and each solve's
    #: wall time (s) on this box, in order.
    banking_scale: Optional[float] = None
    tried: tuple = ()
    solve_s: tuple = ()
    #: ``--adaptive``: the attitude the CATCH held (rx, ry) rad and the
    #: tilt change (deg, (rx, ry) vector) its RETURN REST commanded
    att: Optional[tuple] = None
    step_deg: Optional[float] = None
    #: ``--catch-mode fixed`` (BUG-207): :func:`centroid_slide` of the
    #: planned CATCH (excursion and end mm, peak speed mm/s, peak acc
    #: mm/s^2 after touch-down); and the Cup's rest xy (mm).
    slide: Optional[Tuple[float, float, float, float]] = None
    rest_xy: Optional[np.ndarray] = None
    #: the axis rest fell back to the Landing-xy rest (I-LEVEL-6 edge fallback)
    rest_fallback: bool = False

    @property
    def ok(self) -> bool:
        return self.code == 'OK'


CATCH_MODES = ('receive', 'held', 'fixed')


def _peaks(rep) -> Tuple[float, float, float]:
    return (float(rep.peak_leg_vel_mmps), float(rep.peak_leg_acc_mmps2),
            float(rep.peak_leg_jerk_mmps3))


def _terminal(seg):
    """The rest state at a rest-terminal Segment's last knot."""
    plan = seg.plan
    return uc.CycleState.at_rest(np.asarray(plan.pose[-1], dtype=float),
                                 float(plan.hand_rev[-1]))


def centroid_slide(seg, step_s: float = 0.002
                   ) -> Tuple[float, float, float, float]:
    """``(max, end, peak_speed, peak_acc)`` of the planned Platform
    centroid's lateral motion AFTER touch-down in a standalone CATCH ``seg``
    (BUG-207), sampled every ``step_s`` on the streamed (Hermite) plan,
    ``CyclePlan.state_at``, from the touch-down instant ``seg.event_t_s`` to
    the end: the largest and the final distance (mm) of the centroid xy from
    its value AT touch-down, the peak lateral speed (mm/s) and the peak
    lateral acceleration (mm/s^2) over that span."""
    plan = seg.plan
    t_td = float(seg.event_t_s)
    ts = np.append(np.arange(t_td, float(plan.total_duration), step_s),
                   float(plan.total_duration) - 1e-9)
    st_ = [plan.state_at(t) for t in ts]
    xy = np.array([p[:2] for p, _v, _a in st_])
    v = np.array([vv[:2] for _p, vv, _a in st_])
    acc = np.array([aa[:2] for _p, _v, aa in st_])
    d = np.linalg.norm(xy - xy[0], axis=1)
    return (float(d.max()), float(d[-1]),
            float(np.linalg.norm(v, axis=1).max()),
            float(np.linalg.norm(acc, axis=1).max()))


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
    """(rx, ry) rad of the static pre-tilt: ``human_catch.held_tilt_rad`` (the
    policy's Tilt; the Cup axis leans toward ``azimuth_deg``), clamped at
    ``MAX_TILT_DEG``."""
    return hc.held_tilt_rad(angle_deg, azimuth_deg)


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
                 with_return: bool = True,
                 catch_mode: str = 'receive', drag_k: float = 0.0,
                 banking_scale: float = 1.0, banking_ladder: bool = False,
                 adaptive: bool = False, adaptive_kw=None,
                 arrivals=None, axis_rest: bool = True):
        if catch_mode not in CATCH_MODES:
            raise ValueError('catch_mode is one of %r, got %r'
                             % (CATCH_MODES, catch_mode))
        self.catch_mode = catch_mode
        self.with_return = bool(with_return)
        self.geom = StewartGeometry()
        self.limits = nom.sitting_limits(*limits)
        self.cfg = sg.SegmentConfig(planner_mode='pose')
        self.wait_xy = np.asarray(wait_xy, dtype=float)
        # the Tilt is the policy's (FEAT-74 P3); the gate keeps clamping an
        # over-limit ``--pretilt-deg`` at MAX_TILT_DEG, as it always has
        self.policy = hc.HumanCatchPolicy(
            home_xy_mm=tuple(self.wait_xy), landing_drag_k=drag_k,
            banking_scale=banking_scale, banking_ladder=banking_ladder,
            tilt_deg=min(max(float(pretilt_deg), 0.0), float(tg.MAX_TILT_DEG)),
            tilt_az_deg=pretilt_az_deg, adaptive_tilt=adaptive,
            axis_rest=axis_rest, **dict(adaptive_kw or {}))
        self.adaptive = bool(adaptive)
        if self.adaptive:
            self.catch_mode = 'fixed'
        #: lob id -> the arrival velocity the Throw's end observes (the final
        #: Fit); a lob not in it observes its plan-instant Fit
        self.arrivals = dict(arrivals or {})
        self.tilt = self.policy.held_tilt_rad()
        self.held = self.policy.tilted
        self._seed = None
        #: ``--adaptive``: the seed the last RETURN REST left (None = the
        #: opening REST's, :meth:`seed`)
        self._seq_seed = None
        self._attempt_ended = False
        #: ``--adaptive``: RETURN RESTs refused at a retilt and re-planned at
        #: the rolled-back attitude (I-LEVEL-5 Rollback)
        self.rollbacks = 0

    def wait_rest_mm(self) -> np.ndarray:
        site = st.Site('W', np.array([self.wait_xy[0], self.wait_xy[1],
                                      st.CATCH_CUP_Z_MM]))
        return site.rest_site_mm()

    def _rest(self, seed, rest_mm, period_s, tilt):
        """Plan one empty REST (``segments.plan_segment``) from ``seed``:
        ``(code, margin, peaks, terminal_state)``."""
        term = sg.RestTerminal(rest_site_mm=np.asarray(rest_mm, dtype=float),
                               t_rest_s=float(period_s), tilt=tilt,
                               holds_ball=False)
        try:
            seg = sg.plan_segment(sc.REST, seed, term, self.cfg, self.limits,
                                  self.geom)
        except uc.CycleInfeasible as exc:
            return str(exc.code), float('nan'), None, None
        rep = seg.meta.report
        m = float(adm.margin(rep, self.limits))
        return ('OK' if m >= 0.0 else 'MARGIN', m, _peaks(rep),
                _terminal(seg))

    def seed(self):
        if self._seq_seed is not None:
            return self._seq_seed
        state = nom.rest_state(self.wait_rest_mm())
        if not self.held:
            return state
        if self._seed is None:
            code, _m, _pk, term = self._rest(state, self.wait_rest_mm(),
                                             sc.PRETILT_S, self.tilt)
            if term is None:
                raise RuntimeError('the pre-tilt REST is refused: %s' % code)
            self._seed = term
        return self._seed

    def bracket(self):
        """The pre-tilt REST (level -> tilt) and the closing level REST
        (tilt -> level) at the wait Site, each over ``PRETILT_S``:
        ``{'pretilt': (code, margin, peaks), 'level': (...)}``."""
        level = nom.rest_state(self.wait_rest_mm())
        up = self._rest(level, self.wait_rest_mm(), sc.PRETILT_S, self.tilt)
        down = self._rest(self.seed(), self.wait_rest_mm(), sc.PRETILT_S,
                          (0.0, 0.0))
        return {'pretilt': up[:3], 'level': down[:3]}

    def check(self, lob: Lob) -> LobResult:
        if self.adaptive:
            # the CATCH holds exactly the attitude the last REST ended at
            self.tilt = self.policy.held_tilt_rad()
            self.held = self.policy.tilted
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
        fixed = self.held and self.catch_mode == 'fixed'
        sched = sc.compile_human_catch(aim, lob.vel_mm_s, t_land, T_NOW,
                                       DISPATCH_LOOKAHEAD_S,
                                       fixed_tilt=self.tilt if fixed else None,
                                       axis_rest=self.policy.axis_rest)
        sk = sched.skills[0]
        lp = sk.landing_prior
        # the executor's own rest rule (I-LEVEL-6): the Site's rest, or the
        # axis line through the Landing under ``axis_rest``
        rest, fell_back = ex.catch_rest_choice(sk, lp.pos_mm)
        hold, receive = None, sk.receive_tilt
        if self.held and self.catch_mode == 'held':
            rest = sg.hold_axis_site(lp.pos_mm, self.tilt, float(rest[2]))
            hold, receive = self.tilt, None
        elif self.held and not fixed:
            receive = self.tilt
        base = ex.CatchTerminal(
            landing_mm=lp.pos_mm, landing_vel_mm_s=lp.vel_mm_s,
            t_land_s=float(lp.t_land_abs_s), rest_site_mm=rest,
            then_throw=None, hold_tilt=hold, receive_tilt=receive,
            fixed_tilt=sk.fixed_tilt)
        # Banking is already off under a held or fixed attitude: one rung.
        rungs = (self.policy.banking_rungs() if receive is not None
                 else (1.0,))
        walls = []
        terms = {}
        seed = self.seed()

        def plan(scale):
            terms[scale] = dataclasses.replace(base, banking_scale=scale)
            t0 = time.perf_counter()
            out = ex.check_segment(None, seed, sc.CATCH, terms[scale],
                                   sk.dispatch_s(), cfg=self.cfg,
                                   limits=self.limits, geom=self.geom,
                                   reserve_fresh_lead=True)
            walls.append(time.perf_counter() - t0)
            return out

        with _capture_reports() as box:
            walk = hc.walk_banking_ladder(
                plan, rungs,
                accepted=lambda r: bool(r.planned) and float(r.margin) >= 0.0,
                code=lambda r: (('OK' if float(r.margin) >= 0.0 else 'MARGIN')
                                if r.planned else str(r.code)))
        res = walk.result
        term = terms[walk.tried[-1][0]]
        rep = box[-1] if box else None
        peaks = None if rep is None else _peaks(rep)
        margin = float(res.margin)
        if res.planned:
            code = 'OK' if margin >= 0.0 else 'MARGIN'
        else:
            code = str(res.code)
        ret = None
        step = None
        slide = None
        att = self.tilt
        if self.adaptive:
            self.policy.observe_arrival(self.arrivals.get(lob.id,
                                                          lob.vel_mm_s))
        if (fixed or self.adaptive) and res.planned and self.with_return:
            # The return REST from this Catch's own rest terminal, at the
            # tilt, over return_s (`skill_node._hc_rest_schedule`'s shape).
            # The Catch is re-planned on its own clock (origin = the seed).
            t0 = float(sk.dispatch_s()) + float(sk.lead_s)
            seg = sg.plan_segment(sc.CATCH, self.seed(), dataclasses.replace(
                term, t_land_s=float(term.t_land_s) - t0), self.cfg,
                self.limits, self.geom)
            slide = centroid_slide(seg)
            ret_tilt = self.tilt
            period = float(self.policy.return_s)
            if self.adaptive:
                self.policy.begin_return()
                ret_tilt = self.policy.held_tilt_rad()
                step = float(np.degrees(np.linalg.norm(
                    np.subtract(ret_tilt, self.tilt))))
                if np.hypot(*ret_tilt) > 0.0:
                    # `skill_node._hc_rest_schedule`: a tilted REST is at
                    # least PRETILT_S
                    period = max(period, sc.PRETILT_S)
            full = self._rest(_terminal(seg), self.wait_rest_mm(), period,
                              ret_tilt)
            if (self.adaptive and not (full[3] is not None
                                       and full[0] == 'OK')
                    and self.policy.rollback_retilt(full[0], 'install')):
                # I-LEVEL-5 Rollback (owner, 2026-12-10): a refused retilted
                # RETURN REST moved nothing; the node restores the previous
                # attitude and re-issues the REST ONCE at it (same xy).
                self.rollbacks += 1
                ret_tilt = self.policy.held_tilt_rad()
                step = 0.0
                period = float(self.policy.return_s)
                if np.hypot(*ret_tilt) > 0.0:
                    period = max(period, sc.PRETILT_S)
                full = self._rest(_terminal(seg), self.wait_rest_mm(),
                                  period, ret_tilt)
            ret = full[:3]
            if self.adaptive:
                if full[3] is not None and full[0] == 'OK':
                    self._seq_seed = full[3]
                else:
                    # a refused RETURN REST that did not retilt, or whose
                    # rollback retry was refused too, moved nothing and the
                    # node ENDS the Attempt (`_hc_on_retire`'s `elif code:`
                    # -> HC-LEVEL-ON-END from the old terminal); `run` stops
                    # the sequence here.
                    # The reseed below only keeps `check` callable on its own.
                    self._attempt_ended = True
                    self._seq_seed = self._rest(
                        nom.rest_state(self.wait_rest_mm()),
                        self.wait_rest_mm(), sc.PRETILT_S, ret_tilt)[3]
        err = (None if lob.truth_xy is None
               else float(np.linalg.norm(aim[:2] - lob.truth_xy)))
        return LobResult(lob.id, code, margin, peaks, aim[:2], bool(edge),
                         err, residual_deg(self.tilt, lob.vel_mm_s), ret,
                         banking_scale=walk.scale, tried=walk.tried,
                         solve_s=tuple(walls), att=att, step_deg=step,
                         slide=slide, rest_xy=np.asarray(rest[:2]),
                         rest_fallback=bool(fell_back))

    def run(self, lobs) -> List[LobResult]:
        out: List[LobResult] = []
        self._attempt_ended = False
        for lob in lobs:
            out.append(self.check(lob))
            if self._attempt_ended:
                break  # a refused RETURN REST with no rollback left ends
                # the Attempt (node rule E; I-LEVEL-5 Rollback)
        return out


def summarise(results: List[LobResult]) -> dict:
    ok = [r for r in results if r.ok]
    pk = np.array([r.peaks for r in ok]) if ok else np.zeros((0, 3))
    errs = [r.aim_err_mm for r in results if r.aim_err_mm is not None]
    codes = {}
    for r in results:
        codes[r.code] = codes.get(r.code, 0) + 1
    rungs = {}
    for r in results:
        if len(r.tried) > 1 or r.banking_scale not in (None, 1.0):
            k = 'NONE' if r.banking_scale is None else '%g' % r.banking_scale
            rungs[k] = rungs.get(k, 0) + 1
    # Wall times over the lobs that reach the planner (a SETTLE_SITE
    # refusal returns before the solve).
    solved = [r for r in results
              if r.solve_s and r.tried[0][1] != 'SETTLE_SITE']
    one = [1e3 * r.solve_s[0] for r in solved]
    walks = [1e3 * sum(r.solve_s) for r in solved]
    return dict(
        n=len(results), codes=codes, rungs=rungs,
        solve_ms=(dict(median=float(np.median(one)), max=float(max(one)))
                  if one else None),
        walk_ms=(dict(median=float(np.median(walks)), max=float(max(walks)))
                 if walks else None),
        peak_max=tuple(float(v) for v in pk.max(axis=0)) if len(pk) else None,
        peak_median=(tuple(float(v) for v in np.median(pk, axis=0))
                     if len(pk) else None),
        aim_in35=(float(np.mean(np.array(errs) < 35.0)) if errs else None),
        aim_err_median=float(np.median(errs)) if errs else None,
        residual_median=float(np.median([r.residual_deg for r in results])),
        slide=_slide_summary([r.slide for r in results
                              if r.slide and not r.rest_fallback]),
        rest_fallbacks=sum(1 for r in results if r.rest_fallback))


def _slide_summary(slides) -> Optional[dict]:
    """Median / max of :func:`centroid_slide` over the planned lobs."""
    if not slides:
        return None
    a = np.array(slides)
    return dict(n=len(a), max_median=float(np.median(a[:, 0])),
                max_max=float(a[:, 0].max()),
                end_median=float(np.median(a[:, 1])),
                end_max=float(a[:, 1].max()),
                speed_median=float(np.median(a[:, 2])),
                speed_max=float(a[:, 2].max()),
                acc_median=float(np.median(a[:, 3])),
                acc_max=float(a[:, 3].max()))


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
    ap.add_argument('--catch-mode', choices=CATCH_MODES, default='receive')
    ap.add_argument('--banking-scale', type=float, default=1.0,
                    help='HumanCatchPolicy banking_scale (1 = today)')
    ap.add_argument('--banking-ladder', action='store_true',
                    help='HumanCatchPolicy banking_ladder (re-plan a refused '
                         'Catch at 1.0, 0.5, 0.0 of the Banking)')
    ap.add_argument('--adaptive', action='store_true',
                    help='HumanCatchPolicy adaptive_tilt (IDEA-34): replay '
                         'the lobs in order as one Attempt; --pretilt-deg / '
                         '--pretilt-az-deg are the prior')
    ap.add_argument('--axis-rest', dest='axis_rest', action='store_true',
                    default=True,
                    help='HumanCatchPolicy axis_rest (BUG-207, I-LEVEL-6): '
                         'a tilted CATCH rests on the Cup axis line through '
                         'its touch-down (--catch-mode fixed / --adaptive). '
                         'The DEFAULT since 2026-12-11; kept as an accepted '
                         'no-op flag')
    ap.add_argument('--no-axis-rest', dest='axis_rest', action='store_false',
                    help='rest each tilted CATCH at its Landing xy (the '
                         'pre-2026-12-11 rest), for a comparison')
    a = ap.parse_args(argv)
    lim = tuple(float(v) for v in a.limits.split(','))
    gate = HumanCatchGate(limits=lim, pretilt_deg=a.pretilt_deg,
                          pretilt_az_deg=a.pretilt_az_deg,
                          catch_mode=a.catch_mode, drag_k=a.drag_k,
                          banking_scale=a.banking_scale,
                          banking_ladder=a.banking_ladder,
                          adaptive=a.adaptive, axis_rest=a.axis_rest)
    res = gate.run(load_lobs(a.lobs))
    print('id    code           margin  vel   acc     jerk    aim (x, y)  '
          'edge  aim_err  residual_deg  rung  tried (ms)')
    for r in res:
        pk = ('%5.0f %6.0f %7.0f' % r.peaks) if r.peaks else '-' * 20
        print('%-5d %-14s %6.2f  %s  (%4.0f, %4.0f) %-5s %6s  %5.1f  %4s  %s'
              % (r.id, r.code, r.margin, pk, r.aim_xy[0], r.aim_xy[1],
                 r.edge, '-' if r.aim_err_mm is None else '%.0f' % r.aim_err_mm,
                 r.residual_deg,
                 '-' if r.banking_scale is None else '%g' % r.banking_scale,
                 ' '.join('%g:%s(%.0f)' % (sc_, c, 1e3 * w) for (sc_, c), w
                          in zip(r.tried, r.solve_s))))
    if gate.catch_mode == 'fixed' and (gate.held or gate.adaptive):
        rets = [r.ret for r in res if r.ret is not None]
        pks = [r[2] for r in rets if r[2]]
        print('return REST: %s; worst margin %.3f; max peaks %s' % (
            _codes([r[0] for r in rets]),
            min([r[1] for r in rets] or [float('nan')]),
            tuple(round(v) for v in np.max(pks, axis=0)) if pks else None))
        print('bracket: %s' % (gate.bracket(),))
    print(json.dumps(summarise(res)))
    return 0


def _codes(codes) -> dict:
    out = {}
    for c in codes:
        out[c] = out.get(c, 0) + 1
    return out


if __name__ == '__main__':
    sys.exit(main())
