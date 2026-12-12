"""The ``human_exchange`` Throw back (PWAY-11 P4, U1): where the robot throws
a caught Ball back to the person, and the bounds that Throw must respect.

PURE: no ROS, no clock, no executor.  Four pieces, each one function or one
small class, shared by the policy (``human_catch.HumanCatchPolicy`` in its
throw-back mode), the nomination (``nominate``) and the sim gate:

* :func:`lob_origin_xy` -- a planned lob's origin: its Fit run BACKWARDS on
  the ascending branch to the release height ``point_z_mm`` (owner decision 2,
  2026-12-11: the Throw aims at where the owner's lob came from).
* :class:`PartnerPointEstimator` -- the Partner point: the running mean of the
  last ``mean_n`` origins of this goal, the parameter default until the first
  lob.  The policy freezes one value per Throw at its install.
* :func:`partner_point_refusal` -- THE bounds check, one function returning a
  named refusal (or None): distance from the wait Site, the keep-out outside
  the Cup box, the z range, the Apex cap.  It is applied to the point actually
  used, at every Throw, and at the nomination.
* :func:`flight_to_point_s` / :func:`exchange_terminal` -- the MAGAZINE
  terminal of a stand-still Throw from the release Site to the point at a
  given Apex above the Catch plane: the flight time is the DESCENDING root to
  the point's z.

"Partner point" is this module's word for the plan's "hand point" (the
glossary's Hand is the robot's stroke axis); the glossary term is proposed,
not yet added.

Every number here is an OWNER DECISION (design ``p4/design.md`` section 4 and
its OWNER DECISIONS 2-4); none is a planner or machine limit.  The planner's
own gate (``magazine_throw.plan_magazine``: Tilt, Hand cap, window,
``validate_cycle``, C-HAND-3) is applied after these and is never relaxed.

Python 3.8; no ROS imports (the ``motion/`` rule).
"""
from __future__ import annotations

import collections
import dataclasses
import math
from typing import Optional, Sequence, Tuple

import numpy as np

from jugglebot.motion.skills import magazine_throw as mt
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import sites as st

G_MM_S2 = mt.G_MM_S2

# -- named refusals of the bounds check ----------------------------------------

#: the point's xy is closer to the wait Site than ``point_min_mm``
POINT_TOO_NEAR = 'EXCHANGE_POINT_TOO_NEAR'
#: the point's xy is farther from the wait Site than ``point_max_mm``
POINT_TOO_FAR = 'EXCHANGE_POINT_TOO_FAR'
#: the point's xy is less than ``keepout_mm`` outside the Cup box
POINT_KEEPOUT = 'EXCHANGE_POINT_KEEPOUT'
#: the point's z is outside ``[point_z_min_mm, point_z_max_mm]``
POINT_Z = 'EXCHANGE_POINT_Z'
#: the Apex is above ``apex_max_m``
APEX_CAP = 'EXCHANGE_APEX_CAP'
#: the Apex does not rise above the release or the point (no flight exists)
APEX_LOW = 'EXCHANGE_APEX_LOW'
#: a non-finite point or Apex
POINT_INPUT = 'EXCHANGE_POINT_INPUT'

REFUSALS = (POINT_TOO_NEAR, POINT_TOO_FAR, POINT_KEEPOUT, POINT_Z, APEX_CAP,
            APEX_LOW, POINT_INPUT)


@dataclasses.dataclass(frozen=True)
class ExchangeBounds:
    """The bounds every Partner point and Apex must meet (owner decisions
    2026-12-11, design section 4, all CONFIRMED): 300 to 700 mm from the wait
    Site, at least 150 mm outside the +-150 mm Cup box, z 800 to 1300 mm,
    Apex at most 1.2 m above the Catch plane."""

    point_min_mm: float = 300.0
    point_max_mm: float = 700.0
    keepout_mm: float = 150.0
    workspace_half_mm: float = 150.0
    point_z_min_mm: float = 800.0
    point_z_max_mm: float = 1300.0
    apex_max_m: float = 1.2


@dataclasses.dataclass(frozen=True)
class LobFit:
    """The estimator's input: one planned lob's Fit, as the Tracker event
    carries it (``HumanThrowEvent.msg``: ``landing_position``,
    ``landing_velocity``, already in the schedule frame by the node, i.e.
    ``human_catch.HumanThrowEvt.landing_mm`` / ``landing_vel_mm_s``).  A
    drag-free parabola is fully fixed by one point and its velocity, so this
    is enough to run the Fit backwards; no message field is missing."""

    landing_mm: Tuple[float, float, float]
    landing_vel_mm_s: Tuple[float, float, float]

    @classmethod
    def of(cls, evt) -> 'LobFit':
        """From anything with ``landing_mm`` / ``landing_vel_mm_s``
        (``HumanThrowEvt``)."""
        return cls(tuple(float(v) for v in evt.landing_mm),
                   tuple(float(v) for v in evt.landing_vel_mm_s))


def lob_origin_xy(fit: LobFit, release_z_mm: float,
                  g_xy_mmps2: Sequence[float] = (0.0, 0.0)
                  ) -> Optional[np.ndarray]:
    """The lob's xy where its Fit crossed ``release_z_mm`` on the ASCENDING
    branch, or None when it never did (its Apex is below that height) or the
    Fit is not finite.

    The Fit is the drag-free ballistic the Tracker fitted
    (``tracking/flight_fit.py``: gravity ``GRAVITY_MMPS2`` along -z, plus an
    optional horizontal part ``g_xy_mmps2`` in the caller's frame, FEAT-27;
    default (0, 0)).  With ``s = t - t_landing`` (negative before the
    landing), ``z(s) = z_L + vz_L s - g s^2 / 2``; the ascending crossing is
    the EARLIER root ``s = (vz_L - sqrt(vz_L^2 + 2 g (z_L - z_r))) / g``,
    where ``vz = vz_L - g s = +sqrt(...) > 0``."""
    p = np.asarray(fit.landing_mm, dtype=float).reshape(3)
    v = np.asarray(fit.landing_vel_mm_s, dtype=float).reshape(3)
    if not (np.all(np.isfinite(p)) and np.all(np.isfinite(v))
            and math.isfinite(float(release_z_mm))):
        return None
    disc = v[2] * v[2] + 2.0 * G_MM_S2 * (p[2] - float(release_z_mm))
    if not disc > 0.0:
        return None
    s = (v[2] - math.sqrt(disc)) / G_MM_S2
    gxy = np.asarray(g_xy_mmps2, dtype=float).reshape(2)
    return p[:2] + v[:2] * s + 0.5 * gxy * s * s


class PartnerPointEstimator:
    """The Partner point of one goal: the mean of the last ``mean_n`` lob
    origins, ``default_xy_mm`` until the first one; z is ``point_z_mm`` (the
    release height the origins are taken at).  One instance per goal: no
    memory across goals."""

    def __init__(self, default_xy_mm=(340.0, 225.0), point_z_mm: float = 1100.0,
                 mean_n: int = 4):
        self.default_xy_mm = np.asarray(default_xy_mm, dtype=float).reshape(2)
        self.point_z_mm = float(point_z_mm)
        self.mean_n = int(mean_n)
        if self.mean_n < 1:
            raise ValueError('mean_n must be >= 1, got %r' % (mean_n,))
        if not (np.all(np.isfinite(self.default_xy_mm))
                and math.isfinite(self.point_z_mm)):
            raise ValueError('the default Partner point must be finite')
        self._origins: 'collections.deque' = collections.deque(
            maxlen=self.mean_n)

    def add(self, origin_xy) -> None:
        """One lob's origin (:func:`lob_origin_xy`); a None is not counted."""
        if origin_xy is None:
            return
        xy = np.asarray(origin_xy, dtype=float).reshape(2)
        if np.all(np.isfinite(xy)):
            self._origins.append(xy.copy())

    @property
    def n(self) -> int:
        """Origins in the mean (0: the default stands)."""
        return len(self._origins)

    def point_mm(self) -> np.ndarray:
        """The Partner point now (a copy: freezing it is the caller's)."""
        if not self._origins:
            xy = self.default_xy_mm
        else:
            xy = np.mean(np.asarray(list(self._origins)), axis=0)
        return np.array([xy[0], xy[1], self.point_z_mm], dtype=float)


def _dist_outside_box(xy, half: float) -> float:
    """Euclidean distance from ``xy`` to the square ``[-half, half]^2``
    (0 inside): the metric ``HumanCatchPolicy.edge_aim`` uses."""
    d = np.maximum(np.abs(np.asarray(xy, dtype=float)[:2]) - float(half), 0.0)
    return float(np.hypot(d[0], d[1]))


def partner_point_refusal(point_mm, wait_xy_mm, apex_m: float,
                          bounds: ExchangeBounds = ExchangeBounds(),
                          catch_plane_z_mm: float = st.CATCH_CUP_Z_MM,
                          release_z_mm: float = st.RELEASE_CUP_Z_MM
                          ) -> Optional[Tuple[str, str]]:
    """THE bounds check of a Throw toward the person: ``None`` when
    ``point_mm`` (xyz, schedule frame) at Apex ``apex_m`` above the Catch
    plane is inside every bound, else ``(code, text)`` naming the point and
    the bound.  Checked in this order: input, Apex cap, Apex low, z range,
    distance from the wait Site (near, far), keep-out."""
    p = np.asarray(point_mm, dtype=float).reshape(3)
    w = np.asarray(wait_xy_mm, dtype=float).reshape(-1)[:2]
    a = float(apex_m)
    where = 'Partner point (%.0f, %.0f, %.0f) mm' % (p[0], p[1], p[2]) \
        if np.all(np.isfinite(p)) else 'Partner point %r' % (tuple(p),)
    if not (np.all(np.isfinite(p)) and math.isfinite(a)):
        return (POINT_INPUT, '%s, Apex %r: not finite' % (where, a))
    if a > bounds.apex_max_m:
        return (APEX_CAP, '%s: Apex %.2f m above the Catch plane > the cap '
                '%.2f m' % (where, a, bounds.apex_max_m))
    apex_abs = float(catch_plane_z_mm) + 1000.0 * a
    if not (apex_abs > p[2] and apex_abs > float(release_z_mm)):
        return (APEX_LOW, '%s: Apex %.0f mm absolute is not above the point '
                'and the release (%.0f mm)' % (where, apex_abs,
                                               float(release_z_mm)))
    if not bounds.point_z_min_mm <= p[2] <= bounds.point_z_max_mm:
        return (POINT_Z, '%s: z outside [%.0f, %.0f] mm'
                % (where, bounds.point_z_min_mm, bounds.point_z_max_mm))
    dist = float(np.hypot(*(p[:2] - w)))
    if dist < bounds.point_min_mm:
        return (POINT_TOO_NEAR, '%s: %.0f mm from the wait Site < %.0f mm'
                % (where, dist, bounds.point_min_mm))
    if dist > bounds.point_max_mm:
        return (POINT_TOO_FAR, '%s: %.0f mm from the wait Site > %.0f mm'
                % (where, dist, bounds.point_max_mm))
    out = _dist_outside_box(p[:2], bounds.workspace_half_mm)
    if out < bounds.keepout_mm:
        return (POINT_KEEPOUT, '%s: %.0f mm outside the +-%.0f mm Cup box < '
                'the %.0f mm keep-out' % (where, out, bounds.workspace_half_mm,
                                          bounds.keepout_mm))
    return None


def flight_to_point_s(release_z_mm: float, point_z_mm: float, apex_m: float,
                      catch_plane_z_mm: float = st.CATCH_CUP_Z_MM) -> float:
    """Release-to-point flight (s) of a Throw whose Apex is ``apex_m`` above
    the Catch plane: rise to the Apex, then fall to the point's z (the
    DESCENDING root).  Raises ``ValueError`` when the Apex is not above both
    heights."""
    h = float(catch_plane_z_mm) + 1000.0 * float(apex_m)
    up = h - float(release_z_mm)
    down = h - float(point_z_mm)
    if not (up > 0.0 and down > 0.0):
        raise ValueError('Apex %.0f mm is not above the release (%.0f) and '
                         'the point (%.0f)' % (h, release_z_mm, point_z_mm))
    return math.sqrt(2.0 * up / G_MM_S2) + math.sqrt(2.0 * down / G_MM_S2)


def exchange_terminal(release_site_mm, point_mm, apex_m: float,
                      t_release_s: float, rest_site_mm=None,
                      catch_plane_z_mm: float = st.CATCH_CUP_Z_MM
                      ) -> mt.MagazineTerminal:
    """The stand-still Throw from ``release_site_mm`` (xyz, the release
    height in z) to ``point_mm`` at Apex ``apex_m`` above the Catch plane, as
    the MAGAZINE terminal ``executor.install_segment`` plans.  ``rest_site_mm``
    defaults to the release xy at the REST z (the Segment rests where it
    threw).  ``t_release_s`` is passed through (ABSOLUTE for an install)."""
    rel = np.asarray(release_site_mm, dtype=float).reshape(3)
    pt = np.asarray(point_mm, dtype=float).reshape(3)
    rest = (np.array([rel[0], rel[1], st.REST_CUP_Z_MM])
            if rest_site_mm is None
            else np.asarray(rest_site_mm, dtype=float).reshape(3))
    return mt.MagazineTerminal(
        target_mm=pt,
        flight_s=flight_to_point_s(rel[2], pt[2], apex_m, catch_plane_z_mm),
        t_release_s=float(t_release_s), release_site_mm=rel,
        rest_site_mm=rest)


def arrival_speed_mm_s(release_site_mm, point_mm, flight_s: float) -> float:
    """|v| of the Ball at the point (drag-free)."""
    v = mt.takeoff_velocity(release_site_mm, point_mm, flight_s)
    return float(np.linalg.norm(v - np.array([0.0, 0.0, G_MM_S2
                                              * float(flight_s)])))


# -- the shortest Catch-to-release time ----------------------------------------

#: the node's tick (``skill_node._TICK_HZ`` 40 Hz): a policy transition is
#: seen at most one tick after its cause
TICK_S = 1.0 / 40.0


def shortest_catch_to_release_s(t_release_min_s: float, dwell_s: float,
                                install_lead_s: float = sc.LEAD_S,
                                verdict_close_s: Optional[float] = None
                                ) -> float:
    """The shortest touch-down-to-release time of this design, at the
    worst tick phase: the CATCH verdict closes ``verdict_close_s`` after the
    touch-down (``executor.MISSED_CATCH_CLOSE_AFTER_LANDING_S``), the node
    sees the retire within one tick, the debounced SEATED must then hold
    ``dwell_s`` (seen within one more tick), the MAGAZINE install reserves
    ``install_lead_s`` (``schedule.install_lead_s(MAGAZINE)``) before its
    origin, and the shape releases ``t_release_min_s`` after that origin
    (PRE + gap + stroke, ``magazine_throw.design_magazine``)."""
    if verdict_close_s is None:
        from jugglebot.motion.skills import executor as ex
        verdict_close_s = ex.MISSED_CATCH_CLOSE_AFTER_LANDING_S
    return (float(verdict_close_s) + TICK_S + float(dwell_s) + TICK_S
            + float(install_lead_s) + float(t_release_min_s))


# -- the throw-back configuration ------------------------------------------------

#: The stand-still MAGAZINE shape releases this long after its origin at every
#: point inside :class:`ExchangeBounds` (PRE 0.80 s + gap 0.05 s + the stroke
#: to the release, ``MagazineConfig`` defaults, live default limits; probed
#: 2026-12-11 over 300-700 mm x 6 bearings x z 800/1100/1300 x Apex
#: 0.6/1.0/1.2: 0.9133 s everywhere it plans, the stroke's knot count does
#: not change across the band).
T_RELEASE_MIN_S = 0.9133
#: The 25 ms knot grid ``trajectory_node._snap_t0_to_grid`` rounds a fresh
#: origin UP onto (``hw.JB_TRAJ_KNOT_DT_S``): up to one knot of the lead is lost
#: before the planner sees it.
INSTALL_GRID_SNAP_S = 0.025
#: The tick-to-receipt latency budget of a MAGAZINE install.  The terminal's
#: release is the absolute instant ``now + release_lead_s`` with ``now`` the
#: skill tick's start; ``trajectory_node._svc_install_segment`` plans from
#: its OWN receipt time (``time.perf_counter()`` at the callback), snapped up
#: to the grid, plus ``LEAD_S``.  Between the two: the tick's observation
#: snapshot, lock and launch ladder, the ROS service round trip, and any
#: stall of either node's executor.  Based on the launch log of 2026-12-11
#: (``temp/logs/launch_2026-12-11_1.log``, the last human_catch Sitting): a
#: trajectory_node GC pause of 46 ms (GC_PROBE max_ms 46.1) and emitter wake
#: gaps of 47 to 50 ms, i.e. one stall of about 50 ms on this box, plus
#: 25 ms for the tick's own work and the round trip (no install receipt
#: latency is logged, so this term is an allowance, not a measurement).  The
#: ``magazine`` Pattern's flown default (``magazine_release_lead_s`` 1.3 s)
#: carries about 160 ms over the same minimum.
INSTALL_LATENCY_BUDGET_S = 0.075
#: ``install_lead_s(MAGAZINE)`` (``schedule.LEAD_S``) + :data:`T_RELEASE_MIN_S`
#: (the planner's minimum, 1.1383 s) + :data:`INSTALL_GRID_SNAP_S` +
#: :data:`INSTALL_LATENCY_BUDGET_S`, rounded UP to the 25 ms knot grid:
#: 0.225 + 0.9133 + 0.025 + 0.075 = 1.2383 -> 1.25 s.  ``design_magazine``
#: refuses MAGAZINE_WINDOW below ``T_RELEASE_MIN_S - h/2`` after the origin,
#: so an install whose receipt latency plus snap stays under
#: 1.25 - 0.225 - 0.9008 = 124 ms plans (pinned by
#: ``test_the_release_lead_survives_a_late_receipt``).  Was 1.15 s (the
#: minimum rounded up, 24 ms of slack: a live install would mostly have been
#: refused, audit 2026-12-12).
SHORTEST_RELEASE_LEAD_S = 1.25


@dataclasses.dataclass(frozen=True)
class ExchangeConfig:
    """The throw-back mode's owner decisions (design section 3.1 and the
    OWNER DECISIONS of 2026-12-11; the node's ``human_exchange_*``
    parameters, unit U3).

    :param point_xy_mm: the Partner point's default xy (schedule frame) until
        the goal's first lob: 450 mm from the wait Site (-50, 0) at bearing
        30 deg.  PROPOSED.
    :param point_z_mm: the release height the lob origins are taken at, and
        the Partner point's z.  1100 mm PROPOSED (to be set from measured
        origins).
    :param mean_n: origins in the running mean (4).
    :param apex_m: the Throw's Apex above the Catch plane (1.0 m, DECIDED).
    :param dwell_s: debounced SEATED, continuously, in HOLDING after a CAUGHT
        verdict, before the Throw is installed.  0.1 s: four node ticks of
        continuity, so no single sample can start a Throw; the shortest
        design value (decision 4), see :func:`shortest_catch_to_release_s`.
    :param release_lead_s: install to release (:data:`SHORTEST_RELEASE_LEAD_S`).
    :param own_throw_tail_s: OWN_THROW window past release + flight (0.3 s).
    """

    point_xy_mm: Tuple[float, float] = (340.0, 225.0)
    point_z_mm: float = 1100.0
    mean_n: int = 4
    apex_m: float = 1.0
    dwell_s: float = 0.1
    release_lead_s: float = SHORTEST_RELEASE_LEAD_S
    own_throw_tail_s: float = 0.3
    bounds: ExchangeBounds = ExchangeBounds()

    def __post_init__(self):
        for name in ('point_z_mm', 'apex_m', 'dwell_s', 'release_lead_s',
                     'own_throw_tail_s'):
            v = float(getattr(self, name))
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError('%s must be finite and >= 0, got %r'
                                 % (name, v))
        if int(self.mean_n) < 1:
            raise ValueError('mean_n must be >= 1, got %r' % (self.mean_n,))


@dataclasses.dataclass(frozen=True)
class ExchangeThrow:
    """One Throw back, frozen at :meth:`HumanCatchPolicy.begin_throw`:
    ``ok`` False carries the bounds refusal (``code``/``log``) and nothing
    else is to be installed.  :meth:`terminal` is what the node installs."""

    ok: bool
    code: str
    point_mm: Tuple[float, float, float]
    apex_m: float
    release_site_mm: Tuple[float, float, float]
    rest_site_mm: Tuple[float, float, float]
    release_lead_s: float
    n_origins: int
    log: str
    flight_s: float = float('nan')

    def terminal(self, t_now_s: float) -> mt.MagazineTerminal:
        """The MAGAZINE terminal with the release ``release_lead_s`` after
        ``t_now_s`` (absolute, as ``install_segment`` takes it)."""
        if not self.ok:
            raise ValueError('a refused Throw (%s) has no terminal' % self.code)
        return exchange_terminal(self.release_site_mm, self.point_mm,
                                 self.apex_m,
                                 float(t_now_s) + self.release_lead_s,
                                 self.rest_site_mm)


def bearing_deg(from_xy, to_xy) -> float:
    """Bearing of ``to_xy`` from ``from_xy`` (deg, from +x toward +y)."""
    d = np.asarray(to_xy, dtype=float)[:2] - np.asarray(from_xy, dtype=float)[:2]
    return math.degrees(math.atan2(float(d[1]), float(d[0]))) % 360.0
