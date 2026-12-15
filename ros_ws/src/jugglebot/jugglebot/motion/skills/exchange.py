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

"Partner point" is the glossary term (GLOSSARY.md): the point where the
Partner's hand releases and receives the ball.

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

    def __init__(self, default_xy_mm=(550.0, 300.0), point_z_mm: float = 1100.0,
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


# -- I-HX-OWN-1: a flight's origin decides whose Throw it is ----------------------

#: :func:`flight_origin` classes.  CUP: the flight began at the robot's Cup
#: (the robot's own Throw, or a Ball the Cup carried); FLOOR: it began below
#: the floor height (a bounce); PERSON: neither, a human Throw; UNKNOWN: the
#: Fit gives no origin (not finite, or not descending at the Landing).
ORIGIN_CUP = 'CUP'
ORIGIN_FLOOR = 'FLOOR'
ORIGIN_PERSON = 'PERSON'
ORIGIN_UNKNOWN = 'UNKNOWN'


#: A ``flight_start`` more than this before the Landing (or after it) is not
#: a real first sample (an unset stamp reads 0): the floor test is skipped.
FLIGHT_START_MAX_AGE_S = 5.0


@dataclasses.dataclass(frozen=True)
class FlightOrigin:
    """Where one Tracker flight began (:func:`flight_origin`)."""

    kind: str
    #: the Fit's ascending crossing of the Landing's height (xyz), or None
    origin_mm: Optional[Tuple[float, float, float]]
    #: distance of ``origin_mm`` outside the Cup box (0 inside, NaN unknown)
    box_excess_mm: float
    #: the Fit's height at the flight's first admitted sample (NaN unknown)
    start_z_mm: float

    @property
    def robot(self) -> bool:
        """True when the origin says the flight is not a human Throw."""
        return self.kind in (ORIGIN_CUP, ORIGIN_FLOOR)


def flight_origin(landing_mm, landing_vel_mm_s, landing_time_s: float,
                  flight_start_s: float, margin_mm: float, floor_z_mm: float,
                  workspace_half_mm: float = ExchangeBounds.workspace_half_mm
                  ) -> FlightOrigin:
    """I-HX-OWN-1's classifier: WHERE a Tracker flight began, from the Fit the
    event carries (schedule frame; pure, so the bag probe
    ``tools/probes/own_throw_origin_replay.py`` replays exactly this).

    The origin is the Fit's ASCENDING crossing of its own Landing height (the
    Catch plane, :func:`lob_origin_xy`): every Fit crosses that plane twice,
    going up where the Ball was launched and coming down at the Landing.  The
    robot's Cup can only stand inside the ``+-workspace_half_mm`` box (the
    planner refuses every Site outside it, ``SETTLE_SITE``) and releases at
    about 950 mm, above the plane, so the back-extrapolated crossing of a
    Ball the Cup launched lies at the Cup, inside the box.  A person throws
    from the Partner point, at least ``ExchangeBounds.keepout_mm`` outside it.

    CUP when the origin is at most ``margin_mm`` outside the box; else FLOOR
    when the Fit's height at ``flight_start_s`` is below ``floor_z_mm`` (a
    bounce: it rose from the floor); else PERSON.  UNKNOWN when the Fit is
    not finite or not descending at the Landing (no origin to judge)."""
    p = np.asarray(landing_mm, dtype=float).reshape(3)
    v = np.asarray(landing_vel_mm_s, dtype=float).reshape(3)
    start_z = float('nan')
    ts, tl = float(flight_start_s), float(landing_time_s)
    if (math.isfinite(ts) and math.isfinite(tl) and np.all(np.isfinite(p))
            and np.all(np.isfinite(v))
            and 0.0 <= tl - ts <= FLIGHT_START_MAX_AGE_S):
        s = ts - tl
        start_z = float(p[2] + v[2] * s - 0.5 * G_MM_S2 * s * s)
    if not v[2] < 0.0:
        return FlightOrigin(ORIGIN_UNKNOWN, None, float('nan'), start_z)
    o = lob_origin_xy(LobFit(tuple(p), tuple(v)), float(p[2]))
    if o is None:
        return FlightOrigin(ORIGIN_UNKNOWN, None, float('nan'), start_z)
    origin = (float(o[0]), float(o[1]), float(p[2]))
    out = _dist_outside_box(o, workspace_half_mm)
    if out <= float(margin_mm):
        kind = ORIGIN_CUP
    elif math.isfinite(start_z) and start_z < float(floor_z_mm):
        kind = ORIGIN_FLOOR
    else:
        kind = ORIGIN_PERSON
    return FlightOrigin(kind, origin, out, start_z)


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


#: The clamp aims this far inside ``point_max_mm`` (mm) so the clamped point
#: passes :func:`partner_point_refusal`'s ``dist > point_max_mm`` test despite
#: float rounding in the hypot.
CLAMP_INSIDE_MM = 1e-6


def clamp_partner_point(point_mm, wait_xy_mm,
                        bounds: ExchangeBounds = ExchangeBounds()
                        ) -> Tuple[Tuple[float, float, float], Optional[float]]:
    """FEAT-83: a Partner point farther than ``bounds.point_max_mm`` from the
    wait Site is replaced by the point on the line from the wait Site toward it
    at ``point_max_mm`` (same z): the Throw goes as far as the planner admits
    along the person's bearing instead of holding the Ball.  Returns
    ``(point, requested_dist_mm)``: ``requested_dist_mm`` is the original
    distance when the point was clamped, else ``None`` and the point is
    returned unchanged (inside the limit, non-finite and too-near points are
    never touched; the bounds check still refuses those).  The result is a
    point at the limit distance, one the bounds check and the planner already
    admit for a person standing exactly there (no new envelope)."""
    p = np.asarray(point_mm, dtype=float).reshape(3)
    w = np.asarray(wait_xy_mm, dtype=float).reshape(-1)[:2]
    out = (float(p[0]), float(p[1]), float(p[2]))
    if not np.all(np.isfinite(p)):
        return out, None
    d = p[:2] - w
    dist = float(np.hypot(d[0], d[1]))
    if not dist > bounds.point_max_mm:
        return out, None
    r = (float(bounds.point_max_mm) - CLAMP_INSIDE_MM) / dist
    return (float(w[0] + d[0] * r), float(w[1] + d[1] * r), float(p[2])), dist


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
        the goal's first lob, and the stand every nomination plans at: the
        measured stand of the 2026-12-12/13 Sittings, (550, 300) mm, about
        670 mm from the wait Site (-50, 0) at bearing 27 deg (was (340, 225),
        450 mm, PROPOSED before any stand was measured; a joined nomination
        there judged a geometry the robot never flew).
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
    :param own_throw_tail_s: OWN_THROW window past release + the own Ball's
        flight to the floor (0.3 s, :func:`own_throw_window_end_s`).
    :param own_origin_margin_mm: I-HX-OWN-1: a flight whose origin
        (:func:`flight_origin`) is at most this far outside the Cup box is the
        robot's (CUP).  75 mm PROPOSED: half the confirmed 150 mm Partner
        keep-out, midway between where the Cup can be and where a person may
        throw from (2026-12-12 replay: robot origins 0 mm outside, human
        lobs 327 mm or more (571 mm from W), logbook
        2026-12-12-own-throws-are-never-human-throws).
    :param own_floor_z_mm: I-HX-OWN-1: a flight whose Fit is below this height
        at its first sample began at the floor (a bounce, FLOOR).  500 mm
        PROPOSED: below the 800 mm Partner point floor, above any bounce.
    :param own_throw_window: keep the OWN_THROW time window as a BACKSTOP
        behind the identity rule (True, the owner has not approved removing
        it).  A window decline of a flight whose origin says PERSON logs
        ``OWN-THROW-BACKSTOP`` and is counted
        (``HumanCatchPolicy.own_backstop``): the data that decides whether
        the window can go.  False: identity alone (the three-Ball cascade).
    """

    point_xy_mm: Tuple[float, float] = (550.0, 300.0)
    point_z_mm: float = 1100.0
    mean_n: int = 4
    apex_m: float = 1.0
    dwell_s: float = 0.1
    release_lead_s: float = SHORTEST_RELEASE_LEAD_S
    own_throw_tail_s: float = 0.3
    own_origin_margin_mm: float = 75.0
    own_floor_z_mm: float = 500.0
    own_throw_window: bool = True
    bounds: ExchangeBounds = ExchangeBounds()
    #: I-EXCH-2 (2026-12-13, owner decisions 1-6 of 2026-12-12): the JOINED
    #: Throw, committed with the Catch as one CATCH-then-THROW Segment
    #: (``human_exchange_joined``, default OFF: the flown MAGAZINE path).
    joined: bool = False
    #: Catch-to-release of the joined Throw (s). Default 0.45 (owner,
    #: 2026-12-15, FEAT-85): flown 0.70 first, then 0.45 and 0.40 at the
    #: Sitting of 2026-12-14 (7/10 and 8/9 caught and thrown, no Fault; 0.35
    #: fell back on margin 4/10). The ONE literal; every consumer derives.
    joined_dwell_s: float = 0.45
    #: The joined Segment's SETTLE tail (s), per request
    #: (``CatchTerminal.rest_tail_s``): 10 deg of release Tilt needs 0.40 s
    #: to un-tilt inside the admissible box (design probe, 9 of 9 cells).
    joined_rest_tail_s: float = 0.40
    #: 3B2H chained exchange (``human_exchange_chained``, default OFF; study
    #: ``3b2h-study.md`` 2026-12-14, owner "Build it"): in phase JOINED, ONE
    #: next lob C is held and its Catch spliced onto the streaming joined
    #: Segment after B's release (:func:`chain_plan_lead_s`).  Needs
    #: ``joined`` and ``own_throw_window`` False (I-HX-OWN-1: the cascade runs
    #: on identity alone; with the backstop window on, C's first event, about
    #: 0.2-0.4 s before B's release, would be declined OWN_THROW).
    chained: bool = False
    #: Shortest C touch-down after B's scheduled release (s) a chained Catch
    #: is planned for; earlier is declined ``EXCHANGE_CHAIN_TOO_EARLY``.
    #: 0.515: the smallest Delta whose claim window (lead from
    #: :func:`chain_plan_lead_s` down to ``chain_min_plan_lead_s``) is two
    #: 40 Hz ticks wide (0.515 + 0.15 - 0.615 = 0.05 s), so one late tick
    #: still plans (same rule as the earlier 0.59, re-derived for the 0.075 s
    #: Splice offset 2026-12-15, logbook ``2026-12-14-chained-exchange``).
    #: Under it no plan instant satisfies both the Splice offset and the
    #: minimum lead at latency 0.15 s.
    chain_delta_min_s: float = 0.515
    #: Longest Delta (s) planned as a CHAINED Catch; a later lob stays held
    #: and is planned as an ordinary lob once WAITING.  1.10: the ordinary
    #: WAITING plan (lead 0.62 s, after B's record end at its release +
    #: 0.405 s) covers Delta >= about 1.03 s, so no Delta between the minimum
    #: and the ordinary path is left unplanned; Delta 0.80-1.20 planned at
    #: W.  From Delta 0.955 s on the Splice lands after B's record end, i.e.
    #: a Catch from rest with the ordinary path's 0.150 s solve budget.
    chain_delta_max_s: float = 1.10
    #: The plan instant, stated where it acts: C's plain Catch is asked at
    #: the first poll at which its Splice (the first Knot at or after the ask
    #: + ``schedule.LEAD_S``, 0.225 s) lands at least this long after B's
    #: scheduled release, i.e. the claim waits until 0.150 s before B's
    #: release whatever Delta is (until the span cap below takes over).
    #: 0.075 s: the release Knot and the two Knots after it are protected
    #: (I-PLAN-11, not spliceable), and B's release Knot is the nearest Knot
    #: to the scheduled release (within +-0.0125 s, Dwell 0.41-0.46, five
    #: phases), so the first Knot at or after release + s is spliceable at
    #: every phase iff s > 0.0625 s; 0.075 adds half a Knot (three Knots).
    #: The HAND_LIMIT_C2 refusal of Splices 0.08-0.135 s after the release
    #: that set the earlier 0.15 s was a seam artefact (the seam Knot's
    #: stored Hand rate, BUG-223 class), closed by I-PLAN-20 on 2026-12-15:
    #: every Splice 0.07 s or more after the release plans at every cell
    #: and latency 0.08 / 0.115 / 0.15 s (real planner, 2026-12-15).
    chain_splice_after_release_s: float = 0.075
    #: For a late lob the Splice moves later: the plain Catch spans at most
    #: this long from its Splice to C's touch-down (s), so L* never exceeds
    #: ``schedule.LEAD_S`` + this (0.775 s; the Splice lands ``Delta -
    #: 0.55`` s after B's release from Delta 0.625 s up).  0.55: a plain
    #: Catch spanning 0.60 s or more from a Splice in B's un-tilt (0.20-0.25 s
    #: after the release) is refused LIMIT_JERK (Delta 0.80 at 120 mm toward
    #: the Partner; Delta >= 0.90 at W), while Splices 0.30-0.40 s after the
    #: release (B's slow tail end, Tilt under 1 deg) planned at every Delta
    #: 0.80-1.20 s (real planner, 2026-12-15).
    chain_max_splice_to_catch_s: float = 0.55
    #: The shortest lead (s, touch-down minus the claim instant) a chained
    #: Catch is claimed at; at or after the plan instant with less lead left
    #: = ``EXCHANGE_CHAIN_MISSED_INSTANT``.  0.615 = the 0.43 s re-aim floor
    #: C's joined upgrade needs (I-EXCH-4; the upgrade is asked one plain
    #: solve after the claim, in the same tick) + 0.15 s (p90 of the solve
    #: latency, 2026-12-14) + 0.035 s (C's upgrade margin went negative at
    #: 0.45 s of upgrade lead, 120 mm toward the Partner, Delta 0.575 s).
    chain_min_plan_lead_s: float = 0.615
    #: Lateral separation (study section 2), mm, + = LEFT of the bearing from
    #: W to the stand (looking from the robot at the person).  The joined
    #: release xy moves by this across that bearing (frozen as a vector at the
    #: claim, ``PointThrow.release_offset_mm``), still clipped to
    #: +-:data:`JOINED_RELEASE_HALF_MM`; 0 = today.
    release_lateral_mm: float = 0.0
    #: The joined Throw's aim moves by this across the bearing from the
    #: release to the stand (same sign); the bounds check judges the moved
    #: aim (:func:`joined_refusals`); 0 = today.
    aim_lateral_mm: float = 0.0

    def __post_init__(self):
        for name in ('point_z_mm', 'apex_m', 'dwell_s', 'release_lead_s',
                     'own_throw_tail_s', 'own_origin_margin_mm',
                     'own_floor_z_mm', 'joined_dwell_s',
                     'joined_rest_tail_s'):
            v = float(getattr(self, name))
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError('%s must be finite and >= 0, got %r'
                                 % (name, v))
        if int(self.mean_n) < 1:
            raise ValueError('mean_n must be >= 1, got %r' % (self.mean_n,))
        for name, cap in (('release_lateral_mm', JOINED_RELEASE_HALF_MM),
                          ('aim_lateral_mm', JOINED_AIM_MAX_MM)):
            v = float(getattr(self, name))
            if not (math.isfinite(v) and abs(v) <= cap):
                raise ValueError('%s must be finite and within +-%.0f mm, '
                                 'got %r' % (name, cap, v))
        if self.chained:
            if not self.joined:
                raise ValueError('chained needs the joined Throw (joined '
                                 'True)')
            if self.own_throw_window:
                raise ValueError('chained needs own_throw_window False: the '
                                 'next lob\'s first event comes inside the '
                                 'joined Throw\'s backstop window '
                                 '(I-HX-OWN-1: identity alone)')
            chain_plan_lead_s(self.chain_delta_min_s, self)   # validates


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
    #: FEAT-83: the Partner point as estimated when it was clamped to the
    #: reach limit (``point_mm`` is then the clamped aim), else ``None``
    requested_mm: Optional[Tuple[float, float, float]] = None
    #: the clamped Throw's ``HUMAN-EXCHANGE-POINT-CLAMPED`` line, else ''
    clamp_log: str = ''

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


# -- the OWN_THROW window ------------------------------------------------------------

#: The z the OWN_THROW window follows the robot's own Ball down to: the floor.
#: Taken as z 0 of the schedule frame (the Robot frame's z): on 2026-12-12 the
#: Tracker's coast of a lost Ball stopped at z -1 mm (Sitting 2026-12-12 robot,
#: the human_exchange diagnosis, section C).  A floor below z 0 would shorten
#: the cover by the fall from z 0 to it.
OWN_THROW_FLOOR_Z_MM = 0.0


def own_throw_window_end_s(t_release_s: float, release_z_mm: float,
                           apex_m: float, tail_s: float,
                           catch_plane_z_mm: float = st.CATCH_CUP_Z_MM,
                           floor_z_mm: float = OWN_THROW_FLOOR_Z_MM) -> float:
    """The end of the OWN_THROW window (absolute s): the release, plus the
    flight of the robot's own Ball from the release height over its Apex DOWN
    TO THE FLOOR (the partner may let it drop), plus ``tail_s``.

    Until 2026-12-12 the window ended at the Partner point's crossing plus
    ``tail_s`` (release + 0.831 + 0.3 = 1.131 s at the defaults), and the
    1.8 s RETURN REST that followed every Throw back declined any new key
    BUSY until about release + 2.5 s.  With that REST skipped
    (``HumanCatchPolicy.throw_done(ready_at_w=True)``) WAITING begins at
    about release + 0.9 s, so the window alone must cover the Ball: at the
    defaults (release z 860, Apex 1830 mm, floor 0) the flight to the floor
    is 0.4447 + 0.6108 = 1.0555 s and the window ends at release + 1.356 s.
    The Ball measured on 2026-12-12 rose 80 mm higher than planned (Apex
    1910 mm at release + 0.51 s): it would reach the floor at release +
    1.138 s, 0.22 s inside the window (the old end, 1.131 s, missed it).
    The cost: a partner lob whose FIRST Tracker event comes before release
    + 1.356 s is declined OWN_THROW (the partner catches at about release +
    0.93 s, so that is a re-lob within about 0.35 s of their own Catch)."""
    return (float(t_release_s)
            + flight_to_point_s(release_z_mm, floor_z_mm, apex_m,
                                catch_plane_z_mm)
            + float(tail_s))


# -- which track is the Throw back's Ball (HUMAN-EXCHANGE-MISS) ------------------------

#: A plausible free flight's fitted |g| is within this fraction of
#: :data:`G_MM_S2`.  The two wild readings of 2026-12-12 fitted 17 189 and
#: 298 770 mm/s^2 on phantom tracks; a real flight with tens of samples fits
#: within a few percent.  A measurement guard only: nothing trains on the miss.
FLIGHT_G_TOL_FRAC = 0.25
#: Its first sample after the release is at most this long after it (the real
#: first samples of 2026-12-12: 0.06 to 0.15 s after the release) ...
FLIGHT_FIRST_SAMPLE_MAX_S = 0.4
#: ... and at most this far (xy) from the release Site (the Ball moves about
#: 70 to 100 mm sideways by its first sample at the Cup's top).
FLIGHT_FIRST_XY_MAX_MM = 200.0
#: Distinct samples a flight needs after the release (a quadratic in z).
FLIGHT_MIN_SAMPLES = 6


def _distinct_after(track, t_from_s: float, t_until_s: Optional[float]):
    """Rows ``(t, x, y, z)`` at or after ``t_from_s`` (and at or before
    ``t_until_s``), sorted, with frozen repeats (a lost track the Tracker
    keeps publishing at one position) dropped."""
    a = np.asarray(sorted(tuple(r) for r in track), dtype=float).reshape(-1, 4)
    a = a[a[:, 0] >= float(t_from_s)]
    if t_until_s is not None:
        a = a[a[:, 0] <= float(t_until_s)]
    if len(a) < 2:
        return a
    moved = np.r_[True, np.any(np.abs(np.diff(a[:, 1:], axis=0)) > 1e-6,
                               axis=1)]
    return a[moved]


def flight_refusal(track, t_release_s: float, release_site_mm,
                   t_until_s: Optional[float] = None) -> Optional[str]:
    """``None`` when ``track`` (rows ``(t, x, y, z)``, schedule frame) is a
    physically plausible free flight launched by this release, else why
    not: at least :data:`FLIGHT_MIN_SAMPLES` distinct samples after the
    release, the first within :data:`FLIGHT_FIRST_SAMPLE_MAX_S` of it and
    :data:`FLIGHT_FIRST_XY_MAX_MM` of the release Site, RISING there (the
    quadratic fit of z), and a fitted g within :data:`FLIGHT_G_TOL_FRAC` of
    :data:`G_MM_S2`.  ``t_until_s`` ends the fit before the partner's hand
    can carry the Ball (the node passes the planned crossing + 0.05 s)."""
    a = _distinct_after(track, t_release_s, t_until_s)
    if len(a) < FLIGHT_MIN_SAMPLES:
        return 'only %d distinct samples after the release' % len(a)
    t0 = float(a[0, 0])
    if t0 - float(t_release_s) > FLIGHT_FIRST_SAMPLE_MAX_S:
        return 'first seen %.2f s after the release' % (t0 - t_release_s)
    rel = np.asarray(release_site_mm, dtype=float).reshape(3)
    d = float(np.hypot(a[0, 1] - rel[0], a[0, 2] - rel[1]))
    if d > FLIGHT_FIRST_XY_MAX_MM:
        return 'first seen %.0f mm from the release Site' % d
    c2, c1, _c0 = np.polyfit(a[:, 0] - t0, a[:, 3], 2)
    if not c1 > 0.0:
        return 'not rising after the release (vz %.0f mm/s)' % c1
    g = -2.0 * float(c2)
    if not abs(g - G_MM_S2) <= FLIGHT_G_TOL_FRAC * G_MM_S2:
        return 'fitted g %.0f mm/s^2' % g
    return None


def pick_flight_track(tracks, t_release_s: float, release_site_mm,
                      own_ids=(), t_until_s: Optional[float] = None
                      ) -> Tuple[Optional[int], str]:
    """``(track id or None, how)``: which of ``tracks`` (id -> rows ``(t, x,
    y, z)``, schedule frame) is the Throw back's Ball.

    1. A track the policy declined as the robot's own Ball for this Throw
       (``own_ids``, rule H's OWN_THROW keys' track ids): exact, already in
       hand, when it is a plausible free flight.  An implausible own id
       (a phantom born after the install is declined OWN_THROW as well)
       yields to rule 2 and is used only when rule 2 finds nothing.
    2. Otherwise the plausible free flight (:func:`flight_refusal`) with the
       most distinct samples; NEVER a track by raw sample count alone: on
       2026-12-12 the seated Ball's PRE track and a static object, both
       kept alive as coasting or frozen samples, outcounted the real flight
       (2 wild readings and 1 NO_TRACK of 14 Throws back).
    ``None`` with the reasons when no track qualifies."""
    def n_distinct(k):
        return len(_distinct_after(tracks[k], t_release_s, None))

    own = [k for k in own_ids if k in tracks and len(tracks[k])]
    if own:
        ok = [k for k in own if flight_refusal(
            tracks[k], t_release_s, release_site_mm, t_until_s) is None]
        if ok:
            best = max(ok, key=n_distinct)
            return best, 'the OWN_THROW track id %d' % best
    why = {k: flight_refusal(tracks[k], t_release_s, release_site_mm,
                             t_until_s) for k in tracks}
    ok = [k for k, r in why.items() if r is None]
    if ok:
        best = max(ok, key=n_distinct)
        return best, 'the plausible flight id %d' % best
    if own:
        # No plausible flight anywhere: an OWN_THROW id is still the Ball
        # (a phantom born after the install is declined OWN_THROW too, so an
        # implausible own id never outranks a plausible flight above).
        best = max(own, key=n_distinct)
        return best, 'the OWN_THROW track id %d' % best
    return None, '; '.join('id %d: %s' % (k, r) for k, r in sorted(why.items()))



# -- I-EXCH-2: the joined exchange Throw ------------------------------------

#: The Catch is not Level (a held Tilt): the joined Throw is planned only
#: with the Level touch-down pin (owner, 2026-12-12; design C is P6/P7).
JOINED_TILTED = 'EXCHANGE_JOINED_TILTED'
#: The joined Segment's plan was refused by the planner (the planner's own
#: code follows in the text: LIMIT_JERK, HAND_LIMIT_C2, ...).
JOINED_PLAN = 'EXCHANGE_JOINED_PLAN'
#: The joined Segment plans but sits outside the admissible box (I-ADMIT-1
#: margin < 0 at the live Sitting limits).
JOINED_MARGIN = 'EXCHANGE_JOINED_MARGIN'
#: The joined Segment was never checked (no check result): fail closed.
JOINED_UNCHECKED = 'EXCHANGE_JOINED_UNCHECKED'
#: The configured Dwell or tail is outside what the joined Throw can carry.
JOINED_CONFIG = 'EXCHANGE_JOINED_CONFIG'


#: The joined Throw's release xy is the caught xy clipped to this box (mm,
#: each axis, schedule frame): the +-150 mm Cup box less a 90 mm inset
#: (2026-12-13 study, second mechanism).  Released from the box edge the cup
#: leaves it moving outward at the Throw's lateral take-off speed and the
#: SETTLE tail cannot stop it inside the box; pulled in to +-60 mm it plans.
#: A Catch already inside +-60 mm releases where it was caught (no carry).
JOINED_RELEASE_HALF_MM = 60.0
#: The joined Throw aims at most this far (mm, horizontal) from its release
#: xy along the bearing to the Partner point, at the point's z (J+, with the
#: release-lever jerk box, ``segments.CatchTerminal.lateral_lever_box``).
#: Owner, 2026-12-13: a stand beyond reach is thrown TOWARD, never refused.
JOINED_AIM_MAX_MM = 550.0

#: 3B2H chained exchange declines (``HumanCatchPolicy``, ``chained`` only).
#: C would touch down less than ``chain_delta_min_s`` after B's release.
CHAIN_TOO_EARLY = 'EXCHANGE_CHAIN_TOO_EARLY'
#: The first poll at or after the plan instant found the lead under
#: ``chain_min_plan_lead_s``: too little lead left for C's joined upgrade.
CHAIN_MISSED_INSTANT = 'EXCHANGE_CHAIN_MISSED_INSTANT'
#: At the plan instant B had no CAUGHT evidence (or the joined Segment is
#: gone): no chain on an unconfirmed Ball.
CHAIN_NOT_OPEN = 'EXCHANGE_CHAIN_NOT_OPEN'
#: A chained Catch's verdict window opens this long after the streaming
#: Ball's scheduled release (s): ``executor.MISSED_CATCH_OPEN_AFTER_RELEASE_S``,
#: the anchor every Catch after a scheduled release already uses (pinned
#: equal by test; not imported, the executor imports this module).
CHAIN_CATCH_OPEN_AFTER_RELEASE_S = 0.10


def chain_plan_lead_s(delta_s: float, cfg: 'ExchangeConfig'
                      ) -> Optional[float]:
    """L*: the lead at the plan instant of a chained Catch touching down
    ``delta_s`` after B's scheduled release: ``schedule.LEAD_S`` + the
    time from C's plain Splice to its touch-down, with the Splice at
    ``chain_splice_after_release_s`` after B's release (the plan instant
    0.150 s before B's release at the defaults, whatever Delta is) unless
    that would make the plain Catch longer than
    ``chain_max_splice_to_catch_s`` (then the Splice lands that long before
    C's touch-down): ``LEAD_S + min(delta - s_after, max_span)``, continuous
    in Delta (0.665 s at Delta 0.515 rising to 0.775 s at 0.625 and flat
    after).  The claim is made at the
    first poll with lead <= L*, and only while lead >=
    ``cfg.chain_min_plan_lead_s``.  None when ``delta_s`` is outside
    [``chain_delta_min_s``, ``chain_delta_max_s``] (too early: decline; too
    late: an ordinary lob).  Raises ``ValueError`` on a malformed config
    (bounds not finite, min > max, a Splice offset not in (0, LEAD_S], or a
    minimum Delta whose claim window is empty)."""
    lo, hi = float(cfg.chain_delta_min_s), float(cfg.chain_delta_max_s)
    s_after = float(cfg.chain_splice_after_release_s)
    l_min = float(cfg.chain_min_plan_lead_s)
    span = float(cfg.chain_max_splice_to_catch_s)
    if (not (math.isfinite(lo) and math.isfinite(hi) and 0.0 < lo <= hi)
            or not (math.isfinite(s_after) and 0.0 < s_after <= sc.LEAD_S)
            or not (math.isfinite(l_min) and l_min > 0.0)
            or not (math.isfinite(span) and span > 0.0)
            or sc.LEAD_S + min(lo - s_after, span) < l_min):
        raise ValueError('chain_delta_min_s %r / chain_delta_max_s %r / '
                         'chain_splice_after_release_s %r / '
                         'chain_max_splice_to_catch_s %r / '
                         'chain_min_plan_lead_s %r: needs 0 < min <= max, a '
                         'Splice offset in (0, %.3f] s, a span > 0 and a '
                         'non-empty claim window at the minimum Delta (the '
                         'plan lead there >= the minimum plan lead)'
                         % (lo, hi, s_after, span, l_min, sc.LEAD_S))
    d = float(delta_s)
    if not (math.isfinite(d) and lo <= d <= hi):
        return None
    return sc.LEAD_S + min(d - s_after, span)


def lateral_unit(from_xy, to_xy) -> np.ndarray:
    """The LEFT normal (unit, xy) of the bearing ``from_xy`` -> ``to_xy``
    (+90 deg); zeros when the two coincide."""
    d = (np.asarray(to_xy, dtype=float).reshape(-1)[:2]
         - np.asarray(from_xy, dtype=float).reshape(-1)[:2])
    n = float(np.hypot(d[0], d[1]))
    if not (math.isfinite(n) and n > 0.0):
        return np.zeros(2)
    return np.array([-d[1] / n, d[0] / n])


@dataclasses.dataclass(frozen=True)
class JoinedGeometry:
    """Where one joined Throw releases and what it aims at: ``release_xy_mm``
    (:func:`joined_release_xy` of the caught xy), ``aim_mm`` (xyz, the
    ``PointThrow.target_mm``), ``stand_mm`` (the Partner point as measured)
    and ``short_mm``, how far the aim falls short of the stand (horizontal,
    0 when the stand is within :data:`JOINED_AIM_MAX_MM`)."""

    release_xy_mm: Tuple[float, float]
    aim_mm: Tuple[float, float, float]
    stand_mm: Tuple[float, float, float]
    short_mm: float


def joined_release_xy(landing_xy_mm, offset_mm=None) -> Tuple[float, float]:
    """THE release xy of a joined Throw caught at ``landing_xy_mm``, moved
    by ``offset_mm`` (xy, the claim's frozen ``PointThrow.release_offset_mm``;
    None = no offset, today bit for bit): each axis clipped to
    +-:data:`JOINED_RELEASE_HALF_MM`.  The one spelling,
    shared by the claim (:meth:`HumanCatchPolicy.begin_joined`), the verdict
    (:func:`joined_refusals`), the terminal
    (``executor.joined_exchange_terminal``) and the nomination
    (``nominate.walk_joined_exchange``)."""
    v = np.asarray(landing_xy_mm, dtype=float).reshape(-1)[:2]
    if offset_mm is not None:
        v = v + np.asarray(offset_mm, dtype=float).reshape(-1)[:2]
    h = float(JOINED_RELEASE_HALF_MM)
    return (float(np.clip(v[0], -h, h)), float(np.clip(v[1], -h, h)))


def joined_geometry(landing_mm, point_mm, release_offset_mm=None,
                    aim_lateral_mm: float = 0.0) -> JoinedGeometry:
    """The joined Throw from a Catch at ``landing_mm`` toward the Partner
    point ``point_mm``: release at :func:`joined_release_xy`, aim at
    ``release + min(JOINED_AIM_MAX_MM, d) * u`` at the point's z, ``d`` and
    ``u`` the horizontal distance and bearing from the release to the
    point.  A point ON the release xy (``d`` = 0) is its own aim (the bounds
    check refuses it as too near).  3B2H lateral separation (both default
    off, today bit for bit): ``release_offset_mm`` moves the release
    (:func:`joined_release_xy`), ``aim_lateral_mm`` moves the aim across
    the release -> stand bearing (+ = left, :func:`lateral_unit`)."""
    rel = joined_release_xy(np.asarray(landing_mm, dtype=float).reshape(-1),
                            release_offset_mm)
    p = np.asarray(point_mm, dtype=float).reshape(3)
    stand = (float(p[0]), float(p[1]), float(p[2]))
    d = p[:2] - np.asarray(rel)
    dist = float(np.hypot(d[0], d[1]))
    lat = float(aim_lateral_mm)
    if not (math.isfinite(dist) and dist > JOINED_AIM_MAX_MM):
        if lat == 0.0:
            return JoinedGeometry(rel, stand, stand, 0.0)
        aim_xy, short = p[:2].copy(), 0.0
    else:
        r = float(JOINED_AIM_MAX_MM) / dist
        aim_xy = np.array([rel[0] + d[0] * r, rel[1] + d[1] * r])
        short = dist - float(JOINED_AIM_MAX_MM)
    if lat != 0.0:
        aim_xy = aim_xy + lat * lateral_unit(rel, p[:2])
    aim = (float(aim_xy[0]), float(aim_xy[1]), float(p[2]))
    return JoinedGeometry(rel, aim, stand, short)


@dataclasses.dataclass(frozen=True)
class JoinedThrow:
    """One lob's joined exchange Throw, frozen at the claim
    (:meth:`HumanCatchPolicy.begin_joined`).  ``refusals`` lists EVERY reason
    the joined plan may not be installed, as ``(code, text)``; empty and
    ``point_throw`` set = install the joined CATCH.  Anything else = the
    flown fallback for this lob: a plain Catch, then the stand-still
    MAGAZINE Throw back (owner decision 6)."""

    point_throw: Optional[sc.PointThrow]
    refusals: Tuple[Tuple[str, str], ...]
    point_mm: Tuple[float, float, float]
    release_xy_mm: Tuple[float, float]
    log: str
    #: The aim (xyz, the ``PointThrow.target_mm``) and how far it falls
    #: short of ``point_mm`` (:func:`joined_geometry`); ``None`` / 0 for a
    #: JoinedThrow built before the fields existed.
    aim_mm: Optional[Tuple[float, float, float]] = None
    short_mm: float = 0.0

    @property
    def ok(self) -> bool:
        return self.point_throw is not None and not self.refusals


def joined_point_throw(landing_mm, t_land_abs_s: float, point_mm,
                       apex_m: float, dwell_s: float, wait_xy_mm,
                       rest_tail_s: Optional[float],
                       catch_plane_z_mm: float = st.CATCH_CUP_Z_MM,
                       release_offset_mm=None,
                       aim_lateral_mm: float = 0.0) -> sc.PointThrow:
    """The joined Throw a Level Catch at ``landing_mm`` carries: released
    ``dwell_s`` after the touch-down from :func:`joined_release_xy` of the
    Landing xy at the stroke's release height, toward ``point_mm`` (the
    stand) at Apex ``apex_m`` above the Catch plane, aimed at
    :func:`joined_geometry`'s ``aim_mm`` (at most
    :data:`JOINED_AIM_MAX_MM` from the release, at the stand's z, so the
    flight is the stand's), the Segment resting at W after
    ``rest_tail_s``.  Raises ``ValueError`` when the Apex is not above the
    release and the point."""
    w = np.asarray(wait_xy_mm, dtype=float).reshape(-1)[:2]
    geo = joined_geometry(landing_mm, point_mm, release_offset_mm,
                          aim_lateral_mm)
    pt = np.asarray(geo.aim_mm, dtype=float)
    rz = float(st.RELEASE_CUP_Z_MM)
    flight = flight_to_point_s(rz, float(pt[2]), apex_m, catch_plane_z_mm)
    return sc.PointThrow(
        t_release_abs_s=float(t_land_abs_s) + float(dwell_s),
        target_mm=pt, flight_s=flight, release_z_mm=rz,
        rest_site_mm=np.array([w[0], w[1], float(st.REST_CUP_Z_MM)]),
        rest_tail_s=(None if rest_tail_s is None else float(rest_tail_s)),
        release_offset_mm=(None if release_offset_mm is None else
                           tuple(float(v) for v in np.asarray(
                               release_offset_mm, dtype=float).reshape(-1)[:2])))


def joined_refusals(release_xy_mm, point_mm, apex_m: float,
                    bounds: ExchangeBounds = ExchangeBounds(),
                    catch_plane_z_mm: float = st.CATCH_CUP_Z_MM, *,
                    tilted: bool = False, check=None,
                    require_check: bool = True,
                    aim_lateral_mm: float = 0.0
                    ) -> Tuple[Tuple[str, str], ...]:
    """THE I-EXCH-2 verdict: every reason the joined Throw from
    ``release_xy_mm`` (:func:`joined_release_xy` of the caught xy, not W)
    toward the stand ``point_mm`` may not be installed, all at once; ``()`` =
    install it.

    Reasons, in order: the Catch is not Level (``tilted``); the stand or the
    aim (:func:`joined_geometry`) is outside the bounds MEASURED FROM THE
    RELEASE xy (:func:`partner_point_refusal` with the release xy in place
    of W).  The stand is checked on every bound EXCEPT ``point_max_mm``
    (owner, 2026-12-13: a stand beyond reach is thrown toward, never
    refused); the aim, when it differs from the stand, on every bound
    (``point_max_mm`` included; the cap keeps it at
    :data:`JOINED_AIM_MAX_MM`), so the keep-out and ``point_min_mm`` hold on
    BOTH.  Then the planner's
    verdict on the WHOLE Segment at the live Sitting limits, ``check`` being
    ``executor.check_segment``'s :class:`~executor.CheckResult` (refused:
    :data:`JOINED_PLAN` with the planner's code; planned with a margin below
    0: :data:`JOINED_MARGIN`; ``None`` with ``require_check``:
    :data:`JOINED_UNCHECKED`, fail closed).  ``require_check=False`` is the
    claim-time pre-check (bounds and Level only, before any solve)."""
    out = []
    if tilted:
        out.append((JOINED_TILTED, 'the Catch holds a Tilt: the joined Throw '
                    'is planned only from a Level Catch'))
    rel = np.asarray(release_xy_mm, dtype=float).reshape(-1)[:2]
    p = np.asarray(point_mm, dtype=float).reshape(3)
    if np.all(np.isfinite(p)) and np.all(np.isfinite(rel)):
        # joined_geometry of a Catch AT the release xy: the clip is a no-op
        geo = joined_geometry(rel, p, aim_lateral_mm=aim_lateral_mm)
        aimed = geo.short_mm > 0.0 or float(aim_lateral_mm) != 0.0
    else:
        geo, aimed = None, False
    stand_bounds = (dataclasses.replace(bounds, point_max_mm=math.inf)
                    if geo is not None and geo.short_mm > 0.0 else bounds)
    bad = partner_point_refusal(point_mm, rel, apex_m, stand_bounds,
                                catch_plane_z_mm)
    if bad is not None:
        out.append((bad[0], bad[1].replace('the wait Site',
                                           'the release xy')))
    if aimed:
        bad = partner_point_refusal(geo.aim_mm, rel, apex_m, bounds,
                                    catch_plane_z_mm)
        if bad is not None:
            out.append((bad[0], 'aim: ' + bad[1].replace(
                'the wait Site', 'the release xy').replace(
                'Partner point', 'aim', 1)))
    if check is None:
        if require_check:
            out.append((JOINED_UNCHECKED, 'no admissibility check of the '
                        'joined Segment'))
    elif not bool(check.planned):
        out.append((JOINED_PLAN, 'the joined Segment is refused %s: %s'
                    % (check.code, str(check.message)[:200])))
    elif not float(check.margin) >= 0.0:
        out.append((JOINED_MARGIN, 'the joined Segment plans at margin %.3f '
                    '< 0 (I-ADMIT-1, live Sitting limits)'
                    % float(check.margin)))
    return tuple(out)


def format_joined_refusals(refusals) -> str:
    """``CODE: text; CODE: text`` for a log line (every reason at once)."""
    return '; '.join('%s: %s' % (c, t) for c, t in refusals)
