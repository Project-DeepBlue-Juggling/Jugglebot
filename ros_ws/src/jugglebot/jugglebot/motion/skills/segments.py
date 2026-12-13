"""One skill, turned into a rest-terminal ``CyclePlan`` (plan § 2.2).

A :class:`Segment` is the trajectory the shared chain (``unified_cycle.
plan_cycle`` / ``extend``) produces for one skill: THROW = a LAUNCH into a
release, then a SETTLE tail; CATCH = a single LANDING, or — when it carries the
next same-site throw (``CatchTerminal.then_throw``) — a STEADY window holding
both the touch-down and the release, then the same SETTLE tail; REST = a single
SETTLE.
All three are ALWAYS rest-terminal — the machine never streams a skill that
ends mid-motion, because there is nothing scheduled to chain onto it yet at
this rung. Pure Python + numpy, no ROS imports.
"""

from __future__ import annotations

import dataclasses
from typing import Optional, Tuple

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.trajectory import cup_cycle as cc
from jugglebot.motion.trajectory import tilt_geometry as tg
from jugglebot.motion.trajectory.cycle_plan import CyclePlan

THROW = 'THROW'
CATCH = 'CATCH'
REST = 'REST'
KINDS = (THROW, CATCH, REST)

#: The SETTLE/runway length (s) after a THROW's release or a CATCH's touch-down
#: before the segment is rest-terminal.
#:
#: PROBED, not guessed: the smallest of ``{0.30, 0.40, 0.50, 0.60}`` for which
#: all three of the plan's reference scenarios pass ``validate_cycle`` at the
#: owner's R2 operating point (leg 300/5000/200000 mm, hand acc 3500 rev/s²) —
#: (1) a THROW's LAUNCH (0.4 s, 0.9 m apex) from rest at 750 mm, plus this
#: SETTLE tail; (2) a THROW's LAUNCH (0.30 s, the dwell) from a POST-CATCH rest
#: seed (cup at ``unified_cycle.SETTLE_CUP_Z_MM``), plus this SETTLE tail;
#: (3) a CATCH's LANDING, touch-down at 0.278 s with the arrival velocity of a
#: 0.857 s vertical flight, whose own period already embeds this tail.
#:
#: (date, command, result): 2026-09-12,
#: a one-off ``probe_rest_tail.py`` (uncommitted and not preserved — the table
#: below IS the result; venv interpreter) — **every** candidate ACCEPTs all three
#: scenarios:
#:
#: ==========  ================  ======================  =====
#: rest_tail_s  throw_from_rest   throw_from_post_catch    catch
#: ==========  ================  ======================  =====
#: 0.30         ACCEPT            ACCEPT                  ACCEPT
#: 0.40         ACCEPT            ACCEPT                  ACCEPT
#: 0.50         ACCEPT            ACCEPT                  ACCEPT
#: 0.60         ACCEPT            ACCEPT                  ACCEPT
#: ==========  ================  ======================  =====
#:
#: so the smallest candidate (0.30 s) is CHOSEN — the owner's R2 operating
#: point already has enough leg/hand headroom that the runway length is not
#: the binding constraint; nothing shorter than 0.30 s was probed because
#: 0.30 s is also the dwell (plan § 0) and a shorter tail has no scenario that
#: needs it yet.
REST_TAIL_S = 0.30

#: The range a per-request SETTLE tail (``CatchTerminal.rest_tail_s``) may
#: take: from the global default up to a full second (the 0.60 s BUG-146
#: stopgap tail and the 0.40 s joined exchange tail both inside it).  A value
#: outside it is a malformed request, refused by name before any solve.
REST_TAIL_MIN_S = REST_TAIL_S
REST_TAIL_MAX_S = 1.0


def tail_honoured_suffix(rest_tail_s) -> str:
    """The fixed text trajectory_node appends to the ``message`` of an
    ACCEPTED install or check reply whose CATCH request set
    ``rest_tail_s_set``, naming the tail it DECODED (the FEAT-74 P6
    version-skew shape, :func:`honoured_suffix`): skill_node compares it
    with what it sent, so an emitter built before the field (which would
    plan the global 0.30 s tail) is caught by name."""
    return ' [tail honoured: rest_tail_s %r]' % (float(rest_tail_s),)


def lever_honoured_suffix() -> str:
    """The fixed text trajectory_node appends to the ``message`` of an
    ACCEPTED install or check reply whose CATCH request set
    ``lateral_lever_box`` (I-EXCH-3): skill_node looks for it, so an emitter
    built before the field (which would plan under the plain box) is caught
    by name."""
    return ' [lever box honoured]'


def _hold_knots(cfg: 'SegmentConfig', seed: 'uc.CycleState') -> int:
    """``cfg.post_release_hold_s`` on the knot grid, or 0 off a non-release seed.

    The ONE place a segment decides how long the platform holds still, so every
    window this module builds off a release — the SETTLE tails a THROW and a
    CATCH-with-throw carry, and the LANDING / STEADY / SETTLE a SPLICE seeds AT a
    release knot (which is the window the 250 mm hop's post-release knots
    actually come from: ``splice_at`` is allowed to cut exactly at ``k_rel``, so
    the tail's hold never sees them) — holds for the same length.  ``0`` off a
    seed that followed no release: there is no ball leaving, and the hold would
    only forbid the cup from accelerating out of rest.
    """
    if not bool(seed.post_release):
        return 0
    return uc.post_release_hold_knots(cfg.post_release_hold_s)


def _pre_hold_knots(cfg: 'SegmentConfig') -> int:
    """``cfg.pre_release_hold_s`` on the knot grid — the ONE place a segment
    decides how long the platform holds still before a release, so a THROW and a
    CATCH-with-throw (and a re-sent one) hold for the same length."""
    return uc.pre_release_hold_knots(cfg.pre_release_hold_s)


def _vec3(value, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float).reshape(-1)
    if arr.shape != (3,):
        raise ValueError('%s must be a 3-vector, got shape %s'
                          % (name, np.shape(value)))
    if not np.all(np.isfinite(arr)):
        raise ValueError('%s must be finite, got %r' % (name, arr.tolist()))
    return arr


@dataclasses.dataclass(frozen=True)
class ThrowTerminal:
    """A THROW's release: site, ballistic target, flight time, and the LAUNCH
    window length (seed → release, seconds)."""

    site_mm: np.ndarray
    target_mm: np.ndarray
    flight_s: float
    t_release_s: float

    def __post_init__(self):
        object.__setattr__(self, 'site_mm', _vec3(self.site_mm, 'site_mm'))
        object.__setattr__(self, 'target_mm', _vec3(self.target_mm, 'target_mm'))
        if not float(self.flight_s) > 0.0:
            raise ValueError('flight_s must be > 0, got %r' % (self.flight_s,))
        if not float(self.t_release_s) > 0.0:
            raise ValueError('t_release_s must be > 0, got %r'
                              % (self.t_release_s,))


@dataclasses.dataclass(frozen=True)
class ThrowAfterCatch:
    """The release a CATCH carries out of the ball it just seated.

    Times are on the SEGMENT clock, like every other terminal here.  The
    measured reason this is one window rather than two segments is on
    ``schedule.ThenThrow``; the shape is a :data:`~jugglebot.motion.
    unified_cycle.STEADY` window (catch and release solved together) plus the
    same SETTLE tail a THROW carries.
    """

    t_release_s: float
    site_mm: np.ndarray
    target_mm: np.ndarray
    flight_s: float

    def __post_init__(self):
        object.__setattr__(self, 'site_mm', _vec3(self.site_mm, 'site_mm'))
        object.__setattr__(self, 'target_mm', _vec3(self.target_mm, 'target_mm'))
        if not float(self.flight_s) > 0.0:
            raise ValueError('flight_s must be > 0, got %r' % (self.flight_s,))


def honoured_suffix(fixed_tilt, banking_scale) -> str:
    """FEAT-74 P6: the fixed text trajectory_node appends to the ``message``
    of an ACCEPTED install or check reply whose CATCH request set
    ``fixed_tilt_set`` or ``banking_scale_set``, naming the values it DECODED;
    skill_node compares it with what it sent (``TILT_NOT_HONOURED``). A
    request that sets neither flag gets no suffix (its reply is unchanged).
    ``repr`` of float64s: a value that crossed the wire unchanged prints
    identically on both sides."""
    tilt = (None if fixed_tilt is None
            else (float(fixed_tilt[0]), float(fixed_tilt[1])))
    return ' [P6 honoured: fixed_tilt %r, banking_scale %r]' % (
        tilt, float(banking_scale))


@dataclasses.dataclass(frozen=True)
class CatchTerminal:
    """A CATCH's touch-down: the ball's observed arrival, and the site the
    cup rests at afterwards."""

    landing_mm: np.ndarray
    landing_vel_mm_s: np.ndarray
    t_land_s: float
    rest_site_mm: np.ndarray
    #: The same-site throw this catch carries, or ``None`` for a standalone
    #: catch (the last catch of an attempt, and R4's reload).  With it the
    #: segment is a STEADY window + SETTLE tail; without it, a LANDING.
    then_throw: Optional[ThrowAfterCatch] = None
    #: The receive attitude (rx, ry) rad held CONSTANT through the catch — the
    #: FSM's pre-tilted receive, for an arrival that is not vertical (a BB throw
    #: is 18-40° off).  ``None`` is the level catch.  Derive it with
    #: :func:`receive_hold_tilt`.  Standalone, the attitude is held through the
    #: whole LANDING and the cup leaves the seat along the held axis, so place
    #: the rest site with :func:`hold_axis_site` (on that line, not under the
    #: landing point).  With ``then_throw`` it is held through the touch-down
    #: only and the STEADY window re-levels to the release's take-off tilt
    #: before the release (``unified_cycle.CycleGoals.hold_tilt``) — the R4
    #: reload's DECAY REST + THROW folded into the catch; the SETTLE tail then
    #: starts from a level release like any other carried throw.  Either way
    #: the seed must already rest AT the attitude, on the held line (the
    #: PRE-TILT REST).
    hold_tilt: Optional[Tuple[float, float]] = None
    #: The touch-down receive attitude (rx, ry) rad this catch is PINNED to —
    #: passed to ``unified_cycle.CycleGoals.receive_tilt`` unchanged (see its
    #: docstring for the physical reason and the R5 BB-fed columns feed catch
    #: that sets it).  Unlike ``hold_tilt`` this does not hold a line or slave
    #: the lateral channel — it only overrides the single auto-computed
    #: ``tilt_to_receive`` endpoint at the catch knot, leaving banking and the
    #: rest of the window untouched.  ``None`` (every pre-R5 catch) keeps the
    #: auto-banked receive tilt.  Mutually exclusive with ``hold_tilt``.
    receive_tilt: Optional[Tuple[float, float]] = None
    #: The attitude (rx, ry) rad a STANDALONE catch holds constant from its
    #: seed through its rest terminal while the cup translates freely —
    #: ``unified_cycle.CycleGoals.fixed_tilt`` unchanged (the human_catch
    #: pre-tilt, IDEA-16).  The seed must already rest AT it (the pre-tilted
    #: wait REST); the rest site is the cup's own, NOT a held-axis point.
    #: ``None`` changes nothing.  Excludes ``hold_tilt``, ``receive_tilt``
    #: and ``then_throw``.
    fixed_tilt: Optional[Tuple[float, float]] = None
    #: The fraction of the default Banking this STANDALONE catch plans with,
    #: in ``[0, 1]`` -- ``unified_cycle.CycleGoals.banking_scale`` unchanged
    #: (IDEA-32: the human Catch's Banking ladder re-plans a refused Catch at
    #: a lower rung, ``human_catch.walk_banking_ladder``).  ``1.0`` (the
    #: default) is every catch planned before it, bit for bit.  On the
    #: InstallSegment wire since FEAT-74 P6 (``banking_scale_set`` /
    #: ``banking_scale``; the flag false decodes as 1.0).
    #: Excludes ``then_throw`` (the folded STEADY + SETTLE tail is not scaled).
    banking_scale: float = 1.0
    #: The SETTLE tail (s) of the carried release, overriding
    #: ``SegmentConfig.rest_tail_s`` for THIS Segment only (the joined
    #: ``human_exchange`` Throw, 2026-12-13: its ~10 deg release Tilt needs a
    #: 0.40 s un-tilt to stay admissible, while every Columns plan keeps the
    #: global 0.30 s).  ``None`` (the default) is every catch planned before
    #: it, bit for bit.  On the InstallSegment wire as ``rest_tail_s_set`` /
    #: ``rest_tail_s``.  Requires ``then_throw`` (a standalone LANDING's tail
    #: is not a release's un-tilt), and lies in
    #: ``[REST_TAIL_MIN_S, REST_TAIL_MAX_S]``.
    rest_tail_s: Optional[float] = None
    #: I-EXCH-3 (ACCEPTED by the owner 2026-12-13,
    #: unflown): plan BOTH windows of this carried release (the STEADY and
    #: its SETTLE tail) with the cup lateral jerk box widened by the release
    #: lever, ``max_jerk_xy + tan(theta_rel) * max_jerk_z``
    #: (:func:`lever_box_cup_cfg`).  Set ONLY by
    #: ``executor.joined_exchange_terminal`` (the joined exchange Throw).
    #: ``False`` (the default) is every catch planned before it, bit for
    #: bit.  On the InstallSegment wire as ``lateral_lever_box``.  Requires
    #: ``then_throw`` (the lever is the release's).
    lateral_lever_box: bool = False
    #: I-EXCH-4 (2026-12-13, the joined upgrade): the install itself is THE
    #: admissibility verdict -- ``executor.install_segment`` refuses the plan
    #: it just solved with :data:`~jugglebot.motion.skills.executor.MARGIN`
    #: (record untouched, nothing spliced) unless ``admissible.margin`` of
    #: THAT plan is >= 0, so the plan that is checked is the plan that is
    #: installed (one solve, one instant).  Set ONLY by
    #: ``SkillExecutor.upgrade_live_catch`` (the joined exchange upgrade);
    #: ``False`` (the default) is every catch planned before it, bit for
    #: bit.  On the InstallSegment wire as ``require_margin``.
    require_margin: bool = False

    def __post_init__(self):
        object.__setattr__(self, 'landing_mm', _vec3(self.landing_mm, 'landing_mm'))
        if self.lateral_lever_box and self.then_throw is None:
            raise ValueError('lateral_lever_box is the carried release\'s '
                             'lever: it needs then_throw')
        if self.rest_tail_s is not None:
            tail = float(self.rest_tail_s)
            if not (np.isfinite(tail)
                    and REST_TAIL_MIN_S <= tail <= REST_TAIL_MAX_S):
                raise ValueError('rest_tail_s must be in [%.2f, %.2f] s, got '
                                 '%r' % (REST_TAIL_MIN_S, REST_TAIL_MAX_S,
                                         self.rest_tail_s))
            if self.then_throw is None:
                raise ValueError('rest_tail_s is the carried release\'s SETTLE '
                                 'tail: it needs then_throw')
            object.__setattr__(self, 'rest_tail_s', tail)
        scale = float(self.banking_scale)
        if not (np.isfinite(scale) and 0.0 <= scale <= 1.0):
            raise ValueError('banking_scale must be in [0, 1], got %r'
                             % (self.banking_scale,))
        if scale != 1.0 and self.then_throw is not None:
            raise ValueError('banking_scale is a standalone catch field: it '
                             'excludes then_throw')
        if self.fixed_tilt is not None and (
                self.hold_tilt is not None or self.receive_tilt is not None
                or self.then_throw is not None):
            raise ValueError('fixed_tilt is a standalone catch\'s whole '
                             'attitude: it excludes hold_tilt, receive_tilt '
                             'and then_throw')
        object.__setattr__(self, 'landing_vel_mm_s',
                            _vec3(self.landing_vel_mm_s, 'landing_vel_mm_s'))
        object.__setattr__(self, 'rest_site_mm',
                            _vec3(self.rest_site_mm, 'rest_site_mm'))
        if not float(self.t_land_s) > 0.0:
            raise ValueError('t_land_s must be > 0, got %r' % (self.t_land_s,))
        if (self.then_throw is not None
                and not float(self.then_throw.t_release_s) > float(self.t_land_s)):
            raise ValueError(
                'the carried release (%.4f s) must come after the touch-down '
                '(%.4f s) — the ball has to be in the cup before it can be '
                'thrown' % (self.then_throw.t_release_s, self.t_land_s))


@dataclasses.dataclass(frozen=True)
class RestTerminal:
    """A standalone REST: hold at ``rest_site_mm`` by ``t_rest_s``."""

    rest_site_mm: np.ndarray
    t_rest_s: float
    #: The attitude (rx, ry) rad this REST ENDS at.  ``None`` is the level rest.
    #: The two uses are the PRE-TILT (level → the receive attitude, before a BB
    #: arrival) and the DECAY (back to level, after the seat) — the FSM's
    #: choreography, which held the tilt through the catch and let it decay
    #: slowly afterwards.
    tilt: Optional[Tuple[float, float]] = None
    #: Whether the cup is holding a ball through this REST — C-CUP-2's contact
    #: window (``plans/active/cup-contact-contract.md``).  **Defaults to True**,
    #: because the clause is "a ball is OR MAY BE in the cup" and a REST is where
    #: the machine sits with one: an attempt's opening REST holds the ball it is
    #: about to throw and its closing REST holds the one it just caught.  The
    #: caller says False only for a REST it KNOWS is empty — notably one seeded
    #: from a release, where the cup is still decelerating out of its own throw
    #: and cannot seat anything (that seed is refused
    #: ``CUP_CONTACT_ACC`` at knot 0 rather than silently planned as a carry).
    holds_ball: bool = True
    #: I-LEVEL-4 (2026-12-06): level this REST at the Site it ENDS at, not at
    #: its seed.  Set only by ``human_catch``'s opening, return and re-seat
    #: RESTs (``Skill.rest_frame_at_site``, on the wire as
    #: ``rest_frame_at_site``).  False is every other REST, bit for bit.
    frame_at_site: bool = False
    #: The frame ``frame_at_site`` asks for, as ``(levelling_correction,
    #: levelling_source)``: built by the node that owns the tilt map
    #: (``trajectory_node._rest_site_frame``), never by a caller.  ``None``
    #: (no levelling here, or the flag unset) leaves the seed's frame alone;
    #: :func:`executor._site_frame_seed` applies it.
    site_frame: Optional[tuple] = None

    def __post_init__(self):
        object.__setattr__(self, 'rest_site_mm',
                            _vec3(self.rest_site_mm, 'rest_site_mm'))
        if not float(self.t_rest_s) > 0.0:
            raise ValueError('t_rest_s must be > 0, got %r' % (self.t_rest_s,))


@dataclasses.dataclass(frozen=True)
class SegmentConfig:
    """The knobs a segment build needs beyond the terminal itself."""

    rest_tail_s: float = REST_TAIL_S
    #: How long the platform holds still before the SETTLE tail starts translating
    #: back toward ``rest_site_mm`` — see
    #: :data:`~jugglebot.motion.unified_cycle.POST_RELEASE_HOLD_S` for the
    #: 2026-09-27 measurement that sets it (the ball separates 20-40 ms after the
    #: planned release; the tail used to be translating the platform by then).
    #: The value is defined there because the splice guard needs the same number.
    post_release_hold_s: float = uc.POST_RELEASE_HOLD_S
    #: How long before every release the platform stops translating (the cup
    #: rides the stroke along the launch line only) — see
    #: :data:`~jugglebot.motion.unified_cycle.PRE_RELEASE_HOLD_S` for the R4
    #: measurement (the hop's +x overshoot was the platform still moving at
    #: +70..+100 mm/s when the ball left).  ``0`` turns it off, bit for bit
    #: (``trajectory_node`` parameter ``pre_release_hold_s``; default 0 since 2026-10-31).
    pre_release_hold_s: float = uc.PRE_RELEASE_HOLD_S
    #: Which formulation solves the folded STEADY window (a CATCH carrying its
    #: throw): ``unified_cycle.PLANNER_LEVEL`` (the shipped planner) or
    #: ``PLANNER_POSE`` (two-ball-oval P3: prescribed tilt, leg-jerk objective,
    #: C-CUP-4 rows).  Default from ``hardware_config.yaml``
    #: ``trajectory_op.planner_mode``.  Only :func:`_plan_catch_throw` reads
    #: it — every other segment shape is the level program in both modes.  The
    #: LIVE value is skill_node's ``planner_mode`` parameter, carried on every
    #: ``InstallSegment`` request (the same parameter drives the nomination and the online check; until
    #: 2026-11-06 it also selected the Admissible box cell); this field
    #: is what the emitter plans with when a request carries none.
    planner_mode: str = uc.PLANNER_MODE_DEFAULT
    #: carry-ring-zvd P1c (FEAT-32): the pose planner's ZVD ring rows
    #: (``cup_cycle.PoseConfig.carry_zvd``).  ``None`` = plan with
    #: ``PoseConfig()``'s own default (``trajectory_op.carry_zvd``); a bool
    #: overrides it through ``CycleGoals.pose_cfg``.  Like ``planner_mode`` the
    #: LIVE value is skill_node's ``carry_zvd`` parameter, carried on every
    #: ``InstallSegment`` request (until 2026-11-06 also stamped on the Admissible box cell); this
    #: field is what the emitter plans with when a request carries none.
    #: Inert in level mode and for every segment but :func:`_plan_catch_throw`.
    carry_zvd: Optional[bool] = None
    #: The Hand's release shape (C-HAND-5): ``True`` = the stepped release
    #: (acceleration steps down at the release knot, the next window starts
    #: from the brake seed), ``False`` = the continuous release (the release
    #: rows pin the cup to free fall, flown through 2026-11-01).  ``None`` =
    #: :data:`~jugglebot.motion.unified_cycle.RELEASE_ACC_STEP`, read at plan
    #: time.  The LIVE value is ``trajectory_node``'s ``release_acc_step``
    #: parameter; a splice never mixes shapes with the plan it splices into
    #: (:func:`~jugglebot.motion.skills.executor.release_shape_splice_refusal`).
    release_acc_step: Optional[bool] = None


def release_acc_step_of(cfg: Optional['SegmentConfig']) -> bool:
    """The release shape ``cfg`` plans with (C-HAND-5): its own
    ``release_acc_step``, else the module default."""
    flag = None if cfg is None else cfg.release_acc_step
    return bool(uc.RELEASE_ACC_STEP if flag is None else flag)


def _cup_cfg(cfg: SegmentConfig):
    """The ``CupCycleConfig`` every window of a segment plans with: the
    production box at ``cfg``'s release shape -- ONE config per segment, so a
    release's launch rows and the brake tail after it share a shape."""
    return uc.build_cup_config(release_acc_step=release_acc_step_of(cfg))


#: g (mm/s^2), magazine_throw's / the ballistic model's value.
_G_MM_S2 = float(-1000.0 * cc.GRAVITY[2])


def release_tan_tilt(site_mm, target_mm, flight_s: float) -> float:
    """``tan`` of the release Tilt of the Throw from ``site_mm`` to
    ``target_mm`` in ``flight_s``: the take-off velocity's horizontal over
    vertical component (the Cup axis lies along it at a TILT_PIN release).
    ``0`` for a vertical Throw; raises ``ValueError`` for a take-off that
    does not rise."""
    site = np.asarray(site_mm, dtype=float).reshape(3)
    tgt = np.asarray(target_mm, dtype=float).reshape(3)
    fl = float(flight_s)
    v = (tgt - site) / fl
    vz = float(v[2] + 0.5 * _G_MM_S2 * fl)
    if not (np.isfinite(vz) and vz > 0.0):
        raise ValueError('the release take-off does not rise (vz %r)' % vz)
    return float(np.hypot(v[0], v[1])) / vz


def lever_box_cup_cfg(cup_cfg, tt: 'ThrowAfterCatch'):
    """I-EXCH-3 (ACCEPTED by the owner 2026-12-13, unflown): the
    ``CupCycleConfig`` of a joined exchange Throw's two windows, the cup
    lateral jerk box widened by the release lever:
    ``max_jerk_xy + tan(theta_rel) * max_jerk_z``.

    WHY: ``max_jerk_xy`` (300 m/s^3) is a MODEL bound on Platform
    translation (cup_cycle boxes ``j_e``'s xy because lateral cup motion is
    the Legs).  Under a release Tilt ``theta_rel`` the Hand stroke runs
    along the tilted Cup axis, so its own sideways component,
    ``tan(theta_rel) * j_axial``, appears as cup xy jerk and is charged
    against that box although the Platform does not make that motion; at
    the continuous release (acc pinned to ``g`` at the release knot) the
    stroke's ramps through the release are jerk, and the 300 box caps the
    stroke at ``300 / tan(theta)`` (about 1700 m/s^3 at 10 deg against the
    slider's 6000).  The widening credits exactly the largest sideways
    component the stroke can have (``max_jerk_z`` is the stroke's own
    box).  The Legs and the Hand are still gated at the live Sitting limits
    by ``validate_cycle``, unchanged: this moves no Sitting limit, margin
    or Guard.  Every other Segment plans with :func:`_cup_cfg` unchanged."""
    lam = release_tan_tilt(tt.site_mm, tt.target_mm, tt.flight_s)
    return dataclasses.replace(
        cup_cfg, max_jerk_xy=float(cup_cfg.max_jerk_xy)
        + lam * float(cup_cfg.max_jerk_z))


@dataclasses.dataclass(frozen=True)
class Segment:
    """A rest-terminal ``CyclePlan`` plus the facts the executor needs off it.

    ``splice_k`` is the knot on the ACTIVE (already-installed) plan this
    segment replaces from; :func:`plan_segment` always returns 0 (a freshly
    built segment has not been spliced against an installed plan yet — that is
    the executor's job, against the live plan it is holding).
    """

    kind: str
    plan: CyclePlan
    meta: uc.CycleMeta
    splice_k: int
    #: Release/catch instant on the SEGMENT clock; ``None`` for REST.
    event_t_s: Optional[float]
    takeoff_vel_mm_s: Optional[np.ndarray]
    rest_site_mm: np.ndarray
    #: A CATCH-with-throw's RELEASE instant on the segment clock (its
    #: ``event_t_s`` is the touch-down — a segment with two events needs both
    #: named).  ``None`` for every other shape, including a standalone CATCH.
    release_t_s: Optional[float] = None
    #: The QP working set from the segment's own solve, to hand to the next
    #: ``plan_segment`` call as its ``warm_start`` (owner decision: carried on
    #: the ``Segment``, no cache).
    warm_start: Optional['cc.SolverState'] = None
    #: The post-release state of THIS segment's release knot (``unified_cycle.
    #: release_state_from_meta`` on the un-extended window), for a segment that
    #: releases a ball; ``None`` otherwise.  THE ONE release seed a chained
    #: certification may plan the next segment from.  Recorded here because the
    #: extended ``plan``/``meta`` can no longer answer that question (the
    #: release is not the terminal knot once the SETTLE tail is on), and the
    #: alternative — a second, raw solve of "the same window" in the caller —
    #: silently omitted the pre-release hold, the settle site and the hold
    #: knots in four copies of the (retired) ``tools/admissible_sweep.py``
    #: (2026-09-30: every chained box cell since the hold landed was seeded from a launch the
    #: machine does not fly, and one copy crashed the hop sweep on a seed the
    #: production solve had accepted).
    release_state: Optional[uc.CycleState] = None


def receive_hold_tilt(landing_vel_mm_s) -> Tuple[float, float]:
    """The attitude a CATCH holds for an arrival of ``landing_vel_mm_s``.

    ``tilt_geometry.tilt_to_receive``, clamped at its 12° ceiling — the cup's
    up-axis anti-parallel to the arrival, so the ball drops STRAIGHT DOWN the cup
    axis instead of skidding across the rim.  The ONE place the reload's tilt is
    derived, so the schedule, the segment and the QP cannot each pick their own.
    Past the clamp the arrival is only partly nulled and the residual is in-cup
    skid, which the FSM accepted and caught through.
    """
    rx, ry = tg.tilt_to_receive(np.asarray(landing_vel_mm_s, dtype=float).reshape(3))
    return (float(rx), float(ry))


def hold_axis_site(landing_mm, hold_tilt, z_mm: float) -> np.ndarray:
    """Where the cup opening is at height ``z_mm`` on the HELD axis line.

    A held-attitude catch moves the cup along one line — the axis through the
    touch-down — so every other site the segment names (its rest, and the
    pre-tilt REST that seeds it) is a point ON that line, not one under the
    landing point.  ``xy = landing_xy + κ·(z − landing_z)`` with
    ``κ = axis_xy / axis_z``: at the 12° ceiling that is 0.213 mm of lateral
    per mm of height.  The QP refuses (``CATCH_AXIS``) a REST/settle site off
    this line rather than absorbing it, because the slaved lateral channel would
    carry the offset straight into the seat.  A SEED off the line is different
    since 2026-10-19 (I-CATCH-6): the reload/feed CATCH translates onto the
    refined line inside its own window (``cup_cycle`` capture move), so the
    pre-tilt REST that seeds it may sit on the announced line while the catch
    is aimed at a tracker-refined one.
    """
    land = _vec3(landing_mm, 'landing_mm')
    axis = tg.cup_axis(float(hold_tilt[0]), float(hold_tilt[1]))
    kappa = axis[:2] / axis[2]
    dz = float(z_mm) - float(land[2])
    return np.array([land[0] + kappa[0] * dz, land[1] + kappa[1] * dz,
                     float(z_mm)])


#: The yaml default of the live ``carry_zvd`` switch (``trajectory_op.carry_zvd``);
#: skill_node's parameter (and, until 2026-11-06, the executor's box selection) starts from it.
CARRY_ZVD_DEFAULT = bool(hw.JB_TRAJ_CARRY_ZVD)


def _pose_cfg(cfg: 'SegmentConfig'):
    """``CycleGoals.pose_cfg`` for ``cfg``: ``None`` (the planner's own
    ``PoseConfig()``) unless ``cfg.carry_zvd`` overrides the flag -- the ONE
    place a segment turns the switch into a planner config."""
    if cfg.carry_zvd is None:
        return None
    return dataclasses.replace(cc.PoseConfig(), carry_zvd=bool(cfg.carry_zvd))


def _planner_mode(cfg: 'SegmentConfig') -> str:
    """``cfg.planner_mode`` validated against ``unified_cycle.PLANNER_MODES`` —
    the ONE place a segment reads it, so a typo refuses here by name rather
    than planning the level program under a label the nomination never planned
    with (until 2026-11-06: the box was never swept for)."""
    mode = str(cfg.planner_mode)
    if mode not in uc.PLANNER_MODES:
        raise ValueError('SegmentConfig.planner_mode must be one of %r, got %r'
                         % (uc.PLANNER_MODES, cfg.planner_mode))
    return mode


def plan_segment(kind: str, seed: uc.CycleState, terminal, cfg: SegmentConfig,
                  limits, geom, *, warm_start=None) -> Segment:
    """Plan one skill into a rest-terminal :class:`Segment`.

    ``terminal`` is a :class:`ThrowTerminal` / :class:`CatchTerminal` /
    :class:`RestTerminal` matching ``kind``. Refusals from the underlying chain
    (``unified_cycle.CycleInfeasible``) propagate UNCHANGED — the layer's own
    code is the refusal, so nothing here wraps or re-codes it.
    """
    if kind == THROW:
        return _plan_throw(seed, terminal, cfg, limits, geom, warm_start)
    if kind == CATCH:
        return _plan_catch(seed, terminal, cfg, limits, geom, warm_start)
    if kind == REST:
        return _plan_rest(seed, terminal, cfg, limits, geom, warm_start)
    raise ValueError('unknown skill kind %r (expected one of %s)'
                      % (kind, KINDS))


def _plan_throw(seed, terminal: ThrowTerminal, cfg: SegmentConfig,
                 limits, geom, warm_start) -> Segment:
    # The REST site of a THROW is its own site at REST_CUP_Z (unified_cycle's
    # settle clamp) — same xy the ball just left from.
    rest_mm = np.array([terminal.site_mm[0], terminal.site_mm[1],
                        uc.SETTLE_CUP_Z_MM])
    goals_a = uc.CycleGoals(period_s=terminal.t_release_s,
                            throw_site_mm=terminal.site_mm,
                            throw_target_mm=terminal.target_mm,
                            flight_s=terminal.flight_s,
                            settle_site_mm=rest_mm,
                            pre_release_hold_knots=_pre_hold_knots(cfg))
    plan_a, meta_a = uc.plan_launch(goals_a, seed, limits, geom,
                                    warm_start=warm_start,
                                    cup_cfg=_cup_cfg(cfg))
    seed_b = uc.release_state_from_meta(meta_a, plan_a)
    # The tail opens at the release: the ball has LEFT, so no contact window
    # (``CycleGoals.holds_ball`` defaults False).  The LAUNCH half carries one
    # from knot 0 to the knot before its release, set by kind in
    # ``unified_cycle.plan_cycle``.
    goals_b = uc.CycleGoals(period_s=cfg.rest_tail_s, settle_site_mm=rest_mm,
                            hold_platform_knots=_hold_knots(cfg, seed_b))
    plan_b, meta_b = uc.plan_settle(goals_b, seed_b, limits, geom,
                                  cup_cfg=_cup_cfg(cfg))
    plan, meta = uc.extend(plan_a, meta_a, plan_b, meta_b, limits, geom)
    return Segment(kind=THROW, plan=plan, meta=meta, splice_k=0,
                   event_t_s=meta.t_release_s,
                   takeoff_vel_mm_s=meta.release_vel_mm_s,
                   rest_site_mm=rest_mm, warm_start=meta.warm_start,
                   release_state=seed_b)


def _plan_catch(seed, terminal: CatchTerminal, cfg: SegmentConfig,
                 limits, geom, warm_start) -> Segment:
    if terminal.then_throw is not None:
        return _plan_catch_throw(seed, terminal, cfg, limits, geom, warm_start)
    goals = uc.CycleGoals(period_s=terminal.t_land_s + cfg.rest_tail_s,
                          catch_site_mm=terminal.landing_mm,
                          catch_vel_mm_s=terminal.landing_vel_mm_s,
                          catch_t_s=terminal.t_land_s,
                          settle_site_mm=terminal.rest_site_mm,
                          hold_tilt=terminal.hold_tilt,
                          receive_tilt=terminal.receive_tilt,
                          fixed_tilt=terminal.fixed_tilt,
                          banking_scale=float(terminal.banking_scale),
                          hold_platform_knots=_hold_knots(cfg, seed))
    plan, meta = uc.plan_landing(goals, seed, limits, geom,
                                 warm_start=warm_start, cup_cfg=_cup_cfg(cfg))
    return Segment(kind=CATCH, plan=plan, meta=meta, splice_k=0,
                   event_t_s=meta.t_catch_s, takeoff_vel_mm_s=None,
                   rest_site_mm=terminal.rest_site_mm, warm_start=meta.warm_start)


def _plan_catch_throw(seed, terminal: CatchTerminal, cfg: SegmentConfig,
                       limits, geom, warm_start) -> Segment:
    """A CATCH that carries the next same-site throw: ONE STEADY window (the
    touch-down and the release solved together) plus the same SETTLE tail
    ``_plan_throw`` uses — still rest-terminal, like every other segment."""
    tt = terminal.then_throw
    # I-EXCH-3: ONE cup config for both windows; the release-lever box only
    # when the terminal says so (the joined exchange Throw), else _cup_cfg
    # exactly as before the field existed
    cup_cfg = _cup_cfg(cfg)
    if getattr(terminal, 'lateral_lever_box', False):
        cup_cfg = lever_box_cup_cfg(cup_cfg, tt)
    goals_a = uc.CycleGoals(period_s=tt.t_release_s,
                            throw_site_mm=tt.site_mm,
                            throw_target_mm=tt.target_mm,
                            flight_s=tt.flight_s,
                            catch_site_mm=terminal.landing_mm,
                            catch_vel_mm_s=terminal.landing_vel_mm_s,
                            catch_t_s=terminal.t_land_s,
                            hold_tilt=terminal.hold_tilt,
                            receive_tilt=terminal.receive_tilt,
                            hold_platform_knots=_hold_knots(cfg, seed),
                            pre_release_hold_knots=_pre_hold_knots(cfg),
                            planner_mode=_planner_mode(cfg),
                            pose_cfg=_pose_cfg(cfg))
    plan_a, meta_a = uc.plan_steady(goals_a, seed, limits, geom,
                                    warm_start=warm_start,
                                    cup_cfg=cup_cfg)
    seed_b = uc.release_state_from_meta(meta_a, plan_a)
    # The per-request tail (the joined human_exchange Throw) or the config's:
    # ``None`` reads ``cfg.rest_tail_s`` exactly as before the field existed.
    tail_s = (cfg.rest_tail_s if terminal.rest_tail_s is None
              else float(terminal.rest_tail_s))
    goals_b = uc.CycleGoals(period_s=tail_s,
                            settle_site_mm=terminal.rest_site_mm,
                            hold_platform_knots=_hold_knots(cfg, seed_b))
    plan_b, meta_b = uc.plan_settle(goals_b, seed_b, limits, geom,
                                  cup_cfg=cup_cfg)
    plan, meta = uc.extend(plan_a, meta_a, plan_b, meta_b, limits, geom)
    return Segment(kind=CATCH, plan=plan, meta=meta, splice_k=0,
                   event_t_s=meta.t_catch_s,
                   takeoff_vel_mm_s=meta.release_vel_mm_s,
                   rest_site_mm=terminal.rest_site_mm,
                   release_t_s=meta.t_release_s, warm_start=meta.warm_start,
                   release_state=seed_b)


def _plan_rest(seed, terminal: RestTerminal, cfg: SegmentConfig,
                limits, geom, warm_start) -> Segment:
    goals = uc.CycleGoals(period_s=terminal.t_rest_s,
                          settle_site_mm=terminal.rest_site_mm,
                          rest_tilt=terminal.tilt,
                          # The terminal's declaration is an UPPER bound: a
                          # seed that says a release just happened says the ball
                          # LEFT, and the two cannot both be true at knot 0.
                          # (Not kinematic inference — `post_release` is the
                          # caller's own explicit statement about the ball.)
                          holds_ball=(bool(terminal.holds_ball)
                                      and not bool(seed.post_release)),
                          hold_platform_knots=_hold_knots(cfg, seed))
    plan, meta = uc.plan_settle(goals, seed, limits, geom,
                                warm_start=warm_start, cup_cfg=_cup_cfg(cfg))
    return Segment(kind=REST, plan=plan, meta=meta, splice_k=0,
                   event_t_s=None, takeoff_vel_mm_s=None,
                   rest_site_mm=terminal.rest_site_mm, warm_start=meta.warm_start)
