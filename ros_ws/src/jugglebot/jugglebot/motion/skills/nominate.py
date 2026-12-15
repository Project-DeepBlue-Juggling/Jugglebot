"""Nomination-time admissibility check (learner-generalisation P3b, owner D8).

A NOMINATION answers, before anything moves: "can this Pattern configuration
be flown at these Sitting limits with the margin (10 % on Leg velocity and jerk, 6 % on Leg acceleration)?"  :func:`nominate`
builds the same ``Pattern`` / ``OneBallPattern`` skill_node builds
(:func:`build_pattern`), compiles a SHORT Schedule from it with a dummy ``t0``,
and plans EVERY nominal Segment (``schedule.nominal_segments``) with the REAL
planner and gate (``segments.plan_segment``) at each rung of the
commanded-flight ladder (:data:`RUNGS`).  The SHORT Schedule ignores the
operator's Throw count: :func:`short_n_throws` is the launch plus two periods
of the Site cycle, five Throws for Columns and the hop, three for the
self-throw and the oval, enough for every steady Segment shape to appear
seeded from a carried release.  REST Segments are counted, not gated (bend 7).  It is a pure function of configuration, limits, geometry and
planner config: no live state, no ROS.  It reports every refusal at once
(:meth:`NominationReport.lines`) and, when refused, names the nearest viable
configuration on the operator's own grid (:data:`SEARCH_STEPS` steps of
:data:`APEX_STEP_M` / :data:`SEPARATION_STEP_MM` / :data:`DWELL_STEP_S`).

A verdict's ``margin`` is ``admissible.margin`` (headroom against
``MARGIN_FRAC`` x the leg velocity and jerk limits and ``MARGIN_FRAC_ACC`` x
the leg acceleration limit); on a Throw or a carried Throw the planned
takeoff is also judged by ``throw_envelope.evaluate`` (C-HAND-3).

What a nomination does NOT see
------------------------------
* the live feed arrival: Ball Butler's real ball, and any ball in flight
  before ``t0``, is replaced by a synthesis (bend 1 below);
* Ball Butler's position: ``columns_turned`` takes the fed Site from
  :attr:`NominationConfig.feed_site` (the straight-pair rule), not from the
  live geometry skill_node uses;
* the Hand beyond its refusal codes: the margin is LEG-only, a Hand limit
  shows only when the planner refuses with ``HAND_LIMIT_*``;
* the Learner: every Throw is commanded at the identity (``u = y_d``), moved
  only by the rung's flight fraction.

Accepted bends (``logbook/2026-11-06-learner-generalisation-p3b-nomination-check.md``)
-----------------------------------------------------------------------------------
1. **Phantom synthesis for a ball in flight before t0.** ``compile_columns``'
   first CATCH has no producing Throw and no landing prior under a dummy-t0
   compile.  Reporting it NOT_NOMINATED would leave every later Columns
   Segment NOT_PLANNED, so the walker uses the executor's phantom synthesis
   (identity self-toss at that Site at the ball's own pattern flight) and says
   so in the verdict's message.
2. **PROXY seeds and their taint.** A Segment whose seed producer was refused
   is still planned, so every refusal shows at once: from the last good
   release of the same shape if there is one, else from the producer's own
   release if it planned and was refused only on MARGIN, else from a PROXY
   (the sweep's seed: a Throw from rest at the producer's release Site at the
   identity command and nominal flight).  Such verdicts say so in ``seed``,
   and every descendant is tainted; a PROXY never makes a refused
   configuration viable (the refusal that forced it stands).
3. **Rung-identical refusals share a line** (same Segment, code, leg and
   margin to 1e-3): ``rungs -20/+0/+10 %``.
4. **Stop and Holding start Throws fly at the nominal flight on every rung**: the
   executor sends ``u = y_d`` for a ``shadow_landing`` / ``entry_hop`` Throw,
   so the rung never moves them.
5. **Envelope on carried Throws too**, not only on THROW Skills (the P3a
   resolver judges both).
6. **Workspace half-extent 0 in the separation search**
   (:data:`WORKSPACE_HALF_EXTENT_MM`): a trial separation is viable only if
   every Site's ``|xy|`` is inside ``CupCycleConfig().workspace_xy_m``; a
   30 mm authority half-extent would refuse the GUI's 250 mm hop default.
7. **REST is counted, not gated**: every REST in these Schedules is a
   rest-terminal settle planned from rest or a rest-terminal catch, and the
   opening REST starts from the live Hand, which a nomination does not have.

Segment clock: a seeded Segment's origin is its producer's release instant;
from rest it is ``t_abs_s - window_s`` (``plan_columns_first_cycle``'s rule).
Times go onto the Segment clock through ``executor._terminal_on_segment_clock``.

The incoming ball of every CATCH arrives ballistically from its producer's
NOMINAL release (pattern apex, identity command): only the CARRIED Throw's
commanded flight moves with the rung (the sweep's rule).

Python 3.8; no ROS imports (the ``motion/`` rule).
"""
from __future__ import annotations

import collections
import dataclasses
import math
import inspect
import time
from types import SimpleNamespace
from typing import Dict, List, Optional, Tuple

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.trajectory import ballistics_bc as bal
from jugglebot.motion.trajectory import cup_cycle as cc
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import throw_envelope
from jugglebot.motion.trajectory.limits import TrajectoryLimits
from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import magazine_throw as mt
from jugglebot.motion.skills import schedule as sc
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import sites as st
from jugglebot.motion.skills.executor import (CATCH_OUTWARD_AUTHORITY_MAX_MM,
                                              LAUNCH_LATERAL_AUTHORITY_MM,
                                              SkillExecutor, _previous_release,
                                              _terminal_on_segment_clock,
                                              release_site_of)

THROW, CATCH, REST = sc.THROW, sc.CATCH, sc.REST

# ── seeds and limits (moved here from the retired admissible sweep) ────────────


def rest_state(cup_mm) -> uc.CycleState:
    """A plan seed at rest at ``cup_mm`` -- identical construction to
    ``tests/motion/test_skills_segments.py::_rest_state`` and
    ``tools/probes/skills_sizing_sweep.py::_rest_state``.  Moved here from the
    retired ``tools/admissible_sweep.py`` (2026-11-06)."""
    rcfg = cr.RealizeConfig()
    slider_mm = float(cup_mm[2]) - rcfg.cup_z_base_mm
    rev = ((slider_mm - rcfg.slider_rev_zero_mm) / 1000.0) * cr.HAND_REV_PER_M
    pose = np.array([cup_mm[0], cup_mm[1], rcfg.active_z_mm, 0.0, 0.0, 0.0])
    return uc.CycleState.at_rest(pose, rev, rcfg)


def sitting_limits(leg_vel, leg_acc, leg_jerk, hand_acc) -> TrajectoryLimits:
    """The planner's limits at a Sitting's leg vel / acc / jerk and Hand acc.
    Moved here from the retired ``tools/admissible_sweep.py``
    (2026-11-06)."""
    return TrajectoryLimits.from_config(hw).with_sitting_limits(
        leg_vel_mmps=float(leg_vel), leg_acc_mmps2=float(leg_acc),
        leg_jerk_mmps3=float(leg_jerk), hand_acc_rps2=float(hand_acc))


def default_limits() -> TrajectoryLimits:
    """:func:`sitting_limits` at the generated launch constants."""
    return sitting_limits(hw.JB_TRAJ_LEG_VEL_LIMIT_MMPS,
                          hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2,
                          hw.JB_TRAJ_LEG_JERK_LIMIT_MMPS3,
                          hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2)


# ── constants ────────────────────────────────────────────────────────────────

#: The commanded-flight ladder's two edges and its centre.  ORIGIN:
#: the retired ``tools/admissible_sweep.py`` ``SINGLE_APEX_FLIGHT_FRAC`` =
#: (-0.20 .. +0.10), the ladder the Admissible box was swept on; a nomination plans its edges and
#: the nominal (the margin is smooth between them, logbook 2026-11-04).
RUNGS = (-0.20, 0.0, 0.10)

#: Patterns a nomination plans: skill_node ``_PATTERNS`` minus the two below.
NOMINATED_PATTERNS = ('self_toss', 'hop', 'columns', 'columns_1ball',
                      'columns_1ball_fed', 'columns_turned', 'columns_highlow',
                      'oval_1ball', 'oval_1ball_fed', 'polygon_walk',
                      'centre_orbit', 'columns_rotating', 'human_catch',
                      'human_exchange')
#: PWAY-11 P2 U5b: the Pattern whose nomination is ONE nominal CATCH, not a
#: Site cycle (:func:`build_pattern` / :func:`compile_schedule`): a Ball
#: thrown by a person arrives VERTICALLY at the wait Site at the policy's
#: nominal arrival (D9, ``HumanCatchPolicy.nominal_apex_m``, a PROPOSED owner
#: value: 1.9 m absolute, 1.07 m above the Catch plane, 4.58 m/s) with the
#: LATEST lead the policy still plans from (``first_lead_s``, D3, PROPOSED
#: 0.55 s: the hardest window an admitted event can have).  Zero displacement:
#: the Landing is the wait Site, so what is judged is the Hand's catch (the
#: runway to a 4.58 m/s arrival and the match speed), not the reach (the P2
#: reach table).  Search (apex / separation / dwell) does not apply: none of
#: those fields enters this plan; the operator's knobs are the
#: ``human_catch_*`` node parameters.
HUMAN_CATCH = 'human_catch'
#: PWAY-11 P4: ``human_catch``'s nominal CATCH plus the Throw back
#: (:func:`walk_exchange`): the stand-still MAGAZINE planned from the wait
#: Site W and from the four Cup-box corners (every Catch rest the policy can
#: leave the Platform at) to the default Partner point, refused by name if
#: any fails or the point / Apex is out of bounds (I-ADMIT-2, I-EXCH-1).
#: Level only: a held Tilt is a ``COMPILE`` refusal.
HUMAN_EXCHANGE = 'human_exchange'
HUMAN_PATTERNS = (HUMAN_CATCH, HUMAN_EXCHANGE)
#: skill_node's ``_DISPATCH_LOOKAHEAD_S`` (``1 / _TICK_HZ + JB_TRAJ_KNOT_DT_S``,
#: 40 Hz); a test pins the two together.
HUMAN_CATCH_DISPATCH_LEAD_S = 1.0 / 40.0 + float(hw.JB_TRAJ_KNOT_DT_S)
_HC_DEFAULTS = {n: p.default for n, p in
                inspect.signature(hcp.HumanCatchPolicy).parameters.items()}
#: The refusal of a nomination that walked no non-REST Segment.
NOTHING_TO_PLAN = 'NOT_NOMINATED: nothing to plan'
#: Patterns refused ``NOT_NOMINATED`` by name, with the reason.
NOT_NOMINATED_PATTERNS = {'magazine': 'formulaic (a MAGAZINE throw from rest)',
                          'reload': 'needs a live landing (Ball Butler)'}

_ONE_PERIOD_PATTERNS = ('self_toss', 'oval_1ball', 'oval_1ball_fed')
COLUMNS_FED = ('columns', 'columns_turned', 'columns_highlow',
                'columns_1ball_fed', 'centre_orbit', 'columns_rotating')

#: BUG-80: the Patterns a commanded landing offset (skill_node params
#: ``landing_offset_x_mm`` / ``landing_offset_y_mm``) applies to. Only the
#: one-Site self-toss: the check it serves is a Throw from rest, and a hop or
#: oval Throw is cross-Site. Every other Pattern, the two-ball ones included,
#: REFUSES a non-zero offset by name (:func:`landing_offset_refusal`) rather
#: than flying without it: a goal that ignored the parameter would look like
#: the offset experiment while being an ordinary Attempt.
#:
#: Only the FIRST Throw of a goal flies the offset's Tilt. A same-Site fold
#: releases at the caught xy (``executor._fold_release_mm``) and aims at the
#: commanded target plus the fly-back (``executor._aim_target_mm``), so from
#: Throw 2 on the release is about Site + d, the aim about Site + d, and the
#: net displacement is d * (1 - 1/g): 0.40 mrad at g = 1.08 and d = 20 mm
#: against 5.04 mrad from rest at Apex 1.0. The from-rest check is therefore
#: single-Throw goals (``num_cycles: 1``) with the parameter set between them.
#: Alternating signs inside one goal would be a fold, the thing it excludes.
LANDING_OFFSET_PATTERNS = ('self_toss',)

#: skill_node's self-toss Site (``_DEFAULT_SITE_NAME`` / ``_DEFAULT_SITE_X_MM``
#: / ``_DEFAULT_SITE_Y_MM``), the site the self-toss pin compares against.
SELF_TOSS_SITE_NAME = 'P1'
SELF_TOSS_SITE_XY_MM = (-50.0, 0.0)

#: Nearest-viable search (``motion/skills/INVARIANTS.md`` I-ADMIT-2;
#: ``logbook/2026-11-06-learner-generalisation-p3b-nomination-check.md``):
#: a deliberate GRID, not bisection:
#: the answer must be a value the operator can type in the GUI Juggle panel,
#: the margin is smooth in each parameter (logbook 2026-11-04), and a bounded
#: number of steps bounds the cost).  One parameter at a time, outward from
#: the commanded value, first viable value wins.
SEARCH_STEPS = 4
APEX_STEP_M = 0.05          # downward; apex_m_ball2 moves with it (gap kept)
SEPARATION_STEP_MM = 25.0   # downward, never <= 0, workspace rule below
DWELL_STEP_S = 0.05         # oval: upward only; others: down and up, alternating
#: Site half-extent the separation search adds to ``|site xy|`` against
#: ``CupCycleConfig().workspace_xy_m`` (bend 6: 0, not the 30 mm authority).
WORKSPACE_HALF_EXTENT_MM = 0.0
#: Nominations kept by the module LRU (select-then-Start must not solve twice).
CACHE_SIZE = 64


# ── the configuration ────────────────────────────────────────────────────────

@dataclasses.dataclass(frozen=True)
class NominationConfig:
    """Everything a nomination depends on besides limits and geometry: the
    goal fields and the node parameters skill_node resolves at accept."""
    pattern: str
    apex_m: float
    separation_mm: float
    dwell_s: float
    #: ``columns_highlow`` only (skill_node param ``apex_m_ball2``)
    apex_m_ball2: Optional[float] = None
    #: ``columns_turned`` only (skill_node param ``columns_angle_deg``)
    angle_deg: float = 0.0
    planner_mode: str = 'pose'
    carry_zvd: bool = False
    #: None = the SHORT pattern (:func:`short_n_throws`); set only to override
    n_throws: Optional[int] = None
    #: the fed Columns Site's name (skill_node param ``columns_feed_site``;
    #: for a turned pair the name of the geometric pick, ``P1@<angle>`` or
    #: ``P2@<angle>``, or its bare ``P1`` / ``P2`` prefix)
    feed_site: str = 'P1'
    #: the self-toss Site's xy (skill_node params ``site_x_mm`` / ``site_y_mm``)
    self_toss_site_xy_mm: Tuple[float, float] = SELF_TOSS_SITE_XY_MM
    #: BUG-80: the commanded landing offset (x, y) mm, Robot frame; ``self_toss``
    #: only (:func:`landing_offset_refusal`, :func:`build_pattern`).
    landing_offset_mm: Tuple[float, float] = (0.0, 0.0)
    #: BUG-198: the Hop's outward landing bias (mm; skill_node param
    #: ``hop_outward_bias_mm``), fed two-ball Columns and rotating Columns
    #: only (:func:`build_pattern` -> ``Pattern.hop_outward_bias_m``); 0 =
    #: the Hop aimed at its Site.
    hop_outward_bias_mm: float = 0.0
    #: 't0': compile with a dummy t0 (the design).  'hop': what skill_node
    #: dispatches for a FED Columns (``compile_columns(feed=..., holding_start=
    #: True)``) with a VERTICAL identity feed at the fed Site.
    entry: str = 't0'
    #: ``polygon_walk`` only (JP-5): the Site count N (skill_node param
    #: ``polygon_n``); ``separation_mm`` is the polygon's edge.
    polygon_n: int = 4
    #: ``centre_orbit`` only (JP-14): Ball 2's Sites per lap N (skill_node
    #: param ``orbit_n``); ``separation_mm`` is the orbit's RADIUS (every cup
    #: transit, centre <-> orbit Site, is that distance).
    orbit_n: int = 8
    #: ``human_catch`` only (PWAY-11 P2 U5b): the wait Site xy, the latest
    #: planned lead (D3) and the nominal arrival's absolute Apex (D9) -- the
    #: node's ``human_catch_home_x_mm`` / ``_home_y_mm`` / ``_first_lead_s`` /
    #: ``_nominal_apex_m`` parameters; defaults are the policy's.
    hc_home_xy_mm: Tuple[float, float] = tuple(_HC_DEFAULTS['home_xy_mm'])
    hc_first_lead_s: float = _HC_DEFAULTS['first_lead_s']
    hc_nominal_apex_m: float = _HC_DEFAULTS['nominal_apex_m']
    #: ``columns_rotating`` only (JP-11, skill_node param
    #: ``columns_step_deg``): the Site pair's turn per Beat, degrees, in
    #: ``(0, 20]`` (:func:`sites.check_rotating_step`; 0 is REFUSED here, not
    #: read as plain Columns).  Last field: every positional use is unchanged.
    step_deg: float = 0.0
    #: ``human_catch`` only (FEAT-74 P3): the held Tilt, degrees off vertical,
    #: and the azimuth the Cup axis leans toward (schedule frame): the
    #: policy's ``tilt_deg`` / ``tilt_az_deg``.  0 = the level Attempt, whose
    #: nomination is unchanged.  Appended last: every positional use is
    #: unchanged.  The node fills them from ``human_catch_tilt_deg`` /
    #: ``human_catch_tilt_az_deg`` (FEAT-74 P6).
    hc_tilt_deg: float = 0.0
    hc_tilt_az_deg: float = 36.0
    #: ``human_catch`` only (FEAT-74 P6, IDEA-32): the CATCH's Banking scale,
    #: the node's ``human_catch_banking_scale``; 1.0 = today.  Inert at a
    #: Tilt.  Appended last.
    hc_banking_scale: float = 1.0
    #: FEAT-77: the Hand's release shape (C-HAND-5), the value
    #: ``trajectory_node``'s ``release_acc_step`` parameter plans with (skill_node
    #: latches it off ``trajectory/status`` at goal accept,
    #: ``SkillNode._release_acc_step``).  ``None`` = the module default
    #: (``unified_cycle.RELEASE_ACC_STEP``, read at plan time), today's
    #: nomination.  Part of :meth:`key`, so the cache never serves a report
    #: walked at the other shape.  Appended last.
    release_acc_step: Optional[bool] = None
    #: ``human_exchange`` only (PWAY-11 P4): the Throw back's owner decisions
    #: (the default Partner point, Apex, Dwell, release lead and bounds; the
    #: node's ``human_exchange_*`` parameters).  Appended last.
    hx: xc.ExchangeConfig = xc.ExchangeConfig()

    def key(self) -> tuple:
        return dataclasses.astuple(self)


def short_n_throws(pattern: str) -> int:
    """The SHORT pattern a nomination compiles: the launch plus two full
    periods of the Site cycle, so every steady Segment shape appears seeded
    from a CARRIED release, not only from the launch.  Two Throws per period
    for Columns / hop (-> 5; Columns' 5th Throw is the Stop, carried by a
    steady catch; the standalone last CATCH and the REST follow), one for
    self-toss / oval (-> 3)."""
    per = 1 if pattern in _ONE_PERIOD_PATTERNS else 2
    return 1 + 2 * per


def rotating_span(step_deg: float) -> int:
    """JP-11: the Throws that cover one FULL TURN of a rotating Columns pair,
    ``ceil(360 / step) + 2`` (36 + 2 = 38 at 10 deg per Beat).  Throw ``k``
    flies the chord ``S(k) -> S(k + 2)`` at its own pair angle, so a nomination
    of this many Throws plans every angle the Attempt can reach at the three
    RUNGS (Throws past it repeat the angles of the first turn).  Raises
    ``ValueError`` naming ``ROTATING_STEP_OUT_OF_RANGE`` for a step outside
    ``(0, 20]``."""
    d = st.check_rotating_step(step_deg)
    return int(math.ceil(360.0 / d - 1e-9)) + 2


def landing_offset_refusal(x_mm, y_mm, authority_mm: float,
                           pattern: Optional[str] = None) -> Optional[str]:
    """BUG-80: why the commanded landing offset ``(x_mm, y_mm)`` is refused,
    or ``None`` when it may fly.  ``(0, 0)`` is always ``None``, on every
    Pattern.

    **The bound is the live ``learner_lateral_authority_mm``, per axis**
    (``authority_mm``), applied to the offset itself.  It does NOT bound how
    far a landing can be asked off the Site: the Catch clamp
    (``executor._clamp_lateral_inner``) and the Learner's cap are both
    centred on ``y_d``, so they ride with the offset and the reach from the
    Site is offset plus authority per axis, up to twice the authority (60 mm
    at the default 30 mm authority).  A 20 mm offset reaches about 50 mm,
    about 14 mrad of Tilt, inside the 30 mrad Hops already fly.  At
    authority 0 (lateral pinned) every non-zero offset is refused.  ``pattern``
    None checks the range alone (the parameter callback); a name also checks
    it against :data:`LANDING_OFFSET_PATTERNS` (goal accept, ``skills/nominate``).
    Pure; the text names the parameter so the operator can act on it."""
    try:
        x, y = float(x_mm), float(y_mm)
    except (TypeError, ValueError):
        return ('landing_offset_x_mm / landing_offset_y_mm must be numbers, '
                'got (%r, %r)' % (x_mm, y_mm))
    if not (math.isfinite(x) and math.isfinite(y)):
        return ('landing_offset_x_mm / landing_offset_y_mm must be finite, '
                'got (%r, %r)' % (x, y))
    if x == 0.0 and y == 0.0:
        return None
    if abs(x) > authority_mm or abs(y) > authority_mm:
        return ("landing offset (%+.1f, %+.1f) mm leaves the Site's aim range: "
                'each axis is bounded by learner_lateral_authority_mm = '
                '%.1f mm' % (x, y, authority_mm))
    if pattern is not None and pattern not in LANDING_OFFSET_PATTERNS:
        return ('refused: landing offset (%+.1f, %+.1f) mm is for a %s goal '
                'only, not %r -- set landing_offset_x_mm and '
                'landing_offset_y_mm back to 0.0 first'
                % (x, y, ' / '.join(LANDING_OFFSET_PATTERNS), pattern))
    return None


def _feed_index(sites, feed_site: str) -> int:
    """0 if ``feed_site`` names ``sites[0]`` (in full or by its ``P1``-style
    prefix), else 1 -- skill_node's ``== 'P1'`` / ``== sites[0].name`` pick."""
    name0 = sites[0].name
    return 0 if feed_site in (name0, name0.split('@')[0]) else 1


@dataclasses.dataclass(frozen=True)
class HumanCatchPattern:
    """The ``human_catch`` Pattern as nomination and node share it: the wait
    Site and the nominal arrival.  Not a Site cycle: ``n_throws`` is the
    goal's claimed-Throw count (the nomination plans one), ``apex_m`` the
    nominal arrival's absolute Apex (D9, PROPOSED)."""
    sites: Tuple
    apex_m: float
    first_lead_s: float
    arrival_vel_mm_s: Tuple[float, float, float]
    n_throws: int = 1
    dwell_s: float = 0.0
    roles: str = 'human'
    #: the held Tilt (rx, ry) rad in the schedule frame, (0, 0) = level, and
    #: the RETURN REST's period (the policy's ``return_s``)
    tilt: Tuple[float, float] = (0.0, 0.0)
    return_s: float = 1.0
    #: the CATCH's Banking scale (IDEA-32, the policy's ``banking_scale``;
    #: 1.0 = full Banking, inert at a Tilt)
    banking_scale: float = 1.0

    @property
    def tilted(self) -> bool:
        return bool(np.hypot(*self.tilt) > 0.0)


def _human_catch_pattern(config: NominationConfig, n: int) -> HumanCatchPattern:
    pol = hcp.HumanCatchPolicy(home_xy_mm=config.hc_home_xy_mm,
                               first_lead_s=config.hc_first_lead_s,
                               plan_lead_s=max(config.hc_first_lead_s,
                                               _HC_DEFAULTS['plan_lead_s']),
                               nominal_apex_m=config.hc_nominal_apex_m,
                               tilt_deg=config.hc_tilt_deg,
                               tilt_az_deg=config.hc_tilt_az_deg,
                               banking_scale=config.hc_banking_scale)
    vel = pol.nominal_arrival_vel_mm_s()
    w = pol.wait_xy_mm
    return HumanCatchPattern(
        sites=(st.Site('W', np.array([float(w[0]), float(w[1]),
                                      st.CATCH_CUP_Z_MM])),),
        apex_m=float(config.hc_nominal_apex_m),
        first_lead_s=float(config.hc_first_lead_s),
        arrival_vel_mm_s=(float(vel[0]), float(vel[1]), float(vel[2])), n_throws=n,
        tilt=pol.held_tilt_rad(), return_s=float(pol.return_s),
        banking_scale=float(pol.banking_scale))


def _hop_bias_m(config: NominationConfig) -> float:
    """BUG-198: the Hop's outward bias (m) for this nomination.  Only a
    Pattern whose two balls share one Apex is biased: the collision that
    motivated it was observed there.  Unequal Apexes (``columns_highlow``,
    or any ``apex_m_ball2`` differing from ``apex_m``) have a collision
    geometry nobody analysed, and the bias refused them, so they stay 0."""
    if (config.pattern == 'columns_highlow'
            or (config.apex_m_ball2 is not None
                and abs(float(config.apex_m_ball2) - float(config.apex_m))
                > 1e-9)):
        return 0.0
    return float(config.hop_outward_bias_mm) / 1000.0


def build_pattern(config: NominationConfig, n_throws: Optional[int] = None):
    """THE ``Pattern`` / ``OneBallPattern`` for ``config`` -- the one builder
    skill_node and a nomination share.  ``n_throws`` = the operator's count
    (skill_node) or None -> ``config.n_throws`` or :func:`short_n_throws`.

    skill_node's goal path calls this builder (I-ADMIT-2); it reproduces what
    these ``skill_node.py`` paths built before it existed:
    * ``_run_columns`` (``columns``, ``columns_turned``, ``columns_highlow``,
      ``columns_1ball_fed``): ``columns_sites(separation_mm, angle_deg)``, the
      fed Site by ``columns_feed_site`` (turned: by the geometric pick, which
      the caller passes as ``feed_site``), ``Pattern(sites=(a_site,
      feed_site), ..., phantom_balls=(0,) if columns_1ball_fed,
      apex_m_ball_b=apex_m_ball2 if columns_highlow)``;
    * ``_run_columns_1ball``: ``columns_sites(separation_mm)``, the phantom
      Site = the ``columns_feed_site`` one, ``Pattern(sites=(a_site,
      phantom_site), ..., phantom_balls=(1,))``;
    * ``_run_one_ball`` (``self_toss``, ``hop``, ``oval_1ball``,
      ``oval_1ball_fed``): self-toss ``(Site('P1', [site_x_mm, site_y_mm,
      CATCH_CUP_Z_MM]),)``, else ``columns_sites(separation_mm)``;
      ``OneBallPattern(..., roles='fixed' if oval else 'alternate')``.

    Raises ``ValueError`` (``columns_sites``, the Pattern constructors, or an
    un-nominated pattern name)."""
    p = config.pattern
    n = int(n_throws if n_throws is not None
            else (config.n_throws or short_n_throws(p)))
    if any(config.landing_offset_mm) and p not in LANDING_OFFSET_PATTERNS:
        raise ValueError('a landing offset is for %s only, not %r'
                         % (' / '.join(LANDING_OFFSET_PATTERNS), p))
    if p == HUMAN_EXCHANGE and (config.hc_tilt_deg > 0.0):
        raise ValueError('human_exchange is Level only (owner decision 5): '
                         'held Tilt %g deg refused' % config.hc_tilt_deg)
    if p in HUMAN_PATTERNS:
        return _human_catch_pattern(
            config, int(n_throws if n_throws is not None
                        else (config.n_throws or 1)))
    if p == sc.CENTRE_ORBIT:
        # JP-14: Ball 1 keeps the centre C, Ball 2 is fed at O1 and walks the
        # orbit. The SHORT pattern is one closed lap plus one Throw (2 N + 2):
        # Ball 2 throws every chord O1 -> O2 .. On -> O1 once (the Platform is
        # not symmetric under every orbit rotation), then the Stop is Ball
        # 2's, O1 -> C onto Ball 1: the EVEN-count Stop a Rung flies, whose
        # ball-to-ball clearance is Columns' own (an odd count, which the
        # Pattern REFUSES by name (ORBIT_ODD_THROW_COUNT), ends on Ball
        # 1's Stop onto Ball 2 at an orbit Site, 4 mm closer at r 100, N 8;
        # tools/probes/centre_orbit_clearance.py).
        allsites = st.centre_orbit_sites(config.separation_mm, config.orbit_n)
        if n_throws is None and not config.n_throws:
            n = 2 + 2 * int(config.orbit_n)
        return sc.Pattern(sites=(allsites[0], allsites[1]),
                          apex_m=config.apex_m, dwell_s=config.dwell_s,
                          n_throws=n, orbit_sites=allsites[1:])
    if p == sc.COLUMNS_ROTATING:
        # JP-11: Columns' own fed pair (held P2, Feed P1) turning
        # ``step_deg`` per Beat.  The SHORT pattern is one full turn plus two
        # Throws (:func:`rotating_span`); an operator count is capped at it
        # for a NOMINATION (``n_throws`` None, ``config.n_throws`` set) and
        # used as given for the Attempt's own build (``n_throws`` passed), so
        # the two Patterns are the same stream, the nomination's a prefix.
        span = rotating_span(config.step_deg)       # refuses 0 / out of range
        if n_throws is None:
            n = min(int(config.n_throws), span) if config.n_throws else span
        # The Feed Site is ALWAYS P1 (S(1) = P1, Ball Butler's lane and the
        # Holding start are Columns' own); `columns_feed_site` is not read.
        sites = st.columns_sites(config.separation_mm)
        feed_site, a_site = sites[0], sites[1]
        return sc.Pattern(sites=(a_site, feed_site), apex_m=config.apex_m,
                          dwell_s=config.dwell_s, n_throws=n,
                          apex_m_ball_b=config.apex_m_ball2,
                          step_deg=float(config.step_deg),
                          hop_outward_bias_m=_hop_bias_m(config))
    if p in COLUMNS_FED:
        sites = st.columns_sites(config.separation_mm,
                                 config.angle_deg if p == 'columns_turned' else 0.0)
        fi = _feed_index(sites, config.feed_site)
        feed_site, a_site = sites[fi], sites[1 - fi]
        return sc.Pattern(sites=(a_site, feed_site), apex_m=config.apex_m,
                          dwell_s=config.dwell_s, n_throws=n,
                          phantom_balls=((0,) if p == 'columns_1ball_fed' else ()),
                          apex_m_ball_b=(config.apex_m_ball2
                                         if p == 'columns_highlow' else None),
                          hop_outward_bias_m=(
                              _hop_bias_m(config)
                              if config.entry == 'hop' else 0.0))
    if p == 'columns_1ball':
        sites = st.columns_sites(config.separation_mm)
        fi = _feed_index(sites, config.feed_site)
        phantom_site, a_site = sites[fi], sites[1 - fi]
        return sc.Pattern(sites=(a_site, phantom_site), apex_m=config.apex_m,
                          dwell_s=config.dwell_s, n_throws=n, phantom_balls=(1,))
    if p == 'self_toss':
        x, y = config.self_toss_site_xy_mm
        sites = (st.Site(SELF_TOSS_SITE_NAME,
                         np.array([float(x), float(y), st.CATCH_CUP_Z_MM])),)
    elif p == 'polygon_walk':
        sites = st.polygon_sites(config.polygon_n, config.separation_mm)
        # the SHORT pattern is the launch plus two full laps of N Sites
        if n_throws is None and not config.n_throws:
            n = 1 + 2 * len(sites)
        return sc.OneBallPattern(sites=sites, apex_m=config.apex_m,
                                 dwell_s=config.dwell_s, n_throws=n,
                                 roles='polygon')
    elif p in ('hop', 'oval_1ball', 'oval_1ball_fed'):
        sites = st.columns_sites(config.separation_mm)
    else:
        raise ValueError('pattern %r is not nominated' % (p,))
    is_oval = p in ('oval_1ball', 'oval_1ball_fed')
    return sc.OneBallPattern(sites=sites, apex_m=config.apex_m,
                             dwell_s=config.dwell_s, n_throws=n,
                             roles='fixed' if is_oval else 'alternate',
                             landing_offset_m=(
                                 float(config.landing_offset_mm[0]) / 1000.0,
                                 float(config.landing_offset_mm[1]) / 1000.0))


#: The dummy ``t0`` a nomination compiles at (any instant: nothing is wall-
#: clock bound offline).
DUMMY_T0_S = 10.0


def compile_schedule(config: NominationConfig, t0: float = DUMMY_T0_S):
    """The SHORT Schedule a nomination walks.  Raises ``ValueError`` (the
    compiler's own text: no transit, window under the floor, dispatch not
    monotone) -> a ``COMPILE`` refusal."""
    pat = build_pattern(config)
    if isinstance(pat, HumanCatchPattern):
        w = pat.sites[0].catch_site_mm()
        return sc.compile_human_catch(
            w, np.array(pat.arrival_vel_mm_s), float(t0) + pat.first_lead_s,
            float(t0), HUMAN_CATCH_DISPATCH_LEAD_S,
            fixed_tilt=pat.tilt if pat.tilted else None,
            banking_scale=pat.banking_scale)
    if isinstance(pat, sc.Pattern):
        if config.entry == 'hop' and config.pattern != 'columns_1ball':
            feed_site = pat.sites[1]
            tm = sc.columns_ball_timing(pat.apex_for(0), pat.apex_for(1),
                                        pat.dwell_s)
            pos = np.asarray(feed_site.catch_site_mm(), dtype=float)
            lv = bal.launch_velocity(
                np.asarray(feed_site.throw_site_mm(), dtype=float), pos,
                tm.flights[1])
            feed = sc.LandingPrior(
                pos_mm=pos,
                vel_mm_s=np.asarray(bal.arrival_velocity(lv, tm.flights[1]),
                                    dtype=float),
                t_land_abs_s=float(t0) + tm.transits[1])
            return sc.compile_columns(pat, feed=feed, holding_start=True)
        return sc.compile_columns(pat, t0_abs_s=t0)
    return sc.compile_one_ball(pat, t0)


def segment_config(config: NominationConfig) -> sg.SegmentConfig:
    """The planner config: ``carry_zvd`` exists only in the pose planner; the
    release shape is the config's (``None`` = the module default, as
    ``trajectory_node`` resolves it: ``segments.release_acc_step_of``)."""
    zvd = bool(config.carry_zvd) and config.planner_mode == 'pose'
    return sg.SegmentConfig(planner_mode=config.planner_mode, carry_zvd=zvd,
                            release_acc_step=config.release_acc_step)


def release_shape_text(config: NominationConfig) -> str:
    """``', continuous release (release_acc_step=false)'`` (or the step's
    twin) when ``config`` plans with the NON-default release shape, else
    ``''``: the nomination's text names the shape only off the default, so
    a default Attempt's messages are unchanged."""
    step = sg.release_acc_step_of(segment_config(config))
    if step == bool(uc.RELEASE_ACC_STEP):
        return ''
    return (', %s release (release_acc_step=%s)'
            % ('step' if step else 'continuous', 'true' if step else 'false'))


# ── the walker ───────────────────────────────────────────────────────────────

@dataclasses.dataclass
class SegmentVerdict:
    """One Skill's verdict at one rung.  ``ok`` = planned, margin >= 0 and
    envelope ok.  ``code``: 'OK' | 'MARGIN' | planner / gate code |
    'ENVELOPE:<bound>' | 'UNREACHABLE' | 'NOT_PLANNED' (no seed: the producer
    and its PROXY both refused) | 'REST' (counted, not gated).  ``binding``: which of vel / acc / jerk has
    the least headroom.  ``leg`` / ``t_s``: the report's ``peak_leg_index`` /
    ``peak_leg_t_s`` (set on LIMIT_* refusals only)."""
    idx: int
    kind: str
    ball: str
    site: str
    target: Optional[str]
    flight_frac: float
    ok: bool
    code: str
    margin: float
    binding: Optional[str]
    leg: Optional[int]
    t_s: Optional[float]
    message: str
    release: Optional[str] = None
    seed: str = ''
    peaks: Optional[Tuple[float, float, float]] = None
    solved: bool = False

    def label(self) -> str:
        s = 'skill %d %s %s at %s' % (self.idx, self.kind, self.ball, self.site)
        if self.release and self.release != self.site:
            s += ' (release %s)' % self.release
        if self.target:
            s += ' -> %s' % self.target
        return s

    def line(self) -> str:
        rung = 'rung %s' % ('0 %' if abs(self.flight_frac) < 1e-12
                            else '%+d %%' % int(round(self.flight_frac * 100)))
        what = self.code
        if self.leg is not None:
            what += ' leg %d at t=%.3f s' % (self.leg, self.t_s)
        if not math.isnan(self.margin):
            what += ', margin %.3f' % self.margin
            if self.binding:
                what += ' (%s)' % self.binding
        if self.message and self.code not in ('OK', 'MARGIN'):
            what += ' [%s]' % self.message
        return '%s, %s: %s' % (self.label(), rung, what)


def _binding(report, limits):
    """``(binding limit name, (vel, acc, jerk) peaks)`` or ``(None, None)``."""
    if report is None:
        return None, None
    cells = adm.margin_cells(report, limits)
    peaks = tuple(float(c[1]) for c in cells)
    head = [(f * L - p) / (f * L) for _n, p, L, f, _u in cells]
    return ('vel', 'acc', 'jerk')[int(np.argmin(head))], peaks


def _commanded_target_mm(target_site, y_d) -> np.ndarray:
    """The identity command's landing point (``SkillExecutor.
    _commanded_target_mm`` at ``u = y_d``)."""
    return SkillExecutor._commanded_target_mm(target_site, y_d)


def _cmd_frac(flight_frac: float, bypass: bool) -> float:
    """Bend 4: a Stop / Holding start Throw bypasses the Learner (``u = y_d``,
    executor ``_command_u``), so its commanded flight never moves with a rung."""
    return 0.0 if bypass else float(flight_frac)


def _ball(sk) -> str:
    return sc.ball_label(sk.ball_id)


@dataclasses.dataclass(frozen=True)
class AimAuthority:
    """The lateral authorities (mm) the live stack moves a Catch aim and a
    Throw's landing by: ``lateral_mm`` = ``learner_lateral_authority_mm``,
    ``outward_mm`` / ``inward_mm`` = ``catch_outward_authority_mm`` /
    ``catch_inward_authority_mm``.  The default (:data:`LAUNCH_AIM`) is
    ``executor.LAUNCH_LATERAL_AUTHORITY_MM``; skill_node passes its live
    parameter values."""
    lateral_mm: float
    outward_mm: float
    inward_mm: float

    @classmethod
    def from_params(cls, table) -> 'AimAuthority':
        return cls(lateral_mm=float(table['learner_lateral_authority_mm']),
                   outward_mm=float(table['catch_outward_authority_mm']),
                   inward_mm=float(table['catch_inward_authority_mm']))


LAUNCH_AIM = AimAuthority.from_params(LAUNCH_LATERAL_AUTHORITY_MM)

#: The refusal code of :func:`outward_authority_refusal`.
OUTWARD_AUTHORITY_TOO_LARGE = 'CATCH_OUTWARD_AUTHORITY_TOO_LARGE'


def outward_authority_refusal(outward_mm) -> Optional[str]:
    """The nomination's refusal of a ``catch_outward_authority_mm`` above
    ``executor.CATCH_OUTWARD_AUTHORITY_MAX_MM`` (BUG-78, owner 2026-11-29), or
    ``None`` when it is within the bound.  A non-finite or non-numeric (string, bool) value is refused too.
    Checked BEFORE any solve: a re-aim that wide passed every plan check and
    still lifted a Leg off its Base joint on 2026-11-28."""
    cap = float(CATCH_OUTWARD_AUTHORITY_MAX_MM)
    try:
        if isinstance(outward_mm, (bool, str, bytes)):
            raise TypeError('not a number')
        v = float(outward_mm)
    except (TypeError, ValueError):
        # A `ros2 param set` with a string or bool value must be refused by
        # the callback, never raise inside it.
        v = float('nan')
    if math.isfinite(v) and v <= cap + 1e-9:
        return None
    return ('refused: %s -- catch_outward_authority_mm %r is above the %.0f mm '
            'bound (a 25 mm re-aim lifted Leg 1 off its Base joint, Sitting '
            '2026-11-28); set it to %.0f or less: ros2 param set /skill_node '
            'catch_outward_authority_mm %.1f'
            % (OUTWARD_AUTHORITY_TOO_LARGE, outward_mm, cap, cap, cap))

#: The across signs the re-aim figure walks (one Schedule walk each, at the
#: rungs :data:`AIM_FULL_WALK` picks).  Both signs: the
#: worse one depends on the Leg layout (Sep. 170: 0.084 vs 0.059).  ``(1,)``
#: halves the extra cost and is no longer a floor on the 2026-11-06 Sitting.
AIM_ACROSS_SIGNS = (1, -1)

#: Walk the re-aim figure at EVERY rung (True) or only at the commanded-flight
#: rung where the nominal worst margin sits (False).  See the comment where it
#: is settled.  CHOSEN (2026-11-06): the worst rung only.  Probe, figure from
#: the full 3-rung walk vs the worst-rung walk (both across signs), launch
#: Sitting limits: Columns Apex 1.00 Sep. 170 0.0161 / 0.0161; Columns Apex
#: 1.00 Sep. 120 0.1777 / 0.1777; columns_turned 90 deg Apex 1.00 Sep. 120
#: 0.1487 / 0.1487; Columns Apex 0.80 Sep. 100 (the then-default limits,
#: Leg acceleration 8000) -0.2354 / -0.2354 (all within 0.01 at 8000).  Cost: 12 solves and
#: ~0.39 s instead of 36 and ~1.2 s on an idle box.  The assumption (the rung
#: that is worst nominally is worst re-aimed) is a probe result, not a proof:
#: set True to walk every rung again.  At the 5200 launch default
#: (2026-11-29) the 0.80 / 100 case reads -0.288 one-rung against -0.302
#: full; the owner kept the one-rung walk (TKT-116, 2026-12-01) and the test
#: is pinned at the launch default with a 0.02 tolerance.
AIM_FULL_WALK = False

#: What the second (re-aim) figure reads in the operator's line, and the
#: sentence added when it is below zero.
AIM_FIGURE_TEXT = 'with the Catch re-aim at its limit'
AIM_NEGATIVE_TEXT = ('An Attempt may end mid-Pattern on an admissibility '
                     'refusal.')
#: Capitals the operator cannot skim past; ends the summary line when the
#: re-aim margin is below zero (BUG-91, TKT-70 option 2: display only).
AIM_WARNING_TEXT = 'WARNING: RE-AIM MARGIN NEGATIVE'


class _AimShifts:
    """The worst-case displacements of one Schedule, from the executor's OWN
    routines (``_outward_unit_at``, ``_lateral_clip_mm``) on a stub carrying
    the :class:`AimAuthority`: no copied clamp arithmetic.

    **The corner.**  Every Catch aim sits at the clamp's corner: OUTWARD by
    ``outward_mm`` along the unit away from the other Site, and ACROSS by
    ``lateral_mm`` per axis, the across sign taking the opposite world side at
    the two Sites (``across_sign`` +1 / -1 picks which).  Why outward: it
    lengthens the transit to the next Catch (the 2026-10-12 finding behind
    ``catch_outward_authority_mm``): with the Sites ``S`` apart and outward
    ``o`` at each end the Platform goes ``S + 2 o`` (170 -> 190 mm at 10 mm),
    and peak Leg speed, acceleration and jerk all grow with the transit; inward
    shortens it.  Why across, opposed: the two ends displaced to opposite
    sides lengthen the transit by ``hypot(S + 2 o, 2 c) - S - 2 o`` more and
    add a transverse move the Legs also pay for (a probe at Sep. 170 read
    0.095 outward only, 0.084 / 0.059 with the two opposed across signs;
    inward and same-side across were all higher).  The sign that is worst
    depends on the Leg layout, hence two walks.  The Learner shifts a Throw's
    landing to the same corner (per axis, as ``_command_u`` clips); the
    Catch then sees THAT ball (its arrival velocity is the one for the
    shifted landing) while aiming only as far as the clamp lets it.  The
    Learner's APEX correction is a flight-time change of the kind the rungs
    already walk (-20 / +10 %), so it is not walked twice.  NOT searched: the
    sign of the Learner shift that is worst for one Throw's release velocity
    (the same corner is taken for all), unequal corners per Catch (2^n), and
    the tracker's velocity and timing error."""

    def __init__(self, schedule, aim: AimAuthority, across_sign: int = 1):
        self.aim = aim
        self.across_sign = 1 if across_sign >= 0 else -1
        self.stub = SimpleNamespace(
            schedule=schedule,
            lateral_authority_m=aim.lateral_mm / 1000.0,
            catch_outward_authority_m=aim.outward_mm / 1000.0,
            catch_inward_authority_m=aim.inward_mm / 1000.0)
        self.any_outward = any(
            SkillExecutor._outward_unit_at(self.stub, sk.site) is not None
            for sk in schedule.skills if sk.kind in (THROW, CATCH))

    def _corner(self, site):
        """``(outward unit, ask)``: ``ask`` is an unboundedly outward-and-
        across offset for the clamps to cut down to the corner."""
        u = SkillExecutor._outward_unit_at(self.stub, site)
        if u is None:
            return None, None
        perp = np.array([-u[1], u[0]])
        return u, (u + self.across_sign * perp) * 1.0e6

    def catch_mm(self, site, hop_bias_mm: float = 0.0) -> np.ndarray:
        """The Catch aim's displacement at ``site`` (the executor's clamp
        applied to the corner ask), xyz mm. ``hop_bias_mm``: the Hop's Catch
        (see :meth:`SkillExecutor._lateral_clip_mm`)."""
        u, ask = self._corner(site)
        out = np.zeros(3)
        if u is not None:
            clipped, _a, _o, _i = SkillExecutor._lateral_clip_mm(
                self.stub, ask, u, hop_bias_mm)
            out[:2] = clipped
        return out

    def learner_mm(self, site) -> np.ndarray:
        """The Learner's shift of a Throw aimed at ``site`` (per-axis box, as
        ``_command_u`` clips), xyz mm."""
        u, ask = self._corner(site)
        out = np.zeros(3)
        if u is not None:
            a = self.aim.lateral_mm
            out[:2] = np.clip(ask, -a, a)
        return out


def plan_nominal(schedule, limits, geom, cfg, flight_frac: float = 0.0, *,
                 stop_after: Optional[int] = None,
                 counter: Optional[list] = None,
                 proxy_seeds: bool = True,
                 shifts: Optional[_AimShifts] = None) -> List[SegmentVerdict]:
    """Walk ``schedule.nominal_segments(schedule)`` keeping the chain of
    release states, planning each Segment with ``segments.plan_segment`` at
    commanded flight ``flight_s(apex) * (1 + flight_frac)`` (the schedule's
    timing and every incoming ball stay at the pattern flight).  One verdict
    per Skill, in dispatch order; ``stop_after`` ends the walk after that
    Skill index; ``counter[0]`` counts solves.  ``shifts`` (default None =
    every Catch at its nominal Site, THE nomination) walks the same Segments
    with the worst-case re-aim of :class:`_AimShifts`; it never decides
    acceptance."""
    verdicts: List[SegmentVerdict] = []
    segs: Dict[int, object] = {}         # idx -> planned Segment (ok or MARGIN)
    good_by_shape: Dict[tuple, object] = {}
    status: Dict[int, str] = {}          # idx -> 'ok' | its refusal code
    tainted = set()                      # seed chain runs through a PROXY
    skills = schedule.skills

    def shape(sk):
        return (sk.kind, sk.site.name, release_site_of(sk).name,
                sk.then_throw is not None)

    for ns in sc.nominal_segments(schedule):
        if stop_after is not None and ns.idx > stop_after:
            break
        sk = ns.skill
        rel = release_site_of(sk)
        tgt = (sk.target if sk.kind == THROW else
               (sk.then_throw.target if sk.then_throw is not None else None))
        v = SegmentVerdict(idx=ns.idx, kind=sk.kind, ball=_ball(sk),
                           site=sk.site.name, target=tgt.name if tgt else None,
                           flight_frac=float(flight_frac), ok=True, code='OK',
                           margin=float('nan'), binding=None, leg=None, t_s=None,
                           message='', release=rel.name)
        if sk.kind == REST:
            v.code, v.message = 'REST', 'rest-terminal settle, not gated'
            verdicts.append(v)
            status[ns.idx] = 'ok'
            continue
        # ── the seed ──
        if ns.seed_from is None:
            prev = [segs[k] for k in sorted(segs)]
            rest_mm = (prev[-1].rest_site_mm if prev else sk.site.rest_site_mm())
            seed = rest_state(rest_mm)
            v.seed = 'rest'
            t_origin = float(sk.t_abs_s) - float(sk.window_s)
        else:
            k = ns.seed_from
            src = skills[k]
            t_origin = float(sc._release_instants(src)[0])
            if status.get(k) == 'ok':
                seed = segs[k].release_state
                v.seed = 'release of skill %d' % k
                if k in tainted:
                    v.seed += ' [chain via PROXY]'
                    tainted.add(ns.idx)
            else:
                alt = good_by_shape.get(shape(src))
                seed = None
                if alt is not None:
                    seed = alt.release_state
                    v.seed = ('release of the last good %s %s at %s (skill %d '
                              'refused %s)' % (src.kind, _ball(src),
                                               src.site.name, k, status.get(k)))
                elif k in segs and segs[k].release_state is not None:
                    # Bend 2: a producer refused AFTER planning (MARGIN or
                    # ENVELOPE) has a release: the machine's state there had
                    # it been flown.  The label names its actual refusal.
                    seed = segs[k].release_state
                    v.seed = 'release of skill %d (itself refused %s)' % (
                        k, status.get(k))
                    tainted.add(ns.idx)
                elif proxy_seeds:
                    seed = _proxy_release(src, limits, geom, cfg, counter)
                    if seed is not None:
                        tainted.add(ns.idx)
                        v.seed = ('PROXY: launch from rest at %s (skill %d '
                                  'refused %s)' % (release_site_of(src).name, k,
                                                   status.get(k)))
                if seed is None:
                    v.ok, v.code = False, 'NOT_PLANNED'
                    v.message = 'seed refused at skill %d (%s)' % (
                        k, status.get(k, '?'))
                    verdicts.append(v)
                    status[ns.idx] = v.code
                    continue
        # ── the terminal ──
        try:
            if sk.kind == THROW:
                bypass = bool(sk.shadow_landing or sk.entry_hop)
                frac = _cmd_frac(flight_frac, bypass)
                cmd_flight = sc.flight_s(float(sk.y_d[1])) * (1.0 + frac)
                term = sg.ThrowTerminal(
                    site_mm=sk.site.throw_site_mm(),
                    target_mm=(_commanded_target_mm(sk.target, sk.y_d)
                               + _learner_shift(shifts, sk.target, bypass)),
                    flight_s=cmd_flight, t_release_s=float(sk.t_abs_s))
            else:
                pos_mm, vel_mm_s, t_land, note = _landing(schedule, ns.idx, sk,
                                                          shifts)
                if note:
                    v.message = note
                then = None
                cmd_flight = None
                tt = sk.then_throw
                if tt is not None:
                    if rel is sk.site:
                        release_mm = np.array([pos_mm[0], pos_mm[1],
                                               float(rel.throw_site_mm()[2])])
                    else:
                        release_mm = np.asarray(rel.throw_site_mm(), dtype=float)
                    frac = _cmd_frac(flight_frac, tt.shadow_landing)
                    cmd_flight = sc.flight_s(float(tt.y_d[1])) * (1.0 + frac)
                    then = sg.ThrowAfterCatch(
                        t_release_s=float(tt.t_release_abs_s), site_mm=release_mm,
                        target_mm=(_commanded_target_mm(tt.target, tt.y_d)
                                   + _learner_shift(shifts, tt.target,
                                                    bool(tt.shadow_landing))),
                        flight_s=cmd_flight)
                if sk.rest_site_mm is not None:
                    rest_mm = sg.hold_axis_site(pos_mm, sk.hold_tilt,
                                                float(sk.rest_site_mm[2]))
                else:
                    rest_mm = rel.rest_site_mm()
                term = sg.CatchTerminal(landing_mm=pos_mm, landing_vel_mm_s=vel_mm_s,
                                        t_land_s=float(t_land), rest_site_mm=rest_mm,
                                        then_throw=then, hold_tilt=sk.hold_tilt,
                                        receive_tilt=sk.receive_tilt,
                                        banking_scale=float(sk.banking_scale))
            term = _terminal_on_segment_clock(sk.kind, term, t_origin)
        except ValueError as exc:
            v.ok, v.code, v.message = False, 'UNREACHABLE', str(exc)
            verdicts.append(v)
            status[ns.idx] = v.code
            continue
        # ── the solve ──
        if counter is not None:
            counter[0] += 1
        v.solved = True
        try:
            seg = sg.plan_segment(sk.kind, seed, term, cfg, limits, geom)
        except uc.CycleInfeasible as exc:
            rep = exc.report
            v.ok, v.code = False, exc.code
            v.margin = adm.margin(rep, limits)
            v.binding, v.peaks = _binding(rep, limits)
            if rep is not None and getattr(rep, 'peak_leg_index', None) is not None:
                v.leg, v.t_s = int(rep.peak_leg_index), float(rep.peak_leg_t_s)
            v.message = '; '.join(exc.reasons)
            verdicts.append(v)
            status[ns.idx] = v.code
            continue
        rep = seg.meta.report
        v.margin = adm.margin(rep, limits)
        v.binding, v.peaks = _binding(rep, limits)
        segs[ns.idx] = seg
        if not v.margin >= 0.0:
            v.ok, v.code = False, 'MARGIN'
            status[ns.idx] = v.code
            verdicts.append(v)
            continue
        # bend 5: the envelope on every release this Segment carries
        if seg.takeoff_vel_mm_s is not None and cmd_flight is not None:
            speed = float(np.linalg.norm(seg.takeoff_vel_mm_s)) / 1000.0
            ev = throw_envelope.evaluate(cmd_flight, speed)
            if not ev.ok:
                v.ok, v.code, v.message = False, 'ENVELOPE:%s' % ev.bound, ev.detail
                status[ns.idx] = v.code
                verdicts.append(v)
                continue
        status[ns.idx] = 'ok'
        good_by_shape[shape(sk)] = seg
        verdicts.append(v)
    return verdicts


def _proxy_release(src, limits, geom, cfg, counter):
    """Bend 2's PROXY: the release state of a Throw from rest at ``src``'s
    release Site toward the Site it releases to, at the identity command and
    nominal flight, over the launch window (the sweep's per-pair seed).  None
    if that refuses too."""
    rel = release_site_of(src)
    if src.kind == THROW:
        tgt, y_d = src.target, src.y_d
    else:
        tgt, y_d = src.then_throw.target, src.then_throw.y_d
    term = sg.ThrowTerminal(site_mm=rel.throw_site_mm(),
                            target_mm=_commanded_target_mm(tgt, y_d),
                            flight_s=sc.flight_s(float(y_d[1])),
                            t_release_s=float(sc.Pattern.launch_s))
    if counter is not None:
        counter[0] += 1
    try:
        seg = sg.plan_segment(THROW, rest_state(rel.rest_site_mm()), term, cfg,
                              limits, geom)
    except uc.CycleInfeasible:
        return None
    return seg.release_state


def _learner_shift(shifts, target_site, bypass: bool) -> np.ndarray:
    """The Learner's worst-case shift of a Throw's commanded landing (zero for
    the nominal walk and for a Stop / Holding start Throw, which bypass it)."""
    if shifts is None or bypass:
        return np.zeros(3)
    return shifts.learner_mm(target_site)


def _landing(schedule, idx, sk, shifts: Optional[_AimShifts] = None):
    """``(pos_mm, vel_mm_s, t_land_abs_s, note)`` at the identity command.
    Always built: from the Skill's landing prior, else from the producing
    release in the Schedule, else (a ball in flight before t0) by bend 1's
    synthesis.  A Pattern that needs a live landing (``reload``) is refused
    ``NOT_NOMINATED`` by name before any walk.

    With ``shifts`` the Catch AIM is displaced by the executor's outward
    clamp (:meth:`_AimShifts.catch_mm`) and, where the producing Throw is
    walked, the ball itself arrives from the Learner-shifted landing."""
    if sk.landing_prior is not None:
        lp = sk.landing_prior
        pos = np.asarray(lp.pos_mm, dtype=float)
        if shifts is not None:
            pos = pos + shifts.catch_mm(sk.site)
        return (pos, np.asarray(lp.vel_mm_s, dtype=float),
                float(lp.t_land_abs_s), 'landing prior')
    prev = _previous_release(schedule, idx, sk.ball_id)
    if prev is None:
        # Bend 1: a ball in flight before t0 (compile_columns' initial CATCH):
        # the executor's phantom synthesis, an identity self-toss at this Site
        # at the ball's own pattern flight (``_predicted_landing``).
        flight = schedule.flight_for(sk.ball_id)
        pos = np.asarray(sk.site.catch_site_mm(), dtype=float)
        lv = bal.launch_velocity(np.asarray(sk.site.throw_site_mm(), dtype=float),
                                 pos, flight)
        if shifts is not None:
            pos = pos + shifts.catch_mm(sk.site)
        return (pos, bal.arrival_velocity(lv, flight), float(sk.t_abs_s),
                'pre-t0 ball: identity self-toss assumed')
    _site, t_release, y_d, target, ridx = prev
    flight = sc.flight_s(float(y_d[1]))       # NOMINAL: the pattern apex, y_d
    pos = _commanded_target_mm(target, y_d)
    # The release the plan uses: a THROW at its Site; a same-site fold at the
    # caught xy (identity: the Site); a carried fold at the release Site. At
    # the identity command all three are throw_site_mm().
    rel_mm = np.asarray(release_site_of(schedule.skills[ridx]).throw_site_mm(),
                        dtype=float)
    producer = schedule.skills[ridx]
    bypass = bool((producer.shadow_landing or producer.entry_hop)
                  if producer.kind == THROW
                  else (producer.then_throw is not None
                        and producer.then_throw.shadow_landing))
    # the ball's actual landing (the Learner-shifted one) fixes its arrival
    # velocity; the Catch aims at the schedule landing moved by the clamp
    ball_pos = pos + _learner_shift(shifts, target, bypass)
    lv = bal.launch_velocity(rel_mm, ball_pos, flight)
    if shifts is not None:
        hop_bias = 0.0
        if producer.kind == THROW and producer.entry_hop:
            if SkillExecutor._outward_unit_at(shifts.stub,
                                              sk.site) is not None:
                hop_bias = float(np.hypot(
                    *(np.asarray(y_d[0], dtype=float).reshape(2) * 1000.0)))
        pos = pos + shifts.catch_mm(sk.site, hop_bias)
    return pos, bal.arrival_velocity(lv, flight), t_release + flight, ''


# ── the report ───────────────────────────────────────────────────────────────

#: Margins closer than this are one value for choosing the WORST verdict.  The
#: margin is flat across the flight-fraction rungs where one leg peak binds, and
#: the rungs then differ only by float noise (~1e-10, BLAS thread count and
#: summation order), so a bare ``min`` named a rung by noise (BUG-148: rung
#: -20 % on one run, +10 % on a loaded one).  1e-8 is far under the 1e-3 the
#: summary prints and the 1e-6 the margins are pinned to.
WORST_TIE_TOL = 1e-8


def _worst_of(vs):
    """The lowest-margin verdict; among margins within :data:`WORST_TIE_TOL`
    of it, the FIRST in walk order (deterministic, independent of float noise)."""
    if not vs:
        return None
    lo = min(v.margin for v in vs)
    return next(v for v in vs if v.margin <= lo + WORST_TIE_TOL)


@dataclasses.dataclass
class NominationReport:
    """The verdict on one configuration.  ``refusals`` = one line per refusal
    (rung-identical refusals collapsed, bend 3); ``nearest`` = ``[(parameter,
    value, summary of that configuration's nomination)]``, parameter in
    ``apex`` / ``separation`` / ``dwell``; ``solves`` = the planner calls of
    this nomination (the search's are ``search_solves``)."""
    config: NominationConfig
    ok: bool
    verdicts: List[SegmentVerdict]
    refusals: List[str]
    nearest: List[Tuple[str, float, str]]
    wall_s: float
    solves: int
    #: True once the nearest-viable search ran (cached reports search once)
    search_done: bool = False
    #: full (three-rung) nominations the search ran
    searched: int = 0
    search_solves: int = 0
    search_wall_s: float = 0.0
    search_note: str = ''
    search_trace: List[tuple] = dataclasses.field(default_factory=list)
    #: The re-aim figure (BUG-73, owner option C): the SAME Segments walked at
    #: every rung with the worst-case Catch re-aim (:class:`_AimShifts`).
    #: DISPLAY ONLY: ``ok``, ``refusals`` and the nearest-viable search are
    #: decided on ``verdicts`` alone.  Empty when it was not computed (a
    #: refused nomination, a one-Site Pattern, ``aim=None``).
    aim_verdicts: List[SegmentVerdict] = dataclasses.field(default_factory=list)
    aim_wall_s: float = 0.0
    aim_solves: int = 0
    #: ``dataclasses.astuple(AimAuthority)`` the figure above was walked for
    #: (None = not computed): a printed figure is only honest for the
    #: authorities it was walked with.
    aim_for: Optional[tuple] = None
    #: ``human_exchange`` only: the Throw back's figures
    #: (:class:`ExchangeNomination`), None for every other Pattern
    exchange: Optional['ExchangeNomination'] = None

    def worst(self) -> Optional[SegmentVerdict]:
        vs = [v for v in self.verdicts if v.solved and not math.isnan(v.margin)]
        return _worst_of(vs)

    def aim_worst(self) -> Optional[SegmentVerdict]:
        """The worst margin with the Catch re-aim at its limit, or None."""
        vs = [v for v in self.aim_verdicts
              if v.solved and not math.isnan(v.margin)]
        return _worst_of(vs)

    def aim_below_zero(self) -> bool:
        """True when an Attempt could end on an admissibility refusal at the
        re-aim limit: a margin below zero, or a Segment the planner refused
        with no margin at all (unreachable, no seed, envelope)."""
        if not self.aim_verdicts:
            return False
        w = self.aim_worst()
        return (w is None or not w.margin >= 0.0
                or any(not v.ok for v in self.aim_verdicts))

    def config_text(self) -> str:
        c = self.config
        if c.pattern in HUMAN_PATTERNS:
            return (c.pattern + ': a Ball arriving at the wait Site (%.0f, %.0f) '
                    'mm vertically, Apex %.2f m absolute (PROPOSED D9), '
                    'planned %.2f s before touch-down, %s'
                    % (c.hc_home_xy_mm[0], c.hc_home_xy_mm[1],
                       c.hc_nominal_apex_m, c.hc_first_lead_s, c.planner_mode)
                    + (', carry_zvd' if c.carry_zvd else '')
                    + (', held Tilt %.1f deg toward az %.0f deg (opening REST, '
                       'CATCH, RETURN REST, closing level REST)'
                       % (c.hc_tilt_deg, c.hc_tilt_az_deg)
                       if c.hc_tilt_deg > 0.0 else '')
                    + (', Banking scale %g' % c.hc_banking_scale
                       if c.hc_banking_scale != 1.0 and c.hc_tilt_deg <= 0.0
                       else '')
                    + release_shape_text(c))
        s = '%s apex %.2f' % (c.pattern, c.apex_m)
        if c.pattern == 'columns_highlow' and c.apex_m_ball2 is not None:
            s += '/%.2f' % c.apex_m_ball2
        s += ' m'
        if c.pattern != 'self_toss':
            s += ', separation %.0f mm' % c.separation_mm
        s += ', dwell %.2f s' % c.dwell_s
        if any(c.landing_offset_mm):
            s += ', landing offset (%+.1f, %+.1f) mm' % tuple(c.landing_offset_mm)
        if c.pattern == 'columns_turned':
            s += ', angle %.0f deg' % c.angle_deg
        if c.pattern == sc.COLUMNS_ROTATING:
            s += ', step %g deg per Beat' % c.step_deg
        s += ', %s%s' % (c.planner_mode, ', carry_zvd' if c.carry_zvd else '')
        return s + release_shape_text(c)

    def has_aim_for(self, aim: Optional['AimAuthority']) -> bool:
        """True when this report carries the re-aim figure walked for
        exactly ``aim`` (a pure read: never walks)."""
        return (aim is not None and bool(self.aim_verdicts)
                and self.aim_for == dataclasses.astuple(aim))

    def summary(self, show_aim: bool = True) -> str:
        """ONE line: ``nomination OK: <config>; worst margin 0.310 (jerk, CATCH
        Ball 2 at P2, rung +10 %)`` or ``nomination REFUSED: <config>; 3
        refusals; nearest viable: separation 100 mm (or dwell 0.22 s,
        shorter)``."""
        if self.ok:
            w = self.worst()
            where = ''
            if w is not None:
                where = ' (%s, %s %s at %s, rung %+d %%)' % (
                    w.binding, w.kind, w.ball, w.site,
                    int(round(w.flight_frac * 100)))
            if not (show_aim and self.aim_verdicts):
                return ('nomination OK: %s; worst margin %.3f%s'
                        % (self.config_text(),
                           w.margin if w else float('nan'), where)
                        + ('; ' + self.exchange_text()
                           if self.exchange is not None else ''))
            a = self.aim_worst()
            a_where = ''
            if a is not None:
                a_where = ' (%s, %s %s at %s, rung %+d %%)' % (
                    a.binding, a.kind, a.ball, a.site,
                    int(round(a.flight_frac * 100)))
            line = ('nomination OK: %s; worst margin %.3f at the nominal Sites%s,'
                    ' %s %s%s'
                    % (self.config_text(), w.margin if w else float('nan'),
                       where,
                       '%.3f' % a.margin if a else 'unplannable',
                       AIM_FIGURE_TEXT, a_where))
            if self.aim_below_zero():
                line += '. ' + AIM_NEGATIVE_TEXT + ' ' + AIM_WARNING_TEXT
            return line
        n = len(self.refusals)
        s = 'nomination REFUSED: %s; %d refusal%s' % (
            self.config_text(), n, '' if n == 1 else 's')
        if self.nearest:
            texts = [_fmt_param(p, val, self.config) for p, val, _ in self.nearest]
            s += '; nearest viable: ' + texts[0] + ''.join(
                ' (or %s)' % t for t in texts[1:])
        elif self.search_note:
            s += '; ' + self.search_note
        return s

    def exchange_text(self) -> str:
        """The Throw back's figures (``human_exchange`` only, else ''):
        the Partner point, its distance and bearing from W, the release Tilt,
        flight, arrival speed, Apex, the worst Leg margin over the five
        seeds and the shortest Catch-to-release time."""
        x = self.exchange
        if x is None:
            return ''
        return ('Throw back to the Partner point (%.0f, %.0f, %.0f) mm, %.0f mm '
                'from W at bearing %.0f deg: release Tilt %s, flight %s, '
                'arrival %s, Apex %.2f m above the Catch plane, Leg margin %s '
                '(worst of %d seeds%s), Catch-to-release %s (Dwell %.2f s, '
                'release %.2f s after the install)'
                % (x.point_mm[0], x.point_mm[1], x.point_mm[2], x.distance_mm,
                   x.bearing_deg,
                   '%.2f deg' % x.tilt_deg if x.tilt_deg is not None else 'n/a',
                   '%.3f s' % x.flight_s if x.flight_s is not None else 'n/a',
                   '%.2f m/s' % (x.arrival_mm_s / 1000.0)
                   if x.arrival_mm_s is not None else 'n/a',
                   x.apex_m,
                   '%.3f' % x.margin if x.margin is not None else 'n/a',
                   x.n_seeds, '' if x.worst_seed is None
                   else ', at %s' % x.worst_seed,
                   '%.3f s' % x.catch_to_release_s
                   if x.catch_to_release_s is not None else 'n/a',
                   x.dwell_s, x.release_lead_s))

    def lines(self) -> List[str]:
        """Every refusal, one line each, in the ``skills/check`` style (plain
        text, '; '-joinable)."""
        return list(self.refusals)


def _fmt_param(param: str, val: float, config: NominationConfig) -> str:
    if param == 'apex':
        return 'apex %.2f m' % val
    if param == 'separation':
        return 'separation %.0f mm' % val
    return 'dwell %.2f s, %s' % (val, 'shorter' if val < config.dwell_s
                                 else 'longer')


def _collapse(bad: List[SegmentVerdict]) -> List[str]:
    """Bend 3: one line per refusing Segment; rungs that refuse it
    IDENTICALLY (same code, leg, margin to 1e-3, seed kind) share the line."""
    groups: 'collections.OrderedDict' = collections.OrderedDict()
    for v in bad:
        k = (v.idx, v.code, v.leg,
             None if math.isnan(v.margin) else round(v.margin, 3),
             v.seed.startswith('PROXY'))
        groups.setdefault(k, []).append(v)
    out = []
    for vs in groups.values():
        line = vs[0].line()
        if len(vs) > 1:
            rr = '/'.join('%+d' % int(round(v.flight_frac * 100)) for v in vs)
            head, _, tail = line.partition(': ')
            head = head.rsplit(', rung', 1)[0] + ', rungs %s %%' % rr
            line = head + ': ' + tail
        if 'PROXY' in vs[0].seed or 'itself refused' in vs[0].seed:
            line += ' {seed: %s}' % vs[0].seed
        out.append(line)
    return out


# ── nominate, the cache, the nearest-viable search ───────────────────────────

_CACHE: 'collections.OrderedDict' = collections.OrderedDict()


def limits_key(limits: TrajectoryLimits) -> tuple:
    """Every field of the planner's limits (the cache key's limits part)."""
    return tuple(float(x) for x in dataclasses.astuple(limits))


_GEOM: List[StewartGeometry] = []


def _default_geom() -> StewartGeometry:
    """The module's one default ``StewartGeometry`` (the cache's geometry)."""
    if not _GEOM:
        _GEOM.append(StewartGeometry())
    return _GEOM[0]


def clear_cache() -> None:
    _CACHE.clear()


def nominate(config: NominationConfig, limits: Optional[TrajectoryLimits] = None,
             geom: Optional[StewartGeometry] = None, *, rungs=RUNGS,
             search: bool = True,
             aim: Optional[AimAuthority] = None) -> NominationReport:
    """Nominate ``config`` at ``limits`` (default: the generated launch
    constants) and, when refused and ``search``, find the nearest viable
    configuration.  Cached (LRU of :data:`CACHE_SIZE`, keyed on the config,
    every limits field and the rungs; the config fixes the planner config) for
    the default geometry only: a second call returns the SAME report object
    without solving, and a refused report searches once.

    ``aim`` (default ``None`` = NOT computed: the nomination costs exactly
    what it did before BUG-73, and is what the goal accept calls) walks the
    DISPLAY-ONLY re-aim figure (:attr:`NominationReport.aim_verdicts`, see
    :func:`add_aim_figure`) onto an accepted, cached report that does not yet
    carry it for these authorities.  It is NOT part of the cache key (the
    nominal walk is shared, never repeated) and never reaches ``ok``,
    ``refusals`` or the search."""
    limits = default_limits() if limits is None else limits
    geom = _default_geom() if geom is None else geom
    use_cache = geom is _default_geom()
    key = (config.key(), limits_key(limits), tuple(rungs))
    rep = _CACHE.get(key) if use_cache else None
    if rep is not None:
        _CACHE.move_to_end(key)
    else:
        rep = _nominate_once(config, limits, geom, rungs)
        if use_cache:
            _CACHE[key] = rep
            while len(_CACHE) > CACHE_SIZE:
                _CACHE.popitem(last=False)
    if (search and not rep.ok and not rep.search_done
            and config.pattern not in NOT_NOMINATED_PATTERNS
            and config.pattern not in HUMAN_PATTERNS
            and NOTHING_TO_PLAN not in rep.refusals):
        _search_nearest(rep, limits, geom, rungs)
    if aim is not None and rep.ok and not rep.has_aim_for(aim):
        add_aim_figure(rep, limits, geom, rungs, aim)
    return rep


def add_aim_figure(rep: NominationReport, limits, geom, rungs,
                   aim: AimAuthority, *, full: bool = AIM_FULL_WALK) -> None:
    """Walk the BUG-73 re-aim figure onto an ACCEPTED ``rep`` (display only;
    ``rep.ok`` / ``refusals`` / ``verdicts`` are not touched).  Only where
    there is an outward direction (a one-Site Pattern has none).  The goal
    accept never calls this: only ``nominate(..., aim=...)`` (the
    ``skills/nominate`` service) does."""
    t0 = time.perf_counter()
    schedule = compile_schedule(rep.config)
    cfg = segment_config(rep.config)
    walk_rungs = tuple(rungs)
    w = rep.worst()
    if not full and w is not None:
        walk_rungs = (w.flight_frac,)
    counter = [0]
    verdicts: List[SegmentVerdict] = []
    for sign in AIM_ACROSS_SIGNS:
        shifts = _AimShifts(schedule, aim, sign)
        if not shifts.any_outward:
            break
        verdicts.extend(walk_schedule(schedule, limits, geom, cfg, walk_rungs,
                                      counter=counter, shifts=shifts))
    rep.aim_solves = counter[0]
    rep.aim_wall_s = time.perf_counter() - t0
    # The report is read unlocked. `aim_for` is published LAST: a reader that
    # races a re-walk for new authorities then sees either the old figure with
    # the old `aim_for`, or the new figure with the old `aim_for` (so
    # `has_aim_for` is False and the figure is not printed), never a figure
    # labelled with authorities it was not walked for.
    rep.aim_verdicts = verdicts
    rep.aim_for = dataclasses.astuple(aim)


def walk_schedule(schedule, limits, geom, cfg, rungs=RUNGS, *,
                  counter=None, shifts=None) -> List[SegmentVerdict]:
    """Every Skill of ``schedule`` planned at every rung: THE nomination
    criterion (a Schedule is viable iff no verdict here is ``not ok``).

    One function so goal acceptance (:func:`nominate`) and anything else that
    admits a Schedule by nomination -- the change of a running stream
    (``SkillExecutor(beat_checker=...)``, I-BEAT-1) -- cannot drift apart: a
    change checked at rung 0 only would admit what a goal at the same
    parameters is refused for."""
    verdicts: List[SegmentVerdict] = []
    for f in rungs:
        verdicts.extend(plan_nominal(schedule, limits, geom, cfg, f,
                                     counter=counter, shifts=shifts))
    return verdicts


def _nominate_once(config, limits, geom, rungs) -> NominationReport:
    t0 = time.perf_counter()
    if config.pattern in NOT_NOMINATED_PATTERNS:
        msg = 'NOT_NOMINATED: %s' % NOT_NOMINATED_PATTERNS[config.pattern]
        return NominationReport(config, False, [], [msg], [], 0.0, 0)
    try:
        schedule = compile_schedule(config)
    except ValueError as exc:
        return NominationReport(config, False, [], ['COMPILE: %s' % exc], [],
                                time.perf_counter() - t0, 0)
    cfg = segment_config(config)
    counter = [0]
    pat = build_pattern(config)
    if isinstance(pat, HumanCatchPattern) and pat.tilted:
        verdicts = walk_held_tilt_chain(pat, schedule, limits, geom, cfg,
                                        counter=counter)
    else:
        verdicts = walk_schedule(schedule, limits, geom, cfg, rungs,
                                 counter=counter)
    exchange = None
    if config.pattern == HUMAN_EXCHANGE:
        hx_verdicts, exchange = walk_exchange(
            config.hx, pat.sites[0].catch_site_mm()[:2], limits, geom,
            cfg=cfg, counter=counter)
        verdicts = verdicts + hx_verdicts
        if config.hx.joined:
            # I-EXCH-2: the joined Throw over the Catch box; the MAGAZINE
            # walk above stays (it is the fallback a refused lob flies)
            verdicts = verdicts + walk_joined_exchange(
                config.hx, pat.sites[0].catch_site_mm()[:2], limits, geom,
                segment_config(config), counter=counter)
    refusals = _collapse([v for v in verdicts if not v.ok])
    if not any(v.kind != REST for v in verdicts):
        # Nothing was walked (empty rungs, or a Schedule with no non-REST
        # Skill): never vacuously viable.
        refusals = [NOTHING_TO_PLAN] + refusals
    t1 = time.perf_counter()
    rep = NominationReport(config, not refusals, verdicts, refusals, [],
                           t1 - t0, counter[0], exchange=exchange)
    return rep


# ── the Throw back (human_exchange, PWAY-11 P4) ──────────────────────────────

#: The Catch rests a Throw back can start from: the wait Site and the four
#: corners of the Cup box (``HumanCatchPolicy.workspace_half_mm``, ABSOLUTE
#: +-150 mm about the Platform origin, the box ``edge_aim`` clips into).
EXCHANGE_SEED_CORNERS = ((1, 1), (1, -1), (-1, 1), (-1, -1))


@dataclasses.dataclass(frozen=True)
class ExchangeNomination:
    """The Throw back's figures for the nomination reply."""
    point_mm: Tuple[float, float, float]
    distance_mm: float
    bearing_deg: float
    apex_m: float
    dwell_s: float
    release_lead_s: float
    n_seeds: int
    tilt_deg: Optional[float] = None
    flight_s: Optional[float] = None
    arrival_mm_s: Optional[float] = None
    margin: Optional[float] = None
    worst_seed: Optional[str] = None
    #: touch-down to release at the worst tick phase
    #: (``exchange.shortest_catch_to_release_s``)
    catch_to_release_s: Optional[float] = None


def exchange_seeds(wait_xy_mm, half_mm: float = _HC_DEFAULTS[
        'workspace_half_mm']) -> List[Tuple[str, np.ndarray]]:
    """``[(name, rest cup xyz)]``: W, then the four box corners."""
    w = np.asarray(wait_xy_mm, dtype=float)[:2]
    out = [('W', np.array([w[0], w[1], st.REST_CUP_Z_MM]))]
    for sx, sy in EXCHANGE_SEED_CORNERS:
        out.append(('corner (%+.0f, %+.0f)' % (sx * half_mm, sy * half_mm),
                    np.array([sx * half_mm, sy * half_mm,
                              st.REST_CUP_Z_MM])))
    return out


def walk_exchange(hx: xc.ExchangeConfig, wait_xy_mm, limits, geom, *,
                  cfg=None, counter=None) -> Tuple[List[SegmentVerdict],
                                         ExchangeNomination]:
    """The Throw back of a ``human_exchange`` nomination: the default
    Partner point and Apex through the bounds check
    (``exchange.partner_point_refusal``), then ``magazine_throw.plan_magazine``
    (Tilt, Hand cap, window, C-HAND-3, ``validate_cycle``) from rest at W and
    at each Cup-box corner, released ``release_lead_s - LEAD_S`` after the
    origin (what an install ``release_lead_s`` ahead plans), resting at W.
    A plan whose ``admissible.margin`` is below 0 is refused ``MARGIN``.
    One verdict per seed (``kind`` MAGAZINE), or one bounds verdict.

    ``cfg`` is the nomination's ``SegmentConfig`` (the release shape the node
    will fly, BUG-224), handed to ``plan_magazine`` as the executor hands it
    at install time. ``plan_magazine`` discards it today (the closed-form
    magazine design has no release-shape knob), so this is parity, not a
    behaviour change; ``None`` keeps the old call."""
    w = np.asarray(wait_xy_mm, dtype=float)[:2]
    point = np.array([hx.point_xy_mm[0], hx.point_xy_mm[1], hx.point_z_mm],
                     dtype=float)
    # FEAT-83: a point beyond the reach limit is aimed at the limit, as
    # HumanCatchPolicy.begin_throw does at flight time
    point = np.array(xc.clamp_partner_point(point, w, hx.bounds)[0],
                     dtype=float)
    rel = np.array([w[0], w[1], st.RELEASE_CUP_Z_MM])
    rest = np.array([w[0], w[1], st.REST_CUP_Z_MM])
    seeds = exchange_seeds(w)
    fig = dict(point_mm=tuple(float(v) for v in point),
               distance_mm=float(np.hypot(*(point[:2] - w))),
               bearing_deg=xc.bearing_deg(w, point), apex_m=float(hx.apex_m),
               dwell_s=float(hx.dwell_s),
               release_lead_s=float(hx.release_lead_s), n_seeds=len(seeds))

    def verdict(i, name, ok, code, margin=float('nan'), msg='', binding=None):
        return SegmentVerdict(
            idx=100 + i, kind=mt.MAGAZINE, ball='Ball 1', site=name,
            target='Partner point', flight_frac=0.0, ok=ok, code=code,
            margin=margin, binding=binding, leg=None, t_s=None, message=msg,
            release='W', seed='rest at %s' % name, solved=ok or code == 'MARGIN')

    bad = xc.partner_point_refusal(point, w, hx.apex_m, hx.bounds)
    if bad is not None:
        return [verdict(0, 'bounds', False, bad[0], msg=bad[1])], \
            ExchangeNomination(**fig)
    t_rel = float(hx.release_lead_s) - float(sc.install_lead_s(mt.MAGAZINE))
    out: List[SegmentVerdict] = []
    worst = None
    first = None
    for i, (name, rest_cup) in enumerate(seeds):
        seed = rest_state(rest_cup)
        try:
            term = xc.exchange_terminal(rel, point, hx.apex_m, t_rel, rest)
        except ValueError as exc:
            out.append(verdict(i, name, False, 'UNREACHABLE', msg=str(exc)))
            continue
        if counter is not None:
            counter[0] += 1
        try:
            seg = mt.plan_magazine(seed, term, cfg, limits, geom)
        except uc.CycleInfeasible as exc:
            out.append(verdict(i, name, False, exc.code,
                               adm.margin(exc.report, limits),
                               '; '.join(exc.reasons)))
            continue
        m = adm.margin(seg.meta.report, limits)
        b, _ = _binding(seg.meta.report, limits)
        if first is None:
            first = (seg, term)
        if worst is None or m < worst[0]:
            worst = (m, name)
        out.append(verdict(i, name, m >= 0.0, 'OK' if m >= 0.0 else 'MARGIN',
                           m, binding=b))
    if first is not None:
        seg, term = first
        r = seg.meta.releases[0]
        fig.update(
            tilt_deg=float(math.degrees(math.hypot(*np.asarray(r.tilt)))),
            flight_s=float(term.flight_s),
            arrival_mm_s=xc.arrival_speed_mm_s(r.site_mm, point,
                                               term.flight_s),
            catch_to_release_s=xc.shortest_catch_to_release_s(
                float(seg.event_t_s), hx.dwell_s))
    if worst is not None:
        fig.update(margin=float(worst[0]), worst_seed=worst[1])
    return out, ExchangeNomination(**fig)


#: The joined exchange Throw's Catch box (``joined-throw-design.md`` section
#: 3): W, then each radius toward / away from / left / right of the Partner
#: bearing, at the claim lead ``JOINED_LEADS_S`` (the plan window's lead) and
#: the node's dispatch look-ahead.  The lob arrives as the design's measured
#: one (Apex 1.17 m above the Catch plane, released at z 1200 from the
#: Partner point's xy: 4.79 m/s down, 0.73 m/s horizontal at 650 mm).
JOINED_RADII_MM = (60.0, 100.0)
JOINED_LEAD_S = 0.62
JOINED_LOOKAHEAD_S = 0.05
#: I-EXCH-4: the wall time one planner solve costs, charged for BOTH steps of
#: the joined flow (the plain Catch install, then the upgrade splice 0.125 s
#: later).  The robot's own plan times at the 2026-12-13 Sitting (second) were
#: 66-123 ms (``temp/logs/launch_2026-12-13_3.log``); p99 taken as 0.125 s,
#: the same number as ``sim/human_exchange_gate.SOLVE_LATENCY_S``.  The
#: dispatch tick is inside ``JOINED_LOOKAHEAD_S``.  Zero is the pre-2026-12-13
#: false green (one solve at the claim's lead): pass it by name only.
JOINED_SOLVE_LATENCY_S = 0.125
#: The step of the gap sweep (2026-12-14): one Knot.  The p99 above is
#: conservative for the lead and the re-aim floor but ANTI-conservative for a
#: lower-bound fence: at the Sitting of 2026-12-13 (third) the plain Catch
#: solved in 28-75 ms and 10 of 40 upgrades, asked 31-50 ms after the plain
#: Catch's grid-snapped origin, were refused at splice Knot 2 by a rule a
#: fixed 0.125 s (splice Knot 5) can never reach.  So each cell is walked at
#: every gap from one Knot up to ``solve_latency_s``
#: (:func:`joined_upgrade_gaps_s`) and the worst gap is the verdict.
JOINED_GAP_STEP_S = float(hw.JB_TRAJ_KNOT_DT_S)
JOINED_LOB_APEX_M = 1.17
JOINED_LOB_RELEASE_Z_MM = 1200.0


def joined_cells(wait_xy_mm, point_mm, radii=JOINED_RADII_MM):
    """``[(name, landing xy)]``: W, then for each radius the four cells
    toward / away from / left / right of the Partner bearing."""
    w = np.asarray(wait_xy_mm, dtype=float)[:2]
    d = np.asarray(point_mm, dtype=float)[:2] - w
    u = d / max(float(np.hypot(*d)), 1e-9)
    n = np.array([-u[1], u[0]])
    out = [('W', w.copy())]
    for r in radii:
        out += [('toward %.0f' % r, w + r * u), ('away %.0f' % r, w - r * u),
                ('left %.0f' % r, w + r * n), ('right %.0f' % r, w - r * n)]
    return out


def joined_upgrade_gaps_s(solve_latency_s: float = JOINED_SOLVE_LATENCY_S,
                          step_s: float = JOINED_GAP_STEP_S
                          ) -> Tuple[float, ...]:
    """The gaps (s) from the plain Catch's install request to the upgrade's
    that the joined walk replays: one-Knot steps from ``step_s`` up to
    ``solve_latency_s``, which is always the last (0.025 ... 0.125 at the
    defaults; 0.025 ... 0.125, 0.145 for a 0.145 s latency)."""
    lat, step = float(solve_latency_s), float(step_s)
    n = int(math.floor(lat / step + 1e-9))
    gaps = [j * step for j in range(1, n + 1)]
    if not gaps or abs(gaps[-1] - lat) > 1e-9:
        gaps.append(lat)
    return tuple(gaps)


def _grid_ceil(t: float, dt: float) -> float:
    """``trajectory_node._ceil_to_grid``, the snap the node applies to a fresh
    origin's ``t_now`` (``_snap_t0_to_grid``) before ``install_segment``: the
    plain Catch's knot 0 is ``ceil_grid(t_request) + LEAD_S``, so the upgrade's
    splice Knot is ``ceil((t_upgrade - ceil_grid(t_plain)) / dt)``."""
    return math.ceil(float(t) / float(dt) - 1e-9) * float(dt)


def _joined_lob_vel(point_mm, land_xy) -> np.ndarray:
    rise = JOINED_LOB_APEX_M * 1000.0
    h = st.CATCH_CUP_Z_MM + rise
    g = xc.G_MM_S2
    t = (math.sqrt(2.0 * (h - JOINED_LOB_RELEASE_Z_MM) / g)
         + math.sqrt(2.0 * rise / g))
    vh = (np.asarray(land_xy, dtype=float)
          - np.asarray(point_mm, dtype=float)[:2]) / t
    return np.array([vh[0], vh[1], -math.sqrt(2.0 * g * rise)])


class _UpgradeEmitter:
    """The emitter's install path over a local record for the joined walk:
    every solve charged ``solve_latency_s`` against the wire
    (``install_segment(t_install_s=...)``), the calls kept in order.  The
    plain request is modelled ON a Knot-grid node (grid phase 0), where the
    node's snap (:func:`_grid_ceil`) is a no-op.  ``fresh_cache`` (shared by
    the walks of one cell)
    reuses the fresh-origin install, which is the same pure solve at every
    gap."""

    def __init__(self, seed, cfg, limits, geom, solve_latency_s, counter,
                 fresh_cache=None):
        self.fresh_cache = fresh_cache
        self.record = None
        self.seed = seed
        self.cfg, self.limits, self.geom = cfg, limits, geom
        self.solve_latency_s = float(solve_latency_s)
        self.counter = counter
        self.calls: list = []

    def installer(self, kind, terminal, t_abs_s, *, ball_id):
        from jugglebot.motion.skills import executor as ex
        fresh = self.record is None
        key = (kind, float(t_abs_s))
        if fresh and self.fresh_cache is not None and key in self.fresh_cache:
            rec, res = self.fresh_cache[key]
        else:
            if self.counter is not None:
                self.counter[0] += 1
            rec, res, _seg = ex.install_segment(
                self.record, self.seed, kind, terminal, t_abs_s, cfg=self.cfg,
                limits=self.limits, geom=self.geom, reserve_fresh_lead=True,
                t_install_s=float(t_abs_s) + self.solve_latency_s)
            if fresh and self.fresh_cache is not None:
                self.fresh_cache[key] = (rec, res)
        if res.accepted:
            self.record = rec
        self.calls.append((kind, res))
        return res


def walk_joined_exchange(hx: xc.ExchangeConfig, wait_xy_mm, limits, geom,
                         cfg: sg.SegmentConfig, *, lead_s: float = JOINED_LEAD_S,
                         radii=JOINED_RADII_MM, counter=None,
                         t_now_s: float = 100.0,
                         solve_latency_s: float = JOINED_SOLVE_LATENCY_S,
                         gaps_s: Optional[Tuple[float, ...]] = None
                         ) -> List[SegmentVerdict]:
    """The joined exchange Throw (I-EXCH-2) over the Catch box: for each cell
    of :func:`joined_cells`, the Level CATCH a claim ``lead_s`` before
    touch-down compiles (``schedule.compile_human_catch`` with the
    ``exchange.joined_point_throw`` the policy freezes), planned as the two
    steps below at the live limits, and THE verdict
    (``exchange.joined_refusals``: the bounds from the release xy and the
    check, every reason at once).  One verdict per cell (``kind`` CATCH,
    ``idx`` 200+); a refused cell names every reason in ``message``.

    **The two steps the robot runs (I-EXCH-4, 2026-12-13).**  Each cell plans
    what ``skill_node`` does, never one solve at the claim: (1) the PLAIN
    Catch at the claim's dispatch instant (planner lead ``lead_s`` less the
    look-ahead), its install reply ``solve_latency_s`` later; (2) the joined
    Segment spliced onto that streaming Catch as ONE install at the reply's
    instant (``SkillExecutor.upgrade_live_catch``: the re-aim floor, the wire
    fence and the plan's own margin >= 0, ``require_margin``).  The cell is OK
    only when BOTH install; a refused step names its code.  The old walk
    planned the joined Segment once, as a fresh origin, at the claim lead
    with zero latency, and passed cells the robot refused.

    **The gap sweep (2026-12-14).**  Step (2) is replayed at every gap of
    ``gaps_s`` (default :func:`joined_upgrade_gaps_s`: one Knot up to
    ``solve_latency_s`` in one-Knot steps) after the plain request.  The
    request is modelled at grid phase 0, so gap ``j`` Knots splices at Knot
    ``j``: the sweep reaches every splice Knot 1..5 that any solve time and
    any grid phase can give (on the robot the splice Knot is
    ``ceil((t_upgrade - ceil_grid(t_plain)) / dt)``, :func:`_grid_ceil`).
    What phase 0 does NOT model is the origin a late phase costs: up to one
    Knot later, i.e. up to 25 ms less window for both plans.  The cell
    is OK only when EVERY gap installs; the verdict text names the WORST gap
    (the first refused, else the lowest margin, ties to the later gap) in the
    same words as before, then the sweep."""
    from jugglebot.motion.skills import executor as ex
    w = np.asarray(wait_xy_mm, dtype=float)[:2]
    point = np.array([hx.point_xy_mm[0], hx.point_xy_mm[1], hx.point_z_mm],
                     dtype=float)
    seed = rest_state(np.array([w[0], w[1], st.REST_CUP_Z_MM]))
    out: List[SegmentVerdict] = []
    for i, (name, xy) in enumerate(joined_cells(w, point, radii)):
        land = np.array([xy[0], xy[1], st.CATCH_CUP_Z_MM])
        vel = _joined_lob_vel(point, xy)
        t_land = float(t_now_s) + float(lead_s)
        check = None
        msg = ''
        steps = ''
        try:
            pt = xc.joined_point_throw(land, t_land, point, hx.apex_m,
                                       hx.joined_dwell_s, w,
                                       hx.joined_rest_tail_s)
            gaps = (tuple(float(g) for g in gaps_s) if gaps_s is not None
                    else joined_upgrade_gaps_s(solve_latency_s))
            fresh_cache: dict = {}
            runs = []               # (gap, splice knot, upgrade result)
            r1 = None
            for gap in gaps:
                plain = sc.compile_human_catch(land, vel, t_land, t_now_s,
                                               JOINED_LOOKAHEAD_S)
                emit = _UpgradeEmitter(seed, cfg, limits, geom,
                                       float(solve_latency_s), counter,
                                       fresh_cache=fresh_cache)
                exe = ex.SkillExecutor(plain, emit.installer)
                t_d = float(plain.skills[0].dispatch_s())
                exe.tick(t_d + 1e-6)         # the node's tick after dispatch
                r1 = emit.calls[0][1] if emit.calls else None
                if r1 is None or not r1.accepted:
                    break
                up = exe.upgrade_live_catch(
                    t_d + 1e-6 + gap, pt, min_lead_s=hcp.HumanCatchPolicy(
                        home_xy_mm=w).reaim_min_lead_s)
                # the splice Knot of an INSTALLED upgrade; a refused one has
                # none to report
                k_up = (int(up.result.splice_k) if up.accepted
                        and getattr(up, 'result', None) is not None else -1)
                runs.append((gap, k_up, up))
            if r1 is None or not r1.accepted:
                check = SimpleNamespace(
                    planned=False, margin=float('nan'),
                    code=str(getattr(r1, 'code', 'NO_PLAN')),
                    message='the plain Catch was refused at planner lead '
                            '%.3f s: %s' % (t_land - t_d, getattr(
                                r1, 'message', '')))
                steps = ('plain Catch REFUSED %s at planner lead %.3f s'
                         % (check.code, t_land - t_d))
            else:
                refused = [r for r in runs if not r[2].accepted]
                if refused:
                    gap, k_up, up = refused[0]
                else:
                    m_min = min(float(r[2].margin) for r in runs)
                    gap, k_up, up = [r for r in runs if float(r[2].margin)
                                     <= m_min + 1e-9][-1]
                check = SimpleNamespace(
                    planned=bool(up.accepted or up.code == ex.MARGIN),
                    margin=float(up.margin), code='OK' if up.accepted
                    else str(up.code), message=str(up.message))
                steps = ('plain Catch OK at planner lead %.3f s; upgrade %s '
                         'at lead %.3f s, margin %.3f; gap sweep %.3f-%.3f s: '
                         '%d of %d OK, worst gap %.3f s (splice Knot %s)'
                         % (t_land - t_d,
                            'OK' if up.accepted else 'REFUSED ' + str(up.code),
                            float(up.lead_s), float(up.margin),
                            gaps[0], gaps[-1], len(runs) - len(refused),
                            len(gaps), gap,
                            k_up if k_up >= 0 else 'n/a'))
        except ValueError as exc:
            msg = str(exc)
        # the claim's geometry (exchange.joined_geometry): the release xy
        # pulled in to +-60 mm, the aim capped toward the stand
        geo = xc.joined_geometry(land, point)
        rel_xy = np.asarray(geo.release_xy_mm, dtype=float)
        aim = np.asarray(geo.aim_mm, dtype=float)
        reasons = xc.joined_refusals(rel_xy, point, hx.apex_m, hx.bounds,
                                     check=check)
        if msg and check is None:
            reasons = reasons + ((xc.JOINED_CONFIG, msg),)
        ok = not reasons
        margin = float('nan') if check is None else float(check.margin)
        try:
            # the release Tilt: the Cup axis along the take-off velocity
            rel3 = np.array([rel_xy[0], rel_xy[1], st.RELEASE_CUP_Z_MM])
            v = mt.takeoff_velocity(rel3, aim, xc.flight_to_point_s(
                st.RELEASE_CUP_Z_MM, aim[2], hx.apex_m))
            tilt = '%.1f deg' % math.degrees(math.atan2(
                float(np.hypot(v[0], v[1])), float(v[2])))
        except ValueError:
            tilt = 'n/a'
        out.append(SegmentVerdict(
            idx=200 + i, kind=CATCH, ball='Ball 1', site=name,
            target='Partner point', flight_frac=0.0, ok=ok,
            code='OK' if ok else reasons[0][0], margin=margin, binding=None,
            leg=None, t_s=None,
            message=('joined %s: Catch-to-release (Dwell) %.2f s, release '
                     '(%.0f, %.0f) mm, stand (%.0f, %.0f, %.0f) mm %.0f mm '
                     'from the release, aim (%.0f, %.0f, %.0f) mm %.0f mm '
                     'short of the stand, release Tilt %s, margin %.3f, '
                     'tail %.2f s, lead %.2f s; %s%s' % (
                         name, hx.joined_dwell_s, rel_xy[0], rel_xy[1],
                         point[0], point[1], point[2],
                         float(np.hypot(*(point[:2] - rel_xy))),
                         aim[0], aim[1], aim[2], geo.short_mm, tilt, margin,
                         hx.joined_rest_tail_s, lead_s, steps or 'no plan',
                         '' if ok else ': ' + xc.format_joined_refusals(
                             reasons))),
            release=name, seed='rest at W',
            solved=check is not None and bool(check.planned)))
    return out


#: The chained walk's grid (3B2H, 2026-12-14): C's Catch cells (W, then these
#: radii toward / away from / left / right of the Partner bearing), C's Delta
#: (touch-down after B's release) and the solve latency, charged on EVERY solve
#: and swept over the observed range (min / p50 / p90 of the 65 upgrade lines
#: of 2026-12-14: 0.081 / 0.115 / 0.150; max 0.176).
CHAINED_RADII_MM = (60.0, 120.0)
#: The service's Delta grid spans the chained band (0.515-1.10 s): the
#: minimum, the kink where the plain Catch's span cap takes over (0.625: the
#: Splice moves from 0.075 s after B's release to Delta - 0.55), the Splice
#: reaching B's record end (about 0.955) and the maximum.  The 0.01-0.02 s
#: grid around each boundary is :data:`CHAINED_DELTAS_FINE_S` (a test and
#: the logbook's probe run it; the service keeps this one for its runtime).
CHAINED_DELTAS_S = (0.515, 0.57, 0.625, 0.70, 0.80, 0.90, 1.00, 1.10)
CHAINED_DELTAS_FINE_S = (0.515, 0.52, 0.53, 0.55, 0.57, 0.60, 0.62, 0.625,
                         0.63, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.94,
                         0.96, 1.00, 1.09, 1.10)
CHAINED_LATENCIES_S = (0.08, 0.115, 0.15)
#: One 40 Hz poll period (s): the claim lands in ``(L* - tick, L*]``.
CHAIN_POLL_TICK_S = 0.025


def chain_claim_leads_s(l_star: float, hx: xc.ExchangeConfig) -> List[float]:
    """The claim leads the walk plans for one Delta (the worst is kept):
    ``L*`` (the poll lands exactly on the plan instant) and ``L*`` less two
    40 Hz ticks (one tick of phase plus one late or skipped tick), the
    latter raised to ``chain_min_plan_lead_s`` (the policy claims nothing
    under it).  A lob first SEEN after its plan instant is claimed anywhere
    down to that minimum; that case is not walked (see the logbook)."""
    floor = float(hx.chain_min_plan_lead_s)
    late = max(floor, float(l_star) - 2 * CHAIN_POLL_TICK_S)
    return [float(l_star)] + ([late] if abs(late - l_star) > 1e-9 else [])


@dataclasses.dataclass(frozen=True)
class ChainedVerdict:
    """One (C cell, Delta, latency) of the chained walk: the worst of the
    claim leads the 40 Hz poll can plan at (:func:`chain_claim_leads_s`)."""
    cell: str
    delta_s: float
    latency_s: float
    lead_s: float
    ok: bool
    code: str
    margin: float
    stage: str
    message: str

    def line(self) -> str:
        return ('%s chained %s, Delta %.2f s, latency %.3f s, plan lead '
                '%.3f s: %s, margin %.3f (%s: %s)' % (
                    'OK' if self.ok else 'REFUSED', self.cell, self.delta_s,
                    self.latency_s, self.lead_s, self.code, self.margin,
                    self.stage, self.message))


def chained_summary(rows: List[ChainedVerdict]) -> str:
    """``chained OK N of M cells; worst margin X at <cell>, Delta D, latency
    L`` (the worst margin over the OK cells; every refused cell has its own
    line naming its code)."""
    cells = [r for r in rows if r.stage != 'B']      # B's row is not a cell
    n_b = len(rows) - len(cells)
    n_ok = sum(1 for r in cells if r.ok)
    oks = [r for r in cells if r.ok and math.isfinite(r.margin)]
    worst = min(oks, key=lambda r: r.margin) if oks else None
    return 'chained OK %d of %d cells; %s%s' % (
        n_ok, len(cells),
        ('worst margin %.3f at %s, Delta %.2f s, latency %.3f s' % (
            worst.margin, worst.cell, worst.delta_s, worst.latency_s))
        if worst is not None else 'no cell planned',
        ('; B itself refused at %d latency(ies)' % n_b) if n_b else '')


def walk_chained_exchange(hx: xc.ExchangeConfig, wait_xy_mm, limits, geom,
                          cfg: sg.SegmentConfig, *,
                          radii=CHAINED_RADII_MM, deltas=CHAINED_DELTAS_S,
                          latencies_s=CHAINED_LATENCIES_S,
                          both_lead_ends: bool = True, counter=None,
                          t_now_s: float = 100.0) -> List[ChainedVerdict]:
    """The chained exchange (I-EXCH-5) on the real planner, one verdict per
    (C cell, Delta, latency), every refusal reported (not the first).

    The robot's sequence (``skill_node``, unit 2): B's PLAIN Catch from a
    Level rest at the wait Site at lead :data:`JOINED_LEAD_S`, then B's joined
    upgrade one solve later (Dwell ``hx.joined_dwell_s``, the launch release
    shape in ``cfg``, the live Sitting ``limits``); then C's PLAIN Catch
    compiled at the claim instant ``t_C - L`` for every ``L`` of
    :func:`chain_claim_leads_s` (``L*`` from ``exchange.chain_plan_lead_s``,
    the plan instant a fixed time before B's release; with
    ``both_lead_ends`` the worst is kept, else ``L*`` only), asked IN the
    claim tick as the node asks it, its verdict window opened
    ``CHAIN_CATCH_OPEN_AFTER_RELEASE_S`` after B's release, spliced after B's
    release on B's streaming record, then C's joined upgrade (re-aim floor,
    ``require_margin``) one solve later, and THE verdict
    ``exchange.joined_refusals`` over C's release xy.  EVERY solve is charged
    ``latency`` (``install_segment(t_install_s=ask + latency)``); the sweep is
    ``latencies_s``, never one value.  The lateral offsets of ``hx`` apply to
    both Balls.  Nothing is tuned: the walk reports what the planner says."""
    from jugglebot.motion.skills import executor as ex
    w = np.asarray(wait_xy_mm, dtype=float)[:2]
    point = np.array([hx.point_xy_mm[0], hx.point_xy_mm[1], hx.point_z_mm],
                     dtype=float)
    seed = rest_state(np.array([w[0], w[1], st.REST_CUP_Z_MM]))
    rel_off = (None if float(hx.release_lateral_mm) == 0.0 else
               float(hx.release_lateral_mm) * xc.lateral_unit(w, point[:2]))
    reaim = hcp.HumanCatchPolicy(home_xy_mm=w).reaim_min_lead_s
    cells = joined_cells(w, point, radii)

    def throw(land, t_land):
        return xc.joined_point_throw(
            land, t_land, point, hx.apex_m, hx.joined_dwell_s, w,
            hx.joined_rest_tail_s, release_offset_mm=rel_off,
            aim_lateral_mm=hx.aim_lateral_mm)

    out: List[ChainedVerdict] = []
    b_ok = None            # (B's record, its latency) of the last B that planned
    for lat in latencies_s:
        # ball B at W: the plain Catch then the joined upgrade
        b_land = np.array([w[0], w[1], st.CATCH_CUP_Z_MM])
        t_b = float(t_now_s) + JOINED_LEAD_S
        emit_b = _UpgradeEmitter(seed, cfg, limits, geom, float(lat), counter)
        b_fail = None
        try:
            plain_b = sc.compile_human_catch(
                b_land, _joined_lob_vel(point, w), t_b, float(t_now_s),
                JOINED_LOOKAHEAD_S)
            # the node's executor dispatches with the look-ahead the compile
            # used, so the plain install is asked IN the claim tick
            # (t_now_s), not one look-ahead later (2026-12-15)
            ex_b = ex.SkillExecutor(plain_b, emit_b.installer,
                                    dispatch_lookahead_s=JOINED_LOOKAHEAD_S)
            ex_b.tick(float(t_now_s) + 1e-6)
            if not emit_b.calls or not emit_b.calls[-1][1].accepted:
                r = emit_b.calls[-1][1] if emit_b.calls else None
                b_fail = ('B_PLAIN_%s' % getattr(r, 'code', 'NO_PLAN'),
                          float('nan'), 'B plain Catch refused')
            else:
                up_b = ex_b.upgrade_live_catch(
                    float(t_now_s) + 1e-6 + float(lat), throw(b_land, t_b),
                    min_lead_s=reaim)
                if not up_b.accepted:
                    b_fail = ('B_UPGRADE_%s' % up_b.code, float(up_b.margin),
                              'B joined upgrade refused')
        except ValueError as exc:
            b_fail = ('B_CONFIG', float('nan'), str(exc)[:100])
        rec_b = emit_b.record
        b_note = ''
        if b_fail is not None:
            # B itself is refused at this latency, so no chain exists there:
            # say so ONCE, then still plan C behind a B planned at the
            # largest earlier latency B survived, so C's own figure is
            # reported (never silently dropped)
            out.append(ChainedVerdict(
                'B at W (every cell)', float('nan'), float(lat),
                JOINED_LEAD_S, False, b_fail[0], b_fail[1], 'B', b_fail[2]))
            if b_ok is None:
                continue
            rec_b, b_note = b_ok[0], 'B planned at %.3f s: ' % b_ok[1]
        else:
            b_ok = (rec_b, float(lat))
        t_rel = t_b + float(hx.joined_dwell_s)
        for name, xy in cells:
            land = np.array([xy[0], xy[1], st.CATCH_CUP_Z_MM])
            vel = _joined_lob_vel(point, xy)
            geo = xc.joined_geometry(land, point, rel_off, hx.aim_lateral_mm)
            for delta in deltas:
                l_star = xc.chain_plan_lead_s(delta, hx)
                leads = (chain_claim_leads_s(l_star, hx) if both_lead_ends
                         else [l_star])
                worst = None
                for lead in leads:
                    v = _chained_one(hx, ex, name, land, vel, geo, point, w,
                                     seed, cfg, limits, geom, rec_b, t_rel,
                                     float(delta), float(lead), float(lat),
                                     reaim, throw, counter)
                    if (worst is None or (worst.ok and not v.ok)
                            or (worst.ok == v.ok and v.margin < worst.margin)):
                        worst = v
                out.append(dataclasses.replace(
                    worst, message=b_note + worst.message))
    return out


def _chained_one(hx, ex, name, land, vel, geo, point, w, seed, cfg, limits,
                 geom, rec_b, t_rel, delta, lead, lat, reaim, throw, counter
                 ) -> ChainedVerdict:
    """C's plain Catch at plan lead ``lead`` spliced onto B's record, then C's
    joined upgrade: one :class:`ChainedVerdict`.  Tick quantisation: the node
    asks the plain install in the claim tick itself (the executor's dispatch
    look-ahead equals the compile look-ahead) and the upgrade in the same tick
    one plain solve later (`_jx_upgrade_service`), so the 40 Hz phase is the
    claim's lead (``lead``, the caller plans every claim lead), not a
    further delay; pinned by the node test
    ``test_the_plain_and_the_upgrade_are_asked_in_the_claim_tick``.  Like
    the node, the walk's executors dispatch with the compile look-ahead
    (``dispatch_lookahead_s``), so the plain install is asked AT the claim
    instant (``t_C - lead``) and the upgrade one solve later (2026-12-15;
    before, the walk asked both 0.05 s late, pessimistic by 0.05 s of
    lead)."""
    t_c = t_rel + delta
    nan = float('nan')

    def verdict(ok, code, margin, stage, msg):
        return ChainedVerdict(name, delta, lat, lead, ok, code, margin, stage,
                              msg)
    try:
        plain_c = sc.compile_human_catch(
            land, vel, t_c, t_c - lead, JOINED_LOOKAHEAD_S,
            catch_open_abs_s=t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S)
        pt_c = throw(land, t_c)
    except ValueError as exc:
        return verdict(False, 'C_COMPILE', nan, 'C', str(exc)[:100])
    emit = _UpgradeEmitter(seed, cfg, limits, geom, lat, counter)
    emit.record = rec_b
    ex_c = ex.SkillExecutor(plain_c, emit.installer,
                            dispatch_lookahead_s=JOINED_LOOKAHEAD_S)
    t_p = t_c - lead                     # the claim tick (the plan instant)
    ex_c.tick(t_p + 1e-6)
    if not emit.calls:
        return verdict(False, 'C_PLAIN_NO_PLAN', nan, 'C plain',
                       'no install was asked')
    r1 = emit.calls[-1][1]
    if not r1.accepted:
        return verdict(False, 'C_PLAIN_%s' % r1.code,
                       float(getattr(r1, 'margin', nan)), 'C plain',
                       str(getattr(r1, 'message', ''))[:100])
    up = ex_c.upgrade_live_catch(t_p + 1e-6 + lat, pt_c, min_lead_s=reaim)
    check = SimpleNamespace(
        planned=bool(up.accepted or up.code == ex.MARGIN),
        margin=float(up.margin), code='OK' if up.accepted else str(up.code),
        message=str(up.message))
    reasons = xc.joined_refusals(geo.release_xy_mm, point, hx.apex_m,
                                 hx.bounds, check=check,
                                 aim_lateral_mm=hx.aim_lateral_mm)
    if reasons:
        return verdict(False, reasons[0][0], float(up.margin), 'C upgrade',
                       xc.format_joined_refusals(reasons)[:160])
    return verdict(True, 'OK', float(up.margin), 'C upgrade',
                   'upgrade lead %.3f s' % float(up.lead_s))


#: The chained walk's reply cache (one entry per config, limits and cell):
#: the full grid is about 15-20 s on an idle Jetson, so a second ask is free.
_CHAINED_CACHE: 'collections.OrderedDict' = collections.OrderedDict()


def chained_reply_lines(hx: xc.ExchangeConfig, wait_xy_mm, limits, geom,
                        cfg: sg.SegmentConfig) -> List[str]:
    """What ``skills/nominate`` appends for ``chained=1``: the summary line
    (:func:`chained_summary`, the grid size and the solve count), then EVERY
    refused (cell, Delta, latency) with its code and margin.  The full grid
    service grid runs (:data:`CHAINED_DELTAS_S`, 216 verdicts, up to two
    claim leads each; the finer :data:`CHAINED_DELTAS_FINE_S` is the probe's
    and a test's, kept off the service for its runtime)."""
    key = (hx, limits_key(limits), tuple(np.asarray(wait_xy_mm, float)[:2]),
           cfg)
    hit = _CHAINED_CACHE.get(key)
    if hit is not None:
        _CHAINED_CACHE.move_to_end(key)
        return list(hit)
    t0 = time.perf_counter()
    counter = [0]
    rows = walk_chained_exchange(hx, wait_xy_mm, limits, geom, cfg,
                                 counter=counter)
    lines = ['%s (grid: %d cells x Delta %s s x latency %s s, the plan '
             'instant and one late tick, %d solves, %.0f s; B planned from a '
             'Level rest at W)' % (
                 chained_summary(rows), len(joined_cells(
                     wait_xy_mm, (hx.point_xy_mm[0], hx.point_xy_mm[1], 0.0),
                     CHAINED_RADII_MM)),
                 '/'.join('%.2f' % d for d in CHAINED_DELTAS_S),
                 '/'.join('%.3f' % d for d in CHAINED_LATENCIES_S),
                 counter[0], time.perf_counter() - t0)]
    lines += [r.line() for r in rows if not r.ok]
    _CHAINED_CACHE[key] = tuple(lines)
    while len(_CHAINED_CACHE) > 8:
        _CHAINED_CACHE.popitem(last=False)
    return lines


def _chain_seed(seg) -> uc.CycleState:
    """The rest state a rest-terminal Segment leaves the machine in (the
    executor's ``_rest_seed``)."""
    return uc.CycleState.at_rest(
        np.asarray(seg.plan.pose[-1], dtype=float),
        float(seg.plan.hand_rev[-1]),
        levelling_correction=getattr(seg.meta, 'levelling_correction', None),
        levelling_source=getattr(seg.meta, 'levelling_source', None))


def walk_held_tilt_chain(pat: HumanCatchPattern, schedule, limits, geom, cfg,
                         counter=None) -> List[SegmentVerdict]:
    """FEAT-74 P3: the whole chain of a tilted ``human_catch`` goal, planned
    before motion (I-ADMIT-2), one verdict per Segment, EVERY refusal reported:

    0. the opening REST, level to the Tilt at the wait Site over ``PRETILT_S``;
    1. the nominal CATCH (``schedule``'s one Skill: a vertical arrival at the
       wait Site, ``fixed_tilt``), seeded by the opening REST's terminal;
    2. the RETURN REST (Tilt held, over ``max(return_s, PRETILT_S)``);
    3. the closing level REST (Tilt to level, over ``PRETILT_S``: the exit
       P4's ``_hc_close`` installs).

    A Segment that planned but sits under the margin (``MARGIN``) seeds the
    next from its own terminal.  One the planner refused outright has no
    terminal: the next is walked from a PROXY, the same Segment planned at
    4x the Sitting limits (``SegmentVerdict.seed`` names it), so a later
    refusal still shows; if that refuses too the next is ``NOT_PLANNED``.
    Rungs are not walked (no Throw: no commanded-flight rung)."""
    skill = schedule.skills[0]
    wait_rest = np.asarray(pat.sites[0].rest_site_mm(), dtype=float)
    tilt = (float(pat.tilt[0]), float(pat.tilt[1]))
    relaxed = limits.with_sitting_limits(
        leg_vel_mmps=4.0 * float(limits.leg_vel_mmps),
        leg_acc_mmps2=4.0 * float(limits.leg_acc_mmps2),
        leg_jerk_mmps3=4.0 * float(limits.leg_jerk_mmps3))
    t_cat = float(skill.t_abs_s) - float(skill.window_s)
    lp = skill.landing_prior
    ret_s = max(float(pat.return_s), sc.PRETILT_S)
    steps = [
        ('opening REST to the Tilt', REST, 'W',
         sg.RestTerminal(rest_site_mm=wait_rest, t_rest_s=sc.PRETILT_S,
                         tilt=tilt, holds_ball=False)),
        ('nominal CATCH at the Tilt', CATCH, skill.site.name, None),
        ('RETURN REST at the Tilt', REST, 'W',
         sg.RestTerminal(rest_site_mm=wait_rest, t_rest_s=ret_s, tilt=tilt,
                         holds_ball=False)),
        ('closing level REST', REST, 'W',
         sg.RestTerminal(rest_site_mm=wait_rest, t_rest_s=sc.PRETILT_S,
                         tilt=(0.0, 0.0), holds_ball=False)),
    ]
    verdicts: List[SegmentVerdict] = []
    seed, seed_note = rest_state(wait_rest), 'rest'
    for idx, (what, kind, site, term) in enumerate(steps):
        v = SegmentVerdict(idx=idx, kind=kind, ball='Ball 1' if kind == CATCH
                           else sc.ball_label(0), site=site, target=None,
                           flight_frac=0.0, ok=True, code='OK',
                           margin=float('nan'), binding=None, leg=None,
                           t_s=None, message=what, seed=seed_note)
        if seed is None:
            v.ok, v.code = False, 'NOT_PLANNED'
            v.message = '%s: its seed was refused at skill %d' % (what, idx - 1)
            verdicts.append(v)
            continue
        if kind == CATCH:
            term = _terminal_on_segment_clock(CATCH, sg.CatchTerminal(
                landing_mm=np.asarray(lp.pos_mm, dtype=float),
                landing_vel_mm_s=np.asarray(lp.vel_mm_s, dtype=float),
                t_land_s=float(lp.t_land_abs_s),
                rest_site_mm=skill.site.rest_site_mm(), then_throw=None,
                hold_tilt=None, receive_tilt=None,
                fixed_tilt=skill.fixed_tilt,
                banking_scale=float(skill.banking_scale)), t_cat)
        v.solved = True
        if counter is not None:
            counter[0] += 1
        seg = None
        try:
            seg = sg.plan_segment(kind, seed, term, cfg, limits, geom)
        except uc.CycleInfeasible as exc:
            rep = exc.report
            v.ok, v.code = False, exc.code
            v.margin = adm.margin(rep, limits)
            v.binding, v.peaks = _binding(rep, limits)
            if rep is not None and getattr(rep, 'peak_leg_index', None) is not None:
                v.leg, v.t_s = int(rep.peak_leg_index), float(rep.peak_leg_t_s)
            v.message = '%s: %s' % (what, '; '.join(exc.reasons))
            verdicts.append(v)
            try:     # the PROXY terminal for the next Segment's seed
                if counter is not None:
                    counter[0] += 1
                px = sg.plan_segment(kind, seed, term, cfg, relaxed, geom)
                seed, seed_note = (_chain_seed(px),
                                   'PROXY: %s planned at 4x limits (skill %d '
                                   'refused %s)' % (what, idx, v.code))
            except uc.CycleInfeasible:
                seed, seed_note = None, ''
            continue
        rep = seg.meta.report
        v.margin = adm.margin(rep, limits)
        v.binding, v.peaks = _binding(rep, limits)
        if not v.margin >= 0.0:
            v.ok, v.code = False, 'MARGIN'
            v.seed = seed_note
        seed, seed_note = _chain_seed(seg), 'release of skill %d' % idx
        verdicts.append(v)
    return verdicts


def _first_refusal(rep) -> Optional[SegmentVerdict]:
    for v in rep.verdicts:
        if not v.ok:
            return v
    return None


def _quick_pass(config, limits, geom, focus: SegmentVerdict, counter) -> bool:
    """The trial at the focus rung only, up to and including the focus
    Segment: a refusal anywhere on that prefix fails (only a pass here earns
    the full nomination that confirms it)."""
    try:
        schedule = compile_schedule(config)
    except ValueError:
        return False
    vs = plan_nominal(schedule, limits, geom, segment_config(config),
                      focus.flight_frac, stop_after=focus.idx, counter=counter)
    return all(v.ok for v in vs)


_PARAM_FIELD = {'apex': 'apex_m', 'separation': 'separation_mm',
                'dwell': 'dwell_s'}


def search_trials(config: NominationConfig) -> Dict[str, List[tuple]]:
    """``{parameter: [(direction, trial config), ...]}`` on the operator's
    grid, in search order (see the ``SEARCH_STEPS`` constants)."""
    out: Dict[str, List[tuple]] = {}
    c = config
    apex_tr = []
    for k in range(1, SEARCH_STEPS + 1):
        a = round(c.apex_m - APEX_STEP_M * k, 3)
        a2 = (None if c.apex_m_ball2 is None
              else round(c.apex_m_ball2 - APEX_STEP_M * k, 3))
        if a <= APEX_STEP_M or (a2 is not None and a2 <= APEX_STEP_M):
            break
        apex_tr.append(('down', dataclasses.replace(c, apex_m=a, apex_m_ball2=a2)))
    out['apex'] = apex_tr
    if c.pattern != 'self_toss':
        sep_tr = []
        for k in range(1, SEARCH_STEPS + 1):
            s = round(c.separation_mm - SEPARATION_STEP_MM * k, 3)
            if s <= 0.0:
                break
            sep_tr.append(('down', dataclasses.replace(c, separation_mm=s)))
        out['separation'] = sep_tr
    tf = sc.flight_s(min(c.apex_m, c.apex_m_ball2 or c.apex_m))
    ups = [round(c.dwell_s + DWELL_STEP_S * k, 3)
           for k in range(1, SEARCH_STEPS + 1)]
    downs = [round(c.dwell_s - DWELL_STEP_S * k, 3)
             for k in range(1, SEARCH_STEPS + 1)]
    if c.pattern in ('oval_1ball', 'oval_1ball_fed'):
        order = [('up', d) for d in ups]
    else:
        order = []
        for d_, u_ in zip(downs, ups):
            order += [('down', d_), ('up', u_)]
    out['dwell'] = [(direction, dataclasses.replace(c, dwell_s=d))
                    for direction, d in order if 0.0 < d < tf]
    return out


def workspace_ok(config: NominationConfig) -> bool:
    """Every Site's ``|xy| + WORKSPACE_HALF_EXTENT_MM`` inside
    ``CupCycleConfig().workspace_xy_m`` (``columns_sites`` ValueError ->
    False).  Self-toss: True (its Site does not move with a parameter)."""
    if config.pattern in ('self_toss', HUMAN_CATCH):
        return True
    try:
        if config.pattern == 'polygon_walk':
            sites = st.polygon_sites(config.polygon_n, config.separation_mm)
        elif config.pattern == sc.CENTRE_ORBIT:
            sites = st.centre_orbit_sites(config.separation_mm,
                                          config.orbit_n)
        else:
            sites = st.columns_sites(
                config.separation_mm,
                config.angle_deg if config.pattern == 'columns_turned'
                else 0.0)
    except ValueError:
        return False
    lim = float(cc.CupCycleConfig().workspace_xy_m) * 1000.0
    return all(math.hypot(s.cup_mm[0], s.cup_mm[1]) + WORKSPACE_HALF_EXTENT_MM
               <= lim + 1e-9 for s in sites)


def _search_nearest(rep: NominationReport, limits, geom, rungs) -> None:
    """Fill ``rep.nearest`` (one entry per parameter for which a viable value
    exists within :data:`SEARCH_STEPS`) and the search bookkeeping."""
    t0 = time.perf_counter()
    focus = _first_refusal(rep) if rep.verdicts else None  # COMPILE: no focus
    counter = [0]
    n_full = 0
    nearest = []
    trace = []
    for param, trials in search_trials(rep.config).items():
        for direction, trial in trials:
            val = getattr(trial, _PARAM_FIELD[param])
            if param == 'separation' and not workspace_ok(trial):
                trace.append((param, val, 'workspace'))
                continue
            if focus is not None and not _quick_pass(trial, limits, geom,
                                                     focus, counter):
                trace.append((param, val, 'quick-refused'))
                continue
            full = nominate(trial, limits, geom, rungs=rungs, search=False)
            n_full += 1
            counter[0] += full.solves
            trace.append((param, val, 'OK' if full.ok else 'refused'))
            if full.ok:
                nearest.append((param, val, full.summary()))
                break
    rep.nearest = nearest
    rep.search_done = True
    rep.searched = n_full
    rep.search_solves = counter[0]
    rep.search_wall_s = time.perf_counter() - t0
    rep.search_trace = trace
    rep.search_note = ('' if nearest else
                       'no viable configuration within %d steps of apex / '
                       'separation / dwell' % SEARCH_STEPS)
