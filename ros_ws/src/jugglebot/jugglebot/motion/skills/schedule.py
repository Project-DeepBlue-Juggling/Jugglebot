"""When a skill happens on the shared CAN wall clock (plan § 2.2 / § 2.4).

A :class:`Schedule` is a tuple of :class:`Skill` objects, each carrying the
EVENT instant it aims at (a release, a touch-down, or an at-rest-by time) and
the window the segment plans over to get there. :func:`compile_columns` builds
the columns pattern's schedule (plan § 1.2 / § 2.4): two sites, each running
its own self-toss, half a beat out of phase. Pure Python + numpy, no ROS
imports.
"""

from __future__ import annotations

import dataclasses
import math
from typing import List, Optional, Tuple

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills.segments import CATCH, KINDS, REST, THROW
from jugglebot.motion.skills.sites import (CATCH_CUP_Z_MM,
                                           ORBIT_ODD_THROW_COUNT,
                                           REST_CUP_Z_MM, REST_HAND_REV,
                                           ROTATING_APEX_PAIR_UNEQUAL,
                                           ROTATING_NEEDS_HOLDING_START,
                                           ROTATING_PHANTOM_REFUSED,
                                           ROTATING_WITH_ORBIT, Site,
                                           check_rotating_step,
                                           rotating_sites)
from jugglebot.motion.trajectory import ballistics_bc
from jugglebot.motion.trajectory import tilt_geometry as tg

#: SI gravity magnitude (m/s²) — the same number ``cup_cycle.GRAVITY`` /
#: ``ballistics_bc.G_VEC_MMS2`` already carry (9806 mm/s²), read off
#: ``ballistics_bc`` rather than restated so this module's ballistic timing
#: can never drift from the QP's own equality.
_G_SI = ballistics_bc.GRAVITY_MMS2 / 1000.0

#: A window shorter than this is not a window a segment can plan into —
#: ``feasibility.validate_cycle``'s per-knot passes need a handful of knots to
#: measure a jerk or a hand span at all.  Four knots at the fixed 40 Hz grid,
#: and it is the SAME floor ``executor.install_segment`` measures
#: ``WINDOW_TOO_SHORT`` against: one number, two uses.
MIN_WINDOW_KNOTS = 4
MIN_WINDOW_S = MIN_WINDOW_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)

# ── The wire-read budget (plan § 2.4) ────────────────────────────────────────
#
# These numbers are ONE budget — how much of a knot grid the solve may
# spend before the can-bridge has read past the splice — so they live together,
# and they live HERE rather than in ``executor`` because a skill states its own
# dispatch rule (:attr:`Skill.lead_s`) and ``schedule`` may not import
# ``executor`` (``executor`` imports ``schedule``).  ``executor`` imports them
# back by name, so ``executor.LEAD_S`` still resolves to this object.

#: ``trajectory_op.emit_lead_knots``: the emitter stamps tick ``t_k``'s frame
#: for knot ``t_k + EMIT_LEAD_KNOTS*dt`` (``trajectory_node._emit_once`` reads
#: THIS name, one spelling).  Only 0 and 1 are designed (INVARIANTS I-WIRE-7).
EMIT_LEAD_KNOTS = int(hw.JB_TRAJ_EMIT_LEAD_KNOTS)
if EMIT_LEAD_KNOTS not in (0, 1):
    raise ValueError(
        'emit_lead_knots=%d: only 0 and 1 are designed (fresh-REST onset '
        'budget, SCHED_QUEUE_LEN)' % EMIT_LEAD_KNOTS)

#: ``trajectory_op.committed_knots`` (C): the leading Knots of every Setpoint
#: frame the planner guarantees never to change once the frame is published
#: (INVARIANTS I-WIRE-8 proposed; FW 56 (the stall work, formerly called FW 54) accepts a late successor without a
#: continuity test while the playing frame is inside its committed cover, so a
#: committed Knot an install changed would be played and then stepped off).
#: Read ONCE, here, from the generated constant the emitter also stamps on the
#: wire (``emitter.COMMITTED_KNOTS``, the same ``JB_TRAJ_COMMITTED_KNOTS``).
#: Below 3 is refused: f(C) = C would SHORTEN the FW 53 horizon the planner has
#: always kept, and FW 53 itself plays every Knot of a 3-Knot frame.
COMMITTED_KNOTS = int(hw.JB_TRAJ_COMMITTED_KNOTS)
if COMMITTED_KNOTS < 3:
    raise ValueError(
        'committed_knots=%d: the planner keeps at least the FW 53 three-knot '
        'wire read (a shorter committed region would shorten every splice '
        'horizon)' % COMMITTED_KNOTS)

# ── f(C): the first Knot an install may change (I-WIRE-8 derivation) ─────────
#
# Emit lead L, committed depth C, plan origin t0 anywhere (on- or off-grid with
# respect to the emitter ticks), knot dt.  A splice at plan knot ``k_s`` keeps
# the head through ``k_s`` (``uc.splice_at``: knot ``k_s`` is the seam, seeded
# from ``state_at_knot``), so it changes only plan times ``> t0 + k_s*dt``.
#   * The install is checked at the NODE's clock ``t`` immediately before the
#     swap (``install_segment``'s fresh clock read in-process, the reply-transit
#     guard ``_reply_outran_wire`` across the worker pipe: the solve hand-back
#     is BEFORE the check, so it costs budget, never horizon).  The check
#     accepts iff ``k_s > floor((t - t0)/dt) + W``, so the first changed time is
#     ``> t + W*dt``.
#   * Install flight (check -> swap under ``_plan_lock``, microseconds) is
#     allowed up to one tick: every frame published before the swap has its
#     tick ``t_k < t + dt``, whatever the tick phase, and is stamped
#     ``t_k + L*dt``.  Its committed Knots end at ``t_k + (L + C - 1)*dt
#     < t + (L + C)*dt``.
#   * So no committed Knot of any published frame changes iff
#     ``W >= L + C``; ``W = L + C - 1`` fails at an off-grid origin with the
#     tick a hair before ``t + dt`` (the committed end lands past the seam).
# Hence WIRE_READ_BASE_KNOTS = f(C) = C: (C - 1) knots of committed lookahead
# after the stamp + 1 knot of install flight.  f(3) = 3 is exactly the old
# literal ("the bridge's 2-knot u1/u2 lookahead + 1 knot of install flight"),
# so at the default C = 3 every constant below is bit-identical.  The frame's
# TENTATIVE Knots (C..N-1) and the frame depth N are NOT a horizon: an install
# may change them (FW 56 resume-tests a promotion there).  The emitter's
# handoff release (``_emit_once``: ``tau > (N-1)*dt``) is not an install
# horizon either: it only decides when the StreamHandoff view is dropped, and
# holding it past ``(C-1)*dt`` keeps it at least as long as any committed Knot
# that reaches back before a fresh origin.

#: The can-bridge's committed lookahead (C - 1 Knots after the stamp) plus one
#: knot of install flight: f(C) = C, 3 at the default depth (the emit-lead-0
#: value of :data:`WIRE_READ_KNOTS`).
WIRE_READ_BASE_KNOTS = COMMITTED_KNOTS

#: Knots of the plan the WIRE has already read past the install instant: the
#: can-bridge's committed lookahead ((C-1) knots, 2 at the default C = 3; see
#: the f(C) derivation above) plus one knot for the install's own flight time
#: (``project_canbridge_facts``: the 500 Hz interpolator consumes the knot pair
#: bracketing its own clock, so the knot at ``floor(τ/dt)`` is spent and the two
#: after it are in hand).  A splice at or before ``floor(τ/dt) + 3`` would
#: rewrite trajectory the Teensy is already interpolating.  The emitter's lead
#: adds its own knots: the last frame sent before the install already carries
#: ``u2 = floor(tau/dt) + EMIT_LEAD_KNOTS + 2`` (INVARIANTS I-WIRE-7).
WIRE_READ_KNOTS = WIRE_READ_BASE_KNOTS + EMIT_LEAD_KNOTS

#: Knots of solve budget every dispatch must leave — the ONE number the
#: measured solve sizes, and the reason both leads below are what they are.
#:
#: 6 knots = 0.150 s.  Measured on the ROBOT, under sitting load (bag
#: recording, GUI, the tracker fit), 2026-09-18 sitting
#: (``temp/logs/launch_r2gate_20260918_1325.log``; CATCH ``install_segment``
#: plan times, n=51): **min 40.1, p50 76.4, p90 111.0, p95 113.4, max
#: 134.2 ms**.  So 0.150 s = p95 + one knot of margin, and it also clears the
#: measured MAX by 16 ms.  The earlier 26–34 ms figure this budget was sized
#: on (``tools/probes/skills_segment_sweep.py``, 2026-09-12,
#: ``temp/probes/skills_segment_run2.md``) was measured OFFLINE on an idle
#: Jetson and understates the loaded solve by 3-4×: at 3 knots (75 ms) of
#: budget, **16 of 23 catch attempts in that sitting refused
#: ``SPLICE_TOO_LATE``** ("the solve took 0.093–0.125 s … budget 0.083–0.100 s
#: from dispatch").
#:
#: The cost of every knot here is paid twice: each dispatch splices 25 ms
#: further ahead, and ``executor.CATCH_FREEZE_S`` (= :data:`LEAD_S` + dt) grows
#: with it, so the window in which a catch may still be RE-AIMED from the
#: tracker shrinks by the same amount.  Do not widen it to buy comfort — widen
#: it only against a measurement, and prefer making the solve faster.
SOLVE_BUDGET_KNOTS = 6

#: Knots of lead between "now" and the earliest knot a splice may land on.
#:
#: ``WIRE_READ_KNOTS + SOLVE_BUDGET_KNOTS`` knots (9 = 0.225 s at emit lead 0,
#: 10 = 0.250 s at lead 1) at the fixed 40 Hz grid: :data:`WIRE_READ_KNOTS` (spent
#: before the solve begins) + :data:`SOLVE_BUDGET_KNOTS` (6).  Derived, so the
#: budget is stated in exactly one place — ``executor``'s ``SPLICE_TOO_LATE``
#: measures ``(k_s - WIRE_READ_KNOTS) * dt`` against the same arithmetic.
#: History: 4 knots (2026-09-12) left 1 knot of budget and refused on the first
#: handoff; 6 knots left 3 (75 ms) and refused 16 of 23 catches on the loaded
#: robot (2026-09-18) — see :data:`SOLVE_BUDGET_KNOTS` for both measurements.
LEAD_KNOTS = WIRE_READ_KNOTS + SOLVE_BUDGET_KNOTS

#: Seconds of lead, derived — never a second copy of the knot grid.
LEAD_S = LEAD_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)

#: The DISPATCH lead of a skill whose segment FOLLOWS a release (every CATCH in
#: the columns pattern, with or without ``then_throw``).
#:
#: :data:`LEAD_KNOTS` + 8 knots (17 = 0.425 s at emit lead 0), i.e. 14 knots = 350 ms of solve
#: budget (plus up to one knot of quantisation).  Derived from
#: :data:`LEAD_KNOTS` (it was a literal 8 against a 6-knot LEAD_KNOTS until
#: 2026-09-18) so that the two leads move TOGETHER: the extra knots are the
#: only fact this constant adds, and holding the gap
#: fixed keeps every dispatch instant in a compiled schedule shifted by the
#: same amount, which is what leaves ``compile_columns``'s dispatch-monotonicity
#: check exactly as much margin as it had.  It can exceed :data:`LEAD_KNOTS`
#: because such a segment splices AT the release knot whatever its dispatch
#: instant
#: (``executor._snap_to_release``): the splice knot is PINNED by the head's own
#: release, so buying solve time by dispatching earlier neither moves the seam
#: nor re-solves the ball that has already left the cup.  A skill that does NOT
#: follow a release has no such pin — its splice knot tracks its dispatch — so
#: it keeps :data:`LEAD_S` and its :data:`SOLVE_BUDGET_KNOTS` budget.
#:
#: History: 2 extra knots (2026-09-18 -> 2026-10-14, 200 ms of budget); 4
#: (2026-10-14 -> 2026-10-16, Fix 1, 250 ms); 8 since 2026-10-16 (350 ms).
#: MEASURED 2026-10-14 (two rehearsal sessions + sitting 8's log): accepted
#: handoff-CATCH installs (dispatch stamp -> install) p50 137-139 / p90
#: 188-198 / max 223-231 ms; the seven attempt-ending ``SPLICE_TOO_LATE``s had
#: their reply 215-272 ms after the stamp — the right tail of the SAME
#: distribution, not a regression — at 2.7-5.1 % per first-CATCH dispatch,
#: i.e. a 40-80 % chance of one self-end in a 30-catch attempt.  At the time, 4 extra knots
#: (+50 ms) covers the measured tail.  The cost is the gap between consecutive
#: dispatches: ``compile_columns`` / ``compile_one_ball`` at apex 0.95 m, sep
#: 125 mm, dwell 0.27 s stay dispatch-monotone for 2..8 extra knots, minimum
#: gap 0.350 s at 2, 0.300 s at 4, 0.250 s at 6, 0.200 s at 8 (probe 2026-10-14).
#: :data:`LEAD_S` and ``CATCH_FREEZE_S`` are untouched; the re-aim fences are now
#: keyed on the real splice instant (executor P1b, 2026-10-16).
#:
#: 8 extra knots (2026-10-16, ``plans/archived/handoff-solve-chaining.md`` § 0.4):
#: the replay of the recorded SPLICE_TOO_LATE failures had margins of 13/28 ms
#: at 4 and 113/128 ms at 8; the accepted installs' minima were 50/150 ms; the
#: share of catches whose live fit was still unconverged at dispatch fell from
#: 45 % to 5 %, and the pinned re-aim (P1b) carries the correction the earlier
#: dispatch costs.  The minimum dispatch gap follows the law
#: ``0.400 - 0.025 * EXTRA`` s (0.200 s at 8; 0.300 s at 4) — the THROW 0 ->
#: first-CATCH gap, so ``0.500 - 0.025 * EXTRA`` (0.300 s at 8) since THROW 0
#: took :data:`FRESH_THROW_LEAD_S` (2026-10-16).  The skill_node
#: tick QUEUES a due CATCH behind its predecessor's install (no stale read),
#: costing at most 31 ms of budget at the minimum gap.
HANDOFF_LEAD_EXTRA_KNOTS = 8
HANDOFF_LEAD_KNOTS = LEAD_KNOTS + HANDOFF_LEAD_EXTRA_KNOTS

#: Seconds, derived.
HANDOFF_LEAD_S = HANDOFF_LEAD_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)

#: The DISPATCH lead of a THROW skill that does NOT follow a release — the
#: launch THROW of every pattern (a fresh origin from rest, or a splice onto a
#: REST's tail) — and the lead ``install_segment`` reserves for every THROW
#: install (:func:`install_lead_s`).
#:
#: :data:`LEAD_KNOTS` + 4 knots (13 = 0.325 s at emit lead 0), i.e. 10 knots = 250 ms of solve
#: budget (``executor``'s ``ORIGIN_TOO_LATE`` refuses once the solve has run
#: ``lead - WIRE_READ_KNOTS * dt``).  Root cause it closes: a fresh THROW's
#: origin is ``t_now + lead`` and its release is an ABSOLUTE instant, so a
#: solve past the budget cannot be absorbed by sliding the origin (a REST can,
#: a THROW cannot) — it ends the attempt.  2026-10-16 10:50 sitting: the first
#: columns attempt ended ``ORIGIN_TOO_LATE`` at skill 0 on a 188 ms solve
#: against the 150 ms :data:`LEAD_S` budget, on a box loaded by a parallel
#: session.  MEASURED (``tools/probes/throw_fresh_lead_replay.py`` over the
#: five launch logs 2026-10-13..16, executor ``t_inst - t_now``, n=62): 21-86
#: ms in the four earlier sessions, 22-140 ms accepted + the 188 ms refusal
#: on 2026-10-16; at 13 knots the worst recorded solve keeps 62 ms of margin.
#:
#: Why a THROW can take the extra knots for free while a CATCH cannot: the
#: cost of a :data:`SOLVE_BUDGET_KNOTS` knot is paid in the catch RE-AIM
#: window (``CATCH_FREEZE_S``) and the splice seam moving; a THROW has no
#: re-aim, and because the schedule dispatches it ``FRESH_THROW_LEAD_S``
#: before its splice base AND the executor reserves the same lead, the origin
#: (``t_abs - window``), the planned window and the release instant are all
#: unchanged — only the dispatch moves 100 ms earlier and the machine holds
#: the rest it already held 100 ms longer.  THE TWO MUST BE ONE NUMBER: a
#: schedule lead larger than the reserved lead would plan the THROW over
#: ``window + difference`` (the 2026-10-02 defect ``reserve_fresh_lead``
#: closed), a smaller one would cut the window.  Hence one function,
#: :func:`install_lead_s`, read by :func:`_assign_leads`, by
#: ``executor.install_segment``'s default and by ``trajectory_node``.
#: :data:`LEAD_S` (CATCH/REST/MAGAZINE) and ``CATCH_FREEZE_S`` are untouched.
FRESH_THROW_LEAD_EXTRA_KNOTS = 4
FRESH_THROW_LEAD_KNOTS = LEAD_KNOTS + FRESH_THROW_LEAD_EXTRA_KNOTS

#: Seconds, derived.
FRESH_THROW_LEAD_S = FRESH_THROW_LEAD_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)


def install_lead_s(kind: str) -> float:
    """The lead an install of ``kind`` reserves between its dispatch and the
    earliest knot it may plan on: :data:`FRESH_THROW_LEAD_S` for a THROW,
    :data:`LEAD_S` for everything else.  The ONE spelling of the per-kind
    rule — the schedule's dispatch lead for a skill that does not follow a
    release (:func:`_assign_leads`) and the executor's reserved origin must be
    the same number (see :data:`FRESH_THROW_LEAD_S`)."""
    return FRESH_THROW_LEAD_S if kind == THROW else LEAD_S


def flight_s(apex_m: float) -> float:
    """No-drag vertical flight time (s) for a throw that peaks ``apex_m`` above
    its release/catch height: ``t_f = 2·sqrt(2·apex_m / g)``."""
    if not float(apex_m) > 0.0:
        raise ValueError('apex_m must be > 0, got %r' % (apex_m,))
    return 2.0 * math.sqrt(2.0 * float(apex_m) / _G_SI)


def apex_m(flight_s_: float) -> float:
    """The exact inverse of :func:`flight_s`: the apex (m) a flight time (s)
    is consistent with — ``t_f = 2·sqrt(2·apex_m / g)`` run backward, i.e.
    ``apex_m = g · (t_f / 2)² / 2``, the SAME ``g`` (:data:`_G_SI`) so a
    round trip through both functions is exact to float precision.  Lets a
    caller that only has a flight time — as the retired Admissible box did
    before 2026-09-18, when it was swept over an explicit flight grid —
    recover the apex the command is expressed in."""
    if not float(flight_s_) > 0.0:
        raise ValueError('flight_s must be > 0, got %r' % (flight_s_,))
    return _G_SI * (float(flight_s_) / 2.0) ** 2 / 2.0


def apex_from_vz(vz_m_s: float) -> float:
    """The apex (m) above the catch plane implied by a ball's VERTICAL SPEED
    as it crosses that plane: ``h = v_z² / (2 g)``, exact for a parabola and
    the SAME ``g`` (:data:`_G_SI`) as :func:`flight_s`.

    This is how the learner reads its outcome (2026-09-18): the tracker's
    converged gravity-fixed fit reports the crossing velocity, and an apex
    taken from it is invariant to WHEN the ball was released — the bias a
    flight-time outcome could never shed (the physical release lags the
    commanded knot by 0.02-0.14 s throw to throw).
    """
    v = abs(float(vz_m_s))
    return v * v / (2.0 * _G_SI)


def apex_from_crossing(vz_m_s: float, rise_m: float) -> float:
    """The apex (m, release-relative) implied by a crossing at a DIFFERENT
    height than release, ``rise_m`` above release (negative if the crossing
    plane sits below the release plane -- e.g. a catch plane below the
    release plane, as every throw ran until 2026-10-05).

    Inverts the planner's own model for the release-to-crossing time ``T``:
    the average vertical speed over ``T`` is ``rise_m / T``, and the crossing
    (instantaneous) speed is ``g·T`` less than the release speed, so
    ``v_c = rise_m / T - g·T / 2``. Solving for ``T > 0`` (the physical root;
    ``v_c`` must be negative, i.e. descending, or the quadratic's positive
    root is not the crossing the ball we track actually makes):

        T = (-v_c + sqrt(v_c² + 2·g·rise_m)) / g

    and the apex is then read off :func:`apex_m` at that flight time (``T``
    is exactly the flight time a SYMMETRIC throw of this apex would take),
    using the SAME ``g`` (:data:`_G_SI`) as :func:`flight_s` /
    :func:`apex_from_vz`: ``apex = g·T² / 8``.

    At ``rise_m = 0`` this reduces exactly to :func:`apex_from_vz`: ``T``
    becomes ``2·|v_c| / g`` and ``apex = g·T²/8 = v_c² / (2·g)``.

    This is the fix for the catch-high plane change (plan R5 sitting 6,
    2026-10-05): the learner's outcome used to read ``apex_from_vz`` directly
    off the catch-plane crossing speed, which is only "the apex above the
    catch plane" when release and catch are the SAME height. With
    ``RELEASE_CUP_Z_MM`` and ``CATCH_CUP_Z_MM`` at different heights, a
    perfect plant reads ``y != u`` by an amount that tracks the plane offset
    (rise -30 mm -> y = u + 14.5 mm; rise +70 mm -> y = u - 35 mm) -- a
    spurious ~50 mm learner bias from a geometry change alone, not a real
    throw error. Reading the outcome through this function instead makes a
    perfect plant read ``y == u`` at ANY plane offset.

    Check (design doc worked example): ``vz_m_s=-4.349``, ``rise_m=-0.030``
    -> ``T=0.8801``, ``apex=0.9495``.

    Raises ``ValueError`` if ``vz_m_s`` is non-negative (not descending),
    non-finite, or the discriminant ``v_c² + 2·g·rise_m`` is negative (no
    real crossing time -- the ball never reaches a plane ``rise_m`` above
    release at this crossing speed).
    """
    v_c = float(vz_m_s)
    rise = float(rise_m)
    if not math.isfinite(v_c) or not math.isfinite(rise):
        raise ValueError('vz_m_s and rise_m must be finite, got %r, %r'
                          % (vz_m_s, rise_m))
    if not v_c < 0.0:
        raise ValueError('vz_m_s must be descending (< 0), got %r' % (vz_m_s,))
    discriminant = v_c * v_c + 2.0 * _G_SI * rise
    if not discriminant >= 0.0:
        raise ValueError(
            'no real crossing time for vz_m_s=%r, rise_m=%r (discriminant '
            '%r < 0)' % (vz_m_s, rise_m, discriminant))
    flight_time_s = (-v_c + math.sqrt(discriminant)) / _G_SI
    return apex_m(flight_time_s)


def beat_s(flight_s_: float, dwell_s: float) -> float:
    """Time between successive throws from the SAME hand: ``(t_f + d) / 2``."""
    return (float(flight_s_) + float(dwell_s)) / 2.0


def transit_s(flight_s_: float, dwell_s: float) -> float:
    """Time between a throw and the OTHER hand's next catch: ``(t_f − d) / 2``."""
    return (float(flight_s_) - float(dwell_s)) / 2.0


#: The ``Schedule.pattern`` label (and nomination pattern; formerly the admissible-box pattern) of a Columns
#: whose two balls fly to DIFFERENT Apexes (JP-9, goal ``columns_highlow``).
COLUMNS_HIGHLOW = 'columns_highlow'

#: The ``Schedule.pattern`` label (and nomination pattern, goal and records
#: id) of JP-14 Centre and orbit (map IDEA-14, plan pattern-progression P9):
#: two-ball Columns whose Ball 2 steps around a LIST of Sites
#: (:attr:`Pattern.orbit_sites`) while Ball 1 keeps the centre Site.
#: Provisional until the owner names it (plan decision D-b).
CENTRE_ORBIT = 'centre_orbit'

#: The ``Schedule.pattern`` label (and nomination pattern, goal and records
#: id) of JP-11 rotating Columns (map IDEA-12): two-ball Columns whose Site
#: pair turns about the Platform origin by :attr:`Pattern.step_deg` every
#: Beat.  The Learner and the Admissible box see it as their own pattern, so
#: a turning Throw never borrows plain Columns' seed.
COLUMNS_ROTATING = 'columns_rotating'

#: The ``Schedule.pattern`` label of :func:`compile_human_catch`'s per-Throw
#: Schedule (PWAY-11 P2).
HUMAN_CATCH = 'human_catch'


@dataclasses.dataclass(frozen=True)
class ColumnsTiming:
    """Columns' event arithmetic, per schedule ball id (``(ball A, ball B)``).

    See :func:`columns_ball_timing`. ``flights``/``dwells``/``transits`` are
    2-tuples indexed by ball id; ``beat`` is the one Beat both share;
    ``high_flight`` is the longer flight (the Schedule's ``flight_s``).
    """

    beat: float
    flights: Tuple[float, float]
    dwells: Tuple[float, float]
    transits: Tuple[float, float]
    high_flight: float

    @property
    def equal(self) -> bool:
        """True when both balls share one flight (every Columns before JP-9)."""
        return self.flights[0] == self.flights[1]


def columns_ball_timing(apex_a_m: float, apex_b_m: float,
                        dwell_s: float) -> ColumnsTiming:
    """Two balls, one Hand, one Beat (JP-9 high-low Columns, owner-confirmed
    framing 2026-10-30; map IDEA-10).

    Ball ``i`` (Apex ``h_i``) flies ``t_i = flight_s(h_i)``. A steady Pattern
    throws every Beat ``beta`` and alternates the balls, so each ball is
    thrown every ``2 beta`` and ``2 beta = t_i + d_i``: the Dwells differ, the
    Beat does not. The HIGH ball keeps the commanded Dwell ``d``; so
    ``beta = (t_high + d) / 2`` (:func:`beat_s`), the low ball dwells
    ``d_low = d + (t_high - t_low)``, and the empty transit before catching
    ball ``i`` is ``tau_i = t_i - beta``: ``tau_high = (t_high - d) / 2``
    (:func:`transit_s`, today's identity) and ``tau_low = tau_high -
    (t_high - t_low)`` -- SHORTER (about 45 ms at 1.05/0.95).

    Equal Apexes are today's arithmetic EXACTLY (no float re-association):
    both balls take the high branch, ``d`` and ``transit_s(t_f, d)``
    unchanged, which is what keeps an equal-Apex schedule bit-identical.
    The nomination (``motion/skills/nominate.py``) and the executor read this
    same function, so the planned low ball's dwell and the executed one agree
    to the bit.
    """
    t = (flight_s(apex_a_m), flight_s(apex_b_m))
    t_hi = max(t)
    d = float(dwell_s)
    beta = beat_s(t_hi, d)
    tau_hi = transit_s(t_hi, d)
    dwells = []
    transits = []
    for t_i in t:
        dt = t_hi - t_i
        if dt == 0.0:
            dwells.append(d)
            transits.append(transit_s(t_i, d))
        else:
            dwells.append(d + dt)
            transits.append(tau_hi - dt)
    return ColumnsTiming(beat=beta, flights=t, dwells=tuple(dwells),
                         transits=tuple(transits), high_flight=t_hi)


def ball_label(ball_id: int) -> str:
    """Operator-facing name for a schedule ball id (owner convention,
    2026-10-04). Code prose keeps ``'ball A'``/``'ball B'`` and schedule ids
    0/1; every OPERATOR-FACING string (log lines, START/END lines, the
    executor's evidence lines, the sim gate's verdict lines) names a ball
    through this function instead, as **Ball 1**/**Ball 2** — numbered by
    the order Jugglebot's hand FIRST THROWS them, not by site: ball A / id 0
    is the ball already in Jugglebot's hand at rest ("Ball 1"), ball B / id
    1 is the one Ball Butler feeds or that waits at the second site ("Ball
    2"). Sites keep their own names, so in fed columns Ball 1 holds at P2
    and Ball 2 lands at P1 — a deliberate crossover, not a bug to "fix".

    Never raises, so a log formatter can always produce a string: an id
    outside 0/1 falls back to ``'Ball %d' % (id + 1)``, and anything that
    cannot be read as an int falls back to ``'Ball ?'``.
    """
    try:
        bid = int(ball_id)
    except (TypeError, ValueError):
        return 'Ball ?'
    if bid == 0:
        return 'Ball 1'
    if bid == 1:
        return 'Ball 2'
    return 'Ball %d' % (bid + 1,)


def _vec3(value, name: str) -> np.ndarray:
    """Same validation as ``segments._vec3`` (private there — this module
    needs its own three-vector guard for :class:`LandingPrior`, and a schedule
    ball's identity should not have to import a segment-planning internal for
    it)."""
    arr = np.asarray(value, dtype=float).reshape(-1)
    if arr.shape != (3,):
        raise ValueError('%s must be a 3-vector, got shape %s'
                          % (name, np.shape(value)))
    if not np.all(np.isfinite(arr)):
        raise ValueError('%s must be finite, got %r' % (name, arr.tolist()))
    return arr


@dataclasses.dataclass(frozen=True)
class LandingPrior:
    """An externally-observed ball arrival to aim a CATCH at, for a ball with
    no release of its own in THIS schedule (R4's reload: the ball came from
    Ball Butler's throw, so ``executor._previous_release`` has nothing to
    predict from — see :attr:`Skill.landing_prior`).

    Position, arrival velocity, wall-clock instant — the same three physical
    facts :class:`~jugglebot.motion.skills.segments.CatchTerminal` reads off
    any landing, and nothing more: no ``from_fit`` (that is the executor's own
    tracker-bookkeeping fact about a *different* landing source, the live
    tracker fit, and restating it here would be a second copy of the same
    concept under two names).
    """

    pos_mm: np.ndarray
    vel_mm_s: np.ndarray
    t_land_abs_s: float

    def __post_init__(self):
        object.__setattr__(self, 'pos_mm', _vec3(self.pos_mm, 'pos_mm'))
        object.__setattr__(self, 'vel_mm_s', _vec3(self.vel_mm_s, 'vel_mm_s'))
        if not np.isfinite(float(self.t_land_abs_s)):
            raise ValueError('t_land_abs_s must be finite, got %r'
                              % (self.t_land_abs_s,))


@dataclasses.dataclass(frozen=True)
class PointThrow:
    """The joined ``human_exchange`` Throw a human CATCH carries (I-EXCH-2,
    2026-12-13): released from the CAUGHT xy at ``release_z_mm`` at
    ``t_release_abs_s`` (wall clock; the Catch's touch-down plus the Dwell),
    aimed at the Partner point ``target_mm`` (xyz, schedule frame, frozen at
    the claim) with flight ``flight_s``, the Segment resting at
    ``rest_site_mm`` (the wait Site W at the rest height) after a SETTLE tail
    of ``rest_tail_s`` (``segments.CatchTerminal.rest_tail_s``; ``None`` =
    the emitter's global tail).

    Not a :class:`ThenThrow`: that one is a Site-targeted pattern Throw whose
    command comes from the Learner (identity prior, Memory rows, the
    command-time admissibility check).  The exchange Throw has a point target
    and no Memory; the executor turns it into the SAME
    ``segments.ThrowAfterCatch`` (one STEADY window + SETTLE tail, the Columns
    fold) in ``SkillExecutor._catch_terminal``, so the planner is unchanged.
    Built only by ``exchange.joined_point_throw``.
    """

    t_release_abs_s: float
    target_mm: np.ndarray
    flight_s: float
    release_z_mm: float
    rest_site_mm: np.ndarray
    rest_tail_s: Optional[float] = None
    #: 3B2H lateral separation (``exchange.ExchangeConfig.release_lateral_mm``):
    #: the release xy's offset from the caught xy (mm, xy), frozen at the
    #: claim; ``exchange.joined_release_xy`` applies it before the +-60 mm
    #: clip.  None = no offset (today, bit for bit).
    release_offset_mm: Optional[Tuple[float, float]] = None

    def __post_init__(self):
        object.__setattr__(self, 'target_mm', _vec3(self.target_mm,
                                                    'target_mm'))
        object.__setattr__(self, 'rest_site_mm', _vec3(self.rest_site_mm,
                                                       'rest_site_mm'))
        if not (np.isfinite(float(self.flight_s))
                and float(self.flight_s) > 0.0):
            raise ValueError('flight_s must be > 0, got %r' % (self.flight_s,))
        if not np.isfinite(float(self.t_release_abs_s)):
            raise ValueError('t_release_abs_s must be finite, got %r'
                             % (self.t_release_abs_s,))


@dataclasses.dataclass(frozen=True)
class ThenThrow:
    """The same-site throw a CATCH carries out of the ball it just caught.

    A CATCH and the THROW of the SAME ball from the SAME site one dwell later
    are ONE window, not two segments: solved apart, the catch's runway
    decelerates the hand toward rest and the throw has to undo that from a seed
    one knot after touch-down with ``dwell - lead`` left, which is infeasible at
    every cell of a 480-cell grid (260k mm/s³ of leg jerk at the R2 operating
    point against a 200k limit — ``tools/probes/skills_segment_sweep.py``,
    2026-09-12, ``temp/probes/skills_segment_run1.md``).  Solved together as one
    STEADY window with a SETTLE tail the same point passes with 178k.

    ``t_release_abs_s`` is on the shared wall clock, like :attr:`Skill.t_abs_s`.
    ``y_d`` is the identity-prior command (landing xy offset in m against
    ``target``, and the APEX in m above the catch plane — the learner's
    outcome parameterisation, 2026-09-18).
    """

    t_release_abs_s: float
    y_d: Tuple[np.ndarray, float]
    target: Site
    #: The columns Stop's cross-site last throw (owner decision D2, 2026-09-30,
    #: R5 rescope — E1'): True when this carried release is the pattern's
    #: LAST throw, aimed at the OTHER site to land on the ball already held
    #: there.  Copied from :attr:`Skill.shadow_landing` by
    #: :func:`_fold_catch_throw_pairs` when the throw it folds set it — the
    #: ONE explicit flag both the executor's command bypass
    #: (:meth:`~jugglebot.motion.skills.executor.SkillExecutor._command_u`)
    #: and its outcome bookkeeping read, no inference from schedule shape.
    shadow_landing: bool = False
    #: Where the carried throw is RELEASED when that is not the catch's own
    #: site (the one-ball oval, plan two-ball-oval § 2.2: CATCH at C, carry
    #: C -> T, THROW at T).  ``None`` = the catch site (every same-site fold,
    #: hop/self_toss/columns included).  Read through :meth:`release_site_or`.
    release_site: Optional[Site] = None

    def release_site_or(self, catch_site: Site) -> Site:
        """The release site: :attr:`release_site`, else ``catch_site``."""
        return self.release_site if self.release_site is not None else catch_site

    def __post_init__(self):
        if not np.isfinite(float(self.t_release_abs_s)):
            raise ValueError('t_release_abs_s must be finite, got %r'
                              % (self.t_release_abs_s,))
        dy = np.asarray(self.y_d[0], dtype=float).reshape(-1)
        if dy.shape != (2,) or not np.all(np.isfinite(dy)):
            raise ValueError('y_d[0] must be a finite 2-vector, got %r'
                              % (self.y_d[0],))
        if not float(self.y_d[1]) > 0.0:
            raise ValueError('y_d[1] (apex_m) must be > 0, got %r'
                              % (self.y_d[1],))
        if not isinstance(self.target, Site):
            raise ValueError('target must be a Site, got %r' % (self.target,))
        if self.release_site is not None and not isinstance(
                self.release_site, Site):
            raise ValueError('release_site must be a Site or None, got %r'
                              % (self.release_site,))


@dataclasses.dataclass(frozen=True)
class Skill:
    """One scheduled THROW / CATCH / REST, and the window a segment plans it
    over.

    ``t_abs_s`` is the EVENT instant (release / landing / at-rest-by) on the
    shared wall clock, seconds. ``window_s`` is the planned window from the
    segment's splice knot to that event, so :meth:`dispatch_s` — when the
    segment must be INSTALLED by — is ``t_abs_s − window_s − lead_s``.

    **A skill states its own dispatch rule.**  ``lead_s`` rides on the skill
    rather than on the executor because it is not one number: a segment that
    follows a release splices at a knot the HEAD pins, so it can be dispatched
    :data:`HANDOFF_LEAD_S` early and spend the extra knots on the solve, while
    a segment whose splice knot tracks its own dispatch cannot (see
    :data:`HANDOFF_LEAD_KNOTS`).  An executor-wide lead would have to be the
    smaller of the two for every skill.
    """

    kind: str
    ball_id: int
    site: Site
    t_abs_s: float
    window_s: float
    #: THROW only: the identity-prior command — landing xy (m) relative to
    #: ``target``, and the APEX (m) above the catch plane. The pattern's own
    #: apex, so a columns THROW always carries ``(zeros(2), apex_m)``; the
    #: schedule's flight time is DERIVED from it (:func:`flight_s`) and is
    #: not a learnable quantity (2026-09-18).
    y_d: Optional[Tuple[np.ndarray, float]] = None
    #: THROW only: the site the ball is to land at.
    target: Optional[Site] = None
    #: CATCH only: the same-site throw this catch carries out of the ball, as
    #: ONE window (:class:`ThenThrow`).  ``None`` for a standalone CATCH — the
    #: last catch of an attempt, and R4's reload.
    then_throw: Optional[ThenThrow] = None
    #: CATCH only: an externally-observed arrival (R4 reload) to aim at when
    #: this ball has no release of its own in this schedule — see
    #: :class:`LandingPrior` / ``executor._predicted_landing``.
    landing_prior: Optional[LandingPrior] = None
    #: CATCH only: the receive attitude (rx, ry) rad held through a held-axis
    #: catch (R4 reload) — passed to ``segments.CatchTerminal.hold_tilt``
    #: unchanged (``segments.receive_hold_tilt`` is the one derivation point).
    hold_tilt: Optional[Tuple[float, float]] = None
    #: CATCH only: the touch-down receive attitude (rx, ry) rad this catch is
    #: PINNED to — passed to ``segments.CatchTerminal.receive_tilt``
    #: unchanged. Unlike ``hold_tilt`` this holds no line and slaves no
    #: channel — it only overrides the single auto-computed
    #: ``tilt_to_receive`` endpoint at the touch-down knot
    #: (``unified_cycle.CycleGoals.receive_tilt``'s docstring has the
    #: physical reason). ``compile_columns(feed=...)`` is the one caller that
    #: sets it (``(0.0, 0.0)``, on the feed catch only — the skill carrying
    #: ``landing_prior=feed``). ``None`` (every other CATCH) keeps the
    #: auto-banked receive tilt. Mutually exclusive with ``hold_tilt``.
    receive_tilt: Optional[Tuple[float, float]] = None
    #: CATCH only: the attitude (rx, ry) rad this standalone catch holds
    #: CONSTANT from its seed through its rest terminal while the cup
    #: translates freely — passed to ``segments.CatchTerminal.fixed_tilt``
    #: unchanged (``unified_cycle.CycleGoals.fixed_tilt`` has the reason).
    #: ``compile_human_catch(fixed_tilt=...)`` is the one caller (the
    #: human_catch pre-tilt, IDEA-16); ``None`` changes nothing. Excludes
    #: ``hold_tilt``, ``receive_tilt`` and ``then_throw``.
    fixed_tilt: Optional[Tuple[float, float]] = None
    #: CATCH only: the fraction of the default Banking this standalone catch
    #: plans with, in ``[0, 1]`` -- passed to
    #: ``segments.CatchTerminal.banking_scale`` unchanged (IDEA-32; FEAT-74 P6
    #: put it on the wire). ``compile_human_catch(banking_scale=...)`` is the
    #: one caller; ``1.0`` (the default) changes nothing. Excludes
    #: ``then_throw``; inert under ``fixed_tilt`` (a held attitude has no
    #: Banking).
    banking_scale: float = 1.0
    #: REST only: the attitude (rx, ry) rad this REST ENDS at — passed to
    #: ``segments.RestTerminal.tilt`` unchanged.  ``None`` (every pre-R4 REST)
    #: is the level rest.
    rest_tilt: Optional[Tuple[float, float]] = None
    #: REST only (I-LEVEL-4, 2026-12-06): level this REST at the Site it ends
    #: at (``segments.RestTerminal.frame_at_site``).  ``human_catch``'s
    #: opening, return and re-seat RESTs are the only callers; False (every
    #: other REST) is today's lookup at the seed.
    rest_frame_at_site: bool = False
    #: REST/CATCH: the rest point (mm) this segment settles at, when it is
    #: NOT ``site.rest_site_mm()`` — a held-axis REST/CATCH (R4 reload)
    #: settles ON THE AXIS LINE through the landing point
    #: (``segments.hold_axis_site``), which is not the site's own xy at every
    #: z (U2 handoff: 29.8 mm apart at the 12° ceiling).  ``None`` (every
    #: pre-R4 skill) keeps the existing ``site.rest_site_mm()`` derivation.
    rest_site_mm: Optional[np.ndarray] = None
    #: REST only: whether the cup is holding a ball through this REST — see
    #: ``segments.RestTerminal.holds_ball``.  Defaults True (every pre-R4
    #: REST's behaviour); R4's PRE-TILT REST is the one caller that states
    #: False (the ball is still in the air, not caught yet).
    holds_ball: bool = True
    #: THROW only: True for the columns Stop's cross-site last throw (owner
    #: decision D2, 2026-09-30, R5 rescope — E1'): this throw's ``target`` is
    #: the OTHER site (100 mm away), aimed to land ON the ball the schedule
    #: already holds there (:func:`compile_columns`'s closing REST, unchanged
    #: pre-E form).  The explicit flag the executor's command bypass and
    #: outcome bookkeeping read — no inference from "nothing scheduled after
    #: this ball" (plan § 0: one data structure, no second copy of the same
    #: fact).  ``False`` (every throw before R5, and R5's own ``n == 1``
    #: schedule — nothing is held, so the last throw is an ordinary throw at
    #: its own site).
    shadow_landing: bool = False
    #: THROW only: True for a fed columns schedule's Holding start (owner
    #: decision, 2026-10-05, R5 sitting 6 prep — ``scratchpad/s6/design.md``
    #: Decision 1): THROW 0 released from the FEED site (``sites[1]``) with
    #: ``target=sites[0]`` — a cross-site throw into the schedule's own
    #: pattern — instead of a self-toss from ``sites[0]``, so the cup is
    #: already parked at the feed site for the feed catch rather than having
    #: to transit there after the launch. Set by :func:`compile_columns`
    #: (a fed schedule) on THROW 0 only; every other throw is an ordinary
    #: self-toss. Mutually exclusive with ``shadow_landing`` (THROW 0 can
    #: never be the columns Stop's cross-site last throw — that needs
    #: ``n_throws >= 2`` and ``i == n - 1``, never ``i == 0``). The
    #: executor bypasses the learner AND the online check's lateral bound for this throw
    #: (``u = y_d`` exactly) and writes no memory row — the same bypass
    #: mechanism ``shadow_landing`` uses, but none of its other semantics
    #: (this throw's ``caught`` reads normally; it is not landing on a ball
    #: already at rest). ``False`` (every throw before this decision, and
    #: every throw but THROW 0 under a Holding start schedule).
    entry_hop: bool = False
    #: Seconds between this skill's DISPATCH and its splice base
    #: (``t_abs_s - window_s``).  :func:`compile_columns` sets it per skill;
    #: the default (``None``) is the kind's own :func:`install_lead_s` — the
    #: lead the executor reserves for the same install, so a hand-built Skill
    #: cannot dispatch by one lead and be planned by another.
    lead_s: Optional[float] = None
    #: CATCH only: the instant (wall clock, s) this CATCH's MISSED_CATCH
    #: evidence window OPENS, for a CATCH whose Schedule holds no release
    #: before its landing (``executor._register_catch`` otherwise anchors the
    #: open on the latest scheduled release, and with none it arms nothing).
    #: :func:`compile_human_catch` is the one caller that sets it: the
    #: instant the plan is made (its ``t_now_s``), when the cup is known
    #: EMPTY and the human's Ball is in flight, so a SEATED sample from then
    #: on can only be this Ball (PWAY-11 P2, U5a).  ``None`` (every other
    #: skill, the reload / Feed CATCH included) keeps the release-derived
    #: window, or none, exactly as before.
    catch_open_abs_s: Optional[float] = None
    #: CATCH only: the joined ``human_exchange`` Throw this Catch carries
    #: (:class:`PointThrow`, I-EXCH-2), set only by :func:`compile_human_catch`
    #: in the joined mode.  ``None`` is every other skill, bit for bit.
    point_throw: Optional['PointThrow'] = None

    def __post_init__(self):
        if self.kind not in KINDS:
            raise ValueError('kind must be one of %s, got %r'
                              % (KINDS, self.kind))
        if self.shadow_landing and self.kind != THROW:
            raise ValueError('only a THROW may carry shadow_landing (kind=%r)'
                              % (self.kind,))
        if self.entry_hop and self.kind != THROW:
            raise ValueError('only a THROW may carry entry_hop (kind=%r)'
                              % (self.kind,))
        if self.entry_hop and self.shadow_landing:
            raise ValueError(
                'entry_hop and shadow_landing are mutually exclusive — '
                'THROW 0 (the only throw entry_hop ever marks) can never '
                'be the columns Stop\'s cross-site last throw')
        if self.point_throw is not None and (
                self.kind != CATCH or self.then_throw is not None
                or self.fixed_tilt is not None
                or float(self.banking_scale) != 1.0):
            raise ValueError(
                'point_throw (the joined exchange Throw) is a CATCH field that '
                'excludes then_throw, fixed_tilt and a partial banking_scale '
                '(kind=%r)' % (self.kind,))
        if (self.point_throw is not None
                and not float(self.point_throw.t_release_abs_s)
                > float(self.t_abs_s)):
            raise ValueError('the joined release (%.4f) must come after the '
                             'touch-down (%.4f)'
                             % (self.point_throw.t_release_abs_s,
                                self.t_abs_s))
        if self.then_throw is not None and self.kind != CATCH:
            raise ValueError(
                'only a CATCH may carry then_throw (kind=%r) — a throw is '
                'carried out of the ball a catch has just seated, and no other '
                'skill has one in the cup' % (self.kind,))
        if self.landing_prior is not None and self.kind != CATCH:
            raise ValueError('only a CATCH may carry landing_prior (kind=%r)'
                              % (self.kind,))
        if self.catch_open_abs_s is not None and (
                self.kind != CATCH
                or not np.isfinite(float(self.catch_open_abs_s))):
            raise ValueError('catch_open_abs_s is a finite instant on a CATCH '
                             'only (kind=%r, value=%r)'
                             % (self.kind, self.catch_open_abs_s))
        if self.hold_tilt is not None and self.kind != CATCH:
            raise ValueError('only a CATCH may carry hold_tilt (kind=%r)'
                              % (self.kind,))
        if self.receive_tilt is not None and self.kind != CATCH:
            raise ValueError('only a CATCH may carry receive_tilt (kind=%r)'
                              % (self.kind,))
        if self.hold_tilt is not None and self.receive_tilt is not None:
            raise ValueError(
                'give hold_tilt OR receive_tilt, not both (see '
                'unified_cycle.CycleGoals.receive_tilt for why the two are '
                'mutually exclusive)')
        if self.fixed_tilt is not None and (
                self.kind != CATCH or self.hold_tilt is not None
                or self.receive_tilt is not None
                or self.then_throw is not None):
            raise ValueError('fixed_tilt is a standalone CATCH\'s whole '
                             'attitude: it excludes hold_tilt, receive_tilt '
                             'and then_throw (kind=%r)' % (self.kind,))
        scale = float(self.banking_scale)
        if not (np.isfinite(scale) and 0.0 <= scale <= 1.0):
            raise ValueError('banking_scale must be in [0, 1], got %r'
                             % (self.banking_scale,))
        if scale != 1.0 and (self.kind != CATCH
                             or self.then_throw is not None):
            raise ValueError('banking_scale is a standalone CATCH field: it '
                             'excludes then_throw (kind=%r)' % (self.kind,))
        if self.rest_tilt is not None and self.kind != REST:
            raise ValueError('only a REST may carry rest_tilt (kind=%r)'
                              % (self.kind,))
        if self.rest_frame_at_site and self.kind != REST:
            raise ValueError('only a REST may carry rest_frame_at_site '
                             '(kind=%r)' % (self.kind,))
        if not float(self.window_s) > 0.0:
            raise ValueError('window_s must be > 0, got %r' % (self.window_s,))
        if self.lead_s is None:
            object.__setattr__(self, 'lead_s', install_lead_s(self.kind))
        if not float(self.lead_s) >= 0.0:
            raise ValueError('lead_s must be >= 0, got %r' % (self.lead_s,))

    def dispatch_s(self) -> float:
        """The wall-clock instant the segment must be installed by."""
        return (float(self.t_abs_s) - float(self.window_s)
                - float(self.lead_s))


#: The largest :attr:`Pattern.hop_outward_bias_m` (m) a Pattern accepts
#: (BUG-198): the bias moves the Hop's Catch outward of its Site, the
#: direction that lengthens the next transit and that the Catch's own outward
#: authority is bounded in (``executor.CATCH_OUTWARD_AUTHORITY_MAX_MM``).
HOP_OUTWARD_BIAS_MAX_M = 0.030


@dataclasses.dataclass(frozen=True)
class Pattern:
    """Columns-pattern parameters (columns only at R2 — plan § 1.2).

    Ball naming (owner, 2026-10-04): this module's own code prose says
    ``'ball A'``/``'ball B'`` and schedule ids 0/1 throughout — unchanged by
    this convention. Every OPERATOR-FACING string instead names a ball
    through :func:`ball_label` as **Ball 1**/**Ball 2** (ball A/id 0 is
    "Ball 1", ball B/id 1 is "Ball 2"); see that function's docstring for
    the full glossary, including the deliberate P1/P2 crossover in fed
    columns.
    """

    sites: Tuple[Site, Site]
    apex_m: float
    dwell_s: float
    n_throws: int
    #: The first THROW's window, from rest: the sweep's measured minimum
    #: feasible launch period (0.4 s at 0.8-1.0 m apex, 2026-09-12 — plan § 0).
    launch_s: float = 0.4
    #: The SETTLE tail every THROW/CATCH segment carries — ``segments``'s
    #: probed default, imported rather than restated.
    rest_tail_s: float = sg.REST_TAIL_S
    #: Schedule ball ids (0 and/or 1, :func:`compile_columns`'s own
    #: ``i % 2`` numbering) that produce MOTION ONLY — B2's
    #: ``columns_1ball`` (``SkillNode._run_columns_1ball``, phantom ball 1 —
    #: Jugglebot's ball A real, nothing fed) and R5 sitting 4's
    #: ``columns_1ball_fed`` (``SkillNode._run_columns(..., phantom_a=True)``,
    #: the other half: phantom ball 0 — ball A's own strokes fly empty while
    #: ball B is real and fed by Ball Butler through the SAME
    #: ``compile_columns(pattern, feed=...)`` path the ordinary ``columns``
    #: pattern uses): the cup still transits to the phantom's site and the
    #: hand still strokes empty (the legs see identical dynamics to a real
    #: two-ball columns attempt), but nothing is actually in the cup. ``()``
    #: (every pattern before B2, and ordinary columns) keeps every ball
    #: real. Nothing in :func:`compile_columns` reads WHICH id is named here
    #: — it is generic over either ball being the phantom; only
    #: :func:`phantom_feed_prior` (``columns_1ball`` only) assumes ball 1.
    #: Carried onto :attr:`Schedule.phantom_balls` unchanged by
    #: :func:`compile_columns` — the ONE place this tuple is read by a
    #: compiler; the enforcement points (no tracker latch / no
    #: OUTCOME-and-learner row / no re-aim / no ball-evidence precondition /
    #: never a D3 survivor target) live downstream, in
    #: ``SkillNode._maybe_announce`` and ``SkillExecutor._register_outcome``
    #: / ``_register_catch`` / ``_tracked_landing`` / ``_dispatch`` /
    #: ``_survivor_catch`` — see :meth:`Schedule.is_phantom`.
    phantom_balls: Tuple[int, ...] = ()
    #: Ball B's (schedule id 1, operator "Ball 2") own Apex (m) -- JP-9, the
    #: high-low Columns (``columns_highlow``, map IDEA-10). ``None`` (every
    #: pattern before it) means "the same as :attr:`apex_m`", and so does a
    #: value EQUAL to it: :func:`compile_columns` then builds today's schedule
    #: bit for bit. :attr:`apex_m` stays ball A's (id 0, "Ball 1"). Per id,
    #: like :attr:`phantom_balls`: the Apex rides with the BALL, never the
    #: Site, so in a fed start (ball A at ``sites[0]``, ball B fed at
    #: ``sites[1]``) ball B's Apex is flown at the FEED Site.
    #: :func:`columns_ball_timing` is the arithmetic.
    apex_m_ball_b: Optional[float] = None
    #: JP-14 Centre and orbit (:data:`CENTRE_ORBIT`, map IDEA-14): Ball B's
    #: (id 1, "Ball 2") Site LIST in lap order, ``sites.centre_orbit_sites``'s
    #: ``O1 .. On``.  ``None`` (every other Pattern) is Columns, bit for bit.
    #: When set, ``sites[0]`` is the centre Site ball A keeps and ``sites[1]``
    #: MUST be ``orbit_sites[0]`` (ball B's first Site, the Feed Site); ball
    #: B's Throw ``j`` (stream event ``2 j + 1``) is released at
    #: ``orbit_sites[j % n]`` and aimed at ``orbit_sites[(j + 1) % n]``
    #: (:func:`columns_events`).  One Apex, no phantom (refused here).
    orbit_sites: Optional[Tuple[Site, ...]] = None
    #: JP-11 rotating Columns (:data:`COLUMNS_ROTATING`, map IDEA-12): the
    #: Site pair turns about the Platform origin by this many degrees per
    #: Beat (``sites.rotating_sites``).  ``None`` or ``0`` (every other
    #: Pattern) is plain Columns, bit for bit.  ``sites`` must be a Columns
    #: pair about the origin with ``sites[1]`` the Feed Site; only the hop
    #: entry starts it (:func:`columns_events`); one Apex, no phantom.
    step_deg: Optional[float] = None
    #: BUG-198 (owner decision 2026-12-07): how far (m) the Hop's commanded
    #: landing sits OUTWARD of its target Site, along the line from the Hop's
    #: release Site (the Feed Site, where Ball 2's first Throw rises) through
    #: its target Site (:func:`hop_landing_dy_m`). ``0.0`` (the default, and
    #: every Pattern that is not a fed two-ball Columns) is today's Hop bit
    #: for bit. Carried by the Hop's :class:`BeatEvent` as ``land_dy_m`` and
    #: so by THROW 0's ``y_d``: the Learner's desired landing, the Catch's
    #: schedule landing and a nomination all read the one biased point.
    hop_outward_bias_m: float = 0.0

    def __post_init__(self):
        b = float(self.hop_outward_bias_m)
        if not (math.isfinite(b) and 0.0 <= b <= HOP_OUTWARD_BIAS_MAX_M):
            raise ValueError('hop_outward_bias_m must be in [0, %.3f] m, got %r'
                             % (HOP_OUTWARD_BIAS_MAX_M,
                                self.hop_outward_bias_m))
        if self.step_deg is not None and float(self.step_deg) != 0.0:
            check_rotating_step(self.step_deg)
            if self.orbit_sites is not None:
                raise ValueError('%s: rotating Columns and Centre and orbit '
                                 'are two different Site streams'
                                 % (ROTATING_WITH_ORBIT,))
            if self.phantom_balls:
                raise ValueError('%s: rotating Columns flies two real balls; '
                                 'phantom_balls must be (), got %r'
                                 % (ROTATING_PHANTOM_REFUSED,
                                    self.phantom_balls))
            if (self.apex_m_ball_b is not None
                    and float(self.apex_m_ball_b) != float(self.apex_m)):
                raise ValueError('%s: rotating Columns flies one Apex; '
                                 'apex_m_ball_b must be None or apex_m, got '
                                 '%r' % (ROTATING_APEX_PAIR_UNEQUAL,
                                         self.apex_m_ball_b))
            rotating_sites(self.sites, self.step_deg, 0)   # the pair check
        if self.orbit_sites is not None:
            orb = tuple(self.orbit_sites)
            if len(orb) < 2 or not all(isinstance(s, Site) for s in orb):
                raise ValueError('orbit_sites must be a tuple of >= 2 Sites, '
                                 'got %r' % (self.orbit_sites,))
            if not _same_site(self.sites[1], orb[0]):
                raise ValueError(
                    'orbit_sites[0] (%s) must be sites[1] (%s): Ball 2 starts '
                    'its lap where it is fed' % (orb[0].name,
                                                 self.sites[1].name))
            if any(_same_site(self.sites[0], s) for s in orb):
                raise ValueError('the centre Site %s must not be on the '
                                 'orbit' % (self.sites[0].name,))
            if self.phantom_balls:
                raise ValueError('centre_orbit flies two real balls; '
                                 'phantom_balls must be (), got %r'
                                 % (self.phantom_balls,))
            if (self.apex_m_ball_b is not None
                    and float(self.apex_m_ball_b) != float(self.apex_m)):
                raise ValueError('centre_orbit flies one Apex; apex_m_ball_b '
                                 'must be None or apex_m, got %r'
                                 % (self.apex_m_ball_b,))
            if int(self.n_throws) % 2 != 0:
                raise ValueError(
                    '%s: centre_orbit needs an EVEN Throw count (an odd count '
                    'ends on Ball 1\'s Stop onto Ball 2 at an orbit Site, '
                    'closer than a ball diameter at the small radii), got %d; '
                    'not rounded up -- ask for %d or %d'
                    % (ORBIT_ODD_THROW_COUNT, int(self.n_throws),
                       int(self.n_throws) - 1, int(self.n_throws) + 1))
        bad = tuple(b for b in self.phantom_balls if int(b) not in (0, 1))
        if bad:
            raise ValueError('phantom_balls may only name schedule ball ids '
                             '0 or 1, got %r' % (self.phantom_balls,))
        if self.apex_m_ball_b is not None and not float(self.apex_m_ball_b) > 0.0:
            raise ValueError('apex_m_ball_b must be > 0 m (or None = apex_m), '
                             'got %r' % (self.apex_m_ball_b,))

    def apex_for(self, ball_id: int) -> float:
        """The Apex (m) schedule ball ``ball_id`` is thrown to."""
        if int(ball_id) == 1 and self.apex_m_ball_b is not None:
            return float(self.apex_m_ball_b)
        return float(self.apex_m)


# ── The per-beat event stream (learner-generalisation P4, D-P4-1) ────────────
#
# A Pattern is compiled through a STREAM of Throws, one :class:`BeatEvent`
# each: :func:`columns_events` writes Columns' stream, :func:`compile_beats`
# turns any stream into the Schedule, :func:`next_beat` is the rule a beat
# whose flight or Dwell differs from the opening one must pass, and
# :func:`columns_change` rewrites a Columns stream's tail.  A stream is a
# FINITE tuple whose last event is the Stop: nomination plans the whole
# Schedule at accept, so the Stop is known at compile time.

#: :func:`next_beat`'s answer codes and :func:`compile_beats` /
#: :func:`columns_change`'s refusal names (every ValueError they raise for a
#: beat starts with one of these).
BEAT_OK = 'OK'
#: A non-zero :attr:`BeatEvent.yaw_rad` (dormant until the per-beat yaw lands).
BEAT_YAW_NOT_SUPPORTED = 'BEAT_YAW_NOT_SUPPORTED'
#: The Dwell before the Throw is under :data:`MIN_WINDOW_S` (the carried
#: Throw's window floor).
BEAT_DWELL_TOO_SHORT = 'BEAT_DWELL_TOO_SHORT'
#: The transit before the in-flight ball's Catch is under ``tau_min``.
BEAT_NO_TRANSIT = 'BEAT_NO_TRANSIT'
#: The transit after the in-flight ball's NEXT release is under ``tau_min``.
BEAT_NEXT_NO_TRANSIT = 'BEAT_NEXT_NO_TRANSIT'
#: The opening pair does not share one cycle (``|f_1 + d_1 - 2 beta0| > 1e-9``).
BEAT_MISMATCH = 'BEAT_MISMATCH'
#: ``release_kind='carried'`` (the oval's carried Throw; compile_oval's P5).
BEAT_CARRIED_NOT_SUPPORTED = 'BEAT_CARRIED_NOT_SUPPORTED'
#: :func:`columns_change` asked for a Throw it cannot change (see there).
BEAT_CHANGE_RANGE = 'BEAT_CHANGE_RANGE'
#: A stream whose structure the compiler does not build (ball order, Sites,
#: Holding start, the Stop's target, an empty stream).
BEAT_STREAM_INVALID = 'BEAT_STREAM_INVALID'
#: :meth:`Schedule.with_events` on a Schedule with no :class:`BeatSource`.
BEAT_NOT_SUPPORTED = 'BEAT_NOT_SUPPORTED'

#: The two values :attr:`BeatEvent.release_kind` may take.
RELEASE_KINDS = ('free_cup', 'carried')


@dataclasses.dataclass(frozen=True)
class BeatEvent:
    """One Throw of a beat stream (:func:`compile_beats`).

    ``dwell_s`` is the Dwell of THIS ball before this Throw (touch-down to
    release); for event 0 (the launch from rest, window ``launch_s``) it is
    the Dwell ball 0 would have, which with event 1's sets the opening Beat
    ``beta0 = (f_0 + d_0) / 2``.  ``ball_id`` is the schedule ball id (event
    ``i`` is ball ``i % 2``).  ``yaw_rad`` is DORMANT: any non-zero value is
    refused by name (``-0.0`` is zero).  ``release_kind='carried'`` is
    accepted here and refused by :func:`compile_beats` by name.
    """

    throw_site: Site
    catch_site: Site
    apex_m: float
    dwell_s: float
    yaw_rad: float = 0.0
    ball_id: int = 0
    release_kind: str = 'free_cup'
    #: The lateral part of this Throw's ``y_d`` (m, Robot frame): where its
    #: commanded landing sits off its catch Site. ``(0, 0)`` for every Throw
    #: but the Hop of a Pattern with ``hop_outward_bias_m`` (BUG-198).
    land_dy_m: Tuple[float, float] = (0.0, 0.0)

    def __post_init__(self):
        dy = tuple(float(v) for v in self.land_dy_m)
        if len(dy) != 2 or not all(math.isfinite(v) for v in dy):
            raise ValueError('%s: land_dy_m must be two finite numbers, got %r'
                             % (BEAT_STREAM_INVALID, self.land_dy_m))
        object.__setattr__(self, 'land_dy_m', dy)
        if not (isinstance(self.throw_site, Site)
                and isinstance(self.catch_site, Site)):
            raise ValueError('%s: throw_site and catch_site must be Sites, '
                             'got %r, %r' % (BEAT_STREAM_INVALID,
                                             self.throw_site, self.catch_site))
        if not (math.isfinite(float(self.apex_m))
                and float(self.apex_m) > 0.0):
            raise ValueError('%s: apex_m must be finite and > 0, got %r'
                             % (BEAT_STREAM_INVALID, self.apex_m))
        if not math.isfinite(float(self.dwell_s)):
            raise ValueError('%s: dwell_s must be finite, got %r'
                             % (BEAT_STREAM_INVALID, self.dwell_s))
        if float(self.yaw_rad) != 0.0:
            raise ValueError(
                '%s: yaw_rad %r -- a per-beat yaw is dormant until it lands '
                '(P2); only 0.0 is accepted' % (BEAT_YAW_NOT_SUPPORTED,
                                                 self.yaw_rad))
        if self.release_kind not in RELEASE_KINDS:
            raise ValueError('%s: release_kind must be one of %r, got %r'
                             % (BEAT_STREAM_INVALID, RELEASE_KINDS,
                                self.release_kind))


@dataclasses.dataclass(frozen=True)
class BeatSource:
    """What a Schedule was compiled from (:attr:`Schedule.source`): the beat
    stream and every other :func:`compile_beats` argument, so the Schedule
    can be recompiled with a changed stream (:meth:`Schedule.with_events`).

    ``inflight`` is the Throw that put ball 1 in the air before ``t0`` (its
    Apex and Dwell are the opening pair's second half; a one-Throw stream has
    no event 1 to read them from)."""

    events: Tuple[BeatEvent, ...]
    launch_s: float
    rest_tail_s: float
    phantom_balls: Tuple[int, ...]
    t0_abs_s: Optional[float]
    feed: Optional[LandingPrior]
    holding_start: bool
    inflight: Optional[BeatEvent] = None
    #: The Schedule label a non-Columns stream compiles under
    #: (:data:`CENTRE_ORBIT`); ``None`` = Columns' own (``'columns'`` /
    #: :data:`COLUMNS_HIGHLOW`).
    label: Optional[str] = None


@dataclasses.dataclass(frozen=True)
class Schedule:
    """An ordered, immutable timeline of skills. The executor tracks which of
    ``skills`` it has already dispatched — this object does not mutate."""

    skills: Tuple[Skill, ...]
    flight_s: float
    beat_s: float
    transit_s: float
    dwell_s: float
    t0_abs_s: float
    #: Which compiler built this schedule — ``'columns'``
    #: (:func:`compile_columns`; :data:`COLUMNS_HIGHLOW` when its two balls
    #: fly to different Apexes, JP-9), ``'self_toss'``, ``'hop'`` or ``'oval_1ball'``
    #: (the fixed-role one-ball oval, ``OneBallPattern.roles='fixed'``)
    #: (:func:`compile_one_ball`, one or two sites — R4, owner decision D1
    #: 2026-09-23).  ``compile_reload`` (R4, owner decision D4 2026-09-23)
    #: fills this with ``'self_toss'``/``'hop'`` too, NOT a third label — its
    #: own PRE-TILT REST / held CATCH / DECAY REST never reach
    #: :meth:`SkillExecutor._command_u` (only a THROW does), and every THROW
    #: it schedules afterward is kinematically an ordinary self-toss/hop
    #: throw (same site, same apex/dwell, a fresh-origin THROW 0 from a level
    #: rest then dwell-carried throws) — so that pattern's own label is the CORRECT
    #: one, and a ``'reload'`` label would only send every such throw to a
    #: pattern the planner has no treatment for (until 2026-11-06: a box that
    #: does not exist, no sweep ran at R4).  Read per-pattern at dispatch
    #: (:mod:`~jugglebot.motion.skills.admissible`), for which the (retired)
    #: Admissible box was swept per pattern.  REQUIRED, no default (R4 audit
    #: call, 2026-09-23): a schedule with no stated pattern is a schedule the
    #: executor cannot safely key per-pattern behaviour on, and a defaulted
    #: label would let a hand-built schedule silently borrow another
    #: pattern's treatment (until 2026-11-06, another pattern's swept box).
    pattern: str
    #: Schedule ball ids that are motion-only — see :class:`Pattern`'s own
    #: field (the ONE place a compiler sets this to anything but ``()``:
    #: :func:`compile_columns`, when ``pattern.phantom_balls`` is non-empty).
    #: ``()`` for every schedule :func:`compile_one_ball` / :func:`compile_reload`
    #: / :func:`compile_reload_wait` build — no pattern's ball is ever a
    #: phantom except B2's ``columns_1ball`` and R5 sitting 4's
    #: ``columns_1ball_fed``.
    phantom_balls: Tuple[int, ...] = ()
    #: Per-ball timing of a high-low Columns (JP-9, :func:`columns_ball_timing`),
    #: indexed by schedule ball id: ``(ball A, ball B)``. ``()`` (EVERY schedule
    #: whose balls share one Apex -- all of them before JP-9) means the scalars
    #: above hold for both balls; read them through :meth:`dwell_for` /
    #: :meth:`flight_for`, never by indexing. When set, the SCALARS keep one
    #: meaning, the HIGH ball's: :attr:`flight_s` = the longer flight,
    #: :attr:`dwell_s` = the commanded Dwell (which the high ball keeps),
    #: :attr:`transit_s` = ``transit_s(flight_s, dwell_s)`` (the high ball's),
    #: :attr:`beat_s` = the one Beat both balls share.
    dwell_by_ball: Tuple[float, ...] = ()
    flight_by_ball: Tuple[float, ...] = ()
    #: The :class:`BeatSource` this Schedule was compiled from
    #: (:func:`compile_beats`; every :func:`compile_columns` Schedule), or
    #: None when it cannot be recompiled from a stream (every other compiler,
    #: :func:`compile_reload_columns` / :func:`compile_rest_columns`
    #: included: their lead-in is not in the stream).  A recipe, not
    #: compiled output: it takes no part in equality, and a Schedule derived
    #: by editing ``skills`` (a survivor tail) must clear it.
    source: Optional[BeatSource] = dataclasses.field(
        default=None, compare=False, repr=False)

    def with_events(self, events) -> 'Schedule':
        """This Schedule recompiled from ``events`` with every other
        :attr:`source` argument unchanged (:func:`compile_beats`; raises what
        it raises).  ``BEAT_NOT_SUPPORTED`` when there is no source."""
        src = self.source
        if src is None:
            raise ValueError(
                '%s: this Schedule (pattern %r) has no beat source -- only a '
                'compile_beats / compile_columns Schedule can be recompiled '
                'from a changed stream' % (BEAT_NOT_SUPPORTED, self.pattern))
        return compile_beats(tuple(events), launch_s=src.launch_s,
                             rest_tail_s=src.rest_tail_s,
                             phantom_balls=src.phantom_balls,
                             t0_abs_s=src.t0_abs_s, feed=src.feed,
                             holding_start=src.holding_start, inflight=src.inflight,
                             label=src.label)

    def dwell_for(self, ball_id: int) -> float:
        """The Dwell (s) schedule ball ``ball_id`` spends in the Cup between
        its Catch and its next Throw (until 2026-11-06 also the ``dwell_s``
        stamp of the Admissible box's cells for that ball). :attr:`dwell_s` unless this is a high-low
        Columns, where the LOW ball dwells longer (:func:`columns_ball_timing`)."""
        if self.dwell_by_ball:
            return float(self.dwell_by_ball[int(ball_id)])
        return float(self.dwell_s)

    def flight_for(self, ball_id: int) -> float:
        """The flight time (s) of schedule ball ``ball_id``'s nominal Throw
        (:attr:`flight_s` unless this is a high-low Columns)."""
        if self.flight_by_ball:
            return float(self.flight_by_ball[int(ball_id)])
        return float(self.flight_s)

    def due(self, t_abs_s: float) -> Tuple[Skill, ...]:
        """Skills whose dispatch instant has passed by ``t_abs_s``."""
        return tuple(s for s in self.skills
                     if s.dispatch_s() <= float(t_abs_s))

    def is_phantom(self, ball_id: int) -> bool:
        """True if ``ball_id`` is this schedule's motion-only ball (B2).

        THE INVARIANT this flag enforces, at its three call sites
        (``SkillNode._maybe_announce``, ``SkillExecutor._register_outcome``,
        ``SkillExecutor._tracked_landing``): **a phantom ball produces
        motion and nothing else.** Its skills install exactly like a real
        ball's — same cup transit, same hand stroke, same leg dynamics — but
        it arms no tracker latch, waits on no release evidence, writes no
        OUTCOME row, trains no learner row, and its catches never read a
        tracker fit (open-loop on the schedule, no re-aim).
        """
        return int(ball_id) in self.phantom_balls


#: Knots of margin the CLOSING REST's splice base keeps PAST the end of the
#: last catch's own rest tail, so that REST is a FRESH ORIGIN from a machine
#: already at rest (``executor.install_is_fresh``: ``t_now + splice_lead_s >= record.end_s``)
#: and never a splice into the tail's last knots.
#:
#: MEASURED 2026-09-23 (scratchpad ``probe_r4_hop_schedule.py``, the one-ball HOP
#: at 250 mm through the real install chain, limits 300/5000/150000/3500): with
#: the REST's event exactly ``2 * rest_tail`` after the last touch-down its splice
#: base lands ON the tail's terminal knot, the QP's ``round(period / dt)`` puts
#: the record's end up to half a knot later than that base, and the install
#: therefore takes the SPLICE branch — whose seam re-gate read 156 495 mm/s³ of
#: leg jerk against 150 000 (the 100 mm hop passed at 101 394 by margin, not by
#: construction).  This is R3's carried item (m) ("the closing REST after a
#: spliced catch is intermittently refused LIMIT_JERK ... 24 % of tick phases
#: at 0.9 m"), now deterministic at 250 mm.  Two knots covers the rounding
#: (≤ half a knot) plus the tick quantisation of the dispatch (one knot) with a
#: knot to spare; the attempt ends 50 ms later, which nothing measures.
REST_FRESH_MARGIN_KNOTS = 2
REST_FRESH_MARGIN_S = REST_FRESH_MARGIN_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)


def closing_rest_t_abs(last_catch_t_abs_s: float, rest_tail_s: float) -> float:
    """The event instant of a schedule's CLOSING REST: two ``rest_tail_s`` after
    the last touch-down (one for that catch's own tail, one for the REST's window
    — one tail would dispatch the REST before the touch-down and splice the catch
    away) plus :data:`REST_FRESH_MARGIN_S`, so the REST installs as a fresh origin
    from rest rather than a splice into the tail's final knots."""
    return (float(last_catch_t_abs_s) + 2.0 * float(rest_tail_s)
            + REST_FRESH_MARGIN_S)


def _check_window(name: str, window_s: float) -> None:
    if window_s < MIN_WINDOW_S - 1e-12:
        raise ValueError(
            '%s window %.4f s is below the %d-knot floor (%.4f s at %.4f s/knot)'
            ' — nothing this short leaves the gate a stencil to measure'
            % (name, window_s, MIN_WINDOW_KNOTS, MIN_WINDOW_S,
               float(hw.JB_TRAJ_KNOT_DT_S)))


def _fold_catch_throw_pairs(skills, dwell_s, fixed_roles: bool = False):
    """Fold every same-site (CATCH, THROW) pair of ONE ball into one CATCH.

    ``fixed_roles`` (the one-ball oval, ``OneBallPattern.roles='fixed'``)
    folds ACROSS sites too: the CATCH at C carries the THROW at T, and the
    folded :class:`ThenThrow` records ``release_site`` = the THROW's site (the
    folded skill keeps the CATCH site as ``.site``).  Same-site folds leave
    ``release_site`` None.

    The event TABLE is unchanged — the ball is still caught at ``t_land`` and
    still released at ``t_land + dwell``.  What changes is how many segments
    those two events are planned as: one, with the release carried on the
    catch's :attr:`Skill.then_throw` (see :class:`ThenThrow` for the measured
    reason).  The first throw, which comes from rest and has no catch before it,
    stays a THROW skill; the chronologically last catch has no throw after it
    and stays a standalone CATCH.

    ``dwell_s`` is one float for every ball, or a per-ball-id sequence
    (high-low Columns, :func:`columns_ball_timing`: the low ball dwells
    longer, so its CATCH pairs with the THROW one LONGER dwell later).
    """
    if isinstance(dwell_s, (tuple, list)):
        dwell_of = tuple(float(d) for d in dwell_s)
    else:
        dwell_of = None
    out = []
    folded = set()
    for i, sk in enumerate(skills):
        if i in folded:
            continue
        if sk.kind != CATCH:
            out.append(sk)
            continue
        pair = None
        for j in range(i + 1, len(skills)):
            other = skills[j]
            if (other.kind == THROW and other.ball_id == sk.ball_id
                    and (fixed_roles or other.site is sk.site)
                    and abs(other.t_abs_s - (sk.t_abs_s + (
                        dwell_s if dwell_of is None
                        else dwell_of[int(sk.ball_id)]))) <= 1e-9):
                pair = (j, other)
                break
        if pair is None:
            out.append(sk)
            continue
        j, throw = pair
        folded.add(j)
        out.append(dataclasses.replace(sk, then_throw=ThenThrow(
            t_release_abs_s=throw.t_abs_s, y_d=throw.y_d, target=throw.target,
            shadow_landing=throw.shadow_landing,
            release_site=(None if throw.site is sk.site else throw.site))))
    return out


def _release_instants(sk: Skill) -> Tuple[float, ...]:
    """The wall-clock instants at which ``sk``'s segment lets a ball go.

    A THROW releases at its own event instant; a CATCH carrying a
    :class:`ThenThrow` releases at the carried instant; a standalone CATCH and a
    REST release nothing.
    """
    if sk.kind == THROW:
        return (float(sk.t_abs_s),)
    if sk.kind == CATCH and sk.then_throw is not None:
        return (float(sk.then_throw.t_release_abs_s),)
    return ()


def _assign_leads(skills):
    """Give each skill the dispatch lead its SPLICE KNOT allows.

    A segment whose splice base falls at or before the last release the head
    already carries splices AT that release knot whatever its dispatch instant
    (``executor._snap_to_release``), so its seam cannot move and the extra lead
    is pure solve budget: it gets :data:`HANDOFF_LEAD_S`
    (:data:`SOLVE_BUDGET_KNOTS` + :data:`HANDOFF_LEAD_EXTRA_KNOTS` = 14 knots of
    budget since 2026-10-16).  Every other segment's splice knot tracks its own dispatch —
    dispatch it earlier and it simply splices earlier — so it gets
    :func:`install_lead_s` — :data:`LEAD_S` and the bare
    :data:`SOLVE_BUDGET_KNOTS` (6 knots), or :data:`FRESH_THROW_LEAD_S` (10
    knots of budget since 2026-10-16) for a THROW, the lead the executor
    reserves for the same install.

    In the columns pattern this makes every CATCH a handoff (its base IS the
    previous release — see :func:`compile_columns`) and leaves the launch THROW
    (a fresh origin from rest, on :data:`FRESH_THROW_LEAD_S`) and the REST
    (dispatched a tail after the last touch-down, with no release between) on
    the general lead.  The rule is
    stated on the SEGMENT's geometry, not on the kind, so a pattern that puts a
    standalone catch after a throw gets the handoff lead too.
    """
    # The splice rule itself lives in :func:`splices_at_release`, read through
    # :func:`_splice_sources` -- ONE definition shared with
    # :func:`nominal_segments` (P3b), so the Segment a nomination seeds from a
    # release is exactly the Segment that gets the handoff lead here.
    return [dataclasses.replace(
                sk, lead_s=(HANDOFF_LEAD_S if src is not None
                            else install_lead_s(sk.kind)))
            for sk, src in _splice_sources(skills)]


def splices_at_release(sk: Skill, last_release_s: Optional[float]) -> bool:
    """True when ``sk``'s Segment splices AT the release ``last_release_s``
    (the latest release the head already carries, wall clock), i.e. its splice
    base ``t_abs_s - window_s`` falls at or before that release (1e-9 s
    tolerance).  ``None`` (nothing released yet) -> False.

    The ONE statement of the rule :func:`_assign_leads` gives the handoff lead
    by and :func:`nominal_segments` seeds a Segment from a release by."""
    if last_release_s is None:
        return False
    base = float(sk.t_abs_s) - float(sk.window_s)
    return base <= float(last_release_s) + 1e-9


def _splice_sources(skills):
    """Yield ``(skill, source_idx)`` in order: ``source_idx`` is the index of
    the skill whose release (the LATEST release before this skill, ties to the
    later skill) ``skill`` splices at by :func:`splices_at_release`, or None
    when it does not splice at a release."""
    last_release_s = None
    last_release_idx = None
    for i, sk in enumerate(skills):
        yield sk, (last_release_idx if splices_at_release(sk, last_release_s)
                   else None)
        for t_rel in _release_instants(sk):
            if last_release_s is None or t_rel >= last_release_s:
                last_release_s, last_release_idx = t_rel, i


@dataclasses.dataclass(frozen=True)
class NominalSegment:
    """One Skill of a compiled Schedule as the Segment it puts on the machine
    (:func:`nominal_segments`)."""
    idx: int
    skill: Skill
    kind: str
    #: index of the earlier Skill whose RELEASE this Segment splices at
    #: (:func:`splices_at_release`, the rule :func:`_assign_leads` gives the
    #: handoff lead by), or None when the Segment starts from rest.
    seed_from: Optional[int]


def nominal_segments(schedule: 'Schedule') -> List[NominalSegment]:
    """One :class:`NominalSegment` per Skill of ``schedule``, in dispatch
    order (the P3b nomination walker's iterator, ``motion/skills/nominate``).

    ``seed_from`` comes from :func:`_splice_sources`, the same iterator
    :func:`_assign_leads` reads: a Segment gets :data:`HANDOFF_LEAD_S` iff its
    ``seed_from`` is not None.  REST Skills are yielded too (kind REST, for
    counting); the walker does not gate them (see ``nominate``'s docstring).
    """
    return [NominalSegment(i, sk, sk.kind, src)
            for i, (sk, src) in enumerate(_splice_sources(schedule.skills))]


def schedule_has_shadow_landing(schedule: Schedule) -> bool:
    """True if any skill in ``schedule`` carries the columns Stop's
    cross-site last throw (owner decision D2, 2026-09-30 — ``Skill.
    shadow_landing`` / ``ThenThrow.shadow_landing``, set by
    :func:`compile_columns` for ``n_throws >= 2``): the schedule's clean end
    state is "one ball held, the last ball rests on the platform", not an
    ordinary rest.

    False for every non-columns pattern (neither field is ever set outside
    :func:`compile_columns`) and for a columns attempt whose last throw
    never made it into the final schedule — a D3 drop's survivor tail
    (:meth:`~jugglebot.motion.skills.executor.SkillExecutor.
    _install_survivor_tail`) strips ``then_throw`` before appending its own
    closing REST, so this reads False there too: D2 and D3 are mutually
    exclusive end states by construction, and the caller (``skill_node.
    _log_attempt_end``) only asks this when ``end_code`` is empty — a D3
    drop already has its own, more specific, code.
    """
    # A PHANTOM ball's Stop (the one-ball parity rule in :func:`compile_columns`)
    # lands on nothing and leaves the REAL ball caught and held: that is an
    # ordinary rest, so it does not claim the "last ball rests on the platform"
    # end state.
    phantom = tuple(schedule.phantom_balls)
    return any((sk.shadow_landing
                or (sk.then_throw is not None and sk.then_throw.shadow_landing))
               and int(sk.ball_id) not in phantom
               for sk in schedule.skills)


def _check_clock(name: str, t0_abs_s, feed, holding_start: bool) -> None:
    """The clock-argument refusals :func:`compile_columns` has always made
    (``name`` = the compiler the caller called)."""
    if (t0_abs_s is None) == (feed is None):
        raise ValueError(
            '%s takes exactly one of t0_abs_s (a free clock '
            'instant) or feed (R5: ball B\'s observed arrival, from which '
            't0 is derived) — got t0_abs_s=%r feed=%r'
            % (name, t0_abs_s, feed))
    if holding_start and feed is None:
        raise ValueError(
            "holding_start=True requires feed (a free-t0_abs_s schedule has no "
            "real feed ball to park THROW 0 for)")


def _columns_timing_checked(apex_a_m: float, apex_b_m: float,
                            dwell_s: float) -> ColumnsTiming:
    """:func:`columns_ball_timing` plus the two refusals Columns has always
    made on it (a Dwell that leaves no transit; a high-low low ball with no
    transit), with their exact messages."""
    timing = columns_ball_timing(apex_a_m, apex_b_m, dwell_s)
    t_f = timing.high_flight
    tau = transit_s(t_f, dwell_s)
    flight_of = timing.flights
    if not tau > 0.0:
        raise ValueError(
            'dwell %.4f s >= flight %.4f s leaves no transit — the ball would '
            'have to land before the other hand finishes its dwell'
            % (dwell_s, t_f))
    apex_of = (apex_a_m, apex_b_m)
    for b in (0, 1):
        if not timing.transits[b] > 0.0:
            raise ValueError(
                'high-low Columns: %s (Apex %.3f m, flight %.4f s) has no '
                'transit -- its flight is %.4f s shorter than the high '
                "ball's, which eats the high ball's whole %.4f s transit "
                '(Dwell %.4f s); raise its Apex or shorten the Dwell'
                % (ball_label(b), apex_of[b], flight_of[b],
                   t_f - flight_of[b], tau, dwell_s))
    return timing


def _is_rotating(pattern: Pattern) -> bool:
    return pattern.step_deg is not None and float(pattern.step_deg) != 0.0


def hop_landing_dy_m(pattern: Pattern, throw_site: Site,
                     catch_site: Site) -> Tuple[float, float]:
    """The Hop's landing offset (m, Robot frame) off its target Site
    (BUG-198, owner decision 2026-12-07): ``pattern.hop_outward_bias_m``
    along the unit from the Hop's release Site (the Feed Site, where Ball
    2's first Throw rises) to its target Site, i.e. outward, away from the
    other column. The one place the bias becomes a vector, so it turns with
    ``columns_angle_deg`` and with a rotating pair (whose Hop lands at
    S(2), not at the held Site) and is right for whichever Site the Hop
    targets. ``(0.0, 0.0)`` for a zero bias, a phantom Hop (no Ball 2 to
    pass) or a Hop whose two Sites coincide."""
    b = float(pattern.hop_outward_bias_m)
    if b == 0.0 or 0 in tuple(int(x) for x in pattern.phantom_balls):
        return (0.0, 0.0)
    d = (np.asarray(catch_site.cup_mm, dtype=float)[:2]
         - np.asarray(throw_site.cup_mm, dtype=float)[:2])
    norm = float(np.hypot(d[0], d[1]))
    if norm < 1e-9:
        return (0.0, 0.0)
    return (b * float(d[0]) / norm, b * float(d[1]) / norm)


def columns_events(pattern: Pattern,
                   holding_start: bool = False) -> Tuple[BeatEvent, ...]:
    """Columns' beat stream: one :class:`BeatEvent` per Throw of
    :func:`compile_columns` (D-P4-1).

    Throw ``i`` is ball ``i % 2``, released from (and, but for the Stop,
    caught back at) ``sites[i % 2]``, to that ball's Apex
    (:meth:`Pattern.apex_for`), after that ball's Dwell
    (:func:`columns_ball_timing`: the high ball keeps the commanded Dwell).
    The one-ball PARITY RULE is applied here (a phantom pattern may get one
    more Throw, :func:`compile_columns`); the Stop (last Throw, ``n >= 2``)
    is caught at the OTHER Site, ``sites[n % 2]``; under the Holding start Throw
    0 is released from ``sites[1]``.  Raises today's pattern-level
    ValueErrors with their exact messages (no transit, high-low no transit,
    ``n_throws < 1``).
    """
    timing = _columns_timing_checked(pattern.apex_for(0), pattern.apex_for(1),
                                     pattern.dwell_s)
    n = int(pattern.n_throws)
    if n < 1:
        raise ValueError('n_throws must be >= 1, got %r' % (pattern.n_throws,))
    # The one-ball parity rule (compile_columns' docstring): the Stop must be
    # a phantom's throw.
    if (n >= 2 and pattern.phantom_balls
            and ((n - 1) % 2) not in tuple(pattern.phantom_balls)):
        n += 1
    sites2 = (pattern.sites[0], pattern.sites[1])
    if pattern.orbit_sites is not None:
        return _cycle_events(pattern, n, timing, holding_start,
                             ((pattern.sites[0],), tuple(pattern.orbit_sites)))
    if _is_rotating(pattern):
        if not holding_start:
            raise ValueError(
                '%s: rotating Columns starts only by the Holding start (Throw 0 '
                'leaves the Feed Site %s for S(2)); a t0 start would leave '
                '%s, a Site no ball is caught at'
                % (ROTATING_NEEDS_HOLDING_START, pattern.sites[1].name,
                   pattern.sites[0].name))
        st = rotating_sites(sites2, pattern.step_deg, n)
        return _cycle_events(pattern, n, timing, holding_start,
                             (st[0::2], st[1::2]))
    events = []
    for i in range(n):
        ball_i = i % 2
        site_i = sites2[ball_i]
        # The Stop (D2, 2026-09-30, R5 rescope — E1'): the LAST throw lands
        # at the OTHER site, where the second-to-last ball is caught and held
        # (`sites2[n % 2]`); `n == 1` has no such ball and stays a self-toss.
        is_stop_throw = (i == n - 1 and n >= 2)
        # The Holding start (owner decision, 2026-10-05): THROW 0 only, released
        # from the FEED site; it still lands at its own site.
        is_hop_throw = (holding_start and i == 0)
        events.append(BeatEvent(
            throw_site=sites2[1] if is_hop_throw else site_i,
            catch_site=sites2[n % 2] if is_stop_throw else site_i,
            apex_m=pattern.apex_for(ball_i), dwell_s=timing.dwells[ball_i],
            ball_id=ball_i,
            land_dy_m=(hop_landing_dy_m(pattern, sites2[1], site_i)
                       if is_hop_throw else (0.0, 0.0))))
    return tuple(events)


def _cycle_events(pattern: Pattern, n: int, timing: ColumnsTiming,
                  holding_start: bool,
                  cycles: Tuple[Tuple[Site, ...], Tuple[Site, ...]]
                  ) -> Tuple[BeatEvent, ...]:
    """A two-ball stream in which each ball walks its own Site list
    (``cycles = (ball A's, ball B's)``), the one body of JP-14 Centre and
    orbit (``((C,), orbit)``) and JP-11 rotating Columns (``S(0::2),
    S(1::2)``).

    Throw ``i`` is ball ``b = i % 2``, its ``j``-th (``j = i // 2``): released
    at ``cycles[b][j % m]`` -- where its previous one landed, or its first Site
    for ``j = 0`` -- and aimed at ``cycles[b][(j + 1) % m]``.  The Stop (last
    Throw, ``n >= 2``) lands where Throw ``n - 2``'s ball is held, as
    Columns' does.  Under the Holding start Throw 0 is released from the Feed Site
    ``sites[1]`` and lands at ball A's first aim.  Timing is Columns' (one
    Apex, one Dwell; :class:`Pattern` refuses a second Apex or a phantom).

    Centre and orbit (``n = 2 N + 1``) flies one closed lap: ball B leaves
    every orbit Site once and is held at ``O1`` again when the Stop lands on
    it.  A rotating stream's lists are long enough not to wrap."""
    events = []
    for i in range(n):
        ball_i = i % 2
        cyc = cycles[ball_i]
        m = len(cyc)
        j = i // 2
        throw_site, catch_site = cyc[j % m], cyc[(j + 1) % m]
        land_dy = (0.0, 0.0)
        if holding_start and i == 0:
            throw_site = pattern.sites[1]
            land_dy = hop_landing_dy_m(pattern, throw_site, catch_site)
        if i == n - 1 and n >= 2:
            catch_site = events[n - 2].catch_site
        events.append(BeatEvent(
            throw_site=throw_site, catch_site=catch_site,
            apex_m=pattern.apex_for(ball_i), dwell_s=timing.dwells[ball_i],
            ball_id=ball_i, land_dy_m=land_dy))
    return tuple(events)


def _columns_inflight(pattern: Pattern) -> BeatEvent:
    """The Throw that put ball 1 (B) in the air before ``t0``: caught at
    ``sites[1]``, ball B's Apex and Dwell (the opening pair's second half)."""
    timing = columns_ball_timing(pattern.apex_for(0), pattern.apex_for(1),
                                 pattern.dwell_s)
    return BeatEvent(throw_site=pattern.sites[1], catch_site=pattern.sites[1],
                     apex_m=pattern.apex_for(1), dwell_s=timing.dwells[1],
                     ball_id=1)


def compile_columns(pattern: Pattern, t0_abs_s: Optional[float] = None,
                    feed: Optional[LandingPrior] = None,
                    holding_start: bool = False) -> Schedule:
    """The columns pattern's schedule (plan § 1.2 / § 2.4):
    ``compile_beats(columns_events(pattern, holding_start), ...)`` (P4, D-P4-1).
    The compiler itself -- the timing rule, the fold, the leads, the
    dispatch order, the wall-clock shift -- is :func:`compile_beats`'s
    docstring; what is Columns' own is here.

    **Exactly one of ``t0_abs_s``/``feed`` (R5, owner decision D1,
    2026-09-30).** ``t0_abs_s`` is the pre-R5 free clock instant (still used
    by every caller that already knows when ball B lands — tests, and a
    probe compile). ``feed`` is ball B's REAL, externally-observed arrival
    (a Ball Butler ``ThrowAnnouncement`` or a converged tracker fit,
    ``SkillNode._run_columns``'s FEED WAIT): the whole reason columns needs
    a feed at all is that ``t0`` is not a free choice once a real ball is
    already falling toward site 1 — it is READ OFF that ball's own landing
    instant, ``t0 = feed.t_land_abs_s - transit_s(pattern)`` (the schedule's
    own definition: "ball B is already in flight, landing at site 1 at
    ``t0 + transit_s``", unchanged below), and the initial CATCH carries
    ``landing_prior=feed`` so the executor aims at the OBSERVED arrival
    rather than predicting one from a release this schedule never issued —
    the same mechanism :func:`compile_reload`'s CATCH already uses
    (``executor._predicted_landing`` honours ``Skill.landing_prior``
    unconditionally, no new machinery here). Giving both, or neither, is
    refused: a free ``t0`` and an observed arrival cannot both be the
    authority for when ball B lands.

    Columns is two SELF-tosses (ball A at ``sites[0]``, ball B at ``sites[1]``)
    run half a beat out of phase, not a crossing pattern — each throw's target
    is its OWN site. At ``t0_abs_s`` ball A is in the hand at site 0 (about to
    be thrown) and ball B is already in flight, landing at site 1 at
    ``t0 + transit_s``.

    Throw ``i`` (0-indexed, ``i = 0 .. n_throws-1``) is ball ``i % 2`` from
    ``sites[i % 2]`` at ``t0 + i·beat_s``; its window is ``launch_s`` for the
    very first throw (from rest) and ``dwell_s`` thereafter (the segment
    splices right after the previous catch and releases at ``t_abs_s``). Every
    throw except the LAST gets a matching CATCH at ``t_abs_s + flight_s``, same
    ball, same site, window ``transit_s`` (the segment splices right after the
    release and lands at ``t_abs_s``). Ball B's PRE-EXISTING flight (airborne
    before ``t0``) gets one extra CATCH with no matching THROW in this
    schedule.

    **The Stop (owner decision D2, 2026-09-30, R5 rescope — E1'): the last
    throw is aimed at the OTHER site, not its own.** For ``n_throws >= 2`` the
    last throw's ``target`` is ``sites2[n % 2]`` — the site the
    SECOND-TO-LAST ball is caught and held at (always the other of the two
    sites, since consecutive throws alternate) — and it carries
    ``shadow_landing=True``. Nothing meets it in the air: the schedule's
    closing REST returns to the pre-E1 form, at the chronologically LAST
    CATCH's own site (:func:`closing_rest_t_abs`, unchanged), so by the time
    this throw lands the platform is already sitting there holding the ball
    it caught, and the falling ball strikes it — the platform comes to rest
    holding both (not a resumable state — cone delivery is a later rung).

    This replaces E's first design (a shadow REST that had to physically
    TRAVEL the 100 mm between sites in the ~0.228 s left after the previous
    catch's tail): probed 2026-09-30, that REST refused ``LIMIT_VEL`` at the
    session cap of 300 mm/s (needs >= 0.333 s for 100 mm on velocity alone,
    before any accel/decel ramp). Aiming the throw that is ALREADY being
    planned costs nothing extra and needs no travel at all — the platform
    never has to move a second time; it is already at the site holding the
    other ball. This is schedule-only: no new planner terminal — the last
    throw (or, once folded, the CATCH that carries it) plans exactly like any
    other throw, just aimed cross-site. Probed 2026-09-30 at the reference
    operating point (apex 0.9 m, dwell 0.30 s, separation 100 mm, sitting
    limits 300/5000/150000): the real ``segments.plan_segment`` ACCEPTS the
    cross-site catch-with-throw (peak leg jerk 149 210 mm/s³ against the
    150 000 cap — no headroom, but this is a single terminal event with
    ``u = y_d`` fixed, not a command the learner re-aims, so the
    tight margin is acceptable here and nowhere else).

    **The one-ball PARITY RULE (owner decision, 2026-10-23 — columns_1ball_fed
    and columns_1ball, i.e. ``pattern.phantom_balls`` non-empty).** The Stop
    exists to give a two-ball schedule a place for the ball it cannot catch.
    With a phantom ball there is one real ball and the cup it would land in is
    EMPTY: pointing the Stop at it slammed the real ball into a static cup with
    no catch planned (the k/(k+1) read of the 2026-10-22 goals).  So the Stop
    (throw ``n-1``, ball ``(n-1) % 2``) must always be a PHANTOM's throw: if
    ball ``(n-1) % 2`` is real, ``n`` is raised to ``n + 1``, which hands the
    Stop to the other (phantom) ball.  Counting convention, exact: the
    operator's ``n_throws`` is the number of throws ASKED, phantom throws
    included (``skill_node`` ``num_cycles``); the REAL throws asked are
    unchanged because the one added throw is the phantom's.  Example, phantom
    ball 0, real ball 1 (columns_1ball_fed): ``n = 4`` and ``n = 5`` both
    compile 5 throws, real throws ``i = 1, 3`` (both caught); ``n = 5``
    compiles as asked.  Phantom ball 1 (columns_1ball): ``n = 5`` compiles 6.
    Two-ball columns (no phantom) is untouched.

    Closing walk-through (columns_1ball_fed, ``n = 4`` -> 5, apex 0.9 m, dwell
    0.27 s: t_f 0.857, beta 0.563, tau 0.293 s; times from THROW 0, sites
    A = P2, feed = P1): the last real throw is ``i = 3`` (ball 1, P1 -> P1,
    ``+1.690`` release, folded into the CATCH landing ``+1.420``).  The Stop is
    ``i = 4`` (ball 0, the phantom): released at ``+2.254`` from P2, target P1,
    ``shadow_landing`` (an empty stroke), folded into the phantom's catch at
    P2 (``+1.984``).  Ball 1 lands at P1 at ``+1.690 + 0.857 = +2.547``: a
    standalone, ordinary transit CATCH (window tau).  The closing REST is at
    ``+2.547 + 2*0.30 + 0.05 = +3.197`` at P1, holding that ball.  Skill order:
    ... CATCH ball1 + then_throw, CATCH ball0 (phantom) + then_throw Stop,
    CATCH ball1, REST.  Rest-terminal, first-skill-REST and level-terminal
    (I-PLAN-7/8/9) are untouched: no new segment shape, the compiler still ends
    on a standalone CATCH plus the REST at its site.

    ``n_throws == 1`` (a single launch, nothing caught yet) keeps the pre-R5
    behaviour: the only throw stays at its own site, ``shadow_landing`` stays
    ``False`` — there is nothing held to land on.

    The executor bypasses the learner and the online lateral bound entirely
    for a ``shadow_landing`` throw (``u = y_d`` exactly, no clip; until
    2026-11-06 the offline box was swept only for SAME-site throws and this is
    a cross-site one), and precision
    buys nothing when the ball is landing on a ball already at rest — see
    ``executor.SkillExecutor._command_u``.

    **The Holding start (owner decision, 2026-10-05, R5 sitting-6 prep —
    every fed schedule).** The pre-R5 fed entry parked
    ball A at ``sites[0]`` and throws it there (THROW 0, a self-toss) while
    ball B is still falling toward ``sites[1]`` — so the cup has to TRANSIT
    from ``sites[0]`` to ``sites[1]`` between the launch and the feed catch,
    arriving against the feed ball's own velocity rather than parked and
    waiting (measured, bag 2026-10-05_16-42-57: 13/21 ``columns_1ball_fed``
    runs never even reached the feed catch window, and the 6 that did caught
    0/6 clean). Under the Holding start, ball A is instead held at the FEED site
    (``sites[1]``) through the opening REST and THROW 0 releases it FROM
    THERE, cross-site, at ``target=sites[0]`` — same apex, same flight time,
    same ``t0`` as the self-toss it replaces (only the release ``site``
    changes; the catch that follows it, and everything else in the
    schedule, keeps landing at ``sites[0]`` exactly as before). The cup is
    therefore already parked at ``sites[1]`` and simply stays there for the
    feed catch, instead of arriving mid-transit. ``holding_start=True`` requires
    ``feed is not None`` — a free-``t0_abs_s`` schedule has no real feed
    ball to park for, so there is nothing for the hop to buy — and raises
    ``ValueError`` otherwise. The default ``holding_start=False`` is NOT a
    selectable "entry": it is the plain self-toss THROW 0 that the
    free-``t0_abs_s`` compiles and ``columns_1ball``'s phantom-fed tail
    (:func:`compile_reload_columns`/:func:`compile_rest_columns`, which feed
    a synthetic prior into a cup already parked at ball A's own site) have
    always used. The feed CATCH keeps ``receive_tilt=(0.0,
    0.0)`` unchanged (the level-pinned touch-down attitude, independent of
    which entry parked the cup there). THROW 0 carries
    :attr:`Skill.entry_hop` under the Holding start (see that attribute for the
    executor-side bypass). The 'transit' entry (pre-R5
    self-toss) was retired as a ``skill_node`` choice 2026-10-14 after the Holding start met the R5 gate at
    sitting 8; ``columns_entry`` no longer exists.

    **High-low Columns (JP-9, ``pattern.apex_m_ball_b`` set and different
    from ``apex_m``; owner-confirmed framing 2026-10-30).** Ball A flies to
    ``apex_m``, ball B to ``apex_m_ball_b`` (each Skill's ``y_d``); the Beat
    comes from the HIGH ball, which keeps the commanded Dwell; the LOW ball
    dwells longer and its transit is shorter (:func:`columns_ball_timing`).
    Every per-ball window above reads that ball's own value -- the initial
    CATCH (ball B's transit), each CATCH (its ball's transit, landing one of
    ITS flights after the throw), each carried THROW (its ball's Dwell) -- so
    every CATCH still splices on the previous release (``base = t_land -
    tau_i = t_throw + beta``). A low ball whose transit would be ``<= 0`` is
    refused by name. The Schedule is labelled :data:`COLUMNS_HIGHLOW` (its
    own pattern label; formerly its own admissible-box cells) and carries ``dwell_by_ball`` /
    ``flight_by_ball``; its scalars are the HIGH ball's. Equal Apexes compile
    today's schedule bit for bit, label ``'columns'`` included.

    The Schedule holds ``n_throws + 2`` skills and carries
    :attr:`Schedule.source` (its stream, :func:`columns_events`), so it can be
    recompiled with a changed tail (:func:`columns_change`,
    :meth:`Schedule.with_events`).
    """
    # The clock refusals come first, before any pattern refusal (the order
    # `compile_columns` has always raised in).
    _check_clock('compile_columns', t0_abs_s, feed, holding_start)
    events = columns_events(pattern, holding_start=holding_start)
    return compile_beats(events, launch_s=pattern.launch_s,
                         rest_tail_s=pattern.rest_tail_s,
                         phantom_balls=pattern.phantom_balls,
                         t0_abs_s=t0_abs_s, feed=feed, holding_start=holding_start,
                         inflight=_columns_inflight(pattern),
                         label=(CENTRE_ORBIT if pattern.orbit_sites is not None
                                else COLUMNS_ROTATING if _is_rotating(pattern)
                                else None))


@dataclasses.dataclass(frozen=True)
class BeatDecision:
    """:func:`next_beat`'s answer.  ``t_release_s`` / ``transit_s`` are filled
    for a refusal too (the numbers the refusal is about)."""
    ok: bool
    code: str
    detail: str
    t_release_s: float
    transit_s: float


def next_beat(t_catch_own_s: float, t_catch_inflight_s: float,
              event: BeatEvent, *, next_dwell_s: Optional[float] = None,
              tau_min_s: float = MIN_WINDOW_S) -> BeatDecision:
    """The next-beat rule (D-P4-2), pure: may ``event``'s ball, caught at
    ``t_catch_own_s``, be thrown after ``event.dwell_s`` while the OTHER ball
    is in flight to its Catch at ``t_catch_inflight_s``?

    ``t_r = t_catch_own + d``; ``tau = t_catch_inflight - t_r`` (the transit
    the Cup has from this release to the in-flight ball's Catch).  Refusals,
    in this order: ``BEAT_YAW_NOT_SUPPORTED``; ``BEAT_DWELL_TOO_SHORT``
    (``d < MIN_WINDOW_S``, the carried Throw's window floor);
    ``BEAT_NO_TRANSIT`` (``tau < tau_min_s``); ``BEAT_NEXT_NO_TRANSIT`` (given
    ``next_dwell_s``, the in-flight ball's standing Dwell: the transit after
    ITS next release, ``t_r + f - (t_catch_inflight + next_dwell_s)``, is
    under ``tau_min_s`` -- this Throw would land before the beat after it can
    be made).  Every comparison is strict and has no tolerance: a value
    exactly AT a floor passes, one float below it is refused.  ``tau_min_s``
    defaults to :data:`MIN_WINDOW_S`, the 4-knot floor :func:`_check_window`
    holds every CATCH window to.  Planner feasibility of the transit is NOT
    in this function (the nomination walker's and the command-time check's).
    """
    d = float(event.dwell_s)
    t_r = float(t_catch_own_s) + d
    t_in = float(t_catch_inflight_s)
    tau = t_in - t_r
    tau_min = float(tau_min_s)

    def no(code, detail):
        return BeatDecision(False, code, detail, t_r, tau)

    if float(event.yaw_rad) != 0.0:
        return no(BEAT_YAW_NOT_SUPPORTED,
                  'yaw_rad %r: a per-beat yaw is dormant' % (event.yaw_rad,))
    if d < MIN_WINDOW_S:
        return no(BEAT_DWELL_TOO_SHORT,
                  'dwell %.4f s is under the %d-knot window floor %.4f s'
                  % (d, MIN_WINDOW_KNOTS, MIN_WINDOW_S))
    if tau < tau_min:
        return no(BEAT_NO_TRANSIT,
                  'transit %.4f s (in-flight Catch %.4f s - release %.4f s) '
                  'is under tau_min %.4f s' % (tau, t_in, t_r, tau_min))
    if next_dwell_s is not None:
        f = flight_s(event.apex_m)
        tau_next = t_r + f - (t_in + float(next_dwell_s))
        if tau_next < tau_min:
            return no(BEAT_NEXT_NO_TRANSIT,
                      'the transit after the in-flight ball\'s next release '
                      '(this Catch %.4f s - that release %.4f s + %.4f s '
                      'dwell) is %.4f s, under tau_min %.4f s'
                      % (t_r + f, t_in, float(next_dwell_s), tau_next,
                         tau_min))
    return BeatDecision(True, BEAT_OK, '', t_r, tau)


def _same_site(a: Site, b: Site) -> bool:
    return a is b or (a.name == b.name
                      and bool(np.array_equal(a.cup_mm, b.cup_mm)))


@dataclasses.dataclass(frozen=True)
class _BeatTimes:
    """The event table of a beat stream on its own clock (``t_r[0] = 0``)."""
    timing: ColumnsTiming       # the OPENING pair's (Schedule scalars)
    dwell_cmd: float            # the opening's commanded (high-ball) Dwell
    tau: float                  # transit_s(high flight, dwell_cmd)
    t_init: float               # ball 1's pre-existing flight lands
    init_window: float
    t_r: Tuple[float, ...]      # release of event i
    t_c: Tuple[float, ...]      # catch of event i's ball (the Stop's too)
    windows: Tuple[float, ...]  # CATCH i's window, i <= n - 2
    window_legacy: Tuple[bool, ...]
    first_deviation: Optional[int]


def _opening(events, inflight):
    """``(pre, timing, dwell_cmd)``: the event that put ball 1 in the air
    (``inflight``, else derived from event 1), the opening pair's
    :class:`ColumnsTiming` and commanded Dwell.  Raises the legacy timing
    refusals, ``BEAT_STREAM_INVALID`` and ``BEAT_MISMATCH``."""
    n = len(events)
    if n >= 2:
        e1 = events[1]
        derived = BeatEvent(throw_site=e1.throw_site,
                            catch_site=e1.throw_site, apex_m=e1.apex_m,
                            dwell_s=e1.dwell_s, ball_id=1,
                            release_kind=e1.release_kind)
        if inflight is None:
            pre = derived
        else:
            if not (float(inflight.apex_m) == float(e1.apex_m)
                    and float(inflight.dwell_s) == float(e1.dwell_s)
                    and _same_site(inflight.catch_site, e1.throw_site)):
                raise ValueError(
                    '%s: inflight (Apex %r, Dwell %r, caught at %s) is not '
                    'event 1\'s ball (Apex %r, Dwell %r, released at %s)'
                    % (BEAT_MISMATCH, inflight.apex_m, inflight.dwell_s,
                       inflight.catch_site.name, e1.apex_m, e1.dwell_s,
                       e1.throw_site.name))
            pre = inflight
    else:
        if inflight is None:
            raise ValueError(
                '%s: a one-Throw stream needs inflight= (ball 1\'s '
                'pre-existing flight: its Apex and Dwell)'
                % (BEAT_STREAM_INVALID,))
        pre = inflight
    e0 = events[0]
    f0, f1 = flight_s(e0.apex_m), flight_s(pre.apex_m)
    d0, d1 = float(e0.dwell_s), float(pre.dwell_s)
    # The high ball keeps the commanded Dwell (columns_ball_timing).
    dwell_cmd = d0 if f0 >= f1 else d1
    timing = _columns_timing_checked(float(e0.apex_m), float(pre.apex_m),
                                     dwell_cmd)
    beta0 = (f0 + d0) / 2.0
    if abs(f1 + d1 - 2.0 * beta0) > 1e-9:
        raise ValueError(
            '%s: the opening pair is not on one cycle -- ball 0 flight %.6f '
            '+ dwell %.6f = %.9f s, ball 1 flight %.6f + dwell %.6f = %.9f s'
            % (BEAT_MISMATCH, f0, d0, f0 + d0, f1, d1, f1 + d1))
    return pre, timing, dwell_cmd


def _beat_times(events, pre, timing, dwell_cmd,
                general: bool = False) -> _BeatTimes:
    """The event table (D-P4-1's rule, literal):

        t_r(0) = 0;  ball 1's pre-existing flight lands at f_1 - beta0
        t_r(i) = t_c(the previous catch of ball i) + d_i        (i >= 1)
        t_c(i) = t_r(i) + flight_s(apex_i)
        window of CATCH i = t_c(i) - t_r(i + 1)

    BIT-IDENTITY: while an event's inputs are the opening values (its Dwell
    is its ball's opening Dwell, the catch it follows was itself computed
    the legacy way) the legacy expressions are used (``i * beta``,
    ``t_throw + flight_of[ball]``, ``tau_of[ball]``), so a 2-periodic stream
    compiles to today's floats bit for bit; the recursion applies from the
    first deviation on.  ``general=True`` (tests only) takes the recursion
    everywhere: equal to the legacy table to ~1e-15 s, not bit for bit.
    """
    n = len(events)
    beta = timing.beat
    flight_of = timing.flights
    dwell_of = timing.dwells
    tau_of = timing.transits
    tau = transit_s(timing.high_flight, dwell_cmd)
    t0_rel = 0.0
    if general:
        beta0 = (flight_s(events[0].apex_m) + float(events[0].dwell_s)) / 2.0
        t_init = flight_s(pre.apex_m) - beta0
        init_window = t_init
    else:
        t_init = t0_rel + tau_of[1]
        init_window = tau_of[1]
    t_r, t_c, lr, lc = [], [], [], []
    for i, ev in enumerate(events):
        b = i % 2
        f_i = flight_s(ev.apex_m)
        if i == 0:
            prev_c, prev_leg = None, True
        elif i == 1:
            prev_c, prev_leg = t_init, not general
        else:
            prev_c, prev_leg = t_c[i - 2], lc[i - 2]
        leg_r = (not general) and prev_leg and (
            i == 0 or float(ev.dwell_s) == dwell_of[b])
        if i == 0:
            r = t0_rel + i * beta
        elif leg_r:
            r = t0_rel + i * beta
        else:
            r = prev_c + float(ev.dwell_s)
        leg_c = leg_r and f_i == flight_of[b]
        c = (r + flight_of[b]) if leg_c else (r + f_i)
        t_r.append(r)
        t_c.append(c)
        lr.append(leg_r)
        lc.append(leg_c)
    windows, wleg = [], []
    for i in range(n - 1):
        leg = lc[i] and lr[i + 1]
        windows.append(tau_of[i % 2] if leg else t_c[i] - t_r[i + 1])
        wleg.append(leg)
    dev = next((i for i in range(n) if not (lr[i] and lc[i])), None)
    return _BeatTimes(timing=timing, dwell_cmd=dwell_cmd, tau=tau,
                      t_init=t_init, init_window=init_window,
                      t_r=tuple(t_r), t_c=tuple(t_c), windows=tuple(windows),
                      window_legacy=tuple(wleg), first_deviation=dev)


def _check_next_beat(events, bt: _BeatTimes, i: int) -> None:
    """Event ``i`` against :func:`next_beat` (raises ValueError naming the
    code, the Throw and the numbers)."""
    ev = events[i]
    own = bt.t_init if i == 1 else bt.t_c[i - 2]
    nxt = float(events[i + 1].dwell_s) if i + 1 < len(events) else None
    dec = next_beat(own, bt.t_c[i - 1], ev, next_dwell_s=nxt)
    if not dec.ok:
        raise ValueError(
            '%s: Throw %d (%s, Apex %.3f m, Dwell %.4f s): %s'
            % (dec.code, i, ball_label(ev.ball_id), float(ev.apex_m),
               float(ev.dwell_s), dec.detail))


def _validate_stream(events, pre, holding_start: bool) -> None:
    """The stream structure :func:`compile_beats` builds (BEAT_STREAM_INVALID /
    BEAT_CARRIED_NOT_SUPPORTED)."""
    n = len(events)
    for i, ev in enumerate(tuple(events) + (pre,)):
        if not isinstance(ev, BeatEvent):
            raise ValueError('%s: event %d is not a BeatEvent: %r'
                             % (BEAT_STREAM_INVALID, i, ev))
        if ev.release_kind == 'carried':
            raise ValueError(
                '%s: event %d has release_kind=\'carried\' -- the carried '
                'Throw (the oval) is compile_oval\'s, not this compiler\'s'
                % (BEAT_CARRIED_NOT_SUPPORTED, i))
    for i, ev in enumerate(events):
        if int(ev.ball_id) != i % 2:
            raise ValueError('%s: event %d is ball %d; this compiler '
                             'alternates two balls (event i is ball i %% 2)'
                             % (BEAT_STREAM_INVALID, i, int(ev.ball_id)))
        if i >= 1:
            caught = pre.catch_site if i == 1 else events[i - 2].catch_site
            if not _same_site(ev.throw_site, caught):
                raise ValueError(
                    '%s: Throw %d is released at %s but its ball was caught '
                    'at %s (a free-cup Throw leaves where it was caught)'
                    % (BEAT_STREAM_INVALID, i, ev.throw_site.name,
                       caught.name))
    if int(pre.ball_id) != 1:
        raise ValueError('%s: inflight must be ball 1, got %d'
                         % (BEAT_STREAM_INVALID, int(pre.ball_id)))
    cross0 = not _same_site(events[0].throw_site, events[0].catch_site)
    if cross0 != bool(holding_start):
        raise ValueError(
            '%s: Throw 0 is released at %s and caught at %s, but holding_start=%r '
            '(a cross-site launch is the Holding start and only it)'
            % (BEAT_STREAM_INVALID, events[0].throw_site.name,
               events[0].catch_site.name, holding_start))
    if n >= 2 and not _same_site(events[-1].catch_site,
                                 events[-2].catch_site):
        raise ValueError(
            '%s: the Stop (Throw %d) must land at %s, where Throw %d\'s ball '
            'is caught and held, not at %s'
            % (BEAT_STREAM_INVALID, n - 1, events[-2].catch_site.name, n - 2,
               events[-1].catch_site.name))


def _fold_by_window(skills):
    """:func:`_fold_catch_throw_pairs` for a stream whose Dwells differ per
    Throw: a CATCH is paired with the first later THROW of the same ball at
    the same Site whose splice base (``t_abs_s - window_s``: a carried
    Throw's window IS its Dwell) is that CATCH's touch-down (1e-9 s)."""
    out = []
    folded = set()
    for i, sk in enumerate(skills):
        if i in folded:
            continue
        if sk.kind != CATCH:
            out.append(sk)
            continue
        pair = None
        for j in range(i + 1, len(skills)):
            other = skills[j]
            if (other.kind == THROW and other.ball_id == sk.ball_id
                    and other.site is sk.site
                    and abs((other.t_abs_s - other.window_s)
                            - sk.t_abs_s) <= 1e-9):
                pair = (j, other)
                break
        if pair is None:
            out.append(sk)
            continue
        j, throw = pair
        folded.add(j)
        out.append(dataclasses.replace(sk, then_throw=ThenThrow(
            t_release_abs_s=throw.t_abs_s, y_d=throw.y_d, target=throw.target,
            shadow_landing=throw.shadow_landing, release_site=None)))
    return out


def compile_beats(events, *, launch_s: float, rest_tail_s: float,
                  phantom_balls: Tuple[int, ...] = (),
                  t0_abs_s: Optional[float] = None,
                  feed: Optional[LandingPrior] = None,
                  holding_start: bool = False,
                  inflight: Optional[BeatEvent] = None,
                  label: Optional[str] = None) -> Schedule:
    """The Schedule of a beat stream (P4, D-P4-1): one :class:`BeatEvent`
    per Throw, the last one the Stop.  :func:`compile_columns` is
    ``compile_beats(columns_events(pattern), ...)``.

    ``t0_abs_s`` / ``feed`` / ``holding_start`` are :func:`compile_columns`'s
    (exactly one of the first two; ``feed`` sets ``t0 = feed.t_land_abs_s -
    tau_1``).  ``inflight`` is the Throw that put ball 1 in the air before
    ``t0`` (None = derived from event 1; a one-Throw stream must give it).

    **Timing** (:func:`_beat_times`): the opening pair (event 0 and ball 1's
    pre-existing flight) sets the Beat, ``beta0 = (f_0 + d_0) / 2``, and must
    share one cycle (``BEAT_MISMATCH``); Throw ``i >= 1`` is released one
    Dwell after its ball's previous Catch, and caught one flight later.
    THROW 0's window is ``launch_s``; a carried THROW's is its Dwell; a
    CATCH's is the transit after the release that precedes it.  Every event
    from the first deviation from the opening values on must pass
    :func:`next_beat` (the ValueError names the code, the Throw and the
    numbers); a 2-periodic stream compiles bit for bit as before.  ``label``
    (default ``None``: Columns' own) names a stream of another Pattern
    (:data:`CENTRE_ORBIT`, one Apex only).  The
    Schedule's scalars (``flight_s``, ``beat_s``, ``transit_s``, ``dwell_s``,
    the per-ball tuples, the ``'columns'`` / :data:`COLUMNS_HIGHLOW` label)
    are the OPENING pair's.

    **The Stop** (last event, ``n >= 2``) carries ``shadow_landing`` and must
    land where the previous Throw's ball is held.  Under ``holding_start`` THROW
    0 carries ``entry_hop`` (its release Site differs from its catch Site).
    Refused by name: ``release_kind='carried'``
    (``BEAT_CARRIED_NOT_SUPPORTED``) and any other structure this compiler
    does not build (``BEAT_STREAM_INVALID``).

    THE SCHEDULE IS BUILT ON ITS OWN CLOCK (t = 0 at the first throw) AND
    SHIFTED TO t0_abs_s ONCE, AT THE END. Pairing a catch with its throw, the
    handoff lead (:func:`_assign_leads`) and the dispatch-order check compare
    instants to 1e-9 s. On a ROS wall clock (~1.79e9 s) a double resolves
    only ~2.4e-7 s, so those comparisons failed at random: MEASURED 2026-09-13
    on the robot and offline, a 20-throw schedule compiled at t0 =
    1789263419.5 held 24 skills (two pairs unfolded, each a THROW spliced one
    knot after a rest-terminal catch -> LIMIT_JERK) and every other handoff
    on LEAD_S instead of HANDOFF_LEAD_S (every SPLICE_TOO_LATE of the R2 gate
    sitting), against the correct 22 at t0 = 10 (logbook
    2026-09-13-skill-stack-r2-gate-sittings).

    **Every same-site (CATCH, THROW) pair of one ball is emitted as ONE CATCH
    skill carrying ``then_throw``** (:func:`_fold_catch_throw_pairs`; a
    stream whose Dwells differ per Throw pairs by window,
    :func:`_fold_by_window`), so the schedule holds ``1 + (n − 1) + 1 + 1 =
    n + 2`` skills: the launch THROW from rest, ``n − 1`` catch-with-throws,
    the last (standalone) CATCH, and the REST. Skill ``k`` (``1 <= k <= n -
    1``) is the CATCH that carries Throw ``k``. The event times are
    untouched.

    **Why the dispatch instant of a catch-with-throw lands ON the previous
    release.** Its ``window_s`` is the transit, so its dispatch is
    ``t_land − transit − lead``, and ``t_land − transit`` IS the previous
    release instant — that is what the transit measures (a throw to the
    OTHER hand's next catch), so it holds for every catch in the pattern by
    construction rather than by arithmetic coincidence. The splice knot
    ``splice_knot`` then returns is therefore the release knot itself or one of
    the ``n_detach`` knots after it, which is exactly the case
    ``executor.install_segment`` SNAPS to the release knot and seeds
    post-release — the ring's own handoff, with the ball that just left the cup
    keeping its detach cone.  That splice knot is therefore pinned by the HEAD
    and not by the dispatch, which is why every such skill carries
    :data:`HANDOFF_LEAD_S` (:func:`_assign_leads`) and spends the
    :data:`HANDOFF_LEAD_EXTRA_KNOTS` extra knots on the solve rather than on moving the seam.
    """
    _check_clock('compile_beats', t0_abs_s, feed, holding_start)
    events = tuple(events)
    if not events:
        raise ValueError('%s: an empty stream has no Throw'
                         % (BEAT_STREAM_INVALID,))
    source = BeatSource(events=events, launch_s=launch_s,
                        rest_tail_s=rest_tail_s, phantom_balls=phantom_balls,
                        t0_abs_s=t0_abs_s, feed=feed, holding_start=holding_start,
                        inflight=inflight, label=label)
    pre, timing, dwell_cmd = _opening(events, inflight)
    _validate_stream(events, pre, holding_start)
    # One Site object per place, so the fold's identity test (`other.site is
    # sk.site`) cannot miss two equal Sites built apart.
    canon = []

    def site_of(s):
        for c in canon:
            if _same_site(c, s):
                return c
        canon.append(s)
        return s

    pre_site = site_of(pre.catch_site)
    throw_sites = []
    catch_sites = []
    for ev in events:
        throw_sites.append(site_of(ev.throw_site))
        catch_sites.append(site_of(ev.catch_site))
    t_f = timing.high_flight
    beta = timing.beat
    dwell_of = timing.dwells
    bt = _beat_times(events, pre, timing, dwell_cmd)
    tau = bt.tau
    if feed is not None:
        t0_abs_s = float(feed.t_land_abs_s) - timing.transits[1]
    n = len(events)

    skills = []
    _check_window('initial CATCH', bt.init_window)
    # `feed.t_land_abs_s` is already the ORIGINAL absolute instant (the
    # same "not the relative one `_shifted` would double-shift" note as
    # `compile_reload`'s own CATCH), so it rides through unshifted —
    # `_shifted` below only ever moves `Skill.t_abs_s` / `ThenThrow.
    # t_release_abs_s`, never `landing_prior`.
    #
    # `receive_tilt=(0.0, 0.0)` ONLY when this is a real feed (`feed is not
    # None`): the level-pinned touch-down attitude (`Skill.receive_tilt`'s
    # docstring) is what makes a BB feed's oblique arrival fit the transit +
    # dwell window at all — a `t0_abs_s` schedule's initial catch has no real
    # arrival to pin against (its own self-toss/hop landing is already
    # vertical or near it) and keeps the auto-banked default, `None`.
    skills.append(Skill(kind=CATCH, ball_id=1, site=pre_site,
                        t_abs_s=bt.t_init, window_s=bt.init_window,
                        landing_prior=feed,
                        receive_tilt=((0.0, 0.0) if feed is not None else None)))

    _check_window('THROW 0 (the launch from rest)', launch_s)
    if n >= 2:
        # Every throw after the first is carried by the catch one dwell before
        # it, so the dwell is the span from that catch's touch-down to its
        # release inside ONE window — still a span the gate must be able to
        # measure a jerk across.
        for b in sorted(set(dwell_of)):
            _check_window('dwell (touch-down to the throw the catch carries)',
                          b)

    # The next-beat rule on every Throw from the first deviation on, BEFORE any
    # Skill is built: Throw i's rule checks the window of CATCH i - 1, which a
    # Skill would otherwise be built with first (a negative window raises
    # Skill's own unnamed ValueError).  A stream with no deviation is the
    # legacy table, held to `_check_window` below exactly as before.
    dev = bt.first_deviation
    if dev is not None:
        for i in range(max(1, dev), n):
            _check_next_beat(events, bt, i)
    for i, ev in enumerate(events):
        ball_i = i % 2
        window = launch_s if i == 0 else float(ev.dwell_s)
        # The Stop (D2): the LAST throw (n >= 2) carries shadow_landing; its
        # cross-site target is the stream's (`columns_events`).
        is_stop_throw = (i == n - 1 and n >= 2)
        is_hop_throw = (holding_start and i == 0)
        skills.append(Skill(kind=THROW, ball_id=ball_i, site=throw_sites[i],
                            t_abs_s=bt.t_r[i], window_s=window,
                            y_d=(np.array(ev.land_dy_m, dtype=float),
                                 float(ev.apex_m)),
                            target=catch_sites[i],
                            shadow_landing=is_stop_throw,
                            entry_hop=is_hop_throw))
        if i <= n - 2:
            if bt.window_legacy[i]:
                _check_window('CATCH %d' % i, bt.windows[i])
            # `site=target`, not the release site: the catch sits where the
            # ball actually LANDS (they differ for the Holding start's THROW 0).
            skills.append(Skill(kind=CATCH, ball_id=ball_i,
                                site=catch_sites[i], t_abs_s=bt.t_c[i],
                                window_s=bt.windows[i]))

    skills.sort(key=lambda s: s.t_abs_s)
    if dev is None:
        skills = _fold_catch_throw_pairs(
            skills, float(dwell_cmd) if timing.equal else dwell_of)
    else:
        skills = _fold_by_window(skills)

    catches = [s for s in skills if s.kind == CATCH]
    last_catch = max(catches, key=lambda s: s.t_abs_s)
    # The closing REST (pre-E1 form, restored): two `rest_tail_s` past the
    # last CATCH's own touch-down plus the fresh-origin margin, at that
    # catch's site — unchanged by the Stop, because nothing has to travel
    # there any more (the last throw is already aimed at it).
    rest_t = closing_rest_t_abs(float(last_catch.t_abs_s), rest_tail_s)
    _check_window('closing REST', rest_tail_s)
    skills.append(Skill(kind=REST, ball_id=last_catch.ball_id,
                        site=last_catch.site, t_abs_s=rest_t,
                        window_s=rest_tail_s))

    skills = _assign_leads(skills)

    # Dispatch monotonicity, on the DISPATCH instants themselves: the leads are
    # no longer one number (`_assign_leads`), so the base order is no longer the
    # dispatch order and checking it would be checking the wrong thing.
    disp = [s.dispatch_s() for s in skills]
    for k in range(1, len(disp)):
        if disp[k] < disp[k - 1] - 1e-9:
            raise ValueError(
                'skill %d (%s at %.4f s, window %.4f s, lead %.3f s) must '
                'install before skill %d (%s at %.4f s, window %.4f s, lead '
                '%.3f s) installs, but dispatches later (%.4f s vs %.4f s) — '
                'the two windows overlap'
                % (k - 1, skills[k - 1].kind, skills[k - 1].t_abs_s,
                   skills[k - 1].window_s, skills[k - 1].lead_s,
                   k, skills[k].kind, skills[k].t_abs_s, skills[k].window_s,
                   skills[k].lead_s, disp[k - 1], disp[k]))

    t0 = float(t0_abs_s)
    skills = [_shifted(s, t0) for s in skills]
    if label is not None and not timing.equal:
        raise ValueError('%s: a %r stream flies one Apex; the opening pair '
                         'differs' % (BEAT_STREAM_INVALID, label))
    if timing.equal:
        return Schedule(skills=tuple(skills), flight_s=t_f, beat_s=beta,
                        transit_s=tau, dwell_s=float(dwell_cmd),
                        t0_abs_s=t0,
                        pattern='columns' if label is None else label,
                        phantom_balls=phantom_balls, source=source)
    # High-low (JP-9): its own pattern label, so a plain Columns at one of these
    # Apexes can never be planned with the other ball's seed and timing
    # (until 2026-11-06: select a cell swept for them, `admissible.PATTERNS`);
    # per-ball timing rides on the Schedule.
    return Schedule(skills=tuple(skills), flight_s=t_f, beat_s=beta,
                    transit_s=tau, dwell_s=float(dwell_cmd),
                    t0_abs_s=t0, pattern=COLUMNS_HIGHLOW,
                    phantom_balls=phantom_balls,
                    dwell_by_ball=tuple(dwell_of),
                    flight_by_ball=tuple(timing.flights), source=source)


def columns_change(events, j: int, *, apex_m: Optional[float] = None,
                   apex_m_ball_b: Optional[float] = None,
                   dwell_s: Optional[float] = None) -> Tuple[BeatEvent, ...]:
    """A Columns stream with Throws ``j ..`` changed (D-P4-3); the input is
    not modified.

    Events ``0 .. j-1`` are returned untouched (the same objects).  Events
    ``j ..`` take the new Apexes and the Dwells :func:`columns_ball_timing`
    gives for them (the high ball keeps the commanded Dwell).  ``apex_m`` is
    ball A's (id 0) new Apex; ``apex_m_ball_b`` ball B's, ``None`` meaning
    "the same as ``apex_m``" when ``apex_m`` is given (:class:`Pattern`'s
    convention) and "unchanged" otherwise; ``dwell_s`` the new commanded
    Dwell (``None`` = unchanged).  Unchanged values are read off Throws
    ``j - 2`` and ``j - 1`` (one per ball).

    A changed flight or Dwell moves the Beat; left alone, the balls' phase
    would stay at the OLD Beat for ever.  So ONE transition event, ``j + 1``
    (ball ``b'``; Throw ``j`` is ball ``b``), carries the Dwell

        d'(b') + (beta' - beta_old) + [(f'(b') - f'(b)) - (f_old(b') - f_old(b))]

    which re-centres the rhythm: from Throw ``j + 1`` on every release is one
    new Beat after the last, so every transit from the one before Throw
    ``j + 1`` on is the new uniform one.  The bracket is zero whenever both
    balls' flights change together (equal Apexes, a Dwell-only change); it
    is the change in the flight difference between the balls, and without it
    a high-low change would not re-centre.

    Refused by name, the input standing: ``BEAT_CHANGE_RANGE`` for ``j < 2``
    (Throws 0 and 1 are the opening pair: changing them changes the Beat
    every earlier instant hangs on, ``t0`` included), for ``j > n - 1``
    (past the Stop), and when Throws ``j - 2`` and ``j - 1`` are not on one
    Beat (an earlier change is still re-centring: change at least four Throws
    after it); ``j = n - 1`` changes the Stop alone and is accepted.  Every
    Throw from the first changed one on must pass :func:`next_beat`
    (ValueError with its code and the numbers).

    ``compile_beats(columns_change(events, j, ...))`` keeps Skills ``0 ..
    j - 1`` of the unchanged compile field-identical: Skill ``j`` (the CATCH
    carrying Throw ``j``) is the first that can differ.
    """
    events = tuple(events)
    n = len(events)
    j = int(j)
    if not 2 <= j <= n - 1:
        raise ValueError(
            '%s: Throw %d cannot be changed in a %d-Throw stream (Throws 0 '
            'and 1 are the opening pair; the last Throw is %d)'
            % (BEAT_CHANGE_RANGE, j, n, n - 1))
    ea, eb = events[j - 2], events[j - 1]
    fa, fb = flight_s(ea.apex_m), flight_s(eb.apex_m)
    da, db = float(ea.dwell_s), float(eb.dwell_s)
    if abs((fa + da) - (fb + db)) > 1e-9:
        raise ValueError(
            '%s: Throws %d and %d are not on one Beat (flight + dwell %.9f vs '
            '%.9f s): an earlier change is still re-centring'
            % (BEAT_CHANGE_RANGE, j - 2, j - 1, fa + da, fb + db))
    beta_old = (fa + da) / 2.0
    cur_apex = {int(ea.ball_id): float(ea.apex_m),
                int(eb.ball_id): float(eb.apex_m)}
    cur_flight = {int(ea.ball_id): fa, int(eb.ball_id): fb}
    d_cmd_old = da if fa >= fb else db
    a0 = float(apex_m) if apex_m is not None else cur_apex[0]
    if apex_m_ball_b is not None:
        a1 = float(apex_m_ball_b)
    elif apex_m is not None:
        a1 = float(apex_m)
    else:
        a1 = cur_apex[1]
    d_new = float(dwell_s) if dwell_s is not None else d_cmd_old
    timing = columns_ball_timing(a0, a1, d_new)
    beta_new = timing.beat
    b = int(events[j].ball_id)
    out = list(events[:j])
    for k in range(j, n):
        ev = events[k]
        bk = int(ev.ball_id)
        dk = timing.dwells[bk]
        if k == j + 1:
            dk = (dk + (beta_new - beta_old)
                  + ((timing.flights[bk] - timing.flights[b])
                     - (cur_flight[bk] - cur_flight[b])))
        out.append(dataclasses.replace(ev, apex_m=(a0, a1)[bk], dwell_s=dk))
    out = tuple(out)
    # The next-beat rule on every changed Throw (the opening is untouched).
    pre, timing0, dwell_cmd0 = _opening(out, None)
    bt = _beat_times(out, pre, timing0, dwell_cmd0)
    if bt.first_deviation is not None:
        for i in range(max(1, bt.first_deviation), n):
            _check_next_beat(out, bt, i)
    return out


#: Duration (s) of the OPENING REST that lifts the hand from the ACTIVATE park
#: (cup 679.6 mm, 10 mm under the 689.6 mm planner floor — a THROW from there
#: refuses ``HAND_STROKE``, R3 probe 2026-09-13) to the site's floor, so THROW 0
#: below is a fresh origin from an actual rest rather than from the park.
#:
#: THE ONE DEFINITION (like :data:`~jugglebot.motion.skills.sites.
#: RELEASE_CUP_Z_MM`): restated from the FSM's ``_UNIFIED_FLOOR_LIFT_S``
#: (``reload_coordinator_node.py:777``, MEASURED offline, probe 2026-09-07 —
#: a 1.0 s SETTLE from -0.1087 rev lands exactly on the floor rev with a peak
#: hand rate of 0.654 rev/s and 2.55 rev/s² of acceleration, three orders below
#: the 3500 cap the un-lifted launch broke) rather than imported from it,
#: because ``motion/`` may not import a ROS node. Columns' opening REST is
#: carried to R4 rather than given this treatment here (R3 build note).
#:
#: **Widened 1.0 -> 1.5 s (R3-h1, 2026-09-13).** The FSM's 1.0 s measurement
#: above was against the FSM's own (looser) jerk ceiling; through this
#: schedule's real ACTIVATE-park -> P1 (-50, 0) mm move at the R3 session
#: limit (150 000 mm/s³) it refuses ``LIMIT_JERK`` at 177 241 mm/s³ (205 051
#: at 1.2 s, a non-monotonic solver artifact) -- CLEAN at 1.5 s and above
#: (``tests/hardware/skills_plan_bench.py --rehearse --pattern self-toss``,
#: 2026-09-13).
#: **It is now the FLOOR of a SIZED period, not the period (2026-09-18).**
#: :func:`floor_lift_s` grows it when the hand starts away from
#: :data:`~jugglebot.motion.skills.sites.REST_HAND_REV`, so this is exactly
#: what a schedule whose hand is already home gets — the common case, since
#: that is where the previous schedule's own REST left it.
FLOOR_LIFT_S = 1.5

#: Peak hand VELOCITY (rev/s) the opening REST's return of the Hand to rest is
#: sized to.  An ORDINARY smooth move, not a park: 15 rev/s is ~490 mm/s of
#: carriage (``hand_mm_per_rev`` 32.567), a sixth of a Throw stroke's ~90
#: rev/s and 1/13 of the streamed lane's ceiling (``JB_TRAJ_HAND_VEL_LIMIT_
#: RPS``, 200 rev/s), so the velocity-compensated deviation guard
#: (``MAX_DEVIATION_HAND_REV`` 2.5 rev) and the lead clamp (2.0 rev) never see
#: it.  It does not bind today — :data:`REST_RETURN_HAND_ACC_LIMIT_RPS2` holds
#: a full-stroke return under 6 rev/s — it caps a future raise of that bound.
#: Until 2026-10-31 this was the firmware's 2.5 rev/s gentle park rate
#: (``JB_OP_GENTLE_MOVE_VEL_LIMIT_RPS``), a "never faster than the park"
#: convention with no failure mode behind it, which made an 8.3 rev return a
#: 6.23 s REST and, through the solve cost of that window, the 2026-10-31
#: ``SPLICE_TOO_LATE`` end (goal 13).
REST_RETURN_HAND_VEL_LIMIT_RPS = 15.0

#: Peak hand ACCELERATION (rev/s²) the same move is sized to.  This is the one
#: bound with a firmware failure mode behind it, and the bridge firmware still
#: has that failure mode at FW 34 (checked 2026-10-31: the BUG-20 arm-edge
#: grace and post-arm output hold act only on an output-enable / arm edge,
#: where the hand group is CLEARED and no continuity test runs at all; the
#: opening REST of an attempt that follows an END on a still-armed wire meets
#: the hand group in ``SCHED_HOLD`` instead).
#:
#: THE RESUME RULE (``leg_interp.cpp`` ``sched_apply``): out of STOP/HOLD with
#: the output enabled, the first promoted hand frame must match the held state
#: at the handover instant within ``SCHED_RESUME_TOL_POS_HAND_REV`` = 0.05
#: rev (and 8 rev/s, 1000 rev/s²), else the group LATCHES the hold and the
#: deviation guard measures the refused command against the encoder until
#: MAX_DEVIATION E-STOPS the machine (2026-09-18 latch 1, INVARIANTS
#: C-HAND-4).  The handover instant is up to :data:`REST_RETURN_ONSET_S`
#: after the plan's origin, and the plan's displacement there is bounded by
#: the measured onset factor: ``p(δ) <= _ONSET_KP·a_peak·δ²``.  So
#: ``5.0 rev/s²`` gives ``0.45·5·0.1² = 0.0225 rev`` — inside
#: :data:`REST_RETURN_ONSET_BUDGET_REV` (half the firmware's 0.05 rev; the
#: other half is the seed-versus-held offset, 0.013 rev measured on
#: 2026-10-31).  The QP's acceleration reaches its plateau within ~50 ms of
#: the origin (probe 2026-10-31), so a whole-window acceleration bound IS
#: the onset bound: the period sizing has no way to make only the first
#: 100 ms gentle.  Pinned by ``tests/motion/test_skills_segments.py::
#: test_the_opening_rest_returns_the_hand_inside_the_firmware_resume_envelope``
#: (samples the planned lane and asserts the displacement at the onset
#: instant directly).  Do NOT raise it while ``REST_RETURN_ONSET_S`` is 0.1 s.
REST_RETURN_HAND_ACC_LIMIT_RPS2 = 5.0

#: Worst-case delay (s) from the opening REST's origin to the firmware's
#: handover instant.  A fresh REST's origin is its dispatch instant (it is
#: REBASED to ``t_inst + WIRE_READ_KNOTS·dt`` only when the solve outran
#: :data:`FRESH_REST_REBASE_S`), so its first sampled knot is at most
#: ``FRESH_REST_REBASE_S + (EMIT_LEAD_KNOTS + 1)*dt`` after the origin: <= 0.1 s
#: at every emit lead.  THIS is the physical budget; the threshold derives from
#: it, never the other way round.
REST_RETURN_ONSET_S = 0.100

#: The fresh-REST REBASE threshold: a solve longer than this slides a fresh
#: REST's origin to ``t_inst + WIRE_READ_KNOTS*dt``.  Derived from
#: :data:`REST_RETURN_ONSET_S`, NOT from :data:`WIRE_READ_KNOTS` (75 ms at emit
#: lead 0, 50 ms at lead 1): the worst gap from the origin to the first
#: sampled knot is ``threshold + (EMIT_LEAD_KNOTS + 1)*dt``.
FRESH_REST_REBASE_S = REST_RETURN_ONSET_S - (EMIT_LEAD_KNOTS + 1) * float(hw.JB_TRAJ_KNOT_DT_S)

#: The node's fresh-REST stall fence (``trajectory_node._reply_outran_wire``).
#: A rebased origin's headroom over the first sampled frame is
#: ``(WIRE_READ_KNOTS - EMIT_LEAD_KNOTS - 1)*dt = 2*dt`` at every lead, so the
#: fence is 37.5 ms at both leads (NOT ``0.5*WIRE_READ_KNOTS*dt``).
#: It does NOT follow ``committed_knots`` either (the 3 is FW 53's wire read,
#: spelled as a literal on purpose): a deeper C grows the headroom to
#: ``(C-1)*dt`` but the fence is the stall a reply may have suffered after the
#: worker's clock read, and every knot of stall past the install flight lets a
#: rebased REST's origin fall inside a frame the wire published meanwhile
#: (I-WIRE-8).  Keeping it at 37.5 ms never widens that window.
FRESH_REST_STALL_FENCE_S = 0.5 * 3 * float(hw.JB_TRAJ_KNOT_DT_S)

#: The plan-displacement budget (rev) at :data:`REST_RETURN_ONSET_S`: half of
#: ``SCHED_RESUME_TOL_POS_HAND_REV`` (0.05 rev, ``canbridge_config.h``,
#: restated, not imported, because ``motion/`` cannot read firmware headers).
REST_RETURN_ONSET_BUDGET_REV = 0.025

#: Hand displacement (rev) inside which the return is no move at all:
#: :func:`floor_lift_s` already collapses to :data:`FLOOR_LIFT_S` well
#: outside it, so this constant exists for the ONE caller that has no opening
#: REST to grow (``compile_columns``, R4) and must refuse instead.  0.10 rev is
#: the bridge's own already-parked no-op band (``teensy_bridge_node.
#: _HAND_PARK_BAND_REV``) — 3.3 mm of carriage at ``hand_mm_per_rev`` 32.567.
REST_BAND_REV = 0.10

#: The SETTLE window's hand-lane SHAPE factors: peak |v| ≈ ``_SHAPE_KV·Δ/T``
#: and peak |a| ≈ ``_SHAPE_KA·Δ/T²`` for a rest-to-rest move of Δ rev over T s.
#:
#: MEASURED off the real QP, not assumed (probe 2026-09-18, venv interpreter,
#: ``plan_segment(REST, ...)`` at the R3 sitting limits 300/5000/150000 mm +
#: hand 3500 rev/s², hand seeds 0.0 / 0.56 / 2.0 / 5.0 / 9.62 / 9.9 rev
#: returning to ``sites.REST_HAND_REV``): the realised factors are k_v =
#: 1.50-1.53 and k_a = 5.68-5.95, flat across Δ and T (re-measured 2026-10-31,
#: Δ 2-10 rev, T 0.8-6.5 s: k_v 1.52-1.55, k_a 5.50-5.76).  ``_SHAPE_KV`` =
#: 15/8 = 1.875 is the quintic rest-to-rest bound and so sizes CONSERVATIVELY
#: (23 % slower than the QP needs); ``_SHAPE_KA`` = 6.0 is the measured maximum
#: rounded up, because the quintic 10/√3 = 5.774 sits BELOW what the QP
#: actually produces and would have sized the acceleration-bound branch 3 % hot.
#:
#: Pinned by ``tests/motion/test_skills_segments.py::
#: test_the_opening_rest_returns_the_hand_inside_the_firmware_resume_envelope``,
#: which samples the planned hand lane and asserts the peaks against the two
#: limits above — so a solver change that made the shape sharper fails a test
#: rather than an E-STOP.
_SHAPE_KV = 15.0 / 8.0
_SHAPE_KA = 6.0

#: The ONSET factor: the planned hand lane's displacement ``δ`` s after the
#: origin is at most ``_ONSET_KP·a_peak·δ²``.  Measured 2026-10-31 (probe
#: ``plan_segment(REST, ...)``, Δ 2-10 rev, T 0.8-6.5 s, δ = 0.1 s): 0.40-0.41
#: — the QP's acceleration ramps to its plateau within ~2 knots, so the onset
#: is a little under the constant-acceleration ½.  0.45 is the measured
#: maximum rounded up, used only by :func:`rest_return_onset_rev`.
_ONSET_KP = 0.45


def fresh_rest_rewrite_bound_rev(committed_knots: int = None) -> float:
    """Hand bound (rev) on how far an UN-rebased fresh REST (I-WIRE-8's one bounded exception,
    ``executor.install_segment`` with the solve inside :data:`FRESH_REST_REBASE_S`) rewrites held
    rest Knots a published frame already carries: ``_ONSET_KP * a * delta**2`` with
    ``delta = FRESH_REST_REBASE_S + (EMIT_LEAD_KNOTS + C)*dt``.  0.0506 rev at C=3, 0.0689 rev at C=4,
    0.141 rev at C=7.  The envelope is OVER the firmware's Hand RESUME position tolerance
    (``teensy_link.stop_curve.SCHED_RESUME_TOL_HAND[0]``, 0.05 rev) at both accepted depths; the
    measured rewrite (0.035 / 0.046 rev) is under it.  Accepted as a residual by the owner
    2026-11-29 (I-WIRE-8): the worst case is a stop of a Hand at rest plus the forwarder hold, no
    Guard latch.  The comparison is pinned in ``tests/motion/test_committed_knots_contract.py``,
    not here, because ``motion/`` never imports ``teensy_link`` (the repo-root package the ROS
    package does not install)."""
    c = COMMITTED_KNOTS if committed_knots is None else int(committed_knots)
    delta = FRESH_REST_REBASE_S + (EMIT_LEAD_KNOTS + c) * float(hw.JB_TRAJ_KNOT_DT_S)
    return _ONSET_KP * REST_RETURN_HAND_ACC_LIMIT_RPS2 * delta ** 2


def floor_lift_s(hand_rev_now: float,
                 default_s: float = FLOOR_LIFT_S) -> float:
    """The opening REST's period (s) that returns the Hand from
    ``hand_rev_now`` to :data:`~jugglebot.motion.skills.sites.REST_HAND_REV`
    inside the firmware's resume envelope.

    ``max`` of three floors: the default lift (:data:`FLOOR_LIFT_S`,
    which is what a hand already at rest gets), the velocity bound
    (:data:`REST_RETURN_HAND_VEL_LIMIT_RPS`) and the acceleration bound
    (:data:`REST_RETURN_HAND_ACC_LIMIT_RPS2`), through the measured shape
    factors above.  Worked example, the 2026-10-31 goal 13 hand (left at
    +8.6174 rev by a ``LANE_REFUSED`` end): Δ = 8.5560 rev from a 0.0614 rev
    rest ⇒ the acceleration branch, √(6·8.5560/5) = 3.20 s (the velocity
    branch asks 1.04 s); the pre-2026-10-31 2.5 rev/s velocity branch asked
    6.23 s for the same hand.

    PURE: no clock, no ROS, no state — the node passes the measured hand
    position in and gets the period out (``OneBallPattern.floor_lift_s``).
    """
    delta = abs(float(hand_rev_now) - float(REST_HAND_REV))
    return max(float(default_s),
               _SHAPE_KV * delta / REST_RETURN_HAND_VEL_LIMIT_RPS,
               math.sqrt(_SHAPE_KA * delta / REST_RETURN_HAND_ACC_LIMIT_RPS2))


def rest_return_bounds(hand_rev_now: float, t_rest_s: float):
    """``(peak |v| rev/s, peak |a| rev/s²)`` the return of the Hand to rest
    sized by :func:`floor_lift_s` is BOUNDED by over ``t_rest_s`` — the shape
    factors read forwards, for the node's one log line.  Bounds, not
    predictions: the QP's realised peaks come in ~20 % under the velocity one
    (see :data:`_SHAPE_KV`)."""
    delta = abs(float(hand_rev_now) - float(REST_HAND_REV))
    t = float(t_rest_s)
    if not t > 0.0:
        raise ValueError('t_rest_s must be > 0, got %r' % (t_rest_s,))
    return (_SHAPE_KV * delta / t, _SHAPE_KA * delta / (t * t))


def rest_return_onset_rev(hand_rev_now: float, t_rest_s: float) -> float:
    """Upper bound (rev) on the planned hand displacement at the firmware's
    worst-case handover instant (:data:`REST_RETURN_ONSET_S` after the
    origin) — what ``sched_apply``'s resume test compares, less the
    seed-versus-held offset.  ``<= REST_RETURN_ONSET_BUDGET_REV`` for every
    period :func:`floor_lift_s` returns."""
    _, peak_a = rest_return_bounds(hand_rev_now, t_rest_s)
    return _ONSET_KP * peak_a * REST_RETURN_ONSET_S ** 2


@dataclasses.dataclass(frozen=True)
class OneBallPattern:
    """One-ball pattern parameters (R4 — plan § 0, owner decision D1
    2026-09-23): ``sites`` ONE long is R3's self-toss exactly (bit-identical
    schedule — see :func:`compile_one_ball`); ``sites`` TWO long is R4's
    alternating hop, one ball crossing the two sites (a THROW released at
    ``sites[i % 2]`` lands at ``sites[(i + 1) % 2]``).  Replaces
    ``SelfTossPattern`` (R3) — no second name for the same compiler input;
    every live caller now builds a 1-tuple where it used to build a bare
    ``site`` (grep swept to zero, R4 U1).

    One ball, ``len(sites)`` sites: THROW from rest, then
    CATCH-with-``then_throw`` chained ``n_throws - 1`` times, then a
    standalone CATCH, then REST. Mirrors :class:`Pattern`'s fields exactly
    (``sites`` here is 1 or 2 long rather than exactly 2).
    """

    sites: Tuple[Site, ...]
    apex_m: float
    dwell_s: float
    n_throws: int
    #: THROW 0's window, from rest — see :class:`Pattern`.
    launch_s: float = 0.4
    #: The SETTLE tail every THROW/CATCH segment carries.
    rest_tail_s: float = sg.REST_TAIL_S
    #: The OPENING REST's period (s) — the window that returns the hand to
    #: rest from wherever it actually is to :data:`~jugglebot.motion.skills.
    #: sites.REST_HAND_REV`.  The node sizes it from the measured hand through
    #: :func:`floor_lift_s`; the default is the already-at-rest case
    #: (:data:`FLOOR_LIFT_S`), which is also what every offline test and the
    #: sim gate get.
    floor_lift_s: float = FLOOR_LIFT_S
    #: ``'polygon'`` (JP-5, IDEA-9) = the polygon walk: ``sites`` is N >= 3
    #: long and throw ``i`` leaves ``sites[i % N]`` for ``sites[(i+1) % N]``,
    #: the ``'alternate'`` arithmetic unchanged (``_append_one_ball_pattern``);
    #: only the label (``POLYGON_WALK``) and the site-count check differ.
    #: ``'alternate'`` = today's hop/self_toss (throw ``i`` from
    #: ``sites[i % n]`` to ``sites[(i+1) % n]``).  ``'fixed'`` = the one-ball
    #: oval (plan two-ball-oval § 2.1): EVERY throw from ``sites[0]`` (T) to
    #: ``sites[1]`` (C), the loaded cup carried C -> T; needs exactly 2 sites.
    roles: str = 'alternate'
    #: BUG-80: a commanded landing offset (x, y) in METRES, Robot frame, added
    #: to EVERY Throw's ``y_d`` (:func:`_append_one_ball_pattern`, so the
    #: reload's tail carries it too). Default zero = today's schedule, bit for
    #: bit. One Site only (``self_toss``): a hop or oval Throw is cross-Site
    #: and refuses a non-zero offset here. The range check against the Site's
    #: aim authority is the node's (``nominate.landing_offset_refusal``).
    landing_offset_m: Tuple[float, float] = (0.0, 0.0)

    def __post_init__(self):
        off = tuple(float(v) + 0.0 for v in self.landing_offset_m)   # -0.0 -> 0.0
        if len(off) != 2 or not all(math.isfinite(v) for v in off):
            raise ValueError('landing_offset_m must be two finite metres, got '
                             '%r' % (self.landing_offset_m,))
        object.__setattr__(self, 'landing_offset_m', off)
        if any(off) and (self.roles != 'alternate' or len(self.sites) != 1):
            raise ValueError(
                'a landing offset is for a one-Site self-toss only, got %d '
                'sites and roles %r' % (len(self.sites), self.roles))
        if self.roles not in ('alternate', 'fixed', 'polygon'):
            raise ValueError(
                "roles must be 'alternate', 'fixed' or 'polygon', got %r"
                % (self.roles,))
        if self.roles == 'polygon' and len(self.sites) < 3:
            raise ValueError(
                "roles='polygon' needs at least 3 sites, got %d"
                % (len(self.sites),))
        if self.roles == 'fixed' and len(self.sites) != 2:
            raise ValueError(
                "roles='fixed' needs exactly 2 sites (T, C), got %d"
                % (len(self.sites),))
        if self.roles != 'polygon' and len(self.sites) not in (1, 2):
            raise ValueError(
                'OneBallPattern takes 1 or 2 sites, got %d — no third site '
                'exists in this plan (R4, owner decision D1 2026-09-23)'
                % (len(self.sites),))
        if not float(self.floor_lift_s) >= FLOOR_LIFT_S:
            raise ValueError(
                'floor_lift_s %r is below the %.3f s floor — the opening REST '
                'both lifts the cup onto the site and returns the hand to rest, and '
                'FLOOR_LIFT_S is the measured minimum for the lift alone'
                % (self.floor_lift_s, FLOOR_LIFT_S))


#: ``Schedule.pattern`` of a ``roles='polygon'`` one-ball schedule (JP-5; the
#: label is provisional until the owner confirms it).
POLYGON_WALK = 'polygon_walk'


def _one_ball_label(pattern: OneBallPattern) -> str:
    """The ONE place a one-ball pattern's :attr:`Schedule.pattern` is named
    (``compile_one_ball`` and ``compile_reload`` both)."""
    if pattern.roles == 'fixed':
        return 'oval_1ball'
    if pattern.roles == 'polygon':
        return POLYGON_WALK
    return 'self_toss' if len(pattern.sites) == 1 else 'hop'


def compile_one_ball(pattern: OneBallPattern, t0_abs_s: float) -> Schedule:
    """The R4 one-ball schedule: self-toss (one site) or the alternating hop
    (two — plan § 0, owner decision D1 2026-09-23). Replaces
    ``compile_self_toss`` (R3) — one compiler, not two, for what is one
    family of schedules (site-cycling with the count of sites as the only
    difference).

    One ball, ``pattern.sites`` cycled: an OPENING REST
    (``pattern.floor_lift_s``) lifts the cup onto ``sites[0]`` AND RETURNS
    THE HAND TO REST from wherever it actually is to
    :data:`~jugglebot.motion.skills.sites.REST_HAND_REV` — one window, one
    rest position, sized by :func:`floor_lift_s` so the hand lane stays
    inside the firmware's resume envelope
    (:data:`REST_RETURN_HAND_VEL_LIMIT_RPS` /
    :data:`REST_RETURN_HAND_ACC_LIMIT_RPS2`).  Then THROW 0 is a fresh origin from
    that rest (``launch_s`` window), then every later throw is CARRIED by the
    catch one dwell before it (:func:`_fold_catch_throw_pairs` — the same
    measured reason :class:`ThenThrow` gives for columns: solved apart, the
    catch's runway decelerates the hand toward rest and the throw has to undo
    that with ``dwell - lead`` left). The last throw's catch is standalone
    (nothing scheduled after it at this rung), and the schedule ends with a
    REST at the site of that last catch, two ``rest_tail_s`` after it — the
    same reason :func:`compile_columns` gives: one tail would dispatch the
    REST before the touch-down and splice the catch away.

    **Throw ``i`` releases at** ``sites[i % len(sites)]`` **and targets**
    ``sites[(i + 1) % len(sites)]``.  With one site ``(i + 1) % 1 == 0``
    always, so the target is always the same site THROW 0 releases from —
    R3's self-toss, and every number below (the fold, the lead assignment,
    the dispatch-monotonicity check) runs the identical arithmetic it always
    did, so a one-site schedule is BIT-IDENTICAL to the pre-R4
    ``compile_self_toss`` (pinned,
    ``tests/motion/test_skills_schedule.py::
    test_one_site_one_ball_schedule_matches_the_pre_r4_compile_self_toss``).
    With two sites this is the HOP (plan owner decision D1, 2026-09-23): the
    cup coasts under the ball at the ball's lateral speed (117 mm/s at
    100 mm separation / 292 mm/s at 250 mm, both apex 0.9 m) rather than the
    platform chasing it, because the QP's release equality already pins the
    cup velocity to the ballistic launch velocity (probed 2026-09-23: release
    cup velocity (117, 0, 4201) mm/s == the ballistic launch for the 100 mm
    hop) — no separate aim compensation exists or is needed. The fold
    (:func:`_fold_catch_throw_pairs`) still pairs CATCH ``i`` with THROW
    ``i + 1`` at the SAME site (the throw out of ``sites[1]`` IS at
    ``sites[1]``, since target ``i`` == release site ``i + 1`` by
    construction): CATCH ``i``'s site is ``sites[(i + 1) % 2]`` and THROW
    ``i + 1``'s site is ``sites[(i + 1) % 2]`` too, and CATCH ``i``'s
    ``t_abs_s + dwell_s`` equals THROW ``i + 1``'s ``t_abs_s`` exactly (both
    derived from the same ``period``) — so the existing predicate (same
    ``ball_id``, same ``site``, release ``dwell_s`` after touch-down) folds a
    two-site schedule with no change.

    Throw ``i`` releases at ``floor_lift_s + i * (t_f + dwell_s)`` — ONE
    ball, so the throw-to-throw period is the WHOLE cycle (``t_f +
    dwell_s``), not ``beat_s``'s half-cycle (that halving is a property of
    two BALLS alternating out of phase, plan § 2.4's columns, and does not
    apply to a single ball crossing sites). Every CATCH's window is the full
    flight ``t_f`` (its splice base is its own previous release, exactly as
    ``tau`` is for columns, so it gets :data:`HANDOFF_LEAD_S` via
    :func:`_assign_leads` the same way). ``Schedule.beat_s`` is filled with
    this period (matching
    ``toss_session.TossSessionSequencer.beat_s = flight_time_s + dwell_time_s``,
    the FSM's own name for a single ball's throw-to-throw period) and
    ``Schedule.transit_s`` with ``t_f`` (the CATCH window, honestly — there is
    no "other hand" here for ``transit_s``'s columns meaning to describe).

    **Why THROW 0 lands at ``floor_lift_s + launch_s``, not ``floor_lift_s``.**
    The opening REST is a fresh install (no record yet) that plans a SETTLE
    ending EXACTLY at its own event instant (``floor_lift_s`` — a REST segment
    carries no extra tail, so ``record.end_s`` is exactly the terminal's event
    time regardless of dispatch jitter). THROW 0 must dispatch no earlier than
    that: with ``t_abs_s = floor_lift_s + launch_s``, ``window_s = launch_s``
    and the THROW lead :data:`FRESH_THROW_LEAD_S` (``L`` below; the general
    :data:`LEAD_S` until 2026-10-16), ``THROW 0.dispatch_s() = floor_lift_s -
    L``, so ``install_is_fresh``'s test (``t_now + splice_lead_s >=
    record.end_s``, with the SAME ``L`` — :func:`install_lead_s`) reads
    ``(floor_lift_s - L) + L >= floor_lift_s`` — true by construction, not by
    margin, whatever ``L`` is, as long as the two agree. Putting THROW 0 at ``floor_lift_s``
    itself would dispatch it while the lift is still mid-settle and force a
    SPLICE onto a plan that has not reached the floor yet.
    """
    n = int(pattern.n_throws)
    if n < 1:
        raise ValueError('n_throws must be >= 1, got %r' % (pattern.n_throws,))

    # THE SCHEDULE IS BUILT ON ITS OWN CLOCK AND SHIFTED TO t0_abs_s ONCE, AT
    # THE END — see the identical note in compile_columns for why (ROS-epoch
    # doubles only resolve ~2.4e-7 s, and every fold/lead/monotonicity check
    # below compares instants to 1e-9 s).
    t0_rel = 0.0

    lift_s = float(pattern.floor_lift_s)
    _check_window('the opening REST (the floor lift + the hand return to rest)',
                  lift_s)
    skills = [Skill(kind=REST, ball_id=0, site=pattern.sites[0],
                    t_abs_s=t0_rel + lift_s, window_s=lift_s)]

    # + launch_s: THROW 0's release cannot land AT the floor instant itself
    # (the opening REST's plan is still mid-settle there) — see the
    # docstring's "Why THROW 0 lands at floor_lift_s + launch_s". The shared
    # tail (:func:`_append_one_ball_pattern`) takes the REST's own end
    # instant and adds this same offset for ANY caller, reload's DECAY REST
    # included.
    skills, t_f, period = _append_one_ball_pattern(
        skills, t0_rel + lift_s, pattern.sites, pattern.apex_m,
        pattern.dwell_s, n, pattern.launch_s, pattern.rest_tail_s,
        pattern.roles, landing_offset_m=pattern.landing_offset_m)

    skills = _assign_leads(skills)
    _check_dispatch_monotone(skills)

    t0 = float(t0_abs_s)
    skills = [_shifted(s, t0) for s in skills]
    return Schedule(skills=tuple(skills), flight_s=t_f, beat_s=period,
                    transit_s=t_f, dwell_s=float(pattern.dwell_s), t0_abs_s=t0,
                    pattern=_one_ball_label(pattern))


def _append_one_ball_pattern(skills, rest_end_t_rel: float, sites, apex_m: float,
                             dwell_s: float, n_throws: int, launch_s: float,
                             rest_tail_s: float, roles: str = 'alternate',
                             landing_offset_m: Tuple[float, float] = (0.0, 0.0)):
    """Append the one-ball pattern's THROW/CATCH events to ``skills`` (already
    ending in a REST at ``rest_end_t_rel``, on the SAME relative clock),
    fold same-site (CATCH, THROW) pairs, and append the closing REST.

    THE SHARED TAIL of :func:`compile_one_ball` (plain self-toss/hop, whose
    ``skills`` prefix is just the opening REST) and :func:`compile_reload`
    (R4: whose prefix is PRE-TILT REST -> held CATCH -> DECAY REST — see that
    function).  Lifted out unchanged from :func:`compile_one_ball` (R3/R4
    build note) rather than duplicated (plan § 0): same arithmetic, same
    fold, same lead assignment either way, because past the last REST that
    precedes it, a one-ball pattern does not know or care how its own ball
    got into the cup.

    Returns ``(skills, t_f, period)`` — ``skills`` is still on the t0_rel=0
    clock, not yet lead-assigned, monotonicity-checked or shifted (the
    caller's job, since :func:`_assign_leads` and the dispatch check must run
    over the WHOLE schedule, prefix included).
    """
    t_f = flight_s(apex_m)
    n = int(n_throws)
    period = t_f + float(dwell_s)
    n_sites = len(sites)

    _check_window('THROW 0 (the launch from rest)', launch_s)
    if n >= 2:
        _check_window('dwell (touch-down to the throw the catch carries)',
                      dwell_s)
    _check_window('CATCH (the full flight to the target site)', t_f)

    for i in range(n):
        if roles == 'fixed':
            site_i, target_i = sites[0], sites[1]
        else:
            site_i = sites[i % n_sites]
            target_i = sites[(i + 1) % n_sites]
        t_throw = float(rest_end_t_rel) + float(launch_s) + float(i) * period
        window = launch_s if i == 0 else dwell_s
        skills.append(Skill(kind=THROW, ball_id=0, site=site_i,
                            t_abs_s=t_throw, window_s=window,
                            y_d=(np.array(landing_offset_m, dtype=float),
                                 apex_m),
                            target=target_i))
        # Unlike columns (whose LAST throw's landing is deliberately left
        # unscheduled for R5's cone delivery), a one-ball schedule has
        # nowhere else for the ball to go: EVERY throw gets a catch, and the
        # fold below turns all but the very last one into a carried
        # then_throw.
        skills.append(Skill(kind=CATCH, ball_id=0, site=target_i,
                            t_abs_s=t_throw + t_f, window_s=t_f))

    skills.sort(key=lambda s: s.t_abs_s)
    skills = _fold_catch_throw_pairs(skills, float(dwell_s),
                                     fixed_roles=(roles == 'fixed'))

    catches = [s for s in skills if s.kind == CATCH]
    last_catch = max(catches, key=lambda s: s.t_abs_s)
    # TWO tails — same reason as compile_columns: one would dispatch the REST
    # before the touch-down and splice the still-in-flight catch away.
    rest_t = closing_rest_t_abs(last_catch.t_abs_s, rest_tail_s)
    skills.append(Skill(kind=REST, ball_id=last_catch.ball_id,
                        site=last_catch.site, t_abs_s=rest_t,
                        window_s=rest_tail_s))
    return skills, t_f, period


def _check_dispatch_monotone(skills) -> None:
    """Dispatch instants must be non-decreasing across ``skills`` — shared by
    every compiler (:func:`compile_columns`, :func:`compile_one_ball`,
    :func:`compile_reload`) rather than three copies of the same loop."""
    disp = [s.dispatch_s() for s in skills]
    for k in range(1, len(disp)):
        if disp[k] < disp[k - 1] - 1e-9:
            raise ValueError(
                'skill %d (%s at %.4f s, window %.4f s, lead %.3f s) must '
                'install before skill %d (%s at %.4f s, window %.4f s, lead '
                '%.3f s) installs, but dispatches later (%.4f s vs %.4f s) — '
                'the two windows overlap'
                % (k - 1, skills[k - 1].kind, skills[k - 1].t_abs_s,
                   skills[k - 1].window_s, skills[k - 1].lead_s,
                   k, skills[k].kind, skills[k].t_abs_s, skills[k].window_s,
                   skills[k].lead_s, disp[k - 1], disp[k]))


#: Seconds the PRE-TILT REST's own transition takes (level -> the receive
#: attitude) and the DECAY REST's takes (the receive attitude -> level) — the
#: FSM's proven choreography (plan owner decision D4, 2026-09-23), restated
#: as ONE constant each because both are a PHYSICAL fact about the
#: platform's own tilt-rate limit, not a schedule choice.
#:
#: PROBED (U2, ``scratchpad/probe_r4_bb_catch4.py``, 2026-09-23, venv, R4
#: operating point: leg 300/5000/150000 mm, hand acc 3500 rev/s²): the
#: shortest of {1.0, 1.5, 2.0} s that passes ``validate_cycle`` for a
#: level -> 12° (the receive-tilt ceiling) transition is **1.0 s** — U2's
#: handoff has the full three-period sweep (peak tilt accel 1.21 rad/s² at
#: 1.0 s).
PRETILT_S = 1.0
DECAY_S = 1.0

#: Seconds the reload CATCH's own window (its splice base — the pre-tilt
#: REST's end — to the announced touch-down) must be at least.
#:
#: This is OPERATING MARGIN for the heavier held-axis solve, not what makes
#: the catch a fresh origin (any window does that, by construction — see
#: :func:`compile_reload`'s docstring).  U2 measured the held-axis LANDING at
#: ~5x a level LANDING's per-iteration solve cost under load (108 equality
#: rows vs 12), ~0.09 s unloaded either way (handoff_U2.md, "held-axis QP
#: cost").  Sized like :class:`OneBallPattern`'s ``launch_s`` (0.4 s, THROW
#: 0's own fresh-origin window) with headroom for that factor.
RELOAD_CATCH_WINDOW_S = 0.5


def compile_reload_wait(site: Site, floor_lift_s: float,
                        t0_abs_s: float, holds_ball: bool = False,
                        rest_tilt=None, level_target: bool = False,
                        frame_at_site: bool = False
                        ) -> Schedule:
    """The R4 reload's OPENING REST bridge (owner decision D4, brief step
    1a) — installed BEFORE Ball Butler is even asked to reload, because the
    receive tilt :func:`compile_reload` needs is not known until BB's
    ``ThrowAnnouncement`` supplies the arrival velocity. ONE REST: bit-
    identical Skill construction to :func:`compile_one_ball`'s own opening
    REST (returns the hand to rest from wherever it is to
    :data:`~jugglebot.motion.skills.sites.REST_HAND_REV`, lifts the cup onto
    ``site``), except ``holds_ball`` defaults ``False`` — unlike the
    self-toss opening REST (which assumes an operator has already placed a
    ball), nothing is in the cup while BB's throw is still pending.

    ``SkillNode._run_one_ball`` (a Juggle goal whose cup is EMPTY) installs this
    schedule, then calls ``bb/reload`` + ``bb/throw_at_target``; the hand
    is already returning to rest while that round trip is in flight. On the
    announcement, ``SkillNode._on_announcement`` compiles the real
    :func:`compile_reload` schedule and SWAPS the executor — by which point
    the hand is already at rest, so that schedule's own combined home+tilt
    REST (U2's SIMPLICITY contract) has nothing left to home and only
    reaches the tilt. This schedule's only job is to get there and hold.

    ``holds_ball=True`` (R5, owner decision D1, 2026-09-30): the SAME bridge
    shape reused as ``SkillNode._run_columns``'s opening REST — columns'
    ball A is already seated in the cup (an operator placed it, exactly
    like self-toss's opening REST) while ball B's feed is still awaited, so
    the bridge must say so, or the executor's own "what does this REST
    carry" bookkeeping would read the cup as empty while a ball sits in it.

    ``rest_tilt`` (FEAT-74 P3, ``human_catch``'s held Tilt): a non-level (rx, ry)
    rad is the attitude this REST ENDS at (``Skill.rest_tilt``).  ``None`` or
    ``(0, 0)`` is the level REST above, bit for bit.  The CALLER sizes the
    period (at least :data:`PRETILT_S` to acquire a Tilt).

    ``level_target`` (FEAT-74 P6 follow-up, I-PLAN-19): the REST ends at an
    EXPLICIT level attitude ``(0.0, 0.0)`` (``rest_tilt`` must be None or
    level), so the planner slews to level with the smoothstep (``rest_slew``)
    as Columns' DECAY REST does, rather than taking the untargeted ramp. The
    closing level REST of a tilted human_catch Attempt is the one caller.

    ``frame_at_site`` (I-LEVEL-4, 2026-12-06): the REST is levelled at the
    Site it ends at (``Skill.rest_frame_at_site``); ``human_catch``'s opening,
    return and re-seat RESTs set it, every other caller keeps False.
    """
    t0_rel = 0.0
    period = float(floor_lift_s)
    _check_window('the reload bridge REST (hand return to rest while BB is '
                 'asked to reload)', period)
    tilt = (None if rest_tilt is None or not np.hypot(
        float(rest_tilt[0]), float(rest_tilt[1])) > 0.0
        else (float(rest_tilt[0]), float(rest_tilt[1])))
    if level_target:
        if tilt is not None:
            raise ValueError('level_target excludes a non-level rest_tilt %r'
                             % (rest_tilt,))
        tilt = (0.0, 0.0)
    skills = [Skill(kind=REST, ball_id=0, site=site,
                    t_abs_s=t0_rel + period, window_s=period,
                    holds_ball=bool(holds_ball), rest_tilt=tilt,
                    rest_frame_at_site=bool(frame_at_site))]
    skills = _assign_leads(skills)
    t0 = float(t0_abs_s)
    skills = [_shifted(s, t0) for s in skills]
    return Schedule(skills=tuple(skills), flight_s=0.0, beat_s=period,
                    transit_s=0.0, dwell_s=0.0, t0_abs_s=t0,
                    pattern='self_toss')


def compile_human_catch(landing_mm, landing_vel_mm_s, t_land_abs_s: float,
                        t_now_s: float, dispatch_lead_s: float,
                        fixed_tilt=None, banking_scale: float = 1.0,
                        axis_rest: bool = False,
                        point_throw: Optional['PointThrow'] = None,
                        catch_open_abs_s: Optional[float] = None
                        ) -> Schedule:
    """The per-Throw Schedule of the ``human_catch`` Pattern (PWAY-11 P2,
    ``design-human-catch.md`` section 2.1): ONE level CATCH at a human
    Throw's predicted Landing, planned from the REST the machine is holding at
    the wait Site, rest-terminal at the Landing xy (a standalone LANDING:
    I-PLAN-7).

    ``landing_mm`` / ``landing_vel_mm_s`` / ``t_land_abs_s`` are the Tracker
    event's Fit, already in the schedule frame (the caller subtracts the
    measured mocap-to-schedule offset) and on the wall clock.  ``t_now_s`` is
    the instant the event is claimed (the Schedule's ``t0``);
    ``dispatch_lead_s`` is the executor's dispatch look-ahead
    (``skill_node._DISPATCH_LOOKAHEAD_S``, passed in so ``motion/`` stays free
    of node constants): the CATCH's window is

        ``t_land - (t_now + dispatch_lead_s) - LEAD_S``,

    so ``Skill.dispatch_s() == t_now + dispatch_lead_s`` -- the executor
    installs on its next tick -- and a fresh origin reserves ``LEAD_S`` after
    that (``install_segment(..., reserve_fresh_lead=True)``).  A window under
    :data:`MIN_WINDOW_S` raises ``ValueError`` (:func:`_check_window`): the
    caller declines the event, nothing is sent.

    **The CATCH's Site IS the Landing xy.**  The machine's start is the
    executor's seed (the REST at the wait Site), not a Schedule input, and the
    CATCH's terminal rest is ``Skill.site.rest_site_mm()``
    (``executor._catch_rest_mm``): putting the Site at the Landing makes the
    rest-terminal xy the event's xy bit for bit, whatever the wait Site or the
    running mean of earlier Landings (the Pattern prior only GATES association
    and places the wait Site; it never enters the aim).  A live re-aim
    (``executor._resend_live_catch``) moves the touch-down inside the lateral
    clamp about this first Landing; the rest tail still settles at this Site.

    ``receive_tilt=(0, 0)`` pins the touch-down attitude level (the columns
    feed CATCH's rule), so a lob's lateral arrival velocity never banks the
    Platform; ``ball_id=0`` carries no Memory row (no Throw follows).

    ``fixed_tilt`` (the pre-tilt, IDEA-16): a non-level (rx, ry) rad makes
    the CATCH hold that attitude CONSTANT from the pre-tilted wait REST
    through its rest terminal (``Skill.fixed_tilt``, instead of the level
    ``receive_tilt`` pin), the cup translating freely; the seed must rest at
    it.  ``None`` or ``(0, 0)`` is the level Catch above, bit for bit.

    ``banking_scale`` (IDEA-32, FEAT-74 P6): the fraction of the default
    Banking the CATCH plans with, ``Skill.banking_scale`` unchanged; ``1.0``
    is the Catch above bit for bit, ``0.0`` Banking off. Inert under a
    non-level ``fixed_tilt`` (the held attitude has no Banking).

    ``axis_rest`` (I-LEVEL-6, BUG-207, node parameter
    ``human_catch_axis_rest``, node default True since 2026-12-11; this
    function's own default stays False, the node always passes it): under a non-level
    ``fixed_tilt`` the CATCH rests ON THE CUP'S AXIS LINE through the
    touch-down, ``segments.hold_axis_site(landing, fixed_tilt,
    REST_CUP_Z_MM)`` (``Skill.rest_site_mm``; the executor re-derives it from
    each install's Landing, ``executor.catch_rest_site_mm``), so the Cup
    sinks along its own axis after touch-down and the Platform centroid does
    not slide ``sin(tilt) x`` the descent; the rest is then ``tan(tilt) x``
    the descent (about 145 mm) from the Landing xy, away from the thrower.
    Level (or ``fixed_tilt`` None) it changes nothing: the axis is vertical
    and the rest stays the Landing xy, bit for bit.  False is the
    Landing-xy rest above, bit for bit.

    **The CATCH's verdict window opens at ``t_now_s``**
    (``Skill.catch_open_abs_s``, schedule clock 0.0 before the shift): this
    Schedule holds no release, so the MISSED_CATCH rule's usual anchor (the
    latest scheduled release) does not exist and the CATCH would otherwise
    arm no verdict, the executor reporting ``done`` the tick it dispatched,
    about 0.5 s before touch-down.  The plan instant, not the Tracker's
    ``flight_start``: the window's open exists only to keep an EARLIER ball's
    seat out of this Catch's evidence, and at the plan instant the cup is
    known EMPTY (the Pattern plans only from WAITING) while this Ball is in
    flight at least ``first_lead_s`` from touch-down; ``flight_start`` is the
    Tracker segment's first admitted sample, a fit-dependent estimate that
    adds nothing to that guarantee and is not carried into the policy event.

    ``catch_open_abs_s`` (3B2H chained exchange only; None = the plan
    instant, today bit for bit): a LATER open, absolute.  A chained Catch is
    planned while the previous Ball is still seated in the Cup (its release
    comes after the plan instant), so the window must open after that
    release (I-CATCH-10: the previous Ball's seat is never this Catch's
    evidence); the caller passes the release + the executor's
    ``MISSED_CATCH_OPEN_AFTER_RELEASE_S``.  Raises ``ValueError`` when it is
    not finite or not before the touch-down.
    """
    landing = _vec3(landing_mm, 'landing_mm')
    vel = _vec3(landing_vel_mm_s, 'landing_vel_mm_s')
    t_land = float(t_land_abs_s)
    t_now = float(t_now_s)
    lookahead = float(dispatch_lead_s)
    if not (np.isfinite(t_land) and np.isfinite(t_now)):
        raise ValueError('t_land_abs_s / t_now_s must be finite, got %r / %r'
                         % (t_land_abs_s, t_now_s))
    if not (np.isfinite(lookahead) and lookahead >= 0.0):
        raise ValueError('dispatch_lead_s must be finite and >= 0, got %r'
                         % (dispatch_lead_s,))
    if not t_land > t_now:
        raise ValueError('the landing (%.3f) is not after now (%.3f)'
                         % (t_land, t_now))
    open_rel = 0.0
    if catch_open_abs_s is not None:
        co = float(catch_open_abs_s)
        if not (np.isfinite(co) and co < t_land):
            raise ValueError('catch_open_abs_s %r must be finite and before '
                             'the landing (%.3f)' % (catch_open_abs_s, t_land))
        open_rel = max(0.0, co - t_now)
    t_rel = t_land - t_now
    window = t_rel - lookahead - LEAD_S
    _check_window('the human_catch CATCH (event + dispatch look-ahead + '
                  'install lead to touch-down)', window)
    fixed = (None if fixed_tilt is None
             else (float(fixed_tilt[0]), float(fixed_tilt[1])))
    tilted = fixed is not None and bool(np.hypot(*fixed) > 0.0)
    site = Site(name='HC', cup_mm=np.array([landing[0], landing[1],
                                            CATCH_CUP_Z_MM]))
    skills = [Skill(kind=CATCH, ball_id=0, site=site, t_abs_s=t_rel,
                    window_s=window,
                    landing_prior=LandingPrior(pos_mm=landing, vel_mm_s=vel,
                                               t_land_abs_s=t_land),
                    receive_tilt=None if tilted else (0.0, 0.0),
                    fixed_tilt=fixed if tilted else None,
                    banking_scale=float(banking_scale),
                    rest_site_mm=(sg.hold_axis_site(landing, fixed,
                                                    REST_CUP_Z_MM)
                                  if tilted and axis_rest else None),
                    catch_open_abs_s=0.0)]
    skills = _assign_leads(skills)
    skills = [_shifted(s, t_now) for s in skills]
    if open_rel > 0.0:
        # 3B2H chained only: the later open, absolute after the shift
        skills[0] = dataclasses.replace(skills[0],
                                        catch_open_abs_s=t_now + open_rel)
    if point_throw is not None:
        # The joined exchange Throw (I-EXCH-2): already on the wall clock
        # (``exchange.joined_point_throw``), so it joins AFTER the shift.  A
        # Level Catch only: a held Tilt (fixed_tilt) or a partial Banking
        # refuses here by name (Skill.__post_init__).
        skills[0] = dataclasses.replace(skills[0], point_throw=point_throw)
    return Schedule(skills=tuple(skills), flight_s=0.0, beat_s=t_rel,
                    transit_s=0.0, dwell_s=0.0, t0_abs_s=t_now,
                    pattern=HUMAN_CATCH)


def compile_reload(landing_mm, landing_vel_mm_s, t_land_abs_s: float,
                   pattern: OneBallPattern, t0_abs_s: float,
                   max_tilt_deg: float = tg.MAX_TILT_DEG) -> Schedule:
    """The R4 reload schedule (plan owner decision D4, 2026-09-23): the FSM's
    proven ball-butler-reload choreography, expressed as skills, anchored on
    Ball Butler's OWN ``ThrowAnnouncement`` — ``landing_mm`` /
    ``landing_vel_mm_s`` / ``t_land_abs_s`` are that announcement's physics,
    already in the schedule frame (the caller subtracts the measured
    mocap-to-schedule offset — plan § 1).  The announcement is the
    AUTHORITY: this compiler is called once BB has announced, never before
    (the brief's step 1c) — there is no earlier instant this schedule could
    be built from, because the pre-tilt attitude is DERIVED from the
    announced arrival velocity (:func:`~jugglebot.motion.skills.segments.
    receive_hold_tilt`).

    **PRE-TILT REST** (level -> the receive attitude, over
    ``max(pattern.floor_lift_s, PRETILT_S)`` — ONE REST that both returns the
    hand to rest and reaches the tilt, U2's "SIMPLICITY" contract: no
    scenario in U2's probe needed a separate return REST ahead of it, and a second REST
    is a second fresh-origin gate for no measured benefit) at
    ``segments.hold_axis_site(landing_mm, tilt, sites.REST_CUP_Z_MM)`` — ON
    the held axis line through the announced landing, not under
    ``pattern.sites[0]``'s own xy (U2 cross-unit contract: 29.8 mm apart at
    the 12° ceiling) —
    **-> held-tilt CATCH** (a standalone LANDING, ``hold_tilt=tilt``,
    terminal = the announced landing, carrying :class:`LandingPrior` so the
    executor has an aim before any tracker fit exists for this
    externally-thrown ball) —
    **-> DECAY REST** (the same tilt back to level, over :data:`DECAY_S`, at
    ``pattern.sites[0].rest_site_mm()`` — level, so the ordinary site rest
    point already is on the (degenerate, vertical) axis) —
    **-> the one-ball pattern's own throws** from that level rest
    (:func:`_append_one_ball_pattern` — the SAME tail :func:`compile_one_ball`
    builds; one compiler body, not two, plan § 0) — or, with
    ``pattern.n_throws == 0`` (the RELOAD-ONLY attempt, 2026-10-13), nothing:
    the schedule ends at the DECAY REST with the fed ball seated.

    **Why the reload CATCH is a FRESH origin, not a splice** — mirrors
    :func:`compile_one_ball`'s "Why THROW 0 lands at floor_lift_s +
    launch_s".  The PRE-TILT REST is a plain SETTLE with no extra tail, so
    its ``record.end_s`` is exactly its own event instant.  Setting the
    CATCH's ``window_s`` to exactly ``t_land - pretilt_rest.t_abs_s`` (as
    below) puts its splice base EXACTLY on that event, so
    ``install_is_fresh``'s test (``t_now + splice_lead_s >= record.end_s``)
    reads true by construction at the catch's own dispatch instant, for ANY
    window size — :data:`RELOAD_CATCH_WINDOW_S` is solve-budget margin for
    the heavier held-axis QP (U2), not what makes the test pass.

    ``pattern.sites`` names the site the reload catches at and the one-ball
    pattern that follows it plays — :class:`OneBallPattern`, unchanged (R4
    plays one site after a reload).  ``t0_abs_s`` plays the SAME role it does
    in :func:`compile_one_ball` (the instant the caller — ``SkillNode.
    _on_announcement`` — received the announcement; the schedule's own clock
    is built at ``t0_rel = 0`` and shifted once at the end, per the identical
    note on :func:`compile_columns`), not a free parameter.

    ``max_tilt_deg`` (R5 owner experiment, 2026-09-30, default
    :data:`tilt_geometry.MAX_TILT_DEG`, 12°): the ceiling the PRE-TILT REST's
    ``rest_tilt`` and the CATCH's ``hold_tilt`` are BOTH clamped to — the one
    derivation point (:func:`tilt_geometry.tilt_to_receive`) both read, so a
    tighter cap can never desync the REST's approach from what the CATCH
    actually holds. Called here rather than through
    ``segments.receive_hold_tilt`` only because that wrapper hardcodes the
    12° default and has no cap argument — the underlying derivation is the
    same function either way, so this is not a second copy of it. Must be ``0 < max_tilt_deg <= tilt_geometry.
    MAX_TILT_DEG``: a cap of 0 could never hold an off-vertical arrival at
    all (nothing to catch on the line), and one past 12° would exceed the
    ceiling the QP's own held-axis contract was measured against
    (``segments.receive_hold_tilt``'s docstring).
    """
    landing_mm = _vec3(landing_mm, 'landing_mm')
    landing_vel = _vec3(landing_vel_mm_s, 'landing_vel_mm_s')
    if not np.isfinite(float(t_land_abs_s)):
        raise ValueError('t_land_abs_s must be finite, got %r'
                          % (t_land_abs_s,))
    max_tilt_deg = float(max_tilt_deg)
    if not (0.0 < max_tilt_deg <= tg.MAX_TILT_DEG):
        raise ValueError(
            'max_tilt_deg must be in (0, %.1f], got %r'
            % (tg.MAX_TILT_DEG, max_tilt_deg))
    tilt = tg.tilt_to_receive(landing_vel, max_tilt_deg=max_tilt_deg)
    site0 = pattern.sites[0]

    t0_rel = 0.0
    t_land_rel = float(t_land_abs_s) - float(t0_abs_s)

    lift_s = float(pattern.floor_lift_s)
    pretilt_period = max(lift_s, PRETILT_S)
    _check_window('the opening REST (the floor lift + the pre-tilt attitude)',
                 pretilt_period)
    # The PRE-TILT REST ends LEAD_S before the CATCH's own window opens, so the
    # CATCH (window RELOAD_CATCH_WINDOW_S, dispatch = t_abs - window - LEAD_S)
    # dispatches exactly AT the REST's end. Until 2026-09-29 the two abutted,
    # so the CATCH dispatched LEAD_S (225 ms at emit lead 0) before the REST ended: the fresh
    # test already reads true there, but trajectory_node seeds a fresh install
    # from the ACTIVE PLAN's commanded state at t_now -- still mid-slew, off
    # the held-axis line -- and every sitting-3 reload CATCH was refused
    # CATCH_AXIS (5.681 / 1.065 mm vs 0.1 mm) with the hand parked at the
    # bottom of its stroke. The catch MOTION is no longer the 0.725 s
    # (window + lead) it flew until 2026-10-02: on the live path
    # (trajectory_node, `install_segment(..., reserve_fresh_lead=True)`) a
    # fresh CATCH's origin sits LEAD_S after its dispatch, so the machine
    # HOLDS the pre-tilt rest for that lead (the solve's budget) and the catch
    # plans over RELOAD_CATCH_WINDOW_S (0.5 s) plus at most skill_node's
    # dispatch look-ahead (_DISPATCH_LOOKAHEAD_S, 0.050 s). Offline callers
    # that omit the flag still plan window + lead.
    pretilt_end_rel = t_land_rel - RELOAD_CATCH_WINDOW_S - LEAD_S
    pretilt_dispatch_rel = pretilt_end_rel - pretilt_period - LEAD_S
    if pretilt_dispatch_rel < t0_rel - 1e-9:
        raise ValueError(
            'the announced landing (%.3f s from now) leaves no room for the '
            'opening REST (%.3f s) + the reload CATCH window (%.3f s) + '
            'dispatch lead (%.3f s) ahead of it — BB\'s throw_delay_s must '
            'clear all three before the throw is announced'
            % (t_land_rel - t0_rel, pretilt_period, RELOAD_CATCH_WINDOW_S,
               LEAD_S))

    # Both the PRE-TILT REST and the reload CATCH settle ON THE HELD AXIS
    # LINE through the announced landing (U2 cross-unit contract) — ONE
    # derivation, reused for both skills rather than recomputed per site.
    pretilt_site = sg.hold_axis_site(landing_mm, tilt, REST_CUP_Z_MM)
    skills = [Skill(kind=REST, ball_id=0, site=site0,
                    t_abs_s=pretilt_end_rel, window_s=pretilt_period,
                    rest_tilt=tilt, rest_site_mm=pretilt_site,
                    holds_ball=False)]

    catch_window = t_land_rel - pretilt_end_rel - LEAD_S
    _check_window('the reload CATCH (pre-tilt REST end + lead to touch-down)',
                 catch_window)
    skills.append(Skill(
        kind=CATCH, ball_id=0, site=site0, t_abs_s=t_land_rel,
        window_s=catch_window, hold_tilt=tilt, rest_site_mm=pretilt_site,
        # t_land_abs_s carries the ORIGINAL absolute instant, not the
        # relative one `_shifted` below would double-shift — this is the
        # only Skill field `_shifted` does not know how to move, so it is
        # built already on the wall clock it will be read on.
        landing_prior=LandingPrior(pos_mm=landing_mm, vel_mm_s=landing_vel,
                                   t_land_abs_s=float(t_land_abs_s))))

    # The DECAY REST is a FRESH ORIGIN from the tilted rest the CATCH's runway
    # ends at -- its splice base clears the catch segment's end (touch-down +
    # rest_tail) by REST_FRESH_MARGIN_S, exactly as `closing_rest_t_abs` does
    # for a closing REST.  MEASURED 2026-09-23 (`sim/skills_gate.py --reload`,
    # seeds 0-4, MuJoCo catch): with the decay's base AT the touch-down instant
    # it spliced into the runway one knot after the seat and the seam's
    # downward cup acceleration read -7049 mm/s^2 against the -0.70 g
    # CUP_CONTACT_ACC floor (-6864), refusing every seed; from rest the decay
    # is a pure attitude slew over a seated ball (U2 probe (iii): leg vel
    # 70.8 mm/s, jerk 10 450 at 1.0 s).
    decay_start_rel = t_land_rel + float(pattern.rest_tail_s) + REST_FRESH_MARGIN_S
    decay_end_rel = decay_start_rel + DECAY_S
    _check_window('the DECAY REST (the receive attitude back to level)',
                 DECAY_S)
    skills.append(Skill(kind=REST, ball_id=0, site=site0,
                        t_abs_s=decay_end_rel, window_s=DECAY_S,
                        rest_tilt=(0.0, 0.0)))

    n = int(pattern.n_throws)
    if n < 0:
        raise ValueError('n_throws must be >= 0, got %r' % (pattern.n_throws,))
    if n == 0:
        # RELOAD ONLY (owner ask, 2026-10-13: the GUI's plain "Reload" button,
        # the feed half of the magazine -> BB -> JB -> magazine loop): the
        # schedule ENDS at the DECAY REST — level at the site, hand home, the
        # fed ball seated — and nothing is thrown. `compile_one_ball` keeps
        # refusing 0 (a one-ball pattern with no throw is nothing); only the
        # reload has a meaningful zero-throw form. No flight/beat: nothing
        # flies.
        t_f, period = 0.0, 0.0
    else:
        skills, t_f, period = _append_one_ball_pattern(
            skills, decay_end_rel, pattern.sites, pattern.apex_m,
            pattern.dwell_s, n, pattern.launch_s, pattern.rest_tail_s,
            pattern.roles, landing_offset_m=pattern.landing_offset_m)

    skills = _assign_leads(skills)
    _check_dispatch_monotone(skills)

    t0 = float(t0_abs_s)
    skills = [_shifted(s, t0) for s in skills]
    # NOT a 'reload' label — see the field docstring on `Schedule.pattern`:
    # every THROW this schedule dispatches is kinematically an ordinary
    # self-toss/hop throw (or, fixed-role, the oval_1ball pattern), and that label is the one planned.
    return Schedule(skills=tuple(skills), flight_s=t_f, beat_s=period,
                    transit_s=t_f, dwell_s=float(pattern.dwell_s), t0_abs_s=t0,
                    pattern=_one_ball_label(pattern))


def phantom_feed_prior(pattern: Pattern, aim_site: Site,
                       t0_abs_s: float) -> LandingPrior:
    """The one landing a ``columns_1ball`` phantom's FIRST catch is aimed at
    (:attr:`Pattern.phantom_balls`, B2): a plain vertical arrival at
    ``aim_site``'s catch point, at the pattern's own flight speed, landing
    exactly one transit after ``t0_abs_s`` -- so :func:`compile_columns`'s
    ``feed=`` branch builds the phantom start with the SAME skill the fed
    start uses (the level-pinned, aim-walked first catch) rather than the
    ``t0_abs_s`` branch's auto-banked catch at the nominal site.

    Why not the nominal site: MEASURED 2026-10-04 (`sim/skills_gate.py
    --one-ball`, apex 0.95 / dwell 0.25 / separation 125): the phantom's
    first catch at the nominal site refused LIMIT_JERK on every seed (peak
    212 379 mm/s^3 against 200 000, 6 % over), while the fed start -- whose
    first catch is walked ``columns_feed_aim_toward_a_mm`` toward ball A
    and pinned level -- passed 5/5 at the same geometry, and so did two
    real balls. The one-ball pattern exists to rehearse the FED start's
    motion with ball A alone, so its first catch takes the fed start's
    aim point and attitude; a vertical arrival is the easiest ball that
    catch can meet (no lateral velocity to match), so this prior is a
    lower bound on the real feed's demand, never an over-estimate.

    ``aim_site`` is whatever the caller feeds Ball Butler in the fed start
    (``skill_node._columns_feed_aim_site``); the SITE named by the skill
    stays ``pattern.sites[1]`` -- ``compile_columns`` reads the site from
    the pattern and only the landing from this prior.
    """
    if 1 not in tuple(pattern.phantom_balls):
        raise ValueError(
            'phantom_feed_prior is for columns_1ball only -- '
            'pattern.phantom_balls must name ball 1, got %r'
            % (pattern.phantom_balls,))
    t_f = flight_s(pattern.apex_m)
    tau = transit_s(t_f, pattern.dwell_s)
    pos_mm = np.asarray(aim_site.catch_site_mm(), dtype=float)
    launch_vel = ballistics_bc.launch_velocity(
        np.asarray(aim_site.throw_site_mm(), dtype=float), pos_mm, t_f)
    vel_mm_s = ballistics_bc.arrival_velocity(launch_vel, t_f)
    return LandingPrior(pos_mm=pos_mm, vel_mm_s=np.asarray(vel_mm_s, dtype=float),
                        t_land_abs_s=float(t0_abs_s) + tau)


def compile_reload_columns(landing_mm, landing_vel_mm_s, t_land_abs_s: float,
                           lift_s: float, columns_pattern: Pattern,
                           t0_abs_s: float,
                           max_tilt_deg: float = tg.MAX_TILT_DEG) -> Schedule:
    """B2's ``columns_1ball`` reload start (``SkillNode._run_columns_1ball``,
    cup EMPTY) — owner's words: "A is fed, held, then the pattern
    starts". Ball Butler's reload choreography for ball A — PRE-TILT REST
    -> held-tilt CATCH -> DECAY REST — hands off into the COLUMNS schedule
    (:func:`compile_columns`, ball A self-tossing from ``columns_pattern.
    sites[0]``, a phantom from ``sites[1]`` — :attr:`Pattern.phantom_balls`)
    rather than :func:`compile_reload`'s own one-ball tail
    (:func:`_append_one_ball_pattern`): this is columns motion with one real
    ball, not a second self-toss reload.

    **Reuses** :func:`compile_reload` **itself** for the lead-in, via a
    throwaway ``OneBallPattern(sites=(columns_pattern.sites[0],),
    n_throws=1, ...)`` that is never surfaced, rather than duplicating its
    PRE-TILT/CATCH/DECAY timing derivation: that function is delicately
    measured (its own docstring cites probe measurements for every margin
    in that lead-in), and restating it here would be a second copy that
    could silently drift from it. ``lead_in.skills[:3]`` is exactly
    ``[PRE-TILT REST, CATCH, DECAY REST]`` — the one-ball-pattern-agnostic
    prefix every reload schedule shares, asserted below rather than assumed
    silently — and everything :func:`_append_one_ball_pattern` appends
    after it (the throwaway THROW/CATCH/closing REST) is discarded.

    The columns schedule is then compiled fresh, anchored at the DECAY
    REST's own (already-absolute) end instant: that is exactly where it
    leaves ball A at rest, level, at ``columns_pattern.sites[0]`` —
    :func:`compile_columns`'s own assumption for ``t0_abs_s`` ("ball A is in
    the hand at site 0, about to be thrown").

    MEASURED (probe, 2026-10-04, default apex/dwell/launch_s): the DECAY
    REST's dispatch lands 0.6 s before the columns schedule's own THROW 0
    dispatch (:data:`DECAY_S` 1.0 s vs. the pattern's ``launch_s`` 0.4 s) —
    comfortable margin (0.1 s less since THROW 0 took the 13-knot
    :data:`FRESH_THROW_LEAD_S`, 2026-10-16). :func:`_check_dispatch_monotone` runs again below
    over the COMBINED list regardless (never assumed from that one
    measurement), so a non-default ``launch_s`` — or a future change to
    either constant — gets the same hard refusal every other compiler gives
    rather than a silently mis-ordered schedule.
    """
    if not columns_pattern.phantom_balls:
        raise ValueError(
            'compile_reload_columns is for columns_1ball only -- '
            'columns_pattern.phantom_balls must name a phantom ball, got %r'
            % (columns_pattern.phantom_balls,))
    lead_in_pattern = OneBallPattern(sites=(columns_pattern.sites[0],),
                                     apex_m=columns_pattern.apex_m,
                                     dwell_s=columns_pattern.dwell_s,
                                     n_throws=1, launch_s=columns_pattern.launch_s,
                                     rest_tail_s=columns_pattern.rest_tail_s,
                                     floor_lift_s=float(lift_s))
    lead_in = compile_reload(landing_mm, landing_vel_mm_s, t_land_abs_s,
                             lead_in_pattern, t0_abs_s, max_tilt_deg=max_tilt_deg)
    prefix = lead_in.skills[:3]
    if tuple(s.kind for s in prefix) != (REST, CATCH, REST):
        raise AssertionError(
            'compile_reload\'s own lead-in shape changed -- '
            'compile_reload_columns assumes its first three skills are '
            'exactly [PRE-TILT REST, CATCH, DECAY REST], got %r'
            % (tuple(s.kind for s in prefix),))
    decay_end_abs = float(prefix[-1].t_abs_s)
    # `compile_columns`'s t0 is ball A's RELEASE instant (THROW 0 sits at
    # t0 with its `launch_s` window BEFORE it), whereas `_append_one_ball_
    # pattern` -- the self-toss reload's own tail -- releases `launch_s`
    # AFTER the rest end. Anchoring columns at the decay end itself put the
    # launch window inside the decay slew: MEASURED 2026-10-04 (`sim/
    # skills_gate.py --one-ball --one-ball-reload`, every seed) THROW 0
    # spliced at 0.8 s of the 1.0 s DECAY REST and refused LIMIT_JERK at
    # 421 223 mm/s^3. The release goes one launch window after the decay
    # end, exactly where the self-toss reload puts its first release.
    columns_sched = compile_columns(
        columns_pattern,
        t0_abs_s=decay_end_abs + float(columns_pattern.launch_s))
    combined = prefix + columns_sched.skills
    _check_dispatch_monotone(combined)
    return Schedule(skills=combined, flight_s=columns_sched.flight_s,
                    beat_s=columns_sched.beat_s,
                    transit_s=columns_sched.transit_s,
                    dwell_s=columns_sched.dwell_s, t0_abs_s=float(t0_abs_s),
                    pattern='columns', phantom_balls=columns_pattern.phantom_balls)


def compile_rest_columns(columns_pattern: Pattern, aim_site: Site,
                         lift_s: float, t0_abs_s: float) -> Schedule:
    """``columns_1ball`` with a SEATED cup (``SkillNode._run_columns_1ball``):
    an OPENING REST, then the columns schedule. Ball A is already seated in
    the cup (an operator placed it); the REST returns the hand to rest,
    levels the platform and carries the cup onto ball A's site, so THROW 0
    is planned from the one start state every gate certifies — level, Hand
    at rest, at the
    site — instead of from wherever the machine happens to be.

    **Why it exists (R5 sitting 6, 2026-10-05, 9 attempts, 0 throws).** Until
    this function the no-reload start compiled :func:`compile_columns` alone,
    so THROW 0 was a fresh origin from the LIVE state. Two live states broke
    it: (1) the ACTIVATE park — hand 0.0 rev, the cup 10 mm under the planner
    floor (:data:`FLOOR_LIFT_S`'s own note) — which the QP refuses as an
    unbounded dual step (7 attempts; reproduced offline: a start at or below
    0.10 rev is infeasible, 0.18 rev and above installs); (2) the tilted
    receive pose a failed reload catch leaves behind (~12 deg), which refuses
    ``LIMIT_JERK`` at 255 k against 200 k (2 attempts). Every other pattern
    entry already opened on a REST (:func:`compile_one_ball`,
    :func:`compile_reload_wait`); this one logged the hand's return-to-rest move and
    never scheduled it.

    The REST is :func:`compile_reload_wait`'s own skill with
    ``holds_ball=True`` — the bridge ``SkillNode._run_columns`` opens on —
    reused rather than restated. The columns schedule is the SAME compile the
    no-reload start has always used
    (``compile_columns(pattern, feed=phantom_feed_prior(...))``, the fed
    start's aim point and level pin for the phantom's first catch), anchored
    so ball A's release is one ``launch_s`` after the REST's end: THROW 0's
    launch window starts exactly where the REST leaves the machine, the anchor
    :func:`compile_reload_columns` uses after its DECAY REST and
    :func:`compile_one_ball` uses after its opening REST.

    ``t0_abs_s`` is the REST's start (the bridge's own convention), not ball
    A's release.
    """
    if 1 not in tuple(columns_pattern.phantom_balls):
        raise ValueError(
            'compile_rest_columns is for columns_1ball only -- '
            'columns_pattern.phantom_balls must name ball 1, got %r'
            % (columns_pattern.phantom_balls,))
    bridge = compile_reload_wait(columns_pattern.sites[0], lift_s, t0_abs_s,
                                 holds_ball=True)
    prefix = bridge.skills
    rest_end_abs = float(prefix[-1].t_abs_s)
    release_abs = rest_end_abs + float(columns_pattern.launch_s)
    columns_sched = compile_columns(
        columns_pattern,
        feed=phantom_feed_prior(columns_pattern, aim_site, release_abs))
    combined = prefix + columns_sched.skills
    _check_dispatch_monotone(combined)
    return Schedule(skills=combined, flight_s=columns_sched.flight_s,
                    beat_s=columns_sched.beat_s,
                    transit_s=columns_sched.transit_s,
                    dwell_s=columns_sched.dwell_s, t0_abs_s=float(t0_abs_s),
                    pattern='columns', phantom_balls=columns_pattern.phantom_balls)


def _shifted(sk: Skill, t0: float) -> Skill:
    """``sk`` with every absolute instant it carries moved by ``t0``.

    The one place a schedule's own clock meets the wall clock (see the note at
    the top of :func:`compile_columns`): every comparison between instants has
    already been made on the schedule's clock, where a double is exact to
    ~1e-15 s.
    """
    tt = sk.then_throw
    co = sk.catch_open_abs_s
    pt = sk.point_throw
    return dataclasses.replace(
        sk, t_abs_s=float(sk.t_abs_s) + t0,
        then_throw=(None if tt is None else dataclasses.replace(
            tt, t_release_abs_s=float(tt.t_release_abs_s) + t0)),
        catch_open_abs_s=(None if co is None else float(co) + t0),
        point_throw=(None if pt is None else dataclasses.replace(
            pt, t_release_abs_s=float(pt.t_release_abs_s) + t0)))
