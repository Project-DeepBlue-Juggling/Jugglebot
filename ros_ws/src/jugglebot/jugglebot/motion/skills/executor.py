"""Installing one skill onto the live plan, and running a schedule (plan § 2.4).

Two layers, both pure Python (no ROS):

* :func:`install_segment` — THE one install path.  It takes whatever plan is
  currently streaming and one scheduled skill, and returns the plan that should
  be streaming instead.  Either the previous segment has ENDED (the machine is
  holding its terminal rest) and the new one starts at a FRESH ORIGIN, or it has
  not and the new one is SPLICED into it at a knot the wire has not read yet.
  Both the sim gate and ``trajectory_node``'s service call this, so there is one
  set of refusal semantics rather than two.
* :class:`SkillExecutor` — the paper's Orchestrator: it walks a
  :class:`~jugglebot.motion.skills.schedule.Schedule` against a wall clock and
  dispatches each skill through an installer callable.  It never touches a plan,
  which is what lets the same executor drive a sim record and a ROS service.

**Why an installer CALLABLE and not the plan itself.**  The record a sim gate
holds is a local object; the record the robot holds lives behind a service
boundary in another process.  The executor's job — when to dispatch, what
terminal to build, when to re-send a catch, when to end the attempt — is
identical either way, and is the part worth testing offline.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Callable, Dict, List, Optional, Tuple, Union

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot import ball_possession as bp
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.geometry import StewartGeometry
from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills import bump as bmp
from jugglebot.motion.skills import learner as lrn
from jugglebot.motion.skills import magazine_throw as mt
from jugglebot.motion.skills import segments as sg
from jugglebot.motion.skills import schedule as sch
from jugglebot.motion.skills.report import (FeedCatchReport, ThrowReport,
                                            release_error_s)
from jugglebot.motion.skills.sites import CATCH_CUP_Z_MM, RELEASE_CUP_Z_MM
from jugglebot.motion.skills.memory import (APEX_RATIO_BAND, Experience,
                                            apex_in_band)
from jugglebot.motion.skills.schedule import (EMIT_LEAD_KNOTS,
                                               FRESH_REST_REBASE_S,
                                               FRESH_REST_STALL_FENCE_S,
                                               FRESH_THROW_LEAD_KNOTS,
                                               FRESH_THROW_LEAD_S,
                                               HANDOFF_LEAD_KNOTS,
                                               HANDOFF_LEAD_S, HUMAN_CATCH,
                                               LEAD_KNOTS,
                                               LEAD_S, MIN_WINDOW_KNOTS,
                                               MIN_WINDOW_S,
                                               WIRE_READ_BASE_KNOTS,
                                               WIRE_READ_KNOTS,
                                               Schedule, Skill, ball_label,
                                               _release_instants)
from jugglebot.motion.skills.segments import (CATCH, REST, THROW, CatchTerminal,
                                              RestTerminal, Segment,
                                              SegmentConfig, ThrowAfterCatch,
                                              ThrowTerminal)
from jugglebot.motion.trajectory import ballistics_bc
from jugglebot.motion.trajectory import throw_envelope
from jugglebot.motion.trajectory.feasibility import STALE_STATE
from jugglebot.motion.trajectory import cup_cycle
from jugglebot.motion.trajectory import cup_realize as cr
from jugglebot.motion.trajectory import tilt_geometry as tg
from jugglebot.motion.trajectory.cycle_plan import CyclePlan

# ── I-PLAN-12: the REBASE continuity bar (2026-10-23) ─────────────────────────
#: The firmware's own "same state" tolerances (``canbridge_config.h``
#: ``SCHED_RESUME_TOL_POS/VEL_{LEG,HAND}_*``, equality pinned by
#: ``tests/firmware/test_sched_c2_twin.py::
#: test_planner_resume_tolerances_match_the_firmware``): what
#: ``sched_apply`` allows between a promoted frame and the lane it is already
#: holding.  A REBASED REST's knot 0 is held to the same bar against the state
#: the machine is propagated to at the new origin, so a rebase can never put a
#: step on the wire that the firmware itself would call a different machine.
#: The node's ``_install_continuity_ok`` bounds (0.06 rev legs, 1.0 rev hand)
#: are an OUTER guard sized for legitimate reconciles (0.56-0.76 rev measured)
#: and cannot separate the stale-seed rebase (0.52-0.67 rev) from them.
REBASE_TOL_LEG_REV = 0.005
REBASE_TOL_LEG_RPS = 0.3
REBASE_TOL_HAND_REV = 0.05
REBASE_TOL_HAND_RPS = 8.0
#: The stopped-detector a REBASE uses to decide whether the machine HOLDS the
#: seed over the slide (no knot dropped) or keeps moving (the head is dropped):
#: the same thousandth of the live velocity ceiling, per channel, that
#: ``trajectory_node._cycle_start_state``'s ``at_rest`` predicate uses (the
#: angular term carried to the rim through the platform radius).
REBASE_REST_FRACTION = 1e-3


# ── Refusal codes this layer owns ────────────────────────────────────────────
#: The solve finished so late that the splice knot is already behind the wire.
SPLICE_TOO_LATE = 'SPLICE_TOO_LATE'
#: A FRESH origin's solve ran long enough that knot 0 would already be stale
#: by the time the block reaches the wire, AND the segment carries an
#: absolute event (a THROW's release or a CATCH's touch-down) that cannot be
#: silently slid later — see :func:`install_segment`'s fresh-origin lateness
#: check (2026-09-28, R4 sitting-1 fact 5: a REST-kind segment in the same
#: situation is REBASED instead, because a rest carries no event).
ORIGIN_TOO_LATE = 'ORIGIN_TOO_LATE'
#: I-PLAN-12 (2026-10-23): a REBASED fresh REST whose knot 0 does not match
#: the state the machine is propagated to at the NEW origin — the seed's own
#: hold when the seed was at rest, the solved plan's own continuation when it
#: was moving. Refused rather than clipped: installing it is a commanded step
#: on the hand and/or leg lanes (the 2026-10-23 Feed-catch bump: +0.52 /
#: +0.67 rev on the Hand, inside the node's 1.0 rev continuity bound).
REBASE_DISCONTINUOUS = 'REBASE_DISCONTINUOUS'
#: The window from the splice knot to the skill's event is shorter than a plan.
WINDOW_TOO_SHORT = 'WINDOW_TOO_SHORT'
#: C-HAND-5 (2026-12-04): a splice whose segment would plan at one release
#: shape into a live plan holding a release of the other shape
#: (:func:`release_shape_splice_refusal`).
RELEASE_SHAPE_MIXED = 'RELEASE_SHAPE_MIXED'
#: :func:`check_segment` refuses a MAGAZINE by name (P3a): the magazine throw
#: is formulaic from a stopped machine, has no gate margin to report and no
#: Learner command to check.
MAGAZINE_NOT_CHECKABLE = 'MAGAZINE_NOT_CHECKABLE'
#: The tracker has no landing for the ball this CATCH is for.
NO_LANDING = 'NO_LANDING'
#: I-EXCH-4: a ``CatchTerminal.require_margin`` install whose OWN plan came
#: out with ``admissible.margin`` < 0 (the joined upgrade): refused, record
#: untouched -- the plan that is checked is the plan that would install.
MARGIN = 'MARGIN'
#: I-EXCH-4: the joined upgrade's own pre-solve declines (no installer call,
#: nothing changed on the streaming Catch).  An upgrade is one-shot: each of
#: these only gets later, so each is final for the lob.
UPGRADE_NO_CATCH = 'UPGRADE-NO-CATCH'
UPGRADE_LEAD = 'UPGRADE-LEAD'
UPGRADE_MIN_WINDOW = 'UPGRADE-MIN-WINDOW'
UPGRADE_CONTACT_WINDOW = 'UPGRADE-CONTACT-WINDOW'
#: A ``ValueError`` escaped a terminal build — the same code ``_svc_plan_cycle``
#: converts an unclassified failure to, so a guard matching it keeps matching.
UNREACHABLE = 'UNREACHABLE'
#: No safe command exists for this throw (R3, plan § 2.5/2.6): the learner's
#: local kernel fit diverged to a non-finite command (the neighbourhood weights
#: underflowed to 0, a query far outside every ``h_y``-scaled neighbour), or --
#: with a checker -- neither the candidate nor the model command passed the
#: online check (until 2026-11-06 also an EMPTY offline admissible box). All
#: are the same physical fact from the skill's point of view: nothing here can hand the
#: platform a command it can stand behind, so the throw is refused before any
#: solve is attempted rather than handed a NaN or an out-of-envelope target.
NO_ADMISSIBLE_COMMAND = 'NO_ADMISSIBLE_COMMAND'

#: P3a EARLY COMMAND (the eager form of the online check, the early start in
#: the P3a logbook entry's Discussion, ``learner-generalisation`` P3a; :meth:`SkillExecutor._early_command`).
#: How far BEFORE its dispatch tick a CATCH-with-throw's command may be
#: computed and checked: 0.30 s = the p99 of ONE check under flown-like
#: starvation (L1h 190 ms / L2h 209 ms wall, the loaded-box measurement in
#: logbook/2026-11-06-learner-generalisation-p3a-command-time-admissibility-check.md, 2026-11-06, on
#: this Jetson through a real ``WorkerSegmentSolver``,
#: ``tools/probes/admissible_obviation/loaded_budget.py``) plus one beat-quantum
#: of margin. It is also the staleness bound of the catch aim the early
#: Learner state ``x[2:4]`` is read from.
EARLY_COMMAND_MAX_S = 0.30
#: The early resolution is SENT only if the dispatch-time candidate (the same
#: Learner query with the dispatch-time ``x``) is within this LATERAL distance
#: (m, xy norm) of the early candidate: 1 mm = 1/20 of the ~20 mm shot-to-shot
#: landing sd (plan § 1.3), so the command sent differs from the synchronous
#: path's by less than the plant's own scatter can resolve (that logbook entry's Discussion).
EARLY_COMMAND_TOL_M = 0.001
#: ... and within this APEX difference (m): 2 mm of apex, the same 1/20
#: fraction against the larger apex scatter (same Discussion).
EARLY_COMMAND_APEX_TOL_M = 0.002

# ── P4: a per-beat change of a running Columns stream (D-P4-4) ──────────────
#
# :meth:`SkillExecutor.request_beat_change` swaps the running Schedule for one
# recompiled from a changed beat stream (``schedule.columns_change`` +
# ``Schedule.with_events``), from the FIRST CHANGEABLE Throw on: "one beat
# later; the in-flight ball lands as thrown".  Every answer is a
# :class:`BeatChange`; a refused request changes nothing.
#
# THREADING: ``request_beat_change`` is not called from ``tick`` and takes no
# lock of its own.  A caller MUST hold the same lock its ``tick`` holds (the
# skill node's tick lock): the request reads the dispatched set and swaps
# ``self.schedule``, and a tick interleaved with it would dispatch against a
# half-changed executor.  No node channel calls it yet (I-BEAT-1).

#: Margin (s) past the early-command window a Skill must still be from its
#: dispatch for its Throw to be changeable: 0.050 s = two ticks of the skill
#: node's 40 Hz tick (``skill_node._TICK_HZ``), so the change can never land
#: on the tick that opens the window (:meth:`SkillExecutor._early_command`) or
#: the one after it.
BEAT_CHANGE_GUARD_S = 0.050
#: :class:`BeatChange` codes.  The compiler's refusals keep schedule.py's own
#: ``BEAT_*`` names (every ValueError :func:`~jugglebot.motion.skills.
#: schedule.columns_change` / :func:`~jugglebot.motion.skills.schedule.
#: compile_beats` raises for a beat STARTS with its code, ``<CODE>: ...``).
BEAT_CHANGE_OK = sch.BEAT_OK
#: The running Schedule has no beat source (reload / rest / survivor tail).
BEAT_NOT_SUPPORTED = sch.BEAT_NOT_SUPPORTED
#: The Attempt is ending, ended, closing or a Stop was asked for.
BEAT_CLOSING = 'BEAT_CLOSING'
#: The request changes nothing (compared by value).
BEAT_NO_CHANGE = 'BEAT_NO_CHANGE'
#: No changeable Throw is left (see :meth:`SkillExecutor.first_changeable_throw`).
BEAT_TOO_LATE = 'BEAT_TOO_LATE'
#: The candidate differs from the running Schedule before its first
#: changeable Skill, or has another Skill count (defence in depth: the
#: compiler pins that it cannot happen).
BEAT_PREFIX_CHANGED = 'BEAT_PREFIX_CHANGED'
#: No ``beat_checker`` is bound: a changed tail is never admitted unplanned.
BEAT_NO_CHECKER = 'BEAT_NO_CHECKER'
#: The injected ``beat_checker`` (the planner walk) refused the candidate.
BEAT_PLANNER_REFUSED = 'BEAT_PLANNER_REFUSED'
#: The injected ``beat_checker`` raised: refused, never propagated.
BEAT_CHECKER_ERROR = 'BEAT_CHECKER_ERROR'
#: A compiler ValueError whose message carries no ``BEAT_*`` prefix (a
#: defect in that contract; refused all the same).
BEAT_COMPILE_REFUSED = 'BEAT_COMPILE_REFUSED'
#: The executor holds state at or past the first changed Skill, or the
#: candidate's Throw count differs (defence in depth:
#: :meth:`SkillExecutor.first_changeable_throw` rules both out). Refused
#: BEFORE anything is changed, never asserted after the swap.
BEAT_STATE_CONFLICT = 'BEAT_STATE_CONFLICT'


@dataclasses.dataclass(frozen=True)
class BeatChange:
    """The answer to :meth:`SkillExecutor.request_beat_change`: ``ok`` and
    ``code`` (:data:`BEAT_CHANGE_OK` or a refusal name), the operator's
    ``detail``, and ``from_throw``, the first changed Throw's index (``None``
    when no changeable Throw was found)."""

    ok: bool
    code: str
    detail: str
    from_throw: Optional[int]


def _same_value(a, b) -> bool:
    """Field-for-field VALUE equality of Schedule objects (Skills, Sites,
    ThenThrows, BeatEvents, numpy arrays, tuples) -- ``==`` on these
    dataclasses compares numpy arrays and raises on distinct-but-equal
    Sites.  Floats compare exactly."""
    if a is b:
        return True
    if isinstance(a, np.ndarray) or isinstance(b, np.ndarray):
        try:
            return bool(np.array_equal(np.asarray(a), np.asarray(b)))
        except Exception:  # noqa: BLE001 -- unequal shapes / types
            return False
    if dataclasses.is_dataclass(a) and not isinstance(a, type):
        if type(a) is not type(b):
            return False
        return all(_same_value(getattr(a, f.name), getattr(b, f.name))
                   for f in dataclasses.fields(a))
    if isinstance(a, (tuple, list)):
        if not isinstance(b, (tuple, list)) or len(a) != len(b):
            return False
        return all(_same_value(x, y) for x, y in zip(a, b))
    try:
        return bool(a == b)
    except Exception:  # noqa: BLE001
        return False


def _beat_code(message: str) -> str:
    """The ``BEAT_*`` code a compiler ValueError message starts with, or
    :data:`BEAT_COMPILE_REFUSED` when it carries none."""
    head = str(message).split(':', 1)[0].strip()
    if head.startswith('BEAT_') and head.replace('_', '').isalpha() \
            and head.isupper():
        return head
    return BEAT_COMPILE_REFUSED

#: P3a stand-in rule (ii): a same-site fold whose carried Throw goes to
#: ANOTHER Site (the hop) is checked by REFLECTING the dispatched Segment
#: through the origin of the platform xy frame -- valid only when the two
#: Sites are point-symmetric about it, release Site xy == -target Site xy
#: within this many mm (:meth:`SkillExecutor._standin_rule`). 1 mm: Sites are
#: compiled from one separation (``sites.columns_sites`` puts them at
#: +-separation/2 exactly), so a real pair is symmetric to rounding; anything
#: off by a millimetre is a different geometry and gets rule (iii).
STANDIN_SYMMETRY_TOL_MM = 1.0

#: :meth:`SkillExecutor._standin_rule` answers.
_STANDIN_SAME = 'same'          # (i) the target is this Catch's own Site
_STANDIN_REFLECT = 'reflect'    # (ii) point-symmetric hop: reflect
_STANDIN_NONE = 'none'          # (iii) no faithful stand-in: envelope only
_STANDIN_ROTATE = 'rotate'      # (iv) rotating Columns: rotate back (JP-11)

#: Stand-in rule (iv) (JP-11 rotating Columns, ``schedule.COLUMNS_ROTATING``):
#: the largest turn, about the platform origin, from a Catch's Site to its
#: Throw's target Site that the rotated-back stand-in is used for
#: (:func:`_standin_rotation_deg`). A rotating Throw leaves S(k) for S(k+2),
#: two Beats of turn: 2 x the top of ``sites.ROTATING_STEP_RANGE_DEG``
#: (20 deg per Beat) = 40 deg. The leg layout is evaluated this far from
#: where the Segment flies; the hop's rule (ii) already accepts 180 deg of
#: the same kind of inexactness. The Stop (S(n-1) -> S(n), 180 + step deg)
#: is past it and keeps rule (iii).
STANDIN_ROTATE_MAX_DEG = 40.0


def _standin_rotation_deg(site, target) -> Optional[float]:
    """Rule (iv)'s turn: the signed angle (deg, counter-clockwise about the
    platform origin) from ``site``'s xy to ``target``'s xy, when both lie on
    one circle about the origin (radii equal within
    :data:`STANDIN_SYMMETRY_TOL_MM`, neither at it) and
    ``0 < |angle| <= STANDIN_ROTATE_MAX_DEG``; else ``None``. Pure."""
    a = np.asarray(site.cup_mm, dtype=float)[:2]
    b = np.asarray(target.cup_mm, dtype=float)[:2]
    ra, rb = float(np.hypot(a[0], a[1])), float(np.hypot(b[0], b[1]))
    if not (math.isfinite(ra) and math.isfinite(rb)) \
            or min(ra, rb) <= STANDIN_SYMMETRY_TOL_MM \
            or abs(ra - rb) > STANDIN_SYMMETRY_TOL_MM:
        return None
    deg = math.degrees(math.atan2(float(a[0] * b[1] - a[1] * b[0]),
                                  float(np.dot(a, b))))
    if deg == 0.0 or abs(deg) > STANDIN_ROTATE_MAX_DEG + 1e-9:
        return None
    return deg


def _rot2(deg: float) -> np.ndarray:
    """The 2x2 counter-clockwise rotation by ``deg``. Pure."""
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[c, -s], [s, c]])

#: The wire-read budget — :data:`LEAD_KNOTS`, :data:`LEAD_S`,
#: :data:`WIRE_READ_KNOTS` (= :data:`WIRE_READ_BASE_KNOTS` +
#: :data:`EMIT_LEAD_KNOTS`, INVARIANTS I-WIRE-7), :data:`FRESH_REST_REBASE_S`,
#: :data:`FRESH_REST_STALL_FENCE_S`, :data:`HANDOFF_LEAD_KNOTS`, :data:`HANDOFF_LEAD_S`,
#: :data:`FRESH_THROW_LEAD_KNOTS`, :data:`FRESH_THROW_LEAD_S`,
#: :data:`MIN_WINDOW_KNOTS` and :data:`MIN_WINDOW_S` — is DEFINED in
#: ``skills.schedule`` and imported above, because a skill states its own
#: dispatch lead (``Skill.lead_s``) and ``schedule`` may not import this module.
#: ``executor.LEAD_S`` still resolves; there is one object, not two.
#:
#: Seconds inside which a committed CATCH is no longer re-aimed.  A re-send
#: dispatched at ``t`` splices no earlier than ``t + LEAD_S``, so a re-send
#: inside ``LEAD_S + dt`` of touch-down would splice at or after the landing
#: knot: there is no window left to re-solve, only a seam past the event.  One
#: knot of window is the floor, hence the ``+ dt``.
CATCH_FREEZE_S = LEAD_S + float(hw.JB_TRAJ_KNOT_DT_S)

#: Seconds before touch-down inside which the QP enforces ``CUP_CONTACT_ACC``
#: (a floor on axial deceleration, the cup-contact contract) — the SAME
#: generated constant ``cup_cycle.CONTACT_WINDOW_LEAD_S`` reads
#: (``hw.JB_TRAJ_CUP_CONTACT_WINDOW_LEAD_S``, τ = 0.125 s), restated here
#: rather than imported from ``cup_cycle`` because this layer's only use of
#: it is a RE-SEND timing fence, not the constraint itself — reading the one
#: generated source twice is not a second copy of the number (plan § 0: no
#: ``motion/`` module owns ``hw.*`` more than another). A re-send whose
#: splice base falls inside this window is declined BEFORE the solve
#: (:meth:`SkillExecutor._resend_live_catch`): a splice that opens inside the
#: window hands the QP a re-solve with no runway left to reach the contact
#: floor from whatever state the re-aim seeds, so the solve would only
#: refuse ``CUP_CONTACT_ACC`` — paying it is a wasted 40-130 ms on the
#: orchestrator thread for a result the timing alone already predicts.
CUP_CONTACT_WINDOW_LEAD_S = float(hw.JB_TRAJ_CUP_CONTACT_WINDOW_LEAD_S)

#: The smallest budget a SNAPPED (pinned) live re-send may be fired with:
#: ``cliff_est - t`` where ``cliff_est = t_rel - WIRE_READ_KNOTS*dt - dt/2`` is
#: the instant after which an install cannot reach the wire before the pinned
#: release knot.  It is the RAW path's minimum budget, ``LEAD_S -
#: WIRE_READ_KNOTS*dt`` (= ``SOLVE_BUDGET_KNOTS*dt`` = 0.150 s at every emit lead; the raw path's budget is in
#: ``[this, this + dt)``).  Rule: never decline onto a path with no more
#: budget.  Declining a pinned re-send hands the catch to the raw path, whose
#: refusal is equally TERMINAL (it spends the catch's only re-aim), so a floor
#: above the raw minimum would discard pinned re-sends in favour of a path
#: with less budget.  Above this floor the pinned path is at least as good on
#: budget AND keeps the seam at the release.  A pre-declined re-aim
#: (``PINNED-BUDGET``) is not spent (plans/archived/handoff-solve-chaining.md
#: P1b).
RESEND_PINNED_BUDGET_FLOOR_S = LEAD_S - WIRE_READ_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)

#: The least time a SECOND re-aim of one CATCH (a re-solve asked after an
#: earlier re-aim of the same catch was installed) must leave between its
#: splice and the touch-down.  Below it the re-send is declined BEFORE the
#: solve (``SECOND-WINDOW``, :meth:`SkillExecutor._resend_live_catch`).
#: MEASURED (BUG-75, every launch log of 2026-11, 120 logs, 1,795 second
#: re-solves; ``tools/probes/late_reaim/second_reaim_window.py``): with under
#: 0.20 s left 18 were installed and 228 refused (INFEASIBLE,
#: WINDOW_TOO_SHORT, LIMIT_JERK: the Hand is already moving on the first
#: re-aim and has no runway to the contact floor); with 0.26 s or more,
#: 1,227 installed and 48 refused.  A refused second re-aim leaves the Hand on the
#: first one, exactly what this decline does, so the fence changes no flown
#: trajectory except for the 7 % it turns away that would have installed;
#: what it saves is a 40-130 ms solve that could only refuse, near a Catch.
#: Owner decision 2026-11-29 (TKT-113 option 1).  FIRST re-aims are not
#: fenced here: they keep CONTACT-WINDOW and MIN_WINDOW.  The BUMP route has
#: its own freeze (:data:`bump.BUMP_FREEZE_LEAD_S`) and never reaches this.
RESEND_SECOND_MIN_WINDOW_S = 0.20

#: How long an UNDISPATCHED CATCH is willing to wait for its own ball to show
#: up on the tracker before the attempt ends ``NO_LANDING`` (owner decision
#: 2026-09-13, "wait for landing" -- a single-site self-toss's catch has no
#: second ball to buy it tracker settling time the way columns does, so
#: refusing at the first look, as R2 did, ended every self-toss attempt after
#: exactly one throw).  **Superseded for a catch-with-throw at R3-l (owner
#: decision 2026-09-13, "at release, then refine")**: such a catch now
#: dispatches at its own SCHEDULED instant, aimed at the predicted landing
#: (:meth:`SkillExecutor._predicted_landing`), and never reaches this wait --
#: waiting dispatched it AFTER its own ball's release, which splices into the
#: launch THROW's settle tail and refuses ``LIMIT_JERK`` (262 743 mm/s³
#: against 150 000, measured on every attempt).  Since the aim became ordered
#: (2026-09-18, :meth:`SkillExecutor._catch_aim`) the ONLY catch that can
#: still reach this deadline is one with no previous release in this schedule
#: AND no tracker landing at all — columns' very first catch, of a ball
#: thrown before ``t0``.  Measured against the
#: skill's own EVENT instant, not against ``t_now`` or the skill's
#: ``window_s``: the deadline is ``skill.t_abs_s - CATCH_DEADLINE_WINDOW_S -
#: skill.lead_s``, the R2 operating point's transit window (0.278 s), flown
#: clean in the sim gate and the R2 hardware plan gate -- the shortest a
#: catch's own flight is ever budgeted, so waiting this long never eats into a
#: window a real transit would have left for the solve.
CATCH_DEADLINE_WINDOW_S = 0.278

# ── Where a CATCH's aim comes from (owner decision 2026-09-18) ──────────────
#
# A catch is aimed at a LANDING, and two things know one: the schedule knows
# what the throw was COMMANDED to achieve, the tracker knows what the ball is
# actually doing. The release instant alone slips 0.019-0.137 s from the
# release KNOT (2026-09-17, ``flight_truth3``), throw to throw, which nothing
# can learn away because it is not repeatable — only observed. So the aim
# follows the observation whenever the observation has converged, and the
# schedule is its prior: the ordered rule is FIT > SCHEDULE > filter
# (:meth:`SkillExecutor._catch_aim`), and no step of it ever WAITS.
#
#: Aim every catch from the tracker's CONVERGED ballistic fit, with the
#: schedule's prior (:meth:`_prior_landing`: the learner's forward prediction
#: of the command sent, else the ``y_d`` landing) at dispatch and later fits refining the committed catch
#: (:meth:`_resend_live_catch`) until the freeze. **This is the LIVE default**
#: (owner 2026-09-18) — ``skill_node``'s ``catch_aim_source`` parameter and
#: this constructor both default to it.
AIM_TRACKER = 'tracker'
#: Open loop: the landing that ball's previous release was COMMANDED to
#: achieve aims the catch and nothing refines it — no tracker call at all.
#: This is what the 2026-09-15..09-17 sittings flew; retained selectable
#: because the A/B runsheets fly it against :data:`AIM_TRACKER`.
AIM_SCHEDULE = 'schedule'
#: The whole vocabulary — ``skill_node`` validates its parameter against it.
AIM_SOURCES = (AIM_SCHEDULE, AIM_TRACKER)
#: NOT a selectable source (not in :data:`AIM_SOURCES`): the CATCH-AIM label
#: of a schedule prior built from the learner's FORWARD prediction of the
#: command actually sent (:meth:`SkillExecutor._prior_landing`, 2026-10-13),
#: as against plain :data:`AIM_SCHEDULE` = the schedule's ``y_d`` landing (or
#: Ball Butler's announced one). No whitespace, so the bag probes' ``source=
#: (\S+)`` regexes read it whole.
AIM_SCHEDULE_LEARNED = 'schedule:learned'

#: The launch's lateral authorities, in mm, as ``skill_node`` declares them
#: (``learner_lateral_authority_mm`` / ``catch_outward_authority_mm`` /
#: ``catch_inward_authority_mm``; ``jugglebot_launch.py`` passes none of them,
#: so these declared defaults ARE what the robot runs). THE one pure-Python
#: copy: ``sim/skills_gate.py`` and the goal-accept nomination
#: (``nominate.AimAuthority``) read it, and
#: ``tests/sim/test_skills_gate.py::test_gate_lateral_authorities_match_the_launch``
#: parses ``skill_node.py`` and fails if its ``declare_parameter`` defaults
#: drift from it (``skill_node`` imports rclpy, so it cannot import this).
LAUNCH_LATERAL_AUTHORITY_MM = {
    'learner_lateral_authority_mm': 30.0,
    'learner_hop_lateral_authority_mm': 70.0,
    'catch_outward_authority_mm': 15.0,
    'catch_inward_authority_mm': 35.0,
}

#: The largest ``catch_outward_authority_mm`` the robot may fly (mm); also the
#: launch default above (owner decision 2026-11-29, BUG-78). Evidence, the
#: Sittings of 2026-11-28: 15 mm flew 8 Columns Attempts cleanly (realized Leg
#: acceleration at most 4394 mm/s^2); in the EVENING Sitting at 25 mm a late
#: RESEND re-aim (21.5 mm outward, 0.567 s before contact) that passed every
#: limit (5015 of 8000 mm/s^2) lifted Leg 1 off its Base joint. Nothing on the
#: plan checks Leg tension or Base-joint load, so the outward authority itself
#: is bounded. ``skill_node`` refuses a larger value three ways: a ``ros2 param
#: set`` above it is not applied, the nomination (goal accept and
#: ``skills/nominate``) refuses by name (:func:`nominate.outward_authority_
#: refusal`), and the executor builds clamp to it with an ERROR (a launch
#: override bypasses the set callback; an Attempt in progress is never ended
#: over it). Raising it is an owner decision with flight evidence.
CATCH_OUTWARD_AUTHORITY_MAX_MM = 15.0


def _aim_dependent_refusal(code) -> bool:
    """True for a refusal the CATCH's AIM could have caused -- a limit or an
    infeasible cycle -- and False for one it could not (timing fences such as
    ``WINDOW_TOO_SHORT`` / ``SPLICE_TOO_LATE`` / ``ORIGIN_TOO_LATE``, a stale
    state, a missing ball, a latched lane). The learned-prior fallback
    (unit A2, 2026-10-13) re-dispatches at ``y_d`` only for the former: a
    second solve after a timing or state refusal is one more refusal, later
    (audit 2026-10-13)."""
    c = str(code or '')
    return c.startswith('LIMIT_') or 'INFEASIBLE' in c

# ── Outcome capture (R3, plan § 2.5 step 6 / § 2.7) ─────────────────────────
#
#: How close a tracker sample may be to ITS OWN predicted landing instant
#: before the estimate is trusted as a throw's outcome. 0.012 s -- roughly
#: 50 mm above the 830 mm catch plane at the ~4.2 m/s vertical arrival speed:
#: (date, command, result) 2026-09-13,
#: ``tools/probes/throw_outcome_bag_probe.py`` candidate (e) -- the last
#: tracker update above 880 mm projected to 830 mm -- median 15.7 mm / 3.6 ms
#: against a 4.7 mm-RMS mocap ground truth, bag 2026-09-07_09-32-56, n = 9, run
#: twice identical. A sample taken inside this guard of the landing it is
#: itself predicting is discarded (the prior valid sample, if any, stands);
#: the whole point is that a Kalman estimate is least trustworthy right at its
#: own crossing.
#: RETIRED as an admission test on 2026-09-20 (a converged fit is the same
#: parabola at its crossing); kept as the band ``tools/probes/
#: outcome_landing_replay.py`` reproduces the 2026-09-16 rule with.
OUTCOME_GUARD_S = 0.012

#: Seconds after the LANDING before a throw's outcome finalises.  Named rather
#: than reused from :data:`CATCH_FREEZE_S` because the two answer different
#: questions (when a re-aim stops being useful vs. when the possession verdict
#: has had time to settle) and a probe may move them independently.
#:
#: **0.35 s, measured** (2026-09-16,
#: ``tools/probes/caught_window_bag_probe.py`` over bags
#: ``2026-09-16_14-16-38`` and ``2026-09-15_18-51-37``): the delay from the
#: tracker's own observed crossing of the 830 mm catch plane (``/balls``,
#: descending, linearly interpolated) to the first debounced SEATED sample on
#: ``/hand_telemetry`` was, per caught throw, +112.0, +41.3, -47.5, +191.2,
#: +122.3, -28.6, +122.3 ms on 09-16 (n = 7) and -40.2 .. -49.3 ms on 09-15
#: (n = 22, median -44.5 ms).
#:
#: **Why 0.35 and not 0.25** (owner ruling 2026-09-16): an independent pass over
#: the same bags paired one 09-16 arrival with a SEATED edge +281.9 ms after its
#: landing, where ``ball_held`` then held ~150 ms and went False again.  That
#: read as a bobble, and 0.25 s was first chosen to exclude it.  It is not a
#: bobble: the operator's note for that attempt (armA-050) is "worked" -- every
#: ball caught -- and the throw AFTER it was itself caught, so the ball never
#: hit the floor.  The False ~150 ms later is the NEXT throw's release.  **A
#: catch that settles late is a catch**, so the window covers it: 0.35 s clears
#: that +281.9 ms by ~70 ms and the largest delay this probe itself reproduces
#: (+191.2 ms) by 159 ms.  The provisional 0.15 s this replaces was too short
#: for five of the seven 09-16 throws.
#:
#: WARNING: the committed probe does NOT reproduce that +281.9 ms pairing -- see
#: its own "Known limitation".  The window covers it anyway, because widening is
#: monotone (it can only ADD a catch, never invent a landing) and the ruling
#: above does not depend on the exact number.
#:
#: **0.70 s (2026-09-17, both sittings, 37 throws,
#: ``scratchpad/late_catch_probe.py`` -> logbook
#: ``2026-09-17-late-catches-are-a-late-tracker.md``)**: when the ball arrived
#: while the cup was still accelerating downward faster than gravity (the hand
#: late against the ball by 30-90 ms), the debounced SEAT came only once the
#: hand had stopped -- +0.26 .. +0.61 s after the physical landing on half of
#: the caught throws -- and every one of those past the old 0.35 s read
#: ``caught=False`` although the operator saw the ball caught (two genuine
#: drops in the sitting against ten reported).  A catch that settles late is a
#: catch (the 09-16 ruling); 0.70 s clears the +0.61 s worst case.  It costs
#: nothing on a chained catch -- :meth:`SkillExecutor._bound_by_next_release`
#: closes the window at the next release regardless -- and on a final catch
#: there is no beat to meet.  The late seats themselves are the symptom the
#: tracker fix in that entry removes; the window is the reporting floor under
#: it, not the fix.
CAUGHT_WINDOW_S = 0.70

#: How far BEFORE the landing a SEATED reading still counts as this throw's
#: catch.  The sign of the seated delay is not fixed: on 2026-09-15 the sensor
#: seated 39-48 ms BEFORE the tracker's interpolated crossing on every one of
#: 22 throws (the crossing is an ESTIMATE of a 830 mm plane the cup rim reaches
#: first, so an early seat is physically ordinary, not a clock error).  A
#: verdict window that opened at the landing would have scored every one of
#: those as a miss.  0.10 s is twice the largest early seat observed and still
#: ~0.6 s inside the empty-cup interval that precedes every arrival (the ball
#: this row tracks left the cup a full flight earlier), so it cannot read the
#: PREVIOUS ball's possession.
CAUGHT_LEAD_S = 0.10

#: The bound on how late an OBSERVED landing may push the finalise instant.
#: The window is anchored on the observed landing so a plant that throws fast
#: or slow does not move the verdict off the ball (measured 2026-09-16: the
#: observed crossing ran -13 .. +196 ms against the scheduled one), but a
#: tracker estimate is not trusted without limit -- a diverged filter reporting
#: a landing seconds away would otherwise hold the row open forever and with it
#: the learner's feedback.  Past this the scheduled landing plus the cap is the
#: anchor, and the row finalises on whatever evidence it has.  0.35 s is ~1.8x
#: the largest late crossing measured.  It does NOT move with
#: :data:`CAUGHT_WINDOW_S` (owner question, 2026-09-16): this bounds how late
#: the OBSERVED LANDING may move the anchor -- a tracker-trust question, set by
#: the +196 ms worst late crossing -- while the window is how long the SEAT may
#: take after it, a sensor question.  Worst-case finalise latency is their sum,
#: 1.05 s since 2026-09-17 -- longer than the ~0.95 s beat, which is fine: on
#: a chained catch :meth:`SkillExecutor._bound_by_next_release` closes the
#: window :data:`SEAT_AFTER_RELEASE_S` past the next release whatever the sum
#: says, and the next throw's command is computed at its dispatch (~1.1 s
#: before its release), before this row could reach the memory under ANY
#: window.  Only a final catch ever waits the full sum, and nothing is
#: waiting on it.
CAUGHT_LAND_DEFER_CAP_S = 0.35

#: How far BEFORE this ball's NEXT scheduled release a row's verdict window
#: must have closed.
#:
#: A chained self-toss catches and RE-THROWS the same physical ball, and the
#: tracker keeps one continuous track across both flights (2026-09-15: all
#: markers, gated to the announced ball), so from the next release onwards the
#: tracker's estimate for this ball id is the NEXT flight's landing. A window
#: that reaches past that instant samples the wrong flight -- the 2026-09-16
#: contamination, where three ``armB-090`` rows recorded 2.23/2.23/1.16 s
#: flights for a 0.857 s command. The freeze in :meth:`SkillExecutor.
#: _consider_landing` is the primary fix; bounding the window is the
#: structural one: the row simply cannot still be open when the ball leaves
#: again. 0.010 s is a quarter of one 40 Hz tick -- just enough that the
#: closing tick is strictly before the release, since the only thing the
#: window still needs past the landing is the SEATED latch, and after the
#: re-release the cup is empty by construction.
OUTCOME_NEXT_RELEASE_EPS_S = 0.010

#: The observer's possession-evidence value this layer treats as "caught".
#: ``ball_possession.py`` is pure Python (stdlib only -- no ROS2, no config
#: imports, verified 2026-09-13), so this is the module's own constant,
#: imported rather than restated: a second copy of this value is exactly the
#: "timing twin" class plan § 0 forbids.
CAUGHT_EVIDENCE = bp.EVIDENCE_SEATED

# ── The R3 precondition ladder (PORT@R3, INVARIANTS.md § 8) ─────────────────
#
# Each code below re-enforces one row the FSM's ``_step_checking``
# (``toss_sequencer.py``) and ``_step_throwing`` used to own, on the SAME
# physical fact, in the SAME dependency order -- see :func:`precondition_refusals`
# and :meth:`SkillExecutor._dispatch`.
REJECTED_MOCAP_STALE = 'REJECTED_MOCAP_STALE'
#: No ``robot_frame`` has been received this launch (bb-calibration-one-attempt
#: § Phase 3, owner 2026-10-19): the robot frame is MEASURED in software from
#: the robot's labelled base markers (``jugglebot.robot_frame``), and every
#: tracker landing, Ball Butler aim point and the Platform offset are
#: transformed through it -- with no frame there is no honest way to say where
#: a world-frame landing sits relative to the cup. Refuses at ANY learner
#: authority (an authority-0 attempt still catches on those landings).
REJECTED_ROBOT_FRAME_UNKNOWN = 'REJECTED_ROBOT_FRAME_UNKNOWN'
#: The running robot frame is still settling after a move (window spread over
#: 5 mm / 0.3 deg, or fewer than 10 fits since lock): an attempt's per-attempt
#: snapshot taken mid-slide would freeze a half-moved frame.  Clears itself
#: ~2 s after the robot is at rest; a false-positive move costs one refusal.
REJECTED_ROBOT_FRAME_SETTLING = 'REJECTED_ROBOT_FRAME_SETTLING'
REJECTED_NOT_LEVELLED = 'REJECTED_NOT_LEVELLED'
#: A FED goal (one that opens with the Ball Butler Feed) refused AT ACCEPT
#: because the orchestrator is not in TRAJECTORY (BUG-113, owner 2026-11-18).
#: Not a ladder row (`precondition_refusals` never returns it): the SAME fact
#: the executor's per-tick `in_trajectory_mode` check ends an attempt on
#: (`ABORTED_MODE_CHANGED`), read once at goal accept by `skill_node`, because
#: a fed attempt that self-ends there raced Ball Butler's announcement.
REJECTED_NOT_TRAJECTORY = 'REJECTED_NOT_TRAJECTORY'
REJECTED_HAND_STALE = 'REJECTED_HAND_STALE'
#: ``REJECTED_HAND_NOT_PARKED`` WAS here and is RETIRED (owner decision,
#: 2026-09-16).  It refused a fresh-origin skill whose hand was off the park
#: band, and the R3 second sitting showed the refusal is the wrong shape for
#: the fact: nine of the ten refusals it produced were FALSE (the bridge's
#: ``pos_cmd`` echo went stale at 0.5639 rev across an ACTIVATE re-park while
#: the encoder read 0.0001), and the one TRUE refusal (hand at 0.5605 rev) was
#: a hand the opening REST could simply have brought home.  The class it stood
#: proxy for -- "the plan's hand seed is not where the hand actually is" -- is
#: now enforced at the SEED, in ``trajectory_node._cycle_start_state``, which
#: reconciles a fresh-origin rest seed against the MEASURED hand instead of
#: refusing; the opening REST then carries the hand to the settle clamp.  See
#: ``logbook/2026-09-16-hand-park-refusal-retired-rest-homes-the-hand.md``.
REJECTED_BALL_UNKNOWN = 'REJECTED_BALL_UNKNOWN'
REJECTED_NO_BALL = 'REJECTED_NO_BALL'
#: ACCEPT-time only (never minted by :func:`precondition_refusals`): a goal
#: whose FIRST skill is the Ball Butler reload catch found the cup observed
#: SEATED -- ``skill_node._start_pattern``'s possession check (owner ask,
#: 2026-10-14), which also uses ``REJECTED_NO_BALL`` / ``REJECTED_BALL_UNKNOWN``
#: at accept.  See ``INVARIANTS.md``.
REJECTED_BALL_IN_HAND = 'REJECTED_BALL_IN_HAND'
#: A site of the pattern is outside the reachable workspace (decision 38 /
#: plan two-ball-oval § 2.6). Raised by the node unit.
REJECTED_SITE_OUTSIDE_WORKSPACE = 'REJECTED_SITE_OUTSIDE_WORKSPACE'
#: Leaving the streaming mode that owns the platform mid-attempt -- the rest
#: tail already streaming is the safe end (``reload_sequencer.py:340-366``'s
#: ``obs.control_mode != RELOAD_CONTROL_MODE`` -> ``self._abort('MODE_CHANGED')``).
ABORTED_MODE_CHANGED = 'ABORTED_MODE_CHANGED'
#: The machine FAULTED (a Hand or leg disarm, a latched guard: the orchestrator
#: published control mode ``ERROR``) while the attempt ran -- BUG-68, 2026-11-06.
#: Distinct from :data:`ABORTED_MODE_CHANGED` (the operator took the platform,
#: no fault) so the log names the true cause.  It also pre-empts a Catch's
#: :data:`MISSED_CATCH` verdict: a window that closed on a faulted machine
#: judges nothing (the 2026-11-05 Hand SPINOUT disarm fell 0.03 s before skill
#: 5's window closed and the attempt read "the Catch produced no ball").  A
#: LABEL only: the stop path is exactly :data:`ABORTED_MODE_CHANGED`'s.
ABORTED_FAULT = 'ABORTED_FAULT'
#: The FIRMWARE refused a streamed hand lane (its ``sched_refused`` counter
#: incremented while the attempt was running) -- fail-closed, 2026-09-18.
#:
#: After a hand-less hold (every attempt END installs one) the can-bridge's hand
#: group sits in ``SCHED_HOLD`` at its last knot and promotes a resumed lane only
#: if the frame at the handover instant is within ``SCHED_RESUME_TOL_POS_HAND_REV``
#: = 0.05 rev of the held state (``leg_interp.cpp:497-520``); otherwise it LATCHES
#: the hold, counts ``sched_refused``, and the guard measures the REFUSED command
#: against the encoder (``leg_interp.cpp:1226-1228``) so the deviation grows with
#: every knot the plan walks on -- MAX_DEVIATION E-STOPPED the machine 0.61 s in on
#: 2026-09-18.  The lane is sized to stay INSIDE that envelope
#: (``schedule.floor_lift_s``); this code is what happens when it is outside it
#: anyway.  The attempt ENDS and the node installs a hold, which is a HAND-LESS
#: plan: no further hand frame, so the refused command stops walking and the
#: deviation stops growing.  At the homing move's own ceiling (2.5 rev/s) the
#: 2.5 rev guard band is ~1 s away, and the counter reaches this code within one
#: 10 Hz ``/link_status`` publish -- so the hold lands with most of the band
#: unspent.
#:
#: ⚠ The name is historical: ``sched_refused`` is ONE counter shared by the leg
#: and hand groups, so this code fires on EITHER lane. R5 sitting 7
#: (2026-10-13, bag ``2026-10-13_00-18-46``) was the LEG group: a ~45 ms Jetson
#: stream stall exhausted both groups' cover mid-throw, the near-still hand
#: resumed inside its 0.05 rev tolerance, the legs (0.4 rev/s against
#: ``SCHED_RESUME_TOL_VEL`` 0.3 rps) were refused and latched until the next
#: disarm/arm edge -- and the hand-less hold then stopped the hand itself.
#: (Was ``HAND_LANE_REFUSED`` until 2026-10-15: the firmware refuses a
#: streamed lane, legs or hand; the string value changed with the name.)
LANE_REFUSED = 'LANE_REFUSED'

#: The D2 closing decay's states (:meth:`SkillExecutor._plan_closing`).
_CLOSING_NONE = 'none'
_CLOSING_WAITING = 'waiting'
_CLOSING_DONE = 'done'
_CLOSING_CANCELLED = 'cancelled'

#: END codes after which the closing decay is NEVER dispatched: the firmware is
#: holding a refused lane (the node's forced hand-less hold is the safe end),
#: or the operator has taken the platform.
CLOSING_EXCLUDED_END_CODES = frozenset(
    {LANE_REFUSED, ABORTED_MODE_CHANGED, ABORTED_FAULT})

#: No evidence the ball left by ``t_release + RELEASE_GRACE_S`` -- the throw
#: produces no learner row (``toss_sequencer.py::_step_throwing``'s
#: ``now >= self._release_deadline`` -> ``self._abort('NO_RELEASE')``).
ABORTED_NO_RELEASE = 'ABORTED_NO_RELEASE'

#: The survivor drop policy (owner decision D3, 2026-09-30, R5 rescope): one
#: ball's release was never confirmed (:data:`ABORTED_NO_RELEASE`'s own
#: deadline) while ANOTHER ball still has a CATCH left in the schedule --
#: rather than end the attempt on the dropped ball, keep catching the
#: survivor: its next CATCH is dispatched WITHOUT the throw it would have
#: carried, then a closing REST at its site
#: (:meth:`SkillExecutor._advance_release_evidence`). This code names that
#: this attempt's clean finish followed a drop, not a fault-free pattern.
DROPPED_SURVIVOR_STOPPED = 'DROPPED_SURVIVOR_STOPPED'

#: A CATCH's own evidence rule (R5 sitting 4, 2026-10-04 evening,
#: ``report_a1.md`` Q3): the ball this CATCH was aimed at never reached the
#: cup -- the possession sensor read EMPTY on every valid sample across the
#: catch's whole evidence window (:meth:`SkillExecutor._advance_catch_
#: evidence`). Distinct from :data:`ABORTED_NO_RELEASE` (a RELEASE never
#: confirmed) and from a normal miss the OUTCOME ladder would score (which
#: needs a release row to exist at all -- a feed catch with no carried
#: release registers none, so a missed feed ran to ``ABORTED_NO_RELEASE``/
#: ``DROPPED_SURVIVOR_STOPPED`` on its carried throw's timeout instead, one
#: full beat later than the cup already knew). Same D3 shape as the release
#: drop: a survivor ball still with a CATCH left keeps being caught (its own
#: undispatched schedule continues, ``attempt_ended`` stays False); no
#: survivor ends the attempt through the normal stop path
#: (``skill_node._maybe_hold_pending_event`` / ``stop_terminals``).
MISSED_CATCH = 'MISSED_CATCH'

#: Seconds a throw's release evidence may lag ``t_release`` before the attempt
#: aborts ``ABORTED_NO_RELEASE``. Restated, not imported, from
#: ``toss_sequencer.TOSS_RELEASE_GRACE_S`` (0.5 s) -- that module dies at R4.
RELEASE_GRACE_S = 0.5

#: How long AFTER a release a possession SEATED reading may still arm
#: :attr:`_PendingOutcome.seated_seen` for THAT release's own confirmation
#: (R5 sitting 4, 2026-10-04 evening, ``report_a1.md`` Q4). A SEATED sample
#: taken later than this can only be another ball's arrival or that ball's
#: own settle chatter -- never evidence this release happened. Measured: a
#: seated ball's raw bit falls 0.045-0.057 s AFTER its release (the cup
#: rim clears before the sensor's own debounce settles), while the other
#: ball's earliest arrival in columns is release + 0.34 s -- so 0.10 s clears
#: the real fall-time with margin and sits a long way inside the other
#: ball's earliest possible seat. Without this gate, a SEATED sample from the
#: NEXT ball's arrival (inside this row's :data:`RELEASE_GRACE_S` window)
#: could falsely confirm a release that never happened (R5 sitting 4,
#: attempts 1/9/10/16/R1: ball A's seat-plus-settle-flicker at the OTHER
#: site falsely confirmed ball B's empty carried throw).
RELEASE_SEAT_EPS_S = 0.10

#: A tracker landing is release evidence only when it comes from a CONVERGED
#: fit (:attr:`Landing.from_fit`) whose touch-down lies within this of the
#: throw's scheduled one (2026-09-29). At the R4 gate sitting a dropped ball
#: bounced beside the cup, the tracker's unfitted estimate of it confirmed the
#: EMPTY throw that followed, and the attempt ran on to two more empty throws.
#: Measured on that sitting's bag (``/throw_announcements`` against
#: ``/balls.landing_from_fit``, scratchpad ``probe_fit_latency.py``,
#: 2026-09-29):
#:
#: * all 106 real releases had a converged fit before landing, and all 11
#:   releases without one were empty throws after drops;
#: * the fit arrives quickly: release -> first fit p50 0.176 s, p95 0.227 s,
#:   max 0.406 s, inside :data:`RELEASE_GRACE_S`;
#: * the quantity THIS tolerance gates: over those releases' 18 219 fit
#:   samples, fitted touch-down minus scheduled is +0.027..+0.066 s (p50
#:   +0.044 s; the plant throws a little high). So 0.2 s is 3x the worst real
#:   case, and far from the next flight, a beat away.
#:
#: The time check keeps a bounce that flies a ballistic arc of its own from
#: converging into evidence.
RELEASE_FIT_TOL_S = 0.2

# ── The MISSED_CATCH evidence rule (R5 sitting 4, 2026-10-04 evening,
# ``report_a1.md`` Q3) ────────────────────────────────────────────────────
#
# A CATCH's own window: [t_open, t_close], armed only when both ends can be
# computed and leave a non-degenerate window; fires :data:`MISSED_CATCH` at
# the first tick >= ``t_close + MISSED_CATCH_DECIDE_LAG_S`` iff the cup never
# read RAW-SEATED anywhere inside the window AND the sensor was demonstrably
# live over it (see :meth:`SkillExecutor._register_catch` /
# :meth:`SkillExecutor._advance_catch_evidence`). Replayed on the 2026-10-04
# sitting (``tools/probes/missed_catch_fixture.py``,
# ``tests/motion/fixtures/missed_catch_20261004.csv``, B1c's raw-bit fix):
# fires 14/14 misses, 0/8 caught feeds over 22 attempts.

#: How long AFTER the latest scheduled release of ANY ball before this
#: catch's landing ``L`` the evidence window opens. A seated ball's raw bit
#: falls 0.045-0.057 s after its OWN release (the same measurement
#: :data:`RELEASE_SEAT_EPS_S` is sized from) -- opening any earlier would
#: read the previous ball still mid-fall-into-the-cup as "not yet seated"
#: evidence for THIS catch, which it is not. The DEBOUNCED ``held`` twin
#: falls later still (~0.14 s after release) and is why :class:`SeatWindow`
#: does not count it: a 0.10 s margin against the RAW fall clears the
#: previous ball; the same margin against the debounced fall would not,
#: and `held` adds no sensitivity a real seat's raw bit hasn't already
#: provided.
MISSED_CATCH_OPEN_AFTER_RELEASE_S = 0.10

#: How long after a carried release ``R`` (this CATCH's own ``then_throw``)
#: the window closes, when one exists. Margin: the latest observed seat on a
#: catch carrying a throw was ``R + 0.028`` s (n=11, real feed catches) --
#: 92 ms (R + 0.12) - (R + 0.028) inside this close.
MISSED_CATCH_CLOSE_AFTER_RELEASE_S = 0.12

#: How long after the scheduled landing ``L`` the window closes when this
#: CATCH carries no throw (a plain, final catch). Margin: the latest
#: observed seat on a plain catch was ``L + 0.358`` s -- 142 ms inside this
#: close.
MISSED_CATCH_CLOSE_AFTER_LANDING_S = 0.50

#: The window's close is pulled back to sit this far before the OTHER ball's
#: next scheduled landing (whichever comes first), so the window never reads
#: the neighbour's own arrival as this catch's evidence -- on columns this
#: caps the close at ``L + 0.38`` (a 0.579 s beat, so the neighbour lands at
#: ``L + 0.48``).
MISSED_CATCH_OTHER_LANDING_GUARD_S = 0.10

#: Seconds after ``t_close`` the rule actually fires -- one orchestrator
#: tick of slack so the window's own last sample has definitely arrived
#: before the verdict is taken.
MISSED_CATCH_DECIDE_LAG_S = 0.03

#: The sensor must have reported at least this fraction of the samples a
#: live 100 Hz feed would produce over the window's span, or the window's
#: evidence is BLIND (no verdict either way) rather than a miss.
MISSED_CATCH_MIN_VALID_FRAC = 0.8

#: The largest gap (s) between consecutive valid samples the window may
#: contain and still count as live. Matches the hand-telemetry staleness
#: family already used elsewhere in this plan arc (0.05 s).
MISSED_CATCH_MAX_GAP_S = 0.05

#: The Cup sensor's own read rate (Hz): the bridge polls the Hand's
#: ball-in-cup sensor every 20 ms, and ``/hand_telemetry`` (100 Hz) carries
#: each read about twice (``ball_held_stamp`` names the read).  BUG-183: the
#: telemetry-count liveness above compares MESSAGES against a 100 Hz feed, so
#: a lossy or bunched telemetry stream read NOT LIVE over a window the sensor
#: itself had read at 90 % of its polls -- the lost Ball 1 Catch of
#: 2026-12-10 18:06:32 (47 messages of ~60 expected, 27 distinct reads of 30,
#: every one EMPTY) got no verdict and the next Throw left an empty Cup.
#: :func:`seat_window_live` therefore also accepts a window on the sensor's
#: OWN reads, against this rate and the same :data:`MISSED_CATCH_MIN_VALID_FRAC`.
CUP_SENSOR_READ_HZ = 50.0

#: The largest gap (s) between consecutive DISTINCT Cup-sensor reads
#: (``ball_held_stamp``) a window may contain and still be LIVE on the read
#: count (BUG-183).  Reads come every 20 ms, so 0.05 s admits one lost poll
#: in a row (a 40 ms gap) and refuses two (60 ms): a raw-SEATED run of two
#: or more consecutive polls cannot then fall entirely inside a gap.
#: OWNER DECISION (2026-12-10, default as recommended): 0.07 would admit two
#: lost polls and give a verdict on 3 more of the 12 empty, NOT-LIVE windows
#: of the 2026-12-09/10 bags, at the price of a two-poll SEATED run becoming
#: hideable (9 held windows of the 18:58 bag of 2026-12-09 had two or fewer
#: SEATED reads).
MISSED_CATCH_MAX_READ_GAP_S = 0.05

#: A :data:`MISSED_CATCH` end is PROVISIONAL for this long (BUG-68): a fault
#: that reaches the executor just after the verdict re-labels the end
#: :data:`ABORTED_FAULT`.  The fault is seen only through ``trajectory/status``
#: (5 Hz) -- bag 2026-11-05_22-46-00: Hand disarm 503.683, orchestrator FAULT
#: 503.750, first status carrying mode ERROR 503.894, i.e. 0.211 s after the
#: disarm and 0.127 s AFTER the verdict at 503.767.  Worst case after a fault
#: is the orchestrator's 0.07 s detection plus one 0.2 s status period; the
#: 0.4 s keeps ~0.1 s of margin over that (and over the 25 ms tick).
MISSED_CATCH_FAULT_SETTLE_S = 0.4

#: How long AFTER this ball's next scheduled release ``R`` a SEATED sample
#: still counts as this row's catch -- the same bound the MISSED_CATCH rule
#: closes its own window at (:data:`MISSED_CATCH_CLOSE_AFTER_RELEASE_S`),
#: imported rather than restated so the two verdicts taken on one cup sensor
#: can never disagree about the same samples.
#:
#: **Why the ``caught`` window had to reach past the release at all** (R5
#: sitting 6, 2026-10-06, catch high at 930 mm): the cup sensor does not read
#: SEATED when the ball lands -- the cup is descending at ~0.5 g and the ball
#: rides down under a fraction of its own weight -- but when the hand bottoms
#: out and REVERSES into the next stroke, which with the catch at 930 mm
#: (237 mm of with-ball stroke, ``sites.CATCH_CUP_Z_MM``) is +0.23 .. +0.29 s
#: after the scheduled landing against a re-release at +0.27 s. The old close
#: at ``R - 0.010`` plus one 40 Hz tick of sampling phase scored three of
#: five chained catches MISSED although every one of them was in the cup and
#: was re-thrown (bag ``2026-10-06_20-19-40``: raw-bit edges at +0.227,
#: +0.230, +0.234, +0.242, +0.255, +0.288 s; the executor's own latch 1-31 ms
#: inside the close on the ones it caught). Sitting 4's rule had already
#: measured the latest seat on a chained catch at ``R + 0.028`` s (n=11) and
#: chosen ``R + 0.12``; this row now closes its SEATED evidence there too.
#: Safe past the release because a SEATED sample there can only be THIS ball
#: (still in, or just leaving, the cup -- the raw bit lags a departing ball):
#: a ball that was never caught leaves the cup empty through the whole
#: interval, and the OTHER ball's arrival is kept out by the same
#: :data:`MISSED_CATCH_OTHER_LANDING_GUARD_S` the miss rule uses. The TRACKER
#: bound (:data:`OUTCOME_NEXT_RELEASE_EPS_S`) is unchanged: after the release
#: the track is the next flight's, and that freeze answers a different
#: question (which estimate is this flight's) from this one (did the cup hold
#: the ball before it left).
SEAT_AFTER_RELEASE_S = MISSED_CATCH_CLOSE_AFTER_RELEASE_S

#: The stop REST's first choice (:meth:`SkillExecutor.stop_terminals`) is at
#: rest this long BEFORE the next pending release -- two knots, so the REST's
#: own event precedes the release and ``_snap_to_release`` has nothing to snap
#: the splice to: the throw never runs.
#:
#: It must also keep the splice clear of the release's PRE-RELEASE hold band
#: (``unified_cycle`` refuses a splice in the last ``PRE_RELEASE_HOLD_S`` before
#: a release). 'before' is offered only when ``LEAD_S + MIN_WINDOW_S`` plus this
#: margin fit ahead of the release, and the splice lands at most ``LEAD_KNOTS +
#: 1`` knots past now, so it clears the band when ``MIN_WINDOW_KNOTS`` plus
#: this margin in knots is at least the hold's knots + 2. That is exactly 6 = 6
#: at the defaults, pinned by
#: ``test_the_before_stop_splice_clears_the_pre_release_hold_band``. A longer
#: live ``pre_release_hold_s`` can refuse 'before' near that edge, and the stop
#: then takes the 'after' REST.
STOP_BEFORE_MARGIN_S = 0.05

#: Why :meth:`SkillExecutor.stop_terminals` offers no 'before' REST: the next
#: pending release is a CARRIED fold's (the fixed-role oval), and a Stop
#: pressed mid-carry lets the throw complete rather than freezing a loaded cup
#: partway through the carry (owner 2026-10-18, plan two-ball-oval decision
#: 51). Held in :attr:`SkillExecutor.stop_before_declined`.
STOP_BEFORE_CARRIED = 'STOP-BEFORE-CARRIED'
#: The stop REST's second choice: at rest this long AFTER the next pending
#: release. Its splice snaps to that release and is seeded post-release (the
#: cup is empty by then), so the throw runs but nothing after it does.
#: Probe (2026-09-29, scratchpad ``probe_stop_rest.py``, the real planner at
#: the R4 limits, a 250 mm hop and a self-toss chain, 7 releases per cell):
#: this REST installed 7/7 at every instant tried, the 'before' one 7/7 when
#: asked 0.50-0.60 s after the previous release (the hop refuses it at 0.45 s,
#: still mid-traverse, and at 0.65 s, the window too short).
STOP_AFTER_S = 0.6

#: Seconds a tracker landing for an EXTERNALLY announced ball (a CATCH whose
#: ``Skill.landing_prior`` is Ball Butler's own announcement, R4's reload) may
#: disagree with the announced landing instant and still be trusted to aim or
#: re-aim the catch. MEASURED 2026-09-23 (``sim/skills_gate.py --reload``, seed
#: 0, under the live ``AIM_TRACKER`` default): the tracker's immature fit of a
#: long externally-thrown flight aimed the reload CATCH at x = 306 078 mm; the
#: lateral clamp (:meth:`SkillExecutor._clamp_lateral_to_schedule`) bounds the
#: POSITION around the prior but nothing bounded the TIME, and a fit half a
#: second off moves the whole window. Ball Butler's announced instant is the
#: fact the FSM's reload catches were timed on for two months (its `throw_time`
#: + solver ToF); a fit outside this band is the fit's error, not the
#: announcement's, and is ignored -- inside it the fit refines the catch exactly
#: as for a ball this schedule threw. 0.15 s is one hand-stroke duration: a
#: catch moved further than that is a different catch, not a refinement.
EXTERNAL_LANDING_TIME_BAND_S = 0.15

# ── The two-ball association contract, executor half (2026-10-04) ────────────
#
# INVARIANT: a tracker estimate is used for a release -- to aim or re-aim its
# catch, as its release evidence, or as its OUTCOME row -- only if it can be
# THAT release's flight; when the wanted ball has no valid estimate the catch
# keeps the schedule. The identity itself is enforced upstream, exactly, by
# the correlator (`ball_possession.advance_correlation`, keyed on the
# announcement's (source, throw_time)); this is the PHYSICAL cross-check every
# tracker read passes through, one rule (:func:`tracked_landing_refusal`) at
# the executor's two read points (:meth:`SkillExecutor._valid_tracked_landing`
# for a catch, :meth:`SkillExecutor._release_landing` for a release).
#
# Why a time band discriminates: on a two-ball pattern the OTHER ball lands
# one beat (``Schedule.beat_s``, 0.579 s on columns) from this one, and on
# 2026-10-02 every mis-associated estimate sat exactly there (skill 3 aimed at
# A's landing: WINDOW_TOO_SHORT -0.228 s; the throw-2/3 OUTCOME rows "release
# -556..-584 ms"). A genuine estimate sits within the release lag
# (0.019-0.137 s) plus apex scatter (~0.02 s) of its schedule. So the band is
# a third of the beat (:func:`tracked_landing_band_s`): under half the
# spacing to the neighbouring landing, on any pattern -- 0.193 s on columns.
#
# NO 0.2 s ceiling on the identity band, deliberately: on columns a third of
# the beat is already below it, and on a one-ball pattern (no neighbouring
# ball) a ceiling would buy no identity discrimination while refusing a
# GENUINE flight the plant mis-throws by more than 0.2 s -- the measured
# 2026-09-16 plant flew 1.238x the commanded flight (+0.204 s at 0.857 s),
# and that row is exactly what the learner exists to absorb
# (`test_a_plant_throwing_25_percent_fast_is_still_IN_band`). The release
# EVIDENCE keeps its own pre-existing :data:`RELEASE_FIT_TOL_S` cap on top:
# that one is about a bounce's ballistic arc, not identity.

#: The landing-time band (s) for a schedule that carries no beat (a REST-only
#: or hand-built schedule): :data:`RELEASE_FIT_TOL_S`'s measured provenance
#: (fitted touch-down minus scheduled +0.027..+0.066 s over 18 219 samples,
#: 2026-09-29), clearing the worst measured release lag (0.137 s).
TRACKED_LANDING_TIME_BAND_S = RELEASE_FIT_TOL_S

#: Lateral identity bound (mm, per axis) on a tracker landing against the
#: schedule's landing for the same release. Not the platform's lateral
#: AUTHORITY (:attr:`SkillExecutor.lateral_authority_m`, 30 mm live since 2026-11-02, BUG-52), which
#: decides how far a VALID estimate may move the catch: this decides whether
#: the estimate is about this ball at all. Our own throws' lateral bias is
#: +0.05..+0.12 m (:meth:`SkillExecutor._clamp_lateral_to_schedule`), Ball
#: Butler's feed arrived 80 mm off its aim on 2026-10-02; an estimate further
#: off than 200 mm is a different object (that day's -830.8 mm was the feed
#: ball's post-catch Kalman read for our own launch) and is refused WHOLE --
#: time included -- so the clamp never keeps the time of a position it would
#: have had to throw away.
TRACKED_LANDING_LATERAL_IDENTITY_MM = 200.0

def tracked_landing_band_s(beat_s: Optional[float]) -> float:
    """The landing-time band (s) for a schedule with release spacing
    ``beat_s`` (``Schedule.beat_s``: release to release of ANY ball, 0.579 s
    on columns): ``beat_s / 3``, which keeps the band under half the spacing
    to the neighbouring ball's landing with margin. A missing or
    non-positive beat falls back to :data:`TRACKED_LANDING_TIME_BAND_S`."""
    if beat_s is None or not math.isfinite(float(beat_s)) or float(beat_s) <= 0.0:
        return TRACKED_LANDING_TIME_BAND_S
    return float(beat_s) / 3.0


def tracked_landing_refusal(landing: 'Landing', t_land_scheduled_s: float,
                            scheduled_xy_mm, band_s: float) -> Optional[str]:
    """Why ``landing`` cannot be the flight whose scheduled landing is
    ``(scheduled_xy_mm, t_land_scheduled_s)``, or ``None`` if it can. Pure.

    THE rule of the association contract's executor half (comment block
    above): refused when its landing instant is more than ``band_s`` from the
    scheduled one, or (``scheduled_xy_mm`` given) its xy is more than
    :data:`TRACKED_LANDING_LATERAL_IDENTITY_MM` off on either axis."""
    kind = 'fitted' if bool(getattr(landing, 'from_fit', False)) else 'unfitted'
    dt = float(landing.t_land_abs_s) - float(t_land_scheduled_s)
    if not abs(dt) <= float(band_s):
        return ('%s landing %+.3f s from the scheduled (band +-%.3f s)'
                % (kind, dt, float(band_s)))
    if scheduled_xy_mm is not None:
        off = (np.asarray(landing.pos_mm, dtype=float)[:2]
               - np.asarray(scheduled_xy_mm, dtype=float)[:2])
        axis = int(np.argmax(np.abs(off)))
        if not abs(float(off[axis])) <= TRACKED_LANDING_LATERAL_IDENTITY_MM:
            return ('%s landing %+.1f mm in %s from the scheduled site '
                    '(identity bound %.0f mm)'
                    % (kind, float(off[axis]), 'xy'[axis],
                       TRACKED_LANDING_LATERAL_IDENTITY_MM))
    return None


@dataclasses.dataclass(frozen=True)
class Observations:
    """Everything the R3 precondition ladder asks of the machine at one tick.

    Supplied by an observer callable the ROS shell wires up (a later unit),
    so the same ladder runs unchanged in the sim gate and on the robot --
    plan § 0's "the same orchestrator code drives the MuJoCo plant and the
    robot". Each field is one row of ``INVARIANTS.md`` § 8:

    * ``mocap_fresh`` -- ``REJECTED_MOCAP_STALE``.
    * ``robot_frame_known`` -- a ``robot_frame`` message has been received
      this launch (sticky: never cleared once known; age is a WARN in the
      node, not a refusal) -- :data:`REJECTED_ROBOT_FRAME_UNKNOWN`.  Defaults
      True so a caller with no QTM at all (the MuJoCo sim gate, where world
      IS the robot frame by construction) keeps its behaviour; the ROS shell
      (``skill_node._observations``) always supplies it.
    * ``robot_frame_settled`` -- ``mocap/status`` ``robot_frame_settled``
      is not '0' (the running frame is not mid-move) --
      :data:`REJECTED_ROBOT_FRAME_SETTLING`.  Defaults True (no mocap/status
      ever received must not refuse forever).
    * ``hand_fresh`` -- ``REJECTED_HAND_STALE``.
    * ``levelled`` -- ``trajectory_node``'s ``gravity_correction_loaded`` on a
      fresh status (C-LEVEL-1.O) -- ``REJECTED_NOT_LEVELLED``.
    * ``ball_evidence`` -- one of :data:`bp.EVIDENCE_SEATED` /
      :data:`bp.EVIDENCE_EMPTY` / :data:`bp.EVIDENCE_UNKNOWN` -- launch-only
      ``REJECTED_BALL_UNKNOWN`` / ``REJECTED_NO_BALL``.  (The goal-ACCEPT
      mirror, ``skill_node._start_pattern``, reads the same debounced
      evidence and adds :data:`REJECTED_BALL_IN_HAND` for an attempt that
      opens with the reload catch; this ladder is the second line.)
    * ``in_trajectory_mode`` -- checked every tick while an attempt runs, not
      only at dispatch -- ``ABORTED_MODE_CHANGED``.
    * ``hand_lane_refused`` -- likewise every tick, never at dispatch alone:
      the firmware's ``sched_refused`` counter has moved since this attempt
      started (``teensy_bridge_node`` publishes it on ``/link_status``) --
      :data:`LANE_REFUSED`.  Defaults False, so a caller that cannot
      observe the counter keeps the pre-2026-09-18 behaviour exactly.
    * ``machine_fault`` -- a FRESH ``trajectory/status`` carries control mode
      ``ERROR`` (the orchestrator's FAULT: a Hand/leg disarm or a latched
      guard on a real ODrive error) -- :data:`ABORTED_FAULT`, checked before
      ``in_trajectory_mode`` so the end names the fault, not the mode change
      it causes.  Defaults False (every other caller is unchanged).
    * ``guard_latched`` -- the Teensy guard is latched (a fresh ``/link_status``
      ``fault_state`` not NONE/UNKNOWN), which a GUARD-ONLY fault shows while
      the status keeps its streaming mode.  Ends :data:`ABORTED_FAULT` but is
      checked LAST in :meth:`SkillExecutor.tick`, after ``hand_lane_refused``:
      a latch must never pre-empt :data:`LANE_REFUSED`, whose forced hold is
      what stops the plan walking into the guard.  Defaults False.
    * ``guard_fault`` -- the ``/link_status`` ``fault_state`` word behind
      ``guard_latched`` ('' when the caller does not pass it).  Wording only
      (:func:`guard_latch_text`): ``RECOVERING`` is the HOST's word for a
      Hand-jam recovery or a guard-recovery park
      (``teensy_bridge_node._published_fault_state``), not a firmware latch.
    * ``plan_superseded`` -- the streaming plan is no longer a skill plan:
      ``go_home`` / ``go_to_pose`` / ``hold`` install a NON-cycle plan and,
      unlike a disarm, leave the control mode at TRAJECTORY, so
      ``in_trajectory_mode`` cannot see them.  Read ONLY by the closing
      decay's wait (:meth:`SkillExecutor._advance_closing`), which drops
      itself on it -- a decay planned from the pose the operator just sent
      the platform to, back to the feed site, would be an unrequested
      move.  Defaults False (a caller that cannot observe it never cancels
      the wait on it).
    """

    mocap_fresh: bool
    hand_fresh: bool
    levelled: bool
    ball_evidence: str
    in_trajectory_mode: bool
    hand_lane_refused: bool = False
    machine_fault: bool = False
    guard_latched: bool = False
    guard_fault: str = ''
    robot_frame_known: bool = True
    robot_frame_settled: bool = True
    plan_superseded: bool = False


_HOST_RECOVERY_TEXT = ('a host recovery is in progress (Hand jam or '
                       'guard-recovery park, fault_state RECOVERING), no '
                       'firmware Guard latch')


def guard_latch_text(obs: Observations) -> str:
    """Words for the ``guard_latched`` signal.  Text only: ``RECOVERING`` is
    the bridge's host word (a Hand jam or a guard-recovery park on a firmware
    that reads NONE), so it is never called a Guard latch."""
    if obs.guard_fault == 'RECOVERING':
        return _HOST_RECOVERY_TEXT
    return 'the Teensy guard latched (fault_state)'


def fault_cause(obs: Observations) -> str:
    """Which signal says the machine faulted (BUG-68), for the log lines."""
    if obs.machine_fault and obs.guard_latched:
        if obs.guard_fault == 'RECOVERING':
            return 'control mode ERROR and ' + _HOST_RECOVERY_TEXT
        return 'control mode ERROR and the Teensy guard latched'
    if obs.guard_latched:
        return guard_latch_text(obs)
    return 'control mode ERROR'


def precondition_refusals(obs: Observations, *, launch: bool,
                          skip_mocap: bool = False) -> List[str]:
    """Every PORT@R3 row this dispatch must refuse on -- ALL of them, not just
    the first, so a rehearsal driver reports every refusal in one pass rather
    than one at a time across repeated dry runs (Workflow Rules: "make gates
    report every refusal at once").

    Order is the FSM's dependency order (``toss_sequencer.py::_step_checking``):
    mocap before levelled (an un-levelled reading off a stale graph is not a
    geometry fact yet), levelled before the hand chain, hand freshness before
    the hand-parked band. ``launch`` is True only for a fresh-origin THROW --
    the schedule's own opening self-toss, planned from rest, where a stale
    hand-parked band or an unread ball sensor would seed the segment from a
    state nobody has confirmed.

    **There is NO hand-POSITION row here (RETIRED 2026-09-16).** One used to
    fire on any fresh-origin install whose hand had left the park band; it is
    gone, along with the ``fresh_origin`` argument that gated it, because a
    refusal is the wrong answer to the fact.  A hand that is not at park is now
    simply CARRIED there: the seed a fresh-origin window is planned from is
    reconciled against the MEASURED hand in
    ``trajectory_node._cycle_start_state``, and the schedule's opening REST
    (``schedule.FLOOR_LIFT_S``, 1.5 s) moves the hand from wherever it truly is
    to the settle clamp.  MEASURED (2026-09-16, probe, sitting limits
    300/5000/200000 mm + hand 3500 rev/s^2): that REST plans CLEAN from every
    hand seed in the stroke -- 0.0001 rev (0.31 rev/s peak) through 9.9 rev
    (9.76 rev/s), three orders under the 200 rev/s session ceiling -- so there
    is no seed the lift cannot absorb and nothing left for a refusal to
    protect.  The hand FRESHNESS row stays: a seed reconciled against a stale
    encoder would be the same defect one level down.

    A REST still runs this ladder ONLY at a fresh origin (see
    :meth:`SkillExecutor._dispatch`): the schedule's CLOSING REST splices onto
    the live plan the same way a CATCH does and needs none of these facts.
    ``skip_mocap`` drops ``REJECTED_MOCAP_STALE`` for a REST specifically: a
    REST does not aim, so a stale mocap graph is not a fact it needs; it drops
    ``REJECTED_ROBOT_FRAME_UNKNOWN`` and ``REJECTED_ROBOT_FRAME_SETTLING`` for
    the same reason (the robot frame only transforms aims and landings).
    """
    codes = []
    if not skip_mocap and not obs.mocap_fresh:
        codes.append(REJECTED_MOCAP_STALE)
    if not skip_mocap and not obs.robot_frame_known:
        codes.append(REJECTED_ROBOT_FRAME_UNKNOWN)
    if not skip_mocap and not obs.robot_frame_settled:
        codes.append(REJECTED_ROBOT_FRAME_SETTLING)
    if not obs.levelled:
        codes.append(REJECTED_NOT_LEVELLED)
    if not obs.hand_fresh:
        codes.append(REJECTED_HAND_STALE)
    if launch:
        if obs.ball_evidence == bp.EVIDENCE_UNKNOWN:
            codes.append(REJECTED_BALL_UNKNOWN)
        elif obs.ball_evidence != bp.EVIDENCE_SEATED:
            codes.append(REJECTED_NO_BALL)
    return codes


class _NoAdmissibleCommand(Exception):
    """Raised by :meth:`SkillExecutor._command_u` when no safe command exists
    for a throw -- the learner's fit diverging to a non-finite command, or the
    online check refusing both the candidate and the model command. Caught by :meth:`SkillExecutor._dispatch` and turned
    into a :data:`NO_ADMISSIBLE_COMMAND` refusal; never escapes this module."""


@dataclasses.dataclass(frozen=True)
class _EarlyCommand:
    """One CATCH-with-throw's EARLY resolution
    (:meth:`SkillExecutor._early_command`), held until its dispatch.

    ``skill`` is the schedule entry it was computed for (compared by
    identity at the dispatch: a survivor-tail cut renumbers the
    undispatched tail, and an entry must never reach another skill).
    ``u_cand`` is the Learner's CANDIDATE at the early instant (``None``
    when the Learner refused it there) -- the dispatch compares candidate
    against candidate, never against the resolved command. Exactly one of
    ``resolution`` (``admissible.Resolution``) and ``refusal`` is set when
    ``u_cand`` is."""

    skill: Skill
    t_check_s: float
    u_cand: Optional[Tuple[np.ndarray, float]]
    resolution: Optional['adm.Resolution'] = None
    refusal: Optional[_NoAdmissibleCommand] = None


#: The release-to-catch RISE (m), signed: positive when the catch plane sits
#: above the release plane. Fed to :func:`schedule.apex_from_crossing` so
#: :func:`_observed_apex_m` reads the SAME physical quantity the command is
#: at any plane offset — see that function's docstring (R5 sitting 6,
#: 2026-10-05: CATCH HIGH moved ``CATCH_CUP_Z_MM`` off ``RELEASE_CUP_Z_MM``
#: by +70 mm instead of -30 mm, which would otherwise have shifted every
#: learned apex by ~50 mm with no change in actual throw accuracy).
_CATCH_RISE_M = (CATCH_CUP_Z_MM - RELEASE_CUP_Z_MM) / 1000.0


def _observed_apex_m(landing: 'Landing') -> float:
    """The apex (m, release-relative) a landing estimate implies —
    ``schedule.apex_from_crossing`` on its vertical arrival speed and
    :data:`_CATCH_RISE_M`, converted from the mm/s this layer's
    :class:`Landing` carries.

    This is the learner's OUTCOME (2026-09-18): the same physical quantity
    the command is, read off the tracker's converged parabola, so neither the
    release instant nor the filter's lag can bias it. Using the rise-aware
    function (rather than ``apex_from_vz`` directly on the crossing speed)
    is what keeps that quantity invariant to the release/catch plane offset
    too (R5 sitting 6, 2026-10-05) — a perfect plant reads ``y == u`` at ANY
    plane offset, not only the historical -30 mm one.

    A crossing ``apex_from_crossing`` refuses (not descending, non-finite)
    returns NaN instead of raising: this runs inside the tick, and
    ``memory.apex_in_band`` already rejects a non-finite apex, so an
    impossible estimate is refused as "not this throw's flight" like any other
    out-of-band one. (``apex_from_vz``'s ``abs()`` used to admit it silently.)"""
    try:
        return sch.apex_from_crossing(
            float(np.asarray(landing.vel_mm_s, dtype=float)[2]) / 1000.0,
            _CATCH_RISE_M)
    except ValueError:
        return float('nan')


@dataclasses.dataclass
class Landing:
    """One tracked ball arrival, on the executor's wall clock.

    ``from_fit`` says the estimate came from the tracker's CONVERGED
    gravity-fixed batch fit (``tracking/flight_fit.py``) rather than the
    Kalman extrapolation fallback. Only a fitted landing may become a learner
    row (:meth:`SkillExecutor._consider_landing`): 16 of the 22 rows written
    on 2026-09-17 had no converged fit, and the filter's crossing runs
    0.06-0.20 s late and grows later through the descent. The catch AIM path
    still uses an unfitted landing -- a rough aim beats no aim.
    """

    pos_mm: np.ndarray
    vel_mm_s: np.ndarray
    t_land_abs_s: float
    from_fit: bool = False


@dataclasses.dataclass
class _PendingOutcome:
    """One released ball's outcome, still waiting to finalise (plan § 2.5/2.7).

    Registered at the RELEASING skill's first (and only) successful dispatch
    -- a THROW, or a CATCH carrying a ``then_throw`` -- and finalised
    :data:`CAUGHT_WINDOW_S` after the landing, whether or not the attempt is
    still running by then (a refused later skill still leaves an observable
    flight in progress).

    **The verdict is taken over a window around the OBSERVED landing, not as a
    point sample after the scheduled one** (2026-09-16, the R3 apex-ladder
    sitting).  The plant throws ~8 % fast, so the observed crossing ran -13 ..
    +196 ms against the scheduled one, and the possession sensor then debounces:
    sampling the observer ONCE at ``t_land_scheduled + 0.15 s`` read the cup
    BEFORE the ball had settled and scored 4 of 5 real catches as misses.  So
    :attr:`caught_seen` LATCHES on any SEATED reading taken inside
    ``[min(t_land_scheduled, t_land_obs) - CAUGHT_LEAD_S, finalise_at]``, where
    ``finalise_at`` follows the observed landing (bounded by
    :data:`CAUGHT_LAND_DEFER_CAP_S`, so a diverged tracker estimate cannot hold
    the row open forever) -- see :meth:`SkillExecutor._outcome_window`.  The
    latch is one-way for the same reason ``best_landing`` is: one good sample
    stands even if a later tick goes blind, and the ball leaving again for its
    NEXT throw must not retract a catch that happened.

    **``best_landing`` is FROZEN at this ball's next release** (the crossing,
    2026-09-16 to 2026-09-20): it is the LAST fitted estimate served for this
    flight before the ball leaves the cup again, the fit's own parabola
    whether read before or after the landing -- see
    :meth:`SkillExecutor._consider_landing`. The window itself closes
    :data:`SEAT_AFTER_RELEASE_S` past this ball's NEXT scheduled release
    (:attr:`t_seat_close_s`; it closed just BEFORE the release until
    2026-10-06), and a finalised row whose observed apex is not within
    ``memory.APEX_RATIO_BAND`` of the commanded one is DROPPED.

    ``release_confirmed`` is the R3 ladder's own bookkeeping (plan § carried
    R3 note / ``ABORTED_NO_RELEASE``): confirmed only by evidence AT OR AFTER
    :attr:`t_release_s` -- a possession EMPTY reading that follows a SEATED
    reading (:attr:`seated_seen`, itself ARMED only by a SEATED sample taken
    at or before ``t_release_s + RELEASE_SEAT_EPS_S`` -- R5 sitting 4,
    2026-10-04 evening, ``report_a1.md`` Q4: a SEATED sample seen at or
    after release) seen at or after release, or a tracker landing whose
    ``t_land_abs_s`` is itself after release -- checked every tick from
    registration until :data:`RELEASE_GRACE_S` past release has elapsed
    with no evidence found -- see :meth:`SkillExecutor.
    _advance_release_evidence`. This is deliberately blind to evidence from
    BEFORE the release instant: a carried throw (a CATCH with a
    ``then_throw``) is registered at the catch's dispatch, up to a beat
    ahead of its own release, while the cup is still carrying the PREVIOUS
    ball -- an EMPTY reading or tracker landing from that earlier flight must
    never confirm THIS row's release. Unconfirmed past the deadline drops
    this row: no evidence the ball left means no learner row, whether or not
    anything else ends the attempt first.

    ``seated_seen``'s own epsilon (:data:`RELEASE_SEAT_EPS_S`) keeps a
    SEATED sample that first appears AFTER that window from arming this
    row at all: that sample can only be another ball's arrival at the
    OTHER site or that ball's own settle chatter, which must never stand in
    for THIS release's own seat (sitting 4 attempts 1/9/10/16/R1: ball A's
    seat-plus-flicker falsely confirmed ball B's empty carried throw,
    report_a1.md Q1/Q4).
    """

    ball_id: int
    x: np.ndarray
    u: np.ndarray
    t_release_s: float
    t_land_scheduled_s: float
    target_xy_mm: np.ndarray
    best_landing: Optional[Landing] = None
    #: ``t_land_abs_s - t_sample`` of :attr:`best_landing` -- how far ahead of
    #: its OWN predicted crossing the accepted estimate was taken. Recorded
    #: for diagnosis (a row whose landing was seen from far away is a weaker
    #: row); it does NOT gate acceptance -- see
    #: :meth:`SkillExecutor._consider_landing` on why preferring the smallest
    #: lead was tried and rejected.
    best_lead_s: Optional[float] = None
    #: The implied apex (m) of the last estimate REFUSED, and how many were
    #: refused -- carried only so a dropped row can name its reason
    #: (``no row: observed apex ...``).
    rejected_apex_m: Optional[float] = None
    #: Why that estimate was refused, as the phrase the dropped row prints.
    rejected_reason: str = ''
    n_rejected: int = 0
    #: This ball's NEXT scheduled release instant, or ``None`` when the
    #: schedule never throws it again. Filled at registration from the
    #: schedule (:func:`_next_release`) so :meth:`SkillExecutor.
    #: _outcome_window` stays a pure function of the row, and bounds
    #: ``finalise_at`` by :data:`OUTCOME_NEXT_RELEASE_EPS_S`.
    t_next_release_s: Optional[float] = None
    #: The instant past which a SEATED sample no longer counts as THIS row's
    #: catch, on a chained catch: :attr:`t_next_release_s` +
    #: :data:`SEAT_AFTER_RELEASE_S`, pulled back
    #: :data:`MISSED_CATCH_OTHER_LANDING_GUARD_S` before the OTHER ball's
    #: next scheduled landing (the cup sensor is blind to ``ball_id``).
    #: ``None`` when the schedule never throws this ball again -- the window
    #: then runs :data:`CAUGHT_WINDOW_S` past the landing anchor as before.
    #: Filled at registration (:func:`_seat_close`) so
    #: :meth:`SkillExecutor._outcome_window` stays a pure function of the row.
    t_seat_close_s: Optional[float] = None
    release_confirmed: bool = False
    #: Wording only (2026-12-06, INVARIANTS.md § 8 ``ABORTED_NO_RELEASE``):
    #: the largest-axis offset (mm) of the latest CONVERGED fit the identity
    #: bound refused at the release evidence, whose landing instant was inside
    #: the release band -- a ball that left the Hand wild.  Confirms nothing;
    #: read only by the end text of :meth:`_advance_release_evidence`.
    wild_off_mm: Optional[float] = None
    seated_seen: bool = False
    #: Latched True by :meth:`SkillExecutor._advance_outcomes` on the first
    #: SEATED reading inside this row's verdict window -- the ``caught`` field
    #: of the :class:`~jugglebot.motion.skills.memory.Experience`.  Distinct
    #: from :attr:`seated_seen`, which is the RELEASE ladder's bookkeeping and
    #: is cleared by an EMPTY reading before the release.
    caught_seen: bool = False
    #: The tick on which :attr:`caught_seen` latched -- the first SEATED
    #: reading inside the window.  Reported (never learned) as the CONTACT
    #: PHASE ``seat - scheduled landing`` on the OUTCOME line: on 2026-09-17
    #: (apex 0.6 m) it separated the operator's verdicts exactly -- +0.10 s
    #: on all four smooth catches (ball met at the bottom of the dive),
    #: +0.02 s (met at the top, then the cup dived away) and +0.34 s (the
    #: bounce re-seating) on the ones that bounced twice.
    t_seat_s: Optional[float] = None
    #: 1-based release order within the attempt (of
    #: :attr:`SkillExecutor.n_throws`) — the operator's ``throw 3/5``.
    throw_no: int = 0
    #: The height (mm) the release is commanded at — the site's throw
    #: height, which a carried throw's release keeps too
    #: (:meth:`SkillExecutor._release_pos_mm`) — for the ``release`` timing.
    release_z_mm: float = RELEASE_CUP_Z_MM
    #: The CATCH that meets this flight: its latest aim (wall clock), its
    #: schedule index, the re-aims it accepted, and the code of the re-aim it
    #: had refused. For the operator's throw line only (:mod:`report`) —
    #: none of them reaches the learner row.
    t_catch_aim_s: Optional[float] = None
    catch_idx: int = -1
    reaims: int = 0
    reaim_refused: str = ''
    #: Code of the refused learned-prior dispatch this catch fell back from
    #: (dispatched at y_d instead); '' when it never fell back.
    aim_fallback: str = ''
    #: The columns Stop's cross-site last throw (owner decision D2,
    #: 2026-09-30, R5 rescope, E1') — read straight off
    #: :attr:`~jugglebot.motion.skills.schedule.Skill.shadow_landing` /
    #: :attr:`~jugglebot.motion.skills.schedule.ThenThrow.shadow_landing` at
    #: registration (:meth:`SkillExecutor._register_outcome`), never
    #: inferred from schedule shape (plan § 0: one data structure, no second
    #: copy of the same fact). This ball lands on the ball ALREADY held at
    #: the other site, so the possession sensor reading SEATED throughout is
    #: evidence about THAT ball, not this one — must not verdict this row
    #: caught, and must not reach the learner's memory. See
    #: :meth:`SkillExecutor._finalise_outcome`.
    shadow_landing: bool = False
    #: Set by :meth:`SkillExecutor._advance_catch_evidence` on every pending
    #: row of the ball whose FINAL Catch it booked unverifiable (the goal
    #: ended on a Stop, the cup EMPTY over a live window; BUG-67). A row that
    #: then finalises without a SEATED reading reports ``unverified`` -- not
    #: caught, not missed, not counted -- while its landing is still the
    #: Throw's real flight and its learner row is written as usual.
    final_unverifiable: bool = False
    #: A fed columns schedule's Holding start throw (owner decision, 2026-10-05,
    #: R5 sitting-6 prep — read straight off
    #: :attr:`~jugglebot.motion.skills.schedule.Skill.entry_hop` at
    #: registration, THROW only). Its command is :meth:`SkillExecutor._hop_command`
    #: and, since 2026-12-06, it WRITES its memory row in its own release
    #: kind ``holding_start`` (:func:`_release_kind`; until then it wrote
    #: none, because a cross-site throw keyed by the feed site's xy alone
    #: would have pooled with that site's vertical column throws). UNLIKE
    #: ``shadow_landing`` it does NOT override the possession latch: this
    #: ball is caught in the ordinary way (it is not landing on a ball
    #: already held), so ``caught`` is read normally and the OUTCOME line is
    #: reported exactly like any other throw's, just tagged so an operator
    #: can tell it was the Holding start.
    entry_hop: bool = False
    #: The Learner's :class:`~jugglebot.motion.skills.learner.ThrowContext`
    #: of this release (P1, 2026-11-06), as it was queried, with its
    #: release position and seat offset refreshed to the LATEST ones at
    #: registration (as :attr:`x` ``[2:4]``): the schema-v2 row
    #: :meth:`SkillExecutor._finalise_outcome` writes is built from it.
    #: ``None`` (no row) only for a release with no context (a shadow
    #: landing, or a context that could not be built for an old-API learner).
    ctx: Optional['lrn.ThrowContext'] = None
    #: The schedule index of the RELEASING skill (the THROW, or the CATCH
    #: carrying this Throw), so an accepted re-aim of that Catch can refresh
    #: :attr:`x` ``[2:4]`` and :attr:`ctx` to the release the Throw now uses
    #: (:meth:`SkillExecutor._refresh_pending_release`, BUG-81).
    release_idx: int = -1


@dataclasses.dataclass(frozen=True)
class SeatWindow:
    """One ``seat_window(t0, t1)`` answer (R5 sitting 4, ``report_a1.md``
    Q3) -- a SAMPLE-COMPLETE count over ``[t0, t1]``, not a tick read:
    ``n_valid`` samples had a valid possession reading, ``n_seated`` of
    those were SEATED on the RAW bit, and ``max_gap_s`` is the largest gap
    between consecutive valid samples' arrival times. The caller
    (:meth:`SkillExecutor._register_catch` / :meth:`SkillExecutor.
    _advance_catch_evidence`) judges liveness and fires :data:`MISSED_CATCH`
    from these three numbers alone; this type carries no policy.

    ``n_seated`` counts the RAW bit only, not the DEBOUNCED ``held`` twin
    (B1c, sitting 4, fixing B1's own fixture: against the REAL raw-bit
    sequences in ``tests/motion/fixtures/missed_catch_20261004.csv`` the
    raw-or-held rule fired 0/14 on genuine misses, because ``held``'s
    debounce lingers after the PREVIOUS ball leaves -- it falls ~0.14 s
    after that release, inside THIS catch's own window, which opens only
    :data:`MISSED_CATCH_OPEN_AFTER_RELEASE_S` (0.10 s) after it -- and
    vetoed every one of them. Counting raw only loses no sensitivity to a
    real catch: ``held`` is DERIVED from ``raw`` (it only ever reads SEATED
    after raw already has), so a genuine seat always shows up on the raw
    bit first -- dropping ``held`` from the count drops only its lingering
    false-positive tail, never a true positive."""

    n_valid: int
    n_seated: int
    max_gap_s: float
    #: Wall stamp of the FIRST raw-SEATED sample inside the window, or
    #: ``None`` when ``n_seated`` is 0 (or the source does not record it).
    #: Read by :meth:`SkillExecutor._finalise_outcome` for the OUTCOME line's
    #: ``seat`` phase when the sample-complete count, not the per-tick
    #: latch, is what carried the ``caught`` verdict (R5 sitting 6).
    t_first_seated_s: Optional[float] = None
    #: BUG-183: the number of DISTINCT Cup-sensor reads (by the read's own
    #: ``ball_held_stamp``) among the valid samples, and the largest gap
    #: between consecutive ones.  ``None`` when the source does not record
    #: the read stamp: the window is then judged on ``n_valid`` /
    #: ``max_gap_s`` alone, exactly as before (:func:`seat_window_live`).
    n_reads: Optional[int] = None
    max_read_gap_s: Optional[float] = None


def seat_window_live(window: SeatWindow, span_s: float) -> bool:
    """True when ``window``'s evidence is LIVE enough for an EMPTY verdict
    over a span of ``span_s`` -- the ONE liveness rule every Cup-evidence
    verdict uses (the Catch verdict in
    :meth:`SkillExecutor._advance_catch_evidence`, BUG-33's empty-Cup relabel
    in :meth:`SkillExecutor._empty_cup_before_release`).

    LIVE on either count (BUG-183, 2026-12-10):

    * the telemetry MESSAGES: at least :data:`MISSED_CATCH_MIN_VALID_FRAC`
      of a 100 Hz feed's count and no arrival gap over
      :data:`MISSED_CATCH_MAX_GAP_S` (the rule since R5 sitting 4);
    * the Cup sensor's own READS, when the source records them: at least
      :data:`MISSED_CATCH_MIN_VALID_FRAC` of :data:`CUP_SENSOR_READ_HZ`'s
      count and no gap between reads over :data:`MISSED_CATCH_MAX_READ_GAP_S`.

    The second count only ever ADDS liveness, so no window that judged
    before judges differently; and a SEATED sample is still a veto whatever
    this says (the caller checks ``n_seated``)."""
    span_s = float(span_s)
    if span_s <= 0.0:
        return True
    if (float(window.n_valid) / (100.0 * span_s) >= MISSED_CATCH_MIN_VALID_FRAC
            and float(window.max_gap_s) <= MISSED_CATCH_MAX_GAP_S):
        return True
    if window.n_reads is None or window.max_read_gap_s is None:
        return False
    return (float(window.n_reads) / (CUP_SENSOR_READ_HZ * span_s)
            >= MISSED_CATCH_MIN_VALID_FRAC
            and float(window.max_read_gap_s) <= MISSED_CATCH_MAX_READ_GAP_S)


@dataclasses.dataclass
class _PendingCatch:
    """One accepted CATCH, still waiting on its own :data:`MISSED_CATCH`
    verdict (R5 sitting 4, ``report_a1.md`` Q3) -- registered at the CATCH's
    dispatch (:meth:`SkillExecutor._register_catch`), resolved by
    :meth:`SkillExecutor._advance_catch_evidence`.

    ``t_open_s``/``t_close_s`` are computed ONCE, at registration, from the
    schedule as it stood then -- a pure function of
    ``(ball_id, t_land_scheduled_s)`` and the schedule's other releases/
    landings. A later schedule mutation (:meth:`SkillExecutor.
    _install_survivor_tail`) never reaches back to revise an already
    registered window."""

    ball_id: int
    catch_idx: int
    t_land_scheduled_s: float
    t_open_s: float
    t_close_s: float
    #: A Ball Butler FEED catch (the skill carries ``landing_prior``): on a
    #: confirmed seat it logs a ``feed`` line (:func:`report.feed_line`).
    is_feed: bool = False
    #: A HUMAN Throw's Catch (``human_catch``, PWAY-11 P2 U5b): the Schedule's
    #: Pattern, never the prior.  It carries ``landing_prior`` too, but it is
    #: not a Ball Butler Feed: a seat counts in :attr:`SkillExecutor.
    #: human_caught` (no ``feed`` line) and a miss in
    #: :attr:`SkillExecutor.missed_human_catches` (not
    #: ``missed_feed_catches``).  ``is_feed`` and ``is_human`` are exclusive.
    is_human: bool = False
    #: The last CONVERGED (``from_fit``) tracker landing taken for this catch
    #: while its ball was still in flight (:meth:`SkillExecutor.
    #: _tracked_landing`).  :meth:`SkillExecutor._report_feed` fires ~0.53 s
    #: after the scheduled landing, when the provider has long stopped
    #: answering for the ball (status no longer IN_FLIGHT): without this
    #: latch every feed line printed ``--`` (2026-10-22 19:50 sitting).
    #: Report-only; nothing aims or dispatches from it.
    last_fit_landing: Optional[Landing] = None
    #: This is the LAST CATCH (plain, only RESTs after it) of a schedule that
    #: holds a columns Stop (a shadow landing): the goal ends on the Stop, and
    #: the cup sensor cannot say whether this Catch seated (BUG-67, owner
    #: option 4 of TKT-38). Computed ONCE at registration
    #: (:meth:`SkillExecutor._ends_on_stop_final_catch`); an EMPTY live window
    #: then books the Catch as unverifiable instead of :data:`MISSED_CATCH`.
    ends_on_stop: bool = False
    #: The point a Feed's thrower (Ball Butler) was aimed at (x, y mm), the
    #: target of its landing score (IDEA-21, TKT-66): the Feed's
    #: ``landing_prior.pos_mm`` unless the executor's
    #: ``feed_score_target_xy_mm`` overrides it (a Columns Feed, whose prior is
    #: bias-corrected for the Catch). Report-only.
    target_xy_mm: Optional[Tuple[float, float]] = None
    #: BUG-230: the earliest instant a raw-SEATED sample may VOTE for this
    #: Catch: ``L - CAUGHT_LEAD_S`` on a release-anchored window.  ``None``
    #: (a human Catch's stated open, or a hand-built row) means ``t_open_s``,
    #: unchanged.  Liveness is still judged over the whole
    #: ``[t_open_s, t_close_s]``; only the SEATED veto starts here
    #: (:meth:`SkillExecutor._advance_catch_evidence`).
    t_seat_from_s: Optional[float] = None


#: Where, around the tracker's crossing, the cup strike is searched for
#: (``contact_probe``).  The 2026-10-21 bag metrics found contact at
#: +0..+20 ms; the window is generous both ways.
CONTACT_SEARCH_BEFORE_S = 0.08
CONTACT_SEARCH_AFTER_S = 0.20


def _latest_release_before(schedule: Schedule, t_before: float
                           ) -> Optional[float]:
    """The latest scheduled release (a THROW's own, or a CATCH's carried
    ``then_throw``) of ANY ball strictly before ``t_before`` -- pure, reads
    only ``schedule.skills`` (:meth:`SkillExecutor._register_catch`'s
    ``t_open`` anchor, ``report_a1.md`` Q3)."""
    releases = []
    for sk in schedule.skills:
        if sk.kind == THROW:
            releases.append(float(sk.t_abs_s))
        elif sk.kind == CATCH and sk.then_throw is not None:
            releases.append(float(sk.then_throw.t_release_abs_s))
    before = [r for r in releases if r < float(t_before)]
    return max(before) if before else None


def _next_landing_other_ball(schedule: Schedule, ball_id: int,
                             t_after: float) -> Optional[float]:
    """The earliest scheduled CATCH landing, for a ball OTHER than
    ``ball_id``, strictly after ``t_after`` -- pure (:meth:`SkillExecutor.
    _register_catch`'s ``t_close`` guard, ``report_a1.md`` Q3)."""
    landings = [float(sk.t_abs_s) for sk in schedule.skills
               if sk.kind == CATCH and sk.ball_id != ball_id
               and float(sk.t_abs_s) > float(t_after)]
    return min(landings) if landings else None


@dataclasses.dataclass
class PlanRecord:
    """The ACTIVE plan and the wall-clock instant its knot 0 is emitted at.

    ``t0_s`` is on whatever monotone seconds clock the caller runs (the CAN wall
    clock on the robot, ``time.monotonic`` in a test), and it is the ONLY link
    between a plan's own clock and the schedule's: knot ``k`` is emitted at
    ``t0_s + k·dt``.
    """

    plan: CyclePlan
    meta: uc.CycleMeta
    t0_s: float

    @property
    def end_s(self) -> float:
        """Wall-clock instant the plan's terminal knot is emitted at."""
        return float(self.t0_s) + float(self.plan.total_duration)


@dataclasses.dataclass(frozen=True)
class InstallResult:
    """What one install attempt did — accepted or refused, never an exception."""

    accepted: bool
    code: str
    message: str
    plan_wall_s: float
    #: The knot the segment was spliced at; ``0`` for a fresh origin, ``-1`` for
    #: a refusal (nothing was spliced).
    splice_k: int = -1
    #: The new record's origin on the wall clock.
    t0_s: float = 0.0
    #: The skill's event (release / touch-down) on the NEW record's plan clock.
    event_t_s: float = 0.0
    #: True when the splice landed on a release knot and the segment was seeded
    #: POST-RELEASE (:func:`~jugglebot.motion.unified_cycle.release_state_at_knot`)
    #: rather than mid-carry — the ring's own handoff, with the ball that just
    #: left the cup keeping its detach cone.
    seeded_post_release: bool = False
    #: The new record's whole length (s, from ``t0_s``; the reply's
    #: ``duration_s``); 0.0 when unknown.  Read by the ``human_exchange``
    #: Throw back, which has no executor, to know when its record has ended.
    duration_s: float = 0.0
    #: I-EXCH-4: the gate margin (``admissible.margin``) of THIS plan when
    #: the terminal asked for it (``CatchTerminal.require_margin``): set on
    #: the acceptance and on the :data:`MARGIN` refusal; ``nan`` otherwise.
    margin: float = math.nan


@dataclasses.dataclass(frozen=True)
class CatchUpgrade:
    """:meth:`SkillExecutor.upgrade_live_catch`'s answer (I-EXCH-4).
    ``accepted`` False = nothing changed on the streaming Catch; ``code`` is
    the planner's / emitter's refusal code, :data:`MARGIN`, or an
    ``UPGRADE-*`` pre-solve decline; ``margin`` the installed (or refused)
    plan's own gate margin (``nan`` when none was solved); ``lead_s`` the
    touch-down lead at the ask."""

    accepted: bool
    code: str
    message: str
    margin: float
    lead_s: float
    result: Optional['InstallResult'] = None
    terminal: Optional[CatchTerminal] = None


def catch_rest_choice(skill: Skill, landing_pos_mm):
    """``(rest_mm, fell_back)``: the rest site a CATCH ``skill`` settles at
    after touching down at ``landing_pos_mm`` (the clamped / re-aimed Landing
    of THIS install), and whether the axis-rest edge fallback chose it.

    ``skill.rest_site_mm`` unset (every CATCH but the two below): the release
    Site's own rest, ``release_site_of(skill).rest_site_mm()``, bit for bit as
    before.  Set: the rest is re-derived ON THE HELD AXIS LINE through
    ``landing_pos_mm`` (``segments.hold_axis_site``), at the held attitude and
    the z the Schedule chose (``skill.rest_site_mm[2]``), so a re-aim moves
    the rest with the touch-down.  The held attitude is ``hold_tilt`` (the
    reload / Feed CATCH, R4) or ``fixed_tilt`` (the tilted human CATCH with
    ``human_catch_axis_rest``, I-LEVEL-6, BUG-207).

    EDGE FALLBACK (I-LEVEL-6, human CATCH only, i.e. ``fixed_tilt`` with no
    ``hold_tilt``): the axis rest sits ``tan(tilt) x 144.5 mm`` beyond the
    Landing, away from the thrower, so a lob aimed near the +-150 mm box edge
    on that side would put the rest OUTSIDE the box and
    ``cup_cycle._gate_settle_site`` would refuse it SETTLE_SITE where the
    Landing-xy rest plans.  The SAME test the gate applies (``|x|`` or ``|y|``
    of the rest, in m, above ``CupCycleConfig.workspace_xy_m``) therefore
    decides here, in the one place every install, re-aim, stand-in and the
    sim gate read: outside it, this Catch rests at the Site's own (Landing-xy)
    rest, exactly as with the switch off.  No limit is added or changed.
    """
    if getattr(skill, 'point_throw', None) is not None:
        # I-EXCH-2: the joined exchange Throw rests at the wait Site W it
        # was frozen with at the claim, whatever a re-aim does to the Catch
        return skill.point_throw.rest_site_mm.copy(), False
    if skill.rest_site_mm is None:
        return release_site_of(skill).rest_site_mm(), False
    held = skill.hold_tilt if skill.hold_tilt is not None else skill.fixed_tilt
    if held is None:
        raise ValueError('a CATCH rest_site_mm override needs a held attitude '
                         '(hold_tilt or fixed_tilt)')
    rest = sg.hold_axis_site(landing_pos_mm, held, float(skill.rest_site_mm[2]))
    if skill.hold_tilt is None:
        box_m = float(cup_cycle.CupCycleConfig().workspace_xy_m)
        if abs(rest[0] / 1000.0) > box_m or abs(rest[1] / 1000.0) > box_m:
            return release_site_of(skill).rest_site_mm(), True
    return rest, False


def catch_rest_site_mm(skill: Skill, landing_pos_mm) -> np.ndarray:
    """The rest site of a CATCH install: :func:`catch_rest_choice` [0], the
    one enforcement point of I-LEVEL-6's rest site (the executor's install,
    re-aim and P3a stand-in, and the sim gate, all read it)."""
    return catch_rest_choice(skill, landing_pos_mm)[0]


def _carried_release_abs_s(skill: Skill) -> float:
    """The wall-clock release a CATCH carries: its ``then_throw``'s (the
    pattern fold) or its ``point_throw``'s (the joined exchange Throw)."""
    if skill.then_throw is not None:
        return float(skill.then_throw.t_release_abs_s)
    return float(skill.point_throw.t_release_abs_s)


def joined_exchange_terminal(skill: Skill, landing) -> CatchTerminal:
    """The joined ``human_exchange`` CATCH's terminal (I-EXCH-2): the Level
    Catch at ``landing`` (the clamped / re-aimed Landing of THIS install)
    carrying the Throw to the frozen Partner point as ONE STEADY window +
    SETTLE tail (``segments._plan_catch_throw``, the Columns fold).

    The release xy is ``exchange.joined_release_xy`` of THIS Landing (the
    caught xy pulled in to +-60 mm: a Catch at the Cup box edge cannot be
    thrown outward from there, 2026-12-13; inside +-60 mm it is the caught
    xy, no carry), at the stroke's release height; a re-aim recomputes it
    from the refined Landing.  The release INSTANT, the target (the capped
    aim) and the rest Site are the claim's, frozen: a re-aim re-solves the
    whole window against the refined Landing with all three unchanged (the
    Columns re-send).  The SETTLE tail is the per-request ``rest_tail_s``;
    ``lateral_lever_box`` is set (I-EXCH-3, the release-lever jerk box,
    this terminal ONLY).  Pure: the executor and the nomination walker both
    build the terminal here."""
    from jugglebot.motion.skills import exchange as xc
    pt = skill.point_throw
    pos = np.asarray(landing.pos_mm, dtype=float)
    rx, ry = xc.joined_release_xy(pos)
    rel = np.array([rx, ry, float(pt.release_z_mm)])
    then = ThrowAfterCatch(t_release_s=float(pt.t_release_abs_s),
                           site_mm=rel, target_mm=pt.target_mm,
                           flight_s=float(pt.flight_s))
    return CatchTerminal(landing_mm=pos,
                         landing_vel_mm_s=landing.vel_mm_s,
                         t_land_s=float(landing.t_land_abs_s),
                         rest_site_mm=pt.rest_site_mm, then_throw=then,
                         receive_tilt=skill.receive_tilt,
                         rest_tail_s=pt.rest_tail_s,
                         lateral_lever_box=True)


def release_site_of(skill: Skill):
    """The site the cup is at when ``skill`` releases (or, for a non-releasing
    skill, rests): a CATCH carrying a cross-site throw releases at
    ``then_throw.release_site`` (the fixed-role one-ball oval: catch at C, carry
    C -> T, release at T); every other skill at its own ``site``.
    Byte-identical (the same object) for every same-site pattern."""
    tt = skill.then_throw
    if skill.kind == CATCH and tt is not None:
        return tt.release_site_or(skill.site)
    return skill.site


def _release_kind(skill: Skill, landing=None) -> str:
    """The Learner's release kind of the Throw ``skill`` releases
    (I-LEARN-1): ``'holding_start'`` for the Hop that opens a Holding start
    (``skill.entry_hop``, 2026-12-06: a cross-Site Throw of a ball seated
    since before the Attempt, whose landing offset is its own; it learns it
    from its own rows and never pools with the release Site's vertical
    Throws), ``'carried'`` iff :func:`_is_carried`, else ``'free_cup'``."""
    if getattr(skill, 'entry_hop', False):
        return 'holding_start'
    if getattr(skill, 'point_throw', None) is not None:
        return 'carried' if _joined_is_carried(landing) else 'free_cup'
    return 'carried' if _is_carried(skill) else 'free_cup'


def _joined_is_carried(landing) -> bool:
    """The joined exchange Throw (``skill.point_throw``, I-EXCH-2) releases
    at ``exchange.joined_release_xy`` of ITS Landing (I-CARRY-1): carried
    iff that differs from the caught xy (a Catch outside +-60 mm), so its
    Learner rows never pool with a free-cup release.  ``landing`` (a
    :class:`Landing` or an xy) ``None``: the caught xy is unknown and the
    joined Throw counts as carried (most real Catches lie outside
    +-60 mm).  Only the release KIND reads this; :func:`_is_carried`'s
    other readers (the fold's carried-catch record, the BUMP fence) are
    unchanged."""
    if landing is None:
        return True
    from jugglebot.motion.skills import exchange as xc
    pos = np.asarray(getattr(landing, 'pos_mm', landing),
                     dtype=float).reshape(-1)[:2]
    rel = xc.joined_release_xy(pos)
    return bool(rel[0] != pos[0] or rel[1] != pos[1])


def _is_carried(skill: Skill) -> bool:
    """True for a fold whose release site is not its catch site (identity, as
    the fold gate uses ``is``): the cup is CARRIED between catch and release."""
    return release_site_of(skill) is not skill.site


def lost_ball_line(t_abs_s: float, ball_id: int, catch_idx: int,
                   release, t_land_scheduled_s: float,
                   landing: Optional['Landing']) -> str:
    """The evidence line for a ball a MISSED_CATCH verdict lost (2026-11-02
    debrief: 16 ends left no trace of the lost ball in the launch log).

    ``release`` is :func:`_previous_release`'s answer (or ``None`` when the ball
    was thrown before this schedule); ``landing`` the tracker's last fit for the
    ball (``None`` -> ``NO FIT``).  Pure: formats only, so the node merely logs.
    The release time is the SCHEDULED one -- the executor does not measure the
    hand's actual release instant."""
    if release is None:
        thrown = 'thrown before this schedule'
    else:
        thrown = ('thrown by skill %d, scheduled release %.3f (%.3f s before '
                  'its scheduled landing)'
                  % (int(release[4]), float(release[1]),
                     float(t_land_scheduled_s) - float(release[1])))
    if landing is None:
        fit = 'tracker last fit: NO FIT'
    else:
        fit = ('tracker last %s: landing (%.1f, %.1f) mm at %+.3f s from the '
               'scheduled landing'
               % ('fit' if landing.from_fit else 'estimate (unfitted)',
                  float(landing.pos_mm[0]), float(landing.pos_mm[1]),
                  float(landing.t_land_abs_s) - float(t_land_scheduled_s)))
    return ('%.3f MISSED-BALL %s (the CATCH of skill %d): %s; %s'
            % (t_abs_s, ball_label(ball_id), catch_idx, thrown, fit))


def _previous_release(schedule: Schedule, idx: int, ball_id: int):
    """``(release_site, t_release_abs_s, y_d, target, release_idx)`` of the last
    release of ``ball_id`` strictly before ``schedule.skills[idx]`` -- a THROW
    or a CATCH's ``then_throw`` -- or ``None`` when no such release is IN THIS
    SCHEDULE (columns' very first catch, of a ball thrown before ``t0`` --
    plan owner decision 2026-09-13, "at release, then refine": that catch
    falls back to waiting for the tracker, unchanged).

    ``release_idx`` is the releasing skill's OWN index in
    ``schedule.skills``. A THROW releases at its site, but a CATCH's carried
    throw releases from where the ball was CAUGHT (2026-09-28,
    :meth:`SkillExecutor._catch_terminal`), so the release POSITION is no
    longer a property of the site alone: the index is the key the chosen
    release is recorded under (:meth:`SkillExecutor._release_pos_mm`), and
    every caller that needs the position asks there rather than assuming
    ``release_site.throw_site_mm()``.
    """
    for j in range(idx - 1, -1, -1):
        sk = schedule.skills[j]
        if sk.ball_id != ball_id:
            continue
        if sk.kind == THROW:
            return sk.site, float(sk.t_abs_s), sk.y_d, sk.target, j
        if sk.kind == CATCH and sk.then_throw is not None:
            tt = sk.then_throw
            return (release_site_of(sk), float(tt.t_release_abs_s), tt.y_d,
                    tt.target, j)
    return None


def _next_release(schedule: Schedule, idx: int,
                  ball_id: int) -> Optional[float]:
    """The absolute instant ``ball_id`` is next released AFTER
    ``schedule.skills[idx]``, or ``None`` when this schedule never throws it
    again (the last throw of an attempt, or a ball only caught from here on).

    The mirror of :func:`_previous_release`, and the bound
    :meth:`SkillExecutor._outcome_window` closes a verdict window with: from
    that instant the ball is in its NEXT flight, so every observation of it
    belongs to the next row, not this one.
    """
    for j in range(idx + 1, len(schedule.skills)):
        sk = schedule.skills[j]
        if sk.ball_id != ball_id:
            continue
        if sk.kind == THROW:
            return float(sk.t_abs_s)
        if sk.kind == CATCH and sk.then_throw is not None:
            return float(sk.then_throw.t_release_abs_s)
    return None


def _seat_close(schedule: Schedule, ball_id: int,
                t_land_scheduled_s: float,
                t_next_release_s: Optional[float]) -> Optional[float]:
    """The instant a chained row's SEATED evidence closes
    (:attr:`_PendingOutcome.t_seat_close_s`): ``t_next_release_s +
    SEAT_AFTER_RELEASE_S``, pulled back to
    :data:`MISSED_CATCH_OTHER_LANDING_GUARD_S` before the OTHER ball's next
    scheduled landing after this one -- the same two bounds
    :meth:`SkillExecutor._register_catch` closes the MISSED_CATCH window
    with, so the two verdicts read the same samples. ``None`` when this ball
    is never thrown again (a final catch keeps the
    :data:`CAUGHT_WINDOW_S` close). Pure: reads only ``schedule.skills``.
    """
    if t_next_release_s is None:
        return None
    t_close = float(t_next_release_s) + SEAT_AFTER_RELEASE_S
    other = _next_landing_other_ball(schedule, ball_id,
                                     float(t_land_scheduled_s))
    if other is not None:
        t_close = min(t_close, other - MISSED_CATCH_OTHER_LANDING_GUARD_S)
    return t_close


def _event_abs_s(kind: str, terminal) -> float:
    """The terminal's event instant on the WALL clock.

    Unit B's terminal types carry SEGMENT-relative times (``t_release_s``,
    ``t_land_s``, ``t_rest_s``) because that is the clock ``plan_segment`` builds
    on.  The schedule speaks absolute instants.  The conversion happens exactly
    ONCE, here: :func:`install_segment` takes terminals whose time field holds
    the ABSOLUTE instant, converts to the segment clock the moment it knows the
    segment's origin, and rebuilds the terminal with the relative value.  Doing
    it anywhere else would mean two clocks in one dataclass.
    """
    if kind in (THROW, mt.MAGAZINE):
        return float(terminal.t_release_s)
    if kind == CATCH:
        return float(terminal.t_land_s)
    if kind == REST:
        return float(terminal.t_rest_s)
    raise ValueError('unknown skill kind %r (expected one of %s)'
                     % (kind, sg.KINDS))


def _terminal_on_segment_clock(kind: str, terminal, t_origin_s: float):
    """``terminal`` with its event time re-based onto a segment starting at
    ``t_origin_s``.  Raises ``ValueError`` (from the terminal's own validation)
    when the event is at or before the origin — converted by the caller."""
    t_rel = _event_abs_s(kind, terminal) - float(t_origin_s)
    if kind in (THROW, mt.MAGAZINE):
        return dataclasses.replace(terminal, t_release_s=t_rel)
    if kind == CATCH:
        # A catch-with-throw carries a SECOND instant, and it rides the same
        # conversion — two clocks in one dataclass is the thing this function
        # exists to prevent.
        tt = terminal.then_throw
        if tt is not None:
            tt = dataclasses.replace(
                tt, t_release_s=float(tt.t_release_s) - float(t_origin_s))
        return dataclasses.replace(terminal, t_land_s=t_rel, then_throw=tt)
    return dataclasses.replace(terminal, t_rest_s=t_rel)


def _rest_seed(record: PlanRecord) -> uc.CycleState:
    """The at-rest state a plan that has ENDED leaves the machine in."""
    return uc.CycleState.at_rest(
        record.plan.pose[-1], float(record.plan.hand_rev[-1]),
        levelling_correction=record.meta.levelling_correction,
        levelling_source=record.meta.levelling_source)


#: How close a fresh seed's pose must be to the record's terminal knot to be
#: read as sitting ON it (mm and rad).  The live seed of a record that has
#: ended is ``CyclePlan.state_at``'s terminal hold, ``final_pose`` itself, so
#: the match is exact on the path :func:`_held_seed_frame` exists for; the
#: bound only keeps a float round-trip from flipping it.
SEED_ON_TERMINAL_TOL = 1e-9


def _same_levelling(record: PlanRecord, seed: uc.CycleState) -> bool:
    """Were the record's frame and the seed's built from ONE levelling source?

    I-LEVEL-3's identity test (2026-12-06).  Two frames built from the same
    effective offset and the same tilt map differ only by where the map was
    read; a re-level, a ``level_trim_deg`` change or a map reload changes the
    source token (``CycleState.levelling_source``, built by
    ``trajectory_node._cycle_start_state``), and C-LEVEL-1 says the NEXT
    install takes the new frame.  An unknown source (``None``) on either side
    with a frame present is never read as the same.  Two absent frames are
    trivially the same frame.

    It replaces a magnitude bound (``FRAME_INHERIT_TOL = 2e-3`` rad per
    element, 2026-12-03): the map's own change across a window's travel
    reaches 5.2e-3 rad over the +-200 mm box, the size of a re-level, so the
    bound read map travel as a re-level and stood aside (Sitting 2026-12-06,
    29 of 53 tilted human Throws refused ``TILT_PIN`` at 0.126-0.239 deg).
    """
    rec_c, live_c = record.meta.levelling_correction, seed.levelling_correction
    if rec_c is None and live_c is None:
        return True
    if rec_c is None or live_c is None:
        return False
    rec_s, live_s = record.meta.levelling_source, seed.levelling_source
    return rec_s is not None and live_s is not None and rec_s == live_s


def _holds_attitude(kind: str, terminal) -> bool:
    """A CATCH whose terminal holds a FIXED Tilt from the seed (I-LEVEL-3).

    Only ``fixed_tilt`` (the tilted human Catch, where BUG-176 was seen).
    The reload CATCH's ``hold_tilt`` (Ball Butler Feeds, the Columns lead-in)
    holds an attitude too, but it has flown thousands of Catches on the live
    lookup and none under this rule, so it keeps the live lookup until a
    Sitting has flown it (audit 2026-12-03).
    """
    return kind == CATCH and getattr(terminal, 'fixed_tilt', None) is not None


def _held_seed_frame(seed: uc.CycleState, record: Optional[PlanRecord],
                     kind: str, terminal) -> uc.CycleState:
    """``seed`` in the levelling frame its pose was COMMANDED in (I-LEVEL-3).

    BUG-176 (Sitting 2026-12-02).  A fresh seed reaches this module two ways:
    from the record's own terminal rest (:func:`_rest_seed`, the record's
    recorded frame: the node passes no ``seed_rest`` while the record still
    streams) or from the node's live read (``seed_rest``, once the record has
    ended), whose frame the node re-keys on the seed's x/y through the tilt
    map (``trajectory_node._cycle_start_state``).  Same pose, two frames: the
    REST that put the machine there was planned in the frame keyed at ITS
    seed, so the map's change across the REST's travel separates them.  A
    ``human_catch`` Catch dispatched from WAITING (seconds after the pre-tilt
    or return REST ended) took the second route, read the commanded attitude
    through the wrong matrix and was refused ``TILT_PIN`` at 0.0614-0.0874 deg
    against the 0.0573 deg seam tolerance; the same Catch dispatched while the
    REST still streamed would have planned.

    Only a fixed-Tilt window gets the fix: it holds ONE attitude from its
    seed, so a frame step at the seam has nowhere to go, while every other
    window re-pins knot 0 to the seed's float and slews its schedule from
    there.  Every other window, any seed that is not on the record's
    terminal (the machine was moved by something else), and any seed whose
    frame was built from a different levelling source than the record's
    (:func:`_same_levelling`: a re-level, a trim or a map reload since) is
    returned as is.
    """
    if record is None or not _holds_attitude(kind, terminal):
        return seed
    term = np.asarray(record.plan.pose[-1], dtype=float).reshape(6)
    pose = np.asarray(seed.pose, dtype=float).reshape(6)
    if not np.allclose(pose, term, rtol=0.0, atol=SEED_ON_TERMINAL_TOL):
        return seed
    if not _same_levelling(record, seed):
        return seed                      # re-levelled since: C-LEVEL-1
    return dataclasses.replace(
        seed, levelling_correction=record.meta.levelling_correction,
        levelling_source=record.meta.levelling_source)


def rest_site_key_xy(terminal: RestTerminal, correction=None) -> np.ndarray:
    """The platform x/y (mm) a REST ends at, from its rest Site (I-LEVEL-4).

    ``cup_realize.decompose``'s own lever, read at the REST's terminal: the
    centroid sits ``arm * cup_axis_xy`` from the Cup opening, with ``arm =
    cup_z - CUP_TILT_CENTER_Z_MM`` and the Cup axis at the END attitude in the
    plan frame (``terminal.tilt``, level when ``None``, through
    ``correction``).  This is the C-LEVEL-2 lookup key the node's live read
    of the REST's terminal rest would use, so a frame keyed here is the frame
    a fresh lookup at the wait Site returns.  The key depends on the frame
    only through the lever (``arm`` x the frame: under a millimetre), so the
    node iterates key and lookup from the mechanical frame
    (``trajectory_node._rest_site_frame``).
    """
    site = np.asarray(terminal.rest_site_mm, dtype=float).reshape(3)
    tilt = (np.zeros(2) if terminal.tilt is None
            else np.asarray(terminal.tilt, dtype=float).reshape(2))
    plan_tilt = uc._tilts_to_plan(tilt.reshape(1, 2), correction)[0]
    axis = np.asarray(tg.cup_axis(float(plan_tilt[0]), float(plan_tilt[1])),
                      dtype=float)
    arm = float(site[2]) - float(tg.CUP_TILT_CENTER_Z_MM)
    return site[:2] - arm * axis[:2]


def _site_frame_seed(seed: uc.CycleState, kind: str,
                     terminal) -> uc.CycleState:
    """``seed`` in the frame its REST's rest Site asks for (I-LEVEL-4).

    Only a REST whose terminal carries ``frame_at_site`` AND a built
    ``site_frame`` (``trajectory_node._rest_site_frame``) is re-framed, and
    only on a FRESH origin from a seed that is not post-release (the caller
    decides fresh; a splice keeps the head's frame, I-LEVEL-2).  Knot 0 stays
    the seed's float exactly (``unified_cycle._realize`` writes it back), so
    the difference between the seed's frame and the Site's is slewed inside
    the REST's own schedule and gated with it.  Every other seed is returned
    as is.
    """
    if kind != REST or not getattr(terminal, 'frame_at_site', False):
        return seed
    frame = getattr(terminal, 'site_frame', None)
    if frame is None or seed.post_release:
        return seed
    correction, source = frame
    return dataclasses.replace(seed, levelling_correction=correction,
                               levelling_source=source)


def _snap_to_release(meta: uc.CycleMeta, k_s: int,
                     dt: float, event_k: Optional[int] = None
                     ) -> Tuple[int, bool]:
    """``(k_s, seeded_post_release)`` — a splice inside a detach cone SNAPS back
    to the release knot it belongs to.

    A splice landing at ``k_rel < k_s <= k_rel + n_detach`` is refused by
    ``splice_at`` (:func:`~jugglebot.motion.unified_cycle.
    _refuse_splice_into_a_detach_cone`) for a physical reason: the new window
    would be solved WITHOUT the detach-cone equalities of a ball that has
    already left the cup, measured at 1.126 m/s² of off-axis specific force
    against an original 4.4e-16 — a lateral shove delivered off the lip that
    ``validate_cycle`` cannot see, because what is left is a perfectly smooth
    track.

    But that band is exactly where a ring's own handoff falls: the catch-with-
    throw of the ball now in flight splices at the previous release
    (``schedule.compile_columns``), so the first knot ``lead_s`` ahead of the
    solve is the release knot, one of the ``n_detach`` after it, or — when the
    skill took the handoff lead and dispatched early — up to
    ``HANDOFF_LEAD_EXTRA_KNOTS`` (8 since 2026-10-16) knots before it.
    Snapping to
    ``k_rel`` and seeding POST-RELEASE (the same floats
    :func:`~jugglebot.motion.unified_cycle.release_state_from_meta` hands a
    chain: site, take-off velocity, the seed acceleration (``g``, or the
    mark's brake seed at a stepped release, C-HAND-5), detach axis, the head's levelling
    frame) is what the chain has always done at a TERMINAL release — this is
    the interior spelling of it, and the cone is then carried by the new window
    rather than solved away.  The refusal stays for every other ``k_s`` in the
    band, which is now unreachable by construction rather than by policy.

    **The rule is stated on the RELEASE, not on the dispatch.**  ``k_rel`` is
    the LAST release the head carries, and the snap fires for every
    ``k_s <= k_rel + n_detach`` — an EARLY dispatch (``k_s < k_rel``) included,
    not only the ``k_rel <= k_s`` band the cone refusal covers.  That is what
    lets a skill buy solve time by dispatching earlier
    (``schedule.HANDOFF_LEAD_S``) without moving the seam: the splice knot is
    pinned by the head's own release, so dispatch JITTER cannot shift it either,
    and the release is never re-solved.  Splicing at the earlier ``k_s`` instead
    would cut the head BEFORE the release and hand the new window a mid-carry
    seed, which is exactly the re-solve the cone refusal exists to prevent.

    Only the LAST release BEFORE the segment's own event needs checking
    (``event_k``): an earlier release's cone ends before this one's, so a
    ``k_s`` past ``k_rel + n_detach`` is past every other cone
    too.

    Snapping is not free in either direction: ``k_s`` moves at most ``n_detach``
    knots LATER (never a problem — that is away from the wire) or arbitrarily
    EARLIER, i.e. toward the wire.  ``SPLICE_TOO_LATE`` is measured on the
    SNAPPED knot for that reason, so an early dispatch whose solve overruns is
    refused against the release knot it would have rewritten.
    """
    if not meta.releases:
        return k_s, False
    n_detach = uc.detach_knots()
    # Only a release the segment's own event FOLLOWS is a handoff candidate.
    # A CATCH re-send re-aims a catch whose carried throw is already in the
    # head AFTER it; snapping to that release would pull the splice past the
    # catch (measured 2026-09-12, sim/skills_gate.py: every re-send refused
    # WINDOW_TOO_SHORT with a negative window). Such a re-send splices at its
    # raw knot and re-solves its own window, release included.
    knots = [int(round(float(m.t_s) / float(dt))) for m in meta.releases
             if event_k is None or int(round(float(m.t_s) / float(dt))) < event_k]
    if not knots:
        return k_s, False
    k_rel = max(knots)
    if k_s <= k_rel + n_detach:
        return k_rel, True
    return k_s, False


#: REST re-splice solve-time model (2026-10-31, goal 13 ``SPLICE_TOO_LATE``).
#: A REST's solve time grows ~T^2 with its window T (offline, single thread on
#: the Jetson, ``probe_rest_solve_time.py``: 1.5 s -> 80 ms, 3.2 s -> 290-370
#: ms, 6.5 s -> 1360 ms; live goal 13: 6.5 s -> 323-470 ms).  The fixed
#: ``SOLVE_BUDGET_KNOTS`` budget (150 ms) covers a REST only up to ~1.8 s.
REST_SOLVE_REF_WINDOW_S = 1.5
REST_SOLVE_REF_S = 0.080
#: Margin over the fitted curve (the 3.2 s point is 0.364 s on the curve vs
#: 0.37 measured, so the margin is what covers it).
REST_SOLVE_MARGIN = 1.25


def rest_solve_budget_s(window_s: float) -> float:
    """Solve budget (s) a REST splice of ``window_s`` reserves: the larger of
    the standard ``SOLVE_BUDGET_KNOTS`` budget and ``REST_SOLVE_MARGIN`` times
    the quadratic fit ``REST_SOLVE_REF_S * (T / REST_SOLVE_REF_WINDOW_S)^2``."""
    base = (LEAD_S - WIRE_READ_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S))
    fit = (REST_SOLVE_MARGIN * REST_SOLVE_REF_S
           * (float(window_s) / REST_SOLVE_REF_WINDOW_S) ** 2)
    return max(base, fit)


def splice_lead_s(kind: str, terminal, t_now_s: float, lead_s: float) -> float:
    """The lead a SPLICE of ``kind`` reserves.  ``lead_s`` for THROW/CATCH
    (their event is absolute, a longer lead eats the window the gate certified
    and the handoff lead is already tuned, ``handoff-solve-chaining``).  For a
    REST (no event before its end) the lead grows with the window so the solve
    always fits: ``rest_solve_budget_s(window) + WIRE_READ_KNOTS*dt`` rounded
    up to whole knots, never below ``lead_s`` and never more than half the
    time to the REST's end."""
    if kind != REST:
        return float(lead_s)
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    t_end = _event_abs_s(kind, terminal)
    window = t_end - (float(t_now_s) + float(lead_s))
    if window <= 0.0:
        return float(lead_s)
    want = rest_solve_budget_s(window) + WIRE_READ_KNOTS * dt
    want = math.ceil(want / dt - 1e-9) * dt
    cap = 0.5 * (t_end - float(t_now_s))
    return max(float(lead_s), min(want, cap))


def install_is_fresh(record: Optional[PlanRecord], kind: str, terminal,
                     t_now_s: float, lead_s: float) -> bool:
    """The fresh-vs-splice decision, ONE spelling for :func:`install_segment`,
    :func:`check_segment` and ``trajectory_node`` (BUG-95, 2026-11-16).

    Fresh iff there is no record or the record ends by the time a splice
    could land: ``t_now + splice_lead_s(...) >= record.end_s``.  The lead is
    :func:`splice_lead_s`, the SAME function :func:`splice_knot_for` places
    the splice knot with, so a segment judged a splice always has its knot
    inside the record and never clamps onto the record's last knot.  Before
    BUG-95 the decision read the bare per-kind lead (``LEAD_S`` for a REST)
    while the knot read the window-scaled REST lead, so a long REST
    dispatched with the record ending between the two leads spliced at the
    clamped last knot on a solve budget of ``end_s - t_now - 75 ms`` and a
    slow solve ended the Attempt ``SPLICE_TOO_LATE``.  For THROW/CATCH/
    MAGAZINE :func:`splice_lead_s` is ``lead_s``, so their decision is
    unchanged.  Such a REST (the record still streams past ``t_now +
    lead_s``) is planned from the record's end, not from now:
    :func:`fresh_rest_waits_for_end`."""
    if record is None:
        return True
    return (float(t_now_s) + splice_lead_s(kind, terminal, t_now_s, lead_s)
            >= float(record.end_s))


def fresh_rest_waits_for_end(record: Optional[PlanRecord], kind: str,
                             t_now_s: float, lead_s: float) -> bool:
    """True for a REST that :func:`install_is_fresh` calls fresh while the
    running record still streams past ``t_now + lead_s`` (BUG-95's band, which
    was a splice before 2026-11-16).  Its origin is the record's END and its
    seed the record's terminal rest (:func:`_segment_origin`): exactly the
    origin and seed the old clamped splice had, so nothing installs earlier
    than before and the running record is never pre-empted (I-INSTALL-1: the
    node hands the wire over at ``t0``).  The seed is an exact rest, so a slow
    solve REBASES (the same motion later) instead of ending the Attempt.  A
    fresh REST inside ``lead_s`` of the record's end is unchanged: origin now,
    seeded by the caller."""
    return (record is not None and kind == REST
            and float(t_now_s) + float(lead_s) < float(record.end_s))


#: BUG-95, owner answer to TKT-76 (option 1, 2026-11-25): the most a band
#: REST's REBASE may slide its origin past its anchor (the running record's
#: end on the knot grid), in knots of ``hw.JB_TRAJ_KNOT_DT_S``: 8 knots =
#: 0.200 s.  Without it the slide is bounded only by the solve deadline
#: (``solver_worker.SOLVER_REST_DEADLINE_S``), so a slow solve could move the
#: PRE-TILT REST's end, and the Feed CATCH splicing into its tail, further
#: than any band case was ever meant to.  0.200 s sits above the R5 sitting 2
#: PRE-TILT slides (+0.16-0.18 s) and the median (+0.162 s) of every at-rest
#: fresh-REST REBASE logged 2026-09-28..11-20; uncapped slides of +0.3-1.0 s
#: on long non-band PRE-TILT RESTs have flown, and one of +0.673 s ended its
#: Attempt ``TILT_PIN`` at the Feed CATCH (2026-10-28), so the cap is the
#: conservative side of flown data.  Past it the install is refused
#: :data:`SPLICE_TOO_LATE`, the code the pre-BUG-95 clamped splice gave for
#: every one of these solves, so the cap can only restore the old behaviour,
#: never add a new one.  ONE enforcement point:
#: :func:`band_rest_slide_refusal`, read by :func:`install_segment`'s REBASE
#: branch (INVARIANTS.md K1).
BAND_REST_SLIDE_CAP_KNOTS = 8


def band_rest_slide_refusal(slide_knots: int) -> Optional[Tuple[str, str]]:
    """``(SPLICE_TOO_LATE, message)`` when a band REST's REBASE slide of
    ``slide_knots`` whole knots (its installed origin minus its anchor at the
    running record's end) exceeds :data:`BAND_REST_SLIDE_CAP_KNOTS`, else
    ``None``.  A slide of exactly the cap is accepted."""
    if int(slide_knots) <= BAND_REST_SLIDE_CAP_KNOTS:
        return None
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    return (SPLICE_TOO_LATE,
            'a band REST (fresh at the running record\'s end, BUG-95) would '
            'be REBASED %d knots (+%.3f s) past that end, over the %d-knot '
            '(%.3f s) slide cap: the solve outran the record, as the '
            'pre-BUG-95 clamped splice did'
            % (int(slide_knots), int(slide_knots) * dt,
               BAND_REST_SLIDE_CAP_KNOTS, BAND_REST_SLIDE_CAP_KNOTS * dt))


def _ceil_to_knot_grid(t_s: float) -> float:
    """Smallest exact multiple of ``hw.JB_TRAJ_KNOT_DT_S`` at or after
    ``t_s``: the emitter's absolute knot grid (``trajectory_node.
    _ceil_to_grid``'s twin; the executor cannot import the node).  An origin
    off that grid is sampled off-knot by the 40 Hz emitter, which breaks Hand
    acceleration C2 at every frame (the C2FF measurement, 299-679 rev/s^2).
    A ``t_s`` within 1e-9 s of a grid node is returned unchanged, bit for
    bit, so an on-grid record end stays the exact I-INSTALL-1 switch."""
    dt = float(hw.JB_TRAJ_KNOT_DT_S)
    g = math.ceil(float(t_s) / dt - 1e-9) * dt
    return float(t_s) if abs(g - float(t_s)) <= 1e-9 else g


def splice_knot_for(record: PlanRecord, kind: str, terminal,
                    t_now_s: float, lead_s: float) -> Tuple[int, bool]:
    """``(k_s, seeded_post_release)`` — the splice knot :func:`install_segment`
    will splice a THROW/CATCH at, computed BEFORE the solve.

    The one spelling of the splice branch's knot arithmetic: the first knot
    ``lead_s`` ahead of ``t_now_s`` (``unified_cycle.splice_knot``), then
    :func:`_snap_to_release` against the last release the head carries before
    the segment's own event.  ``install_segment`` calls it, and so does
    ``trajectory_node`` to set how long it waits for the worker (2026-10-14:
    a pinned handoff's wire cliff is the RELEASE knot's, not ``t_now + lead_s``
    — see :func:`splice_cliff_s`).  Pure arithmetic on the record; no solve.
    """
    dt = float(record.plan.dt)
    t0 = float(record.t0_s)
    lead_s = splice_lead_s(kind, terminal, t_now_s, lead_s)
    k_s = uc.splice_knot(record.meta, float(t_now_s) - t0, lead_s)
    event_k = int(math.floor((_event_abs_s(kind, terminal) - t0) / dt))
    return _snap_to_release(record.meta, k_s, dt, event_k)


def splice_cliff_s(record: PlanRecord, k_s: int) -> float:
    """The instant (perf clock) from which a splice at ``k_s`` is refused
    ``SPLICE_TOO_LATE``: ``t0 + (k_s - WIRE_READ_KNOTS) * dt``.

    :func:`install_segment` refuses iff ``k_s <= floor((t_inst - t0)/dt) +
    WIRE_READ_KNOTS``, i.e. iff ``t_inst >= `` this instant — the same
    inequality solved for the clock, so a caller that waits on a solve can
    stop waiting exactly where a reply could no longer be accepted.
    """
    return (float(record.t0_s)
            + (int(k_s) - WIRE_READ_KNOTS) * float(record.plan.dt))


def _seed_holds_still(seed: uc.CycleState, limits, geom) -> bool:
    """True iff the machine HOLDS ``seed`` while the solve runs — the premise
    under which a REBASE may slide a fresh REST's origin with the plan intact.

    The same stopped-detector as ``trajectory_node._cycle_start_state``'s
    ``at_rest`` (:data:`REBASE_REST_FRACTION` of the live velocity ceiling on
    the platform's linear, angular-at-the-rim and hand channels), read off the
    seed's own rates, so the two layers agree on what "at rest" means.
    """
    if limits is None:
        from jugglebot.motion.trajectory.limits import TrajectoryLimits
        limits = TrajectoryLimits.from_config(hw)
    geom = StewartGeometry() if geom is None else geom
    pv = (np.zeros(6) if seed.pose_vel is None
          else np.asarray(seed.pose_vel, dtype=float))
    lin_bound = REBASE_REST_FRACTION * float(limits.leg_vel_mmps)
    ang_bound = lin_bound / float(geom.plat_radius_mm)
    hand_bound = REBASE_REST_FRACTION * float(limits.hand_vel_limit_rps)
    return bool(float(np.max(np.abs(pv[:3]))) <= lin_bound
                and float(np.max(np.abs(pv[3:]))) <= ang_bound
                and abs(float(seed.hand_vel_rps or 0.0)) <= hand_bound)


def rebase_discontinuity(plan: CyclePlan, ref_pose, ref_twist,
                         ref_hand_rev: float, ref_hand_vel_rps: float,
                         geom=None) -> Optional[str]:
    """I-PLAN-12's check: ``None`` iff a REBASED plan's knot 0 is the state
    the machine is propagated to at the new origin, else a message naming the
    lane and the step.

    Legs are compared in MOTOR rev and rev/s — the chain the emitter ships
    (pose → leg extensions × ``mm_to_rev``; twist → leg velocities ×
    ``mm_to_rev``) — the hand in its own rev; each against the firmware's
    resume tolerances (:data:`REBASE_TOL_LEG_REV` & co.).
    """
    from jugglebot.motion.ik_solver import (pose_to_leg_lengths,
                                            rotvec_to_rot_matrix,
                                            twist_to_leg_velocities)
    geom = StewartGeometry() if geom is None else geom
    mm_to_rev = np.asarray(geom.mm_to_rev, dtype=float)

    def _legs(pose, twist):
        pose = np.asarray(pose, dtype=float)
        pos, rot = pose[:3], rotvec_to_rot_matrix(pose[3:6])
        return (pose_to_leg_lengths(pos, rot, geom) * mm_to_rev,
                twist_to_leg_velocities(np.asarray(twist, dtype=float), pos,
                                        rot, geom) * mm_to_rev)

    q_ref, qd_ref = _legs(ref_pose, ref_twist)
    q_k0, qd_k0 = _legs(plan.pose[0], plan.pose_vel[0])
    steps = (
        ('leg position', float(np.max(np.abs(q_k0 - q_ref))),
         REBASE_TOL_LEG_REV, 'rev'),
        ('leg velocity', float(np.max(np.abs(qd_k0 - qd_ref))),
         REBASE_TOL_LEG_RPS, 'rev/s'),
        ('hand position', abs(float(plan.hand_rev[0]) - float(ref_hand_rev)),
         REBASE_TOL_HAND_REV, 'rev'),
        ('hand velocity',
         abs(float(plan.hand_vel_rps[0]) - float(ref_hand_vel_rps)),
         REBASE_TOL_HAND_RPS, 'rev/s'),
    )
    bad = ['%s step %.4f %s > %.4f' % (name, step, unit, tol)
           for name, step, tol, unit in steps if not step <= tol]
    return '; '.join(bad) if bad else None


def _rebase_fresh_rest(seg, seed: uc.CycleState, t0_before_solve: float,
                       t0_wire_s: float, limits, geom):
    """The REBASE of a fresh REST whose solve outran the wire (I-PLAN-12).

    Returns ``(plan, meta, t0, k_cut, held, refusal)``; ``refusal`` is
    ``None`` or ``(code, message)``.

    * Seed AT REST (:func:`_seed_holds_still`): the machine holds the seed
      over the slide, so the solved plan is the same motion later — ``t0 =
      t0_wire_s`` and the plan is untouched (bit-identical to the pre-I-PLAN-12
      rule).  Reference = the seed.
    * Seed IN MOTION: the machine kept moving over the slide (a fresh origin
      is declared while the running record still has up to ``lead_s`` to
      play, and the seed is that record's commanded state at dispatch), so
      knot 0 of the solved plan is where the machine WAS.  The seed is
      propagated over the slide by DROPPING the plan's first ``k =
      ceil((t0_wire_s - t0_before_solve)/dt)`` knots: ``t0 = t0_before_solve
      + k·dt`` (on the solve's own grid, ``>= t0_wire_s``), knot 0 = the
      solved plan's knot ``k``.  No new solve; the remaining knots are the
      gated plan bit for bit.  Reference = the solved plan evaluated at
      ``t0 - t0_before_solve`` on its own clock.

    Either way knot 0 is then checked against the reference
    (:func:`rebase_discontinuity`) and a mismatch is refused
    :data:`REBASE_DISCONTINUOUS`.

    What that check guards, exactly: in the in-motion branch the reference is
    the solved plan at ``k·dt`` — the SAME knot the cut starts on — so it
    guards the cut arithmetic (``tail_view`` and ``t0 = t_now + k·dt``)
    against regression; it does NOT read the running record and does NOT
    bound the residual between knot 0 and where the wire actually has the
    machine at ``t0`` (the running record's state there, the two plans'
    disagreement over the slide — unmeasured).  In the at-rest branch it
    checks knot 0 against the held seed.
    """
    plan, meta = seg.plan, seg.meta
    dt = float(plan.dt)
    held = _seed_holds_still(seed, limits, geom)
    if held:
        t0, k_cut = float(t0_wire_s), 0
        ref = (np.asarray(seed.pose, dtype=float),
               (np.zeros(6) if seed.pose_vel is None
                else np.asarray(seed.pose_vel, dtype=float)),
               float(seed.hand_rev), float(seed.hand_vel_rps or 0.0))
        cut_plan, cut_meta = plan, meta
    else:
        k_cut = int(math.ceil((t0_wire_s - t0_before_solve) / dt - 1e-9))
        if k_cut > int(plan.n_knots) - 2:
            return (None, None, None, k_cut, held, (
                ORIGIN_TOO_LATE,
                'the REST seeded in motion would be rebased past its own end '
                '(drop %d of %d knots): nothing of it is left to install'
                % (k_cut, int(plan.n_knots))))
        t0 = float(t0_before_solve) + k_cut * dt
        tau = t0 - float(t0_before_solve)
        pose_ref, twist_ref, _acc = plan.state_at(tau)
        hand_ref, hand_vel_ref = plan.hand_at(tau)
        ref = (pose_ref, twist_ref, float(hand_ref), float(hand_vel_ref))
        cut_plan, cut_meta = uc.tail_view(plan, meta, k_cut)
    bad = rebase_discontinuity(cut_plan, *ref, geom=geom)
    if bad is not None:
        return (None, None, None, k_cut, held, (
            REBASE_DISCONTINUOUS,
            'REBASED %s knot 0 is not the state the machine is propagated to '
            'at the new origin (seed %s, %d knot(s) dropped): %s'
            % (seg.kind, 'at rest' if held else 'in motion', k_cut, bad)))
    return cut_plan, cut_meta, t0, k_cut, held, None


@dataclasses.dataclass(frozen=True)
class _Origin:
    """Where a segment of ``kind`` would be planned from — what
    :func:`_segment_origin` derives for :func:`install_segment` and
    :func:`check_segment` alike.  ``refusal`` is ``(code, message)`` when the
    origin itself refuses (``WINDOW_TOO_SHORT``), else ``None``."""

    fresh: bool
    reserved: bool
    seed: Optional[uc.CycleState]
    t0: float
    k_s: int
    t_origin: float
    post_release: bool
    refusal: Optional[Tuple[str, str]] = None
    #: A band REST (:func:`fresh_rest_waits_for_end`): fresh, anchored at the
    #: running record's end; its REBASE slide is capped
    #: (:func:`band_rest_slide_refusal`).
    band_rest: bool = False


def _magazine_splice_refusal(record: Optional[PlanRecord], kind: str,
                             t_now_s: float, lead_s: float, fresh: bool
                             ) -> Optional[Tuple[str, str]]:
    """``(MAGAZINE_NEEDS_REST, message)`` when a splice would touch a MAGAZINE
    (the new segment's or the installed one's), else ``None``."""
    if not fresh and (kind == mt.MAGAZINE or record.meta.kind == mt.MAGAZINE):
        # The magazine throw is formulaic from a STOPPED machine and its meta
        # has no `cup_plan` to splice against (`magazine_throw` module
        # docstring) — nothing splices onto it and it splices onto nothing.
        return (mt.MAGAZINE_NEEDS_REST,
                'a MAGAZINE throw is planned from rest and nothing splices '
                'onto one; the installed %s plan runs until %.3f s (now %.3f s '
                '+ %.3f s lead) — wait for its terminal rest'
                % (record.meta.kind, record.end_s, t_now_s, lead_s))
    return None


def release_shape_splice_refusal(record: Optional[PlanRecord], fresh: bool,
                                 cfg: Optional[SegmentConfig]
                                 ) -> Optional[Tuple[str, str]]:
    """``(RELEASE_SHAPE_MIXED, message)`` when a splice would mix release
    shapes, else ``None`` -- THE enforcement point of C-HAND-5's latch.

    A release's launch rows and the brake tail after it must be planned with
    ONE shape: the stepped release (C-HAND-5) hands the next window a brake
    seed and that window a lowered box top (C-HAND-6), the continuous one
    hands on ``g`` and no margin.  The live plan's releases record the shape
    they were planned with (``ReleaseMark.brake_accel_mm_s2`` set = stepped),
    so a splice into a record holding a release of the OTHER shape than the
    one ``cfg`` plans with is refused: the live segment runs on to its rest
    terminal.  A fresh origin plans from rest and mixes nothing.  The node
    refuses a live ``release_acc_step`` change while a plan streams; this
    closes the gap that fence leaves (a change landing between a solve's
    return and its install)."""
    if fresh or record is None:
        return None
    step = sg.release_acc_step_of(cfg)
    for mark in getattr(record.meta, 'releases', ()) or ():
        if (mark.brake_accel_mm_s2 is not None) != step:
            return (RELEASE_SHAPE_MIXED,
                    'the installed %s plan holds a %s release at %.3f s and '
                    'this segment would plan %s; a splice never mixes release '
                    'shapes (C-HAND-5) -- change release_acc_step between '
                    'Attempts'
                    % (record.meta.kind,
                       'stepped' if mark.brake_accel_mm_s2 is not None
                       else 'continuous', float(mark.t_s),
                       'stepped' if step else 'continuous'))
    return None


def _segment_origin(record: Optional[PlanRecord],
                    seed_rest: Optional[uc.CycleState], kind: str, terminal,
                    t_now_s: float, lead_s: float, fresh: bool,
                    reserve_fresh_lead: bool) -> _Origin:
    """The fresh-vs-splice seed / origin derivation, ONE spelling for
    :func:`install_segment` and :func:`check_segment` (P3a: a check must plan
    from exactly the seed the install will use).  ``lead_s`` is resolved and
    ``fresh`` decided by the caller.  Raises ``ValueError`` (no seed for a
    fresh origin, a malformed terminal) and whatever the planner's seed
    readers raise, for the caller to convert; the order of every check is the
    install's own, so the refusals are the same ones in the same order."""
    if fresh and fresh_rest_waits_for_end(record, kind, t_now_s, lead_s):
        # BUG-95: the record ends inside the REST's window-scaled splice
        # lead but past `t_now + lead_s`. Plan from the record's terminal
        # rest at the record's end (the clamped splice's own seed and origin)
        # as a FRESH origin, so the REBASE rule absorbs a slow solve. The
        # anchor is rounded UP onto the knot grid: a running record that was
        # itself an at-rest REBASED fresh REST ends off the grid, and the node
        # skips its own snap for this case. Between `end_s` and the snapped
        # `t0` (< 1 knot) the wire holds the record's terminal rest, which
        # is this plan's knot 0 exactly (I-INSTALL-1), so the snap is no step.
        t0 = _ceil_to_knot_grid(float(record.end_s))
        return _Origin(True, False,
                       _site_frame_seed(_rest_seed(record), kind, terminal),
                       t0, 0, t0, False, None, True)
    if fresh:
        if seed_rest is not None:
            # I-LEVEL-3: a held Catch reads its seed in the frame the record
            # commanded it in, whichever route the seed came by (BUG-176).
            seed = _held_seed_frame(seed_rest, record, kind, terminal)
        elif record is not None:
            seed = _rest_seed(record)
        else:
            raise ValueError(
                'no record and no seed_rest — a fresh origin needs the '
                'machine state to plan from, and nothing here can invent it')
        # I-LEVEL-4: a human_catch REST is levelled at its rest Site.
        seed = _site_frame_seed(seed, kind, terminal)
        # `reserve_fresh_lead` (see install_segment's docstring): an
        # event-bearing fresh origin sits `lead_s` after dispatch, exactly
        # where a splice's `k_s` would, so the solve has the schedule's own
        # budget and knot 0 is still ahead of the wire when it lands. A REST
        # keeps `t0 = t_now_s` and the rebase rule.
        reserved = bool(reserve_fresh_lead) and kind != REST
        t0 = t_now_s + (lead_s if reserved else 0.0)
        t_origin = t0
        refusal = None
        if reserved:
            window_s = _event_abs_s(kind, terminal) - t_origin
            if window_s < MIN_WINDOW_S - 1e-12:
                refusal = (
                    WINDOW_TOO_SHORT,
                    'a %.3f s window from the reserved fresh origin '
                    '(dispatch + %.3f s lead) to the %s is under the '
                    '%d-knot floor (%.3f s) — the gate has no stencil to '
                    'measure a jerk in'
                    % (window_s, lead_s, kind, MIN_WINDOW_KNOTS,
                       MIN_WINDOW_S))
        return _Origin(True, reserved, seed, t0, 0, t_origin, False, refusal)
    dt = float(record.plan.dt)
    t0 = float(record.t0_s)
    k_s, post_release = splice_knot_for(record, kind, terminal,
                                        t_now_s, lead_s)
    t_origin = t0 + k_s * dt
    window_s = _event_abs_s(kind, terminal) - t_origin
    if window_s < MIN_WINDOW_S - 1e-12:
        return _Origin(False, False, None, t0, k_s, t_origin, post_release, (
            WINDOW_TOO_SHORT,
            'a %.3f s window from the splice (knot %d) to the %s is '
            'under the %d-knot floor (%.3f s) — the gate has no stencil '
            'to measure a jerk in'
            % (window_s, k_s, kind, MIN_WINDOW_KNOTS, MIN_WINDOW_S)))
    seed = (uc.release_state_at_knot(record.plan, record.meta, k_s)
            if post_release
            else uc.state_at_knot(record.plan, record.meta, k_s))
    return _Origin(False, False, seed, t0, k_s, t_origin, post_release)


@dataclasses.dataclass(frozen=True)
class CheckResult:
    """What one :func:`check_segment` evaluation found — never an exception.

    ``planned`` = ``sg.plan_segment`` returned a gated segment; ``code`` is
    ``'OK'`` then (the caller judges ``margin``), else the refusal code;
    ``margin`` is :func:`~jugglebot.motion.skills.admissible.margin` of the
    segment's gate report (or of the refusal's report; ``nan`` without one);
    ``plan_wall_s`` is the planner's own wall time (``0.0`` on a refusal)."""

    planned: bool
    code: str
    message: str
    margin: float
    plan_wall_s: float


#: Start of :func:`check_segment`'s success message: ``skill_node._checker``
#: reads it as proof the emitter ran a CHECK and not an install.
CHECK_OK_PREFIX = 'checked '


def check_segment(record: Optional[PlanRecord],
                  seed_rest: Optional[uc.CycleState],
                  kind: str, terminal, t_now_s: float, *,
                  lead_s: Optional[float] = None,
                  cfg: Optional[SegmentConfig] = None,
                  limits=None, geom=None, warm_start=None,
                  reserve_fresh_lead: bool = False) -> CheckResult:
    """Plan + gate ``terminal`` from the seed :func:`install_segment` would use
    for the same inputs, and report the gate margin — P3a's command-time
    admissibility check (`motion/skills/INVARIANTS.md` I-ADMIT-1).  PURE: no lateness check, no record, no
    splice, no rebase; ``record`` and every input are left untouched.

    Same arguments and the same meaning as :func:`install_segment` (the
    terminal's event is ABSOLUTE on ``t_now_s``'s clock); the fresh-vs-splice
    decision, the snap to the head's release and the seed are
    :func:`_segment_origin`, shared with the install, so its
    ``WINDOW_TOO_SHORT`` / ``MAGAZINE_NEEDS_REST`` refusals come back here
    with the same codes.  A MAGAZINE kind is refused
    :data:`MAGAZINE_NOT_CHECKABLE`.  A
    :class:`~jugglebot.motion.unified_cycle.CycleInfeasible` returns its code
    with the margin of its report; a ``ValueError`` from a malformed terminal
    returns :data:`UNREACHABLE`, as the install does.
    """
    cfg = SegmentConfig() if cfg is None else cfg
    t_now_s = float(t_now_s)
    lead_s = (sch.install_lead_s(kind) if lead_s is None else float(lead_s))
    nan = float('nan')
    if kind == mt.MAGAZINE:
        return CheckResult(False, MAGAZINE_NOT_CHECKABLE,
                           'a MAGAZINE throw is formulaic from rest and is not '
                           'checked', nan, 0.0)
    if limits is None:
        from jugglebot.motion.trajectory.limits import TrajectoryLimits
        gate_limits = TrajectoryLimits.from_config(hw)
    else:
        gate_limits = limits
    try:
        # Inside the `try`, as in `install_segment` (BUG-95 audit (b)).
        fresh = install_is_fresh(record, kind, terminal, t_now_s, lead_s)
        refusal = _magazine_splice_refusal(record, kind, t_now_s, lead_s,
                                           fresh)
        if refusal is None:
            refusal = release_shape_splice_refusal(record, fresh, cfg)
        if refusal is not None:
            return CheckResult(False, refusal[0], refusal[1], nan, 0.0)
        org = _segment_origin(record, seed_rest, kind, terminal, t_now_s,
                              lead_s, fresh, reserve_fresh_lead)
        if org.refusal is not None:
            return CheckResult(False, org.refusal[0], org.refusal[1], nan,
                               0.0)
        seg = sg.plan_segment(
            kind, org.seed,
            _terminal_on_segment_clock(kind, terminal, org.t_origin),
            cfg, limits, geom, warm_start=warm_start)
    except uc.CycleInfeasible as exc:
        m_exc = adm.margin(exc.report, gate_limits)
        return CheckResult(
            False, exc.code,
            exc.outcome() + ('' if exc.report is None else (
                adm.BINDING_TAG + adm.binding_detail(exc.report, gate_limits)
                + ']')),
            m_exc, 0.0)
    except ValueError as exc:
        return CheckResult(False, UNREACHABLE, str(exc), nan, 0.0)
    m = adm.margin(seg.meta.report, gate_limits)
    # BUG-170: a margin refusal names its limiting quantity (log text only;
    # nothing is computed on the passing path).
    binding = ('' if not m < 0.0 else adm.BINDING_TAG + adm.binding_detail(
        seg.meta.report, gate_limits) + ']')
    if org.fresh:
        origin = 'a fresh origin'
    else:
        origin = 'the splice at knot %d%s' % (
            org.k_s, ' (post-release)' if org.post_release else '')
    return CheckResult(True, 'OK',
                       CHECK_OK_PREFIX + '%s from %s: margin %.3f%s' % (
                           kind, origin, m, binding),
                       m, float(seg.meta.plan_wall_s))


def install_segment(record: Optional[PlanRecord],
                    seed_rest: Optional[uc.CycleState],
                    kind: str, terminal, t_now_s: float, *,
                    lead_s: Optional[float] = None,
                    cfg: Optional[SegmentConfig] = None,
                    limits=None, geom=None, warm_start=None,
                    t_install_s: Union[None, float, Callable[[], float]] = None,
                    reserve_fresh_lead: bool = False
                    ) -> Tuple[Optional[PlanRecord], InstallResult,
                               Optional[Segment]]:
    """Plan one skill and put it on the machine — the ONE install path.

    ``terminal`` carries its event time as an ABSOLUTE instant on ``t_now_s``'s
    clock (see :func:`_event_abs_s`); everything below converts it once.

    **Two cases, and the machine's physical state is what chooses.**

    *Fresh origin* — there is no record, or the record's plan has ENDED by the
    time this install could reach the wire (``executor.install_is_fresh``: ``t_now +
    splice_lead_s(...) >= record.end_s``; a REST in the band between the install
    lead and the splice lead is fresh too, but starts at ``record.end_s`` from the
    record's terminal rest, ``fresh_rest_waits_for_end()``; its origin is on the
    knot grid and its REBASE slide is capped at :data:`BAND_REST_SLIDE_CAP_KNOTS`,
    past which it is refused :data:`SPLICE_TOO_LATE`).
    The machine is then holding a terminal REST: a stopped platform over a
    seated ball.  The segment is planned from that rest with ``t0 = t_now_s``
    (a band REST instead takes the grid anchor at the running record's end as
    its ``t0``; the solve time is not skipped over), which is sound for exactly one
    reason — the seed is at rest, so the plan's knot 0 IS where the machine
    still is when the solve finishes, however long it took.  (A moving seed
    has no such property, which is why the splice branch below measures its
    own lateness.)

    That soundness argument covers the SEED, not the ORIGIN TIMESTAMP the
    plan carries onto the wire.  A fresh origin reserves no lead the way a
    splice's ``k_s`` does, so once the solve (plus whatever transit follows)
    outruns :data:`~jugglebot.motion.skills.schedule.FRESH_REST_REBASE_S` (for a
    REST: the wire-read margin at emit lead 0, the Hand's resume budget less
    the emit-lead-dependent first-knot gap at lead 1; a fresh THROW/CATCH keeps
    the wire-read margin), the block reaches the firmware's
    scheduled lane with knot 0
    already behind it — 2026-09-28 R4 sitting-1 fact 5: a reload's opening
    REST (6.6 s, hand 8.87 -> 0.31 rev) solved in 381 ms, the scheduled block
    arrived ~0.4 s into its own profile, the firmware's resume check
    (``SCHED_RESUME_TOL_POS_HAND_REV`` 0.05 rev against the HELD hand)
    refused every frame, and the deviation guard E-STOPPED on a hand that
    never received a command.  So AFTER the solve, this branch re-reads the
    clock exactly as the splice branch does (:data:`ORIGIN_TOO_LATE` below)
    and, if the origin has gone stale:

    * kind ``REST`` — REBASED, not re-solved (:func:`_rebase_fresh_rest`).
      From a seed AT REST: ``t0`` moves to ``t_inst + WIRE_READ_KNOTS·dt``
      and the plan is unchanged — a REST from rest is the same motion later
      and carries no absolute event.  From a seed IN MOTION (a fresh REST is
      dispatched while the running record still streams, e.g. the settle
      after a Feed catch, seeded with the Hand still riding down the stroke)
      that premise is false: the machine kept moving over the slide, so the
      plan's first ``k = ceil(slide/dt)`` knots are DROPPED and ``t0 =
      t_now + k·dt`` — knot 0 is where the seed's own motion has got to.
      I-PLAN-12: either way knot 0 must match that propagated state within
      the firmware's resume tolerances, else :data:`REBASE_DISCONTINUOUS`
      (2026-10-23: sliding an in-motion plan whole put a +0.52/+0.67 rev
      Hand step on the wire 0.1 s after two Feed catches).
    * kind ``THROW`` / ``CATCH`` — REFUSED :data:`ORIGIN_TOO_LATE`.  These
      carry an absolute event (the release or the landing is a real instant
      the rest of the schedule, the tracker and the ball's flight all agree
      on), so the origin cannot be silently pushed later the way a REST's can.

    **``reserve_fresh_lead=True`` — the live rule for an event-bearing fresh
    origin (2026-10-02, R5 sitting 2: 3 of 7 Ball-Butler-fed columns attempts
    refused ``ORIGIN_TOO_LATE`` at ball A's first throw on solves of 76-84
    ms).**  The default above pins ``t0 = t_now_s`` BEFORE the solve, so the
    dispatch lead the schedule reserved (``Skill.dispatch_s = t_abs - window
    - lead``) silently becomes extra WINDOW (the live THROW planned 0.600 s
    for a 0.4 s ``launch_s``) and the solve is left only the wire
    margin (``WIRE_READ_KNOTS*dt``, 75 ms at emit lead 0) — and every solve under that margin still SKIPS the plan's first
    ``solve + <=1`` knot(s), because nothing reaches the wire before the
    install: a commanded step on the hand (measured offline at the R5
    operating point, ``scratchpad/probe_fresh_origin.py``: 0.015-0.07 rev and
    0.7-1.4 rev/s for a 50-100 ms skip of a from-rest THROW, over the
    firmware's 0.005 rev / 0.5 rev/s promotion tolerance).  With the flag set
    a THROW/CATCH fresh origin is planned EXACTLY as a splice is:

    * ``t0 = t_now_s + lead_s`` — the origin sits where a splice's ``k_s``
      would (the first instant ``lead_s`` ahead of dispatch), so the planned
      window is the schedule's own ``window_s`` less the dispatch lateness,
      i.e. the window ``plan_columns_first_cycle`` already certifies (``t_abs - window_s``), not ``window_s + lead``;
    * refused :data:`ORIGIN_TOO_LATE` by the SPLICE's own arithmetic with
      ``k_s = 0`` on that origin — ``0 <= floor((t_inst - t0)/dt) +
      WIRE_READ_KNOTS`` — so the solve budget is ``lead_s - WIRE_READ_KNOTS·dt``
      = :data:`~jugglebot.motion.skills.schedule.SOLVE_BUDGET_KNOTS` knots
      (150 ms at ``LEAD_S``), the same budget every splice has — and 250 ms
      for a THROW, whose default ``lead_s`` is
      :data:`~jugglebot.motion.skills.schedule.FRESH_THROW_LEAD_S` since
      2026-10-16 (``schedule.install_lead_s``: the schedule dispatches a THROW
      by the same lead, so ``t0`` is still the skill's own splice base);
    * between the install and ``t0`` the machine HOLDS: ``CyclePlan.state_at``
      / ``hand_at`` / ``hand_accel_at`` return knot 0's boundary conditions
      for ``t <= 0`` (``cycle_plan.py`` ``_locate``), and knot 0 of a plan
      seeded at rest IS the held pose with zero velocity and zero cubic
      acceleration, so the emitter streams the rest it was already streaming
      and hands over to the plan at ``t0`` on the same cubic — no knot is
      ever skipped, nothing moves before ``t0``, and the feedforward path
      (leg torque FF, hand ``J·α``) sees ``α = 0`` until the plan's own first
      span.

    A REST ignores the flag (it keeps the rebase rule above: it carries no
    event, so sliding its origin costs nothing).  The flag is opt-in because
    offline callers (sweeps, the bench rehearsal, most tests) pass the WINDOW
    START as ``t_now_s`` and mean "plan from here"; the live node and the sim
    gate pass the DISPATCH instant and set it.

    *Splice* — the previous segment is still streaming.  The new window opens at
    ``k_s = splice_knot(meta, τ, lead_s)``, the first knot at least ``lead_s``
    ahead of now, seeded by ``state_at_knot`` and joined by ``splice_at``.  The
    head is carried bit for bit, so whatever the emitter has already sent stays
    sent.

    **Three refusals this function owns, one physical fact each.**

    * :data:`WINDOW_TOO_SHORT` — the splice knot is within
      ``MIN_WINDOW_KNOTS·dt`` of the event: the QP has fewer knots to reach the
      release/touch-down than the gate needs to measure a jerk at all.
    **A splice at or before the head's last release snaps to that release.**
    ``k_s <= k_rel + n_detach`` means the ring is handing this segment the ball
    it has just thrown, so ``k_s`` becomes ``k_rel`` and the seed is
    :func:`~jugglebot.motion.unified_cycle.release_state_at_knot` rather than
    ``state_at_knot`` — see :func:`_snap_to_release`, and
    :attr:`InstallResult.seeded_post_release` for what it reports.  Both
    refusals below are measured on the SNAPPED knot.

    * :data:`SPLICE_TOO_LATE` — the solve finished after the wire had already
      read past ``k_s``; or a band REST's REBASE would slide it past
      :data:`BAND_REST_SLIDE_CAP_KNOTS` (:func:`band_rest_slide_refusal`).
      Checked AGAINST A FRESH CLOCK READ taken AFTER the
      solve (``t_install_s`` is a clock CALLABLE — the ROS shell passes
      ``time.perf_counter`` — evaluated here once the segment exists; a float
      is accepted for tests that inject the lateness) rather than against
      ``t_now_s``, because the whole question is how long the solve took:
      ``k_s`` must still be more than :data:`WIRE_READ_KNOTS` knots ahead of the
      install instant.  Without it a slow solve silently rewrites trajectory the
      Teensy is interpolating — a step command on six legs.

    * :data:`ORIGIN_TOO_LATE` — the FRESH-origin twin of the refusal above:
      the solve outran :data:`WIRE_READ_KNOTS` knots of margin on an
      event-bearing (``THROW``/``CATCH``) segment planned from rest, so knot 0
      would already be old at the wire and there is no later knot to move the
      event to without moving the event itself.  A ``REST`` whose solve outran
      its own, shorter threshold (:data:`FRESH_REST_REBASE_S`: the Hand's
      resume budget, equal to the wire read only at emit lead 0) is REBASED
      instead (see *Fresh origin* above) rather than refused, because it
      carries no event to protect.

    Every :class:`~jugglebot.motion.unified_cycle.CycleInfeasible` and every
    ``ValueError`` from a malformed terminal becomes a refusing
    :class:`InstallResult`; nothing propagates but a programming error, because
    a caller that must branch on an exception type is a caller that will one day
    forget to.

    Returns ``(new_record_or_None, result, segment_or_None)``.  On a refusal the
    record is the one passed in (unchanged) and the segment is ``None``.
    """
    cfg = SegmentConfig() if cfg is None else cfg
    t_now_s = float(t_now_s)
    # `None` = the per-kind rule (`schedule.install_lead_s`: FRESH_THROW_LEAD_S
    # for a THROW, LEAD_S otherwise) -- the SAME number the schedule
    # dispatched the skill by, so the reserved origin lands on the skill's own
    # splice base and the planned window is the schedule's (2026-10-16).
    lead_s = (sch.install_lead_s(kind) if lead_s is None else float(lead_s))
    try:
        # Inside the `try` (BUG-95 audit (b)): `install_is_fresh` reads the
        # terminal's event instant (`splice_lead_s`), so a malformed terminal
        # raises here and is the same UNREACHABLE refusal as everywhere else.
        fresh = install_is_fresh(record, kind, terminal, t_now_s, lead_s)
        refusal = _magazine_splice_refusal(record, kind, t_now_s, lead_s,
                                           fresh)
        if refusal is None:
            refusal = release_shape_splice_refusal(record, fresh, cfg)
        if refusal is not None:
            return record, InstallResult(
                False, refusal[0], refusal[1], 0.0), None
        org = _segment_origin(record, seed_rest, kind, terminal, t_now_s,
                              lead_s, fresh, reserve_fresh_lead)
        if org.refusal is not None:
            return record, InstallResult(
                False, org.refusal[0], org.refusal[1], 0.0), None
        seed, t0, k_s, t_origin = org.seed, org.t0, org.k_s, org.t_origin
        reserved, post_release = org.reserved, org.post_release

        if kind == mt.MAGAZINE:
            seg = mt.plan_magazine(
                seed, _terminal_on_segment_clock(kind, terminal, t_origin),
                cfg, limits, geom)
        else:
            seg = sg.plan_segment(
                kind, seed, _terminal_on_segment_clock(kind, terminal, t_origin),
                cfg, limits, geom, warm_start=warm_start)

        # I-EXCH-4 (the joined upgrade): THIS plan is the verdict.  The
        # margin is read off the segment just solved, before any lateness
        # test or splice, so a refusal leaves ``record`` untouched and the
        # plan that passes is, bit for bit, the plan installed below.
        req_margin = math.nan
        if bool(getattr(terminal, 'require_margin', False)):
            from jugglebot.motion.trajectory.limits import TrajectoryLimits
            gate_limits = (TrajectoryLimits.from_config(hw) if limits is None
                           else limits)
            req_margin = float(adm.margin(seg.meta.report, gate_limits))
            if not req_margin >= 0.0:     # NaN (no report) refuses too
                return record, InstallResult(
                    False, MARGIN,
                    'the plan installed only at margin >= 0 came out at '
                    'margin %.3f%s; nothing installed'
                    % (req_margin, adm.BINDING_TAG + adm.binding_detail(
                        seg.meta.report, gate_limits) + ']'),
                    float(seg.meta.plan_wall_s), margin=req_margin), None

        if fresh:
            # The seed is sound regardless of how long the solve took (see the
            # docstring's *Fresh origin* section) — but the ORIGIN TIMESTAMP
            # this plan carries onto the wire is not, because `t0` was fixed
            # to `t_now_s` BEFORE the solve and a fresh origin reserves no
            # lead the way a splice's `k_s` does. Re-read the clock the SAME
            # way the splice branch below does (a callable evaluated once the
            # segment exists, so a float still lets tests inject the
            # lateness) and check whether the solve (plus whatever transit
            # follows) has already spent the wire-read margin that protects
            # a splice (a fresh REST: `FRESH_REST_REBASE_S`, which is that
            # margin at lead 0 and the Hand's resume budget at lead 1).
            t0_before_solve = t0
            dt = float(seg.plan.dt)
            t_inst = (t_now_s if t_install_s is None
                      else float(t_install_s()) if callable(t_install_s)
                      else float(t_install_s))
            # TWO different uses of the wire read, split (INVARIANTS I-WIRE-7):
            # `wire_margin_s` is how old a rebased origin will be at the wire
            # (target + staleness); `rebase_threshold_s` is how long a solve
            # may run before a fresh origin is rebased (REST) or refused
            # (THROW/CATCH). They are equal at emit lead 0 (75 ms) and differ
            # at lead 1 (100 vs 50 ms) for a REST: the 50 ms protects the
            # Hand's opening-REST handover only, so a fresh THROW/CATCH (no
            # handover; the sim/offline path) keeps the wire-read margin.
            wire_margin_s = WIRE_READ_KNOTS * dt
            rebase_threshold_s = (FRESH_REST_REBASE_S if kind == REST
                                  else wire_margin_s)
            if reserved:
                # The SPLICE's own test with `k_s = 0` on the reserved origin
                # (one rule, two branches): knot 0 must still be ahead of the
                # last knot the wire has read by the install instant. Inside
                # that, the emitter streams knot 0 (= the held rest) until
                # `t0` and no knot of this plan is ever skipped.
                solve_s = t_inst - t_now_s
                budget_s = lead_s - wire_margin_s
                k_wire = int(math.floor((t_inst - t0) / dt)) + WIRE_READ_KNOTS
                if 0 <= k_wire:
                    return record, InstallResult(
                        False, ORIGIN_TOO_LATE,
                        'the solve took %.3f s, past the %.3f s solve budget a '
                        'fresh %s reserves (origin %.3f s after dispatch, less '
                        'the %d-knot wire read): knot 0 would already be '
                        'behind the wire, so the plan\'s first knots would be '
                        'skipped — a commanded step off the held lane'
                        % (solve_s, budget_s, kind, lead_s, WIRE_READ_KNOTS),
                        float(seg.meta.plan_wall_s)), None
                new_record = PlanRecord(plan=seg.plan, meta=seg.meta, t0_s=t0)
                return new_record, InstallResult(
                    True, 'OK',
                    'fresh origin: %s over %.3f s from rest, origin +%.3f s '
                    'after dispatch (solve %.3f s of a %.3f s budget)'
                    % (kind, seg.plan.total_duration, t0 - t_now_s, solve_s,
                       budget_s),
                    float(seg.meta.plan_wall_s), splice_k=0, t0_s=t0,
                    event_t_s=float(seg.event_t_s or 0.0),
                    seeded_post_release=False, margin=req_margin), seg
            solve_s = t_inst - t0_before_solve
            if org.band_rest:
                # BUG-95 band REST (TKT-76 option 1). Its anchor `t0` (the
                # running record's end, on the grid) can still be AHEAD of
                # the wire at install, like a reserved origin, so it takes
                # the splice's own test with `k_s = 0`: knot 0 must be
                # ahead of the last knot the wire has read. When it is not,
                # the REST slides by the fewest whole knots that put knot 0
                # ahead again (`k_wire + 1`): never a knot of the plan
                # skipped, always on the grid. That is the old clamped
                # splice's cliff exactly (it refused for every `k_wire >=
                # 0`), so slide 0 accepts exactly the solves it accepted,
                # with the same plan on the wire from `t0`, and a slide of
                # 1..BAND_REST_SLIDE_CAP_KNOTS replaces its SPLICE_TOO_LATE;
                # past the cap the refusal stands.
                k_wire = int(math.floor((t_inst - t0) / dt)) + WIRE_READ_KNOTS
                slide_knots = max(0, k_wire + 1)
                refusal = band_rest_slide_refusal(slide_knots)
                if refusal is not None:
                    return record, InstallResult(
                        False, refusal[0], refusal[1],
                        float(seg.meta.plan_wall_s)), None
                t0_wire = t0 + slide_knots * dt
            else:
                t0_wire = t_inst + wire_margin_s
            if (t0_wire > t0 + 1e-12 if org.band_rest
                    else solve_s - rebase_threshold_s > 0.0):
                # `t_inst + wire_margin_s` is how old the origin will be once
                # the wire actually starts reading this block (the same
                # worst-case margin `k_wire` budgets for a splice) — this is
                # the number fact 5 measured as "the origin ~0.4 s in the
                # past".
                staleness_s = solve_s + wire_margin_s
                if kind == REST:
                    # REBASE, not re-solve: a REST carries no absolute event,
                    # so its origin may slide past the wire. From a seed AT
                    # REST the plan is the same motion later and is kept
                    # whole; from a seed IN MOTION the machine kept moving
                    # over the slide, so the plan's head is DROPPED to the
                    # knot the new origin lands on (I-PLAN-12, 2026-10-23:
                    # sliding the whole plan replayed the stale in-motion
                    # seed — a +0.52/+0.67 rev Hand step after a Feed catch).
                    # Either way knot 0 is checked against the propagated
                    # state and a mismatch is refused, never clipped.
                    plan_r, meta_r, t0, k_cut, held, refusal = \
                        _rebase_fresh_rest(seg, seed, t0_before_solve,
                                           t0_wire, limits, geom)
                    if refusal is not None:
                        return record, InstallResult(
                            False, refusal[0], refusal[1],
                            float(seg.meta.plan_wall_s)), None
                    if k_cut:
                        seg = dataclasses.replace(seg, plan=plan_r,
                                                  meta=meta_r)
                    new_record = PlanRecord(plan=seg.plan, meta=seg.meta,
                                            t0_s=t0)
                    return new_record, InstallResult(
                        True, 'OK',
                        'fresh origin REBASED +%.3f s: %s (%s over %.3f s '
                        'from %s; solve %.3f s)%s%s'
                        % (t0 - t0_before_solve,
                           ('the wire read outran the running record\'s end'
                            if org.band_rest else
                            'the solve outran the %.3f s rebase threshold'
                            % rebase_threshold_s),
                           kind, seg.plan.total_duration,
                           'rest' if held else 'a seed in motion',
                           (t_inst - t_now_s if org.band_rest else solve_s),
                           ('' if not k_cut else
                            '; seed propagated: first %d knot(s) dropped'
                            % k_cut),
                           ('' if not org.band_rest else
                            '; band REST anchored at the running record\'s '
                            'end, installed %+.3f s from it, slide %d of at '
                            'most %d knots'
                            % (t_inst - t0_before_solve,
                               int(round((t0 - t0_before_solve) / dt)),
                               BAND_REST_SLIDE_CAP_KNOTS))),
                        float(seg.meta.plan_wall_s), splice_k=0, t0_s=t0,
                        event_t_s=float(seg.event_t_s or 0.0),
                        seeded_post_release=False, margin=req_margin), seg
                return record, InstallResult(
                    False, ORIGIN_TOO_LATE,
                    'the solve took %.3f s, the first knot would be %.3f s '
                    'old at the wire, and the firmware refuses a scheduled '
                    'block discontinuous with the held lane'
                    % (solve_s, staleness_s),
                    float(seg.meta.plan_wall_s)), None
            new_record = PlanRecord(plan=seg.plan, meta=seg.meta, t0_s=t0)
            return new_record, InstallResult(
                True, 'OK',
                'fresh origin: %s over %.3f s from rest%s'
                % (kind, seg.plan.total_duration,
                   ('' if not org.band_rest else
                    ' (band REST anchored at the running record\'s end, '
                    '+%.3f s after dispatch)' % (t0 - t_now_s))),
                float(seg.meta.plan_wall_s), splice_k=0, t0_s=t0,
                event_t_s=float(seg.event_t_s or 0.0),
                seeded_post_release=False, margin=req_margin), seg

        dt = float(record.plan.dt)
        t_inst = (t_now_s if t_install_s is None
                  else float(t_install_s()) if callable(t_install_s)
                  else float(t_install_s))
        k_wire = int(math.floor((t_inst - t0) / dt)) + WIRE_READ_KNOTS
        if k_s <= k_wire:
            return record, InstallResult(
                False, SPLICE_TOO_LATE,
                'the solve took %.3f s and the wire has read to knot %d; splice '
                'knot %d is no longer ahead of it (%.3f s of plan already '
                'emitted, budget %.3f s from dispatch) — the head would be '
                'rewritten under the emitter'
                % (t_inst - t_now_s, k_wire, k_s, t_inst - t0,
                   max(0.0, (k_s - WIRE_READ_KNOTS) * dt - (t_now_s - t0))),
                float(seg.meta.plan_wall_s)), None

        plan, meta = uc.splice_at(record.plan, record.meta, k_s,
                                  seg.plan, seg.meta, limits, geom)
        new_record = PlanRecord(plan=plan, meta=meta, t0_s=t0)
        return new_record, InstallResult(
            True, 'OK',
            'spliced %s at knot %d (%.3f s on the plan clock)'
            % (kind, k_s, k_s * dt),
            float(meta.plan_wall_s), splice_k=k_s, t0_s=t0,
            event_t_s=(k_s * dt + float(seg.event_t_s or 0.0)),
            seeded_post_release=post_release, margin=req_margin), seg
    except uc.CycleInfeasible as exc:
        if bool(getattr(terminal, 'require_margin', False)):
            # I-EXCH-4: the upgrade's refusal names its binding quantity
            # (log text only, as `check_segment`'s does; BUG-170)
            from jugglebot.motion.trajectory.limits import TrajectoryLimits
            gl = (TrajectoryLimits.from_config(hw) if limits is None
                  else limits)
            return record, InstallResult(
                False, exc.code, exc.outcome() + (
                    '' if exc.report is None else (
                        adm.BINDING_TAG + adm.binding_detail(exc.report, gl)
                        + ']')),
                0.0, margin=float(adm.margin(exc.report, gl))), None
        return record, InstallResult(False, exc.code, exc.outcome(), 0.0), None
    except ValueError as exc:
        return record, InstallResult(False, UNREACHABLE, str(exc), 0.0), None


class SkillExecutor:
    """Walk a :class:`Schedule` against a wall clock, dispatching each skill.

    The executor holds NO plan.  It decides *when* a skill is due, builds the
    terminal that describes it, hands both to ``installer`` and records what came
    back.  ``installer`` has one signature —
    ``installer(kind, terminal, t_now_s, ball_id=...) -> InstallResult`` — so the
    sim gate wraps :func:`install_segment` over a local :class:`PlanRecord` and
    the ROS node wraps a service call, with no second copy of the policy below.

    **A refusal ENDS THE ATTEMPT, and does not stop the machine.**  Every segment
    is rest-terminal (``segments``' invariant), so whatever is streaming when a
    refusal lands already ends at rest: the safe thing is to dispatch nothing
    further and let it run out.  Continuing instead would put the NEXT skill's
    segment on a plan whose predecessor never installed — a catch aimed from a
    pose the machine is not in.

    The one exception is a CATCH RE-SEND (the tracker refined a landing already
    committed): its refusal leaves the committed catch standing, which is a
    strictly better plan than none, so the attempt continues and the refusal is
    logged.

    **The executor holds no lead.**  Each :class:`~jugglebot.motion.skills.
    schedule.Skill` carries its own (``Skill.lead_s``), because a segment that
    follows a release can be dispatched earlier without moving its splice knot
    and one whose splice tracks its dispatch cannot — an executor-wide lead
    would have to be the smaller of the two for every skill.

    **R3: the learner and outcome capture -- both optional.**
    Since P1 (2026-11-06) the live ``learner`` is a
    :class:`~jugglebot.motion.skills.learner.Learner` (``takes_context``):
    every query takes a :class:`~jugglebot.motion.skills.learner.ThrowContext`
    built by :meth:`_throw_context`, its command is capped about its MODEL
    command by the Learner itself, and that model command is the fallback of
    the online check. The older duck type below (``takes_context`` absent)
    is still served exactly as before, with the 4-wide ``x``.
    ``learner`` (an object exposing ``command(x, y_d) -> (3,)``, e.g. a
    ``memory.Memory`` bound to its ``LearnerConfig`` via a lambda at the call
    site; optionally ``predict(x, u, y_d)`` for the catch prior and
    ``local_model(x, y_d) -> (u_bar, D, d) | None``, the fit the online check's
    stand-in is planned at, :meth:`_forward_model_xy`) is consulted ONCE per
    released ball, at the releasing skill's first dispatch
    (:meth:`_command_u`); a CATCH re-send reuses that command rather than
    recomputing it, because the command must not change late in a transit
    (plan § 0). No ``learner`` ⇒ the command is the identity prior (``u = y_d``
    exactly, R2's behaviour).
    ``observer`` (``(ball_id, t_abs_s) -> str``, the possession evidence at
    that instant) and ``on_experience``
    (called with one ``memory.Experience`` per released ball, in schedule
    order) drive outcome capture (:meth:`_advance_outcomes`), which keeps
    running after ``attempt_ended`` — see :attr:`done`.

    **R3: the precondition ladder — also optional, gated by ``observations``.**
    ``observations`` (``(t_abs_s) -> Observations``, a snapshot of the whole
    machine at one tick — mocap, hand, level and ball state, plus whether the
    streaming mode that owns the platform is still active) turns on every
    PORT@R3 row of ``INVARIANTS.md`` § 8 in one switch: :func:`precondition_
    refusals` before each THROW/CATCH dispatch (:meth:`_dispatch`), the
    ``ABORTED_MODE_CHANGED`` check every tick (:meth:`tick`), and the
    ``ABORTED_NO_RELEASE`` check on every pending release
    (:meth:`_advance_release_evidence`). No ``observations`` ⇒ none of the
    three run and the executor behaves exactly as R2 left it — the sim gate
    and every pre-R3 caller need not change. ``observer`` is untouched by
    this: it keeps its one job, possession evidence for outcome capture, and
    :meth:`_advance_release_evidence` reads it for the SAME reason
    (``EVIDENCE_EMPTY`` is release evidence, ``EVIDENCE_SEATED`` is caught
    evidence — one sensor, two questions, no second callable).

    **P3a: the command-time admissibility check -- optional, gated by
    ``checker``.** ``checker(kind, terminal, t_abs_s, *, ball_id) ->
    admissible.CommandVerdict`` has ``installer``'s call shape and plans +
    gates a terminal WITHOUT installing it (the node's ``check_only``
    InstallSegment, the sim gate's ``check_segment`` twin). With a
    ``checker`` the command is the ONLINE one (:meth:`_resolve_catch_command`
    for a CATCH carrying a throw, :meth:`_resolve_throw_envelope` for a plain
    THROW and the Holding start). No ``checker`` ⇒ no admissibility check at all:
    the command is the Learner's authority-clipped candidate (``y_d`` without
    a Learner), never clipped and never refused here -- the sim runs and the
    unit tests without a checker rely on it. (Until 2026-11-06, P3c, that
    path consulted an offline admissible box; it is retired.)
    """

    def __init__(self, schedule: Schedule,
                 installer: Callable[..., InstallResult], *,
                 tracker: Optional[Callable[[int], Optional[Landing]]] = None,
                 catch_aim_source: str = AIM_TRACKER,
                 catch_freeze_s: float = CATCH_FREEZE_S,
                 resend_min_interval_s: float = 0.025,
                 resend_pos_tol_mm: float = 10.0,
                 resend_t_tol_s: float = 0.010,
                 resend_max_per_catch: int = 2,
                 learner=None,
                 checker: Optional[Callable[..., 'adm.CommandVerdict']] = None,
                 early_command: bool = True,
                 lateral_authority_m: Optional[float] = None,
                 hop_lateral_authority_m: Optional[float] = None,
                 catch_outward_authority_m: Optional[float] = None,
                 catch_inward_authority_m: Optional[float] = None,
                 observer: Optional[Callable[[int, float], str]] = None,
                 on_experience: Optional[Callable[[Experience], None]] = None,
                 observations: Optional[Callable[[float], Observations]] = None,
                 dispatch_lookahead_s: float = 0.0,
                 seat_window: Optional[Callable[[float, float],
                                                Optional[SeatWindow]]] = None,
                 catch_bump_enabled: bool = False,
                 bumper: Optional[Callable[..., 'bmp.BumpResult']] = None,
                 contact_probe: Optional[Callable[[float, float],
                                                  Optional[float]]] = None,
                 catch_time_offset_s: float = 0.0,
                 planner_mode: str = uc.PLANNER_MODE_DEFAULT,
                 carry_zvd: bool = sg.CARRY_ZVD_DEFAULT,
                 beat_checker: Optional[Callable[[Schedule, int],
                                                 Optional[str]]] = None):
        self.schedule = schedule
        #: P4 (D-P4-4): ``beat_checker(candidate_schedule, first_changed_idx)
        #: -> None | refusal str``, consulted by :meth:`request_beat_change`
        #: on a compiled candidate before it replaces :attr:`schedule` (the
        #: planner walk; the sim binds ``nominate``).  ``None`` = no walk.
        self.beat_checker = beat_checker
        #: The lowest first-changed Skill index of every ACCEPTED beat change
        #: (``None`` = the stream runs as compiled).  :meth:`_throw_context`
        #: reads the Skill's own dwell from here on (deliverable C).
        self._beat_from_idx: Optional[int] = None
        #: The identity band's beat after a change (:meth:`_identity_beat_s`;
        #: ``None`` = ``schedule.beat_s``, bit-identical to before P4).
        self._identity_beat: Optional[float] = None
        #: Set by :meth:`stop_terminals`: the caller is stopping the Attempt.
        self._stop_requested = False
        #: ``contact_probe(t0, t1)`` -> wall stamp of the first hand
        #: velocity KICK (cup struck by the ball) inside ``[t0, t1]``, or
        #: ``None`` (no kick / the history does not cover the span).  For the
        #: operator's ``contact`` / ``settle`` only (:mod:`report`) -- it
        #: reaches no gate and no learner row.
        self.contact_probe = contact_probe
        #: DEBUG catch-time offset (s), added to the touch-down time of
        #: EVERY catch plan this executor builds (:meth:`_clamp_lateral_to_
        #: schedule`'s single funnel -- dispatch and every live re-send alike,
        #: so a re-send never "re-applies" or undoes it).  0.0 is a no-op
        #: (bit-identical).  The shifted plan goes through the same
        #: installer / ``validate_cycle`` path as any other catch.
        self.catch_time_offset_s = float(catch_time_offset_s)
        #: Feed-catch (Ball Butler) observation lines for the node to log.
        self.feed_reports: List[FeedCatchReport] = []
        #: REPORT-ONLY (IDEA-21, TKT-66): the (x, y) mm point Ball Butler was
        #: AIMED at for the Feed, the target of the Feed's landing score.
        #: ``None`` = the Feed's ``landing_prior.pos_mm`` (a plain ``reload``
        #: Feed: Ball Butler's announcement IS the aim point). A Columns Feed
        #: sets it to the raw announcement, because its ``landing_prior`` is
        #: walked forward by ``columns_feed_bb_bias_mm`` for the Catch and
        #: that walk is not the thrower's aim. The score target is the point
        #: Ball Butler was asked to hit, ``aim_site - columns_feed_bb_bias_mm``,
        #: which it announces; with a configured bias the Feed score therefore
        #: includes Ball Butler's own landing bias, by the owner's TKT-66
        #: answer. Nothing the planner, the Catch,
        #: the learner or the wire reads looks at this.
        self.feed_score_target_xy_mm: Optional[Tuple[float, float]] = None
        #: The late catch re-aim BUMP (I-CATCH-5, :mod:`.bump`) — OFF unless the
        #: caller enables it for a pattern in ``bump.BUMP_ENABLED_PATTERNS``
        #: (columns family only, owner 2026-10-16; hop/reload stay off until a
        #: matching-record capture passes the replay).  Live (G2): past the snap
        #: band :meth:`_resend_live_catch` routes a carried catch's re-aim to
        #: :attr:`bumper` instead of the raw re-solve.
        self.catch_bump_enabled = bool(catch_bump_enabled)
        #: ``bumper(idx, ball_id, delta_xy_mm, t_catch_abs_s, t_dispatch_s) ->
        #: bump.BumpResult`` — the apply half of a bump, on whoever holds the
        #: record: ``trajectory/install_segment`` ``KIND_BUMP`` on hardware
        #: (``skill_node._bumper``), :func:`bump.bump_record` over the local
        #: record in the sim gate.  ``None`` = the bump path is off whatever
        #: :attr:`catch_bump_enabled` says (the executor has no record).
        self.bumper = bumper
        #: ``idx -> |Δ|`` of the last gate-refused (BUMP-WINDOW) bump: a retry
        #: waits until the fitted Δ has shrunk by :attr:`resend_pos_tol_mm`.
        self._bump_refused_mm = {}
        self.installer = installer
        self.tracker = tracker
        if catch_aim_source not in AIM_SOURCES:
            raise ValueError('catch_aim_source must be one of %r, not %r'
                             % (list(AIM_SOURCES), catch_aim_source))
        #: :data:`AIM_SCHEDULE` / :data:`AIM_TRACKER`.
        self.catch_aim_source = str(catch_aim_source)
        #: The aim label (``_catch_aim``'s) of the CATCH whose dispatch is
        #: building its terminal -- read only by the one ``ADMISSIBILITY-
        #: LANDING`` note (BUG-87); never a decision input.
        self._dispatch_aim_label = ''
        self.catch_freeze_s = float(catch_freeze_s)
        self.resend_min_interval_s = float(resend_min_interval_s)
        #: How far a later fit must move the committed landing before a
        #: re-aim is worth a solve — 10.0 mm / 0.010 s (owner 2026-09-18).
        #: The catch's timing cliff is ~20 ms wide: the ball seated
        #: +0.015 s after the scheduled landing on the two catches that
        #: bounced off the cup and +0.104 s on the four that seated smoothly
        #: (2026-09-17, ``tools/probes/late_catch_bag_probe``), so half that
        #: cliff is the smallest move worth acting on, and 10 mm is inside
        #: the cup. One re-solve costs 25-130 ms of orchestrator time on the
        #: loaded Jetson (six ``SPLICE_TOO_LATE`` at the 2026-09-17 23:49
        #: sitting), so a tolerance below the tracker's own noise — the
        #: pre-2026-09-18 1.0 mm / 0.002 s pair — spends that budget on
        #: jitter and moves the aim nowhere.
        self.resend_pos_tol_mm = float(resend_pos_tol_mm)
        self.resend_t_tol_s = float(resend_t_tol_s)
        #: The most re-aims ONE catch may pay for. Two, because the fit
        #: converges once and then only sharpens: a third solve buys less
        #: than the 25-130 ms it costs, and an estimate that jitters across
        #: the tolerance could otherwise spend the whole splice budget of
        #: the catch it is refining.
        self.resend_max_per_catch = int(resend_max_per_catch)
        self.learner = learner
        #: P3a: the online admissibility check (class docstring). ``None`` =
        #: no check: the command is the Learner's authority-clipped candidate.
        self.checker = checker
        #: P3a: with a checker, compute and check a CATCH-with-throw's command
        #: in the idle slot BEFORE its dispatch (:meth:`_early_command`, the
        #: tick rule); ``False`` = always at the dispatch instant (the A/B).
        self.early_command = bool(early_command)
        #: ``idx -> _EarlyCommand``: the early resolution of the NEXT
        #: CATCH-with-throw, consumed (popped) by its dispatch's
        #: :meth:`_resolve_catch_command`. At most one entry per skill: its
        #: presence is also the "already tried early" mark.
        self._early_by_idx: Dict[int, _EarlyCommand] = {}
        #: The segment planner ('level' | 'pose', ``uc.PLANNER_MODES``) this
        #: session runs: ``skill_node`` sets it from its ``planner_mode``
        #: parameter; the same value rides on every InstallSegment request (a
        #: later unit wires that).
        if planner_mode not in uc.PLANNER_MODES:
            raise ValueError('planner_mode must be one of %r, not %r'
                             % (uc.PLANNER_MODES, planner_mode))
        self.planner_mode = str(planner_mode)
        #: carry-ring-zvd P1c: the twin of skill_node's live ``carry_zvd``
        #: parameter.
        self.carry_zvd = bool(carry_zvd)
        #: How far (m, per axis) the learner's THROW command, and a tracker
        #: CATCH aim (:meth:`_clamp_lateral_to_schedule`), may move the
        #: commanded/aimed landing AWAY from the schedule's desired offset
        #: ``y_d``. ``None`` = no clamp on the learner (the online check, when wired,
        #: is its only bound), and the tracker aim is unclamped. ``0.0`` (the live default, owner
        #: 2026-09-16) pins the lateral command to ``y_d`` and lets the learner
        #: correct FLIGHT only: a 4 mm lateral aim command made the banking
        #: step saturate to its 12 deg clamp during the pre-catch dive (leg
        #: jerk 137-161 k against 150 k, the 0.9 m 'wobble') -- sub-cm lateral
        #: authority is the planner's open defect, not the learner's to spend.
        #: The tracker aim hit the SAME limit from the catch side 2026-09-18
        #: (see :meth:`_clamp_lateral_to_schedule`) -- one knob, two paths onto
        #: the platform, because the authority being spent is the same
        #: banking budget either way.
        self.lateral_authority_m = (None if lateral_authority_m is None
                                    else float(lateral_authority_m))
        #: The Hop's OWN lateral authority (m, per axis, about its ``y_d``):
        #: the clip :meth:`_hop_command` and the Hop's envelope fallback in
        #: :meth:`_command_u` apply instead of :attr:`lateral_authority_m`
        #: (node parameter ``learner_hop_lateral_authority_mm``, 70 mm; owner
        #: 2026-12-06: the Hop lands about (+64, -17) mm off its command, so
        #: at 30 mm it would settle about 34 mm off in x). ``None`` =
        #: :attr:`lateral_authority_m` (the pre-2026-12-06 behaviour). Every
        #: other Throw and every Catch clamp keep :attr:`lateral_authority_m`
        #: (I-LEARN-1). Feasibility at 70 mm (2026-12-06, the Hop THROW from
        #: rest and the Feed Catch seeded from its release, fixed and rotating
        #: Columns): every corner of the +-70 mm box planned.
        self.hop_lateral_authority_m = (
            self.lateral_authority_m if hop_lateral_authority_m is None
            else float(hop_lateral_authority_m))
        #: How far (m) a tracker CATCH aim may move the landing OUTWARD --
        #: away from the pattern's other site -- about the schedule's landing
        #: (:meth:`_clamp_lateral_to_schedule` only; the learner's THROW
        #: command and the hop's share :attr:`lateral_authority_m` and never
        #: read this). Inward moves keep the full lateral authority. ``None``
        #: = symmetric (the pre-2026-10-12 behaviour); a one-site pattern has
        #: no 'outward' and is symmetric whatever this is. Why asymmetric: an
        #: outward catch re-aim LENGTHENS the transit to the next catch site
        #: (+20 mm on a 125 mm columns transit = +16 %), and 2 of the 2026-10-11
        #: sitting's 3 LIMIT refusals were that transit at the 350 mm/s / 5000
        #: mm/s2 caps; an inward re-aim shortens it and costs nothing.
        self.catch_outward_authority_m = (
            None if catch_outward_authority_m is None
            else abs(float(catch_outward_authority_m)))
        #: How far (m) a CATCH aim -- the dispatch prior or a tracker re-aim
        #: -- may move the landing INWARD, toward the pattern's other site,
        #: about the schedule's ``y_d`` landing (:meth:`_clamp_lateral_to_
        #: schedule` only; the learner's THROW command and the hop keep
        #: :attr:`lateral_authority_m`). ``None`` = :attr:`lateral_authority_m`
        #: (the pre-2026-10-13 behaviour); a one-site pattern has no 'inward'
        #: and keeps :attr:`lateral_authority_m` whatever this is. Split from
        #: the learner's authority 2026-10-13 (owner decision 3): sitting 7's
        #: P1 landings sat +27 mm inward of ``y_d`` (the learner's command
        #: was pinned by the since-retired columns box), so a 20 mm clamp would cut the learner-
        #: predicted prior (:meth:`_prior_landing`) short of where the ball
        #: lands; an inward move SHORTENS the transit to the next catch.
        self.catch_inward_authority_m = (
            None if catch_inward_authority_m is None
            else abs(float(catch_inward_authority_m)))
        self.observer = observer
        self.on_experience = on_experience
        self.observations = observations
        if not (math.isfinite(float(dispatch_lookahead_s))
                and float(dispatch_lookahead_s) >= 0.0):
            raise ValueError('dispatch_lookahead_s must be finite and >= 0, '
                             'got %r' % (dispatch_lookahead_s,))
        #: Seconds AHEAD of ``t_abs_s`` a skill may dispatch (see :meth:`tick`):
        #: the caller's own dispatch quantisation, so a reserved fresh origin
        #: never plans under the schedule's ``window_s``. 0.0 = R2 behaviour.
        self.dispatch_lookahead_s = float(dispatch_lookahead_s)
        #: ``(t0, t1) -> Optional[SeatWindow]`` -- the possession evidence
        #: over a wall-clock span, for the :data:`MISSED_CATCH` rule
        #: (:meth:`_register_catch` / :meth:`_advance_catch_evidence`). No
        #: ``seat_window`` ⇒ the rule is off and a CATCH behaves exactly as
        #: before this rule existed (R2/R3 callers unchanged).
        self.seat_window = seat_window

        self.dispatched = set()          #: indices of ``schedule.skills``
        self.results = []                #: (index, Skill, InstallResult)
        #: position in :attr:`results` -> the rest site (mm) of that ACCEPTED
        #: CATCH install's terminal (I-LEVEL-6: a tilted human CATCH under
        #: ``human_catch_axis_rest`` rests on the axis line through the
        #: Landing it was installed at, not at its Site; the node's goal-end
        #: level REST reads where the Cup actually rests from here).
        self.installed_rest_mm = {}
        #: Skill indices of human CATCHes that fell back from the axis rest to
        #: their Landing-xy rest (I-LEVEL-6 edge fallback); one log line each.
        self.axis_rest_fallback_idx = set()
        #: The human_catch lob's own key text ("id N seq M") for log lines;
        #: set by the node (every lob's Schedule is one skill, ball 0, index
        #: 0, so ``skill.ball_id`` / ``idx`` cannot name the lob). None = the
        #: schedule's own "id <ball> skill <idx>".
        self.lob_label = None
        self.attempt_ended = False
        #: Skill index of the final CATCH booked unverifiable because the
        #: goal ended on a Stop (BUG-67), else ``None``. Not an END: it sets
        #: no ``end_code`` and no ``attempt_ended``.
        self.final_catch_unverifiable: Optional[int] = None
        #: FEAT-47: how many :data:`MISSED_CATCH` verdicts fired on a Ball
        #: Butler Feed Catch (a skill carrying ``landing_prior``). A recorded
        #: fact only, read by ``skill_node`` for the drops count; nothing in
        #: the executor reads it.
        self.missed_feed_catches = 0
        #: PWAY-11 P2 U5b: a ``human_catch`` Schedule's CATCH, booked on its
        #: own (never in the Feed figures above): confirmed seats (any
        #: raw-SEATED sample in the window, live or not since BUG-205) and
        #: MISSED_CATCH verdicts (a live window only).  A blind window, or a
        #: gappy one with no SEATED sample, abstains and counts in neither.  Recorded
        #: facts only, read by ``skill_node``; nothing here reads them.
        self.human_caught = 0
        #: BUG-205: how many of ``human_caught`` came from a window that was
        #: NOT LIVE (a gap over MISSED_CATCH_MAX_GAP_S) but held a SEATED
        #: sample. Logged on the ABSTAIN line so the debrief can still see them.
        self.human_caught_not_live = 0
        self.missed_human_catches = 0
        #: FEAT-47: Throws lost to an EMPTY Cup, i.e. the inbound flight of a
        #: ball whose Catch ended :data:`MISSED_CATCH` while that flight's
        #: outcome row was still pending (so it never produced a ThrowReport).
        #: A recorded fact only, read by ``skill_node`` for the drops count;
        #: nothing in the executor reads it. A Feed Catch has no inbound row
        #: and is counted by :attr:`missed_feed_catches` alone.
        self.missed_catch_drops = 0
        self.end_code = ''
        #: Per Ball, the last outcome row :meth:`_finalise_outcome` saw: the
        #: record :meth:`_lost_flight_of` names an empty-Cup end's lost
        #: flight from (BUG-33). Read nowhere else.
        self._last_flight: Dict[int, _PendingOutcome] = {}
        #: D2 (2026-10-19): level the platform after an END that leaves it
        #: tilted -- see :meth:`_plan_closing`.  ``False`` restores the
        #: pre-D2 behaviour (the last terminal is held).
        self.level_on_end = True
        #: Set (from the node's cancel receipt) when Ball Butler has
        #: confirmed the throw this attempt waited for was CANCELLED -- no
        #: ball is coming, so the closing decay dispatches at once instead
        #: of waiting for the announced landing (:meth:`note_ball_cancelled`).
        self.ball_cancelled = False
        #: ``(severity, text)`` the node logs at the operator's level
        #: (``'INFO'`` / ``'WARN'`` / ``'ERROR'``) -- :meth:`tick` returns the
        #: same text as debug lines, which nobody reads at a sitting.
        self.notices: List[Tuple[str, str]] = []
        self._closing_state = ''         #: '' | _CLOSING_* (see :meth:`_plan_closing`)
        self._closing_idx = -1           #: the DECAY REST's schedule index
        self._closing_catch_idx = -1     #: the CATCH whose fit moves it (-1: none)
        self._closing_floor_s = 0.0      #: earliest dispatch once the ball is cancelled
        self._closing_delay_s = 0.0      #: latest converged fit's lateness
        self._closing_tilt_deg = 0.0
        #: Why ``end_code`` was set, in the END line's words (without its
        #: clock and code), and the kind of skill it ended at (``''`` when it
        #: did not end at one) — for the operator's end line (:mod:`report`).
        #: A caller that ends the attempt itself sets them too.
        self.end_message = ''
        self.end_kind = ''
        #: Releases this schedule plans (THROWs, and CATCHes carrying a
        #: ``then_throw``) and how many have registered an outcome so far.
        self.n_throws = sum(
            1 for sk in schedule.skills
            if sk.kind == THROW
            or (sk.kind == CATCH and sk.then_throw is not None))
        self._n_registered = 0
        #: One :class:`~jugglebot.motion.skills.report.ThrowReport` per
        #: finalised release, in finalisation order — the caller reads it.
        self.reports: List[ThrowReport] = []
        #: The CATCH currently committed, as ``(index, Landing, t_install_s)``.
        self._live_catch = None
        #: I-EXCH-4: the last ACCEPTED CATCH terminal, ``(index, terminal)``
        #: -- what is streaming, kept even after the re-send fences drop
        #: :attr:`_live_catch` (the joined upgrade splices onto it).
        self._committed_catch = None
        #: I-EXCH-4: rows of :attr:`results` that are an accepted joined
        #: upgrade, not a re-aim (the node's re-aim count skips them).
        self.upgrade_rows: set = set()
        #: Per-skill-index command cache: ``idx -> (x, u_dy, u_apex)``. Keyed
        #: on the RELEASING skill's own index (a THROW, or a CATCH carrying a
        #: ``then_throw``) so a catch re-send's second, third, ... call reuses
        #: the first dispatch's command rather than recomputing it.
        self._u_cache = {}
        #: Per-skill-index Learner context (:meth:`_throw_context`), filled
        #: beside :attr:`_u_cache` with the context the command was asked
        #: with (the dispatch-time one): the prior's and the row's query.
        self._ctx_cache: Dict[int, lrn.ThrowContext] = {}
        #: The :attr:`_u_cache` keys whose command came from a LEARNER query
        #: (the ordinary learner path, or the hop's read-only borrow) -- the
        #: releases :meth:`_prior_landing` may ask the learner's forward
        #: model about. A shadow landing, a hop whose query fell back, and
        #: every command when no learner is wired stay out (their prior is
        #: ``y_d``).
        self._learned_u = set()
        #: Released balls awaiting outcome finalisation (:class:`_PendingOutcome`).
        self._pending_outcomes: List[_PendingOutcome] = []
        #: BUG-225: rows the release-evidence rule dropped with a survivor
        #: still to catch (DROPPED_SURVIVOR_STOPPED), by ball. That ball's
        #: already-dispatched CATCH still gets its own verdict; if the Cup
        #: reads EMPTY there, the Ball was thrown and lost, and the drop
        #: counter must see this row (it is no longer in ``_pending_outcomes``).
        #: Accounting only: nothing on the dispatch path reads it.
        self._release_dropped_rows: Dict[int, List[_PendingOutcome]] = {}
        #: Accepted CATCHes awaiting their own :data:`MISSED_CATCH` verdict
        #: (:class:`_PendingCatch`) -- empty, and never appended to, when
        #: :attr:`seat_window` is ``None``.
        self._pending_catches: List[_PendingCatch] = []
        #: BUG-204: ball id -> the CATCH index whose MISSED_CATCH verdict
        #: declared it lost; that Ball's later pending Catches are resolved
        #: by it, never judged again (:meth:`_advance_catch_evidence`).
        self._lost_ball_catch: Dict[int, int] = {}
        #: BUG-183: ball id -> the first CATCH index of that Ball whose window
        #: abstained NOT LIVE with no SEATED sample (cleared by a SEATED one).
        self._abstained_empty_catch: Dict[int, int] = {}
        #: BUG-68: wall-clock instant until which a :data:`MISSED_CATCH` end
        #: is provisional (:data:`MISSED_CATCH_FAULT_SETTLE_S`), else ``None``.
        #: :attr:`done` waits on it.
        self._fault_settle_until_s: Optional[float] = None
        #: BUG-76: the FIRST wall-clock instant a fault (``machine_fault`` or
        #: ``guard_latched``) was seen.  Bookkeeping only: it gates no hold,
        #: REST, decay or dispatch -- :meth:`_finalise_outcome` reads it to
        #: write no Memory row for a Throw released inside the fault's settle.
        self._fault_seen_s: Optional[float] = None
        #: catch idx -> last converged tracked landing (every catch; popped
        #: when its pending catch resolves); the dispatch aim runs
        #: BEFORE :meth:`_register_catch`, so its fit is parked here and
        #: handed to the :class:`_PendingCatch` at registration.
        self._fit_latch_by_idx: Dict[int, Landing] = {}
        #: ``idx -> re-aims already installed`` (:attr:`resend_max_per_catch`).
        self._resend_counts = {}
        #: ``(idx, reason)`` pairs already reported by :meth:`_resend_live_catch`
        #: OR the lateral clamp (:meth:`_clamp_lateral_to_schedule`, reason
        #: ``'AIM-LATERAL-CLAMPED'``) -- one shared once-per-(catch, reason) set.
        self._resend_notes = set()
        #: Keys (``('catch', idx)`` / ``('throw', throw_no)``) whose
        #: TRACKER-IDENTITY-REFUSED line is already out -- once per skill, so
        #: a ~180 Hz stream of the wrong ball's estimate is one line, not 180.
        self._identity_refused = set()
        #: ``catch idx -> the cup position that catch's CARRIED release was
        #: planned from`` (:meth:`_catch_terminal`, latest call wins -- a
        #: re-send re-derives it from the refined landing). Read by
        #: :meth:`_release_pos_mm` so the schedule-derived priors for the NEXT
        #: catch fly from the SAME release point the plan uses. A plain THROW
        #: is never recorded here: it releases at its site.
        self._carried_release_mm = {}
        #: ``catch idx -> the clamped landing xy`` of a CARRIED fold's latest
        #: :meth:`_catch_terminal` call (the carry's entry; the release is
        #: pinned at the release site). Read by :meth:`_seat_offset_m` for the
        #: learner state ``x[2:4]``. Empty for every same-site pattern.
        self._carried_catch_xy_mm = {}
        #: Why :meth:`stop_terminals` left its 'before' REST out on the last
        #: call (:data:`STOP_BEFORE_CARRIED`), else ``None``.
        self.stop_before_declined = None
        #: Lines queued by :meth:`_clamp_lateral_to_schedule` (via
        #: :meth:`_catch_terminal`), drained by whichever caller fired it
        #: (dispatch, :meth:`_resend_live_catch`) into its own return.
        self._pending_notes: List[str] = []

    @property
    def done(self) -> bool:
        """The attempt is OVER — refused, or every skill dispatched — AND no
        outcome is still waiting to finalise.

        Callers should tick until THIS, not until ``attempt_ended`` alone:
        ``attempt_ended`` only ever flips on a REFUSAL (a fully successful run
        dispatches every skill and never sets it, plan § 2.4's rest-terminal
        contract — nothing needs to "end" a schedule that simply ran out), and
        a released ball can still be in flight (its outcome not yet due) when
        either kind of finish happens, so its row is still worth a cold memory
        (plan § 2.7, "outcomes keep finalising after the attempt ends").

        Also waits on any open :class:`_PendingCatch` (R5 sitting 4,
        ``report_a1.md`` Q3): every skill can already be dispatched the
        instant the schedule's LAST catch installs, a beat before that
        catch's own :data:`MISSED_CATCH` evidence window has even closed --
        without this a caller that stops at ``done`` would never see the
        verdict on a schedule's final catch.

        And on the D2 closing decay (:meth:`_plan_closing`): an END that left
        the platform tilted is not over until the schedule's DECAY REST has
        been dispatched (or dropped), which can be up to ~1 s after the END."""
        finished = (self.attempt_ended
                   or len(self.dispatched) >= len(self.schedule.skills))
        return (finished and not self._pending_outcomes
               and not self._pending_catches
               and self._fault_settle_until_s is None
               and not self._closing_waiting())

    # ── the R3 command: the learner's, computed once per throw ──

    def _command_u(self, idx: int, site, target, y_d,
                   seat_offset_m=None,
                   shadow_landing: bool = False,
                   entry_hop: bool = False,
                   online_release_mm=None) -> Tuple[np.ndarray, float]:
        """The commanded ``u = (landing_xy_m, apex_m)`` for the ball this
        skill releases — computed ONCE (at ``idx``'s first dispatch) and
        cached, so a CATCH re-send's later calls return the SAME command
        (plan § 0: "the command never changes late in a transit").

        ``x = (site xy in m, release offset xy in m)`` — ``memory.Experience``
        has always defined the second half as "the seat-offset xy of the ball
        just caught", and ``seat_offset_m`` is now that quantity, measured:
        a CATCH's carried throw releases from where the ball was CAUGHT
        (:meth:`_catch_terminal`, 2026-09-28), so ``release_xy - site_xy`` is
        exactly how far off its nominal site this release happens. A plain
        THROW from rest passes ``None`` and keeps ``(0, 0)`` — it releases at
        its site, so there is nothing to carry.

        WHY it must be in ``x`` and not simply ignored: the release position
        is PLANT STATE that a static ``u -> y`` map cannot represent. Measured
        2026-09-28 (``sim/skills_gate.py --learn --pattern self_toss``, seeds
        0-4): with the offset release and ``x[2:4]`` pinned at zero, ~23 % of
        every offset came back as an opposite-sign landing error (the offset
        is flown back as lateral velocity, and a launch 11 % fast over a
        flight 11 % long delivers ~1.23x of it), and the learner chased its
        own tail into a limit cycle on 2 of 5 seeds — the landing walking
        50 mm off the site and back over ~12 throws. Until 2026-11-06 the
        old Learner's local affine fit carried a ``dy/dx`` slope for it and,
        from 2026-10-12, gave the offset half of ``x`` a 1 m kernel bandwidth
        so it no longer partitioned the memory. The P1 Learner
        (``learner.Learner``) keeps that second rule by construction: its
        kernel measures position on the release Site's xy and the release
        height, never on the offset (``learner._kernel_pos``); the offset's
        flight is closed by the fly-back (:meth:`_offset_flyback_mm`), not
        learned.

        **Lateral command (no checker).** A context Learner's command (P1)
        is capped about its MODEL command by the Learner itself; an old-API
        Learner's is clipped per axis to :attr:`lateral_authority_m` about
        ``dy`` (:meth:`_learner_candidate`); that is the command: no ``learner`` ⇒
        ``u = y_d`` exactly (R2 behaviour). A ``ValueError`` or non-finite
        answer from the Learner raises :class:`_NoAdmissibleCommand`; the
        caller converts that to a :data:`NO_ADMISSIBLE_COMMAND` refusal before
        any solve is attempted. (Until 2026-11-06 an offline admissible box
        also bounded the EXPECTED landing here -- owner rule 2026-10-13, after
        sitting 7's -20 mm correction for a +27 mm lean was clipped to -4 mm;
        P3c retired the box, and with a checker the real plan + gate judges
        the command that is about to fly.)

        ``shadow_landing`` (owner decision D2, 2026-09-30, R5 rescope, E1'):
        the columns Stop's cross-site last throw bypasses the learner AND the
        check entirely, ``u = y_d`` exactly, no clip — the ball lands on the
        ball already held, so precision buys nothing (and this cross-site
        segment shape was never measured for the Learner).

        ``entry_hop`` (owner decision, 2026-10-05, R5 sitting-6 prep): a fed
        columns schedule's Holding start (THROW 0, released from the feed site)
        gets the SAME bypass as
        ``shadow_landing`` for the SAME structural reason — this is a
        cross-site throw (the Learner's memory holds SAME-site throws), and a
        cross throw from the feed site would pool with that
        site's vertical column throws in the learner's memory (same
        release-site ``x``) and corrupt both. Unlike ``shadow_landing`` this
        throw IS caught in the ordinary way; only the command is bypassed
        here, not the catch's own possession reading (that is
        :meth:`_finalise_outcome` / :meth:`_report`'s concern, not this
        method's).

        **The hop BORROWS the learner (owner decision, 2026-10-11, sitting
        7).** Bag 2026-10-11_15-14-11 (two-ball ``columns``, 4/4 attempts):
        the bypassed hop flew the plant's UNCORRECTED apex -- 1.010-1.021 m
        against 0.95 (a 7-9 % overshoot), Ball 1 landed +38..+43 ms late, the
        P2 catch (aimed at the tracker) squeezed its dwell and was refused
        LIMIT_JERK at 238-258k against 200k. Learner-corrected P1 column
        throws fly 0.94-0.97 (u_apex ~0.871 for y_d 0.95). So the hop now
        does a READ-ONLY learner query at the release site's column context
        (see :meth:`_hop_command`): the correction ``u - y_d`` a P1 column
        throw would get is added to the hop's own ``y_d``. Since 2026-12-06
        it is a Learner Throw of its own release kind ``holding_start``
        (:meth:`_hop_command`, I-LEARN-1) and writes its row; the pooling
        argument above is why that kind exists. Until 2026-11-06 its
        apex was also clipped to the same-site box's range; with a checker the
        envelope resolution below replaces that, without one the apex is
        unclipped.

        **P3a online path (``self.checker`` set).** A
        plain THROW and the Holding start (``online_release_mm`` = the release
        the THROW terminal uses) get the ENVELOPE-only resolution
        (:meth:`_resolve_throw_envelope`). A CATCH's carried throw never reaches the online
        branch here: :meth:`_catch_terminal` fills the cache first
        (:meth:`_resolve_catch_command`), and a call that arrives without
        that (``online_release_mm`` None, cache empty) refuses -- fail
        closed, never an unchecked command.
        """
        if idx in self._u_cache:
            _x, u_dy, u_apex = self._u_cache[idx]
            return u_dy, u_apex
        dy, apex = y_d
        dy = np.asarray(dy, dtype=float).reshape(2)
        apex = float(apex)
        off = (np.zeros(2) if seat_offset_m is None
              else np.asarray(seat_offset_m, dtype=float).reshape(2))
        x = np.array([float(site.cup_mm[0]) / 1000.0,
                     float(site.cup_mm[1]) / 1000.0,
                     float(off[0]), float(off[1])])
        if shadow_landing:
            u_dy, u_apex = dy, apex
            self._u_cache[idx] = (x, u_dy, u_apex)
            return u_dy, u_apex
        if self.checker is not None and online_release_mm is None:
            raise _NoAdmissibleCommand(
                'ADMISSIBILITY skill %d: the online check has no release '
                'to evaluate (internal: the command was asked for outside '
                'a THROW terminal or a CATCH dispatch) -- refusing an '
                'unchecked command' % (idx,))
        release_mm = (np.asarray(online_release_mm, dtype=float).reshape(3)
                      if online_release_mm is not None
                      else self._release_pos_mm(idx))
        # The Learner's context and its MODEL command (P1). The hop never
        # refuses on it (its query falls back to ``y_d``); everything else
        # refuses as a Learner ValueError always has.
        ctx, u_model = self._context_or_refuse(
            idx, self.schedule.skills[idx], site, release_mm, target,
            (dy, apex), off, never_refuse=entry_hop)
        if ctx is not None:
            self._ctx_cache[idx] = ctx
        if entry_hop and self.hop_lateral_authority_m is not None:
            # The hop's fallback (the envelope's model command) obeys the
            # hop's lateral clip about ``dy`` too: since 2026-12-06 its model
            # command is the holding_start law's, which may sit further than
            # the clip from ``dy`` (I-LEARN-1).
            a = abs(self.hop_lateral_authority_m)
            u_model = (dy + np.clip(np.asarray(u_model[0], dtype=float)
                                    - dy, -a, a), float(u_model[1]))
        if self.checker is not None:
            if entry_hop:
                u_cand = self._hop_command(idx, site, dy, apex, x, ctx=ctx)
            else:
                u_cand = self._learner_candidate(idx, site, target, dy, apex,
                                                 x, online=True, ctx=ctx)
            u_dy, u_apex = self._resolve_throw_envelope(
                idx, release_mm, target, u_cand, u_model)
            self._u_cache[idx] = (x, u_dy, u_apex)
            return u_dy, u_apex
        if entry_hop:
            u_dy, u_apex = self._hop_command(idx, site, dy, apex, x, ctx=ctx)
            self._u_cache[idx] = (x, u_dy, u_apex)
            return u_dy, u_apex
        # No checker: the Learner's candidate IS the command (no Learner:
        # ``y_d``; an old-API Learner's is authority-clipped about ``y_d``,
        # a context Learner's is capped about its model command by itself);
        # nothing clips or refuses it here.
        u_dy, u_apex = self._learner_candidate(idx, site, target, dy, apex, x,
                                               ctx=ctx)
        u_dy = np.asarray(u_dy, dtype=float).reshape(2)
        u_apex = float(u_apex)
        self._u_cache[idx] = (x, u_dy, u_apex)
        return u_dy, u_apex

    def _note_once(self, idx: int, reason: str, line: str) -> None:
        """Queue ``line`` once per ``(idx, reason)`` (the shared
        :attr:`_resend_notes` set, as ``AIM-LATERAL-CLAMPED``)."""
        key = (idx, reason)
        if key in self._resend_notes:
            return
        self._resend_notes.add(key)
        self._pending_notes.append(line)

    @property
    def _takes_context(self) -> bool:
        """Whether :attr:`learner` speaks the P1 context API
        (``learner.takes_context``): ``command(ctx, y_d)``,
        ``model_command(ctx, y_d)``, ``predict(ctx, u, y_d)``,
        ``local_model(ctx, y_d)``. False for no Learner and for the old
        ``command(x, y_d)`` duck type, which is served unchanged."""
        return (self.learner is not None
                and bool(getattr(self.learner, 'takes_context', False)))

    def _aim_target_mm(self, target_site, rel_site, release_mm, y_d, u
                       ) -> np.ndarray:
        """Where the Throw commanded ``u`` from ``release_mm`` is AIMED (mm):
        the commanded target plus the fly-back of the release's offset off
        its release Site (zero for a release at its Site) -- the target the
        THROW terminal, the carried throw and the envelope check all use."""
        r_mm = (np.asarray(release_mm, dtype=float)[:2]
                - np.asarray(rel_site.cup_mm, dtype=float)[:2])
        return (self._commanded_target_mm(target_site, u)
                + self._flyback_for_offset_mm(r_mm, y_d, float(u[1])))

    def _context_dwell_s(self, skill: Skill, idx: Optional[int]) -> float:
        """The Dwell (s) the Learner's context carries for the Throw
        ``skill`` releases (P4 deliverable C).

        THE RULE.  While the stream runs as compiled (no accepted
        :meth:`request_beat_change`; every Schedule without a ``source``)
        it is ``schedule.dwell_for(ball_id)``, exactly as before P4 (NaN
        when the Schedule cannot say).  After an accepted change, a Skill at
        or past the first changed index (``idx >= _beat_from_idx``) that is a
        CATCH carrying its Throw gets the Skill's OWN dwell,
        ``then_throw.t_release_abs_s - t_abs_s``: the Schedule's scalars stay
        the opening pair's, so ``dwell_for`` would name the old Dwell.  A
        THROW from rest keeps ``dwell_for`` (a Columns change never reaches
        THROW 0: ``columns_change`` refuses Throws 0 and 1).  Why not the
        Skill's own dwell everywhere: for an unchanged Columns stream it
        agrees with ``dwell_for`` only to float rounding, and the rows of
        every unchanged stream stay bit for bit what they were."""
        if (self._beat_from_idx is not None and idx is not None
                and int(idx) >= self._beat_from_idx
                and skill.kind == CATCH and skill.then_throw is not None):
            return (float(skill.then_throw.t_release_abs_s)
                    - float(skill.t_abs_s))
        try:
            dwell = float(self.schedule.dwell_for(skill.ball_id))
        except (AttributeError, TypeError, ValueError, KeyError, IndexError):
            dwell = float('nan')
        if math.isinf(dwell):
            dwell = float('nan')
        return dwell

    def _throw_context(self, skill: Skill, rel_site, release_mm, target_site,
                       y_d, seat_offset_m, idx: Optional[int] = None
                       ) -> Tuple['lrn.ThrowContext', Tuple[np.ndarray, float]]:
        """THE one builder of the Learner's context for the Throw ``skill``
        releases, and that Throw's MODEL command: ``(ctx, (u_dy, u_apex))``.

        Fields (SI): ``site_xy_m`` = the RELEASE Site's cup xy;
        ``release_m`` = ``release_mm`` (where the ball leaves); the planned
        release velocity of the MODEL command (``ballistics_bc.launch_velocity``
        from the release to the model command's aim, :meth:`_aim_target_mm`,
        over ``flight_s(model apex)`` -- the closed form the envelope check
        uses); ``dwell_s`` = :meth:`_context_dwell_s` (``skill``'s index
        ``idx``; ``schedule.dwell_for(ball_id)`` for an unchanged stream,
        NaN when the Schedule cannot say); ``ball_id``; ``release_kind`` =
        :func:`_release_kind` (``'holding_start'`` for the Hop that opens a
        Holding start, ``'carried'`` iff :func:`_is_carried`, else
        ``'free_cup'``); ``seat_offset_m``.

        The circle (the model command needs the context, the context needs
        the model command's velocity) is broken ONCE, never iterated: the
        context is built with the velocity of ``y_d`` (the identity),
        ``learner.model_command`` is asked on it, and the velocity is rebuilt
        from that model command. The model command is ``y_d`` exactly with no
        context Learner (no Learner, or the old duck type), whose context
        still carries the row. Raises ``ValueError`` (by name) when a field
        or the Learner's answer is not finite. Read-only."""
        dy = np.asarray(y_d[0], dtype=float).reshape(2)
        apex = float(y_d[1])
        y_dd = (dy, apex)
        release_mm = np.asarray(release_mm, dtype=float).reshape(3)

        def _vel_mps(u):
            flight = float(sch.flight_s(float(u[1])))
            return np.asarray(ballistics_bc.launch_velocity(
                release_mm, self._aim_target_mm(target_site, rel_site,
                                                release_mm, y_dd, u),
                flight), dtype=float) / 1000.0

        dwell = self._context_dwell_s(skill, idx)
        ctx = lrn.ThrowContext(
            site_xy_m=np.asarray(rel_site.cup_mm, dtype=float)[:2] / 1000.0,
            release_m=release_mm / 1000.0,
            release_vel_mps=_vel_mps(y_dd),
            dwell_s=dwell, ball_id=skill.ball_id,
            release_kind=_release_kind(skill),
            seat_offset_m=np.asarray(seat_offset_m, dtype=float).reshape(2))
        if not self._takes_context:
            return ctx, (dy.copy(), apex)
        um = np.asarray(self.learner.model_command(
            ctx, np.array([dy[0], dy[1], apex])), dtype=float).reshape(3)
        if not np.all(np.isfinite(um)):
            raise ValueError('non-finite model command %r' % (um.tolist(),))
        u_model = (um[:2].copy(), float(um[2]))
        ctx = dataclasses.replace(ctx, release_vel_mps=_vel_mps(u_model))
        return ctx, u_model

    def _context_or_refuse(self, idx: int, skill: Skill, rel_site, release_mm,
                           target_site, y_d, seat_offset_m,
                           never_refuse: bool = False):
        """:meth:`_throw_context`, with its failure handled: a context
        Learner's ``ValueError`` refuses (:class:`_NoAdmissibleCommand`, as
        its ``command`` always has) unless ``never_refuse`` (the hop, which
        falls back to ``y_d``); otherwise ``(None, y_d)`` -- an old-API
        Learner's command never depended on the context, so the release
        flies and writes no row (:meth:`_finalise_outcome`).

        Without a context Learner the context is ONLY the row's key, so NO
        failure of building it may reach the dispatch: any exception (not
        only ``ValueError``; a duck-typed schedule or site in a test, a
        geometry this builder was never written for) degrades to "no
        context, no row", exactly the pre-P1 behaviour of that path. With a
        context Learner anything other than ``ValueError`` is a defect and
        propagates."""
        try:
            return self._throw_context(skill, rel_site, release_mm,
                                       target_site, y_d, seat_offset_m,
                                       idx=idx)
        except ValueError as exc:
            if self._takes_context and not never_refuse:
                raise _NoAdmissibleCommand(
                    'the learner could not produce a finite command for site '
                    '%r (target %r): %s' % (rel_site.name, target_site.name,
                                            exc)) from exc
        except Exception:  # noqa: BLE001 -- see the docstring
            if self._takes_context:
                raise
        dy = np.asarray(y_d[0], dtype=float).reshape(2)
        return None, (dy.copy(), float(y_d[1]))

    def _latest_ctx(self, idx: int, ctx: 'lrn.ThrowContext'
                    ) -> 'lrn.ThrowContext':
        """``ctx`` with its release position and seat offset refreshed to
        the LATEST ones planned for ``idx`` (:meth:`_release_pos_mm`,
        :meth:`_seat_offset_m`) -- what the row and the forward prior ask
        about, as ``x[2:4]`` always was. The velocity stays the query's."""
        return dataclasses.replace(
            ctx, release_m=self._release_pos_mm(idx) / 1000.0,
            seat_offset_m=self._seat_offset_m(idx))

    def _learner_candidate(self, idx: int, site, target, dy, apex: float, x,
                           online: bool = False, mark_learned: bool = True,
                           ctx: Optional['lrn.ThrowContext'] = None
                           ) -> Tuple[np.ndarray, float]:
        """The Learner's command for ``(x, y_d)`` -- what :meth:`_command_u`
        computes BEFORE any check (and the P3a online path's CANDIDATE). A
        context Learner (:attr:`_takes_context`) is asked
        ``command(ctx, y_d)`` and its answer is used AS IS: it is already
        capped about its model command by the Learner (L3), so the fixed
        lateral clip is not applied on top. An old-API Learner is asked
        ``command(x, y_d)`` and its answer is lateral-authority-clipped about
        ``dy``. No Learner -> ``y_d`` exactly. A
        ``ValueError`` from the Learner (and, on the ``online`` path, a
        non-finite answer) refuses: :class:`_NoAdmissibleCommand`. Marks
        ``idx`` as learned (:attr:`_learned_u`) when the Learner answered,
        unless ``mark_learned`` is False (the early command's side-effect-free
        query, :meth:`_early_command`)."""
        dy = np.asarray(dy, dtype=float).reshape(2)
        if self.learner is None:
            return dy, float(apex)
        y_d_si = np.array([dy[0], dy[1], float(apex)])
        context = self._takes_context
        try:
            if context:
                if ctx is None:
                    raise ValueError('no throw context (internal)')
                u = np.asarray(self.learner.command(ctx, y_d_si),
                               dtype=float).reshape(3)
                if not np.all(np.isfinite(u)):
                    raise ValueError('non-finite command %r' % (u,))
            else:
                u = np.asarray(self.learner.command(x, y_d_si), dtype=float
                               ).reshape(3)
                if online and not np.all(np.isfinite(u)):
                    raise ValueError('non-finite command %r' % (u,))
        except ValueError as exc:
            raise _NoAdmissibleCommand(
                'the learner could not produce a finite command for site '
                '%r (target %r): %s' % (site.name, target.name, exc)
            ) from exc
        u_dy, u_apex = u[:2].copy(), float(u[2])
        if not context and self.lateral_authority_m is not None:
            a = abs(self.lateral_authority_m)
            u_dy = dy + np.clip(u_dy - dy, -a, a)
        if mark_learned:
            self._learned_u.add(idx)
        return u_dy, u_apex

    # ── P3a: the online (command-time) admissibility check ──

    @staticmethod
    def _envelope_verdict(release_mm, target_mm, u_apex: float
                          ) -> Optional['adm.CommandVerdict']:
        """C-HAND-3 on the REAL Throw ``release_mm -> target_mm`` commanded
        at Apex ``u_apex``: ``throw_envelope.evaluate`` on the commanded flight
        time and the closed-form ballistic release speed (m/s). ``None`` when
        the envelope admits it, else the refusal verdict (``ENVELOPE:<bound>``,
        margin nan, evaluated -- no solve was spent).

        The takeoff is ``ballistics_bc.launch_velocity``: the planner's own
        release equality (``cup_cycle.takeoff_velocity``, its SI twin, the
        same ``(p1 - p0)/T - g T / 2``) pins ``meta.release_vel_mm_s`` to it,
        so this is the speed the hand will be commanded to, exactly as the
        sweep's ``_throw_cell`` reads it off the planned segment."""
        try:
            flight = float(sch.flight_s(float(u_apex)))
            v = ballistics_bc.launch_velocity(release_mm, target_mm, flight)
            speed_mps = float(np.linalg.norm(v)) / 1000.0
        except (ValueError, ZeroDivisionError, FloatingPointError):
            return adm.CommandVerdict(False, float('nan'), 'ENVELOPE:INPUT',
                                      True)
        verdict = throw_envelope.evaluate(flight, speed_mps)
        if verdict.ok:
            return None
        return adm.CommandVerdict(False, float('nan'),
                                  'ENVELOPE:%s' % (verdict.bound,), True)

    def _admissibility_line(self, idx: int, u_cand, res: 'adm.Resolution',
                            envelope_only: bool = False) -> str:
        """The ONE ``ADMISSIBILITY`` line a resolution leaves in the log: the
        candidate and its margin when it passed, else what refused it and
        the command it was resolved to (with that command's margin)."""
        cxy = np.asarray(u_cand[0], dtype=float).reshape(2)
        head = ('ADMISSIBILITY skill %d: u=(%+.1f, %+.1f) mm apex %.3f'
                % (idx, cxy[0] * 1e3, cxy[1] * 1e3, float(u_cand[1])))
        v = res.verdicts[0]
        if res.how == 'candidate':
            return head + (' passed the envelope' if envelope_only
                           else ' passed m=%.3f' % (v.margin,))
        uxy = np.asarray(res.u[0], dtype=float).reshape(2)
        final = res.verdicts[-1] if res.how == 'stepped' else res.verdicts[1]
        return (head + ' refused %s m=%.3f%s -> %s (%+.1f, %+.1f) mm apex '
                '%.3f m=%.3f' % (v.code, v.margin, adm._why(v),
                            'stepped to' if res.how == 'stepped'
                            else 'model command',
                            uxy[0] * 1e3, uxy[1] * 1e3, float(res.u[1]),
                            final.margin))

    def _resolve_throw_envelope(self, idx: int, release_mm, target_site,
                                u_cand, u_model) -> Tuple[np.ndarray, float]:
        """P3a, a plain THROW from rest and the Holding start: the ENVELOPE alone
        (closed form, no worker call -- the launch cell's leg margin is 1.0,
        and a solve before a fresh-origin THROW would shorten its launch
        window by the solve time). The candidate's Throw (``release_mm`` ->
        the commanded target) is admitted -> it; else the model command's ->
        it; else :class:`_NoAdmissibleCommand`. One ``ADMISSIBILITY`` line."""
        def _env(u):
            return self._envelope_verdict(
                release_mm, self._commanded_target_mm(target_site, u),
                float(u[1]))

        u_cand = (np.asarray(u_cand[0], dtype=float).reshape(2),
                  float(u_cand[1]))
        u_model = (np.asarray(u_model[0], dtype=float).reshape(2),
                   float(u_model[1]))
        ok = adm.CommandVerdict(True, float('nan'), 'OK', True)
        v = _env(u_cand)
        if v is None:
            res = adm.Resolution(u_cand, 'candidate', 1, (ok,))
        else:
            if (np.array_equal(u_cand[0], u_model[0])
                    and u_cand[1] == u_model[1]):
                raise _NoAdmissibleCommand(
                    'ADMISSIBILITY skill %d: the model command (%.1f, %.1f) '
                    'mm apex %.3f m is refused %s'
                    % (idx, u_model[0][0] * 1e3, u_model[0][1] * 1e3,
                       u_model[1], v.code))
            v0 = _env(u_model)
            if v0 is not None:
                raise _NoAdmissibleCommand(
                    'ADMISSIBILITY skill %d: candidate (%.1f, %.1f) mm apex '
                    '%.3f m refused %s and the model command (%.1f, %.1f) mm '
                    'apex %.3f m refused %s'
                    % (idx, u_cand[0][0] * 1e3, u_cand[0][1] * 1e3,
                       u_cand[1], v.code, u_model[0][0] * 1e3,
                       u_model[0][1] * 1e3, u_model[1], v0.code))
            res = adm.Resolution(u_model, 'model', 2, (v, ok))
        self._note_once(idx, 'ADMISSIBILITY', self._admissibility_line(
            idx, u_cand, res, envelope_only=True))
        return res.u[0], float(res.u[1])

    def _fold_release_mm(self, skill: Skill, landing: Landing) -> np.ndarray:
        """Where a CATCH's carried throw releases for the (clamped)
        ``landing``: the caught xy at the site's release z on a same-site
        fold, the release site exactly on a carried one (the rule
        :meth:`_catch_terminal` documents; one copy, read by it and by the
        online check)."""
        rel_site = release_site_of(skill)
        if rel_site is skill.site:
            return np.array([float(landing.pos_mm[0]),
                             float(landing.pos_mm[1]),
                             float(rel_site.throw_site_mm()[2])])
        return np.asarray(rel_site.throw_site_mm(), dtype=float)

    def _catch_rest_mm(self, skill: Skill, landing: Landing,
                       idx: Optional[int] = None) -> np.ndarray:
        """A CATCH terminal's rest site for the (clamped) ``landing``
        (:meth:`_catch_terminal`'s held-axis note): :func:`catch_rest_choice`.
        With ``idx``, the first edge fallback of that Throw is logged once
        and counted (:attr:`axis_rest_fallback_idx`)."""
        rest, fell = catch_rest_choice(skill, landing.pos_mm)
        if fell and idx is not None and idx not in self.axis_rest_fallback_idx:
            self.axis_rest_fallback_idx.add(idx)
            axis = sg.hold_axis_site(landing.pos_mm, skill.fixed_tilt,
                                     float(skill.rest_site_mm[2]))
            self._pending_notes.append(
                'HUMAN-CATCH-AXIS-REST-FALLBACK %s: axis rest '
                '(%.1f, %.1f) mm is outside the +-%.0f mm box; this Catch '
                'rests at its Landing (%.1f, %.1f) mm'
                % (self.lob_label if self.lob_label is not None
                   else 'id %s skill %d' % (skill.ball_id, idx),
                   axis[0], axis[1],
                   float(cup_cycle.CupCycleConfig().workspace_xy_m) * 1000.0,
                   rest[0], rest[1]))
        return rest

    def _resolve_catch_command(self, idx: int, skill: Skill, landing: Landing,
                               t_abs_s: float) -> Tuple[np.ndarray, float]:
        """P3a: compute the CANDIDATE command for CATCH ``idx``'s carried
        throw and resolve it against the online check at wall time
        ``t_abs_s``; fill :attr:`_u_cache` and return ``(u_dy, u_apex)``.

        THE SEAM for the early (eager) command: it takes only ``(idx, skill,
        landing, t)``, writes nothing but the cache, the learned flag and
        one note, and is idempotent (a filled cache returns at once), so an
        earlier tick can call it and the dispatch's :meth:`_catch_terminal`
        then finds the cache full. ``landing`` must be the CLAMPED landing
        (:meth:`_clamp_lateral_to_schedule`'s output -- the one the terminal
        is built from): the release, the Learner state ``x[2:4]`` and the
        stand-in's timing are all derived from it here, without the
        :attr:`_carried_release_mm` records :meth:`_catch_terminal` writes.

        * candidate = the Learner's command (:meth:`_learner_candidate`: a
          context Learner's own capped command, an old-API one's
          lateral-authority-clipped about ``y_d``); no Learner -> ``y_d``.
          Model command = ``learner.model_command(ctx, y_d)`` for a context
          Learner (:meth:`_catch_context`), else ``y_d`` (identity prior).
        * ``verdict_fn(u)``: (1) the envelope on the REAL carried Throw built
          from ``u`` (this release, the commanded target incl. the fly-back,
          ``flight_s(u_apex)``) -- a refusal costs no solve; (2) the
          STAND-IN: this CATCH's own terminal (timing, landing velocity, rest
          site, tilts) with ``landing_mm`` moved to where ``u`` is PREDICTED
          to land (the target's catch point + ``y_hat_xy(u)`` from
          ``learner.local_model``, identity when there is none, clamped by
          the lateral authority about that catch's schedule landing) and its
          carried Throw aimed by ``u`` (a same-site fold releases from the
          stand-in landing xy, a carried fold from the release site) -- rule
          (i) of :meth:`_catch_standin`; the hop REFLECTS this Segment (ii),
          a rotating Columns Throw ROTATES the next Catch back onto it (iv),
          and a cross-site Throw with no faithful stand-in is admitted on the
          envelope alone, with no checker call (iii, :meth:`_standin_rule`); (3)
          ``self.checker(CATCH, standin, t_abs_s, ball_id=...)``. A checker
          that raises is an UNEVALUATED check (fail closed).
        * ``admissible.resolve_command`` -> the command; ``AdmissibleError``
          -> :class:`_NoAdmissibleCommand` (``NO_ADMISSIBLE_COMMAND``).

        **Early command** (:meth:`_early_command`). When an early resolution
        is held for this skill, the candidate is still recomputed here with
        the DISPATCH-time ``x`` (one Learner query, no solve). Within
        :data:`EARLY_COMMAND_TOL_M` laterally and
        :data:`EARLY_COMMAND_APEX_TOL_M` in apex of the EARLY candidate, the
        early resolution is used (an early refusal is re-raised here, so the
        END line, code and instant are the dispatch's); otherwise it is
        discarded and the dispatch-time candidate is checked synchronously.
        Either way the cache's ``x`` is the dispatch-time ``x`` and its ``u``
        the command sent. One ``ADMISSIBILITY-EARLY`` note says which.
        """
        if idx in self._u_cache:
            _x, u_dy, u_apex = self._u_cache[idx]
            return u_dy, u_apex
        # BUG-87: name the Catch landing this online check plans against
        # (built here, where the check already runs, once per skill).
        self._note_once(idx, 'ADMISSIBILITY-LANDING', (
            'ADMISSIBILITY-LANDING skill %d: catch landing (%.1f, %.1f, '
            '%.1f) mm at t=%.3f s (%+.3f s ahead), source=%s'
            % (idx, float(landing.pos_mm[0]), float(landing.pos_mm[1]),
               float(landing.pos_mm[2]), float(landing.t_land_abs_s),
               float(landing.t_land_abs_s) - float(t_abs_s),
               self._dispatch_aim_label or 'unknown')))
        tt = skill.then_throw
        rel_site = release_site_of(skill)
        release_mm, x = self._catch_command_state(skill, landing)
        dy, apex = tt.y_d
        dy = np.asarray(dy, dtype=float).reshape(2)
        apex = float(apex)
        early = self._early_by_idx.pop(idx, None)
        if early is not None and early.skill is not skill:
            early = None
        ctx, u_model = self._catch_context(idx, skill, release_mm, x)
        u_cand = self._learner_candidate(idx, rel_site, tt.target, dy, apex,
                                         x, online=True, ctx=ctx)
        res = None
        if early is not None:
            use, line = self._early_at_dispatch(idx, early, u_cand,
                                                float(t_abs_s))
            if use:
                if early.refusal is not None:
                    raise early.refusal
                res, u_cand = early.resolution, early.u_cand
            self._pending_notes.append(line)
        if res is None:
            res = self._catch_resolution(idx, skill, landing, t_abs_s,
                                         release_mm, x, u_cand,
                                         u_model=u_model, ctx=ctx)
        rule = self._standin_rule(skill)
        if rule == _STANDIN_NONE:
            line = ('ADMISSIBILITY skill %d: no stand-in for a cross-site '
                    'Throw (%s -> %s): envelope only'
                    % (idx, skill.site.name, tt.target.name))
            if res.how != 'candidate':
                line += ' -- ' + self._admissibility_line(
                    idx, u_cand, res).split(': ', 1)[1]
        elif rule == _STANDIN_ROTATE:
            line = ('ADMISSIBILITY skill %d: rotating stand-in (%s -> %s, '
                    'next Catch turned back %.1f deg): %s'
                    % (idx, skill.site.name, tt.target.name,
                       _standin_rotation_deg(skill.site, tt.target),
                       self._admissibility_line(idx, u_cand, res)
                       .split(': ', 1)[1]))
        else:
            line = self._admissibility_line(idx, u_cand, res)
        self._note_once(idx, 'ADMISSIBILITY', line)
        u_dy = np.asarray(res.u[0], dtype=float).reshape(2).copy()
        u_apex = float(res.u[1])
        if ctx is not None:
            self._ctx_cache[idx] = ctx
        self._u_cache[idx] = (x, u_dy, u_apex)
        return u_dy, u_apex

    def _catch_context(self, idx: int, skill: Skill, release_mm, x):
        """``(ctx, u_model)`` for CATCH ``skill``'s carried throw released
        at ``release_mm`` with seat offset ``x[2:4]``
        (:meth:`_catch_command_state`): :meth:`_throw_context` through
        :meth:`_context_or_refuse` (a context Learner's ValueError refuses).
        Read-only."""
        tt = skill.then_throw
        return self._context_or_refuse(
            idx, skill, release_site_of(skill), release_mm, tt.target,
            tt.y_d, np.asarray(x, dtype=float)[2:4])

    def _catch_command_state(self, skill: Skill, landing: Landing
                             ) -> Tuple[np.ndarray, np.ndarray]:
        """``(release_mm, x)`` for CATCH ``skill``'s carried throw from the
        CLAMPED ``landing``: where it releases (:meth:`_fold_release_mm`) and
        the Learner state ``x = (release site xy, seat offset xy)`` in m (a
        same-site fold's seat offset is its release, a carried fold's is the
        caught xy -- :meth:`_seat_offset_m`'s rule, derived here without the
        records :meth:`_catch_terminal` writes). Pure."""
        rel_site = release_site_of(skill)
        carried = rel_site is not skill.site
        release_mm = self._fold_release_mm(skill, landing)
        seat_xy = (np.asarray(landing.pos_mm, dtype=float)[:2] if carried
                   else release_mm[:2])
        seat_off = (seat_xy - np.asarray(skill.site.cup_mm, dtype=float)[:2]
                    ) / 1000.0
        x = np.array([float(rel_site.cup_mm[0]) / 1000.0,
                     float(rel_site.cup_mm[1]) / 1000.0,
                     float(seat_off[0]), float(seat_off[1])])
        return release_mm, x

    def _early_at_dispatch(self, idx: int, early: _EarlyCommand, u_cand,
                           t_abs_s: float) -> Tuple[bool, str]:
        """``(use, note)``: may the held early resolution of CATCH ``idx`` be
        used for the dispatch-time candidate ``u_cand``? Candidate against
        CANDIDATE (:attr:`_EarlyCommand.u_cand`), within
        :data:`EARLY_COMMAND_TOL_M` (xy norm) and
        :data:`EARLY_COMMAND_APEX_TOL_M`. Pure."""
        ms = (float(t_abs_s) - float(early.t_check_s)) * 1e3
        if early.u_cand is None:
            return False, ('ADMISSIBILITY-EARLY skill %d: the early check %.0f '
                           'ms before dispatch had no candidate (the Learner '
                           'refused it there) -> re-checked at dispatch'
                           % (idx, ms))
        d_xy = (np.asarray(u_cand[0], dtype=float).reshape(2)
                - np.asarray(early.u_cand[0], dtype=float).reshape(2))
        d_apex = float(u_cand[1]) - float(early.u_cand[1])
        moved = ('(%+.1f, %+.1f) mm apex %+.1f mm'
                 % (d_xy[0] * 1e3, d_xy[1] * 1e3, d_apex * 1e3))
        within = (np.all(np.isfinite(d_xy)) and math.isfinite(d_apex)
                  and float(np.hypot(d_xy[0], d_xy[1])) <= EARLY_COMMAND_TOL_M
                  and abs(d_apex) <= EARLY_COMMAND_APEX_TOL_M)
        if not within:
            return False, ('ADMISSIBILITY-EARLY skill %d: candidate moved %s '
                           'since the early check -> re-checked at dispatch'
                           % (idx, moved))
        return True, ('ADMISSIBILITY-EARLY skill %d: checked %.0f ms before '
                      'dispatch; candidate moved %s since (tolerance %.1f mm, '
                      'apex %.1f mm) -> the early resolution is sent'
                      % (idx, ms, moved, EARLY_COMMAND_TOL_M * 1e3,
                         EARLY_COMMAND_APEX_TOL_M * 1e3))

    def _catch_resolution(self, idx: int, skill: Skill, landing: Landing,
                          t_abs_s: float, release_mm, x, u_cand,
                          u_model=None,
                          ctx: Optional['lrn.ThrowContext'] = None
                          ) -> 'adm.Resolution':
        """Resolve CATCH ``idx``'s candidate ``u_cand`` against the online
        check at ``t_abs_s`` (:meth:`_resolve_catch_command`'s bullet list:
        the envelope, the stand-in, ``self.checker``). ``u_model`` is the
        MODEL command a refused candidate steps toward (``None`` -> ``y_d``,
        the identity prior); ``ctx`` the context Learner's query for the
        stand-in's forward model (:meth:`_forward_model_xy`). Writes NOTHING on the
        executor -- the checker call is its only effect -- so the early
        command can call it. ``AdmissibleError`` ->
        :class:`_NoAdmissibleCommand`."""
        tt = skill.then_throw
        rel_site = release_site_of(skill)
        dy, apex = tt.y_d
        dy = np.asarray(dy, dtype=float).reshape(2)
        apex = float(apex)
        if u_model is None:
            u_model = (dy.copy(), apex)
        else:
            u_model = (np.asarray(u_model[0], dtype=float).reshape(2).copy(),
                       float(u_model[1]))
        rel_cup_xy = np.asarray(rel_site.cup_mm, dtype=float)[:2]
        r_real_mm = release_mm[:2] - rel_cup_xy
        rule = self._standin_rule(skill)
        y_hat_xy = self._forward_model_xy(x, np.array([dy[0], dy[1], apex]),
                                          ctx=ctx)

        def _aim_mm(u, r_mm):
            return (self._commanded_target_mm(tt.target, u)
                    + self._flyback_for_offset_mm(r_mm, tt.y_d, float(u[1])))

        def verdict_fn(u):
            env = self._envelope_verdict(release_mm, _aim_mm(u, r_real_mm),
                                         float(u[1]))
            if env is not None:
                return env
            if rule == _STANDIN_NONE:      # (iii): the envelope alone
                return adm.CommandVerdict(True, float('nan'), 'OK', True)
            try:
                return self.checker(
                    CATCH, self._catch_standin(skill, landing, u, y_hat_xy),
                    t_abs_s, ball_id=skill.ball_id)
            except Exception as exc:   # fail closed: unevaluated, by name
                return adm.CommandVerdict(
                    False, float('nan'),
                    'CHECK_RAISED:%s: %s' % (type(exc).__name__, exc), False)

        try:
            return adm.resolve_command(verdict_fn, u_cand, u_model)
        except adm.AdmissibleError as exc:
            raise _NoAdmissibleCommand(
                'ADMISSIBILITY skill %d: %s' % (idx, exc)) from exc

    def _standin_rule(self, skill: Skill) -> str:
        """Which stand-in CATCH ``skill``'s carried Throw is checked on, by
        where its ball is NEXT caught (the Throw's target Site). Pure.

        (i) :data:`_STANDIN_SAME` -- the target IS this Catch's Site
            (self-toss, Columns, the oval's carried fold): the stand-in is
            this Segment with the landing moved to the predicted landing.
        (ii) :data:`_STANDIN_REFLECT` -- a same-site fold whose Throw goes to
            the OTHER Site of a point-symmetric pair (the hop: release Site
            xy == -target Site xy within :data:`STANDIN_SYMMETRY_TOL_MM`).
        (iv) :data:`_STANDIN_ROTATE` -- a ``columns_rotating`` Schedule's
            same-site fold whose Throw goes to a Site on the same circle
            about the platform origin, turned at most
            :data:`STANDIN_ROTATE_MAX_DEG` (S(k) -> S(k+2),
            :func:`_standin_rotation_deg`). Every other Pattern never reaches
            this test.
        (iii) :data:`_STANDIN_NONE` -- anything else (asymmetric Sites, a
            carried fold aimed off its catch Site, a rotating Attempt's
            Stop): no faithful stand-in exists from the streaming seed, so
            the envelope alone admits it.
        """
        tt = skill.then_throw
        if tt.target.name == skill.site.name:
            return _STANDIN_SAME
        rel_site = release_site_of(skill)
        if rel_site is skill.site:
            asym = (np.asarray(rel_site.cup_mm, dtype=float)[:2]
                    + np.asarray(tt.target.cup_mm, dtype=float)[:2])
            if float(np.max(np.abs(asym))) <= STANDIN_SYMMETRY_TOL_MM:
                return _STANDIN_REFLECT
            if (self.schedule.pattern == sch.COLUMNS_ROTATING
                    and _standin_rotation_deg(rel_site, tt.target)
                    is not None):
                return _STANDIN_ROTATE
        return _STANDIN_NONE

    def _catch_standin(self, skill: Skill, landing: Landing, u,
                       y_hat_xy) -> CatchTerminal:
        """THE stand-in terminal for checking command ``u`` on CATCH
        ``skill`` (CLAMPED ``landing``; ``y_hat_xy`` = :meth:`_forward_model_xy`)
        -- the one builder the synchronous and the early path share. Pure.
        Rule (iii) has none (:meth:`_standin_rule`); asking raises.

        Every stand-in is the DISPATCHED Catch's own Segment -- its Site,
        clock (``t_land``, ``t_release``), arrival velocity, rest site and
        tilts, planned from the streaming seed -- with only the landing
        (and the release that rides it on a same-site fold) and the carried
        Throw's aim changed, because only that Segment has a seed the
        streaming plan actually provides.

        (i) target == this Site: ``landing_mm`` = the target's catch point +
            ``y_hat_xy(u)``, clamped by the lateral authority about the next
            Catch's schedule landing (target + ``y_d``); the Throw aimed by
            ``u``; a same-site fold releases from the stand-in landing xy, a
            carried fold from its release Site.
        (ii) the hop (point-symmetric Sites): the ball's next Catch is at the
            TARGET + ``y_hat``, seeded from THIS Segment's release. Reflected
            through the origin of the platform xy frame, that Catch IS this
            Segment's shape with the offsets negated: ``landing_mm`` = this
            Site's catch point - ``y_hat_xy(u)`` (clamped about this Site -
            ``y_d``, the reflection of the next Catch's schedule landing;
            the outward unit reflects with it, so the clamp commutes with
            the reflection), the Throw aimed at the commanded target with the
            lateral command reflected (``-u_dy``, same apex), its release
            riding the stand-in landing xy. Why not the target Site
            directly: that keeps this Catch's clock, seed and arrival
            velocity (pointing along the hop) and moves the landing 2 x the
            half-separation -- a Segment no pattern flies (the planner
            refused it UNVERIFIED in the 2026-11-06 sim hop run). The
            reflection is exact for the QP's geometry only where the leg
            layout is symmetric under a half turn, so it is a stand-in in the
            same sense the two-ball one is (one period early); the Segment
            that flies keeps its 100 % install-time gate. It is the seeding
            convention the offline sweep and the probe already use for
            Columns (the partner's release at the mirrored Site).
        (iv) rotating Columns (S(k) -> S(k+2), turned ``theta`` = 2 x the
            step about the platform origin): the ball's next Catch is rule
            (i) at the TARGET -- landing = target + ``y_hat_xy(u)``, clamped
            about target + ``y_d`` along the TARGET's outward unit, its
            Throw aimed by ``u`` (at S(k+4)) -- and that whole Segment turned
            back by ``theta`` is THIS Segment's shape: its seed Site S(k+1)
            maps to S(k-1), the one this Segment's seed really leaves, the
            arrival chord S(k) -> S(k+2) to S(k-2) -> S(k), this Catch's own.
            So ``landing_mm`` = this Site + R(-theta)(clamped landing -
            target), the release riding it, the Throw aimed at the commanded
            target with ``R(-theta) u_dy`` (same apex). Clamping before the
            turn keeps the next Catch's own clamp exact (the across-axis clip
            is a per-axis box, so it does not commute with a turn). Exact in
            the platform frame; the leg layout is evaluated ``theta`` early
            (<= :data:`STANDIN_ROTATE_MAX_DEG`), the inexactness (ii) accepts
            at 180 deg.
        """
        tt = skill.then_throw
        rule = self._standin_rule(skill)
        if rule == _STANDIN_NONE:
            raise ValueError('no stand-in for a cross-site Throw (%s -> %s)'
                             % (skill.site.name, tt.target.name))
        rel_site = release_site_of(skill)
        carried = rel_site is not skill.site
        rel_cup_xy = np.asarray(rel_site.cup_mm, dtype=float)[:2]
        dy = np.asarray(tt.y_d[0], dtype=float).reshape(2)
        apex = float(tt.y_d[1])
        u_xy = np.asarray(u[0], dtype=float).reshape(2)
        y_hat = np.asarray(y_hat_xy(u), dtype=float).reshape(2) * 1000.0
        if rule == _STANDIN_REFLECT:
            site_pt = np.asarray(skill.site.catch_site_mm(), dtype=float)
            pos = site_pt + np.array([-y_hat[0], -y_hat[1], 0.0])
            centre_xy = site_pt[:2] - dy * 1000.0
            out_u = self._outward_unit_at(skill.site)
            aim_u = (-u_xy, float(u[1]))
        else:
            target_pt = np.asarray(tt.target.catch_site_mm(), dtype=float)
            pos = target_pt + np.array([y_hat[0], y_hat[1], 0.0])
            centre_xy = self._commanded_target_mm(tt.target, (dy, apex))[:2]
            out_u = self._outward_unit_at(tt.target)
            aim_u = (u_xy, float(u[1]))
        if self.lateral_authority_m is not None:
            clipped, _a, _o, _i = self._lateral_clip_mm(pos[:2] - centre_xy,
                                                        out_u)
            pos[:2] = centre_xy + clipped
        if rule == _STANDIN_ROTATE:
            # (iv): everything above is rule (i) at the TARGET Site in the
            # Robot frame (the next Catch's own clamp, about its own outward
            # unit); map it onto THIS Catch rigidly, turning offsets back by
            # the Site-to-target angle (S(k+2) -> S(k), S(k+4) -> S(k+2)).
            rot = _rot2(-_standin_rotation_deg(skill.site, tt.target))
            site_pt = np.asarray(skill.site.catch_site_mm(), dtype=float)
            d = pos - target_pt
            pos = site_pt + np.array([*(rot @ d[:2]), d[2]])
            aim_u = (rot @ u_xy, float(u[1]))
        if carried:
            s_release = np.asarray(rel_site.throw_site_mm(), dtype=float)
        else:
            s_release = np.array([pos[0], pos[1],
                                  float(rel_site.throw_site_mm()[2])])
        then = ThrowAfterCatch(
            t_release_s=float(tt.t_release_abs_s), site_mm=s_release,
            target_mm=(self._commanded_target_mm(tt.target, aim_u)
                       + self._flyback_for_offset_mm(
                           s_release[:2] - rel_cup_xy, tt.y_d, float(u[1]))),
            flight_s=sch.flight_s(float(u[1])))
        return CatchTerminal(landing_mm=pos,
                             landing_vel_mm_s=landing.vel_mm_s,
                             t_land_s=float(landing.t_land_abs_s),
                             rest_site_mm=self._catch_rest_mm(skill, landing),
                             then_throw=then, hold_tilt=skill.hold_tilt,
                             receive_tilt=skill.receive_tilt,
                             fixed_tilt=skill.fixed_tilt,
                             banking_scale=float(skill.banking_scale))

    def _forward_model_xy(self, x, y_d_si,
                          ctx: Optional['lrn.ThrowContext'] = None):
        """``u -> y_hat_xy(u)`` (metres), the Learner's own forward model at
        ``(x, y_d)`` (a context Learner: ``local_model(ctx, y_d)``, ``ctx``
        None -> the identity) evaluated as the retired box clip did
        (``d[:2] + D[:2, :] (u - u_bar)``, at ``u``'s own apex). No Learner,
        no ``local_model``, thin support (``None``), a fit that raises or a
        non-finite prediction -> the identity, ``y_hat = u``."""
        def _identity(u):
            return np.asarray(u[0], dtype=float).reshape(2)

        local_model = (None if self.learner is None
                       else getattr(self.learner, 'local_model', None))
        if local_model is None:
            return _identity
        if self._takes_context and ctx is None:
            return _identity
        try:
            fit = local_model(ctx if self._takes_context else x, y_d_si)
            if fit is None:
                return _identity
            u_bar, D, d = (np.asarray(v, dtype=float) for v in fit)
            u_bar, D, d = u_bar.reshape(3), D.reshape(3, 3), d.reshape(3)
        except Exception:
            return _identity

        def _y_hat(u):
            u3 = np.array([float(np.asarray(u[0])[0]),
                           float(np.asarray(u[0])[1]), float(u[1])])
            y = d[:2] + D[:2, :] @ (u3 - u_bar)
            return y if np.all(np.isfinite(y)) else _identity(u)
        return _y_hat

    def _hop_command(self, idx: int, site, dy, apex, x,
                     ctx: Optional['lrn.ThrowContext'] = None):
        """The Holding start's command: ``y_d`` plus the learner's P1 column
        correction (read-only; see :meth:`_command_u`'s ``entry_hop`` note).

        Frame check (2026-10-11): ``dy`` is a landing offset relative to the
        TARGET site's catch point (:meth:`_commanded_target_mm`), and the hop's
        ``y_d`` is ``(0, apex)`` exactly like a column throw's, so the query
        ``learner.command(x, y_d)`` of an old-API Learner -- ``x`` =
        (release-site xy, zero seat offset: the hop is released from rest,
        while a carried column throw queries with its real seat offset) -- is
        a NEIGHBOURING question to a column throw's from that site, and its
        ``delta = u - y_d`` is the same quantity. A context Learner (P1) is
        asked for its MODEL command instead (``model_command(ctx, y_d)``):
        the global gain is the correction the hop used to borrow from the
        column's rows.

        Lateral part: clipped to ``hop_lateral_authority_m`` (the Hop's own,
        70 mm at launch since 2026-12-06; ``lateral_authority_m`` before) about ``dy`` (the hop's
        cross-site lateral target stays where it is). Apex part: unclipped
        (until 2026-11-06 it was clipped to the SAME-site box's apex range; the
        online envelope resolution replaces that). A learner that
        raises or returns non-finite falls back to ``u = y_d`` -- never a
        refusal.

        A context Learner (P1): since 2026-12-06 the hop is a Learner Throw
        of its OWN release kind, ``'holding_start'`` (:func:`_release_kind`;
        I-LEARN-1): it commands ``learner.command(ctx, y_d)``, the plant
        model's shared K and the holding_start lateral law plus the residual
        of earlier hop rows only, with the same lateral clip about ``dy``,
        and :meth:`_finalise_outcome` writes its row. Until then it commanded
        the free_cup MODEL command and wrote no row, so its own offset (+44,
        -47 mm in fixed Columns, Sitting 2026-12-06-robot-2) was never
        learned. ``ctx`` None (it could not be built) falls back to ``y_d``."""
        if self.learner is None:
            return dy, apex
        y_d_si = np.array([dy[0], dy[1], apex])
        rows = None
        try:
            if self._takes_context:
                if ctx is None:
                    raise ValueError('no throw context')
                u = np.asarray(self.learner.command(ctx, y_d_si),
                               dtype=float).reshape(3)
                evidence = getattr(self.learner, 'evidence', None)
                if evidence is not None:
                    rows = int(evidence(ctx)[1])
            else:
                u = np.asarray(self.learner.command(x, y_d_si),
                               dtype=float).reshape(3)
            if not np.all(np.isfinite(u)):
                raise ValueError('non-finite learner command')
        except Exception as exc:  # fallback to the old bypass, never refuse
            self._pending_notes.append(
                'HOP-COMMAND skill %d: learner query failed (%s); '
                'commanding y_d unchanged' % (idx, exc))
            return dy, apex
        d_dy = u[:2] - dy
        if self.hop_lateral_authority_m is not None:
            a = abs(self.hop_lateral_authority_m)
            d_dy = np.clip(d_dy, -a, a)
        u_dy = dy + d_dy
        u_apex = float(u[2])
        identity = abs(u_apex - apex) < 1e-9 and not np.any(d_dy)
        self._learned_u.add(idx)
        if rows is None:       # an old-API Learner (test duck type)
            tail = 'old-API Learner: no holding_start row'
            what = '%s column correction' % (site.name,)
        else:
            tail = 'holding_start rows used %d' % (rows,)
            what = '%s holding_start correction' % (site.name,)
        self._pending_notes.append(
            'HOP-COMMAND skill %d: %s%s: apex '
            '%.3f -> %.3f m, dy (%+.0f, %+.0f) mm (%s)'
            % (idx, what, ' (identity -- no rows near)' if identity
               else '', apex, u_apex, d_dy[0] * 1000.0, d_dy[1] * 1000.0,
               tail))
        return u_dy, u_apex

    # ── terminals ──

    @staticmethod
    def _commanded_target_mm(target_site, u) -> np.ndarray:
        """Where the ball is COMMANDED to land: the target site's catch point
        offset by ``u``'s landing-xy component.

        R2's learner is off, so ``u = y_d`` — the commanded landing IS the
        desired one.  At R3 this is the line that moves: ``u`` is
        :meth:`_command_u`'s output rather than the skill's raw ``y_d``, and it
        is one line because a throw carried by a catch reads it too.
        """
        dy, _apex = u
        dy = np.asarray(dy, dtype=float).reshape(2)
        target = np.asarray(target_site.catch_site_mm(), dtype=float)
        return target + np.array([dy[0] * 1000.0, dy[1] * 1000.0, 0.0])

    def _throw_terminal(self, idx: int, skill: Skill) -> ThrowTerminal:
        """A THROW's terminal: release at the site, landing where
        :meth:`_command_u` says.

        The planner's input is still a flight TIME; it is now DERIVED from
        the commanded apex (``schedule.flight_s``, the one conversion) rather
        than commanded directly, so the learner and the planner cannot
        disagree about which of the two a number is (2026-09-18)."""
        u_dy, u_apex = self._command_u(idx, skill.site, skill.target,
                                       skill.y_d,
                                       shadow_landing=skill.shadow_landing,
                                       entry_hop=skill.entry_hop,
                                       online_release_mm=(
                                           skill.site.throw_site_mm()))
        return ThrowTerminal(
            site_mm=skill.site.throw_site_mm(),
            target_mm=self._commanded_target_mm(skill.target, (u_dy, u_apex)),
            flight_s=sch.flight_s(u_apex), t_release_s=float(skill.t_abs_s))

    def _outward_unit(self, skill: Skill) -> Optional[np.ndarray]:
        """Unit xy vector pointing from the pattern's OTHER site(s) toward
        ``skill``'s site -- the direction a catch re-aim lengthens the transit
        to the next catch. ``None`` for a one-site pattern (no 'outward') or
        coincident sites."""
        return self._outward_unit_at(skill.site)

    def _outward_unit_at(self, site) -> Optional[np.ndarray]:
        """:meth:`_outward_unit` for a SITE (the P3a stand-in clamps a
        predicted landing at the carried throw's target site, which no skill
        in hand catches at yet)."""
        here = np.asarray(site.cup_mm, dtype=float)[:2]
        others = {}
        for sk in self.schedule.skills:
            if sk.kind not in (THROW, CATCH):
                continue
            # A folded CATCH's release site counts: outward is away from where
            # the loaded carry ends, whether or not a standalone THROW survives.
            for s_ in (sk.site, release_site_of(sk)):
                if s_.name != site.name:
                    others[s_.name] = np.asarray(s_.cup_mm, dtype=float)[:2]
        if not others:
            return None
        d = here - np.mean(list(others.values()), axis=0)
        n = float(np.linalg.norm(d))
        return d / n if n > 1e-6 else None

    def _clamp_lateral_to_schedule(self, idx: int, skill: Skill,
                                   landing: Landing,
                                   note: bool = True) -> Landing:
        """:meth:`_clamp_lateral_inner` plus the DEBUG catch-time offset
        (:attr:`catch_time_offset_s`) -- the one funnel every catch plan's
        touch-down time passes (dispatch, hand-corrected and tracker
        re-sends), so the offset is part of the plan as DISPATCHED and a
        later re-send compares like with like (never a late re-aim by the
        offset).  ``0.0`` returns the inner result untouched.  ``note=False``
        queues no ``AIM-LATERAL-CLAMPED`` line and spends no once-key (the
        early command's side-effect-free read, :meth:`_early_command`)."""
        out = self._clamp_lateral_inner(idx, skill, landing, note=note)
        off = self.catch_time_offset_s
        if off:
            out = Landing(pos_mm=out.pos_mm, vel_mm_s=out.vel_mm_s,
                          t_land_abs_s=float(out.t_land_abs_s) + off,
                          from_fit=out.from_fit)
        return out

    def _clamp_lateral_inner(self, idx: int, skill: Skill,
                             landing: Landing, note: bool = True) -> Landing:
        """Clamp ``landing``'s lateral (x, y) to within
        :attr:`lateral_authority_m` of the schedule's commanded landing for
        this catch (:meth:`_predicted_landing`'s ``pos_mm[:2]`` — the prior a
        catch is dispatched on, reused rather than re-derived). ``z``,
        ``vel_mm_s`` and ``t_land_abs_s`` pass through untouched: a tracker
        fit may move the catch in TIME and in arrival VELOCITY, never
        laterally beyond the authority.

        **The time this keeps is always a vetted one** (2026-10-04). Every
        tracker landing reaching here came through :meth:`_tracked_landing`,
        i.e. passed :meth:`_valid_tracked_landing`: inside the landing-time
        band of THIS catch's schedule and inside
        :data:`TRACKED_LANDING_LATERAL_IDENTITY_MM` of its site. An estimate
        too far off to be this ball is refused WHOLE there and the catch
        keeps the schedule; the clamp only ever clips a valid estimate's xy
        to the platform's authority. Before this, a +101.9 mm estimate of
        the OTHER columns ball was clipped here and its time (one beat
        early) kept, and the install refused WINDOW_TOO_SHORT (2026-10-02).

        Why: the plant's lateral landing bias is real and constant-velocity
        (``y`` +0.05..+0.12 m, growing with apex), so a converged fit
        routinely asks for an 80-95 mm lateral re-aim. Two such re-aims were
        ACCEPTED and the ball was dropped both times ("RESEND skill 2: the
        fit moved the landing 84.4 mm / 95.1 mm in +y", 2026-09-18 sitting,
        ``temp/logs/launch_r2gate_20260918_1325.log``); the 52 further
        solves that instead REFUSED the move (``REJECTED_CYCLE_INFEASIBLE``,
        LIMIT_VEL/ACC/JERK) are the banking-saturation class of
        ``logbook/2026-09-16-banking-saturates-on-small-lateral-offsets.md``
        — an 80 mm lateral catch move inside the pre-catch dive saturates the
        banking step. Meanwhile every SCHEDULE-aimed catch at the same site
        caught balls that landed 50-75 mm off: the cup tolerates the miss,
        the platform does not tolerate the move. The clamp lifts with
        :attr:`lateral_authority_m` — the same knob :meth:`_command_u` already
        clamps the learner's lateral command to. Owner 2026-09-16 pinned the
        node's launch default at 0.0 mm — zero authority clamps every
        lateral landing exactly onto the schedule site, i.e. fully pinned —
        until the planner carried banking that could afford the move; owner
        2026-09-21 lifted the pin to 40.0 mm once the cup-contact contract's
        amplitude-aware banking landed
        (``plans/archived/cup-contact-contract.md`` § 6). This method's clamp
        logic and its ``0.0``/``None`` special cases are unchanged; only the
        node's default input to it moved.

        **Inward / outward / across (2026-10-13).** On a two-site pattern the
        offset is split along the unit pointing away from the other site:
        OUTWARD is capped at :attr:`catch_outward_authority_m`, INWARD at
        :attr:`catch_inward_authority_m` (35 mm at launch, so the learner-
        predicted prior of :meth:`_prior_landing` -- +27 mm inward at P1 in
        sitting 7 -- passes), and the ACROSS part keeps
        :attr:`lateral_authority_m` per axis. A one-site pattern keeps the
        per-axis :attr:`lateral_authority_m` box. The clamp is centred on the
        ``y_d`` landing (:meth:`_predicted_landing`), never on the learned
        prior, so the authority is measured from the pattern's site.

        ``None`` (:attr:`lateral_authority_m` unset) or no schedule prior for
        this catch (:meth:`_predicted_landing` returns ``None`` — a ball
        thrown before ``t0``, the one catch the schedule cannot aim at all)
        both leave ``landing`` exactly as given: there is nothing to clamp
        toward in the second case, exactly as before this change.
        """
        if self.lateral_authority_m is None:
            return landing
        predicted = self._predicted_landing(idx, skill)
        if predicted is None:
            return landing
        sched_xy = np.asarray(predicted.pos_mm, dtype=float)[:2]
        landing_xy = np.asarray(landing.pos_mm, dtype=float)[:2]
        offset = landing_xy - sched_xy
        out_u = self._outward_unit(skill)
        clipped, a_mm, out_mm, in_mm = self._lateral_clip_mm(
            offset, out_u, self._hop_bias_mm(idx, skill, out_u))
        clamped_xy = sched_xy + clipped
        bite_mm = np.abs(landing_xy - clamped_xy)
        key = (idx, 'AIM-LATERAL-CLAMPED')
        if (note and float(np.max(bite_mm)) > 1.0
                and key not in self._resend_notes):
            self._resend_notes.add(key)
            axis = int(np.argmax(np.abs(offset)))
            along = None if out_u is None else float(np.dot(offset, out_u))
            if along is not None and along > out_mm + 1.0:
                side = ('OUTWARD side, authority %.0f mm (inward %.0f mm)'
                        % (out_mm, in_mm))
            elif along is not None and along < -in_mm - 1.0:
                side = ('INWARD side, authority %.0f mm (outward %.0f mm)'
                        % (in_mm, out_mm))
            else:
                side = 'authority %.0f mm' % a_mm
            # The applied offset, not "keeps the site": the clamp pulls the
            # aim to the authority EDGE, so the catch still moves up to that
            # far off the schedule's site (2026-10-19, the 20 mm moves of the
            # held-axis reload were read as "stayed on the site").
            self._pending_notes.append(
                'AIM-LATERAL-CLAMPED skill %d: aim landing %+.1f mm in %s '
                'off the schedule\'s site, clamped to %+.1f mm applied '
                '(the catch moves that far from the site) (%s)'
                % (idx, offset[axis], 'xy'[axis], float(clipped[axis]), side))
        pos_mm = np.array([clamped_xy[0], clamped_xy[1],
                          float(np.asarray(landing.pos_mm, dtype=float)[2])])
        return Landing(pos_mm=pos_mm, vel_mm_s=landing.vel_mm_s,
                      t_land_abs_s=landing.t_land_abs_s,
                      from_fit=landing.from_fit)

    def _hop_bias_mm(self, idx: int, skill: Skill, out_u) -> float:
        """How far OUTWARD of its Site (mm, along ``out_u``) the schedule's
        commanded landing sits for CATCH ``idx`` when it is the Hop's Catch
        (BUG-198: the Hop's ``y_d`` carries ``hop_outward_bias_m`` as its
        ``land_dy_m``); ``0.0`` for every other Catch, so they are untouched.
        The Hop's bias is read from that one ``y_d``, no second copy."""
        if out_u is None:
            return 0.0
        prev = _previous_release(self.schedule, idx, skill.ball_id)
        if prev is None:
            return 0.0
        producer = self.schedule.skills[prev[4]]
        if producer.kind != THROW or not getattr(producer, 'entry_hop', False):
            return 0.0
        # The bias scalar (|dy|), not its projection on ``out_u``: for a
        # rotating pair the Hop's feed-to-target line and the outward unit of
        # the target Site differ by a few degrees, and the owner's rule is
        # stated on the bias itself.
        dy = np.asarray(prev[2][0], dtype=float).reshape(2) * 1000.0
        return float(np.hypot(dy[0], dy[1]))

    def _lateral_clip_mm(self, offset, out_u, hop_bias_mm: float = 0.0):
        """The catch-aim clamp's arithmetic (:meth:`_clamp_lateral_inner`),
        pure: ``offset`` (mm, about the schedule landing) clipped by the
        lateral authority, split along ``out_u`` (the outward unit, ``None``
        for a one-site pattern). Returns ``(clipped, a_mm, out_mm, in_mm)``
        (the last two ``None`` for a one-site pattern). Requires
        :attr:`lateral_authority_m` set.

        ``hop_bias_mm`` (the Hop's Catch only, owner 2026-12-07): the
        schedule landing already sits that far outward of the Site, and the
        outward authority is measured from the SITE, so the Cup is never
        re-aimed outward of the Site by more than ``max(bias, authority)``:
        the allowance from the schedule landing is
        ``max(0, outward - bias)``. The inward allowance is unchanged (the
        distance back through the Site grows by the bias, by design); ``0``
        is bit for bit the old clamp."""
        a_mm = abs(self.lateral_authority_m) * 1000.0
        out_mm = in_mm = None
        if out_u is None:
            # One-site pattern: no 'inward'/'outward' -- today's per-axis box.
            clipped = np.clip(offset, -a_mm, a_mm)
        else:
            # Two-site pattern (2026-10-13): split the offset along the
            # outward unit and across it. ALONG: [-inward, +outward]; ACROSS:
            # the lateral authority per axis (the banking budget). With the
            # sites on one axis (every pattern flown) and inward == outward
            # == lateral this is exactly the old per-axis box.
            out_mm = (a_mm if self.catch_outward_authority_m is None
                      else min(self.catch_outward_authority_m * 1000.0, a_mm))
            if hop_bias_mm > 0.0:
                out_mm = max(0.0, out_mm - float(hop_bias_mm))
            in_mm = (a_mm if self.catch_inward_authority_m is None
                     else self.catch_inward_authority_m * 1000.0)
            along = float(np.dot(offset, out_u))
            across = offset - along * out_u
            clipped = (min(max(along, -in_mm), out_mm) * out_u
                       + np.clip(across, -a_mm, a_mm))
        return clipped, a_mm, out_mm, in_mm

    def _reaim_moved_enough(self, idx: int, skill: Skill, landing: Landing,
                            clamped: Landing, committed_mm) -> bool:
        """The position half of the WITHIN-TOLERANCE fence of BOTH re-aim
        paths (:meth:`_resend_live_catch` over xyz, :meth:`_catch_bump_decide`
        over xy, by the length of ``committed_mm``): True when the re-aim is
        worth a solve.

        An axis counts when its CLAMPED move (``clamped`` minus the committed
        aim) exceeds :attr:`resend_pos_tol_mm` -- the rule since 2026-09-18,
        which keeps a Fit that only asks for a lateral move the Catch may not
        take from spending a solve.  It ALSO counts when the lateral clamp
        bit that axis AND the Fit's unclamped demand there exceeds the
        tolerance (so it is not Fit noise) AND the clamped move is more than
        ``min(tolerance, half the authority on that side)``.  Without that
        second arm an authority at or below the tolerance could never be
        used by a re-aim from a Catch committed at its Site: a 16-36 mm
        outward demand clamped to exactly the 10 mm outward authority was
        judged 10.0 <= 10.0 and discarded, on the re-send and the bump
        alike, and the Cup never moved (Sittings 2026-11-27 and 2026-11-28,
        six lost Feeds).  The half-authority floor keeps a Catch already at
        (or within half the authority of) the edge from being re-solved for
        the sliver the clamp leaves, so the arm adds at most the one solve
        an authority above the tolerance already paid."""
        tol = self.resend_pos_tol_mm
        n = len(committed_mm)
        committed = np.asarray(committed_mm, dtype=float)[:n]
        applied = np.asarray(clamped.pos_mm, dtype=float)[:n] - committed
        if float(np.max(np.abs(applied))) > tol:
            return True
        predicted = self._predicted_landing(idx, skill)
        if predicted is None:
            return False      # nothing to clamp toward: the clamp never bit
        demand = np.asarray(landing.pos_mm, dtype=float)[:2] - committed[:2]
        # The applied offset from the Site, per axis: on a bitten axis this
        # is the authority on that side (the clamp put the aim on the edge).
        edge = (np.asarray(clamped.pos_mm, dtype=float)[:2]
                - np.asarray(predicted.pos_mm, dtype=float)[:2])
        for i in range(2):
            if abs(float(demand[i] - applied[i])) <= 1e-9:
                continue      # the clamp did not bite this axis
            # 1e-6 mm: a zero authority (fully pinned) never re-aims on
            # float residue between two clamps onto the same Site.
            floor = max(min(tol, abs(float(edge[i])) / 2.0), 1e-6)
            if (abs(float(demand[i])) > tol
                    and abs(float(applied[i])) > floor):
                return True
        return False

    def _catch_terminal(self, idx: int, skill: Skill,
                        landing: Landing,
                        t_abs_s: Optional[float] = None) -> CatchTerminal:
        """A CATCH's terminal, plus the throw it carries when the schedule
        folded one onto it (``schedule.ThenThrow``).

        The carried release's INSTANT and TARGET are the SCHEDULE's, not the
        tracker's: a re-send re-solves the whole remaining window against a
        refined landing with both unchanged, because the pattern's beat is what
        the other hand is already flying against. The carried throw's command
        is :meth:`_command_u`'s, cached under THIS catch's ``idx`` — a re-send
        calls this again and gets the SAME command back.

        **A cup that is not carried does not translate** (owner 2026-09-28,
        narrowed 2026-10-17 for the oval, plan two-ball-oval § 2.7). On a
        SAME-SITE fold the release POSITION is where the ball was CAUGHT, not
        the site: the platform does not translate while it holds a ball
        between a catch and the release that follows it.
        Measured — at the 2026-09-27 22:37 R4 sitting every throw that
        followed a laterally re-aimed catch missed by +32..+114 mm in y and
        the chains dropped. With the release pinned to the site, the plan
        dragged the platform the 20 mm from the catch xy back to the site
        DURING the 0.35 s dwell (peak ~100 mm/s lateral, ~1.2 deg bank) while
        the ball rode the hand down, so the ball left a platform that was
        level and stationary at release yet carried +85..+110 mm/s of
        unplanned lateral velocity; the throws from a cup that had NOT moved
        (the first of each chain) landed within 20 mm of the aim. So
        ``ThrowAfterCatch.site_mm`` is the CLAMPED landing's xy at this site's
        release z. ``target_mm``, ``flight_s`` and ``t_release_s`` are
        unchanged: the pattern still names the SITE as the target, and the
        ballistics from the offset release absorb the <= 30 mm shift as a
        <= 35 mm/s lateral launch component (30 mm over a 0.86 s flight).
        Re-centring on the nominal site belongs in the flight — the SETTLE
        tail AFTER the ball has left — which is why ``rest_site_mm`` stays
        ``skill.site.rest_site_mm()``. A re-send re-derives the release xy
        from the refined landing (the same rule as ``rest_mm`` for the
        held-axis catch below), and the position chosen is recorded under this
        catch's ``idx`` (:attr:`_carried_release_mm`) so the priors built for
        the NEXT catch fly from the release the plan actually uses
        (:meth:`_release_pos_mm`).

        On a CROSS-SITE fold (``then_throw.release_site`` set, fixed-role
        patterns) the translation IS the carry: the release is at
        ``release_site`` EXACTLY, the planner carries the ball from the clamped
        landing to it under C-CUP-4, the aim is computed from that planned
        release toward the landing target (no fly-back:
        :meth:`_offset_flyback_mm` is zero), the catch offset stays in the
        learner state ``x[2:4]`` (:meth:`_seat_offset_m`) -- it shapes the
        carry's entry -- and the release-position error is a diagnostic only.

        **Measured cost, 2026-09-28** (``sim/skills_gate.py --learn --pattern
        self_toss``, seeds 0-4): the release position is now a function of the
        PREVIOUS landing, i.e. plant state the learner's static ``u -> y`` map
        cannot see, and on 2 of the 5 seeds (0 and 3) the learner+plant pair
        limit-cycled -- the landing walking up to 50 mm off the site and back
        over ~12 throws, failing the monotone-decay rule, with band entry
        unchanged (3 throws) and 25/25 caught, 0 drops. The coupling gain is
        the plant's launch-speed bias: an offset release must fly the offset
        back as lateral velocity, and a launch 11 % fast over a flight 11 %
        long delivers ~1.23x of it. The fix is to stop hiding the offset from
        the learner rather than to stop offsetting the release: it goes into
        the state the learner is queried with and the state its row carries
        (``x[2:4]``, :meth:`_command_u` / :meth:`_register_outcome`), which is
        the slot ``memory.Experience`` always reserved for it.

        **Bounds:** the release offset is bounded by the same lateral
        authority the landing is (:attr:`lateral_authority_m`, 30 mm at the
        launch default since 2026-11-02, BUG-52; 20 mm at R4), and the online ``validate_cycle`` gate remains the
        authority: a ``REJECTED_CYCLE_INFEASIBLE`` on a re-aimed carried throw
        is the expected surface.

        ``landing`` itself is clamped laterally first
        (:meth:`_clamp_lateral_to_schedule`) — the ONE place a landing becomes
        a catch terminal, so dispatch, the hand-corrected re-send and the
        live tracker re-send all pass through the same lateral authority.

        ``rest_site_mm`` and ``hold_tilt`` pass ``skill.rest_site_mm`` /
        ``skill.hold_tilt`` straight through when the schedule set them (R4
        reload's held-axis CATCH — ``schedule.compile_reload``,
        ``segments.hold_axis_site``); ``skill.site.rest_site_mm()`` is the
        default every pre-R4 CATCH still gets. ``receive_tilt`` (R5, the
        BB-fed columns feed catch) passes ``skill.receive_tilt`` straight
        through the same way — ``None`` for every catch that does not set it.

        **P3a (``self.checker`` set).** The carried throw's command is the
        ONLINE one: on the first call for ``idx`` (cache empty) it is resolved
        by :meth:`_resolve_catch_command` at ``t_abs_s`` -- the DISPATCH
        instant, which :meth:`_dispatch` passes. Every later call (the
        learned-prior fallback, both re-sends) finds the cache filled and
        never re-checks; a first call without ``t_abs_s`` refuses (fail
        closed). With :attr:`early_command` the check may already have run
        before the dispatch (:meth:`_early_command`); the dispatch's
        :meth:`_resolve_catch_command` decides whether that resolution is
        used.
        """
        landing = self._clamp_lateral_to_schedule(idx, skill, landing)
        if skill.point_throw is not None:
            return joined_exchange_terminal(skill, landing)
        then_throw = None
        tt = skill.then_throw
        if tt is not None:
            # The release rides the CAUGHT xy (docstring above): only z is the
            # site's, because the release height is the stroke's geometry, not
            # the ball's arrival point. Recorded BEFORE the command is asked
            # for, because how far this release sits off its site is half of
            # the learner's state vector (:meth:`_command_u`'s ``x[2:4]``).
            rel_site = release_site_of(skill)
            release_mm = self._fold_release_mm(skill, landing)
            if rel_site is not skill.site:
                # CARRIED fold: the release is AT the release site exactly,
                # whatever the landing; the catch offset is the carry's entry.
                self._carried_catch_xy_mm[idx] = np.asarray(
                    landing.pos_mm, dtype=float)[:2].copy()
            self._carried_release_mm[idx] = release_mm
            if (self.checker is not None and not tt.shadow_landing
                    and idx not in self._u_cache):
                if t_abs_s is None:
                    raise _NoAdmissibleCommand(
                        'ADMISSIBILITY skill %d: the online check needs the '
                        'dispatch instant (internal: a first command asked '
                        'for outside the dispatch) -- refusing an unchecked '
                        'command' % (idx,))
                self._resolve_catch_command(idx, skill, landing,
                                            float(t_abs_s))
            u_dy, u_apex = self._command_u(
                idx, rel_site, tt.target, tt.y_d,
                seat_offset_m=self._seat_offset_m(idx),
                shadow_landing=tt.shadow_landing)
            then_throw = ThrowAfterCatch(
                t_release_s=float(tt.t_release_abs_s),
                site_mm=release_mm,
                target_mm=(self._commanded_target_mm(tt.target, (u_dy, u_apex))
                           + self._offset_flyback_mm(idx, tt.y_d, u_apex)),
                flight_s=sch.flight_s(u_apex))
        # The rest site (one copy, :meth:`_catch_rest_mm`, which the P3a
        # stand-in reads too). When `skill.rest_site_mm` is set:
            # HELD-AXIS CATCH (R4 reload): `skill.rest_site_mm` was computed
            # ONCE at compile time, from the ANNOUNCED landing --
            # `_clamp_lateral_to_schedule` above (a dispatch or a live re-send
            # on a tracker fit, `AIM_TRACKER`) can move `landing.pos_mm` off
            # that exact point, and the pinned rest site would then sit off the
            # NEW axis line through the refined landing -- the catch's TERMINAL
            # (the rest it settles to after touch-down) must be on the line it
            # holds, which the settle-site check refuses otherwise. So the rest
            # site is RE-DERIVED from the refined landing at THIS catch's own
            # hold_tilt, keeping only the z the schedule chose (U2 cross-unit
            # contract, `uc.SETTLE_CUP_Z_MM`) -- not the pinned xy.
            #
            # This says NOTHING about where the catch STARTS (I-CATCH-6,
            # 2026-10-19): the seed is the COMMANDED state at the origin/splice
            # knot (the pre-tilt REST's terminal on the ANNOUNCED line, or a
            # mid-flight knot of the installed plan), and it is no longer
            # required to be on the refined line. `cup_cycle._assemble`'s
            # capture move translates the platform from that seed onto this
            # line by the contact window's first knot (or refuses `CATCH_AXIS`
            # past `CAPTURE_MAX_OFFSET_M` / too few knots). Nothing here may
            # assume `start == line`; before the capture a dispatch with a
            # tracker-refined landing was refused and ended the attempt (balls
            # 17 and 18, 2026-10-19). A dispatch with no re-aim (`landing`
            # still the skill's own compile-time value) recomputes to the SAME
            # point, so this is a no-op there.
        rest_mm = self._catch_rest_mm(skill, landing, idx)
        return CatchTerminal(landing_mm=landing.pos_mm,
                             landing_vel_mm_s=landing.vel_mm_s,
                             t_land_s=float(landing.t_land_abs_s),
                             rest_site_mm=rest_mm, then_throw=then_throw,
                             hold_tilt=skill.hold_tilt,
                             receive_tilt=skill.receive_tilt,
                             fixed_tilt=skill.fixed_tilt,
                             banking_scale=float(skill.banking_scale))

    def _rest_terminal(self, skill: Skill) -> RestTerminal:
        """A REST's terminal. ``rest_site_mm`` / ``tilt`` / ``holds_ball``
        pass the skill's own fields straight through — R4's PRE-TILT and
        DECAY RESTs (``schedule.compile_reload``) are the callers that set
        them to anything other than the pre-R4 defaults (the site's own
        level rest point, no tilt, holding a ball)."""
        rest_mm = (skill.rest_site_mm if skill.rest_site_mm is not None
                  else skill.site.rest_site_mm())
        return RestTerminal(rest_site_mm=rest_mm, t_rest_s=float(skill.t_abs_s),
                            tilt=skill.rest_tilt, holds_ball=skill.holds_ball,
                            frame_at_site=bool(getattr(
                                skill, 'rest_frame_at_site', False)))

    def _release_pos_mm(self, release_idx: int) -> np.ndarray:
        """Where the ball released by ``schedule.skills[release_idx]`` actually
        leaves the cup — the ONE place that question is answered, so every
        ballistic prior built on a release uses the release the PLAN uses.

        A plain THROW releases at its site. A CATCH's carried throw releases
        from where the ball was caught (:meth:`_catch_terminal`, 2026-09-28),
        so its position is read back from :attr:`_carried_release_mm`.

        The recorded value is the one chosen at that catch's LATEST call —
        its dispatch, or the last ACCEPTED re-send or bump that refined its
        landing (a refused re-send restores it, BUG-81). A prior
        built between the dispatch and a later re-send therefore uses a
        release that the re-send can still move, by at most the re-aim delta
        (<= :attr:`lateral_authority_m`, 30 mm): a <= 35 mm/s launch-velocity
        difference, far inside the tracker fit that supersedes this prior the
        moment the ball is in the air (:meth:`_catch_aim`, rank 1 vs rank 2).
        The site is the fallback when nothing is recorded — a release this
        executor has not planned yet, which is what every caller assumed
        before this unit.
        """
        recorded = self._carried_release_mm.get(release_idx)
        if recorded is not None:
            return np.asarray(recorded, dtype=float)
        return np.asarray(
            release_site_of(self.schedule.skills[release_idx]).throw_site_mm(),
            dtype=float)

    def _offset_flyback_mm(self, idx: int, y_d, u_apex: float) -> np.ndarray:
        """The aim shift (mm, z = 0) that makes a carried release's offset fly
        back EXACTLY, so the learner never sees it.

        A release ``r`` off its site must put ``-r`` of lateral displacement
        into the flight for the ball to land where a release AT the site
        would have. The planner realises that displacement as a lateral
        launch component over the PLANNED flight; the plant then scales the
        whole launch vector by some speed ratio ``s`` (the hand's stroke
        overspeed; the launch lies along the cup axis with the platform
        stationary at release, so axial == the whole vector), which
        multiplies every ballistic displacement by ``s**2`` -- the apex AND
        the lateral reach alike, because both go as v^2/g. ``s**2`` is
        therefore already in hand: it is the ratio the learner commands to
        land the apex, ``g = apex_desired / u_apex`` (1.0 while the memory
        is cold). Aiming ``r * (1 - 1/g)`` toward the release side plans a
        displacement of ``-r/g`` that the plant stretches to ``-r``: the
        landing is ``site + g * u_dy``, free of ``r``, and the learner's
        ``u -> y`` map is the same one a throw from rest teaches it.

        WHY a closed form here and not the learner: without it the release
        offset is plant state a static ``u -> y`` memory cannot represent --
        each landing error is re-aimed into the next release (the catch
        follows the ball), ~(g - 1) of it returns with the opposite sign,
        and the memory, fitting ``y`` on ``u`` from rows the offset
        contaminates, hunts: the 2026-09-28 sim gate walked the landing to
        -50 mm and back over ~12 throws on seeds 0 and 3 (0 drops, 25
        makes, but the pattern left the site) with or without the offset in
        ``x[2:4]`` -- the affine fit's ``delta_x`` slope is not identifiable
        from 25 throws at one site. The offset stays in ``x`` (honest state;
        the schema slot was reserved for it), and this shift removes the
        thing it would have had to learn.

        ``g`` is clamped to [0.5, 2.0]: outside that band the apex command
        is not a plant gain but a refusal in the making,
        and a wild ``1/g`` must not steer the aim."""
        return self._flyback_for_offset_mm(
            self._release_offset_m(idx) * 1000.0, y_d, u_apex)

    @staticmethod
    def _flyback_for_offset_mm(r_mm, y_d, u_apex: float) -> np.ndarray:
        """:meth:`_offset_flyback_mm` for an explicit release offset ``r_mm``
        (xy, mm, off the RELEASE site) -- the P3a stand-in's release is not
        recorded in :attr:`_carried_release_mm`."""
        r_mm = np.asarray(r_mm, dtype=float).reshape(2)
        if float(np.max(np.abs(r_mm))) == 0.0:
            return np.zeros(3)
        apex_d = float(y_d[1])
        g = apex_d / float(u_apex) if float(u_apex) > 0.0 else 1.0
        g = min(max(g, 0.5), 2.0)
        k = 1.0 - 1.0 / g
        return np.array([r_mm[0] * k, r_mm[1] * k, 0.0])

    def _release_offset_m(self, idx: int) -> np.ndarray:
        """How far the release planned for skill ``idx`` sits off its RELEASE
        site, in METRES -- what :meth:`_offset_flyback_mm` flies back. ``(0, 0)``
        when nothing is recorded (a plain THROW, a catch not yet built) and
        EXACTLY zero for a carried fold, whose release is pinned at its site."""
        recorded = self._carried_release_mm.get(idx)
        if recorded is None:
            return np.zeros(2)
        return ((np.asarray(recorded, dtype=float)[:2]
                 - np.asarray(release_site_of(self.schedule.skills[idx]).cup_mm,
                              dtype=float)[:2]) / 1000.0)

    def _seat_offset_m(self, idx: int) -> np.ndarray:
        """The learner state ``x[2:4]`` for skill ``idx``, in METRES
        (``memory.Experience``'s "seat-offset xy of the ball just caught"): a
        same-site fold's recorded release minus its site (today's quantity,
        bump included), a CARRIED fold's clamped landing minus its CATCH site
        (the carry's entry state). One conversion, read by the learner QUERY
        (:meth:`_command_u`), the forward prior and the row
        (:meth:`_register_outcome`), so they cannot disagree."""
        sk = self.schedule.skills[idx]
        rec = (self._carried_catch_xy_mm.get(idx) if _is_carried(sk)
               else self._carried_release_mm.get(idx))
        if rec is None:
            return np.zeros(2)
        return ((np.asarray(rec, dtype=float)[:2]
                 - np.asarray(sk.site.cup_mm, dtype=float)[:2]) / 1000.0)

    def _predicted_landing(self, idx: int, skill: Skill) -> Optional[Landing]:
        """The PREDICTED landing for a catch-with-throw that must dispatch at
        its SCHEDULED instant, before the tracker has one (plan owner decision
        2026-09-13, "at release, then refine"): the landing the ball's
        previous throw was commanded to ACHIEVE, built from the schedule
        alone -- ``y_d`` (the DESIRED offsets), not whatever ``_command_u``
        actually sent, because the learner's whole job is to make its command
        land AT ``y_d``.

        Since 2026-10-13 this is the REFERENCE, not the dispatch prior: the
        centre :meth:`_clamp_lateral_to_schedule` clamps every aim about and
        the landing :meth:`_valid_tracked_landing` gates a tracker estimate
        against, plus the fallback prior. The dispatch prior itself is
        :meth:`_prior_landing`, which prefers the learner's FORWARD
        prediction of the (clipped) command actually sent -- the ball lands
        where the plant takes that command, which is ``y_d`` only when the
        clip did not bite.

        Position and time follow directly from ``y_d``; the arrival velocity
        is the no-drag ballistic arrival from the previous throw's release
        site to that landing over the flight the ``y_d`` APEX implies
        (``schedule.flight_s``, then ``ballistics_bc`` -- one gravity, plan
        § 2.6, the same closed form the reach/reload path already uses).

        ``None`` when this ball's previous release is not part of this
        schedule at all (columns' very first catch, of a ball thrown before
        ``t0``) -- the caller falls back to waiting for the tracker, exactly
        as every catch did before this unit.

        **R4 reload:** ``skill.landing_prior`` -- an EXTERNALLY-observed
        arrival (Ball Butler's own announcement, ``schedule.compile_reload``)
        -- takes priority over the schedule-derived prediction below, because
        such a catch has no release of its own in this schedule for
        ``_previous_release`` to find (a schedule-internal ``None`` would
        otherwise fall this catch straight to the tracker, which is the
        RIGHT fallback for a ball thrown before ``t0`` but the WRONG one here
        -- the announcement already says exactly where BB's ball is headed).

        **B2's phantom ball (``schedule.is_phantom``):** the tracker never
        runs for it (``_tracked_landing``'s own guard), so the "fall back to
        the tracker" escape above is dead for it -- a phantom catch with no
        release of its own in this schedule yet (the SAME "already airborne
        before t0" first catch the paragraph above describes, just of a
        ball that was never really thrown) would otherwise end the attempt
        ``NO_LANDING`` on a track that can never arrive. It gets the ONE
        landing a phantom can ever have: a plain self-toss at this site,
        synthesised from the pattern's own flight time for THAT ball
        (``self.schedule.flight_for(ball_id)`` -- ``flight_s`` unless the two
        balls fly to different Apexes, JP-9) --
        the identical ``ballistics_bc`` closed form below, just with no
        ``prev`` to read ``site``/``y_d``/``release_idx`` off, because this
        ball was never really released.
        """
        if skill.landing_prior is not None:
            lp = skill.landing_prior
            return Landing(pos_mm=lp.pos_mm, vel_mm_s=lp.vel_mm_s,
                          t_land_abs_s=lp.t_land_abs_s)
        prev = _previous_release(self.schedule, idx, skill.ball_id)
        if prev is None:
            if self.schedule.is_phantom(skill.ball_id):
                flight_s = self.schedule.flight_for(skill.ball_id)
                pos_mm = skill.site.catch_site_mm()
                launch_vel = ballistics_bc.launch_velocity(
                    skill.site.throw_site_mm(), pos_mm, flight_s)
                vel_mm_s = ballistics_bc.arrival_velocity(launch_vel, flight_s)
                return Landing(pos_mm=pos_mm, vel_mm_s=vel_mm_s,
                              t_land_abs_s=float(skill.t_abs_s))
            return None
        site, t_release_s, y_d, target, release_idx = prev
        pos_mm = self._commanded_target_mm(target, y_d)
        flight_s = sch.flight_s(float(y_d[1]))
        launch_vel = ballistics_bc.launch_velocity(
            self._release_pos_mm(release_idx), pos_mm, flight_s)
        vel_mm_s = ballistics_bc.arrival_velocity(launch_vel, flight_s)
        return Landing(pos_mm=pos_mm, vel_mm_s=vel_mm_s,
                       t_land_abs_s=t_release_s + flight_s)

    def _prior_landing(self, idx: int, skill: Skill
                       ) -> Tuple[Optional[Landing], str]:
        """``(landing, aim_source)``: the DISPATCH prior for CATCH ``idx``
        (:meth:`_catch_aim` step 2) -- :meth:`_learned_prior_landing` when it
        has one (label :data:`AIM_SCHEDULE_LEARNED`), else the schedule's
        ``y_d`` landing :meth:`_predicted_landing` (label :data:`AIM_SCHEDULE`;
        Ball Butler's announced ``landing_prior`` is also this label and keeps
        its priority). ``(None, '')`` only where :meth:`_predicted_landing` is
        ``None`` too."""
        learned = self._learned_prior_landing(idx, skill)
        if learned is not None:
            return learned, AIM_SCHEDULE_LEARNED
        predicted = self._predicted_landing(idx, skill)
        if predicted is None:
            return None, ''
        return predicted, AIM_SCHEDULE

    def _learned_prior_landing(self, idx: int, skill: Skill
                               ) -> Optional[Landing]:
        """Where the learner's FORWARD model (``learner.predict``) expects
        this ball to land from the command its previous release actually SENT
        -- or ``None`` (the caller falls back to ``y_d``,
        :meth:`_predicted_landing`).

        Why not ``y_d`` (owner decision 2, 2026-10-13). The command that
        reaches the platform is BOUNDED -- by :attr:`lateral_authority_m`
        (until 2026-11-06 also by an admissible box, on the apex and on this
        very prediction laterally) -- so a plant
        bias the learner sees but may not command away lands the ball at
        ``y_d`` + that residual, not at ``y_d``. Sitting 7: P1 landed +27 mm toward P2
        (the learner's unclipped command was -24 mm, the then columns box
        allowed -4), every catch whose tracker fit never converged (28 in L2, every
        Holding start catch among them) stayed on the ``y_d`` prior, and every
        landing < 30 mm off the aim was caught. The forward model is the same
        local fit that produced the command (``learner.predict``'s
        docstring), queried at the cached ``(x, u)`` of :attr:`_u_cache` --
        no new per-throw state, only the :attr:`_learned_u` flag -- with
        ``x[2:4]`` the LATEST release offset, as :meth:`_register_outcome`
        writes the row. The Holding start borrowed the P1 learner (:meth:`_hop_
        command`), so its catch asks the same model the same question.

        Position: the predicted landing offset about the TARGET's catch point
        (:meth:`_commanded_target_mm`, the memory's ``y`` frame); time:
        ``t_release + flight_s(predicted apex)``, so ``t_land`` moves with the
        apex the plant is expected to fly; the arrival velocity follows from
        the release the plan uses exactly as :meth:`_predicted_landing`'s.

        ``None`` for: an externally announced ball (``landing_prior`` keeps
        priority), no learner or one without ``predict``, no previous release
        in this schedule, a release whose command did not come through the
        learner (a shadow landing, a hop whose query fell back), or any
        failure or non-finite answer of the prediction.

        Control-system walk-through (CLAUDE.md rule). At dispatch the prior
        moves the CATCH terminal by the learner's predicted residual -- at
        most :attr:`catch_inward_authority_m` (35 mm at launch) toward the
        other site, :attr:`catch_outward_authority_m` away, because it passes
        :meth:`_clamp_lateral_to_schedule` like every aim. The catch is still
        a solved segment gated by the online ``validate_cycle`` (a prior the
        limits cannot fly is refused as any aim is). A converged tracker fit
        still outranks it at dispatch (:meth:`_catch_aim` step 1) and
        re-aims it after (:meth:`_resend_live_catch`). The next throw
        releases from the caught xy (:attr:`_carried_release_mm`), so the
        learner's state ``x[2:4]`` carries the shift and
        :meth:`_offset_flyback_mm` flies it back -- no new terminal kind, no
        change to the beat or to the throw's own command.
        """
        if skill.landing_prior is not None or self.learner is None:
            return None
        predict = getattr(self.learner, 'predict', None)
        if predict is None:
            return None
        prev = _previous_release(self.schedule, idx, skill.ball_id)
        if prev is None:
            return None
        site, t_release_s, y_d, target, release_idx = prev
        if release_idx not in self._learned_u or release_idx not in self._u_cache:
            return None
        x, u_dy, u_apex = self._u_cache[release_idx]
        x = np.asarray(x, dtype=float).copy()
        x[2:4] = self._seat_offset_m(release_idx)
        u = np.array([float(u_dy[0]), float(u_dy[1]), float(u_apex)])
        dy = np.asarray(y_d[0], dtype=float).reshape(2)
        y_d_si = np.array([dy[0], dy[1], float(y_d[1])])
        if self._takes_context:
            ctx = self._ctx_cache.get(release_idx)
            if ctx is None:
                return None
        try:
            if self._takes_context:
                # The row's question: the cached context with the LATEST
                # release position and seat offset (:meth:`_latest_ctx`).
                query = self._latest_ctx(release_idx, ctx)
            else:
                query = x
            y_hat = np.asarray(predict(query, u, y_d_si),
                               dtype=float).reshape(3)
            if not np.all(np.isfinite(y_hat)):
                return None
            flight_s = float(sch.flight_s(float(y_hat[2])))
            pos_mm = self._commanded_target_mm(
                target, (y_hat[:2], float(y_hat[2])))
            launch_vel = ballistics_bc.launch_velocity(
                self._release_pos_mm(release_idx), pos_mm, flight_s)
            vel_mm_s = ballistics_bc.arrival_velocity(launch_vel, flight_s)
        except Exception:  # a prior that cannot be built falls back to y_d
            return None
        if not (math.isfinite(flight_s) and flight_s > 0.0
                and np.all(np.isfinite(vel_mm_s))):
            return None
        return Landing(pos_mm=pos_mm, vel_mm_s=vel_mm_s,
                       t_land_abs_s=float(t_release_s) + flight_s)

    def _catch_aim(self, idx: int, skill: Skill, t_abs_s: float):
        """``(landing, aim_source)`` for CATCH ``idx`` at dispatch time, per
        :attr:`catch_aim_source`. ``(None, '')`` means nothing can aim it yet
        (the caller waits, then ends :data:`NO_LANDING`).

        Under :data:`AIM_TRACKER` (the live default, owner 2026-09-18) the
        rule is ONE order, ranked by how much each source knows about THIS
        flight:

        1. the tracker's landing when it carries ``from_fit`` — the
           converged gravity-fixed parabola is the only estimate that has
           seen the ball's ACTUAL release, and the release lags its knot by
           0.019-0.137 s throw to throw (2026-09-17), which the schedule
           cannot know and no learner can remove;
        2. the prior (:meth:`_prior_landing`) — the learner's forward
           prediction of the command actually sent when there is one
           (:data:`AIM_SCHEDULE_LEARNED`, 2026-10-13), else the schedule's
           ``y_d`` landing (:meth:`_predicted_landing`, :data:`AIM_SCHEDULE`)
           — available the instant this ball's previous release is in this
           schedule;
        3. an UNFITTED tracker landing (the Kalman fallback) — its crossing
           runs 0.06-0.20 s late and grows later through the descent, so it
           ranks BELOW the prior, but it is the only thing left for a ball
           thrown before ``t0``.

        No step of that order waits. A catch that waits for the tracker is a
        catch that does not happen (2026-09-15: all 13 self-tosses ended
        ``NO_LANDING`` on a mocap marker that never came), and a
        catch-with-throw that waits dispatches AFTER its own ball's release,
        splicing into the launch THROW's settle tail — 262 743 mm/s³ of leg
        jerk against a 150 000 limit on every attempt (2026-09-13), where the
        release-snap dispatch accepts at 78 326. Later fits refine the
        committed catch in :meth:`_resend_live_catch`, which is where the
        tracker earns its place; the dispatch never blocks on it.

        Under :data:`AIM_SCHEDULE` only step 2 runs, with no tracker call at
        all — the open-loop A/B arm. Either way the one catch the schedule
        cannot aim, of a ball released before ``t0``, falls through to the
        tracker: not a carve-out, the absence of any alternative.
        """
        if self.catch_aim_source == AIM_TRACKER:
            tracked = self._tracked_landing(idx, skill)
            if tracked is not None and tracked.from_fit:
                return tracked, AIM_TRACKER
            prior, label = self._prior_landing(idx, skill)
            if prior is not None:
                return prior, label
            if tracked is not None:
                return tracked, '%s (no converged fit)' % AIM_TRACKER
            return None, ''
        predicted = self._predicted_landing(idx, skill)
        if predicted is None:
            tracked = self._tracked_landing(idx, skill)
            return (tracked, AIM_TRACKER) if tracked is not None else (None, '')
        return self._prior_landing(idx, skill)

    def _tracked_landing(self, idx: int, skill: Skill) -> Optional[Landing]:
        """The tracker's landing for CATCH ``idx``, gated by
        :meth:`_valid_tracked_landing`, or ``None``. The ONE place the
        tracker is called and its answer checked, shared by the aim
        (:meth:`_catch_aim`) and the re-aim (:meth:`_resend_live_catch`) so
        the two can never disagree about what a usable landing is.

        **B2's phantom ball never reaches the tracker at all** — the
        enforcement point for "a phantom ball's catches are open-loop on
        the schedule" (``schedule.Schedule.is_phantom``'s docstring): there
        is no real ball for ``self.tracker`` to have latched onto, so
        calling it risks aiming at whatever it happens to be tracking
        instead. Returning ``None`` here sends both callers straight to
        :meth:`_predicted_landing` (the schedule's own commanded landing) —
        the fallback every catch already takes for a ball with no tracker
        answer, not a new code path.
        """
        if self.schedule.is_phantom(skill.ball_id):
            return None
        if self.tracker is None:
            return None
        landing = self._valid_tracked_landing(
            idx, skill, self.tracker(skill.ball_id))
        # Report latch (see :attr:`_PendingCatch.last_fit_landing`).  One
        # tick: the resend/bump path polls the tracker here at t_land-0.4 s
        # with the ball IN_FLIGHT and a converged fit (landing within ~10 ms
        # of the schedule) -> the valid, from_fit landing is stored; ticks
        # later the same poll is skipped (catch_freeze_s) and at
        # t_land+0.53 s the provider answers None, but the report reads the
        # stored value.  No extra tracker call: this IS the existing poll.
        if landing is not None and landing.from_fit:
            self._fit_latch_by_idx[idx] = landing
            for pend in self._pending_catches:
                if pend.catch_idx == idx:
                    pend.last_fit_landing = landing
        return landing

    def _valid_tracked_landing(self, idx: int, skill: Skill,
                               landing: Optional[Landing]
                               ) -> Optional[Landing]:
        """``landing`` if it can be THIS catch's ball, else ``None`` -- the
        catch half of the two-ball association contract (module comment
        above :func:`tracked_landing_refusal`), and the ONE gate the aim
        (:meth:`_catch_aim`) and the re-aim (:meth:`_resend_live_catch`) both
        read through (:meth:`_tracked_landing`). ``None`` means the catch
        keeps the schedule.

        1. It must land AFTER this ball's own previous release
           (:func:`_previous_release`): a tracker whose estimator is not reset
           until the ball's next physical release (the sim tracker) keeps
           returning the FROZEN landing of the flight that just ended. Routine,
           so refused silently.
        2. It must pass :func:`tracked_landing_refusal` against the landing
           the schedule predicts for this catch (:meth:`_predicted_landing`):
           within :func:`tracked_landing_band_s` of its instant and
           :data:`TRACKED_LANDING_LATERAL_IDENTITY_MM` of its xy. On
           2026-10-02 skill 3 (B at P1) was handed A's converged fit, one beat
           early and 100 mm over: the lateral clamp kept its TIME and the
           install refused WINDOW_TOO_SHORT (-0.228 s) on every fed-columns
           attempt. Refused once per catch with a ``TRACKER-IDENTITY-REFUSED``
           line.

        An externally announced ball (``skill.landing_prior``) is gated on the
        announcement instead, the band also capped at
        :data:`EXTERNAL_LANDING_TIME_BAND_S` (the announcement is that ball's
        timing authority). With no previous release in this schedule and no
        prior there is nothing to gate against: accept as before."""
        if landing is None:
            return None
        band_s = tracked_landing_band_s(self._identity_beat_s())
        if skill.landing_prior is not None:
            band_s = min(EXTERNAL_LANDING_TIME_BAND_S, band_s)
        else:
            prev = _previous_release(self.schedule, idx, skill.ball_id)
            if prev is None:
                return landing
            if float(landing.t_land_abs_s) <= prev[1]:
                return None
        predicted = self._predicted_landing(idx, skill)
        refusal = tracked_landing_refusal(
            landing, predicted.t_land_abs_s, predicted.pos_mm, band_s)
        if refusal is None:
            return landing
        self._note_identity_refused(
            ('catch', idx),
            'TRACKER-IDENTITY-REFUSED skill %d (%s): %s -- not this '
            'catch\'s ball; the catch keeps the schedule'
            % (idx, ball_label(skill.ball_id), refusal), self._pending_notes)
        return None

    def _note_identity_refused(self, key, line: str, sink: List[str]) -> None:
        """Queue ``line`` on ``sink`` the first time ``key`` is refused."""
        if key in self._identity_refused:
            return
        self._identity_refused.add(key)
        sink.append(line)

    def _release_landing(self, pend: '_PendingOutcome',
                         landing: Optional[Landing], lines: List[str], *,
                         band_cap_s: Optional[float] = None
                         ) -> Tuple[Optional[Landing], Optional[str]]:
        """The release half of the association contract: ``(landing, None)``
        if ``landing`` can be ``pend``'s own flight, ``(None, reason)`` if not
        (``reason`` ``None`` too for no landing, or the silently-refused
        previous flight). The ONE gate :meth:`_advance_release_evidence` and
        :meth:`_advance_outcomes` read the tracker through.

        Same rule as the catch (:func:`tracked_landing_refusal`), against this
        release's own scheduled landing: ``t_land_scheduled_s`` (release +
        flight of the COMMANDED apex) and the commanded landing xy
        (``target_xy_mm`` + the command's lateral offset). On 2026-10-02 the
        throw-2/3 OUTCOME rows were the OTHER ball's flight -- one beat off
        ("release -556..-584 ms"), 100 mm over -- and 33 such rows reached the
        learner's memory. Logged once per throw. ``band_cap_s`` tightens the
        band further for one caller (the release evidence's own
        :data:`RELEASE_FIT_TOL_S`)."""
        if landing is None or float(landing.t_land_abs_s) <= pend.t_release_s:
            return None, None
        sched_xy = (np.asarray(pend.target_xy_mm, dtype=float)[:2]
                    + 1000.0 * np.asarray(pend.u, dtype=float)[:2])
        band_s = tracked_landing_band_s(self._identity_beat_s())
        if band_cap_s is not None:
            band_s = min(band_s, float(band_cap_s))
        refusal = tracked_landing_refusal(
            landing, pend.t_land_scheduled_s, sched_xy, band_s)
        if refusal is None:
            return landing, None
        if (band_cap_s is not None and 'identity bound' in refusal
                and bool(getattr(landing, 'from_fit', False))):
            # The release evidence's own caller only: the time band passed
            # (that check comes first in tracked_landing_refusal), so this is
            # a flight at this release's instant landing wild. Wording only.
            off = (np.asarray(landing.pos_mm, dtype=float)[:2] - sched_xy)
            pend.wild_off_mm = float(np.max(np.abs(off)))
        self._note_identity_refused(
            ('throw', pend.throw_no),
            'TRACKER-IDENTITY-REFUSED throw %d (%s): %s -- not this '
            'release\'s flight; no evidence or row from it'
            % (pend.throw_no, ball_label(pend.ball_id), refusal), lines)
        return None, refusal

    # ── the tick ──

    @staticmethod
    def _finalise_floor_s(pend: _PendingOutcome) -> float:
        """The EARLIEST instant ``pend`` can finalise, whatever the tracker
        does next: :meth:`_outcome_window`'s close with the anchor at its
        floor (the scheduled landing; a later fit only defers it) and the
        open at its floor (the release). <= ``_outcome_window(pend)[1]``
        always, so a test against it cannot be invalidated by a fit that
        moves the observed landing earlier."""
        t_sched = float(pend.t_land_scheduled_s)
        close = t_sched + CAUGHT_WINDOW_S
        if pend.t_seat_close_s is not None:
            close = min(close, float(pend.t_seat_close_s))
        return min(max(float(pend.t_release_s), close),
                   SkillExecutor._outcome_window(pend)[1])

    def _early_command(self, t_abs_s: float) -> None:
        """P3a EARLY COMMAND (the P3a logbook entry's Discussion): compute AND check the NEXT
        undispatched CATCH-with-throw's command in the idle slot before its
        dispatch, when and only when that cannot change the command. Runs
        from :meth:`tick` before the dispatch loop, while the attempt runs,
        with a :attr:`checker` wired and :attr:`early_command` on. All of:

        (a) ``idx`` is the lowest undispatched index (every earlier skill is
            dispatched; the executor is single-threaded, so the last install
            has RETURNED and the worker is idle), it is a CATCH with a
            ``then_throw`` that is not ``shadow_landing``, and no LATER
            undispatched skill is due before it (the dispatch loop skips a
            not-yet-due skill, so it would dispatch first and move the
            record);
        (b) no pending outcome can finalise before the dispatch tick
            (:meth:`_finalise_floor_s` + the decide lag >= the dispatch
            instant): memory rows are appended only when an outcome
            finalises (``on_experience``), so the Learner's memory now is the
            memory it will have at dispatch -- and on the dispatch tick
            :meth:`_advance_outcomes` runs AFTER the dispatch loop;
        (c) a landing from a SIDE-EFFECT-FREE read: the prior
            (:meth:`_prior_landing`) -- never :meth:`_catch_aim` (it latches
            ``_fit_latch_by_idx``, and its tracker read queues identity notes)
            -- clamped through the same funnel with ``note=False``;
        (d) ``dispatch - EARLY_COMMAND_MAX_S <= t_abs_s < dispatch``, where
            the dispatch instant is the tick the loop will dispatch on,
            ``dispatch_s() - dispatch_lookahead_s``;
        (e) the dispatch is a PINNED splice: the skill follows a release and
            carries ``schedule.HANDOFF_LEAD_S`` (``_assign_leads``), so
            :func:`_snap_to_release` splices it at the head's release knot
            whatever the instant and the early check plans the SAME Segment
            shape. Any other carried catch (a feed catch, the first catch
            after a REST or a THROW from rest) keeps the synchronous check:
            early, it would plan from an earlier, unsnapped knot with a
            longer window -- a different Segment.

        The record may still move between the check and the dispatch (a
        tracker re-send or bump of the live catch). Accepted (decision recorded in
        the P3a logbook entry, 2026-11-06): the stand-in is not a claim about the dispatch-time
        record but a model of this ball's NEXT catch, which will be seeded by
        a partner release that does not exist yet, so the streaming release
        state at the check instant and at the dispatch instant are two
        equally valid samples of "a partner release with some re-aim
        offset"; the Segment actually installed is still gated in full by
        the install-time ``validate_cycle`` on the real record.

        Then the candidate is computed exactly as the dispatch would
        (:meth:`_catch_command_state`, :meth:`_learner_candidate` without
        marking :attr:`_learned_u`) and resolved by :meth:`_catch_resolution`
        at ``t_abs_s``; the outcome (resolution, refusal, or a Learner that
        refused) is held in :attr:`_early_by_idx` -- NOTHING else on the
        executor is written (no cache, no learned mark, no note). At most one
        early resolution per skill, hence per tick. The dispatch then decides
        (:meth:`_resolve_catch_command`).

        What it changes on the machine: only WHEN the check runs (the tick
        blocks for it in the idle slot instead of at the dispatch) and the
        catch aim the early Learner state ``x[2:4]`` is read from -- the
        prior, up to 0.30 s earlier than the dispatch's aim. The Learner's
        kernel does not measure the seat offset (old law: bandwidth
        ``h_seat`` = 1.0 m; P1 Learner: position keyed on the release Site,
        ``learner._kernel_pos``), so the aim reaches the candidate only
        through the fly-back's lateral release velocity: measured 2026-11-06
        on the 3276-row corpus, a 10 mm aim difference moves the P1
        candidate by at most 0.37 mm and a 30 mm one by 0.88 mm at p95
        (1.18 mm max), against the 1 mm tolerance; any move above it is
        caught by the dispatch-time comparison and re-checked.
        """
        if self.checker is None or not self.early_command:
            return
        skills = self.schedule.skills
        idx = next((i for i in range(len(skills)) if i not in self.dispatched),
                   None)
        if idx is None:
            return
        skill = skills[idx]
        tt = skill.then_throw
        if (skill.kind != CATCH or tt is None or tt.shadow_landing
                or idx in self._early_by_idx or idx in self._u_cache):
            return
        # (e) PINNED splices only: the skill carries the handoff lead, which
        # `schedule._assign_leads` gives exactly to a skill whose base is at
        # or before the last release (its inline `follows_release`; no
        # predicate function exists, so its output is read here).
        if abs(float(skill.lead_s) - HANDOFF_LEAD_S) > 1e-9:
            return
        t_dispatch = float(skill.dispatch_s()) - self.dispatch_lookahead_s
        if not (t_dispatch - EARLY_COMMAND_MAX_S <= t_abs_s < t_dispatch):
            return                                               # (d)
        for j in range(idx + 1, len(skills)):                    # (a)
            if (j not in self.dispatched
                    and float(skills[j].dispatch_s()) < float(
                        skill.dispatch_s())):
                return
        lag = (MISSED_CATCH_DECIDE_LAG_S if self.seat_window is not None
               else 0.0)
        for pend in self._pending_outcomes:                      # (b)
            if self._finalise_floor_s(pend) + lag < t_dispatch:
                return
        try:
            prior, _label = self._prior_landing(idx, skill)      # (c)
            if prior is None:
                return
            self._early_resolve(idx, skill, tt, prior, t_abs_s)
        except Exception:
            # An early read must never be the place an error first surfaces:
            # store no early entry, so the dispatch computes and checks the
            # command synchronously and reports it through its own handling.
            return

    def _early_resolve(self, idx, skill, tt, prior, t_abs_s) -> None:
        """The computing half of :meth:`_early_command` (stores the entry)."""
        landing = self._clamp_lateral_to_schedule(idx, skill, prior,
                                                  note=False)
        release_mm, x = self._catch_command_state(skill, landing)
        dy, apex = tt.y_d
        try:
            ctx, u_model = self._catch_context(idx, skill, release_mm, x)
            u_cand = self._learner_candidate(
                idx, release_site_of(skill), tt.target,
                np.asarray(dy, dtype=float).reshape(2), float(apex), x,
                online=True, mark_learned=False, ctx=ctx)
        except _NoAdmissibleCommand:
            self._early_by_idx[idx] = _EarlyCommand(skill, t_abs_s, None)
            return
        try:
            res = self._catch_resolution(idx, skill, landing, t_abs_s,
                                         release_mm, x, u_cand,
                                         u_model=u_model, ctx=ctx)
        except _NoAdmissibleCommand as exc:
            self._early_by_idx[idx] = _EarlyCommand(skill, t_abs_s, u_cand,
                                                    refusal=exc)
            return
        self._early_by_idx[idx] = _EarlyCommand(skill, t_abs_s, u_cand,
                                                resolution=res)

    def tick(self, t_abs_s: float) -> List[str]:
        """Dispatch everything due by ``t_abs_s``; return the log lines.

        Dispatch and re-aim stop once the attempt has ended; outcome
        finalisation does not (plan § 2.7) — a ball already released can still
        be in flight when a LATER skill's refusal ends the attempt, and its
        landing row is still worth a cold memory. Callers should tick until
        :attr:`done`, not until ``attempt_ended``.

        **R3, when ``observations`` is wired**: ``obs.in_trajectory_mode`` is
        read EVERY tick the attempt is still running, not only at a dispatch —
        leaving the owning mode mid-skill (``ABORTED_MODE_CHANGED``) ends the
        attempt through whatever rest tail is already streaming, exactly like
        ``reload_sequencer.py``'s universal abort. With no ``observations``
        this block is skipped entirely: R2 behaviour, unchanged.

        **Dispatch look-ahead** (``dispatch_lookahead_s``, 2026-10-02): a skill
        dispatches on the first tick with ``dispatch_s() <= t_abs_s +
        dispatch_lookahead_s``, not ``<= t_abs_s``. Since the fresh-origin
        reservation (:func:`install_segment`'s ``reserve_fresh_lead``) a fresh
        THROW/CATCH plans over ``t_event - (t_now + lead)``, so every second
        between ``dispatch_s()`` and the instant the installer actually reads
        as ``t_now`` comes straight out of the plan's window: on the robot
        that is up to one orchestrator tick here, plus ``trajectory_node``'s
        ceil-snap of ``t_now`` onto the 40 Hz knot grid, plus the service
        transit — the live first throws of 2026-10-02 planned 0.375 s
        against the 0.4 s ``launch_s`` that
        ``plan_columns_first_cycle`` certifies. Dispatching the quantisation
        early keeps the planned window at or above ``window_s`` (by at most
        the look-ahead). A splice is unaffected except that it dispatches
        that much earlier: its ``k_s`` still follows ``t_now + lead``, so its
        window only grows. The installer is still handed the real
        ``t_abs_s``, never ``dispatch_s()``.
        """
        t_abs_s = float(t_abs_s)
        lines = []
        if not self.attempt_ended:
            obs = None if self.observations is None else self.observations(t_abs_s)
            self._note_fault(obs, t_abs_s)
            if obs is not None and obs.machine_fault:
                self.attempt_ended = True
                self.end_code = ABORTED_FAULT
                self.end_message = ('the machine faulted (control mode ERROR) '
                                    'mid-attempt')
                lines.append(
                    '%.3f END %s: the machine faulted (control mode ERROR) '
                    'mid-attempt — the rest tail already streaming is the '
                    'safe end' % (t_abs_s, ABORTED_FAULT))
            elif obs is not None and not obs.in_trajectory_mode:
                self.attempt_ended = True
                self.end_code = ABORTED_MODE_CHANGED
                self.end_message = ('left the streaming mode that owns the '
                                    'platform mid-attempt')
                lines.append(
                    '%.3f END %s: left the streaming mode that owns the '
                    'platform mid-attempt — the rest tail already streaming '
                    'is the safe end' % (t_abs_s, ABORTED_MODE_CHANGED))
            elif obs is not None and obs.hand_lane_refused:
                # FAIL CLOSED, and BEFORE the deviation can grow: the rest
                # tail is NOT the safe end here, because the firmware is not
                # following the lane at all — it is holding, and every knot
                # the plan walks on widens the gap the guard measures. The
                # caller's END path installs the hand-less hold that stops
                # the walk (see LANE_REFUSED).
                self.attempt_ended = True
                self.end_code = LANE_REFUSED
                self.end_message = ('the firmware refused a streamed lane '
                                    '(legs or hand) and is holding it')
                lines.append(
                    '%.3f END %s: the firmware refused a streamed lane (legs '
                    'or hand; sched_refused moved) and is HOLDING it — hold '
                    'the plan before the refused command walks into '
                    'MAX_DEVIATION' % (t_abs_s, LANE_REFUSED))
            elif obs is not None and obs.guard_latched:
                # LAST on purpose (see Observations.guard_latched).
                self.attempt_ended = True
                self.end_code = ABORTED_FAULT
                if obs.guard_fault == 'RECOVERING':
                    latch_txt = _HOST_RECOVERY_TEXT
                else:
                    latch_txt = ('the Teensy guard latched (/link_status '
                                 'fault_state)')
                self.end_message = '%s mid-attempt' % latch_txt
                lines.append(
                    '%.3f END %s: %s mid-attempt — the rest tail already '
                    'streaming is the safe end' % (t_abs_s, ABORTED_FAULT,
                                                   latch_txt))
            else:
                # P3a early command: BEFORE the dispatch loop, so it only ever
                # sees a skill the loop will NOT dispatch this tick (its rule
                # (d) is strictly before the dispatch instant), and AFTER the
                # mode / lane checks, so a check is never spent on an attempt
                # this tick is ending.
                self._early_command(t_abs_s)
                for idx, skill in enumerate(self.schedule.skills):
                    if idx in self.dispatched:
                        continue
                    if skill.dispatch_s() > (t_abs_s
                                             + self.dispatch_lookahead_s):
                        continue
                    dispatch_lines, deferred = self._dispatch(
                        idx, skill, t_abs_s, obs)
                    lines.extend(dispatch_lines)
                    if self.attempt_ended:
                        break
                    if deferred:
                        # A CATCH still waiting on its own landing (below) --
                        # keep schedule order: nothing later may dispatch
                        # ahead of it this tick.  Retried next tick.
                        break
                if not self.attempt_ended:
                    # Only :data:`AIM_TRACKER` re-aims: later fits refine
                    # the committed catch. Under :data:`AIM_SCHEDULE` the
                    # schedule's commanded landing IS the aim, so there is
                    # nothing to refine it with.
                    if self.catch_aim_source == AIM_TRACKER:
                        lines.extend(self._resend_live_catch(t_abs_s))
                if not self.attempt_ended and self.observations is not None:
                    lines.extend(self._advance_catch_evidence(t_abs_s))
                if not self.attempt_ended and self.observations is not None:
                    lines.extend(self._advance_release_evidence(t_abs_s))
        if self.attempt_ended and self.observations is not None:
            # An attempt that a LATER skill ended (a sibling ball's LIMIT_*
            # refusal, a mode change, a refused hand lane) can leave an
            # EARLIER catch's :class:`_PendingCatch` with its window still
            # open; `done` waits on that row, and `attempt_ended` never
            # resets, so the row must keep being visited here or the goal
            # hangs forever (audit, 2026-10-04 -- the same treatment
            # `_advance_outcomes` below already gets: outcomes keep
            # finalising after the attempt ends). Every exit of the per-row
            # loop drops the row whatever `attempt_ended` says; the live
            # ordering ("before `_advance_release_evidence`") only matters
            # while the attempt runs, which is the branch above.
            lines.extend(self._advance_catch_evidence(t_abs_s))
        if (self.attempt_ended and self.observations is not None
                and self._fault_seen_s is None and self._pending_outcomes
                and self._fault_settle_until_s is None
                and not self._closing_waiting()):
            # BUG-76: nobody below reads the fault flags this tick; look once
            # so a fault AFTER the end still reaches the pending rows.
            self._note_fault(self.observations(t_abs_s), t_abs_s)
        if self.attempt_ended and self._fault_settle_until_s is not None:
            lines.extend(self._advance_fault_settle(t_abs_s))
        if self.attempt_ended:
            lines.extend(self._advance_closing(t_abs_s))
        if self.attempt_ended and self.observations is not None:
            self._confirm_releases_after_end(t_abs_s)
        lines.extend(self._advance_outcomes(t_abs_s))
        return lines

    def _note_fault(self, obs, t_abs_s: float) -> None:
        """BUG-76: latch the first instant a fault is seen (bookkeeping)."""
        if (obs is not None and self._fault_seen_s is None
                and (obs.machine_fault or obs.guard_latched)):
            self._fault_seen_s = t_abs_s

    def _advance_fault_settle(self, t_abs_s: float) -> List[str]:
        """BUG-68: while a :data:`MISSED_CATCH` end is provisional, a fault
        seen now re-labels it :data:`ABORTED_FAULT`.

        Changes ``end_code``, ``end_message`` and log lines ONLY -- the stop
        path already ran (or is running) off the first END and nothing here
        arms a hold, a REST, a decay or a dispatch.  The rows the verdict
        already dropped stay dropped (the safe direction for the learner).
        """
        obs = None if self.observations is None else self.observations(t_abs_s)
        self._note_fault(obs, t_abs_s)
        if (obs is not None and (obs.machine_fault or obs.guard_latched)
                and self.end_code == MISSED_CATCH):
            self._fault_settle_until_s = None
            was = self.end_code
            cause = fault_cause(obs)
            self.end_code = ABORTED_FAULT
            self.end_kind = ''      # operator line only: no "at the CATCH"
            self.end_message = ('the machine faulted (%s) -- the fault '
                                'pre-empted the CATCH verdict' % cause)
            return [
                '%.3f END %s (was %s): the machine faulted (%s) just after '
                'the CATCH verdict -- the fault pre-empted it; the rows the '
                'verdict already dropped stay dropped'
                % (t_abs_s, ABORTED_FAULT, was, cause)]
        if t_abs_s >= self._fault_settle_until_s:
            self._fault_settle_until_s = None
        return []

    # ── D2: level the platform after an END (2026-10-19) ──

    @staticmethod
    def _tilted(tilt) -> bool:
        """A non-level ``(rx, ry)`` rad attitude (``None`` is level)."""
        return (tilt is not None
                and max(abs(float(tilt[0])), abs(float(tilt[1]))) > 1e-9)

    def note_ball_cancelled(self) -> None:
        """Ball Butler has confirmed its throw was CANCELLED (the node's
        ``bb/cancel_throw`` receipt): no ball is coming, so a pending closing
        decay stops waiting for the announced landing.  Sticky -- it may
        arrive before or after the END is planned."""
        self.ball_cancelled = True

    def closing_due_s(self) -> Optional[float]:
        """The wall-clock instant the closing decay will dispatch (the
        scheduled instant plus any fitted lateness), or ``None`` when none is
        pending.  Plans lazily, so a caller that has just ended the attempt
        itself (the node's Stop) can ask before the next tick."""
        if not self._closing_waiting():
            return None
        return self._closing_due_s()

    def _closing_due_s(self) -> float:
        if self.ball_cancelled:
            return self._closing_floor_s
        return (self.schedule.skills[self._closing_idx].dispatch_s()
                + self._closing_delay_s)

    def _closing_waiting(self) -> bool:
        self._plan_closing()
        return self._closing_state == _CLOSING_WAITING

    def _notice(self, severity: str, text: str) -> None:
        self.notices.append((severity, text))

    def _plan_closing(self) -> None:
        """Decide ONCE, at the first look after the attempt has ended, whether
        the END left the platform tilted with the schedule's own DECAY REST
        still undispatched -- and if so, arm the wait for it.

        **The defect (2026-10-19, DIAG Defect 2).** A reload attempt whose
        CATCH is refused (or Stopped, or any later END) after the PRE-TILT
        REST was flown ended with nothing left to command: the streaming
        plan's rest-terminal IS the tilted rest, held 70 s until a go_home.

        **The rule.** The last ACCEPTED install is a REST with a non-level
        ``rest_tilt``, or a CATCH with a ``hold_tilt`` and no carried throw
        (a carried CATCH ends in a release, which :meth:`stop_terminals` /
        the node's hold own).  The decay is the first UNDISPATCHED level REST
        after it with only plain CATCHes between (a THROW or a carried CATCH
        in between means this is not the reload's tilt-then-decay shape, and
        nothing is planned).  It dispatches at ITS OWN scheduled instant
        (``dispatch_s()`` = announced landing + REST_TAIL + margin - LEAD, the
        timing the success path flies, 2026-10-19 11:07:33), later by however
        much a converged tracker fit puts the landing after the announcement
        (:meth:`_advance_closing`) -- un-tilting under a falling ball moves
        the cup out from under it.

        **Excluded END codes.** :data:`LANE_REFUSED` (the firmware is HOLDING
        a refused lane; the node's forced hand-less hold is the safe end),
        :data:`ABORTED_MODE_CHANGED` (the operator has taken the platform) and
        :data:`ABORTED_FAULT` (a machine fault or a latched guard).
        """
        if self._closing_state or not self.attempt_ended:
            return
        self._closing_state = _CLOSING_NONE
        if not self.level_on_end:
            return
        if self.end_code in CLOSING_EXCLUDED_END_CODES:
            return
        skills = self.schedule.skills
        last = None
        for idx, _sk, res in self.results:
            if res.accepted:
                last = idx
        if last is None:
            return
        ls = skills[last]
        if ls.kind == REST:
            tilt = ls.rest_tilt
        elif ls.kind == CATCH and ls.then_throw is None:
            tilt = ls.hold_tilt if ls.fixed_tilt is None else ls.fixed_tilt
        else:
            return
        if not self._tilted(tilt):
            return
        cand = -1
        for j in range(last + 1, len(skills)):
            sk = skills[j]
            if sk.kind == REST and j not in self.dispatched:
                if not self._tilted(sk.rest_tilt):
                    cand = j
                break
            if sk.kind == CATCH and sk.then_throw is None:
                continue
            break
        if cand < 0:
            if ls.kind == CATCH and not any(
                    sk.kind == REST and not self._tilted(sk.rest_tilt)
                    for sk in skills[last + 1:]):
                # A held-attitude CATCH with no level REST after it in this
                # Schedule (a human_catch per-Throw Schedule holds one
                # skill): nothing here can level it. Said once, so the
                # no-op is visible; the caller owns the level exit
                # (human_catch: SkillNode._hc_close, I-PLAN-19).
                self._notice(
                    'INFO',
                    'END %s left the platform tilted %.1f deg (skill %d '
                    'CATCH) and this schedule holds no level REST after it: '
                    'no closing decay from the executor'
                    % (self.end_code or 'ATTEMPT_ENDED', math.degrees(
                        math.hypot(float(tilt[0]), float(tilt[1]))), last))
            return
        catch_idx = -1
        for k in range(cand - 1, -1, -1):
            if skills[k].kind == CATCH:
                catch_idx = k
                break
        decay = skills[cand]
        self._closing_idx = cand
        self._closing_catch_idx = catch_idx
        self._closing_tilt_deg = math.degrees(math.hypot(
            float(tilt[0]), float(tilt[1])))
        # Once the ball is known not to be coming, a pre-tilt REST that has
        # reached its terminal is already at rest: level at once from there.
        # A CATCH was streaming: wait for its own scheduled decay instant (the
        # catch's runway ends there; an earlier splice would be mid-slew).
        self._closing_floor_s = (float(ls.t_abs_s) if ls.kind == REST
                                 else decay.dispatch_s())
        self._closing_state = _CLOSING_WAITING
        self._notice(
            'INFO',
            'END %s left the platform tilted %.1f deg (skill %d %s): the '
            'schedule\'s DECAY REST (skill %d) will level it at %.3f'
            % (self.end_code or 'ATTEMPT_ENDED', self._closing_tilt_deg,
               last, ls.kind, cand, decay.dispatch_s()))

    def _advance_closing(self, t_abs_s: float) -> List[str]:
        """One tick of the closing decay's wait / dispatch (see
        :meth:`_plan_closing`).  Runs only after the attempt has ended and
        never dispatches anything but the planned level REST."""
        self._plan_closing()
        if self._closing_state != _CLOSING_WAITING:
            return []
        lines: List[str] = []
        obs = None if self.observations is None else self.observations(t_abs_s)
        self._note_fault(obs, t_abs_s)
        why = ''
        if obs is not None:
            if obs.machine_fault or obs.guard_latched:
                why = 'the machine faulted (%s)' % fault_cause(obs)
            elif not obs.in_trajectory_mode:
                why = 'the control mode left TRAJECTORY (disarm / E-stop)'
            elif obs.plan_superseded:
                why = ('another command replaced the streaming plan '
                       '(go_home / go_to_pose / hold)')
            elif obs.hand_lane_refused:
                why = 'the firmware is holding a refused lane'
        if why:
            self._closing_state = _CLOSING_CANCELLED
            text = ('DECAY-ON-END cancelled (END %s, platform left tilted '
                    '%.1f deg): %s' % (self.end_code, self._closing_tilt_deg,
                                       why))
            self._notice('WARN', text)
            return ['%.3f %s' % (t_abs_s, text)]
        skill = self.schedule.skills[self._closing_idx]
        if not self.ball_cancelled and self._closing_catch_idx >= 0:
            ck = self._closing_catch_idx
            catch = self.schedule.skills[ck]
            landing = self._tracked_landing(ck, catch)
            lines.extend(self._pending_notes)
            self._pending_notes = []
            if landing is not None and landing.from_fit:
                announced = (float(catch.landing_prior.t_land_abs_s)
                             if catch.landing_prior is not None
                             else float(catch.t_abs_s))
                delay = max(0.0, float(landing.t_land_abs_s) - announced)
                if abs(delay - self._closing_delay_s) >= 0.02:
                    self._notice(
                        'INFO',
                        'DECAY-ON-END: a converged fit puts the landing '
                        '%.3f s after the announcement -- the decay waits '
                        'that much longer (now due %.3f)'
                        % (delay, skill.dispatch_s() + delay))
                self._closing_delay_s = delay
        due = self._closing_due_s()
        if t_abs_s + self.dispatch_lookahead_s < due:
            return lines
        # The terminal moves with the lateness, and never plans under its own
        # window (a late tick shifts the rest, it does not squeeze the slew).
        t_full = t_abs_s + float(skill.lead_s) + float(skill.window_s)
        t_rest = (t_full if self.ball_cancelled
                  else max(float(skill.t_abs_s) + self._closing_delay_s,
                           t_full))
        terminal = dataclasses.replace(self._rest_terminal(skill),
                                       t_rest_s=t_rest)
        res = self.installer(skill.kind, terminal, t_abs_s,
                             ball_id=skill.ball_id)
        # The retry bound is on the SCHEDULE, not on the rebased terminal
        # (`t_rest` moves with `t_abs_s` every tick, so a guard against it can
        # never expire): retry a STALE_STATE only until the REST's scheduled
        # start (+ any fitted lateness); a ball-cancelled decay has no
        # schedule to honour, so it gets one second past its floor.
        retry_until = (self._closing_floor_s + 1.0 if self.ball_cancelled
                       else float(skill.t_abs_s) + self._closing_delay_s
                       - float(skill.window_s))
        if (not res.accepted and res.code == STALE_STATE
                and t_abs_s < retry_until):
            return lines + ['%.3f DECAY-ON-END-RETRY skill %d: %s -- retried '
                            'next tick' % (t_abs_s, self._closing_idx,
                                           res.message)]
        self.dispatched.add(self._closing_idx)
        self.results.append((self._closing_idx, skill, res))
        self._closing_state = _CLOSING_DONE
        if res.accepted:
            text = ('DECAY-ON-END: skill %d REST (level) installed at %.3f%s, '
                    'at rest %.3f -- the platform returns to level'
                    % (self._closing_idx, t_abs_s,
                       ' (Ball Butler throw cancelled -- no ball coming)'
                       if self.ball_cancelled else '', t_rest))
            self._notice('INFO', text)
        else:
            text = ('DECAY-ON-END refused %s (%s): the platform is left at '
                    '%.1f deg -- go_home'
                    % (res.code, res.message, self._closing_tilt_deg))
            self._notice('ERROR', text)
        return lines + ['%.3f %s' % (t_abs_s, text)]

    def _dispatch(self, idx: int, skill: Skill, t_abs_s: float,
                  obs: Optional[Observations] = None
                  ) -> Tuple[List[str], bool]:
        """Try to dispatch skill ``idx``.  Returns ``(lines, deferred)`` --
        ``deferred`` is True for a CATCH still waiting on its own landing and
        for a REST refused ``STALE_STATE`` before its scheduled start (both
        below); every other path dispatches, refuses, or ends the attempt
        outright and reports ``deferred=False``."""
        # `idx == 0` is the only skill any attempt can be SURE is a fresh
        # origin (Unit B): both `compile_one_ball` and `compile_columns`
        # build their opening REST as "a fresh install (no record yet)", and
        # every later skill splices onto the schedule's own already-streaming
        # plan. A non-fresh (closing) REST stays fully exempt -- only the
        # opening one is ever checked. A CATCH is excluded regardless of
        # index -- its seed is ALWAYS the live plan's own knot (never a fresh
        # origin, module docstring / `precondition_refusals`), and a
        # single-skill test schedule built to isolate a CATCH's own ladder
        # rows legitimately puts one at idx 0.
        fresh_origin = idx == 0 and skill.kind != CATCH
        if obs is not None and (skill.kind != REST or fresh_origin):
            # B2's phantom ball (`columns_1ball_fed`, `schedule.is_phantom`):
            # its cup is empty by design (facts.md / `Pattern.phantom_balls`
            # docstring -- "an empty cup is the phantom's normal state"), so
            # a THROW of it must never demand the ball-evidence rows
            # (`REJECTED_BALL_UNKNOWN`/`REJECTED_NO_BALL`) -- those exist to
            # catch a REAL throw whose ball was never confirmed seated, not
            # to refuse a deliberately-empty stroke.
            codes = precondition_refusals(
                obs,
                launch=(skill.kind == THROW
                       and not self.schedule.is_phantom(skill.ball_id)),
                skip_mocap=(skill.kind == REST))
            if codes:
                self.dispatched.add(idx)
                self.attempt_ended = True
                self.end_code = codes[0]
                self.end_message = ('the precondition ladder refused %s'
                                    % (', '.join(codes),))
                self.end_kind = skill.kind
                return (['%.3f END %s at skill %d (%s): the precondition '
                        'ladder refused %s'
                        % (t_abs_s, codes[0], idx, skill.kind,
                           ', '.join(codes))], False)
        try:
            if skill.kind == CATCH:
                landing, aim_source = self._catch_aim(idx, skill, t_abs_s)
                if landing is None:
                    deadline = (float(skill.t_abs_s) - CATCH_DEADLINE_WINDOW_S
                               - float(skill.lead_s))
                    if t_abs_s < deadline:
                        # Wait for landing (owner decision 2026-09-13): only a
                        # catch with NO previous release in this schedule AND
                        # no tracker landing at all reaches this (columns'
                        # very first catch, of a ball thrown before ``t0``) --
                        # under every aim source, because the ordered rule in
                        # :meth:`_catch_aim` aims from the schedule's prior
                        # the moment a previous release exists.  NOT marked
                        # dispatched, so
                        # `tick` calls this again next tick; the window this
                        # catch eventually plans is measured from whichever
                        # tick actually installs it, exactly as
                        # `install_segment` already measures every splice
                        # window against `t_now`, not a schedule's nominal
                        # one. A deferral long enough to land past the own
                        # throw's detach cone is not a special case: by then
                        # `_snap_to_release` finds `k_s > k_rel + n_detach` and
                        # this becomes an ORDINARY splice, seeded by
                        # `state_at_knot` rather than `release_state_at_knot`
                        # -- correct, because the head has already carried the
                        # ball past its cone on its own solved trajectory by
                        # the time this install reaches it.
                        return ([], True)
                    self.dispatched.add(idx)
                    self.attempt_ended = True
                    self.end_code = NO_LANDING
                    self.end_message = ('nothing to aim the catch at: no '
                                        'schedule prior and no tracker '
                                        'landing for %s'
                                        % (ball_label(skill.ball_id),))
                    self.end_kind = skill.kind
                    return (['%.3f END %s: no schedule prior and no '
                            'tracker landing for %s by the deadline '
                            '(%.3f s) — a catch cannot be aimed at a ball '
                            'nothing in this attempt has seen or thrown'
                            % (t_abs_s, NO_LANDING, ball_label(skill.ball_id),
                               deadline)],
                           False)
                self._dispatch_aim_label = aim_source
                terminal = self._catch_terminal(idx, skill, landing,
                                                t_abs_s=t_abs_s)
            elif skill.kind == THROW:
                terminal = self._throw_terminal(idx, skill)
            else:
                terminal = self._rest_terminal(skill)
        except _NoAdmissibleCommand as exc:
            self.dispatched.add(idx)
            self.attempt_ended = True
            self.end_code = NO_ADMISSIBLE_COMMAND
            self.end_message = str(exc)
            self.end_kind = skill.kind
            # The notes queued before the refusal (BUG-87's
            # ADMISSIBILITY-LANDING among them) ride out ahead of the END
            # line instead of being left queued.
            refused_notes = self._pending_notes
            self._pending_notes = []
            return (refused_notes
                    + ['%.3f END %s at skill %d (%s): %s'
                    % (t_abs_s, NO_ADMISSIBLE_COMMAND, idx, skill.kind, exc)],
                   False)

        clamp_lines = self._pending_notes
        self._pending_notes = []
        res = self.installer(skill.kind, terminal, t_abs_s,
                             ball_id=skill.ball_id)
        if (not res.accepted and skill.kind == REST
                and res.code == STALE_STATE
                and t_abs_s < float(skill.t_abs_s) - float(skill.window_s)):
            # A REST refused STALE_STATE is RETRIED on the next tick, until
            # its own scheduled start (R5 sitting 6, 2026-10-05). A REST is
            # dispatched `lead_s` before that start, and its origin sits near
            # the dispatch, not at that start: a fresh-origin REST starts at
            # `t_now` (`install_segment` reserves it no lead), a spliced REST
            # at `splice_lead_s` ahead (never under `lead_s`, growing with
            # the window so the solve fits). So
            # after a CATCH it takes the machine over mid-runway, seeded
            # from the moving hand. The install guard measures the hand's
            # travel across the solve against 1.0 rev; at the 930 mm catch
            # plane the hand was still at 34.7 rev/s there (15-25 at 830),
            # a 36 ms solve read as 1.26 rev, and the one refusal ended the
            # attempt with the ball caught. The guard's own message says
            # "retry", and a REST is the one skill that can: it carries no
            # event, its END is pinned (`RestTerminal.t_rest_s`), so starting
            # later only shortens it toward the `window_s` the schedule
            # certified -- never below, hence the bound. Every tick the
            # runway slows the hand; by the scheduled start the catch has
            # ended and the REST plans from rest, which the guard cannot
            # refuse. A refusal leaves the active plan untouched
            # (`trajectory_node._reject_segment`), so the CATCH keeps
            # streaming between tries. `deferred=True` holds schedule order,
            # as the CATCH deferral above does. Nothing is recorded in
            # `results`/`dispatched` until the REST installs or the window
            # closes; THROW/CATCH refusals are unchanged (they carry an
            # event and end the attempt).
            return (clamp_lines + [
                '%.3f REST-RETRY skill %d: %s -- retried next tick, until '
                'the scheduled start %.3f'
                % (t_abs_s, idx, res.message,
                   float(skill.t_abs_s) - float(skill.window_s))], True)
        fallback_aim = False
        if (not res.accepted and skill.kind == CATCH
                and aim_source == AIM_SCHEDULE_LEARNED
                and _aim_dependent_refusal(res.code)):
            # A refused LEARNED-prior dispatch falls back to the schedule's
            # y_d landing instead of ending the attempt (unit A2,
            # 2026-10-13). The prediction is a guess the QP may not be able
            # to plan from the current state (e.g. a +57 mm / +0.09 s move);
            # before the learned prior the dispatch went to y_d and the same
            # move only reached `_resend_live_catch`, where a refusal is
            # harmless. Control walk-through: a refusal leaves the active
            # plan untouched, so the machine keeps streaming while the second
            # solve runs (one extra 25-200 ms solve, ONLY on a refusal); the
            # y_d terminal is built by the same `_catch_terminal` so the
            # clamp, carried throw and window floor are identical, and
            # `installer` re-measures the window against its own t_now, so a
            # later install only shortens the window toward the floor, which
            # refuses (and ends) rather than splicing late.
            fb_landing = self._predicted_landing(idx, skill)
            if fb_landing is not None:
                try:
                    fb_terminal = self._catch_terminal(idx, skill, fb_landing)
                except _NoAdmissibleCommand:
                    fb_terminal = None
                if (fb_terminal is not None
                        and np.allclose(fb_terminal.landing_mm,
                                        terminal.landing_mm, rtol=0.0,
                                        atol=1e-6)):
                    # The y_d aim IS the learned aim (2026-11-01: (-44.2,
                    # -44.2) twice, one wasted 32 ms solve): the fallback
                    # would re-solve the same aim one solve (~30 ms) later
                    # from a barely evolved seed -- normally the identical
                    # refusal, which then ends the attempt just as the
                    # refusal below does.  Skip the second solve; the
                    # duplicate clamp notes of the second terminal are dropped.
                    self._pending_notes = []
                    fb_terminal = None
                if fb_terminal is not None:
                    clamp_lines = clamp_lines + self._pending_notes
                    self._pending_notes = []
                    clamp_lines.append(
                        '%.3f CATCH-AIM-FALLBACK skill %d: learned prior '
                        '(%.1f, %.1f) mm refused %s — dispatching at y_d'
                        % (t_abs_s, idx, terminal.landing_mm[0],
                           terminal.landing_mm[1], res.code))
                    refused_code = res.code
                    terminal, aim_source = fb_terminal, AIM_SCHEDULE
                    res = self.installer(skill.kind, terminal, t_abs_s,
                                         ball_id=skill.ball_id)
                    fallback_aim = True
        self.dispatched.add(idx)
        self.results.append((idx, skill, res))
        if res.accepted and skill.kind == CATCH:
            self.installed_rest_mm[len(self.results) - 1] = np.asarray(
                terminal.rest_site_mm, dtype=float).copy()
        if not res.accepted:
            self.attempt_ended = True
            self.end_code = res.code
            self.end_message = str(res.message)
            self.end_kind = skill.kind
            return (clamp_lines + ['%.3f END %s at skill %d (%s): %s'
                    % (t_abs_s, res.code, idx, skill.kind, res.message)],
                   False)
        lines = clamp_lines + ['%.3f %s skill %d: %s'
                % (t_abs_s, skill.kind, idx, res.message)]
        if skill.kind == CATCH:
            self._live_catch = (idx, terminal, t_abs_s)
            self._committed_catch = (idx, terminal)
            self._note_catch_aim(skill.ball_id, idx,
                                 _event_abs_s(CATCH, terminal))
            if fallback_aim:
                self._note_aim_fallback(idx, refused_code)
            lines.append(
                '%.3f CATCH-AIM skill %d: source=%s landing=(%.1f, %.1f, '
                '%.1f) mm t_land=%.3f'
                % (t_abs_s, idx, aim_source, terminal.landing_mm[0],
                   terminal.landing_mm[1], terminal.landing_mm[2],
                   _event_abs_s(CATCH, terminal)))
            self._register_catch(idx, skill, _event_abs_s(CATCH, terminal))
        else:
            self._live_catch = None
        self._register_outcome(idx, skill)
        return (lines, False)

    # ── outcome capture (plan § 2.5 step 6 / § 2.7) ──

    def _register_outcome(self, idx: int, skill: Skill) -> None:
        """Start tracking the outcome of the ball ``idx``'s dispatch just
        released, if it released one and anyone is listening.

        Runs immediately after :meth:`_command_u` has cached ``idx``'s
        command, so the pending row's ``u`` is exactly what commanded the
        throw — never recomputed, never the tracker's or the schedule's own
        numbers.

        ``x[2:4]`` (the release offset, 2026-09-28) is re-read from
        :attr:`_carried_release_mm` rather than taken from the cached query
        state, so the row carries the LATEST release this catch has planned.
        The learner's QUERY used the offset known at the first dispatch; a
        re-send re-derives the release from the refined landing and can move
        it by at most the re-aim delta (<= :attr:`lateral_authority_m`,
        20 mm at the R4 launch default), and the row should describe the
        throw that actually flew, not the one first asked for. The two agree
        exactly whenever this catch was never re-sent. An ACCEPTED re-aim
        after this registration (re-send or bump) refreshes the pending row
        (:meth:`_refresh_pending_release`, BUG-81, 2026-11-06): rows written
        before that date hold the DISPATCH aim in ``rel_x``/``rel_y`` and
        ``seat_x``/``seat_y`` on a re-aimed Catch, rows after it the release
        the Throw used.

        **B2's phantom ball (``schedule.is_phantom``) registers nothing,
        checked first and unconditionally** — the invariant ("a phantom
        ball produces motion and nothing else",
        :meth:`~jugglebot.motion.skills.schedule.Schedule.is_phantom`) holds
        whether or not a learner is wired, so this guard must not depend on
        :attr:`on_experience` being set. No pending row means
        :meth:`_advance_release_evidence` never waits on evidence for this
        release either — the two concerns (no OUTCOME/learner row, no
        release-evidence requirement) share this one list, so skipping the
        append here is the single enforcement point for both.
        """
        if self.schedule.is_phantom(skill.ball_id):
            return
        if self.on_experience is None:
            return
        if skill.kind == THROW:
            target, t_release = skill.target, float(skill.t_abs_s)
            shadow_landing = bool(skill.shadow_landing)
            entry_hop = bool(skill.entry_hop)
        elif skill.kind == CATCH and skill.then_throw is not None:
            target = skill.then_throw.target
            t_release = float(skill.then_throw.t_release_abs_s)
            shadow_landing = bool(skill.then_throw.shadow_landing)
            # A carried throw's `then_throw` has no `entry_hop` field of its
            # own (`ThenThrow` carries only `shadow_landing` —
            # `compile_columns` never folds THROW 0 into a catch: nothing
            # precedes it to fold with, it is always the schedule's first
            # skill): a Holding start THROW is always registered as a standalone
            # THROW skill, never through this branch.
            entry_hop = False
        else:
            return
        x, u_dy, u_apex = self._u_cache[idx]
        u = np.array([u_dy[0], u_dy[1], u_apex])
        # A COPY: the cache holds the state the learner was queried with and
        # must keep saying so.
        x = np.asarray(x, dtype=float).copy()
        x[2:4] = self._seat_offset_m(idx)
        ctx = self._ctx_cache.get(idx)
        if ctx is not None:
            try:
                ctx = self._latest_ctx(idx, ctx)
            except ValueError:      # a non-finite release: no row, by name
                ctx = None
        target_xy_mm = np.asarray(target.catch_site_mm(), dtype=float)[:2]
        self._n_registered += 1
        t_land_scheduled = t_release + sch.flight_s(u_apex)
        t_next_release = _next_release(self.schedule, idx, skill.ball_id)
        self._pending_outcomes.append(_PendingOutcome(
            ball_id=skill.ball_id, x=x, u=u, t_release_s=t_release,
            t_land_scheduled_s=t_land_scheduled,
            target_xy_mm=target_xy_mm,
            t_next_release_s=t_next_release,
            t_seat_close_s=_seat_close(self.schedule, skill.ball_id,
                                       t_land_scheduled, t_next_release),
            throw_no=self._n_registered,
            release_z_mm=float(release_site_of(skill).throw_site_mm()[2]),
            shadow_landing=shadow_landing, entry_hop=entry_hop, ctx=ctx,
            release_idx=idx))

    def _refresh_pending_release(self, idx: int) -> None:
        """After an ACCEPTED re-aim of CATCH ``idx`` (BUG-81): the pending
        row of the Throw it carries takes the release and seat offset now
        recorded for ``idx`` -- what :meth:`_register_outcome` would read if
        it ran now -- so the Memory row records the release the Throw used.
        The release velocity stays the query's (:meth:`_latest_ctx`). Writes
        no command: the plan was built and installed before this runs."""
        for pend in self._pending_outcomes:
            if pend.release_idx != idx:
                continue
            x = np.asarray(pend.x, dtype=float).copy()
            x[2:4] = self._seat_offset_m(idx)
            pend.x = x
            if pend.ctx is not None:
                try:
                    pend.ctx = self._latest_ctx(idx, pend.ctx)
                except ValueError:  # a non-finite release: no row, by name
                    pend.ctx = None

    def _restore_release_record(self, idx: int, saved) -> None:
        """Put back :attr:`_carried_release_mm` / :attr:`_carried_catch_xy_mm`
        for ``idx`` as they were before a re-send that was then REFUSED
        (BUG-81): :meth:`_catch_terminal` writes them before the install,
        and the installed plan still flies the earlier release. ``saved`` is
        ``(release, catch_xy)``, ``None`` for a record that was absent."""
        for rec, val in zip((self._carried_release_mm,
                             self._carried_catch_xy_mm), saved):
            if val is None:
                rec.pop(idx, None)
            else:
                rec[idx] = val

    def _register_catch(self, idx: int, skill: Skill,
                        t_land_scheduled_s: float) -> None:
        """Arm the :data:`MISSED_CATCH` evidence rule for CATCH ``idx``, if
        it can be armed (R5 sitting 4, ``report_a1.md`` Q3).

        Off entirely when :attr:`seat_window` is unset (R2/R3 callers, and
        the sim gate unless it wires one) — same shape as
        :meth:`_register_outcome`'s ``on_experience`` gate. Also skipped,
        unconditionally, for a phantom ball
        (:meth:`~jugglebot.motion.skills.schedule.Schedule.is_phantom`) and
        for a shadow landing (``skill.shadow_landing`` -- always False for a
        CATCH itself, kept for symmetry with
        :func:`~jugglebot.motion.skills.schedule.schedule_has_shadow_landing`'s
        own check -- or ``skill.then_throw.shadow_landing``, this catch's
        OWN carried release being the columns Stop's cross-site throw): the
        false-positive list in ``report_a1.md`` Q3 names both as "never
        register" cases, not "register then veto".

        UNARMED (no row at all, the rule simply does not apply to this
        catch) when ``t_open`` cannot be anchored (no scheduled release
        before this landing at all, and no ``skill.catch_open_abs_s`` -- the
        human_catch CATCH's own stated open, which replaces the release
        anchor when set) or comes out past the already-armed
        :data:`CAUGHT_LEAD_S` floor the OUTCOME ladder uses, or when the
        other-ball landing guard collapses the window to empty or negative.
        """
        if self.seat_window is None:
            return
        if self.schedule.is_phantom(skill.ball_id):
            return
        if bool(skill.shadow_landing) or (
                skill.then_throw is not None
                and bool(skill.then_throw.shadow_landing)):
            return
        L = float(t_land_scheduled_s)
        t_seat_from = None
        if skill.catch_open_abs_s is not None:
            # A CATCH whose Schedule holds no release (human_catch, the one
            # compile that sets the field): its own stated open, the instant
            # the plan was made (``schedule.compile_human_catch``).  Every
            # other CATCH carries None and takes the release anchor below,
            # unchanged.
            t_open = float(skill.catch_open_abs_s)
        else:
            latest_release = _latest_release_before(self.schedule, L)
            if latest_release is None:
                return
            t_open = latest_release + MISSED_CATCH_OPEN_AFTER_RELEASE_S
            # BUG-230: the window opens 0.10 s after the PREVIOUS Ball left
            # (for liveness), but a SEATED sample votes for THIS Catch only
            # from the OUTCOME ladder's own lead before the landing on: the
            # raw bit of a departing Ball still read SEATED 0.107 s after its
            # release on 2026-12-14, inside this window, and vetoed a lost
            # Catch.  A Ball cannot seat before it arrives (earliest seat
            # measured 48 ms before the crossing, CAUGHT_LEAD_S), and a held
            # Ball stays SEATED up to its carried release, so a true Catch
            # always has samples at or after this instant.
            t_seat_from = L - CAUGHT_LEAD_S
        if t_open > L - CAUGHT_LEAD_S:
            return
        if skill.then_throw is not None or skill.point_throw is not None:
            t_close = (float(_carried_release_abs_s(skill))
                      + MISSED_CATCH_CLOSE_AFTER_RELEASE_S)
        else:
            t_close = L + MISSED_CATCH_CLOSE_AFTER_LANDING_S
        other_landing = _next_landing_other_ball(self.schedule,
                                                 skill.ball_id, L)
        if other_landing is not None:
            t_close = min(t_close,
                         other_landing - MISSED_CATCH_OTHER_LANDING_GUARD_S)
        if t_close <= t_open:
            return
        self._pending_catches.append(_PendingCatch(
            ball_id=skill.ball_id, catch_idx=idx, t_land_scheduled_s=L,
            t_open_s=t_open, t_close_s=t_close,
            is_feed=(skill.landing_prior is not None
                     and self.schedule.pattern != HUMAN_CATCH),
            is_human=self.schedule.pattern == HUMAN_CATCH,
            target_xy_mm=(
                None if (skill.landing_prior is None
                         or self.schedule.pattern == HUMAN_CATCH)
                else self.feed_score_target_xy_mm
                if self.feed_score_target_xy_mm is not None
                else (float(skill.landing_prior.pos_mm[0]),
                      float(skill.landing_prior.pos_mm[1]))),
            last_fit_landing=self._fit_latch_by_idx.get(idx),
            ends_on_stop=self._ends_on_stop_final_catch(idx, skill),
            t_seat_from_s=t_seat_from))

    def _ends_on_stop_final_catch(self, idx: int, skill: Skill) -> bool:
        """True iff CATCH ``idx`` is a plain CATCH (no carried Throw), the
        schedule's LAST CATCH with only REST skills after it, and the
        schedule holds a columns Stop
        (:func:`~jugglebot.motion.skills.schedule.schedule_has_shadow_landing`):
        the goal ends on the Stop and this Catch's seat cannot be read apart
        from the Stop's landing (BUG-67). A real columns compile ends
        ``... CATCH (carrying the Stop), CATCH (this one), REST``: the closing
        REST follows the final Catch, so "last skill" would never be true.
        Any other schedule's last Catch -- an oval, a one-ball goal, a
        one-ball columns whose Stop is the phantom's -- has no Stop and its
        final miss stays a miss.

        The trailing REST is dispatched by :meth:`tick` at its own
        ``dispatch_s()`` (final landing + 0.125 s on a columns compile), before
        this verdict at landing + 0.53 s, so the label change leaves the
        dispatch unchanged; a REST still undispatched at the verdict would now
        dispatch as on a clean goal."""
        if skill.kind != CATCH or skill.then_throw is not None:
            return False
        if any(sk.kind != REST for sk in self.schedule.skills[idx + 1:]):
            return False
        return sch.schedule_has_shadow_landing(self.schedule)

    def _note_catch_aim(self, ball_id: int, catch_idx: int,
                        t_land_abs_s: float, reaim: bool = False) -> None:
        """Record a committed catch aim on the flight it meets — the
        released, not-yet-finalised row of ``ball_id`` whose SCHEDULED landing
        is nearest the aim (a carried throw's own new row lands a beat later,
        so it is never the nearest). For the operator's ``arrival`` only
        (:mod:`report`); no learner row reads it."""
        rows = [pend for pend in self._pending_outcomes
                if pend.ball_id == ball_id
                and pend.t_release_s < float(t_land_abs_s)]
        if not rows:
            return
        pend = min(rows, key=lambda p: abs(p.t_land_scheduled_s
                                           - float(t_land_abs_s)))
        pend.t_catch_aim_s = float(t_land_abs_s)
        pend.catch_idx = int(catch_idx)
        if reaim:
            pend.reaims += 1

    def _note_aim_fallback(self, catch_idx: int, code: str) -> None:
        """Record that CATCH ``catch_idx`` was dispatched at the y_d landing
        because its learned-prior dispatch was refused with ``code``. Rides
        the pending row's ``aim_fallback`` for bag analysis; no learner row
        reads it."""
        for pend in self._pending_outcomes:
            if pend.catch_idx == int(catch_idx):
                pend.aim_fallback = str(code)

    def _note_reaim_refused(self, catch_idx: int, code: str) -> None:
        """Record a refused re-aim on the flight catch ``catch_idx`` meets
        (see :meth:`_note_catch_aim`)."""
        for pend in self._pending_outcomes:
            if pend.catch_idx == int(catch_idx):
                pend.reaim_refused = str(code)

    def stop_terminals(self, t_now_s: float
                       ) -> List[Tuple[str, RestTerminal]]:
        """The REST terminals that stop the machine short of the next
        pending release, in the order to try them (owner decision
        2026-09-29: always make the first throw after a catch, then stop
        before the second empty one).

        The pending release is the earliest one still ahead of ``t_now_s``
        among this attempt's ACCEPTED installs (a THROW's release, or a
        CATCH's carried one); the REST comes to rest, level, at the site of
        the skill that carries it -- where the platform is already heading,
        with the hand at home. Returns ``[]`` when no release is pending:
        the streaming plan's own rest tail is then the stop.

        * ``'before'`` -- at rest :data:`STOP_BEFORE_MARGIN_S` before that
          release, so the throw never runs. ``holds_ball`` stays True, because
          a ball may still be in the cup (an operator Stop mid-carry). It is
          left out when its window cannot fit after the install's lead
          (``LEAD_S + MIN_WINDOW_S``).
        * ``'after'`` -- at rest :data:`STOP_AFTER_S` after it. The splice
          snaps to the release and is seeded post-release, so the cup is
          empty (``holds_ball`` False, as the post-release seed requires).

        The caller installs these through the ordinary installer and falls
        back to the legacy ``trajectory/hold`` only when both refuse. It is a
        method on the executor because only the executor knows which skills
        are on the machine and which release each carries.

        The site is :func:`release_site_of` the skill, ``.rest_site_mm()``,
        level. A CARRIED fold (the oval) offers no 'before': the Stop lets
        the throw complete (:data:`STOP_BEFORE_CARRIED`, owner 2026-10-18). Only a
        THROW or a CATCH carrying a throw is ever chosen, and neither carries
        a ``rest_site_mm`` override today: the R4 reload's held-axis CATCH,
        the one skill that does, is a plain catch, and its pattern's first
        release is the THROW after the DECAY REST, at a level site
        (``schedule.compile_reload``).
        """
        # P4: a caller asking for the stop terminals is stopping the Attempt
        # (:meth:`request_beat_change` refuses BEAT_CLOSING from here on).
        self._stop_requested = True
        accepted = {idx for idx, _sk, res in self.results if res.accepted}
        pending = []
        for idx in accepted:
            sk = self.schedule.skills[idx]
            if sk.kind == THROW:
                t_rel = float(sk.t_abs_s)
            elif sk.kind == CATCH and (sk.then_throw is not None
                                       or sk.point_throw is not None):
                t_rel = float(_carried_release_abs_s(sk))
            else:
                continue
            if t_rel > float(t_now_s):
                pending.append((t_rel, idx))
        if not pending:
            return []
        t_rel, idx = min(pending)
        sk_rel = self.schedule.skills[idx]
        rest_mm = release_site_of(sk_rel).rest_site_mm()
        stops = []
        t_before = t_rel - STOP_BEFORE_MARGIN_S
        self.stop_before_declined = None
        if _is_carried(sk_rel):
            # Owner 2026-10-18: a Stop mid-carry lets the throw complete; only
            # the 'after' rest is offered (cup rests at T, ball NOT caught, as
            # hop today). A held catch at C is a separate unit.
            self.stop_before_declined = STOP_BEFORE_CARRIED
        elif t_before - (float(t_now_s) + LEAD_S) >= MIN_WINDOW_S:
            stops.append(('before', RestTerminal(
                rest_site_mm=rest_mm, t_rest_s=t_before, holds_ball=True)))
        stops.append(('after', RestTerminal(
            rest_site_mm=rest_mm, t_rest_s=t_rel + STOP_AFTER_S,
            holds_ball=False)))
        return stops

    def _survivor_catch(self, dropped_ball_id: int
                        ) -> Optional[Tuple[int, Skill]]:
        """The nearest undispatched CATCH for a ball OTHER than
        ``dropped_ball_id`` -- the D3 survivor policy's anchor (owner
        decision, 2026-09-30, R5 rescope). ``None`` when no other ball has
        one left (a one-ball schedule, or every other CATCH already
        dispatched), in which case the caller falls back to
        :data:`ABORTED_NO_RELEASE` unchanged.

        A phantom ball's own CATCH is never a candidate (B2,
        ``columns_1ball_fed``, ``schedule.is_phantom``): it has no ball in
        it by design, so "continuing to catch it" is not a real survivor --
        a dropped real ball with a phantom partner must fall through to the
        ordinary end exactly as a genuinely one-ball schedule does.
        ``dropped_ball_id`` itself is never a phantom ball here: both
        callers (:meth:`_advance_release_evidence`, :meth:`_advance_catch_evidence`)
        only ever see ``pend.ball_id`` from a row :meth:`_register_outcome`/
        :meth:`_register_catch` registered, and both already refuse to
        register a phantom ball's row."""
        candidates = [(j, sk) for j, sk in enumerate(self.schedule.skills)
                     if j not in self.dispatched and sk.kind == CATCH
                     and sk.ball_id != dropped_ball_id
                     and not self.schedule.is_phantom(sk.ball_id)]
        if not candidates:
            return None
        return min(candidates, key=lambda pair: float(pair[1].t_abs_s))

    def _install_survivor_tail(self, y_idx: int, y_skill: Skill,
                               dropped_ball_id: int) -> None:
        """D3: cut the schedule to ``y_skill`` (its own carried throw
        stripped -- nothing is thrown after a drop) plus one closing REST at
        its site, the same fresh-origin margin every other closing REST uses
        (:func:`~jugglebot.motion.skills.schedule.closing_rest_t_abs`).

        Indices ``0 .. y_idx - 1`` are UNCHANGED OBJECTS for whatever is
        already DISPATCHED: :attr:`dispatched` and :attr:`results` are
        indexed by position, so anything already dispatched must keep the
        exact index and plan it was installed under.
        :func:`~jugglebot.motion.skills.schedule._assign_leads` runs over
        the WHOLE new list rather than just the tail -- it is a pure
        function of the ordered sequence up to each index, so the prefix's
        leads come back identical to what they already were (this is
        provable, not merely checked: its loop state at index ``k`` depends
        only on skills ``0 .. k-1``, which the kept prefix does not change).

        ``dropped_ball_id``'s own UNDISPATCHED skills before ``y_idx`` are
        DROPPED from the prefix (R5 sitting 4, ``report_a1.md`` Q1 fault
        (b) / Q3 (4)): without this, a drop verdict reached EARLY -- before
        every one of the dropped ball's own later, still-scheduled skills
        has been dispatched -- left them in the kept prefix verbatim, so
        they still ran (sitting 4 attempts 1/17/19/R1/R2: the dropped ball's
        later rows timed out LATER and overwrote this very end_code with
        ``ABORTED_NO_RELEASE``). Dropping only indices ``>= len(dispatched)``
        preserves the index invariant above: :attr:`dispatched` is a
        CONTIGUOUS prefix ``{0, .., k-1}`` by construction (:meth:`tick`
        dispatches in schedule order and stops at the first not-yet-due or
        refused skill), so nothing below ``k`` is ever filtered and nothing
        at or above it is ever referenced by :attr:`dispatched`/
        :attr:`results`.

        ``y_skill`` is never a phantom ball's CATCH (B2, ``columns_1ball_fed``):
        :meth:`_survivor_catch` already excludes phantom candidates, so this
        method only ever installs a tail around a real ball's catch.
        """
        k = len(self.dispatched)
        assert self.dispatched == set(range(k)), (
            'dispatched must be a contiguous prefix {0, .., k-1} for the '
            'survivor-tail filter to drop indices >= k safely -- got %r'
            % (sorted(self.dispatched),))
        prefix = [sk for i, sk in enumerate(self.schedule.skills[:y_idx])
                 if i < k or sk.ball_id != dropped_ball_id]
        stripped = dataclasses.replace(y_skill, then_throw=None)
        rest_t = sch.closing_rest_t_abs(float(y_skill.t_abs_s), sg.REST_TAIL_S)
        rest = Skill(kind=REST, ball_id=y_skill.ball_id, site=y_skill.site,
                    t_abs_s=rest_t, window_s=sg.REST_TAIL_S)
        new_tail = sch._assign_leads(prefix + [stripped, rest])
        # ``source=None``: a truncated Schedule is no longer the compile of
        # its beat stream (``Schedule.source``'s contract), so a later
        # :meth:`request_beat_change` refuses BEAT_NOT_SUPPORTED instead of
        # recompiling the dropped ball's Throws back in (P4, D-P4-4).
        self.schedule = dataclasses.replace(self.schedule,
                                            skills=tuple(new_tail),
                                            source=None)

    # ── P4: a per-beat change of a running Columns stream (D-P4-4) ──

    def _identity_beat_s(self) -> Optional[float]:
        """The beat the two-ball identity band is a third of
        (:func:`tracked_landing_band_s`): ``schedule.beat_s`` while the stream
        runs as compiled (bit-identical to before P4); after an accepted beat
        change the shortest release-to-release spacing it has seen (the
        Schedule's scalar stays the OPENING pair's, and a shorter new Beat
        would otherwise leave the band past half the spacing to the
        neighbouring ball's landing)."""
        if self._identity_beat is not None:
            return self._identity_beat
        return getattr(self.schedule, 'beat_s', None)

    def _skill_untouched(self, k: int) -> bool:
        """True when nothing about Skill ``k`` has been dispatched, computed,
        cached or committed: no dispatch, no result, no command
        (:attr:`_u_cache`, :attr:`_learned_u`), no context
        (:attr:`_ctx_cache`), no early resolution (:attr:`_early_by_idx`), no
        catch state (:attr:`_fit_latch_by_idx`, :attr:`_resend_counts`,
        :attr:`_carried_release_mm`, :attr:`_carried_catch_xy_mm`,
        :attr:`_bump_refused_mm`, the live catch, a
        pending catch or outcome naming it)."""
        if k in self.dispatched or any(i == k for i, _s, _r in self.results):
            return False
        for keyed in (self._u_cache, self._learned_u, self._ctx_cache,
                      self._early_by_idx, self._fit_latch_by_idx,
                      self._resend_counts, self._carried_release_mm,
                      self._carried_catch_xy_mm, self._bump_refused_mm):
            if k in keyed:
                return False
        if self._live_catch is not None and int(self._live_catch[0]) == k:
            return False
        if any(p.catch_idx == k for p in self._pending_catches):
            return False
        if any(getattr(p, 'catch_idx', None) == k
               for p in self._pending_outcomes):
            return False
        return True

    def first_changeable_throw(self, t_now_s: float) -> Optional[int]:
        """The first Throw a beat change requested at ``t_now_s`` may change,
        or ``None`` (BEAT_TOO_LATE).

        THE RULE: the lowest Throw index ``j >= 2`` (Throws 0 and 1 are the
        opening pair, ``schedule.columns_change``) whose carrying Skill --
        Skill ``j``, the CATCH carrying Throw ``j`` (B1's pinned
        first-changed Skill rule) -- and every Skill after it are untouched
        (:meth:`_skill_untouched`: not dispatched, no
        :attr:`_early_by_idx` / :attr:`_u_cache` / :attr:`_learned_u` /
        :attr:`_ctx_cache` entry, ...), and whose early-command window has
        not opened: ``dispatch_s() - dispatch_lookahead_s -
        EARLY_COMMAND_MAX_S - BEAT_CHANGE_GUARD_S > t_now_s``
        (:meth:`_early_command`'s rule (d) opens the window at ``dispatch_s()
        - dispatch_lookahead_s - EARLY_COMMAND_MAX_S``).  This IS "one beat
        later; the in-flight ball lands as thrown": a Throw already released
        or committed (its command computed, early or at dispatch) flies as
        it was; the change takes the next Throw whose command nobody has
        asked for yet, with two ticks of margin."""
        src = getattr(self.schedule, 'source', None)
        if src is None:
            return None
        skills = self.schedule.skills
        n = len(src.events)
        t_now = float(t_now_s)
        for j in range(2, min(n, len(skills))):
            sk = skills[j]
            if (sk.kind != CATCH or sk.then_throw is None
                    or int(sk.ball_id) != int(src.events[j].ball_id)):
                continue                 # not Throw j's carrying Skill
            if not all(self._skill_untouched(k)
                       for k in range(j, len(skills))):
                continue
            opens = (float(sk.dispatch_s()) - self.dispatch_lookahead_s
                     - EARLY_COMMAND_MAX_S - BEAT_CHANGE_GUARD_S)
            if opens > t_now:
                return j
        return None

    def _beat_closing_reason(self) -> str:
        """Why the Attempt can no longer take a beat change ('' = it can):
        :attr:`attempt_ended` (a refusal, an END named by the node, the
        operator's Stop / cancel), :attr:`end_code` (an END already named
        while a survivor tail runs), :attr:`_closing_state` (the D2 closing
        decay is decided), :attr:`_stop_requested` (:meth:`stop_terminals`
        was asked for the stop REST)."""
        if self.attempt_ended:
            return 'the Attempt has ended (%s)' % (self.end_code or 'ENDED')
        if self.end_code:
            return 'an END is named (%s)' % self.end_code
        if self._closing_state:
            return 'the Attempt is closing (%s)' % self._closing_state
        if self._stop_requested:
            return 'a Stop has been requested'
        return ''

    def request_beat_change(self, t_now_s: float, *,
                            apex_m: Optional[float] = None,
                            apex_m_ball_b: Optional[float] = None,
                            dwell_s: Optional[float] = None) -> BeatChange:
        """Change the running Columns stream's Apex(es) and/or Dwell from the
        first changeable Throw on (:meth:`first_changeable_throw`), by
        swapping :attr:`schedule` for its recompile
        (``schedule.columns_change`` + ``Schedule.with_events``).  The
        arguments follow ``columns_change`` (``apex_m_ball_b=None`` with
        ``apex_m`` given = the same Apex for both balls).

        Refused by name, in this order, and a refused request changes
        NOTHING (:attr:`schedule` stays the same object):
        :data:`BEAT_NOT_SUPPORTED` (no ``schedule.source``: reload / rest /
        survivor-tail Schedules); :data:`BEAT_CLOSING`
        (:meth:`_beat_closing_reason`); :data:`BEAT_NO_CHECKER` (no
        :attr:`beat_checker` bound -- see below); :data:`BEAT_NO_CHANGE` (nothing
        asked); ``schedule.BEAT_STREAM_INVALID`` (a value that is not a
        finite positive number); :data:`BEAT_TOO_LATE`; the compiler's own
        code (the ``BEAT_*`` its ValueError starts with, the message as
        ``detail``); :data:`BEAT_NO_CHANGE` again (the stream from the first
        changeable Throw on is the same by VALUE);
        :data:`BEAT_PREFIX_CHANGED`; :data:`BEAT_STATE_CONFLICT`
        (:meth:`_beat_state_conflict`); :data:`BEAT_PLANNER_REFUSED` /
        :data:`BEAT_CHECKER_ERROR` (the injected :attr:`beat_checker`).
        Nothing but a :class:`BeatChange` comes back: no exception escapes.

        **The planner walk is MANDATORY (fail-safe by default).**  The
        compiler's next-beat rule only refuses a transit under the 4-knot
        window floor (``MIN_WINDOW_S``, 0.1 s), against about 0.3 s flown, so
        without the walker an infeasible tail would be ACCEPTED here and end
        the Attempt mid-pattern at command time.  The invariant: a changed
        tail reaches the machine only after a planner walk.  This method is
        its ONE enforcement point: with no :attr:`beat_checker` every
        request is refused :data:`BEAT_NO_CHECKER`.

        Accepted: ``self.schedule = candidate``, the index-keyed state
        brought in line (table in the body), one INFO notice (the operator
        channel, :attr:`notices`), ``BeatChange(True, 'OK', line, j)``.
        Not called from :meth:`tick`: the caller owns the instant, and must
        hold the same lock its tick holds."""
        t_now = float(t_now_s)
        sched = self.schedule

        def refuse(code, detail, j=None):
            return BeatChange(False, code, detail, j)

        src = getattr(sched, 'source', None)
        if src is None:
            return refuse(BEAT_NOT_SUPPORTED,
                          'this Schedule (pattern %r) has no beat source: a '
                          'reload, rest or survivor-tail Schedule cannot '
                          'change its beat' % (getattr(sched, 'pattern', '?'),))
        why = self._beat_closing_reason()
        if why:
            return refuse(BEAT_CLOSING, why)
        if self.beat_checker is None:
            return refuse(BEAT_NO_CHECKER,
                          'a change of a running stream is admitted only '
                          'after the changed tail has been planned: construct '
                          'the executor with beat_checker=... (the planner '
                          'walk; the sim binds nominate)')
        if apex_m is None and apex_m_ball_b is None and dwell_s is None:
            return refuse(BEAT_NO_CHANGE, 'no Apex or Dwell was asked for')
        for name, val in (('apex_m', apex_m), ('apex_m_ball_b', apex_m_ball_b),
                          ('dwell_s', dwell_s)):
            if val is None:
                continue
            try:
                good = math.isfinite(float(val)) and float(val) > 0.0
            except (TypeError, ValueError):
                good = False
            if not good:
                return refuse(sch.BEAT_STREAM_INVALID,
                              '%s must be finite and > 0, got %r' % (name, val))
        j = self.first_changeable_throw(t_now)
        if j is None:
            return refuse(BEAT_TOO_LATE,
                          'no changeable Throw left at %.3f: every remaining '
                          'Throw is committed or inside its early-command '
                          'window (+%.3f s guard)' % (t_now,
                                                      BEAT_CHANGE_GUARD_S))
        events = tuple(src.events)
        try:
            new_events = sch.columns_change(events, j, apex_m=apex_m,
                                            apex_m_ball_b=apex_m_ball_b,
                                            dwell_s=dwell_s)
        except ValueError as exc:
            return refuse(_beat_code(str(exc)), str(exc), j)
        if all(_same_value(a.throw_site, b.throw_site)
               and _same_value(a.catch_site, b.catch_site)
               and abs(float(a.apex_m) - float(b.apex_m)) <= 1e-12
               and abs(float(a.dwell_s) - float(b.dwell_s)) <= 1e-12
               for a, b in zip(events[j:], new_events[j:])):
            return refuse(BEAT_NO_CHANGE,
                          'the stream from Throw %d on is unchanged' % j, j)
        try:
            cand = sched.with_events(new_events)
        except ValueError as exc:
            return refuse(_beat_code(str(exc)), str(exc), j)
        old_sk, new_sk = sched.skills, cand.skills
        if len(new_sk) != len(old_sk):
            return refuse(BEAT_PREFIX_CHANGED,
                          'the candidate has %d Skills, the running Schedule '
                          '%d' % (len(new_sk), len(old_sk)), j)
        first = next((k for k in range(len(old_sk))
                      if not _same_value(old_sk[k], new_sk[k])), None)
        if first is None:
            return refuse(BEAT_NO_CHANGE,
                          'the recompiled Schedule is the running one', j)
        if first < j:
            return refuse(BEAT_PREFIX_CHANGED,
                          'Skill %d differs (before the first changeable '
                          'Skill %d)' % (first, j), j)
        conflict = self._beat_state_conflict(cand, first)
        if conflict:
            return refuse(BEAT_STATE_CONFLICT, conflict, j)
        if self.beat_checker is not None:
            try:
                verdict = self.beat_checker(cand, first)
            except Exception as exc:  # noqa: BLE001 -- refused, never raised
                return refuse(BEAT_CHECKER_ERROR,
                              '%s: %s' % (type(exc).__name__, exc), j)
            if verdict is not None:
                return refuse(BEAT_PLANNER_REFUSED, str(verdict), j)
        line = self._beat_change_line(t_now, j, events, new_events,
                                      apex_m, apex_m_ball_b, dwell_s)
        self._apply_beat_change(cand, first)
        self._notice('INFO', line)
        return BeatChange(True, BEAT_CHANGE_OK, line, j)

    @staticmethod
    def _beat_change_line(t_now, j, events, new_events, apex_m,
                          apex_m_ball_b, dwell_s) -> str:
        """``[t] BEAT CHANGE from throw j: apex a -> b m, dwell c -> d s
        (transition dwell x s on throw j+1)`` -- the commanded values as
        ``columns_change`` reads and defaults them (a high-low pair prints
        as ``A/B``)."""
        ea, eb = events[j - 2], events[j - 1]
        cur = {int(ea.ball_id): float(ea.apex_m),
               int(eb.ball_id): float(eb.apex_m)}
        fa, fb = sch.flight_s(ea.apex_m), sch.flight_s(eb.apex_m)
        d_old = float(ea.dwell_s) if fa >= fb else float(eb.dwell_s)
        a0 = float(apex_m) if apex_m is not None else cur[0]
        a1 = (float(apex_m_ball_b) if apex_m_ball_b is not None
              else float(apex_m) if apex_m is not None else cur[1])
        d_new = float(dwell_s) if dwell_s is not None else d_old

        def _apex(x0, x1):
            return ('%.3f' % x0 if abs(x0 - x1) <= 1e-12
                    else '%.3f/%.3f' % (x0, x1))

        if j + 1 < len(new_events):
            trans = ('transition dwell %.4f s on throw %d'
                     % (float(new_events[j + 1].dwell_s), j + 1))
        else:
            trans = 'no transition: throw %d is the Stop' % j
        return ('%.3f BEAT CHANGE from throw %d: apex %s -> %s m, dwell '
                '%.3f -> %.3f s (%s)' % (t_now, j, _apex(cur[0], cur[1]),
                                         _apex(a0, a1), d_old, d_new, trans))

    def _apply_beat_change(self, cand: Schedule, first: int) -> None:
        """Install the accepted candidate (:meth:`request_beat_change`).
        ``first`` is the first Skill that differs; every Skill before it is
        field-identical (checked by the caller) and every Skill from it on
        is untouched (:meth:`first_changeable_throw`). "Checked first" =
        :meth:`_beat_state_conflict`, a named refusal before this is called.

        The index-keyed state of ``__init__``, one by one:

        ====================================  ==================================
        attribute                             why it is safe
        ====================================  ==================================
        dispatched, results                   prefix-only (checked first)
        _u_cache, _learned_u, _ctx_cache      prefix-only (checked first)
        _early_by_idx                         prefix-only (checked first)
        _fit_latch_by_idx, _resend_counts     prefix-only (checked first)
        _carried_release_mm,                  prefix-only (checked first)
        _carried_catch_xy_mm
        _bump_refused_mm                      prefix-only (checked first)
        _live_catch                           prefix-only (checked first)
        _resend_notes ((idx, reason)),        CLEARED at >= first (once-per
        _identity_refused (('catch', idx))    notes; a new Skill may re-note)
        _pending_catches                      prefix-only: a dispatched CATCH's
                                              own release and its other-ball
                                              landing are Skills < first
                                              (checked first)
        _pending_outcomes                     RE-DERIVED: ``t_next_release_s``
                                              / ``t_seat_close_s`` of Throws
                                              first-2, first-1 read the
                                              changed releases
        _closing_idx, _closing_catch_idx      unset: a closing Attempt is
                                              refused (BEAT_CLOSING)
        _fault_seen_s                         attempt-scoped, not index-keyed
                                              (the executor is built per Attempt)
        n_throws                              equal (checked first: the change
                                              keeps the Throw count)
        _n_registered, reports                prefix-only (registered Throws)
        _identity_refused (('throw', n))      throw numbers of released balls
        _beat_from_idx                        min(first, previous)
        _identity_beat                        min(beat, new release spacing)
        ====================================  ==================================
        """
        # Everything that could fail is computed BEFORE the first mutation
        # (audit 2026-11-06): the checks live in :meth:`_beat_state_conflict`
        # and are refusals, so nothing here asserts and the swap comes last.
        old_beat = self._identity_beat_s()
        updates = []
        for pend in self._pending_outcomes:
            k = next((i for i in range(first)
                      if int(cand.skills[i].ball_id) == int(pend.ball_id)
                      and float(pend.t_release_s) in
                      sch._release_instants(cand.skills[i])), None)
            if k is None:
                continue
            nxt = _next_release(cand, k, pend.ball_id)
            updates.append((pend, nxt,
                            _seat_close(cand, pend.ball_id,
                                        pend.t_land_scheduled_s, nxt)))
        rel = sorted(t for sk in cand.skills
                     for t in sch._release_instants(sk))
        gaps = [b - a for a, b in zip(rel, rel[1:]) if b - a > 1e-9]
        beats = [b for b in [old_beat] + gaps
                 if b is not None and math.isfinite(float(b))]
        identity_beat = min(beats) if beats else None
        resend_notes = {key for key in self._resend_notes
                        if int(key[0]) < first}
        identity_refused = {
            key for key in self._identity_refused
            if not (key[0] == 'catch' and int(key[1]) >= first)}
        # ---- commit: plain assignments only ----
        self._resend_notes = resend_notes
        self._identity_refused = identity_refused
        for pend, nxt, close in updates:
            pend.t_next_release_s = nxt
            pend.t_seat_close_s = close
        self._beat_from_idx = (first if self._beat_from_idx is None
                               else min(self._beat_from_idx, first))
        self._identity_beat = identity_beat
        self.schedule = cand

    def _beat_state_conflict(self, cand: Schedule,
                             first: int) -> Optional[str]:
        """None, or why the executor's index-keyed state forbids replacing
        the Schedule from Skill ``first`` on (the "prefix-only" rows of
        :meth:`_apply_beat_change`'s table): a refusal
        (:data:`BEAT_STATE_CONFLICT`) BEFORE anything changes, never an
        assert after the swap. Reads only."""
        for keyed, name in ((self.dispatched, 'dispatched'),
                            ({i for i, _s, _r in self.results}, 'results'),
                            (self._u_cache, '_u_cache'),
                            (self._learned_u, '_learned_u'),
                            (self._ctx_cache, '_ctx_cache'),
                            (self._early_by_idx, '_early_by_idx'),
                            (self._fit_latch_by_idx, '_fit_latch_by_idx'),
                            (self._resend_counts, '_resend_counts'),
                            (self._carried_release_mm, '_carried_release_mm'),
                            (self._carried_catch_xy_mm,
                             '_carried_catch_xy_mm'),
                            (self._bump_refused_mm, '_bump_refused_mm'),
                            ({p.catch_idx for p in self._pending_catches},
                             '_pending_catches')):
            late = sorted(int(k) for k in keyed if int(k) >= first)
            if late:
                return ('beat change from Skill %d: %s holds %r'
                        % (first, name, late))
        if self._live_catch is not None and int(self._live_catch[0]) >= first:
            return ('beat change from Skill %d: the live catch is Skill %d'
                    % (first, int(self._live_catch[0])))
        n_throws = sum(1 for sk in cand.skills
                       if sk.kind == THROW
                       or (sk.kind == CATCH and sk.then_throw is not None))
        if n_throws != self.n_throws:
            return ('the candidate has %d Throws, the running Schedule %d'
                    % (n_throws, self.n_throws))
        return None

    def _report_feed(self, pend: _PendingCatch, t_seat_s: float) -> None:
        """Queue the ``feed`` line for a Ball Butler feed catch that seated.
        The crossing is the tracker's final fit for the ball, accepted only
        within 0.3 s of the dispatched aim (a stale fit of another flight
        would give a nonsense zero); without one every field is ``--``."""
        t_cross = None
        feed_err = None
        # The in-flight latch first; the live call only when none was taken
        # (the provider answers None once the ball's status leaves IN_FLIGHT).
        lnd = pend.last_fit_landing
        if lnd is None and self.tracker is not None:
            lnd = self.tracker(pend.ball_id)
        if (lnd is not None and lnd.from_fit and abs(
                float(lnd.t_land_abs_s) - pend.t_land_scheduled_s) < 0.3):
            t_cross = float(lnd.t_land_abs_s)
            if pend.target_xy_mm is not None:
                d = (np.asarray(lnd.pos_mm, dtype=float)[:2]
                     - np.asarray(pend.target_xy_mm, dtype=float))
                feed_err = (float(d[0]), float(d[1]))
        contact_s, settle_s = self._contact_and_settle(t_cross, t_seat_s)
        self.feed_reports.append(FeedCatchReport(
            ball_id=pend.ball_id,
            arrival_err_s=(None if t_cross is None
                           else t_cross - pend.t_land_scheduled_s),
            seat_s=None if t_cross is None else t_seat_s - t_cross,
            contact_s=contact_s, settle_s=settle_s,
            landing_err_mm=feed_err))

    def _advance_catch_evidence(self, t_abs_s: float) -> List[str]:
        """Fire :data:`MISSED_CATCH` for any armed :class:`_PendingCatch`
        whose decision instant has arrived -- called each tick from
        :meth:`tick`, BEFORE :meth:`_advance_release_evidence` (R5 sitting 4,
        2026-10-04 evening, ``report_a1.md`` Q3), only when ``observations``
        is wired -- the same gate every other PORT@R3 row runs under.

        Off entirely when :attr:`seat_window` is unset: :attr:`_pending_
        catches` is then always empty (:meth:`_register_catch` never
        appends to it without one), so this is a no-op loop over nothing --
        R2/R3 callers, and the sim gate unless it wires one, are unaffected.

        At the first tick ``t_abs_s >= t_close + MISSED_CATCH_DECIDE_LAG_S``:
        query :attr:`seat_window` over ``[t_open, t_close]``. ``None`` (the
        buffer does not cover the window) is BLIND -- no verdict, the row is
        simply dropped. Otherwise :data:`MISSED_CATCH` fires iff the window
        was LIVE (``n_valid`` at least :data:`MISSED_CATCH_MIN_VALID_FRAC`
        of a live 100 Hz feed's sample count over the span, and no gap
        wider than :data:`MISSED_CATCH_MAX_GAP_S`) AND it saw no RAW-SEATED
        sample at all (``n_seated == 0``, the raw bit only -- see
        :class:`SeatWindow`) -- a single raw-seated sample anywhere in the
        window vetoes the miss, the safe direction (a real but messy catch
        is never worth risking a false positive over) -- except, on a
        release-anchored window, a sample before ``L - CAUGHT_LEAD_S``
        (BUG-230: the previous Ball leaving the Cup; it does not vote).

        On fire: every one of ball ``b``'s own pending OUTCOME rows
        (:attr:`_pending_outcomes`) is dropped too -- no row: ball ``b``'s
        catch produced no ball (Q1 fault (b): the catch's own carried
        throw, if any, was already dispatched open-loop and would
        otherwise time out LATER and overwrite this verdict with
        ``ABORTED_NO_RELEASE``/``DROPPED_SURVIVOR_STOPPED``). Then the D3
        shape, exactly as :meth:`_advance_release_evidence`'s own drop:
        :meth:`_survivor_catch` found -- :meth:`_install_survivor_tail`
        cuts the schedule to it (``attempt_ended`` stays False, dispatch
        continues); not found -- ``attempt_ended`` is set True and the
        normal stop path (``skill_node._maybe_hold_pending_event`` /
        :meth:`stop_terminals`) brings the machine to rest. ``end_code`` is
        :data:`MISSED_CATCH` either way, and ``end_kind`` is set to
        :data:`CATCH` so the operator line reads "... ENDED (MISSED_CATCH)
        at the CATCH: ...".

        One exception (BUG-67): a live EMPTY window on the final CATCH of a
        goal ending on a Stop (:meth:`_ends_on_stop_final_catch`) fires
        nothing: the Catch is booked unverifiable and the rows are kept.
        """
        if not self._pending_catches:
            return []
        lines = []
        remaining = []
        for pend in self._pending_catches:
            lost_at = self._lost_ball_catch.get(pend.ball_id)
            if lost_at is not None and lost_at != pend.catch_idx:
                # BUG-204: this Ball already has its MISSED_CATCH verdict (at
                # an earlier Catch); a dispatched later Catch of the same Ball
                # is the same loss, never a second verdict (a second one used
                # to overwrite the end line with its own skill number).
                lines.append(
                    '%.3f CATCH-EVIDENCE-RESOLVED the CATCH of %s (skill %d): '
                    '%s was already lost at the CATCH of skill %d -- no second '
                    'verdict, row dropped'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       ball_label(pend.ball_id), lost_at))
                continue
            if t_abs_s < pend.t_close_s + MISSED_CATCH_DECIDE_LAG_S:
                remaining.append(pend)
                continue
            fobs = (None if self.observations is None
                    else self.observations(t_abs_s))
            if self.end_code == ABORTED_FAULT or (
                    fobs is not None
                    and (fobs.machine_fault or fobs.guard_latched)):
                # BUG-68: the machine faulted -- a cup read off a dead
                # machine is no evidence either way.  No verdict, no
                # lost_ball_line, and the ball's OUTCOME rows are KEPT.
                lines.append(
                    '%.3f CATCH-EVIDENCE-UNVERIFIABLE the CATCH of %s '
                    '(skill %d): the machine faulted (%s) '
                    'before/at its window [%+.2f, %+.2f] s of its scheduled '
                    'landing closed -- no verdict, row dropped'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       'a fault ended this attempt' if fobs is None
                       else fault_cause(fobs),
                       pend.t_open_s - pend.t_land_scheduled_s,
                       pend.t_close_s - pend.t_land_scheduled_s))
                if not self.attempt_ended:
                    # The fault became visible between this tick's first
                    # observation and now: the attempt must END, never carry
                    # on with the row gone and no verdict.  A refused lane
                    # still wins (its forced hold stops the plan walking).
                    self.attempt_ended = True
                    if fobs is not None and fobs.hand_lane_refused:
                        self.end_code = LANE_REFUSED
                        self.end_message = ('the firmware refused a streamed '
                                            'lane (legs or hand) and is '
                                            'holding it')
                    else:
                        self.end_code = ABORTED_FAULT
                        self.end_message = (
                            'the machine faulted (%s) at the CATCH verdict'
                            % fault_cause(fobs))
                    lines.append('%.3f END %s: %s' % (
                        t_abs_s, self.end_code, self.end_message))
                continue
            window = self.seat_window(pend.t_open_s, pend.t_close_s)
            t_open_rel = pend.t_open_s - pend.t_land_scheduled_s
            t_close_rel = pend.t_close_s - pend.t_land_scheduled_s
            if (window is None and pend.is_human
                    and t_abs_s < pend.t_close_s + MISSED_CATCH_DECIDE_LAG_S
                    + MISSED_CATCH_MAX_GAP_S):
                # Human Catch verdict (2026-12-11, "not confirmed" fix): the history can trail the close by one sample (the
                # window's own last sample not yet delivered at this tick,
                # sitting 2026-12-10 id 61: SEATED for 37 samples, booked
                # BLIND and so "not confirmed"). Ask again next tick for at
                # most one live-gap's width; a window still uncovered after
                # that is genuinely blind and drops as before.
                remaining.append(pend)
                continue
            if window is None:
                # Blind: no verdict, row dropped -- but never silently (a
                # missed catch that does not end the pattern, sitting 7b
                # L1990, left no trace of why the rule abstained).
                lines.append(
                    '%.3f CATCH-EVIDENCE-BLIND the CATCH of %s (skill %d): '
                    'the cup-sensor history does not cover [%+.2f, %+.2f] s '
                    'of its scheduled landing -- no verdict, row dropped'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       t_open_rel, t_close_rel))
                continue
            if (window.n_seated > 0 and not pend.is_human
                    and pend.t_seat_from_s is not None
                    and pend.t_seat_from_s > pend.t_open_s):
                # BUG-230: only SEATED samples from `t_seat_from_s` on vote
                # (see _register_catch); earlier ones are the previous Ball
                # leaving the Cup.  Liveness keeps the whole window's numbers.
                voting = self.seat_window(pend.t_seat_from_s, pend.t_close_s)
                if voting is not None and voting.n_seated < window.n_seated:
                    if voting.n_seated == 0:
                        lines.append(
                            '%.3f CATCH-EVIDENCE-EARLY-SEATED the CATCH of %s '
                            '(skill %d): %d SEATED sample(s) before %+.2f s of '
                            'its scheduled landing (first at %+.3f s from the '
                            'window open) are the previous Ball leaving the '
                            'Cup -- not counted for this Catch'
                            % (t_abs_s, ball_label(pend.ball_id),
                               pend.catch_idx, window.n_seated,
                               pend.t_seat_from_s - pend.t_land_scheduled_s,
                               (float(window.t_first_seated_s) - pend.t_open_s
                                if window.t_first_seated_s is not None
                                else float('nan'))))
                    window = dataclasses.replace(
                        window, n_seated=voting.n_seated,
                        t_first_seated_s=voting.t_first_seated_s)
            span_s = pend.t_close_s - pend.t_open_s
            expected = 100.0 * span_s
            live = seat_window_live(window, span_s)
            if (not live and pend.is_human and window.n_seated == 0
                    and (expected <= 0.0
                         or float(window.n_valid) / expected
                         >= MISSED_CATCH_MIN_VALID_FRAC)):
                # Human Catch verdict (2026-12-11, "not confirmed" fix): a human window that is well covered (valid fraction
                # as above) and holds NOT ONE raw-SEATED sample is a MISS
                # even with a gap over MISSED_CATCH_MAX_GAP_S: a seated Ball
                # reads SEATED for 29-43 consecutive samples, so a gap cannot
                # hide it (sitting 2026-12-10 ids 52/109/151: 51/68/65 ms
                # gaps, 0 SEATED, floor misses booked "not confirmed"). Only
                # the gap clause is waived; thin coverage still abstains.
                live = True
            if (live and window.n_seated > 0 and pend.is_feed
                    and window.t_first_seated_s is not None):
                self._report_feed(pend, float(window.t_first_seated_s))
            # BUG-205: a SEATED sample is a safe positive whatever `live`
            # says (the gap guard protects only the MISSED/EMPTY verdict).
            counted_not_live = (not live and window.n_seated > 0
                                and pend.is_human)
            if window.n_seated > 0 and pend.is_human:
                self.human_caught += 1
                if counted_not_live:
                    self.human_caught_not_live += 1
            if not live or window.n_seated > 0:
                # Confirmed (a raw-SEATED sample vetoes), or not trustworthy
                # (under-covered / gappy): no verdict, row dropped -- logged
                # with the numbers so the abstention is attributable.
                first = (
                    '' if window.t_first_seated_s is None
                    else ', first SEATED at %+.3f s from the window open'
                    % (float(window.t_first_seated_s) - pend.t_open_s))
                lines.append(
                    '%.3f CATCH-EVIDENCE-ABSTAIN the CATCH of %s (skill %d): '
                    '%s over [%+.2f, %+.2f] s of its scheduled landing -- '
                    '%d valid of ~%.0f expected, %d SEATED, max gap %.0f ms'
                    '%s%s -- no verdict, row dropped%s'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       'window NOT LIVE' if not live
                       else 'cup read SEATED (a catch, or a late-stamped '
                            'sample of the previous ball)',
                       t_open_rel, t_close_rel, window.n_valid, expected,
                       window.n_seated, 1000.0 * float(window.max_gap_s),
                       '' if window.n_reads is None
                       else ', %d sensor reads of ~%.0f, max read gap %.0f ms'
                       % (window.n_reads, CUP_SENSOR_READ_HZ * span_s,
                          1000.0 * float(window.max_read_gap_s or 0.0)),
                       first,
                       ' (counted as a human Catch: SEATED sample in a '
                       'window that was not live)' if counted_not_live
                       else ''))
                if not live and window.n_seated == 0:
                    # BUG-183/BUG-204: an abstention that saw the Cup EMPTY
                    # is remembered, so a later verdict on this Ball can name
                    # the Catch that most likely lost it.
                    self._abstained_empty_catch.setdefault(
                        pend.ball_id, pend.catch_idx)
                elif window.n_seated > 0:
                    self._abstained_empty_catch.pop(pend.ball_id, None)
                continue
            if (pend.ends_on_stop and not self.attempt_ended
                    and self._ends_on_stop_final_catch(
                    pend.catch_idx, self.schedule.skills[pend.catch_idx])):
                # BUG-67 (owner option 4 of TKT-38): the goal ended on a Stop
                # and the cup read EMPTY over a live window of this FINAL
                # Catch. The window closes at landing + 0.50 s, before the
                # Stop's own landing seats, and the bag cannot tell whether
                # the ball seated -- so book it unverifiable: neither caught
                # nor missed, no END, rows kept (and marked, so they are not
                # counted), no survivor tail. A real final miss is recorded as
                # unverified, never as a catch.
                self.final_catch_unverifiable = pend.catch_idx
                for row in self._pending_outcomes:
                    if row.ball_id == pend.ball_id:
                        row.final_unverifiable = True
                lines.append(
                    '%.3f CATCH-EVIDENCE-UNVERIFIABLE the CATCH of %s '
                    '(skill %d): the goal ended on a Stop -- cup EMPTY on all '
                    '%d valid samples over [%+.2f, %+.2f] s of its scheduled '
                    'landing -- final Catch unverifiable, neither caught nor '
                    'missed'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       window.n_valid, t_open_rel, t_close_rel))
                continue
            # The lost ball's evidence is read BEFORE the schedule is cut to the
            # survivor (_install_survivor_tail) and before its rows are dropped.
            lost_line = lost_ball_line(
                t_abs_s, pend.ball_id, pend.catch_idx,
                _previous_release(self.schedule, pend.catch_idx, pend.ball_id),
                pend.t_land_scheduled_s,
                pend.last_fit_landing if pend.last_fit_landing is not None
                else (self.tracker(pend.ball_id)
                      if self.tracker is not None else None))
            lost = [p for p in self._pending_outcomes
                    if p.ball_id == pend.ball_id]
            self._pending_outcomes = [
                p for p in self._pending_outcomes
                if p.ball_id != pend.ball_id]
            # BUG-225: a flight whose row the release-evidence rule already
            # dropped (survivor ending, no Fit, nothing booked) is the same
            # lost Ball: the Cup read EMPTY over a live window, so it left.
            lost = lost + self._release_dropped_rows.pop(pend.ball_id, [])
            # FEAT-47: the inbound flight (released before this landing) of a
            # ball the Cup never received was thrown and lost; it has no
            # ThrowReport because its row is dropped here. The carried Throw's
            # row (released at/after this landing) is not a ball. A row that
            # already finalised is no longer pending, so it is not counted twice.
            self.missed_catch_drops += sum(
                1 for p in lost
                if p.t_release_s < pend.t_land_scheduled_s
                and not p.shadow_landing)
            t_open_rel = pend.t_open_s - pend.t_land_scheduled_s
            t_close_rel = pend.t_close_s - pend.t_land_scheduled_s
            if pend.is_human:
                self.missed_human_catches += 1
            elif pend.is_feed:
                self.missed_feed_catches += 1
            self._lost_ball_catch[pend.ball_id] = pend.catch_idx
            earlier = self._abstained_empty_catch.pop(pend.ball_id, None)
            earlier_note = ''
            if earlier is not None and earlier < pend.catch_idx:
                earlier_note = (' (its previous CATCH, skill %d, abstained with '
                                'the Cup EMPTY: the Ball was most likely lost '
                                'there)' % earlier)
                # The window of this Ball's previous Catch abstained with the
                # Cup EMPTY on every sample it had: the Ball was most likely
                # lost there, and this Catch's carried Throw left empty.
                lines.append(
                    '%.3f CATCH-EVIDENCE-EARLIER the CATCH of %s (skill %d): '
                    'its previous CATCH (skill %d) abstained with the Cup '
                    'EMPTY on every sample -- %s was most likely lost there'
                    % (t_abs_s, ball_label(pend.ball_id), pend.catch_idx,
                       earlier, ball_label(pend.ball_id)))
            survivor = self._survivor_catch(pend.ball_id)
            if survivor is not None and not self.attempt_ended:
                self._install_survivor_tail(*survivor, pend.ball_id)
                self.end_code = MISSED_CATCH
                self.end_kind = CATCH
                self.end_message = (
                    'the CATCH of %s (skill %d) produced no ball%s -- '
                    '%s caught, no further throws'
                    % (ball_label(pend.ball_id), pend.catch_idx, earlier_note,
                       ball_label(survivor[1].ball_id)))
                lines.append(
                    '%.3f END %s: the CATCH of %s (skill %d) produced '
                    'no ball -- cup EMPTY on all %d valid samples over '
                    '[%+.2f, %+.2f] s of its scheduled landing -- %s '
                    'continues to its own catch (skill %d), then rest'
                    % (t_abs_s, MISSED_CATCH, ball_label(pend.ball_id),
                       pend.catch_idx, window.n_valid, t_open_rel, t_close_rel,
                       ball_label(survivor[1].ball_id), survivor[0]))
                lines.append(lost_line)
                continue
            if not self.attempt_ended:
                self.attempt_ended = True
                self.end_code = MISSED_CATCH
                self.end_kind = CATCH
                self._fault_settle_until_s = (
                    t_abs_s + MISSED_CATCH_FAULT_SETTLE_S)
                self.end_message = (
                    'the CATCH of %s (skill %d) produced no ball%s'
                    % (ball_label(pend.ball_id), pend.catch_idx, earlier_note))
                lines.append(
                    '%.3f END %s: the CATCH of %s (skill %d) produced '
                    'no ball -- cup EMPTY on all %d valid samples over '
                    '[%+.2f, %+.2f] s of its scheduled landing -- no ball '
                    'left to catch, stopped'
                    % (t_abs_s, MISSED_CATCH, ball_label(pend.ball_id),
                       pend.catch_idx, window.n_valid, t_open_rel,
                       t_close_rel))
                lines.append(lost_line)
            else:
                # The attempt was already ended by a later skill (a
                # refusal, a mode change): the verdict still resolves this
                # row and the ball's outcome rows -- nothing to dispatch.
                lines.append(
                    '%.3f %s (attempt already ended): the CATCH of %s '
                    '(skill %d) produced no ball -- cup EMPTY on all %d '
                    'valid samples over [%+.2f, %+.2f] s of its scheduled '
                    'landing -- its outcome rows dropped'
                    % (t_abs_s, MISSED_CATCH, ball_label(pend.ball_id),
                       pend.catch_idx, window.n_valid, t_open_rel,
                       t_close_rel))
                lines.append(lost_line)
            continue                     # dropped either way
        for pend in self._pending_catches:
            if pend not in remaining:
                self._fit_latch_by_idx.pop(pend.catch_idx, None)
        self._pending_catches = remaining
        return lines

    def _look_for_release(self, pend: _PendingOutcome, t_abs_s: float,
                          lines: List[str]) -> None:
        """One tick of release evidence for ``pend`` (sets ``seated_seen`` /
        ``release_confirmed``); the rules are
        :meth:`_advance_release_evidence`'s docstring. Factored out so the
        same evidence keeps being read AFTER the attempt has ended
        (:meth:`_confirm_releases_after_end`, BUG-167)."""
        if self.observer is not None:
            ev = self.observer(pend.ball_id, t_abs_s)
            if (ev == bp.EVIDENCE_SEATED
                    and t_abs_s <= pend.t_release_s + RELEASE_SEAT_EPS_S):
                pend.seated_seen = True
            elif ev == bp.EVIDENCE_EMPTY:
                if t_abs_s < pend.t_release_s:
                    pend.seated_seen = False
                elif pend.seated_seen:
                    pend.release_confirmed = True
        if (not pend.release_confirmed and self.tracker is not None
                and t_abs_s >= pend.t_release_s):
            landing = self.tracker(pend.ball_id)
            if (landing is not None
                    and bool(getattr(landing, 'from_fit', False))):
                # The association gate subsumes the old RELEASE_FIT_TOL_S
                # check: after release, inside the landing-time band, inside
                # the identity bound.
                landing, _refusal = self._release_landing(
                    pend, landing, lines, band_cap_s=RELEASE_FIT_TOL_S)
                if landing is not None:
                    pend.release_confirmed = True

    def _confirm_releases_after_end(self, t_abs_s: float) -> None:
        """BUG-167: keep reading release evidence for the pending rows once
        the attempt has ended. :meth:`_advance_release_evidence` stops with
        the attempt, so a Throw dispatched before a LANE_REFUSED / fault end
        but scheduled to release after it (the Hand held, nothing thrown)
        never confirmed, yet its row still finalised and read the cup, which
        still holds the previous ball, as a Catch. This only ever SETS
        ``release_confirmed`` (never aborts, never drops): the verdict is in
        :meth:`_finalise_outcome`."""
        scratch: List[str] = []
        for pend in self._pending_outcomes:
            if not pend.release_confirmed:
                self._look_for_release(pend, t_abs_s, scratch)

    def _advance_release_evidence(self, t_abs_s: float) -> List[str]:
        """Confirm every accepted release actually left the hand (PORT@R3,
        INVARIANTS.md § 8 ``ABORTED_NO_RELEASE``) -- called each tick from
        :meth:`tick`, only when ``observations`` is wired.

        Evidence must belong to THIS ball's release, not a previous flight
        still in progress when a carried throw's row was registered (a CATCH
        with a ``then_throw`` registers up to a beat before its own
        release, while the cup still carries the ball from the PRECEDING
        throw):

        * possession evidence (:attr:`observer`) -- a SEATED reading at or
          before ``t_release_s + RELEASE_SEAT_EPS_S`` latches
          :attr:`_PendingOutcome.seated_seen` (Q4, 2026-10-04 evening: a
          SEATED sample seen only AFTER that -- another ball's arrival, or
          this one's own settle chatter past the window -- must never arm
          it); an EMPTY reading before :attr:`_PendingOutcome.t_release_s`
          clears it (that EMPTY belongs to the previous ball's flight, not
          this release); an EMPTY reading AT OR AFTER ``t_release_s``
          confirms the release only if ``seated_seen`` is set -- i.e. EMPTY
          must follow a SEATED sample taken at or before the epsilon;
        * tracker evidence (:attr:`tracker`) -- a landing confirms the
          release only when sampled at or after ``t_release_s``, the
          landing's own ``t_land_abs_s`` is after ``t_release_s`` (a stale
          landing from the previous flight, still returned by a tracker
          whose correlation has not yet re-latched, must not confirm this
          release), it comes from a CONVERGED fit, and it lands within
          :data:`RELEASE_FIT_TOL_S` of the scheduled touch-down (2026-09-29:
          a bouncing dropped ball's unfitted estimate had confirmed an empty
          throw).

        Confirmation is sticky (:attr:`_PendingOutcome.release_confirmed`),
        so one good sample stands even if a later tick goes blind again (the
        same "one good sample stands" shape as :meth:`_advance_outcomes`'s
        ``best_landing``). No evidence by ``t_release + RELEASE_GRACE_S``
        aborts the attempt and drops the row -- the throw produces no
        learner row, whether or not this is the first thing to end the
        attempt this tick.
        """
        if not self._pending_outcomes:
            return []
        lines = []
        remaining = []
        for pend in self._pending_outcomes:
            if not pend.release_confirmed:
                self._look_for_release(pend, t_abs_s, lines)
            if (not pend.release_confirmed
                    and t_abs_s >= pend.t_release_s + RELEASE_GRACE_S):
                survivor = self._survivor_catch(pend.ball_id)
                if survivor is not None and not self.attempt_ended:
                    self._release_dropped_rows.setdefault(
                        pend.ball_id, []).append(pend)
                    # D3 (owner decision, 2026-09-30, R5 rescope): another
                    # ball still has a CATCH coming -- keep catching it
                    # instead of ending the attempt. Cut the schedule to
                    # that catch (its own carried throw stripped -- nothing
                    # is thrown after a drop) plus a closing REST at its
                    # site. `end_code` is set here so the eventual clean
                    # finish still names the drop; `attempt_ended` stays
                    # False so `tick` keeps dispatching.
                    self._install_survivor_tail(*survivor, pend.ball_id)
                    self.end_code = DROPPED_SURVIVOR_STOPPED
                    self.end_message = (
                        'throw %d/%d never left the hand (no release '
                        'evidence by +%.1f s) -- %s caught, no '
                        'further throws'
                        % (pend.throw_no, self.n_throws, RELEASE_GRACE_S,
                           ball_label(survivor[1].ball_id)))
                    lines.append(
                        '%.3f DROP %s: no release evidence for %s by '
                        't_release + %.1f s -- %s continues to its own '
                        'catch, then rest'
                        % (t_abs_s, DROPPED_SURVIVOR_STOPPED,
                           ball_label(pend.ball_id), RELEASE_GRACE_S,
                           ball_label(survivor[1].ball_id)))
                    continue
                if not self.attempt_ended:
                    empty = self._empty_cup_before_release(pend)
                    self.attempt_ended = True
                    if empty is not None:
                        # BUG-33 (owner decision 2026-11-20): the Cup read
                        # EMPTY on every valid sample from the Ball's
                        # previous release to this one, so nothing was ever
                        # in it to throw: the Ball was lost on the flight
                        # before. Same stop path, same dropped row, no
                        # settle window -- only the code and the text name
                        # the real cause.
                        lines.extend(self._end_empty_cup_throw(
                            pend, empty, t_abs_s))
                    elif pend.wild_off_mm is not None:
                        # Wording only (2026-12-06): the Tracker fitted a
                        # flight at this release's instant, the identity
                        # bound refused its landing. Same end code, same
                        # dropped row, same stop path.
                        self.end_code = ABORTED_NO_RELEASE
                        self.end_message = (
                            'throw %d/%d left the hand wild: landed %.0f mm '
                            'from the Site (identity bound %.0f mm)'
                            % (pend.throw_no, self.n_throws,
                               pend.wild_off_mm,
                               TRACKED_LANDING_LATERAL_IDENTITY_MM))
                        lines.append(
                            '%.3f END %s: %s left the hand wild (landed '
                            '%.0f mm from the Site, identity bound %.0f mm); '
                            'no release evidence by t_release + %.1f s -- no '
                            'learner row'
                            % (t_abs_s, ABORTED_NO_RELEASE,
                               ball_label(pend.ball_id), pend.wild_off_mm,
                               TRACKED_LANDING_LATERAL_IDENTITY_MM,
                               RELEASE_GRACE_S))
                    else:
                        self.end_code = ABORTED_NO_RELEASE
                        self.end_message = (
                            'throw %d/%d never left the hand (no release '
                            'evidence by +%.1f s)'
                            % (pend.throw_no, self.n_throws,
                               RELEASE_GRACE_S))
                        lines.append(
                            '%.3f END %s: no release evidence for %s by '
                            't_release + %.1f s -- no learner row'
                            % (t_abs_s, ABORTED_NO_RELEASE,
                               ball_label(pend.ball_id), RELEASE_GRACE_S))
                continue                     # dropped either way
            remaining.append(pend)
        self._pending_outcomes = remaining
        return lines

    def _empty_cup_before_release(self, pend: _PendingOutcome
                                  ) -> Optional[Tuple[SeatWindow, float,
                                                      float]]:
        """``(window, t0, t1)`` when ``pend``'s Cup was EMPTY for the whole
        stretch in which it should have held the Ball, else ``None``
        (BUG-33, INVARIANTS.md § 8 ``ABORTED_NO_RELEASE``).

        The stretch is ``[previous release of this Ball + MISSED_CATCH_OPEN_
        AFTER_RELEASE_S, t_release + RELEASE_SEAT_EPS_S]`` -- the same open
        the Catch verdict uses (the previous Ball's debounce tail is over)
        through the same epsilon :meth:`_advance_release_evidence` allows a
        SEATED reading before the release. It is judged by the Catch
        verdict's own rule over :attr:`seat_window`: LIVE (the same coverage
        and gap bounds) AND not one raw-SEATED sample. Anything else --
        no ``seat_window`` wired, no previous release in this schedule, a
        blind, thin or gappy window, any SEATED sample -- is ``None``: the
        end stays ``ABORTED_NO_RELEASE``."""
        if self.seat_window is None or pend.release_idx < 0:
            return None
        prev = _previous_release(self.schedule, pend.release_idx,
                                 pend.ball_id)
        if prev is None:
            return None
        t0 = float(prev[1]) + MISSED_CATCH_OPEN_AFTER_RELEASE_S
        t1 = float(pend.t_release_s) + RELEASE_SEAT_EPS_S
        if t1 <= t0:
            return None
        window = self.seat_window(t0, t1)
        if window is None:
            return None
        live = seat_window_live(window, t1 - t0)
        if not live or window.n_seated > 0 or window.n_valid <= 0:
            return None
        return window, t0, t1

    def _lost_flight_of(self, pend: _PendingOutcome
                        ) -> Optional[Tuple[int, _PendingOutcome]]:
        """``(catch_idx, flight_row)`` of the flight ``pend``'s Ball arrived
        on and did not complete, or ``None`` when no such record exists.

        The flight is the latest row of this Ball released before ``pend``
        (still pending, or the last one :meth:`_finalise_outcome` saw) that
        never latched SEATED. ``catch_idx`` is the CATCH that meets it: the
        releasing skill itself for a carried Throw, else the last CATCH of
        this Ball before the releasing Throw."""
        rows = [r for r in self._pending_outcomes
                if r.ball_id == pend.ball_id and r is not pend
                and r.t_release_s < pend.t_release_s]
        last = self._last_flight.get(pend.ball_id)
        if last is not None and last.t_release_s < pend.t_release_s:
            rows.append(last)
        rows = [r for r in rows
                if not r.caught_seen and not r.shadow_landing]
        if not rows:
            return None
        flight = max(rows, key=lambda r: r.t_release_s)
        rel = self.schedule.skills[pend.release_idx]
        if rel.kind == CATCH:
            return pend.release_idx, flight
        for j in range(pend.release_idx - 1, -1, -1):
            sk = self.schedule.skills[j]
            if sk.ball_id == pend.ball_id and sk.kind == CATCH:
                return j, flight
        return None

    def _end_empty_cup_throw(self, pend: _PendingOutcome, empty,
                             t_abs_s: float) -> List[str]:
        """Set the :data:`MISSED_CATCH` end for an empty-Cup Throw and return
        its log lines (BUG-33). Nothing but ``end_code``/``end_message``/
        ``end_kind`` and the lines differs from the ``ABORTED_NO_RELEASE``
        end: no settle window, no counters, no hold -- the caller already
        set ``attempt_ended`` and drops the row."""
        window, t0, t1 = empty
        lost = self._lost_flight_of(pend)
        self.end_code = MISSED_CATCH
        span = ('the Cup read EMPTY on all %d valid samples over '
                '[%+.2f, %+.2f] s of its release'
                % (window.n_valid, t0 - pend.t_release_s,
                   t1 - pend.t_release_s))
        if lost is None:
            self.end_message = (
                'the Cup was empty at throw %d/%d; no lost flight was '
                'recorded' % (pend.throw_no, self.n_throws))
            return [
                '%.3f END %s: throw %d/%d of %s never left the hand: %s -- '
                'no lost flight was recorded; no learner row'
                % (t_abs_s, MISSED_CATCH, pend.throw_no, self.n_throws,
                   ball_label(pend.ball_id), span),
                '%.3f MISSED-BALL %s: the Cup was empty at throw %d; no lost '
                'flight was recorded'
                % (t_abs_s, ball_label(pend.ball_id), pend.throw_no)]
        catch_idx, flight = lost
        self.end_kind = CATCH
        self.end_message = (
            'the Cup was empty at throw %d/%d; the CATCH of %s (skill %d) '
            'produced no ball'
            % (pend.throw_no, self.n_throws, ball_label(pend.ball_id),
               catch_idx))
        return [
            '%.3f END %s: throw %d/%d of %s never left the hand: %s -- the '
            'CATCH of %s (skill %d) produced no ball; no learner row'
            % (t_abs_s, MISSED_CATCH, pend.throw_no, self.n_throws,
               ball_label(pend.ball_id), span, ball_label(pend.ball_id),
               catch_idx),
            lost_ball_line(
                t_abs_s, pend.ball_id, catch_idx,
                _previous_release(self.schedule, catch_idx, pend.ball_id),
                flight.t_land_scheduled_s, flight.best_landing)]

    @staticmethod
    def _outcome_window(pend: _PendingOutcome) -> Tuple[float, float]:
        """``(t_open, finalise_at)`` — the instants bounding ``pend``'s verdict.

        ``finalise_at`` is :data:`CAUGHT_WINDOW_S` after the LATER of the
        scheduled landing and the observed one, with the observed one clamped
        to :data:`CAUGHT_LAND_DEFER_CAP_S` past the schedule so a diverged
        tracker estimate can defer the row by a bounded amount and no more.
        Taking the LATER of the two (rather than the observed one alone) keeps
        a tracker that under-predicts from finalising the row before the ball
        has physically arrived.

        ``t_open`` is :data:`CAUGHT_LEAD_S` before the EARLIER of the two, for
        the opposite reason: the crossing is an estimate of a plane the cup rim
        reaches first, and on 2026-09-15 the sensor seated 39-48 ms ahead of it
        on every throw.

        Both are pure functions of the row, so the window a tick is measured
        against WIDENS as the tracker sharpens its landing and never moves
        arbitrarily: every call re-derives it from ``best_landing``, which is
        itself one-way (a landing already accepted is never replaced by a
        worse one).

        On a chained catch ``finalise_at`` is pulled back to
        :attr:`_PendingOutcome.t_seat_close_s` -- :data:`SEAT_AFTER_RELEASE_S`
        past this ball's next release (R5 sitting 6; it was
        :data:`OUTCOME_NEXT_RELEASE_EPS_S` BEFORE it until 2026-10-06, which
        closed the window before the cup sensor could have seated at the 930
        mm catch). The tracker's own freeze stays at the release
        (:meth:`_consider_landing`, :meth:`_landing_instant`): only the
        SEATED evidence reaches past it.
        """
        t_sched = float(pend.t_land_scheduled_s)
        # The lead can never reach back past the RELEASE: before it, a SEATED
        # cup is this ball still sitting in the hand, not this ball caught.
        # Slack at the operating point (the flight is >= ~0.6 s against a
        # 0.10 s lead), but a shorter flight must not turn the lead into a
        # verdict taken on the throw -- the same class of hazard
        # `_advance_release_evidence` guards for the release evidence.
        floor = float(pend.t_release_s)
        if pend.best_landing is None:
            t_open = max(floor,
                         SkillExecutor._landing_instant(pend) - CAUGHT_LEAD_S)
            return (t_open, SkillExecutor._bound_by_next_release(
                pend, t_sched + CAUGHT_WINDOW_S, t_open))
        t_obs = float(pend.best_landing.t_land_abs_s)
        anchor = max(t_sched, min(t_obs, t_sched + CAUGHT_LAND_DEFER_CAP_S))
        t_open = max(floor, SkillExecutor._landing_instant(pend) - CAUGHT_LEAD_S)
        return (t_open, SkillExecutor._bound_by_next_release(
            pend, anchor + CAUGHT_WINDOW_S, t_open))

    @staticmethod
    def _next_release_bound(pend: _PendingOutcome) -> Optional[float]:
        """The instant this row must be finished with the ball by —
        ``t_next_release_s - OUTCOME_NEXT_RELEASE_EPS_S``, or ``None`` when
        the schedule never throws it again. The ONE definition of that margin,
        shared by :meth:`_landing_instant` (the freeze),
        :meth:`_consider_landing` (test 4) and
        :meth:`_bound_by_next_release` (the verdict close)."""
        if pend.t_next_release_s is None:
            return None
        return float(pend.t_next_release_s) - OUTCOME_NEXT_RELEASE_EPS_S

    @staticmethod
    def _bound_by_next_release(pend: _PendingOutcome, finalise_at: float,
                               t_open: float) -> float:
        """``finalise_at``, pulled back to this row's SEATED-evidence close
        (:attr:`_PendingOutcome.t_seat_close_s`: :data:`SEAT_AFTER_RELEASE_S`
        past this ball's next scheduled release, kept clear of the other
        ball's next landing).

        The window's only business past the landing is the SEATED latch.
        Until 2026-10-06 it closed :data:`OUTCOME_NEXT_RELEASE_EPS_S` BEFORE
        the re-release on the reasoning that the ball is back in the cup for
        the whole interval and the cup is empty by construction after it; the
        first half is true, the second is not what the sensor shows -- the
        raw bit seats when the hand reverses at the bottom of its stroke and
        lags the ball on its way out, so the seat of a catch taken high lands
        AROUND the re-release (see :data:`SEAT_AFTER_RELEASE_S`). The tracker
        contamination that bound was also guarding (the 2026-09-16 rows that
        recorded the NEXT flight) is held by the freeze in
        :meth:`_consider_landing`, which still stops at the release.

        Never pulled back before ``t_open``: a schedule whose re-release
        crowds the landing would otherwise invert the window and finalise a
        row before the ball had arrived. The bound is skipped entirely when
        the schedule never throws this ball again.
        """
        if pend.t_seat_close_s is None:
            return finalise_at
        return max(t_open, min(finalise_at, float(pend.t_seat_close_s)))

    @staticmethod
    def _landing_instant(pend: _PendingOutcome) -> float:
        """The single instant this row treats as ``pend``'s expected landing
        -- the EARLIEST of the scheduled crossing, the best observed crossing,
        and this ball's next release less
        :data:`OUTCOME_NEXT_RELEASE_EPS_S`.

        Two uses, deliberately ONE instant: it anchors ``t_open``
        (:meth:`_outcome_window`) and it decides which of several open rows a
        single SEATED sample belongs to (:meth:`_advance_outcomes`). (It was
        also the admission freeze until 2026-09-20; the freeze now sits at the
        next release -- :meth:`_consider_landing` test 3.)

        The next-release term matters on a CROWDED schedule -- one whose
        re-release falls BEFORE the scheduled landing (a late-arriving plant,
        or a beat shorter than the commanded flight). Without it the freeze
        and ``t_open`` would disagree: the window could open after the
        release while the freeze still sat at the later scheduled landing,
        leaving a gap in which the NEXT flight's estimate was still
        admissible. The freeze (:meth:`_consider_landing`) and this instant
        stop at the release on the same margin; the SEATED evidence window
        alone runs past it (:meth:`_bound_by_next_release`, since
        2026-10-06), which touches neither.
        """
        cands = [float(pend.t_land_scheduled_s)]
        if pend.best_landing is not None:
            cands.append(float(pend.best_landing.t_land_abs_s))
        bound = SkillExecutor._next_release_bound(pend)
        if bound is not None:
            cands.append(bound)
        return min(cands)

    @staticmethod
    def _consider_landing(pend: _PendingOutcome, landing: Optional[Landing],
                          t_abs_s: float) -> bool:
        """Offer ``landing``, sampled at ``t_abs_s``, as ``pend``'s outcome;
        return whether it was accepted.

        **Only a CONVERGED ballistic fit may become a row** (2026-09-18,
        ``Landing.from_fit``): the Kalman fallback's crossing runs 0.06-0.20 s
        late and its apex with it, and 16 of the 22 rows written on 2026-09-17
        had no converged fit at all. The catch AIM path is deliberately NOT
        held to this -- it keeps aiming off whatever estimate exists.

        **The observation FREEZES at the crossing** (2026-09-16). Then five
        tests, every one about "is this estimate about THIS flight?":

        1. ``t_land_abs_s > t_release_s`` — a landing from the PREVIOUS flight,
           still cached by a tracker whose correlation has not re-latched, is
           not this release's outcome (:meth:`_advance_release_evidence` guards
           the same class for the release evidence).
        2. RETIRED 2026-09-20 (kept in the numbering so the tests read the
           same): "the sample is taken at least ``OUTCOME_GUARD_S`` before the
           crossing it predicts" guarded a KALMAN estimate, least trustworthy
           at its own crossing. A converged fit is the same parabola read
           before or after its crossing, so the guard only cost rows: it
           refused every fit that converged after the landing.
        3. The sample is taken BEFORE this ball's next scheduled release (less
           :data:`OUTCOME_NEXT_RELEASE_EPS_S`): past that instant the row is
           FROZEN -- no later tick can move it. Until 2026-09-20 the freeze sat
           at the CROSSING, the structural fix for the 2026-09-16
           contamination (one continuous tracker track through catch and
           re-throw, so every post-catch estimate was the NEXT flight's --
           2.23 s and 1.16 s flights for a 0.857 s command, ``armB-090``
           attempt 1). Two things retired that need: every announcement mints
           its own tracker id and the host correlates per RELEASE
           (2026-09-16), so an estimate served for this row is this flight's
           fit whenever it is read; and the outcome is now the fit's APEX
           (2026-09-18), the same parabola after the landing as before it, so
           a fit that converges after the crossing still yields the row.
        4. The estimate's own crossing is BEFORE this ball's next scheduled
           release (less :data:`OUTCOME_NEXT_RELEASE_EPS_S`). A landing at or
           after the instant the ball leaves the cup again belongs to the next
           flight no matter which tick it was sampled on — test 3 bounds WHEN
           a sample may be taken, this one bounds WHAT it may claim, and on a
           CROWDED schedule (re-release before the scheduled landing) an
           in-flight sample can still point past the bound. Both stop at the
           same instant, on the same margin (:meth:`_next_release_bound`,
           :meth:`_bound_by_next_release`).
        5. The apex the estimate's arrival speed implies
           (``_observed_apex_m`` / ``schedule.apex_from_crossing``) is inside
           ``memory.APEX_RATIO_BAND`` x
           the COMMANDED apex. An estimate outside it is not about this throw
           — 2026-09-16's rows recorded 2.23 s of flight (5.4× the commanded
           apex) for a 0.857 s command. Testing this at ADMISSION, and not
           only at finalise, is what keeps a garbage estimate from moving test
           3's freeze instant: an accepted "lands 30 ms from now" would
           otherwise close the row 30 ms after the release, which is exactly
           how three genuine rows became 0.02–0.05 s flights in the first
           replay of this fix.

        Among the estimates that survive 1–5 the LAST one wins — the most
        mature view of a flight still in progress. A "prefer the smallest
        lead" rule was tried first and REJECTED on the bag replay
        (``tools/probes/outcome_landing_replay.py``, 2026-09-16): the tracker's
        first estimates just after release predict a crossing almost
        immediately (the ball is barely above the plane and slow), so the
        smallest lead in a flight is usually that opening garbage — it turned
        three genuine rows into 0.02–0.05 s flights. What a late wild estimate
        needs is a PHYSICAL test, not a vantage-point one, and that is
        ``memory.APEX_RATIO_BAND`` at finalise.

        The row is one-way in the sense that matters: once it has a landing
        it never loses one, and after this ball's next release it never gains
        a different one — so the verdict window :meth:`_outcome_window` derives from it
        stops moving at the landing instead of following the ball into its
        next flight.
        """
        if landing is None:
            return False
        if not landing.from_fit:
            pend.rejected_reason = 'no converged ballistic fit'
            pend.n_rejected += 1
            return False
        t_land = float(landing.t_land_abs_s)
        if t_land <= pend.t_release_s:
            return False                       # test 1: the previous flight
        apex = _observed_apex_m(landing)
        u_apex = float(pend.u[2])
        bound = SkillExecutor._next_release_bound(pend)
        if bound is not None and t_abs_s >= bound:
            return False                       # test 3: FROZEN at the next release
        if bound is not None and t_land >= bound:
            # test 4: a landing at or after this ball's NEXT release is the
            # next flight's, whatever the tick it was sampled on.
            pend.rejected_apex_m = apex
            pend.rejected_reason = ('at or after this ball\'s next release '
                                     '(%.3f s after this one)'
                                     % (bound - pend.t_release_s,))
            pend.n_rejected += 1
            return False
        if not apex_in_band(u_apex, apex):
            pend.rejected_apex_m = apex        # test 5: not a physical apex
            pend.rejected_reason = ('outside [%.3f, %.3f] of commanded %.3f m'
                                     % (APEX_RATIO_BAND[0] * u_apex,
                                        APEX_RATIO_BAND[1] * u_apex,
                                        u_apex))
            pend.n_rejected += 1
            return False
        pend.best_landing = landing
        pend.best_lead_s = t_land - t_abs_s   # may be negative since 2026-09-20
        return True

    def _advance_outcomes(self, t_abs_s: float) -> List[str]:
        """Sample the tracker AND the possession observer for every pending
        outcome, and finalise the ones whose verdict window has closed.

        The tracker is only sampled at or after ``t_release_s``, and which
        estimates count as THIS flight's outcome is
        :meth:`_consider_landing`'s contract -- in particular the observation
        FREEZES at this ball's next release, so a ball re-thrown on the same
        continuous track cannot overwrite the row it has already earned (the
        2026-09-16 contamination).

        The possession observer is read EVERY tick inside a row's verdict
        window (:meth:`_outcome_window`) and
        :attr:`_PendingOutcome.caught_seen` latches on the first SEATED
        reading, so the verdict no longer depends on the cup being seated at
        one particular instant -- the 2026-09-16 defect this replaces.

        The observer is ONE physical cup sensor blind to ``ball_id`` -- with
        two balls in flight (columns) a row's window can be up to
        ``CAUGHT_LEAD_S + CAUGHT_LAND_DEFER_CAP_S + CAUGHT_WINDOW_S`` wide, so
        two rows' windows can be open on the same tick. A SEATED sample is
        therefore attributed to at most ONE row per tick: the one whose
        :meth:`_landing_instant` is nearest this tick, i.e. whichever ball
        physically landed most recently -- never latched onto every open row.
        """
        if not self._pending_outcomes:
            return []
        lines = []
        remaining = []
        for pend in self._pending_outcomes:
            if self.tracker is not None and t_abs_s >= pend.t_release_s:
                landing = self.tracker(pend.ball_id)
                if landing is not None and landing.from_fit:
                    # Only a fit can become a row; an unfitted estimate is
                    # left to `_consider_landing`, which names it as such.
                    raw = landing
                    # `best_landing` is only ever set by `_consider_landing`
                    # from a fit, so a row that holds one already has its own
                    # flight; the tracker moving on to the same ball's NEXT
                    # flight is expected, and the gate's refusal of it is
                    # neither a line ("no evidence or row" would be false)
                    # nor a rejected-bookkeeping event (BUG-69). The gate
                    # still decides; its line goes to a scratch sink and the
                    # once-per-throw key is left as it was.
                    has_own_fit = pend.best_landing is not None
                    key = ('throw', pend.throw_no)
                    key_was_set = key in self._identity_refused
                    landing, refusal = self._release_landing(
                        pend, landing, [] if has_own_fit else lines)
                    if has_own_fit:
                        if not key_was_set:
                            self._identity_refused.discard(key)
                    elif refusal is not None:
                        pend.rejected_apex_m = _observed_apex_m(raw)
                        pend.rejected_reason = ('not this release\'s flight: '
                                                + refusal)
                        pend.n_rejected += 1
                self._consider_landing(pend, landing, t_abs_s)

        # Read the cup BEFORE the finalise test, so the closing tick -- which
        # is inside the window by construction -- still counts. One read
        # serves at most one row: the nearest-landing open row.
        if self.observer is not None:
            open_rows = [
                pend for pend in self._pending_outcomes
                if not pend.caught_seen
                and self._outcome_window(pend)[0] <= t_abs_s
                <= self._outcome_window(pend)[1]
            ]
            if open_rows:
                nearest = min(
                    open_rows,
                    key=lambda p: abs(t_abs_s - self._landing_instant(p)))
                if self.observer(nearest.ball_id, t_abs_s) == CAUGHT_EVIDENCE:
                    nearest.caught_seen = True
                    nearest.t_seat_s = float(t_abs_s)

        for pend in self._pending_outcomes:
            t_open, finalise_at = self._outcome_window(pend)
            # With a sample-complete source wired, decide one orchestrator
            # tick late (MISSED_CATCH_DECIDE_LAG_S, as the miss rule does) so
            # the window's own last telemetry sample has arrived before the
            # history is read; without one the verdict is the per-tick latch
            # alone and finalises on the closing tick as before.
            lag = (MISSED_CATCH_DECIDE_LAG_S if self.seat_window is not None
                   else 0.0)
            if t_abs_s < finalise_at + lag:
                remaining.append(pend)
                continue
            self._latch_from_history(pend, t_open, finalise_at)
            lines.extend(self._finalise_outcome(pend, finalise_at))
        self._pending_outcomes = remaining
        return lines

    def _latch_from_history(self, pend: _PendingOutcome, t_open: float,
                            t_close: float) -> None:
        """Set :attr:`_PendingOutcome.caught_seen` from the SAMPLE-COMPLETE
        possession history over ``[t_open, t_close]`` when the per-tick latch
        has not already (R5 sitting 6, 2026-10-06).

        The per-tick latch reads ONE observer sample per 40 Hz tick against a
        100 Hz sensor: a seat that lands inside the last tick of the window
        is seen or missed by sampling phase (sitting 6: the executor's own
        latch fell 1-31 ms inside the close on the catches it scored, and
        past it on the ones it did not). :attr:`seat_window` is the same
        history the MISSED_CATCH rule reads -- every sample, on the schedule's
        clock -- so a single raw-SEATED sample anywhere in the window counts,
        exactly as it vetoes a miss there. ``None`` (the buffer does not
        cover the window) leaves the latch as it stands: BLIND is never a
        verdict either way. Off entirely when no ``seat_window`` is wired
        (R2/R3 callers, the sim gate): the latch is then the whole rule.
        """
        if pend.caught_seen or self.seat_window is None:
            return
        window = self.seat_window(float(t_open), float(t_close))
        if window is None or window.n_seated <= 0:
            return
        pend.caught_seen = True
        if window.t_first_seated_s is not None:
            pend.t_seat_s = float(window.t_first_seated_s)

    def _contact_and_settle(self, t_cross_s: Optional[float],
                            t_seat_s: Optional[float]):
        """``(contact_s, settle_s)`` for the operator's line: the cup strike
        (``contact_probe`` over a window around the tracker's crossing) minus
        the crossing, and the first SEATED reading minus the strike.  Either
        is ``None`` when its evidence is missing (no fit, no probe, no kick
        found, not seated)."""
        if t_cross_s is None or self.contact_probe is None:
            return None, None
        t_c = self.contact_probe(float(t_cross_s) - CONTACT_SEARCH_BEFORE_S,
                                 float(t_cross_s) + CONTACT_SEARCH_AFTER_S)
        if t_c is None:
            return None, None
        settle = None if t_seat_s is None else float(t_seat_s) - float(t_c)
        return float(t_c) - float(t_cross_s), settle

    @staticmethod
    def _row_unverified(pend: _PendingOutcome) -> bool:
        """The row's Catch was booked unverifiable (the goal ended on a Stop,
        BUG-67). The flag alone decides: a SEATED read after the verdict is
        the Stop's own seat (the 2026-11-04 goal: 480.203, inside Ball 1's
        row window ending 480.227), not evidence about this Catch."""
        return bool(getattr(pend, 'final_unverifiable', False))

    def _report(self, pend: _PendingOutcome, *, row: bool,
                no_row_reason: str = '',
                apex_m: Optional[float] = None) -> None:
        """Append ``pend``'s :class:`~jugglebot.motion.skills.report.
        ThrowReport` to :attr:`reports` — every finalised release gets exactly
        one, row or no row. Reads only what the row already holds."""
        landing = pend.best_landing
        landing_err = release_err = arrival_err = None
        if landing is not None:
            d = (np.asarray(landing.pos_mm, dtype=float)[:2]
                 - np.asarray(pend.target_xy_mm, dtype=float))
            landing_err = (float(d[0]), float(d[1]))
            release_err = release_error_s(
                float(landing.t_land_abs_s),
                float(np.asarray(landing.pos_mm, dtype=float)[2]),
                float(np.asarray(landing.vel_mm_s, dtype=float)[2]),
                float(pend.release_z_mm), float(pend.t_release_s))
            if pend.t_catch_aim_s is not None:
                arrival_err = (float(landing.t_land_abs_s)
                               - float(pend.t_catch_aim_s))
        # `shadow_landing` overrides the possession latch here too, for the
        # SAME reason `_finalise_outcome` overrides it on the learner's
        # ``Experience`` -- the operator's throw line must not read CAUGHT
        # off a sensor that is reading the PREVIOUS ball's possession.
        t_cross = None if landing is None else float(landing.t_land_abs_s)
        contact_s, settle_s = self._contact_and_settle(t_cross, pend.t_seat_s)
        caught = (False if pend.shadow_landing
                 else (bool(pend.caught_seen) if self.observer is not None
                       else None))
        unverified = self._row_unverified(pend)
        if unverified:
            caught = None
        self.reports.append(ThrowReport(
            throw_no=pend.throw_no, n_throws=self.n_throws,
            ball_id=pend.ball_id, caught=caught, unverified=unverified,
            row=bool(row), no_row_reason=no_row_reason,
            apex_m=None if apex_m is None else float(apex_m),
            landing_err_mm=landing_err, release_err_s=release_err,
            arrival_err_s=arrival_err,
            seat_s=(None if (pend.t_seat_s is None or t_cross is None)
                    else float(pend.t_seat_s) - t_cross),
            reaims=pend.reaims, reaim_refused=pend.reaim_refused,
            contact_s=contact_s, settle_s=settle_s,
            stop=bool(pend.shadow_landing)))

    def _finalise_outcome(self, pend: _PendingOutcome,
                          finalise_at: float) -> List[str]:
        """Build and hand off ``pend``'s :class:`~jugglebot.motion.skills.
        memory.Experience`, or drop it — a blind flight teaches the memory
        nothing (plan § 2.5 step 6)."""
        u_apex = float(pend.u[2])
        if (self.attempt_ended and self.observations is not None
                and not pend.release_confirmed and pend.best_landing is None):
            # BUG-167: the attempt ended before this Throw released and
            # nothing shows it flew (no cup EMPTY after SEATED, no fitted
            # landing): it never left the Hand. Not a Throw -- no report (so
            # no Catch, no drop, no ledger row), no Memory row.
            return ['%.3f OUTCOME %s: throw %d/%d never released (the '
                    'attempt ended first) -- not counted, no row'
                    % (finalise_at, ball_label(pend.ball_id), pend.throw_no,
                       self.n_throws)]
        self._last_flight[pend.ball_id] = pend
        if pend.best_landing is None:
            if pend.rejected_reason:
                seen = ('' if pend.rejected_apex_m is None
                        else 'observed apex %.3f m ' % (pend.rejected_apex_m,))
                self._report(pend, row=False,
                             no_row_reason='%s (%d estimate(s) refused)'
                             % (pend.rejected_reason, pend.n_rejected),
                             apex_m=pend.rejected_apex_m)
                return ['%.3f OUTCOME %s: no row: %s%s (%d estimate(s) '
                        'refused)' % (finalise_at, ball_label(pend.ball_id),
                                      seen, pend.rejected_reason,
                                      pend.n_rejected)]
            self._report(pend, row=False,
                         no_row_reason='no landing estimate was ever observed')
            return ['%.3f OUTCOME %s: no landing estimate was ever '
                    'observed — no row'
                    % (finalise_at, ball_label(pend.ball_id))]
        apex_obs_m = _observed_apex_m(pend.best_landing)
        # The PHYSICAL band (``memory.APEX_RATIO_BAND``): an observed apex
        # that is not a multiple near 1 of the commanded one is not an
        # observation of this throw at all -- it is the next flight's landing,
        # or a diverged filter. Belt and braces with the freeze in
        # `_consider_landing`, and the last line of defence before the row
        # reaches the learner's memory (which refuses it again on append).
        if not apex_in_band(u_apex, apex_obs_m):
            self._report(pend, row=False, apex_m=apex_obs_m,
                         no_row_reason='observed apex %.3f m outside '
                         '[%.3f, %.3f] of commanded %.3f m'
                         % (apex_obs_m, APEX_RATIO_BAND[0] * u_apex,
                            APEX_RATIO_BAND[1] * u_apex, u_apex))
            return ['%.3f OUTCOME %s: no row: observed apex %.3f m '
                    'outside [%.3f, %.3f] of commanded %.3f m'
                    % (finalise_at, ball_label(pend.ball_id), apex_obs_m,
                       APEX_RATIO_BAND[0] * u_apex,
                       APEX_RATIO_BAND[1] * u_apex, u_apex)]
        landing_xy_m = ((np.asarray(pend.best_landing.pos_mm, dtype=float)[:2]
                        - pend.target_xy_mm) / 1000.0)
        y = np.array([landing_xy_m[0], landing_xy_m[1], apex_obs_m])
        # BUG-76: a Throw released inside the fault's settle (the fault is
        # SEEN up to MISSED_CATCH_FAULT_SETTLE_S after it happens) may have
        # been cut short by what caused it -- write no row.  A release more
        # than the settle before the first sighting left a sound stroke and
        # keeps its row.  The report's `caught` is untouched.
        if (self._fault_seen_s is not None
                and pend.t_release_s + MISSED_CATCH_FAULT_SETTLE_S
                >= self._fault_seen_s):
            reason = ('a fault was seen %.3f s after the release (the '
                      'stroke may have been cut short)'
                      % (self._fault_seen_s - pend.t_release_s))
            self._report(pend, row=False, apex_m=apex_obs_m,
                         no_row_reason=reason)
            return ['%.3f OUTCOME %s: no row: %s (y=(%.4f, %.4f) m '
                    'apex=%.4f m)'
                    % (finalise_at, ball_label(pend.ball_id), reason,
                       y[0], y[1], y[2])]
        # The LATCH, not a fresh sample: by ``finalise_at`` a chained catch has
        # often already re-thrown the ball, so the cup at this instant says
        # nothing about whether it was caught (see :meth:`_outcome_window`).
        #
        # `shadow_landing` OVERRIDES the possession latch: this ball is the
        # columns Stop's cross-site last throw (D2, E1', 2026-09-30) -- the
        # cup already reads SEATED throughout from the PREVIOUS ball it is
        # holding, which is evidence about that ball, not this one.
        # A booked-unverifiable row (BUG-67) is neither: the Stop's own seat
        # must never write a Memory row with caught=True.
        caught = (False if pend.shadow_landing or pend.final_unverifiable
                  else bool(pend.caught_seen))
        # NO memory row for a shadow-landed throw: `u = y_d` exactly
        # (`_command_u`'s bypass) so there is nothing for the learner to fit
        # against, and the command never came off a Learner this segment shape
        # was fitted for -- an Experience built from it would teach the
        # memory a command/outcome pair from a throw it never chose. The
        # operator's report still gets the real observed landing/apex below
        # (`row=True`): only the memory row is skipped, not the account of
        # what happened.
        #
        # `entry_hop` WRITES its row since 2026-12-06 (owner: "let the hop
        # learn its own offset in the Memory"). From 2026-10-05 it wrote
        # none: its command was `u = y_d` (then a borrowed column
        # correction), and a cross-site Throw from the feed Site keyed by
        # release-Site xy alone would have pooled with that Site's vertical
        # Throws and corrupted both. Its context now carries its own release
        # kind, `holding_start` (`_release_kind`; I-LEARN-1), so it pools
        # only with other Holding start Hops. Its possession latch is never
        # overridden: the ball is caught in the ordinary way.
        #
        # `catch_time_offset_s` != 0 (debug A/B, 2026-10-22): the catch plan
        # was deliberately shifted, so a miss may be the offset's doing, not
        # the throw's -- training the THROW learner on it would teach the
        # memory a bad throw that was not. Same no-row treatment; the report
        # and OUTCOME line still carry the observed landing and say why.
        offset_in_force = self.catch_time_offset_s != 0.0
        # The schema-v2 row (P1) is built from the context stored at
        # registration (release position and seat offset the LATEST ones).
        # A release with no context (one that could not be built for an
        # old-API Learner) writes no row and says so.
        no_ctx = pend.ctx is None
        if (not pend.shadow_landing
                and not offset_in_force and not no_ctx):
            c = pend.ctx
            exp = Experience(
                site_xy_m=c.site_xy_m, release_m=c.release_m,
                release_vel_mps=c.release_vel_mps, dwell_s=c.dwell_s,
                seat_offset_m=c.seat_offset_m, u=pend.u, y=y,
                t_abs_s=pend.t_release_s, ball_id=pend.ball_id,
                release_kind=c.release_kind, caught=bool(caught))
            self.on_experience(exp)
        if offset_in_force:
            self._report(pend, row=False, apex_m=apex_obs_m,
                         no_row_reason='catch_time_offset in force')
        elif no_ctx and not pend.shadow_landing:
            self._report(pend, row=False, apex_m=apex_obs_m,
                         no_row_reason='no learner context for this release')
        else:
            self._report(pend, row=True, apex_m=apex_obs_m)
        phase = ('' if pend.t_seat_s is None
                 else ' seat=%+.3f s vs scheduled landing'
                 % (pend.t_seat_s - float(pend.t_land_scheduled_s)))
        shadow = (' (Stop: landed on the held ball, by design; not counted)'
                  if pend.shadow_landing else '')
        hop = ' (Holding start)' if pend.entry_hop else ''
        if self._row_unverified(pend):
            caught = 'unverifiable'
            shadow = (' (the goal ended on a Stop; final Catch unverifiable, '
                      'not counted)')
        if offset_in_force:
            hop += ' (no learner row: catch_time_offset in force)'
        return ['%.3f OUTCOME %s: y=(%.4f, %.4f) m apex=%.4f m '
                'caught=%s%s%s%s'
                % (finalise_at, ball_label(pend.ball_id), y[0], y[1], y[2],
                   caught, phase, shadow, hop)]

    def _resend_splice_instant(self, idx: int, t_abs_s: float,
                               t_land_abs_s: float):
        """``(t_s, snapped, t_rel, maybe_snapped)`` — where a live re-send dispatched at
        ``t_abs_s`` for a touch-down at ``t_land_abs_s`` really splices, as
        the node will compute it (``_snap_to_release`` then the raw knot).

        ``t_rel`` is the last release instant BEFORE this catch's landing among
        the schedule's EARLIER skills (``schedule._release_instants``; for a
        handoff catch it equals ``skill.t_abs_s - skill.window_s``), or
        ``None`` when there is none.  Inside the snap band
        (``t + LEAD_S <= t_rel + n_detach*dt - dt/2``) the splice is pinned to
        the release, ``t_s = t_rel``; otherwise it is the raw
        ``t + LEAD_S``.  The module :data:`LEAD_S` is used, never
        ``skill.lead_s`` (the handoff lead is a FIRST-dispatch budget; the
        node's re-send knot is ``LEAD_S`` ahead).  The ``- dt/2`` errs toward
        "raw", whose fences are later and tighter: the executor ticks on the
        ROS clock, the wire on ``perf_counter``, so ``k_rel`` itself cannot be
        reproduced to better than dt/2.

        ``maybe_snapped`` is the same test with ``+ dt/2`` (the node MAY still
        snap).  The asymmetry is deliberate: the window fences err toward raw
        (``snapped``), but the PINNED-BUDGET decline must err toward pinned
        (``maybe_snapped``), since in the ambiguous half-knot a re-send that
        the node snaps goes out with ~0.11 s and is refused terminally.

        The schedule's release instant matches the node's ``k_rel`` only when
        that earlier release was installed; if it was refused the node splices
        raw while this models snapped, and the effect is a spurious
        PINNED-BUDGET decline or an early window, never a wrong install."""
        raw = float(t_abs_s) + LEAD_S
        t_rel = None
        for sk in self.schedule.skills[:idx]:
            for r in _release_instants(sk):
                if r < float(t_land_abs_s) and (t_rel is None or r > t_rel):
                    t_rel = float(r)
        if t_rel is None:
            return raw, False, None, False
        dt = float(hw.JB_TRAJ_KNOT_DT_S)
        edge = t_rel + uc.detach_knots() * dt
        maybe = raw <= edge + dt / 2.0
        if raw <= edge - dt / 2.0:
            return t_rel, True, t_rel, maybe
        return raw, False, t_rel, maybe

    def _resend_live_catch(self, t_abs_s: float) -> List[str]:
        """Re-aim the committed CATCH from a LATER converged fit — the step
        that makes :data:`AIM_TRACKER` worth having, because the prior the
        catch was dispatched on cannot know this throw's release slip
        (0.019-0.137 s, 2026-09-17) and the fit can.

        **Fences re-keyed on the real splice instant (P1b, 2026-10).**  The
        MIN_WINDOW and CONTACT-WINDOW fences used to measure the splice as
        ``t + skill.lead_s``.  For a handoff catch that is
        :data:`HANDOFF_LEAD_S`, which is neither where a snapped re-send
        splices (the release knot) nor what the node's raw knot uses
        (:data:`LEAD_S`); measured 2026-10-15, at 8 extra knots the old fences
        closed the window ~40 ms after a p50 first install and never after a
        slow one.  Both now take :meth:`_resend_splice_instant` ``t_s``, and a
        new NON-terminal ``PINNED-BUDGET`` pre-decline stops a snapped
        re-send with less than :data:`RESEND_PINNED_BUDGET_FLOOR_S` (the raw
        path's minimum budget, so the decline never lands on a path with less)
        to the cliff (it would be refused ``SPLICE_TOO_LATE`` and spend the catch's
        only re-aim).  After the snap band the raw path is unchanged.

        A seventh, 2026-11-29 (BUG-75): a SECOND re-aim with under
        :data:`RESEND_SECOND_MIN_WINDOW_S` left after its splice is declined
        before the solve (``SECOND-WINDOW``, non-terminal).

        The six older fences, one physical fact each (the sixth, 2026-09-20: a refused
        re-solve ends re-aiming for that catch -- see the refused branch). Two are TIMING and unchanged
        since 2026-09-12: nothing is re-sent inside :attr:`catch_freeze_s` of
        touch-down (the hand is already decelerating into the ball and a
        re-solve there is a change nothing can execute), and nothing is
        re-sent once ``now + lead_s`` leaves less than :data:`MIN_WINDOW_S`
        before touch-down (a solve there can only refuse
        ``WINDOW_TOO_SHORT``; measured 2026-09-12, ``sim/skills_gate.py``, 75
        such refusals per 8 throws at the 0.278 s transit, each a wasted
        ~25 ms solve on the orchestrator thread). Three are WORTH-IT: the
        estimate must come from the converged fit (an unfitted Kalman
        crossing is 0.06-0.20 s late and would re-aim the catch AWAY from the
        prior), it must have moved beyond :attr:`resend_pos_tol_mm` /
        :attr:`resend_t_tol_s`, and one catch may not pay more than
        :attr:`resend_max_per_catch` solves. Every fence that turns away a
        real candidate says so once, with the delta it turned away.
        """
        if self._live_catch is None or self.tracker is None:
            return []
        idx, terminal, t_last = self._live_catch
        skill = self.schedule.skills[idx]
        # THE BUMP ROUTE (I-CATCH-5, G2 2026-10-16), decided BEFORE the
        # catch_freeze_s return below: that fence (t_c - 0.25 s) belongs to
        # the re-solve path and would otherwise pre-empt the bump's own,
        # later BUMP-FREEZE (t_c - BUMP_FREEZE_LEAD_S, 0.225 s at emit
        # lead 0).  The route is taken only (a)
        # with the bump on and a bumper wired, (b) OUTSIDE the snap band
        # (`maybe_snapped` False — inside it the pinned re-solve stays, with
        # its PINNED-BUDGET decline), and (c) for a catch that CARRIES a
        # throw.  (c) is the BUMP-NO-CARRY decision: the attempt's last
        # catch carries no release, so the bump (which retargets the carried
        # release) has nothing to retarget, while a plain-catch re-solve is
        # the easier problem (the 87 refusals of 2026-10-16 were all
        # catch-with-throw) and a refused one costs nothing further — no
        # later catch depends on it.  So it keeps today's raw path.
        if (self.catch_bump_enabled and self.bumper is not None
                and terminal.then_throw is not None):
            _t_s, _sn, _t_rel, maybe = self._resend_splice_instant(
                idx, t_abs_s, float(terminal.t_land_s))
            if not maybe:
                if t_abs_s - t_last < self.resend_min_interval_s:
                    return []
                return self._bump_live_catch(t_abs_s)
        if t_abs_s >= float(terminal.t_land_s) - self.catch_freeze_s:
            self._live_catch = None
            return []
        if t_abs_s - t_last < self.resend_min_interval_s:
            return []
        t_s, snapped, t_rel, _maybe = self._resend_splice_instant(
            idx, t_abs_s, float(terminal.t_land_s))
        if float(terminal.t_land_s) - t_s < MIN_WINDOW_S - 1e-12:
            self._live_catch = None
            return []
        landing = self._tracked_landing(idx, skill)
        if landing is None:
            return []
        # The "moved" test is against the CLAMPED landing, not the tracker's
        # raw one: a fit that only asks for a lateral move the catch may not
        # take (:meth:`_clamp_lateral_to_schedule`) has not moved the catch
        # at all, and must not spend a re-send fence-checking a move that
        # never reaches the platform (2026-09-18).  Where the clamp BIT, the
        # Fit's unclamped demand decides noise vs real instead, so a clamp
        # that shrinks a real move to within the tolerance does not discard
        # it (:meth:`_reaim_moved_enough`, 2026-11-28).
        clamped = self._clamp_lateral_to_schedule(idx, skill, landing)
        clamp_lines = self._pending_notes
        self._pending_notes = []
        delta_mm = np.asarray(clamped.pos_mm, dtype=float) - terminal.landing_mm
        moved_mm = float(np.max(np.abs(delta_mm)))
        moved_s = float(clamped.t_land_abs_s) - float(terminal.t_land_s)
        # Observability only (BUG-75): the ask's signed Robot-frame xy, new
        # landing minus the installed one, appended to every RESEND* line.
        dir_xy = (float(delta_mm[0]), float(delta_mm[1]))
        if not landing.from_fit:
            return clamp_lines + self._resend_declined(
                t_abs_s, idx, 'NO-CONVERGED-FIT', moved_mm, moved_s, dir_xy)
        # Judged on the clamped move AND, where the clamp bit, on the Fit's
        # unclamped demand (:meth:`_reaim_moved_enough`, 2026-11-28).
        if (not self._reaim_moved_enough(idx, skill, landing, clamped,
                                         terminal.landing_mm)
                and abs(moved_s) <= self.resend_t_tol_s):
            return clamp_lines + self._resend_declined(
                t_abs_s, idx, 'WITHIN-TOLERANCE', moved_mm, moved_s, dir_xy)
        if self._resend_counts.get(idx, 0) >= self.resend_max_per_catch:
            return clamp_lines + self._resend_declined(
                t_abs_s, idx, 'CAP-SPENT', moved_mm, moved_s, dir_xy)
        # DECLINE BEFORE THE SOLVE (plan § 0 carry-in, R4 2026-09-23): the
        # splice this re-send would open at (its dispatch, `t_abs_s`, plus
        # this skill's own lead) must land BEFORE the cup-contact window
        # starts, `clamped.t_land_abs_s - CUP_CONTACT_WINDOW_LEAD_S` — a
        # splice that opens inside the contact window hands the QP a
        # re-solve with no runway left to reach the `CUP_CONTACT_ACC` floor
        # from whatever state the re-aim seeds, so the solve can only refuse
        # it (see :data:`CUP_CONTACT_WINDOW_LEAD_S`).
        t_s, snapped, t_rel, maybe_snapped = self._resend_splice_instant(
            idx, t_abs_s, float(clamped.t_land_abs_s))
        if t_s >= float(clamped.t_land_abs_s) - CUP_CONTACT_WINDOW_LEAD_S:
            return clamp_lines + self._resend_declined(
                t_abs_s, idx, 'CONTACT-WINDOW', moved_mm, moved_s, dir_xy)
        # SECOND-WINDOW (non-terminal, BUG-75): a re-aim asked after one was
        # already installed for this catch, with under
        # RESEND_SECOND_MIN_WINDOW_S between its splice and the touch-down,
        # was refused 228 times in 246 in the 2026-11 logs.  Decline it
        # before the solve; the Hand stays on the installed re-aim, as it
        # does after a refusal.  No cap count, no installer call.
        if (self._resend_counts.get(idx, 0) >= 1
                and float(clamped.t_land_abs_s) - t_s
                < RESEND_SECOND_MIN_WINDOW_S - 1e-12):
            return clamp_lines + self._resend_declined(
                t_abs_s, idx, 'SECOND-WINDOW', moved_mm, moved_s, dir_xy)
        # PINNED-BUDGET (non-terminal): a SNAPPED re-send splices at the
        # release knot, so its solve budget is the time left to the cliff
        # (the last instant an install still beats the wire to that knot),
        # not the free-standing 150 ms.  Below the raw path's minimum budget
        # (RESEND_PINNED_BUDGET_FLOOR_S) it would be refused SPLICE_TOO_LATE
        # and that refusal ends re-aiming; declining costs nothing — no cap
        # count, `_live_catch` kept, the raw path after the snap band is
        # still open.  Tested on `maybe_snapped` (the half-knot the node may
        # still snap in), the window fences above on `snapped`.
        if maybe_snapped:
            cliff_est = (float(t_rel)
                         - WIRE_READ_KNOTS * float(hw.JB_TRAJ_KNOT_DT_S)
                         - float(hw.JB_TRAJ_KNOT_DT_S) / 2.0)
            if cliff_est - t_abs_s < RESEND_PINNED_BUDGET_FLOOR_S - 1e-12:
                return clamp_lines + self._resend_declined(
                    t_abs_s, idx, 'PINNED-BUDGET', moved_mm, moved_s, dir_xy)
        saved = (self._carried_release_mm.get(idx),
                 self._carried_catch_xy_mm.get(idx))
        new_terminal = self._catch_terminal(idx, skill, landing)
        clamp_lines += self._pending_notes
        self._pending_notes = []
        res = self.installer(skill.kind, new_terminal, t_abs_s,
                             ball_id=skill.ball_id)
        self.results.append((idx, skill, res))
        if res.accepted:
            self.installed_rest_mm[len(self.results) - 1] = np.asarray(
                new_terminal.rest_site_mm, dtype=float).copy()
        self._resend_counts[idx] = self._resend_counts.get(idx, 0) + 1
        if not res.accepted:
            # The installed plan still flies the earlier release (BUG-81).
            self._restore_release_record(idx, saved)
            # The committed catch stands — a refused RE-aim is strictly better
            # than no catch, so the attempt continues. And it is TERMINAL for
            # this catch (2026-09-20): a re-solve refused on a limit only gets
            # worse as the dive tightens toward touch-down — on 2026-09-18
            # 16:16, 18 of 21 timing-only re-sends were refused LIMIT_JERK,
            # most the SECOND refusal for the same catch, each a 40-130 ms
            # solve on the orchestrator thread. The next fitted estimate is
            # not asked again.
            self._live_catch = None
            self._note_reaim_refused(idx, res.code)
            return clamp_lines + [
                    '%.3f RESEND-REFUSED %s at skill %d: the fit moved the '
                    'landing %.1f mm / %+.3f s — %s; no further re-aim for '
                    'this catch%s' % (t_abs_s, res.code, idx, moved_mm, moved_s,
                                      res.message, _reaim_dir_suffix(dir_xy))]
        self._live_catch = (idx, new_terminal, t_abs_s)
        self._committed_catch = (idx, new_terminal)
        self._refresh_pending_release(idx)
        self._note_catch_aim(skill.ball_id, idx,
                             _event_abs_s(CATCH, new_terminal), reaim=True)
        return clamp_lines + [
                '%.3f RESEND skill %d: the fit moved the landing %.1f mm / '
                '%+.3f s (re-aim %d of %d) — %s%s'
                % (t_abs_s, idx, moved_mm, moved_s, self._resend_counts[idx],
                   self.resend_max_per_catch, res.message,
                   _reaim_dir_suffix(dir_xy))]

    def upgrade_live_catch(self, t_abs_s: float, point_throw, *,
                           min_lead_s: float) -> 'CatchUpgrade':
        """I-EXCH-4: upgrade the STREAMING plain CATCH to the joined exchange
        Segment (the same Landing, now carrying ``point_throw``) by ONE splice
        install whose own plan is the admissibility verdict
        (``CatchTerminal.require_margin``: margin >= 0 of the plan that
        installs, I-ADMIT-1's margin, refused :data:`MARGIN` otherwise).

        **One control cycle** (dt 25 ms, written before the code).  Before:
        the plain Catch's record streams -- its approach from rest toward the
        touch-down already committed on the wire.  At ``t_abs_s`` (the tick
        after its install was accepted, lead >= ``min_lead_s``) this method
        asks the emitter for the joined CATCH.  The emitter splices at the
        first knot ``k_s`` >= ``t + LEAD_S`` (9 knots, 0.225 s: 3 of wire read
        + 6 of solve budget), seeded by the streaming plan's own state at
        ``k_s`` (I-PLAN splice continuity, ``uc.splice_at``: knots <= ``k_s``
        bit for bit), plans the remaining STEADY window to the SAME touch-down
        plus the carried release and the SETTLE tail to rest at W, gates it,
        and refuses it unless that very plan has margin >= 0; a solve that
        outruns the budget is refused ``SPLICE_TOO_LATE`` at the wire fence.
        While it solves, and after ANY refusal, the emitter keeps streaming
        the plain Catch unchanged (``trajectory_node._reject_segment``: no
        record, stream or warm-start change): the Hand keeps its plain
        catch stroke and the lob falls back to the stand-still MAGAZINE
        Throw back on a CAUGHT verdict.  Accepted: from ``k_s`` on the Hand
        follows the joined stroke (catch, ``joined_dwell_s`` hold, release,
        tail); the Braking knot and touch-down rules are the CATCH's own,
        planned on the remaining window.

        Declined BEFORE the solve (no installer call, nothing changed, final
        for the lob -- each only gets later): no accepted CATCH streaming
        (:data:`UPGRADE_NO_CATCH`), the lead under ``min_lead_s``
        (:data:`UPGRADE_LEAD`: human_catch's re-aim floor, 0.43 s -- a splice
        later than the latest safe splice is declined, never forced), the
        splice inside :data:`MIN_WINDOW_S` of the touch-down
        (:data:`UPGRADE_MIN_WINDOW`) or inside the cup-contact window
        (:data:`UPGRADE_CONTACT_WINDOW`, I-CATCH-4's fence).  A refused
        install restores the carried-release record (BUG-81) and appends
        nothing to :attr:`results`; an accepted one swaps the skill (with
        ``point_throw``) into :attr:`schedule`, re-arms the MISSED_CATCH
        window's close at the release and is recorded in
        :attr:`upgrade_rows` (not a re-aim).  Later re-aims re-solve the
        joined window as the Columns re-send does (I-EXCH-2), unchanged."""
        t_abs_s = float(t_abs_s)
        if self._committed_catch is None or self.attempt_ended:
            return CatchUpgrade(False, UPGRADE_NO_CATCH,
                                'no accepted CATCH is streaming', math.nan,
                                math.nan)
        idx, terminal = self._committed_catch
        skill = self.schedule.skills[idx]
        t_land = float(terminal.t_land_s)
        lead = t_land - t_abs_s
        if skill.point_throw is not None or skill.then_throw is not None:
            return CatchUpgrade(False, UPGRADE_NO_CATCH,
                                'the streaming CATCH already carries a Throw',
                                math.nan, lead)
        if lead < float(min_lead_s) - 1e-12:
            return CatchUpgrade(False, UPGRADE_LEAD,
                                'lead %.3f s is under the %.3f s floor'
                                % (lead, float(min_lead_s)), math.nan, lead)
        t_s, _sn, _tr, _m = self._resend_splice_instant(idx, t_abs_s, t_land)
        if t_land - t_s < MIN_WINDOW_S - 1e-12:
            return CatchUpgrade(False, UPGRADE_MIN_WINDOW,
                                'the splice at %.3f s leaves %.3f s to the '
                                'touch-down' % (t_s, t_land - t_s), math.nan,
                                lead)
        if t_s >= t_land - CUP_CONTACT_WINDOW_LEAD_S:
            return CatchUpgrade(False, UPGRADE_CONTACT_WINDOW,
                                'the splice at %.3f s is inside the cup-'
                                'contact window' % (t_s,), math.nan, lead)
        new_skill = dataclasses.replace(skill, point_throw=point_throw)
        landing = Landing(pos_mm=np.asarray(terminal.landing_mm, dtype=float),
                          vel_mm_s=np.asarray(terminal.landing_vel_mm_s,
                                              dtype=float),
                          t_land_abs_s=t_land)
        saved = (self._carried_release_mm.get(idx),
                 self._carried_catch_xy_mm.get(idx))
        new_terminal = dataclasses.replace(
            self._catch_terminal(idx, new_skill, landing), require_margin=True)
        res = self.installer(CATCH, new_terminal, t_abs_s,
                             ball_id=skill.ball_id)
        if not res.accepted:
            self._restore_release_record(idx, saved)
            return CatchUpgrade(False, str(res.code), str(res.message),
                                float(getattr(res, 'margin', math.nan)), lead,
                                result=res, terminal=new_terminal)
        skills = list(self.schedule.skills)
        skills[idx] = new_skill
        self.schedule = dataclasses.replace(self.schedule,
                                            skills=tuple(skills))
        self.results.append((idx, new_skill, res))
        self.upgrade_rows.add(len(self.results) - 1)
        self.installed_rest_mm[len(self.results) - 1] = np.asarray(
            new_terminal.rest_site_mm, dtype=float).copy()
        self._committed_catch = (idx, new_terminal)
        if self._live_catch is not None and self._live_catch[0] == idx:
            self._live_catch = (idx, new_terminal, self._live_catch[2])
        self._rearm_catch_close(idx, new_skill, t_land)
        return CatchUpgrade(True, str(res.code), str(res.message),
                            float(getattr(res, 'margin', math.nan)), lead,
                            result=res, terminal=new_terminal)

    def _rearm_catch_close(self, idx: int, skill: Skill,
                           t_land_abs_s: float) -> None:
        """The joined upgrade moved CATCH ``idx``'s MISSED_CATCH close from
        the landing to the carried release (:meth:`_register_catch`'s own
        rule, applied to the upgraded skill); the row keeps its evidence."""
        n = len(self._pending_catches)
        self._register_catch(idx, skill, float(t_land_abs_s))
        added = self._pending_catches[n:]
        del self._pending_catches[n:]
        old = [p for p in self._pending_catches if p.catch_idx == idx]
        if old and added:
            old[0].t_close_s = added[0].t_close_s
        elif added:
            self._pending_catches.extend(added)

    def _resend_declined(self, t_abs_s: float, idx: int, reason: str,
                         moved_mm: float, moved_s: float,
                         dir_xy: Optional[Tuple[float, float]] = None
                         ) -> List[str]:
        """One line per ``(catch, reason)`` — the tracker answers on every
        tick, so an unconditional line would repeat the same sentence at the
        re-send cadence (~40 Hz worth, gated only by
        :attr:`resend_min_interval_s`) and bury the dispatch lines the
        operator reads. Once is enough to answer "why was the committed catch
        not refined", and the delta says how much was left on the table."""
        key = (idx, reason)
        if key in self._resend_notes:
            return []
        self._resend_notes.add(key)
        return ['%.3f RESEND-SKIPPED %s skill %d: the tracker landing is '
                '%.1f mm / %+.3f s from the committed aim%s'
                % (t_abs_s, reason, idx, moved_mm, moved_s,
                   _reaim_dir_suffix(dir_xy))]


    # ── late catch re-aim BUMP (I-CATCH-5; pure layer, G1 2026-10-16) ──────

    def catch_bump(self, plan: CyclePlan, meta: uc.CycleMeta, t0_s: float,
                   t_abs_s: float, limits, geom,
                   landing: Optional[Landing] = None,
                   next_catch_gate: Optional['bmp.NextCatchGate'] = None
                   ) -> 'CatchBumpDecision':
        """Decide and compute a post-band re-aim of the LIVE catch as a bump on
        the installed record ``(plan, meta, t0_s)`` dispatched at ``t_abs_s``
        — WITHOUT mutating the executor (:meth:`commit_catch_bump` does).

        Fences (plan § 2): the per-pattern switch (:attr:`catch_bump_enabled`),
        NO-CONVERGED-FIT, the lateral clamp (Δ is the CLAMPED landing's xy
        minus the committed one), WITHIN-TOLERANCE on |Δ| (xy only: a timing
        move is absorbed by the 0.050 s pre-hold; a clamp-bitten axis is
        judged on the unclamped demand, :meth:`_reaim_moved_enough`),
        CAP-SPENT (accepted re-aims
        only), BUMP-FREEZE (terminal, past ``t_c - BUMP_FREEZE_LEAD_S`` =
        0.225 s at emit lead 0; it replaces CONTACT-WINDOW, MIN_WINDOW and
        :attr:`catch_freeze_s` on this path), and the BUMP-WINDOW retry rule (a
        gate-refused Δ is retried only once it has shrunk by
        :attr:`resend_pos_tol_mm`).  PINNED-BUDGET stays the snapped path's.
        ``k_wire`` comes from ``t_abs_s`` exactly as the node computes it.

        This form applies over a record the CALLER holds (tests, probes); the
        live path is :meth:`_bump_live_catch`, which applies through
        :attr:`bumper`.  Both run the same fences (:meth:`_catch_bump_decide`).
        ``next_catch_gate`` is I-CATCH-7's (:func:`bump.bump_with_next_catch_gate`).
        """
        def apply(_idx, _ball_id, delta, t_c_abs, t_dispatch):
            return bmp.bump_record(plan, meta, t0_s, t_dispatch, delta, t_c_abs,
                                   limits, geom, next_catch_gate=next_catch_gate)[0]
        return self._catch_bump_decide(t_abs_s, apply, landing)

    def _bump_live_catch(self, t_abs_s: float) -> List[str]:
        """The live bump: fences, then :attr:`bumper`, then commit.  One
        decision per call; the lines are ``BUMP skill N: ...`` or (once per
        catch and code) ``BUMP-DECLINED <code> skill N: ...``."""
        # Not appended to :attr:`results` (its consumers read InstallResult
        # fields); the BUMP / BUMP-DECLINED lines are the record.
        decision = self._catch_bump_decide(t_abs_s, self.bumper, None)
        return self.commit_catch_bump(decision, t_abs_s)

    def _catch_bump_decide(self, t_abs_s: float, apply,
                           landing: Optional[Landing]) -> 'CatchBumpDecision':
        """The fences of :meth:`catch_bump`; ``apply(idx, ball_id, delta,
        t_catch_abs_s, t_dispatch_s) -> BumpResult`` is called only once
        every fence has passed."""
        def out(reason, terminal=False, result=None, delta=None, moved_mm=0.0,
                moved_s=0.0, release_mm=None, landing_xy=None):
            notes, self._pending_notes = self._pending_notes, []
            return CatchBumpDecision(
                idx=idx, reason=reason, terminal=terminal, result=result,
                delta_xy_mm=np.zeros(2) if delta is None else delta,
                moved_mm=moved_mm, moved_s=moved_s, release_mm=release_mm,
                landing_xy_mm=landing_xy, notes=tuple(notes))
        idx = -1
        if self._live_catch is None:
            return out('NO-LIVE-CATCH')
        idx, terminal, _t_last = self._live_catch
        if not self.catch_bump_enabled:
            return out('BUMP-OFF')
        skill = self.schedule.skills[idx]
        if _is_carried(skill):
            # The release is pinned at the release site (owner): b(t_rel)
            # would move it. bump_enabled_for('oval_1ball') is already False;
            # this is the terminal fence if a caller enables it anyway.
            return out('BUMP-CARRIED', terminal=True)
        if landing is None:
            landing = self._tracked_landing(idx, skill)
        if landing is None:
            return out('NO-LANDING')
        if not landing.from_fit:
            return out('NO-CONVERGED-FIT')
        clamped = self._clamp_lateral_to_schedule(idx, skill, landing)
        delta = (np.asarray(clamped.pos_mm, dtype=float)[:2]
                 - np.asarray(terminal.landing_mm, dtype=float)[:2])
        moved_mm = float(np.max(np.abs(delta)))
        moved_s = float(clamped.t_land_abs_s) - float(terminal.t_land_s)
        kw = dict(delta=delta, moved_mm=moved_mm, moved_s=moved_s)
        if not self._reaim_moved_enough(
                idx, skill, landing, clamped,
                np.asarray(terminal.landing_mm, dtype=float)[:2]):
            return out('WITHIN-TOLERANCE', **kw)
        if self._resend_counts.get(idx, 0) >= self.resend_max_per_catch:
            return out('CAP-SPENT', **kw)
        t_c_abs = float(terminal.t_land_s)
        if t_abs_s > t_c_abs - bmp.BUMP_FREEZE_LEAD_S + 1e-12:
            return out(bmp.BUMP_FREEZE, terminal=True, **kw)
        last = self._bump_refused_mm.get(idx)
        d_norm = float(np.hypot(delta[0], delta[1]))
        if last is not None and d_norm > last - self.resend_pos_tol_mm:
            return out('BUMP-WINDOW', **kw)
        res = apply(idx, skill.ball_id, delta, t_c_abs, t_abs_s)
        if not res.accepted:
            # Terminal codes, the non-gate retries and I-CATCH-7's next-catch
            # decline pass through by name; a gate refusal (LIMIT_*, ...) is
            # BUMP-WINDOW (shrink-retry rule).
            reason = res.code if (res.terminal or res.code in (
                bmp.BUMP_LAUNCH, bmp.BUMP_NEXT_CATCH)
                or res.code in bmp.BUMP_RETRY_CODES) else 'BUMP-WINDOW'
            return out(reason, terminal=res.terminal, result=res, **kw)
        base = self._carried_release_mm.get(idx)
        release_mm = None
        if base is not None:
            release_mm = np.asarray(base, dtype=float) + np.array(
                [res.release_offset_xy_mm[0], res.release_offset_xy_mm[1], 0.0])
        landing_xy = np.asarray(clamped.pos_mm, dtype=float)[:2]
        if res.shrink_steps:
            # I-CATCH-7 shrank the bump: the plan now catches at the committed
            # landing + the APPLIED Δ, not at the tracker's clamped landing.
            landing_xy = (np.asarray(terminal.landing_mm, dtype=float)[:2]
                          + np.asarray(res.delta_xy_mm, dtype=float))
        return out('OK', result=res, release_mm=release_mm,
                   landing_xy=landing_xy, **kw)

    def commit_catch_bump(self, decision: 'CatchBumpDecision',
                          t_abs_s: float) -> List[str]:
        """Apply a :meth:`catch_bump` decision AFTER the node installed (or
        refused) it: an accepted bump spends one re-aim, records the REALISED
        release (caught xy + ``b(t_rel)``, never + Δ) in
        :attr:`_carried_release_mm` — so the learner row's ``x[2:4]``
        (:meth:`_seat_offset_m`) carries the release that actually happens
        — and moves the live terminal's landing/release xy; a BUMP-WINDOW
        remembers |Δ| for the retry rule; a terminal decline ends re-aiming."""
        idx = decision.idx
        lines = list(decision.notes)
        if decision.reason == 'OK':
            _i, terminal, _t = self._live_catch
            self._resend_counts[idx] = self._resend_counts.get(idx, 0) + 1
            self._bump_refused_mm.pop(idx, None)
            landing_mm = np.asarray(terminal.landing_mm, dtype=float).copy()
            landing_mm[:2] = decision.landing_xy_mm
            tt = terminal.then_throw
            if decision.release_mm is not None:
                self._carried_release_mm[idx] = decision.release_mm
                self._refresh_pending_release(idx)
                if tt is not None:
                    tt = dataclasses.replace(tt, site_mm=decision.release_mm)
            new_terminal = dataclasses.replace(terminal, landing_mm=landing_mm,
                                               then_throw=tt)
            self._live_catch = (idx, new_terminal, t_abs_s)
            self._note_catch_aim(self.schedule.skills[idx].ball_id, idx,
                                 float(new_terminal.t_land_s), reaim=True)
            r = decision.result
            b_rel = np.asarray(r.release_offset_xy_mm, dtype=float)
            v_b = np.asarray(r.launch_bias_xy_mm_s, dtype=float)
            return lines + ['%.3f BUMP skill %d: the fit moved the landing '
                            '%.1f mm / %+.3f s (re-aim %d of %d), installed '
                            'b(t_rel) %.1f mm, v_b %.1f mm/s — %s'
                            % (t_abs_s, idx, decision.moved_mm, decision.moved_s,
                               self._resend_counts[idx],
                               self.resend_max_per_catch,
                               float(np.hypot(b_rel[0], b_rel[1])),
                               float(np.hypot(v_b[0], v_b[1])), r.message)]
        if decision.reason in ('NO-LIVE-CATCH', 'BUMP-OFF', 'NO-LANDING'):
            return lines
        if decision.terminal:
            self._live_catch = None
            if decision.result is not None:
                self._note_reaim_refused(idx, decision.reason)
        elif (decision.reason in ('BUMP-WINDOW', bmp.BUMP_LAUNCH,
                                  bmp.BUMP_NEXT_CATCH)
              and decision.result is not None):
            # BUMP-LAUNCH joins the shrink rule: |v_b| is linear in delta at
            # fixed timing, so the same delta can only be refused again.
            # BUMP-NEXT-CATCH too: its ladder already tried delta down to /8.
            self._bump_refused_mm[idx] = float(np.hypot(*decision.delta_xy_mm))
        key = (idx, 'BUMP:' + decision.reason)
        if key in self._resend_notes:
            return lines
        self._resend_notes.add(key)
        detail = ('' if decision.result is None
                  else ' — %s' % (decision.result.message,))
        return lines + ['%.3f BUMP-DECLINED %s skill %d: the tracker landing is '
                        '%.1f mm / %+.3f s from the committed aim%s%s'
                        % (t_abs_s, decision.reason, idx, decision.moved_mm,
                           decision.moved_s,
                           '; no further re-aim for this catch'
                           if decision.terminal else '', detail)]


def _reaim_dir_suffix(dir_xy: Optional[Tuple[float, float]]) -> str:
    """`` dx=+12.3 dy=-4.5`` (mm, Robot frame, new landing minus the installed
    one), appended at the END of a RESEND line so every older parser regex
    still matches; empty when no direction is given."""
    if dir_xy is None:
        return ''
    return ' dx=%+.1f dy=%+.1f' % (dir_xy[0], dir_xy[1])


@dataclasses.dataclass(frozen=True)
class CatchBumpDecision:
    """:meth:`SkillExecutor.catch_bump`'s answer — what G2's node request
    carries back.  ``reason`` is ``'OK'`` or the fence / gate code;
    ``release_mm`` is the realised release position on accept."""

    idx: int
    reason: str
    terminal: bool
    result: Optional[bmp.BumpResult]
    delta_xy_mm: np.ndarray
    moved_mm: float
    moved_s: float
    release_mm: Optional[np.ndarray] = None
    landing_xy_mm: Optional[np.ndarray] = None
    notes: Tuple[str, ...] = ()


# ─────────────────────────────────────────────────────────────────────────────
# R5: the Ball-Butler-fed columns start — pre-throw feasibility
# ─────────────────────────────────────────────────────────────────────────────

def _rest_state_at(cup_mm) -> uc.CycleState:
    """A plan seed at rest with the cup at ``cup_mm`` — identical
    construction to ``motion/skills/nominate.py::rest_state``,
    ``tests/motion/test_skills_executor.py::_rest_state`` and
    ``tests/motion/test_skills_segments.py::_rest_state`` (one physical
    fact, several private copies by standing convention rather than a
    shared helper module, since ``motion/`` has no "test/tool utilities"
    module to hang one off without a new dependency edge nothing else
    needs)."""
    rcfg = cr.RealizeConfig()
    cup_mm = np.asarray(cup_mm, dtype=float).reshape(3)
    slider_mm = float(cup_mm[2]) - rcfg.cup_z_base_mm
    rev = (slider_mm - rcfg.slider_rev_zero_mm) / 1000.0 * cr.HAND_REV_PER_M
    pose = np.array([cup_mm[0], cup_mm[1], rcfg.active_z_mm, 0.0, 0.0, 0.0])
    return uc.CycleState.at_rest(pose, rev, rcfg)


def _never_install(*_args, **_kwargs):
    """The installer a throwaway :class:`SkillExecutor` is built with for
    :func:`plan_columns_first_cycle` — never called, because the check only
    ever reaches into the executor's terminal builders
    (:meth:`SkillExecutor._throw_terminal` / :meth:`SkillExecutor.
    _catch_terminal`), never :meth:`SkillExecutor.tick` or :meth:`SkillExecutor.
    _dispatch`. Raises loudly rather than silently returning a fake
    ``InstallResult`` if that assumption is ever wrong."""
    raise AssertionError(
        'plan_columns_first_cycle: the throwaway SkillExecutor dispatched a '
        'real install -- it must only ever use the terminal builders')


def plan_columns_first_cycle(schedule: Schedule, limits, *,
                             geom=None,
                             cfg: Optional[SegmentConfig] = None
                             ) -> Optional[str]:
    """Pre-throw feasibility check for a Ball-Butler-fed columns start (R5,
    2026-09-30, ``plans/archived/two-ball-skill-stack.md`` § R5 "carried from
    R4" / the R5 day-1 announcement gap).

    ``schedule`` is a ``schedule.compile_columns(pattern, feed=...)`` result
    (:func:`~jugglebot.motion.skills.schedule.compile_columns`'s ``feed``
    branch — its very first two skills are ball A's launch THROW from rest
    at its own site, and the CATCH-with-throw of ball B carrying
    ``landing_prior=feed``). This plans BOTH, offline and exactly as the
    real :class:`SkillExecutor` would build and dispatch them, and returns
    ``None`` when both plan or a refusal string — the limit code and the
    measured numbers, from whichever fails first — when either does not.
    The LIVE terminal additionally crosses the ``InstallSegment`` wire
    (``skill_node._installer`` -> ``trajectory_node.
    _segment_terminal_from_request``), which this offline, in-process check
    does not exercise — ``tests/ros/test_install_segment.py``'s wire-map
    contract test is what guards that every terminal field actually reaches
    that wire (2026-10-02: ``receive_tilt`` did not, and this function's own
    PASS was the reason that sitting's refusal was not caught sooner).

    **Why this check exists.** ``compile_columns`` accepting a schedule only
    means the SCHEDULE's timing is consistent (a positive transit, no
    overlapping windows, the field-level ``ValueError``s on ``Skill``/
    ``CycleGoals``) — nothing about that compile actually solves the QP the
    schedule's first two skills need, and the feed catch has a real,
    measured cliff (scratchpad ``level_pinned_feed_report.md`` § 3, run
    2026-09-30, mechanism reconfirmed against THIS function 2026-09-30):
    with the touch-down attitude pinned level (``Skill.receive_tilt`` — the
    R5 fix that makes a BB arrival 11.9° off vertical fit the transit +
    dwell window AT ALL, replacing a refusal at 122% of the leg-velocity
    cap with a plan that has ~5-30 points of margin on every channel), a
    landing displaced far enough from the nominal feed point IN THE
    DIRECTION THAT EXTENDS the platform's required transit (away from ball
    A's own release site) refuses ``LIMIT_VEL`` — every other direction
    (toward ball A's site, or lateral) stays comfortably feasible.
    **The report's own scan found the cliff at +20 mm (hand-built
    terminals, release pinned to the site); reprobed THROUGH this
    function (``probe_feed_check.py``, scratchpad, 2026-09-30) the cliff
    sits further out, +30 mm (LIMIT_VEL at 108% of cap; 0 through +20 mm
    all plan clean) — because :meth:`SkillExecutor._catch_terminal`'s
    2026-09-28 "the release rides the CAUGHT xy, not the site" rule (its
    own docstring) removes a return-to-centre move the +20 mm case no
    longer has to make within the dwell.** Either way the margin at the
    nominal site is thin enough, and Ball Butler's real aim scatter
    (+/-8 mm after its volley re-fit, up to 27 mm biased before it) is
    close enough to the (now +30 mm) cliff, that whether a real feed catch
    clears the level program depends on which side of the nominal site the
    ball actually lands — calling this BEFORE the compiled schedule's
    executor is swapped in (``skill_node.py``'s ``_install_columns_
    schedule``) turns a doomed cycle into a same-tick refusal instead of
    stranding ball A in the air under a feed catch that cannot be planned.

    **How the terminals are built.** Through a THROWAWAY
    :class:`SkillExecutor` bound to ``schedule`` with a never-called
    installer (:func:`_never_install`) and no ``learner``/
    ``lateral_authority_m`` — at a first dispatch with none of those
    configured, :meth:`SkillExecutor._command_u` is the identity prior
    (``u = y_d`` exactly), which is what a live dispatch ALSO uses for
    every release until a learner is wired in (``SkillExecutor.__init__``'s
    own docstring, R2's behaviour) — so this reuses
    :meth:`SkillExecutor._throw_terminal` / :meth:`SkillExecutor.
    _catch_terminal` (the caught-xy carried release, the ``receive_tilt``
    pass-through) rather than re-deriving a terminal shape here that could
    silently drift from what a real dispatch builds. Both terminal builders
    hand back the ABSOLUTE (wall-clock) event time (``Skill.t_abs_s`` /
    ``ThenThrow.t_release_abs_s`` — the schedule's own clock, ``_event_abs_s``'s
    docstring), which :func:`sg.plan_segment` may not consume directly (its
    terminals speak the SEGMENT clock, seed-to-event); :func:`install_segment`
    is the one place that gap is closed today (:func:`_terminal_on_segment_clock`
    at its real fresh-origin/splice ``t_origin``), so this offline check closes
    it the same way, at the ``t_origin`` a FRESH plan of each skill implies —
    ``skill.t_abs_s - skill.window_s`` (no dispatch jitter, no splice: a fresh
    plan of ball A's own launch or the feed catch alone, exactly what
    ``schedule.compile_columns`` sized ``window_s`` to fit; the R5 probe this
    unit was built against, ``probe_bbfed_columns.py``, hand-builds this same
    relative time via ``pattern.launch_s`` / ``TAU`` / ``TAU + DWELL``, and
    MEASURED that skipping this conversion changes the verdict: the raw
    absolute time treats a THROW as a several-SECOND launch and its release
    STATE feeds the feed catch a materially different seed — undisplaced went
    from feasible to a false ``LIMIT_VEL`` refusal 3.9% over cap). Ball A's
    THROW seeds from rest at its own site (:func:`_rest_state_at`); the feed
    CATCH seeds from the THROW segment's own :attr:`Segment.release_state` —
    the one release seed a chained plan may use (the field's own docstring) —
    and is aimed at ``feed_skill.landing_prior`` directly (exactly what
    :meth:`SkillExecutor._predicted_landing` returns for a
    ``landing_prior``-carrying catch before any tracker fit exists, i.e.
    at this announcement's first dispatch).

    ``geom``/``cfg`` default to a fresh ``StewartGeometry()`` /
    ``SegmentConfig()`` when not given — the production call site
    (``skill_node.py``) has neither lying around, since every other segment
    on this node is solved by ``trajectory_node`` over the
    ``InstallSegment`` service, not locally; a test passes its own
    module-scoped fixtures instead of rebuilding the geometry table per
    case. Measured wall time (scratchpad, 2026-09-30, this module's R5
    operating point, ``OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1``): see
    ``handoff_feed_check.md`` — well inside the ~2.7 s an announcement
    arrives ahead of ``t0``.
    """
    geom = StewartGeometry() if geom is None else geom
    cfg = SegmentConfig() if cfg is None else cfg

    throw_idx, throw_skill = next(
        ((i, s) for i, s in enumerate(schedule.skills) if s.kind == THROW),
        (None, None))
    feed_idx, feed_skill = next(
        ((i, s) for i, s in enumerate(schedule.skills)
         if s.landing_prior is not None), (None, None))
    if throw_skill is None or feed_skill is None:
        raise ValueError(
            'plan_columns_first_cycle needs a compile_columns(feed=...) '
            'schedule -- a THROW skill and a CATCH carrying landing_prior '
            'are both required, got kinds %r'
            % ([s.kind for s in schedule.skills],))

    dry = SkillExecutor(schedule, _never_install)

    seed = _rest_state_at(throw_skill.site.rest_site_mm())
    throw_terminal = dry._throw_terminal(throw_idx, throw_skill)
    throw_origin_s = float(throw_skill.t_abs_s) - float(throw_skill.window_s)
    throw_terminal = _terminal_on_segment_clock(THROW, throw_terminal,
                                                throw_origin_s)
    try:
        seg1 = sg.plan_segment(THROW, seed, throw_terminal, cfg, limits, geom)
    except uc.CycleInfeasible as exc:
        return ('%s THROW (site %s, from rest) refused: %s'
                % (ball_label(throw_skill.ball_id), throw_skill.site.name,
                   exc))

    lp = feed_skill.landing_prior
    landing = Landing(pos_mm=lp.pos_mm, vel_mm_s=lp.vel_mm_s,
                      t_land_abs_s=lp.t_land_abs_s)
    catch_terminal = dry._catch_terminal(feed_idx, feed_skill, landing)
    catch_origin_s = float(feed_skill.t_abs_s) - float(feed_skill.window_s)
    catch_terminal = _terminal_on_segment_clock(CATCH, catch_terminal,
                                                catch_origin_s)
    try:
        sg.plan_segment(CATCH, seg1.release_state, catch_terminal, cfg,
                        limits, geom)
    except uc.CycleInfeasible as exc:
        return ('feed CATCH (site %s, %s) refused: %s'
                % (feed_skill.site.name, ball_label(feed_skill.ball_id), exc))
    return None
