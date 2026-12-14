"""The ``human_catch`` Pattern's policy: when to plan a Catch for a human Throw,
where the Platform waits, and what ends the Attempt (PWAY-11 P2, U4;
``design-human-catch.md`` sections 2.2-2.3).

PURE: no ROS, no clock of its own (every instant is passed in), no executor and
no planner.  The node glue (``skill_node._run_human_catch`` / ``_on_human_throw``,
unit U5a) and the offline replay (``tools/probes/human_catch_replay.py``, U6)
both drive this one class, so the rules the replay scores are the rules the
node runs.

**Rules (section 2.3).**

* A, association: ignore an event whose Landing is farther than
  ``assoc_radius_mm`` from the wait Site W ("not thrown at the robot"), and
  ignore every event unless the phase is WAITING (``BUSY``: one Ball at a
  time; a second Ball or a phantom during a Catch never steals it).
* B, first plan: only revision 0 of a key (``(track_id, flight_seq)``) may
  start a Catch, and only with ``lead = landing_time - now >=
  first_lead_s`` and ``fit_age_s <= max_fit_age_s``.  A key whose revision 0
  arrived too late is never planned: a later revision does not get a second
  chance (the lead only shrinks).
* D, no admissible Catch: the install's own gate is the admissibility check
  (I-ADMIT-1); the policy never pre-checks.  A refused install moves nothing.
* E, continue or end: an ALLOWLIST of per-Throw end codes continues the
  Attempt; every other code, an unknown one included, ENDS it.
* F, HOLDING waits on the DEBOUNCED cup: EMPTY continuously for
  ``clear_s``; UNKNOWN never counts as EMPTY (C-POSSESS-1) and restarts the
  debounce, so a dead sensor leaves the Cup holding.
* Wait Site (section 2.2): the mean of the last ``mean_n`` Landings that passed
  association, clamped to within ``wait_radius_mm`` of ``home_xy_mm`` and into the cup workspace box; applied
  only when the Platform returns (RETURNING) and only when it moved at least
  ``wait_deadband_mm``.  DEFAULT (owner, 2026-11-21): ``wait_radius_mm`` 0, so
  the Site is FIXED at home and the mean is inert; a radius above 0 turns it on.
* Edge aim (owner, 2026-11-27, plan ``human-partner-juggling.md`` P3): at the
  plan instant a Fit Landing outside the cup workspace box by at most
  ``edge_aim_mm`` (Euclidean distance to the box) is aimed at the NEAREST
  point of the box edge (:meth:`HumanCatchPolicy.edge_aim`); farther out it is
  passed unchanged and the install's gate refuses it ``SETTLE_SITE`` as
  before.  A live re-aim's target gets the same rule
  (:meth:`HumanCatchPolicy.reaim_target`).  The learned Landing correction and
  the drag correction come BEFORE the edge aim, but may never turn a Throw the
  Fit alone could plan into a refusal: when the Fit Landing is within
  ``edge_aim_mm`` of the box (or inside it) and the corrected Landing is
  farther out than that, the Catch aims at the box edge nearest the CORRECTED
  Landing (:meth:`HumanCatchPolicy.corrected_aim`, BUG-208).  Nothing outside the box is ever
  aimed at: the box, the gate and every limit are untouched.
* G, Memory: this Pattern writes none.  :attr:`HumanCatchPolicy.writes_memory`
  is ``False`` and the node builds no Learner for it.
* H, Throw back (``human_exchange``, PWAY-11 P4, I-EXCH-1; ON only when an
  ``exchange`` config is passed, else every rule above is unchanged
  except that ``HAND_LIMIT_C2`` joined :data:`CONTINUE_CODES` with rule E on
  2026-12-12, so that refusal now continues instead of ending): from HOLDING only, a Throw toward the person is begun
  (:meth:`HumanCatchPolicy.begin_throw`, phase THROWING) once the Catch's
  verdict was CAUGHT, the debounced cup has read SEATED continuously for
  ``dwell_s`` and the node says the running record has ended
  (:meth:`HumanCatchPolicy.exchange_due`).  EMPTY in HOLDING is rule F as
  today; UNKNOWN restarts the SEATED timer, so it never throws.  The Partner
  point is the running mean of the planned lobs' origins
  (``exchange.PartnerPointEstimator``), frozen at ``begin_throw`` and
  bounds-checked there (``exchange.partner_point_refusal``).  Any refusal
  holds the Ball (one try per Catch, then rule F); a code outside
  :data:`EXCHANGE_HOLD_CODES` ends the Attempt.  OWN_THROW (I-HX-OWN-1): a
  key whose first event's Fit began at the robot's Cup or at the floor
  (``exchange.flight_origin``, WHERE, not when) is declined permanently
  (:data:`OWN_THROW`); behind it, as a backstop while
  ``ExchangeConfig.own_throw_window`` is on, so is a key whose first event
  arrives between the Throw's install and its release + the own Ball's
  flight to the floor + ``own_throw_tail_s`` (``exchange.
  own_throw_window_end_s``), logged ``OWN-THROW-BACKSTOP`` when its origin
  said PERSON.  The node forgets an OWN_THROW key from the I-LEARN-3 rows.  A Throw back whose record ends at
  rest, Level, at the wait Site with the Hand at REST goes straight to
  WAITING, with no RETURN REST (:meth:`HumanCatchPolicy.throw_done`, owner
  2026-12-12).  Level only: a held or adaptive Tilt is refused at
  construction.

**Every number below is an OWNER DECISION.**  Each is a constructor parameter
whose default is the design's PROPOSED value (named PROPOSED in its docstring
line) or, where the owner has ruled, the DECIDED value (2026-11-21: plan window,
first lead, clear, wait Site fixed); nothing here is a limit, margin, guard or
gain of the planner or the machine.

Python 3.8; no ROS imports (the ``motion/`` rule).
"""
from __future__ import annotations

import collections
import dataclasses
import math
from typing import Dict, List, Optional, Tuple

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.trajectory import tilt_geometry as tg

# -- phases --------------------------------------------------------------

OPENING = 'OPENING'
WAITING = 'WAITING'
CATCHING = 'CATCHING'
HOLDING = 'HOLDING'
RETURNING = 'RETURNING'
#: rule H only: the Throw back is installed or about to be (from HOLDING)
THROWING = 'THROWING'
#: I-EXCH-2 (joined mode only): the joined CATCH-then-THROW Segment is
#: installed (from CATCHING, once its plan passed the check); it ends at rest
#: at W, back to WAITING (or RETURNING when W moves), caught or empty.
JOINED = 'JOINED'
PHASES = (OPENING, WAITING, CATCHING, HOLDING, RETURNING, THROWING, JOINED)

# -- decisions on an event ------------------------------------------------

PLAN = 'PLAN'
IGNORE = 'IGNORE'
#: The key is held: its Landing is kept and the plan is made at the first
#: :meth:`HumanCatchPolicy.poll` inside the plan window (``plan_lead_s``).
PENDING = 'PENDING'

#: Decline reasons (``Decision.reason``).
NOT_AT_ROBOT = 'NOT_AT_ROBOT'          # rule A: farther than assoc_radius_mm
BUSY = 'BUSY'                          # rule A: phase is not WAITING
NOT_FIRST_REVISION = 'NOT_FIRST_REVISION'   # rule B: revision > 0 of a new key
LEAD_TOO_SHORT = 'LEAD_TOO_SHORT'      # rule B: lead < first_lead_s
STALE_FIT = 'STALE_FIT'                # rule B: fit_age_s > max_fit_age_s
KEY_DECLINED = 'KEY_DECLINED'          # a later revision of a declined key
KEY_CLAIMED = 'KEY_CLAIMED'            # a later revision of the claimed key
#: rule H: the key's first event arrived inside the robot's own Throw window
#: (install .. release + flight to the floor + own_throw_tail_s): the robot's own Ball,
#: declined for good, every revision; the node forgets it (I-LEARN-3)
OWN_THROW = 'OWN_THROW'
#: Which rule declined a key OWN_THROW (:meth:`HumanCatchPolicy.own_rule`):
#: I-HX-OWN-1's identity (the flight's origin, ``exchange.flight_origin``),
#: or the time window backstop (``ExchangeConfig.own_throw_window``)
OWN_RULE_IDENTITY = 'identity'
OWN_RULE_WINDOW = 'window'

# -- per-Throw end codes ---------------------------------------------------

#: Rule E's ALLOWLIST: a per-Throw executor ending in one of these CONTINUES
#: the Attempt.  The first two are verdicts; the rest are what a refused
#: install of the CATCH returns as ``SkillExecutor.end_code`` (VERIFIED
#: against the code, U5a, 2026-11-18): the executor copies
#: ``InstallResult.code`` verbatim (``executor._dispatch``: ``self.end_code =
#: res.code``), and ``install_segment`` puts the BARE subcode there
#: (``except uc.CycleInfeasible: InstallResult(False, exc.code,
#: exc.outcome())``); ``REJECTED_CYCLE_INFEASIBLE(...)`` is only the MESSAGE,
#: never the code, so it is not listed.  The subcodes are every code the
#: segment planner and its gate raise for "this move cannot be flown"
#: (``feasibility``, ``cup_cycle`` reasons, ``unified_cycle``), the two
#: wire-timing refusals, ``STALE_STATE`` (design 2.3 E) and
#: ``WINDOW_TOO_SHORT`` (the node's own compile refusal).  NOT listed, so they
#: END the Attempt: STOPPED, ABORTED_*, LANE_REFUSED, every REJECTED_*
#: precondition, and the install-service refusals that say the MACHINE or the
#: link is not fit (``WRONG_MODE``, ``GUARD_LATCHED``, ``SUPERSEDED_BY_HOLD``,
#: ``PLANNER_MODE``, ``SERVICE_UNAVAILABLE``, ``SERVICE_TIMEOUT``: after a
#: timeout nobody knows whether the CATCH is streaming), and any code nobody
#: has seen.  ``REJECTED_SITE_OUTSIDE_WORKSPACE`` is a goal-ACCEPT refusal of
#: the node's nomination only; no install returns it.
CONTINUE_CODES = frozenset((
    'MISSED_CATCH', 'NO_LANDING',
    # feasibility gate
    'UNREACHABLE', 'WORKSPACE', 'LIMIT_VEL', 'LIMIT_ACC', 'LIMIT_JERK',
    'TOO_FAST', 'STEP_BOUND', 'HAND_STROKE', 'HAND_LIMIT_VEL',
    'HAND_LIMIT_ACC',
    # the Hand knot-acceleration step bound (`feasibility.validate_cycle`,
    # `feasibility.HAND_LIMIT_C2`): the same "cannot be flown" class as
    # HAND_LIMIT_ACC, refused before anything is sent (missing until
    # 2026-12-12, so such a refusal ended the whole Attempt)
    'HAND_LIMIT_C2',
    'CUP_CONTACT_ACC', 'CUP_SEATING_CONE',
    'CUP_SEATING_FLOOR', 'CATCH_CLOSING_SPEED',
    # cup_cycle reasons
    'SETTLE_SITE', 'CATCH_AXIS', 'INFEASIBLE', 'SINGULAR', 'UNVERIFIED',
    # unified_cycle
    'TILT_PIN', 'POSE_WINDOW', 'REPLAN_WINDOW',
    # wire timing, stale seed, the node's compile window
    'ORIGIN_TOO_LATE', 'SPLICE_TOO_LATE', 'STALE_STATE', 'WINDOW_TOO_SHORT',
))

#: The codes a refused RETURN REST may end with and still be rolled back
#: (I-LEVEL-5 Rollback, owner 2026-12-10): the planner's and the node's own
#: "this move cannot be flown" refusals, after which nothing was commanded
#: (``trajectory_node._reject_segment`` leaves the active plan untouched; the
#: node's compile refusals never reach the wire).  ``CONTINUE_CODES`` less
#: the two CATCH outcomes.  Every other code ends the Attempt: above all
#: ``TILT_NOT_HONOURED`` and ``SERVICE_TIMEOUT``, after which the REST may
#: already be streaming, and STOPPED / ABORTED_* / REJECTED_*.
ROLLBACK_CODES = CONTINUE_CODES - frozenset(('MISSED_CATCH', 'NO_LANDING'))

#: What a CAUGHT per-Throw executor ends with.
CAUGHT_CODES = frozenset(('COMPLETED', 'CAUGHT', 'OK'))

#: Rule H's ALLOWLIST: a refused Throw back ending in one of these HOLDS the
#: Ball (nothing moved; no retry for this Catch; rule F then returns once the
#: Ball is taken).  The planner's and the node's "this move cannot be flown"
#: codes (:data:`ROLLBACK_CODES`, ``HAND_LIMIT_C2`` among them since rule E
#: took it, 2026-12-12), the MAGAZINE shape's own refusals, C-HAND-3 on
#: the MAGAZINE, the two launch-ladder codes about the Ball itself, and the
#: Partner point's bounds.  Every other code ENDS the Attempt with the Ball
#: held at rest: the machine-unfit launch-ladder codes (MOCAP_STALE,
#: NOT_LEVELLED, HAND_STALE, ROBOT_FRAME_*), the install-service refusals,
#: SERVICE_TIMEOUT (the MAGAZINE may be streaming), and any code nobody has
#: seen.
EXCHANGE_HOLD_CODES = (ROLLBACK_CODES | frozenset((
    'HAND_LIMIT_C2',
    'MAGAZINE_TILT', 'MAGAZINE_UNREACHABLE', 'MAGAZINE_WINDOW',
    'MAGAZINE_NOT_AT_REST', 'MAGAZINE_NEEDS_REST', 'REJECTED_THROW_ENVELOPE',
    'REJECTED_NO_BALL', 'REJECTED_BALL_UNKNOWN',
)) | frozenset(xc.REFUSALS))

# -- per-Throw outcomes -----------------------------------------------------

TO_HOLDING = 'HOLDING'
TO_RETURNING = 'RETURNING'
TO_WAITING = 'WAITING'
END_ATTEMPT = 'END_ATTEMPT'
#: rule H: a refused Throw back left the Ball held (still HOLDING)
TO_HOLD = 'HOLD'
#: I-EXCH-2: the joined install was refused with nothing moved; the node
#: plans THIS lob's plain Catch now (the flown path, owner decision 6)
TO_PLAIN = 'PLAIN'

#: The executor's ``resend_pos_tol_mm`` default: a revision closer than this
#: to the held aim is not a re-aim ask (:meth:`HumanCatchPolicy.reaim_declined`
#: logs only real asks).
REAIM_ASK_TOL_MM = 10.0


def format_lob_line(key, outcome: str, *, lead_first_s=None, lead_plan_s=None,
                    fit_err_plan_mm=None, aim_xy=None, reaims_installed=0,
                    reaims_asked=0, arrival_deg=None, landing_xy=None,
                    cup_tilt_deg=None, cup_res_deg=None) -> str:
    """The one per-lob summary line at a human Throw's end (IDEA-16,
    2026-12-01), ``HUMAN-CATCH-LOB id=<n> seq=<m> outcome=<CAUGHT|MISSED|
    REFUSED_<code>|NOT_CONFIRMED> lead_first_s=.. lead_plan_s=..
    fit_err_plan_mm=.. aim=(x,y) reaims=<installed>/<asked> arrival_deg=..
    landing=(x,y) cup_tilt_deg=.. cup_res_deg=..``.  A field whose value is
    None is left out.  ``cup_tilt_deg`` (IDEA-34) is the commanded Cup
    attitude at the Catch knot off vertical (the touch-down pin or the held
    Tilt), ``cup_res_deg`` the angle between that Cup axis and the final
    Fit's reversed arrival: a Sitting reads the colinear residual per Throw
    from the log."""
    parts = ['HUMAN-CATCH-LOB id=%d seq=%d outcome=%s'
             % (key[0], key[1], outcome)]
    for name, val, fmt in (('lead_first_s', lead_first_s, '%.3f'),
                           ('lead_plan_s', lead_plan_s, '%.3f'),
                           ('fit_err_plan_mm', fit_err_plan_mm, '%.0f')):
        if val is not None and math.isfinite(float(val)):
            parts.append(('%s=' + fmt) % (name, float(val)))
    if aim_xy is not None:
        parts.append('aim=(%.0f,%.0f)' % (aim_xy[0], aim_xy[1]))
    parts.append('reaims=%d/%d' % (int(reaims_installed), int(reaims_asked)))
    if arrival_deg is not None and math.isfinite(float(arrival_deg)):
        parts.append('arrival_deg=%.1f' % float(arrival_deg))
    if landing_xy is not None:
        parts.append('landing=(%.0f,%.0f)' % (landing_xy[0], landing_xy[1]))
    for name, val in (('cup_tilt_deg', cup_tilt_deg),
                      ('cup_res_deg', cup_res_deg)):
        if val is not None and math.isfinite(float(val)):
            parts.append('%s=%.1f' % (name, float(val)))
    return ' '.join(parts)


def format_learned_line(evt, plan_fit, law, corr) -> str:
    """The ``HUMAN-CATCH-LEARNED`` line, once per claimed Throw while a law
    is in force (I-LEARN-3): the correction applied to the planned aim in
    the schedule frame and along / across the revision's heading (mm), the
    heading-evidence scale, and the law's size (learned Throws and rows,
    against ``min_throws``).  ``corr`` is ``(dx, dy, scale)`` or None when
    nothing was applied (the line then says why: under ``min_throws`` or a
    zero correction)."""
    n_thr = getattr(law, 'n_throws', None)
    n_rows = getattr(law, 'n_rows', None)
    cfg = getattr(law, 'config', None)
    min_thr = None if cfg is None else int(getattr(cfg, 'min_throws', 0))
    size = ''
    if n_thr is not None:
        size = '; law from %d Throws (%s rows)' % (
            int(n_thr), '?' if n_rows is None else '%d' % int(n_rows))
        if min_thr is not None:
            size += ', min %d' % min_thr
    head = ('HUMAN-CATCH-LEARNED id %d seq %d rev %d: Fit Landing (%.0f, '
            '%.0f) mm' % (evt.key[0], evt.key[1], evt.revision,
                          plan_fit[0], plan_fit[1]))
    if corr is None:
        inactive = (n_thr is not None and min_thr is not None
                    and (int(n_thr) == 0 or int(n_thr) < min_thr))
        return head + (' not corrected: %s%s' % (
            'correction inactive' if inactive else 'zero correction', size))
    dx, dy, scale = (float(v) for v in corr)
    along = across = float('nan')
    v = np.asarray(evt.landing_vel_mm_s, dtype=float)[:2]
    n = float(np.hypot(v[0], v[1]))
    if n > 0.0 and math.isfinite(n):
        h = v / n
        along = dx * h[0] + dy * h[1]
        across = -dx * h[1] + dy * h[0]
    return head + (' corrected by (%+.1f, %+.1f) mm = along %+.1f across '
                   '%+.1f mm of its heading, heading evidence %.2f%s'
                   % (dx, dy, along, across, scale, size))


def cup_residual_deg(tilt, vel_mm_s) -> Optional[float]:
    """IDEA-34: the angle (deg) between the Cup axis at ``tilt`` (rx, ry)
    rad and the reversed arrival ``-vel_mm_s``, or None when either is not
    finite or the velocity is zero.  0 is a colinear Cup; a level Cup reads
    the arrival angle (:func:`arrival_deg_from_vel`)."""
    try:
        rx, ry = (float(t) for t in tilt[:2])
        v = np.asarray([float(x) for x in vel_mm_s[:3]], dtype=float)
    except (TypeError, ValueError):
        return None
    speed = float(np.linalg.norm(v))
    if not (math.isfinite(rx) and math.isfinite(ry) and np.all(np.isfinite(v))
            and speed > 0.0):
        return None
    axis = tg.cup_axis(rx, ry)
    return math.degrees(math.acos(max(-1.0, min(1.0, float(
        np.dot(axis, -v / speed))))))


def tilt_deg_of(tilt) -> Optional[float]:
    """The Cup axis' angle off vertical (deg) at ``tilt`` (rx, ry) rad, or
    None when ``tilt`` is None."""
    if tilt is None:
        return None
    axis = tg.cup_axis(float(tilt[0]), float(tilt[1]))
    return math.degrees(math.acos(max(-1.0, min(1.0, float(axis[2])))))


def arrival_deg_from_vel(vel_mm_s) -> Optional[float]:
    """The Ball's arrival angle off vertical (deg) from its landing velocity,
    or None when the velocity is not a finite, non-zero 3-vector."""
    try:
        vx, vy, vz = (float(v) for v in vel_mm_s[:3])
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (vx, vy, vz)) or vx == vy == vz == 0.0:
        return None
    return math.degrees(math.atan2(math.hypot(vx, vy), abs(vz)))


# -- the Banking ladder (IDEA-32 / TKT-119) ---------------------------------

#: The Banking ladder's rungs, as fractions of the policy's ``banking_scale``,
#: tried IN ORDER on a refused Catch plan (owner ask, TKT-119, 2026-12-01):
#: the full Banking, half of it, none.  ``segments.CatchTerminal
#: .banking_scale`` carries a rung into the planner.
BANKING_LADDER_RUNGS = (1.0, 0.5, 0.0)

#: Refusals no Banking scale can change, so the walk stops at them: the aim's
#: rest Site outside the box, a window or origin already too late (a later
#: rung would only be later still), a malformed terminal, the service gone,
#: a terminal field the wire cannot carry.
LADDER_FINAL_CODES = frozenset((
    'SETTLE_SITE', 'WINDOW_TOO_SHORT', 'ORIGIN_TOO_LATE', 'UNREACHABLE',
    'SERVICE_UNAVAILABLE', 'SERVICE_TIMEOUT', 'SOLVER_UNAVAILABLE',
    'SKIPPED_LATE', 'FIXED_TILT_NOT_ON_WIRE', 'BANKING_SCALE_NOT_ON_WIRE'))


@dataclasses.dataclass(frozen=True)
class LadderWalk:
    """One walk of the Banking ladder (:func:`walk_banking_ladder`).

    ``result`` is the planning rung's result, or the LAST rung's refusal when
    none planned; ``scale`` the planning rung's Banking scale (None when none
    planned); ``tried`` one ``(scale, code)`` per rung solved, in order."""

    result: object
    scale: Optional[float]
    tried: Tuple[Tuple[float, str], ...]

    @property
    def planned(self) -> bool:
        return self.scale is not None

    @property
    def rung(self) -> Optional[int]:
        """The planning rung's index (0 = the first rung), or None."""
        return len(self.tried) - 1 if self.planned else None


def walk_banking_ladder(plan, rungs, accepted, code=None,
                        final_codes=LADDER_FINAL_CODES) -> LadderWalk:
    """Plan at each Banking scale of ``rungs`` in order and stop at the first
    that ``accepted`` admits (TKT-119).

    ``plan(scale)`` solves the Catch at that Banking scale and returns its
    result (an ``executor.CheckResult``, an ``InstallResult``, ...);
    ``accepted(result)`` says whether it plans; ``code(result)`` names it
    for :attr:`LadderWalk.tried` (default: the result's ``code`` attribute,
    ``'OK'`` when accepted).  A refusal whose code is in ``final_codes``
    ends the walk there (:data:`LADDER_FINAL_CODES`: no Banking scale
    changes it).  A one-rung ``rungs`` is the plain single solve,
    so a policy with the ladder off calls ``plan`` exactly once.  PURE: no
    clock; the caller times the solves."""
    rungs = tuple(float(r) for r in rungs)
    if not rungs:
        raise ValueError('the Banking ladder needs at least one rung')
    tried = []
    result = None
    for scale in rungs:
        result = plan(scale)
        ok = bool(accepted(result))
        name = ('OK' if ok and code is None
                else str(code(result) if code is not None
                         else getattr(result, 'code', '?')))
        tried.append((scale, name))
        if ok:
            return LadderWalk(result, scale, tuple(tried))
        if name in final_codes:
            break
    return LadderWalk(result, None, tuple(tried))


def format_banking_line(key, walk: LadderWalk) -> str:
    """The one ``HUMAN-CATCH-BANKING`` line of a ladder walk, so a Sitting can
    count the rungs: ``HUMAN-CATCH-BANKING id=<n> seq=<m> rung=<i>|NONE
    scale=<s>|NONE tried=<s>:<code>,...``."""
    tried = ','.join('%g:%s' % (s, c) for s, c in walk.tried)
    if walk.planned:
        head = 'rung=%d scale=%g' % (walk.rung, walk.scale)
    else:
        head = 'rung=NONE scale=NONE'
    return 'HUMAN-CATCH-BANKING id=%d seq=%d %s tried=%s' % (
        key[0], key[1], head, tried)

# -- cup states (the I-POSS-1 seam's vocabulary) ----------------------------

CUP_EMPTY = 'EMPTY'
CUP_SEATED = 'SEATED'
CUP_UNKNOWN = 'UNKNOWN'


@dataclasses.dataclass(frozen=True)
class HumanThrowEvt:
    """One Tracker event, as the policy needs it (``HumanThrowEvent.msg``
    after the node has put the Landing in the schedule frame and the wall
    clock): ``landing_mm`` is the Fit's Landing xyz, ``landing_time_s`` its
    Catch-plane crossing, ``fit_age_s`` the age of the Fit's last sample.
    ``span_s`` (the Fit's sample span) and ``t_last_s`` (its last sample's
    time, header stamp less ``fit_age_s``) feed the learned Landing
    correction (:meth:`HumanCatchPolicy.landing_corrected`); NaN when not
    known, and then nothing is corrected."""

    track_id: int
    flight_seq: int
    revision: int
    landing_mm: Tuple[float, float, float]
    landing_vel_mm_s: Tuple[float, float, float]
    landing_time_s: float
    fit_age_s: float = 0.0
    final: bool = False
    span_s: float = float('nan')
    t_last_s: float = float('nan')
    #: the flight's first admitted sample (``HumanThrowEvent.flight_start``,
    #: same clock as ``landing_time_s``): I-HX-OWN-1's floor test; NaN when
    #: not known, and then only the Cup test can say "the robot's"
    flight_start_s: float = float('nan')

    @property
    def key(self) -> Tuple[int, int]:
        return (int(self.track_id), int(self.flight_seq))


@dataclasses.dataclass(frozen=True)
class Decision:
    """What the policy decided for one event.  ``kind`` is :data:`PLAN`
    (compile and swap in a per-Throw Schedule for this event) or
    :data:`IGNORE`; ``reason`` names why (always set for IGNORE); ``log`` is
    the ONE line to log for this decision or None when this key's decline was
    already logged (every decline is logged once per key, with its reason).
    ``lead_s`` / ``dist_mm`` are the lead and the distance from W the rule
    read (``nan`` when not computed)."""

    kind: str
    reason: str
    key: Tuple[int, int]
    lead_s: float = float('nan')
    dist_mm: float = float('nan')
    log: Optional[str] = None
    #: On PLAN: the revision to compile from (the LATEST one received), its
    #: Landing already through :meth:`HumanCatchPolicy.edge_aim`.
    evt: Optional['HumanThrowEvt'] = None
    #: On a PLAN aimed at the box edge: the Landing that was clipped, i.e.
    #: after the corrections (``evt`` holds the clipped aim), and how far
    #: outside the box it was (mm); else None/0.  ``plan_fit_mm`` stays the
    #: raw Fit, also in the bounded case (BUG-208).
    fit_mm: Optional[Tuple[float, float, float]] = None
    outside_mm: float = 0.0
    #: On PLAN: the raw Fit Landing the plan was made from, before the drag
    #: correction and the edge aim (the lob summary line's plan Fit).
    plan_fit_mm: Optional[Tuple[float, float, float]] = None
    #: 3B2H chained exchange (``ExchangeConfig.chained``): this PLAN is the
    #: next lob's Catch, spliced onto the streaming joined Segment after the
    #: previous Ball's release; compile it with ``window_open_abs_s`` as
    #: ``compile_human_catch``'s ``catch_open_abs_s`` (its
    #: verdict window opens after that release, I-CATCH-10).  False / None
    #: on every other PLAN (today).
    chained: bool = False
    window_open_abs_s: Optional[float] = None


@dataclasses.dataclass(frozen=True)
class Outcome:
    """What the policy decided when a per-Throw executor ended."""

    next: str            # TO_HOLDING | TO_RETURNING | TO_WAITING | END_ATTEMPT | TO_HOLD | TO_PLAIN
    reason: str
    log: Optional[str] = None


def _deg_az(axis) -> Tuple[float, float]:
    """(angle off vertical, azimuth) in degrees of an upward axis."""
    a = np.asarray(axis, dtype=float)
    return (math.degrees(math.acos(max(-1.0, min(1.0, float(
        a[2] / np.linalg.norm(a)))))),
        math.degrees(math.atan2(float(a[1]), float(a[0]))) % 360.0)


def _att_text(tilt) -> str:
    """'<deg> deg toward az <deg>' of an (rx, ry) attitude."""
    return '%.1f deg toward az %.0f' % _deg_az(tg.cup_axis(*tilt))


def held_tilt_rad(tilt_deg: float, az_deg: float) -> Tuple[float, float]:
    """(rx, ry) rad of a held Tilt of ``tilt_deg`` off vertical whose Cup axis
    leans TOWARD the azimuth ``az_deg`` (degrees, schedule frame, measured
    from +x toward +y): ``tilt_to_receive`` of an arrival that travels AWAY
    from ``az_deg``.  Clamped at ``tilt_geometry.MAX_TILT_DEG``; a zero or
    negative angle is exactly ``(0.0, 0.0)``.  The sign convention is
    tested against ``tilt_geometry.cup_axis``: the axis' xy points along
    ``(cos az, sin az)``."""
    a = math.radians(float(tilt_deg))
    if a <= 0.0:
        return (0.0, 0.0)
    az = math.radians(float(az_deg) + 180.0)
    v = np.array([math.sin(a) * math.cos(az), math.sin(a) * math.sin(az),
                  -math.cos(a)])
    rx, ry = tg.tilt_to_receive(v, max_tilt_deg=tg.MAX_TILT_DEG)
    return (float(rx), float(ry))


class HumanCatchPolicy:
    """The ``human_catch`` Pattern's decisions, one instance per Attempt.

    Every keyword is an owner decision; the default is the design's PROPOSED
    (or, where marked, DECIDED) value (``design-human-catch.md`` section 4).  None is a planner or machine
    constant.

    :param home_xy_mm: the home Site's xy (default the Pattern's Site 0, the
        columns Pattern's P1 at (-50, 0) mm in the Platform frame).  The wait
        Site starts here and never leaves ``wait_radius_mm`` of it.
    :param first_lead_s: D3, DECIDED (owner, 2026-11-21) 0.55 s.  The shortest lead (landing time
        minus now) at which a first plan may be made.  The sweep
        (``tools/probes/human_catch_reach.py``) is the evidence: below about
        0.51 s the install's own gate refuses everything.
    :param plan_lead_s: DECIDED (owner, 2026-11-21) 0.62 s (U5a, coordinator 2026-11-18, NOT in
        the design): the EARLIEST lead at which a first plan is made.  A
        key's revision 0 arriving with more lead than this is held
        (:data:`PENDING`); its later revisions only replace the pending
        Landing, and the plan is made from the LATEST revision at the first
        :meth:`poll` where the remaining lead is at or below this.  Why: the
        P1 gate replay (2026-11-18 bag) put the first event of a high Throw
        p50 70 / p90 99 mm off truth at a lead of about 0.75 s, with
        revisions correcting it within about 0.05 s, and the reach sweep
        shows planning earlier than about 0.60 s extends no reach (the
        workspace box bounds it), so an early first aim only costs accuracy.
        ``math.inf`` plans at once (the design's original rule B).
    :param max_fit_age_s: rule B, PROPOSED 0.05 s: the oldest Fit a first plan
        may start from.
    :param assoc_radius_mm: D4, PROPOSED 400 mm: farther from W than this is
        "not thrown at the robot".
    :param reaim_authority_mm: D5, PROPOSED 50 mm per axis about the first
        event's Landing: the node passes it as the per-Throw executor's
        ``lateral_authority_m``.  The policy only carries it.
    :param resend_max: D6, PROPOSED 2: re-sends per Catch (the node passes it
        as ``resend_max_per_catch``).  Carried, not used here.
    :param mean_n: D7, PROPOSED 5: Landings in the wait-Site mean (inert
        while ``wait_radius_mm`` is 0).
    :param wait_radius_mm: D7, DECIDED (owner, 2026-11-21) 0 mm: a FIXED wait
        Site (it never moves with past Landings; the replay sweep showed the
        mean inert).  To turn the moving wait Site back on pass e.g. 150 mm
        (the earlier PROPOSED value): the Site then stays within this of home.
    :param wait_deadband_mm: D7, PROPOSED 20 mm: W moves only when the
        clamped mean differs from the current W by at least this.
    :param clear_s: D8, DECIDED (owner, 2026-11-21) 0.3 s (was PROPOSED 0.5): continuous EMPTY before RETURNING.
    :param return_s: D8, DECIDED (owner, 2026-11-21) 1.0 s: the RETURNING REST's duration
        (carried for the node's compile, not used here).
    :param nominal_apex_m: D9, PROPOSED 1.9 m absolute (1.07 m above the
        Catch plane, 4.58 m/s): the arrival the nomination plans (U5b reads
        :meth:`nominal_arrival_vel_mm_s`).
    :param n_throws: the goal's claimed-event count (0 = unbounded; the Rung
        uses 15).
    :param workspace_half_mm: the planner's per-axis cup workspace box about
        the Platform centre (``CupCycleConfig.workspace_xy_m`` = 0.15 m; a test
        pins the two together).  NOT in the design: the reach sweep found that
        every Landing or settle Site outside it is refused ``SETTLE_SITE``
        whatever the lead, so the wait Site is additionally clipped into it
        (a W outside the box would make its own REST unplannable).
    :param edge_aim_mm: DECIDED (owner, 2026-11-27, plan P3) 35 mm: a Fit
        Landing at most this far outside the ``workspace_half_mm`` box (the
        Euclidean distance to the box, so a corner counts both axes) is aimed
        at the nearest point of the box edge instead of being refused
        ``SETTLE_SITE``; farther out is refused as before.  Source: the Cup's
        capture radius, ``hand_radius_mm`` = ``GEOM_HAND_RADIUS_MM`` 35 mm
        (``config/hardware_config.yaml``), the same 35 mm the replay's D10
        "inside the Cup" criterion uses: a Cup at the edge still covers a Ball
        landing where the Fit says.  Evidence: the 2026-11-27 lob bag, three
        in-reach lobs refused with the Fit 1 to 11 mm outside (replay, 7 to 9
        of 14 inside 35 mm).  0 turns the edge aim off.  NOT a widening of
        the box: the aim never leaves it.
    :param landing_drag_k: the lob Fit's drag-like bias correction {s/s, i.e.
        mm per (mm/s x s)}, applied to the Fit's Landing xy BEFORE the edge
        aim, on the first plan and on every re-aim target:
        ``landing_xy -= landing_drag_k * v_xy * lead`` (``v_xy`` the Fit's
        lateral arrival velocity, ``lead`` = landing time less now), so the
        aim moves back toward the thrower, short of the Fit, by an amount
        that shrinks to 0 at touch-down.  Default 0.0 = the uncorrected Fit,
        bit for bit.  Evidence (offline, 2026-12-01, IDEA-16,
        report-human-catch.md section 1): non-final Fits at lead 0.55-0.66 s
        against each Throw's final Fit, fitted on one set and scored on
        another: k = 0.061 (Sitting 2026-11-30 goal 1) lifts goal 2's share
        within 35 mm 27 -> 45 %, k = 0.052 (goal 2) lifts goal 1's 19 ->
        81 %, and k 0.052-0.061 lifts the 2026-11-27 lob bag 77 -> 83 %; but
        the same k LOWERS the 2026-11-20 lob bag 91 -> 75-76 % (in-sample k
        there 0.013).  The fitted k spans 0.013-0.061 across three bags that
        also differ in the Fit's ``gravity_world_xy_mmps2`` ((0, 0) on 11-20
        and 11-27, (43, 83) on 11-30) and in the lob (lateral speed 625 vs
        966 mm/s), so the default stays 0 until a rehearsal bag decides it.
        Human Throws only: the Ball Butler and robot-Throw Fits never pass
        through this policy.
    :param reaim_min_lead_s: the shortest lead (landing time less now) at
        which a re-aim is still ASKED (default 0.43 s since owner 2026-12-10, was 0.49 s; 0 = no lead rule).
        Below it :meth:`reaim_declined` says LEAD and the node keeps the
        Catch's committed aim.  Evidence (2026-11-30, IDEA-16): 9 re-aims
        refused LIMIT_JERK (244k-437k against 200,000 mm/s^3) and 1
        REPLAN_WINDOW, all asked at lead 0.48-0.51 s; the sim cliff is the
        lead, not the size (a 5 mm re-aim at 0.45 s: 331k, 85k at 0.55 s;
        the installed window is lead - 0.05 - 0.225 s).  Declining here asks
        nothing the install gate would not refuse anyway; no limit changes.
    :param max_reaims_per_throw: INSTALLED re-aims a Throw may have (default
        1; the node also caps the executor's ``resend_max_per_catch`` at
        ``min(resend_max, this)``).  The second re-aim was refused 3 of 3
        times on 2026-11-30.  A large value restores the earlier behaviour.
    :param banking_scale: the fraction of the planner's default Banking a
        Catch plans with, in [0, 1] (IDEA-32, default 1.0 = today's level
        Catch, bit for bit; 0.0 = no Banking, only the level pins move the
        attitude).  On the InstallSegment wire since FEAT-74 P6 (node
        parameter ``human_catch_banking_scale``, one fixed scale per goal,
        owner decision 4 of 2026-12-01; the ladder below stays sim only).
        Evidence (``sim/human_catch_gate.py``, 27 lobs of
        2026-11-30, limits 600/5200/200000/4500): 1.0 plans 15 of the 17
        reachable lobs, 0.0 plans 16, median peak Leg jerk 99k vs 75k.
    :param tilt_deg: FEAT-74 P3: the held Tilt of the Attempt, degrees off
        vertical, in ``[0, tilt_geometry.MAX_TILT_DEG]`` (default 0.0 = level,
        today's Attempt bit for bit).  Acquired by the opening REST, kept by
        every RETURN REST, held through every CATCH (``fixed_tilt``); it never
        changes after a Fit (``plans/active/tilted-frame-cup-solver.md`` section 2).
        Planner and nomination only: the node declares no parameter for it and
        the wire carries ``fixed_tilt`` since FEAT-74 P6 (node parameter
        ``human_catch_tilt_deg``).
    :param tilt_az_deg: the azimuth (degrees, schedule frame, from +x toward
        +y) the Cup axis leans TOWARD (default 36.0, the 2026-11-30 mean
        arrival).  :meth:`held_tilt_rad` is the (rx, ry) the pair yields.
    :param adaptive_tilt: IDEA-34, the adaptive held Tilt (node parameter
        ``human_catch_adaptive_tilt``, default False = the attitude above,
        constant for the Attempt, bit for bit).  True: ``tilt_deg`` /
        ``tilt_az_deg`` become the PRIOR of one held juggling attitude that
        follows the running mean of the human Throws' arrival DIRECTION
        (:meth:`observe_arrival`, unit vectors, the prior counted as
        ``adaptive_prior_n`` Throws) and changes ONLY in
        :meth:`begin_return`, i.e. only by a RETURN REST (I-LEVEL-5): every
        CATCH until the next RETURN holds exactly the attitude that REST was
        commanded to end at.  Clamped at ``MAX_TILT_DEG``.
    :param axis_rest: BUG-207 (node parameter ``human_catch_axis_rest``,
        default True since 2026-12-11, owner; False = every CATCH rests at its
        Landing xy, bit for bit).  True: a TILTED CATCH rests on the Cup's axis line through its
        touch-down (``schedule.compile_human_catch(axis_rest=True)``,
        I-LEVEL-6), so the Platform does not slide ``sin(tilt) x`` the
        post-touch-down descent; Level it changes nothing.
    :param adaptive_prior_n: the prior's weight in Throws (default 4.0: the
        2026-12-09 arrivals scatter 1.95 deg rms about their mean, so four
        Throws average to about 1 deg, the per-goal spread of the means).
    :param adaptive_max_step_deg: the most one RETURN REST changes the
        attitude, as the (rx, ry) tilt vector's change in degrees (default
        2.0).
    :param adaptive_deadband_deg: no change when the target is closer than
        this to the held attitude (default 0.5): quiet once converged.
    :param landing_law: the learned Landing correction (I-LEARN-3), an
        object with ``correction(lg_s, span_s, vel_xy) -> (dx, dy, scale)``
        (``human_catch_learner.HumanCatchLaw``), or None (default) = the
        uncorrected Fit, bit for bit.  Applied by :meth:`landing_corrected`
        BEFORE the edge aim, on the first plan and on every re-aim target,
        and in place of ``landing_drag_k`` while it is active
        (:meth:`learned_replaces_drag`).  The node passes one only when
        ``human_catch_learned_landing`` is true (the node's default since 2026-12-10), and may swap
        in a refitted law between Throws (:meth:`set_landing_law`); a Throw
        keeps the law it was claimed with for its aim and every re-aim
        (:meth:`law_for`).
    :param banking_ladder: on a refused Catch plan, re-plan at the lower
        rungs of :data:`BANKING_LADDER_RUNGS` (times ``banking_scale``) and
        take the first that plans (:meth:`banking_rungs`,
        :func:`walk_banking_ladder`).  Default False = one solve, today.
    """

    #: Rule G: this Pattern writes no Memory row (no Throw, no row).
    writes_memory = False

    def __init__(self, *, home_xy_mm=(-50.0, 0.0),
                 first_lead_s: float = 0.55,
                 plan_lead_s: float = 0.62,
                 max_fit_age_s: float = 0.05,
                 assoc_radius_mm: float = 400.0,
                 reaim_authority_mm: float = 50.0,
                 resend_max: int = 2,
                 mean_n: int = 5,
                 wait_radius_mm: float = 0.0,
                 wait_deadband_mm: float = 20.0,
                 clear_s: float = 0.3,
                 return_s: float = 1.0,
                 nominal_apex_m: float = 1.9,
                 n_throws: int = 0,
                 catch_plane_z_mm: float = 830.0,
                 workspace_half_mm: float = 150.0,
                 edge_aim_mm: float = 35.0,
                 landing_drag_k: float = 0.0,
                 reaim_min_lead_s: float = 0.43,
                 max_reaims_per_throw: int = 1,
                 banking_scale: float = 1.0,
                 banking_ladder: bool = False,
                 tilt_deg: float = 0.0,
                 tilt_az_deg: float = 36.0,
                 adaptive_tilt: bool = False,
                 adaptive_prior_n: float = 4.0,
                 adaptive_max_step_deg: float = 2.0,
                 adaptive_deadband_deg: float = 0.5,
                 axis_rest: bool = True,
                 landing_law=None,
                 exchange: Optional[xc.ExchangeConfig] = None):
        self.home_xy_mm = np.asarray(home_xy_mm, dtype=float)[:2].copy()
        self.first_lead_s = float(first_lead_s)
        self.plan_lead_s = float(plan_lead_s)
        if not self.plan_lead_s >= self.first_lead_s:
            raise ValueError('plan_lead_s %r must be >= first_lead_s %r'
                             % (plan_lead_s, first_lead_s))
        self.max_fit_age_s = float(max_fit_age_s)
        self.assoc_radius_mm = float(assoc_radius_mm)
        self.reaim_authority_mm = float(reaim_authority_mm)
        self.resend_max = int(resend_max)
        self.mean_n = int(mean_n)
        self.wait_radius_mm = float(wait_radius_mm)
        self.wait_deadband_mm = float(wait_deadband_mm)
        self.clear_s = float(clear_s)
        self.return_s = float(return_s)
        self.nominal_apex_m = float(nominal_apex_m)
        self.n_throws = int(n_throws)
        self._plane_z_mm = float(catch_plane_z_mm)
        self.workspace_half_mm = float(workspace_half_mm)
        if not self.workspace_half_mm > 0.0:
            raise ValueError('workspace_half_mm must be > 0')
        self.edge_aim_mm = float(edge_aim_mm)
        self.landing_drag_k = float(landing_drag_k)
        self.landing_law = landing_law
        #: key -> the law that key's first correction used (bounded): the
        #: Throw keeps it for its aim and every re-aim (:meth:`law_for`)
        self._throw_law: 'collections.OrderedDict' = (
            collections.OrderedDict())
        #: key -> (dx, dy, scale) of its last learned correction (bounded)
        self.corrections: 'collections.OrderedDict' = (
            collections.OrderedDict())
        self.reaim_min_lead_s = float(reaim_min_lead_s)
        self.max_reaims_per_throw = int(max_reaims_per_throw)
        self.banking_scale = float(banking_scale)
        if not (math.isfinite(self.banking_scale)
                and 0.0 <= self.banking_scale <= 1.0):
            raise ValueError('banking_scale must be in [0, 1], got %r'
                             % (banking_scale,))
        self.banking_ladder = bool(banking_ladder)
        self.tilt_deg = float(tilt_deg)
        if not (math.isfinite(self.tilt_deg)
                and 0.0 <= self.tilt_deg <= float(tg.MAX_TILT_DEG)):
            raise ValueError('tilt_deg must be in [0, %g] (the planner\'s '
                             'MAX_TILT_DEG), got %r'
                             % (tg.MAX_TILT_DEG, tilt_deg))
        self.tilt_az_deg = float(tilt_az_deg)
        if not math.isfinite(self.tilt_az_deg):
            raise ValueError('tilt_az_deg must be finite, got %r'
                             % (tilt_az_deg,))
        self.adaptive_tilt = bool(adaptive_tilt)
        self.axis_rest = bool(axis_rest)
        self.adaptive_prior_n = float(adaptive_prior_n)
        self.adaptive_max_step_deg = float(adaptive_max_step_deg)
        self.adaptive_deadband_deg = float(adaptive_deadband_deg)
        for name in ('adaptive_prior_n', 'adaptive_deadband_deg'):
            v = getattr(self, name)
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError('%s must be finite and >= 0, got %r'
                                 % (name, v))
        if not (math.isfinite(self.adaptive_max_step_deg)
                and self.adaptive_max_step_deg > 0.0):
            raise ValueError('adaptive_max_step_deg must be finite and > 0, '
                             'got %r' % (adaptive_max_step_deg,))
        #: The held attitude (rx, ry) rad: the one value every REST of the
        #: Attempt ends at and every CATCH holds (``fixed_tilt``).  Constant
        #: unless ``adaptive_tilt``; then reassigned only in
        #: :meth:`begin_return` (I-LEVEL-5).
        self._attitude: Tuple[float, float] = held_tilt_rad(
            self.tilt_deg, self.tilt_az_deg)
        #: the adaptive estimator: the prior's arrival direction (the
        #: reversed Cup axis at the prior attitude) weighted
        #: ``adaptive_prior_n``, plus one unit vector per observed Throw
        self._arrival_sum = (-tg.cup_axis(*self._attitude)
                             * self.adaptive_prior_n)
        self.arrivals_seen = 0
        self._last_arrival: Optional[np.ndarray] = None
        #: the last attitude change (:meth:`begin_return`), for the log
        self.retilt_log: Optional[str] = None
        #: the attitude before this RETURN's retilt, while that RETURN REST
        #: is not yet at rest (None: no retilt to roll back, or already
        #: rolled back once): :meth:`rollback_retilt`
        self._retilt_from: Optional[Tuple[float, float]] = None
        if np.any(np.abs(self.home_xy_mm) > self.workspace_half_mm):
            raise ValueError('home_xy_mm %r is outside the +-%.0f mm cup '
                             'workspace' % (tuple(self.home_xy_mm),
                                            self.workspace_half_mm))
        for name in ('first_lead_s', 'max_fit_age_s', 'assoc_radius_mm',
                     'reaim_authority_mm', 'wait_radius_mm',
                     'wait_deadband_mm', 'clear_s', 'return_s',
                     'edge_aim_mm', 'landing_drag_k', 'reaim_min_lead_s'):
            v = getattr(self, name)
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError('%s must be finite and >= 0, got %r'
                                 % (name, v))
        if self.mean_n < 1:
            raise ValueError('mean_n must be >= 1, got %r' % (mean_n,))
        if self.max_reaims_per_throw < 0:
            raise ValueError('max_reaims_per_throw must be >= 0')
        if self.resend_max < 0 or self.n_throws < 0:
            raise ValueError('resend_max and n_throws must be >= 0')
        if not self.nominal_apex_m * 1000.0 > self._plane_z_mm:
            raise ValueError('nominal_apex_m must be above the Catch plane')

        self.phase = OPENING
        self.wait_xy_mm = self.home_xy_mm.copy()
        #: key -> latest association-passing Landing xy, oldest first.
        self._landings: 'collections.OrderedDict' = collections.OrderedDict()
        self._seen: Dict[Tuple[int, int], str] = {}   # key -> first verdict
        self._logged = set()
        self.claimed_key: Optional[Tuple[int, int]] = None
        #: the held key's LATEST revision (plan window not yet reached)
        self.pending: Optional[HumanThrowEvt] = None
        #: 3B2H chained exchange: chained claims, and the chain's declines
        self.chained_planned = 0
        self.chain_declines: 'collections.Counter' = collections.Counter()
        self.claimed = 0
        #: PLANs aimed at the box edge (:meth:`edge_aim`), for the debrief
        self.edge_aims = 0
        #: of those, PLANs whose corrected Landing was beyond edge reach but
        #: whose Fit was within it (:meth:`corrected_aim`, BUG-208)
        self.correction_bounded = 0
        self._empty_since_s: Optional[float] = None
        #: bounded: an until-Stop Attempt must not grow it without limit
        self.declines: 'collections.deque' = collections.deque(maxlen=256)
        #: key -> re-asks the rule declined (:meth:`reaim_declined`) and the
        #: lead at the key's first event (the lob summary line); both bounded
        self.reaims_declined: 'collections.OrderedDict' = (
            collections.OrderedDict())
        self._first_lead: 'collections.OrderedDict' = (
            collections.OrderedDict())

        # -- rule H (throw back); inert unless ``exchange`` is given --------
        self.exchange: Optional[xc.ExchangeConfig] = exchange
        self.partner: Optional[xc.PartnerPointEstimator] = None
        if exchange is not None:
            if self.tilt_deg > 0.0 or self.adaptive_tilt:
                raise ValueError('the throw back is Level only (owner '
                                 'decision 5): tilt_deg %r, adaptive_tilt %r'
                                 % (tilt_deg, adaptive_tilt))
            self.partner = xc.PartnerPointEstimator(
                exchange.point_xy_mm, exchange.point_z_mm, exchange.mean_n)
        #: the claimed key's LATEST raw revision (the lob origin's input)
        self._claimed_fit: Optional[HumanThrowEvt] = None
        #: the last Catch's verdict was CAUGHT (rule H); the debounced SEATED
        #: run's start in HOLDING; this Catch's one Throw try is spent
        self._caught_verdict = False
        self._seated_since_s: Optional[float] = None
        self._throw_spent = False
        #: the frozen Throw in THROWING, and the OWN_THROW window (t0, t1)
        self.current_throw: Optional[xc.ExchangeThrow] = None
        self._own_window: Optional[Tuple[float, float]] = None
        self._own_keys: 'collections.OrderedDict' = collections.OrderedDict()
        #: key -> (rule, FlightOrigin) for every key in ``_own_keys``
        self._own_rules: Dict[Tuple[int, int], Tuple[str, xc.FlightOrigin]] = {}
        #: I-HX-OWN-1 counts this goal: declined by identity, by the window
        #: with no origin to judge, and by the window although the origin
        #: said PERSON (``OWN-THROW-BACKSTOP``: what the window adds)
        self.own_identity = 0
        self.own_window = 0
        self.own_backstop = 0
        #: Throws installed; per-Throw refusals (code, log), bounded
        self.thrown = 0
        self.throw_refusals: 'collections.deque' = collections.deque(
            maxlen=256)
        #: (key, origin xy or None) of every planned lob, bounded (the log)
        self.origins: 'collections.deque' = collections.deque(maxlen=256)
        #: I-EXCH-2 (joined mode): this lob's frozen joined Throw, and the
        #: goal's counts: joined Segments installed, of them caught (a Ball
        #: thrown) and empty strokes (a missed Catch, the Hand strokes
        #: empty), and lobs that fell back to the plain Catch (with the
        #: reasons, bounded)
        self.current_joined: Optional[xc.JoinedThrow] = None
        self.joined_planned = 0
        self.joined_caught = 0
        self.empty_strokes = 0
        #: a joined Segment that ended COMPLETED with no CAUGHT verdict (the
        #: cup history never confirmed a seat): stroked, Ball unknown
        self.joined_unconfirmed = 0
        self.joined_fallbacks: 'collections.deque' = collections.deque(
            maxlen=256)

    # -- the rules ---------------------------------------------------------

    def nominal_arrival_vel_mm_s(self) -> np.ndarray:
        """The vertical arrival the nomination plans (D9)."""
        rise = self.nominal_apex_m * 1000.0 - self._plane_z_mm
        return np.array([0.0, 0.0, -math.sqrt(2.0 * hw.GRAVITY_MMPS2 * rise)])

    def _decline(self, evt, reason, now_s, lead, dist, text) -> Decision:
        first = (evt.key, reason) not in self._logged
        self._logged.add((evt.key, reason))
        d = Decision(IGNORE, reason, evt.key, lead, dist,
                     ('HUMAN-CATCH-DECLINED id %d seq %d: %s' % (
                         evt.key[0], evt.key[1], text)) if first else None)
        self.declines.append(d)
        return d

    def on_event(self, evt: HumanThrowEvt, now_s: float) -> Decision:
        """Rules A and B for one Tracker event.  Returns PLAN (the caller
        compiles ``schedule.compile_human_catch`` from the event and claims
        the key; the policy has already moved to CATCHING) or IGNORE with the
        reason.  Every event that passes association (rule A's radius) updates
        the key's Landing in the running mean, whatever else it decides."""
        now = float(now_s)
        xy = np.asarray(evt.landing_mm, dtype=float)[:2]
        dist = float(np.linalg.norm(xy - self.wait_xy_mm))
        lead = float(evt.landing_time_s) - now
        if self.exchange is not None:
            own = self._own_throw(evt, now, lead, dist)
            if own is not None:
                return own
        self._first_lead.setdefault(evt.key, lead)
        while len(self._first_lead) > 64:
            self._first_lead.popitem(last=False)
        if dist > self.assoc_radius_mm:
            return self._decline(evt, NOT_AT_ROBOT, now, lead, dist,
                                 'Landing %.0f mm from the wait Site > %.0f '
                                 '(not thrown at the robot)'
                                 % (dist, self.assoc_radius_mm))
        # a real Throw at the robot: it informs the wait Site whatever happens
        self._landings[evt.key] = xy.copy()
        self._landings.move_to_end(evt.key)
        while len(self._landings) > max(self.mean_n, 1):
            self._landings.popitem(last=False)

        if evt.key == self.claimed_key:
            if (self.exchange is not None and self._claimed_fit is not None
                    and int(evt.revision) > int(self._claimed_fit.revision)):
                self._claimed_fit = evt
            return self._decline(evt, KEY_CLAIMED, now, lead, dist,
                                 'a later revision of the claimed Throw')
        if self.pending is not None and evt.key == self.pending.key:
            # the held key: keep its latest revision, plan at the window
            if int(evt.revision) > int(self.pending.revision):
                self.pending = evt
            return Decision(PENDING, PENDING, evt.key, lead, dist, None)
        if evt.key in self._seen:
            return self._decline(evt, KEY_DECLINED, now, lead, dist,
                                 'a later revision of a declined Throw (%s)'
                                 % self._seen[evt.key])
        if (self.phase == JOINED and self.pending is None
                and self.chained_mode
                and self._chain_t_release() is not None
                and self._chain_is_person(evt)):
            return self._chain_event(evt, now, lead, dist)
        if self.phase != WAITING or self.pending is not None:
            # not remembered as a verdict: BUSY is about the phase, and a
            # revision 0 that arrives busy is never planned later (B)
            self._seen[evt.key] = BUSY
            return self._decline(evt, BUSY, now, lead, dist,
                                 'phase %s%s, one Ball at a time'
                                 % (self.phase, '' if self.pending is None
                                    else ' (a Throw is pending)'))
        if int(evt.revision) != 0:
            self._seen[evt.key] = NOT_FIRST_REVISION
            return self._decline(evt, NOT_FIRST_REVISION, now, lead, dist,
                                 'revision %d is not the first of its key'
                                 % evt.revision)
        if float(evt.fit_age_s) > self.max_fit_age_s:
            self._seen[evt.key] = STALE_FIT
            return self._decline(evt, STALE_FIT, now, lead, dist,
                                 'Fit age %.3f s > %.3f s'
                                 % (evt.fit_age_s, self.max_fit_age_s))
        if not lead >= self.first_lead_s:
            self._seen[evt.key] = LEAD_TOO_SHORT
            return self._decline(evt, LEAD_TOO_SHORT, now, lead, dist,
                                 'lead %.3f s < first-plan lead %.3f s'
                                 % (lead, self.first_lead_s))
        if lead > self.plan_lead_s:
            self._seen[evt.key] = PENDING
            self.pending = evt
            first = (evt.key, PENDING) not in self._logged
            self._logged.add((evt.key, PENDING))
            return Decision(
                PENDING, PENDING, evt.key, lead, dist,
                ('HUMAN-CATCH-PENDING id %d seq %d: lead %.3f s > plan lead '
                 '%.3f s, planning from the latest revision at the window'
                 % (evt.key[0], evt.key[1], lead, self.plan_lead_s))
                if first else None)
        return self._claim(evt, lead, dist)

    def _own_throw(self, evt, now, lead, dist) -> Optional[Decision]:
        """Rule H's OWN_THROW, I-HX-OWN-1's ONE enforcement point: IGNORE
        when ``evt``'s key is the robot's own Throw, else None.  Decided once,
        at the key's FIRST event, and sticky for every revision.  Checked
        before association: the robot's Ball lands at the person, far from
        W, and must not inform anything.

        1. Identity (the contract): ``exchange.flight_origin`` of the event's
           Fit says CUP (the flight began at the robot's Cup) or FLOOR (a
           bounce).  WHERE the flight began, never WHEN: a partner lob in the
           air during the robot's Throw is judged by its own origin.
        2. Window (BACKSTOP, ``ExchangeConfig.own_throw_window``, owner not
           yet asked to remove it): a first event inside the robot's own
           Throw window (install .. release + flight to the floor +
           ``own_throw_tail_s``).  When the origin said PERSON the line
           carries ``OWN-THROW-BACKSTOP`` and ``own_backstop`` counts it."""
        key = evt.key
        x = self.exchange
        if key not in self._own_keys:
            first = (key not in self._first_lead and key not in self._seen
                     and key != self.claimed_key
                     and (self.pending is None or self.pending.key != key))
            if not first:
                return None
            org = xc.flight_origin(
                evt.landing_mm, evt.landing_vel_mm_s, evt.landing_time_s,
                getattr(evt, 'flight_start_s', float('nan')),
                x.own_origin_margin_mm, x.own_floor_z_mm,
                self.workspace_half_mm)
            w = self._own_window
            in_window = (x.own_throw_window and w is not None
                         and w[0] <= now <= w[1])
            if org.robot:
                rule = OWN_RULE_IDENTITY
                self.own_identity += 1
            elif in_window:
                rule = OWN_RULE_WINDOW
                if org.kind == xc.ORIGIN_PERSON:
                    self.own_backstop += 1
                else:
                    self.own_window += 1
            else:
                return None
            self._own_keys[key] = now
            self._own_rules[key] = (rule, org)
            while len(self._own_keys) > 64:
                old, _ = self._own_keys.popitem(last=False)
                self._own_rules.pop(old, None)
        return self._decline(evt, OWN_THROW, now, lead, dist,
                             self._own_text(key))

    def _own_text(self, key) -> str:
        """The OWN_THROW decline's text: which rule fired, and the origin."""
        rule, org = self._own_rules[key]
        if org.origin_mm is not None:
            where = ('origin (%.0f, %.0f) %.0f mm outside the Cup box, Fit z '
                     '%.0f mm at its first sample'
                     % (org.origin_mm[0], org.origin_mm[1], org.box_excess_mm,
                        org.start_z_mm))
        else:
            where = 'no origin from the Fit'
        if rule == OWN_RULE_IDENTITY:
            return ('rule identity (I-HX-OWN-1): the flight began %s (%s, '
                    'margin %.0f mm, floor %.0f mm): the robot\'s Ball, '
                    'declined for good'
                    % ('at the Cup' if org.kind == xc.ORIGIN_CUP
                       else 'at the floor', where,
                       self.exchange.own_origin_margin_mm,
                       self.exchange.own_floor_z_mm))
        w0 = self._own_window[0] if self._own_window is not None else 0.0
        return ('rule window: first seen %.3f s into the robot\'s own Throw '
                'window (install .. release + flight to the floor + %.1f s)%s: '
                'taken as its own Ball, declined for good'
                % (self._own_keys[key] - w0, self.exchange.own_throw_tail_s,
                   (' OWN-THROW-BACKSTOP: the identity rule says a person\'s '
                    'Throw, %s' % where) if org.kind == xc.ORIGIN_PERSON
                   else ' (identity %s: %s)' % (org.kind, where)))

    def own_rule(self, key) -> Optional[str]:
        """:data:`OWN_RULE_IDENTITY` or :data:`OWN_RULE_WINDOW` for a key
        declined OWN_THROW, else None."""
        r = self._own_rules.get(tuple(key))
        return r[0] if r is not None else None

    def is_own_throw(self, key) -> bool:
        """True for a key rule H declined as the robot's own Throw."""
        return tuple(key) in self._own_keys

    def held_tilt_rad(self) -> Tuple[float, float]:
        """The held Tilt as (rx, ry) rad in the schedule frame
        (:func:`held_tilt_rad`); exactly ``(0.0, 0.0)`` when ``tilt_deg`` is 0."""
        if self.adaptive_tilt:
            return self._attitude
        return held_tilt_rad(self.tilt_deg, self.tilt_az_deg)

    @property
    def tilted(self) -> bool:
        """True when the Attempt holds a non-level Tilt."""
        if self.adaptive_tilt:
            return bool(math.hypot(*self._attitude) > 0.0)
        return self.tilt_deg > 0.0

    @property
    def level_return(self) -> bool:
        """I-LEVEL-7 (owner, 2026-12-11): True when the RETURN REST of this
        Attempt ends at an EXPLICIT level target (``_hc_rest_schedule(...,
        level_target=True)``, the smooth slew the closing level REST already
        flies) instead of the default Banking schedule. The Cup is empty on a
        RETURN, so Banking protects no Ball and only adds Leg acceleration and
        jerk. True for a Level goal (``tilt_deg`` 0) without the adaptive held
        Tilt; a tilted goal already ends its RETURN at ``held_tilt_rad()``
        and the adaptive one is left exactly as it was (I-LEVEL-5), even at a
        zero attitude. The CATCH keeps its Banking."""
        return not self.adaptive_tilt and not self.tilted

    # -- the adaptive held Tilt (IDEA-34, I-LEVEL-5) ------------------------

    def observe_arrival(self, vel_mm_s) -> bool:
        """Count one human Throw's arrival (its final Fit's Landing
        velocity, else its plan-instant one) into the running mean of arrival
        DIRECTIONS.  Unit vectors, so a fast lob weighs no more than a slow
        one; a velocity that is not finite, zero or not descending is
        ignored (returns False).  Changes no attitude: only
        :meth:`begin_return` does.  A no-op unless ``adaptive_tilt``."""
        if not self.adaptive_tilt:
            return False
        try:
            v = np.asarray([float(x) for x in vel_mm_s[:3]], dtype=float)
        except (TypeError, ValueError):
            return False
        if v.shape != (3,):          # fewer than 3 components: not a velocity
            return False
        n = float(np.linalg.norm(v))
        if not (np.all(np.isfinite(v)) and n > 0.0 and v[2] < 0.0):
            return False
        self._arrival_sum = self._arrival_sum + v / n
        self.arrivals_seen += 1
        self._last_arrival = v / n
        return True

    def mean_arrival_dir(self) -> np.ndarray:
        """The running mean arrival direction (unit, descending): the prior
        and every observed Throw.  With a prior weight of 0 and no Throw yet,
        the prior's direction itself."""
        s = np.asarray(self._arrival_sum, dtype=float)
        n = float(np.linalg.norm(s))
        if not n > 0.0:
            return -tg.cup_axis(*held_tilt_rad(self.tilt_deg,
                                               self.tilt_az_deg))
        return s / n

    def adaptive_target_rad(self) -> Tuple[float, float]:
        """The attitude the estimator asks for: ``tilt_to_receive`` of the
        mean arrival, clamped at ``MAX_TILT_DEG`` (no limit is changed)."""
        rx, ry = tg.tilt_to_receive(self.mean_arrival_dir(),
                                    max_tilt_deg=tg.MAX_TILT_DEG)
        return (float(rx), float(ry))

    def _retilt(self) -> None:
        """The ONE place the adaptive attitude changes (I-LEVEL-5), called
        by :meth:`begin_return` only: step the held attitude toward
        :meth:`adaptive_target_rad`, by at most ``adaptive_max_step_deg``
        and not at all inside ``adaptive_deadband_deg`` (both on the (rx, ry)
        tilt vector).  A step between two attitudes inside the clamp stays
        inside it (the clamp disk is convex).  Sets ``retilt_log``."""
        self.retilt_log = None
        self._retilt_from = None
        if not self.adaptive_tilt:
            return
        cur = np.asarray(self._attitude, dtype=float)
        tgt = np.asarray(self.adaptive_target_rad(), dtype=float)
        d = tgt - cur
        dist = math.degrees(float(np.linalg.norm(d)))
        if not dist >= self.adaptive_deadband_deg or not dist > 0.0:
            return
        frac = min(1.0, self.adaptive_max_step_deg / dist)
        new = cur + d * frac
        if not math.hypot(*new) > 0.0 and math.hypot(*cur) > 0.0:
            return       # never back to exactly level mid-Attempt
        old = self._attitude
        self._attitude = (float(new[0]), float(new[1]))
        self._retilt_from = old
        mean = self.mean_arrival_dir()
        res = (None if self._last_arrival is None
               else cup_residual_deg(old, self._last_arrival))
        self.retilt_log = (
            'HUMAN-CATCH-ATTITUDE throws=%d mean_arrival=%.1f deg az %.0f: '
            '%s -> %s (step %.2f deg%s)%s'
            % (self.arrivals_seen, *_deg_az(-mean),
               _att_text(old), _att_text(self._attitude),
               math.degrees(float(np.linalg.norm(new - cur))),
               ', step-bounded' if frac < 1.0 else '',
               '' if res is None else ', last Catch residual %.1f deg' % res))

    def rollback_retilt(self, code: str, site: str) -> Optional[str]:
        """I-LEVEL-5 Rollback (owner, 2026-12-10): the RETURN REST this
        :meth:`begin_return` compiled was refused with nothing moved
        (``code`` at ``site``, 'compile' or 'install').  When that
        begin_return CHANGED the attitude, restore EXACTLY the previous one
        (the last installed REST's: where the Platform is) and return the
        ``HUMAN-CATCH-ATTITUDE-ROLLBACK`` line; the node then re-issues the
        RETURN REST at it, once.  Returns None (nothing restored: the caller
        ends the Attempt as before) when that begin_return did not retilt,
        it was already rolled back (one retry per RETURN), or the REST is
        past it (:meth:`return_done` and :meth:`begin_reseat` clear the
        pending undo).  The estimator keeps its Throws: the next RETURN may
        step again, from the restored attitude."""
        prev = self._retilt_from
        if prev is None:
            return None
        self._retilt_from = None
        new = self._attitude
        self._attitude = prev
        return ('HUMAN-CATCH-ATTITUDE-ROLLBACK %s at %s: %s -> back to %s; '
                'the RETURN REST is re-issued once at the old attitude'
                % (code, site, _att_text(new), _att_text(prev)))

    def attitude_text(self) -> str:
        """The goal-start line's attitude (FEAT-74 P6): the held Tilt, its
        azimuth and the EFFECTIVE Banking, so a launch log proves what flew.
        At a Tilt the Banking is off whatever ``banking_scale`` says
        (``fixed_tilt`` holds the attitude; ``unified_cycle`` plans no
        Banking under it).  ``adaptive_tilt`` names the adaptive held Tilt,
        its prior and its step / deadband / prior weight; ``level_return``
        appends that the RETURN REST is level with no Banking (I-LEVEL-7);
        ``axis_rest`` appends "axis rest on" (I-LEVEL-6) whenever it is set."""
        text = self._attitude_text()
        if self.level_return:
            text += ('; RETURN REST level, no Banking (the Cup is empty, '
                     'I-LEVEL-7)')
        if self.axis_rest:
            text += ('; axis rest on (a tilted CATCH rests on the Cup axis '
                     'line through its touch-down, I-LEVEL-6)')
        return text

    def _attitude_text(self) -> str:
        if self.adaptive_tilt:
            return ('Adaptive held Tilt (IDEA-34, I-LEVEL-5): prior %.1f deg '
                    'toward az %.0f deg weighted %g Throws, follows the mean '
                    'arrival at each RETURN REST by at most %g deg, deadband '
                    '%g deg, clamp %g deg; Banking off while tilted '
                    '(banking_scale %g applies only while level)'
                    % (self.tilt_deg, self.tilt_az_deg,
                       self.adaptive_prior_n, self.adaptive_max_step_deg,
                       self.adaptive_deadband_deg, tg.MAX_TILT_DEG,
                       self.banking_scale))
        if self.tilted:
            rx, ry = self.held_tilt_rad()
            return ('Tilt %.1f deg toward az %.0f deg (rx %+.4f, ry %+.4f '
                    'rad), held through every CATCH; Banking off (a held '
                    'Tilt has none; banking_scale %g not used)'
                    % (self.tilt_deg, self.tilt_az_deg, rx, ry,
                       self.banking_scale))
        if self.banking_scale == 1.0:
            banking = 'full Banking (scale 1)'
        elif self.banking_scale == 0.0:
            banking = 'Banking off (scale 0)'
        else:
            banking = 'Banking scale %g' % self.banking_scale
        return 'Level (Tilt 0); %s' % banking

    def banking_rungs(self) -> Tuple[float, ...]:
        """The Banking scales a Catch plan tries, in order: just
        ``(banking_scale,)`` with the ladder off; with it on,
        :data:`BANKING_LADDER_RUNGS` times ``banking_scale``, duplicates
        dropped (``banking_scale`` 0 is one rung either way)."""
        if not self.banking_ladder:
            return (self.banking_scale,)
        out = []
        for r in BANKING_LADDER_RUNGS:
            v = float(r) * self.banking_scale
            if v not in out:
                out.append(v)
        return tuple(out)

    def edge_aim(self, evt: HumanThrowEvt
                 ) -> Tuple[HumanThrowEvt, float, bool]:
        """THE edge-aim rule (owner, 2026-11-27): ``(aimed, outside_mm,
        clipped)``.  ``outside_mm`` is the Euclidean distance of the Fit's
        Landing xy from the ``+-workspace_half_mm`` box (0 inside).  Inside:
        ``evt`` itself.  Outside by at most ``edge_aim_mm``: a copy whose
        Landing xy is the nearest point of the box edge (per-axis clip; z,
        arrival velocity and landing time are the Fit's), ``clipped`` True.
        Farther out: ``evt`` itself, so the install's gate refuses it
        ``SETTLE_SITE`` exactly as before.  The aim is therefore always
        either the Fit or a point inside the box.  Pure; the one place the
        rule lives (the first plan, :meth:`_claim`; a re-aim,
        :meth:`reaim_target`; the replay drives both)."""
        xy = np.asarray(evt.landing_mm, dtype=float)[:2]
        h = self.workspace_half_mm
        edge = np.clip(xy, -h, h)
        outside = float(np.linalg.norm(xy - edge))
        if not 0.0 < outside <= self.edge_aim_mm:
            return evt, outside, False
        z = float(evt.landing_mm[2])
        return (dataclasses.replace(
            evt, landing_mm=(float(edge[0]), float(edge[1]), z)),
            outside, True)

    def corrected_aim(self, fit_evt: HumanThrowEvt,
                      corrected_evt: HumanThrowEvt
                      ) -> Tuple[HumanThrowEvt, float, bool, bool]:
        """The edge aim of a CORRECTED Landing, bounded by the Fit's own edge
        reach (BUG-208, 2026-12-10): ``(aimed, outside_mm, clipped, bounded)``.
        ``fit_evt`` is the event as it arrived (before :meth:`landing_corrected`
        and :meth:`drag_corrected`), ``corrected_evt`` after them.  It is
        :meth:`edge_aim` of ``corrected_evt``, except in one case: the Fit
        Landing is within ``edge_aim_mm`` of the box (inside counts) and the
        corrected Landing is farther out than that.  The corrections must not
        turn a Throw the Fit alone could plan into a SETTLE_SITE refusal, so
        the Catch then aims at the box-edge point nearest the corrected
        Landing (per-axis clip, as :meth:`edge_aim`), ``clipped`` and
        ``bounded`` True, ``outside_mm`` the corrected Landing's distance.
        Everywhere else it equals :meth:`edge_aim` (a Fit itself beyond reach
        stays passed unchanged and refused).  Pure."""
        aimed, outside, clipped = self.edge_aim(corrected_evt)
        if clipped or outside <= self.edge_aim_mm:
            return aimed, outside, clipped, False
        fxy = np.asarray(fit_evt.landing_mm, dtype=float)[:2]
        h = self.workspace_half_mm
        if float(np.linalg.norm(fxy - np.clip(fxy, -h, h))) > self.edge_aim_mm:
            return aimed, outside, False, False
        edge = np.clip(np.asarray(corrected_evt.landing_mm, dtype=float)[:2],
                       -h, h)
        z = float(corrected_evt.landing_mm[2])
        return (dataclasses.replace(
            corrected_evt, landing_mm=(float(edge[0]), float(edge[1]), z)),
            outside, True, True)

    def _edge_line(self, tag, fit_evt, evt, aimed, outside, bounded, tail):
        """The EDGE-AIM / EDGE-REAIM line; the original wording unless
        ``bounded`` (BUG-208), which says both Landings."""
        k = evt.key
        if not bounded:
            return (
                'HUMAN-CATCH-EDGE-%s id %d seq %d rev %d: Fit Landing '
                '(%.0f, %.0f) mm is %.1f mm outside the +-%.0f mm box; the '
                '%s the box edge (%.0f, %.0f) mm'
                % (tag, k[0], k[1], evt.revision, evt.landing_mm[0],
                   evt.landing_mm[1], outside, self.workspace_half_mm,
                   'Catch aims at' if tag == 'AIM' else 're-aim target is',
                   aimed.landing_mm[0], aimed.landing_mm[1]) + tail)
        return (
            'HUMAN-CATCH-EDGE-%s id %d seq %d rev %d: corrected Landing '
            '(%.0f, %.0f) mm is %.1f mm outside the +-%.0f mm box but the Fit '
            'Landing (%.0f, %.0f) mm is within the %.0f mm edge reach; the '
            '%s the box edge (%.0f, %.0f) mm (correction bounded, BUG-208)'
            % (tag, k[0], k[1], evt.revision, evt.landing_mm[0],
               evt.landing_mm[1], outside, self.workspace_half_mm,
               fit_evt.landing_mm[0], fit_evt.landing_mm[1], self.edge_aim_mm,
               'Catch aims at' if tag == 'AIM' else 're-aim target is',
               aimed.landing_mm[0], aimed.landing_mm[1]) + tail)

    def drag_corrected(self, evt: HumanThrowEvt, lead_s: float
                       ) -> HumanThrowEvt:
        """``evt`` with its Landing xy moved by ``-landing_drag_k * v_xy *
        lead_s`` (``landing_drag_k``'s docstring); ``evt`` itself when the
        coefficient is 0 or the lead is not positive.  Pure."""
        lead = float(lead_s)
        if self.landing_drag_k == 0.0 or not (math.isfinite(lead)
                                              and lead > 0.0):
            return evt
        x, y, z = (float(v) for v in evt.landing_mm)
        vx, vy = (float(v) for v in evt.landing_vel_mm_s[:2])
        f = self.landing_drag_k * lead
        return dataclasses.replace(evt, landing_mm=(x - f * vx, y - f * vy, z))

    def set_landing_law(self, law) -> None:
        """Swap in a refitted law (I-LEARN-3, Unit 2: the node refits after
        each Throw's truth).  Only Throws not yet corrected take it: a Throw
        already claimed keeps the law it started with (:meth:`law_for`), so
        a refit never moves a committed Catch's aim for a reason that is not
        the ball's."""
        self.landing_law = law

    def law_for(self, key):
        """The law ``key``'s corrections use: :attr:`landing_law` as it
        was at ``key``'s FIRST correction (its claim), frozen for every
        later revision of that Throw.  Why: an aim that changes under a
        committed Catch for a non-physical reason (a refit triggered by
        ANOTHER Throw's truth) is a step in the plan the re-aim authority and
        install gate were never asked to judge as such."""
        key = tuple(key)
        if key in self._throw_law:
            return self._throw_law[key]
        law = self.landing_law
        self._throw_law[key] = law
        while len(self._throw_law) > 64:
            self._throw_law.popitem(last=False)
        return law

    def learned_replaces_drag(self, key) -> bool:
        """True when ``key``'s law (:meth:`law_for`, frozen at its claim)
        is ACTIVE (at least ``min_throws`` learned Throws): its Throw then
        takes the learned correction and NOT ``landing_drag_k``.  Why: the
        law's rows are errors of the Fit as published, the drag term not
        applied (``ThrowRecorder`` keeps the raw revisions; the bag seed
        refits gravity only), so the law already learns the drag-like part
        and both together would correct it twice (audit 2026-12-07).  An
        inactive law corrects nothing and the drag term applies as before."""
        law = self.law_for(key)
        return law is not None and bool(getattr(law, 'active', False))

    def landing_corrected(self, evt: HumanThrowEvt) -> HumanThrowEvt:
        """``evt`` with its Landing xy moved by the learned correction
        (:attr:`landing_law`, I-LEARN-3); ``evt`` itself when there is no law
        or the correction is zero.  The correction reads the revision alone:
        its lead from its last sample (``landing_time_s - t_last_s``, never
        now), ``span_s`` and the heading of ``landing_vel_mm_s``, so one
        revision gives the same aim at plan time and at re-aim.  The law caps
        it and gives zero for NaN inputs.  Pure apart from the bounded
        :attr:`corrections` record and the per-Throw law (:meth:`law_for`)."""
        law = self.law_for(evt.key)
        if law is None:
            return evt
        lg = float(evt.landing_time_s) - float(evt.t_last_s)
        dx, dy, scale = law.correction(lg, float(evt.span_s),
                                       tuple(evt.landing_vel_mm_s[:2]))
        if dx == 0.0 and dy == 0.0:
            return evt
        self.corrections[evt.key] = (dx, dy, scale)
        self.corrections.move_to_end(evt.key)
        while len(self.corrections) > 64:
            self.corrections.popitem(last=False)
        x, y, z = (float(v) for v in evt.landing_mm)
        return dataclasses.replace(evt, landing_mm=(x + dx, y + dy, z))

    def lead_at_first_event(self, key) -> Optional[float]:
        """The lead (landing time less now) at ``key``'s first event, or
        None if it was never seen (or has been trimmed)."""
        return self._first_lead.get(key)

    def reaim_declined(self, evt: HumanThrowEvt, now_s: float,
                       installed: int = 0, current: Optional[HumanThrowEvt]
                       = None) -> Tuple[Optional[str], Optional[str]]:
        """The re-aim rule (IDEA-16, 2026-12-01): ``(reason, log)`` -- the
        reason is ``'COUNT'`` (``installed`` re-aims already reach
        :attr:`max_reaims_per_throw`), ``'LEAD'`` (lead ``evt.landing_time_s
        - now_s`` below :attr:`reaim_min_lead_s`) or None (ask as before).  A
        declined ask is declined BEFORE the solve: the caller keeps the
        Catch's committed aim (it does not call :meth:`reaim_target`), exactly
        as a refused install leaves it.  The line, once per (key, reason), is
        returned only when the ask is real: ``current`` (the aim the Catch
        holds) is None or the revision differs from it by more than
        :data:`REAIM_ASK_TOL_MM` on an axis, so the revisions that arrive
        every Mocap frame after the window closes print nothing.  Pure apart
        from the once-set and the per-key counter."""
        lead = float(evt.landing_time_s) - float(now_s)
        if int(installed) >= self.max_reaims_per_throw:
            reason = 'COUNT'
        elif lead < self.reaim_min_lead_s:
            reason = 'LEAD'
        else:
            return None, None
        if current is not None:
            d = np.abs(np.asarray(evt.landing_mm, dtype=float)[:2]
                       - np.asarray(current.landing_mm, dtype=float)[:2])
            if float(np.max(d)) <= REAIM_ASK_TOL_MM:
                return reason, None
        if (evt.key, 'REAIM_' + reason) in self._logged:
            return reason, None
        self._logged.add((evt.key, 'REAIM_' + reason))
        self.reaims_declined[evt.key] = self.reaims_declined.get(evt.key, 0) + 1
        while len(self.reaims_declined) > 64:
            self.reaims_declined.popitem(last=False)
        return reason, (
            'HUMAN-CATCH-REAIM-DECLINED %s id %d seq %d rev %d: lead %.3f s '
            '(min %.3f s), installed %d of %d; the Catch keeps its committed '
            'aim (logged once per Throw)'
            % (reason, evt.key[0], evt.key[1], evt.revision, lead,
               self.reaim_min_lead_s, int(installed),
               self.max_reaims_per_throw))

    def reaim_target(self, evt: HumanThrowEvt, now_s: float
                     ) -> Tuple[HumanThrowEvt, Optional[str]]:
        """A later revision of the CLAIMED key, as the live CATCH's re-aim
        should see it at ``now_s``: :meth:`landing_corrected`, then
        :meth:`drag_corrected` unless :meth:`learned_replaces_drag`, then
        :meth:`corrected_aim` (:meth:`edge_aim`, bounded so the corrections
        never turn a Fit within edge reach into a refusal: the same rules as
        the first plan; BUG-208), and a
        log line the first time this key's re-aim target is clipped (None
        otherwise; revisions arrive every Mocap frame)."""
        fit_evt = evt
        learned = self.landing_corrected(evt)
        evt = (learned if self.learned_replaces_drag(evt.key) else
               self.drag_corrected(learned, evt.landing_time_s - float(now_s)))
        aimed, outside, clipped, bounded = self.corrected_aim(fit_evt, evt)
        if not clipped or (evt.key, 'EDGE_REAIM') in self._logged:
            return aimed, None
        self._logged.add((evt.key, 'EDGE_REAIM'))
        return aimed, self._edge_line(
            'REAIM', fit_evt, evt, aimed, outside, bounded,
            ' (logged once per Throw)')

    def _claim(self, evt, lead, dist) -> Decision:
        self._seen[evt.key] = PLAN
        self.claimed_key = evt.key
        if self.exchange is not None:
            self._claimed_fit = evt      # the raw Fit, before any correction
        self.claimed += 1
        self.phase = CATCHING
        if self.joined_mode:
            # I-EXCH-2: the joined Throw freezes the Partner point at THIS
            # claim, from a mean that already holds this lob's origin
            # (on_executor_done's call then finds nothing left to record)
            self._record_origin()
        plan_fit = tuple(float(v) for v in evt.landing_mm)
        fit_evt = evt
        learned = self.landing_corrected(evt)
        learned_line = None
        law = self.law_for(evt.key)
        if law is not None:
            learned_line = format_learned_line(
                evt, plan_fit, law,
                self.corrections.get(evt.key) if learned is not evt else None)
        evt = (learned if self.learned_replaces_drag(evt.key)
               else self.drag_corrected(learned, lead))
        aimed, outside, clipped, bounded = self.corrected_aim(fit_evt, evt)
        if not clipped:
            return Decision(PLAN, 'OK', evt.key, lead, dist, learned_line,
                            evt=evt, plan_fit_mm=plan_fit)
        self.edge_aims += 1
        if bounded:
            self.correction_bounded += 1
        return Decision(
            PLAN, 'OK', evt.key, lead, dist,
            self._edge_line(
                'AIM', fit_evt, evt, aimed, outside, bounded,
                '' if learned_line is None else '; ' + learned_line),
            evt=aimed, fit_mm=tuple(float(v) for v in evt.landing_mm),
            outside_mm=outside, plan_fit_mm=plan_fit)

    def poll(self, now_s: float,
             prev_caught: Optional[bool] = None) -> Optional[Decision]:
        """The plan window for a held key, called every tick: None while
        nothing is held or its lead is still above ``plan_lead_s``; else the
        held key is resolved ONCE from its LATEST revision -- PLAN (the policy
        moves to CATCHING), or IGNORE with the reason (``NOT_AT_ROBOT`` if the
        revisions walked it out of association, ``LEAD_TOO_SHORT`` if the
        window was first seen below ``first_lead_s``), logged once.

        Chained mode, phase JOINED (:meth:`_chain_poll`): ``prev_caught`` is
        the streaming Ball's CAUGHT evidence at this tick (True / False /
        None unknown); only True opens the chain."""
        evt = self.pending
        if evt is not None and self.phase == JOINED and self.chained_mode:
            return self._chain_poll(evt, now_s, prev_caught)
        if evt is None or self.phase != WAITING:
            return None
        now = float(now_s)
        lead = float(evt.landing_time_s) - now
        if lead > self.plan_lead_s:
            return None
        self.pending = None
        xy = np.asarray(evt.landing_mm, dtype=float)[:2]
        dist = float(np.linalg.norm(xy - self.wait_xy_mm))
        if dist > self.assoc_radius_mm:
            self._seen[evt.key] = NOT_AT_ROBOT
            return self._decline(evt, NOT_AT_ROBOT, now, lead, dist,
                                 'Landing %.0f mm from the wait Site > %.0f '
                                 '(not thrown at the robot)'
                                 % (dist, self.assoc_radius_mm))
        if not lead >= self.first_lead_s:
            self._seen[evt.key] = LEAD_TOO_SHORT
            return self._decline(evt, LEAD_TOO_SHORT, now, lead, dist,
                                 'lead %.3f s < first-plan lead %.3f s'
                                 % (lead, self.first_lead_s))
        return self._claim(evt, lead, dist)

    # -- 3B2H chained exchange (ExchangeConfig.chained) ----------------------

    @property
    def chained_mode(self) -> bool:
        """The chained exchange is on (``human_exchange_chained``)."""
        return self.joined_mode and bool(self.exchange.chained)

    def _chain_t_release(self) -> Optional[float]:
        """The streaming joined Segment's scheduled release (absolute s), or
        None outside phase JOINED."""
        cj = self.current_joined
        if self.phase != JOINED or cj is None or cj.point_throw is None:
            return None
        return float(cj.point_throw.t_release_abs_s)

    def _chain_is_person(self, evt) -> bool:
        """True when the identity rule classifies ``evt``'s flight as the
        owner's lob (:data:`exchange.ORIGIN_PERSON`).  Only such a key is
        held in phase JOINED: with ``own_throw_window`` forced off in chained
        mode, a key of UNKNOWN origin (a Fit not yet descending, or not
        finite) would otherwise be held and planned like a lob, where today
        it is BUSY for good (I-HX-OWN-1's identity rule, nothing else)."""
        x = self.exchange
        org = xc.flight_origin(
            evt.landing_mm, evt.landing_vel_mm_s, evt.landing_time_s,
            getattr(evt, 'flight_start_s', float('nan')),
            x.own_origin_margin_mm, x.own_floor_z_mm, self.workspace_half_mm)
        return org.kind == xc.ORIGIN_PERSON

    def _chain_event(self, evt, now, lead, dist) -> Decision:
        """A new key in phase JOINED, chained mode, nothing held: rule B as
        in WAITING (revision 0, Fit age, first lead), then the chain's own
        rule: touch-down at least ``chain_delta_min_s`` after the streaming
        Ball's scheduled release, else :data:`exchange.CHAIN_TOO_EARLY`
        (final for the key).  Passing keys are HELD (PENDING): the plan
        instant is :meth:`_chain_poll`'s."""
        x = self.exchange
        if int(evt.revision) != 0:
            self._seen[evt.key] = NOT_FIRST_REVISION
            return self._decline(evt, NOT_FIRST_REVISION, now, lead, dist,
                                 'revision %d is not the first of its key'
                                 % evt.revision)
        if float(evt.fit_age_s) > self.max_fit_age_s:
            self._seen[evt.key] = STALE_FIT
            return self._decline(evt, STALE_FIT, now, lead, dist,
                                 'Fit age %.3f s > %.3f s'
                                 % (evt.fit_age_s, self.max_fit_age_s))
        if not lead >= self.first_lead_s:
            self._seen[evt.key] = LEAD_TOO_SHORT
            return self._decline(evt, LEAD_TOO_SHORT, now, lead, dist,
                                 'lead %.3f s < first-plan lead %.3f s'
                                 % (lead, self.first_lead_s))
        t_rel = self._chain_t_release()
        delta = float(evt.landing_time_s) - t_rel
        if not delta >= float(x.chain_delta_min_s):
            return self._chain_too_early(evt, now, lead, dist, delta, t_rel)
        self._seen[evt.key] = PENDING
        self.pending = evt
        L = xc.chain_plan_lead_s(delta, x)
        return Decision(
            PENDING, PENDING, evt.key, lead, dist,
            'HUMAN-EXCHANGE-CHAIN-PENDING id %d seq %d: touch-down %.3f s '
            'after the release at t=%.3f (lead %.3f s); %s'
            % (evt.key[0], evt.key[1], delta, t_rel, lead,
               ('chained Catch planned at lead %.3f s' % L) if L is not None
               else ('Delta > %.2f s: planned as an ordinary lob once '
                     'WAITING' % float(x.chain_delta_max_s))))

    def _chain_too_early(self, evt, now, lead, dist, delta, t_rel):
        self._seen[evt.key] = xc.CHAIN_TOO_EARLY
        self.chain_declines[xc.CHAIN_TOO_EARLY] += 1
        return self._decline(evt, xc.CHAIN_TOO_EARLY, now, lead, dist,
                             'touch-down %.3f s after the release of the Ball '
                             'in the Cup (t=%.3f) < %.3f s (chain_delta_min_s);'
                             ' lead %.3f s: lob later'
                             % (delta, t_rel,
                                float(self.exchange.chain_delta_min_s), lead))

    def _chain_poll(self, evt, now_s, prev_caught) -> Optional[Decision]:
        """The plan instant of a key held in phase JOINED (chained mode),
        from its LATEST revision.  Delta under the minimum: CHAIN_TOO_EARLY;
        over ``chain_delta_max_s``: stays held (an ordinary lob once
        WAITING, today's :meth:`poll`); else waits while the lead is above
        L* (:func:`exchange.chain_plan_lead_s`: the plan instant, a fixed
        time before the streaming Ball's release whatever Delta is), and at
        the first poll at or under it: lead under ``chain_min_plan_lead_s``
        -> CHAIN_MISSED_INSTANT, ``prev_caught`` not True -> CHAIN_NOT_OPEN,
        else the CHAINED claim: the streaming Ball's joined bookkeeping is
        closed (a CAUGHT Throw), phase JOINED -> CATCHING for this lob and
        the PLAN carries ``chained`` and ``window_open_abs_s`` (the release +
        :data:`exchange.CHAIN_CATCH_OPEN_AFTER_RELEASE_S`)."""
        x = self.exchange
        now = float(now_s)
        t_rel = self._chain_t_release()
        if t_rel is None:
            return None
        lead = float(evt.landing_time_s) - now
        xy = np.asarray(evt.landing_mm, dtype=float)[:2]
        dist = float(np.linalg.norm(xy - self.wait_xy_mm))
        delta = float(evt.landing_time_s) - t_rel
        if dist > self.assoc_radius_mm:
            self.pending = None
            self._seen[evt.key] = NOT_AT_ROBOT
            return self._decline(evt, NOT_AT_ROBOT, now, lead, dist,
                                 'Landing %.0f mm from the wait Site > %.0f '
                                 '(not thrown at the robot)'
                                 % (dist, self.assoc_radius_mm))
        if not delta >= float(x.chain_delta_min_s):
            self.pending = None
            return self._chain_too_early(evt, now, lead, dist, delta, t_rel)
        L = xc.chain_plan_lead_s(delta, x)
        if L is None or lead > L:
            return None
        self.pending = None
        if lead < float(x.chain_min_plan_lead_s) - 1e-9:   # float sums
            self._seen[evt.key] = xc.CHAIN_MISSED_INSTANT
            self.chain_declines[xc.CHAIN_MISSED_INSTANT] += 1
            return self._decline(evt, xc.CHAIN_MISSED_INSTANT, now, lead, dist,
                                 'lead %.3f s at the first poll at or after '
                                 'the plan instant (lead %.3f s) < %.3f s '
                                 '(chain_min_plan_lead_s; Delta %.3f s after '
                                 'the release at t=%.3f): too little lead '
                                 'left for the joined upgrade'
                                 % (lead, L, float(x.chain_min_plan_lead_s),
                                    delta, t_rel))
        if prev_caught is not True:
            self._seen[evt.key] = xc.CHAIN_NOT_OPEN
            self.chain_declines[xc.CHAIN_NOT_OPEN] += 1
            return self._decline(evt, xc.CHAIN_NOT_OPEN, now, lead, dist,
                                 'the Ball in the Cup has no CAUGHT evidence '
                                 '(%s) at the plan instant (lead %.3f s, Delta '
                                 '%.3f s): no chain on an unconfirmed Ball'
                                 % (prev_caught, lead, delta))
        # the streaming Ball: a CAUGHT joined Throw, booked now (its record
        # still ends with its release and tail, now followed by this Catch)
        self.joined_caught += 1
        self.chained_planned += 1
        self.current_joined = None
        d = self._claim(evt, lead, dist)
        line = ('HUMAN-EXCHANGE-CHAINED id %d seq %d: lead %.3f s (plan lead '
                '%.3f s), touch-down %.3f s after the release at t=%.3f; its '
                'verdict window opens at t=%.3f'
                % (evt.key[0], evt.key[1], lead, L, delta, t_rel,
                   t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S))
        return dataclasses.replace(
            d, chained=True,
            window_open_abs_s=t_rel + xc.CHAIN_CATCH_OPEN_AFTER_RELEASE_S,
            log=line if d.log is None else line + '; ' + d.log)

    def chain_unwind(self, cj) -> None:
        """The chained Catch moved nothing (its compile or its plain install
        was refused, `on_executor_done` already took it to WAITING): undo the
        claim's bookkeeping of the streaming Ball B EXACTLY (phase back to
        JOINED, ``current_joined`` = ``cj``, B's ``joined_caught`` taken back)
        so B's joined Segment streams on to its rest tail and B's outcome is
        booked once, by :meth:`_joined_done` at its record end (I-EXCH-5).
        ``chained_planned`` keeps the attempt (a chained plan was compiled
        or asked for).  Raises outside WAITING or without ``cj``."""
        if self.phase != WAITING or cj is None:
            raise ValueError('chain_unwind in phase %s (cj %s)'
                             % (self.phase, cj is not None))
        self.phase = JOINED
        self.current_joined = cj
        self.joined_caught -= 1

    # -- phase transitions --------------------------------------------------

    def opening_done(self) -> None:
        """The opening REST is at rest at W: OPENING -> WAITING."""
        if self.phase != OPENING:
            raise ValueError('opening_done in phase %s' % self.phase)
        self.phase = WAITING

    def finished(self, planned: Optional[int] = None) -> bool:
        """True once ``n_throws`` events have been counted AND the machine is
        back in WAITING (a bounded Attempt ends between Throws, never in one).
        ``planned`` is the node's count of plans the planner ACCEPTED: compiled
        (a claim the compile refused is not one) and not refused at install
        with nothing moved (2026-12-06: refused Throws leave the cap; the
        result line still reports them).  Omitted, the policy's own claimed
        count stands."""
        n = self.claimed if planned is None else int(planned)
        return (self.n_throws > 0 and n >= self.n_throws
                and self.phase == WAITING)

    def on_executor_done(self, code: str, moved: bool = True,
                         caught: Optional[bool] = None,
                         ready_at_w: bool = False) -> Outcome:
        """The per-Throw executor ended with ``code`` (``moved`` False when
        the install was refused and nothing was commanded).  CATCHING ->
        HOLDING (caught), RETURNING (missed or refused after a move), WAITING
        (refused, nothing moved), or END_ATTEMPT (rule E: any code outside
        the allowlist).  The refusal itself moves nothing; after a
        ``TILT_PIN`` at a held Tilt the node then re-seats the Platform in
        place once the lob has landed (:meth:`begin_reseat`, 2026-12-06), a
        separate REST it logs as ``HUMAN-CATCH-RESEAT``.

        Rule H (throw-back mode only): ``caught`` is the Catch's VERDICT (the
        node's ``human_caught`` count moved: CAUGHT; False or None: NOT
        CONFIRMED, never thrown).  The claimed lob's origin enters the
        Partner point's mean here, whatever the code."""
        if self.phase == JOINED:
            return self._joined_done(str(code), moved, caught, ready_at_w)
        if self.phase != CATCHING:
            raise ValueError('on_executor_done in phase %s' % self.phase)
        code = str(code)
        if self.exchange is not None:
            self._record_origin()
        if code in CAUGHT_CODES:
            self.phase = HOLDING
            self._empty_since_s = None
            if self.exchange is not None:
                self._caught_verdict = bool(caught)
                self._seated_since_s = None
                self._throw_spent = False
            return Outcome(TO_HOLDING, code)
        if code not in CONTINUE_CODES:
            self.phase = WAITING
            return Outcome(END_ATTEMPT, code,
                           'HUMAN-CATCH-ENDED %s: not an allowlisted per-Throw '
                           'code (rule E)' % code)
        if moved:
            self.phase = RETURNING
            return Outcome(TO_RETURNING, code)
        self.phase = WAITING
        return Outcome(TO_WAITING, code,
                       'HUMAN-CATCH-REFUSED %s (nothing moved)' % code)

    def observe_cup(self, state: str, now_s: float) -> bool:
        """Rule F: feed the debounced cup in HOLDING.  Returns True (and
        moves to RETURNING) once the cup has read EMPTY continuously for
        ``clear_s``.  SEATED restarts the debounce; UNKNOWN is NOT empty and
        restarts it too (C-POSSESS-1)."""
        if self.phase != HOLDING:
            return False
        if self.exchange is not None:
            # rule H: the SEATED run; EMPTY and UNKNOWN both break it
            if state == CUP_SEATED:
                if self._seated_since_s is None:
                    self._seated_since_s = float(now_s)
            else:
                self._seated_since_s = None
        if state != CUP_EMPTY:
            self._empty_since_s = None
            return False
        if self._empty_since_s is None:
            self._empty_since_s = float(now_s)
        if float(now_s) - self._empty_since_s >= self.clear_s:
            self.phase = RETURNING
            self._empty_since_s = None
            return True
        return False

    # -- rule H: the Throw back ------------------------------------------------

    def _record_origin(self) -> None:
        """The claimed lob's origin (its latest raw revision run backwards
        to ``point_z_mm``) into the Partner point's mean; logged in
        :attr:`origins` (None when the Fit never rose that high)."""
        evt = self._claimed_fit
        self._claimed_fit = None
        if evt is None:
            return
        o = xc.lob_origin_xy(xc.LobFit.of(evt), self.exchange.point_z_mm)
        self.partner.add(o)
        self.origins.append((evt.key, None if o is None
                             else (float(o[0]), float(o[1]))))

    def origin_line(self) -> Optional[str]:
        """``HUMAN-EXCHANGE-ORIGIN`` for the last recorded lob, or None."""
        if self.exchange is None or not self.origins:
            return None
        key, o = self.origins[-1]
        p = self.partner.point_mm()
        return ('HUMAN-EXCHANGE-ORIGIN id %d seq %d: %s; Partner point now '
                '(%.0f, %.0f, %.0f) mm, mean of %d'
                % (key[0], key[1],
                   'no origin (the Fit never rose to z %.0f mm)'
                   % self.exchange.point_z_mm if o is None else
                   'origin (%.0f, %.0f) mm at z %.0f'
                   % (o[0], o[1], self.exchange.point_z_mm),
                   p[0], p[1], p[2], self.partner.n))

    def exchange_due(self, now_s: float, record_ended: bool) -> bool:
        """Rule H's trigger, polled in HOLDING: True when the Catch was
        CAUGHT, this Catch's one try is not spent, the debounced cup has read
        SEATED continuously for ``dwell_s`` and ``record_ended`` (the node:
        the CATCH's record has ended, so the MAGAZINE plans from rest).
        Always False outside throw-back mode."""
        if (self.exchange is None or self.phase != HOLDING
                or not self._caught_verdict or self._throw_spent
                or self._seated_since_s is None or not record_ended):
            return False
        # 1 ns of slack: instants are float sums of node ticks
        return (float(now_s) - self._seated_since_s
                >= self.exchange.dwell_s - 1e-9)

    def begin_throw(self, now_s: float) -> 'xc.ExchangeThrow':
        """HOLDING -> THROWING with the Partner point FROZEN, or, when the
        point or the Apex is out of bounds, a refused Throw: the Ball is held
        (phase stays HOLDING, this Catch's try is spent, rule F returns).
        Call only when :meth:`exchange_due` is True."""
        if not self.exchange_due(now_s, True):
            raise ValueError('begin_throw when no Throw is due (phase %s)'
                             % self.phase)
        x = self.exchange
        self._throw_spent = True
        point = self.partner.point_mm()
        w = self.wait_xy_mm
        rel = (float(w[0]), float(w[1]), float(xc.st.RELEASE_CUP_Z_MM))
        rest = (float(w[0]), float(w[1]), float(xc.st.REST_CUP_Z_MM))
        # FEAT-83: a point beyond the reach limit is aimed at the limit along
        # the same bearing (same z) BEFORE the bounds check and the planner,
        # so the Throw is the one already admitted for a person standing
        # exactly at the limit; every other bound still refuses by name.
        req = (float(point[0]), float(point[1]), float(point[2]))
        pt, req_dist = xc.clamp_partner_point(req, w, x.bounds)
        point = pt
        clamp_log = ''
        if req_dist is not None:
            lim = float(x.bounds.point_max_mm)
            clamp_log = ('HUMAN-EXCHANGE-POINT-CLAMPED: Partner point %.0f mm '
                         'from the wait Site, aiming %.0f mm along the same '
                         'bearing (%.0f mm short)'
                         % (req_dist, lim, req_dist - lim))
        bad = xc.partner_point_refusal(point, w, x.apex_m, x.bounds,
                                       self._plane_z_mm)
        if bad is not None:
            line = 'HUMAN-EXCHANGE-THROW-REFUSED %s: %s; Ball held' % bad
            self.throw_refusals.append((bad[0], line))
            return xc.ExchangeThrow(False, bad[0], pt, x.apex_m, rel, rest,
                                    x.release_lead_s, self.partner.n, line)
        flight = xc.flight_to_point_s(rel[2], pt[2], x.apex_m,
                                      self._plane_z_mm)
        d = float(np.hypot(pt[0] - w[0], pt[1] - w[1]))
        line = ('HUMAN-EXCHANGE-THROW to the Partner point (%.0f, %.0f, %.0f) '
                'mm (mean of %d origin%s), %.0f mm from W at bearing %.0f '
                'deg, Apex %.2f m, flight %.3f s, release %.2f s after the '
                'install' % (pt[0], pt[1], pt[2], self.partner.n,
                             '' if self.partner.n == 1 else 's', d,
                             xc.bearing_deg(w, pt), x.apex_m, flight,
                             x.release_lead_s))
        self.current_throw = xc.ExchangeThrow(
            True, 'OK', pt, x.apex_m, rel, rest, x.release_lead_s,
            self.partner.n, line, flight_s=flight,
            requested_mm=(req if req_dist is not None else None),
            clamp_log=clamp_log)
        self.phase = THROWING
        return self.current_throw

    def throw_installed(self, t_install_s: float, t_release_s: float) -> None:
        """The Throw back was accepted at ``t_install_s`` and releases at
        ``t_release_s`` (absolute): opens the OWN_THROW window to release +
        the flight to the floor + ``own_throw_tail_s``
        (`exchange.own_throw_window_end_s`)."""
        if self.phase != THROWING or self.current_throw is None:
            raise ValueError('throw_installed in phase %s' % self.phase)
        self.thrown += 1
        thr = self.current_throw
        # the window follows the own Ball down to the floor, not only to the
        # Partner point (2026-12-12: WAITING may begin at the record's end,
        # about release + 0.9 s; `exchange.own_throw_window_end_s`)
        self._own_window = (float(t_install_s), xc.own_throw_window_end_s(
            t_release_s, thr.release_site_mm[2], thr.apex_m,
            self.exchange.own_throw_tail_s, self._plane_z_mm))

    def throw_refused(self, code: str) -> Outcome:
        """The Throw back's install was refused with nothing moved:
        THROWING -> HOLDING (Ball held, no retry; rule F) for a code in
        :data:`EXCHANGE_HOLD_CODES`, else END_ATTEMPT (the Ball held at
        rest; phase WAITING so the goal can end)."""
        if self.phase != THROWING:
            raise ValueError('throw_refused in phase %s' % self.phase)
        code = str(code)
        self.current_throw = None
        if code in EXCHANGE_HOLD_CODES:
            self.phase = HOLDING
            self._empty_since_s = None
            line = ('HUMAN-EXCHANGE-THROW-REFUSED %s (nothing moved); Ball '
                    'held' % code)
            self.throw_refusals.append((code, line))
            return Outcome(TO_HOLD, code, line)
        self.phase = WAITING
        return Outcome(END_ATTEMPT, code,
                       'HUMAN-EXCHANGE-ENDED %s: not an allowlisted Throw-back '
                       'refusal (rule H); Ball held at rest' % code)

    def throw_done(self, ready_at_w: bool = False) -> Outcome:
        """The Throw back's Segment has ended at rest at W.

        ``ready_at_w`` (the node: the record ended at rest, Level, at the
        wait Site, with the Hand measured at REST; owner decision
        2026-12-12, "skip the padded rest") and this goal Level with W not
        about to move (:attr:`level_return`, and :meth:`target_wait_xy_mm`
        within ``wait_deadband_mm`` of W, so :meth:`begin_return` would
        return to the same W and change nothing): THROWING -> WAITING
        directly, ``TO_WAITING``.  The RETURN REST would only hold the
        Platform where it already is for ``max(return_s, FLOOR_LIFT_S)``,
        declining every lob BUSY meanwhile (4 lobs on 2026-12-12).
        Otherwise THROWING -> RETURNING (the RETURN REST re-levels at W,
        I-LEVEL-4), ``TO_RETURNING``, as before."""
        if self.phase != THROWING:
            raise ValueError('throw_done in phase %s' % self.phase)
        self.current_throw = None
        if (ready_at_w and self.level_return
                and float(np.linalg.norm(self.target_wait_xy_mm()
                                         - self.wait_xy_mm))
                < self.wait_deadband_mm):
            self.phase = WAITING
            self._retilt_from = None
            return Outcome(TO_WAITING, 'THROWN')
        self.phase = RETURNING
        return Outcome(TO_RETURNING, 'THROWN')

    # -- I-EXCH-2: the joined exchange Throw ----------------------------------

    @property
    def joined_mode(self) -> bool:
        """The joined Throw is on (``human_exchange_joined``)."""
        return self.exchange is not None and bool(self.exchange.joined)

    def begin_joined(self, evt: HumanThrowEvt) -> 'xc.JoinedThrow':
        """Freeze THIS lob's joined Throw at the claim (phase CATCHING, right
        after a PLAN decision; ``evt`` is the Decision's aimed event): the
        Partner point from the mean that now holds this lob's origin, the
        release at the aimed Landing xy ``joined_dwell_s`` after its
        touch-down, the rest at W.  The claim-time reasons (a held Tilt, the
        point outside the bounds measured from the release xy) are listed
        at once; any of them = the fallback (:meth:`_joined_fallback`), the
        plain Catch this lob was already claimed for.  No solve here: the
        node checks the whole Segment next (:meth:`joined_checked`)."""
        if not self.joined_mode or self.phase != CATCHING:
            raise ValueError('begin_joined in phase %s (joined %s)'
                             % (self.phase, self.joined_mode))
        x = self.exchange
        point = self.partner.point_mm()
        land = np.asarray(evt.landing_mm, dtype=float).reshape(3)
        # the release xy is the caught xy pulled in to +-60 mm and the aim is
        # capped at 550 mm toward the stand (exchange.joined_geometry, J+)
        # 3B2H lateral separation (0 = today): the release offset is frozen
        # as a vector across the bearing W -> stand
        rel_off = (None if float(x.release_lateral_mm) == 0.0 else
                   float(x.release_lateral_mm)
                   * xc.lateral_unit(self.wait_xy_mm, point[:2]))
        geo = xc.joined_geometry(land, point, rel_off, x.aim_lateral_mm)
        rel_xy = geo.release_xy_mm
        pt3 = (float(point[0]), float(point[1]), float(point[2]))
        aim = geo.aim_mm
        reasons = xc.joined_refusals(rel_xy, point, x.apex_m, x.bounds,
                                     self._plane_z_mm, tilted=self.tilted,
                                     require_check=False,
                                     aim_lateral_mm=x.aim_lateral_mm)
        pt = None
        if not reasons:
            try:
                pt = xc.joined_point_throw(
                    land, float(evt.landing_time_s), point, x.apex_m,
                    x.joined_dwell_s, self.wait_xy_mm, x.joined_rest_tail_s,
                    self._plane_z_mm, release_offset_mm=rel_off,
                    aim_lateral_mm=x.aim_lateral_mm)
            except ValueError as exc:
                reasons = ((xc.JOINED_CONFIG, str(exc)),)
        line = ('HUMAN-EXCHANGE-JOINED id %d seq %d: Catch at (%.0f, %.0f) '
                'mm, release at (%.0f, %.0f) mm %.2f s later toward the '
                'Partner point (%.0f, %.0f, %.0f) mm, %.0f mm from the '
                'release xy; aim (%.0f, %.0f, %.0f) mm, %.0f mm short of the '
                'Partner point; Apex %.2f m, tail %.2f s'
                % (evt.key[0], evt.key[1], land[0], land[1], rel_xy[0],
                   rel_xy[1], x.joined_dwell_s, pt3[0], pt3[1], pt3[2],
                   float(np.hypot(pt3[0] - rel_xy[0], pt3[1] - rel_xy[1])),
                   aim[0], aim[1], aim[2], geo.short_mm,
                   x.apex_m, x.joined_rest_tail_s))
        self.current_joined = xc.JoinedThrow(pt, tuple(reasons), pt3,
                                             rel_xy, line, aim_mm=aim,
                                             short_mm=float(geo.short_mm))
        if reasons:
            return self._joined_fallback(evt.key, reasons)
        return self.current_joined

    def joined_checked(self, key, check) -> 'xc.JoinedThrow':
        """Fold the whole-Segment check (``executor.check_segment`` at the
        live Sitting limits) into THIS lob's joined Throw through THE
        I-EXCH-2 verdict (:func:`exchange.joined_refusals`): no reason left =
        CATCHING -> JOINED (install the joined CATCH); any = the fallback,
        phase stays CATCHING for the plain Catch."""
        cj = self.current_joined
        if cj is None or not cj.ok or self.phase != CATCHING:
            raise ValueError('joined_checked with no joined Throw pending '
                             '(phase %s)' % self.phase)
        x = self.exchange
        reasons = xc.joined_refusals(cj.release_xy_mm, cj.point_mm, x.apex_m,
                                     x.bounds, self._plane_z_mm,
                                     tilted=self.tilted, check=check,
                                     aim_lateral_mm=x.aim_lateral_mm)
        if reasons:
            self.current_joined = dataclasses.replace(cj, refusals=reasons)
            return self._joined_fallback(key, reasons)
        self.phase = JOINED
        self.joined_planned += 1
        return cj

    def _joined_fallback(self, key, reasons) -> 'xc.JoinedThrow':
        """The joined plan is refused for this lob (decision 6): log every
        reason once and leave the lob on the flown path (phase CATCHING, a
        plain Catch, then the stand-still MAGAZINE Throw back on a CAUGHT
        verdict).  Never a partial plan: nothing of the joined Throw is
        kept."""
        cj = self.current_joined
        line = ('HUMAN-EXCHANGE-JOINED-REFUSED id %d seq %d: %s; falling '
                'back to the stand-still Throw back (this lob: the plain '
                'Catch, then the MAGAZINE Throw back on a CAUGHT verdict)'
                % (key[0], key[1], xc.format_joined_refusals(reasons)))
        self.joined_fallbacks.append((tuple(r[0] for r in reasons), line))
        self.current_joined = None
        return dataclasses.replace(cj, point_throw=None,
                                   refusals=tuple(reasons), log=line)

    def joined_installed(self, t_install_s: float) -> None:
        """The joined CATCH was accepted at ``t_install_s``: the OWN_THROW
        window (the backstop behind I-HX-OWN-1's identity rule, which
        already declines a flight that began at the Cup) opens now and
        follows the release down to the floor."""
        if self.phase != JOINED or self.current_joined is None:
            raise ValueError('joined_installed in phase %s' % self.phase)
        pt = self.current_joined.point_throw
        self._own_window = (float(t_install_s), xc.own_throw_window_end_s(
            float(pt.t_release_abs_s), float(pt.release_z_mm),
            self.exchange.apex_m, self.exchange.own_throw_tail_s,
            self._plane_z_mm))

    def _joined_done(self, code: str, moved: bool, caught: Optional[bool],
                     ready_at_w: bool) -> Outcome:
        """The joined Segment's executor ended (from JOINED).  Owner decision
        2: a missed Catch strokes EMPTY and the goal carries on.  Caught
        (``code`` in :data:`CAUGHT_CODES` or the node's verdict ``caught``):
        a Ball thrown; another allowlisted code after a move: an empty
        stroke; refused with nothing moved: ``TO_PLAIN`` (phase CATCHING,
        the node plans this lob's plain Catch now); outside the allowlist:
        END_ATTEMPT.  The lob ends at rest at W: WAITING directly when
        ``ready_at_w`` and W stays (the :meth:`throw_done` rule), else
        RETURNING."""
        cj = self.current_joined
        self.current_joined = None
        if not moved and code in CONTINUE_CODES:
            self.phase = CATCHING
            # nothing was installed: the OWN_THROW window the commit opened
            # has no Throw behind it (the fallback opens its own at the
            # MAGAZINE install)
            self._own_window = None
            key = (-1, -1) if self.claimed_key is None else self.claimed_key
            self.current_joined = cj
            self._joined_fallback(key, ((xc.JOINED_PLAN, 'the joined install '
                                         'was refused %s' % code),))
            return Outcome(TO_PLAIN, code)
        if code not in CONTINUE_CODES and code not in CAUGHT_CODES:
            self.phase = WAITING
            return Outcome(END_ATTEMPT, code,
                           'HUMAN-EXCHANGE-ENDED %s: not an allowlisted joined '
                           'code (rule E)' % code)
        if bool(caught) or (caught is None and code in CAUGHT_CODES):
            self.joined_caught += 1
            tag = 'JOINED_THROWN'
        elif code in CAUGHT_CODES:
            # COMPLETED with the node's verdict False: the Hand stroked; a
            # Ball, if one seated unseen, was thrown
            self.joined_unconfirmed += 1
            tag = 'JOINED_NOT_CONFIRMED'
        else:
            self.empty_strokes += 1
            tag = 'JOINED_EMPTY'
        if (ready_at_w and self.level_return
                and float(np.linalg.norm(self.target_wait_xy_mm()
                                         - self.wait_xy_mm))
                < self.wait_deadband_mm):
            self.phase = WAITING
            self._retilt_from = None
            return Outcome(TO_WAITING, tag)
        self.phase = RETURNING
        return Outcome(TO_RETURNING, tag)

    def own_track_ids(self, since_s: float) -> List[int]:
        """Track ids of the keys declined OWN_THROW at or after ``since_s``
        (the node passes this Throw's install instant): the Throw back's own
        Ball as the Tracker saw it, the track its miss is scored on.  A key
        only the window declined although its origin said PERSON
        (``OWN-THROW-BACKSTOP``) is a partner lob, not the robot's Ball, and
        is left out."""
        return sorted({int(k[0]) for k, t in self._own_keys.items()
                       if t >= float(since_s)
                       and self._own_rules[k][1].kind != xc.ORIGIN_PERSON})

    def mean_landing_xy(self) -> Optional[np.ndarray]:
        """The mean of the last ``mean_n`` recorded Landings, or None."""
        if not self._landings:
            return None
        pts = list(self._landings.values())[-self.mean_n:]
        return np.mean(np.asarray(pts, dtype=float), axis=0)

    def target_wait_xy_mm(self) -> np.ndarray:
        """Where W WOULD go now: the mean (home with no Landings) clamped to
        ``wait_radius_mm`` about home, then into the workspace box."""
        m = self.mean_landing_xy()
        if m is None:
            return self.home_xy_mm.copy()
        off = m - self.home_xy_mm
        n = float(np.linalg.norm(off))
        if n > self.wait_radius_mm:
            off = off * (self.wait_radius_mm / n)
        return np.clip(self.home_xy_mm + off, -self.workspace_half_mm,
                       self.workspace_half_mm)

    def return_done(self) -> None:
        """The RETURNING REST is at rest: RETURNING -> WAITING."""
        if self.phase != RETURNING:
            raise ValueError('return_done in phase %s' % self.phase)
        self.phase = WAITING
        self._retilt_from = None     # installed and at rest: nothing to undo

    def begin_reseat(self) -> np.ndarray:
        """WAITING -> RETURNING for an in-place re-seat REST (2026-12-06):
        the node's safety net after a ``TILT_PIN`` refusal at a held Tilt.
        Returns the CURRENT W (never moved here: the Platform is already
        there, the REST only re-levels it at W, I-LEVEL-4).  Raises in any
        other phase, or with an event pending (a lob in flight is never
        re-seated under)."""
        if self.phase != WAITING or self.pending is not None:
            raise ValueError('begin_reseat in phase %s (pending %s)'
                             % (self.phase, self.pending is not None))
        self._retilt_from = None     # a re-seat never retilts (I-LEVEL-5)
        self.phase = RETURNING
        return self.wait_xy_mm.copy()

    def begin_return(self) -> Tuple[np.ndarray, bool]:
        """On entering RETURNING: ``(xy the REST should go to, moved)``.  W is
        updated only here and only when the clamped mean moved at least
        ``wait_deadband_mm`` from the current W; otherwise the REST returns to
        the current W."""
        tgt = self.target_wait_xy_mm()
        if float(np.linalg.norm(tgt - self.wait_xy_mm)) >= self.wait_deadband_mm:
            self.wait_xy_mm = tgt
            self._retilt()
            return tgt.copy(), True
        self._retilt()
        return self.wait_xy_mm.copy(), False
