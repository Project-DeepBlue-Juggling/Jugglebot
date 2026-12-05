"""The single canonical feasibility gate for all platform motion.

Every plan constructor in ``planner.py`` calls :func:`validate` before returning,
so **nothing that moves the platform bypasses this gate** — that single-enforcement
-point property is what makes the loud-rejection guarantee hold (see the MVP plan's
"single most load-bearing convention").

Phase 2 scope (this file): the **full** gate. In order (first failure wins the
``code``):

1. **Geometry** per dense sample (80/segment default; shaped plans floored at 1600 —
   see ``_SHAPED_VALIDATE_SAMPLES``): non-finite reject (``UNREACHABLE``);
   leg extensions within the hard stroke margins (``WORKSPACE``); Jacobian
   condition number under the workspace hard bound (``UNREACHABLE`` — a
   near-singular pose is unrealisable no matter the timing).
2. **Leg kinematic peaks** via the ``ik_solver`` Jacobian chain: peak leg velocity
   (``LIMIT_VEL``), acceleration (``LIMIT_ACC``), and jerk (``LIMIT_JERK``, from
   the finite difference of the analytic leg acceleration — a second-order-accurate
   stand-in for the third difference of leg position).
3. **Knot-step bound** (``STEP_BOUND``): the actual wire ``u0`` sequence is the plan
   sampled at the 25 ms knot spacing and mapped ``ext × mm_to_rev``; the max
   per-knot ``|Δu0|`` must stay under ``max_step_rev`` with a 20 % margin so a
   move is rejected here, before motion, rather than mid-stream at the pump.

A THIRD entry point, :func:`validate_cycle`, gates the unified 7-DoF cycle plan
(``cycle_plan.CyclePlan``): the same 6-DoF measurements on the pose track plus the
hand channel's own stroke / velocity / acceleration / step gates and the
catch-runway re-check. It is a separate function for a structural reason, not a
stylistic one — a cycle plan has **zero segments**, so every loop above runs zero
iterations on it. See its docstring.

Timing (``TOO_FAST``) and the duration-stretch loop live in ``planner.build_move``,
which drives :func:`validate` iteratively; this function is a **pure predicate over
a fully-specified plan** — it never mutates durations. It always computes *all*
peaks (a full pass, no early return on a limit failure) so the planner can read the
worst-ratio off one report and stretch in a single step. Only the geometry checks
early-return (a non-finite / out-of-stroke / singular pose makes the Jacobian peaks
meaningless).

Pure Python + numpy. No ROS2 / repo-root imports.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.ik_solver import (
    accel_to_leg_accels,
    compute_jacobian,
    pose_to_leg_lengths,
    rotvec_to_rot_matrix,
    twist_to_leg_velocities,
)
from jugglebot.motion.trajectory.ballistics_bc import GRAVITY_MMS2
from jugglebot.motion.trajectory.cup_realize import (
    CUP_Z_BASE_MM,
    SLIDER_REV_ZERO_MM,
)
from jugglebot.motion.trajectory import tilt_geometry as _tg
from jugglebot.motion.trajectory.tilt_geometry import CUP_TILT_CENTER_Z_MM
from jugglebot.motion.trajectory.shaping import _ShapedPlan, batched_shaped_states
from jugglebot.motion.workspace import (
    WorkspaceLimits,
    check_leg_extensions,
    compute_condition_number,
)
from jugglebot.outcome_detail import bound_msg, range_msg


# Machine-readable feasibility codes. The full set is declared for downstream
# consumers to pin against a stable enum.
OK = 'OK'
UNREACHABLE = 'UNREACHABLE'
WORKSPACE = 'WORKSPACE'
LIMIT_VEL = 'LIMIT_VEL'
LIMIT_ACC = 'LIMIT_ACC'
LIMIT_JERK = 'LIMIT_JERK'
TOO_FAST = 'TOO_FAST'
STEP_BOUND = 'STEP_BOUND'
STALE_STATE = 'STALE_STATE'
WRONG_MODE = 'WRONG_MODE'
# The 7th channel (unified 7-DoF cycle, plan § 4 Phase 1). Every one of these is a
# BARE code with no parenthetical, so ``outcome_detail.base_outcome`` round-trips
# it unchanged and a downstream guard matching on the code keeps matching once the
# refusal starts carrying its numbers — the failure mode that module exists to
# prevent, and the reason the detail lives in ``reasons`` rather than in ``code``.
HAND_STROKE = 'HAND_STROKE'
HAND_LIMIT_VEL = 'HAND_LIMIT_VEL'
HAND_LIMIT_ACC = 'HAND_LIMIT_ACC'
# Hand knot-acceleration continuity (C2FF spec, 2026-09-14): |a_right - a_left|
# at an INTERIOR hand knot, where a firmware unit U2b torque feedforward
# (tau = K.J.2pi.a_cmd(t)) turns any acceleration discontinuity straight into a
# torque step. See HAND_C2_TOL_RPS2 below for the tolerance and its measured
# margin.
HAND_LIMIT_C2 = 'HAND_LIMIT_C2'
# The cup-contact floor (C-CUP-2, ``plans/active/cup-contact-contract.md``):
# over a plan's contact window the cup may not accelerate DOWNWARD faster than
# ``kappa*g``, or it falls away from the ball it is holding. A bare code, like
# every other one here, so ``outcome_detail.base_outcome`` round-trips it and the
# numbers live in ``reasons``.
CUP_CONTACT_ACC = 'CUP_CONTACT_ACC'

# ── the realised-plan catch / seating checks (plan two-ball-oval 2.3, 2.4) ────
# Bare codes like every other here (``outcome_detail.base_outcome`` round-trips
# them; the numbers live in ``reasons``).
#
# C-CUP-4, the SEATED carry.  Over the loaded knots from the END of the hand's
# catch stroke (``_cup_stroke_end_knot``) to the last contact knot, the cup's
# REALISED specific force ``a - g`` must stay inside ``CUP_SEATING_CONE_DEG`` of
# the PRESCRIBED cup axis.  The braking knots between touch-down and the stroke
# end are EXEMPT FROM THE CONE ONLY (recorded as ``max_cup_braking_deg``, never
# refused).  The ``a_z + g >= CUP_SEATING_FLOOR_G * g`` floor is unchanged: it
# runs over judged AND braking knots (touch-down + 1 .. last contact knot).  A
# hand that never brakes after touch-down (constant / rising speed) has no
# braking span: ``_cup_stroke_end_knot`` returns touch-down + 1.
#
# Origins.  AMENDED 2026-10-19 (owner): 45 deg, judged from the stroke end.  The
# 15:23 columns sitting was refused 4 of 7 attempts (plus 2 re-aims) on ONE knot,
# touch-down + 1 of the cross-site self-toss catch after the Holding start transit,
# reading 31.6-41.7 deg: the centred estimator there straddles touch-down, where
# the hand stroke starts braking the ball INTO the cup while the platform sheds
# the transit's lateral velocity - a transient R5 flew through 32 consecutive
# times.  The contract protects the CARRY, after the ball is braked and seated.
# 45 deg stays 10 deg under the cup's physical 55 deg cone.  The owner accepts
# the weaker carry protection explicitly: **30 deg (the 2026-10-18 re-base, just
# above the 250 mm hop's 28.7 deg) is the value to fall back to if a loaded carry
# is observed losing the ball.**  The plan's 20 deg / 0.5 g (decision 29) is the
# P3 SHAPER's target, NOT this check's refusal line.  The rung-1 oval carry
# through the production segment path reads 32.1 deg at dwell 0.50 (passes) and
# 49.1 deg at dwell 0.40 (refused), both after the stroke end.
#
# KNOWN HOLE (accepted with the amendment; the only one left): a carry that
# overlaps REAL braking is not judged on the cone on those knots - the rung-1 carry at dwell 0.30 reads
# 50.0 deg on an exempt braking knot (it is still refused, 65.0 deg on knot 41,
# the first knot after the stroke stops slowing).  ``max_cup_braking_deg`` is
# where it shows.
#
# The 0.30 g floor sits BELOW the 0.7 g ``CUP_CONTACT_ACC`` floor on purpose:
# C-CUP-2 is the FREE cup's contact floor (a one-sided Hermite reading over the
# contact window), C-CUP-4 is the SEATED carry's (centred reading, ball pressed
# into the cup).  The two estimators differ through the tilt / opening term, so
# a tilt-channel perturbation can read < 0.30 g on C-CUP-4 while passing C-CUP-2.
CUP_SEATING_CONE = 'CUP_SEATING_CONE'
CUP_SEATING_FLOOR = 'CUP_SEATING_FLOOR'
CUP_SEATING_CONE_DEG = 45.0      # 30.0 until 2026-10-19: the fall-back (above)
CUP_SEATING_FLOOR_G = 0.30
# The catch stroke is DONE at the first knot after touch-down where the hand has
# shed this fraction of its touch-down speed (or reversed).  A fraction, not a
# bare sign change, so a plan whose hand creeps to rest asymptotically (the
# held-axis rest tail reads -0.29 rev/s one knot before it crosses zero, against
# 51 rev/s at touch-down) cannot leave the whole window unjudged.
CUP_STROKE_DONE_FRAC = 0.02
# A touch-down hand speed below this (rev/s) counts as ZERO: nothing to brake.
# 1e-3 rev/s is 0.03 mm/s at the 32.567 mm/rev hand pitch - four orders under
# the slowest real hand motion on a catch (the held-axis rest tail's 0.29 rev/s)
# and three orders above float noise on a hand plan whose velocity channel is
# exactly zero / rounded; it is a zero test, not a tuning knob.
CUP_STROKE_MIN_SPEED_RPS = 1.0e-3
# Numerical slack on both seating comparisons (g, and deg).  A planner that
# holds the floor ACTIVE lands on it to solver precision, not exactly: the
# prototype capture plan's QP rows read a_z+g = 0.49999999999725 g (2.7e-12 g
# under) on the realised plan, 2026-10-17.  1e-6 is six orders above that and
# six below any physical difference; it is a float-equality guard, not a margin.
_SEATING_EPS = 1.0e-6

# CATCH_CLOSING_SPEED: at touch-down the REALISED axial cup speed (along the
# receive axis, at the interpolated touch-down) must be >= CATCH_CLOSING_SPEED_MIN_FRAC
# of the match target ``CATCH_MATCH_FRAC x`` the ball's arrival speed along that
# axis.  Origin (owner decisions 2026-10-18; decision 48's 50 % amended twice the
# same day): 0.20 sits below the lowest ratio of a catch that was INSTALLED AND
# FLOWN - the sitting-6 (2026-10-06) high catch at the historical 930 mm plane,
# arrival -5520 mm/s, realised -960 vs target -3864 mm/s = 0.248 (replayed by
# tests/ros/test_install_segment.py, pinned at 930 mm on purpose) - below the
# hop carry 0.349, the committed columns cells 0.44-0.48 and the BB feed 0.42,
# and 1.75x above the 0.114 near-hard capture-span catch of the 2026-10-17
# probe that this check closes.  (A first re-base to 0.25 refused the sitting-6
# replay at 0.248; the margin above 0.114 is the number that matters.)
# HELD-AXIS catches (``CatchEvidence.program == 'held_axis'``: ``goals.hold_tilt``
# set) are EXEMPT by name - the cup is stationary at touch-down by design (the
# platform holds one attitude through the catch; ratio ~ 0, -0.006 measured), so
# a closing speed is not what that program promises.  Evidence that is MISSING is
# still refused by name.
# CATCH_MATCH_FRAC is the catch program's own 0.7 (cup_cycle.CupCycleConfig
# catch_vel_ratio / catch_slider_vel_ratio defaults), RESTATED here because the
# gate does not import its planner (layering, as CATCH_RUNWAY_MARGIN_M); the test
# test_catch_match_frac_matches_the_planners_own pins the two.
#
# CATCH_SKID is the cross-axis cup speed at touch-down: a DIAGNOSTIC on the report,
# no threshold (100 mm/s covered every measured cell; reference for reading the
# number, never a refusal).
CATCH_CLOSING_SPEED = 'CATCH_CLOSING_SPEED'
CATCH_CLOSING_SPEED_MIN_FRAC = 0.20
CATCH_MATCH_FRAC = 0.7

# The per-knot |Δu0| bound is enforced with a 20 % safety margin below the pump's
# hard step gate, so the gate rejects a step-heavy move BEFORE it reaches the pump
# (which would otherwise reject it mid-stream, one tick after motion started).
STEP_BOUND_MARGIN = 0.80

# Hand knot-acceleration continuity tolerance, as a fraction of the SESSION
# hand acceleration limit (C2FF spec, 2026-09-14, owner-approved: "something
# like 1e-3 x HAND_ACC_LIMIT"). The C2FF probe (scratchpad probe_hand_c2.md)
# measured |a_right - a_left| <= 8.5e-9 rev/s^2 at every knot and splice seam a
# hand-carrying skill segment produces — the plan itself IS C2 (install_segment
# seeds the cup acceleration exactly); the discontinuity the firmware unit U2b
# torque feedforward (tau = K.J.2pi.a_cmd(t)) would otherwise see comes from
# OFF-KNOT STREAM SAMPLING, not the plan, and that is fixed on the emitter side
# (the grid-aligned, phase-locked frame — see the "Unified 7-DoF cycle" comment
# block in trajectory_node.py, immediately above its install_segment
# services). Deriving the tolerance from the LIMIT rather than
# pinning it to the measured noise floor keeps it tracking a set_limits change
# while staying enormous relative to that floor: at the 3500 rev/s^2 default
# this is 3.5 rev/s^2, ~4e8x the measured noise and still five orders of
# magnitude below the 299-679 rev/s^2 steps the pre-fix off-knot sampling
# produced — tight enough to catch a genuine regression, nowhere near float or
# solver noise. NEVER loosen this to make a specific plan pass; a plan that
# needs a looser tolerance has a real C2 defect (see the seam survey in
# U3b_handoff.md for which install paths were checked).
#
# ONE named exception (C-HAND-5, 2026-11-02, INVARIANTS.md): a knot the plan
# DECLARES a stepped release on (``CyclePlan.release_step_knots``) may step
# DOWNWARD by any amount, each side still under HAND_LIMIT_ACC. That is a
# planned step, not a stream artefact, and the tolerance stays exact at every
# other knot.
HAND_C2_TOL_MARGIN = 1e-3

# A jerk finite difference needs at least this many samples per segment.
# NB (jerk endpoint bias): the forward-difference jerk is centred *between* samples,
# so it under-measures the true jerk peak at a segment endpoint. At the default 80
# samples/segment (below) this endpoint-bias COMPONENT is up to ~2.3 % (measured
# 2026-07-16); the TOTAL under-measurement vs the ∞-sample truth is ≤3.7 % —
# _VALIDATE_JERK_MARGIN (1.05) covers the total so the gate stays strictly
# conservative on jerk (the binding constraint).
_MIN_SAMPLES = 4

# Default dense-sampling resolution for the analytic gate on an UNSHAPED plan.
# Dropped 200 → 80 as the planning speedup (2026-07-16): the analytic vel/acc peaks
# are closed-form-exact at any sample count (compute_jacobian evaluates the true
# analytic leg vel/acc per sample), and the step-bound pass (pass 3) samples at the
# fixed knot spacing — neither depends on this number. ONLY the jerk finite
# difference does. For an unshaped rest-to-rest quintic the leg jerk is BOUNDED
# (j(0)=j(T)=60·d/T³ is finite), so the FD jerk peak CONVERGES: at 80 samples it
# under-measures the ∞-sample truth by ≤3.7 % (measured 2026-07-16), well inside the
# _VALIDATE_JERK_MARGIN below. Fewer samples ⇒ proportionally fewer compute_jacobian
# calls ⇒ the dominant validate() cost drops ~2.5× (unshaped build_move ~730→~100 ms
# on the Jetson; the rest of the win is the component-form cross in
# ik_solver.compute_jacobian).
_VALIDATE_SAMPLES = 80

# Dense-sampling resolution for a SHAPED plan — an ACCURACY mesh, not a speed floor.
# WHY shaped is different (and why the number is now 1600, not the unshaped 80 or the
# historical 200):
#
#   The binding shaped quantity is FD leg jerk, and it UNDER-CONVERGES with sample
#   count. A LeanShaper superposes a windowed tilt; the C2 lean plateau window
#   (shaping.py LEAN_WINDOW_EDGE_FRAC) concentrates high w″ curvature into the 15 %
#   edge ramps, and the finite-difference jerk peak resolves that curvature only as
#   the mesh gets dense. Coarse meshes measure a SMALLER jerk ⇒ the duration-stretch
#   loop stretches shaped moves LESS ⇒ the plan silently emits more true leg jerk than
#   the gate believes, on the exact (lean) path the operator reported as "sharp". The
#   mesh is therefore chosen for FIDELITY, not cost.
#
#   Two eras of the floor:
#   * 200 (pre-2026-07-17) was a *speed-limited* floor — the per-sample Python loop
#     (compute_jacobian + accel_to_leg_accels + condition SVD ×N) cost ~185 ms/pass on
#     the Jetson, so 200 was as dense as was affordable, and it still under-measured
#     the 6400-sample reference jerk by ~21-23 % on x+150.
#   * 1600 (2026-07-17, this constant) became affordable when Phase 1a vectorised the
#     shaped branch (_validate_shaped_batched): the whole grid runs in numpy at
#     ~40 ms/pass @1600 (vs ~7.5 ms @200 — the mesh, not the loop, is now the cost).
#     At 1600 the shaped FD jerk peak is within ~3 % of the 6400-sample reference
#     (measured -3.2 %; convergence: 400→-15 %, 800→-7 %, 1600→-3 %, 3200→-1 %), i.e.
#     the old 23 % under-measurement is cut ~7×. The residual ~3 % is the un-resolved
#     window-edge w″ curvature; _VALIDATE_JERK_MARGIN (1.05) covers it with room, so
#     the gate stays strictly conservative on jerk.
#
#   Clamp semantics (see validate): an EXPLICIT denser request (e.g. a 6400-sample
#   convergence reference in a test) is honoured; a COARSER request is clamped UP to
#   this floor, so a shaped plan is never gated below the 1600-sample fidelity.
#
#   Intended behavioural consequence of the 200→1600 bump: jerk-bound shaped moves
#   plan ~5-8 % LONGER (T ∝ jerk^(1/3) on the ~25 % more jerk the gate now sizes) —
#   the FIX for the silent under-stretch, not a regression. See logbook
#   2026-07-16-lean-planning-latency-and-boundary-step.md and the
#   shaped-planning-efficiency plan (Phase 1b).
_SHAPED_VALIDATE_SAMPLES = 1600

# Jerk inflation applied to the finite-difference peak before the limit comparison,
# mirroring _FOLLOW_JERK_MARGIN on the fast follower gate. At 80 samples/segment the
# UNSHAPED FD jerk peak under-measures the true peak by ≤3.7 % (measured 2026-07-16);
# a 5 % inflation more than covers that, so the analytic gate is provably conservative
# on unshaped jerk — over-conservatism only ever REJECTS a marginal plan (the planner
# then stretches its duration), never accepts an over-jerk one. (On a shaped plan the
# margin is applied too, on top of the dense ≥1600-sample accuracy floor above: the
# floor pulls the measured FD jerk to within ~3 % of truth, and this 5 % margin then
# covers that residual — the two compose to keep shaped jerk conservative.) Vel/acc/
# step comparisons are analytic/exact and get NO margin.
_VALIDATE_JERK_MARGIN = 1.05


@dataclass
class FeasibilityReport:
    """Outcome of a :func:`validate` pass over a plan.

    Carries **all** measured leg-space peaks (not just the failing one) so the
    planner's duration-stretch loop can compute the worst limit ratio from a
    single report and converge in one step.
    """
    ok: bool
    code: str
    reasons: list = field(default_factory=list)
    min_duration_s: float = 0.0
    # Measured peaks over the sampled path.
    peak_leg_vel_mmps: float = 0.0
    peak_leg_acc_mmps2: float = 0.0
    peak_leg_jerk_mmps3: float = 0.0
    peak_leg_ext_mm: float = 0.0
    peak_step_rev: float = 0.0
    # Hand-channel peaks — populated only by :func:`validate_cycle`; zero on the
    # 6-DoF gates, which never see a 7th channel.
    peak_hand_rev: float = 0.0
    peak_hand_vel_rps: float = 0.0
    peak_hand_acc_rps2: float = 0.0
    peak_hand_step_rev: float = 0.0
    #: Worst (most negative) ``a_cup,z`` in mm/s² over the plan's contact window
    #: — C-CUP-2's measured quantity. ``None`` when the plan carries no contact
    #: window (the gate is vacuous) and on every gate but :func:`validate_cycle`.
    min_cup_acc_z_mmps2: 'float | None' = None
    #: C-CUP-4's measured quantities (:func:`_cup_seating_check`): the worst angle
    #: (deg) between the realised cup specific force ``a - g`` and the prescribed
    #: cup axis, over the judged loaded knots (stroke end .. last contact knot),
    #: and the lowest ``(a_z + g) / g`` over the judged AND braking knots
    #: (touch-down + 1 .. last contact knot; only the cone exempts braking).  ``None`` when the plan has no catch window
    #: (vacuous) and on every gate but :func:`validate_cycle`.  The admissible
    #: sweep records them per cell.
    max_cup_seating_deg: 'float | None' = None
    min_cup_seating_az_g: 'float | None' = None
    #: C-CUP-4's EXEMPT span, on record: the worst seating angle (deg) over the
    #: braking knots (touch-down + 1 .. stroke end - 1; cone-exempt, never refused), and the
    #: stroke-end knot of each catch record (the first judged knot; ``catch_k + 1``
    #: when the hand does not brake; ``n_knots`` when the stroke never finishes).  ``None`` as above.
    max_cup_braking_deg: 'float | None' = None
    cup_stroke_end_k: 'tuple | None' = None
    #: The WORST (lowest) realised-axial-cup-speed / match-target ratio over the
    #: plan's catches (:func:`_catch_checks`; refused below
    #: ``CATCH_CLOSING_SPEED_MIN_FRAC``) and the largest cross-axis cup speed at
    #: touch-down in mm/s (``CATCH_SKID`` - a diagnostic with NO threshold).
    catch_closing_ratio: 'float | None' = None
    catch_skid_mmps: 'float | None' = None
    #: True when a catch on the plan is a ``'held_axis'`` program (exempt from
    #: CATCH_CLOSING_SPEED by name, owner decision 2026-10-18): its ratio is not in
    #: ``catch_closing_ratio``.
    catch_closing_exempt: bool = False
    # |a_right - a_left| at the worst interior hand knot (C2FF spec,
    # 2026-09-14) — zero on every gate but validate_cycle, and zero there too
    # for a plan with < 3 knots (no interior knot to measure).
    peak_hand_c2_rps2: float = 0.0
    #: WHICH leg and WHEN the limit that fired peaked (2026-10-11, sitting 7: a
    #: bare "peak leg jerk 237862 > 200000" never said which leg). 0-based leg
    #: index, the numbering WORKSPACE reasons ("leg %d out of stroke") and the
    #: heartbeat lines print; time in seconds on the gated plan's clock (t=0 = plan
    #: start). Set ONLY on a LIMIT_VEL / LIMIT_ACC / LIMIT_JERK refusal from
    #: :func:`validate_cycle` (computed on refusal, never on the OK hot path);
    #: ``None`` everywhere else. Message/report field only - no gate reads it.
    peak_leg_index: 'int | None' = None
    peak_leg_t_s: 'float | None' = None


def _where_suffix(leg: int, t: float) -> str:
    """``' (leg 4 at t=0.200 s on the gated plan's clock)'`` - appended AFTER the
    unchanged ``peak ... > limit`` prefix so every regex reading it still matches."""
    return " (leg %d at t=%.3f s on the gated plan's clock)" % (int(leg), float(t))


class TrajectoryInfeasible(Exception):
    """Raised by ``planner.py`` constructors when a plan fails :func:`validate`.

    Carries the machine ``code``, human ``reasons``, and (when the failure is a
    timing/limit one that a longer duration would fix) ``min_duration_s`` so the
    caller can surface an achievable duration to the operator — the plan's
    "loudly rejected, never silently dropped" requirement.
    """

    def __init__(self, code: str, reasons, min_duration_s: float = 0.0):
        self.code = code
        self.reasons = list(reasons)
        self.min_duration_s = float(min_duration_s)
        super().__init__(f"{code}: {'; '.join(self.reasons)}")


# Per-geometry cache of the workspace limits. ``WorkspaceLimits.from_geometry``
# runs an SVD (compute_condition_number at the reference pose), which is pure
# overhead to repeat on every validate() call — the geometry is fixed for a node's
# lifetime. Keyed by id(geom) with a strong ref to geom held alongside so the id
# cannot be reused while the entry is live (guards the id-recycling edge). This is
# the perf hoist called out in the Phase-2 audit; the SpaceMouse follower (Phase 3)
# will lean on validate() being cheap.
_WLIMITS_CACHE: dict = {}


def _workspace_limits(geom):
    key = id(geom)
    cached = _WLIMITS_CACHE.get(key)
    if cached is None or cached[0] is not geom:
        wl = WorkspaceLimits.from_geometry(geom)
        _WLIMITS_CACHE[key] = (geom, wl)
        return wl
    return cached[1]


def _pose_to_pos_rot(pose: np.ndarray):
    pos = np.asarray(pose[:3], dtype=float)
    rot = rotvec_to_rot_matrix(np.asarray(pose[3:6], dtype=float))
    return pos, rot


def _segment_grids(plan, samples_per_segment: int):
    """Per-segment uniform time grids ``(times, dt)`` for jerk finite differences.

    A uniform grid *within* each segment is what lets the jerk finite difference
    use a single ``dt``; jerk is only C0 across segment joins (the plan is C2, not
    C3), so a per-segment grid is correct — a cross-join difference would fabricate
    a spurious jerk spike at the seam.
    """
    grids = []
    if plan.segments:
        for start, seg in zip(plan._starts, plan.segments):
            n = max(_MIN_SAMPLES, int(samples_per_segment))
            times = start + seg.duration * np.arange(n) / (n - 1)
            grids.append((times, seg.duration / (n - 1)))
    else:
        # HoldPlan: a single fixed pose, no time axis.
        grids.append((np.array([0.0]), 0.0))
    return grids


def validate(plan, limits, geom, *, samples_per_segment: int = _VALIDATE_SAMPLES
             ) -> FeasibilityReport:
    """Validate ``plan`` against ``limits`` by dense sampling of the leg chain.

    Returns a :class:`FeasibilityReport`. On a geometry failure the report
    early-returns with the offending ``code`` and populated ``reasons``. Otherwise
    it always carries every measured peak, and ``code`` is the first limit/step
    check to fail (priority: vel → acc → jerk → step) or ``OK``.
    """
    wlimits = _workspace_limits(geom)
    mm_to_rev = np.asarray(geom.mm_to_rev, dtype=float)

    # Shaped plans' FD jerk peak under-converges with sample count (window-edge
    # curvature from the C2 lean window), so they are gated at the dense ACCURACY
    # floor _SHAPED_VALIDATE_SAMPLES (=1600, within ~3 % of the 6400-sample reference
    # jerk) rather than the leaner unshaped default — see that constant's rationale.
    # An explicit denser request (e.g. a 6400-sample convergence reference in a test)
    # is still honoured; a coarser request is clamped UP to the floor.
    if isinstance(plan, _ShapedPlan):
        samples_per_segment = max(int(samples_per_segment), _SHAPED_VALIDATE_SAMPLES)
        # Vectorised shaped gate (Phase 1a): the per-sample Python loop below
        # recomputes the analytic Jacobian chain + lean superposition at every one of
        # the ≥1600 shaped samples and dominated shaped build_move cost. The batched
        # twin measures the IDENTICAL leg-space quantities on the whole grid in numpy
        # (parity with this loop at equal mesh: ~1.4e-10 max rel err, from the shared
        # 1e-7 J-dot FD + batched Rodrigues — verified in tests/motion/
        # test_shaped_batch.py) — see _validate_shaped_batched. Only the
        # single-segment rest-to-rest build_move plan (every shaped plan produced
        # today) dispatches here; a multi-segment _ShapedPlan (not built today) falls
        # through to the scalar loop, which handles per-segment grids correctly.
        if len(plan.segments) == 1:
            return _validate_shaped_batched(
                plan, limits, geom, samples_per_segment, wlimits=wlimits,
                mm_to_rev=mm_to_rev)

    peak_vel = 0.0
    peak_acc = 0.0
    peak_jerk = 0.0
    peak_ext = 0.0

    # ── Passes 1 + 2: geometry + leg vel/acc/jerk, per segment ──
    for times, dt in _segment_grids(plan, samples_per_segment):
        acc_samples = []
        for t in times:
            pose, twist, accel = plan.state_at(float(t))
            # Reject non-finite input up front: a NaN/Inf pose sails through every
            # numeric comparison below (all comparisons against NaN are False), so
            # the gate must catch it explicitly. Reuse UNREACHABLE.
            if not np.all(np.isfinite(pose)):
                return FeasibilityReport(
                    ok=False, code=UNREACHABLE,
                    reasons=[f"pose contains non-finite values (NaN/Inf) "
                             f"at t={t:.3f}s"])
            pos, rot = _pose_to_pos_rot(pose)

            ext = pose_to_leg_lengths(pos, rot, geom)
            peak_ext = max(peak_ext, float(np.max(np.abs(ext))))
            valid, states = check_leg_extensions(ext, geom)
            if not valid:
                bad = [i for i, s in enumerate(states) if s != 0]
                return FeasibilityReport(
                    ok=False, code=WORKSPACE,
                    reasons=[f"leg {i} out of stroke ({ext[i]:.1f} mm) "
                             f"at t={t:.3f}s" for i in bad],
                    peak_leg_ext_mm=peak_ext)

            J = compute_jacobian(pos, rot, geom)
            cond = compute_condition_number(pos, rot, geom, J=J)
            if cond > wlimits.cond_hard:
                # Near-singular: unrealisable no matter the timing.
                return FeasibilityReport(
                    ok=False, code=UNREACHABLE,
                    reasons=[f"at t={t:.3f}s the platform is near a pose "
                             f"where the legs lose control of some direction "
                             f"(Jacobian condition {cond:.1f} > "
                             f"{wlimits.cond_hard:.1f}): a small platform "
                             f"move there needs an unrealistic leg speed. "
                             f"Adjust the path to avoid that pose."],
                    peak_leg_ext_mm=peak_ext)

            leg_vel = twist_to_leg_velocities(twist, pos, rot, geom, J=J)
            peak_vel = max(peak_vel, float(np.max(np.abs(leg_vel))))
            leg_acc = accel_to_leg_accels(accel, twist, pos, rot, geom, J=J)
            peak_acc = max(peak_acc, float(np.max(np.abs(leg_acc))))
            acc_samples.append(leg_acc)

        # Jerk from the finite difference of the analytic leg acceleration. Inflate
        # by _VALIDATE_JERK_MARGIN so the gate is strictly conservative on jerk (the
        # FD peak under-measures by ≤3.7 % total at 80 samples) — same idiom as the
        # fast gate's _FOLLOW_JERK_MARGIN. The stored peak carries the inflation, so
        # the planner's duration-stretch loop also sizes off the conservative value.
        if dt > 0.0 and len(acc_samples) >= 2:
            arr = np.asarray(acc_samples)
            jerk = np.diff(arr, axis=0) / dt
            peak_jerk = max(peak_jerk,
                            float(np.max(np.abs(jerk))) * _VALIDATE_JERK_MARGIN)

    # ── Pass 3: knot-step bound (the actual wire u0 sequence) ──
    peak_step = 0.0
    if plan.total_duration > 0.0:
        kdt = float(limits.knot_dt_s)
        n_knots = int(np.floor(plan.total_duration / kdt)) + 2
        prev_rev = None
        for k in range(n_knots):
            tk = min(k * kdt, plan.total_duration)
            pose_k, _, _ = plan.state_at(tk)
            pos_k, rot_k = _pose_to_pos_rot(pose_k)
            motor_rev = pose_to_leg_lengths(pos_k, rot_k, geom) * mm_to_rev
            if prev_rev is not None:
                peak_step = max(
                    peak_step, float(np.max(np.abs(motor_rev - prev_rev))))
            prev_rev = motor_rev
            if tk >= plan.total_duration:
                break

    # ── Decide the code (priority order; first failure wins) ──
    step_bound = STEP_BOUND_MARGIN * float(limits.max_step_rev)
    code = OK
    reasons: list = []
    if peak_vel > limits.leg_vel_mmps:
        code = LIMIT_VEL
        reasons = [f"peak leg velocity {peak_vel:.2f} mm/s > "
                   f"{limits.leg_vel_mmps:.2f}"]
    elif peak_acc > limits.leg_acc_mmps2:
        code = LIMIT_ACC
        reasons = [f"peak leg acceleration {peak_acc:.2f} mm/s² > "
                   f"{limits.leg_acc_mmps2:.2f}"]
    elif peak_jerk > limits.leg_jerk_mmps3:
        code = LIMIT_JERK
        reasons = [f"peak leg jerk {peak_jerk:.0f} mm/s³ > "
                   f"{limits.leg_jerk_mmps3:.0f}"]
    elif peak_step > step_bound:
        code = STEP_BOUND
        reasons = [f"peak per-knot step {peak_step:.3f} rev > "
                   f"{step_bound:.3f} ({int(STEP_BOUND_MARGIN * 100)}% of "
                   f"{limits.max_step_rev:.3f})"]

    return FeasibilityReport(
        ok=(code == OK), code=code, reasons=reasons,
        peak_leg_vel_mmps=peak_vel, peak_leg_acc_mmps2=peak_acc,
        peak_leg_jerk_mmps3=peak_jerk, peak_leg_ext_mm=peak_ext,
        peak_step_rev=peak_step)


# ═══════════════════════════════════════════════════════════════════════════
# Fast follower gate (Phase 3) — the SAME checks as validate(), vectorised
# ═══════════════════════════════════════════════════════════════════════════
#
# WHY a second gate function (and why it is still "one gate"):
# The SpaceMouse follower (follower.py) replans every 40 Hz emitter tick, so it
# runs inside the 25 ms emit budget. The analytic validate() above costs ~377 ms
# on this Jetson (measured 2026-07-07) — three orders of magnitude too slow — and
# it is the analytic Jacobian chain (compute_jacobian + accel_to_leg_accels'
# J̇ finite difference) that dominates, NOT the condition-number SVD (that is ~9 %).
# validate_follow() measures the IDENTICAL leg-space quantities a different, cheaper
# way: it vectorises the pose→leg-extension sampling over the whole segment in one
# numpy expression (no Python per-sample loop, no analytic Jacobian) and derives
# leg vel/acc/jerk by FINITE-DIFFERENCING the sampled extensions — the exact method
# validate()'s step-bound pass already trusts. Result: ~1.5 ms.
#
# It is NOT a bypass of the loud-rejection contract:
#   * it lives in this one feasibility module, returns the same FeasibilityReport,
#     and uses the same codes / limits / stroke logic;
#   * the follower reaches it only through planner.build_follow (same as every
#     other motion path goes through planner);
#   * its step-bound check is BIT-IDENTICAL to validate() (same knot sampling),
#     so the "every emitted frame is pump-accepted" invariant is preserved exactly;
#   * vel/acc finite differences match the analytic peaks to < 0.05 % (verified);
#   * the jerk (third difference) under-measures the true peak by ≤ 1.5 % at 300
#     samples — the SAME endpoint bias validate() itself already accepts (see the
#     _MIN_SAMPLES note) — and validate_follow inflates it by _FOLLOW_JERK_MARGIN so
#     the follower gate is *strictly conservative* on jerk (never anti-conservative
#     vs the sitting limit).
#
# Decimation the task authorised: the per-sample condition-number SVD is checked at
# only _FOLLOW_COND_SAMPLES points (defence-in-depth — the per-sample STROKE check
# runs on ALL samples and, in this geometry, always fires before ill-conditioning;
# see the validate() condition-check Discussion in the Phase-2 logbook).

# Follower-gate resolution. 300 samples/segment lands the finite-difference jerk
# bias at ≤ 1.5 % (== validate()'s accepted analytic endpoint bias) while keeping
# the whole gate at ~1.6 ms. The condition SVD is decimated to 12 points.
_FOLLOW_SAMPLES = 300
_FOLLOW_COND_SAMPLES = 12
# Extra jerk inflation on top of the ≤1.5 % finite-difference under-measurement, so
# the follower gate is provably conservative on the binding constraint. Over-
# conservatism only ever REJECTS a marginal plan (follower keeps its last valid
# plan) — never accepts an over-jerk one.
_FOLLOW_JERK_MARGIN = 1.05


def _batched_rotvec_to_R(rv: np.ndarray) -> np.ndarray:
    """(N,3) rotvecs → (N,3,3) rotation matrices — batched Rodrigues.

    Bit-matches the scalar ``ik_solver.rotvec_to_rot_matrix`` (verified to 1e-9);
    the small-angle rows fall back to identity to avoid the 0/0 in the axis
    normalisation.
    """
    theta = np.linalg.norm(rv, axis=1)                       # (N,)
    small = theta < 1e-12
    theta_safe = np.where(small, 1.0, theta)
    k = rv / theta_safe[:, None]                             # (N,3) unit axes
    kx, ky, kz = k[:, 0], k[:, 1], k[:, 2]
    n = rv.shape[0]
    K = np.zeros((n, 3, 3))
    K[:, 0, 1] = -kz; K[:, 0, 2] = ky
    K[:, 1, 0] = kz;  K[:, 1, 2] = -kx
    K[:, 2, 0] = -ky; K[:, 2, 1] = kx
    s = np.sin(theta)[:, None, None]
    c = (1.0 - np.cos(theta))[:, None, None]
    R = np.eye(3)[None] + s * K + c * (K @ K)
    R[small] = np.eye(3)
    return R


def _batched_leg_vectors(poses: np.ndarray, geom):
    """(N,6) poses → ``(leg_vecs (N,6,3), R (N,3,3))``.

    Vectorised twin of ``ik_solver.compute_leg_vectors``: matches it per-sample to
    machine precision (verified). ``R`` is returned so the decimated condition
    check can reuse it without a second Rodrigues.
    """
    pos = poses[:, :3]                                       # (N,3)
    R = _batched_rotvec_to_R(poses[:, 3:6])                  # (N,3,3)
    centre = pos + geom.init_height_vec                      # (N,3)
    plat_world = centre[:, None, :] + np.einsum(
        'nij,kj->nki', R, geom.plat_nodes)                   # (N,6,3)
    return plat_world - geom.base_nodes[None], R


def _batched_condition(leg_vecs: np.ndarray, R: np.ndarray, geom) -> np.ndarray:
    """Normalised Jacobian condition number per sample (batched).

    Replicates ``workspace.compute_condition_number`` EXACTLY (verified): the
    rotational columns are divided by ``plat_radius_mm`` before the SVD, so the
    result is the ~3–8 normalised condition (not the raw ~450) that
    ``WorkspaceLimits.cond_hard`` is expressed against.
    """
    unit = leg_vecs / np.linalg.norm(leg_vecs, axis=2, keepdims=True)   # (N,6,3)
    a_world = np.einsum('nij,kj->nki', R, geom.plat_nodes)              # (N,6,3)
    n = leg_vecs.shape[0]
    J = np.empty((n, 6, 6))
    J[:, :, :3] = unit
    J[:, :, 3:] = np.cross(a_world, unit)
    J[:, :, 3:] /= geom.plat_radius_mm
    return np.linalg.cond(J)                                             # (N,)


# ═══════════════════════════════════════════════════════════════════════════
# Batched analytic Jacobian chain — the shaped gate's vectorised J / J̇ (Phase 1a)
# ═══════════════════════════════════════════════════════════════════════════
#
# These vectorise the SAME analytic Jacobian chain validate() drives per-sample via
# ik_solver.compute_jacobian / compute_jacobian_dot — NOT the finite-difference
# reconstruction validate_follow uses. The distinction is load-bearing: a shaped
# plan carries the lean superposition in its twist/accel, so its leg vel/acc MUST be
# formed as J·twist / (J·accel + J̇·twist) on the shaped state (validate_follow's FD
# of the sampled *base* extensions would miss the lean entirely — the reason its
# _ShapedPlan TypeError guard exists). J̇ uses the SAME central FD (dt=1e-7) as
# ik_solver.compute_jacobian_dot, so the batched leg acc matches the scalar gate to
# ~1e-10 (verified). J is built in the component-cross form ik_solver.compute_jacobian
# ships (arithmetic-only, no np.cross dispatch), batched over samples.


def _batched_jacobian_from_posR(pos: np.ndarray, R: np.ndarray, geom) -> np.ndarray:
    """(N,3) positions + (N,3,3) rotations → analytic Jacobian ``J (N,6,6)``.

    Batched twin of ``ik_solver.compute_jacobian`` that takes a rotation MATRIX
    directly (not a rotvec), so ``_batched_jacobian_dot`` can build the fwd/bwd
    Jacobians from the FD-advanced ``(pos ± v·dt, dR·R)`` states exactly as the
    scalar ``compute_jacobian_dot`` does (which advances the rotation matrix, never
    round-tripping through a rotvec).
    """
    centre = pos + geom.init_height_vec                                    # (N,3)
    plat_world = centre[:, None, :] + np.einsum(
        'nij,kj->nki', R, geom.plat_nodes)                                 # (N,6,3)
    leg_vecs = plat_world - geom.base_nodes[None]
    l = leg_vecs / np.linalg.norm(leg_vecs, axis=2, keepdims=True)         # (N,6,3)
    a_world = np.einsum('nij,kj->nki', R, geom.plat_nodes)                 # (N,6,3)
    n = pos.shape[0]
    J = np.empty((n, 6, 6))
    J[:, :, :3] = l
    ax, ay, az = a_world[..., 0], a_world[..., 1], a_world[..., 2]
    lx, ly, lz = l[..., 0], l[..., 1], l[..., 2]
    J[:, :, 3] = ay * lz - az * ly
    J[:, :, 4] = az * lx - ax * lz
    J[:, :, 5] = ax * ly - ay * lx
    return J


def _batched_jacobian(poses: np.ndarray, geom):
    """(N,6) poses → ``(J (N,6,6), leg_vecs (N,6,3), R (N,3,3))``.

    Batched ``ik_solver.compute_jacobian`` reusing ``_batched_leg_vectors`` (so the
    leg vectors and ``R`` are shared with the stroke/condition checks). The rotational
    columns are the row-wise cross ``a_world × l`` in the same component form the
    scalar Jacobian ships.
    """
    leg_vecs, R = _batched_leg_vectors(poses, geom)                        # (N,6,3),(N,3,3)
    l = leg_vecs / np.linalg.norm(leg_vecs, axis=2, keepdims=True)
    a_world = np.einsum('nij,kj->nki', R, geom.plat_nodes)                 # (N,6,3)
    n = poses.shape[0]
    J = np.empty((n, 6, 6))
    J[:, :, :3] = l
    ax, ay, az = a_world[..., 0], a_world[..., 1], a_world[..., 2]
    lx, ly, lz = l[..., 0], l[..., 1], l[..., 2]
    J[:, :, 3] = ay * lz - az * ly
    J[:, :, 4] = az * lx - ax * lz
    J[:, :, 5] = ax * ly - ay * lx
    return J, leg_vecs, R


def _batched_jacobian_dot(poses: np.ndarray, twists: np.ndarray, geom,
                          dt: float = 1e-7) -> np.ndarray:
    """Central-FD Jacobian time-derivative per sample → ``J̇ (N,6,6)``.

    Identical construction to ``ik_solver.compute_jacobian_dot``: advance the pose by
    ``±twist·dt`` (translation linearly, rotation by ``rotvec_to_rot_matrix(ω·dt)·R``)
    and central-difference the analytic Jacobian, with the SAME ``dt=1e-7`` half-step,
    so the batched leg acceleration ``J·accel + J̇·twist`` matches the scalar gate.
    """
    pos = poses[:, :3]
    v = twists[:, :3]
    omega = twists[:, 3:]
    R = _batched_rotvec_to_R(poses[:, 3:6])                                # (N,3,3)
    R_fwd = np.einsum('nij,njk->nik', _batched_rotvec_to_R(omega * dt), R)
    R_bwd = np.einsum('nij,njk->nik', _batched_rotvec_to_R(-omega * dt), R)
    J_fwd = _batched_jacobian_from_posR(pos + v * dt, R_fwd, geom)
    J_bwd = _batched_jacobian_from_posR(pos - v * dt, R_bwd, geom)
    return (J_fwd - J_bwd) / (2.0 * dt)


def _validate_shaped_batched(plan, limits, geom, samples_per_segment, *,
                             wlimits, mm_to_rev) -> FeasibilityReport:
    """Vectorised twin of :func:`validate`'s per-sample loop for a single-segment
    ``_ShapedPlan``.

    Measures the IDENTICAL leg-space quantities the scalar loop does — geometry
    (finite / stroke / condition), analytic leg vel/acc (``J·twist`` /
    ``J·accel + J̇·twist``), FD jerk with :data:`_VALIDATE_JERK_MARGIN`, and the
    plan-wide knot-step bound — but batched over the whole ≥1600-sample grid in numpy.
    Reproduces the scalar contract exactly: the same ``FeasibilityReport`` fields,
    the same first-failure-wins ordering (geometry rejects in time order, with
    finite→stroke→condition priority within a sample; then vel→acc→jerk→step), and
    the same populated peaks on early geometry returns (only ``peak_leg_ext_mm``).

    The full condition SVD runs on all N samples (not decimated) for strict parity
    with the scalar gate. See the module block above :func:`_batched_jacobian_from_posR`
    for why leg vel/acc use the analytic chain rather than the follower gate's FD.
    """
    seg = plan.segments[0]
    n = max(_MIN_SAMPLES, int(samples_per_segment))
    T = seg.duration
    dt = T / (n - 1)
    ts = T * np.arange(n) / (n - 1)                                        # (n,)

    poses, twists, accels = batched_shaped_states(plan, ts)

    # ── Passes 1: geometry (finite / stroke / condition), first-failure-wins ──
    # A non-finite pose makes leg_vecs / condition NaN; substitute a benign pose on
    # those rows so the batched geometry is numerically well-defined — the finite
    # check has strictly higher priority, so those rows never read their stroke/cond.
    finite_rows = np.all(np.isfinite(poses), axis=1)                       # (n,)
    safe_poses = poses if finite_rows.all() else np.where(
        finite_rows[:, None], poses, 0.0)

    J, leg_vecs, R = _batched_jacobian(safe_poses, geom)
    ext = np.linalg.norm(leg_vecs, axis=2) - geom.init_leg_lengths_mm      # (n,6)
    stroke_bad = np.any((ext < wlimits.leg_hard_min_mm)
                        | (ext > wlimits.leg_hard_max_mm), axis=1)         # (n,)
    conds = _batched_condition(leg_vecs, R, geom)                          # (n,)
    cond_bad = conds > wlimits.cond_hard

    geom_fail = (~finite_rows) | stroke_bad | cond_bad
    if geom_fail.any():
        first = int(np.argmax(geom_fail))
        t_fail = float(ts[first])
        if not finite_rows[first]:
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=[f"pose contains non-finite values (NaN/Inf) "
                         f"at t={t_fail:.3f}s"])
        # peak_ext accumulates over samples 0..first (inclusive), matching the scalar
        # loop's max at the point it early-returns.
        peak_ext = float(np.max(np.abs(ext[:first + 1])))
        if stroke_bad[first]:
            bad = [i for i in range(6)
                   if ext[first, i] < wlimits.leg_hard_min_mm
                   or ext[first, i] > wlimits.leg_hard_max_mm]
            return FeasibilityReport(
                ok=False, code=WORKSPACE,
                reasons=[f"leg {i} out of stroke ({ext[first, i]:.1f} mm) "
                         f"at t={t_fail:.3f}s" for i in bad],
                peak_leg_ext_mm=peak_ext)
        return FeasibilityReport(
            ok=False, code=UNREACHABLE,
            reasons=[f"at t={t_fail:.3f}s the platform is near a pose where "
                     f"the legs lose control of some direction (Jacobian "
                     f"condition {conds[first]:.1f} > "
                     f"{wlimits.cond_hard:.1f}): a small platform move there "
                     f"needs an unrealistic leg speed. Adjust the path to "
                     f"avoid that pose."],
            peak_leg_ext_mm=peak_ext)

    peak_ext = float(np.max(np.abs(ext)))

    # ── Pass 2: analytic leg vel/acc + FD jerk (all peaks measured) ──
    leg_vel = np.einsum('nij,nj->ni', J, twists)                          # (n,6)
    J_dot = _batched_jacobian_dot(poses, twists, geom)
    leg_acc = (np.einsum('nij,nj->ni', J, accels)
               + np.einsum('nij,nj->ni', J_dot, twists))                  # (n,6)
    peak_vel = float(np.max(np.abs(leg_vel)))
    peak_acc = float(np.max(np.abs(leg_acc)))
    peak_jerk = 0.0
    if dt > 0.0 and n >= 2:
        jerk = np.diff(leg_acc, axis=0) / dt
        peak_jerk = float(np.max(np.abs(jerk))) * _VALIDATE_JERK_MARGIN

    # ── Pass 3: knot-step bound (the actual wire u0 sequence) ──
    peak_step = 0.0
    if plan.total_duration > 0.0:
        kdt = float(limits.knot_dt_s)
        n_knots = int(np.floor(plan.total_duration / kdt)) + 2
        kts = np.minimum(np.arange(n_knots) * kdt, plan.total_duration)
        kposes, _, _ = batched_shaped_states(plan, kts)
        kvecs, _ = _batched_leg_vectors(kposes, geom)
        rev = (np.linalg.norm(kvecs, axis=2)
               - geom.init_leg_lengths_mm) * mm_to_rev                    # (n_knots,6)
        if n_knots > 1:
            peak_step = float(np.max(np.abs(np.diff(rev, axis=0))))

    # ── Decide the code (priority order; first failure wins) ──
    step_bound = STEP_BOUND_MARGIN * float(limits.max_step_rev)
    code = OK
    reasons: list = []
    if peak_vel > limits.leg_vel_mmps:
        code = LIMIT_VEL
        reasons = [f"peak leg velocity {peak_vel:.2f} mm/s > "
                   f"{limits.leg_vel_mmps:.2f}"]
    elif peak_acc > limits.leg_acc_mmps2:
        code = LIMIT_ACC
        reasons = [f"peak leg acceleration {peak_acc:.2f} mm/s² > "
                   f"{limits.leg_acc_mmps2:.2f}"]
    elif peak_jerk > limits.leg_jerk_mmps3:
        code = LIMIT_JERK
        reasons = [f"peak leg jerk {peak_jerk:.0f} mm/s³ > "
                   f"{limits.leg_jerk_mmps3:.0f}"]
    elif peak_step > step_bound:
        code = STEP_BOUND
        reasons = [f"peak per-knot step {peak_step:.3f} rev > "
                   f"{step_bound:.3f} ({int(STEP_BOUND_MARGIN * 100)}% of "
                   f"{limits.max_step_rev:.3f})"]

    return FeasibilityReport(
        ok=(code == OK), code=code, reasons=reasons,
        peak_leg_vel_mmps=peak_vel, peak_leg_acc_mmps2=peak_acc,
        peak_leg_jerk_mmps3=peak_jerk, peak_leg_ext_mm=peak_ext,
        peak_step_rev=peak_step)


def validate_follow(plan, limits, geom, *,
                    samples_per_segment: int = _FOLLOW_SAMPLES,
                    cond_samples: int = _FOLLOW_COND_SAMPLES
                    ) -> FeasibilityReport:
    """Vectorised finite-difference feasibility gate for the follower hot path.

    Same contract as :func:`validate` (a pure predicate returning a
    :class:`FeasibilityReport`, first-failure-wins ``code``, all peaks measured),
    but ~250× faster — see the module block above for why this is the same gate,
    not a bypass. Intended for per-tick replanning; the service path keeps using
    the analytic :func:`validate`.

    **Shaping-blind — shaped plans MUST NOT reach here.** The finite-difference
    method reconstructs the *base* quintic's leg peaks, not the analytic lean
    superposition a :class:`~jugglebot.motion.trajectory.shaping._ShapedPlan` carries
    (``eval_pose_batch`` samples the base segment, bypassing ``_ShapedPlan.state_at``),
    so a shaped plan would be gated on its UNSHAPED peaks — silently under-measuring
    the lean's leg motion. Lean shipped only on the service (``build_move``) path,
    which uses the analytic :func:`validate`; the follower (``build_follow``) never
    shapes. A shaped plan arriving here is a programming error — reject it LOUDLY
    (an explicit ``TypeError``, not a bare ``assert`` which ``python -O`` strips).
    """
    if isinstance(plan, _ShapedPlan):
        raise TypeError(
            "validate_follow cannot gate a _ShapedPlan: its finite-difference peaks "
            "measure the base quintic, not the lean superposition. Shaped plans are "
            "gated exclusively by the analytic validate() on the service path.")
    wlimits = _workspace_limits(geom)
    mm_to_rev = np.asarray(geom.mm_to_rev, dtype=float)

    peak_vel = 0.0
    peak_acc = 0.0
    peak_jerk = 0.0
    peak_ext = 0.0

    for seg in (plan.segments or ()):
        n = max(_MIN_SAMPLES, int(samples_per_segment))
        T = seg.duration
        dt = T / (n - 1)
        ts = T * np.arange(n) / (n - 1)
        poses = seg.eval_pose_batch(ts)                     # (n,6)

        if not np.all(np.isfinite(poses)):
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=["pose contains non-finite values (NaN/Inf) on the "
                         "sampled follower segment"])

        leg_vecs, R = _batched_leg_vectors(poses, geom)
        ext = np.linalg.norm(leg_vecs, axis=2) - geom.init_leg_lengths_mm  # (n,6)
        peak_ext = max(peak_ext, float(np.max(np.abs(ext))))

        # Stroke check on EVERY sample (batched, cheap) — the real per-sample
        # backstop the decimated condition check leans on.
        hard_min = wlimits.leg_hard_min_mm
        hard_max = wlimits.leg_hard_max_mm
        oob = (ext < hard_min) | (ext > hard_max)
        if np.any(oob):
            si, li = np.argwhere(oob)[0]
            return FeasibilityReport(
                ok=False, code=WORKSPACE,
                reasons=[f"leg {li} out of stroke ({ext[si, li]:.1f} mm) on the "
                         f"follower segment"],
                peak_leg_ext_mm=peak_ext)

        # Decimated condition-number SVD (defence-in-depth).
        idx = np.linspace(0, n - 1, min(cond_samples, n)).astype(int)
        conds = _batched_condition(leg_vecs[idx], R[idx], geom)
        worst = float(np.max(conds))
        if worst > wlimits.cond_hard:
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=[f"on the follower segment the platform is near a "
                         f"pose where the legs lose control of some "
                         f"direction (Jacobian condition {worst:.1f} > "
                         f"{wlimits.cond_hard:.1f}): a small platform move "
                         f"there needs an unrealistic leg speed. Adjust the "
                         f"path to avoid that pose."],
                peak_leg_ext_mm=peak_ext)

        # Leg vel/acc/jerk by finite differences of the sampled extensions.
        vel = np.diff(ext, axis=0) / dt
        acc = np.diff(vel, axis=0) / dt
        jerk = np.diff(acc, axis=0) / dt
        peak_vel = max(peak_vel, float(np.max(np.abs(vel))))
        peak_acc = max(peak_acc, float(np.max(np.abs(acc))))
        peak_jerk = max(peak_jerk,
                        float(np.max(np.abs(jerk))) * _FOLLOW_JERK_MARGIN)

    # Degenerate (HoldPlan / zero-segment) branch: the per-segment loop above ran
    # no geometry checks, so mirror validate()'s degenerate branch and gate the
    # single held pose (finiteness + stroke + decimated condition). Without this a
    # zero-segment plan — e.g. an out-of-stroke build_graceful_stop at-rest HoldPlan
    # — would pass validate_follow with ZERO checks (the finding this closes).
    if not plan.segments:
        hold_pose = np.asarray(plan.state_at(0.0)[0], dtype=float)[None, :]  # (1,6)
        if not np.all(np.isfinite(hold_pose)):
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=["pose contains non-finite values (NaN/Inf) on the held "
                         "follower pose"])
        leg_vecs, R = _batched_leg_vectors(hold_pose, geom)
        ext = np.linalg.norm(leg_vecs, axis=2) - geom.init_leg_lengths_mm  # (1,6)
        peak_ext = float(np.max(np.abs(ext)))
        oob = (ext < wlimits.leg_hard_min_mm) | (ext > wlimits.leg_hard_max_mm)
        if np.any(oob):
            li = int(np.argwhere(oob)[0][1])
            return FeasibilityReport(
                ok=False, code=WORKSPACE,
                reasons=[f"leg {li} out of stroke ({ext[0, li]:.1f} mm) on the "
                         f"held follower pose"],
                peak_leg_ext_mm=peak_ext)
        worst = float(np.max(_batched_condition(leg_vecs, R, geom)))
        if worst > wlimits.cond_hard:
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=[f"on the held follower pose the platform is near a "
                         f"pose where the legs lose control of some "
                         f"direction (Jacobian condition {worst:.1f} > "
                         f"{wlimits.cond_hard:.1f}): a small platform move "
                         f"there needs an unrealistic leg speed. Adjust the "
                         f"path to avoid that pose."],
                peak_leg_ext_mm=peak_ext)

    # Knot-step bound — sampled at the wire knot spacing, identical to validate().
    peak_step = 0.0
    if plan.total_duration > 0.0:
        kdt = float(limits.knot_dt_s)
        n_knots = int(np.floor(plan.total_duration / kdt)) + 2
        kts = np.minimum(np.arange(n_knots) * kdt, plan.total_duration)
        rev = np.stack([_pose_to_rev(plan.state_at(float(tk))[0], geom, mm_to_rev)
                        for tk in kts])
        if n_knots > 1:
            peak_step = float(np.max(np.abs(np.diff(rev, axis=0))))

    step_bound = STEP_BOUND_MARGIN * float(limits.max_step_rev)
    code = OK
    reasons: list = []
    if peak_vel > limits.leg_vel_mmps:
        code = LIMIT_VEL
        reasons = [f"peak leg velocity {peak_vel:.2f} mm/s > "
                   f"{limits.leg_vel_mmps:.2f}"]
    elif peak_acc > limits.leg_acc_mmps2:
        code = LIMIT_ACC
        reasons = [f"peak leg acceleration {peak_acc:.2f} mm/s² > "
                   f"{limits.leg_acc_mmps2:.2f}"]
    elif peak_jerk > limits.leg_jerk_mmps3:
        code = LIMIT_JERK
        reasons = [f"peak leg jerk {peak_jerk:.0f} mm/s³ > "
                   f"{limits.leg_jerk_mmps3:.0f}"]
    elif peak_step > step_bound:
        code = STEP_BOUND
        reasons = [f"peak per-knot step {peak_step:.3f} rev > "
                   f"{step_bound:.3f} ({int(STEP_BOUND_MARGIN * 100)}% of "
                   f"{limits.max_step_rev:.3f})"]

    return FeasibilityReport(
        ok=(code == OK), code=code, reasons=reasons,
        peak_leg_vel_mmps=peak_vel, peak_leg_acc_mmps2=peak_acc,
        peak_leg_jerk_mmps3=peak_jerk, peak_leg_ext_mm=peak_ext,
        peak_step_rev=peak_step)


def _pose_to_rev(pose, geom, mm_to_rev) -> np.ndarray:
    """pose_6dof → motor_rev, the exact chain the emitter/pump use (scalar)."""
    pos, rot = _pose_to_pos_rot(pose)
    return pose_to_leg_lengths(pos, rot, geom) * mm_to_rev


# ═══════════════════════════════════════════════════════════════════════════
# Unified 7-DoF cycle gate (plan § 4 Phase 1) — validate_cycle
# ═══════════════════════════════════════════════════════════════════════════
#
# WHY A THIRD ENTRY POINT, and why it must NOT delegate to the two above.
# A ``cycle_plan.CyclePlan`` is knot-based: it carries no ``QuinticSegment``s at
# all, sets ``total_duration`` directly, and reconstructs a cubic Hermite between
# knots (the SAME curve the can-bridge's 500 Hz lane rebuilds from ``(u0, v0, u1,
# v1)`` once the wire carries the ``v1`` array). Every measurement loop in this
# module iterates ``plan.segments``. With none, BOTH gates collapse to a single
# sample at ``t = 0`` and then call the whole cycle feasible — measured on a
# deliberately violent 8-span x-sweep cycle (2026-08-30, pinned by
# ``tests/motion/test_validate_cycle.py``):
#   * :func:`validate` takes ``_segment_grids``' HoldPlan branch, so it reports
#     the leg vel/acc at ``t = 0`` only (621 mm/s, 3502 mm/s²), jerk 0 for the
#     entire cycle, and ``OK`` — every later knot goes unmeasured;
#   * :func:`validate_follow` takes its degenerate single-held-pose branch (the
#     ``if not plan.segments`` block above) and reports 0/0/0 with ``OK``.
# Only the knot-step pass, which samples ``state_at`` rather than the segments,
# survives in either — and neither has any concept of a 7th channel. Those are
# silent passes on an ungated trajectory, the exact failure the single-gate
# convention exists to make impossible. So this function samples the plan's own
# surface — ``state_at`` / ``hand_at`` — on the plan's own grid, and nothing here
# calls the two functions above.
#
# WHERE THE SAMPLES GO (and why the last one is nudged).
# ``TrajectoryPlan``'s contract says ``state_at(t >= total_duration)`` returns the
# TERMINAL HOLD: the final pose with ZERO twist and ZERO accel. A cycle ends at the
# THROW, moving at the take-off velocity, so sampling the last knot at exactly
# ``total_duration`` would read a hard stop and hide the release velocity from
# every limit gate — a plan whose release blows the hand or leg ceiling would pass.
# The final sample is therefore taken at ``nextafter(total_duration, 0)``: the last
# representable instant still inside the plan, which ``CyclePlan._locate`` resolves
# to ``s ≈ 1`` on the final span. ``test_validate_cycle.py`` pins that the cliff
# does not mask an over-limit release.

#: Sub-samples per knot span for the POSE track. The knots themselves are always
#: sampled (they are indices ``0, m, 2m, …``), and the per-knot step bounds read
#: exactly that subset; the intermediate samples exist because leg velocity is
#: NOT captured by knot sampling alone. Pose acceleration is linear in ``s`` on a
#: cubic span, so its extremum IS at a knot — on ONE SIDE of it: the acceleration
#: jumps across a knot, a grid row holds only one of the two limits, and pass 1
#: therefore reads both in closed form (2026-09-21, the block under ``peak_vel``)
#: — but pose velocity is quadratic and
#: can peak strictly inside a span, and the leg chain (``J·twist``) inherits that.
#: Sizing (2026-08-30): the excursion a velocity extremum can hide is bounded by
#: ``a²/(2·j)``; on the xy channel the cup QP's ``max_jerk_xy = 300 m/s³`` box puts
#: that at ~42 mm/s for a 5 m/s² knot — 4 % of the 1000 mm/s sitting limit — so a
#: modest mesh closes it, and 4 keeps a ~21-knot cycle at ~81 analytic samples,
#: the cost of a single :func:`validate` segment. The HAND channel does NOT use
#: this mesh: its span extrema are closed-form (see :func:`_hand_span_extrema`),
#: which is exact rather than merely dense.
_CYCLE_SAMPLES_PER_KNOT = 4

#: Operating slider band, in HAND MOTOR revs (the firmware's homed frame). The top
#: is the catch prime (``hw.JB_OP_HAND_CATCH_PRIME_REV``); the
#: bottom is the homed zero. A cycle whose slider leaves this band is refused —
#: not clamped — because the realisation (``cup_realize.decompose``) already
#: clamps, and a clamped slider silently moves the cup somewhere other than where
#: the cup plan put it.
HAND_STROKE_MIN_REV = 0.0
HAND_STROKE_MAX_REV = float(hw.JB_OP_HAND_CATCH_PRIME_REV)

#: The floor a plan's FIRST knot may sit at, when the hand is parked below the
#: homed zero. Not a relaxation of the operating band — a statement about where
#: the machine actually rests.
#:
#: IMPORTED, not derived here: :data:`hw.HAND_HOMED_REST_FLOOR_REV` is
#: the one canonical spelling of the settled-at-retract lower edge
#: (``jugglebot_homing.hand_abs_pos_rev - jugglebot_homing.hand_settle_band_rev``,
#: ``config/hardware_config.yaml``) and carries the derivation. -0.20 rev =
#: -6.326 mm of slider. Re-exported under this module's namespace because the
#: refusal texts below quote it and every reader of a ``HAND_STROKE`` refusal
#: comes here first.
#:
#: WHY A KNOT BELOW ZERO IS SAFE TO PLAN THROUGH, and only here: the firmware
#: clips every commanded hand setpoint to ``[0, HAND_MOTOR_MAX_POSITION]``
#: (``odrive_protocol.h::clip_position``), so a sub-zero knot is EXECUTED as a
#: hold at the floor rather than as a command past the bottom of travel. The
#: 2026-09-05 sitting measured exactly that: a hand parked at -0.0976 rev was
#: pulled to 0.0 by the first streamed frame — 3 mm, benign, once.
#:
#: The tolerance is deliberately anchored to the plan's OWN first knot rather
#: than opened to a constant: a track that DIVES below where it started is still
#: refused, because that is a plan commanding travel the machine does not have.
HAND_HOMED_REST_FLOOR_REV = float(hw.HAND_HOMED_REST_FLOOR_REV)

#: Dive tolerance below the parked start, in revs. The floor above is anchored to
#: the plan's OWN first knot, and the hand track is a cubic Hermite: with a
#: near-zero start velocity its interior stationary point can sit an
#: infinitesimal distance BELOW knot 0 without the plan going anywhere. Measured
#: on the 2026-09-06 carry: the first span's extremum landed 2.5e-06 rev under
#: knot 0 at t = 0.000384 s. That is 79 NANOMETRES of slider — the interpolant's
#: own curvature, not a command.
#:
#: 1e-4 rev = 3.2 um: three orders of magnitude above that interpolation noise
#: and three below the ~1 mm the firmware clip actually produces on a sub-zero
#: knot, so it admits the curvature and still refuses any dive a machine could
#: execute or an encoder could see.
_HAND_DIVE_TOL_REV = 1e-4

#: How far an IN-BAND plan (one whose first knot is above the homed zero, so
#: :func:`_cycle_stroke_floor` returns the strict :data:`HAND_STROKE_MIN_REV`)
#: may dip below that floor before ``HAND_STROKE`` refuses it, in revs.
#: 0.01 rev = 0.33 mm of slider.
#:
#: A STOPGAP, owner decision 2026-11-01. That Sitting refused 9 installs (6
#: goals ended) at -0.000 .. -0.004 rev, every one the hop-start skill-2
#: CATCH at t = 0.488 s, the exact middle of a 25 ms span. The cause is
#: structural: the cup QP bounded the slider at its KNOTS only, and the
#: catch-to-throw reversal rides the box floor (band floor + the 2 mm inset,
#: 0.0614 rev), so the cubic between two floor knots sat about a·dt²/8 below
#: them: 0.065 rev at the ~830 rev/s² of that reversal. The real fix is the
#: planner's between-knot rows (``cup_cycle.Z_BOX_SAMPLES_PER_KNOT``,
#: INVARIANTS I-PLAN-15); this tolerance keeps a Sitting flying if a window
#: those rows do not cover still lands a hair under the floor.
#:
#: Why 0.01 is physically harmless: the firmware clips every hand setpoint at
#: 0.0 rev (``odrive_protocol.h::clip_position``), so a dip this size is
#: EXECUTED as a 0.33 mm hold at the floor, and the homed end stop is 0.1 rev
#: (3.3 mm) further down. The refusal text keeps quoting the RAW value and the
#: true 0.0 floor. Parked plans (floor already lowered to the first knot) do
#: not get it: their dive tolerance is :data:`_HAND_DIVE_TOL_REV`.
HAND_STROKE_FLOOR_TOL_REV = 0.01

#: The physical end stop. Crossing the operating band is a refusal; crossing THIS
#: is a materially worse fact (the 2026-07-27 sitting made light physical contact
#: with it), so the refusal names it separately rather than reporting one
#: undifferentiated "out of stroke".
HAND_HARD_STOP_REV = float(hw.GEOM_HAND_MOTOR_HARD_STOP_REVS)

#: Stroke reserved below the catch, on top of the computed deceleration distance.
#: The rev-space twin of ``cup_cycle.CupCycleConfig.catch_runway_margin_m``
#: (0.020 m) through the package's slider gain. Restated here rather than imported
#: because ``cup_cycle`` is a PLANNER and this is the gate it will be checked by —
#: importing upward would invert the layering. ``test_validate_cycle.py`` pins the
#: two against each other so the second spelling cannot drift.
#: C-CUP-2's dive floor in g — the SAME generated constant ``cup_cycle`` builds
#: its QP row from (``cup_cycle.CONTACT_ACC_FLOOR_G``), read here directly rather
#: than imported so this module keeps its one-way dependency: ``cup_cycle``
#: imports nothing from here and ``unified_cycle`` imports both.
CUP_CONTACT_ACC_FLOOR_G = float(hw.JB_TRAJ_CUP_CONTACT_ACC_FLOOR_G)
#: The floor in mm/s² (world z up). Negative: it is a LOWER bound on a downward
#: acceleration, and upward acceleration is unbounded by this contract (the hand
#: runway owns that side).
CUP_CONTACT_ACC_FLOOR_MMPS2 = -CUP_CONTACT_ACC_FLOOR_G * GRAVITY_MMS2
#: mm of cup travel per motor rev — the LEVEL slider map.
_CUP_MM_PER_HAND_REV = 1000.0 / float(hw.HAND_REV_PER_M)
#: The additive constant of the level cup map
#: (``cup_z = pose_z + hand_mm + _CUP_Z_OFFSET_MM`` at the default active z).
#: It cancels in the acceleration and is used only to size the TILT LEVER, where
#: a few mm of error in a 150-750 mm arm is third-order.
_CUP_Z_OFFSET_MM = (float(CUP_Z_BASE_MM) + float(SLIDER_REV_ZERO_MM)
                    - float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM))

CATCH_RUNWAY_MARGIN_M = 0.020
CATCH_RUNWAY_MARGIN_REV = CATCH_RUNWAY_MARGIN_M * float(hw.HAND_REV_PER_M)


def _hand_span_extrema(p0, v0, p1, v1, h):
    """Exact extrema of ONE cubic Hermite hand span.

    Returns ``(s_stationary, peak_abs_vel, peak_abs_acc)``: the normalised
    positions inside ``(0, 1)`` where the velocity vanishes (i.e. where the
    POSITION extrema are — the caller reads those back through the plan), and the
    exact velocity and acceleration peaks over the span.

    Closed form, not sampling. On a cubic Hermite the velocity is a quadratic in
    the normalised span coordinate ``s`` and the acceleration is LINEAR in it, so:

      * ``|a|`` peaks at a span END — both ends are evaluated and the larger wins;
      * ``|v|`` peaks at an end OR at the single stationary point of the quadratic;
      * the POSITION extrema are the ends plus wherever the velocity crosses zero.

    Returning the true extrema rather than a dense-sample maximum matters here
    because the hand is the channel with the QP's big jerk box
    (``max_jerk_z = 6000 m/s³`` ⇒ ~1.9e5 rev/s³): at the 3500 rev/s² acceleration
    limit a velocity extremum hidden between two knots is worth up to
    ``a²/(2j) ≈ 32 rev/s``, 16 % of the 200 rev/s limit. A gate that misses 16 %
    of the hand's speed is not a gate.

    ``s`` values are returned to the caller (which re-evaluates POSITION through
    the plan's own ``hand_at``, so the gate can never disagree with the curve the
    plan will actually emit); velocity and acceleration are returned as numbers
    because they are exact from the coefficients alone.
    """
    d = (p0 - p1) / h
    # vel(s) = A s² + B s + C  (already d/dt, not d/ds)
    a_q = 6.0 * d + 3.0 * (v0 + v1)
    b_q = -6.0 * d - 4.0 * v0 - 2.0 * v1
    c_q = v0
    # acc(s) = (2 A s + B) / h — linear, so the ends bound it.
    acc0 = b_q / h
    acc1 = (2.0 * a_q + b_q) / h
    peak_acc = max(abs(acc0), abs(acc1))

    peak_vel = max(abs(v0), abs(v1))
    if a_q != 0.0:
        s_star = -b_q / (2.0 * a_q)
        if 0.0 < s_star < 1.0:
            peak_vel = max(peak_vel,
                           abs(a_q * s_star * s_star + b_q * s_star + c_q))

    # Position extrema: the ends plus the real roots of vel(s) == 0 inside (0, 1).
    s_stationary = []
    if a_q != 0.0:
        disc = b_q * b_q - 4.0 * a_q * c_q
        if disc >= 0.0:
            root = np.sqrt(disc)
            for s in ((-b_q + root) / (2.0 * a_q), (-b_q - root) / (2.0 * a_q)):
                if 0.0 < s < 1.0:
                    s_stationary.append(float(s))
    elif b_q != 0.0:
        s = -c_q / b_q
        if 0.0 < s < 1.0:
            s_stationary.append(float(s))
    return s_stationary, peak_vel, peak_acc


def _cycle_sample_times(n_knots, dt, total_duration, m):
    """Sample times for a cycle plan: ``m`` sub-samples per span, knots included.

    The last entry is nudged one ULP below ``total_duration`` — see the module
    block above on the terminal-hold cliff. Knot samples are exactly the entries
    at indices ``0, m, 2m, …``.
    """
    n_spans = int(n_knots) - 1
    ts = np.arange(n_spans * m + 1, dtype=float) * (float(dt) / m)
    ts[-1] = np.nextafter(float(total_duration), 0.0)
    return ts


def _cup_contact_floor_check(cycle_plan):
    """``(min_a_cup_z_mmps2, reason_or_None)`` over EVERY range in the plan's
    contact window(s).

    C-CUP-2's gate half: the QP bounded the CUP plan it solved; this re-measures
    the bound on the REALISED 7-channel plan the machine will actually stream.

    **The quantity.**  ``a_cup,z = d²/dt²[pose_z + slider_mm]`` — the LEVEL cup
    map (``unified_cycle.cup_state_from_platform`` with ``a_z = 1``).  The exact
    map subtracts a tilt drop ``arm·(1 − cos θ)``; inside a contact window
    C-CUP-1 keeps the commanded tilt sub-degree, where that term is small against
    a 6864 mm/s² floor (MEASURED 2026-09-18 — see the QP-slack note on
    ``cup_cycle``'s contact row for the number).  Both channels are linear in the
    knot values, so they are summed into ONE series and differentiated once.

    **One-sided accelerations, and which one.**  Every channel is a cubic
    Hermite, so acceleration is LINEAR inside a span and DISCONTINUOUS across a
    knot (up to ``HAND_C2_TOL`` on the hand, unbounded in principle on the pose).
    Linear inside a span means the span's minimum is at one of its two ends, so
    evaluating both one-sided values at every knot bounds the WHOLE window — no
    sub-sampling, no per-knot Python loop.  The gate takes the MINIMUM (most
    negative) of the two sides at an interior knot: the conservative choice,
    because the cup falls away from the ball if EITHER side of the knot dives,
    and a mean or a right-hand-only reading would miss a one-sided dip entirely.

    Spans strictly inside a range are what is measured — at that range's ``k0``
    only the forward side and at its ``k1`` only the backward side, because what
    the cup does outside its contact window is not this contract's business
    (notably the release knot, where ``a = -g`` is the planned limiting case and
    sits one knot past a throw-terminated range's ``k1``).

    **Multiple ranges (2026-09-18, the tuple-of-ranges field).**  A chained
    plan's ``contact_knots`` is a tuple of sorted, non-overlapping ranges — the
    two windows either side of a ballistic flight, for instance.  Every range is
    evaluated the SAME pass: their spans are OR-ed into one boolean mask over
    the plan's knots (never a Python loop over knots — the number of ranges is
    the only Python-level loop, and it is a handful, not the knot count, so
    ``test_validate_cycle_budget.py``'s < 10 ms assert stays satisfied), and the
    reported knot/value is simply the worst over the union.
    """
    ck = getattr(cycle_plan, 'contact_knots', None)
    if not ck:
        return None, None
    n = int(cycle_plan.n_knots)
    h = float(cycle_plan.dt)
    n_spans = max(n - 1, 0)
    span_mask = np.zeros(n_spans, dtype=bool)
    for rng in ck:
        k0, k1 = int(rng[0]), int(rng[1])
        if k1 <= k0:
            # A degenerate ONE-KNOT range: no span lies inside it, so there is
            # nothing this bound may speak about for THIS range. Reading the
            # spans that merely TOUCH the knot would reach OUTSIDE the range,
            # which is precisely what the contract forbids — the knot one past
            # a throw range's ``k1`` is the release, pinned at ``a = -g``, so a
            # touching read refuses every throw. A one-knot range only ever
            # arises from CLIPPING a real one (``unified_cycle``'s
            # head/tail/splice re-index), and the range that was clipped away
            # was gated on the plan it came from, so nothing is lost.
            continue
        i0, i1 = k0, k1 - 1                     # spans [i, i+1] inside [k0, k1]
        if i1 < i0 or i1 > n_spans - 1:
            continue
        span_mask[i0:i1 + 1] = True
    if not span_mask.any():
        return None, None

    mm = _CUP_MM_PER_HAND_REV
    z = np.asarray(cycle_plan.pose[:, 2], dtype=float) + cycle_plan.hand_rev * mm
    vz = (np.asarray(cycle_plan.pose_vel[:, 2], dtype=float)
          + cycle_plan.hand_vel_rps * mm)
    # ── the tilt drop, and why it is NOT neglected ───────────────────────────
    # The exact map is ``cup_z = level_z - arm*(1 - cos θ)``: a tilted cup hangs
    # LOWER on its lever than a level one, so banking adds vertical acceleration
    # the cup QP never modelled (the QP plans a cup POINT; the tilt is chosen
    # afterwards by ``cup_realize.tilt_schedule``).  MEASURED 2026-09-18 on the
    # ``test_validate_cycle_budget`` 1.4 s STEADY window (peak tilt 2.56°): the
    # realised cup dives **36 mm/s² harder** than the QP's own knot value at the
    # first window knot.  Small, but the term grows as θ² and the cap is 12°, so
    # dropping it would make the gate optimistic exactly where a hard bank meets
    # a ball — the one case this contract exists for.  It is a smooth, heavily
    # smoothed (``_accel_bounded_schedule``) and comparatively tiny correction,
    # so a central second difference at the knot spacing carries it; the large
    # level part stays analytic and one-sided.
    tilt = np.hypot(np.asarray(cycle_plan.pose[:, 3], dtype=float),
                    np.asarray(cycle_plan.pose[:, 4], dtype=float))
    arm = z + _CUP_Z_OFFSET_MM - float(CUP_TILT_CENTER_Z_MM)
    drop = arm * (1.0 - np.cos(tilt))
    d2_drop = np.zeros_like(drop)
    if n >= 3:
        d2_drop[1:-1] = (drop[:-2] - 2.0 * drop[1:-1] + drop[2:]) / (h * h)
        d2_drop[0] = d2_drop[1]
        d2_drop[-1] = d2_drop[-2]
    idx = np.nonzero(span_mask)[0]               # spans strictly inside ANY range
    p0, v0 = z[idx], vz[idx]
    p1, v1 = z[idx + 1], vz[idx + 1]
    # The same closed-form Hermite acceleration pass 5 uses: s=0 (a span's left
    # end) and s=1 (its right end).
    a_right = ((-6.0 * p0 + 6.0 * p1) / (h * h) + (-4.0 * v0 - 2.0 * v1) / h
               - d2_drop[idx])
    a_left = ((6.0 * p0 - 6.0 * p1) / (h * h) + (2.0 * v0 + 4.0 * v1) / h
              - d2_drop[idx + 1])
    both = np.concatenate([a_right, a_left])
    knots = np.concatenate([idx, idx + 1])
    j = int(np.argmin(both))
    worst = float(both[j])
    if worst >= CUP_CONTACT_ACC_FLOOR_MMPS2:
        return worst, None
    bad = both < CUP_CONTACT_ACC_FLOOR_MMPS2
    n_violating = int(np.unique(knots[bad]).size)
    n_checked = int(np.unique(knots).size)
    ranges_str = ', '.join('(%d, %d)' % (int(r[0]), int(r[1])) for r in ck)
    return worst, (
        "cup contact: a_cup,z %.0f mm/s^2 at knot %d < floor %.0f mm/s^2 "
        "(%.2f g) — %d/%d knots violate over contact_knots=[%s] — the cup "
        "falls away from a ball it is holding, which reads as HELD/EMPTY/HELD "
        "at the sensor and shrinks the catch tolerance to the arrival jitter. "
        "Raise the dive (C-CUP-2, plans/active/cup-contact-contract.md), not "
        "this floor."
        % (worst, int(knots[j]), CUP_CONTACT_ACC_FLOOR_MMPS2,
           -CUP_CONTACT_ACC_FLOOR_G, n_violating, n_checked, ranges_str))


def _cup_axes_batch(rx, ry):
    """``tilt_geometry.cup_axis`` over arrays: the rotvec ``[rx, ry, 0]`` applied to
    +z (Rodrigues with ``k.z = 0``): ``(ry*s, -rx*s, cos t)``, ``t = |(rx, ry)|``,
    ``s = sin(t)/t``.  Pinned to the scalar by
    ``test_batched_cup_geometry_is_the_planners_own``."""
    t = np.hypot(rx, ry)
    s = np.sinc(t / np.pi)
    return np.stack([ry * s, -rx * s, np.cos(t)], axis=-1)


def _cup_positions_batch(pose, hand_rev):
    """Cup-opening positions (mm, (n, 3)) for pose rows + hand revs - the exact
    inverse map ``unified_cycle.cup_state_from_platform`` implements at its default
    ``RealizeConfig``, over arrays.  A second copy of the map, because the gate
    budget (``test_validate_cycle_budget.py``, 10 ms) cannot afford 3 scalar calls
    per interior knot (2.8 ms measured 2026-10-18); the two are pinned equal by
    ``test_batched_cup_geometry_is_the_planners_own``."""
    a = _cup_axes_batch(pose[:, 3], pose[:, 4])
    slider = hand_rev * _CUP_MM_PER_HAND_REV + float(SLIDER_REV_ZERO_MM)
    dz = pose[:, 2] - float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM)
    c_z = float(CUP_TILT_CENTER_Z_MM)
    cup_z = (slider + dz + float(CUP_Z_BASE_MM) + c_z * (1.0 - a[:, 2])) / (2.0 - a[:, 2])
    arm = cup_z - c_z
    return np.stack([pose[:, 0] + arm * a[:, 0], pose[:, 1] + arm * a[:, 1], cup_z],
                    axis=-1)


def _cup_stroke_end_knot(cycle_plan, evidence, k_last=None) -> int:
    """The knot at which the hand's catch stroke has finished BRAKING, for one catch record.

    With ``v_td`` the hand velocity at the INTERPOLATED touch-down
    (``cycle_plan.hand_at(evidence.t_s)``), ``s(k) = hand_vel_rps[k] *
    sign(v_td)`` the stroke speed at knot ``k`` and ``k_last`` the window's last
    contact knot (default: the plan's last knot):

        ``k_b   = min{k >= catch_k : s(k + 1) < s(k)}``  (the speed peak: braking starts)
        ``k_end = min{k > k_b : s(k) <= CUP_STROKE_DONE_FRAC * |v_td|  or  s(k) >= s(k - 1)}``

    - the first knot after braking starts where the hand has shed 98 % of its
    touch-down speed (or reversed), OR has stopped slowing down.  The second
    clause is what keeps the exemption to BRAKING: a carry whose hand dips into
    the throw's wind-up before it ever stops (rung-1 at dwell 0.30: stroke speed
    7.79 -> 7.92 rev/s at knot 41, then 11.8) is judged from the knot the speed
    turns, not from the wind-up's end.  ``n_knots`` when braking starts but never
    finishes on this plan.  Any numerical wiggle ends the span EARLY, i.e. judges
    more knots - the safe direction.

    **There is braking to exempt only if the hand actually brakes.**  The result
    is ``catch_k + 1`` (the window is judged from touch-down + 1, as before the
    2026-10-19 amendment) when

    (a) ``|v_td| < CUP_STROKE_MIN_SPEED_RPS`` (1e-3 rev/s counts as zero: nothing
        to brake), or
    (b) no speed peak followed by a fall exists at or before ``k_last`` (the
        stroke speed after touch-down is constant or rising right up to the
        window's last contact knot) - without this clause the ``k_b`` search ran
        off the end and the WHOLE window was exempt, which is not what the owner
        exempted (BRAKING only).

    Read off the REALISED hand, not ``|v_td| / hand_acc_limit_rps2``: the
    planner brakes at ~440 rev/s^2, not the hand_acc_limit (3900 rev/s^2 then, 4500 since 2026-11-01), so the
    limit-derived span is 13 ms - under one knot - against the 6-8 braking knots
    measured 2026-10-19 (k_b / k_end: reload held-axis LANDING 20 / 28; R5
    Holding start fed skill 2 12 / 19; rung-1 carry dwell 0.50 36 / 42).
    """
    k_c = int(evidence.knot)
    n = int(cycle_plan.n_knots)
    k_lim = n - 1 if k_last is None else min(int(k_last), n - 1)
    _, v_td = cycle_plan.hand_at(float(evidence.t_s))
    if abs(v_td) < CUP_STROKE_MIN_SPEED_RPS:
        return k_c + 1
    sp = np.asarray(cycle_plan.hand_vel_rps, dtype=float) * (1.0 if v_td > 0.0 else -1.0)
    done = CUP_STROKE_DONE_FRAC * abs(v_td)
    k_b = k_c
    while k_b + 1 <= k_lim and sp[k_b + 1] >= sp[k_b] and sp[k_b] > done:
        k_b += 1
    if not (k_b + 1 <= k_lim and sp[k_b + 1] < sp[k_b] and sp[k_b] > done):
        return k_c + 1                  # no peak-then-fall in the window: no braking
    for k in range(max(k_b + 1, k_c + 1), n):
        if sp[k] <= done or sp[k] >= sp[k - 1]:
            return k
    return n


def _cup_seating_check(cycle_plan, detail: bool = False):
    """``(max_resid_deg, min_az_g, cone_reason, floor_reason)`` - C-CUP-4's gate half.

    On every JUDGED loaded knot of every catch window - from the stroke end
    ``k_end`` (:func:`_cup_stroke_end_knot`) to the window's last contact knot
    (the contact range opens 5 knots BEFORE touch-down, so the range start is
    NOT the loaded start; the catch record's own knot is) - the cup's REALISED
    specific force ``a - g`` must lie within ``CUP_SEATING_CONE_DEG`` of the
    PRESCRIBED cup axis (``tilt_geometry.cup_axis(pose[k, 3], pose[k, 4])``) and
    keep ``a_z + g >= CUP_SEATING_FLOOR_G * g`` (origins at the constants).

    **The braking knots are exempt from the CONE only** (amended 2026-10-19,
    owner): ``catch_k + 1 .. k_end - 1`` is the hand stroke braking the ball INTO
    the cup, and the centred reading at ``catch_k + 1`` straddles touch-down - the
    15:23 columns refusals (31.6-41.7 deg, always that one knot) were that
    transient, which the hardware flies.  Their worst cone reading is returned in
    ``detail`` (recorded on the report as ``max_cup_braking_deg``), never
    refused.  **The 0.30 g FLOOR keeps its original span**: ``a_z + g >=
    CUP_SEATING_FLOOR_G`` is checked over judged AND braking knots
    (``catch_k + 1 .. last contact knot``), and ``min_cup_seating_az_g`` is the
    minimum over that whole span.  Measured 2026-10-19 (the five real plans, the
    minimum ``a_z + g`` over the BRAKING knots only): reload LANDING clean and
    ball-17 capture 1.334 g (knot 27), Holding start skill 2 1.437 g (knot 17),
    Holding start feed catch (skill 1) 0.743 g (knot 12), rung-1 dwell 0.50 1.168 g
    (knot 36), columns catch-carry-throw 1.170 g (knot 36) - all well above the
    floor, so keeping the floor over the braking knots costs those plans nothing.
    A carry that overlaps the braking stroke is not judged on the CONE there - the
    accepted hole the module block above names.  A hand that never brakes
    (constant / rising speed after touch-down) has no braking span at all
    (:func:`_cup_stroke_end_knot` returns ``catch_k + 1``).

    **The estimator, and why it is this one.**  ``a`` is the centred second
    difference of the REALISED plan's cup-opening position at the knots - the
    plan the machine will stream, not the QP's planned acceleration.  The two
    differ by up to 8 deg at the window's first loaded knot (measured 2026-10-17 on
    the rung-1 window: 18.68 deg realised vs 26.6 deg QP), and only the realised
    reading is the plan's "realised-plan residual".  A one-sided Hermite
    acceleration is not used for the lateral part because the cup xy is a
    nonlinear function of pose, tilt and slider; the centred difference is
    its knot-average.  The last knot of a plan has no right neighbour, so a
    window that ends on the plan's last knot is judged to its second-to-last.

    Windows with no catch record (a launch, a held-at-start window) have no
    touch-down to start the loaded span from, and are not judged here.  A window
    whose loaded span is braking knots only has no carry for the CONE to judge
    (``max_resid_deg`` is ``None``) but its floor is still checked.

    ``detail=True`` appends a dict ``{'braking_deg', 'stroke_end_k'}`` (worst
    exempt reading or ``None``; one stroke-end knot per judged-window catch
    record, or ``None``) for :func:`validate_cycle`'s report.
    """
    def _out(deg, azg, cone, floor, braking=None, ends=None):
        if detail:
            return deg, azg, cone, floor, {'braking_deg': braking,
                                            'stroke_end_k': ends}
        return deg, azg, cone, floor

    ev = getattr(cycle_plan, 'catch_evidence', None)
    ck = getattr(cycle_plan, 'contact_knots', None)
    if not ev or not ck:
        return _out(None, None, None, None)
    n = int(cycle_plan.n_knots)
    judged, braking, ends = set(), set(), []
    for e in ev:
        for k0, k1 in ck:
            if int(k0) <= int(e.knot) <= int(k1):
                last = min(int(k1), n - 2)
                k_end = _cup_stroke_end_knot(cycle_plan, e, k_last=int(k1))
                ends.append(int(k_end))
                braking.update(range(int(e.knot) + 1, min(k_end - 1, last) + 1))
                judged.update(range(k_end, last + 1))
    braking -= judged
    if not judged and not braking:
        return _out(None, None, None, None, None, tuple(ends) or None)
    ks_all = np.array(sorted(judged | braking))
    h = float(cycle_plan.dt)
    # centred second difference of the realised cup-opening position, one pass
    lo, hi = int(ks_all[0]) - 1, int(ks_all[-1]) + 1
    pose = np.asarray(cycle_plan.pose[lo:hi + 1], dtype=float)
    cup = _cup_positions_batch(pose, np.asarray(cycle_plan.hand_rev[lo:hi + 1],
                                                dtype=float))
    spec_full = np.zeros_like(cup)
    spec_full[1:-1] = (cup[2:] - 2.0 * cup[1:-1] + cup[:-2]) / (h * h)
    spec_full[:, 2] += GRAVITY_MMS2                    # a - g (g = -z)
    spec = spec_full[ks_all - lo]
    axes = _cup_axes_batch(np.asarray(cycle_plan.pose[ks_all, 3], dtype=float),
                           np.asarray(cycle_plan.pose[ks_all, 4], dtype=float))
    cosang = np.clip(np.einsum('ij,ij->i', spec, axes)
                     / np.linalg.norm(spec, axis=1), -1.0, 1.0)
    deg_all = np.degrees(np.arccos(cosang))
    az_all = spec[:, 2] / GRAVITY_MMS2
    is_judged = np.array([int(k) in judged for k in ks_all], dtype=bool)
    braking_deg = (float(deg_all[~is_judged].max()) if (~is_judged).any()
                   else None)
    ends_t = tuple(ends)
    ends_txt = ', '.join(str(k) for k in ends_t)
    cone_reason = floor_reason = None
    deg_max = None
    if is_judged.any():
        ks, deg = ks_all[is_judged], deg_all[is_judged]
        jd = int(np.argmax(deg))
        deg_max = float(deg[jd])
        if deg[jd] > CUP_SEATING_CONE_DEG + _SEATING_EPS:
            bad = deg > CUP_SEATING_CONE_DEG + _SEATING_EPS
            cone_reason = (
                "cup seating (C-CUP-4): realised specific force %.1f deg off the "
                "prescribed cup axis at knot %d > cone %.0f deg - %d/%d loaded "
                "knots after the catch stroke ends (knot %s) outside it; the ball "
                "would skid on the cup wall. The cone is 45 deg since 2026-10-19, "
                "judged from the stroke end (braking knots exempt); 30 deg is the "
                "fall-back if a carry loses the ball, and the plan's 20 deg "
                "(decision 29) is the P3 shaper target."
                % (float(deg[jd]), int(ks[jd]), CUP_SEATING_CONE_DEG,
                   int(bad.sum()), int(ks.size), ends_txt))
    # The FLOOR runs over judged AND braking knots (touch-down + 1 .. last
    # contact knot): the 2026-10-19 amendment exempted the CONE on the braking
    # knots, not the 0.30 g floor.
    jf = int(np.argmin(az_all))
    if az_all[jf] < CUP_SEATING_FLOOR_G - _SEATING_EPS:
        bad = az_all < CUP_SEATING_FLOOR_G - _SEATING_EPS
        floor_reason = (
            "cup seating (C-CUP-4): a_z+g %.3f g at knot %d < floor %.2f g - "
            "%d/%d loaded knots from touch-down + 1 to the window's last contact "
            "knot (braking knots included - only the cone exempts them; stroke "
            "end knot %s) below it; the cup is dropping away from a seated ball "
            "(the carry's floor, below C-CUP-2's 0.7 g free-cup contact floor; "
            "re-based 2026-10-18 below the hop's 0.320 g)."
            % (float(az_all[jf]), int(ks_all[jf]), CUP_SEATING_FLOOR_G,
               int(bad.sum()), int(ks_all.size), ends_txt))
    return _out(deg_max, float(az_all[jf]), cone_reason, floor_reason,
                braking_deg, ends_t)


def _catch_checks(cycle_plan):
    """``(min_closing_ratio, max_skid_mmps, reason)`` - CATCH_CLOSING_SPEED / CATCH_SKID.

    For each catch record on the plan, at the INTERPOLATED touch-down
    (``state_at`` / ``hand_at`` at ``t_s`` - a knot central difference is wrong by
    up to 4x: -538 vs -345 mm/s on the capture-span fixture) the realised cup
    velocity ``v`` is split along the receive axis ``u``:

    * axial ``v.u`` against the match target ``CATCH_MATCH_FRAC x`` the ball's
      arrival speed along ``u``; REFUSED below ``CATCH_CLOSING_SPEED_MIN_FRAC`` of
      it (ratio = axial / target);
    * skid ``|v - (v.u)u|`` - recorded, never refused.

    A ``'held_axis'`` record (``CatchEvidence.program``) is exempt from the
    closing-speed refusal (its skid is still recorded); every other program is
    judged.  A plan with a catch (``catch_k >= 0``) and no records is REFUSED by name
    ("catch evidence missing"), never skipped: a constructor that re-indexes a
    plan and drops them must not turn the check off.
    """
    ev = getattr(cycle_plan, 'catch_evidence', None)
    if not ev:
        if int(getattr(cycle_plan, 'catch_k', -1)) >= 0:
            return None, None, (
                "catch closing speed: catch evidence missing - the plan has a "
                "catch at knot %d but carries no arrival velocity / touch-down "
                "time / receive axis, so the closing speed cannot be judged; a "
                "constructor dropped CyclePlan.catch_evidence."
                % int(cycle_plan.catch_k))
        return None, None, None
    from jugglebot.motion.unified_cycle import cup_state_from_platform
    total = float(cycle_plan.total_duration)
    d = 1.0e-4
    ratios, skids, reasons = [], [], []
    for e in ev:
        t = float(e.t_s)
        t1 = min(t + d, total * (1.0 - 1e-12))
        t0 = t - d
        pts = []
        for tt in (t0, t1):
            pose, _, _ = cycle_plan.state_at(tt)
            rev, _ = cycle_plan.hand_at(tt)
            pts.append(cup_state_from_platform(pose, rev))
        v = (pts[1] - pts[0]) / (t1 - t0)
        u = np.asarray(e.axis, dtype=float)
        u = u / np.linalg.norm(u)
        axial = float(v @ u)
        skid = float(np.linalg.norm(v - axial * u))
        target = CATCH_MATCH_FRAC * float(np.asarray(e.vel_mm_s, dtype=float) @ u)
        skids.append(skid)
        if getattr(e, 'program', 'match') == 'held_axis':
            # EXEMPT by name (CATCH_CLOSING_SPEED comment): stationary cup at
            # touch-down by design.  The skid above is still recorded.
            continue
        if abs(target) < 1e-6:
            continue
        ratio = axial / target
        ratios.append(ratio)
        if ratio < CATCH_CLOSING_SPEED_MIN_FRAC:
            reasons.append(
                "catch closing speed: realised axial cup speed %.0f mm/s at "
                "touch-down (knot %d, t=%.3f s) is %.2f of the match target "
                "%.0f mm/s (%.1f x arrival along the receive axis) < %.2f - a "
                "near-hard catch; skid %.0f mm/s (logged, no threshold: "
                "100 mm/s covered every measured cell)."
                % (axial, int(e.knot), t, ratio, target, CATCH_MATCH_FRAC,
                   CATCH_CLOSING_SPEED_MIN_FRAC, skid))
    return (min(ratios) if ratios else None, max(skids) if skids else None,
            '; '.join(reasons) if reasons else None)


def _catch_seating_reasons(cycle_plan):
    """The seating + closing-speed reasons alone, for the early geometry returns."""
    _, _, cone, floor = _cup_seating_check(cycle_plan)
    _, _, closing = _catch_checks(cycle_plan)
    return [r for r in (floor, cone, closing) if r is not None]


def validate_cycle(cycle_plan, limits, geom, *,
                   samples_per_knot: int = _CYCLE_SAMPLES_PER_KNOT,
                   runway_margin_rev: float = CATCH_RUNWAY_MARGIN_REV
                   ) -> FeasibilityReport:
    """Feasibility gate for a 7-channel :class:`~cycle_plan.CyclePlan`.

    Same contract as :func:`validate` — a pure predicate over a fully-specified
    plan, returning a :class:`FeasibilityReport` whose ``code`` is the first
    failure in priority order and whose peaks are all populated — extended to the
    hand. It never mutates the plan and never stretches a duration.

    **It does not, and must not, delegate.** ``CyclePlan.segments`` is empty, so
    both gates above measure nothing on one; see the module block above this
    function for the two silent-pass paths that closes.

    The checks, in the order they can fail:

    1. **Geometry, per sample, first-failure-wins** (early return, exactly as
       :func:`validate`): non-finite pose or hand value → ``UNREACHABLE`` (a NaN
       sails through every numeric comparison below, so it is caught explicitly —
       ``CyclePlan``'s constructor rejects non-finite arrays too, and this is the
       defence-in-depth layer for a duck-typed plan or a post-construction
       mutation); slider outside ``[HAND_STROKE_MIN_REV, HAND_STROKE_MAX_REV]`` →
       ``HAND_STROKE``, naming the hard stop separately when that is crossed too;
       leg extensions outside the hard stroke → ``WORKSPACE``; Jacobian condition
       past the workspace bound → ``UNREACHABLE``. The FLOOR of the stroke band is
       the plan's own first knot when the hand is parked below the homed zero
       (:func:`_cycle_stroke_floor`), and an in-band plan may dip
       :data:`HAND_STROKE_FLOOR_TOL_REV` under the 0.0 floor (the 2026-11-01
       stopgap); the ceiling is never relaxed. On the
       ``HAND_STROKE``/``WORKSPACE``/condition-number ``UNREACHABLE`` early
       returns (every sample here is finite by construction) the cup-contact
       reason is APPENDED when ``contact_knots`` is set and violated — the code
       stays the geometry code, but the refusal still reports both facts at
       once (not on the non-finite early return, which measures nothing).
    2. **The catch runway, re-checked with the ACHIEVED catch velocity** →
       ``HAND_STROKE``. ``cup_cycle`` bounds this inside the QP with the TARGET
       catch speed (``catch_slider_vel_ratio × |v_ball,z|``) against a cup-frame
       floor that defaults to ``z_min_m``; the soft vertical match only approaches
       that target, and the real floor is the slider's own bottom of travel, which
       in the default configuration is ~0.21 m HIGHER than ``z_min_m``. So this is
       not a duplicate of the planner's bound — it is the first time the
       requirement is evaluated against both the achieved speed and the true
       floor. It shares ``HAND_STROKE`` because the fact it reports is a stroke
       fact: the travel below the catch is insufficient.
    3. **Limit ladder** (all peaks measured first, then prioritised): leg vel →
       leg acc → leg jerk → leg step, then hand vel → hand acc → hand step. The leg
       half is first and unchanged so a pose-track failure reports exactly the code
       it reports today.

    ``samples_per_knot`` meshes the POSE track only (see
    :data:`_CYCLE_SAMPLES_PER_KNOT`); the hand channel's extrema are closed-form
    per span and independent of it. ``runway_margin_rev`` is the reserve below the
    computed stopping distance.

    **VECTORISED (skill-stack R2, 2026-09-12) — what that did and did not change.**
    Pass 1 used to be a Python loop running one full IK chain per sample; it is now
    the batched chain ``_batched_jacobian`` / ``_batched_jacobian_dot`` over the
    whole grid at once, the same one the shaped gate (:func:`_validate_shaped_batched`)
    has driven since Phase 1a, and pass 4's per-knot step reads the leg extensions
    pass 1 already computed instead of re-running the position IK per knot. Passes
    2 and 3 are untouched: the hand's span extrema are closed-form and already
    cost nothing. Measured on this Jetson (2026-09-12, venv, idle box, min of 30
    after 2 warm-ups): a 40-knot segment **103.19 ms → 4.73 ms** (21.8x), the
    1.4 s / 57-knot reference cycle **160.21 ms → 6.28 ms** (25.5x), an 81-knot
    LAUNCH+STEADY chain **220.44 ms → 8.03 ms**. That is what makes the gate
    affordable as a per-skill RUNTIME assert (plan § 2.6 pins < 10 ms per 40-knot
    segment) instead of a planning-time luxury.

    **TWO-SIDED AT THE KNOTS (2026-09-21).** Leg acceleration is discontinuous at
    a knot (the pose channel is C1, not C2) and a sample grid reads each knot from
    one side only — which side was decided by a ULP in ``t / dt``, so
    ``peak_leg_acc_mmps2`` under-read the plan's true supremum by 10.8–24.3 % on
    measured plans and disagreed between a plan and a range view of the same plan.
    Pass 1 now evaluates both one-sided limits at every knot in closed form, and
    the FD jerk takes both differences that straddle a knot; both peaks can only
    read higher than before, never lower. The scalar twin named below carries the
    same two-sided read, spelled as a per-knot loop — that block is the one part
    of it that is not the pre-vectorisation code.
    ``logbook/2026-09-21-two-sided-knot-sampling.md``.

    The measured QUANTITIES are identical, not merely close: same samples, same
    formulas, same first-failure-wins ordering, same reason strings, same prefix
    peaks on an early return. Three operations are spelled differently and are
    therefore equal to ~1 ulp rather than bit-for-bit — the leg-vector rotation
    (``einsum`` vs ``rot @ nodes.T``), ``J @ twist`` (``einsum`` vs matmul) and the
    batched Rodrigues — exactly the three the shaped gate already ships.
    ``tests/motion/test_validate_cycle_vectorised.py`` holds the pre-vectorisation
    implementation verbatim and runs the two against each other over every code
    the ladder can emit, including limits set within 1e-6 relative of a measured
    peak where a last-bit difference would show as a flipped verdict.

    The plan must therefore expose the batched sampling surface
    (``CyclePlan.states_at`` / ``hands_at``) as well as the scalar one.
    """
    m = max(1, int(samples_per_knot))
    wlimits = _workspace_limits(geom)
    mm_to_rev = np.asarray(geom.mm_to_rev, dtype=float)

    dt = float(getattr(cycle_plan, 'dt', limits.knot_dt_s))
    total = float(cycle_plan.total_duration)
    n_knots = int(getattr(cycle_plan, 'n_knots', int(round(total / dt)) + 1))
    if n_knots < 2 or dt <= 0.0 or total <= 0.0:
        return FeasibilityReport(
            ok=False, code=UNREACHABLE,
            reasons=["cycle plan spans no time (%d knots, dt=%.4f s, "
                     "duration=%.4f s)" % (n_knots, dt, total)])
    catch_k = int(getattr(cycle_plan, 'catch_k', -1))

    ts = _cycle_sample_times(n_knots, dt, total, m)
    hand_limit_v = float(limits.hand_vel_limit_rps)
    hand_limit_a = float(limits.hand_acc_limit_rps2)
    # The stroke floor for THIS plan (see `_cycle_stroke_floor`). The catch
    # runway below deliberately keeps HAND_STROKE_MIN_REV instead: the runway
    # asks how much travel is left to STOP a catch in, and the answer is bounded
    # by the physical bottom of travel, not by wherever the hand happened to be
    # parked before the window started.
    stroke_min = _cycle_stroke_floor(cycle_plan)

    # ── Pass 1: geometry + hand stroke + analytic leg vel/acc, batched ──
    # A non-finite knot is a case this function EXISTS to catch and name (the
    # check is six lines below); numpy's own `invalid value encountered` warning
    # about the same fact is noise on the way to that refusal, and the scalar
    # loop's float arithmetic never raised it. Suppressed here and NOWHERE else —
    # every later array in this function is built from samples already proven
    # finite, so a warning from one of them is real news.
    with np.errstate(invalid='ignore'):
        poses, twists, accels = cycle_plan.states_at(ts)
        hand_revs, hand_vels = cycle_plan.hands_at(ts)

    # Non-finite first, and on its own: a NaN pose makes every geometric quantity
    # below NaN, and NaN fails every comparison, so it must be answered before the
    # batched chain is built rather than filtered out of it. The scalar loop
    # returned here with NO peaks populated (they are meaningless on a non-finite
    # sample) — reproduced exactly.
    finite = (np.all(np.isfinite(poses), axis=1)
              & np.all(np.isfinite(twists), axis=1)
              & np.all(np.isfinite(accels), axis=1))
    hand_finite = np.isfinite(hand_revs) & np.isfinite(hand_vels)
    bad_finite = ~(finite & hand_finite)
    if bad_finite.any():
        first = int(np.argmax(bad_finite))
        t_fail = float(ts[first])
        if not finite[first]:
            return FeasibilityReport(
                ok=False, code=UNREACHABLE,
                reasons=["pose state contains non-finite values (NaN/Inf) "
                         "at t=%.3fs" % t_fail])
        return FeasibilityReport(
            ok=False, code=UNREACHABLE,
            reasons=["hand channel contains non-finite values (NaN/Inf) "
                     "at t=%.3fs" % t_fail])

    J, leg_vecs, _R = _batched_jacobian(poses, geom)
    # `pose_to_leg_lengths` in batched form; `ext` is reused by pass 4's per-knot
    # step, which is why the step pass no longer re-runs the position IK.
    ext = np.linalg.norm(leg_vecs, axis=2) - geom.init_leg_lengths_mm   # (n,6)
    # The same normalised condition `compute_condition_number(..., J=J)` computes,
    # off the SAME J the leg vel/acc use — not a second Jacobian construction.
    J_cond = J.copy()
    J_cond[:, :, 3:] /= geom.plat_radius_mm
    conds = np.linalg.cond(J_cond)                                      # (n,)

    # `_stroke_floor_tol`: the in-band stopgap tolerance, the same number the
    # scalar `_hand_stroke_reason` accepts with (the two MUST agree sample for
    # sample, or pass 1 and pass 2 judge the same floor differently).
    stroke_bad = ~((hand_revs >= stroke_min - _stroke_floor_tol(stroke_min))
                   & (hand_revs <= HAND_STROKE_MAX_REV))
    ws_bad = np.any((ext < wlimits.leg_hard_min_mm)
                    | (ext > wlimits.leg_hard_max_mm), axis=1)
    cond_bad = conds > wlimits.cond_hard

    # Running maxima, so an early return can report the same PREFIX peaks the
    # scalar loop had accumulated when it stopped. The two prefixes differ by one
    # sample and the difference is load-bearing: the loop updated `peak_hand_rev`
    # BEFORE its stroke check (so a HAND_STROKE includes the offending sample) and
    # `peak_ext` AFTER it (so the same refusal reports the leg peak over the
    # samples STRICTLY BEFORE it).
    hand_rev_prefix = np.maximum.accumulate(np.abs(hand_revs))
    ext_prefix = np.maximum.accumulate(np.max(np.abs(ext), axis=1))

    geom_bad = stroke_bad | ws_bad | cond_bad
    if geom_bad.any():
        first = int(np.argmax(geom_bad))
        t_fail = float(ts[first])
        peak_hand_rev = float(hand_rev_prefix[first])
        # "Report every refusal at once" (the UH-3 rule, 2026-09-06 — a gate
        # that stopped at the first cost three hardware sittings). Every
        # sample here is finite (the non-finite check above already returned),
        # so the contact floor is measurable; its reason is APPENDED alongside
        # whichever geometry code fires — the CODE stays the geometry code,
        # only the reason list gains a line, exactly as the full-ladder pass
        # does below for every other code.
        _, _early_contact_reason = _cup_contact_floor_check(cycle_plan)
        _early_catch_reasons = _catch_seating_reasons(cycle_plan)
        if stroke_bad[first]:
            reasons = [_hand_stroke_reason(float(hand_revs[first]), t_fail,
                                           stroke_min)]
            if _early_contact_reason is not None:
                reasons.append(_early_contact_reason)
            reasons.extend(_early_catch_reasons)
            return FeasibilityReport(
                ok=False, code=HAND_STROKE,
                reasons=reasons,
                peak_leg_ext_mm=(float(ext_prefix[first - 1]) if first > 0
                                 else 0.0),
                peak_hand_rev=peak_hand_rev)
        peak_ext = float(ext_prefix[first])
        if ws_bad[first]:
            bad = [j for j in range(6)
                   if ext[first, j] < wlimits.leg_hard_min_mm
                   or ext[first, j] > wlimits.leg_hard_max_mm]
            reasons = ["leg %d out of stroke (%.1f mm) at t=%.3fs"
                       % (j, ext[first, j], t_fail) for j in bad]
            if _early_contact_reason is not None:
                reasons.append(_early_contact_reason)
            reasons.extend(_early_catch_reasons)
            return FeasibilityReport(
                ok=False, code=WORKSPACE,
                reasons=reasons,
                peak_leg_ext_mm=peak_ext, peak_hand_rev=peak_hand_rev)
        reasons = ["at t=%.3fs the platform is near a pose where the legs "
                   "lose control of some direction (Jacobian condition "
                   "%.1f > %.1f): a small platform move there needs an "
                   "unrealistic leg speed. Adjust the path to avoid that "
                   "pose." % (t_fail, conds[first], wlimits.cond_hard)]
        if _early_contact_reason is not None:
            reasons.append(_early_contact_reason)
        reasons.extend(_early_catch_reasons)
        return FeasibilityReport(
            ok=False, code=UNREACHABLE,
            reasons=reasons,
            peak_leg_ext_mm=peak_ext, peak_hand_rev=peak_hand_rev)

    peak_ext = float(ext_prefix[-1])
    peak_hand_rev = float(hand_rev_prefix[-1])

    # `twist_to_leg_velocities` / `accel_to_leg_accels` in batched form — the SAME
    # expressions (`J·twist`, `J·accel + J̇·twist`) on the same analytic J, with
    # J̇ from the same central FD at the same 1e-7 half-step.
    leg_vel = np.einsum('nij,nj->ni', J, twists)                        # (n,6)
    J_dot = _batched_jacobian_dot(poses, twists, geom)
    leg_acc = (np.einsum('nij,nj->ni', J, accels)
               + np.einsum('nij,nj->ni', J_dot, twists))                # (n,6)
    peak_vel = float(np.max(np.abs(leg_vel)))

    # ── BOTH one-sided limits at every knot (2026-09-21) ──
    # The pose channel is a cubic Hermite: C1 at a knot, NOT C2. Pose acceleration
    # is linear inside a span and JUMPS across a knot, so leg acceleration has two
    # values there, and the grid row at a knot holds ONE of them — which one is
    # decided by the last bit of ``t / dt`` in ``CyclePlan._locate_batch``
    # (``4.05 / 0.025`` falls a ULP short of 162 and reads the LEFT limit; the
    # same instant seen from a range view starting at knot 135 is ``27 * 0.025``,
    # divides exactly and reads the RIGHT one). MEASURED before this block landed:
    # the grid under-read the true two-sided supremum by 10.8 % (417.46 vs 468.22
    # mm/s², the six-window ring), 13.6 % (its merged head/tail report) and 24.3 %
    # (563.04 vs 744.02, a 0.9 m THROW aimed 40 mm off-axis) — and the ratio is
    # not bounded by anything, because the size of a knot's jump is unrelated to
    # the size of the peak. That is why this is a two-sided READ and not a margin.
    #
    # No ``t`` is involved, so no ULP is: pose and twist ARE continuous at a knot,
    # which makes J and J̇ there side-independent, and those are already rows
    # ``0, m, 2m, …`` of the grid. Only the pose acceleration differs by side, and
    # its two limits are the closed-form Hermite end values pass 5 and
    # ``_cup_contact_floor_check`` already use — exact, since ``_hermite`` is a
    # plain componentwise cubic on all six pose columns. Cost: no Jacobian, three
    # einsums over ``n_knots`` rows.
    h = dt
    Pk, Vk = poses[::m], twists[::m]                                    # (n_knots,6)
    # span i at s=0 → knot i from ABOVE; span i at s=1 → knot i+1 from BELOW.
    a_above = ((-6.0 * Pk[:-1] + 6.0 * Pk[1:]) / (h * h)
               + (-4.0 * Vk[:-1] - 2.0 * Vk[1:]) / h)                   # (n_spans,6)
    a_below = ((6.0 * Pk[:-1] - 6.0 * Pk[1:]) / (h * h)
               + (2.0 * Vk[:-1] + 4.0 * Vk[1:]) / h)                    # (n_spans,6)
    Jk = J[::m]
    knot_bias = np.einsum('nij,nj->ni', J_dot[::m], Vk)                 # J̇·twist
    acc_above = np.einsum('nij,nj->ni', Jk[:-1], a_above) + knot_bias[:-1]
    acc_below = np.einsum('nij,nj->ni', Jk[1:], a_below) + knot_bias[1:]
    # The grid keeps the span INTERIORS (leg acc is `J(pose)·a + J̇·twist`, not
    # linear in s even though `a` is); its knot rows equal one of the two limits
    # to ~1 ulp, so this max can only read higher than the old one, never lower.
    peak_acc = float(max(np.max(np.abs(leg_acc)),
                         np.max(np.abs(acc_above)),
                         np.max(np.abs(acc_below))))

    # Leg jerk from the finite difference of the analytic leg acceleration on the
    # sub-knot mesh, inflated by the same _VALIDATE_JERK_MARGIN the segment gate
    # applies. NB the margin was calibrated on a rest-to-rest quintic at 80
    # samples/segment, not on this plan family; it is applied because a FD jerk
    # peak always under-measures, and the whole-cycle jerk characterisation is
    # WP4's sim harness, not this constant.
    #
    # SAME QUANTITY AS BEFORE, read from both sides (2026-09-21). `np.diff` over
    # the flat grid differenced ACROSS each knot using whichever limit the ULP had
    # put in the knot row, so it saw one of the two straddling differences below
    # and never the other (measured: 1.65 % under-read on the 40 mm-offset
    # catch-and-throw, 47.6 % on a synthetic plan built to show it). Now: per
    # span, the m differences of [limit from above at knot i, the span's interior
    # rows, limit from below at knot i+1] — every one strictly INSIDE a span — and
    # at each interior knot BOTH straddling differences, each still one `sub_dt`
    # wide, so the knot's acceleration jump is counted exactly as it always was.
    # Every difference the old expression took is one of these (to ~1 ulp), so
    # this too can only read higher or equal.
    peak_jerk = 0.0
    sub_dt = dt / m
    n_spans = n_knots - 1
    leg_span_acc = np.empty((n_spans, m + 1, 6), dtype=float)
    leg_span_acc[:, 0] = acc_above
    leg_span_acc[:, m] = acc_below
    if m > 1:
        leg_span_acc[:, 1:m] = leg_acc[:-1].reshape(n_spans, m, 6)[:, 1:]
    peak_jerk = float(np.max(np.abs(np.diff(leg_span_acc, axis=1))))
    if n_spans >= 2:
        # knot k = 1 .. n_knots-2: the last row before it (span k-1's row m-1) up
        # to its limit from above, and its limit from below up to the first row
        # after it (span k's row 1).
        into_knot = acc_above[1:] - leg_span_acc[:-1, m - 1]
        out_of_knot = leg_span_acc[1:, 1] - acc_below[:-1]
        peak_jerk = max(peak_jerk,
                        float(np.max(np.abs(into_knot))),
                        float(np.max(np.abs(out_of_knot))))
    peak_jerk = peak_jerk / sub_dt * _VALIDATE_JERK_MARGIN

    # ── Pass 2: hand span extrema (closed form) + the per-span position extrema ──
    # Scalar on purpose: one span's extrema are three multiplies and a root, and
    # there are only (n_knots - 1) of them. The sampled values come from the pass-1
    # arrays rather than from fresh `hand_at` calls — same sample times, same
    # numbers, one fewer traversal of the plan.
    peak_hand_vel = 0.0
    peak_hand_acc = 0.0
    for k in range(n_knots - 1):
        i0 = k * m
        i1 = (k + 1) * m
        t0 = ts[i0]
        s_stationary, span_vel, span_acc = _hand_span_extrema(
            float(hand_revs[i0]), float(hand_vels[i0]),
            float(hand_revs[i1]), float(hand_vels[i1]), dt)
        peak_hand_vel = max(peak_hand_vel, span_vel)
        peak_hand_acc = max(peak_hand_acc, span_acc)
        # Interior POSITION extrema are read back through the plan's own hand_at,
        # so the gate can never disagree with the curve the emitter will sample.
        for s in s_stationary:
            t_s = float(t0) + s * dt
            rev_s, _ = cycle_plan.hand_at(t_s)
            if not np.isfinite(rev_s):
                return FeasibilityReport(
                    ok=False, code=UNREACHABLE,
                    reasons=["hand channel contains non-finite values (NaN/Inf) "
                             "at t=%.3fs" % t_s])
            peak_hand_rev = max(peak_hand_rev, abs(float(rev_s)))
            bad_stroke = _hand_stroke_reason(float(rev_s), t_s, stroke_min)
            if bad_stroke is not None:
                return FeasibilityReport(
                    ok=False, code=HAND_STROKE, reasons=[bad_stroke],
                    peak_leg_ext_mm=peak_ext, peak_hand_rev=peak_hand_rev)

    # ── Pass 3: the catch runway, with the ACHIEVED catch velocity ──
    if 0 <= catch_k <= n_knots - 1:
        i_catch = min(catch_k * m, len(ts) - 1)
        t_catch = float(ts[i_catch])
        rev_c = float(hand_revs[i_catch])
        vel_c = float(hand_vels[i_catch])
        available = rev_c - HAND_STROKE_MIN_REV
        needed = (vel_c ** 2) / (2.0 * hand_limit_a) + float(runway_margin_rev)
        if available < needed:
            return FeasibilityReport(
                ok=False, code=HAND_STROKE,
                reasons=[bound_msg(
                    'catch runway', available, '<', needed, unit='rev',
                    digits=3, limit_label='required',
                    tail=('achieved catch speed %.1f rev/s needs %.3f rev to stop '
                          'at %.0f rev/s^2 plus %.3f rev margin, and the slider '
                          'sits %.3f rev above its homed bottom at t=%.3fs — plan '
                          'the catch higher or slow it'
                          % (abs(vel_c), (vel_c ** 2) / (2.0 * hand_limit_a),
                             hand_limit_a, float(runway_margin_rev),
                             available, t_catch)))],
                peak_leg_ext_mm=peak_ext, peak_hand_rev=peak_hand_rev)

    # ── Pass 4: per-knot step bounds, on the wire's own knot sequence ──
    # The knots ARE samples 0, m, 2m, … of pass 1's grid, so the motor revs come
    # from the extensions already measured there rather than from a second
    # position-IK pass over the knots.
    knot_rev = ext[::m] * mm_to_rev                                     # (n_knots,6)
    peak_step = float(np.max(np.abs(np.diff(knot_rev, axis=0))))
    hrk = hand_revs[::m]                                                 # (n_knots,)
    hvk = hand_vels[::m]                                                 # (n_knots,)
    peak_hand_step = float(np.max(np.abs(np.diff(hrk))))

    # ── Pass 5: hand knot-acceleration CONTINUITY (C2FF spec, 2026-09-14) ──
    # At each interior knot k (1 .. n_knots-2), two independent Hermite spans
    # meet: span (k-1,k) from the LEFT, span (k,k+1) from the RIGHT. Position
    # and velocity agree there by construction (both spans share the knot's
    # own (rev, rev_s)) — that is what makes the curve C1. ACCELERATION is the
    # span's own 2nd derivative and is NOT constrained to agree; it is exactly
    # the closed-form ``_hermite`` formula's `acc` at s=1 for the left span and
    # s=0 for the right, evaluated here in closed form (not via hand_at) so it
    # is one vectorised pass over the knot arrays rather than 2*(n_knots-2)
    # scalar calls.
    peak_hand_c2 = 0.0
    peak_release_step_up = 0.0
    release_step_up_knot = -1
    if n_knots >= 3:
        p0, v0 = hrk[:-1], hvk[:-1]     # span i's LEFT endpoint,  i = 0..n_knots-2
        p1, v1 = hrk[1:], hvk[1:]       # span i's RIGHT endpoint, i = 0..n_knots-2
        h = dt
        # Hermite acc at s=1 (span i's right end == knot i+1): e10=2, e11=4.
        a_left_all = (6.0 * p0 - 6.0 * p1) / (h * h) + (2.0 * v0 + 4.0 * v1) / h
        # Hermite acc at s=0 (span i's left end == knot i):     e10=-4, e11=-2.
        a_right_all = (-6.0 * p0 + 6.0 * p1) / (h * h) + (-4.0 * v0 - 2.0 * v1) / h
        # Interior knot k=1..n_knots-2: a_left(k) is a_left_all[k-1] (span
        # k-1's right end); a_right(k) is a_right_all[k] (span k's left end).
        a_left_interior = a_left_all[:n_knots - 2]
        a_right_interior = a_right_all[1:n_knots - 1]
        if a_left_interior.size:
            jump = a_right_interior - a_left_interior     # knot k at index k-1
            # C-HAND-5: a knot the plan DECLARES a stepped release on may step,
            # but only DOWNWARD (the cup drops away from the ball it just let
            # go; an upward step there would drive the cup into it).  Each side
            # of the step is already held to HAND_LIMIT_ACC by the peak above,
            # so the step's size needs no second bound.  Every other knot keeps
            # the full C2 tolerance.
            steps = getattr(cycle_plan, 'release_step_knots', None) or ()
            if steps:
                idx = np.asarray([k - 1 for k in steps], dtype=int)
                jump = jump.copy()
                up = jump[idx]
                worst = int(np.argmax(up))
                if float(up[worst]) > peak_release_step_up:
                    peak_release_step_up = float(up[worst])
                    release_step_up_knot = int(steps[worst])
                jump[idx] = 0.0
            peak_hand_c2 = float(np.max(np.abs(jump)))

    # ── Decide the code (priority order; first failure wins) ──
    step_bound = STEP_BOUND_MARGIN * float(limits.max_step_rev)
    # The hand's wire step gate landed with plan Phase 2: the pump's
    # per-channel ``max_step_hand_rev`` (``DEFAULT_MAX_STEP_HAND_REV`` =
    # hand_vel_limit_rps × knot dt — the same derivation as this bound, so
    # this sits at the same 20 % validate-below-pump margin the legs use
    # (0.8 × 5.0 = 4.0 vs pump 5.0) and the gate refuses a step-heavy cycle
    # BEFORE motion rather than mid-stream). Only the firmware half
    # (``MAX_DEVIATION_HAND_REV`` / ``MAX_LEAD_HAND_REV``) remains Phase 3.
    hand_step_bound = (STEP_BOUND_MARGIN * hand_limit_v * dt)
    hand_c2_tol = HAND_C2_TOL_MARGIN * hand_limit_a
    # C-CUP-2's measurement (the cup-contact floor over the plan's contact
    # window) — computed BEFORE the ladder so its reason can be reported
    # alongside whichever code wins, not instead of it.
    min_cup_acc_z, cup_contact_reason = _cup_contact_floor_check(cycle_plan)
    (max_seat_deg, min_seat_az_g, seat_cone_reason,
     seat_floor_reason, seat_detail) = _cup_seating_check(cycle_plan, detail=True)
    closing_ratio, skid_mmps, closing_reason = _catch_checks(cycle_plan)
    code = OK
    reasons: list = []
    peak_leg_index = None
    peak_leg_t_s = None
    if peak_vel > limits.leg_vel_mmps:
        code = LIMIT_VEL
        _r, _c = np.unravel_index(int(np.argmax(np.abs(leg_vel))), leg_vel.shape)
        peak_leg_index, peak_leg_t_s = int(_c), float(ts[_r])
        reasons = [f"peak leg velocity {peak_vel:.2f} mm/s > "
                   f"{limits.leg_vel_mmps:.2f}"
                   + _where_suffix(peak_leg_index, peak_leg_t_s)]
    elif peak_acc > limits.leg_acc_mmps2:
        code = LIMIT_ACC
        # Candidates: the grid rows (time ts[r]) and the two one-sided knot limits
        # (acc_above[i] at knot i, acc_below[i] at knot i+1).
        _cands = [(float(np.max(np.abs(leg_acc))), 0), (
            float(np.max(np.abs(acc_above))), 1), (
            float(np.max(np.abs(acc_below))), 2)]
        _which = max(_cands)[1]
        if _which == 0:
            _r, _c = np.unravel_index(int(np.argmax(np.abs(leg_acc))),
                                      leg_acc.shape)
            _t = float(ts[_r])
        else:
            _arr = acc_above if _which == 1 else acc_below
            _r, _c = np.unravel_index(int(np.argmax(np.abs(_arr))), _arr.shape)
            _t = (int(_r) + (0 if _which == 1 else 1)) * float(dt)
        peak_leg_index, peak_leg_t_s = int(_c), _t
        reasons = [f"peak leg acceleration {peak_acc:.2f} mm/s² > "
                   f"{limits.leg_acc_mmps2:.2f}"
                   + _where_suffix(peak_leg_index, peak_leg_t_s)]
    elif peak_jerk > limits.leg_jerk_mmps3:
        code = LIMIT_JERK
        # Same candidate set as the peak_jerk computation above; the time is the
        # LATER sample of the straddling difference.
        _d = np.abs(np.diff(leg_span_acc, axis=1))                  # (n_spans,m,6)
        _best = (float(np.max(_d)), 0)
        _into = _out = None
        if n_spans >= 2:
            _into, _out = np.abs(into_knot), np.abs(out_of_knot)
            _best = max(_best, (float(np.max(_into)), 1),
                        (float(np.max(_out)), 2))
        if _best[1] == 0:
            _s, _r, _c = np.unravel_index(int(np.argmax(_d)), _d.shape)
            _t = int(_s) * float(dt) + (int(_r) + 1) * sub_dt
        else:
            _arr = _into if _best[1] == 1 else _out
            _k, _c = np.unravel_index(int(np.argmax(_arr)), _arr.shape)
            _t = (int(_k) + 1) * float(dt)
        peak_leg_index, peak_leg_t_s = int(_c), _t
        reasons = [f"peak leg jerk {peak_jerk:.0f} mm/s³ > "
                   f"{limits.leg_jerk_mmps3:.0f}"
                   + _where_suffix(peak_leg_index, peak_leg_t_s)]
    elif peak_step > step_bound:
        code = STEP_BOUND
        reasons = [f"peak per-knot step {peak_step:.3f} rev > "
                   f"{step_bound:.3f} ({int(STEP_BOUND_MARGIN * 100)}% of "
                   f"{limits.max_step_rev:.3f})"]
    elif peak_hand_vel > hand_limit_v:
        code = HAND_LIMIT_VEL
        reasons = [bound_msg('peak hand velocity', peak_hand_vel, '>',
                             hand_limit_v, unit='rev/s',
                             knob='trajectory_op.hand_vel_limit_rps', digits=3)]
    elif peak_hand_acc > hand_limit_a:
        code = HAND_LIMIT_ACC
        reasons = [bound_msg('peak hand acceleration', peak_hand_acc, '>',
                             hand_limit_a, unit='rev/s^2',
                             knob='trajectory_op.hand_acc_limit_rps2', digits=2)]
    elif peak_hand_step > hand_step_bound:
        code = STEP_BOUND
        reasons = [bound_msg(
            'peak per-knot hand step', peak_hand_step, '>', hand_step_bound,
            unit='rev', knob='trajectory_op.hand_vel_limit_rps', digits=3,
            tail=("%d%% of hand_vel_limit_rps %.1f x the plan's knot dt %.3f — "
                  'the same margin below the pump max_step_hand_rev gate that '
                  'the legs use; the firmware MAX_DEVIATION_HAND_REV half '
                  'lands in plan Phase 3'
                  % (int(STEP_BOUND_MARGIN * 100), hand_limit_v, dt)))]
    elif peak_release_step_up > hand_c2_tol:
        code = HAND_LIMIT_C2
        reasons = [bound_msg(
            'upward hand acceleration step at the stepped release on knot %d'
            % release_step_up_knot, peak_release_step_up, '>', hand_c2_tol,
            unit='rev/s^2', digits=3,
            tail=('a release step (C-HAND-5) may only drop the cup away from '
                  'the ball; one that steps UP drives the cup into it'))]
    elif peak_hand_c2 > hand_c2_tol:
        code = HAND_LIMIT_C2
        reasons = [bound_msg(
            'peak hand knot-acceleration discontinuity', peak_hand_c2, '>',
            hand_c2_tol, unit='rev/s^2', digits=6,
            tail=('%.0e x hand_acc_limit_rps2 %.1f — a real discontinuity '
                  'here means a torque step at the firmware unit U2b '
                  'feedforward (tau = K.J.2pi.a_cmd(t)); see the C2FF spec '
                  '(scratchpad probe_hand_c2.md) before touching this '
                  'tolerance'
                  % (HAND_C2_TOL_MARGIN, hand_limit_a)))]
    elif cup_contact_reason is not None:
        # LAST in the code ladder, deliberately. Every code above it says the
        # machine CANNOT execute the plan (an actuator limit, a wire step, a
        # torque step); CUP_CONTACT_ACC says it CAN execute it and will drop the
        # ball. Surfacing the un-executable one first is what keeps every
        # existing code exactly where it was — a pose-track failure still reports
        # the code it reported before this clause landed
        # (tests/motion/test_validate_cycle_vectorised.py pins that against the
        # pre-vectorisation twin). The REASON is never lost: it is appended below
        # whichever code wins, so one refusal reports every refusal at once (the
        # UH-3 rule, 2026-09-06 — a gate that stopped at the first cost three
        # sittings).
        code = CUP_CONTACT_ACC
        reasons = [cup_contact_reason]
    elif seat_floor_reason is not None:
        # The realised-plan catch / seating checks (two-ball-oval 2.3, 2.4) rank
        # with CUP_CONTACT_ACC: each says the machine CAN execute the plan and
        # the ball will not stay where the contract needs it.  Floor before cone
        # before closing speed (a cup that drops away is the worse fact); the
        # reasons of the losers are appended below, as for every code.
        code = CUP_SEATING_FLOOR
        reasons = [seat_floor_reason]
    elif seat_cone_reason is not None:
        code = CUP_SEATING_CONE
        reasons = [seat_cone_reason]
    elif closing_reason is not None:
        code = CATCH_CLOSING_SPEED
        reasons = [closing_reason]

    # Every cup-side refusal rides along whichever code won (the UH-3 rule).
    _cup_reasons = [r for r in (cup_contact_reason, seat_floor_reason,
                                seat_cone_reason, closing_reason)
                    if r is not None and r not in reasons]
    if _cup_reasons:
        reasons = list(reasons) + _cup_reasons

    return FeasibilityReport(
        ok=(code == OK), code=code, reasons=reasons,
        min_cup_acc_z_mmps2=min_cup_acc_z,
        max_cup_seating_deg=max_seat_deg, min_cup_seating_az_g=min_seat_az_g,
        max_cup_braking_deg=seat_detail['braking_deg'],
        cup_stroke_end_k=seat_detail['stroke_end_k'],
        catch_closing_ratio=closing_ratio, catch_skid_mmps=skid_mmps,
        catch_closing_exempt=any(getattr(e, 'program', 'match') == 'held_axis'
                                 for e in (getattr(cycle_plan, 'catch_evidence', None) or ())),
        peak_leg_vel_mmps=peak_vel, peak_leg_acc_mmps2=peak_acc,
        peak_leg_jerk_mmps3=peak_jerk, peak_leg_ext_mm=peak_ext,
        peak_step_rev=peak_step, peak_hand_rev=peak_hand_rev,
        peak_hand_vel_rps=peak_hand_vel, peak_hand_acc_rps2=peak_hand_acc,
        peak_hand_step_rev=peak_hand_step, peak_hand_c2_rps2=peak_hand_c2,
        peak_leg_index=peak_leg_index, peak_leg_t_s=peak_leg_t_s)


def _hand_stroke_reason(rev: float, t: float,
                        stroke_min: float = HAND_STROKE_MIN_REV):
    """The ``HAND_STROKE`` refusal text for ``rev``, or ``None`` when it is inside.

    Two tiers, one refusal: leaving the OPERATING band is the refusal; also
    crossing the physical end stop is named in the tail, because "the plan asked
    for 0.3 rev past the prime" and "the plan asked for a rev past the end stop"
    are different conversations with the operator.

    ``stroke_min`` is the floor for THIS plan. It defaults to the operating
    band's own bottom, so every caller that does not pass one is unchanged;
    :func:`validate_cycle` lowers it to the plan's first knot when the hand is
    parked below the homed zero (see :data:`HAND_HOMED_REST_FLOOR_REV`). The
    UPPER bound is never relaxed.

    An in-band plan may dip :data:`HAND_STROKE_FLOOR_TOL_REV` under the floor
    (the 2026-11-01 stopgap, see :func:`_stroke_floor_tol`); a refusal still
    quotes the RAW value and the true floor.
    """
    if (stroke_min - _stroke_floor_tol(stroke_min) <= rev
            <= HAND_STROKE_MAX_REV):
        return None
    if rev > HAND_HARD_STOP_REV:
        tail = ('at t=%.3fs; PAST THE %.2f rev END STOP'
                % (t, HAND_HARD_STOP_REV))
    elif rev < stroke_min and stroke_min <= HAND_HOMED_REST_FLOOR_REV:
        # The floor is sitting on its clamp, so the value below it is not a
        # parked hand at all. Different fact, different fix: re-home, rather
        # than re-plan.
        tail = ('at t=%.3fs; below the %.2f rev retract band, i.e. the hand is '
                'NOT parked at retract — re-home it'
                % (t, HAND_HOMED_REST_FLOOR_REV))
    elif rev < stroke_min and stroke_min < HAND_STROKE_MIN_REV:
        # The floor was already lowered to the parked start and the track went
        # BELOW it — a plan that dives past where the machine is sitting.
        tail = ('at t=%.3fs; below the parked start (%.3f rev), i.e. the plan '
                'DIVES past the bottom of travel' % (t, stroke_min))
    elif rev < stroke_min:
        tail = ('at t=%.3fs; BELOW the homed zero, i.e. past the physical '
                'bottom of travel' % t)
    else:
        tail = 'at t=%.3fs' % t
    return range_msg('hand position', rev, stroke_min,
                     HAND_STROKE_MAX_REV, unit='rev', digits=3, tail=tail)


def _stroke_floor_tol(stroke_min: float) -> float:
    """The tolerance under ``stroke_min`` a hand sample may reach, in revs.

    :data:`HAND_STROKE_FLOOR_TOL_REV` when the floor is the operating band's own
    bottom (an IN-BAND plan, the only kind that can carry the planner's
    between-knot dip); 0.0 for a lowered parked floor, which already carries
    :data:`_HAND_DIVE_TOL_REV` and must not stack a second allowance on it.
    """
    return HAND_STROKE_FLOOR_TOL_REV if stroke_min >= HAND_STROKE_MIN_REV else 0.0


def _cycle_stroke_floor(cycle_plan) -> float:
    """The stroke floor for ``cycle_plan``: its own first knot, or the band's.

    Returns :data:`HAND_STROKE_MIN_REV` for every plan that starts STRICTLY
    above the homed zero — i.e. the overwhelming majority, and every legacy
    fixture.  A plan whose FIRST knot is parked AT the homed zero or inside the
    firmware's settled-at-retract window below it gets a lowered floor, and it
    is lowered exactly to that knot less :data:`_HAND_DIVE_TOL_REV`: the plan
    may rise out of the park, hold, or come back to it, but it may not dive
    below it, and it can never be lowered past
    :data:`HAND_HOMED_REST_FLOOR_REV`.

    **A seed AT the zero gets the dive tolerance too** (2026-09-16, the R3
    apex-ladder sitting).  The zero is not a forbidden pose but the nominal
    rest one: ``REST`` homes the hand there, and at park the encoder reads
    ±0.0002 rev of it.  Before this, ``hand0 >= HAND_STROKE_MIN_REV`` pinned
    the floor at exactly 0.0 for a seed of exactly 0.0, so the cubic's own
    interior curvature — the SAME 2.5e-06 rev the tolerance was measured to
    admit — put knot 0's own span an infinitesimal distance under the floor and
    the gate refused ``HAND_STROKE`` with "hand position -0.000 rev outside
    [0.000, 9.959]".  A seed of 0.0001 passed and one of -0.002 passed; only
    the exact zero, the one value the machine actually parks at, did not.  The
    comparison is now strict, so the parked case and the sub-zero case are the
    same case, and nothing about a plan that starts anywhere in the working
    stroke changes.

    Read through ``hand_at(0.0)`` rather than off ``hand_rev[0]`` so the floor
    comes from the same curve the gate samples and the emitter will play — the
    rule the interior-extrema pass already follows.
    """
    try:
        hand0 = float(cycle_plan.hand_at(0.0)[0])
    except Exception:  # noqa: BLE001 — a duck-typed plan keeps the strict floor
        return HAND_STROKE_MIN_REV
    if not np.isfinite(hand0):
        return HAND_STROKE_MIN_REV
    if hand0 > HAND_STROKE_MIN_REV:
        return HAND_STROKE_MIN_REV
    return max(HAND_HOMED_REST_FLOOR_REV, hand0 - _HAND_DIVE_TOL_REV)
