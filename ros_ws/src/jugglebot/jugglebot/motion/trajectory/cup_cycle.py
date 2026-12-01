"""Whole-cycle cup planner — the dense-QP port of ``plan_cup_cycle``.

WHAT THIS IS
------------
One cup cycle (just-after-throw → catch → next throw) planned in task space as
a **convex quadratic program** over the cup's Cartesian jerk, solved in-process
with numpy alone. It is the production port of
``sim/juggle_planner/juggle_planner.py::plan_cup_cycle`` (a CasADi/IPOPT
program) required by ``plans/archived/unified-7dof-planner.md`` Phase 1: this
package is pure-Python / numpy-only / Python 3.8 by architectural rule, and
CasADi is not importable here.

The formulation is a *transcription*, not a re-derivation. Same triple-integrator
rollout, same objective weights, same hard equalities (throw pos/vel/acc==g,
detach collinearity, interpolated catch position), same jerk and workspace
boxes. Parity against the frozen CasADi reference is the contract and is pinned
by ``tests/motion/test_cup_cycle.py`` (T-U2) against the committed fixtures in
``tools/probes/data/cup_cycle_qp_refs.npz``.

The one place the boxes are not the configured ones is a REST-TERMINAL window
whose SEED already sits outside the cup z box — the parked-hand start, 11.2 mm
under the floor, where holding knot 1 to the box turns an 11 mm deficit into a
295 mm slider excursion. :func:`_seed_relaxed_z_box` widens the box to contain
that seed and refuses one further out than :data:`SEED_OUTSIDE_BOX_MAX_M`; for
every seed inside the box — which is every window the fixtures pin — it returns
the configured bounds float for float, so the program is bit-identical.

WHY A GOLDFARB–IDNANI DUAL ACTIVE SET
-------------------------------------
Phase 0 decision 1 (2026-08-30,
``logbook/2026-08-30-unified-7dof-planner-phase0-probes.md``) **binds** this
module to a Goldfarb–Idnani dual active-set solver. The obvious alternative —
solve the equality-constrained KKT system, add every violated box to the working
set, repeat — was measured to **cycle**: working sets grew to rank 37 of 53,
``cond(K)`` reached ~1e23, and it returned trajectories **124 m** from the
reference *without raising*. A silently wrong cup trajectory is the worst
available failure mode on this path. G–I is monotone in the dual objective, so
it terminates finitely by construction, and every solve here runs
``np.linalg.solve`` (the measured case set never needed an ``lstsq`` fallback,
so none is offered — a fallback that silently absorbs a singular working set is
the same silent-wrongness hazard in another coat).

Finite termination is not the same as a *correct* answer, so **every solve is
verified before it is returned** (:func:`_verify`): a 0.40 s grid point found
while building T-U1 drove the working set to 38 of 48 rows, made ``NᵀH⁻¹N``
numerically singular, and terminated with every inequality satisfied and an
equality residual of **121** — the identical silent-wrongness shape, reached
through conditioning rather than through cycling. IPOPT refuses that same
cycle, so it is genuinely infeasible; the QP now refuses it too, loudly.

Two conditioning details are load-bearing, both measured in Phase 0:

* **The tilted detach cross-product is rank 2.** Written literally as three
  ``cross(a − g, axis) == 0`` rows it is a rank-deficient equality block that
  makes the KKT matrix singular. It is enforced instead as **two orthonormal
  rows perpendicular to the detach axis**, verified equivalent to the literal
  cross-product form to ≤ 3.3e-16.
* **Equality rows are 2-norm normalised.** Without it ``cond(K)`` runs 1e5–1e7,
  driven by the ``dt³/6`` coefficients in the interpolated-catch rows. This is
  what keeps ``np.linalg.solve`` sufficient.

THE CATCH-RUNWAY CONSTRAINT (the one addition over the sim planner)
-------------------------------------------------------------------
Owner resolution 1 (2026-08-29, plan § 4 Phase 1): the catch knot must leave
``≥ v² / (2·a_hand_max)`` of slider stroke below it, plus a margin, so the
deceleration room after the seat is *planned* rather than obtained by overshoot.
``v`` is the **target** catch speed (``catch_slider_vel_ratio × |v_ball,z|``), a
parameter — so the bound stays linear and the program stays a convex QP.

It is applied in two places, and the split is deliberate:

1. **A hard linear inequality row on ``pos[catch_k, 2]``** inside the QP — a
   genuinely free variable, so this shapes the trajectory.
2. **An exact analytic gate on the interpolated touch-down height**, checked
   before the solve. *Surfaced explicitly*: the catch-position equality pins all
   three components of the cup position at touch-down to ``catch_pos``, so at
   that instant the runway requirement has no freedom left to shape — it is a
   **refusal** on the requested catch, not a shaper. Raising
   :class:`CupCycleInfeasible` with the numbers is strictly better than letting
   the same fact reappear as a dual-unbounded step deep inside the solver.

The geometry arrives through explicit cfg fields
(:attr:`CupCycleConfig.catch_runway_z_floor_m` — the cup z when the slider is at
the bottom of its stroke — and :attr:`CupCycleConfig.catch_runway_margin_m`),
never by importing platform geometry here; the floor defaults to ``z_min_m``,
which is already documented in the sim planner as the caller's slider-reachable
range. ``a_hand_max`` defaults to the owner-signed hand acceleration limit
(4500 rev/s² since 2026-11-01, 3900 from 2026-10-02, 3500 before) divided by the package's existing
slider gain (see :data:`HAND_MAX_DECEL_MPS2`).

The whole constraint is disableable (``catch_runway_enabled = False``) so exact
legacy parity against the CasADi reference stays assertable. **WP3's
``validate_cycle`` re-checks the runway post hoc with the ACHIEVED catch
velocity** — this bound uses the target, which the soft velocity match only
approaches.

EVENT-TIMELINE API
------------------
Owner resolution 3 (2026-08-29): the entry point is :func:`plan_window`, which
takes an ordered list of :class:`ThrowEvent` / :class:`CatchEvent` over a horizon
window. v1 callers pass **exactly one throw and one catch**, on which parity with
``plan_cup_cycle`` is asserted; 3-ball later becomes data on the timeline rather
than an interface rewrite. :func:`plan_cup_cycle` is a thin
signature-compatible wrapper over it so the WP4 sim-parity harness can drive
either planner interchangeably.

Units are SI (m, s) throughout — the ballistics are natural in SI and this
mirrors the sim planner and Kai Ploeger's original. Callers in the mm-based
trajectory stack convert at the boundary.

Pure Python + numpy, plus the generated ``hardware_config`` for the slider
gain. No ROS2, no repo-root / ``controller`` / ``sim`` imports.
"""

from __future__ import annotations

import dataclasses
from typing import Callable, Optional, Sequence

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.trajectory.tilt_geometry import (CUP_TILT_CENTER_Z_MM,
                                                       MAX_TILT_DEG)
# The 12° usable tilt ceiling, imported rather than restated: the caller
# CLAMPS the receive tilt to it (``tilt_geometry.tilt_to_receive``) and the QP
# CHECKS the held axis against it, so the two must be the same constant.

HAND_HOMED_REST_FLOOR_REV = float(hw.HAND_HOMED_REST_FLOOR_REV)
HAND_REV_PER_M = float(hw.HAND_REV_PER_M)

#: Ballistics gravity — the SAME value the sim planner uses, so the ported
#: take-off velocities are bit-comparable. NOT the tracker's 9.81.
GRAVITY = np.array([0.0, 0.0, -9.806])

#: Owner-signed hand acceleration LIMIT: 3500 rev/s² from Phase 0 decision 4
#: (2026-08-30), raised to the YAML ceiling 3900 on 2026-10-02 (the fed columns
#: rehearsal's same-site catch-and-throw peaked at 101 % of 3500 in both feed
#: layouts; logbook 2026-10-02-skill-stack-r5-sitting-2), and to 4500 on
#: 2026-11-01 (owner, Sitting debrief, with the hand current limit 50 -> 60 A),
#: under the C-HAND-2 decel-FF headroom bound of 4710.6 rev/s² at 60 A (3925.5
#: at 50 A; 5495.7 at 70 A since 2026-11-02, BUG-57, limit unchanged). IMPORTED from the YAML's
#: ``hand_acc_limit_rps2`` rather than restated: the restated 3500 this used
#: to be sat silently under the raised gate for one sweep on 2026-10-02 —
#: the in-QP bound and ``validate_cycle``'s gate must be one number.
HAND_ACC_LIMIT_RPS2 = float(hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2)

#: Default ``a_hand_max`` for the catch runway (m/s²) ≈ 110.70 — the hand
#: acceleration limit converted through the measured hand geometry
#: (``hw.HAND_REV_PER_M``, derived from ``jugglebot_geometry.hand_mm_per_rev`` —
#: two owner readings, 2026-09-06/09-11, agreeing to 0.01 %). Imported rather
#: than restated: a second spelling of the same gain is a number that drifts.
HAND_MAX_DECEL_MPS2 = HAND_ACC_LIMIT_RPS2 / HAND_REV_PER_M

#: How far BELOW the hand's homed zero a parked hand legitimately rests, as cup
#: travel (m) — the firmware's settled-at-retract lower edge
#: (:data:`hw.HAND_HOMED_REST_FLOOR_REV`, −0.20 rev) through the same
#: slider gain used above. **6.326 mm.**
#:
#: Imported and converted rather than restated: this module used to carry the
#: arithmetic ``−0.20 rev / 31.617 rev/m`` inside the comment on
#: :data:`SEED_OUTSIDE_BOX_MAX_M`, which made the rest band a number spelled in
#: two modules — and it is the SAME physical fact
#: :mod:`~jugglebot.motion.trajectory.feasibility` gates the first knot on. The
#: 2026-09-06 sitting refused three rungs deep on that one fact being unspelled
#: in a third place (``unified_cycle``'s settle site); one canonical constant is
#: the fix for that class.
REST_FLOOR_BELOW_HAND_ZERO_M = abs(HAND_HOMED_REST_FLOOR_REV) / HAND_REV_PER_M

#: How far OUTSIDE the cup z box a window's own SEED may sit (m) before
#: :func:`_seed_relaxed_z_box` refuses instead of absorbing it. 20 mm.
#:
#: WHY THERE IS AN ALLOWANCE AT ALL — see :func:`_seed_relaxed_z_box`. The size
#: is the deepest and highest a HEALTHY machine can legitimately be resting
#: outside the box, at either end, and nothing more:
#:
#: * **Below.** The box floor is the band floor plus
#:   ``unified_cycle._CUP_Z_BOTTOM_INSET_M`` (2 mm since 2026-10-31, was 10 mm),
#:   and a hand that has just retracted settles anywhere down to the firmware's
#:   settled-at-retract lower edge — :data:`REST_FLOOR_BELOW_HAND_ZERO_M` above,
#:   **6.513 mm** of cup travel, read from the one canonical constant rather than
#:   restated here.  Deepest legitimate seed: **8.51 mm** under the floor (6.513
#:   + 2).  The one the bench actually flies is −0.038 rev ⇒ 3.24 mm under.
#:   (The pre-2026-10-31 figures were 16.33 mm and 11.20 mm under, with the 10 mm
#:   inset.)
#: * **Above.** The same 10 mm inset at the top, and the highest the operating
#:   band goes is the catch prime (``JB_OP_HAND_CATCH_PRIME_REV``, 10.45 rev since
#:   2026-10-31; ``_CUP_Z_TOP_INSET_M``), which is exactly the band's top — so
#:   **10.00 mm** over the ceiling.
#:
#: 20 mm covers the worse of the two (the top, 10.00 mm) with 10 mm to spare — the
#: margin was 3.67 mm before the bottom inset shrank — and is small enough
#: that a seed further out is a genuinely wrong boundary condition (a stale
#: state, a bad forward map, a hand outside its operating band) rather than a
#: machine at rest — which is what the refusal says.
#:
#: NOT a config field on purpose: it describes the SEED, i.e. where the machine
#: is, and no caller should be able to widen it for one window. A window whose
#: start is further out than this has a state problem, not a planning problem.
SEED_OUTSIDE_BOX_MAX_M = 0.020

#: Points per 25 ms span at which the cup's z position is bounded, knots
#: included: the box rows sit at knots 1..n, and this adds ``m - 1`` FLOOR rows
#: and ``m - 1`` CEILING rows inside each span 1..n-1 at ``tau = i·dt/m``.  MUST equal
#: ``feasibility._CYCLE_SAMPLES_PER_KNOT`` (pinned by a test): the planner bounds
#: the same samples the gate checks (INVARIANTS I-PLAN-15).
#:
#: WHY (Sitting 2026-11-01): with the box on the knots only, a catch-to-throw
#: reversal rides the box floor and the cubic between two floor knots dips about
#: ``a·dt²/8`` under them — 0.065 rev at the ~830 rev/s² of the hop-start CATCH,
#: past the 2 mm inset (0.0614 rev) — and ``validate_cycle`` refused 9 installs
#: ``HAND_STROKE`` at the exact middle of a span.  Bounding the quarter points
#: closes it: between two of them the dip is at most ``a·(dt/m)²/8`` = 0.019 rev
#: at a 3900 rev/s² hand cap (0.022 rev at the 4500 cap of 2026-11-01), inside the inset, so a plan the hand-acc gate
#: passes cannot dip under the gate's floor (the half-point alone would leave
#: 0.076 rev at the cap, which the 2 mm inset does not cover).
#:
#: The rows are EXACT for the interpolant the gate samples: the jerk is constant
#: on a span, so the cup z there is the cubic ``p + v·tau + a·tau²/2 + j·tau³/6``,
#: linear in the knot variables and identical to the cubic Hermite the realised
#: plan interpolates.  Span 0 is skipped for the reason knot 0 is: its only free
#: variable is one jerk, so a row there is a statement about the SEED, and a seed
#: near the floor moving down would be refused for where it already is.
#:
#: THE CEILING (same night): the hand cap went 3900 -> 4500 rev/s², past the
#: ~3930 the 10 mm top inset covers for the knot-only overshoot (0.352 rev at
#: 4500 vs the 0.307 rev inset), so the rows are mirrored at the stroke top
#: (``CupCycleConfig.stroke_z_top_m``, the prime) minus the same sag.
#:
#: The guarantee needs each inset to be at least the sag (the rows hold a
#: sample at ``max(knot ceiling, top − sag)`` / ``min(knot floor, bottom +
#: sag)``); 10 mm and 2 mm against 0.72 mm at 4500.
#:
#: 1 disables both blocks (the knot-only program, column for column).
Z_BOX_SAMPLES_PER_KNOT = 4


class CupCycleInfeasible(RuntimeError):
    """The requested cycle has no feasible cup trajectory.

    A ``RuntimeError`` subclass on purpose: ``plan_cup_cycle``'s contract is
    "raises on infeasibility" (``opti.solve()`` raises ``RuntimeError``), so
    existing ``except RuntimeError`` callers keep working, while new callers can
    catch this precisely and read :attr:`reason`.
    """

    def __init__(self, message: str, reason: str = 'INFEASIBLE'):
        super().__init__(message)
        self.reason = reason


# ---------------------------------------------------------------------------
# Configuration
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class CupCycleConfig:
    """Knobs for :func:`plan_window` (SI units).

    Fields up to ``solver_print`` mirror ``sim.juggle_planner.PlannerConfig``
    **name for name and default for default** — the parity contract is that the
    two configs are interchangeable. The rationale for each of those knobs lives
    in the sim dataclass and is not duplicated here; only what this port adds is
    documented at length.
    """

    dt: float = 0.025                       # planner timestep (s); 40 Hz
    max_jerk_z: float = 6000.0              # |cup z jerk| (m/s³) — slider
    max_jerk_xy: float = 300.0              # |cup xy jerk| (m/s³) — platform
    lateral_accel_weight: float = 3.0
    n_detach: int = 2
    throw_coast_knots: int = 0
    throw_coast_weight: float = 0.0
    catch_vel_ratio: float = 0.7            # LATERAL (xy) match ratio
    catch_vel_weight: float = 200.0
    catch_slider_vel_ratio: float = 0.7     # VERTICAL (z) match ratio — slider
    catch_slider_vel_weight: float = 600.0
    catch_dwell_pre: int = 0
    catch_dwell_post: int = 0
    catch_dwell_weight: float = 0.0
    workspace_xy_m: float = 0.15            # |cup xy − centre| bound (m)
    z_min_m: float = 0.45
    z_max_m: float = 1.10
    solver_print: bool = False              # accepted, unused (no NLP here)

    # ---- catch runway (owner resolution 1, 2026-08-29) --------------------
    #: C-CUP-2's dive floor ON. Set False for exact legacy parity against the
    #: CasADi reference, which has no such row — the same opt-out, for the same
    #: reason, as ``catch_runway_enabled`` below, and a sim ``PlannerConfig``
    #: (which has no such field) reads as disabled through ``_RUNWAY_DEFAULTS``.
    contact_floor_enabled: bool = True

    # ---- catch runway (owner resolution 1, 2026-08-29) --------------------
    #: Hard runway bound ON. Set False for exact legacy parity against the
    #: CasADi reference (that program has no runway constraint).
    catch_runway_enabled: bool = True
    #: Cup z (m, world) with the slider at the BOTTOM of its stroke. ``None``
    #: falls back to ``z_min_m``, which the sim planner already documents as
    #: "the caller MUST override this to the SLIDER's reachable range".
    catch_runway_z_floor_m: Optional[float] = None
    #: Cup z (m, world) with the slider at the TOP of its operating band (the
    #: catch prime, ``feasibility.HAND_STROKE_MAX_REV``).  Read only by the
    #: between-knot ceiling rows (:data:`Z_BOX_SAMPLES_PER_KNOT`, INVARIANTS
    #: I-PLAN-15), the mirror of ``catch_runway_z_floor_m`` for the floor rows.
    #: ``None`` (the default, and what ``build_cup_config`` ships since
    #: 2026-11-02) adds NO ceiling rows; pass a value to turn them on.
    stroke_z_top_m: Optional[float] = None
    #: Extra stroke reserved below the computed deceleration distance (m).
    catch_runway_margin_m: float = 0.020
    #: Deceleration authority used for ``v²/(2a)`` (m/s²).
    catch_runway_decel_mps2: float = HAND_MAX_DECEL_MPS2

    # ---- cup acceleration boxes (WP4, 2026-09-01) -------------------------
    #: Optional ``|acc_z| <= max_acc_z`` bound on the cup (m/s²). ``None`` = OFF,
    #: which is the default and what keeps T-U1/T-U2 parity with the CasADi
    #: reference exact (that program has no acceleration box either).
    #:
    #: **Why it exists.** The program already boxes cup *jerk* on both channels but
    #: nothing bounds cup *acceleration*, and under the ``z = 170`` centroid pin the
    #: SLIDER alone generates the whole launch acceleration. WP3 measured the
    #: consequence: peak cup-z acceleration is set at the release and scales with
    #: take-off speed — 140.2 m/s² (4432 rev/s²) at flight 0.8 s versus 43.2 m/s²
    #: (1367 rev/s²) at 0.5 s — so the 3500 rev/s² hand cap, not any planner knob,
    #: is what decides the admissible flight time. Lowering ``max_jerk_z`` is not a
    #: substitute: it does not move the peak at all until it goes low enough to
    #: make the program infeasible outright (measured 2026-09-01 — 6000 through
    #: 2000 all leave the peak at 1433 m/s³, 500 refuses).
    #:
    #: Acceleration is **affine in the jerk decision** (``acc = Ca·s0 + Aa·x``), so
    #: this is a pair of linear box rows per knot — the program stays a convex QP
    #: and the Goldfarb–Idnani solver handles them exactly as it handles the jerk
    #: and workspace boxes. It must admit ``|g|``: the release equality pins
    #: ``acc == g``, so a bound below 9.81 m/s² is infeasible by construction and is
    #: refused with that reason rather than as a dual-unbounded step.
    max_acc_z: Optional[float] = None
    #: Optional ``|acc_x|, |acc_y| <= max_acc_xy`` bound on the cup (m/s²). ``None``
    #: = OFF. The lateral counterpart, whose budget is the LEG acceleration limit
    #: rather than the hand's: lateral cup acceleration is made by the platform.
    #: In the TILTED FRAME (``CatchEvent.lateral_lever``) the box is on the
    #: Platform channel ``a_xy - lam·a_z``; ``unified_cycle.plan_cycle`` turns it
    #: on for such a window only (``unified_cycle.tilted_frame_acc_xy``).
    max_acc_xy: Optional[float] = None

    # ---- solver ----------------------------------------------------------
    max_iter: int = 300
    tol: float = 1e-9
    #: Post-solve feasibility bar, in the QP's row-normalised units. The solver
    #: REFUSES any point whose equality residual or constraint violation exceeds
    #: it. Measured separation on this problem family (2026-08-30): a converged
    #: solve lands at 1e-13…1e-12, while the one grid point that drifted off the
    #: equality manifold landed at 1.2e+2 — five orders of headroom either side.
    #: See :func:`_solve_qp` for why the bar exists at all.
    feas_tol: float = 1e-7
    #: The jerk the held-axis CAPTURE MOVE's pre-solve gate budgets the platform
    #: translation against (m/s³).  ``None`` falls back to ``max_jerk_xy`` (the
    #: platform's own cup-frame box).  ``unified_cycle.plan_cycle`` fills it from
    #: the LIVE ``limits.leg_jerk_mmps3`` for a capture-enabled window, so the
    #: gate refuses against the same number ``validate_cycle``'s LIMIT_JERK
    #: would.  See :func:`_capture_knots_needed`.
    capture_jerk_mps3: Optional[float] = None

    # ---- the release step (C-HAND-5, IDEA-17 R0, owner 2026-11-01) ---------
    #: ``False`` (default) keeps the CasADi transcription's ``acc == g`` at the
    #: release knot, which forces the cup's acceleration to be CONTINUOUS
    #: through the release.  On the 25 ms knot grid that costs the launch its
    #: last knot of authority (it must ramp from +A to -g) and the brake its
    #: first (it must ramp from -g to -B), so both peaks run 1.5-1.85x the
    #: constant-acceleration ideal (logbook ``2026-11-02-hand-release-step``).
    #: ``True`` replaces the three ``acc == g`` rows with ``(acc - g) ∥ u``
    #: (2 rows, ``u`` the take-off direction) plus the ``release_seated``
    #: inequality, so the launch ends wherever its objective puts it, and the
    #: NEXT window starts from the brake seed the release mark carries
    #: (``unified_cycle.release_brake_accel_mm_s2``).  The acceleration then
    #: STEPS at the release knot, which ``validate_cycle`` admits there and only
    #: there (the knot is declared on ``CyclePlan.release_step_knots``).
    release_acc_step: bool = False


# The runway knobs are the only fields a sim ``PlannerConfig`` will not have.
# Reading them through ``getattr`` is what makes the wrapper genuinely drop-in
# for the WP4 harness: handed the sim config, this planner runs the legacy
# constraint set exactly, rather than crashing or inventing a default.
_RUNWAY_DEFAULTS = {
    'catch_runway_enabled': False,
    'catch_runway_z_floor_m': None,
    'stroke_z_top_m': None,
    'catch_runway_margin_m': 0.020,
    'catch_runway_decel_mps2': HAND_MAX_DECEL_MPS2,
    'max_acc_z': None,
    'max_acc_xy': None,
    'max_iter': 300,
    'tol': 1e-9,
    'feas_tol': 1e-7,
    'contact_floor_enabled': False,
    'capture_jerk_mps3': None,
    'release_acc_step': False,
}


def _cfg(cfg, name):
    """Read ``name`` off ``cfg``, defaulting the fields a sim config lacks."""
    if name in _RUNWAY_DEFAULTS:
        return getattr(cfg, name, _RUNWAY_DEFAULTS[name])
    return getattr(cfg, name)


# ---------------------------------------------------------------------------
# The `pose` planner (two-ball-oval P3, 2026-10-23)
# ---------------------------------------------------------------------------

@dataclasses.dataclass(frozen=True)
class PoseConfig:
    """The pose-level carry planner's named knobs (plan two-ball-oval § 2.5,
    decision 32), defaults from ``hardware_config.yaml`` ``trajectory_op.pose_*``
    where each value's measurement is recorded.

    The pose planner is the folded STEADY window's formulation: the tilt is
    PRESCRIBED before the QP (``cup_realize.prescribed_tilt_fn``), the
    objective adds the LEG jerk of the composed pose through one fixed Jacobian
    (``leg_jerk_weight``), the C-CUP-4 seating rule becomes QP rows
    (``cone_deg`` about the prescribed cup axis, ``floor_g`` on ``a_z + g``)
    on every loaded knot ``catch + 1 .. release − 2``, and an optional 4th
    jerk block lets the platform centroid's z move inside ``z_band_mm``
    (0 = the block is not assembled; SHIPS 0 — measured 2026-10-23, the band
    spends leg velocity and buys no peak jerk).  The three hold lengths shape
    the prescribed series (``prescribed_tilt_fn``).
    """

    leg_jerk_weight: float = float(hw.JB_TRAJ_POSE_LEG_JERK_WEIGHT)
    z_band_mm: float = float(hw.JB_TRAJ_POSE_Z_BAND_MM)
    cone_deg: float = float(hw.JB_TRAJ_POSE_CONE_DEG)
    floor_g: float = float(hw.JB_TRAJ_POSE_FLOOR_G)
    #: Touch-down skid bound (mm/s): the cup velocity's component perpendicular
    #: to the prescribed cup axis at the catch time stays inside an inscribed
    #: ``cone_sides``-gon of this radius.  0 = the rows are not assembled (the
    #: 2026-10-23 formulation, which read -507 mm/s at dwell 0.50 on the robot
    #: and dropped the inward-landing balls — the 2026-10-24 A/B sittings).
    touchdown_skid_mmps: float = float(hw.JB_TRAJ_POSE_TOUCHDOWN_SKID_MMPS)
    h_pre_knots: int = int(hw.JB_TRAJ_POSE_H_PRE_KNOTS)
    h_catch_pre_knots: int = int(hw.JB_TRAJ_POSE_H_CATCH_PRE_KNOTS)
    h_catch_post_knots: int = int(hw.JB_TRAJ_POSE_H_CATCH_POST_KNOTS)
    slider_margin_mm: float = float(hw.JB_TRAJ_POSE_SLIDER_MARGIN_MM)
    #: Sides of the inscribed polygon the cone is written as (8: the ticket-09
    #: prototype's; the polygon is INSIDE the cone, so it is conservative).
    cone_sides: int = 8
    #: I-PLAN-16 (carry-ring-zvd, FEAT-32): the ZVD rows on the modelled Platform
    #: mode at the release knot (:func:`_zvd_rows`).  False = not assembled, the
    #: pose program byte for byte as before (``trajectory_op.carry_zvd``).
    carry_zvd: bool = bool(hw.JB_TRAJ_CARRY_ZVD)
    #: The Platform lateral mode(s) per axis ``(x, y)``: each entry a frequency
    #: (Hz) or a tuple of them (one mode per element); ``mode_zeta`` the same
    #: shape.  ``mode_delay_s``: the mode is driven by ``a_cmd(t - delay)``.
    mode_hz: tuple = tuple(hw.JB_TRAJ_PLATFORM_MODE_HZ)
    mode_zeta: tuple = tuple(hw.JB_TRAJ_PLATFORM_MODE_ZETA)
    mode_delay_s: float = float(hw.JB_TRAJ_PLATFORM_MODE_DELAY_S)

    def __post_init__(self):
        def _per_axis(v, name):
            if isinstance(v, (list, tuple)) and len(v) == 2:
                out = tuple(tuple(float(q) for q in e) if isinstance(e, (list, tuple))
                            else float(e) for e in v)
                object.__setattr__(self, name, out)
                return [(e,) if isinstance(e, float) else e for e in out]
            raise ValueError("%s must be a per-axis (x, y) pair, got %r" % (name, v))
        hz = _per_axis(self.mode_hz, 'mode_hz')
        ze = _per_axis(self.mode_zeta, 'mode_zeta')
        for i in (0, 1):
            if len(hz[i]) != len(ze[i]) or not hz[i]:
                raise ValueError("mode_hz and mode_zeta must list the same (>= 1) "
                                 "modes per axis, got %r / %r"
                                 % (self.mode_hz, self.mode_zeta))
            if not all(np.isfinite(f_) and f_ > 0.0 for f_ in hz[i]):
                raise ValueError("mode_hz must be > 0, got %r" % (self.mode_hz,))
            if not all(0.0 <= z_ < 1.0 for z_ in ze[i]):
                raise ValueError("mode_zeta must be in [0, 1) (an underdamped mode), "
                                 "got %r" % (self.mode_zeta,))
        if not (np.isfinite(float(self.mode_delay_s))
                and float(self.mode_delay_s) >= 0.0):
            raise ValueError("mode_delay_s must be >= 0, got %r" % (self.mode_delay_s,))
        if not 0.0 < float(self.cone_deg) < 90.0:
            raise ValueError("cone_deg must be in (0, 90), got %r" % (self.cone_deg,))
        if not float(self.floor_g) >= 0.0:
            raise ValueError("floor_g must be >= 0, got %r" % (self.floor_g,))
        if not float(self.leg_jerk_weight) >= 0.0:
            raise ValueError("leg_jerk_weight must be >= 0, got %r"
                             % (self.leg_jerk_weight,))
        if not float(self.z_band_mm) >= 0.0:
            raise ValueError("z_band_mm must be >= 0, got %r" % (self.z_band_mm,))
        if not float(self.touchdown_skid_mmps) >= 0.0:
            raise ValueError("touchdown_skid_mmps must be >= 0, got %r"
                             % (self.touchdown_skid_mmps,))
        if int(self.cone_sides) < 3:
            raise ValueError("cone_sides must be >= 3, got %r" % (self.cone_sides,))
        for name in ('h_pre_knots', 'h_catch_pre_knots', 'h_catch_post_knots'):
            if int(getattr(self, name)) < 0:
                raise ValueError("%s must be >= 0, got %r"
                                 % (name, getattr(self, name)))


@dataclasses.dataclass(frozen=True)
class PoseSpec:
    """Everything :func:`_assemble` needs to write the pose program for ONE
    window, built by ``unified_cycle._pose_spec_for`` (which knows the pins,
    the seed and the geometry this module deliberately does not).

    ``tilt_fn(t_s) -> (m, 2)`` is the prescribed tilt series as a callable of
    window time (gravity frame): the QP samples it at the knots and
    differentiates it (central differences, ``h = 2e-4 s``) for the lever
    terms, and the realisation samples the SAME callable at the knots — one
    series by construction, no second copy.  ``jacobian`` is the (6, 6)
    leg-rate Jacobian ``[v_xyz mm/s, ω rad/s] -> leg mm/s`` at the window's
    nominal pose (mid-site, active z, level): one linearisation, the ticket-11
    formulation.  ``dz0`` is the platform's z excursion state at knot 0
    ``(m, m/s, m/s²)`` relative to the active height — zeros from a rest or a
    release seed; non-zero only when a free-z plan is re-planned mid-window.
    """

    tilt_fn: Callable[[np.ndarray], np.ndarray]
    jacobian: np.ndarray
    cfg: PoseConfig = PoseConfig()
    dz0: Optional[np.ndarray] = None
    cup_tilt_center_z_m: float = float(CUP_TILT_CENTER_Z_MM) / 1000.0
    #: I-PLAN-16: the Platform mode state the seed carries in, one row per mode
    #: in :func:`zvd_modes` order: ``(e mm, e' mm/s)`` or with the sensitivities
    #: ``(e, e', de/dw, de'/dw)``, the state at window time ``mode_delay_s``
    #: (every commanded acceleration before knot 0 has entered by then; the
    #: window's own enters from there).  None = at rest.  Read only with
    #: ``cfg.carry_zvd``.
    mode0: Optional[np.ndarray] = None

    def __post_init__(self):
        J = np.asarray(self.jacobian, dtype=float)
        if J.shape != (6, 6) or not np.all(np.isfinite(J)):
            raise ValueError("jacobian must be a finite (6, 6) array, got shape %s"
                             % (J.shape,))
        if self.dz0 is not None:
            d = np.asarray(self.dz0, dtype=float).reshape(-1)
            if d.shape != (3,) or not np.all(np.isfinite(d)):
                raise ValueError("dz0 must be a finite (pos, vel, acc) triple, "
                                 "got %r" % (self.dz0,))
        if not callable(self.tilt_fn):
            raise TypeError("tilt_fn must be callable")


# ---------------------------------------------------------------------------
# Timeline events + window state
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class ThrowEvent:
    """A release on the window timeline.

    ``site`` is the cup position at release (m), ``target`` the world position
    the ball should land at ``flight_s`` later. ``t_s`` is measured from the
    window start.
    """

    ball_id: int
    t_s: float
    site: np.ndarray
    target: np.ndarray
    flight_s: float


@dataclasses.dataclass
class CatchEvent:
    """A touch-down on the window timeline.

    ``site`` / ``vel`` are the OBSERVED incoming ball's touch-down position and
    velocity (m, m/s) — i.e. ``ballistic_touchdown``'s output. ``t_s`` is
    measured from the window start.
    """

    ball_id: int
    t_s: float
    site: np.ndarray
    vel: np.ndarray
    #: The cup up-axis (unit, world) HELD constant through the catch — the FSM's
    #: pre-tilted receive, stated in the QP.  ``None`` is the level-catch program
    #: this stack has always assembled.  Without a throw in the window it is held
    #: through the WHOLE window (the catch, then the rest along the axis); with
    #: one it is held over the knots ``[held_from_k, k_td]`` only — through the
    #: touch-down — and the lateral channel is free again afterwards, so the cup
    #: can reach the throw's launch line while the realiser re-levels the platform
    #: (``cup_realize.tilt_schedule``'s held-span branch).
    #:
    #: **Why a held axis changes the PROGRAM and not just the tilt schedule.**  A
    #: BB arrival is 18-40° off vertical, and the FSM caught it by pre-tilting to
    #: ``tilt_to_receive`` (clamped 12°) seconds early, holding that attitude with
    #: ZERO platform translation, and matching the ball with the HAND stroke along
    #: the tilted axis.  Asked for the same catch without the axis, this program
    #: answers with platform translation: the velocity-match rows want
    #: ``catch_vel_ratio`` of the LATERAL arrival at the cup opening, and the cup's
    #: xy channel is a 300 m/s³ jerk box on 300 mm/s legs, so every variant
    #: measured on 2026-09-23 (raw arrival / projected / lateral-zeroed, from a
    #: level OR a pre-tilted rest) refused LIMIT_VEL at 624-800 mm/s — the
    #: 624 mm/s being exactly ``v_z·sin 12°``, the stroke's own lateral
    #: projection, which the legs were being asked to cancel.
    #:
    #: With the axis held there is exactly one zero-translation family left: a cup
    #: opening that moves ALONG the axis.  ``_assemble`` states that as the lateral
    #: jerk being SLAVED to the axial one (``j_xy = κ·j_z``, ``κ = axis_xy/axis_z``),
    #: which — from a seed already on that line — is the line
    #: ``xy = site_xy + κ·(z − site_z)`` through the touch-down at every knot.
    axis: Optional[np.ndarray] = None
    #: The first knot of the held span (the axis above), as a CALLER states it.
    #: ``0`` says the seed is ALREADY on the held line at the held attitude (the
    #: PRE-TILT REST put it there), which is checked, not assumed.  A later knot
    #: here — the caller choosing a span that starts inside the window — is
    #: still refused by name: the one capture span that IS built is chosen by
    #: the planner itself, from the seed, when :attr:`capture` says it may.
    held_from_k: int = 0
    #: The velocity the soft catch MATCH chases (m/s), when it differs from the
    #: observed arrival ``vel``.  ``None`` (every catch but a pinned one) matches
    #: ``vel`` itself.  A ``receive_tilt``-pinned catch sets it to ``vel``
    #: projected onto the pinned cup axis (``unified_cycle._events_for``,
    #: 2026-10-11): a level pin must not ask the legs to chase a 23-26° fed
    #: arrival sideways.  ``vel`` stays the raw arrival for everything structural
    #: — the catch-runway gate decelerates the ball's TRUE vertical speed.
    vel_target: Optional[np.ndarray] = None
    #: The held-axis CAPTURE MOVE is allowed (I-CATCH-6, 2026-10-19).  Opt-in,
    #: and only meaningful with :attr:`axis` on a window that ENDS AT REST (a
    #: LANDING — the reload / feed CATCH): ``unified_cycle._events_for`` sets it
    #: for exactly that kind.  With it set, a seed OFF the held line is no longer
    #: refused: the platform translates (at the held attitude) onto the line
    #: through ``site`` over knots ``0 .. k_h-1`` and is ON it — position,
    #: velocity and acceleration — at the hold-start knot ``k_h``, the contact
    #: window's first knot (:func:`contact_window`), from where the held rows
    #: apply unchanged.  A seed already on the line assembles today's program
    #: byte for byte whatever this flag says, and a held catch that carries a
    #: throw keeps today's refusal (``_assemble``'s capture block says why).
    capture: bool = False
    #: The TILTED FRAME (FEAT-74, ``plans/active/tilted-frame-cup-solver.md``
    #: § 1): the lateral lever ``lam = axis_xy`` (2,) of an attitude held
    #: CONSTANT over the whole window (``CycleGoals.fixed_tilt``, the
    #: ``human_catch`` pre-tilt; ``unified_cycle._events_for`` is its only
    #: setter).  Under a constant attitude ``decompose`` maps the cup to the
    #: Platform as ``centroid_xy = cup_xy - lam·(cup_z - C)``, so the Platform's
    #: lateral jerk is ``j_xy - lam·j_z``: with this set, ``_assemble`` writes
    #: the lateral acceleration objective and the lateral jerk box on that
    #: PLATFORM channel instead of on the cup's world xy (the Legs pay for the
    #: Platform, not for the stroke's lateral projection ``lam·j_z``).  Every
    #: cup row (catch position, runway, z box, workspace box, soft match,
    #: seed and terminal equalities) is unchanged.  ``None`` is today's
    #: program, and ``__post_init__`` maps an all-zero lever to ``None``, so a
    #: level window cannot take the new branch (bit-for-bit parity).  Excludes
    #: :attr:`axis` (a held line already slaves the lateral channel) and a
    #: throw in the window (the attitude is constant only to a rest terminal).
    lateral_lever: Optional[np.ndarray] = None

    def __post_init__(self):
        lever = self.lateral_lever
        if lever is None:
            return
        lever = np.array(lever, dtype=float).reshape(2)
        if not np.all(np.isfinite(lever)):
            raise ValueError("lateral_lever must be finite, got %r" % (lever,))
        self.lateral_lever = lever if np.any(lever != 0.0) else None


@dataclasses.dataclass
class CupState:
    """Cup boundary condition at the window start.

    ``pos``/``vel``/``acc`` are the ACHIEVED cup state (m, m/s, m/s²) — passing
    the achieved state is what makes the re-plan closed-loop. ``detach_axis`` is
    the cup's symmetry (up) axis in the world frame for the ball released at the
    window start; it belongs here rather than on a :class:`ThrowEvent` because
    that release happened BEFORE this window and only its axis survives into it.
    ``None`` (or world +z) is the flat cup, for which the detach constraint
    reduces exactly to ``acc_xy == 0``.

    ``post_release`` says whether this window actually FOLLOWS a release, and it
    is what decides whether the detach-cone equalities are assembled at all. It
    defaults to ``True`` because that is the only case v1 had: the steady-state
    window starts the instant a ball leaves the cup, so knots ``1..n_detach``
    must keep the cup's acceleration collinear with ``detach_axis`` or the ball
    gets a lateral shove on its way out. A window that does NOT follow a release
    — a launch from rest, or the tail half of a mid-cycle re-plan — has no ball
    leaving, and imposing those rows there is not conservative: it pins the
    *acceleration direction* of the first two knots for no physical reason, which
    on a launch forbids the cup from accelerating laterally out of rest at all.
    Set it False for those windows.
    """

    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    detach_axis: Optional[np.ndarray] = None
    post_release: bool = True


@dataclasses.dataclass
class SolverState:
    """Working set + diagnostics from one solve; feed back as ``warm_start``.

    ``key`` fingerprints the problem shape (``n_steps``, ``dt``, inequality
    count). A warm start whose key does not match the new problem is ignored
    silently — the shape changed, so the indices mean nothing.
    """

    active: tuple
    key: tuple
    iters: int


@dataclasses.dataclass
class CupCyclePlan:
    """One planned cup cycle, sampled on the ``dt`` grid (SI units).

    The first eight fields are ``sim.juggle_planner.CupCyclePlan``'s, in the
    same order with the same shapes, so downstream code duck-types across both
    planners: ``pos``/``vel``/``acc`` are ``(n_steps+1, 3)``, ``jerk`` is
    ``(n_steps, 3)``, ``t`` the per-knot time (s) from the cycle start,
    ``catch_k`` the knot index at/just before the catch, ``takeoff_vel`` the
    planned release velocity. ``warm_start`` is an additive trailing field the
    sim dataclass does not have (default ``None``), carrying the solver working
    set for the next cycle.

    **The two sentinels for a window that lacks an event** (see
    :func:`plan_window`, which accepts 0 or 1 of each):

    * ``catch_k == -1`` — no catch in this window. Every consumer in the tree
      already tests ``0 <= catch_k`` before using it (``cup_realize.
      tilt_schedule``'s catch pin, ``feasibility.validate_cycle``'s runway
      pass), so the sentinel needs no new branches downstream.
    * ``takeoff_vel == [0, 0, 0]`` — no throw in this window (the terminal
      condition is rest, not a release). ZEROS rather than ``None`` because the
      one consumer of this field is ``tilt_geometry.tilt_to_throw``, which maps
      a zero-magnitude velocity to the LEVEL tilt ``(0, 0)`` — exactly the right
      terminal cup attitude for a plan that ends at rest — whereas ``None``
      would raise a ``TypeError`` inside ``np.asarray`` at every existing call
      site. A caller that must distinguish "no throw" from "a throw with zero
      take-off velocity" cannot: the latter is not a throw.
    """

    pos: np.ndarray
    vel: np.ndarray
    acc: np.ndarray
    jerk: np.ndarray
    t: np.ndarray
    dt: float
    catch_k: int
    takeoff_vel: np.ndarray
    warm_start: Optional[SolverState] = None
    #: C-CUP-2's contact window: the INCLUSIVE knot range over which a ball is —
    #: or may be — in the cup, or ``None`` when none can be.  Additive trailing
    #: field (the sim dataclass does not have it, like ``warm_start``).  The QP
    #: held ``acc[k, 2] >= -CONTACT_ACC_FLOOR_G * g`` over exactly this range;
    #: ``feasibility.validate_cycle`` re-measures it on the REALISED 7-channel
    #: plan, so the two must be carried together or the gate goes vacuous.
    contact_knots: Optional[tuple] = None
    #: The `pose` planner's PLANNED platform-z excursion, ``(n_steps + 1, 3)``
    #: ``(m, m/s, m/s²)`` relative to the active height, or ``None`` (every
    #: level-mode plan, and a pose-mode plan whose ``PoseConfig.z_band_mm`` is
    #: 0 — the block is then not assembled).  ``cup_realize.decompose`` adds it
    #: to the pose z and takes it off the slider; nothing else reads it.
    platform_dz: Optional[np.ndarray] = None

    def sample(self, t_rel: float):
        """Cubic (jerk-constant) interpolation of the cup state at ``t_rel``.

        Clamps to the cycle window. Returns ``(pos, vel, acc)`` 3-vectors (SI).
        Identical body to the sim dataclass's, so the two sample the same.
        """
        n = self.jerk.shape[0]
        t_rel = max(0.0, min(float(t_rel), n * self.dt))
        k = min(int(t_rel / self.dt), n - 1)
        dtau = t_rel - k * self.dt
        p = (self.pos[k] + self.vel[k] * dtau + 0.5 * self.acc[k] * dtau ** 2
             + (1.0 / 6.0) * self.jerk[k] * dtau ** 3)
        v = self.vel[k] + self.acc[k] * dtau + 0.5 * self.jerk[k] * dtau ** 2
        a = self.acc[k] + self.jerk[k] * dtau
        return p, v, a


# ---------------------------------------------------------------------------
# Ballistics (local, SI)
# ---------------------------------------------------------------------------

def takeoff_velocity(throw_pos, target_pos, flight_s, g=GRAVITY):
    """Ballistic launch velocity (m/s): ``v = (target − throw)/T − 0.5 g T``.

    Deliberately local rather than reused from ``ballistics_bc`` /
    ``toss_release``: those work in **mm** against the platform's release
    geometry, and this module is a self-contained SI port whose numbers must
    match the sim planner's to the last bit for the parity contract. Mixing the
    unit systems inside one QP assembly is exactly the class of error the
    parity fixtures could not catch.
    """
    throw_pos = np.asarray(throw_pos, dtype=float)
    target_pos = np.asarray(target_pos, dtype=float)
    return (target_pos - throw_pos) / flight_s - 0.5 * np.asarray(g, float) * flight_s


# ---------------------------------------------------------------------------
# Triple-integrator coefficient maps
# ---------------------------------------------------------------------------

_MAPS = {}
_MAPS_CAP = 32          # bounded so a long-lived node cannot grow this forever


def _integrator_maps(n_steps: int, dt: float):
    """Affine maps of pos/vel/acc knots onto ``(jerk vars, [p0, v0, a0])``.

    Returns ``(Ap, Av, Aa, Cp, Cv, Ca)`` with ``Ax`` of shape ``(n+1, n)`` (the
    jerk contribution, per axis) and ``Cx`` of shape ``(n+1, 3)`` (the initial-
    state contribution). The recursion is the sim planner's exact-polynomial
    Euler step, so ``pos = Cp @ [p0,v0,a0] + Ap @ jerk`` reproduces its rollout
    exactly.

    Cached on ``(n_steps, dt)`` — the only two things the coefficients depend on.
    (The catch knot and the detach mode change the CONSTRAINT rows, not these
    maps, so they are deliberately not part of the key.)
    """
    key = (int(n_steps), float(dt))
    hit = _MAPS.get(key)
    if hit is not None:
        return hit
    n = int(n_steps)
    Ap, Av, Aa = (np.zeros((n + 1, n)) for _ in range(3))
    Cp, Cv, Ca = (np.zeros((n + 1, 3)) for _ in range(3))
    Cp[0], Cv[0], Ca[0] = [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]
    for k in range(n):
        Ap[k + 1] = Ap[k] + Av[k] * dt + 0.5 * Aa[k] * dt ** 2
        Ap[k + 1, k] += dt ** 3 / 6.0
        Av[k + 1] = Av[k] + Aa[k] * dt
        Av[k + 1, k] += 0.5 * dt ** 2
        Aa[k + 1] = Aa[k]
        Aa[k + 1, k] += dt
        Cp[k + 1] = Cp[k] + Cv[k] * dt + 0.5 * Ca[k] * dt ** 2
        Cv[k + 1] = Cv[k] + Ca[k] * dt
        Ca[k + 1] = Ca[k]
    if len(_MAPS) >= _MAPS_CAP:
        _MAPS.clear()
    _MAPS[key] = (Ap, Av, Aa, Cp, Cv, Ca)
    return _MAPS[key]


def _axis_row(n: int, axis: int, coeffs: np.ndarray) -> np.ndarray:
    """A ``3n`` row touching only ``axis``'s jerk block (variables are
    ``[jerk_x(0..n-1), jerk_y(0..n-1), jerk_z(0..n-1)]``)."""
    row = np.zeros(3 * n)
    row[axis * n:(axis + 1) * n] = coeffs
    return row


def _z_span_rows(n: int, dt: float, m_span: int, Ap, Av, Aa, cp, cv, ca):
    """The I-PLAN-15 between-knot cup-z rows, one per interior sample
    ``tau = i·dt/m_span`` (``i = 1 .. m_span − 1``) of every span ``k = 1 ..
    n − 1``, k-major: ``(ZR, ZC, tags)``, ``ZR`` the ``3n``-wide rows (z jerk
    block only) and ``ZC`` the constant part of ``z(t_k + tau)``, ``tags`` the
    ``(k, tau)`` pairs.  One broadcast, not a row loop (the loop cost ~2.4 ms of
    the pose window's 50 ms core budget, measured 2026-11-02); every element is
    the loop's own IEEE expression, scalars formed in Python exactly as the loop
    formed them, so the rows are bit-identical to it (pinned by
    ``tests/motion/test_cup_cycle.py``)."""
    taus = [i * dt / m_span for i in range(1, m_span)]
    tau = np.array(taus)
    half = np.array([0.5 * t * t for t in taus])
    ks = np.arange(1, n)
    coef = (Ap[ks][:, None, :] + tau[None, :, None] * Av[ks][:, None, :]
            + half[None, :, None] * Aa[ks][:, None, :])        # (n−1, m−1, n)
    coef[np.arange(n - 1)[:, None], np.arange(m_span - 1)[None, :],
         ks[:, None]] += np.array([t ** 3 / 6.0 for t in taus])[None, :]
    ZR = np.zeros(((n - 1) * (m_span - 1), 3 * n))
    ZR[:, 2 * n:3 * n] = coef.reshape(-1, n)
    ZC = (cp[ks, 2][:, None] + tau[None, :] * cv[ks, 2][:, None]
          + half[None, :] * ca[ks, 2][:, None]).reshape(-1)
    return ZR, ZC, [(k, t) for k in range(1, n) for t in taus]


def _perpendicular_basis(axis: np.ndarray):
    """Two orthonormal vectors spanning the plane perpendicular to ``axis``.

    ``cross(v, axis) == 0`` is rank 2; enforcing ``u1·v == 0`` and ``u2·v == 0``
    is exactly equivalent and full rank. Writing the three literal cross-product
    rows instead makes the KKT matrix singular (Phase 0, decision 1).
    """
    u = np.asarray(axis, dtype=float)
    u = u / np.linalg.norm(u)
    seed = (np.array([1.0, 0.0, 0.0]) if abs(u[0]) < 0.9
            else np.array([0.0, 1.0, 0.0]))
    u1 = np.cross(u, seed)
    u1 = u1 / np.linalg.norm(u1)
    u2 = np.cross(u, u1)
    return u1, u2


def _is_level(detach_axis) -> bool:
    """The sim planner's level test, verbatim in effect: ``None`` or world +z."""
    return (detach_axis is None
            or np.allclose(np.asarray(detach_axis, dtype=float),
                           [0.0, 0.0, 1.0], atol=1e-9))


def _as_site(value, name: str) -> np.ndarray:
    """A finite ``(3,)`` position, or a ``ValueError`` naming the field."""
    if value is None:
        raise ValueError(
            "%s is required for a window with no throw: the terminal condition "
            "is REST at a pinned site, and there is no event to read it from"
            % name)
    arr = np.asarray(value, dtype=float).reshape(-1)
    if arr.shape != (3,):
        raise ValueError("%s must be a 3-vector, got shape %s"
                         % (name, np.shape(value)))
    if not np.all(np.isfinite(arr)):
        raise ValueError("%s must be finite, got %r" % (name, arr.tolist()))
    return arr


def _gate_settle_site(settle: np.ndarray, cfg) -> None:
    """Refuse a rest site outside the workspace boxes, WITH the numbers.

    The terminal position equality and the knot-``n`` workspace box rows are
    both hard, so a settle site outside the box makes the program infeasible —
    but infeasible in the worst available way: the dual step runs to infinity a
    hundred iterations deep and the operator gets ``INFEASIBLE`` with no clue
    which of thirty knobs is wrong. Same reasoning as the analytic runway gate.
    """
    xy_box = float(_cfg(cfg, 'workspace_xy_m'))
    z_min = float(_cfg(cfg, 'z_min_m'))
    z_max = float(_cfg(cfg, 'z_max_m'))
    if abs(settle[0]) > xy_box or abs(settle[1]) > xy_box:
        raise CupCycleInfeasible(
            "settle site xy (%.4f, %.4f) m is outside the +/-%.4f m workspace "
            "box the same window's knots are held inside"
            % (settle[0], settle[1], xy_box), reason='SETTLE_SITE')
    if not z_min <= settle[2] <= z_max:
        raise CupCycleInfeasible(
            "settle site z %.4f m is outside the cup box [%.4f, %.4f] m the "
            "same window's knots are held inside"
            % (settle[2], z_min, z_max), reason='SETTLE_SITE')


def _seed_relaxed_z_box(state0: CupState, z_min: float, z_max: float):
    """The z box THIS window's knots are held inside, given where it STARTS.

    ``(lo, hi)`` — the configured box, widened just far enough to contain the
    seed, or a refusal when the seed is further out than
    :data:`SEED_OUTSIDE_BOX_MAX_M`.

    THE FAILURE THIS CLOSES (MEASURED 2026-09-06)
    ---------------------------------------------
    The box rows are written for knots ``1..n`` only — knot 0 is the caller's
    ``pos0``, a constant, so bounding it can only be vacuous or unsatisfiable.
    That is correct as far as it goes, but it means a seed BELOW the floor is
    not merely unbounded: the box demands the cup be back inside by knot **1**,
    one ``dt`` later. The QP cannot refuse that (the jerk box is wide), so it
    satisfies it the only way it can — by launching the cup upward out of the
    seed — and with jerk minimised over the window it then coasts to wherever
    the objective likes, which on a long window is the box CEILING.

    The shipped UH-3 carry is exactly this. Seeded from the parked hand
    (−0.038 rev ⇒ cup z 678.398 mm, **11.20 mm** under the 689.6 mm floor), a
    1.4 s ``SETTLE`` that should carry the cup 60 mm sideways at constant height
    instead ran the cup to **984.600 mm** — the ceiling — and back: the hand
    stroked 0.3162 → **9.6482 rev at 78.4 rev/s**, ~295 mm of slider, with a
    ball seated in the cup. Nothing refused it: it is inside the jerk boxes,
    inside the workspace box, and ``validate_cycle`` passes it (peak 9.6482 rev
    against ``HAND_STROKE_MAX_REV`` 9.9594, 0.31 rev of headroom). A gate that
    cannot fire is the worst kind of silence, and the operator's only warning
    would have been the machine doing it.

    THE FIX, AND WHY IT IS THE FLOOR RATHER THAN THE KNOT
    -----------------------------------------------------
    The box may not demand a jump the seed is already outside of. So the
    effective bound for the whole window is ``min(z_min, seed_z)`` (and
    symmetrically ``max(z_max, seed_z)``): the trajectory leaves the seed at the
    jerk-limited rate the objective chooses, rather than being forced to be back
    inside one knot later. Everything that pins where the window ENDS is
    untouched — ``_gate_settle_site`` still refuses a rest site outside the TRUE
    box, and a throw's release site is a hard equality — so a relaxed window can
    only linger near where the machine already is, never travel somewhere new.
    With the relaxation the same carry runs flat: cup z peak 689.600 mm (the
    settle, never over it), hand peak 0.3162 rev at 0.39 rev/s.

    A seed inside the box is the steady and chained case, and there
    ``min``/``max`` return the configured bounds **unchanged** — the same
    floats, so the assembled program is bit-identical and the T-U2 parity
    fixtures stay exact.

    The allowance is what keeps this a relaxation rather than a hole: a seed
    more than :data:`SEED_OUTSIDE_BOX_MAX_M` out is refused with the numbers
    (``START_BELOW_BOX`` / ``START_ABOVE_BOX``) rather than planned from. Before
    this gate existed such a seed reached the solver, where it refused as
    *"unbounded dual step admitting inequality 112"* — true, and useless.

    WHY ONLY A REST-TERMINAL WINDOW GETS THIS (the scope, and its cost)
    -------------------------------------------------------------------
    ``_assemble`` calls this for a window with **no throw** and passes the
    configured box through untouched for one that ends at a release. That is a
    deliberate, measured scope, not a statement that a launch is immune — it is
    not: the same 11.20 mm seed deficit makes the shipped 0.6 s ``LAUNCH`` peak
    **886.2 mm** (26 mm past its own 860 mm release site) at a peak cup
    acceleration of **107.5 m/s²** — 3400 rev/s² of hand, against the
    owner-signed 3500 cap — where the relaxed solve reaches exactly 860.0 mm at
    **45.3 m/s²**, half the acceleration for the same take-off velocity.

    What stops it being applied there is a CROSS-LAYER collision, measured the
    same day. With the floor at the seed, the QP is free to ride it, and a
    release-terminal window wants to: it winds up at the bottom of the stroke
    before the throw. The box binds the KNOTS, but ``validate_cycle`` samples
    the CONTINUUM the firmware will interpolate, against a stroke floor anchored
    at the plan's own first knot with a 1e-4 rev tolerance sized for knot-0
    curvature (``feasibility._cycle_stroke_floor`` /
    ``feasibility._HAND_DIVE_TOL_REV``). Two knots sitting ON the floor with
    opposite velocities put the cubic between them **0.007 rev (0.22 mm)** under
    it, and the launch is refused ``HAND_STROKE`` — *"the plan DIVES past the
    bottom of travel"* — where today it plans. Turning a working rung into a
    refusal is a worse trade than leaving a distortion that every gate already
    accepts, so the launch keeps the plan it has.

    (2026-11-01: the knot-vs-continuum half of that collision is now closed in
    the planner — the z floor also holds at the gate's own quarter-span
    samples, :data:`Z_BOX_SAMPLES_PER_KNOT`, INVARIANTS I-PLAN-15 — after the
    same sag fired ``HAND_STROKE`` on the hop-start CATCH at the 2 mm inset.
    Widening this relaxation to release-terminal windows was NOT re-measured
    under the new rows and stays the owner's call.)

    A ``LANDING`` (catch, then rest) DOES get the relaxation, and from a parked
    seed it now refuses that way instead of planning: measured, that window's
    unrelaxed solve is the carry's failure exactly — cup to **984.6 mm**, hand
    to **9.6437 rev at 78.3 rev/s** — so the choice there is a loud refusal
    versus a silent 295 mm slam, and the refusal wins. Nothing shipped plans a
    ``LANDING`` from the park (the coordinator's chained one is seeded at a
    release, inside the box).

    The way to close the scope properly is to keep the relaxed floor for the
    ESCAPE and re-apply the true floor once the trajectory has climbed into the
    box — a per-knot floor, which the row structure already supports. It needs
    the knot at which the box is regained, i.e. a second solve, so it is left to
    the owner rather than added under a sitting.
    """
    seed_z = float(np.asarray(state0.pos, dtype=float).reshape(-1)[2])
    if seed_z < z_min - SEED_OUTSIDE_BOX_MAX_M:
        raise CupCycleInfeasible(
            "window starts at cup z %.4f m, %.1f mm BELOW the cup box floor "
            "%.4f m — more than the %.1f mm a machine at rest can be under it, "
            "so this is a boundary condition to fix (a stale state, or a hand "
            "outside its operating band), not a window to plan"
            % (seed_z, (z_min - seed_z) * 1e3, z_min,
               SEED_OUTSIDE_BOX_MAX_M * 1e3), reason='START_BELOW_BOX')
    if seed_z > z_max + SEED_OUTSIDE_BOX_MAX_M:
        raise CupCycleInfeasible(
            "window starts at cup z %.4f m, %.1f mm ABOVE the cup box ceiling "
            "%.4f m — more than the %.1f mm a machine at rest can be over it, "
            "so this is a boundary condition to fix (a stale state, or a hand "
            "outside its operating band), not a window to plan"
            % (seed_z, (seed_z - z_max) * 1e3, z_max,
               SEED_OUTSIDE_BOX_MAX_M * 1e3), reason='START_ABOVE_BOX')
    return min(z_min, seed_z), max(z_max, seed_z)


# ---------------------------------------------------------------------------
# C-CUP-2 — the cup never falls away from a ball
# ---------------------------------------------------------------------------
#: The dive floor, in g: over the contact window the cup's vertical acceleration
#: satisfies ``a_cup,z >= -CONTACT_ACC_FLOOR_G * g`` (world z up).  ONE definition
#: (``plans/archived/cup-contact-contract.md`` clause C-CUP-2); never re-typed as a
#: literal anywhere, and ``feasibility.CUP_CONTACT_ACC`` reads the same constant.
CONTACT_ACC_FLOOR_G = float(hw.JB_TRAJ_CUP_CONTACT_ACC_FLOOR_G)

#: How long BEFORE the planned touch-down the contact window opens (s).  A ball
#: that arrives early is already in the cup, so the cup must stop falling away
#: from it before the planned instant: the measured early-arrival spread at the
#: R3 operating point is what this lead covers.
CONTACT_WINDOW_LEAD_S = float(hw.JB_TRAJ_CUP_CONTACT_WINDOW_LEAD_S)

#: How far ABOVE the floor the QP row sits, so the planner's own output is not
#: refused by its own gate (m/s²).
#:
#: MEASURED 2026-09-18 (``scratchpad/probe_u3b.py``, venv, R3 operating point,
#: apex 0.6 m and 0.9 m, standalone CATCH and CATCH-with-throw): with the row at
#: the bare floor the QP lands EXACTLY on it, and ``feasibility.validate_cycle``
#: — which re-measures the realised 7-channel plan, not the cup plan — reads it
#: back **1.2e-8 … 7.7e-8 mm/s² below**, i.e. the two agree to eight significant
#: figures and the only disagreement is float noise. (That the level cup map and
#: the Hermite reconstruction agree with the QP to 1e-7 mm/s² is itself the
#: measurement: the neglected tilt-drop term is nowhere near this floor inside a
#: contact window, because C-CUP-1 keeps the commanded tilt sub-degree there.)
#: So the slack is set 4 orders of magnitude above the worst observed gap and 4
#: below the floor itself — 1 mm/s², 0.015 % of 6864 mm/s² — which is a margin
#: that cannot mask a physical violation and cannot be eaten by float noise.
CONTACT_ACC_QP_SLACK_MPS2 = 0.02 * abs(float(GRAVITY[2]))


def contact_window(n: int, dt: float, *, has_throw: bool, catch_t_s=None,
                   holds_ball_at_start: bool = False):
    """The INCLUSIVE knot range ``(k0, k1)`` a ball is — or may be — in the cup.

    ``None`` when no ball can be in the cup anywhere in the window (the gate is
    then vacuous, which is the ONLY way it may be vacuous: an absent window is a
    statement about the ball, never a shortcut).

    * **opens** at knot 0 when the window starts holding a ball
      (``holds_ball_at_start`` — a LAUNCH, or a REST that is holding one), else
      :data:`CONTACT_WINDOW_LEAD_S` before the planned touch-down, floored to the
      knot at or before it, so an early arrival is covered;
    * **closes** at the knot BEFORE the release (``n - 1``) for a window that ends
      in a throw, else at the last knot ``n`` (a rest-terminal window still holds
      the ball it caught).

    **Why the release knot is excluded.**  The continuous release pins
    ``a_cup == g`` exactly (a STEPPED release, C-HAND-5, bounds that knot by its
    own ``release_seated`` row instead, and the window still closes here because
    on a joined plan the knot's right-hand acceleration is the brake) — that is the paper's ``a_throw = g`` limiting case,
    and a floor of ``-0.7 g`` at that knot is unsatisfiable, so including it would
    refuse every throw.  Acceleration is piecewise LINEAR in ``t`` between knots
    (the decision variable is per-knot jerk), so on the last span the cup crosses
    the floor exactly once and the bound promises NOTHING there: a ball still in
    the cup one ``dt`` after the planned release is past what this contract can
    help with.
    """
    if holds_ball_at_start:
        k0 = 0
    elif catch_t_s is not None:
        k0 = max(0, int(np.floor((float(catch_t_s) - CONTACT_WINDOW_LEAD_S)
                                 / float(dt))))
    else:
        return None
    k1 = (int(n) - 1) if has_throw else int(n)
    if k0 > k1:
        return None
    return (int(k0), int(k1))


# ---------------------------------------------------------------------------
# QP assembly
# ---------------------------------------------------------------------------

@dataclasses.dataclass
class _Program:
    """The assembled QP: ``min ½xᵀHx + fᵀx  s.t.  Aeq x = beq, Cᵀx ≥ bc``."""

    H: np.ndarray
    f: np.ndarray
    Aeq: np.ndarray
    beq: np.ndarray
    C: np.ndarray
    bc: np.ndarray
    n_steps: int
    catch_k: int
    takeoff_vel: np.ndarray
    contact_knots: Optional[tuple] = None
    #: The hold-start knot ``k_h`` of a held-axis CAPTURE MOVE, ``0`` for every
    #: window without one.  With it the post-solve check in :func:`plan_window`
    #: re-measures the plan at ``k_h`` against :data:`HELD_AXIS_SEED_TOL` (the
    #: contract evaluated where it is promised, not just stated as rows).
    capture_k: int = 0
    capture_site: Optional[np.ndarray] = None
    capture_kappa: Optional[np.ndarray] = None
    #: The `pose` planner's 4th jerk block (platform dz): ``n_steps`` extra
    #: variables after the three cup blocks, or 0 (every level program, and a
    #: pose program with the z band at 0).  ``dz0`` is that block's knot-0
    #: state ``(m, m/s, m/s²)`` so :func:`plan_window` can integrate it.
    n_dz: int = 0
    dz0: Optional[np.ndarray] = None
    #: I-PLAN-16's ring rows, the LAST ``len(ring_names)`` rows of ``Aeq``
    #: (none with ``carry_zvd`` off): ``ring_R @ x + ring_c`` is the modelled
    #: mode state at release, UNSCALED (mm, mm/s), kept so a ``RING`` refusal
    #: can name the residual the ring-less plan would have had.
    ring_R: Optional[np.ndarray] = None
    ring_c: Optional[np.ndarray] = None
    ring_names: tuple = ()
    #: Row-layout bookkeeping for REFUSAL MESSAGES ONLY (:func:`_row_label`):
    #: where each equality group starts, the name and width of each inequality
    #: column block, and the held-knot range that shapes the jerk box.  Plain
    #: ints / strings recorded as the blocks are assembled; nothing numeric
    #: reads them, so the program is bit-identical with or without.
    eq_marks: tuple = ()
    ineq_names: tuple = ()
    ineq_widths: tuple = ()
    held_knots: range = range(0)


#: How far off the held axis line a held-axis window's SEED and its settle site
#: may sit: position (m), velocity (m/s), acceleration (m/s²).
#:
#: With the lateral jerk slaved to the axial one the lateral channel has NO
#: freedom left, so an off-line seed is not corrected — it is CARRIED, unchanged,
#: into the cup's lateral position at touch-down. These three bound that carried
#: error: 0.1 mm of offset, 1 mm/s over a ~1 s dive, 10 mm/s² over the same —
#: each ≲ 1 mm at the seat, two orders below the 49 mm plant scatter measured on
#: 2026-09-20 and far below the cup opening's own radius. A seed further off than
#: this is a wrong boundary condition (the pre-tilt REST was not placed on the
#: line), which is what the refusal says — EXCEPT on a capture-enabled LANDING
#: (``CatchEvent.capture``), where the same three bounds are the contract at
#: the hold-start knot ``k_h`` instead (the capture-move block below).
HELD_AXIS_SEED_TOL = (1e-4, 1e-3, 1e-2)

# ---------------------------------------------------------------------------
# The held-axis CAPTURE MOVE (I-CATCH-6, 2026-10-19)
# ---------------------------------------------------------------------------
# Since 2026-10-19 the tolerance above is the contract AT THE HOLD-START KNOT
# ``k_h`` of a capture-enabled LANDING (``CatchEvent.capture``), not at the
# seed: the platform may translate onto the refined line over knots
# ``0 .. k_h-1`` and must be on it, in all three derivatives, at ``k_h``.  For
# every other held window (no ``capture``, or a held catch that throws) it is
# still the seed's tolerance, exactly as before.

#: The largest lateral offset (m, 2-norm of the per-axis ``_axis_offsets``
#: position residual) a capture move accepts.  Beyond it: ``CATCH_AXIS``,
#: refused before the solve.  NOT a physics limit (the jerk gate below would
#: admit ~109 mm at ``k_h`` = 15) — it is defence in depth sized to accept
#: exactly the largest offset the UPSTREAM guard can emit, so that guard stays
#: the authority and a re-aim past it can only mean a broken clamp or a wrong
#: fit:
#:
#: * ``executor._clamp_lateral_to_schedule`` clips the tracker landing to
#:   ``learner_lateral_authority_mm`` = 30 mm per axis about the schedule's
#:   landing, EXCEPT on a two-site schedule, whose INWARD authority is
#:   ``catch_inward_authority_mm`` = 35 mm (owner decision
#:   2026-10-19: the cap follows the clamp INCLUDING that branch).  Worst case
#:   is 35 mm inward on one axis with 30 mm on the other (the lateral
#:   authority went 20 -> 30 mm with BUG-52, 2026-11-02; 40.31 mm before):
#:   ``hypot(35, 30)`` = **46.10 mm**.
#: * Its jerk, from the planner's own minimum-acceleration rest-to-rest
#:   expression (``6·|e0| / (k(k−1)·dt³)``, see :func:`_capture_knots_needed`):
#:   at 46.10 mm and the 200 000 mm/s³ live leg jerk cap ``k(k−1) >= 88.5``, so
#:   the minimum hold-start knot is **k_h = 10 (250 ms)**; at the dispatch-time
#:   ``k_h`` of 15-17 it peaks at 65-84 m/s³, 33-42 % of the cap (40.31 mm:
#:   77.4, 57-74 m/s³).
#:
#: A tracker landing whose height differs from the announced one adds
#: ``κ·Δz`` (≤ 0.21 mm per mm at the 12° ceiling) on top of the clamp, so a
#: re-aim AT the 46.10 mm corner with a few mm of height disagreement is
#: refused — accepted on purpose: that corner is reachable only on a two-site
#: reload schedule, which nothing compiles today.  (The two-site branch clips
#: the ACROSS component per axis, so an outward unit that is not on a world
#: axis could reach ``hypot(35, 30·√2)`` = 55.0 mm; every pattern flown has
#: its sites on one axis, and the owner's sizing is the on-axis corner.)
CAPTURE_MAX_OFFSET_M = float(np.hypot(0.035, 0.030))

#: The rank floor on ``k_h``: the three per-axis rows at ``k_h`` (position,
#: velocity, acceleration onto the line) reach the lateral jerks ``0..k_h-1``
#: only, so fewer than three of them make ``Aeq`` rank-deficient (the same
#: argument as the throw-after-catch span's ``3 + N`` floor below).
CAPTURE_MIN_KNOTS = 3

#: Scale on the closed-form capture jerk the pre-solve gate budgets.  **1.0,
#: i.e. the gate budgets the PLATFORM jerk itself**, which is conservative for
#: the legs.  MEASURED 2026-10-19 (scratchpad ``s/probe_capture_span.py``, the
#: 9.9° reload geometry through ``unified_cycle.plan_landing`` +
#: ``validate_cycle`` at the live 600/8000→5000/200 000 limits, offsets
#: (5,0) (20,0) (±20,±20) (35,20) (5.6,−20) mm × ``k_h`` 8..17):
#:
#: * the solved plan's peak ``|j_e|`` equals ``6·|e0| / (k_h(k_h−1)·dt³)`` to
#:   3 s.f. on every case (ratio 1.000) — with the capture objective restated
#:   on platform acceleration (``_assemble``); and
#: * the realised peak LEG jerk is **0.36-0.45×** that closed form (the
#:   leg-geometry factor the design left to measure: legs are inclined, and a
#:   horizontal translation projects onto each by ``|n_i,xy| < 1``), the
#:   held-catch stroke's own ~1 300-2 900 mm/s³ included.
#:
#: Since the realised value never exceeds the formula the gate keeps 1.0 rather
#: than taking the measured factor (a 2.2× margin on LIMIT_JERK);
#: ``tests/motion/test_cup_capture.py`` pins "realised leg jerk ≤ 0.5× the
#: closed form" so a geometry change that erodes the margin fails a test.
CAPTURE_JERK_LEG_FACTOR = 1.0


def _capture_peak_jerk(offset_m: float, k_h: int, dt: float) -> float:
    """Closed-form peak platform jerk (m/s³) of a rest-to-rest capture of
    ``offset_m`` over ``k_h`` knots, scaled by :data:`CAPTURE_JERK_LEG_FACTOR`.

    The discrete minimum-acceleration optimum of a piecewise-constant-jerk
    triple integrator moving ``e0 -> 0`` with zero velocity and acceleration at
    both ends puts an impulsive jerk at the first and last knots of magnitude
    ``6·|e0| / (k(k−1)·dt³)`` (peak acceleration that times ``dt``); verified
    against the isolated QP at k = 5, 8, 16, 17 (design probe
    ``probe_capture_minacc.py``, 2026-10-19).
    """
    k = int(k_h)
    if k < 2:
        return float('inf')
    return (CAPTURE_JERK_LEG_FACTOR * 6.0 * float(offset_m)
            / (k * (k - 1) * float(dt) ** 3))


def _capture_knots_needed(offset_m: float, jerk_cap: float, dt: float) -> int:
    """The fewest capture knots ``k >= CAPTURE_MIN_KNOTS`` whose closed-form
    peak jerk (:func:`_capture_peak_jerk`) is within ``jerk_cap``."""
    if not jerk_cap > 0.0:
        raise ValueError("capture jerk cap must be > 0, got %r" % (jerk_cap,))
    r = (CAPTURE_JERK_LEG_FACTOR * 6.0 * float(offset_m)
         / (float(jerk_cap) * float(dt) ** 3))
    k = max(CAPTURE_MIN_KNOTS, int(np.ceil(0.5 * (1.0 + np.sqrt(1.0 + 4.0 * r)))))
    while k > CAPTURE_MIN_KNOTS and _capture_peak_jerk(offset_m, k - 1, dt) <= jerk_cap:
        k -= 1
    while _capture_peak_jerk(offset_m, k, dt) > jerk_cap:
        k += 1
    return int(k)


def _held_axis(axis) -> np.ndarray:
    """Validate a :attr:`CatchEvent.axis` and return it as a unit 3-vector.

    A non-unit or downward axis is a CALLER bug (``tilt_geometry.cup_axis``
    cannot produce one), so it raises ``ValueError``. An axis past the usable
    tilt ceiling is a physical refusal: the caller CLAMPS (``tilt_to_receive``
    saturates at :data:`MAX_TILT_DEG`) and the QP CHECKS, the ``toss_release``
    "gate the aim, don't rely on the clamp" precedent.
    """
    a = np.asarray(axis, dtype=float).reshape(3)
    nrm = float(np.linalg.norm(a))
    if not np.isfinite(nrm) or abs(nrm - 1.0) > 1e-9:
        raise ValueError("catch axis must be a unit vector, got |a| = %r" % (nrm,))
    if a[2] <= 0.0:
        raise ValueError("catch axis must point up (a_z > 0), got %r" % (a[2],))
    ang = float(np.degrees(np.arccos(min(1.0, a[2]))))
    if ang > MAX_TILT_DEG + 1e-9:
        raise CupCycleInfeasible(
            "held catch axis is %.3f° from vertical, past the %.1f° usable "
            "ceiling — the tilt the platform can actually track. Clamp the "
            "receive tilt upstream (tilt_to_receive does) instead of asking the "
            "QP to hold an attitude the machine cannot hold."
            % (ang, MAX_TILT_DEG), reason='CATCH_AXIS')
    return a


def _axis_offsets(pos, vel, acc, site, kappa):
    """``(dp, dv, da)`` — how far a cup state sits off the held-axis line, per
    lateral axis: ``dp = (pos_xy − site_xy) − κ·(pos_z − site_z)``, and the same
    slaving residual on the derivatives (which have no site term)."""
    pos = np.asarray(pos, float).reshape(3)
    dp = (pos[:2] - np.asarray(site, float).reshape(3)[:2]) - kappa * (pos[2] - float(site[2]))
    dv = np.asarray(vel, float).reshape(3)[:2] - kappa * float(np.asarray(vel, float).reshape(3)[2])
    da = np.asarray(acc, float).reshape(3)[:2] - kappa * float(np.asarray(acc, float).reshape(3)[2])
    return dp, dv, da


def _capture_gate(dp, n: int, dt: float, catch_t_s: float, cfg, *,
                  holds_ball_at_start: bool = False) -> int:
    """The pre-solve gate of a held-axis CAPTURE MOVE; returns ``k_h``.

    Everything that can refuse a capture refuses HERE, before a row is
    written and before the solve, as ``CATCH_AXIS`` (the code the refusal
    tables, the GUI and the logs already know) with the numbers:

    * the offset ``|e0|`` (2-norm of the per-axis line residual ``dp``) past
      :data:`CAPTURE_MAX_OFFSET_M` — the upstream clamp is broken or the fit is
      wrong, and the planner does not chase it;
    * fewer knots before ``k_h`` than ``max(CAPTURE_MIN_KNOTS, K_need)``, where
      ``K_need`` is :func:`_capture_knots_needed` at the window's capture jerk
      cap (``capture_jerk_mps3``, else ``max_jerk_xy``).

    ``k_h`` is the contact window's FIRST knot (:func:`contact_window` — the one
    definition of "when may a ball be in the cup"), the LATEST permissible hold
    start, because the capture's peak jerk falls as ``1/(k_h(k_h−1))``.  A
    window that holds a ball at knot 0 has ``k_h = 0`` and is refused by the
    knot count.  For a seed that is itself mid-capture (a second re-aim spliced
    before the installed ``k_h``) the gate reads ``|e0|`` only and is advisory;
    the QP's jerk box and ``validate_cycle`` are the authority there.
    """
    offset = float(np.linalg.norm(np.asarray(dp, float)))
    window = contact_window(n, dt, has_throw=False, catch_t_s=catch_t_s,
                            holds_ball_at_start=holds_ball_at_start)
    k_h = 0 if window is None else int(window[0])
    cap = _cfg(cfg, 'capture_jerk_mps3')
    jerk_cap = float(_cfg(cfg, 'max_jerk_xy') if cap is None else cap)
    need = _capture_knots_needed(offset, jerk_cap, dt)
    if offset > CAPTURE_MAX_OFFSET_M + HELD_AXIS_SEED_TOL[0]:
        raise CupCycleInfeasible(
            "this catch would need the platform to slide %.1f mm sideways onto "
            "the ball's line before it arrives, past the %.1f mm the capture "
            "move accepts (the widest re-aim the executor's lateral clamp can "
            "emit: 35 mm inward with 20 mm across; %d steps are left before "
            "the ball may be in the cup, and this slide would need %d at the "
            "%.0f mm/s^3 jerk limit). A re-aim this large means the clamp or "
            "the tracker fit is wrong, so the catch is refused rather than "
            "chased."
            % (offset * 1e3, CAPTURE_MAX_OFFSET_M * 1e3, k_h, need,
               jerk_cap * 1e3), reason='CATCH_AXIS')
    if k_h < need:
        raise CupCycleInfeasible(
            "this catch would need the platform to slide %.1f mm sideways onto "
            "the ball's line before the ball can arrive: at the %.0f mm/s^3 "
            "jerk limit that takes at least %d steps (%.0f ms), and only %d "
            "steps (%.0f ms) are left before the ball may be in the cup. "
            "Re-aim earlier, or start the catch on the line."
            % (offset * 1e3, jerk_cap * 1e3, need, need * dt * 1e3, k_h,
               k_h * dt * 1e3), reason='CATCH_AXIS')
    return k_h


def _assemble(state0: CupState, throw: Optional[ThrowEvent],
              catch: Optional[CatchEvent],
              period_s: float, cfg,
              settle_site: Optional[np.ndarray] = None,
              holds_ball_at_start: bool = False,
              hold_axis: Optional[np.ndarray] = None,
              hold_knots: int = 0,
              pre_hold_knots: int = 0,
              pose: Optional[PoseSpec] = None) -> _Program:
    """Transcribe one window into a dense convex QP.

    ``pose`` (two-ball-oval P3) switches the folded STEADY window to the
    pose-level formulation: the level program below is assembled UNCHANGED and
    :func:`_pose_augment` then appends its blocks (leg-jerk objective, C-CUP-4
    rows, the optional dz block) after every pre-existing column, so with
    ``pose=None`` not one byte of the program moves (the T-U2 parity fixtures
    are what guard that; until 2026-11-06 the Admissible box's pinned values did too).

    Decision variables are the cup's per-axis jerk over ``n_steps`` knots,
    stacked axis-major. Every term below has a one-to-one counterpart in
    ``sim.juggle_planner.plan_cup_cycle``; the only addition is the catch-runway
    inequality row.

    ``throw`` and ``catch`` are each optional (see :func:`plan_window`). The
    three switches are structural and are the whole of the generalisation:

    * **no throw** → the terminal 9 rows pin ``pos == settle_site``, ``vel == 0``
      and ``acc == 0`` instead of the release triple (site / take-off velocity /
      ``acc == g``);
    * **no catch** → the catch-position equality, the soft velocity match, the
      dwell term and the runway row are all absent, and ``catch_k`` is ``-1``;
    * **not post-release** → the detach-cone equalities are absent.

    Row ORDER is preserved exactly (terminal, then detach, then catch), and each
    block is emitted under the same expression it always was, so a window with a
    throw + a catch + a post-release start assembles the byte-identical program
    v1 assembled. That is what keeps the T-U2 parity fixtures exact.
    """
    dt = float(_cfg(cfg, 'dt'))
    n = int(round(period_s / dt))
    if n < 1:
        raise ValueError(f"period_s {period_s} is shorter than one dt ({dt})")
    Ap, Av, Aa, Cp, Cv, Ca = _integrator_maps(n, dt)

    s0 = np.array([np.asarray(state0.pos, float),
                   np.asarray(state0.vel, float),
                   np.asarray(state0.acc, float)])          # (3 state, 3 axis)
    cp, cv, ca = Cp @ s0, Cv @ s0, Ca @ s0                  # (n+1, 3 axis)
    nvar = 3 * n
    H = np.zeros((nvar, nvar))
    f = np.zeros(nvar)

    # ---- the TILTED FRAME (see CatchEvent.lateral_lever) --------------------
    # Validated before a row is written.  ``lam`` is decompose's own
    # coefficient (``axis_xy``), so the channel boxed below is exactly the
    # centroid the realised gate measures.  ``None`` (every window but a
    # ``fixed_tilt`` LANDING) leaves every row below on today's code path.
    lam = None if catch is None else getattr(catch, 'lateral_lever', None)
    if lam is not None:
        lam = np.asarray(lam, dtype=float).reshape(2)
        if getattr(catch, 'axis', None) is not None:
            raise ValueError(
                "lateral_lever excludes axis: a held line already slaves the "
                "lateral channel to the stroke")
        if throw is not None:
            raise ValueError(
                "lateral_lever is a rest-terminal (LANDING) field: the "
                "attitude is constant only to a rest terminal, not to a "
                "release")

    # ---- objective: mean-square acceleration (+ the lateral extra) ---------
    lat_w = float(_cfg(cfg, 'lateral_accel_weight'))
    for a in range(3):
        w = (1.0 + (lat_w if a < 2 else 0.0)) / n
        sl = slice(a * n, (a + 1) * n)
        if lam is not None and a < 2:
            # Tilted frame: the lateral term on the PLATFORM's acceleration
            # ``a_xy - lam·a_z = Aa·(x_a - lam·x_z) + (ca_a - lam·ca_z)``.
            # The z term below is the stroke's, unchanged.
            sz = slice(2 * n, 3 * n)
            AtA = Aa.T @ Aa
            k_a = float(lam[a])
            r = Aa.T @ (ca[:, a] - k_a * ca[:, 2])
            H[sl, sl] += 2.0 * w * AtA
            H[sl, sz] -= 2.0 * w * k_a * AtA
            H[sz, sl] -= 2.0 * w * k_a * AtA
            H[sz, sz] += 2.0 * w * k_a * k_a * AtA
            f[sl] += 2.0 * w * r
            f[sz] -= 2.0 * w * k_a * r
            continue
        H[sl, sl] += 2.0 * w * (Aa.T @ Aa)
        f[sl] += 2.0 * w * (Aa.T @ ca[:, a])

    n_detach = int(_cfg(cfg, 'n_detach'))
    catch_pos = None
    z_ratio = float(_cfg(cfg, 'catch_slider_vel_ratio'))
    k_td = -1

    # ---- the HELD RECEIVE AXIS (see CatchEvent.axis) -----------------------
    # Validated and refused here, before a single row is written, so every
    # structural precondition of the slaved lateral channel is stated in one
    # place.  ``kappa = axis_xy / axis_z`` is the line's slope in each lateral
    # axis; the line itself passes through the touch-down site.
    axis = None if catch is None else getattr(catch, 'axis', None)
    kappa = None
    capture_k = 0
    if axis is not None:
        axis = _held_axis(axis)
        kappa = axis[:2] / axis[2]
        held_from_k = int(catch.held_from_k)
        if held_from_k < 0:
            raise ValueError("held_from_k must be >= 0, got %d" % held_from_k)
        if held_from_k > 0:
            raise CupCycleInfeasible(
                "this catch would have to swing the platform onto the ball's "
                "line partway through the window (at step %d), and a capture "
                "move at a caller-chosen step is not built — start the catch "
                "from a rest that is already tilted on the line (the PRE-TILT "
                "REST), or let a catch that ends at rest capture on its own."
                % held_from_k, reason='CATCH_AXIS')
        if state0.post_release:
            raise CupCycleInfeasible(
                "this catch can't start right after a throw: just after a "
                "release the cup's direction of acceleration is still set by "
                "the throw, which conflicts with holding this catch's fixed "
                "tilt. Start the catch from a rest, not straight out of a "
                "release.", reason='CATCH_AXIS')
        site = np.asarray(catch.site, dtype=float).reshape(3)
        dp, dv, da = _axis_offsets(state0.pos, state0.vel, state0.acc, site, kappa)
        tol_p, tol_v, tol_a = HELD_AXIS_SEED_TOL
        on_line = all(float(np.max(np.abs(r))) <= t
                      for r, t in ((dp, tol_p), (dv, tol_v), (da, tol_a)))
        # THE CAPTURE MOVE (I-CATCH-6).  Chosen by the SEED, so an on-line
        # seed never reaches this branch and assembles today's program byte
        # for byte.  Scope: a held window that ENDS AT REST with ``capture``
        # set (the reload / feed CATCH).  A held catch that carries a throw
        # keeps the refusal below: its lateral channel is already spent after
        # the touch-down on the launch line (the ``3 + N`` floor), and nothing
        # dispatches a held STEADY from an off-line seed.
        if (not on_line and bool(getattr(catch, 'capture', False))
                and throw is None):
            capture_k = _capture_gate(
                dp, n, dt, float(catch.t_s), cfg,
                holds_ball_at_start=bool(holds_ball_at_start))
            held_from_k = capture_k
            # THE OBJECTIVE ON A CAPTURE: platform acceleration, not cup xy.
            # The lateral term written above penalises the CUP's lateral
            # acceleration ``a_xy = a_e + κ·a_z``.  On a held span that is the
            # stroke's projection alone (``a_e ≡ 0``); on a capture span it
            # lets the freed platform channel CANCEL the stroke's projection —
            # MEASURED 2026-10-19 (scratchpad ``s/probe_capture_span.py``,
            # 9.9° reload geometry, live 600/8000/200k): with the cup-frame
            # term a 5 mm re-aim drove ``|j_e|`` to 186 m/s³ (20x the
            # closed form) and the legs to 77 000 mm/s³ / 34 mm/s at
            # ``k_h`` = 15, the same as a 28.3 mm one, growing with ``k_h`` —
            # the platform swinging under the stroke for no catch reason.  So
            # on a capture the lateral term is restated, per axis, as
            # ``(1+w)·(a_e² + κ²·a_z²)``: the platform's own acceleration plus
            # the stroke's projection weighted exactly as before.  On the held
            # span (``a_e ≡ 0``) its value is today's term knot for knot; it
            # differs only where the platform moves, and there the capture is
            # the isolated minimum-acceleration move the jerk gate models.
            AtA = Aa.T @ Aa
            sz = slice(2 * n, 3 * n)
            for a in range(2):
                w = (1.0 + lat_w) / n
                sa = slice(a * n, (a + 1) * n)
                k_a = float(kappa[a])
                H[sa, sa] -= 2.0 * w * AtA            # remove the cup-frame term
                f[sa] -= 2.0 * w * (Aa.T @ ca[:, a])
                ce = ca[:, a] - k_a * ca[:, 2]        # a_e's constant part
                H[sa, sa] += 2.0 * w * AtA
                H[sa, sz] -= 2.0 * w * k_a * AtA
                H[sz, sa] -= 2.0 * w * k_a * AtA
                H[sz, sz] += 2.0 * w * k_a * k_a * AtA
                f[sa] += 2.0 * w * (Aa.T @ ce)
                f[sz] -= 2.0 * w * k_a * (Aa.T @ ce)
                H[sz, sz] += 2.0 * w * k_a * k_a * AtA  # the stroke's projection
                f[sz] += 2.0 * w * k_a * k_a * (Aa.T @ ca[:, 2])
        for label, resid, tol, unit, scale in (
                ('position', dp, tol_p, 'mm', 1e3),
                ('velocity', dv, tol_v, 'mm/s', 1e3),
                ('acceleration', da, tol_a, 'mm/s^2', 1e3)):
            if capture_k:
                break
            if float(np.max(np.abs(resid))) > tol:
                mag = float(np.linalg.norm(resid))
                raise CupCycleInfeasible(
                    "the platform isn't lined up for this catch: its resting "
                    "%s is %.1f %s off the line the cup has to travel along "
                    "to meet the ball (allowed %.1f %s) — while holding this "
                    "catch's fixed tilt the platform can't steer sideways, so "
                    "this offset would carry straight through to where the "
                    "ball lands in the cup. Move the platform's rest position "
                    "onto that line before starting the catch."
                    % (label, scale * mag, unit, scale * tol, unit),
                    reason='CATCH_AXIS')

    if catch is not None:
        # ---- the catch, at the INTERPOLATED touch-down time ----------------
        catch_time_s = float(catch.t_s)
        k_td = max(0, min(int(np.floor(catch_time_s / dt)), n - 1))
        d_t = catch_time_s - k_td * dt

        # A catch inside the detach block is RANK-DEFICIENT, not merely awkward.
        # The detach equalities pin the acceleration at knots 1..n_detach, and
        # their jerk support is the leading variables 0..n_detach-1; the
        # interpolated catch-position row reaches only 0..k_td. With
        # k_td <= n_detach those n_detach + 1 equality rows (per axis, on the
        # level path) live on a support too small to carry them, the KKT matrix
        # is singular, and the solve is meaningless. Refuse here with the numbers
        # rather than let it surface as a singular working set deep inside the
        # solver — the same reasoning as the analytic runway gate.
        #
        # With NO detach rows (``post_release`` False) that argument is empty, but
        # the floor does not drop to zero: at ``k_td == 0`` the catch-position row
        # is ``(d_t³/6)·e_0`` alone, which vanishes identically when the catch
        # lands exactly on knot 0 and would then be a zero row divided by a zero
        # norm in the scaling below. So the floor is ``k_td >= 1`` there.
        if state0.post_release and k_td <= n_detach:
            raise CupCycleInfeasible(
                "the catch at t=%.3fs comes too soon after the last throw: for "
                "the first %d steps after a release the platform is still "
                "finishing the throw, so there's no room left to also aim for "
                "this touch-down. Delay the catch, or shorten the settle time."
                % (catch_time_s, n_detach), reason='CATCH_TOO_EARLY')
        if not state0.post_release and k_td <= 0:
            raise CupCycleInfeasible(
                "the catch at t=%.3fs lands right at the start of this window, "
                "too early for the platform to steer toward it — the motion "
                "needed to reach the touch-down hasn't had time to develop. "
                "Delay the catch slightly, or start the window earlier."
                % catch_time_s, reason='CATCH_TOO_EARLY')

        e_td = np.zeros(n)
        e_td[k_td] = 1.0
        r_ptd = (Ap[k_td] + Av[k_td] * d_t + 0.5 * Aa[k_td] * d_t ** 2
                 + (d_t ** 3 / 6.0) * e_td)
        c_ptd = cp[k_td] + cv[k_td] * d_t + 0.5 * ca[k_td] * d_t ** 2
        r_vtd = Av[k_td] + Aa[k_td] * d_t + 0.5 * d_t ** 2 * e_td
        c_vtd = cv[k_td] + ca[k_td] * d_t

        # Velocity-matched catch, split by morphology axis (soft, as in the sim).
        catch_vel = np.asarray(catch.vel, dtype=float)
        match_vel = (catch_vel if catch.vel_target is None
                     else np.asarray(catch.vel_target, dtype=float))
        lat_ratio = float(_cfg(cfg, 'catch_vel_ratio'))
        v_target = np.array([lat_ratio * match_vel[0], lat_ratio * match_vel[1],
                             z_ratio * match_vel[2]])
        v_weights = [float(_cfg(cfg, 'catch_vel_weight'))] * 2 \
            + [float(_cfg(cfg, 'catch_slider_vel_weight'))]
        if axis is None:
            for a in range(3):
                sl = slice(a * n, (a + 1) * n)
                H[sl, sl] += 2.0 * v_weights[a] * np.outer(r_vtd, r_vtd)
                f[sl] += 2.0 * v_weights[a] * (c_vtd[a] - v_target[a]) * r_vtd
        else:
            # ONE term, on the AXIAL component. With the axis held the catch has
            # exactly one degree of freedom — the stroke down the cup axis — so
            # it gets one ratio (``catch_slider_vel_ratio``, the stroke's) and
            # one weight. Splitting it per axis would be the same term counted
            # three times through kappa: the slaved lateral velocity is already
            # kappa x the axial one, so a separate lateral ratio has nothing
            # left to ask for. The target is the arrival PROJECTED onto the held
            # axis, which is the only part of it the cup can meet without
            # translating the platform.
            v_axial = float(np.dot(match_vel, axis))
            r_axial = np.zeros(nvar)
            for a in range(3):
                r_axial[a * n:(a + 1) * n] = axis[a] * r_vtd
            c_axial = float(np.dot(c_vtd, axis))
            w_axial = float(_cfg(cfg, 'catch_slider_vel_weight'))
            H += 2.0 * w_axial * np.outer(r_axial, r_axial)
            f += 2.0 * w_axial * (c_axial - z_ratio * v_axial) * r_axial

        # Lateral DWELL at the catch (opt-in; disabled by default in both planners).
        dwell_w = float(_cfg(cfg, 'catch_dwell_weight'))
        dwell_pre = int(_cfg(cfg, 'catch_dwell_pre'))
        dwell_post = int(_cfg(cfg, 'catch_dwell_post'))
        catch_pos = np.asarray(catch.site, dtype=float)
        if dwell_w > 0.0 and (dwell_pre or dwell_post):
            for k in range(max(0, k_td - dwell_pre),
                           min(n + 1, k_td + dwell_post + 1)):
                for a in range(2):
                    sl = slice(a * n, (a + 1) * n)
                    H[sl, sl] += 2.0 * dwell_w * np.outer(Ap[k], Ap[k])
                    f[sl] += 2.0 * dwell_w * (cp[k, a] - catch_pos[a]) * Ap[k]

    # Throw COAST (opt-in; soft pull of the post-throw vertical accel to 0).
    # Gated on ``post_release`` because the accel it pulls to zero is the one
    # left over from the release the window FOLLOWS — on a launch-from-rest
    # window there is no such release and the term would just bias the first
    # knots of an ordinary acceleration profile toward zero. Both planners ship
    # it off (``throw_coast_weight = 0``), so no existing solve is affected.
    coast_knots = int(_cfg(cfg, 'throw_coast_knots'))
    coast_w = float(_cfg(cfg, 'throw_coast_weight'))
    if state0.post_release and coast_knots > 0 and coast_w > 0.0:
        sl = slice(2 * n, 3 * n)
        for i in range(1, min(coast_knots, n) + 1):
            H[sl, sl] += 2.0 * coast_w * np.outer(Aa[i], Aa[i])
            f[sl] += 2.0 * coast_w * ca[i, 2] * Aa[i]

    # ---- the POST-RELEASE PLATFORM HOLD -----------------------------------
    # ``unified_cycle.CycleGoals.hold_platform_knots``.  MEASURED 2026-09-27
    # 22:37 (bag 2026-09-27_22-37-26, probe tools/probes/planned_release_motion.py):
    # the ball separates 20-40 ms AFTER the planned release on every throw, and
    # over those knots the plan was translating the platform — +16.9 mm/s at the
    # first knot after the release, +32.8 at the second, +68.1 at the third on a
    # 250 mm hop — which the ball rides out of the cup as unplanned lateral
    # velocity (+85..+110 mm/s in the field, 87-104 mm of overshoot on 3/3 hops).
    # The hold says the platform does not move while the ball is still leaving:
    # the cup's velocity is pinned onto the line the FROZEN platform's stroke can
    # reach, ``vel_xy[k] == kappa·vel_z[k]`` with ``kappa = axis_xy`` — which is
    # ``cup_realize.decompose``'s OWN centroid slope (``centroid_xy = cup_xy −
    # (cup_z − CUP_TILT_CENTER_Z)·axis_xy``), so the realised pose velocity comes
    # out at zero rather than merely small.
    #
    # VELOCITY and not position: there are only 3 jerk variables per knot, so 4
    # rows per knot (both lateral positions AND both lateral velocities) is
    # rank-deficient — and what the ball leaves with is the cup's VELOCITY.  The
    # position then drifts by the intra-knot wiggle only (measured 0.02 mm over
    # the 3-knot hold, against 2.02 mm before).
    hold_knots = int(hold_knots)
    hold_kappa = None
    if hold_knots > 0:
        if not state0.post_release:
            raise CupCycleInfeasible(
                "a platform hold only applies right after a release, and this "
                "window doesn't follow a throw — there's no ball leaving the "
                "cup for the platform to hold still for.", reason='HOLD_WINDOW')
        if catch is not None and k_td <= hold_knots:
            raise CupCycleInfeasible(
                "the catch at t=%.3fs comes too soon after the last throw: for "
                "the first %d steps the platform stays still to let the ball "
                "clear the cup, so it can't also move to meet this touch-down. "
                "Delay the catch, or shorten the settle time."
                % (float(catch.t_s), hold_knots), reason='CATCH_TOO_EARLY')
        if hold_axis is None:
            raise ValueError(
                "hold_knots > 0 needs hold_axis: the held line is the cup axis "
                "the platform is frozen at, and only the caller's tilt schedule "
                "knows it in the frame decompose will use.")
        hold_kappa = np.asarray(hold_axis, dtype=float).reshape(3)[:2].copy()
        if hold_knots < n_detach:
            raise ValueError(
                "hold_knots (%d) is shorter than the %d-knot detach cone it "
                "replaces — the hold is the stronger statement about the same "
                "ball, so it may not cover less of the separation."
                % (hold_knots, n_detach))
        if hold_knots > n - 2:
            raise CupCycleInfeasible(
                "a %d-knot platform hold leaves only %d knots of a %d-knot "
                "tail to bring the cup back to rest at its site — lengthen the "
                "tail (SegmentConfig.rest_tail_s) or shorten the hold "
                "(SegmentConfig.post_release_hold_s)."
                % (hold_knots, n - hold_knots, n), reason='HOLD_WINDOW')

    # ---- the PRE-RELEASE PLATFORM HOLD ------------------------------------
    # ``unified_cycle.CycleGoals.pre_release_hold_knots`` — see
    # ``unified_cycle.PRE_RELEASE_HOLD_S`` for the measurement.  The mirror of
    # the post-release hold: over knots ``n−N .. n−1`` the cup's lateral velocity
    # is pinned onto the LAUNCH line, ``vel_xy[k] == kappa·vel_z[k]`` with
    # ``kappa = v_takeoff_xy / v_takeoff_z``, so the lateral take-off velocity is
    # reached by the stroke along the tilted cup and not by translating the
    # platform.  The release triple at knot n already says ``vel_xy[n] ==
    # kappa·vel_z[n]``, so the rows extend a line the window ends on; they do not
    # contradict it.  The tilt is NOT pinned (see PRE_RELEASE_HOLD_S).
    #
    # ONE 40 Hz CYCLE AT THE HOLD BOUNDARY (knot n−N−1 → n−N, CLAUDE.md rule).
    # The emitter streams knot positions and the Hermite-interpolated velocity
    # feedforward between them; both come from ONE jerk-continuous QP solution,
    # and the hold is equality rows on that same solution, not a mode switch.
    # So across the boundary the cup's position, velocity and acceleration are
    # continuous (they are integrals of the jerk variables), the platform's
    # velocity feedforward arrives at ~0 because the QP spent the knots before
    # n−N decelerating the lateral channel inside the same jerk boxes, and
    # ``validate_cycle`` gates the realised legs on both sides of every knot
    # (two-sided sampling) exactly as before.  What changes is only WHERE the
    # lateral velocity comes from in the last 100 ms (the stroke through the
    # tilt, ≤ 1 mm/s of platform, probe 2026-09-29); the release knot itself is
    # unchanged (the same triple), so the next window's seed is unchanged.
    pre_hold_knots = int(pre_hold_knots)
    if pre_hold_knots < 0:
        raise ValueError("pre_hold_knots must be >= 0, got %d" % pre_hold_knots)
    if pre_hold_knots > 0:
        if throw is None:
            raise ValueError(
                "pre_hold_knots > 0 needs a throw: the pre-release hold keeps "
                "the cup on the launch line, and a window ending at rest has "
                "none.")
        # Rank: the release triple (9 rows) plus 2 rows per held knot must fit
        # the 3·n jerk variables with at least one knot left free to steer, i.e.
        # n >= N + 2 (the probe's guard; at N = 4 that is 9 + 8 = 17 <= 18).
        if n < pre_hold_knots + 2:
            raise CupCycleInfeasible(
                "not enough time before this throw: the platform has to hold "
                "still for the last %.0f ms before the ball leaves, and the "
                "throw is only %.0f ms away — too short to also get the cup "
                "there. Give the throw more lead time, or shorten the hold "
                "(SegmentConfig.pre_release_hold_s)."
                % (pre_hold_knots * dt * 1e3, n * dt * 1e3),
                reason='HOLD_WINDOW')
        # A catch (touch-down) must land BEFORE the hold starts: the catch-
        # position equality steers the cup to a site the launch line need not
        # pass through, and once the hold rows own a knot there is no lateral
        # freedom left there to do it (the same rank argument the post-release
        # hold makes for a catch inside its block).
        if catch is not None and k_td >= n - pre_hold_knots:
            raise CupCycleInfeasible(
                "the catch comes too close to the next throw: the ball lands "
                "%.0f ms before it is thrown again, but for the last %.0f ms "
                "before a throw the platform holds still so the ball leaves "
                "straight. Leave more time between the catch and the throw, "
                "or shorten the hold (SegmentConfig.pre_release_hold_s)."
                % ((n * dt - float(catch.t_s)) * 1e3, pre_hold_knots * dt * 1e3),
                reason='HOLD_WINDOW')
        # The post-release rows (hold, or the detach cone) own the first knots
        # of a window that follows a release; the two blocks may not share a
        # knot (different kappas at one knot would force vel == 0 there).
        first_owned = (hold_knots if hold_knots > 0
                       else n_detach if state0.post_release else 0)
        if n - pre_hold_knots <= first_owned:
            raise CupCycleInfeasible(
                "this throw comes too soon after the last one: the platform "
                "holds still for %.0f ms after a throw and for %.0f ms before "
                "the next, and the %.0f ms between them is not enough for "
                "both. Space the throws further apart, or shorten a hold."
                % (first_owned * dt * 1e3, pre_hold_knots * dt * 1e3,
                   n * dt * 1e3), reason='HOLD_WINDOW')

    # ---- the HELD SPAN (see CatchEvent.axis / held_from_k) ------------------
    # The jerk knots whose lateral jerk is slaved to the axial one: the whole
    # window for a held catch that ends at rest, ``held_from_k .. k_td`` for one
    # that carries a throw.  Empty without an axis.
    #
    # A held catch that carries a throw needs room AFTER the span: the lateral
    # jerks ``k_td+1 .. n−1`` are the only lateral freedom left, and the lateral
    # rows written after the touch-down — the release triple and the
    # pre-release hold's one row per held knot, per axis — need one each.
    # MEASURED (scratchpad ``probe_fb_dwell_rank.py``, 2026-09-30, k_td 20, a
    # 12° axis): with N = 4 pre-hold knots ``Aeq`` is rank 57/58/59 of 60 at
    # 4/5/6 free jerks (the solver answers SINGULAR) and full rank from 7; with
    # N = 0 rank 48/50 of 52 at 1/2 and full from 3.  So the floor is exactly
    # ``3 + N`` and it is refused here, with the time it needs, rather than as
    # a singular KKT deep in the solver.
    held_knots = range(0)
    if axis is not None:
        if throw is not None:
            need = 3 + pre_hold_knots
            if n - 1 - k_td < need:
                raise CupCycleInfeasible(
                    "the ball is thrown again only %.0f ms after this tilted "
                    "catch lands: the platform holds the catch's tilt until "
                    "the ball is in the cup, and it then needs %d more steps "
                    "(%.0f ms) of sideways freedom before the release to put "
                    "the cup on the throw's launch line (%d of them the "
                    "pre-release hold). Leave more time between the catch and "
                    "the throw."
                    % ((n * dt - float(catch.t_s)) * 1e3, need, need * dt * 1e3,
                       pre_hold_knots),
                    reason='HOLD_WINDOW')
        held_knots = range(held_from_k, (k_td + 1) if throw is not None else n)

    # ---- hard equalities ---------------------------------------------------
    rows, rhs = [], []
    eq_marks = []       # (block, first row[, axes]): refusal labels only, see _row_label
    if throw is not None:
        throw_pos = np.asarray(throw.site, dtype=float)
        v_takeoff = takeoff_velocity(throw_pos, np.asarray(throw.target, float),
                                     float(throw.flight_s))
        step = bool(_cfg(cfg, 'release_acc_step'))
        if not step:
            eq_marks.append(('release', len(rows)))
            for a in range(3):                   # throw: pos, vel, acc == g
                rows.append(_axis_row(n, a, Ap[n])); rhs.append(throw_pos[a] - cp[n, a])
                rows.append(_axis_row(n, a, Av[n])); rhs.append(v_takeoff[a] - cv[n, a])
                rows.append(_axis_row(n, a, Aa[n])); rhs.append(GRAVITY[a] - ca[n, a])
        else:
            # THE RELEASE STEP (C-HAND-5).  Position and velocity as always; the
            # three ``acc == g`` rows become the detach cone AT the release,
            # ``(acc - g) ∥ u`` with ``u`` the take-off direction (the cup axis
            # the release tilt is pinned to, ``unified_cycle._throw_tilt_for``),
            # rank 2 as in the post-release cone below.  So the cup's specific
            # force is along its own axis — the ball pressed straight into the
            # cup — but its SIZE is free, held at or above the contact floor by
            # ``release_seated`` in the inequality block: the launch keeps its
            # acceleration up to the release instead of ramping it to -g over
            # the last knot.  The brake seed the next window starts from differs
            # from this acceleration by a multiple of ``u`` alone
            # (``unified_cycle.release_brake_accel_mm_s2``), so the step is a
            # SLIDER step: the platform's acceleration stays continuous.
            eq_marks.append(('release_step', len(rows)))
            for a in range(3):
                rows.append(_axis_row(n, a, Ap[n])); rhs.append(throw_pos[a] - cp[n, a])
                rows.append(_axis_row(n, a, Av[n])); rhs.append(v_takeoff[a] - cv[n, a])
            speed = float(np.linalg.norm(v_takeoff))
            if not speed > 0.0:
                raise CupCycleInfeasible(
                    "this throw has no take-off speed, so a release step has no "
                    "direction to step along.", reason='RELEASE_STEP')
            for u in _perpendicular_basis(v_takeoff / speed):
                row = np.zeros(nvar)
                b = 0.0
                for a in range(3):
                    row[a * n:(a + 1) * n] = u[a] * Aa[n]
                    b -= u[a] * (ca[n, a] - GRAVITY[a])
                rows.append(row); rhs.append(b)
        eq_marks.append(('pre_release_hold', len(rows)))
        if pre_hold_knots > 0:
            # THE LAUNCH LINE, held over the last N knots before the release
            # (the pre-release block above says why and checks the rank).  Two
            # rows per knot on the velocity maps — the post-release hold's rows
            # with the launch slope in place of the seed's.
            if not float(v_takeoff[2]) > 0.0:
                raise CupCycleInfeasible(
                    "this throw does not go upward (take-off vertical speed "
                    "%.3f m/s), so there is no launch line for the platform "
                    "to hold the cup on before it." % float(v_takeoff[2]),
                    reason='HOLD_WINDOW')
            pre_kappa = v_takeoff[:2] / float(v_takeoff[2])
            for k in range(n - pre_hold_knots, n):
                for a in range(2):
                    row = np.zeros(nvar)
                    row[a * n:(a + 1) * n] = Av[k]
                    row[2 * n:3 * n] = -pre_kappa[a] * Av[k]
                    rows.append(row)
                    rhs.append(-(cv[k, a] - pre_kappa[a] * cv[k, 2]))
    else:
        # Terminal REST. The three rows per axis are the same three rows in the
        # same order — position, velocity, acceleration — so a caller reading
        # ``Aeq`` by index sees one shape, not two. ``acc == 0`` (not ``g``) is
        # the point: at rest the cup is HELD, and the ball, if any, stays seated.
        v_takeoff = np.zeros(3)
        settle = _as_site(settle_site, 'settle_site')
        _gate_settle_site(settle, cfg)
        # With the axis held the lateral channel is slaved to the axial one, so
        # the lateral terminal rows are LINEAR COMBINATIONS of these z rows and
        # the slaving rows — writing them too makes Aeq rank-deficient and
        # ``np.linalg.solve`` on the KKT meaningless. They are dropped and the
        # one thing they said — that the settle site is where the held line
        # reaches rest z — is checked analytically instead.
        axes = (2,) if axis is not None else (0, 1, 2)
        if axis is not None:
            want = catch_pos[:2] + kappa * (settle[2] - catch_pos[2])
            off = settle[:2] - want
            if float(np.max(np.abs(off))) > HELD_AXIS_SEED_TOL[0]:
                raise CupCycleInfeasible(
                    "the platform can't leave this catch cleanly: the planned "
                    "rest position (%.1f, %.1f) mm is (%.3f, %.3f) mm off the "
                    "line the cup has to travel along as it leaves this catch. "
                    "Rest at (%.1f, %.1f) mm instead."
                    % (1e3 * settle[0], 1e3 * settle[1], 1e3 * off[0],
                       1e3 * off[1], 1e3 * want[0], 1e3 * want[1]),
                    reason='CATCH_AXIS')
        eq_marks.append(('rest', len(rows), tuple(axes)))
        for a in axes:
            rows.append(_axis_row(n, a, Ap[n])); rhs.append(settle[a] - cp[n, a])
            rows.append(_axis_row(n, a, Av[n])); rhs.append(0.0 - cv[n, a])
            rows.append(_axis_row(n, a, Aa[n])); rhs.append(0.0 - ca[n, a])

    if hold_kappa is not None:
        eq_marks.append(('hold_velocity', len(rows)))
        # THE HELD PLATFORM, stated once — and it REPLACES the detach cone below
        # rather than joining it.  The two are competing answers to "don't shove
        # the ball sideways on its way out": the cone keeps the cup's SPECIFIC
        # FORCE axial (``acc == g + λ·axis``), which on a tilted cup it buys by
        # translating the platform — ``pose_acc_xy = −acc_z·axis_xy = 9810·sin
        # 4.006° = 686 mm/s²``, i.e. exactly the +17.2 / +34.3 mm/s measured at
        # the first two knots after the 2026-09-27 hop's release.  The hold keeps
        # the PLATFORM still instead and leaves the ball the lateral component of
        # gravity down the tilted cup (0.686 m/s² for ~30 ms of contact, and the
        # ball is on its way out).  They are also algebraically incompatible: a
        # frozen platform accelerates the cup along its axis, and forcing
        # ``acc − g ∥ axis`` there needs ``λ = g/(axis_z − 1) = −4004 m/s²``.  So
        # the rows cannot both be written — 4 rows on the 3 jerk variables at knot
        # 1 is rank-deficient, and ``np.linalg.solve`` on that KKT is meaningless.
        for k in range(1, hold_knots + 1):
            for a in range(2):
                row = np.zeros(nvar)
                row[a * n:(a + 1) * n] = Av[k]
                row[2 * n:3 * n] = -hold_kappa[a] * Av[k]
                rows.append(row)
                rhs.append(-(cv[k, a] - hold_kappa[a] * cv[k, 2]))
    elif state0.post_release:
        eq_marks.append(('post_release_acc', len(rows)))
        if _is_level(state0.detach_axis):
            for i in range(1, n_detach + 1):     # level: acc_xy == 0
                for a in range(2):
                    rows.append(_axis_row(n, a, Aa[i]))
                    rhs.append(0.0 - ca[i, a])
        else:
            u1, u2 = _perpendicular_basis(state0.detach_axis)
            for i in range(1, n_detach + 1):     # tilted: (acc − g) ∥ axis, rank 2
                for u in (u1, u2):
                    row = np.zeros(nvar)
                    b = 0.0
                    for a in range(3):
                        row[a * n:(a + 1) * n] = u[a] * Aa[i]
                        b -= u[a] * (ca[i, a] - GRAVITY[a])
                    rows.append(row); rhs.append(b)

    if catch is not None:
        # Held axis: the lateral touch-down rows are implied by the z row and the
        # slaving rows (the whole trajectory lies on the line THROUGH the
        # touch-down, so pinning its height pins its xy), and writing them too
        # would be rank-deficient — the same reason as the terminal block above.
        eq_marks.append(('catch_position', len(rows),
                         (2,) if axis is not None else (0, 1, 2)))
        for a in ((2,) if axis is not None else (0, 1, 2)):
            rows.append(_axis_row(n, a, r_ptd))
            rhs.append(catch_pos[a] - c_ptd[a])

    if axis is not None:
        # THE HELD LINE, stated once: the lateral jerk IS the axial jerk's
        # projection, ``j_xy[k] = kappa·j_z[k]`` at every knot. From a seed on
        # the line (checked above) that is exactly the line
        # ``xy = site_xy + kappa·(z − site_z)`` at every knot and every
        # instant between them, because all three lateral derivatives are then
        # kappa x the axial ones. Written on the JERK variables rather than as
        # per-knot position rows because those rows collide with the terminal
        # and touch-down equalities (same quantity, twice) while these two
        # nonzeros per row cannot: no other row touches a lateral jerk alone.
        #
        # THE HELD SPAN.  With no throw the line is held over every knot (the
        # catch, then the rest up the axis).  With one it is held over the jerk
        # knots ``held_from_k .. k_td`` — the last of them drives the interval
        # that CONTAINS the touch-down, so the touch-down instant is still on
        # the line and its lateral rows stay implied — and the lateral channel
        # is free afterwards to reach the launch line, whose three release rows
        # per axis the throw branch above writes in full.
        #
        # THE CAPTURE MOVE (I-CATCH-6; ``capture_k`` = ``k_h`` > 0 only for an
        # off-line seed of a capture-enabled LANDING, see ``_capture_gate``).
        # Three rows per lateral axis AT ``k_h`` put the cup ON the refined
        # line there in position, velocity and acceleration — the line residual
        # ``e = (xy − site_xy) − κ·(z − site_z)`` and its two derivatives are
        # zero — and the slaving rows above then hold it from ``k_h`` on
        # (``held_knots`` starts at ``k_h``).  The post-release-hold rows'
        # pattern (lateral map minus κ times the axial one) with a position row
        # added.  They touch lateral jerks ``0 .. k_h−1`` only, which the
        # slaving rows do not, so ``k_h >= 3`` is the rank floor.
        #
        # ONE 40 Hz CYCLE AT THE SPLICE (the control-system walk-through the
        # repo requires for a planner change):
        # * Installed when this plan lands: the previous segment — a PRE-TILT
        #   REST re-sending its terminal knot (fresh-origin dispatch), or the
        #   installed catch itself (a live re-aim re-send).  Knot 0 here IS
        #   that commanded state at the origin / splice knot ``t + LEAD_S``
        #   (9 knots past the knot being emitted), never the measured pose:
        #   pos/vel/acc enter through ``Cp, Cv, Ca @ s0`` exactly, so there is
        #   no step at knot 0 in any derivative and
        #   ``trajectory_node._install_continuity_ok`` sees the same record.
        # * Knot 0 -> 1 (the first 25 ms): the only new thing is the lateral
        #   jerk ``j_e[0]`` — e.g. ≈ 52 m/s³ for 28.3 mm at ``k_h`` = 15
        #   (closed form, :func:`_capture_peak_jerk`) — so the platform's
        #   acceleration ramps 0 -> ``j·dt`` ≈ 1.3 m/s² over that span and its
        #   velocity starts at exactly the commanded value (0 from a rest).
        #   Jerk steps at a knot are what every piecewise-constant-jerk plan
        #   does; velocity feedforward (the emitter's Hermite tangents) and
        #   acceleration are continuous.  A mid-capture re-aim re-plans from
        #   the installed plan's own triple at the splice knot, so the same
        #   holds with a moving seed.
        # * Knots 1 .. k_h−1: the platform translates at the held attitude (the
        #   stroke runs its own axial profile at the same time — the lateral
        #   cup motion is ``e`` plus κ times the stroke, and only ``e`` is
        #   platform), boxed at ``max_jerk_xy`` on ``j_e`` (box block below) and
        #   judged on the realised legs by ``validate_cycle``.
        # * Knot ``k_h`` (the contact window opens): ``e = ė = ë = 0`` exactly,
        #   so platform velocity AND acceleration arrive at zero — no velocity
        #   or acceleration step, only the jerk drops to the slaved value — and
        #   from here the plan is today's held catch: stationary platform, the
        #   hand stroke along the axis, touch-down and rest tail unchanged.
        if capture_k:
            eq_marks.append(('capture', len(rows)))
            r_site = np.asarray(catch.site, dtype=float).reshape(3)
            for M, c, site_term in ((Ap, cp, True), (Av, cv, False),
                                    (Aa, ca, False)):
                for a in range(2):
                    row = np.zeros(nvar)
                    row[a * n:(a + 1) * n] = M[capture_k]
                    row[2 * n:3 * n] = -kappa[a] * M[capture_k]
                    resid = c[capture_k, a] - kappa[a] * c[capture_k, 2]
                    if site_term:
                        resid -= r_site[a] - kappa[a] * r_site[2]
                    rows.append(row); rhs.append(-resid)
        eq_marks.append(('axis_slaving', len(rows)))
        for k in held_knots:
            for a in range(2):
                row = np.zeros(nvar)
                row[a * n + k] = 1.0
                row[2 * n + k] = -kappa[a]
                rows.append(row); rhs.append(0.0)

    eq_marks.append(('level_end', len(rows)))
    Aeq = np.array(rows)
    beq = np.array(rhs)
    scale = np.linalg.norm(Aeq, axis=1)      # 2-norm row scaling; x unchanged
    Aeq = Aeq / scale[:, None]
    beq = beq / scale

    # ---- inequalities: jerk boxes, workspace boxes, catch runway -----------
    # Column order is preserved from the Phase 0 reference implementation (all
    # upper sides, then all lower sides, then the one-sided runway) because the
    # G-I most-violated selection breaks ties by index.
    box_rows, box_const, box_lo, box_hi = [], [], [], []
    # Bookkeeping for the `pose` planner only: which box rows are the cup's
    # z JERK ('jz') and z POSITION ('pz') — the rows a free platform z moves
    # onto the SLIDER.  Numerically inert; nothing below reads it unless
    # ``pose`` is given.
    box_tags = []
    jerk_xy = float(_cfg(cfg, 'max_jerk_xy'))
    jerk_z = float(_cfg(cfg, 'max_jerk_z'))
    # The xy jerk box bounds PLATFORM translation (300 m/s³ against the z
    # channel's 6000, because lateral cup motion is the legs and vertical cup
    # motion is the slider). On a held axis the lateral motion is not the legs:
    # it is the stroke seen through the tilt, and it is already bounded by the z
    # box through kappa (|j_xy| = kappa·|j_z| <= 0.213 x 6000 at the 12°
    # ceiling). Left in place it would bound the STROKE instead, capping the
    # axial jerk at 300/kappa = 1411 m/s³ — 4.25x under the slider's own budget
    # — with a number that describes a channel this window does not use.
    #
    # MEASURED (2026-09-23): at the R4 operating point (t_land 1.0 s, 4.5 m/s
    # arrival, 1.3 s window) the box does NOT bind, so this is a correctness
    # statement about which channel owns the bound rather than a refusal being
    # avoided; a shorter dive or a faster arrival is where it would start to.
    #
    # The box is dropped on the HELD SPAN only (every knot for a held LANDING,
    # the same columns in the same order as before the span existed): after the
    # touch-down of a catch that carries a throw the lateral channel is the
    # platform's again, and it is boxed like any other window's.
    #
    # On a CAPTURE span (knots ``0 .. k_h−1`` of a capture move) the box is on
    # the platform's translation jerk ``j_e = j_xy − κ·j_z`` rather than on the
    # cup's ``j_xy``: the stroke runs along the held axis there as everywhere
    # in a held window, its lateral projection ``κ·j_z`` is not the legs, and
    # boxing ``j_xy`` would again cap the STROKE at ``(300 − |j_e|)/κ`` — the
    # mis-attribution the paragraph above removed from the held span.  Same
    # columns, same order; only the row's ``−κ`` entry is new.
    #
    # In the TILTED FRAME (``lam``, a ``fixed_tilt`` LANDING: no held span, no
    # capture span) the same reasoning covers every knot: the box is on the
    # Platform's lateral jerk ``j_xy − lam·j_z`` (decompose's centroid), so it
    # bounds what the Legs see rather than capping the stroke through its
    # lateral projection.  Same columns, same order; only the ``−lam`` entry.
    for a in (0, 1, 2):
        lim = jerk_z if a == 2 else jerk_xy
        for k in range(n):
            if a < 2 and k in held_knots:
                continue
            row = np.zeros(nvar)
            row[a * n + k] = 1.0
            if a < 2 and k < capture_k:
                row[2 * n + k] = -kappa[a]
            elif a < 2 and lam is not None:
                row[2 * n + k] = -lam[a]
            box_rows.append(row); box_const.append(0.0)
            box_lo.append(-lim); box_hi.append(lim)
            box_tags.append(('jz', k) if a == 2 else None)
    xy_box = float(_cfg(cfg, 'workspace_xy_m'))
    z_min = float(_cfg(cfg, 'z_min_m'))
    z_max = float(_cfg(cfg, 'z_max_m'))
    # Knot 0 is the caller's ``pos0`` — a constant, not a variable, so bounding
    # it can only be vacuous or unsatisfiable. The sim planner writes the
    # constraint anyway (CasADi folds it away); here it is skipped, which is the
    # one structural difference and is invisible for any pos0 inside the box.
    #
    # ...but NOT invisible for a pos0 OUTSIDE it: with knot 0 unbounded and knot
    # 1 bounded, the box demands the cup be back inside one dt after a start it
    # was never asked to be inside, and the QP obeys by slamming. So a
    # REST-TERMINAL window's z box is the configured one widened to contain its
    # own seed — unchanged, float for float, whenever the seed is inside it, and
    # untouched for a release-terminal window (see `_seed_relaxed_z_box` on why
    # the scope is the terminal condition).
    z_lo, z_hi = ((z_min, z_max) if throw is not None
                  else _seed_relaxed_z_box(state0, z_min, z_max))
    for k in range(1, n + 1):
        for a in range(3):
            lo, hi = (z_lo, z_hi) if a == 2 else (-xy_box, xy_box)
            box_rows.append(_axis_row(n, a, Ap[k]))
            box_const.append(cp[k, a])
            box_lo.append(lo); box_hi.append(hi)
            box_tags.append(('pz', k) if a == 2 else None)
    BR = np.array(box_rows)
    BC = np.array(box_const)
    BLO = np.array(box_lo)
    BHI = np.array(box_hi)
    cols = [-BR.T, BR.T]
    rhss = [BC - BHI, BLO - BC]
    ineq_names = ['box_upper', 'box_lower']     # parallel to cols; labels only
    # One tag per COLUMN of the final C, in hstack order: (kind, knot, sign of
    # the row's z coefficient) for the z rows the pose planner moves onto the
    # slider, None for every other column.  Upper sides are ``-BR``, lower ``+BR``.
    col_tags = ([(t[0], t[1], -1.0) if t else None for t in box_tags]
                + [(t[0], t[1], 1.0) if t else None for t in box_tags])

    if catch is not None and _cfg(cfg, 'catch_runway_enabled'):
        floor_m, need_m = catch_runway_requirement(catch_vel, cfg)
        # The exact analytic gate: the catch-position equality pins the cup's
        # touch-down height to catch_pos[2], so the runway there is decided by
        # the REQUEST, not by the solver. Refuse with numbers rather than as a
        # dual-unbounded step 200 iterations deep.
        headroom = float(catch_pos[2]) - floor_m
        if headroom < need_m - 1e-12:
            raise CupCycleInfeasible(
                "catch runway: touch-down at z=%.4f m leaves %.1f mm above "
                "the hand's lowest position z=%.4f m, but %.1f mm is needed "
                "to decelerate %.3f m/s at %.1f m/s^2 (incl. %.1f mm margin)"
                % (catch_pos[2], headroom * 1e3, floor_m, need_m * 1e3,
                   abs(z_ratio * catch_vel[2]),
                   float(_cfg(cfg, 'catch_runway_decel_mps2')),
                   float(_cfg(cfg, 'catch_runway_margin_m')) * 1e3),
                reason='CATCH_RUNWAY')
        # The shaping half: the same bound on the catch KNOT's height, which is
        # a free variable — EXCEPT at k_td == 0, where that knot IS the caller's
        # ``pos0``. ``Ap[0]`` is identically zero, so the row is a constant that
        # can only be vacuous or unsatisfiable, exactly as for the workspace box
        # skipped at k = 0 above (and it would additionally divide by a zero
        # column norm in the scaling below). The analytic gate just above already
        # covers the requirement there exactly, because the catch-position
        # equality has pinned that height anyway. The detach gate above already
        # refuses every ``k_td == 0`` for any ``n_detach >= 0``, so this is a
        # structural guard on the assembly rather than a reachable branch — it is
        # what keeps the column scaling below safe if that gate is ever relaxed.
        if k_td > 0:
            cols.append(_axis_row(n, 2, Ap[k_td])[:, None])
            rhss.append(np.array([floor_m + need_m - cp[k_td, 2]]))
            col_tags.append(('rw', k_td, 1.0))
            ineq_names.append('runway')

    # ---- the z position FLOOR and CEILING between knots (I-PLAN-15) --------
    # See `Z_BOX_SAMPLES_PER_KNOT`.  Its OWN block, after the runway row and
    # BEFORE the optional acc boxes / contact floor, so it is always present
    # when those are toggled (their "not one column index moves" contract is
    # unchanged); the shape change is carried by the warm-start key's
    # ``C.shape[1]``.  Tagged 'pzm' so the `pose` planner moves the rows onto
    # the SLIDER exactly as it moves the knot rows.
    #
    # THE BOUND IS THE GATE'S FLOOR, NOT THE BOX'S.  The knots keep the box floor
    # (stroke bottom + the 2 mm inset, which is margin).  A quarter-span sample is
    # held at or above the STROKE bottom (``catch_runway_z_floor_m``, the cup z of
    # ``feasibility.HAND_STROKE_MIN_REV``) plus the most the continuum can sag
    # between two samples at the hand's acceleration cap, ``a·(dt/m)²/8`` (0.62 mm
    # = 0.019 rev at 3900 rev/s²; 0.72 mm = 0.022 rev at the 4500 cap of
    # 2026-11-01), never above the knot floor itself.  So a plan
    # that passes HAND_LIMIT_ACC cannot pass under the gate's 0.0 floor, and the
    # rows are slack (bit-identical solution: the active-set solver only adds a
    # violated row) on every plan whose quarter samples already clear that
    # level — i.e. every plan the gate accepted before, bar the ones within
    # 0.019 rev of refusal.  Bounding the samples at the BOX floor instead binds
    # on most carries (the oval rung-1 cone pins all moved, measured 2026-11-01)
    # for no refusal avoided.
    #
    # THE CEILING, MIRRORED: present and tested, OFF by default since 2026-11-02.
    # It holds a quarter-span sample at or below the STROKE top
    # (``stroke_z_top_m``, the prime) minus the same sag, never below the knot
    # ceiling.  It cost ~2.2 ms of the 50 ms pose budget (pose core 47.75 ms
    # with it, 45.59 ms floor-only) and no swept or flown cell's top reversal
    # comes near it (0.02-0.13 rev above the ceiling knots, every cell >= 0.17
    # rev under the prime).  Without it the 10 mm knot inset covers the
    # between-knot overshoot up to 3930 rev/s^2, and a plan past it is REFUSED
    # HAND_STROKE by the gate (safe).  Turn it on by passing ``stroke_z_top_m``;
    # None = no ceiling rows.
    m_span = int(Z_BOX_SAMPLES_PER_KNOT)
    if m_span > 1 and n > 1:
        stroke_floor = _cfg(cfg, 'catch_runway_z_floor_m')
        stroke_floor = z_min if stroke_floor is None else float(stroke_floor)
        sag_m = HAND_MAX_DECEL_MPS2 * (dt / m_span) ** 2 / 8.0
        span_lo = min(z_lo, stroke_floor + sag_m)
        ZR, ZC, ztags = _z_span_rows(n, dt, m_span, Ap, Av, Aa, cp, cv, ca)
        cols.append(ZR.T)
        rhss.append(span_lo - ZC)
        col_tags.extend([('pzm', k, 1.0, tau) for k, tau in ztags])
        ineq_names.append('z_span_lower')
        # The ceiling rows (opt-in): ``z(tau) <= span_hi`` written
        # ``-z >= -span_hi``, after the floor rows so no floor column moves.
        stroke_top = _cfg(cfg, 'stroke_z_top_m')
        if stroke_top is not None:
            span_hi = max(z_hi, float(stroke_top) - sag_m)
            cols.append(-ZR.T)
            rhss.append(ZC - span_hi)
            col_tags.extend([('pzm', k, -1.0, tau) for k, tau in ztags])
            ineq_names.append('z_span_upper')

    # ---- optional acceleration boxes (default OFF; see CupCycleConfig) ------
    # Appended as their OWN block after every pre-existing column so that with the
    # boxes off not one column index moves — which is what makes the T-U1/T-U2
    # parity fixtures bit-identical, and what keeps a warm start's active-set
    # indices meaning the same constraint (the same discipline the runway row
    # follows). With them on the shape changes, and ``plan_window``'s warm-start
    # key already carries ``C.shape[1]``, so a stale set cannot be misapplied.
    acc_z = _cfg(cfg, 'max_acc_z')
    acc_xy = _cfg(cfg, 'max_acc_xy')
    if acc_z is not None or acc_xy is not None:
        g_z = abs(float(GRAVITY[2]))
        if acc_z is not None and float(acc_z) < g_z:
            raise CupCycleInfeasible(
                "max_acc_z %.3f m/s^2 is below |g| = %.3f: the release equality "
                "pins the cup's acceleration to g exactly, so no trajectory can "
                "satisfy both. Raise the box or drop it."
                % (float(acc_z), g_z), reason='ACC_BOX')
        arows, aconst, alo, ahi = [], [], [], []
        for k in range(1, n + 1):
            for a in range(3):
                lim = acc_z if a == 2 else acc_xy
                if lim is None:
                    continue
                if a < 2 and lam is not None:
                    # Tilted frame: the lateral box is on the PLATFORM's
                    # acceleration ``a_xy - lam·a_z`` (the objective's
                    # channel), not on the cup's.
                    arows.append(_axis_row(n, a, Aa[k])
                                 - float(lam[a]) * _axis_row(n, 2, Aa[k]))
                    aconst.append(ca[k, a] - float(lam[a]) * ca[k, 2])
                else:
                    arows.append(_axis_row(n, a, Aa[k]))
                    aconst.append(ca[k, a])
                alo.append(-float(lim))
                ahi.append(float(lim))
        AR = np.array(arows)
        AC = np.array(aconst)
        cols.extend([-AR.T, AR.T])
        rhss.extend([AC - np.array(ahi), np.array(alo) - AC])
        col_tags.extend([None] * (2 * AR.shape[0]))
        ineq_names.extend(['acc_upper', 'acc_lower'])

    # ---- C-CUP-2: the dive floor over the contact window --------------------
    # Its OWN block, after every pre-existing column (the discipline the runway
    # row and the optional acc boxes follow), so with no contact window not one
    # column index moves — the parity fixtures stay bit-identical and a warm
    # start's active-set indices keep meaning the same constraint.  With a window
    # the shape changes, and ``plan_window``'s warm-start key carries
    # ``C.shape[1]``, so a stale set cannot be misapplied.
    k_contact = (contact_window(n, dt, has_throw=throw is not None,
                                catch_t_s=(None if catch is None
                                           else float(catch.t_s)),
                                holds_ball_at_start=bool(holds_ball_at_start))
                 if _cfg(cfg, 'contact_floor_enabled') else None)
    if k_contact is not None:
        a_floor = -CONTACT_ACC_FLOOR_G * abs(float(GRAVITY[2]))
        k0, k1 = k_contact
        # Knot 0 is the caller's ``state0.acc`` — a constant, not a variable, so a
        # row there is vacuous or unsatisfiable exactly as the workspace box is
        # (``Aa[0]`` is identically zero, and it would divide by a zero column
        # norm in the scaling below).  Check it analytically and refuse with the
        # numbers, rather than as a dual-unbounded step 200 iterations deep.
        if k0 == 0 and float(state0.acc[2]) < a_floor - 1e-9:
            raise CupCycleInfeasible(
                "the cup is already dropping away from the ball it's holding "
                "at the start of this window: its vertical acceleration is "
                "%.2f m/s^2, below the %.2f m/s^2 floor (%.2f g) the ball "
                "needs to stay seated. This usually happens when a window "
                "starts right after a throw, before the cup has caught up. "
                "Start this window from a rest instead."
                % (float(state0.acc[2]), a_floor, -CONTACT_ACC_FLOOR_G),
                reason='CUP_CONTACT_ACC')
        ks = np.arange(max(k0, 1), k1 + 1)
        if ks.size:
            CR = np.stack([_axis_row(n, 2, Aa[k]) for k in ks], axis=1)
            cols.append(CR)
            col_tags.extend([None] * CR.shape[1])
            ineq_names.append('contact_floor')
            # + the slack (see CONTACT_ACC_QP_SLACK_MPS2): the gate re-measures
            # this bound on the REALISED plan, and a row at the bare floor lands
            # the solver exactly on it.
            rhss.append((a_floor + CONTACT_ACC_QP_SLACK_MPS2) - ca[ks, 2])

    # ---- C-HAND-5: the ball is still SEATED at a stepped release -----------
    # With ``release_acc_step`` the release knot's vertical acceleration is free
    # (the ``acc == g`` row above is not written), and this one row is what
    # still says the ball is in the cup at that instant: the contact floor's own
    # bound (``CONTACT_ACC_FLOOR_G``, plus the same QP slack), at knot ``n``.
    # It is its own block rather than an extension of the contact window because
    # the GATE's contact window must keep closing at ``n - 1``: on a joined plan
    # the release knot's right-hand acceleration is the brake, far below the
    # floor, and the ball has left by then.  Its own block, last before the pose
    # blocks, so with the flag off not one column index moves.
    if throw is not None and bool(_cfg(cfg, 'release_acc_step')):
        a_floor = -CONTACT_ACC_FLOOR_G * abs(float(GRAVITY[2]))
        cols.append(_axis_row(n, 2, Aa[n]).reshape(-1, 1))
        col_tags.append(None)
        ineq_names.append('release_seated')
        rhss.append(np.array([(a_floor + CONTACT_ACC_QP_SLACK_MPS2)
                              - ca[n, 2]]))

    # ---- the `pose` planner's blocks, after every level column ------------
    n_dz, dz0, ring = 0, None, None
    if pose is not None:
        H, f, Aeq, beq, cols, rhss, n_dz, dz0, ring = _pose_augment(
            pose, n, dt, H, f, Aeq, beq, cols, rhss, col_tags,
            Ap, Av, Aa, Cp, Cv, Ca, cp, cv, ca, throw, catch, k_td,
            holds_ball_at_start=bool(holds_ball_at_start), axis=axis,
            capture_k=int(capture_k), ineq_names=ineq_names)

    ineq_widths = tuple(int(c.shape[1]) for c in cols)
    C = np.hstack(cols)
    bc = np.concatenate(rhss)
    cscale = np.linalg.norm(C, axis=0)       # unit columns: violations compare
    C = C / cscale
    bc = bc / cscale

    return _Program(H=H, f=f, Aeq=Aeq, beq=beq, C=C, bc=bc, n_steps=n,
                    catch_k=k_td, takeoff_vel=v_takeoff,
                    contact_knots=k_contact, capture_k=int(capture_k),
                    capture_site=(None if not capture_k else
                                  np.asarray(catch.site, float).reshape(3)),
                    capture_kappa=(None if not capture_k else kappa),
                    n_dz=int(n_dz), dz0=dz0,
                    ring_R=(None if ring is None else ring[0]),
                    ring_c=(None if ring is None else ring[1]),
                    ring_names=(() if ring is None else ring[2]),
                    eq_marks=tuple(eq_marks), ineq_names=tuple(ineq_names),
                    ineq_widths=ineq_widths, held_knots=held_knots)


def _axes_from_tilts(tilts: np.ndarray) -> np.ndarray:
    """``(m, 2)`` ``(rx, ry)`` → ``(m, 3)`` cup up-axes, vectorised.

    ``rotvec_to_rot_matrix([rx, ry, 0]) @ e_z`` in closed form: Rodrigues with
    ``k · e_z = 0`` gives ``(ry·sinc θ, −rx·sinc θ, cos θ)``, ``θ = |(rx, ry)|``
    — the same vector ``tilt_geometry.cup_axis`` returns (to ~1e-16), without a
    Python call per knot (the pose planner samples the series five times per
    knot for its derivatives).
    """
    t = np.asarray(tilts, dtype=float).reshape(-1, 2)
    th = np.hypot(t[:, 0], t[:, 1])
    safe = np.where(th > 1e-12, th, 1.0)
    sinc = np.where(th > 1e-12, np.sin(th) / safe, 1.0)
    return np.stack([t[:, 1] * sinc, -t[:, 0] * sinc, np.cos(th)], axis=1)


def _rots_from_tilts(tilts: np.ndarray) -> np.ndarray:
    """``(m, 2)`` → ``(m, 3, 3)`` rotation matrices for the rotation vectors
    ``(rx, ry, 0)``: Rodrigues ``R = cos θ·I + sin θ·[k]× + (1 − cos θ)·k kᵀ``,
    vectorised — the same matrices ``ik_solver.rotvec_to_rot_matrix`` returns
    per knot (to ~1e-16; ``tests/motion/test_pose_planner.py`` pins it), without
    a Python call per loaded knot.  The cone rows need all three cup-frame axes.
    """
    t = np.asarray(tilts, dtype=float).reshape(-1, 2)
    th = np.hypot(t[:, 0], t[:, 1])
    safe = np.where(th > 1e-12, th, 1.0)
    kx = np.where(th > 1e-12, t[:, 0] / safe, 0.0)
    ky = np.where(th > 1e-12, t[:, 1] / safe, 0.0)
    c, s = np.cos(th), np.sin(th)
    one_c = 1.0 - c
    R = np.zeros((t.shape[0], 3, 3))
    R[:, 0, 0] = c + one_c * kx * kx
    R[:, 0, 1] = one_c * kx * ky
    R[:, 0, 2] = s * ky
    R[:, 1, 0] = one_c * kx * ky
    R[:, 1, 1] = c + one_c * ky * ky
    R[:, 1, 2] = -s * kx
    R[:, 2, 0] = -s * ky
    R[:, 2, 1] = s * kx
    R[:, 2, 2] = c
    return R


def _slider_rewrite(cols, rhss, col_tags, n: int, cp_dz, cv_dz, ca_dz,
                    margin: float) -> None:
    """Move the tagged z rows of the level blocks onto the SLIDER ``cup_z − dz``
    (``_pose_augment`` block 4), in place: each block gains ``n`` dz rows, the
    negated cup-z coefficients on its tagged columns and zeros elsewhere; a
    ``pz`` / ``rw`` rhs gains ``s·dz_k``, a ``pzm`` (between-knot, I-PLAN-15)
    rhs the dz constant at the same ``tau`` into span ``k`` as its cup-z cubic,
    and every stroke-top side (``pz`` / ``pzm``, ``s < 0``) then ``margin``.
    Per block, not per column: each element gets the per-column form's IEEE
    expressions in the same order, so the result is bit-identical to it
    (pinned by ``tests/motion/test_cup_cycle.py``)."""
    j = 0
    for blk_i, (blk, rb) in enumerate(zip(cols, rhss)):
        w = blk.shape[1]
        tags = col_tags[j:j + w]
        j += w
        ext = np.zeros((n, w))
        on = [jj for jj, t in enumerate(tags) if t is not None]
        if on:
            ext[:, on] = -blk[2 * n:3 * n, on]
            kn = [jj for jj in on if tags[jj][0] in ('pz', 'rw')]
            if kn:
                rb[kn] += (np.array([tags[jj][2] for jj in kn])
                           * cp_dz[[tags[jj][1] for jj in kn]])
            sp = [jj for jj in on if tags[jj][0] == 'pzm']
            if sp:
                k_ = [tags[jj][1] for jj in sp]
                tau = np.array([tags[jj][3] for jj in sp])
                half = np.array([0.5 * tags[jj][3] * tags[jj][3] for jj in sp])
                rb[sp] += (np.array([tags[jj][2] for jj in sp])
                           * (cp_dz[k_] + tau * cv_dz[k_] + half * ca_dz[k_]))
            top = [jj for jj in on
                   if tags[jj][0] in ('pz', 'pzm') and tags[jj][2] < 0.0]
            if top:
                rb[top] += margin
        cols[blk_i] = np.vstack([blk, ext])


# ---------------------------------------------------------------------------
# I-PLAN-16: the carry ZVD rows (carry-ring-zvd P1, FEAT-32)
# ---------------------------------------------------------------------------
#
# The legs carry no acceleration feedforward, so the Platform follows its
# command through a lightly damped lateral mode.  Modelled per lateral axis
# and per mode as ``e'' + 2ζω e' + ω² e = a_cmd(t − τ)`` (e in mm: the
# Platform's excursion off its command), the state at the release knot is a
# fixed LINEAR functional of the window's commanded Platform acceleration —
# which, with the tilt prescribed, is affine in the cup jerk variables.  The
# rows below pin that state, and its derivative in ω, to zero.

#: Gauss-Legendre nodes per 25 ms span for the convolution (parity with the
#: gate's ``feasibility._CYCLE_SAMPLES_PER_KNOT`` = 4).  The integrand inside a
#: span is the cup's constant-jerk cubic times a smooth prescribed-tilt factor
#: times the mode kernel (≲ 1 rad of phase per span at 6 Hz), and the tilt
#: series' piece boundaries sit on knots, so 4 nodes (exact to degree 7) are at
#: the floating-point floor of the functional (``test_cup_zvd`` checks against
#: a 1 ms RK4 of the same ODE).
ZVD_NODES_PER_SPAN = 4
_GL_X, _GL_W = np.polynomial.legendre.leggauss(ZVD_NODES_PER_SPAN)
_ZVD_QTY = ("e", "e'", "de/dw", "de'/dw")


def zvd_modes(cfg: PoseConfig):
    """``[(axis, ω rad/s, ζ), ...]`` in ring-row order (x modes, then y)."""
    out = []
    for i in (0, 1):
        hz, ze = cfg.mode_hz[i], cfg.mode_zeta[i]
        hz = hz if isinstance(hz, tuple) else (hz,)
        ze = ze if isinstance(ze, tuple) else (ze,)
        for f_hz, z_ in zip(hz, ze):
            out.append((i, 2.0 * np.pi * float(f_hz), float(z_)))
    return out


def _mode_kernels(omega: float, zeta: float, s) -> np.ndarray:
    """``(4, m)``: the mode's impulse response ``h(s)``, its rate ``h'(s)`` and
    their EXACT derivatives in ω, at lags ``s`` (s).

    With ``μ = −ζ + i·√(1 − ζ²)`` the poles are ``ωμ`` and
    ``h = Im(e^{ωμs}) / (ω Im μ)``, ``h' = Im(μ e^{ωμs}) / Im μ``; the ω
    derivatives follow in closed form (``∂/∂ω e^{ωμs} = μ s e^{ωμs}``).
    Analytic rather than a central difference in ω: no step to choose, and
    the rows are the true first-order ZVD conditions.
    """
    s = np.asarray(s, dtype=float)
    mu = complex(-zeta, np.sqrt(1.0 - zeta * zeta))
    im = mu.imag
    E = np.exp(omega * mu * s)
    h = E.imag / (omega * im)
    hd = (mu * E).imag / im
    dh = (mu * s * E).imag / (omega * im) - E.imag / (omega * omega * im)
    dhd = (mu * mu * s * E).imag / im
    return np.stack([h, hd, dh, dhd])


def _mode_free_stack(omega: float, zeta: float, s) -> np.ndarray:
    """``(m, 4, 4)``: :func:`_mode_free` at each lag in ``s`` (vectorised)."""
    s = np.atleast_1d(np.asarray(s, dtype=float))
    h, hd, dh, dhd = _mode_kernels(omega, zeta, s)
    w2 = omega * omega
    p11 = hd + 2.0 * zeta * omega * h
    z = np.zeros_like(h)
    return np.stack([
        np.stack([p11, h, z, z], axis=-1),
        np.stack([-w2 * h, hd, z, z], axis=-1),
        np.stack([dhd + 2.0 * zeta * h + 2.0 * zeta * omega * dh, dh, p11, h],
                 axis=-1),
        np.stack([-2.0 * omega * h - w2 * dh, dhd, -w2 * h, hd], axis=-1)],
        axis=1)


def _mode_free(omega: float, zeta: float, s: float) -> np.ndarray:
    """``(4, 4)``: ``z(s) = Φ z(0)`` for ``z = (e, e', ∂e/∂ω, ∂e'/∂ω)`` with no
    input — the free response a seed's ring (``PoseSpec.mode0``) contributes."""
    return _mode_free_stack(omega, zeta, [float(s)])[0]


_SEED_NODES = 6
_SEED_X, _SEED_W = np.polynomial.legendre.leggauss(_SEED_NODES)


def platform_mode_state(plan, meta, k: int, pose_cfg=None) -> np.ndarray:
    """``(M, 4)`` mode state a window seeded at knot ``k`` of ``plan`` inherits
    as ``PoseSpec.mode0``: per mode of :func:`zvd_modes` the state
    ``(e, e', ∂e/∂ω, ∂e'/∂ω)`` of the modelled lateral ring driven by the
    REALISED Platform acceleration over knots ``0..k`` (the second derivative
    of the cubic Hermite the wire carries, ``plan.pose`` / ``plan.pose_vel``,
    piecewise linear per span), taken at the undelayed time ``k·dt``.  Because
    the mode sees the acceleration ``mode_delay_s`` late, that IS the state at
    window time ``τ`` that :class:`PoseSpec` documents for ``mode0`` (exact: the
    last ``τ`` of the head's acceleration is the new window's own).

    APPROXIMATION: the mode is assumed at rest at the plan's knot 0.  Exact for
    a rest start; for a head that itself began mid-ring (a spliced or chained
    head) the head's own seed ring is not folded in, so its free decay (6 Hz,
    ζ 0.17: ~e^-6.4 per second) is missed — P3's problem if a flown seam shows it.

    Vectorised: per-span moments by Gauss-Legendre, then
    ``x_k = Σ_j Φ((k-1-j)·dt) c_j`` with ``Φ`` the exact free response
    (semigroup), no per-knot Python loop.  ``pose_cfg`` defaults to the head's
    own (``meta.goals.pose_cfg``, else ``PoseConfig()``).
    """
    if pose_cfg is None:
        g = getattr(meta, 'goals', None)
        pose_cfg = g.pose_cfg if g is not None and g.pose_cfg is not None \
            else PoseConfig()
    k = int(k)
    modes = zvd_modes(pose_cfg)
    out = np.zeros((len(modes), 4))
    if k <= 0:
        return out
    dt = float(meta.dt)
    sn = (_SEED_X + 1.0) / 2.0            # span fraction at each node
    wn = _SEED_W / 2.0 * dt
    for j, (i, omega, zeta) in enumerate(modes):
        P = np.asarray(plan.pose[:k + 1, i], dtype=float)
        V = np.asarray(plan.pose_vel[:k + 1, i], dtype=float)
        P0, P1, V0, V1 = P[:-1], P[1:], V[:-1], V[1:]
        a0 = (-6 * P0 - 4 * dt * V0 + 6 * P1 - 2 * dt * V1) / dt ** 2
        a1 = (6 * P0 + 2 * dt * V0 - 6 * P1 + 4 * dt * V1) / dt ** 2
        Kn = _mode_kernels(omega, zeta, dt * (1.0 - sn)) * wn      # (4, nodes)
        # a(s) = a0 + (a1 - a0) s: moments of the kernel against 1 and s
        m0 = Kn.sum(axis=1)
        m1 = Kn @ sn
        c = a0[:, None] * (m0 - m1) + a1[:, None] * m1             # (k, 4)
        Phi = _mode_free_stack(omega, zeta, np.arange(k) * dt)     # (k, 4, 4)
        out[j] = np.einsum('jab,jb->a', Phi[::-1], c)
    return out


def _cubic_moment_rows(g, spow, n_sp: int, n: int, Ap, Av, Aa):
    """``g @ P`` for the cup's constant-jerk cubic sampled at the nodes, per
    weighting row of ``g`` (``(r, Q)``, Q = ``n_sp`` spans x
    :data:`ZVD_NODES_PER_SPAN` nodes; ``spow`` ``(4, n_sp, nodes)`` the node
    offsets into their span to the powers 0..3): returns
    ``(gA, gV, gP)``, each ``(r, n)``, the weighted sums of the acceleration,
    velocity and position rows ``Aa[k] + s·e_k``, ``Av[k] + Aa[k]·s + s²/2·e_k``,
    ``Ap[k] + Av[k]·s + Aa[k]·s²/2 + s³/6·e_k``.  Reduced to per-span moments
    of ``g`` first, so the cost is a few ``(r, n_sp) @ (n_sp, n)`` products
    instead of a ``(Q, n)`` matrix per quantity (measured: 4.3 -> <1 ms at 61
    knots, the pose budget's binding cell)."""
    m0, m1, m2, m3 = np.einsum('rkq,pkq->prk',
                               g.reshape(g.shape[0], n_sp, ZVD_NODES_PER_SPAN), spow)
    A_, V_, P_ = Aa[:n_sp], Av[:n_sp], Ap[:n_sp]
    gA = m0 @ A_
    gA[:, :n_sp] += m1
    gV = m0 @ V_ + m1 @ A_
    gV[:, :n_sp] += 0.5 * m2
    gP = m0 @ P_ + m1 @ V_ + 0.5 * m2 @ A_
    gP[:, :n_sp] += m3 / 6.0
    return gA, gV, gP


def _platform_acc_functional(i: int, Kw, n: int, nv: int, n_sp: int, kq, sq,
                             spow, a0, a1, a2, Ap, Av, Aa, cp, cv, ca, c_mm: float):
    """``(R (r, nv), c (r,))`` with ``R @ x + c = Σ_q Kw[:, q] · X_i''(u_q)``:
    the node-weighted sum of lateral axis ``i``'s COMPOSED Platform
    acceleration (mm/s²).  The second-derivative sibling of the leg-jerk
    block's ``M``: ``X_i'' = 1000 c_i'' − (1000 c_z'' a_i + 2000 c_z' a_i' +
    (1000 c_z − C) a_i'')`` with ``(a, a', a'')`` the prescribed axis's
    component and its rates at the node, the cup terms the exact constant-jerk
    cubic inside the span (the skid block's ``r_vtd`` pattern)."""
    R = np.zeros((Kw.shape[0], nv))
    r = Kw.shape[0]
    gA, gV, gP = _cubic_moment_rows(
        np.vstack([Kw, Kw * a0[None, :, i], Kw * a1[None, :, i], Kw * a2[None, :, i]]),
        spow, n_sp, n, Ap, Av, Aa)
    R[:, i * n:(i + 1) * n] = 1000.0 * gA[:r]
    R[:, 2 * n:3 * n] = -(1000.0 * gA[r:2 * r] + 2000.0 * gV[2 * r:3 * r]
                          + 1000.0 * gP[3 * r:])
    s2 = sq[:, None]
    cA = ca[kq]
    cV = cv[kq] + ca[kq] * s2
    cP = cp[kq] + cv[kq] * s2 + 0.5 * ca[kq] * s2 ** 2
    x0 = 1000.0 * cA[:, i] - (1000.0 * cA[:, 2] * a0[:, i]
                              + 2000.0 * cV[:, 2] * a1[:, i]
                              + (1000.0 * cP[:, 2] - c_mm) * a2[:, i])
    return R, Kw @ x0


def _zvd_rows(pose: PoseSpec, n: int, dt: float, nv: int, tl, Ap, Av, Aa,
              cp, cv, ca):
    """I-PLAN-16's rows: ``(R (4M, nv), c (4M,), names)`` with ``R @ x + c`` the
    modelled mode state ``(e mm, e' mm/s, ∂e/∂ω, ∂e'/∂ω)`` of each of the ``M``
    modes (:func:`zvd_modes`) at the release knot ``t_n = n·dt``.

    The state at ``t_n`` is the free response of ``mode0`` (the state at
    ``τ``) plus ``∫₀^{T'} K(T' − u) a(u) du`` with ``T' = t_n − τ``: the last
    ``τ`` of the window's acceleration has not reached the mode by the release
    (it is the next window's seed, P1b).  The integral runs span by span (the
    last one partial when ``τ`` is not a knot multiple) on
    :data:`ZVD_NODES_PER_SPAN` Gauss-Legendre nodes; ``tl`` is
    :func:`_pose_augment`'s checked tilt callable, differentiated with the
    leg-jerk block's own central differences (``h = 2e-4 s``; no node lies
    within ``h`` of a span end, so no difference straddles a tilt piece).
    Vectorised: no per-knot Python loop (the pose budget rule)."""
    pcfg = pose.cfg
    tau = float(pcfg.mode_delay_s)
    t_end = n * dt - tau
    if not t_end > 0.0:
        raise ValueError("the window (%.3f s) is not longer than the mode delay "
                         "(%.3f s)" % (n * dt, tau))
    n_sp = int(np.ceil(t_end / dt - 1e-9))
    k_sp = np.arange(n_sp)
    L = np.minimum(dt, t_end - k_sp * dt)
    kq = np.repeat(k_sp, ZVD_NODES_PER_SPAN)
    sq = (np.repeat(L, ZVD_NODES_PER_SPAN) * (np.tile(_GL_X, n_sp) + 1.0) / 2.0)
    wq = np.repeat(L, ZVD_NODES_PER_SPAN) * np.tile(_GL_W, n_sp) / 2.0
    uq = kq * dt + sq
    spow = sq.reshape(1, n_sp, ZVD_NODES_PER_SPAN) ** np.arange(4)[:, None, None]
    h = 2e-4
    q_n = uq.size
    ax3 = _axes_from_tilts(tl(np.concatenate([uq, uq + h, uq - h])))
    a0, ap, am = ax3[:q_n], ax3[q_n:2 * q_n], ax3[2 * q_n:]
    a1 = (ap - am) / (2.0 * h)
    a2 = (ap - 2.0 * a0 + am) / h ** 2
    c_mm = 1000.0 * float(pose.cup_tilt_center_z_m)
    modes = zvd_modes(pcfg)
    m0 = None
    if pose.mode0 is not None:
        m0 = np.asarray(pose.mode0, dtype=float)
        if m0.ndim != 2 or m0.shape[0] != len(modes) or m0.shape[1] not in (2, 4) \
                or not np.all(np.isfinite(m0)):
            raise ValueError("mode0 must be a finite (%d, 2|4) array (one row per "
                             "mode), got shape %s" % (len(modes), m0.shape))
        if m0.shape[1] == 2:
            m0 = np.hstack([m0, np.zeros((len(modes), 2))])
    R, c, names = [], [], []
    for j, (i, omega, zeta) in enumerate(modes):
        Kw = _mode_kernels(omega, zeta, t_end - uq) * wq[None, :]
        Rj, cj = _platform_acc_functional(i, Kw, n, nv, n_sp, kq, sq, spow,
                                          a0, a1, a2,
                                          Ap, Av, Aa, cp, cv, ca, c_mm)
        R.append(Rj)
        if m0 is not None:
            cj = cj + _mode_free(omega, zeta, t_end) @ m0[j]
        c.append(cj)
        names.extend("%s %.2f Hz mode %s" % (_AXIS[i], omega / (2.0 * np.pi), q)
                     for q in _ZVD_QTY)
    return np.vstack(R), np.concatenate(c), tuple(names)


def _pose_augment(pose: PoseSpec, n: int, dt: float, H, f, Aeq, beq, cols, rhss,
                  col_tags, Ap, Av, Aa, Cp, Cv, Ca, cp, cv, ca, throw, catch,
                  k_td: int, *, holds_ball_at_start: bool, axis, capture_k: int,
                  ineq_names=None):
    """Append the pose planner's blocks to an assembled level program.

    The level program's pieces arrive UNNORMALISED (``cols`` / ``rhss`` as
    :func:`_assemble` built them, ``Aeq`` / ``beq`` already row-scaled) and go
    back the same way; :func:`_assemble` normalises the columns once, after
    this.  The blocks, in EXECUTION order (plan two-ball-oval § 2.5, ticket
    11's formulation, re-measured through the production holds 2026-10-23; the
    skid rows added 2026-10-24 from the A/B sittings; the ring rows 2026-11-04,
    carry-ring-zvd P1):

    1. **The leg-jerk objective** ``w/n/1e6 · Σ_k |J0 · pose'''_k|²`` on the
       continuous jerk of the COMPOSED pose at every jerk knot ``k``:
       ``X''' = 1000·j_x − [1000·j_z·a_x + 3000·a_z·a_x' + 3000·v_z·a_x'' +
       arm·a_x''']`` (the lever ``arm = 1000·cup_z − C`` with
       ``decompose``'s own shift ``centroid_xy = cup_xy − arm·axis_xy``),
       ``Z''' = 1000·j_dz`` (the dz block, when assembled), the tilt channels'
       ``θ'''`` from the prescribed series; ``J0[:, :5]`` maps the five to leg
       rates.  Affine in the variables because the tilt is prescribed — a tilt
       VARIABLE would make the lever bilinear and the program non-convex.
       Leg VELOCITY is not in the objective, which is why a free z band spends
       it (measured: +57..+62 mm/s for the same peak jerk).
    2. **The dz block** (only with ``cfg.z_band_mm > 0``): see 5 below — it
       executes here, before the C-CUP-4 rows, so its equality rows sit right
       after the level ones.
    3. **C-CUP-4 rows** on every loaded knot ``catch + 1 .. n − 2``: the
       specific force ``s = a − g`` expressed in the PRESCRIBED cup frame
       (``R_kᵀ s``, ``R_k`` the knot's rotation) must satisfy the inscribed
       ``cone_sides``-gon ``u_i · s_xy <= s_z · tan θ · cos(π/m)`` and the
       world-z floor ``a_z + g >= floor_g · g``.  The CHECK (``feasibility.
       _cup_seating_check``, 45° / 0.30 g, judged from the stroke end) stays
       the authority on the REALISED plan; these rows are the shaper that
       keeps the realised residual ~18.6° on every measured cell.
    4. **Touch-down skid rows** (only with ``cfg.touchdown_skid_mmps > 0``):
       the cup velocity at the catch TIME, projected on the two directions
       perpendicular to the prescribed cup axis there, inside an inscribed
       ``cone_sides``-gon of radius ``touchdown_skid_mmps``.  The quantity
       ``feasibility._catch_closing_check`` records as ``catch_skid_mmps``,
       bounded instead of logged: the 2026-10-24 sittings read it at −507
       mm/s (dwell 0.50) and lost every inward-landing ball to the advancing
       rim, while −174 (0.65) caught 63/64.
    5. **The dz block, in full** (only with ``cfg.z_band_mm > 0``): ``n`` platform-z
       jerk variables with the knot-0 state ``dz0``, ``dz = dz' = dz'' = 0``
       at the release knot (the seam is unchanged), a ``±band`` position box,
       an acceleration regulariser with the cup-z weight, and every z-only
       POSITION / JERK row of the level program (tagged ``pz`` / ``jz`` /
       ``rw``) rewritten on the SLIDER ``cup_z − dz`` — the hand's stroke box,
       its jerk box and the catch runway are the slider's, not the cup's; the
       C-CUP-2 floor and the cone stay on the cup's acceleration (ball
       physics).  The stroke-top bound keeps ``slider_margin_mm`` for the
       tilt drop.
    6. **The ring rows** (I-PLAN-16, only with ``cfg.carry_zvd``), LAST: four
       equality rows per Platform mode (:func:`_zvd_rows`) pinning the
       modelled mode state at the release knot, and its derivative in ω, to
       zero, row-scaled like the dz rows and appended after them.  They touch
       interior knots only; the RHS carries the seed's ring (``pose.mode0``).
       Returned as ``ring = (R, c, names)`` (unscaled, ``R @ x + c`` = the
       modelled state) so :func:`plan_window` can name a ``RING`` refusal;
       ``None`` with the flag off, when nothing is computed.
    7. Nothing else: the catch's soft velocity match, the holds and the
       release triple are the level program's, untouched.
    """
    pcfg = pose.cfg
    if throw is None or catch is None:
        raise ValueError(
            "the pose planner is the folded STEADY window's formulation and "
            "needs BOTH a catch and a throw in the window (got catch=%s, "
            "throw=%s); every other window kind is the level program"
            % (catch is not None, throw is not None))
    if axis is not None or capture_k:
        raise ValueError(
            "the pose planner does not apply to a held-axis catch (its lateral "
            "channel is slaved to the stroke, not planned); plan held windows "
            "in level mode")
    if holds_ball_at_start:
        raise ValueError(
            "the pose planner's loaded span starts at the catch; a window that "
            "opens with the ball already in the cup is not the folded STEADY")
    if k_td < 1:
        raise ValueError("the pose planner needs the catch past knot 0, got k_td %d"
                         % k_td)
    nv3 = 3 * n
    band_m = float(pcfg.z_band_mm) / 1000.0
    use_dz = band_m > 0.0
    dz0 = (np.zeros(3) if pose.dz0 is None
           else np.asarray(pose.dz0, dtype=float).reshape(3).copy())
    # 1 µm / 1 µm/s: a physical tolerance (today every level seed has z exactly
    # at the active height, so this is inert; a nanometre bar would have refused
    # the first z-trimmed seed for nothing — audit 2026-10-24).
    if not use_dz and (abs(dz0[0]) > 1e-6 or abs(dz0[1]) > 1e-6):
        raise CupCycleInfeasible(
            "the platform is %.3f mm / %.1f mm/s off its pinned height at this "
            "window's seed and the pose planner's z band is 0, so z cannot be "
            "re-planned from here without a step — a free-z plan (pose_z_band_mm "
            "> 0) must be re-planned with the band on, or from a rest."
            % (1e3 * dz0[0], 1e3 * dz0[1]), reason='POSE_SEAM')
    nv = nv3 + (n if use_dz else 0)
    G = abs(float(GRAVITY[2]))

    # ---- the prescribed series and its derivatives at the jerk knots -------
    tk = np.arange(n + 1) * dt
    tj = tk[:n]
    h = 2e-4

    def tl(t):
        out = np.asarray(pose.tilt_fn(t), dtype=float)
        if out.shape != (np.size(t), 2) or not np.all(np.isfinite(out)):
            raise ValueError("tilt_fn must return a finite (m, 2) array for m "
                             "times, got shape %s" % (out.shape,))
        return out

    a0 = _axes_from_tilts(tl(tj))
    ap, am = _axes_from_tilts(tl(tj + h)), _axes_from_tilts(tl(tj - h))
    ap2, am2 = _axes_from_tilts(tl(tj + 2 * h)), _axes_from_tilts(tl(tj - 2 * h))
    a1 = (ap - am) / (2.0 * h)
    a2 = (ap - 2.0 * a0 + am) / h ** 2
    a3 = (ap2 - 2.0 * ap + 2.0 * am - am2) / (2.0 * h ** 3)
    t3 = (tl(tj + 2 * h) - 2.0 * tl(tj + h) + 2.0 * tl(tj - h)
          - tl(tj - 2 * h)) / (2.0 * h ** 3)

    # ---- pad the level program to the pose variable count -----------------
    if use_dz:
        Hn = np.zeros((nv, nv)); Hn[:nv3, :nv3] = H; H = Hn
        f = np.concatenate([f, np.zeros(n)])
        Aeq = np.hstack([Aeq, np.zeros((Aeq.shape[0], n))])

    # ---- 1. the leg-jerk objective -----------------------------------------
    J5 = np.asarray(pose.jacobian, dtype=float)[:, :5]
    E = np.eye(n)
    Apn, Avn, Aan = Ap[:n], Av[:n], Aa[:n]
    M = np.zeros((n, 5, nv))
    m = np.zeros((n, 5))
    arm_c = 1000.0 * cp[:n, 2] - 1000.0 * float(pose.cup_tilt_center_z_m)
    for i in (0, 1):
        M[:, i, i * n:(i + 1) * n] = 1000.0 * E
        M[:, i, 2 * n:3 * n] = -(1000.0 * E * a0[:, i, None]
                                 + 3000.0 * Aan * a1[:, i, None]
                                 + 3000.0 * Avn * a2[:, i, None]
                                 + 1000.0 * Apn * a3[:, i, None])
        m[:, i] = -(3000.0 * ca[:n, 2] * a1[:, i] + 3000.0 * cv[:n, 2] * a2[:, i]
                    + arm_c * a3[:, i])
    if use_dz:
        M[:, 2, nv3:nv] = 1000.0 * E
    m[:, 3] = t3[:, 0]
    m[:, 4] = t3[:, 1]
    A = np.einsum('lj,kjv->klv', J5, M).reshape(6 * n, nv)
    b = (m @ J5.T).reshape(6 * n)
    w = float(pcfg.leg_jerk_weight) / n / 1e6
    H = H + 2.0 * w * (A.T @ A)
    f = f + 2.0 * w * (A.T @ b)

    cols = [np.asarray(c, dtype=float) for c in cols]
    rhss = [np.asarray(r, dtype=float).copy() for r in rhss]

    # ---- 2. the dz block ---------------------------------------------------
    if use_dz:
        H[nv3:, nv3:] += 2.0 / n * (Aa.T @ Aa)
        cp_dz, cv_dz, ca_dz = Cp @ dz0, Cv @ dz0, Ca @ dz0
        ez = np.zeros((3, nv))
        ez[0, nv3:] = Ap[n]; ez[1, nv3:] = Av[n]; ez[2, nv3:] = Aa[n]
        ez_rhs = -np.array([cp_dz[n], cv_dz[n], ca_dz[n]])
        sc = np.linalg.norm(ez, axis=1)
        Aeq = np.vstack([Aeq, ez / sc[:, None]])
        beq = np.concatenate([beq, ez_rhs / sc])
        n_cols = sum(c.shape[1] for c in cols)
        if n_cols != len(col_tags):
            raise RuntimeError("pose planner: %d inequality columns but %d tags"
                               % (n_cols, len(col_tags)))
        _slider_rewrite(cols, rhss, col_tags, n, cp_dz, cv_dz, ca_dz,
                        float(pcfg.slider_margin_mm) / 1000.0)
        D = np.zeros((nv, 2 * n))
        db = np.zeros(2 * n)
        for k in range(1, n + 1):
            D[nv3:, 2 * (k - 1)] = Ap[k]
            db[2 * (k - 1)] = -band_m - cp_dz[k]
            D[nv3:, 2 * (k - 1) + 1] = -Ap[k]
            db[2 * (k - 1) + 1] = -band_m + cp_dz[k]
        cols.append(D); rhss.append(db)
        if ineq_names is not None:
            ineq_names.append('dz_band')

    # ---- 3. C-CUP-4 rows: the cone about the prescribed axis + the floor ----
    ks = np.arange(k_td + 1, n - 1)
    ks = ks[ks >= 1]
    if ks.size:
        R = _rots_from_tilts(tl(tk[ks]))                              # (m, 3, 3)
        q = ca[ks] + np.array([0.0, 0.0, G])                          # a − g, const part
        sides = int(pcfg.cone_sides)
        tcone = np.tan(np.radians(float(pcfg.cone_deg))) * np.cos(np.pi / sides)
        phi = 2.0 * np.pi * np.arange(sides) / sides
        d = (tcone * R[:, None, :, 2]
             - np.cos(phi)[None, :, None] * R[:, None, :, 0]
             - np.sin(phi)[None, :, None] * R[:, None, :, 1])         # (m, S, 3)
        rows_c = np.zeros((ks.size, sides, nv))
        for a_ in range(3):
            rows_c[:, :, a_ * n:(a_ + 1) * n] = d[:, :, a_, None] * Aa[ks][:, None, :]
        rhs_c = -np.einsum('msa,ma->ms', d, q)
        cols.append(rows_c.reshape(-1, nv).T)
        rhss.append(rhs_c.reshape(-1))
        if ineq_names is not None:
            ineq_names.append('cone')
        if float(pcfg.floor_g) > 0.0:
            rows_f = np.zeros((ks.size, nv))
            rows_f[:, 2 * n:3 * n] = Aa[ks]
            cols.append(rows_f.T)
            rhss.append(float(pcfg.floor_g) * G - q[:, 2])
            if ineq_names is not None:
                ineq_names.append('cone_floor')

    # ---- 4. Touch-down skid rows: the cup's lateral velocity at the catch ----
    # The cup velocity at the catch TIME (between knots k_td and k_td + 1, as the
    # catch-position row interpolates it) is ``v = Σ_a (r_vtd · x_a) e_a + c_vtd``
    # in m/s; its components along the two directions perpendicular to the
    # PRESCRIBED cup axis at that time (``R_td[:, 0]``, ``R_td[:, 1]``) are held
    # inside an inscribed ``cone_sides``-gon of radius ``touchdown_skid_mmps``:
    # ``n_i · v <= b cos(π/m)`` for ``n_i = cos φ_i R_x + sin φ_i R_y``, written
    # in the solver's ``Cᵀx >= bc`` form.  This is the quantity ``feasibility.
    # _catch_closing_check`` RECORDS as ``catch_skid_mmps`` (|v − (v·u)u|) and
    # the quantity the 2026-10-24 bags measured on the mocap Platform body; the
    # rows make the planner meet the check's number instead of logging it.  The
    # dz block (when assembled) moves the centroid, not the cup, so its columns
    # stay zero here.
    skid_b = float(pcfg.touchdown_skid_mmps) / 1000.0
    if skid_b > 0.0:
        t_td = float(catch.t_s)
        d_t = t_td - k_td * dt
        e_td = np.zeros(n)
        e_td[k_td] = 1.0
        r_vtd = Av[k_td] + Aa[k_td] * d_t + 0.5 * d_t ** 2 * e_td      # (n,)
        c_vtd = cv[k_td] + ca[k_td] * d_t                              # (3,)
        R_td = _rots_from_tilts(tl(np.array([t_td])))[0]               # (3, 3)
        sides = int(pcfg.cone_sides)
        phi = 2.0 * np.pi * np.arange(sides) / sides
        n_i = (np.cos(phi)[:, None] * R_td[None, :, 0]
               + np.sin(phi)[:, None] * R_td[None, :, 1])              # (S, 3)
        rows_s = np.zeros((sides, nv))
        for a_ in range(3):
            rows_s[:, a_ * n:(a_ + 1) * n] = -n_i[:, a_, None] * r_vtd[None, :]
        cols.append(rows_s.T)
        rhss.append(n_i @ c_vtd - skid_b * np.cos(np.pi / sides))
        if ineq_names is not None:
            ineq_names.append('touchdown_skid')

    # ---- 6. The ring rows (I-PLAN-16): the modelled Platform mode still at release
    ring = None
    if bool(pcfg.carry_zvd):
        Rr, cr_, names = _zvd_rows(pose, n, dt, nv, tl, Ap, Av, Aa, cp, cv, ca)
        sc = np.linalg.norm(Rr, axis=1)
        Aeq = np.vstack([Aeq, Rr / sc[:, None]])
        beq = np.concatenate([beq, -cr_ / sc])
        ring = (Rr, cr_, names)

    return H, f, Aeq, beq, cols, rhss, (n if use_dz else 0), dz0, ring


def catch_runway_requirement(catch_vel, cfg):
    """``(z_floor_m, required_runway_m)`` for the catch-runway constraint.

    ``required = (catch_slider_vel_ratio · |v_ball,z|)² / (2 · a) + margin`` —
    the TARGET catch speed, so the bound is a constant and the program stays a
    convex QP. WP3's ``validate_cycle`` re-checks post hoc with the ACHIEVED
    velocity, which the soft vertical match only approaches.

    Exposed publicly because the tests, WP3 and any caller sizing a catch height
    must all use one expression of the requirement.
    """
    v_tgt = abs(float(_cfg(cfg, 'catch_slider_vel_ratio'))
                * float(np.asarray(catch_vel, dtype=float)[2]))
    decel = float(_cfg(cfg, 'catch_runway_decel_mps2'))
    if decel <= 0.0:
        raise ValueError("catch_runway_decel_mps2 must be > 0")
    floor = _cfg(cfg, 'catch_runway_z_floor_m')
    floor_m = float(_cfg(cfg, 'z_min_m')) if floor is None else float(floor)
    need_m = v_tgt * v_tgt / (2.0 * decel) + float(
        _cfg(cfg, 'catch_runway_margin_m'))
    return floor_m, need_m


# ---------------------------------------------------------------------------
# Goldfarb–Idnani dual active set
# ---------------------------------------------------------------------------

_EQ_QTY = ('position', 'velocity', 'acceleration')
_AXIS = 'xyz'


def _eq_label(prog: _Program, i: int) -> str:
    """Name equality row ``i``; ``equality row <i> of <m>`` when unsure."""
    m = int(prog.Aeq.shape[0])
    fallback = "equality row %d of %d" % (i, m)
    marks = prog.eq_marks
    if not marks or marks[-1][0] != 'level_end':
        return fallback
    end = marks[-1][1]
    if i >= end:
        # the pose planner's dz-terminal rows (three) then its ring rows
        # (I-PLAN-16), both appended after the level rows
        n_ring = len(prog.ring_names)
        n_z = m - end - n_ring
        off = i - end
        if n_z == 3 and off < 3:
            return ("equality %d: platform-z terminal %s"
                    % (i, _EQ_QTY[off]))
        if n_z in (0, 3) and 0 <= off - n_z < n_ring:
            return ("equality %d: ring residual at release, %s"
                    % (i, prog.ring_names[off - n_z]))
        return fallback
    # the group is the LAST mark starting at or before i (zero-width ones skipped)
    j = max(q for q in range(len(marks) - 1) if marks[q][1] <= i)
    name, start = marks[j][0], marks[j][1]
    off = i - start
    n = prog.n_steps
    if name == 'release_step':
        # x, y, z: position, velocity; then the two release-cone rows.
        if off < 6:
            return ("equality %d: release (throw) %s along %s"
                    % (i, _EQ_QTY[off % 2], _AXIS[off // 2]))
        if off < 8:
            return ("equality %d: release (throw) acceleration off the take-off "
                    "axis, component %d" % (i, off - 6 + 1))
        return fallback
    if name in ('release', 'rest'):
        axes = marks[j][2] if len(marks[j]) > 2 else (0, 1, 2)
        if off < 3 * len(axes):
            what = ('release (throw) ' if name == 'release'
                    else 'terminal rest ')
            return ("equality %d: %s%s along %s"
                    % (i, what, _EQ_QTY[off % 3], _AXIS[axes[off // 3]]))
        return fallback
    if name == 'catch_position':
        axes = marks[j][2]
        if off < len(axes):
            return ("equality %d: catch-position %s (knot %d)"
                    % (i, _AXIS[axes[off]], prog.catch_k))
        return fallback
    if name == 'axis_slaving' and prog.held_knots:
        if off < 2 * len(prog.held_knots):
            k = prog.held_knots[off // 2]
            return ("equality %d: held-axis slaving %s jerk, knot %d"
                    % (i, _AXIS[off % 2], k))
        return fallback
    if name == 'capture' and prog.capture_k and off < 6:
        return ("equality %d: capture-move %s %s at knot %d"
                % (i, _EQ_QTY[off // 2], _AXIS[off % 2], prog.capture_k))
    # blocks whose inner order is a nested loop: name the block and the row
    # inside it (still better than a bare index), never guess the knot.
    nice = {'pre_release_hold': 'pre-release hold velocity',
            'hold_velocity': 'hold velocity',
            'post_release_acc': 'post-release acceleration',
            'axis_slaving': 'held-axis slaving',
            'capture': 'capture-move'}.get(name)
    if nice is None:
        return fallback
    return "equality %d: %s row %d" % (i, nice, off)


def _ineq_label(prog: _Program, i: int) -> str:
    """Name inequality row ``i`` (a column of ``C``); falls back to the index."""
    ncol = int(prog.C.shape[1])
    fallback = "inequality row %d of %d" % (i, ncol)
    names, widths = prog.ineq_names, prog.ineq_widths
    if not names or len(names) != len(widths) or sum(widths) != ncol:
        return fallback
    start = 0
    for b, (name, w) in enumerate(zip(names, widths)):
        if i < start + w:
            break
        start += w
    else:
        return fallback
    off = i - start
    n = prog.n_steps
    tail = " [row %d]" % i
    if name in ('box_upper', 'box_lower'):
        side = 'upper' if name == 'box_upper' else 'lower'
        held = prog.held_knots
        jerk = [(a, k) for a in range(3) for k in range(n)
                if not (a < 2 and k in held)]
        if w != len(jerk) + 3 * n:
            return fallback
        if off < len(jerk):
            a, k = jerk[off]
            return "inequality %d: knot %d %s jerk %s bound" % (i, k, _AXIS[a], side)
        o = off - len(jerk)
        k, a = 1 + o // 3, o % 3
        return ("inequality %d: knot %d %s position %s bound"
                % (i, k, _AXIS[a], side))
    if name in ('z_span_lower', 'z_span_upper'):
        m_span = int(Z_BOX_SAMPLES_PER_KNOT)
        if m_span > 1 and w == (n - 1) * (m_span - 1):
            return ("inequality %d: z position %s bound %d/%d of the way "
                    "from knot %d to %d" % (i, name.split('_')[2],
                                            1 + off % (m_span - 1), m_span,
                                            1 + off // (m_span - 1),
                                            2 + off // (m_span - 1)))
    if name == 'runway':
        return "inequality %d: catch-runway floor at knot %d" % (i, prog.catch_k)
    if name == 'release_seated':
        return ("inequality %d: ball seated at the release (knot %d vertical "
                "acceleration floor)" % (i, n))
    if name == 'contact_floor' and prog.contact_knots is not None:
        k0, k1 = prog.contact_knots
        ks = list(range(max(k0, 1), k1 + 1))
        if len(ks) == w:
            return ("inequality %d: knot %d contact-window acceleration floor"
                    % (i, ks[off]))
    if name == 'dz_band' and w == 2 * n:
        return ("inequality %d: knot %d platform-z band %s"
                % (i, 1 + off // 2, 'lower' if off % 2 == 0 else 'upper'))
    if name == 'touchdown_skid':
        return ("inequality %d: touch-down skid cone side %d of %d"
                % (i, off, w))
    if name in ('acc_upper', 'acc_lower'):
        return "inequality %d: %s acceleration box (block row %d)" % (
            i, name.split('_')[1], off)
    if name in ('cone', 'cone_floor'):
        ks = [k for k in range(prog.catch_k + 1, n - 1) if k >= 1]
        if ks and name == 'cone' and w % len(ks) == 0:
            sides = w // len(ks)
            return ("inequality %d: knot %d tilt-cone side %d of %d"
                    % (i, ks[off // sides], off % sides, sides))
        if ks and name == 'cone_floor' and w == len(ks):
            return "inequality %d: knot %d tilt-cone floor" % (i, ks[off])
    return fallback


def _worst_rows_text(prog: _Program, x: np.ndarray, feas_tol: float) -> str:
    """`` — worst rows: …`` for a refused solve, '' when nothing is nameable.

    Runs only inside the refusal branch of :func:`_verify`, so the success
    path pays nothing.  Names the worst equality row and the worst inequality
    row, each only when it exceeds the bar (non-finite ``x`` names neither).
    """
    try:
        parts = []
        if prog.Aeq.size:
            r = np.abs(prog.Aeq @ x - prog.beq)
            if np.all(np.isfinite(r)) and float(r.max()) > feas_tol:
                i = int(r.argmax())
                parts.append("%s (residual %.3e)" % (_eq_label(prog, i), r[i]))
        if prog.C.size:
            v = -(prog.C.T @ x - prog.bc)
            if np.all(np.isfinite(v)) and float(v.max()) > feas_tol:
                i = int(v.argmax())
                parts.append("%s (violation %.3e)" % (_ineq_label(prog, i), v[i]))
        return (" — worst rows: " + "; ".join(parts)) if parts else ""
    except Exception:       # a label must never mask the refusal itself
        return ""


def _verify(prog: _Program, x: np.ndarray, feas_tol: float, active, iters: int):
    """Refuse ``x`` unless it actually satisfies the program.

    NOT belt-and-braces. Measured on this problem family (2026-08-30): a 0.40 s
    cycle that **IPOPT also refuses** drove the working set to 38 of 48 rows,
    ``M = NᵀH⁻¹N`` became numerically singular, ``np.linalg.solve`` returned a
    finite ``r`` anyway, and the search direction stopped lying in the null space
    of the equality rows. The loop then terminated "successfully" with **every
    inequality satisfied** and an equality residual of **121** — a cup
    trajectory 121 units off the constraint manifold, returned without a word.
    Inequality feasibility alone does not detect this; the equality residual is
    the only witness.

    So every solve is verified before it is returned, and a point that fails is
    a refusal. A genuinely infeasible request and a numerically degenerate one
    are not distinguished here, deliberately: from the caller's seat both mean
    "no trustworthy plan for this cycle", and Phase 4 handles a refusal by
    holding the last good plan. Silently returning the point would be the
    failure mode Phase 0 was run to prevent.

    Which refusal path such a case takes is NOT stable: that same cycle refuses
    through the unbounded dual step under the venv interpreter and through this
    gate under ``/usr/bin/python3`` — identical Python 3.8.10 and numpy 1.24.4,
    differing only in BLAS. Both are refusals, which is all that is contracted;
    no caller should branch on which one fired.

    The message names the worst equality row and the worst inequality row
    that exceed the bar (BUG-39 / TKT-22, 2026-11-01: operator readability
    only; the reason stays ``'UNVERIFIED'`` and the infeasible-vs-degenerate
    non-distinction above stands). The labels are derived lazily, here only,
    by :func:`_worst_rows_text`, so the success path pays nothing.
    """
    eq_res = float(np.abs(prog.Aeq @ x - prog.beq).max()) if prog.Aeq.size else 0.0
    ineq_res = float(-(prog.C.T @ x - prog.bc).min()) if prog.C.size else 0.0
    if not np.all(np.isfinite(x)) or eq_res > feas_tol or ineq_res > feas_tol:
        raise CupCycleInfeasible(
            "QP solution failed verification (equality residual %.3e, worst "
            "constraint violation %.3e, bar %.1e) after %d iterations with a "
            "working set of %d — refused rather than returned%s"
            % (eq_res, ineq_res, feas_tol, iters, len(active),
               _worst_rows_text(prog, x, feas_tol)),
            reason='UNVERIFIED')


def _solve_qp(prog: _Program, warm: Optional[SolverState], max_iter: int,
              tol: float, feas_tol: float):
    """Minimise ``½xᵀHx + fᵀx`` s.t. ``Aeq x = beq`` and ``Cᵀx ≥ bc``.

    A Goldfarb–Idnani dual active set (Phase 0 decision 1 binds this module to
    it). Start from the equality-constrained KKT solution — dual feasible with
    an empty inequality working set — then repeatedly pick a violated
    inequality and drive it to feasibility, dropping blocking constraints on
    partial steps. The dual objective increases monotonically, so no working set
    repeats and termination is finite.

    ``warm`` biases only the *choice* of which violated constraint to admit
    next (previously-active ones first). Any violated constraint is a legal
    choice, so the optimum is unchanged and the finite-termination argument is
    untouched — a warm start here buys iterations, never a different answer.

    Raises :class:`CupCycleInfeasible` on an unbounded dual step (genuine
    infeasibility), on iteration exhaustion, or when the converged point fails
    :func:`_verify` — never returns an unverified x, because a silently
    infeasible cup trajectory is the failure mode Phase 0 was run to prevent.
    """
    H, f, Aeq, beq, C, bc = (prog.H, prog.f, prog.Aeq, prog.beq, prog.C, prog.bc)
    nvar, n_eq = H.shape[0], Aeq.shape[0]
    H_inv = np.linalg.inv(H)
    kkt = np.zeros((nvar + n_eq, nvar + n_eq))
    kkt[:nvar, :nvar] = H
    kkt[:nvar, nvar:] = Aeq.T
    kkt[nvar:, :nvar] = Aeq
    try:
        z0 = np.linalg.solve(kkt, np.concatenate([-f, beq]))
    except np.linalg.LinAlgError as exc:
        raise CupCycleInfeasible(
            "the trajectory solver found no consistent solution for this "
            "combination of timing and site settings (solver detail: %s) — "
            "the %d timing/position requirements for this cycle contradict "
            "each other, so there's no valid starting trajectory. Retrying "
            "won't help; check the settings that produced this cycle."
            % (exc, n_eq), reason='SINGULAR')
    x = z0[:nvar]
    u = -z0[nvar:]                       # multipliers: Hx + f − N u = 0

    n_mat = Aeq.T.copy()                 # working-set normals (eq rows first)
    hn_mat = H_inv @ Aeq.T
    active = []
    preferred = [j for j in (warm.active if warm is not None else ())
                 if 0 <= j < C.shape[1]]
    iters = 0
    while iters < max_iter:
        viol = C.T @ x - bc
        p = -1
        for j in preferred:              # warm-start bias (see docstring)
            if viol[j] < -tol and j not in active:
                p = j
                break
        if p < 0:
            p = int(np.argmin(viol))
        if viol[p] > -tol:
            _verify(prog, x, feas_tol, active, iters)
            return x, tuple(active), iters
        n_p = C[:, p]
        hn_p = H_inv @ n_p
        u_p = 0.0
        while iters < max_iter:          # dual iteration on this constraint
            iters += 1
            m_mat = n_mat.T @ hn_mat
            try:
                r = np.linalg.solve(m_mat, n_mat.T @ hn_p)
            except np.linalg.LinAlgError as exc:
                raise CupCycleInfeasible(
                    "the trajectory solver found no consistent solution for "
                    "this combination of timing and site settings (solver "
                    "detail: %s) — it broke down part-way through, at limit "
                    "%d with %d limits already locked in. Retrying won't "
                    "help; check the settings that produced this cycle."
                    % (exc, p, len(active)), reason='SINGULAR')
            z_dir = hn_p - hn_mat @ r
            nz = float(n_p @ z_dir)
            slack = float(n_p @ x) - bc[p]
            t_full = (-slack) / nz if nz > 1e-14 else np.inf
            blockers = [(u[n_eq + j] / r[n_eq + j], j) for j in range(len(active))
                        if r[n_eq + j] > 1e-12]
            t_drop, blk = min(blockers) if blockers else (np.inf, -1)
            step = min(t_drop, t_full)
            if not np.isfinite(step):
                raise CupCycleInfeasible(
                    "QP infeasible: unbounded dual step admitting inequality "
                    "%d (working set size %d)" % (p, len(active)))
            if np.isfinite(t_full):
                x = x + step * z_dir
            u = u - step * r
            u_p += step
            if t_full <= t_drop:         # full step: p joins the working set
                n_mat = np.column_stack([n_mat, n_p])
                hn_mat = np.column_stack([hn_mat, hn_p])
                u = np.append(u, u_p)
                active.append(p)
                break
            u = np.delete(u, n_eq + blk)  # partial step: drop the blocker
            n_mat = np.delete(n_mat, n_eq + blk, axis=1)
            hn_mat = np.delete(hn_mat, n_eq + blk, axis=1)
            active.pop(blk)
    raise CupCycleInfeasible(
        "QP did not converge in %d iterations (working set size %d) — the "
        "solution is NOT verified feasible and is deliberately not returned"
        % (max_iter, len(active)))


# ---------------------------------------------------------------------------
# Public entry points
# ---------------------------------------------------------------------------

#: The solver outcomes a ring-row window is re-solved without its rows for
#: (I-PLAN-16): the program itself had no verified optimum.  The gate's codes
#: after the QP (``LIMIT_JERK``, ``HAND_LIMIT_ACC`` ...) keep their own names.
_RING_SOLVER_REASONS = ('INFEASIBLE', 'SINGULAR', 'UNVERIFIED')


def _refuse_ring(prog: _Program, exc: CupCycleInfeasible, throw, catch,
                 window_s: float, cfg):
    """I-PLAN-16's refusal path, ONLY after the ring-row program failed: the
    SAME program with the ring rows dropped is solved once more.  If it solves,
    the rows are what made the window impossible: raise ``RING`` with the
    residual the ring-less plan would have carried.  If it fails too, the
    original refusal stands (the rows were not the cause)."""
    nr = len(prog.ring_names)
    bare = dataclasses.replace(prog, Aeq=prog.Aeq[:-nr], beq=prog.beq[:-nr],
                               ring_R=None, ring_c=None, ring_names=())
    try:
        xb, _, _ = _solve_qp(bare, None, int(_cfg(cfg, 'max_iter')),
                             float(_cfg(cfg, 'tol')), float(_cfg(cfg, 'feas_tol')))
    except CupCycleInfeasible:
        raise exc
    res = prog.ring_R @ xb + prog.ring_c
    parts = ["%s %.1f" % (nm, v) for nm, v in zip(prog.ring_names, res)
             if nm.endswith(" e") or nm.endswith(" e'")]
    dwell = (float(throw.t_s) - float(catch.t_s)
             if throw is not None and catch is not None else float('nan'))
    raise CupCycleInfeasible(
        "the carry cannot leave the Platform still at the release (I-PLAN-16, "
        "carry_zvd on): the %.3f s window with a %.3f s Dwell has no solution "
        "with the ring rows (%s), and without them it solves with a modelled "
        "release residual of %s (mm, mm/s).  Refused rather than flown with the "
        "ring: a longer Dwell, a higher Apex or carry_zvd off."
        % (window_s, dwell, exc.reason, ", ".join(parts)),
        reason='RING') from exc


def plan_window(events: Sequence, state0: CupState,
                cfg: Optional[CupCycleConfig] = None, *,
                period_s: Optional[float] = None,
                settle_site: Optional[np.ndarray] = None,
                warm_start: Optional[SolverState] = None,
                holds_ball_at_start: bool = False,
                hold_axis: Optional[np.ndarray] = None,
                hold_knots: int = 0,
                pre_hold_knots: int = 0,
                pose: Optional[PoseSpec] = None) -> CupCyclePlan:
    """Plan the cup over one horizon window from an ordered event timeline.

    Parameters
    ----------
    events
        Ordered (non-decreasing ``t_s``) :class:`ThrowEvent` /
        :class:`CatchEvent` objects, times measured from the window start. **At
        most one throw and at most one catch** — every combination of 0-or-1 of
        each is accepted, and those four combinations are the four window kinds
        a session needs (see below). More than one of either still raises
        ``NotImplementedError``: the timeline shape is already the 3-ball
        interface, only the solver's constraint generation is not, and a silent
        single-ball approximation of a 3-ball request would be far worse than a
        refusal.
    state0
        Cup boundary condition at the window start, including the detach axis of
        the ball released just before it and — since the four-kind
        generalisation — ``post_release``, which says whether there WAS such a
        release. See :class:`CupState`.
    cfg
        :class:`CupCycleConfig` (or a ``sim.juggle_planner.PlannerConfig``, for
        which the runway constraint reads as disabled — see ``_RUNWAY_DEFAULTS``).
    period_s
        Window length (s). Defaults to the throw event's ``t_s``, and is
        therefore **required when there is no throw** — with no terminal release
        nothing else in the timeline knows where the window ends.
    settle_site
        Cup position (m) the window comes to REST at. Required when there is no
        throw, ignored when there is one.
    holds_ball_at_start
        Whether a ball is in the cup at knot 0 (C-CUP-2's contact window opens
        there when it is).  **Explicit and opt-in, never inferred**:
        ``state0.post_release`` cannot answer it, because the re-plan/splice
        paths deliberately solve mid-carry tails with ``post_release=False``
        ("no ball leaves the cup mid-carry") and such a tail can equally be
        mid-FLIGHT.  Defaulting it to ``not post_release`` would put a contact
        window — and a refusal — on every re-planned tail for a ball that is not
        there.  A caller that knows says so; one that does not gets the catch to
        open the window, which is the only ball this layer can see arriving.
    warm_start
        The previous cycle's :attr:`CupCyclePlan.warm_start`. Ignored unless the
        problem shape matches. NB the shape key fingerprints the INEQUALITY
        structure only, so a warm start can cross between window kinds with the
        same knot count and the same inequality block — which is harmless by
        construction: a warm start biases only *which* violated constraint is
        admitted next, so it buys iterations and can never change the answer
        (see :func:`_solve_qp`).
    pre_hold_knots
        Knots before the release (``n−N .. n−1``) on which the cup's lateral
        velocity is pinned onto the launch line, ``vel_xy == kappa·vel_z`` —
        the pre-release platform hold (``unified_cycle.PRE_RELEASE_HOLD_S``).
        ``0`` is the window as it was before the hold existed, bit for bit; it
        must be 0 on a window with no throw.

    The four window kinds, and what each one is for
    ----------------------------------------------
    ==================  ======  ======  =============  =========================
    kind                throw   catch   ``post_release``  terminal condition
    ==================  ======  ======  =============  =========================
    launch (from rest)    1       0        False        release
    steady                1       1        True         release
    landing               0       1        True         rest at ``settle_site``
    settle                0       0        True         rest at ``settle_site``
    ==================  ======  ======  =============  =========================

    A session is a CHAIN of these: windows abut at each release instant, where
    the terminal state of one is exactly the ``state0`` of the next (position =
    throw site, velocity = take-off, acceleration = ``g``, ``detach_axis`` = the
    throw tilt's cup axis, ``post_release`` = True). v1 expressed only the
    ``steady`` row, which is why a launch had to be faked as a steady cycle whose
    "previous release" never happened — and that fake is not benign: it pins the
    first two knots' acceleration direction against a detach axis for a ball that
    is not there.

    Returns a :class:`CupCyclePlan`. Raises :class:`CupCycleInfeasible`
    (a ``RuntimeError``) when no feasible trajectory exists — the same
    raise-on-infeasible contract as ``plan_cup_cycle``. See
    :class:`CupCyclePlan` for the ``catch_k == -1`` / ``takeoff_vel == 0``
    sentinels a window without the corresponding event returns.
    """
    if cfg is None:
        cfg = CupCycleConfig()
    throws = [e for e in events if isinstance(e, ThrowEvent)]
    catches = [e for e in events if isinstance(e, CatchEvent)]
    if len(throws) + len(catches) != len(events):
        raise TypeError("events must be ThrowEvent / CatchEvent instances")
    if len(throws) > 1 or len(catches) > 1:
        raise NotImplementedError(
            "plan_window handles at most one throw and one catch per window "
            "(got %d throws, %d catches)" % (len(throws), len(catches)))
    times = [float(e.t_s) for e in events]
    if any(b < a for a, b in zip(times, times[1:])):
        raise ValueError("events must be ordered by non-decreasing t_s")

    throw = throws[0] if throws else None
    catch = catches[0] if catches else None
    if period_s is not None:
        window_s = float(period_s)
    elif throw is not None:
        window_s = float(throw.t_s)
    else:
        raise ValueError(
            "period_s is required for a window with no throw: the window length "
            "is otherwise read off the terminal release, and there isn't one")
    if window_s <= 0.0:
        raise ValueError("window length must be > 0 (got %r)" % (window_s,))
    if catch is not None and not 0.0 <= float(catch.t_s) < window_s:
        raise ValueError(
            "catch at t=%.4f s is outside the window [0, %.4f)"
            % (catch.t_s, window_s))

    prog = _assemble(state0, throw, catch, window_s, cfg,
                     settle_site=settle_site,
                     holds_ball_at_start=bool(holds_ball_at_start),
                     hold_axis=hold_axis, hold_knots=int(hold_knots),
                     pre_hold_knots=int(pre_hold_knots), pose=pose)
    dt = float(_cfg(cfg, 'dt'))
    n = prog.n_steps
    key = (n, dt, prog.C.shape[1])
    warm = warm_start if (warm_start is not None
                          and warm_start.key == key) else None
    try:
        x, active, iters = _solve_qp(prog, warm, int(_cfg(cfg, 'max_iter')),
                                     float(_cfg(cfg, 'tol')),
                                     float(_cfg(cfg, 'feas_tol')))
    except CupCycleInfeasible as exc:
        if not prog.ring_names or exc.reason not in _RING_SOLVER_REASONS:
            raise
        _refuse_ring(prog, exc, throw, catch, window_s, cfg)

    jerk = x[:3 * n].reshape(3, n).T
    Ap, Av, Aa, Cp, Cv, Ca = _integrator_maps(n, dt)
    s0 = np.array([np.asarray(state0.pos, float),
                   np.asarray(state0.vel, float),
                   np.asarray(state0.acc, float)])
    pos = Cp @ s0 + Ap @ jerk
    vel = Cv @ s0 + Av @ jerk
    acc = Ca @ s0 + Aa @ jerk
    platform_dz = None
    if prog.n_dz:
        # The pose planner's 4th block, integrated from its own knot-0 state
        # exactly as the cup blocks are from theirs.
        xz = x[3 * n:3 * n + prog.n_dz]
        d0 = np.asarray(prog.dz0, dtype=float).reshape(3)
        platform_dz = np.stack([Cp @ d0 + Ap @ xz, Cv @ d0 + Av @ xz,
                                Ca @ d0 + Aa @ xz], axis=1)
    if prog.capture_k:
        # I-CATCH-6 evaluated where it is promised: the capture rows state it,
        # this re-measures the SOLVED plan at the hold-start knot against the
        # same tolerance the on-line seed is held to.  At the equality floor
        # (~1e-13) on every converged solve; a failure here is a solver defect
        # surfacing, refused rather than flown.
        k_h = prog.capture_k
        resid = _axis_offsets(pos[k_h], vel[k_h], acc[k_h], prog.capture_site,
                              prog.capture_kappa)
        for label, r, tol in zip(('position', 'velocity', 'acceleration'),
                                 resid, HELD_AXIS_SEED_TOL):
            if float(np.max(np.abs(r))) > tol:
                raise CupCycleInfeasible(
                    "the capture move did not land the platform on the ball's "
                    "line by step %d: its %s is %.3g off (allowed %.3g, SI). "
                    "Refused rather than flown." % (k_h, label,
                                                    float(np.max(np.abs(r))), tol),
                    reason='CATCH_AXIS')
    return CupCyclePlan(
        pos=pos,
        vel=vel,
        acc=acc,
        jerk=jerk,
        t=np.arange(n + 1) * dt,
        dt=dt,
        catch_k=prog.catch_k,
        takeoff_vel=prog.takeoff_vel,
        warm_start=SolverState(active=active, key=key, iters=iters),
        contact_knots=prog.contact_knots,
        platform_dz=platform_dz)


def plan_cup_cycle(pos0, vel0, acc0,
                   throw_pos, throw_target, flight_s,
                   catch_time_s, catch_pos, catch_vel,
                   period_s,
                   cfg=None, detach_axis=None,
                   warm_start: Optional[SolverState] = None) -> CupCyclePlan:
    """``sim.juggle_planner.plan_cup_cycle``'s signature, solved by the QP.

    A thin wrapper over :func:`plan_window` so the WP4 sim-parity harness can
    drive either planner through one call site. Argument names, order and
    meaning are the sim function's; ``warm_start`` is the only addition and is
    keyword-with-default, so a positional call written against the sim planner
    works unchanged.

    With ``cfg.catch_runway_enabled`` False (and always when handed a sim
    ``PlannerConfig``) this reproduces the sim planner's constraint set exactly;
    with it True the catch-runway bound is added, so the two can differ — that
    is the intended difference, not a parity failure.
    """
    events = [
        CatchEvent(ball_id=0, t_s=float(catch_time_s),
                   site=np.asarray(catch_pos, dtype=float),
                   vel=np.asarray(catch_vel, dtype=float)),
        ThrowEvent(ball_id=1, t_s=float(period_s),
                   site=np.asarray(throw_pos, dtype=float),
                   target=np.asarray(throw_target, dtype=float),
                   flight_s=float(flight_s)),
    ]
    state0 = CupState(pos=np.asarray(pos0, dtype=float),
                      vel=np.asarray(vel0, dtype=float),
                      acc=np.asarray(acc0, dtype=float),
                      detach_axis=(None if detach_axis is None
                                   else np.asarray(detach_axis, dtype=float)))
    return plan_window(events, state0, cfg, period_s=float(period_s),
                       warm_start=warm_start)
