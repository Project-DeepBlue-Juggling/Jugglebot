"""Stage 2+3 of the unified 7-DoF cycle: tilt schedule, then cup → platform+slider.

The unified planner (`plans/archived/unified-7dof-planner.md` § 4, Phase 1) works in
three stages. Stage 1 (``cup_cycle``) solves ONE cup-opening Cartesian trajectory
for a whole cycle. This module is stages 2 and 3 — the part that turns that
single 3-DoF cup track into the 7 channels the machine actually has:

  * :func:`tilt_schedule` — **where the cup points**, per knot. The cup axis banks
    into the *apparent* gravity ``g − a_cup`` (the tray-carrying / motorcycle-lean
    solution): a ball sitting in the cup feels the specific force ``g − a_cup``, so
    aligning the cup axis anti-parallel to that field is what keeps the ball seated
    with zero lateral force in the cup frame during the carry. Saturated at
    :data:`tilt_geometry.MAX_TILT_DEG` (12°), rate-limited, and **pinned exactly**
    to the receive tilt at the catch knot and the throw tilt (``detach_axis``) at
    release — those two are boundary conditions of the ball-frame physics, not
    preferences, so they win over both the banking objective and the rate limit.
  * :func:`decompose` — **how the machine makes that happen**: per knot, a 6-DoF
    platform pose ``[centroid_xy, z, rx, ry, 0]`` plus a slider position. The
    generalisation of ``sim/juggle_tilt.py::realize_tilted`` from one pose to a
    whole knot series, with the same height-invariant rotation-centre lever-arm
    model (:data:`tilt_geometry.CUP_TILT_CENTER_Z_MM` = 744.3 mm): a tilt swings the
    cup opening sideways and slightly down about a fixed world point, so the
    centroid is offset by ``−cup_lateral_shift`` and the slider raised by the
    vertical drop, landing the *tilted* cup opening exactly on the planned cup xyz.

**The zero-banking parity contract.** With banking disabled and a constant tilt,
:func:`decompose` must reproduce ``realize_tilted`` **bit for bit** — that is the
Phase-1 acceptance bar, and it is why this module calls
:func:`tilt_geometry.cup_axis` and :func:`tilt_geometry.cup_lever_arm_mm` rather
than ``shaping.cup_lateral_shift_mm``. The two axis forms are *mathematically*
identical but not *numerically* identical: ``shaping._cup_axis_xy`` evaluates
Rodrigues in closed form while ``cup_axis`` builds the rotation matrix through the
production IK helper, and they disagree by ~8e-17 (measured, 20k random tilts).
``realize_tilted`` uses the matrix form, so this module does too; the arithmetic
order below (``cup_z_mm − base + drop``, ``cup_xy_mm − shift``) mirrors it
statement for statement for the same reason. ``tests/motion/test_cup_realize.py``
pins max |Δ| == 0.0.

**The z pin has two chains.** ``JB_OP_DEFAULT_ACTIVE_Z_MM`` (170.0) is the
production constant and the one this module uses; ``sim/juggle_tilt.py`` and
``sim/juggle_online.py`` carry their own ``Z_ACTIVE_MM`` literals. They agree
today, and the parity test is what keeps them agreeing — do NOT "unify" them by
editing the sim literals, and do NOT hard-code 170.0 here.

Units: the cup plan is SI (m, m/s, m/s²) because the ballistics are natural
there; everything this module emits is at the plant boundary — mm, rad, and
motor rev. Pure Python + numpy + the generated ``hardware_config``; no ROS2, no
repo-root / ``controller`` / ``sim`` imports.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np

import jugglebot.hardware_config as hw
from jugglebot.motion.trajectory import tilt_geometry

HAND_REV_PER_M = float(hw.HAND_REV_PER_M)

# ── Realisation constants ─────────────────────────────────────────────────────
#: World z (mm) of the cup opening at zero slider with the platform centroid at
#: :data:`hw.JB_OP_DEFAULT_ACTIVE_Z_MM`: ``cup_z_world = CUP_Z_BASE_MM + slider_mm``
#: at level.  Mirrors ``sim/juggle_tilt.py``'s constant of the same name (and
#: ``sim/gate_common.py``'s), which is the parity source.  The MEASURED morphology
#: quantity is the cup's fixed 84.7 mm below the platform centroid at slider 0;
#: the world value rides on the ACTIVE-pose centroid
#: (:data:`tilt_geometry.CUP_TILT_CENTER_Z_MM` = STOW height + lift), so it is
#: written that way rather than as the literal 659.6 it was until 2026-09-27 —
#: the kinematic calibration moved the STOW height 574.3 → 578.2 and the literal
#: would have set every slider 3.9 mm low for a given cup z.  When z FLOATS the
#: base moves with the platform: ``base(z) = CUP_Z_BASE_MM + (z − active_z)``.
CUP_Z_BASE_MM = float(tilt_geometry.CUP_TILT_CENTER_Z_MM) - 84.7

#: Gravity vector (m/s², world) for the banking field.  From the generated config
#: so a change to ``GRAVITY_MPS2`` ripples here instead of drifting.
GRAVITY_VEC_MPS2 = np.array([0.0, 0.0, -float(hw.GRAVITY_MPS2)])

#: Slider position (mm, measured from the bottom of the ``HAND_PLANNER_TRAVEL_MM``
#: travel) that corresponds to **0 motor rev** in the firmware's homed frame.
#:
#: ⚠ This is the 20 mm frame divergence documented at
#: ``sim/plant/mujoco_plant.py`` (``_hand_prime_mm``) and owned by
#: ``plans/archived/hand-trajectory-generator-overhaul.md``: the firmware homes
#: downward and measures its stroke from the physical bottom (x3 = 315 mm), while
#: the sim insets its stroke by ``TEENSY_TRAJ_STROKE_MARGIN_M`` (20 mm) inside the
#: 361.99 mm planner travel (344.75 mm before 2026-10-31).  The sim's own plant already resolves the two exactly this
#: way — ``_hand_prime_mm = 20 mm + HAND_STROKE_TOP_REV/gain`` — so the same
#: relation is used here, which is what makes slider 335 mm land on
#: ``JB_OP_HAND_CATCH_PRIME_REV`` (10.45 rev since 2026-10-31) instead of somewhere arbitrary.
#: The unified planner's whole cup-height model (:data:`CUP_Z_BASE_MM`) is in the
#: sim's mm frame, so the offset cannot be dropped without moving the cup.
SLIDER_REV_ZERO_MM = float(hw.TEENSY_TRAJ_STROKE_MARGIN_M) * 1000.0

#: Backward/forward slew sweeps in :func:`tilt_schedule`.  Each ``|tilt[k] −
#: tilt[k±1]| <= rate·dt`` bound is a convex disc, so alternating the two passes is
#: an alternating projection and converges; the loop exits early the moment a full
#: sweep changes nothing, so this is only a ceiling.  It is a ceiling and not an
#: assertion because when the two pins are mutually unreachable at the rate limit
#: the constraint set is EMPTY — the sweeps then settle between the pins, the pins
#: are re-forced, and the rate limit is what gives rather than the physics.
_SLEW_SWEEPS = 16

#: Default tilt slew ceiling (rad/s).  3.0 rad/s = 172 °/s traverses the full
#: ±12° usable range in ~3 knots (70 ms) at the 25 ms grid — fast enough that the
#: banking objective is not the binding constraint during a carry, slow enough
#: that a knot-to-knot tilt step stays inside what the Rung-0 characterisation
#: showed the platform tracks cleanly.  CONFIRMED at 3.0 by the WP3 config pass
#: (2026-08-30) and deliberately NOT config-keyed: it is a property of the tilt
#: SCHEDULE's convergence (the alternating-projection sweeps below), not an
#: operator-facing envelope, and the excursion it produces is already gated by
#: ``validate_cycle``'s leg checks.  A caller with an opinion passes
#: ``RealizeConfig(tilt_rate_limit_rad_s=...)``.
TILT_RATE_LIMIT_DEFAULT_RAD_S = 3.0

#: Default tilt ACCELERATION ceiling (rad/s²) on the banking schedule's tilt
#: vector.  Rate limiting bounds tilt *velocity* and leaves tilt *acceleration*
#: unbounded — WP3 measured the as-built schedule slewing at exactly the 3.0 rad/s
#: cap while its knot-to-knot second difference reached **240 rad/s²**, which
#: ``decompose`` turns into 104k–115k mm/s² of leg acceleration against a 5000
#: mm/s² sitting limit.  Bounding the rate is therefore not the same as bounding
#: the machine, and this constant closes the gap.
#:
#: **Derivation from the leg-acceleration budget** (all quantities in-tree):
#:
#:   1. A tilt swings the cup opening about the fixed rotation centre
#:      :data:`tilt_geometry.CUP_TILT_CENTER_Z_MM` (744.3 mm), so the platform
#:      centroid is offset by ``arm · cup_axis_xy`` with ``arm = cup_z −
#:      744.3``.  Over the slider-reachable cup band (cup z ≈ 679.6…994.6 mm at
#:      the pinned centroid — see :data:`CUP_Z_BASE_MM` and
#:      ``HAND_PLANNER_TRAVEL_MM``; band top 1023.8 mm at prime 10.45, box top
#:      1013.8 mm) the largest lever is now ``1023.8 − 744.3 = 279.5 mm`` to the
#:      band top (the code uses the band top); it was 250.3 mm.
#:   2. A leg attachment also sees the platform's own angular acceleration
#:      through its radius, ``GEOM_PLAT_RADIUS_MM = 219.075 mm``.
#:   3. The two add, so a tilt acceleration ``α`` costs at most
#:      ``L · α`` of leg acceleration with ``L = 279.5 + 219.075 = 498.6 mm``.
#:   4. The cup's own translation needs the rest of the budget, so the tilt term
#:      is allowed **half** of ``JB_TRAJ_LEG_ACC_LIMIT_MMPS2`` (a 2× reserve; the
#:      measured level-platform baseline on the WP3 demo cycle is 394 mm/s², ~8 %,
#:      leaving the factor comfortable rather than tight).
#:
#: ``α_max = 0.5 · 5200 / 494.7 = 5.26 rad/s²`` at the shipped leg acceleration
#: limit (5200 mm/s² since 2026-11-29; it read 8.09 at the P4 8000 of 2026-11-03;
#: the code constant :data:`TILT_ACCEL_LEVER_MM` is authoritative, 494.7 mm on
#: 2026-11-29) — and the WP4 sweep confirms the
#: derivation lands where the machine actually is: a banking schedule held near
#: 5–7 rad/s² validates, one at 10 rad/s² does not.  Config-derived, not a
#: literal, so a change to the leg limit or the platform radius ripples here.
#: ``<= 0`` disables the bound (the pre-WP4 behaviour).
TILT_ACCEL_BUDGET_FRACTION = 0.5
#: Cup world z (mm) at the TOP of the hand's operating band — the largest lever.
_CUP_Z_TOP_MM = (CUP_Z_BASE_MM + SLIDER_REV_ZERO_MM
                 + float(hw.JB_OP_HAND_CATCH_PRIME_REV)
                 / HAND_REV_PER_M * 1000.0)
TILT_ACCEL_LEVER_MM = (_CUP_Z_TOP_MM
                       - float(tilt_geometry.CUP_TILT_CENTER_Z_MM)
                       + float(hw.GEOM_PLAT_RADIUS_MM))
TILT_ACCEL_LIMIT_DEFAULT_RAD_S2 = (
    TILT_ACCEL_BUDGET_FRACTION * float(hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2)
    / TILT_ACCEL_LEVER_MM)

#: Default tilt JERK ceiling (rad/s³) on the banking schedule's tilt vector,
#: derived from the leg-JERK budget through the SAME lever and the SAME reserve
#: fraction as the acceleration cap above — one map, two limits.
#:
#: **Since BUG-159 (2026-11-28) this cap only SIZES the widen loop's first
#: guess**; the loop scores the realised read
#: (:func:`_tilt_realised_leg_jerk_mmps3`) against the budget this cap carries
#: (``cap · TILT_ACCEL_LEVER_MM``).  The history below is why the loop measures
#: jerk at all; the third difference it names under-reads the gate 3-5×.
#:
#: **Why the schedule needs a third-difference bound at all** (C-CUP-3,
#: ``plans/archived/cup-contact-contract.md`` § 2).  ``_accel_bounded_schedule``
#: measured only the SECOND difference before it returned, but the refusal the
#: machine issues is ``LIMIT_JERK`` — a THIRD difference.  Exiting on one and
#: being judged on the other makes the widen loop's branch a coin flip decided by
#: a quantity nobody is gating on: MEASURED 2026-09-18 at the R3 operating point,
#: a 7 mm lateral offset produced 5.221 rad/s² against the 5.2222 cap and exited
#: on attempt 2 with **137 823 mm/s³** of leg jerk, while 8 mm produced 5.223,
#: widened once more, and came out at **49 762** — a 64 % step in the refusal
#: quantity across 1 mm of aim, and 137 k is already 92 % of the 150 k session
#: cap.  With the third difference in the exit test the loop stops when the
#: quantity that refuses is inside budget, so the achieved leg jerk is continuous
#: in the commanded offset instead of being a function of which branch fired.
#: ``<= 0`` disables the bound (the pre-C-CUP-3 behaviour).
#:
#: **Why the jerk lever is not the accel lever, and why it is not a constant.**
#: :data:`TILT_ACCEL_LEVER_MM` is a STATIC model — a tilt swings the cup opening
#: about a fixed rotation centre and a leg attachment also sees the platform's own
#: angular term, so the two add.  That is right for a second difference and wrong
#: for a third, because ``decompose`` writes ``centroid = cup_xy − arm·axis_xy``
#: with ``arm = cup_z − CUP_TILT_CENTER_Z_MM``: the lever is itself a function of
#: time, and the third difference of a PRODUCT is not the product of the third
#: difference.  The correction is the cup's own vertical motion, so it is a
#: property of the CYCLE, not of the geometry — which is why this constant is
#: only the static reference and the cap that reaches
#: :func:`_accel_bounded_schedule` is re-derived per call by
#: :func:`_tilt_jerk_lever_mm` from the cup plan in hand.  See that function for
#: the derivation, the measured validation and the honest statement of how loose
#: it is.
#:
#: The number here is therefore the cap for a cycle with NO vertical cup motion
#: (``v_z = a_z = j_z = 0``), where the discrete-Leibniz cross terms vanish and
#: the effective lever reduces exactly to the static one: the same map, the same
#: reserve fraction, applied to the leg-JERK limit instead of the leg-ACCEL one.
TILT_JERK_LIMIT_DEFAULT_RAD_S3 = (
    TILT_ACCEL_BUDGET_FRACTION * float(hw.JB_TRAJ_LEG_JERK_LIMIT_MMPS3)
    / TILT_ACCEL_LEVER_MM)

#: Minimum seating force, in units of ``g``, for the banking prescription to be
#: DEFINED at a knot (C-CUP-1).  ONE definition, from the generated config —
#: never re-typed as a literal anywhere in this module or its tests.
#:
#: A ball resting in the cup feels the specific force ``f = g − a_cup``; the
#: component that presses it INTO the cup is ``s = −f_z = g + a_cup,z`` (world z
#: up): ``g`` at rest, 0 in free fall, NEGATIVE when the cup dives faster than
#: gravity.  In the ~125 ms before a catch the cup dives at 1.2–2.8 g, so ``s <
#: 0`` and **no attitude seats a ball** — the prescription has no solution, and
#: :func:`tilt_geometry.tilt_to_receive` answers with its 12° clamp at an azimuth
#: taken from the NORMALISED lateral residual, which is scale-free.  Measured
#: 2026-09-16: ``raw_max = 12.000°`` for every lateral offset from 0.5 mm to
#: 40 mm and ``0.000°`` at exactly zero (logbook
#: ``2026-09-16-banking-saturates-on-small-lateral-offsets.md``).
#:
#: Gating on ``s >= ε·g`` makes the prescribed angle ``atan(|f_lat| / s) <=
#: atan(|f_lat| / (ε·g))``, so a milli-g lateral residual is a sub-degree tilt and
#: the demand is amplitude-aware.  The 12° clamp stays as a hard cap that a
#: DEFINED prescription never reaches.
BANKING_SEATING_MIN_G = float(hw.JB_TRAJ_CUP_BANKING_SEATING_MIN_G)

#: Largest ``|S''(u)|`` of the quintic smoothstep ``S(u) = 6u⁵ − 15u⁴ + 10u³``
#: used by the pin blend, attained at ``u = (1 ± 1/√3)/2``.  It is what turns a
#: requested tilt acceleration into a blend half-width (see
#: :func:`_accel_bounded_schedule`).
_BLEND_CURVATURE_MAX = 10.0 / np.sqrt(3.0)

#: Largest ``|S'''(u)|`` of the same quintic smoothstep, ``360u² − 360u + 60``,
#: attained at the window edges ``u = 0`` and ``u = 1``.  The jerk twin of
#: :data:`_BLEND_CURVATURE_MAX`: it turns a requested tilt JERK into a blend
#: half-width the same way (``gap·|S'''|max / L³ <= jerk_cap·dt³``).
_BLEND_JERK_MAX = 60.0

#: ``Σ|Δ³T|·(h+1)²`` for the triangular kernel ``T = box ⊛ box``.  ``Δb`` is two
#: impulses ``(δ₀ − δ_m)/m`` with ``m = h+1``, so ``Δ²T = (δ₀ − 2δ_m + δ_2m)/m²``
#: (the ``4/m²`` the accel estimate uses) and ``Δ³T = Δ(Δ²T)`` doubles the term
#: count without cancellation → ``8/m²``.  Note it falls off as ``m²``, NOT
#: ``m³``: a step in the raw series keeps a third difference of order
#: ``step/m²`` however hard it is smoothed, which is why the widen loop MEASURES
#: rather than trusting this estimate.
_SMOOTH_JERK_COEFF = 8.0

#: Bounded widen attempts in :func:`_accel_bounded_schedule`.  The analytic widths
#: are an ESTIMATE (they bound each mechanism separately and ignore the cross
#: term), so the routine measures the second difference it actually produced and
#: widens if it missed.  Bounded and not asserted for the same reason
#: :data:`_SLEW_SWEEPS` is: when the pins are too close together to join under the
#: cap the constraint set is empty and something must give.  ``validate_cycle`` is
#: the authority on what the machine will accept, not this loop.
_TILT_WIDEN_ATTEMPTS = 8

#: Bisection steps :func:`_accel_bounded_schedule` spends landing the blend width
#: ON the cap once it has bracketed it (C-CUP-3 follow-up, 2026-09-20).
#:
#: **Why a bisection and not the ladder alone.**  The widths are ``ceil``-free
#: reals now, but the ladder still only visits ``floor``, ``analytic``,
#: ``1.4·analytic``… — a discrete set — and the achieved jerk is a steep function
#: of the width (``gap·|S‴|max/L³``), so which rung fires decides the answer.
#: MEASURED 2026-09-20 at the R3 operating point: with ``ceil``ed widths the blend
#: half-width stepped 8 → 9 → 11 → 12 knots across dx = 4 → 8 → 16 → 31 mm and the
#: achieved tilt jerk sawtoothed 32.2 → 59.2 → 36.6 → 48.7 rad/s³ — a 38 % DROP in
#: the refusal quantity for a 2× LARGER commanded aim, which is the
#: discrete-branch defect C-CUP-3 exists to close.  Bisecting between the
#: narrowest admissible width (the floor) and the first passing one makes the
#: schedule sit AT the cap whenever the floor cannot, so the achieved jerk
#: SATURATES instead of jumping: non-decreasing in the aim, then flat.
#:
#: 6 steps resolves the bracket to ~1.6 % of its width, i.e. ~1.2 % in the
#: achieved jerk (it goes as ``L³``) — inside the 2 % the contract test allows
#: for solver noise, and bounded, so the solve-time cost is a constant.
_TILT_BISECT_STEPS = 6

#: Narrowest pin-blend width (knots) :func:`_accel_bounded_schedule` may use.  The
#: curvature estimate sizes ``L`` from the pin gap alone, so a SMALL gap (a launch
#: from rest aimed a few mm off its site: 1-3 mrad against the smoothed banking)
#: gets a 2-knot blend — a corner on the 25 ms grid that the acceleration check
#: passes but the leg JERK does not: at knot 1, and as a one-sided tilt-slope
#: break at the release seam that ``decompose`` turns into a centroid velocity
#: step.  MEASURED 2026-09-13 (skill-stack R3 aim-jerk investigation; logbook
#: 2026-09-13-skill-stack-r3-learner-single-site), a single-site launch at
#: 300/5000/150000: 10 / 20 / 40 mm of aim cost 123k / 125k / 140k mm/s³ (flat in
#: the aim) without a floor; with 8 knots (0.2 s) they cost 14.6k / 29.2k /
#: 58.5k, zero aim, STEADY catch-with-throw and columns peaks unchanged; 6 knots
#: is still linear, 4 leaves the knot-1 corner (40 mm: 140k).
_TILT_BLEND_MIN_KNOTS = 8.0

#: Default vertical band (mm) the platform may absorb when the slider saturates,
#: used only when ``z_float_enabled``.  From the generated config
#: (``trajectory_op.unified_z_band_mm``, 30.0 as landed 2026-08-30) rather than a
#: literal, for the reason the whole module reads ``hw``: a second spelling of a
#: YAML number is a number that drifts.
Z_BAND_DEFAULT_MM = float(hw.JB_TRAJ_UNIFIED_Z_BAND_MM)

#: Whether z floats by default (``trajectory_op.unified_z_float_enabled``, false).
#: Sourced from the config for the same reason, and false for the reason the YAML
#: states: a floating z moves SIX legs to solve a ONE-axis stroke shortfall.
Z_FLOAT_DEFAULT_ENABLED = bool(hw.JB_TRAJ_UNIFIED_Z_FLOAT_ENABLED)


@dataclasses.dataclass
class RealizeConfig:
    """Knobs for :func:`tilt_schedule` and :func:`decompose`.

    Explicit dataclass on purpose: every default is read from the generated
    ``hardware_config`` ONCE, here, so the pure planner is driven by the YAML
    without any caller having to perform the round trip — and a test (or a node
    running an experiment) still overrides any single field per instance.  The
    WP3 config keys landed 2026-08-30: ``trajectory_op.unified_z_float_enabled``
    and ``unified_z_band_mm`` are read through the two module constants above.
    """

    #: Platform centroid height (mm) the pose is pinned to when z does not float.
    active_z_mm: float = float(hw.JB_OP_DEFAULT_ACTIVE_Z_MM)
    #: Let z absorb slider saturation.  False (default) = today's hard pin.
    z_float_enabled: bool = Z_FLOAT_DEFAULT_ENABLED
    #: Max |z − active_z| (mm) when floating.  The excursion is GATED downstream by
    #: ``validate_cycle``'s leg-workspace checks; this only bounds what is offered.
    z_band_mm: float = Z_BAND_DEFAULT_MM
    #: Bank the cup into apparent gravity.  False = the constant/legacy tilts.
    banking_enabled: bool = True
    #: The fraction of the banking prescription the schedule tracks, in
    #: ``[0, 1]`` (IDEA-32, 2026-12-01): every SEATED knot's
    #: ``tilt_to_receive(g - a_cup)`` is multiplied by it before the carry,
    #: the pins and the accel / jerk widen loop, which run unchanged.  ``1.0``
    #: (the default) is the full bank, bit for bit; ``0.0`` keeps the banking
    #: branch (its seam-rate pin, I-PLAN-11) with a zero prescription, so only
    #: the pins move the attitude.  Read only when :attr:`banking_enabled`.
    banking_scale: float = 1.0
    #: From-vertical saturation for the banking tilt (deg).
    max_tilt_deg: float = tilt_geometry.MAX_TILT_DEG
    #: Tilt slew ceiling (rad/s), on the tilt VECTOR's 2-norm — never per axis;
    #: see :func:`tilt_schedule`.  <= 0 disables rate limiting.
    tilt_rate_limit_rad_s: float = TILT_RATE_LIMIT_DEFAULT_RAD_S
    #: Tilt ACCELERATION ceiling (rad/s²), also on the tilt vector's 2-norm.
    #: Applies to the BANKING schedule only — the zero-banking path is the legacy
    #: two-constant realisation whose bit-for-bit parity with ``realize_tilted`` is
    #: the Phase-1 acceptance bar, so nothing may reshape it.  ``<= 0`` disables
    #: the bound and restores the pre-WP4 (rate-limited-only) schedule.
    #: See :data:`TILT_ACCEL_LIMIT_DEFAULT_RAD_S2` for where the default comes from.
    tilt_accel_limit_rad_s2: float = TILT_ACCEL_LIMIT_DEFAULT_RAD_S2
    #: Tilt JERK ceiling (rad/s³), also on the tilt vector's 2-norm and also
    #: banking-only.  It is the second half of the widen loop's exit test — the
    #: half that measures what ``LIMIT_JERK`` refuses on.  ``<= 0`` disables it
    #: and restores the accel-only exit.  See
    #: :data:`TILT_JERK_LIMIT_DEFAULT_RAD_S3`.
    tilt_jerk_limit_rad_s3: float = TILT_JERK_LIMIT_DEFAULT_RAD_S3
    #: Minimum seating force (in ``g``) for the banking prescription to be
    #: DEFINED at a knot; below it the schedule carries the last valid attitude.
    #: See :data:`BANKING_SEATING_MIN_G` — that constant is the one definition.
    banking_seating_min_g: float = BANKING_SEATING_MIN_G
    #: Usable slider travel (mm), in the frame where rev 0 = ``slider_rev_zero_mm``:
    #: the firmware clip's reach (HAND_PLANNER_TRAVEL_MM, 362 mm), NOT the 344.75 mm
    #: GUI/MuJoCo render geometry, which clamped the band at 9.972 rev (2026-10-31).
    slider_stroke_mm: float = float(hw.HAND_PLANNER_TRAVEL_MM)
    #: Cup world z (mm) at zero slider, platform at ``active_z_mm``.
    cup_z_base_mm: float = CUP_Z_BASE_MM
    #: Slider mm that maps to 0 motor rev (see :data:`SLIDER_REV_ZERO_MM`).
    slider_rev_zero_mm: float = SLIDER_REV_ZERO_MM
    #: Gravity magnitude (m/s²) for the banking field.
    gravity_mps2: float = float(hw.GRAVITY_MPS2)


@dataclasses.dataclass
class RealizedCycle:
    """One cup cycle decomposed onto the 7 channels, on the cup plan's own grid.

    Every array is knot-aligned with the source ``CupCyclePlan`` (``n`` rows for an
    ``n``-knot plan, i.e. ``n_steps + 1``).  Velocities are the knot velocities the
    piecewise-cubic reconstruction needs — see :func:`decompose` for which parts of
    them are analytic and which are finite-differenced.
    """

    pose: np.ndarray             #: (n, 6) platform pose — mm, mm, mm, rad, rad, rad
    pose_vel: np.ndarray         #: (n, 6) pose rate — mm/s, rad/s
    slider_mm: np.ndarray        #: (n,) slider position, clamped to [0, stroke]
    slider_rev: np.ndarray       #: (n,) hand motor position (ODrive absolute rev)
    slider_vel_rev_s: np.ndarray  #: (n,) hand motor rate (rev/s)
    t: np.ndarray                #: (n,) knot times (s) from cycle start
    dt: float                    #: knot spacing (s)
    catch_k: int                 #: knot index of the catch
    tilts: np.ndarray            #: (n, 2) the (rx, ry) schedule that was realised
    slider_saturated: np.ndarray  #: (n,) bool — the stroke clamp bit at this knot
    z_excursion_mm: np.ndarray   #: (n,) signed z − active_z (all zero when pinned)


# ── Tilt schedule ─────────────────────────────────────────────────────────────

def _project_to_disc(points: np.ndarray, centre: np.ndarray,
                     radii) -> np.ndarray:
    """Radially project each ``(rx, ry)`` row onto the disc ``|p − centre| <= r``.

    Rows already inside their disc are returned **bit-identically** (not
    recomputed as ``centre + (p − centre)``, which is not an identity in floating
    point).  That is what lets the zero-banking path hand ``decompose`` the exact
    constant tilt the ``realize_tilted`` parity contract requires.
    """
    d = points - centre
    mag = np.hypot(d[:, 0], d[:, 1])
    r = np.broadcast_to(np.asarray(radii, dtype=float), mag.shape)
    over = mag > r
    if not bool(np.any(over)):
        return points
    scale = np.divide(r, mag, out=np.ones_like(mag), where=(mag > 0.0))
    return np.where(over[:, None], centre + d * scale[:, None], points)


def _slew_toward(tilts: np.ndarray, k: int, ref: int, step: float) -> bool:
    """Pull knot ``k`` to within ``step`` of knot ``ref`` (2-norm).  True if moved.

    The bound is on the tilt VECTOR, not per axis: the usable ceiling is a
    from-vertical angle, and a per-axis slew bound does not bound an angle.
    """
    d = tilts[k] - tilts[ref]
    mag = float(np.hypot(d[0], d[1]))
    if mag <= step:
        return False
    tilts[k] = tilts[ref] + d * (step / mag)
    return True


def _smoothstep(u: np.ndarray) -> np.ndarray:
    """Quintic smoothstep ``6u⁵ − 15u⁴ + 10u³`` on ``[0, 1]``, clamped outside.

    Chosen over a raised cosine because ``S'(0) = S'(1) = S''(0) = S''(1) = 0``:
    the blend window below joins the smoothed banking series at BOTH ends with
    matching value, slope and curvature, so the window's own edges add nothing to
    the second difference this routine is trying to bound.
    """
    u = np.clip(u, 0.0, 1.0)
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def _triangular_smooth(series: np.ndarray, half: int) -> np.ndarray:
    """Edge-replicated triangular (box ⊛ box) moving average, half-width ``half``.

    A moving average is a **convex combination** of its inputs, so a series that
    lies inside the tilt-cap disc stays inside it — the cap is preserved by
    convexity here exactly as it is across the slew sweeps, rather than by a
    re-clamp that would reintroduce the corner this routine exists to remove.

    Its second difference is what the accel bound needs: ``Δ²(T ⊛ x)`` is a
    four-term combination of ``x`` with coefficients ``±1/(half+1)²``, so
    ``|Δ²| <= 4·max|x|/(half+1)²`` — the inverse of that is the width estimate in
    :func:`_accel_bounded_schedule`.
    """
    if half <= 0:
        return series.astype(float, copy=True)
    box = np.full(half + 1, 1.0 / (half + 1.0))
    ker = np.convolve(box, box)
    pad = (ker.shape[0] - 1) // 2
    padded = np.vstack([np.repeat(series[:1], pad, axis=0), series,
                        np.repeat(series[-1:], pad, axis=0)])
    return np.column_stack([np.convolve(padded[:, a], ker, mode='valid')
                            for a in range(series.shape[1])])


def _max_tilt_accel(tilts: np.ndarray, dt: float) -> float:
    """Peak 2-norm of the tilt vector's second difference, as rad/s²."""
    if tilts.shape[0] < 3:
        return 0.0
    d2 = tilts[:-2] - 2.0 * tilts[1:-1] + tilts[2:]
    return float(np.hypot(d2[:, 0], d2[:, 1]).max()) / (dt * dt)


def _max_tilt_jerk(tilts: np.ndarray, dt: float) -> float:
    """Peak 2-norm of the tilt vector's THIRD difference, as rad/s³.

    The twin of :func:`_max_tilt_accel`.  It is NOT what ``validate_cycle``
    refuses on: the gate differences the acceleration of the cubic Hermite
    ``decompose`` emits, whose span jerk is 3× this third difference (central-
    difference knot rates) plus the acceleration jump at every knot over the
    gate's sub-step, so on a moving-seed REST it reads 3-5× this number
    (BUG-159).  The widen loop scores the realised read
    (:func:`_tilt_realised_leg_jerk_mmps3`); this is a diagnostic and a test
    reading only.  2-norm of the VECTOR, never per axis: the ceiling is a
    from-vertical angle and per-axis bounds do not bound an angle.
    """
    if tilts.shape[0] < 4:
        return 0.0
    d3 = -tilts[:-3] + 3.0 * tilts[1:-2] - 3.0 * tilts[2:-1] + tilts[3:]
    return float(np.hypot(d3[:, 0], d3[:, 1]).max()) / (dt * dt * dt)


def _tilt_jerk_lever_mm(cup_plan, dt: float) -> float:
    """Effective lever ``Λ`` (mm of leg jerk per rad/s³ of tilt jerk) for THIS plan.

    **The quantity.**  ``decompose`` writes ``centroid_xy = cup_xy − arm·axis_xy``
    with ``arm = cup_z − CUP_TILT_CENTER_Z_MM`` and ``axis_xy`` the cup up-axis'
    horizontal part, and a leg attachment additionally rides the platform's own
    rotation at radius ``GEOM_PLAT_RADIUS_MM``.  The gate refuses on the THIRD
    difference of the leg extensions, so the quantity to bound is the third
    difference of that product — and the third difference of a product is not the
    product of the third difference.

    **The derivation** (discrete Leibniz, on the same knot grid and the same
    operator :func:`_max_tilt_jerk` and ``validate_cycle`` use)::

        Δ³(arm·axis)_k = arm·Δ³axis + 3·Δarm·Δ²axis + 3·Δ²arm·Δaxis + Δ³arm·axis

    Divide through by ``dt³`` and the three cross terms are exactly the cup's own
    vertical speed, acceleration and jerk::

        |leg jerk from tilt|  <=  (|arm| + R_plat)·|θ‴|          direct
                               +  3·|v_z|·|θ″|                   lever rate
                               +  3·|a_z|·|θ′|                   lever accel
                               +  |j_z|·|θ|                      lever jerk

    (``|axis_xy| <= sin θ <= θ`` and each of its differences is bounded by the
    same difference of the tilt vector to first order in θ — 12° costs < 1 % on
    that, and the whole model is the same first-order one
    :data:`TILT_ACCEL_LEVER_MM` already uses for the second difference.)

    **What this function is, and what it is NOT.**  It is the ESTIMATE that sizes
    the widen loop's analytic widths — the knot-scale closure of the three cross
    factors, ``Δ^(3−m)θ ≈ Δ³θ · (W·dt)^m`` at ``W = 1`` knot::

        Λ = max_k [ (|arm_k| + R_plat) + 3|v_z,k|·dt + 3|a_z,k|·dt² + |j_z,k|·dt³ ]

    It is **not** a bound, and no closed form in ``(v_z, a_z, j_z, dt)`` can be
    one: which knot's term dominates is a property of the cycle.  MEASURED
    2026-09-20 against the exact per-knot composite
    (``_tilt_leg_jerk_mmps3``, deleted 2026-11-28) on the schedules actually produced:

    * R3 catch-with-throw, dx = 0.5…31 mm, 16 window-fixtures — ``Λ`` is an upper
      bound on all of them, loose by 1.15× at the tightest and 2.4× at the
      loosest; the composite there is carried by the ``arm·Δ³θ`` and platform-
      rotation terms, which the closure gets right.
    * the ``test_unified_cycle`` ring's 2.0 s STEADY window — ``Λ`` is **6.3×
      too SMALL**.  Its composite is carried by ``|j_z|·|θ|``: a 2.1 × 10⁶ mm/s³
      release-stroke vertical jerk against a *standing* 0.63° attitude that has
      nothing to do with the schedule's third difference, so the ``dt³`` closure
      under-reads that term by ~70×.

    Closing the same three factors with the caps already in force (``θ″ <=`` the
    accel cap, ``θ′ <= 3.0 rad/s``, ``θ <= 12°``) is rigorous and useless in the
    other direction: those products come to ~560 k mm/s³ against a 75 k reserve,
    i.e. they drive the cap negative, because the rate cap is never approached
    (these schedules run at 0.03–0.17 rad/s).

    So the guarantee is the MEASUREMENT: :func:`_accel_bounded_schedule` computes
    the tilt's Leg jerk on the series it just produced and widens until it is
    inside the reserved budget.  Since BUG-159 (2026-11-28) that measurement is
    the realised-curve read (:func:`_tilt_realised_leg_jerk_mmps3`), not the
    third-difference composite the 2026-09-20 numbers above were taken against
    (that composite, ``_tilt_leg_jerk_mmps3``, is deleted: it under-read the gate
    1.4-1.5× on a moving-seed REST).  This estimate only decides how many
    attempts that costs.  Both replace a fitted 2.1× constant (2026-09-18) that was tuned on
    five fixtures at one cycle speed and sat elsewhere on every other.

    **Degenerate / duck-typed plans.**  ``tilt_schedule`` contractually needs only
    ``acc``, ``dt`` and ``catch_k``; a plan without ``pos``/``vel``/``jerk`` gets
    the shipped static lever :data:`TILT_ACCEL_LEVER_MM`, i.e. the cross terms are
    treated as zero — the same answer a cycle with no vertical cup motion gets.
    """
    r_plat = float(hw.GEOM_PLAT_RADIUS_MM)
    pos = getattr(cup_plan, 'pos', None)
    if pos is None:
        return TILT_ACCEL_LEVER_MM
    pos = np.asarray(pos, dtype=float)
    if pos.ndim != 2 or pos.shape[1] != 3 or pos.shape[0] < 1:
        return TILT_ACCEL_LEVER_MM
    n = int(pos.shape[0])
    lever = np.abs(pos[:, 2] * 1000.0
                   - float(tilt_geometry.CUP_TILT_CENTER_Z_MM)) + r_plat

    def _z_column(name, power):
        """|d^k(cup z)/dt^k| in mm, knot-aligned and edge-padded, times dt^k."""
        arr = getattr(cup_plan, name, None)
        if arr is None:
            return 0.0
        arr = np.asarray(arr, dtype=float)
        if arr.ndim != 2 or arr.shape[1] != 3 or arr.shape[0] < 1:
            return 0.0
        col = np.abs(arr[:, 2]) * 1000.0 * (dt ** power)
        if col.shape[0] >= n:
            return col[:n]
        # ``jerk`` is (n_steps, 3) by the CupCyclePlan contract — one row short.
        return np.concatenate([col, np.repeat(col[-1:], n - col.shape[0])])

    lever = (lever + 3.0 * _z_column('vel', 1) + 3.0 * _z_column('acc', 2)
             + _z_column('jerk', 3))
    return float(max(float(np.max(lever)), r_plat))


def _gate_jerk_read_constants():
    """``(samples_per_knot, margin)`` of the plan gate's leg-jerk read, IMPORTED.

    ``validate_cycle`` reads leg jerk as a finite difference over
    ``feasibility._CYCLE_SAMPLES_PER_KNOT`` sub-steps per knot and inflates the
    peak by ``feasibility._VALIDATE_JERK_MARGIN``.  The Banking schedule scores
    that same read (:func:`_tilt_realised_leg_jerk_mmps3`), so it takes both
    numbers from there and never retypes them: a schedule scored on a different
    mesh or margin than the gate's is the BUG-159 mismatch again.  Imported at
    call time because ``feasibility`` imports this module.
    """
    from jugglebot.motion.trajectory import feasibility as _fz
    return int(_fz._CYCLE_SAMPLES_PER_KNOT), float(_fz._VALIDATE_JERK_MARGIN)


def hermite_jerk_reads(values: np.ndarray, rates: np.ndarray, dt: float,
                       samples_per_knot: int):
    """Jerk of the C1 cubic Hermite through ``(values, rates)``, as the gate reads it.

    The plan is a cubic Hermite through the knot values and knot rates on every
    pose channel, so its acceleration is linear inside a span and JUMPS at a
    knot.  ``validate_cycle`` differences the acceleration over ``dt /
    samples_per_knot`` sub-steps, which reads (per channel, unmargined):

    * ``span``  ``(n-1, d)`` -- the constant jerk inside each span,
      ``12(p0 - p1)/h^3 + 6(v0 + v1)/h^2``;
    * ``into``/``out`` ``(n-2, d)`` -- at each interior knot, the two straddling
      sub-step differences: the neighbouring span's jerk plus the knot's
      acceleration jump divided by the sub-step.

    With central-difference rates (``_knot_derivative``) an interior span's jerk
    is exactly ``-3`` times the third difference over ``h^3``, and the jumps come
    on top of that; that is why a third-difference score under-reads the gate
    (BUG-159).
    """
    h = float(dt)
    values = np.asarray(values, dtype=float)
    rates = np.asarray(rates, dtype=float)
    p0, p1 = values[:-1], values[1:]
    v0, v1 = rates[:-1], rates[1:]
    span = 12.0 * (p0 - p1) / h ** 3 + 6.0 * (v0 + v1) / h ** 2
    if values.shape[0] < 3:
        empty = np.zeros((0,) + values.shape[1:])
        return span, empty, empty
    a_above = 6.0 * (p1 - p0) / h ** 2 - (4.0 * v0 + 2.0 * v1) / h
    a_below = 6.0 * (p0 - p1) / h ** 2 + (2.0 * v0 + 4.0 * v1) / h
    jump_rate = (a_above[1:] - a_below[:-1]) * (float(max(1, int(samples_per_knot))) / h)
    return span, span[:-1] + jump_rate, span[1:] + jump_rate


#: An interior span of the Hermite ``decompose`` emits has a jerk of EXACTLY 3×
#: the Knot third difference over ``dt³`` (central-difference Knot rates; pinned
#: by ``tests/motion/test_banking_realised_jerk.py``).  The widen loop's analytic
#: first guess (the smoother and blend widths) estimates a third difference, so
#: ``tilt_schedule`` sizes it against the rad/s³ cap divided by this.  Sizing
#: only: the score is the realised read itself.  Without it the first guess is
#: 3× too narrow for the read it is scored on, the ladder has to grow the
#: smoother kernel (the one quantised branch) and the achieved jerk drops to
#: about half the budget for a LARGER aim, the C-CUP-3 defect (measured
#: 2026-11-28 on the saturation test's sweep: 0.96, 0.98, then 0.52 of budget).
_HERMITE_SPAN_JERK_PER_THIRD_DIFFERENCE = 3.0

_DEFAULT_GEOM = None


def _default_geom():
    """The robot's ``StewartGeometry()``, built once (the skill stack's own default)."""
    global _DEFAULT_GEOM
    if _DEFAULT_GEOM is None:
        from jugglebot.motion.geometry import StewartGeometry
        _DEFAULT_GEOM = StewartGeometry()
    return _DEFAULT_GEOM


def _tilt_realised_terms(cup_plan, n: int, cfg, geom=None):
    """What :func:`_tilt_realised_leg_jerk_mmps3` needs from the plan, once per call.

    Returns ``(arm_mm, vz_mm, cols)``: the signed lever ``cup_z - CUP_TILT_CENTER_Z_MM``
    and the cup's vertical speed per knot (both mm), and the x, y, rx and ry
    columns of the Leg Jacobian (each ``(n, 6)``) at each knot's UNTILTED pose (cup xy, ``cfg.active_z_mm``).
    The Jacobian is built once here, not per widen attempt: the tilt moves the
    pose by at most ``|arm|·sin 12°`` and tilts it by at most 12°, which moves
    ``J`` by a few per cent, inside the gate's own margin and far inside the
    schedule's 50 % reserve (measured agreement with the gate on captured plans:
    under 1 %, ``logbook/2026-11-28-banking-schedule-scores-the-realised-curve.md``).

    A duck-typed plan without ``pos`` (``tilt_schedule`` contractually needs only
    ``acc``, ``dt`` and ``catch_k``) gets the static lever's arm at the top of
    the Hand's band (``TILT_ACCEL_LEVER_MM - GEOM_PLAT_RADIUS_MM``), no vertical
    motion and the home-xy Jacobian: the same read on the static model.
    """
    poses = np.zeros((n, 6), dtype=float)
    poses[:, 2] = float(cfg.active_z_mm)
    arm = np.full(n, TILT_ACCEL_LEVER_MM - float(hw.GEOM_PLAT_RADIUS_MM))
    vz = np.zeros(n)
    pos = getattr(cup_plan, 'pos', None)
    if pos is not None:
        pos = np.asarray(pos, dtype=float)
        if pos.ndim == 2 and pos.shape[1] == 3 and pos.shape[0] >= n:
            arm = pos[:n, 2] * 1000.0 - float(tilt_geometry.CUP_TILT_CENTER_Z_MM)
            poses[:, :2] = pos[:n, :2] * 1000.0
            vel = getattr(cup_plan, 'vel', None)
            if vel is not None:
                vel = np.asarray(vel, dtype=float)
                if vel.ndim == 2 and vel.shape[1] == 3 and vel.shape[0] >= n:
                    vz = vel[:n, 2] * 1000.0
    from jugglebot.motion.trajectory.feasibility import _batched_jacobian
    jac, _, _ = _batched_jacobian(poses, _default_geom() if geom is None else geom)
    # The four Jacobian columns the read uses, each a contiguous (n, 6) array,
    # sliced once per call rather than once per widen attempt (BUG-159 cost).
    cols = tuple(np.ascontiguousarray(jac[:, :, c]) for c in (0, 1, 3, 4))
    return arm, vz, cols


def _tilt_realised_leg_jerk_mmps3(tilts: np.ndarray, dt: float, terms,
                                  seed_at_rest: bool = False) -> float:
    """The worst of :func:`_tilt_realised_leg_jerk_reads` (the widen loop's score)."""
    reads = _tilt_realised_leg_jerk_reads(tilts, dt, terms, seed_at_rest)
    return float(reads.max()) if reads.shape[0] else 0.0


def _tilt_realised_leg_jerk_reads(tilts: np.ndarray, dt: float, terms,
                                  seed_at_rest: bool = False) -> np.ndarray:
    """The Banking tilt's own Leg jerk (mm/s³), read the way the plan gate reads it.

    This is the widen loop's jerk score (BUG-159).  It builds the tilt-attributable
    part of the pose exactly as :func:`decompose` will: the centroid shift
    ``arm·axis_xy`` (``axis_xy = sinc(θ)·(ry, -rx)``, the exact horizontal part
    of ``tilt_geometry.cup_axis``) and the tilt itself, with the knot rates
    ``decompose`` emits (``vz·axis_xy + arm·axis_xy'`` and ``θ'``, both through
    :func:`_knot_derivative`, knot 0 zeroed for a rest seed per I-PLAN-17).  It
    reads both channels through :func:`hermite_jerk_reads` (span jerk and both
    sides of every interior knot, at the gate's own sub-step), maps that pose
    jerk through the Leg Jacobian, and returns the largest Leg's value times the
    gate's jerk margin at every read (each span, each side of each interior
    Knot), so a caller can see the whole series and not only its worst: the
    widen loop's least-bad pick sums the excess over the budget across them.

    What it leaves out, each small and each on the side the gate still checks:
    ``J̇`` terms and the change of ``J`` with the tilt (see
    :func:`_tilt_realised_terms`), the z-float, and the Platform tilt-map
    correction ``_realize`` applies after the schedule (a near-constant rotation
    of the series).  The gate reads the whole plan and stays the authority.
    """
    n = int(tilts.shape[0])
    if n < 2:
        return np.zeros(0)
    arm, vz, (j_x, j_y, j_rx, j_ry) = terms
    samples, margin = _gate_jerk_read_constants()
    th = np.hypot(tilts[:, 0], tilts[:, 1])
    safe = np.where(th > 1e-12, th, 1.0)
    sinc = np.where(th > 1e-12, np.sin(th) / safe, 1.0)
    axis_xy = sinc[:, None] * np.column_stack([tilts[:, 1], -tilts[:, 0]])
    # Columns (shift x, shift y, rx, ry) side by side: _knot_derivative and
    # hermite_jerk_reads are column-wise, so one call reads all four channels.
    rates = _knot_derivative(np.column_stack([axis_xy, tilts]), dt)
    if seed_at_rest:
        rates[0] = 0.0
    values = np.column_stack([arm[:, None] * axis_xy, tilts])
    rates[:, :2] = vz[:, None] * axis_xy + arm[:, None] * rates[:, :2]
    reads = []
    # Span i reads at knot i's Jacobian; both knot-side reads at knots 1..n-2.
    for r, k in zip(hermite_jerk_reads(values, rates, dt, samples),
                    (slice(0, n - 1), slice(1, n - 1), slice(1, n - 1))):
        if not r.shape[0]:
            continue
        # centroid_xy = cup_xy - shift, so the pose's xy jerk is -(shift jerk).
        leg = ((j_rx[k] * r[:, None, 2] + j_ry[k] * r[:, None, 3])
               - (j_x[k] * r[:, None, 0] + j_y[k] * r[:, None, 1]))
        reads.append(np.max(np.abs(leg), axis=1))
    if not reads:
        return np.zeros(0)
    return np.concatenate(reads) * margin


def _banking_raw(acc: np.ndarray, cfg, start=None) -> np.ndarray:
    """The C-CUP-1 banking prescription: defined only under seating force.

    Per knot, the seating force is ``s = g + a_cup,z`` — the component of the
    apparent gravity ``f = g − a_cup`` that presses a ball INTO the cup (``g`` at
    rest, 0 in free fall, negative in a faster-than-g dive).  Where ``s >= ε·g``
    the attitude is :func:`tilt_geometry.tilt_to_receive(g − a_cup)`, unchanged
    in its geometry.  Where it is not, the field has no seating component, NO
    attitude seats a ball, and the prescription **has no solution** — so the
    schedule carries the last valid attitude (a hold, smoothed afterwards by the
    existing blend) instead of calling ``tilt_to_receive`` with an unseatable
    field and receiving its 12° clamp at a scale-free azimuth.  See
    :data:`BANKING_SEATING_MIN_G` for the measurement that made this necessary.

    **The no-predecessor case** — an undefined knot with no valid knot before it,
    which is knot 0 of every post-release window (the cup is in free fall there,
    ``s = 0``).  In precedence order:

    1. ``start``, the seam pin, when the caller supplied one.  It IS the last
       valid attitude: the attitude the PRECEDING window ended at
       (``unified_cycle._start_tilt_for``), so using it is this same carry rule
       applied across the seam rather than a second convention.  It also makes
       the seam free — ``raw[0]`` then equals the knot-0 anchor, so the pin blend
       closes a gap of exactly zero there and the flat prefix leaves the first
       difference at knot 0 at zero, i.e. no centroid step through the 744.3 mm
       ``CUP_TILT_CENTER_Z_MM`` lever.  Back-filling instead would seat knot 0 on
       a value disagreeing with the seam by up to the whole throw tilt (12° ≈
       155 mm of centroid x) and hand the blend that gap AT the seam — the
       2026-09-06 ``STALE_STATE`` / ``LIMIT_JERK`` failure ``_start_tilt_for``
       exists to prevent.
    2. Otherwise back-fill from the FIRST valid knot (a constant prefix).  That is
       continuous at the resume knot by construction (Δ¹ = 0 there); level would
       manufacture a step equal to the whole first prescription at exactly the
       knot where the prescription is worst conditioned (``s ≈ ε·g``).
    3. Otherwise level — no knot in the window is ever seated, so there is nothing
       to carry, level is the neutral attitude, the pins still carry the boundary
       conditions, and the ``a_cup = 0`` degenerate case is unchanged.
    """
    n = int(acc.shape[0])
    g = float(cfg.gravity_mps2)
    g_vec = np.array([0.0, 0.0, -g])
    floor = float(cfg.banking_seating_min_g) * g
    raw = np.zeros((n, 2), dtype=float)
    seated = (g + acc[:, 2]) >= floor
    carry = None if start is None else np.asarray(start, dtype=float)
    first_valid = -1
    scale = float(getattr(cfg, 'banking_scale', 1.0))
    if not (math.isfinite(scale) and 0.0 <= scale <= 1.0):
        raise ValueError('banking_scale must be in [0, 1], got %r' % (scale,))
    for k in range(n):
        if seated[k]:
            raw[k] = tilt_geometry.tilt_to_receive(g_vec - acc[k],
                                                   max_tilt_deg=cfg.max_tilt_deg)
            if scale != 1.0:
                # IDEA-32: a partial bank. Scaled HERE, before the carry, so
                # an unseated knot carries the scaled attitude and the seam
                # pin ``start`` (never scaled) stays exact.
                raw[k] = scale * raw[k]
            if first_valid < 0:
                first_valid = k
            carry = raw[k]
        elif carry is not None:
            raw[k] = carry
    if start is None and first_valid > 0:
        raw[:first_valid] = raw[first_valid]
    return raw


def _rate_limit_sweeps(tilts: np.ndarray, anchor_set, step: float) -> np.ndarray:
    """Impose ``|tilt[k] − tilt[k±1]| <= step`` by alternating backward/forward sweeps.

    The BACKWARD pass is the *lookahead* — it is what makes a knot approach the pin
    ahead of it instead of the schedule jumping to the pin at the last moment; the
    FORWARD pass bounds each knot against its predecessor; the pair is run to
    convergence.  Neither pass ever touches a pin, so the pins stay exact no matter
    how the sweeps land, and every move is toward a point already inside the tilt
    cap, so the cap survives too.  Each bound is a convex disc, so alternating the
    two passes is an alternating projection and converges; the loop exits early the
    moment a full sweep changes nothing.  When the pins are too far apart to join at
    the rate limit there is nothing to converge to — the schedule settles between
    them and the rate limit is what gives.
    """
    n = int(tilts.shape[0])
    if step <= 0.0 or n < 2:
        return tilts
    for _ in range(_SLEW_SWEEPS):
        moved = False
        for k in range(n - 2, -1, -1):
            if k not in anchor_set:
                moved = _slew_toward(tilts, k, k + 1, step) or moved
        for k in range(1, n):
            if k not in anchor_set:
                moved = _slew_toward(tilts, k, k - 1, step) or moved
        if not moved:
            break
    return tilts


def _least_bad_attempt(tried):
    """The schedule to hand back when every widen attempt is over budget.

    ``tried`` is ``(schedule, worst_score, summed_excess)`` in widening order.
    The pick is the smallest summed excess over the budget across EVERY read of
    the series; an exact tie goes to the later, wider attempt.  The worst read
    alone cannot choose: on a held hop Throw it is a release-region peak no
    widening reaches (tied across attempts to a few per cent), so the
    minimum-worst pick landed on the narrowest blend, whose pre-release Knots
    read 4x the jerk of the widest (BUG-159).  A banded worst-read key with the
    excess as tie-break was measured first and does not help: the held hop's
    worst reads spread 3 %, outside any band that stays a tie-break.  Only the
    all-over-budget fall-through calls this; an attempt inside the budget is
    returned by the loop before it.
    """
    pick = tried[0]
    for t in tried[1:]:
        if t[2] <= pick[2]:
            pick = t
    return pick[0]


def _accel_bounded_schedule(raw: np.ndarray, anchors, dt: float,
                            accel_cap: float, tilt_cap: float,
                            rate_step: float, jerk_cap: float = 0.0,
                            jerk_budget_mm: float = 0.0,
                            start_rate=None, realised_terms=None,
                            seed_at_rest: bool = False) -> np.ndarray:
    """Smooth ``raw`` until its tilt acceleration AND jerk are in budget, pins exact.

    **Why a smoother and not an accel-limited slew.**  The obvious construction —
    keep the alternating-projection architecture of the rate sweeps and add a
    projection onto each second-difference disc — was prototyped and measured
    (WP4, 2026-09-01): it is an alternating projection over ``n`` heavily
    overlapping triples and it converges **linearly and far too slowly to bound**.
    On the WP3 demo cycle, asking for 5.33 rad/s² left the schedule at 38.9 rad/s²
    after 16 sweeps, 8.8 after 200 and still 5.5 after **800** — an unbounded
    iteration count for a bound that would then only hold approximately. A bounded
    sweep count that silently returns a schedule violating its own cap is exactly
    the silent-wrongness shape the sibling ``cup_cycle`` module refuses, so it was
    rejected. This construction is O(n) per attempt, and the second difference it
    produces is *measured* before it is returned.

    **The construction, and why each piece is the piece.**

    1. ``sm = triangular_smooth(raw, half)`` — the banking objective is a
       *direction*, and near release the apparent-gravity field ``g − a_cup``
       passes through ZERO (free fall is weightlessness), so ``raw``'s direction
       is genuinely ill-conditioned there and slews at up to 8.4 rad/s with 633
       rad/s² of second difference. The smoother is what bounds that, and it keeps
       the tilt inside its cap by convexity (see :func:`_triangular_smooth`).
    2. A **blend**, not an additive correction, carries the exact pins::

           out = (1 − W_c − W_t)·sm + W_c·recv + W_t·throw

       With ``W_c``/``W_t`` non-negative, summing to ``<= 1``, and each equal to 1
       at its own pin and 0 at the other's, every knot is a convex combination of
       three points already inside the cap disc — so the pins are exact AND the cap
       survives, both by construction rather than by a re-clamp. ``W`` is the
       quintic smoothstep, so the windows contribute no curvature of their own at
       their edges, and its ``S(u) + S(1 − u) = 1`` symmetry is what lets the two
       windows overlap without breaking the sum bound (see the width comment
       below — insisting on disjoint supports instead costs a factor of 4 in
       curvature and is the difference between holding the cap and missing it).
    3. The widths start from the analytic inverses of the two mechanisms —
       ``4·tilt_cap/(half+1)² <= a·dt²`` for the smoother and
       ``|pin − sm|·S''max/L² <= a·dt²`` for the blend — then a bounded
       measure-and-widen loop closes the cross term the two estimates ignore.
       **Each mechanism carries a jerk twin** (C-CUP-3): ``8·amp/(half+1)² <=
       j·dt³`` and ``|pin − sm|·S'''max/L³ <= j·dt³``, and the width used is the
       larger of the two requests.  The smoother's jerk term is sized off the
       amplitude of the series ACTUALLY passed in rather than off ``tilt_cap``,
       because with C-CUP-1 in force the raw banking series is sub-degree while
       ``tilt_cap`` is 12°, and a ``tilt_cap``-sized jerk estimate would ask for
       ``half = 25`` on a 34-knot window — a kernel wider than the window, which
       is "hold level" wearing a smoother's clothes.  The measure-and-widen loop
       is the guarantee; the estimates only decide how many attempts it costs.
    4. **The exit test measures acceleration AND jerk.**  Exiting on the second
       difference while the machine refuses on jerk is how a 1 mm change of aim
       moved the achieved leg jerk by 64 % (see
       :data:`TILT_JERK_LIMIT_DEFAULT_RAD_S3`).  The jerk it measures is the
       gate's own read of the realised curve
       (:func:`_tilt_realised_leg_jerk_mmps3`, BUG-159): a third difference
       under-reads it 3-5× and let a moving-seed REST plan over the Leg limit.
       **And the search is floor-first, then a bisection onto the cap**, so the
       width is a continuous, saturating function of the pin gap rather than
       whichever rung of a ×1.4 ladder happened to fire: widths are reals (no
       ``ceil``), the narrowest admissible blend is probed first, and when it
       misses the cap the routine bisects between it and the first passing width.
       Below the cap the achieved jerk therefore RISES with the commanded aim and
       above it it is FLAT at the cap — see :data:`_TILT_BISECT_STEPS` for the
       measurement that made this necessary.
    5. **The rate sweeps run INSIDE the loop**, so the second difference that is
       measured is the one the caller will actually receive. Running them
       afterwards would let the rate clip re-corner a schedule this routine had
       just certified — a guarantee measured on a series nobody returns is not a
       guarantee. In the normal case the smoothed schedule is already well inside
       the rate cap and the sweeps cost one no-op pass.

    6. **``start_rate`` — the knot-0 pin's RATE (I-PLAN-11).**  When given, the
       knot-0 anchor blends toward the RAMP ``v₀ + r₀·t`` (projected onto the cap
       disc) instead of the constant ``v₀``.  ``W = S(1 − |k|/L)`` has
       ``W' = W'' = 0`` at its pin, so the output's slope at knot 0 is exactly
       ``r₀`` and its curvature there is the ramp's, zero: the window OPENS at the
       rate the preceding window is streaming instead of restarting the slew from
       rest.  Every knot stays a convex combination of in-disc points, and the
       ramp's departure from the banking solution is shaped and MEASURED by the
       same loop as every other pin gap.  A non-zero ``start_rate`` also gives
       the knot-0 window its own width, the whole gap to its neighbouring pin
       (I-PLAN-11 corollary, 2026-10-22 — see ``L0_carried`` below): the shared
       ``L`` is capped by the narrowest gap ANYWHERE in the window, which on a
       mid-transit re-aim squeezed the handover into the knots before the dive.

    Returns the last attempt whichever way the loop exits; when the pins are too
    close together for any width to bound the join, the cap is what gives and
    ``validate_cycle`` is what refuses. That is the same honesty the rate limit
    already carries (see :data:`_SLEW_SWEEPS`).
    """
    n = int(raw.shape[0])
    anchor_set = {j for j, _ in anchors}
    if n < 3 or accel_cap <= 0.0:
        out = raw.astype(float, copy=True)
        for j, v in anchors:
            out[j] = v
        return _rate_limit_sweeps(out, anchor_set, rate_step)

    budget = accel_cap * dt * dt                      # allowed |Δ²tilt| per knot²
    # allowed |Δ³tilt| per knot³ (0.0 when the jerk bound is disabled)
    budget_j = max(jerk_cap, 0.0) * dt * dt * dt
    # Mechanism 1: the smoother's own second difference, |Δ²| <= 4·max|x|/(h+1)².
    half = int(np.ceil(2.0 * np.sqrt(max(tilt_cap, 1e-12) / budget))) - 1
    if budget_j > 0.0:
        # ...and its third, |Δ³| <= 8·max|x|/(h+1)², sized off the series in hand
        # (see the docstring: tilt_cap here would out-smooth the window).
        amp = float(np.hypot(raw[:, 0], raw[:, 1]).max())
        half = max(half, int(np.ceil(
            np.sqrt(_SMOOTH_JERK_COEFF * max(amp, 1e-12) / budget_j))) - 1)

    idx = np.arange(n, dtype=float)
    # The blend weights must sum to <= 1 — that is what makes each knot a convex
    # combination, and therefore what preserves BOTH the cap and the pins.  Window
    # ``j`` reaches ``|k − j| < L``.  For two anchors ``a < b`` the sum at
    # ``k = a + x·L`` is ``S(1 − x) + S(x − (s − 1))`` with ``s = (b − a)/L``, and
    # because ``S`` is increasing with ``S(u) + S(1 − u) = 1``, that is ``<= 1``
    # for every ``s >= 1``.  So the windows may OVERLAP freely as long as
    # ``L <= b − a``, and at exactly that width each is still zero at the other's
    # pin.  (Demanding disjoint supports instead — ``L <= (b − a)/2`` — halves the
    # width and therefore QUADRUPLES the blend's curvature; measured on the WP4
    # fixtures that alone was the difference between holding the cap and missing
    # it by 2.5×.)  Only gaps BETWEEN anchors constrain L: a window running off
    # either end of the array simply truncates, with no other anchor out there.
    order = sorted(anchor_set)
    inner = [float(b - a) for a, b in zip(order, order[1:])]
    blend_max = max(1.0, float(min(inner)) if inner else float(n))
    half_max = max(0, n // 2)

    smoothed = {}
    # The knot-0 anchor's target series: the constant pin, or (I-PLAN-11) the
    # ramp at the carried rate, projected onto the cap disc so the blend stays a
    # convex combination of in-disc points.  Only knot 0 can carry a rate: it is
    # the only pin that abuts a window already streaming.
    targets = {j: np.repeat(np.asarray(v, dtype=float)[None, :], n, axis=0)
               for j, v in anchors}
    if start_rate is not None and 0 in targets:
        ramp = (targets[0] + (idx * dt)[:, None]
                * np.asarray(start_rate, dtype=float)[None, :])
        targets[0] = _project_to_disc(ramp, np.zeros(2), tilt_cap)
    # I-PLAN-11 corollary (2026-10-22): a knot-0 pin that CARRIES a rate gets its
    # own blend width, the whole gap to its neighbouring pin, instead of the shared
    # ``L`` (which ``blend_max`` couples to the NARROWEST gap anywhere in the
    # window — on a mid-transit hop re-aim that is the catch -> release gap, 11
    # knots, nothing to do with the seam).  The handover from the head's motion to
    # the new solution then spreads over the whole transit left (curvature ~
    # gap/L², jerk ~ gap/L³) instead of being squeezed into the knots just before
    # the dive, where the banking objective is itself swinging (it saturates the
    # cap while the cup accelerates at ~g).  Convexity survives: each window is
    # still no wider than its gap to every neighbour, so the overlapping weights
    # sum to <= 1 (the S(u) + S(1 − u) = 1 argument below, per anchor), and the
    # neighbour's pin is untouched (W0 = 0 there).  A ZERO rate (every rest seam)
    # keeps the shared width, bit-identically.  MEASURED (probe
    # scratchpad/hand/proto_a.py, hop 250 mm / apex 0.9 / dwell 0.27, legs
    # 350/5000/200k): mid-transit re-aims 21/80 -> 66/80 accepted, 0 regressions
    # over 101 + 60 early-lead rows, columns identical row for row.
    L0_carried = None
    if (start_rate is not None and 0 in targets
            and np.any(np.asarray(start_rate, dtype=float) != 0.0)):
        right = [float(b) for b in sorted(anchor_set) if b > 0]
        L0_carried = right[0] if right else float(n)

    def _attempt(h: int, scale: float):
        """One shaped schedule at kernel half-width ``h`` and blend scale ``scale``.

        Returns ``(out, ok, L, score, excess)``.  ``scale`` multiplies the analytic blend width,
        and ``scale = 0`` means "the floor" — the narrowest admissible blend.
        """
        sm = smoothed.get(h)
        if sm is None:
            sm = _triangular_smooth(raw, h)
            smoothed[h] = sm
        # Mechanism 2: the blend window's curvature, ``gap·S''max/L² <= budget``.
        # The gap is measured against the SMOOTHED series, not the raw one, because
        # that is the distance the blend actually has to close — and it GROWS with
        # ``h`` (a heavier smoother pulls the schedule further from a pin it is not
        # allowed to move). Sizing L off ``raw`` instead reads the gap at ``h = 0``
        # and under-widens by up to 2× on exactly the cases that need it most.
        pin_gap = max((float(np.hypot(*(np.asarray(v, dtype=float) - sm[j])))
                       for j, v in anchors), default=0.0)
        # NO ``ceil`` on either request: ``L`` is a divisor inside the smoothstep,
        # not an index, so it may be fractional — and rounding it up was the
        # quantiser that made the achieved jerk jump between branches (see
        # :data:`_TILT_BISECT_STEPS`).  ``scale`` is what the search below turns:
        # the estimate bounds the window's OWN curvature and ignores the cross
        # term ``2·W'·sm'``, which is real wherever the smoothed series is still
        # moving under the window.
        want = np.sqrt(pin_gap * _BLEND_CURVATURE_MAX / budget)
        if budget_j > 0.0:
            want = max(want, (pin_gap * _BLEND_JERK_MAX / budget_j) ** (1.0 / 3.0))
        L = float(min(max(scale * want, _TILT_BLEND_MIN_KNOTS), blend_max))
        weight = np.zeros(n)
        out = sm.astype(float, copy=True)
        for j, v in anchors:
            Lj = (max(L, L0_carried) if (j == 0 and L0_carried is not None)
                  else L)
            w = _smoothstep(1.0 - np.abs(idx - j) / Lj)
            out += w[:, None] * (targets[j] - sm)
            weight += w
        # Belt and braces: with L <= b − a the overlapping sum is exactly
        # S(x) + S(1−x) = 1 at worst, so this never fires — but a caller-supplied
        # anchor set is data, and a weight above 1 would leave the convex hull
        # (and the cap with it).
        if float(weight.max()) > 1.0 + 1e-9:       # pragma: no cover - unreachable
            raise AssertionError("tilt blend windows overlap: %.6f" % weight.max())
        for j, v in anchors:
            out[j] = v
        out = _rate_limit_sweeps(out, anchor_set, rate_step)
        # The score is the worse of the two constraints as a RATIO of its
        # bound, so <= 1 is "inside" and, when nothing is inside, the smallest
        # score is the least-bad schedule — see the docstring's closing note.
        # The jerk constraint is the tilt's own Leg jerk READ ON THE REALISED
        # CURVE, the Hermite the gate differences (BUG-159), on the series just
        # produced: the guarantee.  The rad/s³ cap and the analytic widths only
        # size the first guess (see :func:`_tilt_jerk_lever_mm`).
        score = _max_tilt_accel(out, dt) / accel_cap
        # Summed excess over budget, in budget units: the acceleration's one
        # read plus every jerk read.  Only the all-over-budget fall-through
        # below reads it.
        excess = max(0.0, score - 1.0)
        if jerk_budget_mm > 0.0 and realised_terms is not None:
            reads = _tilt_realised_leg_jerk_reads(
                out, dt, realised_terms, seed_at_rest)
            if reads.shape[0]:
                score = max(score, float(reads.max()) / jerk_budget_mm)
                excess += float(np.sum(np.maximum(
                    0.0, reads / jerk_budget_mm - 1.0)))
        return out, bool(score <= 1.0), L, float(score), float(excess)

    # The FLOOR first.  The analytic widths bound each mechanism separately and
    # ignore the cross term, so they are an over-estimate by a factor that varies
    # with the pin gap — accepting them makes the achieved jerk a function of how
    # conservative the estimate happened to be at this aim rather than of the cap.
    # Probing the narrowest admissible blend first costs nothing when it is also
    # the analytic width (every small-aim case: ``want`` is below the floor), and
    # it is what turns the search into a SATURATION: below the cap the floor's own
    # schedule is returned and the achieved jerk rises with the aim; above it, the
    # bisection lands on the cap and it stops rising.
    h = int(min(max(half, 0), half_max))
    out, ok, L, score, excess = _attempt(h, 0.0)
    if ok:
        return out
    tried = [(out, score, excess)]       # in widening order; the last is widest
    lo_scale, lo_h = 0.0, h              # widest KNOWN-FAILING …
    boost = 1.0
    for _ in range(_TILT_WIDEN_ATTEMPTS - 1):
        out, ok, L, score, excess = _attempt(h, boost)
        tried.append((out, score, excess))
        if ok:
            if lo_h != h:
                # The kernel widened between the failing and the passing attempt,
                # so a scale bisection would interpolate the wrong axis: ``half``
                # is an integer kernel size and cannot take a fractional value.
                # Take the passing schedule.  This is the one branch where the
                # width — and so the achieved jerk — is still quantised; it is
                # reached only when the SMOOTHER, not the blend, is the binding
                # mechanism (the measured R3 grid never reaches it).
                return out
            # … and bisect down to it, so the schedule sits AT the cap.
            hi_scale, best = boost, out
            for _ in range(_TILT_BISECT_STEPS):
                mid = 0.5 * (lo_scale + hi_scale)
                mid_out, mid_ok, _L, _s, _x = _attempt(h, mid)
                if mid_ok:
                    hi_scale, best = mid, mid_out
                else:
                    lo_scale = mid
            return best
        if h >= half_max and L >= blend_max:
            break
        lo_scale, lo_h = boost, h
        half = max(h + 1, int(np.ceil(h * 1.4)))
        h = int(min(max(half, 0), half_max))
        boost *= 1.4
    # Nothing satisfied the constraints.  Make sure the WIDEST admissible
    # schedule is among the ones tried — the ladder is a bounded geometric walk
    # from the analytic estimate, so where the constraint set is empty the rung
    # it happens to stop on is an artefact of where it started — and then return
    # the attempt that violates least.  ``validate_cycle`` is still the authority
    # on whether that is good enough; this only stops the routine from handing
    # back a needlessly rough schedule when it already knows it is over budget.
    if h < half_max or L < blend_max:
        out, ok, L, score, excess = _attempt(half_max, float(n))
        if ok:
            return out
        tried.append((out, score, excess))
    return _least_bad_attempt(tried)


def _as_tilt_pair(value, name: str) -> np.ndarray:
    arr = np.asarray(value, dtype=float).reshape(-1)
    if arr.shape != (2,):
        raise ValueError(f"{name} must be an (rx, ry) pair, got shape "
                         f"{np.shape(value)}")
    if not np.all(np.isfinite(arr)):
        raise ValueError(f"{name} must be finite, got {arr.tolist()}")
    return arr


def _smooth_slew(start: np.ndarray, end: np.ndarray, n: int, dt: float,
                 cfg, *, checked: bool = True,
                 start_rate=None) -> np.ndarray:
    """Quintic-smoothstep tilt ramp from ``start`` to ``end`` over ``n`` knots.

    The attitude-bearing REST's schedule (the PRE-TILT that puts the platform at
    the receive tilt before a BB arrival, and the DECAY REST that takes it back
    to level afterwards).  ``s(u) = 6u⁵ − 15u⁴ + 10u³`` has zero first AND
    second derivative at both ends, so the tilt leaves rest and arrives at rest
    with no corner: peak rate ``1.875·|Δ|/T``, peak acceleration
    ``5.774·|Δ|/T²``.

    **Why not the rate-limited ramp the zero-banking branch already produces.**
    That branch holds the terminal constant at every knot and lets
    :func:`_rate_limit_sweeps` back a straight line out of it, which slews at
    exactly the cap and then STOPS within one knot — the WP3 failure this
    module's docstring records: 3.0 rad/s arriving with 240 rad/s², which
    ``decompose`` turns into 104k mm/s² of leg acceleration through the 744.3 mm
    lever.  A 12° pre-tilt over 1.0 s is 0.21 rad, so the corner of a linear
    ramp alone is 8.4 rad/s² at ``dt = 0.025``; the smoothstep's peak is
    1.21 rad/s² spread over the whole window.

    Both caps are CHECKED, not clipped: a window too short for the requested
    attitude change is refused with the period it would need, rather than
    silently clipped back into the corner this function exists to avoid.

    **Which slews are checked — two rules (normative, R5 2026-09-30).**  A slew
    inside an attitude-bearing REST (``CycleGoals.rest_tilt``: the pre-tilt and
    the decay) is CHECKED against both caps, as above, and ``validate_cycle``
    gates the legs as well.  The re-level slew of a held catch that carries its
    throw (a STEADY with ``CycleGoals.hold_tilt``: held through the touch-down,
    then back to the take-off tilt by the release) is NOT checked
    (``checked=False``) — the rule a LAUNCH from a tilted seed already follows:
    the budget SHAPES the schedule (the slew spans every knot the window has
    after the touch-down, the longest and so the gentlest quintic it can be) and
    ``feasibility.validate_cycle``, the measured legs at 100 % of the sitting
    limits, REFUSES.  Why the two differ: the caps are a static-lever model —
    the cup at the TOP of the hand band (:data:`TILT_ACCEL_LEVER_MM`, 469 mm)
    with half the leg-acceleration limit reserved for translation — and on this
    move it over-refuses by ~4×: the legs ran at 1135 of 5000 mm/s² (23 %)
    through the 0.5 s 12° re-tilt REST, the shortest the cap allows (R5 probe,
    2026-09-30), and every fused catch-with-throw with a dwell ≤ 0.40 s refused
    ``TILT_PIN`` although its legs pass (scratchpad ``probe_fused_ct.out``).
    The gate that protects the machine is ``validate_cycle``, and it stays on
    every path.

    **``start_rate`` — the carried seam rate (I-PLAN-11, extended 2026-10-23).**
    A pre-tilt REST spliced onto a head that is still moving (a cross-site
    opening/bridge REST unwinding its bank in its last knots, head ry rate
    -0.016..-0.16 rad/s) must open at the head's tilt RATE as well as its value,
    or the seam is a platform-velocity step through the lever (0.9-5.9 mm/s of
    pose x at live ``k_s`` 63-66) that ``_seam_velocity`` splits into a knot-
    acceleration jump at ``k_s-1``: ``LIMIT_JERK`` 219k / 262k at view
    ``t = 0.025``.  With a rate ``r0`` the slew is the quintic PLUS the
    rate-carrying Hermite basis ``r0·T·h(u)``, ``h = u − 6u³ + 8u⁴ − 3u⁵``:
    ``h(0) = h(1) = 0``, ``h'(0) = 1``, ``h'(1) = h''(0) = h''(1) = 0`` — so the
    window opens at ``start`` with rate ``r0`` and zero acceleration and still
    lands EXACTLY on ``end`` at rest.  The added term is inside every check
    below (rate, acceleration and the ``max_tilt_deg`` disc are evaluated on
    the COMBINED profile, densely, not on the quintic's closed form), so a
    window too short for the carried rate is refused, never clipped.  ``None``
    or an all-zero rate takes the quintic path unchanged, bit-for-bit — the
    decay REST and every rest seam.
    """
    if start_rate is not None:
        r0 = np.asarray(start_rate, dtype=float).reshape(2)
        if np.any(r0 != 0.0) and n >= 2:
            return _smooth_slew_carried(start, end, n, dt, cfg, r0,
                                        checked=checked)
    start = np.asarray(start, dtype=float).reshape(2)
    end = np.asarray(end, dtype=float).reshape(2)
    delta = end - start
    mag = float(np.hypot(delta[0], delta[1]))
    if n < 2 or mag < 1e-15:
        return np.repeat(end[None, :], max(n, 1), axis=0)
    T = float(n - 1) * float(dt)
    rate_cap = float(cfg.tilt_rate_limit_rad_s)
    accel_cap = float(cfg.tilt_accel_limit_rad_s2)
    peak_rate = 1.875 * mag / T
    peak_acc = 5.7735026918962575 * mag / (T * T)
    if checked and rate_cap > 0.0 and peak_rate > rate_cap * (1.0 + 1e-9):
        raise ValueError(
            "a %.3f° attitude change over %.3f s needs %.3f rad/s of tilt rate, "
            "past the %.3f rad/s limit — give the REST at least %.3f s."
            % (np.degrees(mag), T, peak_rate, rate_cap, 1.875 * mag / rate_cap))
    if checked and accel_cap > 0.0 and peak_acc > accel_cap * (1.0 + 1e-9):
        raise ValueError(
            "a %.3f° attitude change over %.3f s needs %.3f rad/s² of tilt "
            "acceleration, past the %.3f rad/s² limit (the leg-acceleration "
            "budget through the 744.3 mm lever) — give the REST at least %.3f s."
            % (np.degrees(mag), T, peak_acc, accel_cap,
               np.sqrt(5.7735026918962575 * mag / accel_cap)))
    u = np.linspace(0.0, 1.0, n)
    ss = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    return start[None, :] + ss[:, None] * delta[None, :]


#: Samples per window for the carried-rate slew's cap checks (the closed-form
#: peaks of the bare quintic do not hold once the rate term is added).
_CARRIED_SLEW_CHECK_SAMPLES = 2001


def _smooth_slew_carried(start: np.ndarray, end: np.ndarray, n: int,
                         dt: float, cfg, r0: np.ndarray, *,
                         checked: bool = True) -> np.ndarray:
    """:func:`_smooth_slew` with a non-zero knot-0 rate ``r0`` (I-PLAN-11).

    ``θ(u) = start + s(u)·Δ + r0·T·h(u)``, ``s = 6u⁵ − 15u⁴ + 10u³``,
    ``h = u − 6u³ + 8u⁴ − 3u⁵``; ``u = t/T``.  Rate ``θ' = s'·Δ/T + h'·r0``,
    acceleration ``θ'' = s''·Δ/T² + h''·r0/T``.  The rate, acceleration and
    disc checks run on a dense sample of THIS profile (the vector norm, never
    per axis), so the added term is inside them rather than after them.
    """
    start = np.asarray(start, dtype=float).reshape(2)
    end = np.asarray(end, dtype=float).reshape(2)
    delta = end - start
    T = float(n - 1) * float(dt)
    if checked:
        rate_cap = float(cfg.tilt_rate_limit_rad_s)
        accel_cap = float(cfg.tilt_accel_limit_rad_s2)
        disc = np.radians(float(cfg.max_tilt_deg))
        w = np.linspace(0.0, 1.0, _CARRIED_SLEW_CHECK_SAMPLES)
        ds = 30.0 * w * w * (1.0 - w) ** 2
        dds = 60.0 * w * (1.0 - w) * (1.0 - 2.0 * w)
        dh = (1.0 - w) ** 2 * (1.0 + 2.0 * w - 15.0 * w * w)
        ddh = -36.0 * w + 96.0 * w * w - 60.0 * w ** 3
        sw = w * w * w * (10.0 + w * (-15.0 + 6.0 * w))
        hw = w - 6.0 * w ** 3 + 8.0 * w ** 4 - 3.0 * w ** 5
        rate = ds[:, None] * (delta / T)[None, :] + dh[:, None] * r0[None, :]
        acc = (dds[:, None] * (delta / (T * T))[None, :]
               + ddh[:, None] * (r0 / T)[None, :])
        pos = (start[None, :] + sw[:, None] * delta[None, :]
               + (T * hw)[:, None] * r0[None, :])
        peak_rate = float(np.max(np.hypot(rate[:, 0], rate[:, 1])))
        peak_acc = float(np.max(np.hypot(acc[:, 0], acc[:, 1])))
        peak_tilt = float(np.max(np.hypot(pos[:, 0], pos[:, 1])))
        r0_mag = float(np.hypot(r0[0], r0[1]))
        if rate_cap > 0.0 and peak_rate > rate_cap * (1.0 + 1e-9):
            raise ValueError(
                "a %.3f° attitude change over %.3f s opening at the head's "
                "%.4f rad/s needs %.3f rad/s of tilt rate, past the %.3f rad/s "
                "limit — give the REST a longer window."
                % (np.degrees(float(np.hypot(*delta))), T, r0_mag, peak_rate,
                   rate_cap))
        if accel_cap > 0.0 and peak_acc > accel_cap * (1.0 + 1e-9):
            raise ValueError(
                "a %.3f° attitude change over %.3f s opening at the head's "
                "%.4f rad/s needs %.3f rad/s² of tilt acceleration, past the "
                "%.3f rad/s² limit (the leg-acceleration budget through the "
                "744.3 mm lever) — give the REST a longer window."
                % (np.degrees(float(np.hypot(*delta))), T, r0_mag, peak_acc,
                   accel_cap))
        if peak_tilt > disc * (1.0 + 1e-9) + 1e-12:
            raise ValueError(
                "the slew opening at the head's %.4f rad/s overshoots to "
                "%.3f° from vertical, past the %s° usable ceiling — the carried "
                "rate points out of the cone; give the REST a longer window or "
                "splice it after the head settles."
                % (r0_mag, np.degrees(peak_tilt), cfg.max_tilt_deg))
    u = np.linspace(0.0, 1.0, n)
    ss = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
    hv = T * (u - 6.0 * u ** 3 + 8.0 * u ** 4 - 3.0 * u ** 5)
    out = start[None, :] + ss[:, None] * delta[None, :] + hv[:, None] * r0[None, :]
    # The terminal knot is the pin: exact, not a rounding of h(1) = 0.
    out[0] = start
    out[-1] = end
    return out


# ── The PRESCRIBED tilt series — the `pose` planner's schedule (two-ball-oval P3)

def _quintic_bridge(t: np.ndarray, T: float, p0: np.ndarray, v0: np.ndarray,
                    p1: np.ndarray) -> np.ndarray:
    """``(m, 2)`` quintic from ``(p0, v0, 0)`` at ``t = 0`` to ``(p1, 0, 0)`` at
    ``t = T``, evaluated at ``t`` (clipped to ``[0, T]``).

    ``p(t) = p0 + v0·t + c3·t³ + c4·t⁴ + c5·t⁵``; the three terminal conditions
    fix ``(c3, c4, c5)`` per axis.  With ``v0 = 0`` it is exactly the
    ``6u⁵ − 15u⁴ + 10u³`` smoothstep :func:`_smooth_slew` uses, so the pose
    planner's sweeps and the attitude-bearing REST's slews are one family; with
    a non-zero ``v0`` it is the C1 seam I-PLAN-11 asks of a spliced window (the
    seed's tilt RATE is honoured at knot 0, the way :func:`_smooth_slew_carried`
    honours it).
    """
    return _quintic_eval(t, T, p0, v0, _quintic_coeffs(T, p0, v0, p1))


def _quintic_coeffs(T: float, p0: np.ndarray, v0: np.ndarray,
                    p1: np.ndarray) -> np.ndarray:
    """``(c3, c4, c5)`` per axis, ``(3, 2)``, for :func:`_quintic_bridge` — solved
    ONCE per sweep segment at :func:`prescribed_tilt_fn` construction (the pose
    planner evaluates the series ~10 times per window; a 3x3 solve per
    evaluation was 4 ms of the window's budget)."""
    T = float(T)
    d = p1 - p0 - v0 * T
    M = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]])
    rhs = np.stack([d, -v0, np.zeros_like(v0)], axis=0)          # (3, 2)
    return np.linalg.solve(M, rhs)                               # (3, 2)


def _quintic_eval(t, T: float, p0: np.ndarray, v0: np.ndarray,
                  c: np.ndarray) -> np.ndarray:
    """Evaluate :func:`_quintic_bridge`'s polynomial from precomputed ``c``."""
    tt = np.clip(np.asarray(t, dtype=float), 0.0, float(T))[:, None]
    return (p0[None, :] + v0[None, :] * tt + c[0][None, :] * tt ** 3
            + c[1][None, :] * tt ** 4 + c[2][None, :] * tt ** 5)


def prescribed_tilt_fn(n_steps: int, dt: float, k_td: int, start_tilt,
                       receive_tilt, throw_tilt, *, h_pre: int,
                       h_catch_pre: int, h_catch_post: int,
                       start_rate=None, h_post: int = 0,
                       max_tilt_deg: float = tilt_geometry.MAX_TILT_DEG):
    """The `pose` planner's tilt series as a CALLABLE of time ``t_s`` → ``(m, 2)``.

    The folded STEADY window (catch at ``k_td``, release at knot ``n_steps``)
    gets a PRESCRIBED attitude — known before the QP, because every pin depends
    only on the event velocities — so the QP can carry the tilt's lever motion
    inside its leg-jerk objective and its C-CUP-4 rows, and the realisation
    uses the SAME series (sampled at the knots) instead of
    :func:`tilt_schedule`'s banking objective.  Plan two-ball-oval § 2.3:

    * hold the seam pin ``start_tilt`` over ``[0, a]`` (``a = h_post`` knots;
      0 by default — a non-zero ``start_rate`` needs ``a == 0``);
    * sweep seam → receive over ``[a, c0]``, ``c0 = k_td − h_catch_pre``
      (:func:`_quintic_bridge`, C1 at the seed);
    * HOLD the receive pin over ``[c0, c1]``, ``c1 = k_td + h_catch_post``;
    * sweep receive → throw over ``[c1, b]``, ``b = n_steps − h_pre``
      (the carry bank: the smoothstep between the two event tilts, and
      nothing more — decision 20);
    * HOLD the throw pin over ``[b, n_steps]`` (the pre-release knots, where the
      composition's ``3·v_z·axis''`` term would turn any tilt acceleration
      into centroid jerk while the stroke runs at 4 m/s — ticket 11).

    Every sweep arrives at its pin with zero rate AND zero acceleration (the
    quintic's property), which is why the catch holds default to 0 (owner,
    2026-10-23: 2/1 cost 10–13 % of carry jerk for nothing the ball can feel).
    A window too short for a sweep (``c0 <= a`` or ``b <= c1``) is refused with
    ``ValueError`` naming the hold, never squeezed — ``unified_cycle`` maps it
    to the ``POSE_WINDOW`` refusal.  Pins outside the usable ceiling raise too
    (the ``tilt_schedule`` rule).  The returned callable carries the knot map as
    ``fn.knots == (a, c0, c1, b)``.
    """
    n = int(n_steps)
    dt = float(dt)
    k_td = int(k_td)
    if n < 2 or not dt > 0.0:
        raise ValueError("prescribed_tilt_fn needs n_steps >= 2 and dt > 0, got "
                         "%d / %r" % (n, dt))
    if not 1 <= k_td <= n - 1:
        raise ValueError("the catch knot must lie inside the window (1 <= k_td "
                         "<= n - 1), got k_td %d for n %d" % (k_td, n))
    start = _as_tilt_pair(start_tilt, 'start_tilt')
    recv = _as_tilt_pair(receive_tilt, 'receive_tilt')
    thr = _as_tilt_pair(throw_tilt, 'throw_tilt')
    cap = np.radians(float(max_tilt_deg)) * (1.0 + 1e-9)
    for name, pin in (('start_tilt', start), ('receive_tilt', recv),
                      ('throw_tilt', thr)):
        if float(np.hypot(*pin)) > cap:
            raise ValueError("%s %.3f deg is outside the usable %.1f deg cone"
                             % (name, np.degrees(np.hypot(*pin)), max_tilt_deg))
    rate = (np.zeros(2) if start_rate is None
            else _as_tilt_pair(start_rate, 'start_rate'))
    a = int(h_post)
    c0 = k_td - int(h_catch_pre)
    c1 = k_td + int(h_catch_post)
    b = n - int(h_pre)
    if a < 0 or int(h_catch_pre) < 0 or int(h_catch_post) < 0 or int(h_pre) < 0:
        raise ValueError("hold lengths must be >= 0, got h_post %d h_catch_pre "
                         "%d h_catch_post %d h_pre %d"
                         % (a, int(h_catch_pre), int(h_catch_post), int(h_pre)))
    if a > 0 and float(np.max(np.abs(rate))) > 0.0:
        raise ValueError("a seam hold (h_post %d) cannot start from a moving "
                         "tilt (start_rate %s rad/s)" % (a, rate.tolist()))
    if c0 <= a:
        raise ValueError(
            "no knots left for the seam -> receive sweep: the catch at knot %d "
            "with a %d-knot receive hold before it (h_catch_pre) and a %d-knot "
            "seam hold (h_post) leaves the sweep [%d, %d]"
            % (k_td, int(h_catch_pre), a, a, c0))
    if b <= c1:
        raise ValueError(
            "no knots left for the receive -> throw sweep (the carry bank): the "
            "catch at knot %d with a %d-knot receive hold after it (h_catch_post) "
            "and a %d-knot throw hold before the release at knot %d (h_pre) "
            "leaves the sweep [%d, %d]"
            % (k_td, int(h_catch_post), int(h_pre), n, c1, b))
    t_a, t_c0, t_c1, t_b = a * dt, c0 * dt, c1 * dt, b * dt
    zero_rate = np.zeros(2)
    coef_1 = _quintic_coeffs(t_c0 - t_a, start, rate, recv)
    coef_2 = _quintic_coeffs(t_b - t_c1, recv, zero_rate, thr)

    def fn(t_s):
        t = np.asarray(t_s, dtype=float).reshape(-1)
        out = np.empty((t.size, 2))
        m0 = t <= t_a
        m1 = (t > t_a) & (t <= t_c0)
        m2 = (t > t_c0) & (t <= t_c1)
        m3 = (t > t_c1) & (t <= t_b)
        m4 = t > t_b
        if m0.any():
            out[m0] = start[None, :] + rate[None, :] * t[m0, None]
        if m1.any():
            out[m1] = _quintic_eval(t[m1] - t_a, t_c0 - t_a, start, rate, coef_1)
        if m2.any():
            out[m2] = recv
        if m3.any():
            out[m3] = _quintic_eval(t[m3] - t_c1, t_b - t_c1, recv, zero_rate, coef_2)
        if m4.any():
            out[m4] = thr
        return out

    fn.knots = (a, c0, c1, b)
    fn.pins = (start.copy(), recv.copy(), thr.copy())
    return fn


def tilt_schedule(cup_plan, receive_tilt, throw_tilt, cfg=None, *,
                  start_tilt=None, rest_slew=False,
                  held_from_k=None, start_tilt_rate=None,
                  seed_at_rest: bool = False, geom=None) -> np.ndarray:
    """Per-knot cup tilt ``(rx, ry)`` for ``cup_plan``.  Returns an ``(n, 2)`` array.

    **Banking (``cfg.banking_enabled``, the default).**  A ball resting in the cup
    feels the specific force ``g − a_cup`` — real gravity plus the pseudo-force of
    the cup's own acceleration.  Point the cup's up-axis anti-parallel to that
    field and the ball is pressed straight down the cup axis with zero lateral
    component, exactly the invariant :func:`tilt_geometry.tilt_to_receive` already
    encodes for the *arrival velocity* at a catch.  So the banking tilt is simply
    ``tilt_to_receive(g − a_cup)``: at ``a_cup = 0`` it returns level, and it
    inherits that function's ``max_tilt_deg`` saturation and its degenerate-input
    guards for free.  (The plan's prose says "the cup axis tracks
    ``normalize(g − a_cup)``" — that vector is apparent *down*; the cup axis is
    apparent *up*, which is what ``tilt_to_receive`` produces.)

    **...but only where that field can seat a ball (C-CUP-1).**  The prescription
    is evaluated ONLY at knots whose seating force ``s = g + a_cup,z`` reaches
    ``cfg.banking_seating_min_g · g``; elsewhere the schedule carries the last
    valid attitude.  Without the gate the pre-catch dive (1.2–2.8 g) and the
    post-release free fall hand ``tilt_to_receive`` a field with no seating
    component at all, and it answers with its 12° clamp at an azimuth read off
    the NORMALISED lateral residual — full-scale tilt for a 0.4 milli-g residual
    and for a 60 milli-g one alike.  :func:`_banking_raw` carries the rule, the
    measurement behind it, and the no-predecessor case.

    **``rest_slew`` — the attitude-bearing REST.**  Zero banking, but the window
    is a SLEW from ``start_tilt`` to ``throw_tilt`` rather than a hold: the
    pre-tilt that puts the platform at the receive attitude before a BB arrival,
    and the decay back to level after the seat.  See :func:`_smooth_slew` for why
    it is a quintic smoothstep and not the rate-limited ramp the branch below
    produces.

    **``held_from_k`` — the held catch that carries its throw.**  Zero banking,
    and the schedule is known before the QP because it depends only on the
    knots: ``receive_tilt`` CONSTANT from ``held_from_k`` through ``catch_k + 1``
    (the QP's held span ``[held_from_k, catch_k]`` slaves the cup's lateral
    channel to the stroke on the premise that the attitude does not move, and
    its last jerk knot drives the interval that holds the touch-down), then the
    quintic :func:`_smooth_slew` to ``throw_tilt``, landing
    :data:`HELD_SLEW_LANDS_BEFORE_RELEASE_KNOTS` knots before the release knot
    (so the release knot's differenced velocity is the slew's true zero) —
    UNCHECKED against the tilt caps, the rule that function's docstring states.
    Measured (scratchpad ``probe_fused_ct.out``, 2026-09-30): starting the slew
    at the touch-down beats holding it longer (2-8 extra knots gave LIMIT_VEL
    347-1168 mm/s at a 0.30 s dwell) and a bang-bang slew is worse on the gate
    (LIMIT_ACC 5153 against the quintic's LIMIT_JERK 312k).  Only
    ``held_from_k == 0`` is built — the seed already at the held attitude; the
    capture slew INTO the attitude (``> 0``) is refused by the QP before this
    runs, so reaching it here is a caller bug.

    **Zero banking.**  No apparent-gravity content at all: hold ``receive_tilt``
    through the catch knot and ``throw_tilt`` after it.  When the two are equal the
    result is exactly that constant at every knot — the legacy single-tilt
    realisation, and the input the ``realize_tilted`` parity test drives.

    **Pins beat the rate limit.**  The catch knot gets ``receive_tilt`` and the
    final (release) knot gets ``throw_tilt``, exactly, always — they are set before
    the slew passes and no pass ever touches a pinned knot.  The rate limit is then
    imposed by alternating backward and forward sweeps (:data:`_SLEW_SWEEPS`): the
    backward sweep is the *lookahead* that makes the schedule bend toward a pin
    over several knots instead of jumping to it at the last one, the forward sweep
    bounds each knot against its predecessor, and the pair is run to convergence.
    When the pins are too far apart to join at the rate limit there is nothing to
    converge to; the schedule settles between them and the rate limit is what
    gives.

    **The rate limit does not bound the machine; the accel limit does.**  A
    rate-limited schedule can slew at exactly its cap and then STOP within one
    knot, and WP3 measured precisely that: 3.0 rad/s of tilt velocity arriving
    with **240 rad/s²** of tilt acceleration, which ``decompose`` turns into
    104k–115k mm/s² of leg acceleration against a 5000 mm/s² sitting limit.  So
    the banking schedule is additionally bounded in its second difference by
    ``cfg.tilt_accel_limit_rad_s2`` (default derived from the leg-acceleration
    budget — see :data:`TILT_ACCEL_LIMIT_DEFAULT_RAD_S2`), which makes it C1 in
    the tilt vector.  :func:`_accel_bounded_schedule` carries the construction and
    why it is a smoother rather than another projection sweep.

    **Zero banking is untouched by that bound, deliberately.**  Its output is
    pinned bit-for-bit against ``realize_tilted`` (the Phase-1 acceptance bar), so
    the accel bound applies to banking-on paths only.

    **Every bound is on the tilt VECTOR (2-norm), never per axis.**  The 12°
    ceiling is a from-vertical *angle*, so bounding ``rx`` and ``ry`` independently
    does not bound it — a per-axis version of this leaked a saturated bank to
    12.12° (caught by ``test_banking_never_exceeds_the_12_degree_cap``).  Every
    slew move is toward a point already inside the cap disc, so the cap is
    preserved by convexity rather than by a re-clamp.  A pin outside the ceiling is
    a caller bug and raises — the pins are exact by contract, so the schedule
    cannot saturate them (the ``toss_release`` "gate the aim, don't rely on the
    clamp" precedent).

    **``start_tilt`` — the seam pin (``None`` by default, so every pre-existing
    caller is bit-identical).**  A window that abuts another one at knot 0 — the
    second half of a chained pair, or the tail of a mid-cycle re-plan — must
    start at the tilt the preceding window ENDED at, and the banking objective
    cannot supply it.  Two independent reasons:

    * At a release the cup is in free fall, so the apparent-gravity field
      ``g − a_cup`` is exactly ZERO and ``tilt_to_receive`` of it is LEVEL.  That
      is why the release knot is pinned to ``throw_tilt`` at the far end; the
      same degeneracy sits at knot 0 of the window that follows, so the same pin
      is needed there or the two windows disagree by the whole throw tilt
      (up to 12°) at one shared instant.
    * The disagreement is not cosmetic.  ``decompose`` turns a tilt into a
      centroid offset through the 744.3 mm ``CUP_TILT_CENTER_Z_MM`` lever, so a
      tilt step of θ at the seam is a centroid-xy step of ``arm·sin θ`` — tens of
      millimetres of leg position inside one 25 ms knot, which is a step command
      on six legs, the thing this stack refuses to emit anywhere else.

    **``start_tilt_rate`` — the seam pin's RATE (I-PLAN-11, ``None`` by default).**
    ``start_tilt`` makes the seam C0 in tilt; a window spliced onto a head that
    is still BANKING (a mid-transit re-aim or stop REST) must also open at the
    head's tilt RATE, or the schedule restarts the slew from rest there.  Through
    the ~245 mm arm that rate gap is a platform-velocity step at the seam
    (0.29 rad/s → ~71 mm/s on the 250 mm hop), which ``_seam_velocity``'s
    re-derivation splits into ~2.5k / 3.3k mm/s² knot-acceleration jumps at
    ``k_s ∓ 1`` — 400-470k mm/s³ of leg jerk against 200k.  Applied on the
    banking branch (the one a mid-transit head is on) via
    :func:`_accel_bounded_schedule`'s ``start_rate``; it needs ``start_tilt``.
    The ``rest_slew`` branch carries it too (extended 2026-10-23): the reload's
    pre-tilt REST is spliced onto a still-moving opening REST, and
    :func:`_smooth_slew`'s ``start_rate`` term opens it at the head's rate.  The
    held branch's seam is pinned by ``HOLD_TILT_SEAM_TOL_RAD`` and the
    two-constant branch is the parity-pinned legacy realisation; both ignore it.

    **``seed_at_rest`` and ``geom`` — what the jerk score reads (BUG-159).**  The
    banking branch scores its jerk on the curve the gate will read
    (:func:`_tilt_realised_leg_jerk_mmps3`), so it needs the knot-0 rate
    ``decompose`` will emit (zero for a rest seed, I-PLAN-17: pass the SAME
    ``seed_at_rest`` given to ``decompose``) and the Leg Jacobian (``geom``, the
    robot's ``StewartGeometry()`` when ``None``).  The other branches ignore both.

    The pins resolve in knot order with the terminal pin strongest: ``start_tilt``
    is applied first, then the catch pin, then the throw pin, so a collision (a
    catch on knot 0, or a single-knot plan) leaves the physically stronger pin
    standing rather than depending on list order.

    If ``catch_k`` coincides with the final knot the throw pin wins — release is
    the plan's terminal boundary condition and the next cycle chains off it.
    """
    cfg = RealizeConfig() if cfg is None else cfg
    acc = np.asarray(cup_plan.acc, dtype=float)
    if acc.ndim != 2 or acc.shape[1] != 3:
        raise ValueError(f"cup_plan.acc must be (n, 3), got {acc.shape}")
    n = int(acc.shape[0])
    if n < 1:
        raise ValueError("cup_plan must carry at least one knot")
    dt = float(cup_plan.dt)
    if not dt > 0.0:
        raise ValueError(f"cup_plan.dt must be > 0, got {dt}")
    catch_k = int(cup_plan.catch_k)

    recv = _as_tilt_pair(receive_tilt, 'receive_tilt')
    throw = _as_tilt_pair(throw_tilt, 'throw_tilt')
    start = (None if start_tilt is None
             else _as_tilt_pair(start_tilt, 'start_tilt'))
    start_rate = (None if start_tilt_rate is None
                  else _as_tilt_pair(start_tilt_rate, 'start_tilt_rate'))
    if start_rate is not None and start is None:
        raise ValueError("start_tilt_rate needs a start_tilt: a rate is a "
                         "boundary condition AT the seam pin")

    if held_from_k is not None and (cfg.banking_enabled or rest_slew):
        raise ValueError(
            "held_from_k is a zero-banking, non-REST schedule: the held attitude "
            "is the answer banking would give a second, disagreeing answer to, "
            "and a REST has no catch to hold it through.")
    if cfg.banking_enabled:
        raw = _banking_raw(acc, cfg, start)
    elif held_from_k is not None:
        if int(held_from_k) != 0:
            raise ValueError(
                "held_from_k %d: only the held span from knot 0 is built (the "
                "cup QP refuses a capture span, CATCH_AXIS)" % int(held_from_k))
        if not 0 <= catch_k < n - 1:
            raise ValueError(
                "a held catch that carries a throw needs its catch knot inside "
                "the window, got catch_k %d of %d knots" % (catch_k, n))
        k_lvl = catch_k + 1                   # the last knot held
        k_end = n - 1 - HELD_SLEW_LANDS_BEFORE_RELEASE_KNOTS
        raw = np.repeat(throw[None, :], n, axis=0)
        raw[:k_lvl] = recv
        raw[k_lvl:k_end + 1] = _smooth_slew(recv, throw, k_end - k_lvl + 1,
                                            dt, cfg, checked=False)
    elif rest_slew:
        # The attitude-bearing REST (``CycleGoals.rest_tilt``).  Gated on the new
        # flag so the zero-banking branch below stays the legacy two-constant
        # realisation the ``realize_tilted`` parity test pins bit-for-bit.
        if start is None:
            raise ValueError(
                "rest_slew needs a start_tilt: a REST that ENDS at a chosen "
                "attitude has to know the one it opens at, or the slew is a "
                "step at the seam.")
        # I-PLAN-11 (extended 2026-10-23): a pre-tilt REST spliced onto a head
        # still moving opens at the head's tilt RATE, not from rest.  None or
        # zero (a rest seam, the decay REST's fresh origin) is bit-identical.
        raw = _smooth_slew(start, throw, n, dt, cfg, start_rate=start_rate)
    else:
        idx = np.arange(n)
        raw = np.where((idx <= catch_k)[:, None], recv[None, :], throw[None, :])

    # Pins, weakest first so a collision leaves the stronger pin standing (see
    # the docstring): seam, then catch, then the terminal release.  The release
    # pin is unconditional; the catch pin only exists when the catch is a
    # distinct interior knot; the seam pin only when the caller supplied one.
    pinned = {}
    if start is not None:
        pinned[0] = start
    if 0 <= catch_k < n - 1:
        pinned[catch_k] = recv
    pinned[n - 1] = throw
    anchors = [(j, pinned[j]) for j in sorted(pinned)]
    anchor_set = set(pinned)

    cap = np.radians(float(cfg.max_tilt_deg))
    origin = np.zeros(2)
    checks = [('receive_tilt', recv), ('throw_tilt', throw)]
    if start is not None:
        checks.append(('start_tilt', start))
    for name, v in checks:
        mag = float(np.hypot(v[0], v[1]))
        if mag > cap * (1.0 + 1e-9) + 1e-12:
            raise ValueError(
                f"{name} is {np.degrees(mag):.3f}° from vertical, past the "
                f"{cfg.max_tilt_deg}° usable ceiling. The pins are exact, so the "
                "schedule cannot saturate them — gate the aim upstream (the "
                "toss_release precedent) instead of relying on a silent clamp.")

    out = _project_to_disc(raw.astype(float, copy=True), origin, cap)
    out = out.astype(float, copy=True)
    step = float(cfg.tilt_rate_limit_rad_s) * dt
    accel_cap = float(cfg.tilt_accel_limit_rad_s2)
    if cfg.banking_enabled and accel_cap > 0.0:
        # The accel bound reshapes the BANKING solution only.  The zero-banking
        # branch above is the legacy two-constant realisation, and its bit-for-bit
        # agreement with ``realize_tilted`` is the Phase-1 acceptance bar — a
        # smoother there would move the very series the parity test pins at
        # max |Δ| == 0.0.  A caller wanting a smooth handover between two
        # DIFFERENT constant tilts is asking for a banking schedule.
        # The rate sweeps run inside this call, on every widen attempt.
        #
        # The JERK bound.  ``cfg.tilt_jerk_limit_rad_s3`` carries the reserved
        # leg-jerk budget divided by the STATIC lever, so multiplying it back by
        # that lever recovers the budget in mm/s³ — and that budget is spent
        # against the tilt's own Leg jerk read on the REALISED curve, the Hermite
        # the gate differences (:func:`_tilt_realised_leg_jerk_mmps3`, BUG-159),
        # with the knot rates ``decompose`` will emit (``seed_at_rest``,
        # I-PLAN-17) and the true Leg Jacobian (``geom``; the robot's default
        # geometry when not given).  The rad/s³ cap through the per-cycle lever
        # estimate only sizes the widen loop's first guess; it is not scored.
        # The ACCEL cap is a second difference and the static lever is right for
        # it, so it is untouched.
        jerk_cap = float(cfg.tilt_jerk_limit_rad_s3)
        budget_mm = max(jerk_cap, 0.0) * TILT_ACCEL_LEVER_MM
        if jerk_cap > 0.0:
            jerk_cap = (min(jerk_cap,
                            budget_mm / _tilt_jerk_lever_mm(cup_plan, dt))
                        / _HERMITE_SPAN_JERK_PER_THIRD_DIFFERENCE)
        realised_terms = (_tilt_realised_terms(cup_plan, n, cfg, geom)
                          if budget_mm > 0.0 else None)
        return _accel_bounded_schedule(out, anchors, dt, accel_cap, cap, step,
                                       jerk_cap, budget_mm,
                                       start_rate=start_rate,
                                       realised_terms=realised_terms,
                                       seed_at_rest=bool(seed_at_rest))

    for j, v in anchors:
        out[j] = v
    return _rate_limit_sweeps(out, anchor_set, step)


# ── Decomposition ─────────────────────────────────────────────────────────────

#: How many knots before the release a held catch-with-throw's re-level slew
#: LANDS on the take-off tilt (``tilt_schedule``'s ``held_from_k`` branch).
#:
#: :func:`_knot_derivative`'s end value is the second-order one-sided stencil
#: over the LAST THREE knots, and a quintic that arrives at the release knot
#: approaches it as ``(1 − u)³``, which that stencil does not differentiate to
#: zero.  MEASURED (scratchpad ``probe_fb_seam.py``, 2026-09-30, 12° re-level
#: over 15 knots, R4 reload recipe): the release knot's pose velocity came out
#: at ry −0.036 rad/s and x +3.99 mm/s where the slew's true rate is 0, the
#: SETTLE tail seeded from it starts at 0, and ``extend``'s seam re-gate read
#: the emitter's Hermite across that knot at **315 107 mm/s³** of leg jerk
#: against the STEADY's own 133k — a velocity step the Teensy would stream.
#: Landing the slew two knots early makes the three stencil knots equal, so the
#: release knot's velocity is exactly the slew's zero and the seam is smooth.
#: It costs the slew two knots, which the dwell floor pays (unit F-b handoff).
HELD_SLEW_LANDS_BEFORE_RELEASE_KNOTS = 2


def _knot_derivative(values: np.ndarray, dt: float) -> np.ndarray:
    """Second-order knot derivative of a uniformly-spaced series (central inside,
    second-order one-sided at both ends).  Shape-preserving; zeros for n < 2."""
    a = np.asarray(values, dtype=float)
    n = a.shape[0]
    d = np.zeros_like(a)
    if n < 2:
        return d
    if n == 2:
        d[0] = d[1] = (a[1] - a[0]) / dt
        return d
    d[1:-1] = (a[2:] - a[:-2]) / (2.0 * dt)
    d[0] = (-3.0 * a[0] + 4.0 * a[1] - a[2]) / (2.0 * dt)
    d[-1] = (3.0 * a[-1] - 4.0 * a[-2] + a[-3]) / (2.0 * dt)
    return d


def _clamped_spline_rates(values: np.ndarray, dt: float, v_start: float,
                          v_end: float) -> np.ndarray:
    """Knot rates of the clamped cubic spline through a uniformly-spaced 1-D
    series: the end rates are ``v_start`` / ``v_end`` EXACTLY, and every
    interior knot k satisfies ``v[k-1] + 4 v[k] + v[k+1] = 3 (p[k+1] - p[k-1]) / dt``.

    That relation is exactly the condition that the two Hermite cubics meeting
    at knot k (``validate_cycle`` Pass 5's reconstruction from (position, rate))
    have the same acceleration there, so a series whose rates come from here
    carries no knot-acceleration step at any interior knot.  One Thomas sweep
    over the strictly diagonally dominant (1, 4, 1) system; no dependency.
    ``n < 3`` has no interior knot and returns just the pinned ends.
    """
    p = np.asarray(values, dtype=float)
    n = p.shape[0]
    out = np.empty(n, dtype=float)
    if n == 0:
        return out
    out[0] = v_start
    out[-1] = v_end
    if n < 3:
        return out
    rhs = (3.0 / dt) * (p[2:] - p[:-2])
    rhs[0] -= v_start
    rhs[-1] -= v_end
    m = n - 2
    rhs_l = rhs.tolist()
    c = [0.0] * m
    d = [0.0] * m
    c[0] = 0.25
    d[0] = rhs_l[0] * 0.25
    for i in range(1, m):
        inv = 1.0 / (4.0 - c[i - 1])
        c[i] = inv
        d[i] = (rhs_l[i] - d[i - 1]) * inv
    x = d[-1]
    out[m] = x
    for i in range(m - 2, -1, -1):
        x = d[i] - c[i] * x
        out[i + 1] = x
    return out


def decompose(cup_plan, tilts, cfg=None, *,
              seed_at_rest: bool = False) -> RealizedCycle:
    """Cup track + tilt schedule → per-knot platform pose and slider.

    The whole-series generalisation of ``sim/juggle_tilt.py::realize_tilted``.  Per
    knot, with the cup opening's planned world position ``(cup_xy, cup_z)`` and the
    scheduled tilt ``(rx, ry)``:

      * ``arm    = cup_z_mm − CUP_TILT_CENTER_Z_MM``  (signed; the cup rides above
        the rotation centre at a high slider and below it at a low one, so the
        lever is a height-dependent quantity, NOT a fixed mm/deg)
      * ``shift  = arm · cup_axis_xy``   → ``centroid_xy = cup_xy_mm − shift``
      * ``drop   = arm · (1 − cup_axis_z)`` → the slider is raised by it so the
        tilted cup opening still reaches ``cup_z``
      * ``slider = cup_z_mm − base + drop``, clamped to ``[0, stroke]``

    **z behaviour.**  With ``cfg.z_float_enabled`` false (the default) the pose z is
    ``cfg.active_z_mm`` at every knot, bit-exactly — the pin ``realize_tilted``
    hard-codes.  With it true, z moves ONLY where the slider saturates, by the
    smaller of the shortfall and ``cfg.z_band_mm``: a slider demand above the
    stroke raises the platform (less slider needed), a demand below zero lowers it.
    Raising z by ``dz`` raises ``base`` by ``dz`` and therefore takes ``dz`` off the
    slider — the platform is buying back exactly the stroke that ran out.  This
    function only *offers* the excursion; ``validate_cycle`` (WP4) is what gates it
    against the leg workspace, so an unreachable z leaves here and is refused
    there, loudly, rather than being silently trimmed here.

    **Knot velocities.**  Analytic wherever the cup plan knows the answer, which is
    everything that carries the throw: the lever arm's rate is exactly the cup's
    vertical speed (``arm = cup_z − const``), so ``d(shift)/dt`` and ``d(drop)/dt``
    keep the cup's own ``vel`` term exactly and finite-difference only the
    *tilt-rate* term (identically zero for a constant tilt).  The exception is
    the slider's drop term at INTERIOR knots of a tilted plan: its rates are the
    clamped cubic spline through its own exact positions, ends pinned to the
    analytic-plus-difference value above (BUG-146: that is what keeps the Hand
    C2 at the knots).  The pose z rate and the tilt rates are finite
    differences of series this function itself produced.
    The slider rate is forced to zero at a saturated knot — the stroke clamp is a
    real wall, and pretending the hand still moves there would hand the wire a
    velocity the machine cannot follow.

    **``seed_at_rest`` — knot 0 is the seed's own rate (I-PLAN-17, BUG-152).**
    The finite-differenced terms above are a second-order ONE-SIDED stencil at
    knot 0, which answers the knots after it, not the state the plan was seeded
    from.  When the caller seeds the plan from REST (a fresh origin: the Holding
    start's opening THROW, a reload or Feed THROW, a fresh REST), the seed's
    rate is exactly zero, so ``seed_at_rest=True`` sets knot 0's tilt rate, the
    cup-axis rate it drives (the ``arm·axis_dot`` term in the xy and slider
    rates) and the z-float rate to zero: what is left at knot 0 is the cup
    plan's own analytic velocity, which the QP seeded from the same rest.
    MEASURED before the flag (2026-11-27, Sep. 125 / Apex 0.95 fed Columns):
    the opening THROW's knot 0 carried x −1.1305 mm/s and ry −0.01803 rad/s
    from the stencil over a 0, −0.0002, +0.00012 rad Banking start, and
    ``CyclePlan.state_at(t <= 0)`` streamed it beside a held position, so the
    firmware's Hermite rippled each Leg ±8.6 µm before the start time.  Only
    knot 0 changes; every other knot, and every caller that passes nothing,
    is bit-identical.
    """
    cfg = RealizeConfig() if cfg is None else cfg

    pos = np.asarray(cup_plan.pos, dtype=float)
    vel = np.asarray(cup_plan.vel, dtype=float)
    if pos.ndim != 2 or pos.shape[1] != 3:
        raise ValueError(f"cup_plan.pos must be (n, 3), got {pos.shape}")
    if vel.shape != pos.shape:
        raise ValueError(f"cup_plan.vel must match pos {pos.shape}, got {vel.shape}")
    n = int(pos.shape[0])
    tilt_arr = np.asarray(tilts, dtype=float)
    if tilt_arr.shape != (n, 2):
        raise ValueError(f"tilts must be ({n}, 2), got {tilt_arr.shape}")
    dt = float(cup_plan.dt)
    if not dt > 0.0:
        raise ValueError(f"cup_plan.dt must be > 0, got {dt}")

    stroke = float(cfg.slider_stroke_mm)
    band = max(0.0, float(cfg.z_band_mm)) if cfg.z_float_enabled else 0.0

    # The `pose` planner's PLANNED platform-z excursion (``CupCyclePlan.
    # platform_dz``: (n, 3) m / m/s / m/s², None for every level-mode plan and
    # for a pose-mode plan with the z band at 0).  It is added to the pose z and
    # taken off the slider exactly as the z-float's ``dz_k`` is — the QP already
    # boxed the SLIDER (cup_z − dz) — with an ANALYTIC knot velocity (a finite
    # difference here tripped HAND_LIMIT_C2 at 28 rev/s² in the prototype).
    # Every statement below that reads it is guarded so the None path is the
    # pre-P3 function byte for byte.
    dzp = getattr(cup_plan, 'platform_dz', None)
    dzp_mm = dzp_vel = None
    if dzp is not None:
        dzp = np.asarray(dzp, dtype=float)
        if dzp.shape != (n, 3):
            raise ValueError(f"cup_plan.platform_dz must be ({n}, 3), got "
                             f"{dzp.shape}")
        dzp_mm = dzp[:, 0] * 1000.0
        dzp_vel = dzp[:, 1] * 1000.0

    pose = np.zeros((n, 6), dtype=float)
    axis = np.zeros((n, 3), dtype=float)
    arm = np.zeros(n, dtype=float)
    drop = np.zeros(n, dtype=float)
    slider_mm = np.zeros(n, dtype=float)
    dz = np.zeros(n, dtype=float)
    saturated = np.zeros(n, dtype=bool)

    for k in range(n):
        rx = float(tilt_arr[k, 0])
        ry = float(tilt_arr[k, 1])
        # Same statement order as realize_tilted — see the module docstring on
        # why bit-exactness here is a contract and not a coincidence.
        cup_z_mm = float(pos[k, 2]) * 1000.0
        a = tilt_geometry.cup_axis(rx, ry)
        arm_k = tilt_geometry.cup_lever_arm_mm(cup_z_mm)
        shift = arm_k * a[:2]
        drop_k = arm_k * (1.0 - float(a[2]))
        slider_raw = cup_z_mm - cfg.cup_z_base_mm + drop_k
        if dzp_mm is not None:
            slider_raw -= dzp_mm[k]

        dz_k = 0.0
        if band > 0.0:
            if slider_raw > stroke:
                dz_k = min(slider_raw - stroke, band)
            elif slider_raw < 0.0:
                dz_k = -min(-slider_raw, band)
        s = slider_raw - dz_k
        s_clamped = min(max(s, 0.0), stroke)

        centroid = pos[k, :2] * 1000.0 - shift
        pose[k, 0] = centroid[0]
        pose[k, 1] = centroid[1]
        pose[k, 2] = cfg.active_z_mm + dz_k
        if dzp_mm is not None:
            pose[k, 2] += dzp_mm[k]
        pose[k, 3] = rx
        pose[k, 4] = ry
        pose[k, 5] = 0.0

        axis[k] = a
        arm[k] = arm_k
        drop[k] = drop_k
        dz[k] = dz_k
        slider_mm[k] = s_clamped
        saturated[k] = (s_clamped != s)

    # ── knot velocities ──
    vxy_mm = vel[:, :2] * 1000.0
    vz_mm = vel[:, 2] * 1000.0
    axis_dot = _knot_derivative(axis, dt)                  # (n, 3)
    dz_dot = _knot_derivative(dz, dt)                      # (n,)
    tilt_dot = _knot_derivative(tilt_arr, dt)              # (n, 2)
    if seed_at_rest:
        # I-PLAN-17: knot 0 is the rest seed, whose rate is zero in every
        # finite-differenced channel (see the docstring); the analytic cup
        # terms below already carry the seed's own (zero) velocity.
        axis_dot[0] = 0.0
        dz_dot[0] = 0.0
        tilt_dot[0] = 0.0

    # d(arm)/dt == d(cup_z_mm)/dt == vz_mm exactly (arm is cup_z minus a constant).
    shift_dot = vz_mm[:, None] * axis[:, :2] + arm[:, None] * axis_dot[:, :2]
    drop_dot = vz_mm * (1.0 - axis[:, 2]) - arm * axis_dot[:, 2]
    # BUG-146: the Hand's tilt-drop term gets CLAMPED CUBIC-SPLINE knot rates
    # over its own exact knot positions, the end rates pinned to the line
    # above's values.  ``validate_cycle`` Pass 5 (and the firmware's torque
    # feedforward) rebuild each span as a Hermite cubic from (position, rate),
    # so the finite-differenced ``axis_dot`` term put a knot-acceleration step
    # of ~320 x its rate error into the Hand at every tilted knot (~0.116 deg^-2
    # x theta^2 rev/s^2 in the SETTLE tail; HAND_LIMIT_C2 past ~6.2 deg).  The
    # WHOLE term arm*(1 - axis_z) is splined, not axis_z alone: the Hand series
    # is cup_z (whose plan already satisfies the spline relation) plus this
    # term, so only a drop rate that itself satisfies it leaves the slider C2
    # (splining axis_z alone leaves 0.08-0.57 rev/s^2 from the arm x axis
    # product, measured 2026-11-28).  Pinning both ends keeps every seam's
    # Hand rate bit-identical (knot 0 is a splice/extend seed, I-PLAN-11; the
    # last knot is a rest or release seam).  A level plan has drop == 0
    # everywhere and keeps the line above bit for bit.  The Platform channels
    # (shift_dot, tilt_dot, dz_dot) keep the finite difference.
    if n >= 3 and np.any(drop != 0.0):
        drop_dot = _clamped_spline_rates(drop, dt, float(drop_dot[0]),
                                         float(drop_dot[-1]))

    pose_vel = np.zeros((n, 6), dtype=float)
    pose_vel[:, :2] = vxy_mm - shift_dot
    pose_vel[:, 2] = dz_dot
    pose_vel[:, 3:5] = tilt_dot
    # pose_vel[:, 5] stays 0 — rz is pinned to 0 by the realisation.

    slider_vel_mm_s = vz_mm - dz_dot + drop_dot
    if dzp_vel is not None:
        pose_vel[:, 2] = pose_vel[:, 2] + dzp_vel
        slider_vel_mm_s = slider_vel_mm_s - dzp_vel
    slider_vel_mm_s = np.where(saturated, 0.0, slider_vel_mm_s)

    # the mm->rev conversion, vectorised (it is float-only).  The zero offset is a
    # position offset, so it applies to the position and NOT to the rate.
    slider_rev = ((slider_mm - float(cfg.slider_rev_zero_mm)) / 1000.0
                  * HAND_REV_PER_M)
    slider_vel_rev_s = slider_vel_mm_s / 1000.0 * HAND_REV_PER_M

    t = getattr(cup_plan, 't', None)
    t_arr = (np.asarray(t, dtype=float).reshape(n) if t is not None
             else np.arange(n, dtype=float) * dt)

    return RealizedCycle(
        pose=pose,
        pose_vel=pose_vel,
        slider_mm=slider_mm,
        slider_rev=slider_rev,
        slider_vel_rev_s=slider_vel_rev_s,
        t=t_arr,
        dt=dt,
        catch_k=int(cup_plan.catch_k),
        tilts=tilt_arr.astype(float, copy=True),
        slider_saturated=saturated,
        z_excursion_mm=(dz if dzp_mm is None else dz + dzp_mm),
    )
