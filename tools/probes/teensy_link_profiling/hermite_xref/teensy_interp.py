"""Pure-Python port of the Teensy 500 Hz interpolator — the C++ translation target.

This module is a deliberately C++-shaped, scalar/per-leg-loop transcription of
the can-bridge firmware's `leg_interp.cpp`. It exists so the interpolator math
can be validated against the real `motor_guard.py` offline (see xref.py): the
C++ `leg_interp.cpp` mirrors THIS file line-for-line, so proving this matches
`motor_guard` proves the firmware port is correct (within float precision).

Ported from motor_guard.py's `_interpolate_and_send` method (the ~870-1049
method; the ladder proper is ~894-1048): the Hermite → Taylor → velocity-decay
ladder + lead-clamp + stroke-clamp. No numpy: lists + explicit per-leg loops,
exactly as the C++ does. Keep the two in sync. (Reference the method name, not
the line numbers, when they drift.)

NOTE: friction feedforward is intentionally NOT ported here — it is a separate
additive torque term (motor_guard `_compute_friction_ff_Nm`) that does not affect
the commanded *position* or *velocity*, which is what this ladder produces and
what the xref compares. Porting friction FF to the Teensy is a documented
follow-on (see handoff).

THE 7TH (HAND) LANE — added 2026-09-04, unified-7dof-planner Phase 4
--------------------------------------------------------------------
FW 17 grew a 7th interpolation lane for the hand (axis 6). It is mirrored here
so `sim/skills_gate.py` (via `sim/stream_chain.py`) can drive the production chain
(planner → emitter → SetpointPump → wire → **this** → plant) without a second,
divergent transcription of the ladder living under `sim/`.

Two things about it are deliberate and must not be "tidied":

* **The hand is a SEPARATE block, never a widened leg loop.** That is how
  `leg_interp.cpp` writes it, and for the reason its comment gives: the hand
  carries its OWN guard constants (`MAX_LEAD_HAND_REV` 2.0 /
  `HAND_VELFF_LIMIT_RPS` 300 / clip `[0, HAND_MOTOR_MAX_POSITION]`) and its OWN
  knot clock, and the leg constants must NEVER reach axis 6. Separate loops
  make that structural instead of a comment. Concretely: :meth:`TeensyLegInterp.tick`
  still returns three `list[6]`s and is byte-identical to the pre-hand version;
  the hand runs through :meth:`latch_hand` / :meth:`tick_hand`.
* **The leg block still mirrors `motor_guard`; the hand block mirrors
  `leg_interp.cpp`.** There is no motor_guard hand lane to be the twin of, and
  the firmware's LEG lead clamp deliberately diverges from motor_guard's
  (0.10 rev + a bounded feedforward, versus 0.15 rev + a zeroed one — see
  `leg_interp.cpp`'s clamp comment). The twin carries the firmware leg clamp as
  a MODE (`TeensyLegInterp(leg_clamp=...)`, 2026-10-24, FW 31): "motor_guard"
  (the DEFAULT, untouched bit for bit — it is what the xref pins),
  "firmware_fw30" (the clamp as flashed through FW 30: 0.10 rev, bounded vel_ff,
  raw encoder anchor), "firmware_fw31" (the same band around a frame-age-aware,
  dead-reckoned anchor) and "firmware" (FW 32: FW 31 with the shift's per-tick
  growth slew-bounded at vel_limit x tick, 2026-10-25). The hand clamp is written against the
  firmware directly.

Also added: the **transmitted-v1** Mode-1 rule (`HAS_V1`, v6 wire). Pass
``v1=`` to :meth:`latch_setpoint` / :meth:`latch_hand` and the Hermite endpoint
velocity is the transmitted one (exact reconstruction for knot-aligned cubics);
omit it and the flown `(u2−u1)/T` forward difference — the pre-v6 path the xref
pins the xref pins — is used unchanged.

SCHEDULED PLAYBACK — added 2026-09-14 (can-bridge FW 22, hand C2 spec)
----------------------------------------------------------------------
A HAS_SCHED frame is played on its stamp, not on arrival: :meth:`sched_on_setpoint`
queues it by ``t_start_us`` and every tick (:meth:`tick` / :meth:`tick_hand`)
first runs :meth:`sched_step` — advance both lane groups (cover exhaustion →
C2 stop → hold), then promote the newest due frame at its true phase.  This is
a line-for-line mirror of ``leg_interp.cpp``'s ``sched_*`` block (queue, 2T
cover, stop polynomial + duration bisection, latched-hold resume rule,
promotion-continuity maxima), in integer microseconds for the clock and float64
for the math.  Legacy latches (:meth:`latch_setpoint` / :meth:`latch_hand`)
deactivate the groups exactly as the firmware's legacy latch does, so a stream
that never sends a stamped frame is the pre-FW-22 twin, bit for bit.
"""

from __future__ import annotations

import math          # isfinite only — the C++ block's <cmath> backstop
import struct        # float32 rounding of the span test (FW 54 play_eval_n)

NUM_LEGS = 6
NUM_AXES = 7
HAND_AXIS = 6

# Constants ported 1:1 from motor_guard.py / canbridge_config.h.
SEGMENT_T_S = 0.025
MAX_EXTRAP_DT_S = 0.05
EXTRAP_DECAY_DT_S = 0.06
JERK_EMA_ALPHA = 0.3
# motor_guard's leg lead clamp (the DEFAULT mode, what the xref pins). NOT a stale
# copy of the firmware's: the firmware's leg clamp is MAX_LEAD_REV_FW below.
MAX_LEAD_REV = 0.15

# ── Firmware leg lead clamp (canbridge_config.h; modes "firmware_fw30" and
# "firmware" of TeensyLegInterp, pinned by
# tests/firmware/test_leg_clamp_age_aware_twin.py). ──
MAX_LEAD_REV_FW = 0.10
LEAD_CLAMP_VELFF_LIMIT_RPS = 3.5
# Stale-anchor census threshold (LEG_ANCHOR_STALE_US = 30000 us, FW 31). The age
# CAP on the dead-reckoned anchor reuses MOTOR_FB_STALENESS_S below.
LEG_ANCHOR_STALE_S = 0.030
# Per-tick slew bound on the dead-reckoned shift (LEG_ANCHOR_SHIFT_SLEW_REV, FW 32):
# ODriveDefaults::LEG_VEL_LIMIT_RPS (12.0) x INTERP_PERIOD_US (2000 us). Per TICK,
# so the twin must be ticked at the firmware's 500 Hz for it to mean vel_limit.
LEG_VEL_LIMIT_RPS_FW = 12.0
LEG_ANCHOR_SHIFT_SLEW_REV = LEG_VEL_LIMIT_RPS_FW * 0.002
LEG_CLAMP_MODES = ("motor_guard", "firmware_fw30", "firmware_fw31", "firmware")

# ── Hand-lane guard constants (canbridge_config.h, FW 17) ────────────────────
# These are the firmware's, NOT the legs': applying MAX_LEAD_REV (0.10) or
# LEAD_CLAMP_VELFF_LIMIT_RPS (3.5) to axis 6 would be a 51x feedforward cut on a
# 200 rev/s axis.  Pinned against the header by
# tests/firmware/test_hermite_xref.py::test_hand_lane_constants_match_the_firmware.
MAX_LEAD_HAND_REV = 2.0
HAND_VELFF_LIMIT_RPS = 300.0
# = Geometry::HAND_MOTOR_HARD_STOP_REVS (10.701) - Geometry::HAND_CLIP_MARGIN_REV
# (0.2). FW 18 stood the clip off the metal; through FW 17 it was a ZERO-margin
# alias of the hard stop, i.e. a clip AT the stop, where neither hand guard can
# see a stall (the deviation guard's command and encoder AGREE once the slider
# is jammed there, and the lead clamp anchors the setpoint to that encoder).
HAND_MOTOR_MAX_POSITION = 10.501
MAX_DEVIATION_HAND_REV = 2.5
# Age cap on the lead clamp's freshness-aware anchor (canbridge_config.h
# MOTOR_FB_STALENESS_US = 150000 us; leg_interp.cpp:773-774). Past the cap the
# anchor stops following a possibly-dead extrapolation, the frame STILL
# transmits, and the tick is counted (`hand_stale_holds`) so the telemetry gap
# is loud rather than silent.
MOTOR_FB_STALENESS_S = 0.150

# ── FW 22 scheduled playback (canbridge_config.h SCHED_*, pinned by
# tests/firmware/test_sched_c2_twin.py::test_sched_constants_match_the_firmware) ──
SCHED_SEG_US = 25000
SCHED_COVER_US = 2 * SCHED_SEG_US
SCHED_QUEUE_LEN = 4
SCHED_MAX_FUTURE_US = 250000
SCHED_STAMP_RANGE_US = 1 << 31   # FW 50 (BUG-99 A1): |stamp - wall| bound, both directions
SCHED_PLAY, SCHED_STOP, SCHED_HOLD = 0, 1, 2
SCHED_PROMO_TOL_LEG = (0.002, 0.1, 10.0)     # (rev, rev/s, rev/s^2)
SCHED_PROMO_TOL_HAND = (0.005, 0.5, 50.0)
SCHED_RESUME_TOL_LEG = (0.005, 0.3, 60.0)    # accept/refuse out of a stop/hold while armed
SCHED_RESUME_TOL_HAND = (0.05, 8.0, 1000.0)
# Per-group grace since FW 44 (owner, 2026-11-18): the span-2 cubic continues
# this long before the stop. Legs 30 ms (20 through FW 43), the Hand 20 ms.
SCHED_GRACE_LEG_S = 0.030
SCHED_GRACE_HAND_S = 0.020
SCHED_GRACE_LEG_US = 30000
SCHED_GRACE_HAND_US = 20000
SCHED_EXHAUST_LEG_US = SCHED_COVER_US + SCHED_GRACE_LEG_US     # 80 ms
SCHED_EXHAUST_HAND_US = SCHED_COVER_US + SCHED_GRACE_HAND_US   # 70 ms
SCHED_S_MAX_LEG = 1.0 + SCHED_GRACE_LEG_S / SEGMENT_T_S
SCHED_S_MAX_HAND = 1.0 + SCHED_GRACE_HAND_S / SEGMENT_T_S
STREAM_STOP_LEG_ACCEL_RPS2 = 250.0           # hardware_config.yaml trajectory_op.stream_stop_*
STREAM_STOP_LEG_JERK_RPS3 = 25000.0
STREAM_STOP_HAND_ACCEL_RPS2 = 4500.0
STREAM_STOP_HAND_JERK_RPS3 = 350000.0
HAND_C1_STOP_MIN_UP_VEL_RPS = 50.0             # FW 37 hand C1 stop (BUG-55), canbridge_config.h
HAND_C1_STOP_GRACE_US = 14000                  # FW 39 (was 6000 at FW 37) short grace on the fast upstroke
HAND_C1_DECIDE_US = SCHED_COVER_US + HAND_C1_STOP_GRACE_US
HAND_C1_S = 1.0 + HAND_C1_STOP_GRACE_US * 1e-6 / SEGMENT_T_S
# FW 54 (PROTOCOL 15): a Setpoint frame carries frame_knots = N in [3, 7] Knots, the
# first committed_knots = C in [2, N] committed (canbridge_config.h SCHED_*_FRAME_KNOTS).
# The *_US constants above are the 3-knot (FW 53) values; the nk-parameterised
# functions below shift them by (nk-3) spans and read these module constants, so a
# test that patches a 3-knot constant still moves every 3-knot instant.
SCHED_MIN_FRAME_KNOTS = 3
SCHED_MAX_FRAME_KNOTS = 7
SCHED_MIN_COMMITTED_KNOTS = 2
# FW 27 HAND_DEV_FRESH_US: an exceed tick counts toward the MAX_DEVIATION latch only on an
# encoder anchor at most this old.
HAND_DEV_FRESH_S = 0.030
# FW 22 hand acceleration torque feedforward (U2b) — canbridge_config.h / trajectory_op.stream_hand_*
HAND_TORQUE_FF_CLAMP_NM = 0.234
HAND_FF_GAIN_SLEW_PER_S = 5.0
HAND_TORQUE_BIAS_CLAMP_NM = 0.05
HAND_TORQUE_BIAS_RATE_NM_PER_S = 0.5
HAND_TORQUE_FADE_PER_S = 50.0
HAND_MEASURED_REFLECTED_INERTIA_KGM2 = 1.05e-5   # hand_envelope.measured_reflected_inertia_kgm2
HAND_TORQUE_FF_J_2PI = HAND_MEASURED_REFLECTED_INERTIA_KGM2 * 6.2831853
HAND_TORQUE_TICK_S = 0.002                       # INTERP_PERIOD_US
SCHED_STOP_BRACKET_S = 0.004
SCHED_STOP_MAX_S = 0.5
SCHED_STOP_BISECT_ITERS = 20
SCHED_STOP_REL_EPS = 1e-4
HAND_FF_GAIN_MAX = 1.5


def span_eval(P0, V0, P1, V1, s):
    """One Hermite span in difference form -> (p, v, a).  leg_interp.cpp span_eval."""
    T = SEGMENT_T_S
    inv_T = 1.0 / SEGMENT_T_S
    d = P1 - P0
    s2 = s * s
    s3 = s2 * s
    p = (P0 + (s3 - 2.0 * s2 + s) * (T * V0) + (-2.0 * s3 + 3.0 * s2) * d
         + (s3 - s2) * (T * V1))
    v = ((-6.0 * s2 + 6.0 * s) * (d * inv_T) + (3.0 * s2 - 4.0 * s + 1.0) * V0
         + (3.0 * s2 - 2.0 * s) * V1)
    a = ((6.0 - 12.0 * s) * (d * inv_T) + (6.0 * s - 4.0) * V0
         + (6.0 * s - 2.0) * V1) * inv_T
    return p, v, a


# FW 52 (BUG-99 D3): time_base.h TIME_OFFSET_HOLD_MAX_US (pinned by
# tests/firmware/test_sched_held_offset_twin.py).
TIME_OFFSET_HOLD_MAX_US = 180_000_000
# FW 52 (BUG-99 D3): leg_interp.cpp LEGACY_REC_MAX_AGE_US = 4 x INTERP_PERIOD_US.
LEGACY_REC_MAX_AGE_US = 4 * 2000


def sched_exhaust_us(first_or_axis, nk=SCHED_MIN_FRAME_KNOTS):
    """The group's cover + grace (leg_interp.cpp sched_exhaust_us): the Hand group
    owns HAND_AXIS and up.  FW 54: the playing frame's own cover, (nk-1)T + grace."""
    base = SCHED_EXHAUST_HAND_US if first_or_axis >= HAND_AXIS else SCHED_EXHAUST_LEG_US
    return base + (nk - SCHED_MIN_FRAME_KNOTS) * SCHED_SEG_US


def sched_cover_us(nk=SCHED_MIN_FRAME_KNOTS):
    """A frame's cover (nk-1)T (leg_interp.cpp sched_cover_us)."""
    return SCHED_COVER_US + (nk - SCHED_MIN_FRAME_KNOTS) * SCHED_SEG_US


def sched_committed_end_us(first_or_axis, ck):
    """FW 54 (I-FW-20): the end of the committed region plus the group's grace,
    (ck-1)T + grace (leg_interp.cpp sched_committed_end_us)."""
    base = SCHED_GRACE_HAND_US if first_or_axis >= HAND_AXIS else SCHED_GRACE_LEG_US
    return (ck - 1) * SCHED_SEG_US + base


def hand_c1_decide_us(nk=SCHED_MIN_FRAME_KNOTS):
    """The Hand C1 decision instant, (nk-1)T + the short grace."""
    return HAND_C1_DECIDE_US + (nk - SCHED_MIN_FRAME_KNOTS) * SCHED_SEG_US


def sched_s_max(first_or_axis):
    """The group's span-2 s at exhaustion (leg_interp.cpp sched_s_max)."""
    return SCHED_S_MAX_HAND if first_or_axis >= HAND_AXIS else SCHED_S_MAX_LEG


def play_eval(t0_us, P0, V0, P1, V1, P2, V2, s_max, now_us):
    """A frame's 2T cover at ``now_us``, the grace capped at ``s_max``
    (``sched_s_max`` of the group).  leg_interp.cpp play_eval."""
    t = (now_us - t0_us) * 1e-6
    if t < 0.0:
        t = 0.0
    if t < SEGMENT_T_S:
        return span_eval(P0, V0, P1, V1, t / SEGMENT_T_S)
    s = (t - SEGMENT_T_S) / SEGMENT_T_S
    if s > s_max:
        s = s_max                            # the grace continuation of the same cubic
    return span_eval(P1, V1, P2, V2, s)


def _f32(x):
    """Round to IEEE binary32 (the firmware's float)."""
    return struct.unpack("f", struct.pack("f", x))[0]


_SEG32 = _f32(SEGMENT_T_S)


def play_eval_n(t0_us, P, V, nk, i, s_max, now_us):
    """FW 54: an nk-knot frame's (nk-1)T cover at ``now_us`` for axis ``i``.  Span k
    is Hermite(P[k],V[k],P[k+1],V[k+1]) over [kT,(k+1)T); only the LAST span
    continues into the grace (s capped at ``s_max``).  At nk = 3 this is
    :func:`play_eval` exactly.  leg_interp.cpp play_eval."""
    t = (now_us - t0_us) * 1e-6
    if t < 0.0:
        t = 0.0
    last = nk - 2
    k = 0
    # The span test is the firmware's FLOAT32 compare `t < (float)(k+1) * SEG_T`: a Knot instant that is
    # an exact multiple of T lands in the upper span there, and the two spans differ in acceleration, so
    # the twin classifies the boundary in float32 too (a float64 compare flips it on the 1e-6 rounding).
    t32 = _f32(t)
    while k < last and not (t32 < _f32((k + 1) * _SEG32)):
        k += 1
    s = (t - k * SEGMENT_T_S) / SEGMENT_T_S
    if k == last and s > s_max:
        s = s_max
    return span_eval(P[k][i], V[k][i], P[k + 1][i], V[k + 1][i], s)


def stop_peaks(v0, a0, D):
    """Exact peak |a| and |jerk| of the C2 stop of duration D.  leg_interp.cpp stop_peaks."""
    x = v0 / D
    c0 = a0
    c1 = -6.0 * x - 4.0 * a0
    c2 = 6.0 * x + 3.0 * a0
    apk = abs(c0)
    if c2 != 0.0:
        ts = -c1 / (2.0 * c2)
        if 0.0 < ts < 1.0:
            av = abs(c0 - c1 * c1 / (4.0 * c2))
            if av > apk:
                apk = av
    j0 = abs(c1)
    j1 = abs(2.0 * c2 + c1)
    return apk, (j0 if j0 > j1 else j1) / D


def stop_feasible(evs, eas, D, A, J):
    for v0, a0 in zip(evs, eas):
        apk, jpk = stop_peaks(v0, a0, D)
        ae = abs(a0)
        alim = (A if A > ae else ae) * (1.0 + SCHED_STOP_REL_EPS)
        if not (apk <= alim) or not (jpk <= J):
            return False
    return True


def stop_duration(evs, eas, A, J):
    """Smallest feasible D (bisection) -> (D, capped).  leg_interp.cpp stop_duration."""
    if not any(v != 0.0 or a != 0.0 for v, a in zip(evs, eas)):
        return 0.0, False
    hi = SCHED_STOP_BRACKET_S
    while not stop_feasible(evs, eas, hi, A, J):
        hi *= 2.0
        if hi >= SCHED_STOP_MAX_S:
            return SCHED_STOP_MAX_S, not stop_feasible(evs, eas, SCHED_STOP_MAX_S, A, J)
    lo = 0.0
    for _ in range(SCHED_STOP_BISECT_ITERS):
        mid = 0.5 * (lo + hi)
        if stop_feasible(evs, eas, mid, A, J):
            hi = mid
        else:
            lo = mid
    return hi, False


def stop_eval(P, V, A, D, t):
    """The C2 stop from (P, V, A) over D, at t -> (p, v, a).  leg_interp.cpp stop_eval."""
    if D <= 0.0 or t >= D:
        return P + D * (V * 0.5 + A * D / 12.0), 0.0, 0.0
    if t < 0.0:
        t = 0.0
    u = t / D
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    v = V * (1.0 - 3.0 * u2 + 2.0 * u3) + A * D * (u - 2.0 * u2 + u3)
    a = V * (6.0 * u2 - 6.0 * u) / D + A * (1.0 - 4.0 * u + 3.0 * u2)
    p = P + D * (V * (u - u3 + 0.5 * u4)
                 + A * D * (0.5 * u2 - (2.0 / 3.0) * u3 + 0.25 * u4))
    return p, v, a


def hand_c1_stop_eval(P, V, A, J, t):
    """FW 37 hand C1 stop (BUG-55) from (P, V) at t -> (p, v, a).  leg_interp.cpp
    hand_c1_stop_eval: a = -A until v = A^2/(2J), then a jerk-J ramp-out to rest."""
    vr = A * A / (2.0 * J)
    t1 = (V - vr) / A
    t2 = A / J
    if t < 0.0:
        t = 0.0
    if t < t1:
        return P + t * (V - 0.5 * A * t), V - A * t, -A
    p1 = P + t1 * (V - 0.5 * A * t1)
    if t < t1 + t2:
        r = t - t1
        return (p1 + r * (vr - 0.5 * A * r + J * r * r / 6.0),
                vr - A * r + 0.5 * J * r * r, -A + J * r)
    return p1 + A * A * A / (6.0 * J * J), 0.0, 0.0


def hand_c1_stop_duration(V, A, J):
    return (V - A * A / (2.0 * J)) / A + A / J


class SchedGroup:
    """leg_interp.cpp ``struct SchedGroup`` (first/last = the group's axis range)."""

    def __init__(self, first, last, accel_limit, jerk_limit, tol, rtol):
        self.first, self.last = first, last
        self.accel_limit, self.jerk_limit, self.tol = accel_limit, jerk_limit, tol
        self.rtol = rtol
        self.active = False
        self.phase = SCHED_PLAY
        self.latched = False
        self.restart = False
        self.t0_us = 0
        self.frame_t_start_us = 0
        self.stop_D = 0.0
        self.c1_stop = False                 # FW 37 hand C1 stop (BUG-55)
        z = [0.0] * NUM_AXES
        # the playing frame's knots (FW 54: up to 7; knot k of axis i is P[k][i] / V[k][i])
        self.P = [list(z) for _ in range(SCHED_MAX_FRAME_KNOTS)]
        self.V = [list(z) for _ in range(SCHED_MAX_FRAME_KNOTS)]
        self.nk = SCHED_MIN_FRAME_KNOTS      # the playing frame's frame_knots / committed_knots
        self.ck = SCHED_MIN_FRAME_KNOTS
        self.ep, self.ev, self.ea = list(z), list(z), list(z)
        self.hand_ff_gain = 0.0
        self.dp_max = self.dv_max = self.da_max = 0.0
        self.promo_over = 0
        self.promo_step = 0                  # FW 54 (F2): PLAY promotions accepted beyond the RESUME tolerances
        self.tent_refused = 0                # FW 54 (I-FW-20): refused in the tentative region


class TeensyLegInterp:
    """Scalar, per-leg port of the motor_guard interpolation ladder.

    The constructor takes the per-leg stroke clamp bounds (rev); these mirror the
    firmware's STROKE_MIN_REV / STROKE_MAX_REV and motor_guard's
    _stroke_min_rev / _stroke_max_rev.
    """

    def __init__(self, stroke_min_rev, stroke_max_rev, leg_clamp="motor_guard"):
        if leg_clamp not in LEG_CLAMP_MODES:
            raise ValueError("leg_clamp must be one of %r" % (LEG_CLAMP_MODES,))
        self.leg_clamp = leg_clamp
        self.stroke_min = list(stroke_min_rev)
        self.stroke_max = list(stroke_max_rev)

        # Latched base state (per leg).
        self.base_pos = [0.0] * NUM_LEGS
        self.base_vel = [0.0] * NUM_LEGS
        self.base_accel = [0.0] * NUM_LEGS
        self.base_torque = [0.0] * NUM_LEGS
        self.jerk = [0.0] * NUM_LEGS
        self.base_timestamp = 0.0

        self.next_pos = None   # list[6] or None
        self.next2_pos = None  # list[6] or None

        # Jerk-estimation history.
        self.prev_accel = None  # list[6] or None
        self.prev_timestamp = 0.0

        # Outputs.
        self.cmd_pos = [0.0] * NUM_LEGS
        self.cmd_vel = [0.0] * NUM_LEGS
        self.cmd_torque = [0.0] * NUM_LEGS
        # RAW ladder output, before the lead + stroke clamps.  Recorded, never
        # fed back: the clamps are an encoder-dependent SAFETY layer, so a
        # "did the interpolator reconstruct the plan?" score has to read the
        # ladder, not the guard.  ``sim/skills_gate.py`` scores these.
        self.raw_pos = [0.0] * NUM_LEGS
        self.raw_vel = [0.0] * NUM_LEGS
        self.lead_clamp_ticks = 0
        self.stroke_clamp_ticks = 0
        # ── FW 31 age-aware leg clamp state ("firmware" mode only; per leg,
        # mirrors leg_interp.cpp's s_leg_anchor_ts / s_leg_cmd_ref / s_leg_dr). ──
        self._leg_anchor_ts = [0.0] * NUM_LEGS
        self._leg_cmd_ref = [0.0] * NUM_LEGS
        self._leg_dr = [0.0] * NUM_LEGS
        # Per-leg census (the LegClampDiag uplink; no out_en gate in the twin).
        self.leg_lead_clamp_ticks = [0] * NUM_LEGS
        self.leg_stale_anchor_ticks = [0] * NUM_LEGS
        # Last tick's per-leg clamp anchor and engagement mask (observability).
        self.leg_anchor = [0.0] * NUM_LEGS
        self.leg_clamped = [False] * NUM_LEGS

        # ── Transmitted-v1 (HAS_V1, v6 wire).  None ⇒ the forward-difference
        # fallback, i.e. the pre-v6 behaviour this file's xref pins. ──
        self.v1 = None          # list[6] or None
        # ── Hand lane (axis 6) — see the module docstring. ──
        self.hand_active = False
        self.hand_base_pos = 0.0
        self.hand_base_vel = 0.0
        self.hand_base_accel = 0.0
        self.hand_jerk = 0.0
        self.hand_ts = 0.0
        self.hand_next_pos = None
        self.hand_next2_pos = None
        self.hand_v1 = None
        self.hand_prev_accel = None
        self.hand_prev_ts = 0.0
        self.hand_cmd_pos = 0.0
        self.hand_cmd_vel = 0.0
        self.hand_raw_pos = 0.0
        self.hand_raw_vel = 0.0
        self.hand_dev_max = 0.0
        self.hand_dev_over_ticks = 0
        self.hand_dev_stale_skips = 0      # FW 27: exceed ticks on an anchor older than HAND_DEV_FRESH_S
        # The 10 Hz fault task's Hand MAX_DEVIATION rule (fault_machine.cpp): latch when the
        # exceed-tick counter rose since the last poll, the guard is armed and the lane is
        # active.  The twin has no E-STOP output of its own: the latch drops sched_out_en
        # (the output gate the firmware's latched E-STOP closes).
        self.hand_dev_guard_armed = True
        self.fault_hand_dev_prev = 0
        self.estop_hand_dev = False
        self.hand_lead_clamp_ticks = 0
        self.hand_clip_ticks = 0
        self.hand_unseen_skips = 0
        # Ticks whose clamp-anchor age hit MOTOR_FB_STALENESS_S
        # (leg_interp.cpp's s_hand_stale_holds).
        self.hand_stale_holds = 0
        # Ticks whose ladder output was non-finite and was replaced by the
        # encoder backstop (leg_interp.cpp:781-784).
        self.hand_nonfinite_ticks = 0
        #: Which rung of the ladder the LAST :meth:`tick_hand` took — 1 Hermite,
        #: 2 Taylor, 3 velocity decay, 0 never ticked.  Diagnostic only: the
        #: firmware has no such variable (its mode is implicit in the branch),
        #: and nothing in this file reads it.  It exists so a harness can say
        #: WHEN the lane left Mode 1 instead of inferring it from the age it
        #: already used to decide what to look for — see
        #: ``sim/stream_chain.hand_decay_probe`` (``sim/skills_gate.py``'s caller).
        self.hand_mode = 0
        # ── FW 22 scheduled playback state ──
        self._sq = []                         # pending stamped frames, ordered by t_start_us
        self._sg = [SchedGroup(0, NUM_LEGS, STREAM_STOP_LEG_ACCEL_RPS2,
                               STREAM_STOP_LEG_JERK_RPS3, SCHED_PROMO_TOL_LEG,
                               SCHED_RESUME_TOL_LEG),
                    SchedGroup(HAND_AXIS, NUM_AXES, STREAM_STOP_HAND_ACCEL_RPS2,
                               STREAM_STOP_HAND_JERK_RPS3, SCHED_PROMO_TOL_HAND,
                               SCHED_RESUME_TOL_HAND)]
        self._sched_last_step_us = None
        #: The firmware's output-enable and cold-start gates, as the twin cannot
        #: observe them: ``out_en`` drives the latched-hold refusal, and
        #: ``out_en and not coldstart`` gates the promotion maxima/counters.
        self.sched_out_en = True
        self.sched_coldstart = False
        self.sched_frames = self.sched_demoted = self.sched_future_drops = 0
        self.sched_held_offset = 0       # FW 52 (BUG-99 D3)
        self.sched_q_overflow = self.sched_expired = self.sched_superseded = 0
        self.sched_stale = self.sched_stops = self.sched_stop_capped = 0
        self.sched_hand_c1_stops = 0
        self.sched_refused = self.sched_resumes = self.sched_slew_rearms = 0
        self.sched_depth_drops = 0       # FW 54: frames dropped whole at ingest (bad depth / non-finite deep knot)
        # FW 54 (I-FW-21): the leg MAX_DEVIATION reference (interp_base_pos): follows the playing frame
        # with a lag of one span; base_pos stays the promoted u0 (what the legacy ladder reads).
        self.leg_guard_ref = [0.0] * NUM_LEGS
        self.cmd_acc = [0.0] * NUM_LEGS
        self.hand_raw_acc = 0.0
        self.hand_cmd_acc = 0.0
        # FW 22 hand torque feedforward mirror (leg_interp.cpp U2b block)
        self.hand_base_torque = 0.0      # scheduled frame's torque_ff[6] (the bias target)
        self.hand_recover_slewing = False   # caller-driven: the firmware's s_hand_recover_slewing
        # FW 52 (BUG-99 D3): the legacy -> scheduled entry check's state
        # (leg_interp.cpp s_lg_p/s_lg_v/s_lg_t/s_lg_valid, s_have_latched,
        # s_recover_slewing). recover_slewing is caller-driven, like the Hand's.
        self.recover_slewing = False
        self.legs_latched = False
        self._lg_p = [0.0] * NUM_AXES
        self._lg_v = [0.0] * NUM_AXES
        self._lg_t = [0, 0]
        self._lg_valid = [False, False]
        self.hand_ff_ks = 0.0
        self.hand_ff_fade = 0.0
        self.hand_ff_bias = 0.0
        self.hand_cmd_tau = 0.0
        self.hand_tau_clamp_ticks = 0
        self.hand_tau_fade_ticks = 0

    # ── Latch a new MPC setpoint (port of the relevant parts of _on_mpc_command) ──
    def latch_setpoint(self, u0, v0, accel, torque, t_latch,
                       u1=None, u2=None, v1=None):
        """u0/u1/u2 in motor-rev, v0 in rev/s, accel in rev/s^2, torque in Nm.

        u1=None → no forward waypoint (Taylor fallback). u2 only meaningful with u1.
        ``v1`` is the TRANSMITTED u1-knot velocity (rev/s, the v6 wire's
        ``HAS_V1``); ``None`` keeps the flown ``(u2−u1)/T`` forward difference.
        """
        # FW 22: a legacy frame takes the leg lanes back from a scheduled stream.
        g = self._sg[0]
        g.active = g.latched = g.restart = False
        # Jerk EMA from consecutive accelerations (motor_guard._on_mpc_command).
        if self.prev_accel is not None:
            dt_mpc = t_latch - self.prev_timestamp
            if dt_mpc > 1e-6:
                for i in range(NUM_LEGS):
                    raw = (accel[i] - self.prev_accel[i]) / dt_mpc
                    self.jerk[i] = JERK_EMA_ALPHA * raw + (1.0 - JERK_EMA_ALPHA) * self.jerk[i]
        else:
            self.jerk = [0.0] * NUM_LEGS

        for i in range(NUM_LEGS):
            self.base_pos[i] = u0[i]
            self.base_vel[i] = v0[i]
            self.base_accel[i] = accel[i]
            self.base_torque[i] = torque[i]
        self.base_timestamp = t_latch

        self.next_pos = list(u1) if u1 is not None else None
        self.next2_pos = list(u2) if (u2 is not None and u1 is not None) else None
        self.v1 = list(v1) if v1 is not None else None

        self.prev_accel = list(accel)
        self.prev_timestamp = t_latch
        self.legs_latched = True

    # ── 500 Hz tick (port of _interpolate_and_send) ───────────────────────────
    def tick(self, t_now, fb_pos, fb_ts=None):
        """Compute the per-leg commanded position/velocity for the current tick.

        fb_pos[6] is the latest motor feedback (rev), used by the lead clamp.
        fb_ts[6] (seconds; 0.0 = never seen) are the frames' timestamps, read
        only by leg_clamp="firmware"; None => every leg age 0 in every mode.
        Returns (cmd_pos, cmd_vel, cmd_torque), each a list[6].
        """
        dt = t_now - self.base_timestamp
        now_us = int(round(t_now * 1e6))
        self.sched_step(now_us)
        self.cmd_acc = [0.0] * NUM_LEGS

        if self._sg[0].active:
            # FW 22 scheduled playback — the frame's stamped clock.
            for i in range(NUM_LEGS):
                (self.cmd_pos[i], self.cmd_vel[i],
                 self.cmd_acc[i]) = self._sched_eval(self._sg[0], i, now_us)
        elif self.next_pos is not None:
            # ── Mode 1: cubic Hermite between u0 and u1 ──
            T = SEGMENT_T_S
            s = dt / T
            if s > 1.0:
                s = 1.0
            s2 = s * s
            s3 = s2 * s
            h00 = 2.0 * s3 - 3.0 * s2 + 1.0
            h10 = s3 - 2.0 * s2 + s
            h01 = -2.0 * s3 + 3.0 * s2
            h11 = s3 - s2
            inv_T = 1.0 / T
            dh00 = (6.0 * s2 - 6.0 * s) * inv_T
            dh10 = 3.0 * s2 - 4.0 * s + 1.0
            dh01 = (-6.0 * s2 + 6.0 * s) * inv_T
            dh11 = 3.0 * s2 - 2.0 * s
            for i in range(NUM_LEGS):
                p0 = self.base_pos[i]
                p1 = self.next_pos[i]
                v0 = self.base_vel[i]
                # u1-knot endpoint velocity: the TRANSMITTED v1 when the frame
                # carried it (HAS_V1, v6 wire — exact reconstruction for
                # knot-aligned cubics); else the flown (u2−u1)/T forward
                # difference, with (u1−u0)/T when there is no u2 either.
                # leg_interp.cpp writes the same three-way ladder.
                if self.v1 is not None:
                    v1 = self.v1[i]
                elif self.next2_pos is not None:
                    v1 = (self.next2_pos[i] - p1) / T
                else:
                    v1 = (p1 - p0) / T
                self.cmd_pos[i] = h00 * p0 + h10 * (T * v0) + h01 * p1 + h11 * (T * v1)
                self.cmd_vel[i] = dh00 * p0 + dh10 * v0 + dh01 * p1 + dh11 * v1

        elif dt <= MAX_EXTRAP_DT_S:
            # ── Mode 2: cubic Taylor extrapolation ──
            dt2 = dt * dt
            for i in range(NUM_LEGS):
                self.cmd_pos[i] = (self.base_pos[i]
                                   + self.base_vel[i] * dt
                                   + 0.5 * self.base_accel[i] * dt2
                                   + (1.0 / 6.0) * self.jerk[i] * (dt2 * dt))
                self.cmd_vel[i] = (self.base_vel[i]
                                   + self.base_accel[i] * dt
                                   + 0.5 * self.jerk[i] * dt2)

        else:
            # ── Mode 3: velocity decay to zero ──
            dt_b2 = MAX_EXTRAP_DT_S * MAX_EXTRAP_DT_S
            dt_over = dt - MAX_EXTRAP_DT_S
            decay_frac = 1.0 - dt_over / EXTRAP_DECAY_DT_S
            if decay_frac < 0.0:
                decay_frac = 0.0
            for i in range(NUM_LEGS):
                vel_b = (self.base_vel[i]
                         + self.base_accel[i] * MAX_EXTRAP_DT_S
                         + 0.5 * self.jerk[i] * dt_b2)
                pos_b = (self.base_pos[i]
                         + self.base_vel[i] * MAX_EXTRAP_DT_S
                         + 0.5 * self.base_accel[i] * dt_b2
                         + (1.0 / 6.0) * self.jerk[i] * (dt_b2 * MAX_EXTRAP_DT_S))
                if dt_over >= EXTRAP_DECAY_DT_S:
                    extra = vel_b * (EXTRAP_DECAY_DT_S * 0.5)
                else:
                    extra = vel_b * dt_over * (1.0 - dt_over / (2.0 * EXTRAP_DECAY_DT_S))
                self.cmd_pos[i] = pos_b + extra
                self.cmd_vel[i] = vel_b * decay_frac

        # torque_ff passes through (friction FF not ported — see module docstring).
        for i in range(NUM_LEGS):
            self.cmd_torque[i] = self.base_torque[i]

        # FW 52 (BUG-99 D3): record the legacy Leg command (pre-clamp) for the
        # legacy -> scheduled entry check (leg_interp.cpp, same place).
        if not self._sg[0].active:
            for i in range(NUM_LEGS):
                self._lg_p[i], self._lg_v[i] = self.cmd_pos[i], self.cmd_vel[i]
            self._lg_t[0] = now_us
            self._lg_valid[0] = all(math.isfinite(self.cmd_pos[i]) and math.isfinite(self.cmd_vel[i])
                                    for i in range(NUM_LEGS))
        else:
            self._lg_valid[0] = False

        # The ladder's own answer, before either guard touches it.
        self.raw_pos = list(self.cmd_pos)
        self.raw_vel = list(self.cmd_vel)

        # ── Lead clamp: never run more than the band ahead of the anchor ──
        if self.leg_clamp == "motor_guard":
            # motor_guard's clamp: 0.15 rev, raw encoder anchor, vel_ff ZEROED.
            for i in range(NUM_LEGS):
                pre = self.cmd_pos[i]
                dev = self.cmd_pos[i] - fb_pos[i]
                if dev > MAX_LEAD_REV:
                    dev = MAX_LEAD_REV
                elif dev < -MAX_LEAD_REV:
                    dev = -MAX_LEAD_REV
                self.cmd_pos[i] = fb_pos[i] + dev
                if self.cmd_pos[i] != pre:        # leg was lead-clamped → zero vel_ff
                    self.cmd_vel[i] = 0.0
                    self.lead_clamp_ticks += 1
        else:
            # Firmware clamp (leg_interp.cpp): 0.10 rev, vel_ff CAPPED not zeroed.
            # "firmware_fw30": anchor = fb.  "firmware_fw31": anchor = fb + dr, the
            # dead-reckoned shift of the raw command since the frame landed.
            # "firmware" (FW 32): the same, dr's per-tick growth bounded at
            # LEG_ANCHOR_SHIFT_SLEW_REV.
            aged = (self.leg_clamp in ("firmware_fw31", "firmware")) and (fb_ts is not None)
            slewed = self.leg_clamp == "firmware"
            for i in range(NUM_LEGS):
                pre = self.cmd_pos[i]
                dr = 0.0
                if aged:
                    ts = fb_ts[i]
                    if ts != self._leg_anchor_ts[i]:      # a frame landed
                        self._leg_anchor_ts[i] = ts
                        self._leg_cmd_ref[i] = self.cmd_pos[i]
                        self._leg_dr[i] = 0.0
                    if ts != 0.0:
                        age = t_now - ts if t_now > ts else 0.0
                        if age <= MOTOR_FB_STALENESS_S:
                            target = self.cmd_pos[i] - self._leg_cmd_ref[i]
                            if slewed:
                                lo = self._leg_dr[i] - LEG_ANCHOR_SHIFT_SLEW_REV
                                hi = self._leg_dr[i] + LEG_ANCHOR_SHIFT_SLEW_REV
                                target = hi if target > hi else (lo if target < lo else target)
                            self._leg_dr[i] = target
                        # else: dr keeps its value at the cap crossing
                        if age > LEG_ANCHOR_STALE_S:
                            self.leg_stale_anchor_ticks[i] += 1
                    dr = self._leg_dr[i]
                anchor = fb_pos[i] + dr
                dev = self.cmd_pos[i] - anchor
                engaged = False
                if dev > MAX_LEAD_REV_FW:
                    dev = MAX_LEAD_REV_FW
                    engaged = True
                elif dev < -MAX_LEAD_REV_FW:
                    dev = -MAX_LEAD_REV_FW
                    engaged = True
                self.cmd_pos[i] = anchor + dev
                self.leg_anchor[i] = anchor
                self.leg_clamped[i] = engaged
                if engaged:
                    self.leg_lead_clamp_ticks[i] += 1
                    self.lead_clamp_ticks += 1
                if self.cmd_vel[i] > LEAD_CLAMP_VELFF_LIMIT_RPS:
                    self.cmd_vel[i] = LEAD_CLAMP_VELFF_LIMIT_RPS
                elif self.cmd_vel[i] < -LEAD_CLAMP_VELFF_LIMIT_RPS:
                    self.cmd_vel[i] = -LEAD_CLAMP_VELFF_LIMIT_RPS

        # ── Stroke clamp: backstop against extrapolation past physical limits ──
        for i in range(NUM_LEGS):
            pre = self.cmd_pos[i]
            if self.cmd_pos[i] < self.stroke_min[i]:
                self.cmd_pos[i] = self.stroke_min[i]
            elif self.cmd_pos[i] > self.stroke_max[i]:
                self.cmd_pos[i] = self.stroke_max[i]
            if self.cmd_pos[i] != pre:        # clamped → zero vel_ff and torque
                self.cmd_vel[i] = 0.0
                self.cmd_torque[i] = 0.0
                self.stroke_clamp_ticks += 1

        return (list(self.cmd_pos), list(self.cmd_vel), list(self.cmd_torque))

    # ── Hand lane (axis 6) — port of leg_interp.cpp's hand block ─────────────
    def latch_hand(self, u0, v0, t_latch, u1=None, u2=None, v1=None,
                   accel=0.0):
        """Latch a HAS_HAND frame's index-6 knots on the hand's OWN clock.

        ``t_latch`` stamps ``s_hand_ts_us``: the hand's trajectory phase is the
        age of the last **hand-bearing** frame, not of the last leg frame. That
        separation is the whole of the NORMATIVE falling-edge rule — when
        HAS_HAND falls while leg frames keep arriving, this clock keeps running,
        so the lane finishes its Hermite segment, Taylor-extrapolates from the
        segment ENDPOINT, and decays the velocity to zero, instead of holding
        the endpoint (and its up-to-200 rev/s feedforward) forever.

        ``accel`` mirrors the wire's ``accel[6]``, which ``SetpointPump`` packs
        as an exact 0.0 today; it is carried (with the same jerk EMA the legs
        use) so this stays a port rather than a simplification.
        """
        g = self._sg[1]
        g.active = g.latched = g.restart = False
        if self.hand_prev_accel is not None:
            dt_knot = t_latch - self.hand_prev_ts
            if dt_knot > 1e-6:
                raw = (accel - self.hand_prev_accel) / dt_knot
                self.hand_jerk = (JERK_EMA_ALPHA * raw
                                  + (1.0 - JERK_EMA_ALPHA) * self.hand_jerk)
        else:
            self.hand_jerk = 0.0

        self.hand_base_pos = float(u0)
        self.hand_base_vel = float(v0)
        self.hand_base_accel = float(accel)
        self.hand_ts = float(t_latch)
        self.hand_next_pos = None if u1 is None else float(u1)
        self.hand_next2_pos = (None if (u2 is None or u1 is None)
                               else float(u2))
        self.hand_v1 = None if v1 is None else float(v1)
        self.hand_prev_accel = float(accel)
        self.hand_prev_ts = float(t_latch)
        self.hand_active = True

    def tick_hand(self, t_now, fb_rev=None, fb_vel_rps=0.0, age_s=0.0):
        """One 500 Hz hand tick.  ``(cmd_pos, cmd_vel)`` in rev / rev-per-second.

        Returns ``None`` when nothing is transmitted — either the lane has never
        latched a HAS_HAND frame (``hand_active`` false, the firmware's
        ``s_hand_active`` gate) or axis 6 has never reported an encoder position
        (``fb_rev is None``, the firmware's ``hts == 0`` unseen-skip: 0.0 rev is
        a real, reachable, WRONG position, so commanding anything is a guess).

        ``fb_vel_rps``/``age_s`` build the firmware's freshness-aware anchor
        ``fb + vel·age``; a caller with a same-tick encoder passes ``age_s = 0``
        and the anchor is the raw feedback.  ``age_s`` is CAPPED at
        :data:`MOTOR_FB_STALENESS_S` and the cap is COUNTED
        (``hand_stale_holds``): past it the anchor stops following a
        possibly-dead extrapolation, the frame still transmits, and the counter
        makes the telemetry gap loud (``leg_interp.cpp:773-774``).

        A non-finite ladder output is replaced by the encoder (0.0 rev only if
        the encoder is itself non-finite) with the feedforward zeroed and the
        tick counted (``hand_nonfinite_ticks``) — the firmware's NaN/Inf
        backstop at ``leg_interp.cpp:781-784``.  It is not optional: NaN
        compares false to everything, so it would sail through both clamps
        below and reach the wire.
        """
        now_us = int(round(float(t_now) * 1e6))
        self.sched_step(now_us)          # a promotion can activate the lane
        if not self.hand_active:
            self._hand_torque_step(False)
            return None

        hdt = float(t_now) - self.hand_ts
        p0, v0 = self.hand_base_pos, self.hand_base_vel
        a0, jk = self.hand_base_accel, self.hand_jerk
        T = SEGMENT_T_S
        h_pos = 0.0
        h_vel = 0.0
        h_acc = 0.0
        endp = 0.0
        endv = 0.0
        over = hdt                       # < 0 ⇒ still inside the Mode-1 segment

        if self.hand_next_pos is not None:
            p1 = self.hand_next_pos
            if self.hand_v1 is not None:
                v1 = self.hand_v1
            elif self.hand_next2_pos is not None:
                v1 = (self.hand_next2_pos - p1) / T
            else:
                v1 = (p1 - p0) / T
            if hdt <= T:
                # Mode 1 — the same cubic Hermite as the legs.
                s = hdt / T
                s2 = s * s
                s3 = s2 * s
                inv_T = 1.0 / T
                h_pos = ((2.0 * s3 - 3.0 * s2 + 1.0) * p0
                         + (s3 - 2.0 * s2 + s) * (T * v0)
                         + (-2.0 * s3 + 3.0 * s2) * p1
                         + (s3 - s2) * (T * v1))
                h_vel = ((6.0 * s2 - 6.0 * s) * inv_T * p0
                         + (3.0 * s2 - 4.0 * s + 1.0) * v0
                         + (-6.0 * s2 + 6.0 * s) * inv_T * p1
                         + (3.0 * s2 - 2.0 * s) * v1)
                h_acc = ((6.0 - 12.0 * s) * (p1 - p0) * inv_T + (6.0 * s - 4.0) * v0
                         + (6.0 * s - 2.0) * v1) * inv_T
                over = -1.0
                self.hand_mode = 1
            else:
                endp, endv, over = p1, v1, hdt - T   # segment complete
        else:
            endp, endv, over = p0, v0, hdt           # no u1 knot — a Mode-2 base

        if over >= 0.0:
            self.hand_mode = 2 if over <= MAX_EXTRAP_DT_S else 3
            if over <= MAX_EXTRAP_DT_S:
                # Mode 2 — cubic Taylor from the endpoint state (continuous with
                # Mode 1 at over = 0 by construction).
                o2 = over * over
                h_pos = (endp + endv * over + 0.5 * a0 * o2
                         + (1.0 / 6.0) * jk * (o2 * over))
                h_vel = endv + a0 * over + 0.5 * jk * o2
                h_acc = a0 + jk * over
            else:
                # Mode 3 — velocity decay to zero (the leg formula, endpoint-based).
                dt_b2 = MAX_EXTRAP_DT_S * MAX_EXTRAP_DT_S
                dt_over = over - MAX_EXTRAP_DT_S
                decay = 1.0 - dt_over / EXTRAP_DECAY_DT_S
                if decay < 0.0:
                    decay = 0.0
                vel_b = endv + a0 * MAX_EXTRAP_DT_S + 0.5 * jk * dt_b2
                pos_b = (endp + endv * MAX_EXTRAP_DT_S + 0.5 * a0 * dt_b2
                         + (1.0 / 6.0) * jk * (dt_b2 * MAX_EXTRAP_DT_S))
                if dt_over >= EXTRAP_DECAY_DT_S:
                    extra = vel_b * (EXTRAP_DECAY_DT_S * 0.5)
                else:
                    extra = vel_b * dt_over * (
                        1.0 - dt_over / (2.0 * EXTRAP_DECAY_DT_S))
                h_pos = pos_b + extra
                h_vel = vel_b * decay
                h_acc = -vel_b / EXTRAP_DECAY_DT_S if dt_over < EXTRAP_DECAY_DT_S else 0.0

        if self._sg[1].active:
            # FW 22: the scheduled group supersedes the legacy ladder above.
            h_pos, h_vel, h_acc = self._sched_eval(self._sg[1], HAND_AXIS, now_us)
            self._lg_valid[1] = False
        else:
            # FW 52 (BUG-99 D3): record the legacy Hand command (pre-clamp).
            self._lg_p[HAND_AXIS], self._lg_v[HAND_AXIS], self._lg_t[1] = h_pos, h_vel, now_us
            self._lg_valid[1] = math.isfinite(h_pos) and math.isfinite(h_vel)
        self.hand_raw_pos = h_pos
        self.hand_raw_acc = h_acc
        self.hand_raw_vel = h_vel

        if fb_rev is None:
            # The firmware's unseen-skip: no target publish, no TX, counted.
            self.hand_unseen_skips += 1
            self._hand_torque_step(False)
            return None

        # Age CAP on the extrapolated anchor, counted (leg_interp.cpp:773-774).
        age = float(age_s)
        if age > MOTOR_FB_STALENESS_S:
            age = MOTOR_FB_STALENESS_S
            self.hand_stale_holds += 1
        fb = float(fb_rev)
        fb_ex = fb + float(fb_vel_rps) * age
        lead = clipped = nonfinite = False

        # NaN/Inf backstop (leg_interp.cpp:781-784, mirroring the leg stroke-
        # clamp backstop at :659-661): a non-finite command fails EVERY clamp
        # comparison below (NaN compares false to everything), so without this it
        # would pass the lead clamp and the stroke clip untouched and reach the
        # wire.  Hold at the encoder; 0.0 rev (the retract stop) only when the
        # encoder is itself non-finite, as a last resort.
        if not math.isfinite(h_pos):
            h_pos = fb if math.isfinite(fb) else 0.0
            h_vel = 0.0
            h_acc = 0.0
            self.hand_nonfinite_ticks += 1
            nonfinite = True

        dev_cmd = h_pos - fb_ex
        # FW 22 latched hold: the guard reads the refused incoming command.
        if self._sg[1].active and self._sg[1].latched:
            dev = self.hand_base_pos - fb_ex
        else:
            dev = dev_cmd
        if abs(dev) > abs(self.hand_dev_max):
            self.hand_dev_max = dev
        if abs(dev) > MAX_DEVIATION_HAND_REV:
            # FW 27 freshness gate: an exceed counts only on a fresh anchor; the RAW age
            # (before the staleness cap), as leg_interp.cpp raw_age_us.
            if float(age_s) <= HAND_DEV_FRESH_S:
                self.hand_dev_over_ticks += 1
            else:
                self.hand_dev_stale_skips += 1

        d = dev_cmd
        if d > MAX_LEAD_HAND_REV:
            d = MAX_LEAD_HAND_REV
            self.hand_lead_clamp_ticks += 1
            lead = True
        elif d < -MAX_LEAD_HAND_REV:
            d = -MAX_LEAD_HAND_REV
            self.hand_lead_clamp_ticks += 1
            lead = True
        h_pos = fb_ex + d
        # vel_ff bound: HAND_VELFF_LIMIT_RPS (300) — NEVER the legs' 3.5.
        if h_vel > HAND_VELFF_LIMIT_RPS:
            h_vel = HAND_VELFF_LIMIT_RPS
        elif h_vel < -HAND_VELFF_LIMIT_RPS:
            h_vel = -HAND_VELFF_LIMIT_RPS
        pre = h_pos
        if h_pos < 0.0:
            h_pos = 0.0
        elif h_pos > HAND_MOTOR_MAX_POSITION:
            h_pos = HAND_MOTOR_MAX_POSITION
        if h_pos != pre:
            h_vel = 0.0
            self.hand_clip_ticks += 1
            clipped = True

        self.hand_cmd_pos = h_pos
        self.hand_cmd_vel = h_vel
        self.hand_cmd_acc = h_acc
        self._hand_torque_step(self.sched_out_en, lead, clipped, nonfinite, h_acc)
        return (h_pos, h_vel)

    def _hand_torque_step(self, on_wire, lead=False, clipped=False, nonfinite=False, a_cmd=0.0):
        """Mirror of leg_interp.cpp's FW 22 hand torque feedforward block:
        ``tau = fade * sat(Ks * J * 2pi * a_cmd + bias)``, every term rate-bounded,
        state reset to 0 off the wire (output disabled / lane idle / unseen).
        Returns and stores ``hand_cmd_tau`` (N m)."""
        if not on_wire:
            self.hand_ff_ks = self.hand_ff_fade = self.hand_ff_bias = 0.0
            self.hand_cmd_tau = 0.0
            return 0.0
        dt = HAND_TORQUE_TICK_S
        g = self._sg[1]
        kstep = HAND_FF_GAIN_SLEW_PER_S * dt
        dk = (g.hand_ff_gain if g.active else 0.0) - self.hand_ff_ks
        self.hand_ff_ks += min(max(dk, -kstep), kstep)
        bt = self.hand_base_torque if g.active else 0.0
        if not math.isfinite(bt):
            bt = 0.0
        bt = min(max(bt, -HAND_TORQUE_BIAS_CLAMP_NM), HAND_TORQUE_BIAS_CLAMP_NM)
        bstep = HAND_TORQUE_BIAS_RATE_NM_PER_S * dt
        self.hand_ff_bias += min(max(bt - self.hand_ff_bias, -bstep), bstep)
        fstep = HAND_TORQUE_FADE_PER_S * dt
        if lead or clipped or nonfinite or self.hand_recover_slewing:
            self.hand_ff_fade = max(0.0, self.hand_ff_fade - fstep)
            self.hand_tau_fade_ticks += 1
        else:
            self.hand_ff_fade = min(1.0, self.hand_ff_fade + fstep)
        raw = self.hand_ff_ks * HAND_TORQUE_FF_J_2PI * a_cmd + self.hand_ff_bias
        if not math.isfinite(raw):
            raw = 0.0
        sat = abs(raw) > HAND_TORQUE_FF_CLAMP_NM
        raw = min(max(raw, -HAND_TORQUE_FF_CLAMP_NM), HAND_TORQUE_FF_CLAMP_NM)
        tau = self.hand_ff_fade * raw
        if sat and self.hand_ff_fade > 0.0:
            self.hand_tau_clamp_ticks += 1
        self.hand_cmd_tau = tau
        return tau

    # ── FW 22 scheduled playback — mirror of leg_interp.cpp sched_* ─────────
    def sched_on_setpoint(self, t_origin_us, recv_us, u0, u1, u2, v0, v1, v2,
                          has_hand=False, torque=None, accel=None,
                          hand_ff_gain=0.0, time_synced=True, full=True,
                          wall_offset_us=0, anchor_age_us=0,
                          frame_knots=3, committed_knots=3, knots_u=None, knots_v=None):
        """Ingest one HAS_SCHED frame (7-wide lists).  Returns the verdict:
        ``'sched'`` (queued), ``'demoted'`` (the caller must latch it as legacy),
        or ``'future'`` (refused).  ``full`` = HAS_U1|HAS_U2|HAS_V1|HAS_V2 all set;
        ``wall_offset_us`` = the bridge's wall − mono offset.

        FW 54 (PROTOCOL 15): ``frame_knots`` N in [3, 7] and ``committed_knots`` C in [2, N]
        are mandatory on the wire (here defaulting to 3/3, FW 53's frame).  Knots 3..N-1 come
        in ``knots_u`` / ``knots_v``: lists of N-3 7-wide lists.  An out-of-range depth, a deep
        frame without the full knot set, a missing/short deep array, or a non-finite deep knot
        is dropped whole (verdict ``'invalid'``, ``sched_depth_drops``), before any lane logic,
        like leg_interp.cpp's depth gate."""
        nk, ck = int(frame_knots), int(committed_knots)
        deep_u = [list(map(float, r)) for r in (knots_u or [])]
        deep_v = [list(map(float, r)) for r in (knots_v or [])]
        if (nk < SCHED_MIN_FRAME_KNOTS or nk > SCHED_MAX_FRAME_KNOTS
                or ck < SCHED_MIN_COMMITTED_KNOTS or ck > nk
                or (nk > SCHED_MIN_FRAME_KNOTS and not full)
                or len(deep_u) != nk - SCHED_MIN_FRAME_KNOTS
                or len(deep_v) != nk - SCHED_MIN_FRAME_KNOTS
                or any(len(r) != NUM_AXES for r in deep_u + deep_v)
                or not all(math.isfinite(x) for r in deep_u + deep_v
                           for x in (r if has_hand else r[:NUM_LEGS]))):
            self.sched_depth_drops += 1
            return 'invalid'
        # FW 52 (BUG-99 D3), leg_interp.cpp sched_lane_for: unsynced, a stream whose
        # scheduled group is active with the output enabled keeps the HELD offset
        # until the anchor is TIME_OFFSET_HOLD_MAX_US old, then is dropped; else
        # (output off / no group active / a partial knot set) demoted as before.
        # (The FW 52 legacy -> scheduled entry check is mirrored in _sched_apply.)
        if not full:
            self.sched_demoted += 1
            return 'demoted'
        if not time_synced:
            if self.sched_out_en and (self._sg[0].active or self._sg[1].active):
                if int(anchor_age_us) >= TIME_OFFSET_HOLD_MAX_US:
                    self.sched_future_drops += 1
                    return 'future'
                self.sched_held_offset += 1
            else:
                self.sched_demoted += 1
                return 'demoted'
        # FW 50 (BUG-99 A1): the firmware first bounds stamp - wall (unsigned
        # difference, then +-SCHED_STAMP_RANGE_US) so its signed sums cannot
        # overflow. Python ints do not overflow, so this twin never had the FW 49
        # wrap; the bound is mirrored so a stamp > 2^31 us in the PAST is a
        # 'future' (out of range) drop here too, not a queued frame that expires.
        d = int(t_origin_us) - (int(recv_us) + int(wall_offset_us))
        if d > SCHED_STAMP_RANGE_US or d < -SCHED_STAMP_RANGE_US:
            self.sched_future_drops += 1
            return 'future'
        t_start = int(t_origin_us) - int(wall_offset_us)
        if t_start - int(recv_us) > SCHED_MAX_FUTURE_US:
            self.sched_future_drops += 1
            return 'future'
        k = float(hand_ff_gain)
        k = 0.0 if k < 0.0 else (HAND_FF_GAIN_MAX if k > HAND_FF_GAIN_MAX else k)
        f = {'t_start_us': t_start, 'nk': nk, 'ck': ck,
             'P': [[float(x) for x in u] for u in (u0, u1, u2)] + deep_u,
             'V': [[float(x) for x in v] for v in (v0, v1, v2)] + deep_v,
             'torque': [float(x) for x in torque] if torque is not None else [0.0] * NUM_AXES,
             'accel': [float(x) for x in accel] if accel is not None else [0.0] * NUM_AXES,
             'hand_ff_gain': k, 'has_hand': bool(has_hand)}
        q = self._sq
        for i, e in enumerate(q):
            if e['t_start_us'] == t_start:
                q[i] = f
                self.sched_frames += 1
                return 'sched'
        drop_incoming = False
        if len(q) == SCHED_QUEUE_LEN:
            self.sched_q_overflow += 1
            if t_start < q[0]['t_start_us']:
                drop_incoming = True
            else:
                del q[0]
        if not drop_incoming:
            pos = len(q)
            while pos > 0 and q[pos - 1]['t_start_us'] > t_start:
                pos -= 1
            q.insert(pos, f)
        self.sched_frames += 1
        return 'sched'

    def arm_edge(self):
        """The firmware's output-enable false→true edge, as it touches the lanes."""
        self.hand_active = False
        self.hand_next_pos = self.hand_next2_pos = self.hand_v1 = None
        self.hand_prev_accel = None
        self._lg_valid[1] = False            # FW 52: the Hand's legacy record dies with the session
        gh, gl = self._sg[1], self._sg[0]
        gh.active = gh.latched = gh.restart = False
        if gl.active and gl.phase != SCHED_PLAY:
            gl.restart = True
        gl.latched = False
        for g in self._sg:
            g.dp_max = g.dv_max = g.da_max = 0.0

    def _sched_eval(self, g, i, now_us):
        if g.phase == SCHED_PLAY:
            return play_eval_n(g.t0_us, g.P, g.V, g.nk, i, sched_s_max(i), now_us)
        if g.phase == SCHED_STOP and g.c1_stop:
            return hand_c1_stop_eval(g.ep[i], g.ev[i], STREAM_STOP_HAND_ACCEL_RPS2,
                                     STREAM_STOP_HAND_JERK_RPS3, (now_us - g.t0_us) * 1e-6)
        if g.phase == SCHED_STOP:
            return stop_eval(g.ep[i], g.ev[i], g.ea[i], g.stop_D,
                             (now_us - g.t0_us) * 1e-6)
        return g.ep[i], 0.0, 0.0

    def _leg_guard_ref_follow(self, g, now_us):
        """FW 54 (I-FW-21): while span k of the playing frame plays the leg guard reference is
        knot max(k-1, 0) -- u0 through spans 0-1, so every 3-knot frame keeps FW 53's u0."""
        el = max(now_us - g.t0_us, 0)
        span = min(el // SCHED_SEG_US, g.nk - 2)
        r = span - 1 if span >= 1 else 0
        for i in range(NUM_LEGS):
            self.leg_guard_ref[i] = g.P[r][i]

    def _sched_advance(self, g, now_us):
        # FW 37 (BUG-55): the hand group whose continued LAST span, at cover end +
        # HAND_C1_STOP_GRACE_US, moves up faster than the threshold enters the C1
        # stop there from the continued state (leg_interp.cpp).  FW 54: the playing
        # frame's own cover, and only the last span is judged.
        L = g.nk - 2
        if g.first == 0 and g.phase == SCHED_PLAY:
            self._leg_guard_ref_follow(g, now_us)
        if (g.first == HAND_AXIS and g.phase == SCHED_PLAY
                and (now_us - g.t0_us) >= hand_c1_decide_us(g.nk)
                and all(span_eval(g.P[L][i], g.V[L][i], g.P[L + 1][i], g.V[L + 1][i], HAND_C1_S)[1]
                        > HAND_C1_STOP_MIN_UP_VEL_RPS for i in range(g.first, g.last))):
            D = 0.0
            for i in range(g.first, g.last):
                g.ep[i], g.ev[i], g.ea[i] = span_eval(g.P[L][i], g.V[L][i], g.P[L + 1][i],
                                                      g.V[L + 1][i], HAND_C1_S)
                D = max(D, hand_c1_stop_duration(g.ev[i], STREAM_STOP_HAND_ACCEL_RPS2,
                                                 STREAM_STOP_HAND_JERK_RPS3))
            g.stop_D = D
            g.c1_stop = True
            g.t0_us += hand_c1_decide_us(g.nk)
            g.phase = SCHED_STOP
            self.sched_stops += 1
            self.sched_hand_c1_stops += 1
        exhaust_us = sched_exhaust_us(g.first, g.nk)   # FW 44 grace; FW 54: this frame's cover
        if g.phase == SCHED_PLAY and (now_us - g.t0_us) >= exhaust_us:
            for i in range(g.first, g.last):
                g.ep[i], g.ev[i], g.ea[i] = span_eval(g.P[L][i], g.V[L][i], g.P[L + 1][i],
                                                      g.V[L + 1][i], sched_s_max(g.first))
            g.stop_D, capped = stop_duration(g.ev[g.first:g.last], g.ea[g.first:g.last],
                                             g.accel_limit, g.jerk_limit)
            if capped:
                self.sched_stop_capped += 1
            g.c1_stop = False
            g.t0_us += exhaust_us
            g.phase = SCHED_STOP
            self.sched_stops += 1
        if g.phase == SCHED_STOP and (now_us - g.t0_us) * 1e-6 >= g.stop_D:
            for i in range(g.first, g.last):
                if g.c1_stop:
                    p, _, _ = hand_c1_stop_eval(g.ep[i], g.ev[i], STREAM_STOP_HAND_ACCEL_RPS2,
                                                STREAM_STOP_HAND_JERK_RPS3, g.stop_D)
                else:
                    p, _, _ = stop_eval(g.ep[i], g.ev[i], g.ea[i], g.stop_D, g.stop_D)
                g.ep[i], g.ev[i], g.ea[i] = p, 0.0, 0.0
            g.phase = SCHED_HOLD

    def _sched_stop_now(self, g, t_e):
        """FW 54 (I-FW-20): stop the PLAYING group at once from its own state at ``t_e`` -- the
        Hand's C1 stop when every hand axis there moves up faster than the C1 threshold, else the
        C2 stop (leg_interp.cpp sched_stop_now).  Not an exhaustion: sched_stops does not move."""
        for i in range(g.first, g.last):
            g.ep[i], g.ev[i], g.ea[i] = self._sched_eval(g, i, t_e)
        fast_up = (g.first == HAND_AXIS and all(g.ev[i] > HAND_C1_STOP_MIN_UP_VEL_RPS
                                                for i in range(g.first, g.last)))
        if fast_up:
            g.stop_D = max(hand_c1_stop_duration(g.ev[i], STREAM_STOP_HAND_ACCEL_RPS2,
                                                 STREAM_STOP_HAND_JERK_RPS3)
                           for i in range(g.first, g.last))
            g.c1_stop = True
        else:
            g.stop_D, capped = stop_duration(g.ev[g.first:g.last], g.ea[g.first:g.last],
                                             g.accel_limit, g.jerk_limit)
            if capped:
                self.sched_stop_capped += 1
            g.c1_stop = False
        g.t0_us = t_e
        g.phase = SCHED_STOP

    def _sched_apply(self, g, f, now_us, out_en, counts):
        if g.active and f['t_start_us'] < g.frame_t_start_us:
            self.sched_stale += 1
            return
        # FW 52 (BUG-99 D3): a legacy -> scheduled ENTRY while the output reaches the
        # wire is checked like a resume (leg_interp.cpp sched_apply): the new curve at
        # now against the legacy command of the last tick (p + v dt; p, v only, the
        # RESUME tolerances). Discontinuous: a LATCHED C2 stop from the legacy state.
        gi = 0 if g.first == 0 else 1
        was_legacy = (not g.active) and (self.legs_latched if gi == 0 else self.hand_active)
        if was_legacy and counts:
            slewing = self.recover_slewing if gi == 0 else self.hand_recover_slewing
            rec_age = now_us - self._lg_t[gi]
            if (self._lg_valid[gi] and not slewing
                    and 0 <= rec_age <= LEGACY_REC_MAX_AGE_US):
                dt = rec_age * 1e-6
                dp = dv = 0.0
                for i in range(g.first, g.last):
                    pn, vn, _ = play_eval_n(f['t_start_us'], f['P'], f['V'], f['nk'], i,
                                            sched_s_max(g.first), now_us)
                    dp = max(dp, abs(pn - (self._lg_p[i] + self._lg_v[i] * dt)))
                    dv = max(dv, abs(vn - self._lg_v[i]))
                if not (dp <= g.rtol[0] and dv <= g.rtol[1]):
                    for i in range(g.first, g.last):
                        g.ep[i] = self._lg_p[i] + self._lg_v[i] * dt
                        g.ev[i] = self._lg_v[i]
                        g.ea[i] = 0.0
                    self._sched_set_base_pos(g, f)
                    g.stop_D, capped = stop_duration(g.ev[g.first:g.last], g.ea[g.first:g.last],
                                                     g.accel_limit, g.jerk_limit)
                    if capped:
                        self.sched_stop_capped += 1
                    g.c1_stop = False
                    g.t0_us = now_us
                    g.frame_t_start_us = f['t_start_us']
                    g.phase = SCHED_STOP
                    g.active = g.latched = True
                    g.restart = False
                    self.sched_refused += 1
                    return
        if g.active and not g.restart:
            # Handover instant: a playing group whose cover ended inside this tick
            # has not been advanced yet (promotion runs first) -- compare at the
            # cover end (leg_interp.cpp sched_apply t_cmp).  FW 54: the PLAYING
            # frame's own cover.
            exhaust_us = sched_exhaust_us(g.first, g.nk)
            t_cmp = (g.t0_us + exhaust_us
                     if g.phase == SCHED_PLAY and (now_us - g.t0_us) > exhaust_us
                     else now_us)
            dp = dv = da = 0.0
            for i in range(g.first, g.last):
                po, vo, ao = self._sched_eval(g, i, t_cmp)
                pn, vn, an = play_eval_n(f['t_start_us'], f['P'], f['V'], f['nk'], i,
                                         sched_s_max(g.first), t_cmp)
                dp = max(dp, abs(pn - po))
                dv = max(dv, abs(vn - vo))
                da = max(da, abs(an - ao))
            over = dp > g.tol[0] or dv > g.tol[1] or da > g.tol[2]
            resume_ok = dp <= g.rtol[0] and dv <= g.rtol[1] and da <= g.rtol[2]
            # FW 54 (I-FW-20) PROMOTION RULE: inside the playing frame's committed region plus
            # grace a successor is promoted as FW 53 promotes one; from (ck-1)T + grace on (the
            # tentative spans and the final grace) it must pass the RESUME test, else the group
            # stops at once and latches with the refusal semantics.  ck == nk never enters.
            tentative = (g.phase == SCHED_PLAY and g.ck < g.nk
                         and (t_cmp - g.t0_us) >= sched_committed_end_us(g.first, g.ck))
            if tentative and not resume_ok and out_en:
                self._sched_stop_now(g, t_cmp)
                g.latched = True
                self.sched_refused += 1
                g.tent_refused += 1
                self._sched_set_base_pos(g, f)
                return
            if g.phase != SCHED_PLAY and not resume_ok and out_en:
                g.latched = True
                self.sched_refused += 1
                self._sched_set_base_pos(g, f)
                return
            if counts:
                g.dp_max = max(g.dp_max, dp)
                g.dv_max = max(g.dv_max, dv)
                g.da_max = max(g.da_max, da)
                if over:
                    g.promo_over += 1
                if g.phase == SCHED_PLAY and not resume_ok:
                    g.promo_step += 1
            if g.phase != SCHED_PLAY:
                self.sched_resumes += 1
        elif g.active and g.restart and g.first == 0 and counts:
            self.sched_slew_rearms += 1      # firmware re-arms the leg recovery slew here
        for i in range(g.first, g.last):
            for k in range(f['nk']):
                g.P[k][i], g.V[k][i] = f['P'][k][i], f['V'][k][i]
        g.nk, g.ck = f['nk'], f['ck']
        self._sched_set_base_pos(g, f)
        if g.first == 0:
            for i in range(NUM_LEGS):
                self.base_vel[i] = f['V'][0][i]
                self.base_accel[i] = f['accel'][i]
                self.base_torque[i] = f['torque'][i]
        else:
            self.hand_base_vel = f['V'][0][HAND_AXIS]
            self.hand_base_accel = f['accel'][HAND_AXIS]
            self.hand_base_torque = f['torque'][HAND_AXIS]
            self.hand_active = True
        g.t0_us = g.frame_t_start_us = f['t_start_us']
        g.phase = SCHED_PLAY
        g.active = True
        g.latched = g.restart = False
        g.hand_ff_gain = f['hand_ff_gain']
        if g.first == 0:
            self.legs_latched = True

    def _sched_set_base_pos(self, g, f):
        if g.first == 0:
            for i in range(NUM_LEGS):
                self.base_pos[i] = f['P'][0][i]
                self.leg_guard_ref[i] = f['P'][0][i]
        else:
            self.hand_base_pos = f['P'][0][HAND_AXIS]

    def sched_step(self, now_us):
        """leg_interp.cpp sched_tick_begin — once per tick (idempotent per now_us)."""
        if self._sched_last_step_us == now_us:
            return
        self._sched_last_step_us = now_us
        self._sched_promote(now_us)
        # Promote FIRST, then advance (leg_interp.cpp sched_tick_begin): advancing
        # first would stop on every cover end that falls between two ticks and
        # refuse the on-time frame stamped at it.
        for g in self._sg:
            if g.active:
                self._sched_advance(g, now_us)

    def _sched_promote(self, now_us):
        q = self._sq
        if not q or q[0]['t_start_us'] > now_us:
            return
        cand = None
        k = 0
        while k < len(q) and q[k]['t_start_us'] <= now_us:
            if now_us - q[k]['t_start_us'] >= sched_cover_us(q[k]['nk']):
                self.sched_expired += 1
            else:
                if cand is not None:
                    self.sched_superseded += 1
                cand = q[k]
            k += 1
        del q[:k]
        if cand is None:
            return
        out_en = self.sched_out_en
        counts = out_en and not self.sched_coldstart
        self._sched_apply(self._sg[0], cand, now_us, out_en, counts)
        if cand['has_hand']:
            self._sched_apply(self._sg[1], cand, now_us, out_en, counts)

    def fault_task_step(self):
        """One 10 Hz fault-task poll of the Hand MAX_DEVIATION rule (fault_machine.cpp): the
        exceed-tick counter rose (strictly) since the last poll while the guard is armed and the
        Hand lane is active -> latch an E-STOP, which closes the output gate (sched_out_en).
        The delta is sampled every poll, before any gate.  Returns True on the poll that latches."""
        new = self.hand_dev_over_ticks > self.fault_hand_dev_prev
        self.fault_hand_dev_prev = self.hand_dev_over_ticks
        if new and not self.estop_hand_dev and self.hand_dev_guard_armed and self.hand_active:
            self.estop_hand_dev = True
            self.sched_out_en = False
            return True
        return False

    def sched_phase(self, group):
        """0 off, 1 play, 2 stop, 3 hold (interp_sched_phase)."""
        g = self._sg[group]
        return 0 if not g.active else g.phase + 1
