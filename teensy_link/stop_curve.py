"""The can-bridge scheduler's stop-curve and resume-test math: the ONE Python implementation.

The scheduled lanes of ``leg_interp.cpp`` (FW 22 onward, FW 56 (the stall work, formerly called FW 54) deep frames) stop a lane group on
a C2 quintic (:func:`stop_eval`, duration by :func:`stop_duration`) or, for the Hand moving up
fast, on the C1 stop (:func:`hand_c1_stop_eval`), and accept a frame out of a stop only when it
passes the RESUME tolerances (:func:`resume_ok`).  Two consumers need that math bit for bit:

* the Python twin ``tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py``, which
  imports every function and constant below from HERE (it used to define them itself; moved
  2026-11-29, U7), so the twin's parity tests now pin this module against the native firmware;
* the stream forwarder's hold logic (:mod:`teensy_link.stream_hold`, I-STREAM-2), which pre-tests
  each outgoing frame against the stop curve a STOP_EVENT reports.

Constants.  The stop accelerations and jerks are the generated ``JB_TRAJ_STREAM_STOP_*`` values
(``config/hardware_config.yaml`` ``trajectory_op.stream_stop_*``).  The RESUME tolerances, the
per-group grace, the C1 thresholds and the stop-duration bisection constants are NOT generated:
the firmware states them in ``Teensy_code_canbridge/canbridge_config.h``.  They are stated ONCE
in Python, here, and ``tests/firmware/test_sched_c2_twin.py::test_sched_constants_match_the_firmware``
pins them against that header (through the twin's re-export).

Pure Python 3.8, no numpy, no ROS: the forwarder process imports it.
"""

from __future__ import annotations

import struct
from typing import Sequence, Tuple

import teensy_link.protocol  # noqa: F401  (puts config/generated on sys.path)
import hardware_config as _hw  # noqa: E402  the generated physical constants

# ── constants (canbridge_config.h, pinned by test_sched_constants_match_the_firmware) ─────────
SEGMENT_T_S = 0.025                       # one Knot (= _hw.JB_TRAJ_KNOT_DT_S, asserted below)
SCHED_SEG_US = 25000
HAND_AXIS = 6
NUM_LEGS = 6
SCHED_MIN_FRAME_KNOTS = 3
SCHED_MAX_FRAME_KNOTS = 7
SCHED_RESUME_TOL_LEG = (0.005, 0.3, 60.0)    # (rev, rev/s, rev/s^2): accept/refuse out of a stop/hold
SCHED_RESUME_TOL_HAND = (0.05, 8.0, 1000.0)
SCHED_GRACE_LEG_S = 0.030                    # FW 44 per-group grace
SCHED_GRACE_HAND_S = 0.020
SCHED_GRACE_LEG_US = 30000
SCHED_GRACE_HAND_US = 20000
HAND_C1_STOP_MIN_UP_VEL_RPS = 50.0           # FW 37 Hand C1 stop (BUG-55)
HAND_C1_STOP_GRACE_US = 14000                # FW 39
SCHED_STOP_BRACKET_S = 0.004
SCHED_STOP_MAX_S = 0.5
SCHED_STOP_BISECT_ITERS = 20
SCHED_STOP_REL_EPS = 1e-4
# generated (hardware_config.yaml trajectory_op.stream_stop_*)
STREAM_STOP_LEG_ACCEL_RPS2 = float(_hw.JB_TRAJ_STREAM_STOP_LEG_ACCEL_RPS2)
STREAM_STOP_LEG_JERK_RPS3 = float(_hw.JB_TRAJ_STREAM_STOP_LEG_JERK_RPS3)
STREAM_STOP_HAND_ACCEL_RPS2 = float(_hw.JB_TRAJ_STREAM_STOP_HAND_ACCEL_RPS2)
STREAM_STOP_HAND_JERK_RPS3 = float(_hw.JB_TRAJ_STREAM_STOP_HAND_JERK_RPS3)
assert abs(SEGMENT_T_S - float(_hw.JB_TRAJ_KNOT_DT_S)) < 1e-12, "the Knot period drifted from the config"

SCHED_COVER3_US = 2 * SCHED_SEG_US
HAND_C1_S = 1.0 + HAND_C1_STOP_GRACE_US * 1e-6 / SEGMENT_T_S


def group_axes(group: int) -> Tuple[int, ...]:
    """Lane group 0 = Legs (axes 0..5), 1 = Hand (axis 6)."""
    return (HAND_AXIS,) if group == 1 else tuple(range(NUM_LEGS))


def group_grace_us(group: int) -> int:
    return SCHED_GRACE_HAND_US if group == 1 else SCHED_GRACE_LEG_US


def group_resume_tol(group: int) -> Tuple[float, float, float]:
    return SCHED_RESUME_TOL_HAND if group == 1 else SCHED_RESUME_TOL_LEG


def group_s_max(group: int) -> float:
    """The group's last-span s at exhaustion (leg_interp.cpp sched_s_max)."""
    return 1.0 + group_grace_us(group) * 1e-6 / SEGMENT_T_S


def group_exhaust_us(group: int, nk: int) -> int:
    """(nk-1)T + the group's grace: when a frame stamped 0 runs out (leg_interp.cpp sched_exhaust_us)."""
    return (nk - 1) * SCHED_SEG_US + group_grace_us(group)


def hand_c1_decide_us(nk: int) -> int:
    """(nk-1)T + the C1 short grace: the Hand's C1 decision instant."""
    return (nk - 1) * SCHED_SEG_US + HAND_C1_STOP_GRACE_US


def group_stop_limits(group: int) -> Tuple[float, float]:
    return ((STREAM_STOP_HAND_ACCEL_RPS2, STREAM_STOP_HAND_JERK_RPS3) if group == 1
            else (STREAM_STOP_LEG_ACCEL_RPS2, STREAM_STOP_LEG_JERK_RPS3))


# ── the curves (leg_interp.cpp, line for line) ───────────────────────────────────────────────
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


def _f32(x):
    """Round to IEEE binary32 (the firmware's float)."""
    return struct.unpack("f", struct.pack("f", x))[0]


_SEG32 = _f32(SEGMENT_T_S)


def play_eval_n(t0_us, P, V, nk, i, s_max, now_us):
    """FW 56: an nk-knot frame's (nk-1)T cover at ``now_us`` for axis ``i``.  Span k
    is Hermite(P[k],V[k],P[k+1],V[k+1]) over [kT,(k+1)T); only the LAST span
    continues into the grace (s capped at ``s_max``).  leg_interp.cpp play_eval."""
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


def resume_ok(group: int, frame_pva: Sequence[Tuple[float, float, float]],
              curve_pva: Sequence[Tuple[float, float, float]]) -> bool:
    """The firmware's RESUME test (leg_interp.cpp sched_apply, the out-of-STOP/HOLD branch): every
    axis of the group within the group's (position, velocity, acceleration) tolerances, compared
    pairwise (frame curve vs stop curve at the same instant).  Inclusive bounds, as the firmware's
    ``dp <= rtol``).  Host-side it fails closed: a non-finite value, or no axes, is NOT ok."""
    rp, rv, ra = group_resume_tol(group)
    n = 0
    for (pn, vn, an), (po, vo, ao) in zip(frame_pva, curve_pva):
        dp, dv, da = abs(pn - po), abs(vn - vo), abs(an - ao)
        if not (dp <= rp and dv <= rv and da <= ra):   # NaN compares False: refused
            return False
        n += 1
    return n > 0
