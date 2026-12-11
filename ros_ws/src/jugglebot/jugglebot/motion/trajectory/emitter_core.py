"""The pure emit core: the grid / overrun / step-backstop rules the emitter
thread applies, with no ROS, no zmq and no logging (Phase E1a of
``plans/active/emitter-process.md``).

Moved verbatim out of ``trajectory_node.py`` (which re-exports the helpers under
their old names): the frame stream is bit-identical, pinned by
``tests/ros/test_emitter_frame_replay_identity.py``.
"""
from __future__ import annotations

import math
from typing import Callable, NamedTuple, Optional, Tuple

import numpy as np

# ── Absolute knot grid (C2FF spec, 2026-09-14) ───────────────────────────────
# The emitter's deadline sequence (`_emitter_loop`) and every plan-install t0
# must agree on the SAME phase — t_k = G + k·dt — or a frame's stamped knot
# time and a fresh plan's origin land at different sub-knot offsets, which is
# exactly the off-knot sampling the C2FF probe measured as 299-679 rev/s² hand
# accel steps (see the "Unified 7-DoF cycle" C2FF comment block below). G is
# fixed at 0:
# grid nodes are exact integer multiples of `dt` in `perf_counter()` time, a
# pure function of `dt` and the current instant with no cross-thread state to
# share — the emitter loop snaps its OWN first deadline onto this grid (see
# `_emitter_loop`) instead of starting at an arbitrary phase.
def _ceil_to_grid(t: float, dt: float) -> float:
    """Smallest exact multiple of ``dt`` that is ``>= t`` (the knot grid `t_k`).

    ``- 1e-9`` guards the exact-multiple case against float noise pushing a
    value that IS already a grid node up to the NEXT one (``ceil`` of
    ``1.0000000000001`` must still read as ``1``, not ``2``).
    """
    k = math.ceil(t / dt - 1e-9)
    return k * dt


def _floor_to_grid(t: float, dt: float) -> float:
    """Largest exact multiple of ``dt`` that is ``<= t``: the newest grid
    instant that has ARRIVED at ``t`` (the catch-up overrun rule's target).

    ``+ 1e-9`` is ``_ceil_to_grid``'s guard mirrored: a value that IS a grid
    node must not read as the PREVIOUS one through float noise.
    """
    k = math.floor(t / dt + 1e-9)
    return k * dt


def _catch_up_deadline(next_deadline: float, now: float, dt: float) -> float:
    """The catch-up overrun rule (``emit_catch_up``, emitter-process.md Phase
    E0): the grid instant an OVERRUN emitter loop runs next, AT ONCE.

    Called only when ``next_deadline <= now`` (the tick that just ended ran
    past the next grid instant). Returns the NEWEST grid instant that has
    arrived, never an earlier overdue one and never one still ahead:

    * never a not-yet-due frame (BUG-110): the result is ``<= now`` (up to
      the 1e-9 knot float guard);
    * strictly after the last emitted instant and on the grid: the result is
      at least ``next_deadline`` (``last t_k + dt``), the same grid node when
      the accumulated deadline and the floor differ by float noise;
    * at most ONE overdue frame per overrun: the older overdue instants are
      dropped. Each Setpoint frame carries 3 committed Knots, so the newest
      due frame carries every Knot an older overdue one would still have
      played, and the bridge's newest-only drain would discard the older one
      anyway when both are queued.
    """
    return max(next_deadline, _floor_to_grid(now, dt))


# ── Emitter step backstop time base (2026-12-06, Event B) ───────────────────
# The `_emit_once` step backstops (Leg `max_step_rev`, Hand
# `hand_vel_limit_rps x knot_dt_s`) are per-Knot VELOCITY bounds. They compare
# this frame's u0 with the last SHIPPED frame's u0, and those two frames are
# one Knot apart only on an on-time tick: an overrun skips forward
# (`_emitter_loop`) and a backstop freeze ships nothing on its tick, so the gap
# can be 2 or more Knots. Judging a 2-Knot gap against a 1-Knot bound tripped
# falsely at a Throw release on 2026-12-06 15:53:49 (Hand 5.780 rev in 50 ms,
# 116 rev/s, against 5.000 rev) and ended the Attempt LANE_REFUSED. The bound
# is therefore scaled by the Knots elapsed between the two frames' grid knots,
# never widened in rate (the pump's 2026-09-17 rate gate is the precedent).
#
# The multiplier is capped at the Setpoint frame depth minus 1 (owner decision
# 2026-12-06; `_emit_step_cap(frame_knots)`, 2 at the shipped 3-Knot frames, 6
# at 7, never below 1; the depth is the emitter's own `frame_knots`). The
# firmware's cover is that many Knots plus a grace: a gap beyond it means the
# firmware has already run out of the last frame's Knots and stopped the lane
# itself, so the host check need not tolerate more, and uncapped a long pause
# would widen the check out of existence. ACCEPTED COST: a legitimate
# plan that moves faster than the per-Knot limits allow across a gap beyond
# the cap (for example a Throw above about 133 rev/s after two skipped ticks at
# depth 3, or a Leg above 8 rev/s) still trips falsely and freezes to a hold.
# That is accepted because the firmware has stopped the lane by then anyway, so
# the freeze costs no continuity the lane still had.


def _emit_step_cap(frame_knots: int) -> int:
    """Largest Knot multiplier of the step backstops: frame depth minus 1, at
    least 1."""
    return max(1, int(frame_knots) - 1)


def _emit_step_knots(t_k: float, last_t_k: Optional[float], dt: float,
                     max_knots: int) -> int:
    """Knots elapsed from the last shipped frame's grid knot to this one.

    Both arguments are ``_emitter_loop`` grid instants (exact multiples of
    ``dt`` up to float noise), so the ratio is an integer up to that noise and
    rounding to nearest recovers it exactly. The result is at least 1 (no prior,
    or a repeated or backward knot from a direct test caller, is judged as one
    Knot: the pre-2026-12-06 bound) and at most ``max_knots``. The step
    backstop's bound is the one-Knot bound times this count.
    """
    if last_t_k is None:
        return 1
    n = int(math.floor((float(t_k) - float(last_t_k)) / float(dt) + 0.5))
    return max(1, min(int(max_knots), n))


class TickResult(NamedTuple):
    """What one :meth:`EmitterCore.tick` did. ``sent`` False means no frame
    left (not streaming, or a step backstop froze to a hold; ``rejection`` then
    names the backstop). ``frame`` / ``plan`` / ``head`` / ``mode`` are set
    whenever a plan was claimed."""
    sent: bool
    frame: Optional[dict]
    plan: object
    head: object
    rejection: Optional[str]
    mode: Optional[str]


_NOT_STREAMING = TickResult(False, None, None, None, None, None)


class EmitterCore:
    """One emitter tick and the overrun rule, with every dependency injected.

    ``port`` is the view port (the node's adapter, which owns ``_plan_lock``)
    with three calls: ``claim(t_k)`` -> ``(head, plan, t0, mode)`` or None when
    nothing streams (it records the claim ``t_k`` either way);
    ``release_handoff_if(plan)``; ``freeze(pose, t_k, reason)`` (installs the
    hold, records ``reason``). ``publish(frame)`` is the transport send,
    ``stamp_fn(t_perf)`` the CLOCK_REALTIME microsecond stamp (read live per
    frame), ``limits_fn()`` the live limits, ``clock()`` a monotonic reading.
    The core takes no lock and logs nothing; the node logs ``rejection``.
    """

    def __init__(self, emitter, limits_fn: Callable, port, publish: Callable,
                 stamp_fn: Callable, lead_knots, clock: Callable,
                 neutral_pose) -> None:
        self._emitter = emitter
        self._limits_fn = limits_fn
        self._port = port
        self._publish = publish
        self._stamp_fn = stamp_fn
        self._lead_knots = lead_knots
        self.clock = clock
        # Emit-thread state (the node exposes these under its old names).
        self.seq = 0
        self.last_motor_rev = None        # prior emitted u0 (step-bound defence)
        self.last_hand_rev = None         # prior emitted hand_rev
        self.last_ship_t_k = None         # grid knot of the last SHIPPED frame
        self.last_pose = np.array(neutral_pose, dtype=float).copy()
        self.last_torque_Nm = None
        self.last_emit_mono = None
        self.max_emit_gap_s = 0.0

    def tick(self, t_k: float, wake=None) -> TickResult:
        """Build and publish the frame for grid knot ``t_k`` (the body of the
        old ``TrajectoryNode._emit_once`` up to and including the send)."""
        now = t_k
        # Jitter diagnostic (gap-diag): measured on the loop's REAL wake
        # instant, never on the grid knot (a grid-knot gap is 25 ms by
        # construction). Direct callers pass no `wake`, so `now` stands in.
        t_wake = now if wake is None else float(wake)
        if self.last_emit_mono is not None:
            self.max_emit_gap_s = max(self.max_emit_gap_s,
                                      t_wake - self.last_emit_mono)
        self.last_emit_mono = t_wake

        claimed = self._port.claim(now)
        if claimed is None:
            return _NOT_STREAMING
        head, plan, t0, mode = claimed

        # T = t_k + L: the frame names a knot L ticks AHEAD of this one. tau is
        # plan time (T - t0), not t_k - t0.
        lead = float(self._lead_knots) * self._limits_fn().knot_dt_s
        knot_time = now + lead
        tau = knot_time - t0
        knot_epoch_us = self._stamp_fn(knot_time)
        frame = self._emitter.frame(plan, tau, self.seq,
                                    knot_epoch_us=knot_epoch_us)
        if (plan is not head and tau > (self._emitter.frame_knots - 1)
                * self._limits_fn().knot_dt_s):
            # I-INSTALL-1: every sample this and later frames take is past the
            # head's origin, so the handoff view is spent.
            self._port.release_handoff_if(plan)
        motor_rev = np.asarray(frame['motor_rev'], dtype=float)

        # Defence-in-depth step bound, per elapsed Knot (the last line before
        # the wire). On violation freeze to a hold at the last good pose and
        # skip this frame; the next tick emits the hold. Both bounds are the
        # one-Knot velocity bound times the Knots elapsed since the last
        # SHIPPED frame (`_emit_step_knots`, capped at `_emit_step_cap`).
        step_knots = _emit_step_knots(
            now, self.last_ship_t_k, self._limits_fn().knot_dt_s,
            _emit_step_cap(self._emitter.frame_knots))
        if self.last_motor_rev is not None:
            step = float(np.max(np.abs(motor_rev - self.last_motor_rev)))
            leg_bound = self._limits_fn().max_step_rev * step_knots
            if step > leg_bound:
                rejection = (
                    f"emitter step {step:.3f} rev > {leg_bound:.3f} "
                    f"bound ({step_knots} knot): froze to hold")
                # Exempt from the planner gate on purpose: this backstop must
                # NEVER raise; last_pose is the last frame we shipped.
                self._port.freeze(self.last_pose, now, rejection)
                return TickResult(False, frame, plan, head, rejection, mode)

        # The 7th-channel twin, with its OWN bound from the pump's hand step
        # gate (hand_vel_limit_rps x knot_dt). The prior clears on a hand-less
        # frame, mirroring the pump's hand-absent-gap rule.
        hand_rev = frame.get('hand_rev')
        if hand_rev is not None and self.last_hand_rev is not None:
            hand_bound = (self._limits_fn().hand_vel_limit_rps
                          * self._limits_fn().knot_dt_s * step_knots)
            hand_step = abs(float(hand_rev) - self.last_hand_rev)
            if hand_step > hand_bound:
                rejection = (
                    f"emitter hand step {hand_step:.3f} rev > {hand_bound:.3f} "
                    f"bound ({step_knots} knot): froze to hold")
                self._port.freeze(self.last_pose, now, rejection)
                return TickResult(False, frame, plan, head, rejection, mode)

        self._publish(frame)
        self.last_motor_rev = motor_rev
        self.last_hand_rev = float(hand_rev) if hand_rev is not None else None
        self.last_ship_t_k = now
        self.last_pose = np.asarray(frame['pose_6dof'], dtype=float)
        # Only the FF torque vector reference, for the 5 Hz diagnostic
        # (GIL-atomic reference assignment: no lock, no copy).
        self.last_torque_Nm = frame['torque_Nm']
        self.seq += 1
        return TickResult(True, frame, plan, head, None, mode)

    def next_deadline(self, next_deadline: float, now_end: float,
                      period: float, catch_up: bool) -> Tuple[float, str]:
        """The loop's overrun rule. ``next_deadline`` is already the previous
        deadline plus ``period``; ``now_end`` the clock when the tick ended.

        Returns ``(deadline, action)``: ``'sleep'`` (on time: wait
        ``deadline - now_end``), ``'run_now'`` (catch-up: the newest arrived
        grid instant, no wait) or ``'skip_wait'`` (skip forward to the next
        un-missed grid index, then the caller waits for it; this branch reads
        ``clock()`` once, where the old inline code read ``perf_counter()``).
        """
        if next_deadline - now_end > 0:
            return next_deadline, 'sleep'
        if catch_up:
            return _catch_up_deadline(next_deadline, now_end, period), 'run_now'
        return _ceil_to_grid(self.clock(), period), 'skip_wait'
