"""What the wire plays: the stream view and the install swap, pure Python
(Phase E1a of ``plans/active/emitter-process.md``; no ROS, no zmq, no logging).

I-INSTALL-1 (``motion/skills/INVARIANTS.md``) has its one read of the wire's
plan in :func:`wire_plan` and its one swap in :func:`apply`; both moved here
verbatim from ``TrajectoryNode._stream_plan_locked`` and ``_install``. The
node still owns the lock and the three attributes; it builds a
:class:`StreamView` from them under ``_plan_lock`` and writes the result of
:func:`apply` back inside the same lock block.

I-WIRE-8 has its exact apply-time check in :func:`seam_clears_wire` (Phase
E1b): the node evaluates it under the same ``_plan_lock`` the emitter claims
its ticks under, so no tick can claim between the check and the swap.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

from jugglebot.motion.trajectory.stream_handoff import StreamHandoff


@dataclass(frozen=True)
class StreamView:
    """The three node attributes that define the wire's plan."""
    active_plan: object
    plan_t0: Optional[float]
    handoff: Optional[StreamHandoff]


@dataclass(frozen=True)
class Install:
    """One plan swap: the new head, its origin and whether to arm a handoff."""
    plan: object
    t0: float
    stream_handoff: bool


def wire_plan(view: StreamView) -> Tuple[object, Optional[float]]:
    """``(plan, t0)`` the WIRE plays.

    While a :class:`StreamHandoff` is bound to the CURRENT head (identity) it
    is returned (the running record until the head's ``t0``, the head from
    it); otherwise the head itself. A direct ``active_plan`` replacement
    retires the handoff with no extra write.
    """
    h = view.handoff
    if h is not None and h.head is view.active_plan:
        return h, view.plan_t0
    return view.active_plan, view.plan_t0


def apply(view: StreamView, inst: Install, t_now: float
          ) -> Tuple[StreamView, bool]:
    """The install swap: the view after ``inst``, and ``accepted`` (always
    True: the apply-time STRICT check is ``seam_clears_wire``, which the node
    runs as the ``_install`` precondition before calling this).

    A handoff is armed iff ``inst.stream_handoff`` and the new origin is still
    ahead of ``t_now`` (``inst.t0 > t_now``) and the running view has a plan and
    an origin: the wire then keeps playing the running record until ``t0``.
    ``t_now`` is read by the caller only when ``stream_handoff`` is set.
    """
    handoff = None
    if inst.stream_handoff and inst.t0 > t_now:
        src, src_t0 = wire_plan(view)
        if src is not None and src_t0 is not None:
            handoff = StreamHandoff(src, src_t0, inst.plan, inst.t0)
    return StreamView(inst.plan, inst.t0, handoff), True


#: Float slack on the seam bound (s). A wire-horizon stop's seam is computed
#: as ``claimed + dt + (W - 2)*dt`` and the bound as ``claimed + (W - 1)*dt``;
#: the two sums may differ in the last bit, and a seam ON the bound must pass.
SEAM_EPS_S = 1e-9


def committed_end_t(claimed_t_k: Optional[float], lead_knots: int,
                    committed_knots: int, dt: float) -> Optional[float]:
    """The wire time of the LAST committed Knot of the frame of tick
    ``claimed_t_k``: the frame is stamped ``t_k + L*dt`` and commits Knots
    ``u0..u(C-1)``, so it ends at ``t_k + (L + C - 1)*dt``. ``None`` when no
    tick has claimed yet (nothing is on the wire)."""
    if claimed_t_k is None:
        return None
    return float(claimed_t_k) + float(int(lead_knots) + int(committed_knots)
                                      - 1) * float(dt)


def seam_clears_wire(seam_t: float, claimed_t_k: Optional[float],
                     lead_knots: int, committed_knots: int, dt: float) -> bool:
    """I-WIRE-8's exact apply-time check for a STRICT install (Phase E1b).

    ``seam_t`` is the install's seam: the last wire instant at which the new
    plan still equals what the wire plays (a Splice ``t0 + k_s*dt``, a bump
    ``t0 + k_b*dt``, a fresh origin played through a StreamHandoff ``t0``);
    every change is strictly later. ``claimed_t_k`` is the emitter's last
    claimed tick, read under the lock it claims under: that tick's frame is
    built from the view before this swap whatever happens next, so its
    committed Knots are on the wire. The install keeps every one of them iff
    ``seam_t >= committed_end_t(claimed_t_k, L, C, dt)``; equality passes (the
    Knot AT the seam is unchanged, and a wire-horizon stop's seam lands exactly
    there). Off-grid seams compare on continuous time.
    """
    end = committed_end_t(claimed_t_k, lead_knots, committed_knots, dt)
    return end is None or float(seam_t) >= end - SEAM_EPS_S
