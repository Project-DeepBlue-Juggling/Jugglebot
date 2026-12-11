"""What the wire plays: the stream view and the install swap, pure Python
(Phase E1a of ``plans/active/emitter-process.md``; no ROS, no zmq, no logging).

I-INSTALL-1 (``motion/skills/INVARIANTS.md``) has its one read of the wire's
plan in :func:`wire_plan` and its one swap in :func:`apply`; both moved here
verbatim from ``TrajectoryNode._stream_plan_locked`` and ``_install``. The
node still owns the lock and the three attributes; it builds a
:class:`StreamView` from them under ``_plan_lock`` and writes the result of
:func:`apply` back inside the same lock block.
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
    True in E1a; the apply-time STRICT check is E1b).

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
