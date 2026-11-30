"""FEAT-72 arm D (BUG-58): one executor timer per rate for the bridge's default-group timers.

Pure Python, no rclpy: :class:`TimerMerge` takes ``create_timer`` as an argument, so it is
unit-tested without ROS (tests/ros/test_bridge_merge_timers.py).

Why. ``teensy_bridge_node`` creates about twenty timers in the node's default
(MutuallyExclusive) callback group at 100 / 10 / 2 / 1 Hz. Every timer is its own entity in
the MultiThreadedExecutor's wait set, so each 10 Hz and 1 Hz instant wakes the executor several
times in a burst, and every wake rebuilds the wait set under the GIL. Offline
(``tools/probes/bridge_tick_profile.py``, logbook 2026-12-01-bridge-status-callback-not-the-stall)
merging those timers per period cut the setpoint-shaped thread's stalls >= 20 ms from 56 to 10
and the wait-set rebuilds from about 1,100 to 245 per second.

What. With the node's ``bridge_merge_timers`` parameter on, each eligible timer is
:meth:`TimerMerge.add`-ed instead of created; :meth:`TimerMerge.build` then creates ONE timer per
distinct period. A period used by several registrations gets a :class:`RateDispatch` that calls
them in registration order (= the creation order with the switch off); a period used by one
registration gets a plain timer with that callback itself. Periods group by exact equality of
the value passed (no tolerance, no rounding to ns), so two timers merge only when their periods
are the same number.

Exceptions are NOT caught: one raised by a callback leaves the dispatcher as it would leave a
plain timer callback, and the callbacks after it in that batch do not run.

Eligible: static timers created in ``__init__`` in the node's default group whose handle nobody
keeps (none is cancelled, reset or destroyed at run time). Timers in their own callback groups,
timers created at run time and everything on the setpoint path stay as they are.
"""
from __future__ import annotations

from typing import Any, Callable, Dict, List, Sequence, Tuple


class RateDispatch:
    """One timer's callback that runs several callbacks of the same period, in order."""

    def __init__(self, period_s: float, callbacks: Sequence[Callable[[], Any]]):
        self.period_s = period_s
        self.callbacks: Tuple[Callable[[], Any], ...] = tuple(callbacks)
        # A readable name for probes and logs (callers read callback.__name__).
        self.__name__ = 'merged_%gHz_x%d' % (1.0 / period_s, len(self.callbacks))

    def __call__(self) -> None:
        # No try/except, on purpose: see the module docstring.
        for cb in self.callbacks:
            cb()


class TimerMerge:
    """Collects (period, callback) registrations; :meth:`build` creates the timers once."""

    def __init__(self) -> None:
        self._regs: List[Tuple[float, Callable[[], Any]]] = []
        self._built = False

    def add(self, period_s: float, callback: Callable[[], Any]) -> None:
        if self._built:
            raise RuntimeError('TimerMerge.add after build: a late timer would never be created')
        self._regs.append((period_s, callback))

    def plan(self) -> List[Tuple[float, Tuple[Callable[[], Any], ...]]]:
        """(period, callbacks) per distinct period, in order of each period's first registration."""
        by: Dict[float, List[Callable[[], Any]]] = {}
        for period_s, cb in self._regs:
            by.setdefault(period_s, []).append(cb)
        return [(p, tuple(cbs)) for p, cbs in by.items()]

    def build(self, create_timer: Callable[[float, Callable[[], Any]], Any]) -> Tuple[int, int, int]:
        """Create the timers through ``create_timer(period_s, callback)``.

        Returns ``(merged callbacks, dispatchers, plain timers)``.
        """
        if self._built:
            raise RuntimeError('TimerMerge.build called twice')
        self._built = True
        merged = dispatchers = plain = 0
        for period_s, cbs in self.plan():
            if len(cbs) == 1:
                create_timer(period_s, cbs[0])
                plain += 1
            else:
                create_timer(period_s, RateDispatch(period_s, cbs))
                merged += len(cbs)
                dispatchers += 1
        return merged, dispatchers, plain
