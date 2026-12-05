"""BUG-58 cures for stream-side stalls (pure Python, no ROS).

Both are launch-flag controlled.  ``gc_freeze`` is ON at launch since 2026-12-01
(``gc_freeze:=false`` turns it off); ``cpu_partition`` is DEFAULT OFF.

* ``gc_freeze`` -- a gen2 collection walks every tracked object; in a node
  heap of this size it took 130-190 ms on the Jetson, longer than the
  firmware's setpoint cover (Hand 70 ms, legs 80 ms since FW 44).  After init we ``gc.collect()`` once and
  ``gc.freeze()`` (every surviving object moves to the permanent generation
  and is skipped by ALL later collections), and raise the thresholds so
  gen0/gen1 run 70x/50x less often and gen2 is rare (the runtime allocations
  that remain are small).  ``gc.disable()`` is deliberately NOT used: a leak
  or a reference cycle created at run time stays collectable.
* ``cpu_partition`` -- keep the two stream processes (``trajectory_node``
  emitter, ``teensy_bridge_node`` forwarder) off the cores the CATCH-solve
  worker runs on, so a solve burst cannot preempt the 40 Hz wire.

* ``bridge_gil_switch_interval_ms`` (2026-11-30, FEAT-72 arm C) -- the bridge's
  setpoint thread loses 20-54 ms to the GIL while the node's own 10 Hz / 1 Hz
  timer callbacks run.  A thread waiting for the GIL asks the holder to drop it
  only after ``sys.getswitchinterval()`` (CPython default 5 ms), and may lose
  the hand-off to another waiter and wait again, so each lost round costs one
  interval.  :func:`apply_switch_interval` shortens it for the whole process
  (an offline harness: stalls >= 20 ms halved, max 34-51 -> 21-27 ms).  It is
  an experiment switch, not a cure: 0 (the default) never calls
  ``sys.setswitchinterval``.

Determinism: gc_freeze and cpu_partition run ONCE, in ``__init__`` (affinity
first, before any thread exists; gc.freeze last, before any streaming thread
starts); the switch interval once, in the bridge's ``main()`` before its
executor spins.
"""
from __future__ import annotations

import gc
import math
import os
import sys
from typing import Callable, Iterable, List, Optional, Tuple

#: gen0 700 -> 50000: ~70x fewer young collections.  gen1 10 -> 50 and gen2
#: 10 -> 1000: a gen2 pass needs 50 * 1000 gen0-promotions' worth of churn.
#: Frozen objects are skipped by every pass, so even a gen2 that does fire
#: only walks what was allocated after startup.
GC_THRESHOLDS = (50000, 50, 1000)

DEFAULT_STREAM_CPUS = (0, 1, 2, 3)
DEFAULT_SOLVER_CPUS = (4, 5)


def freeze_gc(thresholds: Tuple[int, int, int] = GC_THRESHOLDS
              ) -> Tuple[int, Tuple[int, int, int]]:
    """collect, freeze, raise thresholds.  Returns (frozen count, thresholds)."""
    gc.collect()
    gc.freeze()
    gc.set_threshold(*thresholds)
    return gc.get_freeze_count(), tuple(gc.get_threshold())


def parse_cpus(value, ncpu: Optional[int] = None) -> List[int]:
    """'0,1,2,3' | [0, 1] | (0,) -> sorted unique ints, validated against
    ``ncpu`` (default ``os.cpu_count()``).  Raises ValueError."""
    if isinstance(value, str):
        items: Iterable = [s for s in value.replace(' ', '').split(',') if s]
    else:
        items = value
    cpus = sorted({int(c) for c in items})
    n = os.cpu_count() or 1 if ncpu is None else int(ncpu)
    if not cpus:
        raise ValueError('empty cpu set')
    bad = [c for c in cpus if c < 0 or c >= n]
    if bad:
        raise ValueError('cpu(s) %r outside 0..%d' % (bad, n - 1))
    return cpus


def format_cpus(cpus: Iterable[int]) -> str:
    return ','.join(str(c) for c in sorted(cpus))


def pin_process(cpus, setaffinity: Optional[Callable] = None,
                ncpu: Optional[int] = None) -> Tuple[bool, str]:
    """Pin the whole process (``sched_setaffinity(0)`` acts on the calling
    thread and is inherited by threads created AFTER it, so call this before
    any thread exists).  Fail-open: returns (ok, text), never raises."""
    try:
        want = parse_cpus(cpus, ncpu)
        (setaffinity or os.sched_setaffinity)(0, set(want))
        return True, format_cpus(want)
    except Exception as e:          # noqa: BLE001 -- fail-open by contract
        return False, '%s: %s' % (type(e).__name__, e)


#: The accepted ``bridge_gil_switch_interval_ms`` range (ms).  Above 5 ms is
#: longer than CPython's default and could only lengthen a GIL wait; below
#: 0.5 ms the forced hand-offs (a futex wake and a context switch each, tens of
#: microseconds on the Orin) start to cost a measurable share of a core while
#: an executor callback runs.  0 is the "off" value and is not in the range.
SWITCH_INTERVAL_MIN_MS = 0.5
SWITCH_INTERVAL_MAX_MS = 5.0

SWITCH_DEFAULT = 'default'
SWITCH_APPLIED = 'applied'
SWITCH_REJECTED = 'rejected'


def apply_switch_interval(ms, setter: Optional[Callable[[float], None]] = None,
                          getter: Optional[Callable[[], float]] = None
                          ) -> Tuple[str, float, str]:
    """Set the process's GIL switch interval from a parameter value in ms.

    Returns ``(outcome, interval_ms, text)``: ``outcome`` is ``'default'``
    (``ms`` is 0: nothing called), ``'applied'`` or ``'rejected'`` (out of
    ``[SWITCH_INTERVAL_MIN_MS, SWITCH_INTERVAL_MAX_MS]``, not a number, or the
    setter raised: the interval is left as it was); ``interval_ms`` is the
    interval in force afterwards, read back through ``getter``.  Never raises.
    """
    set_ = sys.setswitchinterval if setter is None else setter
    get_ = sys.getswitchinterval if getter is None else getter
    try:
        v = float(ms)
    except (TypeError, ValueError):
        v = float('nan')
    if v == 0.0:
        return SWITCH_DEFAULT, get_() * 1e3, 'Python default left in force'
    if not (math.isfinite(v) and SWITCH_INTERVAL_MIN_MS <= v <= SWITCH_INTERVAL_MAX_MS):
        return (SWITCH_REJECTED, get_() * 1e3,
                '%r ms is outside %.1f..%.1f ms' % (ms, SWITCH_INTERVAL_MIN_MS,
                                                     SWITCH_INTERVAL_MAX_MS))
    try:
        set_(v / 1e3)
    except Exception as e:  # noqa: BLE001 -- fail-open: the default stays in force
        return SWITCH_REJECTED, get_() * 1e3, 'setswitchinterval raised %s: %s' % (
            type(e).__name__, e)
    return SWITCH_APPLIED, get_() * 1e3, 'set to %.3f ms' % v
