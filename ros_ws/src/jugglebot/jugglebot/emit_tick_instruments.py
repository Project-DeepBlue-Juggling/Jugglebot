"""Per-tick timing instruments for the 40 Hz emitter thread (pure Python, no ROS).

Question it answers: the emitter's tick sometimes runs 20-45 ms long
(``emitter wake gap`` WARNs, 2026-12-06..09) and nothing says whether that time
is the OS not running the thread (preemption) or the thread waiting for the GIL
or ``_plan_lock``.  Per tick this records

* ``late``      wake instant minus the grid instant (sleep overshoot),
* ``lock``      time waiting to acquire ``_plan_lock``,
* ``w2s``       wake to just before ``_pub.send`` (0 on a tick that sends nothing),
* ``s2e``       just after the send to the end of the tick (post-publish planning),
* ``total``     wake to end of tick,
* the deltas of the thread's scheduler run delay (``/proc/thread-self/schedstat``,
  field 2) and of its voluntary / involuntary context switches
  (``getrusage(RUSAGE_THREAD)``), each across the tick and across the sleep.

Reading a slow tick: lost time about equal to ``run_delay`` means the OS held the
thread off the CPU (preemption).  Lost time with ``run_delay`` near zero and a
voluntary switch means the thread blocked on the GIL or a lock.

Observation only.  Nothing here blocks, logs or opens a file on the tick path:
the schedstat file is opened ONCE (from the emitter thread, because
``/proc/thread-self`` names the opening thread) and read with ``os.pread``; marks
are plain attribute stores; a slow tick is appended to a bounded deque and the
5 Hz status timer, on the executor thread, drains and logs it.

Logbook: logbook/2026-12-11-emitter-tick-instruments.md
"""
from __future__ import annotations

import collections
import os
import time
from typing import Callable, Deque, List, NamedTuple, Optional, Tuple

try:  # pragma: no cover - resource is POSIX only
    import resource
    _RUSAGE_THREAD = getattr(resource, 'RUSAGE_THREAD', None)
except ImportError:  # pragma: no cover
    resource = None
    _RUSAGE_THREAD = None

SCHEDSTAT_PATH = '/proc/thread-self/schedstat'
SLOW_TICK_MS = 20.0
SLOW_QUEUE_LEN = 32

# Window-maximum slots. W_CATCHUP counts (not maximises) the ticks the
# emitter's catch-up overrun rule (`emit_catch_up`, 2026-12-11) started at
# once for an overdue grid instant; their lateness lands in W_LATE as usual,
# so a caught-up tick never reads as a clean one.
_N = 11
(W_LATE, W_LOCK, W_W2S, W_S2E, W_TOTAL, W_RD_TICK, W_RD_SLEEP,
 W_VCS_TICK, W_ICS_TICK, W_TICKS, W_CATCHUP) = range(_N)


class SlowTick(NamedTuple):
    wake_pc: float        # perf_counter of the wake
    late_ms: float
    lock_ms: float
    w2s_ms: float
    s2e_ms: float
    total_ms: float
    rd_tick_ms: float
    rd_sleep_ms: float
    vcs_tick: int
    ics_tick: int
    vcs_sleep: int
    ics_sleep: int


def _rusage_thread() -> Tuple[int, int]:
    r = resource.getrusage(_RUSAGE_THREAD)
    return r.ru_nvcsw, r.ru_nivcsw


class EmitTickInstruments:
    """Emitter-thread-only writer; the status timer calls the ``drain_*`` methods."""

    def __init__(self, schedstat_path: str = SCHEDSTAT_PATH,
                 clock: Callable[[], float] = time.perf_counter,
                 slow_ms: float = SLOW_TICK_MS):
        self._path = schedstat_path
        self._clock = clock
        self.slow_ms = float(slow_ms)
        self._fd = -1
        self._has_rusage = resource is not None and _RUSAGE_THREAD is not None
        # Marks written by _emit_once (plain stores; reset in begin()).
        self.t_lock0 = 0.0
        self.t_lock1 = 0.0
        self.t_pre_send = 0.0
        self.t_post_send = 0.0
        self._t_k = 0.0
        self._wake = 0.0
        self._s_wake = (0, 0, 0)        # (run_delay_ns, nvcsw, nivcsw) at wake
        self._s_end = None              # same, at the end of the previous tick
        self._sleep = (0, 0, 0)
        self._win: List[float] = [0.0] * _N
        self._slow: Deque[SlowTick] = collections.deque(maxlen=SLOW_QUEUE_LEN)
        self.slow_total = 0
        self.slow_dropped = 0

    # ── lifecycle ────────────────────────────────────────────────────────
    def open_thread(self) -> bool:
        """Open the schedstat file for the CALLING thread. Call once, from the
        emitter thread, before the loop. Never raises (False = no run delay)."""
        try:
            self._fd = os.open(self._path, os.O_RDONLY)
        except OSError:
            self._fd = -1
        return self._fd >= 0

    def close(self) -> None:
        fd, self._fd = self._fd, -1
        if fd >= 0:
            try:
                os.close(fd)
            except OSError:
                pass

    # ── sampling (emitter thread; each call is a few microseconds) ───────
    def _sample(self) -> Tuple[int, int, int]:
        rd = 0
        if self._fd >= 0:
            try:
                rd = int(os.pread(self._fd, 96, 0).split()[1])
            except (OSError, ValueError, IndexError):
                rd = 0
        vcs = ics = 0
        if self._has_rusage:
            vcs, ics = _rusage_thread()
        return (rd, vcs, ics)

    def begin(self, t_k: float, wake: float) -> None:
        self._t_k = t_k
        self._wake = wake
        self.t_lock0 = self.t_lock1 = self.t_pre_send = self.t_post_send = 0.0
        s = self._sample()
        self._s_wake = s
        e = self._s_end
        self._sleep = (0, 0, 0) if e is None else (
            s[0] - e[0], s[1] - e[1], s[2] - e[2])

    def end(self) -> None:
        t_end = self._clock()
        s = self._sample()
        self._s_end = s
        w = self._wake
        late = (w - self._t_k) * 1e3
        total = (t_end - w) * 1e3
        lock = (self.t_lock1 - self.t_lock0) * 1e3 if self.t_lock1 else 0.0
        if self.t_pre_send:
            w2s = (self.t_pre_send - w) * 1e3
            s2e = (t_end - self.t_post_send) * 1e3 if self.t_post_send else 0.0
        else:
            w2s = s2e = 0.0
        sw = self._s_wake
        rd_tick = (s[0] - sw[0]) * 1e-6
        vcs_t = s[1] - sw[1]
        ics_t = s[2] - sw[2]
        sl = self._sleep
        rd_sleep = sl[0] * 1e-6
        win = self._win
        if late > win[W_LATE]:
            win[W_LATE] = late
        if lock > win[W_LOCK]:
            win[W_LOCK] = lock
        if w2s > win[W_W2S]:
            win[W_W2S] = w2s
        if s2e > win[W_S2E]:
            win[W_S2E] = s2e
        if total > win[W_TOTAL]:
            win[W_TOTAL] = total
        if rd_tick > win[W_RD_TICK]:
            win[W_RD_TICK] = rd_tick
        if rd_sleep > win[W_RD_SLEEP]:
            win[W_RD_SLEEP] = rd_sleep
        if vcs_t > win[W_VCS_TICK]:
            win[W_VCS_TICK] = vcs_t
        if ics_t > win[W_ICS_TICK]:
            win[W_ICS_TICK] = ics_t
        win[W_TICKS] += 1
        if late + total > self.slow_ms:
            self.slow_total += 1
            if len(self._slow) == self._slow.maxlen:
                self.slow_dropped += 1
            self._slow.append(SlowTick(
                w, late, lock, w2s, s2e, total, rd_tick, rd_sleep,
                vcs_t, ics_t, sl[1], sl[2]))

    def catch_up(self) -> None:
        """The loop is about to run an overdue grid instant at once (the
        catch-up overrun rule): count it in the window."""
        self._win[W_CATCHUP] += 1

    # ── status-timer side ────────────────────────────────────────────────
    def drain_window(self) -> List[float]:
        """Maxima since the last call (and reset). Not synchronised with the
        emitter: a tick finishing mid-swap lands in the old list, which is the
        right trade for an observation-only window."""
        w, self._win = self._win, [0.0] * _N
        return w

    def drain_slow(self) -> List[SlowTick]:
        out: List[SlowTick] = []
        while True:
            try:
                out.append(self._slow.popleft())
            except IndexError:
                return out


def format_window(w: List[float]) -> str:
    """Suffix for the existing ``emitter wake gap`` WARN. The catch-up count is
    appended only when non-zero (with ``emit_catch_up`` off the text is the
    pre-2026-12-11 one)."""
    n_cu = int(w[W_CATCHUP]) if len(w) > W_CATCHUP else 0
    return ('tick window max: late %.1f ms, plan_lock wait %.1f ms, wake->send '
            '%.1f ms, send->end %.1f ms, tick %.1f ms; run_delay in tick %.1f ms '
            'in sleep %.1f ms; ctx switches in tick vol %d invol %d'
            % (w[W_LATE], w[W_LOCK], w[W_W2S], w[W_S2E], w[W_TOTAL],
               w[W_RD_TICK], w[W_RD_SLEEP], int(w[W_VCS_TICK]), int(w[W_ICS_TICK]))
            + ('; catch-ups %d' % n_cu if n_cu else ''))


def format_slow(rec: SlowTick, n_in_batch: int, wake_epoch: float) -> str:
    """The grep-friendly ``EMIT_SLOW_TICK`` line (worst tick of a drain batch)."""
    return ('EMIT_SLOW_TICK wake_epoch=%.3f late_ms=%.1f lock_ms=%.1f '
            'wake_to_send_ms=%.1f send_to_end_ms=%.1f total_ms=%.1f '
            'run_delay_tick_ms=%.1f run_delay_sleep_ms=%.1f '
            'vcs_tick=%d ics_tick=%d vcs_sleep=%d ics_sleep=%d slow_in_window=%d'
            % (wake_epoch, rec.late_ms, rec.lock_ms, rec.w2s_ms, rec.s2e_ms,
               rec.total_ms, rec.rd_tick_ms, rec.rd_sleep_ms, rec.vcs_tick,
               rec.ics_tick, rec.vcs_sleep, rec.ics_sleep, n_in_batch))


def worst(batch: List[SlowTick]) -> Optional[SlowTick]:
    return max(batch, key=lambda r: r.late_ms + r.total_ms) if batch else None
