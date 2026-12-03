"""Inter-event gap tracking for the bridge's setpoint-forwarding thread.

Pure Python (no ROS, no I/O). The bridge node's ``_setpoint_loop`` records two
event streams with it:

* **forward gaps**: wall-clock spacing of consecutive successful setpoint
  sends to the can-bridge Teensy. A forward gap longer than the firmware's STOP
  cover (``SCHED_COVER_MS``) lets the lane's cover expire (BUG-34).
* **loop gaps**: spacing of consecutive iterations of the forwarding loop
  itself (it polls at ~1 kHz when idle). A long loop gap means the bridge
  process/thread was starved, regardless of what the emitter did. Comparing the
  two attributes a long forward gap: loop gap small -> the emitter stopped
  producing; loop gap large -> the bridge stalled (2026-11-01 trip 0: the
  emitter's own max_emit_gap_ms read 28.8 ms while this loop was silent 109 ms).

``record`` runs on the setpoint thread (a lock and a deque append, no I/O);
``snapshot`` runs on the 10 Hz link_status timer.
"""
from __future__ import annotations

import threading
from collections import deque
from typing import Deque, NamedTuple, Optional, Tuple

from teensy_link.frame_depth import FRAME_KNOTS, KNOT_DT_MS, cover_span_ms

# The firmware scheduler lane's cover: (frame_knots - 1) knots x 25 ms + the
# group's grace. Since FW 56 (the stall work, formerly called FW 54) / PROTOCOL 15 a frame carries ``frame_knots`` Knots
# (``trajectory_op.frame_knots``, read by ``teensy_link.frame_depth``, default
# 3 = the FW 53 two-knot, 50 ms cover), so the cover grows with the depth the
# host sends. The grace is per group (canbridge_config.h SCHED_GRACE_LEG_S /
# SCHED_GRACE_HAND_S since FW 44); the knot period mirrors
# setpoint_pump.DEFAULT_KNOT_DT_S. Pinned against the header and the twin by
# tests/teensy_link/test_gap_monitor.py; a gap above a group's cover expires
# that group's cover -> STOP.
SCHED_KNOT_DT_MS = KNOT_DT_MS
SCHED_GRACE_LEG_MS = 30.0    # FW 44 (owner, 2026-11-18; 20.0 through FW 43)
SCHED_GRACE_HAND_MS = 20.0
# FW 37 Hand C1 stop (fast upstroke): the Hand group's grace shrinks to
# HAND_C1_STOP_GRACE_US (canbridge_config.h), so its deadline is the frame's
# cover span + that grace (FW 56: the decision on the LAST span, at (N-1)T +
# the grace). Mirror of the header constant; pinned against the header and the
# twin (teensy_interp.py) by tests/teensy_link/test_gap_monitor.py.
HAND_C1_STOP_GRACE_MS = 14.0


class Covers(NamedTuple):
    """The cover numbers of one frame depth, ms."""
    span: float    # (N - 1) knots, before any grace
    leg: float     # + the legs' grace
    hand: float    # + the Hand's grace
    hand_c1: float  # + the Hand C1 stop's short grace
    judged: float  # what the WARN latch and verdicts judge against


def covers_ms(frame_knots: int) -> Covers:
    """Cover numbers for a frame of ``frame_knots`` Knots (pure; 3 = FW 53)."""
    span = cover_span_ms(frame_knots)
    leg = span + SCHED_GRACE_LEG_MS
    hand = span + SCHED_GRACE_HAND_MS
    # The EARLIER group cover, the Hand's (outside its C1 stop): a gap past it
    # can have stopped a group; a gap below it stopped neither (the legs' is
    # later still). A legs-only stream (hand-less hold) is judged 10 ms early:
    # advisory text only.
    return Covers(span, leg, hand, span + HAND_C1_STOP_GRACE_MS,
                  min(hand, leg))


_COVERS = covers_ms(FRAME_KNOTS)
SCHED_FRAME_KNOTS = FRAME_KNOTS
SCHED_COVER_SPAN_MS = _COVERS.span            # 50.0 at the default depth 3
SCHED_COVER_LEG_MS = _COVERS.leg              # 80.0 at depth 3
SCHED_COVER_HAND_MS = _COVERS.hand            # 70.0 at depth 3
SCHED_COVER_MS = _COVERS.judged               # 70.0 at depth 3
HAND_C1_COVER_MS = _COVERS.hand_c1            # 64.0 at depth 3
# The heartbeat's frame-age census edges (FW 38, HeartbeatT2J rx_age_le25 /
# le50 / le70 / gt70): fixed by the wire layout, NOT by the depth. What moves
# with the depth is which bucket means "late" (an age past SCHED_COVER_SPAN_MS).
RX_AGE_EDGES_MS = (25, 50, 70)


class GapStats(NamedTuple):
    n: int
    max_ms: float
    p99_ms: float


EMPTY_STATS = GapStats(0, 0.0, 0.0)


class GapTracker:
    """Rolling-window max / p99 of the spacing between ``record`` calls.

    ``idle_s``: a spacing at or above this is a stream restart (between goals),
    not a gap, and is not recorded.
    """

    def __init__(self, window_s: float = 1.0, idle_s: float = 1.0,
                 maxlen: int = 4096):
        self._window_s = float(window_s)
        self._idle_s = float(idle_s)
        self._last: Optional[float] = None
        self._samples: Deque[Tuple[float, float]] = deque(maxlen=int(maxlen))
        self._lock = threading.Lock()

    def record(self, now: float) -> None:
        with self._lock:
            last = self._last
            self._last = now
            if last is None:
                return
            gap = now - last
            if 0.0 <= gap < self._idle_s:
                self._samples.append((now, gap))

    def snapshot(self, now: float, with_p99: bool = True) -> GapStats:
        with self._lock:
            cutoff = now - self._window_s
            while self._samples and self._samples[0][0] < cutoff:
                self._samples.popleft()
            gaps = [g for _, g in self._samples]
        if not gaps:
            return EMPTY_STATS
        mx = max(gaps) * 1e3
        p99 = mx
        if with_p99:
            gaps.sort()
            p99 = gaps[min(len(gaps) - 1, int(0.99 * len(gaps)))] * 1e3
        return GapStats(len(gaps), mx, p99)

    def open_gap_ms(self, now: float) -> float:
        """Time since the last ``record`` (ms), 0.0 before the first one.

        ``snapshot`` only sees a gap once it CLOSES; a stream that is dead right
        now reads as no gap at all. The STOP verdict (BUG-58) needs the open gap
        too before it may call the host stream clean.
        """
        with self._lock:
            last = self._last
        return 0.0 if last is None else max(0.0, (now - last) * 1e3)

    def last_unlocked(self) -> Optional[float]:
        """The last ``record`` time WITHOUT taking the lock (None before one).

        For an observer that must never make the recording thread wait (the
        BUG-129 stall watchdog): a single attribute read is atomic under the
        GIL, so the value is always one that ``record`` or ``reset`` wrote.
        """
        return self._last

    def reset(self) -> None:
        with self._lock:
            self._last = None
            self._samples.clear()


class StallRing:
    """Allocation-free record of setpoint-loop stalls, written by the loop thread.

    ``observe(now_mono, fwd_last_mono)`` is called once per loop iteration on the
    setpoint thread: one float subtraction and compare in the common case; only a
    gap over ``threshold_s`` (and under ``idle_s``, which is a stream restart)
    stores an event, with the wall-clock epoch of the gap's END. No lock, no
    logging, no allocation (preallocated float lists). ``drain`` runs on a
    low-rate executor timer and returns the events not yet drained plus how many
    were overwritten before it got to them.

    Single writer, single reader: the writer fills a slot and only then bumps
    ``_n``; the reader never writes a slot. A reader that falls ``cap`` events
    behind loses the oldest (counted, never blocks the writer).
    """

    def __init__(self, threshold_s: float = 0.020, cap: int = 64, idle_s: float = 5.0,
                 wall=None):
        import time as _time
        self.threshold_s = float(threshold_s)
        self.idle_s = float(idle_s)
        self._cap = int(cap)
        self._wall = wall or _time.time
        self._epoch = [0.0] * self._cap
        self._gap = [0.0] * self._cap
        self._fwd = [-1.0] * self._cap     # forward gap at the gap's end, -1 = unknown
        self._prev: Optional[float] = None
        self._n = 0                        # events written (monotonic)
        self._read = 0                     # events drained (reader only)

    def reset(self) -> None:
        """New arm: the next ``observe`` only sets the baseline."""
        self._prev = None

    def observe(self, now: float, fwd_last: Optional[float] = None) -> None:
        prev = self._prev
        self._prev = now
        if prev is None:
            return
        gap = now - prev
        if gap > self.threshold_s and gap < self.idle_s:
            i = self._n % self._cap
            self._epoch[i] = self._wall()
            self._gap[i] = gap
            self._fwd[i] = -1.0 if fwd_last is None else now - fwd_last
            self._n += 1

    def drain(self):
        """``([(epoch_s, gap_ms, fwd_gap_ms_or_None), ...], overwritten)``."""
        n = self._n
        lost = 0
        if n - self._read > self._cap:
            lost = n - self._read - self._cap
            self._read = n - self._cap
        out = []
        for k in range(self._read, n):
            i = k % self._cap
            f = self._fwd[i]
            out.append((self._epoch[i], self._gap[i] * 1e3, None if f < 0.0 else f * 1e3))
        self._read = n
        return out, lost


class EpisodeLatch:
    """True ONCE per episode: fires on the first value above ``limit`` and
    re-arms when a value is back at or below it."""

    def __init__(self, limit: float):
        self.limit = float(limit)
        self._active = False

    def update(self, value: float) -> bool:
        if value > self.limit:
            fired = not self._active
            self._active = True
            return fired
        self._active = False
        return False


class DownlinkLossTracker:
    """Setpoints the host sent that the firmware never dispatched (FEAT-41).

    ``update(sent, rx)`` takes the host's sent count, sampled when a heartbeat
    arrived, and that heartbeat's cumulative ``dn_rx_setpoints`` (FW 40).
    ``sent - rx`` is the loss, plus a constant (the two counters start at
    different times), plus the frames in flight at the sample, which only ever
    ADD. So the all-time minimum of the difference is the constant, and the
    minimum over the last ``window`` samples minus it is the loss: exact as
    soon as one sample in the window caught nothing in flight. A counter that
    goes backwards (bridge reboot, node restart) re-baselines.

    Not thread-safe: one caller (the bridge node's 10 Hz link_status timer).
    """

    def __init__(self, window: int = 10):
        self._win: Deque[int] = deque(maxlen=int(window))
        self._floor: Optional[int] = None
        self._last: Optional[Tuple[int, int]] = None

    def reset(self) -> None:
        self._win.clear()
        self._floor = None
        self._last = None

    def update(self, sent: int, rx: int) -> int:
        sent, rx = int(sent), int(rx)
        if self._last is not None and (sent < self._last[0] or rx < self._last[1]):
            self.reset()
        self._last = (sent, rx)
        d = sent - rx
        self._win.append(d)
        if self._floor is None or d < self._floor:
            self._floor = d
        return self.lost

    @property
    def lost(self) -> int:
        if not self._win or self._floor is None:
            return 0
        return min(self._win) - self._floor
