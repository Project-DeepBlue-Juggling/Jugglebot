"""Console text and edge detectors for CAN bus faults on the Jugglebot core bus.

Pure Python, no ROS and no ``teensy_link`` import (duck-typed on the
``CanErrors`` / ``HeartbeatT2J`` field names), so it is unit-testable without a
node. Logging only: nothing here decides when a Fault is raised, and no threshold
reads it. ``teensy_bridge_node`` owns the call sites.

Why it exists (``logbook/2026-12-07-can-bus-fault-console-lines.md``): on
2026-12-07 the core bus (CAN3: the Legs, the Hand, the Platform Teensy) had bit
error storms and the bridge controller went BUS_OFF for milliseconds. The
orchestrator Faulted on "Fatal CAN bus issue." and the console never said which
condition fired, when the bus began to degrade, or what the counters read.

Hot-path rule: ``BusHealthTracker.update`` and ``CanFaultWatch.update`` are
called at 10 Hz from the link-status publisher. On the quiet path (bus OK,
counts unchanged) they do integer compares and return the same empty tuple, with
no string formatting and no allocation beyond the call itself.
"""

from __future__ import annotations

# (label, CanErrors attribute). The cumulative-since-boot counters, by kind.
# tecInc / recInc are the transmit / receive error-counter increments (the TX
# and RX pressure), the rest are the wire-error classes.
COUNTER_KINDS = (
    ('tecInc', 'tec_inc_sum'),
    ('recInc', 'rec_inc_sum'),
    ('ack', 'ack_cnt'),
    ('crc', 'crc_cnt'),
    ('form', 'form_cnt'),
    ('stuff', 'stuff_cnt'),
    ('bit0', 'bit0_cnt'),
    ('bit1', 'bit1_cnt'),
    ('txctx', 'err_tx_ctx'),
    ('rxctx', 'err_rx_ctx'),
)

FATAL_PREFIX = 'Fatal CAN bus issue.'
SUMMARY_PERIOD_S = 10.0

# BusHealth wire values (config/generated/udp_protocol.py BusHealth).
HEALTH_OK = 1
HEALTH_WARN = 2
HEALTH_BUS_OFF = 3
_HEALTH_NAMES = {0: 'UNKNOWN', 1: 'OK', 2: 'WARN', 3: 'BUS_OFF'}

LEVEL_INFO = 'info'
LEVEL_WARN = 'warning'
LEVEL_ERROR = 'error'

_NO_LINES: tuple = ()


def health_name(value: int) -> str:
    return _HEALTH_NAMES.get(int(value), f'v{int(value)}')


def snapshot(ce) -> tuple | None:
    """The cumulative counters as a tuple (``None`` if no frame was ever seen)."""
    if ce is None:
        return None
    return tuple(int(getattr(ce, attr)) for _, attr in COUNTER_KINDS)


def absolute_str(ce) -> str:
    """Cumulative-since-boot counters by kind, for the fatal ``error[]`` text."""
    if ce is None:
        return 'counters unavailable'
    return ' '.join(f'{label}={int(getattr(ce, attr))}'
                    for label, attr in COUNTER_KINDS) + (
        f' tec={int(ce.tec_live)} rec={int(ce.rec_live)}')


def deltas_str(base: tuple | None, cur: tuple | None) -> str:
    """Nonzero counter increments by kind between two snapshots.

    A counter that went DOWN means the bridge rebooted and its counters
    restarted; the current value is then the increment since boot.
    """
    if base is None or cur is None:
        return 'counters unavailable'
    parts = []
    for (label, _), b, c in zip(COUNTER_KINDS, base, cur):
        d = c - b if c >= b else c
        if d:
            parts.append(f'{label}+{d}')
    return ' '.join(parts) if parts else 'no counter change'


def fatal_can_text(*, bus_off: bool, can_bus_down: bool, axis_label: str,
                   silent_ms: int, trip_count: int, ce) -> str:
    """The ``robot_state.error[]`` string for a fatal CAN condition.

    Keeps the historical prefix ``"Fatal CAN bus issue."`` (the GUI shows
    ``error[0]`` verbatim and tests match the prefix), then names the
    condition(s) that fired and appends that bus's counters.
    """
    causes = []
    if bus_off:
        causes.append('BUS_OFF on the Jugglebot core bus (CAN3)')
    if can_bus_down:
        causes.append(f'firmware CAN_BUS_DOWN: {axis_label} silent '
                      f'{int(silent_ms)} ms (trip #{int(trip_count)} since boot)')
    if not causes:
        causes.append('cause not identified')
    return f'{FATAL_PREFIX} {"; ".join(causes)}. CAN3 counters: {absolute_str(ce)}'


class BusHealthTracker:
    """Edge detector for the core bus health word (``bus1_health``).

    ``update`` returns a tuple of ``(level, text)`` lines, empty on the quiet path.
    One line per transition, plus at most one summary line per ``summary_period_s``
    while the bus stays degraded (a storm that flaps for ten minutes prints a
    transition pair per flap and a summary at most every 10 s, never per sample).
    """

    def __init__(self, summary_period_s: float = SUMMARY_PERIOD_S):
        self._period = float(summary_period_s)
        self._last = None            # last health word seen
        self._ok_snap = None         # counters at the last OK sample (the baseline)
        self._onset_t = None         # monotonic time of the OK -> degraded edge
        self._onset_snap = None
        self._peak = HEALTH_OK       # worst word since onset
        self._last_summary_t = 0.0
        self._episode_edges = 0

    @property
    def degraded(self) -> bool:
        return self._onset_t is not None

    def update(self, now: float, health: int, ce):
        health = int(health)
        last = self._last
        if health == last and health == HEALTH_OK:
            # Quiet path: refresh the baseline by reference (CanErrors frames are
            # replaced, not mutated, so a held reference is a snapshot). No work.
            self._ok_snap = ce
            return _NO_LINES
        if health == last:
            return self._summary(now, health, ce)
        self._last = health
        degraded_now = health in (HEALTH_WARN, HEALTH_BUS_OFF)
        if health == HEALTH_OK:
            lines = self._recovery(now, ce)
            self._ok_snap = ce
            return lines
        if not degraded_now:
            return _NO_LINES        # UNKNOWN or an unexpected word: stay quiet
        if self._onset_t is None:
            # OK (or boot) -> degraded: the onset.
            self._onset_t = now
            self._onset_snap = self._ok_snap
            self._peak = health
            self._last_summary_t = now
            self._episode_edges = 0
            base = snapshot(self._ok_snap)
            text = (f'Jugglebot core bus (CAN3) degraded: OK -> {health_name(health)}; '
                    f'counters since the last OK: {deltas_str(base, snapshot(ce))}')
            level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
            return ((level, text),)
        # WARN <-> BUS_OFF while already degraded.
        self._episode_edges += 1
        if health > self._peak:
            self._peak = health
        level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
        text = (f'Jugglebot core bus (CAN3) {health_name(last)} -> {health_name(health)} '
                f'after {now - self._onset_t:.1f} s degraded; counters since the last OK: '
                f'{deltas_str(snapshot(self._onset_snap), snapshot(ce))}')
        return ((level, text),)

    def _summary(self, now: float, health: int, ce):
        if self._onset_t is None or now - self._last_summary_t < self._period:
            return _NO_LINES
        self._last_summary_t = now
        level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
        text = (f'Jugglebot core bus (CAN3) still {health_name(health)} after '
                f'{now - self._onset_t:.0f} s (worst {health_name(self._peak)}); '
                f'counters since the last OK: '
                f'{deltas_str(snapshot(self._onset_snap), snapshot(ce))}')
        return ((level, text),)

    def _recovery(self, now: float, ce):
        if self._onset_t is None:
            return _NO_LINES        # boot UNKNOWN -> OK: not a recovery
        text = (f'Jugglebot core bus (CAN3) recovered to OK after '
                f'{now - self._onset_t:.1f} s degraded (worst {health_name(self._peak)}); '
                f'counters during the episode: '
                f'{deltas_str(snapshot(self._onset_snap), snapshot(ce))}')
        self._onset_t = None
        self._onset_snap = None
        self._peak = HEALTH_OK
        return ((LEVEL_INFO, text),)


class CanFaultWatch:
    """Logs each ``can_fault_count`` increment and each deferred-Stow flag set, once.

    ``can_fault_count`` is monotonic on the heartbeat, so unlike the 10 Hz
    ``fault_state`` edge logger it cannot alias a one-tick CAN_BUS_DOWN trip.
    """

    def __init__(self):
        self._count = None
        self._stow_pending = False

    def update(self, count: int, axis_label: str, silent_ms: int, stow_pending: bool):
        count = int(count)
        stow_pending = bool(stow_pending)
        prev = self._count
        if prev == count and stow_pending == self._stow_pending:
            return _NO_LINES
        lines = []
        if prev is not None and count > prev:
            lines.append((LEVEL_WARN,
                          f'firmware CAN fault count {prev} -> {count}: {axis_label} '
                          f'silent on the Jugglebot bus for {int(silent_ms)} ms'))
        if stow_pending and not self._stow_pending:
            lines.append((LEVEL_WARN,
                          f'firmware deferred Stow is pending ({axis_label}, CAN fault '
                          f'#{count} since boot); it runs when every Leg is alive again'))
        self._count = count
        self._stow_pending = stow_pending
        return tuple(lines)
