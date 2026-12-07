"""Console text and edge detectors for CAN bus faults on the Jugglebot core bus.

Pure Python, no ROS and no ``teensy_link`` import (duck-typed on the
``CanErrors`` / ``HeartbeatT2J`` field names), so it is unit-testable without a
node. Logging only: nothing here decides when a Fault is raised, and no threshold
reads it. ``teensy_bridge_node`` owns the call sites.

Why it exists (``logbook/2026-12-07-can-bus-fault-console-lines.md``): on
2026-12-07 the core bus (then on CAN2: the Legs, the Hand, the Platform Teensy) had bit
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

# ── Bus role map (FW 57) ─────────────────────────────────────────────────────
# Which FlexCAN controller each can-bridge bus role runs on. The board reports
# its map in BridgeIdentity (ctrl_jugglebot, ctrl_ball_butler, ctrl_wave_camera,
# controller numbers 1..3; 0 = not reported); the host's own expectation is the
# generated CAN_BRIDGE_ROLE_CONTROLLERS (protocol_config.yaml
# can_bus.bridge_roles). Every console line that names the Jugglebot bus takes
# its controller from the REPORTED map, so the console tells the truth after a
# swap; before the first identity frame it falls back to the expected map.
ROLE_FIELDS = (('jugglebot', 'ctrl_jugglebot'), ('ball_butler', 'ctrl_ball_butler'),
               ('wave_camera', 'ctrl_wave_camera'))
_reported_role_map: dict | None = None


def expected_role_map() -> dict:
    """{role: controller number} from this host tree's generated config."""
    from jugglebot import protocol_config as proto
    return dict(proto.CAN_BRIDGE_ROLE_CONTROLLERS)


def role_map_from_identity(bi) -> dict | None:
    """{role: controller number} from a BridgeIdentity, or None if not reported."""
    m = {role: int(getattr(bi, field, 0) or 0) for role, field in ROLE_FIELDS}
    return None if not any(m.values()) else m


def role_map_line(m: dict) -> str:
    """'can-bridge bus roles: jugglebot=CAN1 ball_butler=CAN2 wave_camera=CAN3'."""
    return 'can-bridge bus roles: ' + ' '.join(
        f'{role}=CAN{int(m.get(role, 0))}' for role, _ in ROLE_FIELDS)


def role_map_mismatch(reported: dict | None, expected: dict) -> str | None:
    """The refusal text when the board's map differs from the host's, else None."""
    if reported is None or reported == expected:
        return None
    return (f'can-bridge bus role MISMATCH: the board reports '
            f'{role_map_line(reported)[len("can-bridge bus roles: "):]}, this host '
            f'expects {role_map_line(expected)[len("can-bridge bus roles: "):]} '
            f'(protocol_config.yaml can_bus.bridge_roles) - refuse to arm. Flash the '
            f'can-bridge built from this tree, or fix the table to match the looms.')


def set_reported_role_map(m: dict | None) -> None:
    global _reported_role_map
    _reported_role_map = dict(m) if m else None


def jugglebot_ctrl() -> str:
    """'CAN1' etc: the Jugglebot bus controller, reported if known, else expected."""
    m = _reported_role_map
    if m is None:
        try:
            m = expected_role_map()
        except Exception:  # noqa: BLE001  (no generated config: name it unknown)
            return 'CAN?'
    return f'CAN{int(m.get("jugglebot", 0))}'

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


def fatal_can_text(*, bus_off_sustained: bool, can_bus_down: bool, axis_label: str,
                   silent_ms: int, trip_count: int, ce,
                   episode_open_ms: int = 0, episode_max_ms: int = 0,
                   entries: int = 0, episodes_sustained: int = 0) -> str:
    """The ``robot_state.error[]`` string for a fatal CAN condition.

    Keeps the historical prefix ``"Fatal CAN bus issue."`` (the GUI shows
    ``error[0]`` verbatim and tests match the prefix), then names the
    condition(s) that fired and appends that bus's counters.

    A bus-off is fatal only as a SUSTAINED episode (FW 57, owner decision
    2026-12-07): the argument is ``bus_off_sustained``, and there is no way to ask
    for the text of an instantaneous BUS_OFF sample, because that sample is no
    longer a Fault.
    """
    causes = []
    if bus_off_sustained:
        causes.append(
            f'sustained BUS_OFF episode on the Jugglebot core bus ({jugglebot_ctrl()}): open '
            f'{int(episode_open_ms)} ms, longest {int(episode_max_ms)} ms, '
            f'{int(entries)} entries and {int(episodes_sustained)} sustained '
            f'episodes since boot (the firmware rule: an episode open 50 ms)')
    if can_bus_down:
        causes.append(f'firmware CAN_BUS_DOWN: {axis_label} silent '
                      f'{int(silent_ms)} ms (trip #{int(trip_count)} since boot)')
    if not causes:
        causes.append('cause not identified')
    return f'{FATAL_PREFIX} {"; ".join(causes)}. {jugglebot_ctrl()} counters: {absolute_str(ce)}'


SUSTAINED_HOLD_S = 2.0   # a counter rise (one-sample edge) stays fatal this long


class BusOffSustain:
    """The ONLY source of a bus-off Fault: the firmware's sustained-episode verdict.

    ``update(now, flags_sustained, episodes_sustained)`` returns True when the
    heartbeat flag (bit 28) is set, or when the sustained-episode counter ROSE
    since the last sample (held for ``SUSTAINED_HOLD_S`` so a one-heartbeat edge
    is not missed by a slower publisher). An instantaneous BUS_OFF health sample
    (``bus1_health == BUS_OFF``) is deliberately not an input: a 1.4 ms bus-off is
    sampled with about 1.4 % probability and would Fault on an isolated entry
    (owner decision 2026-12-07, ``logbook/2026-12-07-fw57-ladder-lane.md``).
    The first sample sets the baseline (a history of episodes before the host
    connected is not a rise); a counter that went down means a bridge reboot.
    """

    def __init__(self, hold_s: float = SUSTAINED_HOLD_S):
        self._hold = float(hold_s)
        self._count = None
        self._until = 0.0

    def update(self, now: float, flags_sustained: bool, episodes_sustained: int) -> bool:
        n = int(episodes_sustained)
        prev = self._count
        if prev is None or n < prev:
            self._count = n
        elif n > prev:
            self._count = n
            self._until = now + self._hold
        return bool(flags_sustained) or now < self._until


BUSOFF_NOT_FATAL_NOTE = (' [instantaneous sample: it did not reach the 50 ms sustained-episode '
                         'rule, so this is not a Fault]')
BUSOFF_FATAL_NOTE = ' [sustained episode (flag bit 28 / counter): Fault]'


def _off_note(health: int, sustained: bool) -> str:
    if health != HEALTH_BUS_OFF:
        return ''
    return BUSOFF_FATAL_NOTE if sustained else BUSOFF_NOT_FATAL_NOTE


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

    def update(self, now: float, health: int, ce, sustained: bool = False):
        health = int(health)
        last = self._last
        if health == last and health == HEALTH_OK:
            # Quiet path: refresh the baseline by reference (CanErrors frames are
            # replaced, not mutated, so a held reference is a snapshot). No work.
            self._ok_snap = ce
            return _NO_LINES
        if health == last:
            return self._summary(now, health, ce, sustained)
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
            text = (f'Jugglebot core bus ({jugglebot_ctrl()}) degraded: OK -> {health_name(health)}; '
                    f'counters since the last OK: {deltas_str(base, snapshot(ce))}')
            level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
            return ((level, text + _off_note(health, sustained)),)
        # WARN <-> BUS_OFF while already degraded.
        self._episode_edges += 1
        if health > self._peak:
            self._peak = health
        level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
        text = (f'Jugglebot core bus ({jugglebot_ctrl()}) {health_name(last)} -> {health_name(health)} '
                f'after {now - self._onset_t:.1f} s degraded; counters since the last OK: '
                f'{deltas_str(snapshot(self._onset_snap), snapshot(ce))}')
        return ((level, text + _off_note(health, sustained)),)

    def _summary(self, now: float, health: int, ce, sustained: bool = False):
        if self._onset_t is None or now - self._last_summary_t < self._period:
            return _NO_LINES
        self._last_summary_t = now
        level = LEVEL_ERROR if health == HEALTH_BUS_OFF else LEVEL_WARN
        text = (f'Jugglebot core bus ({jugglebot_ctrl()}) still {health_name(health)} after '
                f'{now - self._onset_t:.0f} s (worst {health_name(self._peak)}); '
                f'counters since the last OK: '
                f'{deltas_str(snapshot(self._onset_snap), snapshot(ce))}')
        return ((level, text + _off_note(health, sustained)),)

    def _recovery(self, now: float, ce):
        if self._onset_t is None:
            return _NO_LINES        # boot UNKNOWN -> OK: not a recovery
        text = (f'Jugglebot core bus ({jugglebot_ctrl()}) recovered to OK after '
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


# (HeartbeatT2J attribute, console label, level). The FW 57 safety counters: each
# is cumulative since boot, so a RISE is the event. The two ERROR ones are the
# conditions that mean a command did not reach the wire or a Leg stream was
# silenced while the robot is Armed; the rest are WARN.
SAFETY_COUNTERS = (
    ('leg_slew_clamps', 'Leg stream slew clamps (position choke)', LEVEL_WARN),
    ('leg_tx_refused', 'Leg frames refused by the lane or the choke', LEVEL_WARN),
    ('lane_start_refused', 'Leg lane starts refused', LEVEL_WARN),
    ('ladder_tx_fail', 'ladder sends whose result was ignored (not on the wire)', LEVEL_ERROR),
    ('arm_refused_ladder', 'arm requests refused because a ladder owns the drives', LEVEL_WARN),
    ('stream_suppressed_ticks', 'stream ticks suppressed while Armed (a ladder owns a Leg)', LEVEL_ERROR),
    ('txq_jb_overwrites', 'Jugglebot-bus TX queue overwrites (frames lost in the 64-slot queue)', LEVEL_WARN),
)
SAFETY_THROTTLE_S = 2.0


class SafetyCounterWatch:
    """One console line per rise of a FW 57 safety counter, throttled.

    Quiet path: one integer compare per counter, no allocation, no formatting. A
    rise inside the throttle window is NOT consumed (the baseline stays), so the
    next line carries the whole accumulated delta. A counter that went down means
    the bridge rebooted; its current value is then the increment.
    """

    def __init__(self, throttle_s: float = SAFETY_THROTTLE_S):
        self._throttle = float(throttle_s)
        self._base = None               # list of ints, set by the first sample
        self._last_emit = None

    def update(self, now: float, hb):
        base = self._base
        if base is None:
            self._base = [int(getattr(hb, a)) for a, _, _ in SAFETY_COUNTERS]
            return _NO_LINES
        changed = False
        for i, (attr, _, _) in enumerate(SAFETY_COUNTERS):
            if int(getattr(hb, attr)) != base[i]:
                changed = True
                break
        if not changed:
            return _NO_LINES
        if self._last_emit is not None and now - self._last_emit < self._throttle:
            # A decrease (reboot) is absorbed immediately so it cannot wedge the baseline high.
            for i, (attr, _, _) in enumerate(SAFETY_COUNTERS):
                if int(getattr(hb, attr)) < base[i]:
                    base[i] = 0
            return _NO_LINES
        lines = []
        for i, (attr, label, level) in enumerate(SAFETY_COUNTERS):
            cur = int(getattr(hb, attr))
            d = cur - base[i] if cur >= base[i] else cur
            base[i] = cur
            if d:
                extra = ''
                if attr == 'leg_slew_clamps':
                    extra = f'; worst excess so far {float(hb.leg_slew_excess_max):.4f} rev'
                lines.append((level, f'firmware counter: {label} +{d} (total {cur} since boot){extra}'))
        self._last_emit = now
        return tuple(lines)


_LADDER_BIT_NAMES = ('ACTIVATE', 'DEACTIVATE', 'HOMING', 'HAND_MOVE_TO', 'DEFERRED_STOW')
_LADDER_SHIFT = 23
_LADDER_BITS = 0x1F << _LADDER_SHIFT


def _owned_text(mask: int) -> str:
    axes = [('Hand' if i == 6 else f'Leg {i}') for i in range(7) if mask & (1 << i)]
    return ', '.join(axes) if axes else 'none'


class LadderStateWatch:
    """INFO lines for firmware ladder state transitions (heartbeat flags bits 23-27).

    One line when a ladder starts, one when it ends, and one per change of the
    running ladder's phase while it runs. Quiet path: three integer compares.
    """

    def __init__(self):
        self._bits = 0
        self._phase = 0
        self._started = {}

    def update(self, now: float, flags: int, phase: int, owned_mask: int, holding_mask: int):
        bits = int(flags) & _LADDER_BITS
        phase = int(phase)
        if bits == self._bits and (phase == self._phase or not bits):
            if not bits:
                self._phase = phase
            return _NO_LINES
        lines = []
        old, self._bits = self._bits, bits
        for i, name in enumerate(_LADDER_BIT_NAMES):
            b = 1 << (_LADDER_SHIFT + i)
            if bits & b and not old & b:
                self._started[i] = now
                lines.append((LEVEL_INFO,
                              f'firmware ladder {name} started: owns [{_owned_text(int(owned_mask))}], '
                              f'phase {phase}'))
            elif old & b and not bits & b:
                t0 = self._started.pop(i, None)
                took = '' if t0 is None else f' after {now - t0:.2f} s'
                lines.append((LEVEL_INFO, f'firmware ladder {name} ended{took}'))
        if bits and bits == old and phase != self._phase:
            lines.append((LEVEL_INFO,
                          f'firmware ladder phase {self._phase} -> {phase}; owns '
                          f'[{_owned_text(int(owned_mask))}], holding [{_owned_text(int(holding_mask))}]'))
        self._phase = phase
        return tuple(lines)
