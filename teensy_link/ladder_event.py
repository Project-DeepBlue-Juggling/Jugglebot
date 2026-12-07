"""Host decode of the can-bridge LADDER_EVENT and the ladder state on the heartbeat (FW 57, protocol 16, U7a).

A firmware *ladder* (ACTIVATE, DEACTIVATE, HOMING, HAND_MOVE_TO, the deferred Stow)
owns the drives it is moving (I-FW-25). The board says so on every heartbeat
(``flags`` bits 23-27, ``ladder_phase``, ``ladder_holding_mask``, ``ladder_owned_mask``)
and, when a ladder aborts, times out or ends abnormally, sends one LADDER_EVENT on
``PORT_EVENT`` exactly as it sends STOP_EVENT (at once, +2 ms, +5 ms, one ``ev_seq``).

This module is pure Python 3.8 on the generated codec, no ROS import. It offers

* :func:`decode_ladder_event` / :func:`decode_ladder_event_frame` -> :class:`LadderEventRecord`
  and :func:`describe_ladder_event`, the one readable ERROR line;
* :class:`LadderEventDeduper` (one ``ev_seq`` once, a counter separate from STOP_EVENT's);
* the heartbeat readers the host's behaviour needs (:func:`ladder_active_bits`,
  :func:`active_ladders`, :func:`ladder_running`, :func:`ladder_owns_axis`,
  :func:`axes_in_mask`), integer ops only.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

import teensy_link.protocol  # noqa: F401  (puts config/generated on sys.path)
import udp_protocol as _gen  # noqa: E402  the generated codec

from .stop_event import StopEventDeduper

LadderId = _gen.LadderId
LadderEventKind = _gen.LadderEventKind
LadderReason = _gen.LadderReason
_HF = _gen.HeartbeatT2JFlags

# HeartbeatT2J flags bits 23-27, in LadderId order (ACTIVATE=1 .. DEFERRED_STOW=5).
LADDER_ACTIVE_SHIFT = 23
LADDER_ACTIVE_MASK = (_HF.ACTIVATE_ACTIVE | _HF.DEACTIVATE_ACTIVE | _HF.HOMING_ACTIVE
                      | _HF.HAND_MOVE_ACTIVE | _HF.DEFERRED_STOW_ACTIVE)
BUSOFF_SUSTAINED_FLAG = int(_HF.BUSOFF_SUSTAINED)
NO_AXIS = 0xFF
HAND_AXIS = 6
NUM_AXES = 7
_INPUT_MODE_NAMES = {1: 'PASSTHROUGH', 5: 'TRAP_TRAJ', 0xFF: 'none'}


def axis_name(axis: int) -> str:
    """'Leg n' / 'Hand' (GLOSSARY); 'no axis' for the 0xFF sentinel."""
    a = int(axis)
    if a == NO_AXIS:
        return 'no axis'
    return 'Hand' if a == HAND_AXIS else 'Leg %d' % a


def axes_in_mask(mask: int) -> Tuple[int, ...]:
    """Axis numbers whose bit is set in a ladder mask (bit i = axis i, Hand = bit 6)."""
    m = int(mask)
    return tuple(i for i in range(NUM_AXES) if m & (1 << i))


def axes_text(mask: int) -> str:
    axes = axes_in_mask(mask)
    return ', '.join(axis_name(a) for a in axes) if axes else 'none'


def ladder_active_bits(flags: int) -> int:
    """The five ladder-active flag bits of a heartbeat ``flags`` word (0 = no ladder)."""
    return int(flags) & int(LADDER_ACTIVE_MASK)


def active_ladders(flags: int) -> Tuple[LadderId, ...]:
    """The :class:`LadderId` of every ladder the heartbeat flags say is running."""
    bits = ladder_active_bits(flags) >> LADDER_ACTIVE_SHIFT
    return tuple(LadderId(i + 1) for i in range(5) if bits & (1 << i))


def ladder_running(hb) -> bool:
    """True iff a firmware ladder is running (any of flags bits 23-27)."""
    return ladder_active_bits(hb.flags) != 0


def ladder_owns_axis(hb, axis: int) -> bool:
    """True iff a running ladder owns ``axis`` (``ladder_owned_mask`` bit; Hand = 6)."""
    return bool(int(hb.ladder_owned_mask) & (1 << int(axis)))


def busoff_sustained(hb) -> bool:
    """HeartbeatT2J flags bit 28: a Jugglebot-bus BUS_OFF episode has lasted >= 50 ms."""
    return bool(int(hb.flags) & BUSOFF_SUSTAINED_FLAG)


@dataclass(frozen=True)
class LadderEventRecord:
    """One decoded LADDER_EVENT. Per-axis tuples are axis-indexed (Legs 0..5, Hand 6)."""

    ev_seq: int
    repeat: int
    ladder: LadderId
    kind: LadderEventKind
    reason: LadderReason
    phase: int
    holding_mask: int
    holding_axis: int
    owned_mask: int
    t_mono_us: int
    tx_mono_us: int
    ladder_tx_fail: int
    target: Tuple[float, ...]
    pos: Tuple[float, ...]
    vel: Tuple[float, ...]
    input_mode: Tuple[int, ...]
    axis_state: Tuple[int, ...]
    result: Tuple[int, ...]


def _enum(cls, value):
    try:
        return cls(int(value))
    except ValueError:
        return int(value)       # an unknown value from a newer board stays readable


def decode_ladder_event(payload: bytes) -> LadderEventRecord:
    """Decode a LADDER_EVENT payload (the bytes after the 8-byte header)."""
    if len(payload) != _gen.LADDER_EVENT_SIZE:
        raise ValueError(f"LADDER_EVENT payload is {len(payload)} B, expected {_gen.LADDER_EVENT_SIZE}")
    m = _gen.LadderEvent.unpack(payload)
    return LadderEventRecord(
        ev_seq=m.ev_seq, repeat=m.repeat, ladder=_enum(LadderId, m.ladder), kind=_enum(LadderEventKind, m.kind),
        reason=_enum(LadderReason, m.reason), phase=m.phase, holding_mask=m.holding_mask,
        holding_axis=m.holding_axis, owned_mask=m.owned_mask, t_mono_us=m.t_mono_us, tx_mono_us=m.tx_mono_us,
        ladder_tx_fail=m.ladder_tx_fail, target=tuple(m.target), pos=tuple(m.pos), vel=tuple(m.vel),
        input_mode=tuple(m.input_mode), axis_state=tuple(m.axis_state), result=tuple(m.result))


def decode_ladder_event_frame(frame: bytes) -> LadderEventRecord:
    """Validate a whole datagram (magic, version, length, CRC) and decode it.
    Raises ValueError on a bad frame or a frame that is not a LADDER_EVENT."""
    msg_type, _seq, payload = _gen.decode_frame(frame)
    if msg_type != _gen.MsgType.LADDER_EVENT:
        raise ValueError(f"msg_type 0x{msg_type:02X} is not LADDER_EVENT")
    return decode_ladder_event(payload)


def is_ladder_event_frame(frame: bytes) -> bool:
    """Cheap test of the header's MsgType byte (byte 3 of the frame: magic u16, version u8, msg_type u8) without a CRC check."""
    return len(frame) > 3 and frame[3] == int(_gen.MsgType.LADDER_EVENT)


def _name(v) -> str:
    return getattr(v, 'name', 'v%d' % int(v))


def describe_ladder_event(rec: LadderEventRecord) -> str:
    """One readable line: ladder, kind, reason, phase, the axis that held it, and the
    per-axis target, position and commanded mode of every axis the ladder owned (or,
    failing that, the holding axes).

    "ACTIVATE HAND_PARK_TIMEOUT (reason TIMEOUT) in phase 3 held by Hand: Hand target 0.0000
    pos 0.0613 rev, mode TRAP_TRAJ" is what 2026-12-07 would have printed."""
    shown = axes_in_mask(rec.holding_mask) or axes_in_mask(rec.owned_mask)
    per_axis = '; '.join(
        '%s target %.4f pos %.4f rev, mode %s' % (
            axis_name(a), rec.target[a], rec.pos[a],
            _INPUT_MODE_NAMES.get(int(rec.input_mode[a]), 'mode%d' % int(rec.input_mode[a])))
        for a in shown) or 'no axis detail'
    return ('firmware ladder %s %s (reason %s) in phase %d, held by %s [holding: %s; owned: %s]: %s '
            '(ladder TX failures since boot %d; LADDER_EVENT #%d)' % (
                _name(rec.ladder), _name(rec.kind), _name(rec.reason), rec.phase,
                axis_name(rec.holding_axis), axes_text(rec.holding_mask), axes_text(rec.owned_mask),
                per_axis, rec.ladder_tx_fail, rec.ev_seq))


#: The LADDER_EVENT kinds that END a ladder abnormally (or start its RETURN). ARM_REFUSED and
#: STREAM_SUPPRESSED are reports about the stream, HELD and SLEW_CLAMP are reserved: none of
#: those says how the ladder ended.
ABNORMAL_END_KINDS = frozenset((
    LadderEventKind.ABORT, LadderEventKind.RETURN_START, LadderEventKind.TIMEOUT,
    LadderEventKind.HAND_PARK_TIMEOUT, LadderEventKind.END_FAILED))

#: Operator-facing ladder names (GLOSSARY terms).
LADDER_TITLES = {
    LadderId.ACTIVATE: 'Activate', LadderId.DEACTIVATE: 'Deactivate', LadderId.HOMING: 'Homing',
    LadderId.HAND_MOVE: 'Hand move', LadderId.DEFERRED_STOW: 'Stow'}

HAND_AXIS = 6


def ladder_end_text(rec: LadderEventRecord, elapsed_s=None, legs_text=None) -> str:
    """The operator-facing failure text of the operation an abnormal LADDER_EVENT ended.

    2026-12-07 reads: "Activate ended: the Hand did not park (0.061 rev from its park
    position after 10 s); the Hand is Idle; Legs are at the Active pose". ``elapsed_s`` is
    the host's time since it requested the ladder; ``legs_text`` is what the host knows of
    the Legs (None: say nothing)."""
    title = LADDER_TITLES.get(rec.ladder, _name(rec.ladder))
    if rec.kind == LadderEventKind.HAND_PARK_TIMEOUT:
        off = abs(float(rec.pos[HAND_AXIS]) - float(rec.target[HAND_AXIS]))
        after = (' after %.0f s' % elapsed_s) if elapsed_s is not None else ''
        cause = ('the Hand did not park (%.3f rev from its park position%s); the Hand is Idle'
                 % (off, after))
    else:
        cause = '%s (reason %s) in phase %d' % (_name(rec.kind), _name(rec.reason), rec.phase)
        a = int(rec.holding_axis)
        if 0 <= a <= HAND_AXIS:
            cause += ', held by %s at %.4f rev (target %.4f)' % (
                axis_name(a), float(rec.pos[a]), float(rec.target[a]))
    text = '%s ended: %s' % (title, cause)
    if legs_text:
        text += '; ' + legs_text
    return text


class LadderEventDeduper(StopEventDeduper):
    """:class:`StopEventDeduper` for the LADDER_EVENT counter (its own ``ev_seq`` stream,
    independent of STOP_EVENT's): passes each ``ev_seq`` once, counts the ones never seen."""
