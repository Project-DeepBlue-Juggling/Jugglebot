"""Host decode of the can-bridge STOP_EVENT (FW 56 (the stall work, formerly called FW 54), U5; proposed I-FW-22).

The firmware sends one STOP_EVENT per lane-group edge (a STOP entry, the first
refusal of a stop, a resume, the I-FW-20 tentative-refusal stop, the FW 52
legacy-entry refusal stop) to the Jetson's ``PORT_EVENT`` within 2 ms of the
interp ISR tick that took it, and repeats it at +2 and +5 ms with the same
``ev_seq``. This module turns the bytes into a :class:`StopEventRecord` and
offers :class:`StopEventDeduper`, which passes each ``ev_seq`` once and counts
the ones that never arrived. It is pure Python 3.8 on the generated codec
(``config/generated/udp_protocol.py``, re-exported via ``teensy_link.protocol``),
with no ROS import, so the forwarder process can use it.

The curve a record describes: ``c1_curve`` -> the twin's
``hand_c1_stop_eval(entry_p, entry_v, A, J, t)``, else
``stop_eval(entry_p, entry_v, entry_a, stop_d_s, t)``, with ``t`` the time since
``entry_wall_us`` (wall clock, the Setpoint ``t_origin_us`` domain) or
``entry_mono_us`` (bridge monotonic); ``in_hold`` -> rest at ``final_p``.
``final_p`` is the curve at ``stop_d_s``, computed in the ISR with the
scheduler's own arithmetic: the position the group then holds.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import teensy_link.protocol  # noqa: F401  (puts config/generated on sys.path)
import udp_protocol as _gen  # noqa: E402  the generated codec

GROUP_LEGS = 0
GROUP_HAND = 1
STOP_KINDS = frozenset((_gen.StopEventKind.C1_STOP, _gen.StopEventKind.C2_STOP,
                        _gen.StopEventKind.TENT_REFUSAL_STOP, _gen.StopEventKind.ENTRY_REFUSAL_STOP))
REFUSAL_KINDS = frozenset((_gen.StopEventKind.REFUSAL, _gen.StopEventKind.TENT_REFUSAL_STOP,
                           _gen.StopEventKind.ENTRY_REFUSAL_STOP))
_F = _gen.StopEventFlags


@dataclass(frozen=True)
class StopEventRecord:
    """One decoded STOP_EVENT. Axis tuples are axis-indexed (legs 0..5, Hand 6);
    :attr:`axes` names the ones that belong to this group."""

    ev_seq: int
    group: int
    kind: _gen.StopEventKind
    flags: int
    repeat: int
    entry_wall_us: int
    entry_mono_us: int
    isr_mono_us: int
    tx_mono_us: int
    stop_d_s: float
    play_t_start_wall_us: Optional[int]
    edge_frame_t_start_wall_us: Optional[int]
    entry_p: Tuple[float, ...]
    entry_v: Tuple[float, ...]
    entry_a: Tuple[float, ...]
    final_p: Tuple[float, ...]
    sched_stops: int
    sched_hand_c1_stops: int
    sched_refused: int
    g_stops: int
    g_refused: int
    g_resumes: int
    g_tent_refused: int
    ev_overflow: int
    dn_port_seq_gaps: Dict[int, int]

    @property
    def axes(self) -> Tuple[int, ...]:
        return (6,) if self.group == GROUP_HAND else tuple(range(6))

    @property
    def is_stop(self) -> bool:
        """The edge entered a stop (the group stops on this record's curve)."""
        return self.kind in STOP_KINDS

    @property
    def is_refusal(self) -> bool:
        return self.kind in REFUSAL_KINDS

    @property
    def is_resume(self) -> bool:
        return self.kind == _gen.StopEventKind.RESUME

    @property
    def latched(self) -> bool:
        return bool(self.flags & _F.LATCHED)

    @property
    def output_enabled(self) -> bool:
        return bool(self.flags & _F.OUTPUT_ENABLED)

    @property
    def c1_curve(self) -> bool:
        return bool(self.flags & _F.C1_CURVE)

    @property
    def in_hold(self) -> bool:
        return bool(self.flags & _F.IN_HOLD)

    @property
    def time_synced(self) -> bool:
        return bool(self.flags & _F.TIME_SYNCED)

    @property
    def edge_to_send_us(self) -> int:
        """ISR tick to this copy's send, on the bridge clock (I-FW-22: <= 2000 on copy 0)."""
        return self.tx_mono_us - self.isr_mono_us


def decode_stop_event(payload: bytes) -> StopEventRecord:
    """Decode a STOP_EVENT payload (the bytes after the 8-byte header)."""
    if len(payload) != _gen.STOP_EVENT_SIZE:
        raise ValueError(f"STOP_EVENT payload is {len(payload)} B, expected {_gen.STOP_EVENT_SIZE}")
    m = _gen.StopEvent.unpack(payload)
    ports = {}
    for port, gaps in zip(m.dn_port, m.dn_port_seq_gaps):
        if port:
            ports[int(port)] = int(gaps)
    return StopEventRecord(
        ev_seq=m.ev_seq, group=m.group, kind=_gen.StopEventKind(m.kind), flags=m.flags, repeat=m.repeat,
        entry_wall_us=m.entry_wall_us, entry_mono_us=m.entry_mono_us, isr_mono_us=m.isr_mono_us,
        tx_mono_us=m.tx_mono_us, stop_d_s=m.stop_d_s,
        play_t_start_wall_us=m.play_t_start_wall_us if m.flags & _F.PLAY_VALID else None,
        edge_frame_t_start_wall_us=m.edge_frame_t_start_wall_us if m.flags & _F.FRAME_VALID else None,
        entry_p=tuple(m.entry_p), entry_v=tuple(m.entry_v), entry_a=tuple(m.entry_a), final_p=tuple(m.final_p),
        sched_stops=m.sched_stops, sched_hand_c1_stops=m.sched_hand_c1_stops, sched_refused=m.sched_refused,
        g_stops=m.g_stops, g_refused=m.g_refused, g_resumes=m.g_resumes, g_tent_refused=m.g_tent_refused,
        ev_overflow=m.ev_overflow, dn_port_seq_gaps=ports)


def decode_stop_event_frame(frame: bytes) -> StopEventRecord:
    """Validate a whole datagram (magic, version, length, CRC) and decode it.
    Raises ValueError on a bad frame or a frame that is not a STOP_EVENT."""
    msg_type, _seq, payload = _gen.decode_frame(frame)
    if msg_type != _gen.MsgType.STOP_EVENT:
        raise ValueError(f"msg_type 0x{msg_type:02X} is not STOP_EVENT")
    return decode_stop_event(payload)


class StopEventDeduper:
    """Pass each ``ev_seq`` once (the first copy to arrive, whichever it is) and
    track the ``ev_seq`` values not seen: an edge lost on all three copies, or
    dropped by the bridge's full ring (``ev_overflow`` tells the two apart).
    Copies of different edges interleave on the wire (edge 6's first copy goes
    before edge 5's +2 ms copy), so a late copy of a missing edge is accepted
    and leaves :attr:`missing`. The first ``ev_seq`` seen opens the window (edges
    before the host started are not counted); an older one that is neither seen
    nor missing (a bridge reboot restarts at 1) starts a new window.

    A bridge reboot is detected BEFORE the duplicate test (audit finding 5 of FW 57):
    after a reboot ``ev_seq`` restarts at 1, so the first new edges carry numbers still
    in the seen-set and were dropped as duplicates. The record's ``tx_mono_us`` (the
    bridge's monotonic clock at send, which every copy carries in send order) going
    backwards by more than :attr:`REBOOT_BACKSTEP_US` is a new boot: the state resets
    and the record is accepted. Copies of one edge leave within milliseconds of each
    other in send order, so no copy or interleave steps back by a second; a reboot
    restarts the clock at 0 and needs more than a second to bring the link up, so any
    reboot of a bridge that had been up for more than about two seconds is seen. A
    reboot earlier than that still falls to the ``ev_seq`` rule below."""

    WINDOW = 64
    REBOOT_BACKSTEP_US = 1_000_000

    def __init__(self) -> None:
        self.last_seq = 0
        self.duplicates = 0
        self.reboots = 0
        self._seen = set()
        self._missing = set()
        self._last_tx_mono_us = None

    @property
    def missing(self) -> int:
        """Edges inside the window that no copy has delivered (yet)."""
        return len(self._missing)

    def _reset(self) -> None:
        dup, boots = self.duplicates, self.reboots
        self.__init__()
        self.duplicates, self.reboots = dup, boots

    def accept(self, rec) -> bool:
        s = rec.ev_seq
        t = getattr(rec, 'tx_mono_us', None)
        if t is not None:
            t = int(t)
            last_t = self._last_tx_mono_us
            if last_t is not None and t + self.REBOOT_BACKSTEP_US < last_t:
                self._reset()                  # the bridge clock went backwards: a reboot
                self.reboots += 1
            if self._last_tx_mono_us is None or t > self._last_tx_mono_us:
                self._last_tx_mono_us = t
        if s in self._seen:
            self.duplicates += 1
            return False
        if s < self.last_seq and s not in self._missing:
            last_t = self._last_tx_mono_us
            self._reset()     # older than the newest yet never missed: a new epoch (the bridge rebooted)
            self._last_tx_mono_us = t if t is not None else last_t
        self._seen.add(s)
        if s > self.last_seq:
            if self.last_seq:
                self._missing.update(range(max(self.last_seq + 1, s - self.WINDOW), s))
            self.last_seq = s
        else:
            self._missing.discard(s)
        floor = self.last_seq - self.WINDOW
        self._seen = {x for x in self._seen if x > floor}
        return True
