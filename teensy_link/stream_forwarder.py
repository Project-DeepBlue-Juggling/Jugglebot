"""Setpoint stream forwarder: the :5557 -> can-bridge SETPOINT path in its own process.

**I-STREAM-3 (proposed):** the setpoint forwarding path MUST run in a process that
never imports rclpy; its loop gaps > 10 ms MUST be counted and reported.

Why. Today the 40 Hz Knot stream is forwarded by a thread inside the rclpy node
``teensy_bridge_node`` (``_SetpointCommandSource`` + ``_setpoint_loop`` +
``_process_setpoint``). That thread shares the GIL with a MultiThreadedExecutor
and stalls 34-58 ms about once per ten Attempts; the firmware's 70 ms cover then
runs out, it STOPs the Hand and the Attempt ends in a guard fault. This module is
the same forward, with the same pump, in a process that has no executor.

Run: ``python -m teensy_link.stream_forwarder --fd N --sub-addr tcp://127.0.0.1:5557
--teensy-host H --teensy-port P --stall-file PATH`` (the parent hands over one end of
an ``AF_UNIX`` ``SOCK_SEQPACKET`` socketpair as fd N; see :class:`ForwarderProcess`).

Import graph (checked by ``tests/teensy_link/test_stream_forwarder.py``): stdlib +
``zmq`` + ``msgpack`` + ``teensy_link`` (``protocol``, ``setpoint_pump``; the package
``__init__`` also pulls ``client`` and friends, all pure Python). No ``rclpy``, no
``jugglebot`` package, no ``numpy``, nothing from ``ros_ws``.

Behaviour
---------
* Owns a ZMQ SUB (RCVHWM=2) connected AT PROCESS START, so the slow-joiner window is
  closed long before the first ENABLE. While disabled it keeps draining and discards
  (counted), so no stale frame is waiting at ENABLE.
* Blocks in a ``zmq.Poller``. No 1 kHz poll. While ENABLED the poll timeout is
  :data:`POLL_ENABLED_MS` (a bounded wake so the loop gap is measurable and the
  stall instrument is re-armed; 250 wakes/s, negligible); while disabled it is
  :data:`POLL_DISABLED_MS`.
* Drains newest-only exactly like ``_SetpointCommandSource.recv_latest`` and counts
  every discarded frame (:func:`drain_newest`).
* Runs the unchanged :class:`teensy_link.setpoint_pump.SetpointPump`; sends the
  frame with its own monotonic setpoint seq.
* Edge-driven control. ENABLE / DISABLE are never a liveness lease: a stalled parent
  must not stop the stream. Disabled, link-not-allowed, or after any internal error
  it sends NOTHING (the firmware's cover STOP and 250 ms SETPOINT_STALE E-stop are
  the safe state; no other is invented here).
* Parent death -> exit (PR_SET_PDEATHSIG + EOF on the control socket).

FW 56 (the stall work, formerly called FW 54) hold (U7, I-STREAM-2 proposed; the rules are :mod:`teensy_link.stream_hold`'s docstring)
---------------------------------------------------------------------------------------------
* A UDP socket bound to the can-bridge's PORT_EVENT (``--event-port``; 0 = none) is polled with
  the SUB.  **R1:** on every wake the event socket is drained completely and every STOP_EVENT
  is handed to :class:`~teensy_link.stream_hold.HoldLogic` BEFORE the SUB is drained or any
  frame is sent, so after a stall of this process a queued event is handled before any queued
  frame.  Each raw event datagram is also relayed to the parent (``stop_event`` with the
  forwarder's receipt wall time, best-effort; ``ForwarderProcess.take_stop_events``).
* Every pump-built frame goes through ``HoldLogic.on_frame`` (R2 pre-test / R3 hold), and
  ``HoldLogic.tick`` adds hold frames on the 25 ms cadence.  Disabled or link-not-allowed still
  sends nothing at all, holds included.
* ENABLE (the arm edge) releases every hold and drops every stop whose entry precedes it
  (:meth:`HoldLogic.arm_edge`), before any frame of the new armed period is sent.
* Control messages added: ``hold_clear`` {'arm_wall_us'} at the confirmed firmware disarm (releases
  a hold that began before that instant), ``group_state`` (the parent's
  heartbeat-derived lane-group state, the backstop for lost events) and the bench-only
  ``fault_delay`` {'ms'}, refused unless the process was started with ``--allow-fault-injection``.
"""

from __future__ import annotations

import argparse
import ctypes
import errno
import faulthandler
import gc
import os
import signal
import socket
import sys
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import msgpack

from . import protocol as p
from .setpoint_pump import SetpointPump
from .ladder_event import is_ladder_event_frame
from .stop_event import _gen as _udp, decode_stop_event_frame   # _udp: the generated codec (PORT_EVENT)
from .stream_hold import HoldLogic, committed_ok, finite_frame

# ── constants ────────────────────────────────────────────────────────────────

TOPIC_SETPOINT_CMD = b'setpoint'            # = ipc.TOPIC_SETPOINT_CMD (not imported: it pulls jugglebot)
DEFAULT_SUB_ADDR = 'tcp://127.0.0.1:5557'   # = ipc.SETPOINT_COMMAND_ADDR
GAP_EDGES_MS = (5.0, 10.0, 25.0, 50.0)
POLL_ENABLED_MS = 4
POLL_DISABLED_MS = 50
STATS_PERIOD_S = 0.1
STALL_TIMEOUT_S = 0.040
STALL_ACTIVE_WINDOW_S = 0.5     # "stream active" = a frame arrived this recently
DEFAULT_RT_PRIO = 20
DEFAULT_MAX_STALL_DUMPS = 20
CONTROL_FD_DEFAULT = 3
LOOP_STALL_REPORT_MS = 20.0     # a loop gap over this is recorded with its wall-clock END time
LOOP_STALL_IDLE_MS = 5000.0     # ...unless it is a stream restart (the in-process StallRing's idle_s)
MAX_STALLS_PER_STATS = 16       # recorded per stats window; the rest are only counted

# Control messages (parent -> forwarder), msgpack dicts keyed by 't'.
MSG_CONFIG = 'config'          # {'pump': {SetpointPump kwargs}}  (rebuilds the pump; disabled only)
MSG_ENABLE = 'enable'          # {}   pump.reset() then forward (bridge: _set_mpc_active(True))
MSG_DISABLE = 'disable'        # {}
MSG_LINK = 'link'              # {'allowed': bool}  (bridge: _link_latch.command_allowed())
MSG_PUMP_RESET = 'pump_reset'  # {'gen': int}  (bridge: reconnect reset; gen is echoed in stats as reset_gen)
MSG_TORQUE_RAMP = 'torque_ramp'  # {} (bridge: restart_torque_ramp, BN:6172/6220)
MSG_HAND_FF = 'hand_ff'        # {'k': float}  (bridge: set_hand_ff_gain, BN:10637)
MSG_SHUTDOWN = 'shutdown'      # {}
MSG_STATS = 'stats'            # forwarder -> parent
MSG_HOLD_CLEAR = 'hold_clear'  # {'arm_wall_us': int}  the arm edge (output enable false->true), wall us
MSG_GROUP_STATE = 'group_state'  # heartbeat-derived lane-group state; see HoldLogic.on_group_state
MSG_FAULT_DELAY = 'fault_delay'  # {'ms': float}  BENCH ONLY: stall the loop once at the next frame
MSG_LADDER_EVENT = 'ladder_event'  # forwarder -> parent: {'raw': bytes, 'rx_wall_us': int} one LADDER_EVENT datagram (FW 57; HoldLogic never sees it)
MSG_STOP_EVENT = 'stop_event'  # forwarder -> parent: {'raw': bytes, 'rx_wall_us': int} one STOP_EVENT datagram
STOP_EVENT_RELAY_MAX = 256     # parent side: relayed events kept between two takes (the oldest are dropped)
FAULT_DELAY_MAX_MS = 300.0     # the bench validation injects 30-240 ms


# ── pure helpers (unit-tested with injected clocks) ──────────────────────────

class LoopGapHistogram:
    """Loop-gap and forward-gap accounting over one reporting window.

    ``record(now)`` takes consecutive monotonic times; the gap since the previous
    call is binned as ``> edge`` counts (cumulative: a 30 ms gap counts in gt5, gt10
    and gt25). ``snapshot_and_reset`` returns the window and starts a new one; the
    previous-time is kept so a gap spanning two windows is not lost.
    """

    def __init__(self, edges_ms: Sequence[float] = GAP_EDGES_MS):
        self.edges_ms = tuple(float(e) for e in edges_ms)
        self._prev: Optional[float] = None
        self._reset_window()

    def _reset_window(self) -> None:
        self.counts = [0] * len(self.edges_ms)
        self.max_ms = 0.0
        self.n = 0

    def restart(self) -> None:
        """Forget the previous time (ENABLE edge: do not bin the disabled period)."""
        self._prev = None

    def record(self, now: float) -> Optional[float]:
        prev, self._prev = self._prev, float(now)
        if prev is None:
            return None
        gap = (float(now) - prev) * 1e3
        self.n += 1
        if gap > self.max_ms:
            self.max_ms = gap
        for i, e in enumerate(self.edges_ms):
            if gap > e:
                self.counts[i] += 1
        return gap

    def snapshot_and_reset(self) -> Dict[str, object]:
        out = {'max_ms': self.max_ms, 'n': self.n}
        for e, c in zip(self.edges_ms, self.counts):
            out['gt%d' % int(e)] = c
        self._reset_window()
        return out


class DrainResult:
    """One drain of the SUB: the newest frame plus what was discarded."""

    __slots__ = ('latest', 'n_dropped', 'oldest_dropped', 'newest_dropped')

    def __init__(self):
        self.latest: Optional[dict] = None
        self.n_dropped = 0
        self.oldest_dropped: Optional[dict] = None
        self.newest_dropped: Optional[dict] = None


def drain_newest(recv: Callable[[], Optional[dict]]) -> DrainResult:
    """Drain ``recv`` (returns one decoded frame dict, or None when empty) newest-only.

    Same semantics as ``teensy_bridge_node._SetpointCommandSource.recv_latest``
    (the twin; BN:1393-1423): every frame but the last is discarded and counted,
    the oldest and newest discarded ones kept by reference so the caller can log
    their seq / stamp / lag. The firmware itself promotes the newest DUE frame, so
    an older frame drained alongside a newer one could only be superseded.
    """
    r = DrainResult()
    while True:
        cmd = recv()
        if cmd is None:
            return r
        if r.latest is not None:
            if r.n_dropped == 0:
                r.oldest_dropped = r.latest
            r.n_dropped += 1
            r.newest_dropped = r.latest
        r.latest = cmd


def percentile_min_p50_max(vals: List[float]) -> Optional[Tuple[float, float, float]]:
    if not vals:
        return None
    s = sorted(vals)
    return (s[0], s[len(s) // 2], s[-1])


# ── process setup ────────────────────────────────────────────────────────────

def set_pdeathsig(sig: int = signal.SIGTERM) -> bool:
    """PR_SET_PDEATHSIG (Linux). NB: the signal fires when the *thread* that spawned
    us exits, so the parent must spawn from a long-lived thread. EOF on the control
    socket is the second, thread-independent path."""
    try:
        libc = ctypes.CDLL(None, use_errno=True)
        return libc.prctl(1, int(sig), 0, 0, 0) == 0   # PR_SET_PDEATHSIG = 1
    except Exception:  # noqa: BLE001
        return False


def try_realtime(prio: int) -> str:
    """SCHED_FIFO ``prio`` with fail-open to the normal class. Returns the class name."""
    if prio > 0:
        try:
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(int(prio)))
        except (PermissionError, OSError):
            pass
    cls = os.sched_getscheduler(0)
    if cls == os.SCHED_FIFO:
        return 'FIFO%d' % os.sched_getparam(0).sched_priority
    if cls == os.SCHED_RR:
        return 'RR'
    return 'OTHER'


# ── the forwarder ────────────────────────────────────────────────────────────

class StreamForwarder:
    """The loop. ``run()`` blocks until SHUTDOWN, control EOF or parent death."""

    def __init__(self, *, control: socket.socket, sub_addr: str,
                 teensy_addr: Tuple[str, int], stall_file: Optional[str] = None,
                 sched_class: str = 'OTHER', max_stall_dumps: int = DEFAULT_MAX_STALL_DUMPS,
                 parent_pid: int = 0, topic: bytes = TOPIC_SETPOINT_CMD,
                 stall_report_ms: float = LOOP_STALL_REPORT_MS,
                 event_addr: Optional[Tuple[str, int]] = None, allow_fault_injection: bool = False,
                 hold_enabled: bool = True, wall_us: Optional[Callable[[], int]] = None,
                 sleep: Callable[[float], None] = time.sleep):
        import zmq
        self._zmq = zmq
        self._ctl = control
        self._ctl.setblocking(False)
        self._ctx = zmq.Context()
        self._sub = self._ctx.socket(zmq.SUB)
        self._sub.setsockopt(zmq.RECONNECT_IVL, 100)       # as _SetpointCommandSource
        self._sub.setsockopt(zmq.RECONNECT_IVL_MAX, 200)
        self._sub.setsockopt(zmq.RCVHWM, 2)
        self._sub.connect(sub_addr)
        self._sub.setsockopt(zmq.SUBSCRIBE, topic)
        self._poller = zmq.Poller()
        self._poller.register(self._sub, zmq.POLLIN)
        self._poller.register(self._ctl.fileno(), zmq.POLLIN)
        # FW 56: the firmware event socket (PORT_EVENT), polled with the SUB (R1: read first).
        self._ev: Optional[socket.socket] = None
        self.event_bind_error: Optional[str] = None
        if event_addr is not None:
            try:
                # No SO_REUSEADDR: a second binder of PORT_EVENT would silently split the events;
                # a bind failure is loud (stderr, stats 'event_socket': False) and non-fatal.
                ev = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                ev.bind((str(event_addr[0]), int(event_addr[1])))
                ev.setblocking(False)
                self._ev = ev
                self._poller.register(ev.fileno(), zmq.POLLIN)
            except OSError as e:     # no events: R2 still runs on the exhaustion prediction
                self.event_bind_error = repr(e)
                sys.stderr.write('stream_forwarder: event socket %r: %r\n' % (event_addr, e))
        self._hold = HoldLogic(enabled=hold_enabled)
        self._wall_us = wall_us or (lambda: int(time.time() * 1_000_000))
        self._sleep = sleep
        self._allow_fault = bool(allow_fault_injection)
        self._fault_delay_ms = 0.0
        self.fault_delays_total = 0
        self.fault_refused_total = 0
        self.events_bad_total = 0
        self.nonfinite_frames_total = 0
        self.overcommitted_frames_total = 0

        self._udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._udp.setblocking(False)
        self._teensy = (str(teensy_addr[0]), int(teensy_addr[1]))

        self._pump: Optional[SetpointPump] = None
        self._enabled = False
        self._link_allowed = False
        self._seq = 0                       # own monotonic setpoint seq (wire is u16)
        self._sched = sched_class
        self._parent_pid = int(parent_pid)
        self._stop = False
        self._unpacker = msgpack
        # stall instrument
        self._stall_fh = open(stall_file, 'a') if stall_file else None
        self._stall_armed = False
        self._stall_dumps = 0
        self._max_stall_dumps = int(max_stall_dumps)
        # accounting
        self._loop_gap = LoopGapHistogram()
        self._fwd_gap = LoopGapHistogram()
        self._lat_ms: List[float] = []
        self._win_forwarded = 0
        self._win_dropped = 0
        self.forwarded_total = 0
        self.dropped_total = 0
        self.discarded_disabled_total = 0
        self.send_errors_total = 0
        self.rejected_total = 0
        self.last_reject: Optional[str] = None
        self.last_drop: Optional[dict] = None
        self.last_u0: Optional[list] = None
        self._last_frame_mono = -1e9
        self._next_stats = 0.0
        # audit fixes 2-4: reset generation echo, last-forward times (the node's STOP
        # verdict needs the OPEN forward gap), loop stalls with their wall-clock END time
        self._reset_gen = 0
        self._last_fwd_mono: Optional[float] = None
        self._last_fwd_wall: Optional[float] = None
        self._stall_report_ms = float(stall_report_ms)
        self._stalls: List[list] = []       # [end_wall_s, gap_ms, fwd_gap_ms | None]
        self._stalls_lost = 0

    # control ---------------------------------------------------------------
    def _handle(self, msg: dict) -> None:
        t = msg.get('t')
        if t == MSG_CONFIG:
            if self._enabled:
                return                      # never swap the pump under a live stream
            self._pump = SetpointPump(**msg['pump'])
        elif t == MSG_ENABLE:
            if self._pump is None:
                return                      # no config: stay silent (safe state)
            self._pump.reset()              # BN _set_mpc_active 0->1 edge
            self._flush_sub()
            self._loop_gap.restart()
            self._fwd_gap.restart()
            self._last_fwd_mono = None       # a new arm's open gap starts at its first forward
            self._last_fwd_wall = None
            # I-STREAM-2: a hold never outlives its armed period. Released here, before _enabled
            # lets any frame (hold or emitter) of the new period out.
            self._hold.arm_edge(self._wall_us())
            self._enabled = True
        elif t == MSG_DISABLE:
            self._enabled = False
            self._cancel_stall()
        elif t == MSG_LINK:
            self._link_allowed = bool(msg.get('allowed'))
        elif t == MSG_PUMP_RESET:
            if self._pump is not None:
                self._pump.reset()
            self._reset_gen = int(msg.get('gen', self._reset_gen))
        elif t == MSG_TORQUE_RAMP:
            if self._pump is not None:
                self._pump.restart_torque_ramp()
        elif t == MSG_HAND_FF:
            if self._pump is not None:
                self._pump.set_hand_ff_gain(float(msg['k']))
        elif t == MSG_SHUTDOWN:
            self._stop = True
        elif t == MSG_HOLD_CLEAR:
            self._hold.hold_clear(int(msg['arm_wall_us']), self._wall_us())
        elif t == MSG_GROUP_STATE:
            self._hold.on_group_state(msg, self._wall_us())
        elif t == MSG_FAULT_DELAY:
            ms = float(msg.get('ms', 0.0))
            if not self._allow_fault or not (0.0 < ms <= FAULT_DELAY_MAX_MS):
                self.fault_refused_total += 1
                sys.stderr.write('stream_forwarder: fault_delay refused (allowed=%s, ms=%r)\n'
                                 % (self._allow_fault, ms))
            else:
                self._fault_delay_ms = ms

    def _read_control(self) -> None:
        while True:
            try:
                data = self._ctl.recv(65536)
            except BlockingIOError:
                return
            except OSError:
                self._stop = True
                return
            if not data:                    # EOF: parent gone
                self._stop = True
                return
            try:
                msg = msgpack.unpackb(data, raw=False)
                if isinstance(msg, dict):
                    self._handle(msg)
            except Exception as e:  # noqa: BLE001 -- a bad control message never kills the stream
                sys.stderr.write('stream_forwarder: bad control message: %r\n' % (e,))

    # events (R1) -----------------------------------------------------------
    def _read_events(self) -> None:
        """Drain the event socket completely; every datagram reaches HoldLogic before any frame."""
        if self._ev is None:
            return
        while True:
            try:
                data = self._ev.recv(2048)
            except BlockingIOError:
                return
            except OSError:
                return
            if is_ladder_event_frame(data):
                # A firmware ladder abort record shares PORT_EVENT: relay it to the parent for the
                # console, never to HoldLogic (it is not a stop edge). Best-effort.
                try:
                    self._ctl.send(msgpack.packb({'t': MSG_LADDER_EVENT, 'raw': data,
                                                  'rx_wall_us': self._wall_us()}, use_bin_type=True))
                except (BlockingIOError, OSError):
                    pass
                continue
            try:
                rec = decode_stop_event_frame(data)
            except Exception:  # noqa: BLE001 -- a bad datagram is counted, never fatal
                self.events_bad_total += 1
                continue
            rx_wall_us = self._wall_us()
            self._hold.on_event(rec, rx_wall_us)
            try:
                self._ctl.send(msgpack.packb({'t': MSG_STOP_EVENT, 'raw': data, 'rx_wall_us': rx_wall_us},
                                             use_bin_type=True))
            except (BlockingIOError, OSError):
                pass                        # the relay is best-effort; the hold does not depend on it

    # sub -------------------------------------------------------------------
    def _recv_one(self) -> Optional[dict]:
        try:
            frames = self._sub.recv_multipart(flags=self._zmq.NOBLOCK)
        except self._zmq.Again:
            return None
        return msgpack.unpackb(frames[1], raw=False)

    def _flush_sub(self) -> None:
        try:
            while self._recv_one() is not None:
                pass
        except Exception:  # noqa: BLE001
            pass

    # stall instrument ------------------------------------------------------
    def _arm_stall(self, now: float) -> None:
        if (self._stall_fh is None or not self._enabled
                or self._stall_dumps >= self._max_stall_dumps
                or now - self._last_frame_mono > STALL_ACTIVE_WINDOW_S):
            self._cancel_stall()
            return
        faulthandler.dump_traceback_later(STALL_TIMEOUT_S, file=self._stall_fh)
        self._stall_armed = True

    def _cancel_stall(self) -> None:
        if self._stall_armed:
            faulthandler.cancel_dump_traceback_later()
            self._stall_armed = False

    # forwarding ------------------------------------------------------------
    def _forward(self, cmd: dict, now_mono: float) -> None:
        if not self._link_allowed:
            return                          # never command a dead link
        pump = self._pump
        t_origin_us = int(time.time() * 1_000_000)
        sp, reason = pump.build(cmd, t_origin_us)
        if reason is not None:
            self.rejected_total += 1
            self.last_reject = reason
            return
        if sp is None:
            return                          # feedback-only telemetry
        out = self._hold.on_frame(sp, self._wall_us())     # R2 / R3
        if out is None:
            return                          # withheld: discontinuous with a (predicted) stop
        if not self._send_sp(out):
            return
        ep = cmd.get('knot_epoch_us')
        if ep is not None:
            self._lat_ms.append((time.time() * 1e6 - float(ep)) / 1e3)

    def _send_hold_tick(self) -> None:
        """A hold frame due on this wake (a fresh hold, or the 25 ms cadence)."""
        if not (self._enabled and self._link_allowed and self._pump is not None):
            return                          # never command a disabled stream or a dead link
        out = self._hold.tick(self._wall_us())
        if out is not None:
            self._send_sp(out)

    def _send_sp(self, sp) -> bool:
        if not finite_frame(sp):             # the single place frames leave: never a NaN / Inf Knot
            self.nonfinite_frames_total += 1
            sys.stderr.write('stream_forwarder: refused to send a frame with a non-finite value\n')
            return False
        if not committed_ok(sp):             # the firmware would drop it whole: fail loud, send nothing
            self.overcommitted_frames_total += 1
            sys.stderr.write('stream_forwarder: refused to send a frame declaring committed_knots > cap\n')
            return False
        self.last_u0 = list(sp.u0[:p.NUM_LEGS])
        seq = self._seq
        self._seq = (seq + 1) & 0xFFFF
        frame = p.encode_frame(int(p.MsgType.SETPOINT), seq, sp.pack())
        try:
            self._udp.sendto(frame, self._teensy)
        except OSError:
            self.send_errors_total += 1
            return False
        t_send = time.monotonic()
        self._fwd_gap.record(t_send)
        self._last_fwd_mono = t_send
        self._last_fwd_wall = time.time()
        self.forwarded_total += 1
        self._win_forwarded += 1
        return True

    def _note_drain(self, d: DrainResult, fwd_cmd: Optional[dict]) -> None:
        wall_us = time.time() * 1e6
        n = d.newest_dropped or {}

        def lag(f):
            ep = f.get('knot_epoch_us')
            return None if ep is None else (wall_us - float(ep)) / 1e3
        o = d.oldest_dropped or {}
        self.last_drop = {'n': d.n_dropped, 'seq_first': o.get('seq'), 'seq_last': n.get('seq'),
                          'stamp_us': n.get('knot_epoch_us'), 'lag_ms': lag(n),
                          'fwd_seq': (fwd_cmd or {}).get('seq'),
                          'fwd_lag_ms': lag(fwd_cmd or {})}

    def _note_stall(self, end_wall: float, gap_ms: float, now_mono: float) -> None:
        """Record one loop gap over the threshold with the wall-clock time it ENDED, so the
        node can lay it against solve times (bounded; the overflow is only counted)."""
        if len(self._stalls) >= MAX_STALLS_PER_STATS:
            self._stalls_lost += 1
            return
        last = self._last_fwd_mono
        self._stalls.append([end_wall, gap_ms,
                             None if last is None else max(0.0, (now_mono - last) * 1e3)])

    # stats -----------------------------------------------------------------
    def _send_stats(self) -> None:
        lat = percentile_min_p50_max(self._lat_ms)
        pump = self._pump
        now_mono = time.monotonic()
        last_fwd = self._last_fwd_mono
        st = {
            'reset_gen': self._reset_gen,
            'stats_mono': now_mono,
            'last_fwd_mono': last_fwd, 'last_fwd_wall': self._last_fwd_wall,
            'open_gap_ms': None if last_fwd is None else max(0.0, (now_mono - last_fwd) * 1e3),
            'stalls': self._stalls, 'stalls_lost': self._stalls_lost,
            't': MSG_STATS, 'sched': self._sched, 'enabled': self._enabled,
            'link_allowed': self._link_allowed, 'setpoint_seq': self._seq,
            'loop_gap': self._loop_gap.snapshot_and_reset(),
            'fwd_gap_max_ms': self._fwd_gap.snapshot_and_reset()['max_ms'],
            'forwarded': self._win_forwarded, 'dropped': self._win_dropped,
            'forwarded_total': self.forwarded_total, 'dropped_total': self.dropped_total,
            'discarded_disabled_total': self.discarded_disabled_total,
            'send_errors_total': self.send_errors_total,
            'rejected_total': self.rejected_total, 'last_reject': self.last_reject,
            'last_drop': self.last_drop,
            'lat_ms': None if lat is None else {'min': lat[0], 'p50': lat[1], 'max': lat[2],
                                                'n': len(self._lat_ms)},
            'last_u0': self.last_u0,
            'pump_prev_pos': (list(pump._prev_pos) if pump is not None
                              and pump._prev_pos is not None else None),
            'ff_frames': pump._ff_frames if pump is not None else 0,   # torque-FF ramp progress (U6b)
            'frames_built': pump.frames_built if pump is not None else 0,
            'frames_rejected': pump.frames_rejected if pump is not None else 0,
            'frames_without_ff': getattr(pump, 'frames_without_ff', 0) if pump is not None else 0,
            'stall_dumps': self._stall_dumps,
            'event_socket': self._ev is not None, 'hold_events_undecodable': self.events_bad_total,
            'nonfinite_frames_total': self.nonfinite_frames_total,
            'overcommitted_frames_total': self.overcommitted_frames_total,
            'fault_delays': self.fault_delays_total, 'fault_refused': self.fault_refused_total,
        }
        st.update(self._hold.stats())
        self._win_forwarded = 0
        self._win_dropped = 0
        self._lat_ms = []
        self._stalls = []
        self._stalls_lost = 0
        try:
            self._ctl.send(msgpack.packb(st, use_bin_type=True), socket.MSG_DONTWAIT)
        except (BlockingIOError, OSError):
            pass                            # stats are best-effort; never block the stream

    # main loop -------------------------------------------------------------
    def run(self) -> int:
        try:
            while not self._stop:
                if self._parent_pid and os.getppid() != self._parent_pid:
                    break                   # parent died before/without PDEATHSIG
                if not self._enabled:
                    self._cancel_stall()
                timeout = POLL_ENABLED_MS if self._enabled else POLL_DISABLED_MS
                try:
                    ready = dict(self._poller.poll(timeout))
                except Exception:  # noqa: BLE001
                    break
                if self._fault_delay_ms > 0.0 and self._sub in ready:
                    d_ms, self._fault_delay_ms = self._fault_delay_ms, 0.0
                    self.fault_delays_total += 1
                    self._sleep(d_ms / 1000.0)        # BENCH ONLY: the whole loop stalls, as a GC pause would
                now = time.monotonic()
                if self._enabled:
                    gap = self._loop_gap.record(now)
                    if gap is not None:
                        if gap * 1e-3 > STALL_TIMEOUT_S and self._stall_armed:
                            self._stall_dumps += 1   # the C-level timer fired for this gap
                        if self._stall_report_ms < gap < LOOP_STALL_IDLE_MS:
                            self._note_stall(time.time(), gap, now)
                self._read_control()
                if self._stop:
                    break
                self._read_events()             # R1: every queued event before any frame
                try:
                    d = drain_newest(self._recv_one)
                except Exception as e:  # noqa: BLE001
                    sys.stderr.write('stream_forwarder: SUB error: %r\n' % (e,))
                    d = DrainResult()
                if d.latest is not None:
                    self._last_frame_mono = now
                    if self._enabled and self._pump is not None:
                        try:
                            self._forward(d.latest, now)
                        except Exception as e:  # noqa: BLE001 -- contained like _process_setpoint
                            sys.stderr.write('stream_forwarder: forward error: %r\n' % (e,))
                    else:
                        self.discarded_disabled_total += 1 + d.n_dropped
                if d.n_dropped:
                    self.dropped_total += d.n_dropped
                    self._win_dropped += d.n_dropped
                    self._note_drain(d, d.latest)
                try:
                    self._send_hold_tick()
                except Exception as e:  # noqa: BLE001
                    sys.stderr.write('stream_forwarder: hold error: %r\n' % (e,))
                if self._enabled:
                    self._arm_stall(time.monotonic())
                if now >= self._next_stats:
                    self._next_stats = now + STATS_PERIOD_S
                    self._send_stats()
        finally:
            self._cancel_stall()
            if self._ev is not None:
                self._ev.close()
            for c in (self._sub, ):
                try:
                    c.close(0)
                except Exception:  # noqa: BLE001
                    pass
            try:
                self._ctx.term()
            except Exception:  # noqa: BLE001
                pass
        return 0


# ── parent-side helper (spawn pattern of motion/skills/solver_worker.py) ─────

class ForwarderProcess:
    """Spawn the forwarder with ``os.posix_spawn`` and talk to it over a socketpair.

    The U6b bridge integration uses this; the tests do too. Spawn from a long-lived
    thread (PDEATHSIG is per-thread on Linux), or pass ``pdeathsig=False`` (the child
    then relies on control-socket EOF and its parent-pid check). ``read_stats()`` returns
    the newest stats dict (or None); ``alive()`` is False once the child has exited.

    The control socket is permanently non-blocking: ``send`` and the stats reads use
    ``MSG_DONTWAIT`` and never block a caller. A full send buffer raises ``OSError``
    (``EAGAIN``) for the caller to treat as a failed edge.
    """

    def __init__(self, *, sub_addr: str, teensy_addr: Tuple[str, int],
                 stall_file: str = '', rt_prio: int = DEFAULT_RT_PRIO,
                 python: Optional[str] = None, sys_path: Optional[Sequence[str]] = None,
                 extra_args: Sequence[str] = (), inherit_fd: Optional[int] = None,
                 pdeathsig: bool = True, event_addr: Optional[Tuple[str, int]] = None):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        child_fd = child.fileno()
        if child_fd == CONTROL_FD_DEFAULT:
            child_fd = os.dup(child_fd)
        py = python or sys.executable
        env = dict(os.environ)
        env['PYTHONPATH'] = os.pathsep.join(
            p_ for p_ in (sys_path if sys_path is not None else sys.path) if p_)
        argv = [py, '-m', 'teensy_link.stream_forwarder', '--fd', str(CONTROL_FD_DEFAULT),
                '--sub-addr', sub_addr, '--teensy-host', teensy_addr[0],
                '--teensy-port', str(teensy_addr[1]), '--rt-prio', str(rt_prio),
                '--parent-pid', str(os.getpid())]
        if stall_file:
            argv += ['--stall-file', stall_file]
        if not pdeathsig:
            argv.append('--no-pdeathsig')
        if event_addr is not None:          # the FW 56 event socket (PORT_EVENT) the child binds
            argv += ['--event-host', str(event_addr[0]), '--event-port', str(int(event_addr[1]))]
        self.argv = list(argv) + list(extra_args)
        argv += list(extra_args)
        actions = [(os.POSIX_SPAWN_DUP2, child_fd, CONTROL_FD_DEFAULT)]
        try:
            self.pid = os.posix_spawn(py, argv, env, file_actions=actions, setsigmask=())
        finally:
            child.close()
            if child_fd != CONTROL_FD_DEFAULT:
                try:
                    os.close(child_fd)
                except OSError:
                    pass
        self._init_socket(parent)

    def _init_socket(self, sock: socket.socket) -> None:
        self._sock = sock
        self._sock.setblocking(False)       # for good: nothing here ever flips it back
        self._send_lock = threading.Lock()  # one writer at a time; held for one non-blocking send
        self._recv_lock = threading.Lock()  # one stats reader at a time
        self.last_stats: Optional[dict] = None
        self.eof = False
        self.stop_events: List[dict] = []   # relayed STOP_EVENT messages not yet taken (bounded)
        self.stop_events_lost = 0
        self.ladder_events: List[dict] = []  # relayed LADDER_EVENT messages not yet taken (bounded)
        self.ladder_events_lost = 0

    @classmethod
    def _for_socket(cls, sock: socket.socket, pid: int = 0) -> 'ForwarderProcess':
        """A ForwarderProcess over an existing socket, no child (unit tests)."""
        self = object.__new__(cls)
        self.pid = pid
        self._init_socket(sock)
        return self

    def send(self, t: str, **fields) -> None:
        """One control message, never blocking. Raises ``OSError`` (``EAGAIN`` when the
        buffer is full, i.e. the child is not reading) so the caller can treat it as a
        failed edge."""
        fields['t'] = t
        data = msgpack.packb(fields, use_bin_type=True)
        with self._send_lock:
            try:
                self._sock.send(data, socket.MSG_DONTWAIT)
            except BlockingIOError:
                raise OSError(errno.EAGAIN, 'control socket send buffer full (the forwarder '
                              'is not reading); message %r not delivered' % t) from None

    def drain_stats(self) -> List[dict]:
        """Every stats message received since the last call, oldest first (never blocks).

        ``read_stats`` keeps only the newest; a caller that must not lose a window's
        loop-gap maximum (the bridge's 10 Hz reader) uses this one. Sets ``eof`` on EOF.
        """
        out: List[dict] = []
        with self._recv_lock:
            while True:
                try:
                    data = self._sock.recv(65536, socket.MSG_DONTWAIT)
                except BlockingIOError:
                    return out
                except OSError:
                    self.eof = True
                    return out
                if not data:
                    self.eof = True
                    return out
                m = msgpack.unpackb(data, raw=False)
                if m.get('t') == MSG_STATS:
                    self.last_stats = m
                    out.append(m)
                elif m.get('t') == MSG_LADDER_EVENT:
                    if len(self.ladder_events) >= STOP_EVENT_RELAY_MAX:
                        self.ladder_events.pop(0)
                        self.ladder_events_lost += 1
                    self.ladder_events.append(m)
                elif m.get('t') == MSG_STOP_EVENT:
                    if len(self.stop_events) >= STOP_EVENT_RELAY_MAX:
                        self.stop_events.pop(0)
                        self.stop_events_lost += 1
                    self.stop_events.append(m)

    def take_stop_events(self) -> List[dict]:
        """The relayed STOP_EVENT messages ``drain_stats`` collected since the last call, oldest
        first (``{'raw': bytes, 'rx_wall_us': int}``). Never blocks."""
        with self._recv_lock:
            out, self.stop_events = self.stop_events, []
        return out

    def take_ladder_events(self) -> List[dict]:
        """The relayed LADDER_EVENT messages ``drain_stats`` collected since the last call, oldest
        first (``{'raw': bytes, 'rx_wall_us': int}``). Never blocks."""
        with self._recv_lock:
            out, self.ladder_events = self.ladder_events, []
        return out

    def read_stats(self) -> Optional[dict]:
        self.drain_stats()
        return self.last_stats

    def alive(self) -> bool:
        try:
            pid, _ = os.waitpid(self.pid, os.WNOHANG)
        except ChildProcessError:
            return False
        return pid == 0

    def wait(self, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if not self.alive():
                return True
            time.sleep(0.01)
        return not self.alive()

    def kill(self) -> None:
        try:
            if self.pid > 0:                # never kill(0): that is this process group
                os.kill(self.pid, signal.SIGKILL)
                os.waitpid(self.pid, 0)
        except (ProcessLookupError, ChildProcessError):
            pass
        self._sock.close()


# ── entry point ──────────────────────────────────────────────────────────────

def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(prog='teensy_link.stream_forwarder')
    ap.add_argument('--fd', type=int, required=True, help='inherited control socket fd')
    ap.add_argument('--sub-addr', default=DEFAULT_SUB_ADDR)
    ap.add_argument('--teensy-host', default=p.TEENSY_IP)
    ap.add_argument('--teensy-port', type=int, default=p.PORT_STREAM)
    ap.add_argument('--stall-file', default='')
    ap.add_argument('--rt-prio', type=int, default=DEFAULT_RT_PRIO)
    ap.add_argument('--max-stall-dumps', type=int, default=DEFAULT_MAX_STALL_DUMPS)
    ap.add_argument('--parent-pid', type=int, default=0)
    ap.add_argument('--stall-report-ms', type=float, default=LOOP_STALL_REPORT_MS)
    ap.add_argument('--no-pdeathsig', action='store_true',
                    help='do not set PR_SET_PDEATHSIG: it follows the spawning THREAD, so a '
                         'parent that spawns from a short-lived thread passes this (control '
                         'socket EOF and the parent-pid check remain)')
    ap.add_argument('--event-host', default='', help="bind address of the PORT_EVENT socket ('' = all)")
    ap.add_argument('--event-port', type=int, default=_udp.PORT_EVENT, help='0 = no event socket')
    ap.add_argument('--allow-fault-injection', action='store_true',
                    help='BENCH ONLY: accept the fault_delay control message')
    a = ap.parse_args(argv)

    if not a.no_pdeathsig:
        set_pdeathsig()
    ctl = socket.socket(fileno=a.fd)
    gc.collect()
    gc.freeze()                              # after imports: no gen-2 pauses on the stream
    sched = try_realtime(a.rt_prio)
    sys.stderr.write('stream_forwarder: scheduling class %s (pid %d)\n' % (sched, os.getpid()))
    sys.stderr.flush()
    fwd = StreamForwarder(control=ctl, sub_addr=a.sub_addr,
                          teensy_addr=(a.teensy_host, a.teensy_port),
                          stall_file=a.stall_file or None, sched_class=sched,
                          max_stall_dumps=a.max_stall_dumps, parent_pid=a.parent_pid,
                          stall_report_ms=a.stall_report_ms,
                          event_addr=(a.event_host, a.event_port) if a.event_port > 0 else None,
                          allow_fault_injection=a.allow_fault_injection)
    return fwd.run()


if __name__ == '__main__':
    sys.exit(main())
