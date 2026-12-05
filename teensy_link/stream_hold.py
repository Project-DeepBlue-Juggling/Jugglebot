"""The stream forwarder's hold logic: what may reach a lane group the can-bridge has STOPPED.

**I-STREAM-2 (proposed):** while the forwarder lives, a STOP or refusal MUST NOT produce a guard
latch: after an event, no frame discontinuous with the reported stop curve leaves the forwarder,
and the stopped group is held at the final position until the arm edge.

Why. When the firmware STOPs a lane group it refuses every discontinuous frame, and while latched
the Hand MAX_DEVIATION guard (2.5 rev) reads the newest REFUSED frame's u0 against the held
encoder.  A host that keeps streaming the moving plan fills that band in 64-88 ms at ~59 rev/s and
the 10 Hz fault task latches an E-STOP.  FW 56 (the stall work, formerly called FW 54) reports every STOP / refusal / resume edge on
PORT_EVENT within 2 ms (:mod:`teensy_link.stop_event`); this module decides, per outgoing frame,
what the forwarder sends.  It is pure (injected wall clock, no sockets) so the same object runs in
the forwarder process and, in-process, against the FW 56 twin (``tools/probes/stall_chain_probe.py``
``run_closed_loop``; ``tests/teensy_link/test_stream_forwarder_hold.py``).

Rules (design_stream_contract B.2):

* **R1 events first** is the caller's: drain the event socket and call :meth:`HoldLogic.on_event`
  for every datagram BEFORE any frame of the same wake reaches :meth:`HoldLogic.on_frame`.
* **R2 pre-test.**  For a group with a known stop (an event, or the parent's heartbeat-derived
  ``group_state``) every outgoing frame's group axes are compared with the stop curve by the
  firmware's own RESUME test (:func:`teensy_link.stop_curve.resume_ok`) at the comparison instant
  ``t_c = max(stamp, now + DELIVERY_US)`` AND at ``t_c + COMPARE_SPAN_US`` (the promotion tick
  lands up to a few ms after the send; passing both is stricter than the firmware, never looser).
  Continuous -> forwarded unchanged (the slow-top resume survives).  Discontinuous -> not sent.
* **R3 hold.**  A frame failing R2 against a known stop, or a REFUSAL / TENT_REFUSAL_STOP /
  ENTRY_REFUSAL_STOP event, starts the group's hold: its axes at the event's ``final_p``, v = 0 on
  every Knot, accel 0.  With a fresh emitter frame (received < one Knot ago) the OTHER group's
  Knots, the stamp, ``committed_knots`` and the torque terms pass through from it unchanged (a
  mixed frame; the held axes are time-invariant, so the emitter's stamp serves them too).  With no
  fresh emitter frame the forwarder sends a pure hold (stamped now, committed = frame depth) ONLY
  when every participating group is stopped (held, event/state-known, or predicted past
  ``PREDICT_HOLD_US``); while the other group still plays and the emitter is silent it sends
  NOTHING: a stopped group needs no frame to stay safe (its own stop + hold, nothing refused, so
  the guard reads the interpolated stop curve), whereas any Knots synthesised for a PLAYING group
  would be a guess at a moving curve.  Pure holds repeat at the 25 ms cadence.
* **Release.**  A hold lives at most one armed period: **a hold can only originate from a STOP
  whose entry lies inside the CURRENT armed period.**  The single enforcement point is
  :meth:`arm_edge`, which the forwarder calls on ENABLE before any frame of the new period can be
  sent: it releases EVERY hold and forgets every stop, pending group and prediction, and from then
  on :meth:`on_event` / :meth:`on_group_state` ignore any stop, refusal or record whose entry
  precedes that edge (a delayed or duplicated datagram of the previous period's disarm-edge STOP
  included).  Bench 2026-12-05 (FEAT-73): the firmware's disarm-edge STOP landed after the
  parent's ``hold_clear`` cutoff in 7 of 70 disarms, and the next arm was held at its stale final
  (the Hand slewed 0.30 -> 2.376 rev while armed, 3 times).  :meth:`hold_clear` (the parent's
  message at the CONFIRMED firmware disarm, carrying its wall time) additionally releases, while
  disarmed, a hold that began BEFORE that instant: a stale, delayed or duplicated message cannot
  release a hold taken after it.  A RESUME event never releases a hold (the firmware's resume onto
  our own hold frame is expected).
* **Exhaustion prediction (lost events).**  The forwarder knows the last frame it sent and the
  cover constants, so it predicts each group's exhaustion itself (``stamp + (N-1)T + grace``, the
  Hand's C1 decision ``(N-1)T + 14 ms`` when the last span runs up faster than 50 rev/s) and the
  stop the firmware will run from it (both are fully determined by the frame).  From
  ``PREDICT_EARLY_US`` before that instant R2 tests frames against the predicted curve and
  withholds a discontinuous one; a hold is synthesised from the prediction only from
  ``PREDICT_HOLD_US`` after it.  Error directions: a host-firmware clock offset or delivery delay
  makes the forwarder believe the stop EARLIER than it is (withhold: the firmware simply runs out,
  stops and holds - safe) or, beyond the margin, later; a hold frame that lands on a still-playing
  group in its tentative region is refused into an immediate stop from the group's own state
  (~ the same stop), and with C = N (no tentative region) it is promoted as a step of at most the
  remaining stop distance.  A lost forwarded frame makes the prediction use the wrong frame: the
  events (3 copies) and the heartbeat state correct it.
"""

from __future__ import annotations

import dataclasses
import math
from typing import Dict, List, Optional, Sequence, Tuple

from . import stop_curve as sc
from .protocol import Setpoint
from .stop_event import (GROUP_HAND, GROUP_LEGS, StopEventDeduper, StopEventRecord)

FLAG_HAS_HAND = 0x4
FLAG_HAS_SCHED = 0x20
FLAGS_FULL = 0x3F               # HAS_U1|HAS_U2|HAS_HAND|HAS_V1|HAS_V2|HAS_SCHED

HOLD_CADENCE_US = sc.SCHED_SEG_US
# The firmware drops at ingest a frame declaring more than this many committed Knots
# (SCHED_COMMITTED_KNOTS_ACCEPT_MAX); config/generate_config.py::COMMITTED_KNOTS_ALLOWED validates the
# same set (a test pins that the two agree).  No frame leaves the forwarder above it.
COMMITTED_KNOTS_ACCEPT_MAX = 4
FRESH_US = sc.SCHED_SEG_US       # an emitter frame younger than one Knot may carry the other group
DELIVERY_US = 1000               # min host -> lane delay folded into the comparison instant
COMPARE_SPAN_US = 3000           # R2 also tests 3 ms later (promotion tick + delivery spread)
PREDICT_EARLY_US = 5000          # R2 treats a predicted exhaustion as a stop this much early
PREDICT_HOLD_US = 5000           # a hold is synthesised from a prediction only this much late
PREDICT_MAX_AGE_US = 500_000     # a prediction older than this (past its stop) is dropped
STATE_MARGIN_US = 5000           # heartbeat 'play' refutes a stop learnt this much before the snapshot

_KNOT_U = ('u0', 'u1', 'u2', 'u3', 'u4', 'u5', 'u6')
_KNOT_V = ('v0', 'v1', 'v2', 'v3', 'v4', 'v5', 'v6')


def frame_knots(sp: Setpoint) -> int:
    nk = int(sp.frame_knots) if sp.frame_knots else sc.SCHED_MIN_FRAME_KNOTS
    return nk if sc.SCHED_MIN_FRAME_KNOTS <= nk <= sc.SCHED_MAX_FRAME_KNOTS else sc.SCHED_MIN_FRAME_KNOTS


def knot_arrays(sp: Setpoint) -> Tuple[List[Sequence[float]], List[Sequence[float]]]:
    nk = frame_knots(sp)
    return ([getattr(sp, _KNOT_U[k]) for k in range(nk)], [getattr(sp, _KNOT_V[k]) for k in range(nk)])


@dataclasses.dataclass
class StopCurve:
    """The curve a stopped group follows (wall-clock µs, the Setpoint stamp domain)."""
    source: str                    # 'event' | 'state' | 'predicted'
    group: int
    c1: bool
    entry_wall_us: int
    stop_d_s: float
    entry_p: Tuple[float, ...]
    entry_v: Tuple[float, ...]
    entry_a: Tuple[float, ...]
    final_p: Optional[Tuple[float, ...]]     # None: stopped, curve unknown (withhold only)
    known_us: int                  # host wall time the forwarder learnt / predicted it

    def pva(self, i: int, t_wall_us: float) -> Tuple[float, float, float]:
        t = (t_wall_us - self.entry_wall_us) * 1e-6
        if self.c1:
            return sc.hand_c1_stop_eval(self.entry_p[i], self.entry_v[i], sc.STREAM_STOP_HAND_ACCEL_RPS2,
                                        sc.STREAM_STOP_HAND_JERK_RPS3, t)
        return sc.stop_eval(self.entry_p[i], self.entry_v[i], self.entry_a[i], self.stop_d_s, t)


def committed_ok(sp: Setpoint) -> bool:
    """True when the frame declares a committed count the firmware accepts (<= the cap)."""
    return int(sp.committed_knots) <= COMMITTED_KNOTS_ACCEPT_MAX


def finite_frame(sp: Setpoint) -> bool:
    """True when every float a frame carries to the lane (Knot positions and velocities, accel,
    torque terms) is finite.  A hold frame is built from event content, so this is the last gate."""
    for k in range(sc.SCHED_MAX_FRAME_KNOTS):
        for name in (_KNOT_U[k], _KNOT_V[k]):
            if not all(math.isfinite(float(x)) for x in getattr(sp, name)):
                return False
    return all(math.isfinite(float(x)) for x in tuple(sp.accel) + tuple(sp.torque_ff))


def event_finite(rec: StopEventRecord) -> bool:
    """The stop curve a STOP / refusal event carries (its group's axes + stop_d_s) is all finite."""
    axes = sc.group_axes(int(rec.group))
    try:
        vals = [float(rec.stop_d_s)]
        for arr in (rec.final_p, rec.entry_p, rec.entry_v, rec.entry_a):
            vals.extend(float(arr[i]) for i in axes)
    except (TypeError, ValueError, IndexError):
        return False
    return all(math.isfinite(v) for v in vals)


def curve_from_event(rec: StopEventRecord, now_us: int) -> StopCurve:
    return StopCurve('event', int(rec.group), bool(rec.c1_curve), int(rec.entry_wall_us), float(rec.stop_d_s),
                     tuple(rec.entry_p), tuple(rec.entry_v), tuple(rec.entry_a), tuple(rec.final_p), int(now_us))


def predict_stop(sp: Setpoint, group: int, now_us: int) -> StopCurve:
    """The stop the firmware runs when ``sp`` (the last frame sent) runs out: leg_interp.cpp
    sched_advance's C1 rule for the Hand, else the C2 stop from the last span at the group's s_max."""
    nk = frame_knots(sp)
    P, V = knot_arrays(sp)
    L = nk - 2
    axes = sc.group_axes(group)
    S = int(sp.t_origin_us)
    ep, ev, ea = [0.0] * 7, [0.0] * 7, [0.0] * 7
    if group == GROUP_HAND and all(
            sc.span_eval(P[L][i], V[L][i], P[L + 1][i], V[L + 1][i], sc.HAND_C1_S)[1]
            > sc.HAND_C1_STOP_MIN_UP_VEL_RPS for i in axes):
        A, J = sc.STREAM_STOP_HAND_ACCEL_RPS2, sc.STREAM_STOP_HAND_JERK_RPS3
        D = 0.0
        for i in axes:
            ep[i], ev[i], ea[i] = sc.span_eval(P[L][i], V[L][i], P[L + 1][i], V[L + 1][i], sc.HAND_C1_S)
            D = max(D, sc.hand_c1_stop_duration(ev[i], A, J))
        fin = [0.0] * 7
        for i in axes:
            fin[i] = sc.hand_c1_stop_eval(ep[i], ev[i], A, J, D)[0]
        return StopCurve('predicted', group, True, S + sc.hand_c1_decide_us(nk), D,
                         tuple(ep), tuple(ev), tuple(ea), tuple(fin), int(now_us))
    smax = sc.group_s_max(group)
    for i in axes:
        ep[i], ev[i], ea[i] = sc.span_eval(P[L][i], V[L][i], P[L + 1][i], V[L + 1][i], smax)
    A, J = sc.group_stop_limits(group)
    D, _capped = sc.stop_duration([ev[i] for i in axes], [ea[i] for i in axes], A, J)
    fin = [0.0] * 7
    for i in axes:
        fin[i] = sc.stop_eval(ep[i], ev[i], ea[i], D, D)[0]
    return StopCurve('predicted', group, False, S + sc.group_exhaust_us(group, nk), D,
                     tuple(ep), tuple(ev), tuple(ea), tuple(fin), int(now_us))


def continuous(sp: Setpoint, group: int, curve: StopCurve, t_c_us: int) -> bool:
    """R2: the frame's group axes pass the firmware's RESUME test against ``curve`` at ``t_c`` and
    ``t_c + COMPARE_SPAN_US``.  A non-scheduled frame, or an unknown curve, is never continuous."""
    if curve.final_p is None or not (int(sp.flags) & FLAG_HAS_SCHED):
        return False
    nk = frame_knots(sp)
    P, V = knot_arrays(sp)
    smax = sc.group_s_max(group)
    axes = sc.group_axes(group)
    for t in (t_c_us, t_c_us + COMPARE_SPAN_US):
        fr = [sc.play_eval_n(int(sp.t_origin_us), P, V, nk, i, smax, t) for i in axes]
        cu = [curve.pva(i, t) for i in axes]
        if not sc.resume_ok(group, fr, cu):
            return False
    return True


def with_held(sp: Setpoint, finals: Dict[int, Tuple[float, ...]], stamp_us: Optional[int] = None,
              full_commit: bool = False) -> Setpoint:
    """``sp`` with each held group's axes at its final position, v = 0 and accel 0 on every Knot."""
    nk = frame_knots(sp)
    out = dataclasses.replace(sp)
    accel = list(sp.accel)
    flags = int(sp.flags)
    held_axes = {}
    for g, fin in finals.items():
        for i in sc.group_axes(g):
            held_axes[i] = float(fin[i])
            accel[i] = 0.0
        if g == GROUP_HAND:
            flags |= FLAG_HAS_HAND
    for k in range(sc.SCHED_MAX_FRAME_KNOTS):
        u = list(getattr(sp, _KNOT_U[k]))
        v = list(getattr(sp, _KNOT_V[k]))
        if k < nk:
            for i, x in held_axes.items():
                u[i], v[i] = x, 0.0
        setattr(out, _KNOT_U[k], tuple(u))
        setattr(out, _KNOT_V[k], tuple(v))
    out.accel = tuple(accel)
    out.flags = flags
    out.frame_knots = nk
    if full_commit:
        # min(depth, firmware cap): a deeper declaration is dropped whole.  A pure hold frame has every
        # Knot at the final position with zero velocity, so its tentative Knots also pass the
        # firmware's resume test: committing fewer than all of them costs nothing.
        out.committed_knots = min(nk, COMMITTED_KNOTS_ACCEPT_MAX)
    if stamp_us is not None:
        out.t_origin_us = int(stamp_us)
    return out


class HoldLogic:
    """Per-group stop / hold state and the R2 / R3 decisions.  Every method takes ``now_us`` (host
    CLOCK_REALTIME µs, the Setpoint stamp domain); nothing here reads a clock."""

    def __init__(self, enabled: bool = True):
        self.enabled = bool(enabled)        # False: the test-only switch (the pre-U7 forwarder)
        self.dedup = StopEventDeduper()
        self.stop: Dict[int, Optional[StopCurve]] = {GROUP_LEGS: None, GROUP_HAND: None}
        self.hold: Dict[int, bool] = {GROUP_LEGS: False, GROUP_HAND: False}
        self.hold_since: Dict[int, int] = {GROUP_LEGS: 0, GROUP_HAND: 0}
        self.hold_final: Dict[int, Optional[Tuple[float, ...]]] = {GROUP_LEGS: None, GROUP_HAND: None}
        self.pending: Dict[int, bool] = {GROUP_LEGS: False, GROUP_HAND: False}
        self._last_ev_seq: Dict[int, int] = {GROUP_LEGS: -1, GROUP_HAND: -1}
        self._refuted_basis: Dict[int, Optional[int]] = {GROUP_LEGS: None, GROUP_HAND: None}
        self._trigger_us: Dict[int, Optional[int]] = {GROUP_LEGS: None, GROUP_HAND: None}
        self.last_sent: Optional[Setpoint] = None
        self.last_send_us: int = -10 ** 15
        self.last_emitter: Optional[Setpoint] = None
        self.last_emitter_us: int = -10 ** 15
        self._last_clear_us: int = -10 ** 15
        self._enable_us: int = -10 ** 15    # the newest arm (ENABLE) edge: nothing older is held
        # stats (cumulative)
        self.events_rx = 0
        self.events_bad = 0
        self.events_stale = 0
        self.events_nonfinite = 0
        self.events_preclear = 0
        self.epochs = 0
        self.r2_withheld = 0
        self.r2_passed = 0
        self.hold_frames = 0
        self.hold_starts = 0
        self.predicted_activations = 0
        self.hold_clears = 0
        self.arm_releases = 0               # arm edges that dropped a hold, stop or pending group
        self.ev_to_hold_ms: List[float] = []

    # ── inputs ────────────────────────────────────────────────────────────────────────────────
    def on_event(self, rec: StopEventRecord, now_us: int) -> None:
        """One decoded STOP_EVENT datagram (any copy).  Duplicates and late copies of older edges
        of the same group are counted and do not change state."""
        self.events_rx += 1
        seq_before = self.dedup.last_seq
        if not self.dedup.accept(rec):
            return
        if self.dedup.last_seq < seq_before:         # a new epoch (the bridge rebooted: ev_seq restarts)
            self.epochs += 1
            for gg in self._last_ev_seq:
                self._last_ev_seq[gg] = -1
        g = int(rec.group)
        if g not in self.stop:
            self.events_bad += 1
            return
        if rec.ev_seq <= self._last_ev_seq[g]:
            self.events_stale += 1           # a late copy of an older edge: the newer one stands
            return
        self._last_ev_seq[g] = rec.ev_seq
        if int(rec.entry_wall_us) < self._cutoff_us():
            # a late copy of a stop that began before the confirmed disarm or before the current arm
            # (enable) edge: it is over, the edge dropped it.  entry_wall_us is the firmware wall clock, which is host CLOCK_REALTIME
            # once the bridge is TIME_SYNCED (the same domain as the Setpoint stamps and as the
            # clear instant); sync error is milliseconds, a real post-clear stop needs an arm (>> ms).
            self.events_preclear += 1
            return
        if rec.is_resume:
            if not self.hold[g] and not self.pending[g]:
                self.stop[g] = None          # the group plays a continuous frame we forwarded
            return                           # information only: never releases a hold or clears pending
        if not event_finite(rec):
            # a CRC-valid event whose curve is NaN / Inf: a stop with UNKNOWN final.  Never used to
            # build a hold frame; an existing hold keeps its own final.
            self.events_nonfinite += 1
            if not self.hold[g]:
                self.stop[g] = StopCurve('event', g, False, int(rec.entry_wall_us), 0.0,
                                         (0.0,) * 7, (0.0,) * 7, (0.0,) * 7, None, int(now_us))
                self.pending[g] = True
            return
        self.stop[g] = curve_from_event(rec, now_us)
        if rec.is_refusal or self.pending[g] or self.hold[g]:   # a held group takes the event's final
            self._start_hold(g, now_us)

    def on_group_state(self, msg: dict, now_us: int) -> None:
        """The parent's heartbeat-derived state of one group (``group_state`` control message)."""
        g = int(msg.get('group', -1))
        if g not in self.stop:
            return
        phase = msg.get('phase')
        snap = int(msg.get('snap_wall_us', 0))
        cur = self.stop[g]
        if phase in ('stop', 'hold'):
            ent = msg.get('entry_wall_us', msg.get('sr_entry_wall_us'))
            if ent is not None and int(ent) < self._cutoff_us():
                self.events_preclear += 1    # the record of a stop the arm edge already dropped
                return
            if msg.get('final_p') is not None:
                z = (0.0,) * 7
                new = StopCurve('state', g, bool(msg.get('c1', False)), int(msg['entry_wall_us']),
                                float(msg.get('stop_d_s', 0.0)), tuple(msg.get('entry_p', z)),
                                tuple(msg.get('entry_v', z)), tuple(msg.get('entry_a', z)),
                                tuple(msg['final_p']), int(now_us))
            else:
                new = StopCurve('state', g, False, snap, 0.0, (0.0,) * 7, (0.0,) * 7, (0.0,) * 7, None,
                                int(now_us))
            if cur is None or cur.source == 'predicted' or (
                    new.final_p is not None and new.entry_wall_us > cur.entry_wall_us):
                self.stop[g] = new
            if self.stop[g].final_p is None and not self.hold[g]:
                self.pending[g] = True       # stopped, final unknown: withheld and reported active at once
            if msg.get('latched') and self.stop[g].final_p is not None:
                self._start_hold(g, now_us)
        elif phase in ('play', 'off') and not self.hold[g]:
            if cur is not None and cur.source != 'predicted' and snap > cur.known_us + STATE_MARGIN_US:
                self.stop[g] = None          # a lost RESUME: the heartbeat saw it playing since
                self.pending[g] = False
            pred = self._prediction(g, now_us)
            if pred is not None and snap > pred.entry_wall_us + STATE_MARGIN_US:
                self._refuted_basis[g] = int(self.last_sent.t_origin_us)
                self.pending[g] = False

    def _cutoff_us(self) -> int:
        """A stop whose entry precedes this instant is over (the newest clear or arm edge)."""
        return max(self._last_clear_us, self._enable_us)

    def arm_edge(self, enable_wall_us: int) -> None:
        """The forwarder's ENABLE (arm) edge, the single enforcement point of "a hold can only
        originate from a STOP whose entry lies inside the current armed period".  Unconditional (no
        idempotence test on the wall clock): release EVERY hold, forget every stop, pending group and
        prediction basis, and ignore from now on anything whose entry precedes ``enable_wall_us``.
        The caller runs it before any frame of the new period can be sent, so the firmware's output
        rise sees the producer's frame, never a hold frame from the previous period."""
        self._enable_us = int(enable_wall_us)
        if any(self.hold.values()) or any(self.pending.values()) or any(
                c is not None for c in self.stop.values()):
            self.arm_releases += 1
        for g in self.stop:
            self.stop[g] = None
            self.hold[g] = False
            self.hold_final[g] = None
            self.pending[g] = False
            self._trigger_us[g] = None
            self._refuted_basis[g] = None
        self.last_sent = None                # the firmware re-enters fresh at its output rise: no prediction
        self.last_emitter = None

    def hold_clear(self, arm_wall_us: int, now_us: int) -> None:
        """The arm edge: release every hold (and forget every stop) that began BEFORE ``arm_wall_us``.
        Idempotent; an older or repeated edge time changes nothing that began after it."""
        arm = int(arm_wall_us)
        if arm <= self._last_clear_us:
            return
        self._last_clear_us = arm
        self.hold_clears += 1
        for g in self.stop:
            if self.hold[g] and self.hold_since[g] < arm:
                self.hold[g] = False
                self.hold_final[g] = None
            if self.hold[g]:
                continue
            self.stop[g] = None              # confirmed disarm: no stop survives it unless a hold began after
            self.pending[g] = False
            self._trigger_us[g] = None
        if self.last_sent is not None and self.last_send_us < arm and not any(self.hold.values()):
            self.last_sent = None            # the firmware re-enters fresh at the arm edge: no prediction
        self.last_emitter = None

    # ── decisions ─────────────────────────────────────────────────────────────────────────────
    def _participating(self) -> Tuple[int, ...]:
        ref = self.last_sent or self.last_emitter
        if ref is None or not (int(ref.flags) & FLAG_HAS_HAND):
            return (GROUP_LEGS,)
        return (GROUP_LEGS, GROUP_HAND)

    def _prediction(self, g: int, now_us: int) -> Optional[StopCurve]:
        sp = self.last_sent
        if sp is None or not (int(sp.flags) & FLAG_HAS_SCHED):
            return None
        if g == GROUP_HAND and not (int(sp.flags) & FLAG_HAS_HAND):
            return None
        if self._refuted_basis[g] == int(sp.t_origin_us):
            return None
        pred = predict_stop(sp, g, now_us)
        if now_us > pred.entry_wall_us + pred.stop_d_s * 1e6 + PREDICT_MAX_AGE_US:
            return None
        return pred

    def _effective(self, g: int, t_c: int, now_us: int) -> Tuple[Optional[StopCurve], bool]:
        """(the curve R2 must test against, whether it may start a hold) at comparison instant t_c."""
        cur = self.stop[g]
        if cur is not None:
            return cur, True
        sp = self.last_sent
        if sp is None or t_c < int(sp.t_origin_us) + sc.hand_c1_decide_us(frame_knots(sp)) - PREDICT_EARLY_US:
            return None, False               # cheap bound: no group can have run out yet (the C1 instant is the earliest)
        pred = self._prediction(g, now_us)
        if pred is not None and t_c >= pred.entry_wall_us - PREDICT_EARLY_US:
            return pred, now_us >= pred.entry_wall_us + PREDICT_HOLD_US
        return None, False

    def _final_for(self, g: int, now_us: int) -> Optional[Tuple[float, ...]]:
        if self.hold[g] and self.hold_final[g] is not None:
            return self.hold_final[g]
        cur = self.stop[g]
        if cur is not None:
            return cur.final_p
        pred = self._prediction(g, now_us)
        if pred is not None and now_us >= pred.entry_wall_us + PREDICT_HOLD_US:
            return pred.final_p
        return None

    def _start_hold(self, g: int, now_us: int) -> None:
        fin = self._final_for(g, now_us)
        if fin is None:
            self.pending[g] = True           # stopped, final unknown: withhold until it is known
            return
        if not self.hold[g]:
            self.hold_starts += 1
            self.hold_since[g] = int(now_us)
            if self._trigger_us[g] is None:
                self._trigger_us[g] = int(now_us)
        else:
            if self.hold_final[g] is not None and self.stop[g] is not None and self.stop[g].final_p is not None:
                fin = self.stop[g].final_p   # a newer event corrects a predicted final
        self.hold[g] = True
        self.hold_final[g] = tuple(fin)
        self.pending[g] = False

    def on_frame(self, sp: Setpoint, now_us: int) -> Optional[Setpoint]:
        """The pump-built frame for the newest emitter frame -> the frame to send, or None."""
        self.last_emitter, self.last_emitter_us = sp, int(now_us)
        if not self.enabled:
            return self._sent(sp, now_us, hold=False)
        t_c = max(int(sp.t_origin_us), int(now_us) + DELIVERY_US)
        groups = (GROUP_LEGS, GROUP_HAND) if (int(sp.flags) & FLAG_HAS_HAND) else (GROUP_LEGS,)
        withhold = False
        for g in groups:
            if self.hold[g]:
                continue
            curve, may_hold = self._effective(g, t_c, now_us)
            if curve is None:
                if self.pending[g]:
                    withhold = True
                continue
            if continuous(sp, g, curve, t_c):
                self.r2_passed += 1
                continue
            if curve.source == 'predicted':
                if not self.pending[g] and not self.hold[g]:
                    self.predicted_activations += 1
                if self._trigger_us[g] is None:
                    self._trigger_us[g] = int(now_us)
            if may_hold:
                self._start_hold(g, now_us)
            else:
                self.pending[g] = True
            if not self.hold[g]:
                withhold = True
        # a group held but absent from this frame (no HAS_HAND) still gets its hold Knots
        if withhold:
            self.r2_withheld += 1
            return None
        finals = {g: self.hold_final[g] for g in self.hold if self.hold[g] and self.hold_final[g] is not None}
        if not finals:
            return self._sent(sp, now_us, hold=False)
        return self._sent(with_held(sp, finals), now_us, hold=True)

    def tick(self, now_us: int) -> Optional[Setpoint]:
        """Called on every wake after the frames: promote a pending hold whose stop is now known, and
        send a hold frame when one is due (a fresh hold, or the 25 ms cadence of a pure hold)."""
        if not self.enabled:
            return None
        fresh_hold = False
        for g in self._participating():
            if self.pending[g]:
                curve, may_hold = self._effective(g, now_us + DELIVERY_US, now_us)
                if curve is not None and may_hold:
                    self._start_hold(g, now_us)
                    fresh_hold = fresh_hold or self.hold[g]
            if self.hold[g] and self._trigger_us[g] is not None and self.last_send_us < self.hold_since[g]:
                fresh_hold = True
        if not any(self.hold.values()):
            return None
        if not fresh_hold and now_us - self.last_send_us < HOLD_CADENCE_US:
            return None
        finals: Dict[int, Tuple[float, ...]] = {}
        for g in self._participating():
            fin = self._final_for(g, now_us)
            if fin is None:
                finals = {}
                break
            finals[g] = fin
        if finals:                           # every participating group stopped: a pure hold
            for g, fin in finals.items():
                if not self.hold[g]:
                    self._start_hold(g, now_us)
            src = self.last_sent or self.last_emitter
            if src is None:
                return None
            out = with_held(src, finals, stamp_us=now_us, full_commit=True)
            out.flags = int(out.flags) | FLAGS_FULL if GROUP_HAND in finals else int(out.flags) | (FLAGS_FULL & ~FLAG_HAS_HAND)
            return self._sent(out, now_us, hold=True)
        if (fresh_hold and self.last_emitter is not None
                and now_us - self.last_emitter_us <= FRESH_US):   # mixed: the other group from the emitter
            em = self.last_emitter
            groups = set(self._participating())
            groups.update((GROUP_LEGS, GROUP_HAND) if (int(em.flags) & FLAG_HAS_HAND) else (GROUP_LEGS,))
            t_c = max(int(em.t_origin_us), int(now_us) + DELIVERY_US)
            for g in groups:                 # fail closed: every group NOT held must be genuinely playing
                if self.hold[g]:
                    continue
                curve, _may = self._effective(g, t_c, now_us)
                if self.stop[g] is not None or self.pending[g] or curve is not None:
                    return None              # stopped / pending / predicted: its Knots were (or would be) withheld
            held = {g: self.hold_final[g] for g in self.hold if self.hold[g] and self.hold_final[g] is not None}
            return self._sent(with_held(em, held), now_us, hold=True)
        return None                          # the other group plays and the emitter is silent: send nothing

    def _sent(self, sp: Setpoint, now_us: int, hold: bool) -> Setpoint:
        if hold and not finite_frame(sp):
            raise ValueError('a hold frame with a non-finite value must never be sent')
        if hold and not committed_ok(sp):
            raise ValueError('a hold frame declaring more than %d committed Knots would be dropped'
                             % COMMITTED_KNOTS_ACCEPT_MAX)
        self.last_sent, self.last_send_us = sp, int(now_us)
        if hold:
            self.hold_frames += 1
            for g in self.hold:
                if self.hold[g] and self._trigger_us[g] is not None:
                    self.ev_to_hold_ms.append((int(now_us) - self._trigger_us[g]) / 1000.0)
                    self._trigger_us[g] = None
        return sp

    def stats(self) -> Dict[str, object]:
        lat = self.ev_to_hold_ms
        return {
            'hold_events_rx': self.events_rx, 'hold_events_dup': self.dedup.duplicates,
            'hold_events_missing': self.dedup.missing, 'hold_events_stale': self.events_stale,
            'hold_events_bad': self.events_bad, 'hold_r2_withheld': self.r2_withheld,
            'hold_r2_passed': self.r2_passed, 'hold_frames': self.hold_frames,
            'hold_starts': self.hold_starts,
            # active = held OR pending (stopped, final unknown, frames withheld): both end the Attempt
            'hold_active': [bool(self.hold[g] or self.pending[g]) for g in (GROUP_LEGS, GROUP_HAND)],
            'hold_pending': [bool(self.pending[g] and not self.hold[g]) for g in (GROUP_LEGS, GROUP_HAND)],
            'hold_events_nonfinite': self.events_nonfinite, 'hold_events_preclear': self.events_preclear,
            'hold_epochs': self.epochs,
            'hold_ev_to_hold_ms': (None if not lat else {'min': min(lat), 'max': max(lat), 'n': len(lat)}),
            'hold_predicted_activations': self.predicted_activations, 'hold_clears': self.hold_clears,
            'hold_arm_releases': self.arm_releases,
        }

