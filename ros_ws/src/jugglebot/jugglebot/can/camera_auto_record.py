"""Record each Attempt: the Wave camera's automatic take policy.

When enabled, every Attempt is recorded from the moment Jugglebot movement
starts (skill_node's ``motion_start`` event on ``skills/attempt``) until
``tail_s`` (2.0 s) after the Attempt ends (``juggle_end``, or a
``juggle_refused`` that carries ``moved=1`` because the goal moved the
Platform before it was refused). The rules, each pinned by
``tests/ros/test_camera_auto_record.py``:

* a refused Attempt, or one that ends before any motion, records nothing
  (no ``motion_start``, no take);
* a ``motion_start`` inside the previous take's tail EXTENDS that take: no
  stop and restart, the stop is cancelled;
* auto never stops a take it did not start: a manual take already recording
  at motion start is left alone and is not stopped at the Attempt's end;
* auto keeps ownership only while the adapter still reports the take auto
  started (owner, 2026-12-01: on the EDGE-only adapter every stop is a toggle
  pulse, so an extra stop would turn the camera back ON). The moment that
  stops being true, ownership drops SILENTLY and nothing more is sent for that
  Attempt: no stop at its end, no tail, no restart. Ownership is lost on
  (a) a manual REC or STOP through the record services (any client), and
  (b) the adapter reporting the take ended for a reason auto did not cause:
  a STOP or AUTO_STOP event (INTENT_TIMEOUT, TICK_LOST, ...), a START for
  another ``recording_seq``, or a heartbeat that is no longer RECORDING or
  echoes another ``cmd_seq`` than auto's start (any other command bumps it).
  The host feeds the latest events and heartbeat and re-checks ownership
  immediately before it sends the tail's stop (:meth:`begin_stop`). The
  camera's own REC button is invisible to the adapter and is not detected
  here;
* unticking during a take does not cut it: it stops at its normal end;
* camera unavailable (adapter disconnected, camera off, console owns GPI2,
  adapter FAULT): the Attempt is skipped with one WARN line; nothing here can
  block or delay motion (skill_node only publishes; this runs in
  teensy_bridge_node's own worker thread);
* CLIP_MISSING guard: an auto start acked START/CLIP_MISSING means the camera
  did not confirm the take, whatever the cause (camera off; or adapter FW 1,
  which needs the Wave's GPI at LVL, driving a Wave at its EDGE boot default,
  which inverts every take; the EDGE-only adapter firmware fixes the latter).
  The take runs to its normal end, then auto-record turns itself OFF and a
  loud warning names the checks, so a whole Sitting of failed takes cannot
  happen silently;
* a take with no Attempt end within ``max_take_s`` is stopped (a skill_node
  that died mid-Attempt).

Pure Python: no ROS imports. ``teensy_bridge_node`` owns the camera intents
and hosts this; it executes the returned :class:`Decision` list and reports
back through :meth:`AutoRecordPolicy.on_start_result`, :meth:`on_rec_event`,
:meth:`observe` and :meth:`begin_stop`.
Design: ``ros_ws/docs/wave_camera_can_adapter.md`` s8.1.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

#: Seconds the take runs on after the Attempt ends (owner, 2026-12-01).
TAIL_S = 2.0
#: An auto take with no Attempt end for this long is stopped.
MAX_TAKE_S = 600.0

#: skills/attempt names this policy reads (skill_node ATTEMPT_* constants).
EVENT_MOTION_START = 'motion_start'
EVENT_END = 'juggle_end'
EVENT_REFUSED = 'juggle_refused'

IDLE = 'IDLE'
ACTIVE = 'ACTIVE'      # our take, its Attempt still running
TAIL = 'TAIL'          # our take, its Attempt ended; stops at stop_at
STOPPING = 'STOPPING'  # tail over: the host re-checks ownership, then stops
_OWNED = (ACTIVE, TAIL, STOPPING)

START = 'start'
STOP = 'stop'

EDGE_MODE_WARNING = (
    "auto-record turned OFF: the camera did not confirm the start (CLIP_MISSING), so "
    "the take likely failed. Check the Wave is on and its GPI setting is EDGE (its boot "
    "default); adapter FW 1 needs LVL, so reflash the adapter if it reports FW 1. Then "
    "check whether the camera is recording now and tick 'Record each Attempt' again.")


@dataclass(frozen=True)
class CameraView:
    """What the policy needs from the latest WAVE_HEARTBEAT."""
    connected: bool = False
    camera_on: bool = False
    console_owns: bool = False
    fault_state: bool = False
    recording: bool = False             # RECORDING or STARTING
    recording_live: bool = False        # RECORDING
    cmd_seq_echo: Optional[int] = None  # the heartbeat's cmd_seq_echo

    def unavailable_reason(self) -> str:
        """'' when an auto start may be tried, else why not."""
        if not self.connected:
            return 'camera adapter not connected'
        if not self.camera_on:
            return 'camera off (no 30 Hz tick)'
        if self.console_owns:
            return 'the USB console owns the camera'
        if self.fault_state:
            return 'camera adapter in FAULT'
        return ''


@dataclass(frozen=True)
class Decision:
    """One camera action for the host to run (``kind`` START or STOP)."""
    kind: str
    label: str          # the Attempt it is for, e.g. "columns (COMPLETED)"


class AutoRecordPolicy:
    """The state machine. Time is the caller's monotonic clock in seconds.

    Every method returns ``(decisions, logs)``: a list of :class:`Decision`
    and a list of ``(level, text)`` log lines, level ``'info'`` or ``'warn'``
    (:meth:`begin_stop` returns ``(send, logs)``).
    """

    def __init__(self, enabled: bool = False, tail_s: float = TAIL_S,
                 max_take_s: float = MAX_TAKE_S) -> None:
        self.enabled = bool(enabled)
        self.tail_s = float(tail_s)
        self.max_take_s = float(max_take_s)
        self.state = IDLE
        self.label = ''               # the Attempt the current take is for
        self.stop_at: Optional[float] = None
        self.take_started_at: Optional[float] = None
        self.warning = ''             # sticky until re-enabled (CLIP_MISSING guard)
        self._disable_after_take = False
        self._stop_why = ''
        # Ownership of the take auto started (None = not known yet).
        self.own_cmd_seq: Optional[int] = None
        self.own_rec_seq: Optional[int] = None
        self._confirmed = False       # a heartbeat showed OUR take RECORDING

    # ── operator ────────────────────────────────────────────────────────

    def set_enabled(self, on: bool):
        """The GUI toggle. OFF never cuts a running take; ON clears a warning."""
        self.enabled = bool(on)
        if self.enabled:
            self.warning = ''
            self._disable_after_take = False
        return [], [('info', 'camera auto-record (Record each Attempt): %s'
                     % ('ON' if self.enabled else 'OFF'))]

    def on_manual(self, record: bool):
        """Case (a): a camera/record_start or record_stop service call. The
        operator takes the camera; the auto take is released and nothing more
        is sent for it (no stop, no tail, no restart)."""
        return self._drop('manual %s' % ('REC' if record else 'STOP'))

    # ── camera feedback: case (b) ───────────────────────────────────────

    def on_rec_event(self, kind: str, cmd_seq: int, rec_seq: int):
        """One WAVE_REC_EVENT that arrived after auto's START was sent
        (``kind`` is its WaveEventKind name)."""
        if self.state not in _OWNED:
            return [], []
        if kind in ('STOP', 'AUTO_STOP'):
            # Auto sends its stop only after releasing, so a stop seen while
            # owning was never auto's.
            return self._drop('the adapter reported %s, cmd_seq %d' % (kind, int(cmd_seq)))
        if kind == 'START':
            if self.own_cmd_seq is not None and int(cmd_seq) == self.own_cmd_seq:
                if self.own_rec_seq is None:
                    self.own_rec_seq = int(rec_seq)
                return [], []
            if self.own_rec_seq is not None and int(rec_seq) != self.own_rec_seq:
                return self._drop('the adapter started another take, recording_seq %d'
                                  % int(rec_seq))
        return [], []

    def observe(self, cam: CameraView):
        """Called every host step with the latest heartbeat. Ownership is
        confirmed once a heartbeat shows RECORDING with auto's cmd_seq, and
        dropped when a later one does not (a disconnected adapter says
        nothing either way)."""
        if self.state not in _OWNED or self.own_cmd_seq is None or not cam.connected:
            return [], []
        if cam.recording_live and cam.cmd_seq_echo == self.own_cmd_seq:
            self._confirmed = True
            return [], []
        if not self._confirmed:
            return [], []
        if not cam.recording_live:
            return self._drop('the heartbeat is no longer RECORDING')
        return self._drop('the heartbeat echoes cmd_seq %s, not auto\'s %d'
                          % (cam.cmd_seq_echo, self.own_cmd_seq))

    def owns_live_take(self) -> bool:
        return self.state in _OWNED

    def _drop(self, why: str):
        """Lose ownership silently: no decision, one INFO line."""
        if self.state not in _OWNED:
            return [], []
        label = self.label
        self._release()
        return [], [('info', 'camera auto-record: the take for %s ended outside auto (%s); '
                     'nothing more is sent for it' % (label, why))]

    # ── Attempt events ──────────────────────────────────────────────────

    def on_attempt_event(self, name: str, fields: dict, now: float, cam: CameraView):
        """One skills/attempt message (``name`` + its string ``values``)."""
        pattern = str(fields.get('pattern', '') or '?')
        if name == EVENT_MOTION_START:
            return self._on_motion_start(pattern, now, cam)
        if name == EVENT_END:
            outcome = str(fields.get('outcome', '') or '?')
            return self._on_end('%s (%s)' % (pattern, outcome), now)
        if name == EVENT_REFUSED and str(fields.get('moved', '')) == '1':
            return self._on_end('%s (refused after moving)' % pattern, now)
        # juggle_start, a refusal before motion (or a second goal's refusal
        # while one runs), MAGAZINE_MISS, anything newer: no camera action.
        return [], []

    def _on_motion_start(self, pattern: str, now: float, cam: CameraView):
        label = pattern
        if self.state in _OWNED:
            if not self.enabled:
                return [], [('info', 'camera auto-record OFF: %s not recorded (the take for %s '
                             'finishes at its normal end)' % (pattern, self.label))]
            if self.state != STOPPING and (cam.recording or not cam.connected):
                prev = self.label
                self.state, self.label, self.stop_at = ACTIVE, label, None
                self.take_started_at = float(now)
                return [], [('info', 'camera auto-record: %s starts inside the tail of %s; '
                             'the take is extended' % (pattern, prev))]
            # The stop is already on its way, or the camera stopped and
            # observe() has not seen it yet: a fresh take.
            self._release()
        if not self.enabled:
            return [], []
        why = cam.unavailable_reason()
        if why:
            return [], [('warn', 'camera auto-record: %s not recorded: %s' % (pattern, why))]
        if cam.recording:
            return [], [('info', 'camera auto-record: %s not recorded by auto: a manual take '
                         'is already running (left alone, not stopped at the end)' % pattern)]
        self.state, self.label = ACTIVE, label
        self.stop_at, self.take_started_at = None, float(now)
        return [Decision(START, label)], [('info', 'camera auto-record: START for %s' % label)]

    def _on_end(self, label: str, now: float):
        if self.state != ACTIVE:
            return [], []
        self.state, self.label = TAIL, label
        self.stop_at = float(now) + self.tail_s
        return [], []

    # ── the START outcome and time ──────────────────────────────────────

    def on_start_result(self, success: bool, message: str, clip_missing: bool,
                        cmd_seq: Optional[int] = None, rec_seq: Optional[int] = None):
        """The outcome of the START decision the host just ran: ``cmd_seq`` is
        the seq auto's WAVE_CMD carried, ``rec_seq`` the ack's recording_seq."""
        if self.state == IDLE:
            return [], []         # released (manual) while the start was in flight
        if not success:
            label = self.label
            self._release()
            return [], [('warn', 'camera auto-record: START for %s failed: %s'
                         % (label, message))]
        if cmd_seq is not None:
            self.own_cmd_seq = int(cmd_seq)
        if rec_seq is not None:
            self.own_rec_seq = int(rec_seq)
        if clip_missing:
            self.warning = EDGE_MODE_WARNING
            self._disable_after_take = True
            return [], [('warn', 'camera auto-record: START for %s acked CLIP_MISSING. %s'
                         % (self.label, EDGE_MODE_WARNING))]
        return [], []

    def tick(self, now: float):
        """Call often (the host's worker loop). A due stop moves to STOPPING
        and returns a STOP decision; the host then calls :meth:`begin_stop`."""
        if self.state == TAIL and self.stop_at is not None and now >= self.stop_at:
            self.state, self._stop_why = STOPPING, '%.1f s after its end' % self.tail_s
            return [Decision(STOP, self.label)], []
        if (self.state == ACTIVE and self.take_started_at is not None
                and now - self.take_started_at >= self.max_take_s):
            self.state = STOPPING
            self._stop_why = 'no Attempt end within %.0f s' % self.max_take_s
            return [Decision(STOP, self.label)], []
        return [], []

    def begin_stop(self):
        """The host is about to send a STOP decision, having fed the latest
        events and heartbeat. Returns ``(send, logs)``: ``send`` is True only
        while auto still owns the take; the take is released either way."""
        if self.state != STOPPING:
            return False, []      # ownership was dropped since the tick
        label, why = self.label, self._stop_why
        level = 'info' if why.endswith('after its end') else 'warn'
        logs: List = [(level, 'camera auto-record: STOP for %s (%s)' % (label, why))]
        if self._disable_after_take:
            logs.append(('warn', EDGE_MODE_WARNING))
        self._release()           # turns auto-record OFF after a CLIP_MISSING take
        return True, logs

    def _release(self) -> None:
        self.state, self.label = IDLE, ''
        self.stop_at = self.take_started_at = None
        self.own_cmd_seq = self.own_rec_seq = None
        self._confirmed = False
        if self._disable_after_take:
            self._disable_after_take = False
            self.enabled = False

    def snapshot(self) -> dict:
        """String values for the camera/auto_record status topic."""
        return {'enabled': '1' if self.enabled else '0', 'state': self.state,
                'attempt': self.label, 'tail_s': '%.1f' % self.tail_s,
                'warning': self.warning}
