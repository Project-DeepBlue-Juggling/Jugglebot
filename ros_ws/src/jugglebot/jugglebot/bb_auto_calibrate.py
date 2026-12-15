"""Ball Butler auto-calibration: THE decision on when the orchestrator sends
``bb/calibrate`` by itself (owner decisions 2026-12-14).

Policy, in one place:

* **Once per Ball Butler boot.** A *boot* is (a) the first connected
  ``bb/heartbeat`` this launch, whatever its state (a Ball Butler powered before
  the launch counts as a fresh boot for this launch), or (b) a heartbeat in
  ``BOOT`` after any other state or after the heartbeat was lost. ``BOOT`` is the
  firmware's own "homing every axis" state, entered at every power-up, every
  FW-update reboot and every reset from ``ERROR``: each of those re-homes the yaw
  axis, so each one is exactly the event that makes the calibration in force
  stale. A heartbeat that drops out and returns already ``IDLE`` (a link flicker,
  a bridge restart) is NOT a boot: no axis was re-homed, so the calibration
  still stands.
* **Start immediately** once every condition holds, never during a goal: wait
  while the heartbeat is lost or not ``IDLE`` (``BOOT``, a Throw, a Feed,
  ``CALIBRATING``, ``ERROR``), while a juggle goal runs (``skills/attempt``
  ``juggle_start`` .. ``juggle_end``), while a BB accuracy-calibration session
  runs, while the robot is in FAULT, while ``bb/calibrate`` is not advertised,
  and while mocap is not ready (``jugglebot.mocap_status``).
* **Retries.** A *refusal* (``success=False``: no RPC left the bridge, or the
  RPC failed) commanded no sweep, so it may retry when the conditions next hold,
  at most once per ``REFUSAL_RETRY_S`` and at most ``MAX_REFUSALS`` refusals per
  boot. An *accepted* call consumes the boot whatever happens next: a sweep that
  ran and failed, a call that never answered, or an accepted call with no sweep
  seen, all end in one WARN telling the operator to click Calibrate, and nothing
  fires again until the next boot. So at most one commanded sweep per boot.
* **A sweep seen from any source consumes the boot.** A ``CALIBRATING``
  heartbeat while a boot is pending (the operator clicked Calibrate first)
  means this boot has its sweep.

Nothing here can FAULT the robot: the orchestrator calls ``bb/calibrate``
outside its operation slots and only logs the outcomes this module returns.

Pure Python, no ROS imports. Python 3.8.
"""

from __future__ import annotations

from typing import Optional, Tuple

from jugglebot.protocol_config import BallButlerStates

#: Least time between two dispatches after a refusal (s).
REFUSAL_RETRY_S = 10.0
#: Refusals per boot before giving up until the next boot.
MAX_REFUSALS = 3
#: A dispatched call with no answer after this long consumes the boot (s).
CALL_TIMEOUT_S = 30.0
#: An accepted call with no CALIBRATING heartbeat after this long (s).
SWEEP_START_TIMEOUT_S = 5.0

#: The skills/attempt event names (skill_node ATTEMPT_START / ATTEMPT_END).
ATTEMPT_START = 'juggle_start'
ATTEMPT_END = 'juggle_end'

# Outcome kinds returned to the orchestrator, which logs each one once.
STARTED = 'started'            # INFO: the sweep is running
SUCCEEDED = 'succeeded'        # INFO
FAILED = 'failed'              # WARN: click Calibrate
REFUSED = 'refused'            # WARN: will retry
GAVE_UP = 'gave_up'            # WARN: click Calibrate
NO_SWEEP = 'no_sweep'          # WARN: click Calibrate
MANUAL = 'manual'              # DEBUG: an operator sweep consumed the boot

Outcome = Tuple[str, str]


def _state_name(state: int) -> str:
    try:
        return BallButlerStates(state).name
    except ValueError:
        return f'state {state}'


class BbAutoCalibrate:
    """Per-launch state for the auto-calibration trigger. Every method is
    called from the orchestrator's single-threaded executor."""

    def __init__(self, enabled: bool = True):
        self.enabled = bool(enabled)
        self.boot_epoch = 0          # Ball Butler boots seen this launch
        self.done_epoch = 0          # the last boot whose sweep was commanded or seen
        self.boot_cause = ''
        self.bb_state: Optional[int] = None   # None = heartbeat lost / never seen
        self._ever_connected = False
        self.juggle_active = False
        self.accuracy_active = False
        self.refusals = 0
        self._last_refusal_t: Optional[float] = None
        # A dispatched call: (epoch, dispatch time, accepted time or None).
        self._in_flight: Optional[Tuple[int, float, Optional[float]]] = None
        self._awaiting_result = False

    # ── inputs ─────────────────────────────────────────────────────────
    @property
    def pending(self) -> bool:
        """A boot still owes its sweep (and the trigger has not given up)."""
        return (self.enabled and self.done_epoch < self.boot_epoch
                and self.refusals < MAX_REFUSALS)

    def on_heartbeat(self, connected: bool, state: int) -> Tuple[Optional[str], Optional[Outcome]]:
        """One ``bb/heartbeat``. Returns ``(boot_cause, outcome)``: the cause
        when this heartbeat is a new boot, and an outcome when it shows the
        sweep starting."""
        if not connected:
            self.bb_state = None
            return None, None
        state = int(state)
        previous = self.bb_state
        cause = None
        if not self._ever_connected:
            cause = 'BB connected'
        elif state == BallButlerStates.BOOT and previous != BallButlerStates.BOOT:
            cause = 'BB booted'
        self._ever_connected = True
        self.bb_state = state
        if cause is not None:
            self.boot_epoch += 1
            self.boot_cause = cause
            self.refusals = 0
            self._last_refusal_t = None
            self._awaiting_result = False
            return cause, None
        if state != BallButlerStates.CALIBRATING:
            return None, None
        if self._in_flight is not None and self._in_flight[0] == self.boot_epoch:
            # Ours (the heartbeat may beat the service answer here).
            self.done_epoch = self.boot_epoch
            self._in_flight = None
            self._awaiting_result = True
            return None, (STARTED, 'sweep running')
        if self.done_epoch < self.boot_epoch:
            self.done_epoch = self.boot_epoch
            return None, (MANUAL, 'a sweep started from elsewhere (Calibrate button?) '
                                  'covers this boot')
        return None, None

    def on_attempt_event(self, name: str) -> None:
        """One ``skills/attempt`` event: only the goal start and end matter."""
        if name == ATTEMPT_START:
            self.juggle_active = True
        elif name == ATTEMPT_END:
            self.juggle_active = False

    def on_calibration_attempt(self, success: bool, message: str) -> Optional[Outcome]:
        """One ``bb/calibration_attempt``. Reported only for the sweep this
        trigger commanded; the latched copy at subscription is ignored."""
        if not self._awaiting_result:
            return None
        self._awaiting_result = False
        if success:
            return SUCCEEDED, str(message)
        return FAILED, (f'the sweep failed ({message}); no automatic retry until '
                        'the next Ball Butler boot, click Calibrate')

    # ── the decision ───────────────────────────────────────────────────
    def wait_reason(self, now: float, *, mocap_ready: bool, mocap_detail: str,
                    service_ready: bool, robot_fault: bool) -> Optional[str]:
        """Why a pending boot cannot fire now, or None when it may."""
        if self.bb_state is None:
            return 'Ball Butler heartbeat lost'
        if self.bb_state == BallButlerStates.BOOT:
            return 'Ball Butler in BOOT (homing its axes)'
        if self.juggle_active:
            return 'a juggle goal is running'
        if self.accuracy_active:
            return 'a BB accuracy-calibration session is running'
        if self.bb_state != BallButlerStates.IDLE:
            return f'Ball Butler busy ({_state_name(self.bb_state)})'
        if robot_fault:
            return 'the robot is in FAULT'
        if not service_ready:
            return 'bb/calibrate service not available'
        if not mocap_ready:
            return f'mocap not ready ({mocap_detail})'
        if (self._last_refusal_t is not None
                and now - self._last_refusal_t < REFUSAL_RETRY_S):
            return 'spacing retries after a refusal'
        return None

    def step(self, now: float, *, mocap_ready: bool, mocap_detail: str = '',
             service_ready: bool, robot_fault: bool
             ) -> Tuple[str, str, Optional[Outcome]]:
        """One tick: ``(action, reason, outcome)``. ``action`` is ``'fire'``
        (dispatch bb/calibrate now, then call ``on_dispatched``), ``'wait'``
        (with the reason), ``'in_flight'`` (our call has not answered yet) or
        ``'none'`` (nothing owed). ``outcome`` reports a
        timeout found this tick."""
        outcome = self._check_timeouts(now)
        if not self.pending:
            return 'none', '', outcome
        if self._in_flight is not None:
            return 'in_flight', 'bb/calibrate call in flight', outcome
        reason = self.wait_reason(now, mocap_ready=mocap_ready,
                                  mocap_detail=mocap_detail,
                                  service_ready=service_ready,
                                  robot_fault=robot_fault)
        if reason is not None:
            return 'wait', reason, outcome
        return 'fire', f'{self.boot_cause}, mocap ready', outcome

    def _check_timeouts(self, now: float) -> Optional[Outcome]:
        if self._in_flight is None:
            return None
        epoch, t_sent, t_accepted = self._in_flight
        if t_accepted is None and now - t_sent > CALL_TIMEOUT_S:
            self._in_flight = None
            self.done_epoch = max(self.done_epoch, epoch)
            return NO_SWEEP, (f'bb/calibrate gave no answer in {CALL_TIMEOUT_S:.0f} s; '
                              'not retrying until the next Ball Butler boot, '
                              'click Calibrate')
        if t_accepted is not None and now - t_accepted > SWEEP_START_TIMEOUT_S:
            self._in_flight = None
            return NO_SWEEP, (f'bb/calibrate was accepted but no sweep started within '
                              f'{SWEEP_START_TIMEOUT_S:.0f} s; not retrying until the '
                              'next Ball Butler boot, click Calibrate')
        return None

    # ── the call ───────────────────────────────────────────────────────
    def on_dispatched(self, now: float) -> None:
        self._in_flight = (self.boot_epoch, float(now), None)

    def on_response(self, success: bool, message: str, now: float) -> Optional[Outcome]:
        """The ``bb/calibrate`` answer (or ``success=False`` for an exception)."""
        if self._in_flight is None:
            return None
        epoch = self._in_flight[0]
        if epoch != self.boot_epoch:
            # Ball Butler booted again while the call was out: the new boot
            # owes its own sweep, decided afresh.
            self._in_flight = None
            return None
        if success:
            # Accepted: this boot is consumed whatever happens next.
            self.done_epoch = max(self.done_epoch, epoch)
            self._in_flight = (epoch, self._in_flight[1], float(now))
            return None
        self._in_flight = None
        self.refusals += 1
        self._last_refusal_t = float(now)
        if self.refusals >= MAX_REFUSALS:
            return GAVE_UP, (f'bb/calibrate refused ({message}), {self.refusals} of '
                             f'{MAX_REFUSALS}; no sweep ran. Giving up until the next '
                             'Ball Butler boot, click Calibrate')
        return REFUSED, (f'bb/calibrate refused ({message}), {self.refusals} of '
                         f'{MAX_REFUSALS}; no sweep ran. Retrying when ready '
                         f'(at least {REFUSAL_RETRY_S:.0f} s apart)')
