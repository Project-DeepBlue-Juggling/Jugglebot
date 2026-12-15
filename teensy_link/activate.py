"""Activate completion observer for the can-bridge legs.

The activate *move* runs autonomously in firmware (the can-bridge ACTIVATE
handler — there is no per-leg motion RPC, so the TRAP_TRAJ move-to-active-pose
belongs on the Teensy; see
``leg_activate.h``). The Jetson fires ``ACTIVATE`` once (``AXIS_ALL`` → every
present leg in parallel; fire-and-monitor: the RPC returns OK the instant the
firmware *accepts* the move) and then **observes** completion from the telemetry
stream — no firmware status field, exactly as HOME / encoder-search are observed.

This module is the pure observer state machine — no ROS, no UDP, no threads, no
sleeps. The caller fires the RPC, then drives this by repeatedly calling
:meth:`step` with the current monotonic time and a per-axis status snapshot;
``step`` returns terminal progress. Keeping it pure makes the completion logic
unit-testable in isolation (mirroring ``homing.py`` / ``encoder_search.py``).

Completion detection. The firmware ACTIVATE leaves each leg in CLOSED_LOOP and
the ODrive TRAP_TRAJ-profiles it from the homed hardstop (≈ −0.10 rev) to the
active pose (``ACTIVATE_POSITION_REVS`` ≈ 2.19 rev). So:

  * **success** ⇒ ``|pos − target| ≤ pos_tol`` AND ``|vel| ≤ vel_tol`` with no
    active errors (the leg reached the active pose and settled).
  * **failure** ⇒ active errors during the move, OR the timeout elapsed (the leg
    never reached the target — e.g. not in CLOSED_LOOP, bad gains, stalled), OR
    the bridge's **stall guard** fired (can-bridge FW 36, BUG-56: the Hand sat at
    high current without moving for 300 ms and was commanded IDLE). The guard is
    reported in the Diagnostic ``flags`` bit2, sticky until the next ladder that
    targets the axis; the monitor honours it only after it has seen the bit CLEAR
    for that axis, so a bit left over from an earlier run (the host's cache can
    hold the old frame for a tick after the new ACTIVATE starts) never fails a new
    one. Failing at once, with the reason ``STALL``, beats waiting out the timeout
    with a de-energised axis. From FW 53 an aborted activate is also failed at
    once, by outcome: ``RETURNED`` (the firmware lowered the Platform back to Stow
    and IDLEd the Legs there, or IDLEd them before the rise), ``HELD`` (the
    firmware holds the Leg Closed-loop, ``DIAG_FLAG_LEG_HELD``) or ``DROPPED``
    (IDLE above Stow); see ``RETURN_DETECT_REV`` below.

Convention. Both ``ACTIVATE_POSITION_REVS`` and the telemetry ``pos_rev`` are in
the Jugglebot convention (positive = extension), so the target and the reading
are compared directly (no magnitude trick is needed, unlike homing's signed
``set_absolute_position`` reference).

Targets are required and explicit (a motion operation never defaults its scope):
``ActivateMonitor([0,1,2,3,4,5], {i: hw.JB_OP_ACTIVATE_POSITION_REVS[i] ...})``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Dict, Iterable, List

# ODrive axis state (DIAGNOSTIC.axis_state). Stable ODrive value; duplicated here
# to keep this module free of the ROS/codegen import graph (same pattern as
# homing.py / encoder_search.py).
AXIS_STATE_IDLE = 1
AXIS_STATE_CLOSED_LOOP = 8

# DIAGNOSTIC.flags bit2 (can-bridge FW 36, BUG-56): the cold-start ladder's stall
# guard IDLEd this axis. Mirrors leg_activate.h DIAG_FLAG_ACTIVATE_STALL (pinned by
# tests/firmware/test_hand_stall_guard_xref.py).
DIAG_FLAG_ACTIVATE_STALL = 0x4

# DIAGNOSTIC.flags bit3 (can-bridge FW 48, BUG-123): the Hand stall guard on the
# streamed lane / a latched hold IDLEd this axis (only ever the Hand). Mirrors
# leg_activate.h DIAG_FLAG_LANE_STALL (pinned by the same xref test).
DIAG_FLAG_LANE_STALL = 0x8

# DIAGNOSTIC.flags bits 4 and 5 (can-bridge FW 53, I-FW-19), additive in the existing
# flags byte (a host that does not name them masks them off). LEG_HELD: the Leg is held
# Closed-loop above Stow by an aborted ladder or a refused de-energise (sticky until the
# next accepted ACTIVATE/DEACTIVATE/HOME of that Leg or an AXIS_ALL CLEAR_ERRORS).
# RIG_BENCH: the bridge infers the one-Leg bench, where the Stow gate is exempt (set on
# every axis). Mirror leg_stow_gate.h (pinned by tests/firmware/test_stow_gate_xref.py).
DIAG_FLAG_LEG_HELD = 0x10
DIAG_FLAG_RIG_BENCH = 0x20

# DIAGNOSTIC.flags bit6 (can-bridge FW 58, BUG-213): the FIRMWARE's own Activate Leg current
# check ended the ladder on this Leg (|Iq| above 3 x the median of the other five AND above
# 8 A for 2.0 s while all six Legs are rising or settling). Sticky, cleared when the next
# ACTIVATE targeting this Leg starts (the bit2 lifecycle). Mirrors leg_activate.h
# DIAG_FLAG_LEG_IQ_TRIP (pinned by tests/firmware/test_leg_iq_check_xref.py).
DIAG_FLAG_LEG_IQ_TRIP = 0x40

# The end name of a Leg current check trip, from whichever side tripped. The host's own check
# (ros_ws .../activate_current_check.TRIP_TAG) is the reporter, with its at-rest window; the
# firmware ends the ladder itself. teensy_link is pure Python and cannot import the ROS package,
# so the tag is mirrored here and pinned equal to TRIP_TAG by tests/firmware/test_leg_iq_check_xref.py.
REASON_LEG_CURRENT_IMBALANCE = "LEG_CURRENT_IMBALANCE"

# The FW 48 lane stall guard's thresholds (canbridge_config.h HAND_LANE_STALL_*,
# owner decision 2026-11-20), mirrored for the operator's reason line only; the
# firmware is the authority and the xref test pins the two together.
HAND_LANE_STALL_IQ_A = 40.0
HAND_LANE_STALL_VEL_RPS = 1.0
HAND_LANE_STALL_HOLD_S = 0.150


def hand_lane_stall_line(iq_now_a: float, motor_temp_c: float) -> str:
    """The one operator line for a FW 48 Hand stall trip (FaultState HAND_STALL).

    Says what fired, what the firmware did (Hand IDLE, Legs held), and the
    recovery: the operator's CLEAR_ERRORS (whose Hand park re-energises the
    Hand under the ladder's own 25 A / 300 ms guard), then a check of the Hand
    zero and a re-home, since the 2026-11-20 stall was a lost home.
    """
    return (f'HAND_STALL: the can-bridge stall guard commanded the Hand IDLE: '
            f'|iq| >= {HAND_LANE_STALL_IQ_A:g} A with |vel| <= '
            f'{HAND_LANE_STALL_VEL_RPS:g} rev/s for '
            f'{HAND_LANE_STALL_HOLD_S * 1000:.0f} ms outside the ACTIVATE ladder '
            f'(iq now {iq_now_a:+.1f} A, motor {motor_temp_c:.0f} C). The Hand has '
            f'dropped to its bottom stop and the Legs are held; nothing '
            f're-energises it until the operator clears. Recover with: ros2 '
            f'service call /clear_errors std_srvs/srv/Trigger (its Hand park '
            f'runs under the ladder guard), then check the Hand zero and '
            f're-home before the next Attempt')

# Defaults. The firmware fire ladder is fast (~10 ms); the physical TRAP_TRAJ move
# is bounded by the leg distance (≈ 2.3 rev) at the gentle vel limit (2.5 rps) +
# accel — a few seconds. Allow generous margin. The tolerances mirror the firmware
# JBOp::TARGET_REACHED_* values.
DEFAULT_TIMEOUT_S = 20.0
DEFAULT_POS_TOL_REV = 0.05
DEFAULT_VEL_TOL_RPS = 0.1

# FW 53 (I-FW-19) abort outcomes, read from the telemetry (the firmware result is
# not uplinked, fw53-u3 Finding 2):
#   * a mid-rise abort RETURNS the Platform to Stow under profile and IDLEs the Legs
#     there; the ladder stays busy up to 10 s more (leg_activate.cpp RETURN). A Leg
#     whose Closed-loop position falls RETURN_DETECT_REV below the highest it reached
#     is read as returning, and its budget is extended to RETURN_TIMEOUT_S from that
#     moment so a late abort's return is never cut by the rise's own timeout;
#   * a pre-rise abort at Stow IDLEs the Legs at the bottom;
#   * a frozen rise, or a pre-rise abort from a posed Platform, HOLDS the Legs
#     Closed-loop with DIAG_FLAG_LEG_HELD.
# Any axis that reaches IDLE after having been seen Closed-loop in this run, or that
# shows LEG_HELD (honoured only after a clear bit, as the stall bit), FAILS at once
# with a reason that names the outcome (REASON_RETURNED / REASON_HELD /
# REASON_DROPPED prefixes), instead of a generic timeout.
RETURN_DETECT_REV = 0.10
RETURN_TIMEOUT_S = 15.0
# A Leg's last Closed-loop sample before its IDLE lies within this of Stow when the
# firmware IDLEd it there (its Stow gate needs encoder-confirmed Stow). Same band as
# DeactivateMonitor's arrival latch (a 20 Hz poll at 2.5 rev/s moves <= 0.125 rev).
STOW_BAND_REV = 0.15
STOW_REV = 0.0
REASON_RETURNED = "RETURNED"
REASON_HELD = "HELD"
REASON_DROPPED = "DROPPED"


@dataclass(frozen=True)
class AxisStatus:
    """Per-axis snapshot the caller builds from the telemetry + diagnostic cache.

    Args:
        axis_state: ODrive axis state (``DIAGNOSTIC.axis_state``; CLOSED_LOOP=8).
        pos_rev: ``TELEMETRY.pos_rev[axis]`` — Jugglebot convention.
        vel_rps: ``TELEMETRY.vel_rps[axis]`` — Jugglebot convention.
        active_errors: ODrive ``active_errors`` bitmask (``DIAGNOSTIC.active_errors``).
        stalled: ``DIAGNOSTIC.flags & DIAG_FLAG_ACTIVATE_STALL`` (FW 36; always
            False against an older board).
        held: ``DIAGNOSTIC.flags & DIAG_FLAG_LEG_HELD`` (FW 53; always False
            against an older board).
        iq_trip: ``DIAGNOSTIC.flags & DIAG_FLAG_LEG_IQ_TRIP`` (FW 58; always
            False against an older board).
    """
    axis_state: int
    pos_rev: float
    vel_rps: float
    active_errors: int = 0
    stalled: bool = False
    held: bool = False
    iq_trip: bool = False


class Phase(str, Enum):
    ACTIVE = "active"   # ACTIVATE fired; awaiting reach-target + settle
    DONE = "done"       # success (terminal)
    FAILED = "failed"   # failed (terminal)


@dataclass
class StepResult:
    """Terminal progress. ``done`` is True once every axis is terminal."""
    done: bool = False
    succeeded: List[int] = field(default_factory=list)
    failed: Dict[int, str] = field(default_factory=dict)


@dataclass
class _Prog:
    phase: Phase = Phase.ACTIVE
    reason: str = ""
    saw_unstalled: bool = False   # the stall bit is honoured only after a clear one
    saw_unheld: bool = False      # the HELD bit likewise (FW 53, sticky per Leg)
    saw_untripped: bool = False   # the IQ-trip bit likewise (FW 58, sticky per Leg)
    seen_cl: bool = False         # observed Closed-loop in this run
    max_cl_pos: float = float("-inf")   # highest Closed-loop position this run
    last_cl_pos: float = float("nan")   # latest Closed-loop position
    returning: bool = False       # fell RETURN_DETECT_REV below max_cl_pos in CL
    deadline: float | None = None  # per-axis budget end (extended on a return)


class ActivateMonitor:
    """Observes the firmware ACTIVATE move across a set of axes.

    The caller fires ``ACTIVATE(AXIS_ALL)`` ONCE before polling (the firmware
    activates every present leg in parallel), then calls :meth:`step` until
    :attr:`done`. Unlike ``HomingMonitor`` this is observation-only — it emits no
    fire action, because activate is a single parallel command, not a per-axis
    sequence.

    Args:
        axes: axes to activate (required, explicit).
        targets_rev: per-axis active-pose target {axis: rev} (Jugglebot conv).
        pos_tol_rev: tolerance on ``|pos − target|`` for the success check.
        vel_tol_rps: settle tolerance on ``|vel|`` for the success check.
        timeout_s: per-run budget before declaring failure.
    """

    def __init__(self, axes: Iterable[int], targets_rev: Dict[int, float], *,
                 pos_tol_rev: float = DEFAULT_POS_TOL_REV,
                 vel_tol_rps: float = DEFAULT_VEL_TOL_RPS,
                 timeout_s: float = DEFAULT_TIMEOUT_S):
        self.axes: List[int] = [int(a) for a in axes]
        if not self.axes:
            raise ValueError("ActivateMonitor requires at least one axis")
        if len(set(self.axes)) != len(self.axes):
            raise ValueError(f"duplicate axes: {self.axes}")
        missing = [a for a in self.axes if a not in targets_rev]
        if missing:
            raise ValueError(f"no target for axes {missing}")
        self.targets_rev = {int(a): float(targets_rev[a]) for a in self.axes}
        self.pos_tol_rev = abs(float(pos_tol_rev))
        self.vel_tol_rps = abs(float(vel_tol_rps))
        self.timeout_s = float(timeout_s)
        self._prog: Dict[int, _Prog] = {a: _Prog() for a in self.axes}
        self._t_started: float | None = None

    @property
    def deadline_s(self) -> float | None:
        """The latest per-axis budget end (monotonic s), None before the first
        step. A caller's own hard deadline must track this: a detected return
        extends it past ``timeout_s``."""
        ds = [pr.deadline for pr in self._prog.values() if pr.deadline is not None]
        return max(ds) if ds else None

    @property
    def done(self) -> bool:
        return all(pr.phase in (Phase.DONE, Phase.FAILED)
                   for pr in self._prog.values())

    @property
    def succeeded(self) -> List[int]:
        return [a for a in self.axes if self._prog[a].phase == Phase.DONE]

    @property
    def failed(self) -> Dict[int, str]:
        return {a: self._prog[a].reason for a in self.axes
                if self._prog[a].phase == Phase.FAILED}

    def step(self, now_s: float, status: Dict[int, AxisStatus]) -> StepResult:
        """Advance the observer by one tick.

        Args:
            now_s: a monotonic clock reading (seconds); only deltas matter.
            status: latest per-axis snapshot, keyed by axis id. Axes missing from
                the dict are treated as "no fresh status this tick" (they still
                age toward the timeout).
        """
        if self._t_started is None:
            self._t_started = now_s
            for pr in self._prog.values():
                pr.deadline = now_s + self.timeout_s

        for axis in self.axes:
            pr = self._prog[axis]
            if pr.phase in (Phase.DONE, Phase.FAILED):
                continue

            st = status.get(axis)
            if st is not None:
                # FW 58 IQ trip FIRST: the firmware sets bit6 and HOLDS or Idles the Legs in the
                # same ladder abort, so the HELD / IDLE reasons below would otherwise name the
                # collateral on this very Leg and the cause would be lost. Honoured only after
                # a clear bit was seen this run (the bit is sticky from a previous trip).
                if not st.iq_trip:
                    pr.saw_untripped = True
                elif pr.saw_untripped:
                    pr.phase = Phase.FAILED
                    pr.reason = (f"{REASON_LEG_CURRENT_IMBALANCE}: the can-bridge FIRMWARE "
                                 f"ended the activate (this Leg's |Iq| above 3x the median "
                                 f"of the other five and above 8 A for 2.0 s) at pos "
                                 f"{st.pos_rev:+.3f} rev, target "
                                 f"{self.targets_rev[axis]:+.3f} rev")
                    continue
                if not st.held:
                    pr.saw_unheld = True
                elif pr.saw_unheld:
                    pr.phase = Phase.FAILED
                    pr.reason = (f"{REASON_HELD}: activate aborted; the can-bridge holds "
                                 f"this Leg Closed-loop at pos {st.pos_rev:+.3f} rev "
                                 f"(FW 53 LEG_HELD, target "
                                 f"{self.targets_rev[axis]:+.3f} rev); the FAULT exit "
                                 f"lowers the Platform once all six are Closed-loop")
                    continue
                if not st.stalled:
                    pr.saw_unstalled = True
                elif pr.saw_unstalled:
                    pr.phase = Phase.FAILED
                    pr.reason = (f"STALL: the can-bridge stall guard commanded IDLE "
                                 f"(high current, no motion for 300 ms) at pos "
                                 f"{st.pos_rev:+.3f} rev, target "
                                 f"{self.targets_rev[axis]:+.3f} rev")
                    continue
                if st.active_errors != 0:
                    pr.phase = Phase.FAILED
                    pr.reason = f"active_errors 0x{st.active_errors:x} during activate"
                    continue
                target = self.targets_rev[axis]
                # Require CLOSED_LOOP for success: an
                # abort-to-IDLE that happens to leave the leg AT the target pose with
                # low velocity must NOT read as a successful activate — the leg is
                # de-energised, not holding. The docstring already stated this
                # ("failure ⇒ ... not in CLOSED_LOOP"); the check enforces it.
                if (st.axis_state == AXIS_STATE_CLOSED_LOOP
                        and abs(st.pos_rev - target) <= self.pos_tol_rev
                        and abs(st.vel_rps) <= self.vel_tol_rps):
                    pr.phase = Phase.DONE
                    continue
                if st.axis_state == AXIS_STATE_CLOSED_LOOP:
                    pr.seen_cl = True
                    pr.last_cl_pos = st.pos_rev
                    if st.pos_rev > pr.max_cl_pos:
                        pr.max_cl_pos = st.pos_rev
                    if (not pr.returning
                            and pr.max_cl_pos - st.pos_rev > RETURN_DETECT_REV):
                        pr.returning = True
                        pr.deadline = max(pr.deadline, now_s + RETURN_TIMEOUT_S)
                elif st.axis_state == AXIS_STATE_IDLE and pr.seen_cl:
                    pr.phase = Phase.FAILED
                    pr.reason = self._idle_reason(pr)
                    continue

            if now_s > pr.deadline:
                pr.phase = Phase.FAILED
                last = "" if st is None else f" (pos {st.pos_rev:+.3f}, vel {st.vel_rps:+.3f})"
                if pr.returning:
                    pr.reason = (f"timed out: the activate was aborted and the "
                                 f"return to Stow did not finish within "
                                 f"{RETURN_TIMEOUT_S:.0f} s{last}")
                else:
                    pr.reason = (f"timed out after {self.timeout_s:.1f}s — did not "
                                 f"reach active pose {self.targets_rev[axis]:+.3f} "
                                 f"rev{last}")

        res = StepResult()
        for axis in self.axes:
            pr = self._prog[axis]
            if pr.phase == Phase.DONE:
                res.succeeded.append(axis)
            elif pr.phase == Phase.FAILED:
                res.failed[axis] = pr.reason
        res.done = self.done
        return res

    @staticmethod
    def _idle_reason(pr: _Prog) -> str:
        """Name an IDLE seen after Closed-loop: the firmware's return to Stow (or
        its pre-rise IDLE at Stow), or a drop above Stow (the Leg disarmed itself,
        or a pre-FW-53 abort)."""
        last = pr.last_cl_pos
        if abs(last - STOW_REV) <= STOW_BAND_REV:
            where = ("mid-rise: the can-bridge returned the Platform to Stow"
                     if pr.returning else "before the rise")
            return (f"{REASON_RETURNED}: activate aborted {where} and IDLEd this axis "
                    f"there (FW 53; last Closed-loop pos {last:+.3f} rev); clear the "
                    f"cause and retry activate")
        return (f"{REASON_DROPPED}: dropped to IDLE at {last:+.3f} rev, above Stow, "
                f"during activate (the drive disarmed itself, or a pre-FW-53 abort)")
