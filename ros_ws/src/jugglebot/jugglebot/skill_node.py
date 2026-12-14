"""skill_node — the skill-stack orchestrator shell (R2, Unit D2, plan § 2.4).

Ties the pure-Python ``motion.skills`` stack (schedule / segments / executor —
no ROS imports, ``motion/`` rule) to the ROS graph: tracks ``/balls`` landings
and the hand's live possession evidence, ticks a
:class:`~jugglebot.motion.skills.executor.SkillExecutor` at 40 Hz, and installs
each dispatched skill through a synchronous ``trajectory/install_segment``
call. ALL PLANNING happens inside ``trajectory_node`` (see that service's
header for why: only it holds the live commanded state); this node's whole job
is schedule bookkeeping and dispatch — a thin wrapper over a pure-Python
policy, exactly as the other ROS nodes in this package are.

``jugglebot/juggle`` (the ``Juggle`` action, R4 owner decision D3) is THE
start surface: one goal names a ``pattern`` (``self_toss`` | ``hop`` |
``columns`` — :data:`~jugglebot.motion.skills.schedule.Schedule.pattern`'s
own names) and an optional ``reload`` flag. Goal accept runs the shared
no-motion refusal ladder and compiles the schedule (``_start_pattern`` —
merges the R2/R3 columns-start and self-toss-start Trigger services
(deleted at R4) into one path); ``self_toss``/``hop`` also
pre-level the platform (``_prelevel``, the same gravity-level rest
``reload_coordinator_node._unified_prelevel`` brings the session-start floor
lift to) and wire the R3 precondition ladder (``executor.Observations`` /
``precondition_refusals``) through ``_observations``/``_ball_evidence``; a
an EMPTY cup (`accept_cup_decision`) opens the attempt with the Ball Butler
reload (``_start_reload``) before its own throws; the goal has no reload flag;
the cup decides. Cancelling the goal ends the current attempt
(``_stop_attempt``, the former stop-service body unchanged) — every
segment is rest-terminal (``segments``' invariant), so ending an attempt
needs no motion command of its own: whatever is streaming already ends at
rest, and a released ball's outcome keeps finalising after the attempt ends.
``skills/check`` reports every current ladder refusal plus the nomination
status in one call, for a dress-rehearsal runsheet.
"""

from __future__ import annotations

import collections
import concurrent.futures
import csv
import dataclasses
import functools
import inspect
import math
import re
import threading
import time
import traceback
from types import SimpleNamespace
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import (MutuallyExclusiveCallbackGroup,
                                   ReentrantCallbackGroup)
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.logging import LoggingSeverity
from rclpy.node import Node

from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion, Vector3
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from jugglebot_interfaces.action import Juggle
from jugglebot_interfaces.msg import (BallButlerHeartbeat, BallState,
                                      BallStateArray,
                                      HandTelemetryMessage, HumanThrowEvent,
                                      HumanThrowTruth, RigidBodyPoses,
                                      ThrowAnnouncement, TrajectoryStatus)
from jugglebot_interfaces.srv import (BallButlerThrow, GoToPose,
                                      InstallSegment, SetString)

import jugglebot.hardware_config as hw
import jugglebot.protocol_config as proto
from jugglebot import ball_possession
from jugglebot import juggle_request as jr
from jugglebot import mocap_status as mocap_st
from jugglebot import platform_imu_gate as imu_gate
from jugglebot import records as rec
from jugglebot import runtime_paths as rtp
from jugglebot import throw_identity as ti
from jugglebot.motion import blas_threads
from jugglebot.motion import unified_cycle as uc
from jugglebot.motion.skills import admissible as adm
from jugglebot.motion.skills import nominate as nom
from jugglebot.motion.skills import bump as sk_bump
from jugglebot.motion.skills import executor as ex
from jugglebot.motion.skills import exchange as xc
from jugglebot.motion.skills import magazine_throw as sk_mag
from jugglebot.motion.skills import human_catch as hcp
from jugglebot.motion.skills import human_catch_learner as hcl
from jugglebot.motion.skills import learner as lr
from jugglebot.motion.skills import plant_model as pm
from jugglebot.motion.skills import report as rp
from jugglebot.motion.skills.executor import (InstallResult, Landing,
                                              Observations, SeatWindow,
                                              SkillExecutor,
                                              precondition_refusals)
from jugglebot.motion.skills.memory import Memory
from jugglebot.motion.skills.schedule import (COLUMNS_HIGHLOW,
                                              FRESH_THROW_LEAD_S, LEAD_S,
                                              LandingPrior, OneBallPattern,
                                              Pattern, PRETILT_S,
                                              REST_FRESH_MARGIN_S,
                                              ball_label,
                                              columns_ball_timing,
                                              compile_columns,
                                              compile_human_catch,
                                              compile_one_ball,
                                              compile_reload,
                                              compile_reload_columns,
                                              compile_reload_wait,
                                              compile_rest_columns,
                                              flight_s, floor_lift_s,
                                              rest_return_bounds,
                                              schedule_has_shadow_landing,
                                              transit_s)
from jugglebot.motion.skills import magazine_target as mt
from jugglebot.motion.skills.magazine_throw import (MAGAZINE,
                                                    MAGAZINE_NEEDS_REST,
                                                    MagazineTerminal)
from jugglebot.motion.skills.segments import CATCH, REST, THROW
from jugglebot.motion.skills import segments as sk_seg
from jugglebot.motion.skills.sites import (CATCH_CUP_Z_MM, REST_CUP_Z_MM,
                                           RELEASE_CUP_Z_MM,
                                           REST_HAND_REV, Site, centre_orbit_sites,
                                           check_rotating_step, columns_sites)
from jugglebot.motion.tilt_map import find_repo_root
from jugglebot.robot_frame import RobotFrame, rotation_angle_deg
from jugglebot.motion.trajectory import ballistics_bc
from jugglebot.motion.trajectory import feasibility as feas
from jugglebot.motion.trajectory import tilt_geometry as tg
from jugglebot.motion.trajectory import cup_cycle
from jugglebot.motion.trajectory.limits import TrajectoryLimits
from jugglebot.ball_possession import (
    FlightLatch, advance_correlation, announced_source, flight_in_progress,
    require_identity_fields)

# BallStatus enum (BallState.msg): 0 = TO_BE_THROWN, 1 = IN_FLIGHT, 2 = CAUGHT.
# Restated (not imported from reload_coordinator_node — that module is ROS/FSM
# code and this one must stay independent of it) — see brief_common.md's
# "restate, don't import from the FSM node" instruction (R3-e2 item 6, same
# discipline applied here for item 3's correlation).
_BALL_STATUS_IN_FLIGHT = 1
# TrackingConfidence enum (BallState.msg): 1 = CONFIRMED (mocap-matched —
# physical airborne evidence; IN_FLIGHT status alone is time-based and proves
# nothing).
_BALL_TRACKING_CONFIRMED = 1

# The repo root, found the same way reload_coordinator_node._REPO_ROOT is
# (tilt_map.find_repo_root's MARKER walk, never a fixed __file__ depth — see
# that function's docstring for why a fixed walk breaks under colcon install).
# None for a genuinely detached deployment, where the memory paths below
# cannot be resolved and a self-toss/hop Juggle goal refuses.
_REPO_ROOT = find_repo_root(__file__)


def _single_site_x(pattern) -> Optional[float]:
    """The x (m) of ``pattern``'s Site when it has exactly one (the goal's
    first Throw's release Site, for the Learner's start line); ``None``
    otherwise (``PlantModel.summary`` then omits the per-Site offset)."""
    sites = tuple(getattr(pattern, 'sites', ()) or ())
    if len(sites) != 1:
        return None
    try:
        return float(sites[0].cup_mm[0]) / 1000.0
    except (AttributeError, TypeError, ValueError, IndexError):
        return None

#: A FED Columns (`_install_columns_schedule`) always compiles with the hop
#: entry (owner decision 2026-10-05). The ONE flag the compile and
#: `_nomination_config` both read, so the nominated Schedule is the flown one:
#: the fed Columns Patterns (`nominate.COLUMNS_FED`) nominate with
#: ``entry='hop'``; `columns_1ball` (a REST-first `compile_rest_columns`) and
#: the one-ball patterns do not.
_FED_COLUMNS_HOLDING_START = True

# ``sk_seg`` kind string -> ``InstallSegment.Request`` wire constant. Built from
# the module's own KIND_* names below (not restated as bare ints), same
# discipline as trajectory_node's `_SEGMENT_KINDS`.
_WIRE_KIND = {THROW: InstallSegment.Request.KIND_THROW,
             CATCH: InstallSegment.Request.KIND_CATCH,
             REST: InstallSegment.Request.KIND_REST,
             MAGAZINE: InstallSegment.Request.KIND_MAGAZINE}

#: How long a synchronous `trajectory/install_segment` call waits for its
#: answer. Mirrors `reload_coordinator_node._call_plan_cycle`'s flat bound: the
#: service itself carries its own < 50 ms core / plan_wall_ms budget
#: (InstallSegment.srv), so this is a "the service died" backstop, not a
#: nominal-latency budget.
_SERVICE_WAIT_S = 2.0

#: BUG-221 (2026-12-13).  Foxy's `rclpy.Client.call_async` sends the request
#: and only THEN stores its future in `_pending_requests`, with no lock; the
#: executor thread that takes the reply looks the future up by sequence number
#: and, on a KeyError, silently drops the reply ("The request was cancelled").
#: A reply faster than that gap (a 0.6 ms bump refusal) is lost and the caller
#: polls its full `_SERVICE_WAIT_S`.  `_call_service` closes the gap: the
#: client's pending-request dict parks a reply that arrives before its future
#: is registered and hands it over at registration.
_EARLY_REPLY_CAP = 64
_PENDING_INSTALL_LOCK = threading.Lock()

#: I-EXCH-5's one-writer code: an install a SET-ASIDE executor attempted.
SET_ASIDE = 'SET_ASIDE'


class _SetAsideInstaller:
    """The installer of a SET-ASIDE executor (I-EXCH-5, 3B2H chained mode):
    the streaming Ball B's joined executor once the next lob C's executor
    has become the single writer. It never reaches `trajectory/install_
    segment`: every call is refused ``SET_ASIDE`` (the executor's own
    refusal handling then runs; nothing is sent), counted in ``calls`` and
    reported through ``log`` (an ERROR: a set-aside executor asking to move
    the robot is a defect). Holding no reference to the node's installer is
    the enforcement, with the executor's `bumper` nulled beside it
    (`_jx_set_aside`): the object holds no writer of any kind."""

    def __init__(self, label: str, log: Callable[[str], None]):
        self.label = str(label)
        self.calls: List[tuple] = []
        self._log = log

    def __call__(self, kind, terminal, t_abs_s, *, ball_id) -> InstallResult:
        self.calls.append((kind, float(t_abs_s), int(ball_id)))
        msg = ('%s: the executor of %s is set aside (I-EXCH-5): it observes '
               'its Catch evidence only and cannot install %s; nothing was '
               'sent' % (SET_ASIDE, self.label,
                         getattr(kind, 'name', kind)))
        try:
            self._log(msg)
        except Exception:  # noqa: BLE001 -- the refusal must stand
            pass
        return InstallResult(False, SET_ASIDE, msg, 0.0)


class _EarlyReplyDict(dict):
    """`Client._pending_requests` that never drops an early reply.

    A lookup of a sequence number nobody has registered yet (the reply beat
    `_call_service`'s registration) creates and parks the future the executor
    then completes; `register` later adopts it.  Both sides take `_lock`."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._lock = threading.Lock()
        self._parked: Dict[int, float] = {}       # seq -> receive perf_counter
        self.parked_total = 0

    def __missing__(self, seq):
        from rclpy.task import Future
        with self._lock:
            if dict.__contains__(self, seq):          # registered meanwhile
                return dict.__getitem__(self, seq)
            fut = Future()
            dict.__setitem__(self, seq, fut)
            self._parked[seq] = time.perf_counter()
            self.parked_total += 1
            while len(self._parked) > _EARLY_REPLY_CAP:   # cancelled requests
                old = next(iter(self._parked))
                self._parked.pop(old)
                dict.pop(self, old, None)
            return fut

    def register(self, seq):
        """Return ``(future, early_t_recv_or_None)`` for a just-sent request."""
        from rclpy.task import Future
        with self._lock:
            t_early = self._parked.pop(seq, None)
            if t_early is not None:
                return dict.__getitem__(self, seq), t_early
            fut = Future()
            dict.__setitem__(self, seq, fut)
            return fut, None


def _service_call_supported(cli) -> bool:
    """True for a real Foxy-shaped `rclpy.Client` (feature-detected; a newer
    rclpy or a test fake takes the plain `call_async` path)."""
    try:
        from rclpy.client import Client
        from rclpy.impl.implementation_singleton import rclpy_implementation
    except Exception:                                         # noqa: BLE001
        return False
    return (isinstance(cli, Client)
            and hasattr(rclpy_implementation, 'rclpy_send_request')
            and isinstance(getattr(cli, '_pending_requests', None), dict)
            and hasattr(cli, 'handle')
            and hasattr(cli, 'remove_pending_request')
            and hasattr(cli, 'srv_type'))


def _call_service(cli, req):
    """`cli.call_async(req)` without the lost-early-reply race (BUG-221).

    Returns the future; a real-client future carries `_jb_trace` (request id,
    send / registration / receive `perf_counter` stamps) for `_wait_future`'s
    timeout line.  Any surprise falls back to plain `call_async`."""
    if not _service_call_supported(cli):
        return cli.call_async(req)
    if not isinstance(req, cli.srv_type.Request):
        raise TypeError()
    try:
        from rclpy.impl.implementation_singleton import rclpy_implementation
        pending = cli._pending_requests
        if not isinstance(pending, _EarlyReplyDict):
            with _PENDING_INSTALL_LOCK:
                pending = cli._pending_requests
                if not isinstance(pending, _EarlyReplyDict):
                    pending = _EarlyReplyDict(pending)
                    cli._pending_requests = pending
        t_send = time.perf_counter()
        with cli.handle as capsule:
            seq = rclpy_implementation.rclpy_send_request(capsule, req)
        fut, t_early = pending.register(seq)
        t_reg = time.perf_counter()
    except Exception:                                         # noqa: BLE001
        return cli.call_async(req)
    trace = {'id': int(seq), 't_send': t_send, 't_reg': t_reg,
             't_recv': t_early, 'early': t_early is not None}
    if t_early is not None:
        from rclpy.logging import get_logger
        get_logger('skill_node').warning(
            'service reply BEAT its registration (BUG-221 race, absorbed): '
            'request id %d, sent %.6f s, registered %.6f s, received %.6f s '
            '(perf_counter)' % (int(seq), t_send, t_reg, t_early))
    fut._jb_trace = trace

    def _stamp(_f, trace=trace):
        if trace['t_recv'] is None:
            trace['t_recv'] = time.perf_counter()
    fut.add_done_callback(_stamp)
    fut.add_done_callback(cli.remove_pending_request)
    return fut

#: P3a: the codes a `check_only` reply carries when the CHECK itself could not
#: be evaluated (a transport / guard refusal on trajectory_node's side), as
#: opposed to a planner verdict. Spelled with the names trajectory_node uses:
#: its guard ladder (`_GUARD_LATCHED`, `feas.WRONG_MODE`, `feas.STALE_STATE`),
#: `_PLANNER_MODE`, `_CHECK_NOT_SUPPORTED`, and the solver worker's own
#: `SOLVER_UNAVAILABLE` / `SKIPPED_LATE`. (An unknown segment kind, `UNREACHABLE`
#: on the node, cannot be sent from `_WIRE_KIND`, and the string is also a
#: planner code, so it is deliberately not listed.)
_CHECK_NOT_EVALUATED_CODES = frozenset((
    'GUARD_LATCHED', feas.WRONG_MODE, feas.STALE_STATE, 'PLANNER_MODE',
    'CHECK_NOT_SUPPORTED', 'SOLVER_UNAVAILABLE', 'SKIPPED_LATE',
    # Origin refusals that are timing or shape faults, not verdicts on the
    # command: the check could not be posed, so the refusal names them
    # instead of blaming the command.
    ex.WINDOW_TOO_SHORT, MAGAZINE_NEEDS_REST, ex.MAGAZINE_NOT_CHECKABLE,
    ex.RELEASE_SHAPE_MIXED,
    # FEAT-77: the request's release shape is not trajectory_node's (a
    # parameter change after this goal's latch): a setup fault, named.
    'RELEASE_ACC_STEP'))

#: SkillExecutor.tick cadence. The plan's dispatch-lead arithmetic
#: (`schedule._MIN_WINDOW_S`, `executor.LEAD_KNOTS`) is quantised to the 40 Hz
#: knot grid, so ticking at the same rate is the only choice that cannot itself
#: become the reason a dispatch lands late.
_TICK_HZ = 40.0


def _read_stamp_s(stamp) -> Optional[float]:
    """BUG-183: a Cup-sensor read's ``ball_held_stamp`` in seconds, rounded to
    the microsecond so the repeats of one read compare equal; ``None`` for a
    missing or zero stamp (no read recorded)."""
    if stamp is None:
        return None
    try:
        s = (float(getattr(stamp, 'sec', 0))
             + 1e-9 * float(getattr(stamp, 'nanosec', 0)))
    except (TypeError, ValueError):
        return None
    if not math.isfinite(s) or s <= 0.0:
        return None
    return round(s, 6)


def _tick_line_is_evidence(line: str) -> bool:
    """An executor tick line the operator log must carry (INFO, so it reaches
    the tee): the MISSED-BALL evidence line that follows a MISSED_CATCH end.
    It was DEBUG-only, so the tee log lacked it for all 34 MISSED_CATCH ends
    of the Sitting of 2026-11-18 (BUG-114). The per-lob axis-rest fallback line
    (I-LEVEL-6) is INFO too: at DEBUG it never reached the console of the
    Sitting of 2026-12-11. Every other tick line stays DEBUG."""
    return (' MISSED-BALL ' in line
            or 'HUMAN-CATCH-AXIS-REST-FALLBACK' in line)


#: How far AHEAD of the tick a skill dispatches (``SkillExecutor``'s
#: ``dispatch_lookahead_s``, 2026-10-02). A reserved fresh origin (THROW/CATCH
#: from rest) plans over ``t_event - (t_now + LEAD_S)``, so the gap between
#: ``Skill.dispatch_s()`` and the ``t_now`` ``trajectory_node`` actually plans
#: from is cut straight out of the window. That gap is two quantisations plus
#: the service transit: this tick (up to ``1/_TICK_HZ``) and the node's
#: ceil-snap of ``t_now`` onto the 40 Hz knot grid (up to one knot). The live
#: first throws of 2026-10-02 planned 0.375 s against the certified 0.4 s
#: ``launch_s``; dispatching both quantisations early keeps the window in
#: ``[window_s - transit, window_s + 0.050 s]``.
_DISPATCH_LOOKAHEAD_S = 1.0 / _TICK_HZ + float(hw.JB_TRAJ_KNOT_DT_S)

#: The Juggle action's `execute_callback` feedback publish rate (brief: "at
#: <= 5 Hz") — one order below the 40 Hz tick, plenty for a human-readable
#: throw_index/caught readout and no load on the action transport.
_FEEDBACK_HZ = 5.0

#: skills/attempt — one DiagnosticStatus per Juggle goal event, from EVERY
#: goal source (GUI relay, `ros2 action send_goal`, scripts), so the GUI's
#: Event Log and chart markers see attempts it did not start itself. `name`
#: is the event, `values` its fields (all strings). The GUI reads these
#: names in state-minimap.js `minimapOnSkillAttempt` — rename both together.
ATTEMPT_TOPIC = 'skills/attempt'
ATTEMPT_START = 'juggle_start'      # pattern n_throws reload apex_m separation_mm
ATTEMPT_REFUSED = 'juggle_refused'  # pattern; message = the refusal reason
ATTEMPT_END = 'juggle_end'          # pattern outcome throws caught record_beaten record_catches
#: The Attempt's first motion command (once per accepted goal, which may come
#: BEFORE its juggle_start: the pre-level move runs inside the goal callback):
#: published just before the first `trajectory/go_to_pose` (`_prelevel`) or
#: `trajectory/install_segment` (`_installer`) request the goal sends. A refusal
#: after it carries ``moved='1'``. teensy_bridge_node's Record each Attempt
#: (camera_auto_record) starts the Wave camera on it; publishing is all this
#: node does, so the camera can never delay motion.
ATTEMPT_MOTION = 'motion_start'     # pattern via (prelevel | the segment kind)

#: `_stop_attempt`'s bound on waiting for `_tick_lock` (finding 12, R3 audit,
#: 2026-09-13): a tick mid-`_dispatch` can itself be blocked inside
#: `_wait_future` on the install client, up to `_SERVICE_WAIT_S`, and
#: `_prelevel`'s own `go_to_pose` round trip carries the same bound again if
#: a tick is what triggered it -- `2 * _SERVICE_WAIT_S` covers both, plus one
#: tick period so an ordinary (non-blocked) in-progress tick has time to
#: finish on its own cadence.
_STOP_LOCK_WAIT_S = 2.0 * _SERVICE_WAIT_S + 1.0 / _TICK_HZ

#: The R3 precondition ladder's freshness windows (item 6, plan carried R3
#: note / `executor.Observations`). Restated, not imported, from
#: `reload_coordinator_node` — that module is FSM/ROS code slated for deletion
#: at R4 (module docstring), and these are the SAME physical facts (a topic's
#: publish rate / the sensor's own noise), not a second definition of them.
#: Restates `reload_coordinator_node._MOCAP_STALE_S`.
_MOCAP_STALE_S = 0.5
#: Restates `reload_coordinator_node._TRAJ_STATUS_STALE_S` (the topic
#: itself is 5 Hz; also the freshness window for `trajectory/commanded_position`,
#: same as `_live_commanded_position` there).
_TRAJ_STATUS_STALE_S = 1.0

#: D2 (2026-10-19): a `trajectory/status` is only evidence that the plan was
#: SUPERSEDED (`Observations.plan_superseded`: `cycle_active` False) once it
#: was received this long AFTER this node's last accepted install. Status is
#: 5 Hz, so one stamped inside the window can still describe the plan before
#: the install it just got a response for. Two periods plus slack.
_SUPERSEDE_STATUS_SETTLE_S = 0.5

#: D2 (2026-10-19): `bb/cancel_throw` answers SUCCESS when the cancel was
#: SENT, not when BB dropped the throw; BB drops a throw only before its
#: wind-up (~0.6 s before release, `_maybe_cancel_bb_throw`). The closing
#: decay treats the throw as CONFIRMED cancelled (levels at once) only when
#: the release was at least this far away at the request; a later cancel may
#: answer CANCEL_TOO_LATE and the ball comes, so the decay keeps its
#: landing-relative timing.
_BB_CANCEL_WINDUP_S = 0.6

#: D2 (2026-10-19): the margin the closing decay actually TRUSTS a cancel
#: receipt by. `bb/cancel_throw` answers success when the cancel is SENT or
#: DEFERRED; BB's verdict (incl. CANCEL_TOO_LATE) arrives later. `left_s` is
#: measured at the request, so the 0.6 s wind-up plus the service / CAN
#: latency (0.3 s) must still fit inside it: only a release more than this
#: far away is treated as confirmed-cancelled.
_BB_CANCEL_TRUST_S = _BB_CANCEL_WINDUP_S + 0.3

#: D2 (2026-10-19): the launch-time DEBUG parameter that forces exactly one
#: CATCH refusal at dispatch (`_installer`), so the END -> decay-to-level path
#: can be dress-rehearsed without a ball. Never set it in a production launch.
_DEBUG_FORCE_CATCH_REFUSAL_PARAM = 'debug_force_catch_refusal_once'
#: Hand-velocity kick (rev/s, measured below feedforward) that marks the cup
#: being struck -- `_contact_time`.
_CONTACT_KICK_REV_S = 8.0
#: DEBUG: shift every catch's touch-down time at dispatch (ms); |value| above
#: the clamp is ignored with a log (`_read_catch_time_offset`).
_CATCH_TIME_OFFSET_PARAM = 'catch_time_offset_ms'
_CATCH_TIME_OFFSET_MAX_MS = 40.0
# `_refuse_if_lane_latched`: a `sched_refused` rise this recent means a lane
# is still latched (a latched lane refuses every streamed frame, ~40/s, so a
# 10 Hz `/link_status` sees it rise on every publish). 1 s = ten publishes.
_LANE_LATCH_RISE_WINDOW_S = 1.0
#: T2 of the automatic lane-latch recovery (Unit C2): consecutive fresh
#: `/link_status` samples (10 Hz -> 0.3 s) with the latch bit up and no
#: executor running before `recover_lane` is requested.
_LANE_AUTO_SAMPLES = 3
#: The hand-telemetry staleness bound `_observations` and `tools/probes/
#: possession_replay.py::_sensor` both read (the FSM's own copy died with
#: `reload_coordinator_node.py` at R4, 2026-09-24 — this is now the one
#: statement of the value, not a restatement of a dead module's).
_HAND_STATE_STALE_S = 0.5

#: How much history `_hand_telemetry_hist` keeps for the MISSED_CATCH
#: evidence rule's `_seat_window` (R5 sitting 4, 2026-10-04 evening,
#: `report_a1.md` Q3): comfortably past the widest window this plan arc's
#: patterns ever open (`MISSED_CATCH_CLOSE_AFTER_LANDING_S` = 0.50 s, plus
#: the lead the window opens before its landing).
_SEAT_WINDOW_HIST_S = 2.0

#: The session-start mocap-Platform-vs-commanded-position frame check (plan
#: `plans/archived/cup-contact-contract.md` § 1, 2026-09-18): on 2026-09-18 the
#: mocap `Platform` body sat +30 mm in y of the commanded platform position
#: with `Base` aligned to 1 mm -- re-aligning QTM to the base moved the
#: reported platform between +30 and -50 mm, i.e. a small base-alignment
#: error amplified over the base-to-platform lever. A learner with lateral
#: authority would spend its first throws "correcting" that as if it were a
#: miss, so lateral authority stays pinned until this offset is below
#: `_FRAME_CHECK_LIMIT_MM` at session start.
#:
#: FRAME/UNITS, established from the code before subtracting anything (not
#: assumed): `mocap_interface.py` (`base_frame_bodies` does not include
#: "Platform") publishes a non-base body's x/y UNCHANGED from the QTM stream
#: and shifts only z, by the base-to-platform transform
#: (`mocap_interface.py::MocapInterface.on_packet`, ~L396-417); `trajectory_node`
#: publishes `trajectory/commanded_position` in the SAME STOW/platform_start
#: frame. `reload_coordinator_node`'s own toss-arrival mocap cross-check
#: (`_TOSS_MOCAP_BODY_PARAM`, `_on_mocap`) compares exactly these two
#: UNCONVERTED for the same reason ("converting either side to global would
#: double-add GEOM_INITIAL_HEIGHT_MM") -- so x/y from the two topics subtract
#: directly here too, with no rotation/translation applied. z carries the
#: base-to-platform offset and is deliberately not part of this check (it is
#: a lateral-authority question, plan § 1).
#:
#: SUPERSEDED IN PART 2026-10-19 (bb-calibration-one-attempt § Phase 3, the
#: robot frame measured in software): the paragraph above held only while QTM
#: world WAS the robot frame by hand alignment. `mocap_node` now fits the
#: robot frame from the robot's labelled base markers and publishes it latched
#: on `robot_frame` (``p_world = R p_robot + t``; `jugglebot.robot_frame`).
#: The Platform body is therefore buffered as a WORLD point -- x/y as
#: published, z plus `hw.GEOM_INITIAL_HEIGHT_MM` (the only shift
#: `mocap_interface` applies to a non-base body) -- and transformed world ->
#: robot frame with the attempt's SNAPSHOT `(R, t)` before the commanded x/y
#: is subtracted; z is then dropped exactly as before. The commanded position
#: was always robot-frame. With the exact identity transform every number is
#: bit-for-bit what the paragraph above describes. The SAME snapshot carries
#: every tracker landing and Ball Butler announcement world -> robot
#: (`_on_balls`, `_install_announced_reload`, the magazine), every outgoing
#: Ball Butler aim robot -> world (`_mocap_aim_point_mm`), and this node's own
#: throw announcements robot -> world (`_maybe_announce`).
#:
#: WHAT THE OFFSET IS (2026-09-22 sitting, analysed 2026-09-23,
#: `logbook/2026-09-23-cup-contact-first-sitting.md`): with QTM re-aligned to
#: the base the Platform body sat (-1.56, -8.53) mm from the command with a
#: 0.03 mm standard deviation over 77 s, invariant under relocating the base.
#: That is not alignment noise: 574.3 mm (the STOW height) x the levelling
#: pose offset (0.015, 0.002) rad = (8.6, 1.1) mm -- a lever arm. The IK
#: rotates the platform about its own centre (`ik_solver.py:161`), so the
#: software cannot produce it; the QTM Base-body frame and the machine's
#: base plane differ by a small fixed tilt, and a point ~600 mm up the base
#: axis appears ~8 mm sideways. The commanded position lives in the base
#: frame, the tracker's landings in the QTM frame, and the cup is physically
#: at command + offset in the QTM frame. So the SAME measured offset is
#: SUBTRACTED from every tracker landing (`_on_balls`, the one entry point
#: both the learner outcome and the catch aim read) -- a landing then means
#: "relative to where the cup really is", and the learner cannot "correct" a
#: frame offset into the throws. The check's limit is therefore a SANITY
#: bound on the alignment, not a precision target, and a STABILITY
#: requirement on the Platform body (`_FRAME_CHECK_PLAT_SPREAD_MM`): a
#: jittering or moving body is not a session-start number.
#: The window the Platform buffer is judged over, and the commanded
#: position's own at-rest window -- one clock (`SkillNode._frame_clock`,
#: `time.perf_counter()` in production), one window, for both.
_FRAME_CHECK_WINDOW_S = 1.0
#: Above this mean-offset norm the base alignment is wrong outright (the
#: 2026-09-18 +30..-50 mm cases), not a lever arm, and no subtraction is
#: trusted -- lateral authority is refused (plan § 1). Was 5.0 mm through
#: 2026-09-22, when it refused Block B on the 8.5 mm lever arm above.
_FRAME_CHECK_LIMIT_MM = 25.0
#: The Platform body's own bounding-box diagonal inside the window must stay
#: under this: the 2026-09-22 measurement scattered 0.03 mm (sd) at rest, so
#: anything past 2 mm is a moving platform, a flickering body definition or a
#: mis-tracked marker -- refuses to evaluate rather than subtract a bad
#: number from every landing.
_FRAME_CHECK_PLAT_SPREAD_MM = 2.0
#: The commanded position's bounding-box diagonal inside the window must
#: stay under this, or the check cannot tell a real platform offset from the
#: platform having moved mid-window -- refuses to evaluate, never a silent
#: pass (plan § 1: "measure ... platform at rest").
_FRAME_CHECK_REST_TOL_MM = 1.0
#: Minimum Platform mocap samples inside the window before the mean offset
#: is trusted -- one noisy sample is not a session-start measurement.
#: `rigid_body_poses` streams at `hw.TRACKING_MOCAP_DT_S` = 5 ms (200 Hz), so
#: a healthy 1.0 s window carries ~200 samples; 20 is a generous floor under
#: drops.
_FRAME_CHECK_MIN_SAMPLES = 20
#: A `robot_frame` received more than this long ago WARNS once per attempt at
#: the snapshot and does NOT refuse (owner, 2026-10-19): mocap_node publishes
#: the frame latched, and a frame that has not changed means the robot has
#: not moved unless someone moved it. Only "never received this launch"
#: refuses (`REJECTED_ROBOT_FRAME_UNKNOWN`).
_ROBOT_FRAME_STALE_WARN_S = 10.0

#: the two-site pattern parameter defaults: apex 0.9 m and dwell 0.30 s are the
#: owner's R2 operating point (2026-09-12); separation 250 mm is the owner's
#: R4 target (plan § 0, 2026-09-16, BallButler experience; decision D2
#: 2026-09-23: "sweep 250 first, fly 250 first") — the GUI
#: relay sends 0 for every numeric goal field ("use the node's default"), so
#: this constant IS the separation a GUI-started hop flies.
_DEFAULT_APEX_M = 0.9
_DEFAULT_SEPARATION_MM = 250.0
#: 0.30 -> 0.27 on 2026-10-04 (R5 sitting 3): with two balls in columns the
#: hand period is fixed by the apex, so dwell trades TRANSIT budget against
#: the DWELL-phase re-attitude. At the 125 mm separation / 350 mm/s point
#: the jitter-free executor loop (`tests/hardware/skills_plan_bench.py`'s
#: build_schedule, 8 throws incl. the Stop fold, limits at 90 %) is
#: acceleration-bound at dwell 0.30 (4507-4813 mm/s^2 against 4500) and
#: jerk-bound at 0.25 (205-226 k against 180 k -- the catch-with-throw has
#: 50 ms less to re-level for its throw), and passes all three at 0.27.
_DEFAULT_DWELL_S = 0.27


def _pattern_default_dwell_s(pattern_name: str) -> float:
    """The dwell (s) a goal with ``dwell_s == 0`` gets for ``pattern_name``.

    One value for every Pattern, exactly what the retired ``dwell_s`` node
    parameter defaulted to: the GUI pre-fills the oval Patterns with 0.65 on
    the goal itself, so a bare goal has always planned them at 0.27.
    """
    return _DEFAULT_DWELL_S
_DEFAULT_N_THROWS = 4

#: The columns schedule's first skill installs this long after a columns
#: Juggle goal is accepted — one second of margin for the operator's own dispatch latency,
#: not a physical constant of the pattern.
_START_LEAD_S = 1.0

#: the self-toss-pattern parameter defaults (R3 owner decisions,
#: brief_common.md § "Owner decisions"): one site, P1 = (-50, 0) mm — the SAME
#: point `columns_sites(100.0)`'s P1 names, without a second geometry
#: definition.
_DEFAULT_SITE_X_MM = -50.0
_DEFAULT_SITE_Y_MM = 0.0
_DEFAULT_SITE_NAME = 'P1'
#: A fresh id starts a cold memory (plan § 2.2) — `memory_path`'s own contract.
_DEFAULT_PLANT_ID = 'jugglebot'

#: R4 reload (owner decision D4, brief step 1b): the `bb/throw_at_target`
#: `throw_delay_s` this node asks for is floored here, never below it —
#: restated (not imported, node-boundary discipline) from
#: `ball_butler_node._DEFAULT_THROW_DELAY_S` = 2.5 s, BB's own pitch-axis
#: settle-time floor (that node's own docstring: a 60 deg pitch change takes
#: ~1.6 s of motion + ~0.5 s margin, and firing before it settles releases at
#: the wrong angle). In practice the opening REST + pre-tilt margin below
#: always clears this (the opening REST alone is >= `schedule.FLOOR_LIFT_S`
#: = 1.5 s), so the floor is a documented backstop, not what usually binds.
_BB_THROW_DELAY_FLOOR_S = 2.5

#: R4 reload: margin (s) added past BB's own reported `throw_delay_s +
#: predicted_tof_s` before `_on_tick` gives up waiting for the
#: `ThrowAnnouncement` and fails closed (`ABORTED_NO_ANNOUNCEMENT`, brief
#: step 1d). Covers scheduling/publish jitter on both ends of the round
#: trip — this node's own tick cadence (`1 / _TICK_HZ` = 0.025 s) is two
#: orders inside it, so 1.0 s is pure headroom, not a measured bound.
RELOAD_ANNOUNCE_TIMEOUT_S = 1.0

#: R4 reload C1 (2026-09-28, the 2026-09-27 22:37 sitting): how long
#: `_start_reload` waits for Ball Butler's OWN heartbeat to report ready
#: (IDLE, ball in hand, connected) before giving up. The sitting measured
#: `bb/reload`'s own `requestCheckBall()` -> CHECKING_BALL cycle at ~1.1 s
#: (22:47:28.84 -> 29.94); the old code asked to throw 5 ms after `bb/reload`
#: answered and got `THROW_REJECTED_BAD_STATE` on every attempt (the
#: firmware accepts a throw only from IDLE/TRACKING) -- this floor is
#: ~2.7x that measurement, not a guess.
RELOAD_BB_READY_TIMEOUT_S = 3.0

#: R4 reload, 2026-09-28 21:41 sitting: `bb/reload` is sent ONLY when Ball
#: Butler's own heartbeat says its hand is EMPTY (owner, 2026-09-28: the
#: firmware's RELOAD_CMD runs `requestCheckBall()`, a ~1.0-1.1 s CHECKING_BALL
#: cycle measured on every reload of both R4 sittings, and a ball already in
#: hand needs no check -- BB can feed as soon as its axes are in position).
#: When it IS sent, BB must physically fetch a ball, which no bag has ever
#: recorded (every 2026-09 reload found the ball already in hand), so this
#: wait is a ceiling, NOT a measurement -- it only lengthens how long the
#: platform rests level under the aim point, the safe place to wait.
RELOAD_BB_FETCH_TIMEOUT_S = 10.0

#: Columns two-feed chain (plan `columns-empty-cup-two-feed.md` P3, owner
#: decision O1, 2026-10-17): how long the chain gate (`_maybe_advance_chain`,
#: phase ``await_chain_gate``) waits after ball A's reload executor retires
#: cleanly for ball A to be SEATED, its DECAY REST to have ended, and Ball
#: Butler to be ready again (heartbeat fresh, connected, IDLE, ball in hand)
#: before the attempt ends (`_check_reload_timeout`). PROVISIONAL: the owner
#: says BB auto-refills in ~5-10 s after a throw, but no bag has measured it;
#: the first P3 sitting measures it (plan § 5 probe ii) -- raise this if the
#: max refill measured there exceeds 12 s. Not a test-pinned value yet.
COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S = 15.0

#: A Ball Butler heartbeat older than this is not evidence of BB's state (the
#: bridge publishes it at 10 Hz, measured 2026-09-28: 0.100 s median period),
#: so neither the "ball already in hand, skip bb/reload" decision nor the
#: "ready, fire" gate may read it.
_BB_HEARTBEAT_FRESH_S = 0.5

#: R4 reload C1: a fixed ceiling on Ball Butler's own predicted flight time,
#: for the `await_announcement` deadline `_fire_reload_throw` arms BEFORE
#: (not after, C2) the `bb/throw_at_target` round trip -- the real
#: `predicted_tof_s` is not known until that call returns, and the deadline
#: must already be armed before it is made. Every reload throw targets the
#: SAME catch cup from the SAME Ball Butler mount, so its ToF is bounded by
#: BB's own reachable-workspace geometry, not a per-call unknown -- test
#: fixtures and the 2026-09-27 sitting both measured ~0.7 s.
_RELOAD_TOF_CEILING_S = 1.5


@functools.lru_cache(maxsize=4)
def _request_fields(request_cls) -> frozenset:
    """The FEAT-74 P6 field names an ``InstallSegment.Request`` class carries,
    computed ONCE per class (keyed on the class object, so a test that swaps
    ``InstallSegment.Request`` for a type without the fields gets its own
    entry): a CATCH that carries a Tilt or a partial Banking asks, and every
    request asks for FEAT-77's ``release_acc_step`` (one cached probe)."""
    probe = request_cls()
    return frozenset(n for n in ('fixed_tilt_set', 'banking_scale_set',
                                 'release_acc_step', 'rest_frame_at_site',
                                 'rest_tail_s_set', 'lateral_lever_box',
                                 'require_margin')
                     if hasattr(probe, n))


def _honour_error(req, resp, terminal) -> Optional[str]:
    """FEAT-74 P6 version-skew guard (the ``CHECK_NOT_HONOURED`` shape): when
    ``req`` set ``fixed_tilt_set`` or ``banking_scale_set`` and ``resp`` is
    ACCEPTED, the reply must end with the values the emitter decoded
    (``segments.honoured_suffix``); ``None`` when it does or when neither flag
    was set, else the error text."""
    if (bool(getattr(req, 'rest_tail_s_set', False))
            and bool(resp.accepted)):
        # the joined exchange Throw's per-request SETTLE tail (2026-12-13):
        # an emitter built before the field would plan the global 0.30 s
        tail = sk_seg.tail_honoured_suffix(getattr(terminal, 'rest_tail_s',
                                                   req.rest_tail_s))
        if not str(resp.message).endswith(tail):
            return ('the emitter accepted a CATCH carrying a SETTLE tail but '
                    'did not confirm it (expected%s): a trajectory_node older '
                    'than jugglebot_interfaces may have planned it with the '
                    'default tail -- rebuild jugglebot_interfaces and '
                    'jugglebot and relaunch the whole stack' % (tail,))
    if (bool(getattr(req, 'lateral_lever_box', False))
            and bool(resp.accepted)):
        # I-EXCH-3: an emitter built before the field would plan the joined
        # Throw under the plain 300 m/s^3 box (a different plan from the
        # one checked)
        lever = sk_seg.lever_honoured_suffix()
        if lever not in str(resp.message):
            return ('the emitter accepted a CATCH carrying the release-lever '
                    'jerk box but did not confirm it (expected%s): a '
                    'trajectory_node older than jugglebot_interfaces may have '
                    'planned it without the box -- rebuild '
                    'jugglebot_interfaces and jugglebot and relaunch the '
                    'whole stack' % (lever,))
        # a carried release excludes fixed_tilt and a partial Banking
        # (CatchTerminal), so the P6 suffix below is never also due
    if not (bool(getattr(req, 'fixed_tilt_set', False))
            or bool(getattr(req, 'banking_scale_set', False))):
        return None
    if not bool(resp.accepted):
        return None
    want = sk_seg.honoured_suffix(getattr(terminal, 'fixed_tilt', None),
                                  getattr(terminal, 'banking_scale', 1.0))
    if str(resp.message).endswith(want):
        return None
    return ('the emitter accepted a CATCH carrying a Tilt / Banking scale but '
            'did not confirm it (expected%s): a trajectory_node older than '
            'jugglebot_interfaces may have planned it WITHOUT them -- rebuild '
            'jugglebot_interfaces and jugglebot and relaunch the whole stack'
            % (want,))


def _wire_tilt_out(tilt):
    """``segments.CatchTerminal.hold_tilt`` / ``CatchTerminal.receive_tilt``
    / ``RestTerminal.tilt`` -> ``(is_set, [rx, ry])`` for
    ``InstallSegment.Request.{hold,receive,rest}_tilt_set`` / ``*_tilt_rad``
    (R4 reload, Unit U3; the flag since the R4 audit, 2026-09-24;
    ``receive_tilt`` added R5, 2026-10-02 — see the 2026-10-02 sitting's
    logbook entry for the refusal this fixed): ``None`` -> ``(False, [nan,
    nan])`` — the FLAG is the "no tilt" answer (rosidl zero-initialises the
    array, and a REST's own ``(0.0, 0.0)`` is a real target), the NaN is
    belt and braces. See ``trajectory_node._wire_tilt``, the one decode
    point."""
    if tilt is None:
        return False, [float('nan'), float('nan')]
    return True, [float(tilt[0]), float(tilt[1])]


def _mocap_aim_point_mm(site: Site, z_mm: float, offset_mm,
                        frame: Optional[RobotFrame] = None, bias_mm=None):
    """The inverse of `SkillNode._on_balls`'s transform (R4 reload, brief
    step 1b; robot frame since 2026-10-19): a tracker LANDING is carried
    world -> robot frame and then has the measured Platform offset
    SUBTRACTED to reach the schedule frame, so an OUTGOING aim point —
    ``bb/throw_at_target``'s ``target_point_global_mm``, a WORLD point that
    Ball Butler resolves against its own (world) calibration — is built in
    the robot frame as ``site + offset - bias`` at height ``z_mm`` and then
    carried robot -> world with ``frame.to_world``.

    ``offset_mm`` is ``SkillNode._mocap_to_schedule_mm`` (``None`` before the
    first evaluable frame check — treated as ``(0, 0)``, the same fallback
    `_on_balls` uses). ``bias_mm`` is the columns feed's measured Ball Butler
    landing bias (`SkillNode._columns_feed_bb_bias_mm`, robot-frame xy by
    construction) — subtracted IN THE ROBOT FRAME, before ``to_world``: a
    translation commutes with the transform only when R is the identity.
    ``frame`` ``None`` is the identity (exact: the input comes back bit for
    bit)."""
    dx, dy = (0.0, 0.0) if offset_mm is None else (float(offset_mm[0]),
                                                    float(offset_mm[1]))
    x = float(site.cup_mm[0]) + dx
    y = float(site.cup_mm[1]) + dy
    if bias_mm is not None:
        x -= float(bias_mm[0])
        y -= float(bias_mm[1])
    if frame is None or frame.is_identity():
        return (x, y, float(z_mm))
    w = frame.to_world((x, y, float(z_mm)))
    return (float(w[0]), float(w[1]), float(w[2]))


def _columns_feed_aim_site(feed_site: Site, a_site: Site,
                           offset_mm: float) -> Site:
    """R5 sitting 2 (2026-10-02, owner's collision fix): a `Site` at
    ``feed_site``'s xy, walked ``offset_mm`` TOWARD ``a_site`` — Ball
    Butler's real aim point, not the nominal feed site, so the feed catch
    clears the swapped layout's undisplaced cliff (`_run_columns`'s own
    docstring: the undisplaced catch refuses LIMIT_ACC at 101 %, 20-30 mm
    toward A clears it with margin). Keeps ``feed_site``'s own NAME: the
    box lookup and the OUTCOME lines stay keyed to the feed SITE (P1 by
    default) -- only the point Ball Butler is asked to throw at moves.
    ``offset_mm <= 0`` returns ``feed_site`` itself unchanged."""
    if offset_mm <= 0.0:
        return feed_site
    delta_xy = (np.asarray(a_site.cup_mm[:2], dtype=float)
               - np.asarray(feed_site.cup_mm[:2], dtype=float))
    norm = float(np.linalg.norm(delta_xy))
    unit_xy = delta_xy / norm if norm > 1e-9 else np.zeros(2)
    xy = np.asarray(feed_site.cup_mm[:2], dtype=float) + offset_mm * unit_xy
    return Site(feed_site.name,
               np.array([xy[0], xy[1], float(feed_site.cup_mm[2])]))


#: Cup-keyed accept rule (plan `columns-empty-cup-two-feed.md` D3, 2026-10-17):
#: (pattern, debounced cup evidence) -> decision. UNKNOWN is
#: `REJECTED_BALL_UNKNOWN` for EVERY pattern (handled before the lookup). The
#: operator no longer forces "reload first": the cup decides.
RELOAD_FIRST = 'reload_first'
THROW_FIRST = 'throw_first'
#: PWAY-11 P2 (`human_catch`): the Attempt opens by WAITING for a human Throw
#: to Catch -- an EMPTY cup, no Ball Butler Feed (so NOT `RELOAD_FIRST`, which
#: would mark the Attempt fed and ask Ball Butler).
CATCH_FIRST = 'catch_first'
_E = ball_possession.EVIDENCE_EMPTY
_S = ball_possession.EVIDENCE_SEATED
_CUP_RULE = {
    'self_toss': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    'hop': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    'columns_1ball': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # EMPTY: the two-feed chain (P3) -- BB feeds A as a catch-only reload,
    # then B (`_run_columns`, `_maybe_advance_chain`).
    'columns': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # JP-10: the same two-feed entry as `columns` on the turned Site pair.
    'columns_turned': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # High-low Columns (JP-9): Columns' own entry, both cup states.
    'columns_highlow': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # JP-14 Centre and orbit: Columns' own entry (Ball 1 held or reloaded at
    # the Feed Site O1, hopped to the centre; Ball 2 fed at O1).
    'centre_orbit': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # JP-11 rotating Columns: Columns' own fed entry (Holding start at P1, Ball 2
    # fed at P1), both cup states.
    'columns_rotating': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    # A is phantom, B is BB-fed: needs an EMPTY cup.
    'columns_1ball_fed': {_E: RELOAD_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
    # The one-ball oval (plan two-ball-oval § 2.8): the entry is the ordinary
    # reload -> decay rest -> launch, so the rows are hop's and
    # columns_1ball_fed's.
    'oval_1ball': {_E: RELOAD_FIRST, _S: THROW_FIRST},
    'oval_1ball_fed': {_E: RELOAD_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
    # JP-5 polygon walk: ONE ball fed by Ball Butler at P1, so the oval_1ball_fed
    # rows (EMPTY cup -> reload first; a seated ball refused).
    'polygon_walk': {_E: RELOAD_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
    'reload': {_E: RELOAD_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
    'magazine': {_E: ex.REJECTED_NO_BALL, _S: THROW_FIRST},
    # PWAY-11 P2: Catch a human Throw, so the cup must start EMPTY.
    'human_catch': {_E: CATCH_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
    # PWAY-11 P4: Catch a human Throw, then Throw it back: the same entry.
    'human_exchange': {_E: CATCH_FIRST, _S: ex.REJECTED_BALL_IN_HAND},
}

#: The labels one `human_catch` Attempt serves (ctx ``kind`` 'human_catch'
#: for both; ``ctx.label`` says which). ``human_exchange`` (PWAY-11 P4,
#: I-EXCH-1) is ``human_catch`` plus rule H: after a CAUGHT verdict and
#: ``dwell_s`` of debounced SEATED the Ball is thrown back to the Partner
#: point with the stand-still MAGAZINE shape (`_hx_install`).
_HC_LABELS = ('human_catch', 'human_exchange')


def _binding_of(message) -> str:
    """The limiting-quantity text of a refused check reply (BUG-170), lifted
    from the ``[binding: ...]`` suffix `check_segment` appends; ``''`` when
    the reply carries none."""
    text = str(message)
    i = text.find(adm.BINDING_TAG)
    if i < 0:
        return ''
    return 'binding ' + text[i + len(adm.BINDING_TAG):].rstrip().rstrip(']')


def accept_cup_decision(pattern: str, evidence: str) -> Tuple[Optional[str], bool]:
    """``(refusal_code, reload)`` for a goal-ACCEPT given the debounced cup
    ``evidence`` (`SkillNode._accept_cup_decision` supplies it).
    ``refusal_code`` is an ``ex.REJECTED_*`` code or ``None`` to pass;
    ``reload`` is True when the attempt OPENS with the Ball Butler reload catch
    (decision RELOAD_FIRST), False for THROW_FIRST (and for any refusal).
    UNKNOWN evidence refuses every pattern with `REJECTED_BALL_UNKNOWN`."""
    if evidence == ball_possession.EVIDENCE_UNKNOWN:
        return ex.REJECTED_BALL_UNKNOWN, False
    decision = _CUP_RULE[pattern][evidence]
    if decision == RELOAD_FIRST:
        return None, True
    if decision in (THROW_FIRST, CATCH_FIRST):
        return None, False
    return decision, False


#: The `human_catch` node parameters (``human_catch_<name>``): every one an
#: owner decision of `HumanCatchPolicy`, defaulting to the policy's own
#: keyword default (ONE source; config/ carries none of them). Read at goal
#: accept only.
_HC_HOLDING_LOG_S = 5.0     # HOLDING visibility cadence (no timeout)
#: The in-place re-seat after a TILT_PIN refusal waits this long past the
#: refused lob's predicted landing (2026-12-06): the Platform never moves
#: under a Ball still arriving or bouncing off the Cup.
_HC_RESEAT_AFTER_LAND_S = 0.5
_HC_PARAM_NAMES = ('first_lead_s', 'plan_lead_s', 'max_fit_age_s',
                   'assoc_radius_mm', 'reaim_authority_mm', 'resend_max',
                   'mean_n', 'wait_radius_mm', 'wait_deadband_mm', 'clear_s',
                   'return_s', 'nominal_apex_m', 'edge_aim_mm',
                   'landing_drag_k', 'reaim_min_lead_s',
                   'max_reaims_per_throw',
                   # FEAT-74 P6 (owner D1, decision 4, 2026-12-01): the held
                   # Tilt and the fixed Banking scale, read when a goal
                   # starts; the policy validates them. The Banking LADDER
                   # (`banking_ladder`) is deliberately NOT a parameter: it
                   # stays sim only.
                   'tilt_deg', 'tilt_az_deg', 'banking_scale',
                   # IDEA-34 (2026-12-10): the adaptive held Tilt (I-LEVEL-5),
                   # default False = the constant held Tilt or Level above.
                   'adaptive_tilt', 'adaptive_prior_n',
                   'adaptive_max_step_deg', 'adaptive_deadband_deg',
                   # BUG-207 (2026-12-10): a tilted CATCH rests on the Cup
                   # axis line through its touch-down (I-LEVEL-6), default
                   # True since 2026-12-11 (owner; flown 2026-12-11); False =
                   # the Landing-xy rest, bit for bit. Inert while Level.
                   'axis_rest')
_HC_DEFAULTS = {name: p.default for name, p in
                inspect.signature(hcp.HumanCatchPolicy).parameters.items()}
#: The `human_exchange` node parameters (``human_exchange_<name>``), each
#: defaulting to `exchange.ExchangeConfig` / `ExchangeBounds` (ONE source):
#: (name, default); `_hx_config` maps them onto the config. Read at goal
#: accept only.
_HX_CFG = xc.ExchangeConfig()
_HX_PARAMS = (
    ('point_x_mm', float(_HX_CFG.point_xy_mm[0])),
    ('point_y_mm', float(_HX_CFG.point_xy_mm[1])),
    ('point_z_mm', float(_HX_CFG.point_z_mm)),
    ('mean_n', int(_HX_CFG.mean_n)),
    ('apex_m', float(_HX_CFG.apex_m)),
    ('dwell_s', float(_HX_CFG.dwell_s)),
    ('release_lead_s', float(_HX_CFG.release_lead_s)),
    ('point_min_mm', float(_HX_CFG.bounds.point_min_mm)),
    ('point_max_mm', float(_HX_CFG.bounds.point_max_mm)),
    ('keepout_mm', float(_HX_CFG.bounds.keepout_mm)),
    ('point_z_min_mm', float(_HX_CFG.bounds.point_z_min_mm)),
    ('point_z_max_mm', float(_HX_CFG.bounds.point_z_max_mm)),
    ('apex_max_m', float(_HX_CFG.bounds.apex_max_m)),
    # I-HX-OWN-1 (2026-12-12): the identity rule's margin and floor, and the
    # OWN_THROW time window kept as a backstop behind it
    ('own_origin_margin_mm', float(_HX_CFG.own_origin_margin_mm)),
    ('own_floor_z_mm', float(_HX_CFG.own_floor_z_mm)),
    ('own_throw_window', bool(_HX_CFG.own_throw_window)),
    # I-EXCH-2 (2026-12-13): the joined Throw, default OFF (the flown
    # MAGAZINE path), its Dwell and its per-request SETTLE tail
    ('joined', bool(_HX_CFG.joined)),
    ('joined_dwell_s', float(_HX_CFG.joined_dwell_s)),
    ('joined_rest_tail_s', float(_HX_CFG.joined_rest_tail_s)),
    # 3B2H chained exchange (2026-12-14, study 3b2h-study.md), default OFF;
    # the plan instant as the plain Splice's offset after the release and
    # the shortest lead a chained Catch is claimed at (2026-12-15)
    ('chained', bool(_HX_CFG.chained)),
    ('chain_delta_min_s', float(_HX_CFG.chain_delta_min_s)),
    ('chain_delta_max_s', float(_HX_CFG.chain_delta_max_s)),
    ('chain_splice_after_release_s',
     float(_HX_CFG.chain_splice_after_release_s)),
    ('chain_max_splice_to_catch_s',
     float(_HX_CFG.chain_max_splice_to_catch_s)),
    ('chain_min_plan_lead_s', float(_HX_CFG.chain_min_plan_lead_s)),
    # lateral separation of the Throw back and the next lob (default 0)
    ('release_lateral_mm', float(_HX_CFG.release_lateral_mm)),
    ('aim_lateral_mm', float(_HX_CFG.aim_lateral_mm)),
)


def _stamp_or_nan(stamp) -> float:
    """A ``builtin_interfaces/Time`` as seconds; NaN for an unset (zero)
    stamp (I-HX-OWN-1: an unknown first sample, never a floor start)."""
    t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    return t if t > 0.0 else float('nan')


def _hx_new_tally() -> SimpleNamespace:
    """A goal's `human_exchange` tally: Throws back installed, each one's
    measured miss at the Partner point (``(dx, dy)`` mm, None = the Tracker did
    not see the flight), and why a Ball was not thrown back (reason -> count)."""
    return SimpleNamespace(thrown=0, clamped=0, misses=[],
                           not_thrown=collections.Counter(),
                           own=collections.Counter(),
                           # I-EXCH-2 (joined mode only): joined Segments
                           # installed; of them caught and thrown, missed
                           # (the Hand stroked empty) and not confirmed by
                           # the cup history; lobs that fell back to the
                           # flown path, by reason code
                           joined=0, joined_caught=0, empty_strokes=0,
                           joined_unconfirmed=0,
                           joined_fallbacks=collections.Counter(),
                           # I-EXCH-5 (chained mode only): the policy (its
                           # `chained_planned` / `chain_declines`) and the
                           # chained Catches the planner refused with
                           # nothing moved, by code
                           policy=None, chain_refused=collections.Counter())


#: The Throw back's record has ended this long before the RETURN REST is
#: compiled or WAITING begins: the next REST or CATCH then plans from a FRESH
#: origin (a Segment spliced onto a MAGAZINE is refused, MAGAZINE_NEEDS_REST).
#: Until 2026-12-12 the ~50 ms early release mapping (`_hx_install`) ate this
#: margin: the Throw back ended at about the record's true end.
_HX_END_MARGIN_S = REST_FRESH_MARGIN_S
#: The Throw back's release-to-record-end when the reply carries no length
#: (an install reply always does; a guard for a stale interface build).
_HX_END_FALLBACK_S = 1.5
#: The miss is scored this long after the Ball crosses the Partner point's z
#: (the `magazine` Pattern's own tail, `_run_magazine`).
_HX_MISS_TAIL_S = 0.3
#: The Hand counts as at REST for skipping the RETURN REST after a Throw back
#: (`_hx_ready_at_w`) within this of `sites.REST_HAND_REV`: the firmware's
#: lane-resume tolerance ``SCHED_RESUME_TOL_POS_HAND_REV`` (0.05 rev, see
#: `_opening_rest_period`), the bound a fresh install from a held Hand must
#: meet anyway. Measured 2026-12-12: 0.048 rev at the record end, 0.013 rev
#: from REST.
_HX_READY_HAND_TOL_REV = 0.05
#: The code a `human_catch` Attempt ends with when its RETURNING REST cannot
#: be compiled or sized mid-Attempt (nothing new is sent; the platform rests
#: where the last Segment left it).
HC_RETURN_UNSCHEDULABLE = 'REJECTED_HUMAN_CATCH_UNSCHEDULABLE'
#: The learned Landing correction's limits (I-LEARN-3, owner 2026-12-06),
#: each a ``human_catch_learn_<name>`` parameter defaulting to
#: `human_catch_learner.LawConfig` (ONE source). Used only while
#: ``human_catch_learned_landing`` is true (default true since 2026-12-10). Read at goal
#: accept only. Rows are recorded (Unit 2) while ``human_catch_learn_record``
#: is true (default true: passive, moves nothing).
#: ``human_catch_learn_ridge`` (2) is the prior toward zero on both law
#: coefficients: on the 2026-12 rows it weighs as much as about 7 learned
#: Throws on c2 and 25 on c3, not "2 Throws" (`LawConfig`'s docstring).
_HC_LEARN_NAMES = ('cap_mm', 'min_throws', 'ridge', 'heading_bw_deg',
                   'truth_max_extrap_ms', 'row_gate_mm')
#: FEAT-74 P6: an accepted CATCH reply that does not confirm the Tilt / Banking
#: scale the request carried (a trajectory_node older than the interface).
TILT_NOT_HONOURED = 'TILT_NOT_HONOURED'
#: a per-Throw plan that raised (not a refusal): ends the Attempt (rule E).
HC_PLAN_ERROR = 'HUMAN_CATCH_PLAN_ERROR'
#: A Throw back whose install raised (a defect, never a refusal the planner
#: named): outside rule H's hold list, so the Attempt ends, Ball held.
HX_INSTALL_ERROR = 'HUMAN_EXCHANGE_INSTALL_ERROR'
#: The Throw-back install outcomes after which the node does not know whether
#: the MAGAZINE is streaming (audit 2026-12-12): no answer in time (the
#: request may be accepted late), the service not found (decided by a graph
#: query, not by the server), and an exception anywhere in the install (it
#: may have raised after the request was sent).  Each arms the requested
#: release as the pending event, the same one an accepted install sets, so
#: the end path's `_maybe_hold_pending_event` stops a release still ahead.
_HX_UNKNOWN_INSTALL_CODES = frozenset(('SERVICE_TIMEOUT', 'SERVICE_UNAVAILABLE',
                                       HX_INSTALL_ERROR))


@dataclasses.dataclass(frozen=True)
class FrameCheckResult:
    """The session-start mocap-Platform-vs-commanded-position offset (plan
    `cup-contact-contract.md` § 1) — the pure half of `SkillNode._frame_check`.

    ``evaluable=False`` means the check itself could not run; ``detail``
    names which input, and ``offset_mm``/``dx_mm``/``dy_mm`` are 0.0 and MUST
    NOT be read as "no offset", only as "unknown" — the caller treats
    cannot-evaluate as a refusal exactly like over-limit, never as a silent
    pass (fail-closed, plan § 1). ``evaluable=True`` means the three offset
    fields are real measurements and ``within_limit`` says whether
    ``offset_mm`` is at or under `_FRAME_CHECK_LIMIT_MM`. ``detail`` is
    always one complete, loggable sentence either way — the node logs it on
    every check, refusal or not (plan § 1: "always log the offset").
    ``plat_spread_mm`` is the Platform body's bounding-box diagonal inside
    the window (0.0 when not evaluable) — the stability the subtraction in
    `SkillNode._on_balls` rests on."""
    evaluable: bool
    within_limit: bool
    offset_mm: float
    dx_mm: float
    dy_mm: float
    detail: str
    plat_spread_mm: float = 0.0


def _frame_offset_check(platform_samples, commanded_samples, now, *,
                        window_s: float = _FRAME_CHECK_WINDOW_S,
                        limit_mm: float = _FRAME_CHECK_LIMIT_MM,
                        rest_tol_mm: float = _FRAME_CHECK_REST_TOL_MM,
                        min_samples: int = _FRAME_CHECK_MIN_SAMPLES,
                        plat_spread_tol_mm: float = _FRAME_CHECK_PLAT_SPREAD_MM
                        ) -> FrameCheckResult:
    """Pure: the mocap-Platform-vs-commanded xy offset over the last
    ``window_s`` (plan `cup-contact-contract.md` § 1; see the frame/units
    note on `_FRAME_CHECK_WINDOW_S` above this module's `SkillNode` class —
    x/y subtract directly, no transform).

    ``platform_samples`` / ``commanded_samples``: iterables of
    ``(mono_s, x_mm, y_mm)``, any order, on the SAME monotonic clock as
    ``now`` (`SkillNode._frame_clock`, `time.perf_counter()` in production
    — keeping them on one clock is the caller's job, not this function's).
    No ROS, no node state:
    `SkillNode._frame_check` is the only caller and owns the two buffers this
    reads.

    Refuses to evaluate (``evaluable=False``) rather than guess, on any of:
    no Platform sample ever seen; the freshest Platform sample older than
    ``window_s`` (the mocap graph, or that body specifically, went stale);
    fewer than ``min_samples`` Platform samples inside the window; no
    commanded-position sample ever seen or the freshest one older than
    ``window_s``; or the commanded position's bounding-box diagonal inside
    the window exceeding ``rest_tol_mm`` (the platform was still moving, so
    an "offset" measured against it is not the session-start number the
    contract means); or the Platform body's own bounding-box diagonal
    exceeding ``plat_spread_tol_mm`` (a body that moves or flickers inside
    the window cannot be subtracted from every landing — 2026-09-23)."""
    platform_samples = list(platform_samples)
    commanded_samples = list(commanded_samples)

    if not platform_samples:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'no mocap Platform body sample has ever been seen (check '
            '/rigid_body_poses carries a body named "Platform")')
    newest_plat_age_s = now - max(t for t, _, _ in platform_samples)
    if newest_plat_age_s > window_s:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'the mocap Platform body sample is stale (%.2f s old, window '
            '%.1f s)' % (newest_plat_age_s, window_s))
    plat_in_win = [(t, x, y) for t, x, y in platform_samples
                  if (now - t) <= window_s]
    if len(plat_in_win) < min_samples:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'only %d mocap Platform samples in the %.1f s window (need >= '
            '%d)' % (len(plat_in_win), window_s, min_samples))

    if not commanded_samples:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'no trajectory/commanded_position sample has ever been seen')
    newest_cmd_age_s = now - max(t for t, _, _ in commanded_samples)
    if newest_cmd_age_s > window_s:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'trajectory/commanded_position is stale (%.2f s old, window '
            '%.1f s)' % (newest_cmd_age_s, window_s))
    cmd_in_win = [(t, x, y) for t, x, y in commanded_samples
                 if (now - t) <= window_s]

    cmd_xs = [x for _, x, _ in cmd_in_win]
    cmd_ys = [y for _, _, y in cmd_in_win]
    cmd_spread_mm = math.hypot(max(cmd_xs) - min(cmd_xs),
                               max(cmd_ys) - min(cmd_ys))
    if cmd_spread_mm > rest_tol_mm:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'the commanded position moved %.2f mm inside the %.1f s window '
            '(limit %.1f mm) — not at rest' % (cmd_spread_mm, window_s,
                                               rest_tol_mm))

    plat_xs = [x for _, x, _ in plat_in_win]
    plat_ys = [y for _, _, y in plat_in_win]
    plat_spread_mm = math.hypot(max(plat_xs) - min(plat_xs),
                                max(plat_ys) - min(plat_ys))
    if plat_spread_mm > plat_spread_tol_mm:
        return FrameCheckResult(
            False, False, 0.0, 0.0, 0.0,
            'the mocap Platform body moved %.2f mm inside the %.1f s window '
            '(limit %.1f mm) — not a stable session-start offset (platform '
            'still moving, or the body is mis-tracked)'
            % (plat_spread_mm, window_s, plat_spread_tol_mm), plat_spread_mm)

    plat_x = sum(plat_xs) / len(plat_xs)
    plat_y = sum(plat_ys) / len(plat_ys)
    cmd_x = sum(cmd_xs) / len(cmd_xs)
    cmd_y = sum(cmd_ys) / len(cmd_ys)
    dx_mm = plat_x - cmd_x
    dy_mm = plat_y - cmd_y
    offset_mm = math.hypot(dx_mm, dy_mm)
    detail = ('mocap Platform is %+.1f mm (x %+.1f, y %+.1f) from the '
              'commanded position over %.1f s, body spread %.2f mm '
              '(limit %.1f mm)'
              % (offset_mm, dx_mm, dy_mm, window_s, plat_spread_mm, limit_mm))
    return FrameCheckResult(True, offset_mm <= limit_mm, offset_mm, dx_mm,
                            dy_mm, detail, plat_spread_mm)


@dataclasses.dataclass(frozen=True)
class PlatformAttitude:
    """The mocap Platform body's attitude in the robot frame, REPORT ONLY.

    Added 2026-11-08 (owner, after the 2026-11-07 Sitting): a re-seat after a
    Leg left its base joint put the Platform about 14 mm and 2.7 deg off, and
    the position-only frame check passed it; the tilt caused four hop misses.
    This is never compared with the commanded attitude (``commanded_position``
    carries no orientation) and refuses nothing: the useful number is the
    change since the previous check of the same launch."""
    tilt_deg: float     # angle between the body's z axis and the robot frame's z
    about_x_deg: float  # tilt components (small-angle, from the body z axis)
    about_y_deg: float
    yaw_deg: float      # heading of the body's x axis about the robot frame's z
    samples: int


def _platform_attitude(quat_samples, now, robot_to_world_R=None, *,
                       window_s: float = _FRAME_CHECK_WINDOW_S,
                       min_samples: int = _FRAME_CHECK_MIN_SAMPLES):
    """Pure: the mean Platform body attitude over the last ``window_s``.

    ``quat_samples``: iterables of ``(mono_s, qx, qy, qz, qw)`` (the body's
    orientation in the world, ROS order), on the same clock as ``now``.
    ``robot_to_world_R``: the attempt's snapshot rotation (``None`` =
    identity). Returns a `PlatformAttitude`, or ``None`` when fewer than
    ``min_samples`` finite samples lie in the window."""
    q = np.array([s[1:5] for s in quat_samples if (now - s[0]) <= window_s],
                 dtype=float).reshape(-1, 4)
    q = q[np.all(np.isfinite(q), axis=1)]
    if len(q) < min_samples:
        return None
    q = q * np.sign(q @ q[0])[:, None]        # one hemisphere before averaging
    x, y, z, w = q.mean(axis=0) / np.linalg.norm(q.mean(axis=0))
    body_to_world = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    R = (body_to_world if robot_to_world_R is None
         else np.asarray(robot_to_world_R, dtype=float).T @ body_to_world)
    zx, zy, zz = R[:, 2]
    return PlatformAttitude(
        tilt_deg=math.degrees(math.acos(max(-1.0, min(1.0, zz)))),
        about_x_deg=math.degrees(math.atan2(-zy, zz)),
        about_y_deg=math.degrees(math.atan2(zx, zz)),
        yaw_deg=math.degrees(math.atan2(R[1, 0], R[0, 0])),
        samples=int(len(q)))


def _attitude_line(att, previous=None) -> str:
    """The report-only log sentence for a `PlatformAttitude` (``None`` = not
    measurable), with the change since ``previous`` when there is one."""
    if att is None:
        return ('Platform attitude: not measurable (too few mocap Platform '
                'orientation samples in the window); report only')
    line = ('Platform attitude (mocap body, robot frame, report only): tilt '
            '%.2f deg (about x %+.2f, about y %+.2f), yaw %+.2f deg'
            % (att.tilt_deg, att.about_x_deg, att.about_y_deg, att.yaw_deg))
    if previous is None:
        return line + '; first check this launch'
    return line + ('; since the previous check this launch: about x %+.2f, '
                   'about y %+.2f, yaw %+.2f deg'
                   % (att.about_x_deg - previous.about_x_deg,
                      att.about_y_deg - previous.about_y_deg,
                      att.yaw_deg - previous.yaw_deg))


#: Guards the check-and-build of a goal's Learner (``SkillNode._make_learner``):
#: goal-start sites and the announcement / feed callbacks run on different
#: threads of the MultiThreadedExecutor.
_LEARNER_LOCK = threading.Lock()


class SkillNode(Node):
    """Schedule-driven skill dispatch shell (plan § 2.4).

    Dwell is NOT a node parameter (plan `online-admissibility` § 2.6, design
    D-P4-6): it is a property of the Pattern. A goal's ``dwell_s == 0`` means
    the Pattern's default dwell (:func:`_pattern_default_dwell_s`), and a
    ``skills/nominate`` request may carry ``dwell_s=``. The ``dwell_s``
    parameter was retired, so ``ros2 param set /skill_node dwell_s ...`` now
    fails as an undeclared parameter -- the intended by-name refusal.
    """

    def __init__(self, robot_name: str = _DEFAULT_PLANT_ID):
        super().__init__('skill_node')
        # RECORD EVERYTHING, SHOW LITTLE (operator console phase 2). Every
        # per-dispatch detail line -- the executor's tick lines (dispatches,
        # splices, catch aims, re-aim decisions, OUTCOME rows), memory rows,
        # announcements -- is logged at DEBUG, and this logger is set to
        # DEBUG so each still reaches launch.log, the per-process log file
        # and /rosout in the bag. The launch console keeps DEBUG off the
        # screen, where an attempt reads as one start line, one line per
        # throw and one end line (motion/skills/report.py). Foxy has no
        # per-logger --log-level, hence here.
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        self._robot_name = robot_name
        self._balls = {}  # ball_id (int) -> Landing, the tracker `SkillExecutor` reads
        # The latest `/balls` message's raw ball records (id/status/destination/
        # tracking), for ball-identity correlation (`_advance_correlation`) —
        # `_balls` above is the LANDING projection `latch_announced_ball` cannot
        # use (it needs `status`/`destination`/`tracking`, not just a landing).
        self._raw_balls = []
        # SCHEDULE ball_id -> a tuple of `ball_possession.FlightLatch`, ONE
        # PER ANNOUNCED RELEASE (never one per ball — see `_maybe_announce`).
        # `/balls` ids are the TRACKER's own; the schedule/executor speak in
        # schedule ball ids, and this is the one translation. Advanced by
        # `_advance_correlation`, read by `_tracker` through
        # `ball_possession.flight_in_progress`.
        self._correlation = {}
        # SCHEDULE ball_id -> the absolute wall-clock instant of the last
        # release announced for it — `_maybe_announce`'s de-duplication key
        # for a CATCH re-send (see that method's docstring).
        self._announced_release_s = {}
        self._announced_jx_site = {}
        self._announced_jx_latch = {}
        # The hand's live possession evidence (ball_possession.EVIDENCE_*) —
        # the R3 ladder's `ball_evidence` field (item 6) AND outcome capture's
        # `observer` read (`_ball_evidence`), one value, one writer
        # (`_on_hand_telemetry`).
        self._possession_evidence = ball_possession.EVIDENCE_UNKNOWN
        # Debounced twin for the ladder's SEATED precondition (see _on_hand_telemetry).
        self._possession_evidence_stable = ball_possession.EVIDENCE_UNKNOWN
        # BUG-168: the cup evidence the goal-ACCEPT decision was made on
        # (None before any goal); `_cup_changed_refusal` re-reads it against
        # the live cup just before the first Ball Butler Feed request.
        self._accept_cup_evidence = None
        # The MISSED_CATCH evidence rule's own history (R5 sitting 4,
        # 2026-10-04 evening, `report_a1.md` Q3/brief item 3): a bounded
        # ring of `(wall arrival time, valid, raw, held)`, one entry per
        # `_on_hand_telemetry` callback, read by `_seat_window`. 2 s of
        # history at this topic's rate (bounded by `maxlen`, same
        # no-growth-once-full contract as `_platform_mocap_xyz` below) is
        # comfortably past the widest MISSED_CATCH window this plan arc
        # uses (L + 0.50 s).
        self._hand_telemetry_hist = collections.deque(maxlen=400)
        # The deque is appended on `_sub_cbgroup`'s thread and iterated on
        # `_on_tick`'s (MultiThreadedExecutor): CPython raises
        # 'deque mutated during iteration' on that race, so both sides
        # take this lock (audit, 2026-10-04).
        self._hand_hist_lock = threading.Lock()
        self._executor = None  # a live SkillExecutor, or None between attempts
        # I-EXCH-5 (3B2H chained mode only): the streaming Ball B's joined
        # executor once the next lob's executor became the single writer --
        # a verdict-only observer whose installer is a `_SetAsideInstaller`.
        # Always None with `human_exchange_chained` off.
        self._jx_aside = None
        # The last ACCEPTED install's future event (a THROW's release, or a
        # CATCH-with-throw's carried release) on the schedule's own wall
        # clock -- 0.0 when the streaming plan carries none (a plain CATCH,
        # a REST). Updated on every ACCEPTED install (`_installer`), read
        # and cleared by `_maybe_hold_pending_event` (Unit A, R3 first
        # sitting, 2026-09-13, L1): an ended attempt does not stop a
        # streaming release just because it ended -- every segment is
        # rest-terminal, not event-free.
        self._pending_event_mono = 0.0
        # I-EXCH-5 (chained mode only, else always 0.0): a LATER future event
        # behind `_pending_event_mono` (the chained Catch's carried release
        # while the streaming Ball's release is still ahead), `_chained_installer`
        self._pending_event_next_mono = 0.0
        # perf_counter of the last ACCEPTED install (`_installer`): the
        # reference `_observations` judges `plan_superseded` against.
        self._last_install_mono = 0.0
        # Guards `_pending_event_mono`'s check-and-clear only (never the hold
        # round trip): `_stop_attempt` calls `_maybe_hold_pending_event` OUTSIDE
        # `_tick_lock` while `_on_tick` may be inside it on another thread.
        self._pending_lock = threading.Lock()
        # Guards `_correlation`'s read-modify-write. `_on_balls` (the
        # subscription group) and `_maybe_announce` (the tick, via
        # `_installer`) both rebind the latch queue and run on DIFFERENT
        # callback groups, so a concurrent announce could otherwise lose its
        # own latch — and a lost latch means the next flight is never
        # correlated at all. `_tracker` only reads the tuple and needs no lock.
        self._correlation_lock = threading.Lock()
        # The latest `trajectory/status`, for the self-toss/hop Juggle goal's
        # limits check (`_run_one_ball`) and the R3 ladder's
        # `levelled`/`in_trajectory_mode` fields (`_observations`, item 6).
        self._traj_status = TrajectoryStatus()
        # Perf-clock arrival stamps for the R3 ladder's freshness checks (item
        # 6) — one stamp per cached message, same monotonic domain
        # (`time.perf_counter()`) `reload_coordinator_node` uses for the
        # identical purpose (that module's `_*_mono` caches).
        self._traj_status_mono = 0.0
        self._mocap_mono = 0.0
        # the ONLY clock the ladder's mocap and trajectory-status freshness
        # reads: the stamps in `_on_traj_status` / `_on_mocap`, the
        # `_last_install_mono` stamp `plan_superseded` compares against, and
        # the ``now`` `_observations` judges all three with. Injectable, like
        # `_hand_clock` / `_frame_clock` / `_commanded_clock`, so a test
        # fixture can freeze it: a loaded test run must not be able to age a
        # fixture's status past `_TRAJ_STATUS_STALE_S` across a
        # `_start_pattern` (load flake 2026-11-04, BUG-65). One clock for all
        # three, so `plan_superseded`'s status-vs-install comparison stays in
        # one domain. Production: `time.perf_counter`, unchanged.
        self._obs_clock = time.perf_counter
        self._hand_telemetry_mono = 0.0
        # the ONLY clock the hand-telemetry freshness family reads (stamp in
        # `_on_hand_telemetry`, the ladder's `hand_fresh`, the accept-time cup
        # check) -- injectable so a test fixture can freeze it; a loaded test
        # run must not be able to age a fixture's sample past
        # `_HAND_STATE_STALE_S` (load flake 2026-10-15,
        # test_skill_node_resend_param).
        self._hand_clock = time.perf_counter
        self._hand_pos_meas = 0.0
        self._hand_pos_cmd = 0.0
        # `trajectory/commanded_position` — the pre-level move's own xy/z
        # (item 7; `_prelevel`), restated from
        # `reload_coordinator_node._on_commanded_position` /
        # `_live_commanded_position`'s cache-plus-freshness shape.
        self._commanded_pos_mm = None
        self._commanded_pos_mono = 0.0
        # the ONLY clock the commanded-position freshness reads (the stamp in
        # `_on_commanded_position` and the ``now`` `_prelevel` and the
        # magazine start hand `_live_commanded_position`) -- injectable, like
        # `_hand_clock` / `_frame_clock`, so a test fixture can freeze it: a
        # loaded test run must not be able to age a fixture's sample past
        # `_TRAJ_STATUS_STALE_S` (load flake 2026-11-02, BUG-53).
        # Production: `time.perf_counter`, unchanged.
        self._commanded_clock = time.perf_counter
        # Session-start mocap-vs-commanded frame check (`_frame_check`, plan
        # `cup-contact-contract.md` § 1): bounded, time-stamped
        # ``(mono_s, x_mm, y_mm, z_world_mm)`` of the mocap `Platform` body
        # (a WORLD point: z has `mocap_interface`'s platform shift added back,
        # so the frame check can carry it world -> robot frame, 2026-10-19)
        # and ``(mono_s, x_mm, y_mm)`` of the commanded position (robot
        # frame), fed by `_on_mocap` / `_on_commanded_position`
        # respectively. `maxlen` bounds worst-case memory — no allocation
        # growth once full (`collections.deque`'s own contract) — sized well
        # above each topic's nominal rate over `_FRAME_CHECK_WINDOW_S`:
        # `rigid_body_poses` at `hw.TRACKING_MOCAP_DT_S` (200 Hz) and
        # `commanded_position` on the 5 Hz status timer.
        self._platform_mocap_xyz = collections.deque(maxlen=400)
        # The same body's orientation, for the report-only attitude line
        # (`_platform_attitude`, 2026-11-08); kept apart so the xyz tuples the
        # offset check and its tests read keep their shape.
        self._platform_mocap_quat = collections.deque(maxlen=400)
        self._platform_attitude_prev = None
        self._commanded_xy_hist = collections.deque(maxlen=40)
        # the ONLY clock the frame-check family reads (both buffers' stamps
        # in `_on_mocap` / `_on_commanded_position`, and the check's ``now``
        # in `_frame_check`) -- injectable, like `_hand_clock`, so a test
        # fixture can freeze it: a loaded test run must not be able to age a
        # fixture's frame samples past `_FRAME_CHECK_WINDOW_S` (load flake
        # 2026-10-26, BUG-14). Production: `time.perf_counter`, unchanged.
        self._frame_clock = time.perf_counter
        # The measured mocap-to-schedule offset ``(dx_mm, dy_mm)`` the last
        # evaluable frame check produced (`_frame_check_error`), or ``None``
        # when none has been measured yet: `_on_balls` subtracts it from every
        # tracker landing's xy, so a `Landing` the executor reads is already
        # "relative to where the cup really is" (see the frame-offset note on
        # `_FRAME_CHECK_WINDOW_S`). Never zeroed on a cannot-evaluate result
        # -- the last good measurement is better than none -- only replaced
        # by a fresh evaluable one. Measured IN THE ROBOT FRAME since
        # 2026-10-19 (the Platform body is carried through the snapshot
        # below first).
        self._mocap_to_schedule_mm = None
        # The robot frame (bb-calibration-one-attempt § Phase 3): the latest
        # latched `robot_frame` from mocap_node (`_on_robot_frame`, a
        # `RobotFrame`, ``None`` until one arrives this launch -- the ladder's
        # `robot_frame_known`) and its receive time on `time.perf_counter()`.
        # `_attempt_robot_frame` is the SNAPSHOT an attempt uses, taken at the
        # session-start frame check (`_frame_check_error`) and never touched
        # while an attempt runs, so a mid-attempt `robot_frame` update cannot
        # move a landing or an aim. ``None`` (no snapshot yet) reads as the
        # identity -- only between attempts; a goal cannot start without one.
        self._robot_frame = None
        self._robot_frame_mono = 0.0
        # `mocap/status` `robot_frame_settled` ('1'/'0'; the constant is
        # `mocap_st.KEY_ROBOT_FRAME_SETTLED`). True until the first status
        # says otherwise: a stack with no mocap/status must not refuse forever.
        self._robot_frame_settled = True
        self._attempt_robot_frame = None
        # `/link_status`'s `sched_refused` — the FIRMWARE's count of streamed
        # lanes it refused and is now HOLDING (`_on_link_status`), and the
        # value latched when the running attempt started. `hand_lane_refused`
        # is `live > baseline`: a counter that was already non-zero at the
        # start (a previous attempt's refusal) is history, not this attempt's.
        # -1 = never observed, which reads as "no refusal" and so keeps the
        # pre-2026-09-18 behaviour on a bridge that does not publish the key.
        self._sched_refused = -1
        self._sched_refused_mono = 0.0
        # BUG-68: the bridge's Teensy guard `fault_state` off `/link_status`
        # (the orchestrator's own latch read: not NONE/UNKNOWN/'' = latched)
        # and its perf stamp. Never observed / absent key = not latched.
        self._guard_fault_state = ''
        self._guard_fault_state_mono = 0.0
        self._sched_refused_at_start = -1
        # FW 56 (the stall work, formerly called FW 54) forwarder hold (bridge `stream_forwarder:=true`): `/link_status`
        # `fwd_hold_active_hand|legs` (1 = the forwarder is HOLDING that lane group at a
        # firmware STOP's final position and withholding the plan's frames). A hold's frames
        # reach the firmware as accepted frames, so `sched_refused` need not move: a RISE of
        # either key is counted here and read by `_hand_lane_refused` exactly like a refusal
        # (same end code LANE_REFUSED, same hold + `/recover_lane` trigger). Absent keys
        # (flag off, older bridge) leave all of this at 0 = "no hold".
        self._fwd_hold_active = {'hand': 0, 'legs': 0}
        self._fwd_hold_rises = 0
        self._fwd_hold_rises_at_start = 0
        # The latch itself (`/link_status` `sched_hold_latched`, heartbeat
        # flags bit 15; -1 = never observed) and when `sched_refused` last
        # ROSE (perf_counter; 0.0 = never seen to rise) -- the two facts
        # `_refuse_if_lane_latched` refuses a new goal on (R5 sitting 7).
        self._sched_hold_latched = -1
        self._sched_refused_rise_mono = 0.0
        # Unit C2 -- automatic lane-latch recovery (bridge `/recover_lane`).
        # `lane_recovery` / `lane_recovery_stage` mirror the bridge's
        # `/link_status` keys (idle|in_progress|done|failed). ONE automatic
        # call per latch episode: `_lane_auto_fired` is set by the call
        # (T1 = after the lane-refused END's hold, T2 = no executor and the
        # bit up for `_LANE_AUTO_SAMPLES` fresh samples) and re-armed ONLY
        # when the bit next falls to 0, so a failed recovery never loops.
        self._lane_recovery = 'idle'
        self._lane_recovery_stage = ''
        self._lane_latch_samples = 0
        self._lane_auto_fired = False
        self._lane_auto_lock = threading.Lock()
        self._lane_cli_unavail_logged = False
        # Set by `_on_tick` when an END needs the machine HELD rather than
        # left to its rest tail (`executor.LANE_REFUSED`), cleared by
        # `_maybe_hold_pending_event` when it fires the hold — so the hold is
        # fired exactly once per attempt, not once per tick.
        self._force_hold = False
        # Which END code has already ARMED that hold, so the arming itself is
        # once per attempt too ('' = none; reset with the attempt).
        self._hold_forced_code = ''
        # R4 reload (C1, 2026-09-28 rework of brief step 1): the reload
        # context spanning the WHOLE reload wait — `None` outside one, else
        # a `SimpleNamespace(phase=..., pattern=..., memory=...,
        # deadline_mono=..., site=..., bridge=...)`.  Three phases, one
        # object mutated in place (never replaced — `is` identity checks
        # elsewhere rely on it):
        #   'await_bb_idle'     — armed by `_start_reload` once `bb/reload`
        #                         is accepted; `_maybe_fire_reload_throw`
        #                         (the tick) fires `bb/throw_at_target` the
        #                         moment BB's own heartbeat reports ready
        #                         (IDLE, ball in hand, connected) — NOT 5 ms
        #                         after `bb/reload`, which the 2026-09-27
        #                         22:37 sitting measured racing BB's own
        #                         ~1.1 s CHECKING_BALL cycle on every
        #                         attempt (`THROW_REJECTED_BAD_STATE` x5).
        #   'firing'            — `_maybe_fire_reload_throw` has started the
        #                         (blocking) `bb/throw_at_target` round trip;
        #                         a concurrent tick (this node's callback
        #                         group is reentrant) must not start a
        #                         second one.
        #   'await_announcement'— armed BEFORE `bb/throw_at_target` is
        #                         invoked (C2), so an announcement delivered
        #                         while that call is still in flight is
        #                         accepted, not read as "no reload awaiting
        #                         one" (the OLD code armed AFTER the call
        #                         returned and dropped exactly this).
        # Columns two-feed chain (plan `columns-empty-cup-two-feed.md` P3,
        # 2026-10-17; cup EMPTY at a `columns` accept): ball A's reload ctx
        # carries `then_columns` (the plan `_run_columns` built), and its
        # executor swap REPLACES it with a second object,
        # `kind='columns_chain'` (fields: phase, announced=True,
        # then_columns, a_executor, decay_end_abs, deadline_mono), whose
        # own three phases are:
        #   'await_reload_a'    — armed by `_install_announced_reload` at A's
        #                         swap; A's executor is live; never times
        #                         out (deadline inf), never claimable.
        #   'await_chain_gate'  — `_resolve_chain_on_retire` on A's CLEAN
        #                         retire (an ended A clears the ctx);
        #                         `_maybe_advance_chain` waits for A's DECAY
        #                         REST end + cup SEATED + BB ready, deadline
        #                         `COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S`.
        #   'chaining'          — `_maybe_advance_chain` is running
        #                         `_start_columns_feed(..., chain_ctx=ctx)`,
        #                         which replaces this ctx with ball B's own
        #                         'await_bb_idle' ctx only if it is still
        #                         current (skipped by the timeout, like
        #                         'firing').
        # Cleared by whichever of `_on_announcement` / `_check_reload_timeout`
        # / `_check_reload_lane_refused` / `_on_bb_throw_outcome` ends the
        # wait first (and `_stop_attempt` / `_end_attempt`, in any phase). The bridge REST's own `SkillExecutor` routinely
        # retires itself (`_executor` -> `None`) WHILE this is still armed —
        # a one-skill schedule is "done" (fully dispatched) the instant it
        # is sent to `trajectory/install_segment`, long before it has
        # physically settled (`compile_reload_wait`'s only skill measured
        # 6.42 s of hand-homing in the field) — this is the state
        # `_refuse_if_running` reads so a second start cannot slip in during
        # that window, and the state `_check_reload_lane_refused` watches
        # `hand_lane_refused` against once the executor that would
        # ordinarily have caught it is already gone (C5b: the 2026-09-27
        # sitting's guard latch fired with NO `LANE_REFUSED` END ever
        # logged, because nothing was left ticking to produce one). Guarded
        # by `_reload_lock` (read on the tick's 40 Hz cadence, written from
        # the service thread, the tick, and the subscription's own callback
        # group).
        self._reload_ctx = None
        self._reload_lock = threading.Lock()
        # Goal-accept nomination (P3b): one solve at a time (the module cache
        # is shared) and the last refusal's lines, kept for `skills/nominate`
        # callers / the log; only ever read as a snapshot.
        self._nominate_lock = threading.Lock()
        # A goal accept is `starting` from its running test to its return: the
        # nomination (1-5 s) sits between that test and `_executor` being set,
        # and the Juggle group is reentrant, so a second goal could otherwise
        # pass `_refuse_if_running` meanwhile. `_refuse_if_running` counts it.
        self._goal_start_lock = threading.Lock()
        self._goal_starting = False
        # FEAT-77: the release shape this goal was nominated with, latched off
        # `trajectory/status` at goal start (`_start_pattern`); None before the
        # first goal. Read through `_release_acc_step()` only.
        self._release_acc_step_goal: Optional[bool] = None
        self._last_nomination_lines: List[str] = []
        # Ball Butler throw CANCEL (R5 sitting 7 decision 5, 2026-10-13): the
        # perf_counter instant of the release of the last `bb/throw_at_target`
        # Ball Butler accepted for this node, or None. Set by
        # `_fire_reload_throw`, consumed (popped -- at most one cancel per
        # dispatched throw) by `_maybe_cancel_bb_throw` on every attempt end.
        self._bb_pending_release_mono = None
        self._bb_cancel_lock = threading.Lock()
        # True from the moment `_on_announcement` swaps the reload schedule
        # in until that attempt ends (C3 widening, 2026-09-28): Ball
        # Butler's ThrowAnnouncement is published at DISPATCH (its Teensy's
        # single CMD_RESULT is terminal — `OK` only once the ball has been
        # released, `ABORTED_NOT_SETTLED` if it aborts at fire — so nothing
        # earlier could carry it), which means a schedule can already be
        # compiled for a throw the firmware then refuses or aborts. The
        # outcome relay is the only thing that can tell us the ball is not
        # coming; this flag keeps `_on_bb_throw_outcome` listening after the
        # ctx was popped. Cleared with the attempt (`_end_attempt`, the
        # tick's `done` branch) and re-armed by `_start_reload`.
        self._reload_throw_inflight = False
        # True once THIS attempt has sent `bb/throw_at_target` (2026-10-13
        # audit): `_reload_throw_inflight` alone is also armed by a
        # TRACKER-fed columns swap that never asked Ball Butler for
        # anything, so the phantom-catch guard (`_bb_throw_awaited_live`)
        # gates on both. Set by `_fire_reload_throw` under `_reload_lock`
        # just before its round trip;
        # survives the executor swap (the ctx is retired there, hence
        # node-level); cleared wherever `_reload_throw_inflight` is reset to
        # False -- ctx creation (`_run_columns`, `_start_reload`),
        # `_end_attempt`, and `_on_tick`'s executor retirement (there only
        # once no ctx is armed: the bridge REST retires mid-wait). Guarded
        # by `_reload_lock`.
        self._bb_throw_dispatched = False
        # BUG-2: wall-clock window the release of the throw THIS attempt
        # asked Ball Butler for must fall in (`throw_identity.release_window`),
        # set by `_fire_reload_throw` just before its round trip and cleared
        # wherever `_bb_throw_dispatched` is. `_on_bb_throw_outcome` ignores a
        # verdict whose `release_wall_s` suffix lies outside it. Guarded by
        # `_reload_lock`.
        self._bb_throw_release_window = None
        # Ball Butler's own latest heartbeat (C1) — cached here, never
        # blocking: `_maybe_fire_reload_throw` reads it every tick, and
        # `_check_reload_timeout`'s `ABORTED_BB_NOT_READY` names whatever it
        # last saw. 0 = `BallButlerStates.BOOT`, the state before any
        # heartbeat has ever arrived — never "ready" by construction.
        self._bb_state = 0
        self._bb_ball_in_hand = False
        self._bb_connected = False
        self._bb_heartbeat_mono = 0.0

        # The Juggle action's own bookkeeping (R4 U5). `_goal_done_event` is
        # set by `_on_tick` the instant nothing is left running for the goal
        # in progress (`self._executor is None and self._reload_ctx is
        # None` — NOT merely `self._executor is None`, which is also true
        # mid-reload-wait between the bridge REST finishing and the real
        # reload schedule swapping in; see `_reload_ctx`'s comment above);
        # `_juggle_execute` waits on it instead of polling `self._executor`
        # directly, so it can never observe the bridge-wait gap as "done".
        # `_goal_end_code` is the last `SkillExecutor.end_code` the current
        # goal's attempt set, captured the moment `_on_tick` nulls
        # `self._executor` (the code is gone once that happens) — `''` means
        # the attempt ran to its own natural end (COMPLETED, plan § 0's
        # rest-terminal contract: nothing needs to "end" a schedule that
        # simply ran out). `_goal_outcome_lines` accumulates the executor's
        # own OUTCOME lines (`tick()`'s return) across the whole attempt, for
        # the goal result's `per_throw`/`throws`/`caught`. All three are
        # reset by `_start_pattern` at the start of every accepted goal.
        self._goal_done_event = threading.Event()
        # ...and only once the goal's attempt EXISTS (2026-10-02): `_start_
        # pattern` disarms this before its frame check / `_prelevel` /
        # compile and re-arms it only after the executor (or reload
        # context) is installed. The 40 Hz tick runs on its own thread
        # throughout that window and sees "no executor, no reload" -- before
        # this flag it fired the event there, so every goal ended COMPLETED
        # (0/0) at once and a cancel (the GUI Stop) found no goal to cancel.
        # Read and written only under `_reload_lock`, with the event's
        # clear/set, so a tick cannot act on a stale arm.
        self._goal_armed = False
        #: BUG-97: True from the instant the done event is set until
        #: `_juggle_execute` has finished building (and ledgered) that goal's
        #: Result. `_refuse_if_running` counts it as running, so a second
        #: request cannot reset the `_goal_*` fields the Result still reads.
        #: Written under `_reload_lock` with the event's set; cleared by
        #: `_juggle_execute`'s `finally`.
        self._goal_result_pending = False
        #: True only while a `_juggle_execute` callback is in flight; the
        #: pending mark is set only then, so it can never be left set with
        #: nobody to clear it (an execute that raised mid-Attempt, then the
        #: stopped Attempt reaching its rest). Under `_reload_lock`.
        self._juggle_execute_active = False
        #: The goal's catch-bump switch (`_start_pattern`, `sk_bump.bump_enabled_for`).
        self._bump_enabled = False
        self._goal_end_code = ''
        #: FEAT-47: Ball Butler Feed Catches the goal's executors ended
        #: MISSED_CATCH (`SkillExecutor.missed_feed_catches`), captured as each
        #: executor retires; read by `_juggle_execute` for the drops count.
        self._goal_feed_missed = 0
        #: FEAT-47: Throws lost to an EMPTY Cup (`SkillExecutor.missed_catch_drops`),
        #: captured as each executor retires; read by `_juggle_execute`.
        self._goal_missed_catches = 0
        #: PWAY-11 P2 U5b: a `human_catch` Attempt's own tally, never added to
        #: the Feed figures: Throws a Catch was planned for, those confirmed
        #: seated (`SkillExecutor.human_caught`) and those the cup history
        #: called MISSED_CATCH (`missed_human_catches`); the rest abstained.
        #: `_goal_human_refused` (2026-12-06): the claimed Throws whose Catch
        #: the planner refused with nothing moved (TILT_PIN, SETTLE_SITE, ...);
        #: they stay in the claimed count and the result line, but the goal's
        #: Throw cap counts only `claimed - refused` (Throws the planner took).
        self._goal_human_claimed = 0
        self._goal_human_caught = 0
        self._goal_human_missed = 0
        self._goal_human_refused = 0
        #: `human_exchange` (PWAY-11 P4): the goal's Throws back (`_hx_new_tally`;
        #: thrown, the measured misses, the reasons a CAUGHT Ball was not
        #: thrown). Reset at every goal start; read by the result line.
        self._goal_hx = _hx_new_tally()
        #: Ball Butler Feed Catches that seated (one `FeedCatchReport` each,
        #: counted as `_drain_reports` consumes them); the caught side of
        #: `_goal_feed_missed`, read by `_juggle_execute` for the ledger's
        #: caught figure (`rp.caught_count`).
        self._goal_feeds_caught = 0
        #: Landing scores (mm) of those Feeds that had a Fit (IDEA-21).
        self._goal_feed_scores = []
        #: The running goal's records-ledger parameters (FEAT-29): an ordered
        #: ((key, value), ...) captured at accept by `_start_pattern`, read by
        #: `_offer_record` when the attempt ends (never re-read from the node
        #: params: an operator may change them mid-attempt).
        self._goal_record_params = ()
        self._goal_outcome_lines = []
        #: Runtime-copy warnings already logged (`_note_seeding`): a stale or
        #: unseeded runtime file WARNs once per node, not on every goal.
        self._seed_warned = set()
        #: The attempt's ThrowReports (the result's counts) and its name on
        #: the operator's lines (`_start_pattern`).
        self._goal_reports = []
        self._attempt_label = ''
        self._attempt_fed = False        # BUG-77: end line says "Empty start"
        # Magazine program state (U2c): the latest bb/base_frame_pose
        # (origin_mm, R, stamp_ros_s) and the live miss-report context.
        self._bb_base_pose = None
        self._magazine_ctx = None

        self.declare_parameter('apex_m', _DEFAULT_APEX_M)
        self.declare_parameter('separation_mm', _DEFAULT_SEPARATION_MM)
        # JP-5 (`polygon_walk`): the Site count N (>= 3; separation_mm is the
        # polygon's edge). Read at goal accept ONLY by that pattern.
        self.declare_parameter('polygon_n', 4)
        # JP-14 (`centre_orbit`): Ball 2's Sites per lap N (separation_mm is
        # the orbit's radius). Read at goal accept ONLY by that pattern.
        self.declare_parameter('orbit_n', 8)
        # PWAY-11 P2 (`human_catch`): the policy's owner decisions D3-D8 and
        # the plan window, each defaulting to `HumanCatchPolicy`'s own
        # keyword default; the home Site xy as two scalars. Read at goal
        # accept ONLY by that pattern (`_hc_policy`).
        for _name in _HC_PARAM_NAMES:
            self.declare_parameter('human_catch_' + _name,
                                   _HC_DEFAULTS[_name])
        self.declare_parameter('human_catch_home_x_mm',
                               float(_HC_DEFAULTS['home_xy_mm'][0]))
        # I-LEARN-3: the learned Landing correction, ON by default (owner,
        # 2026-12-10, after the Sitting of 2026-12-09: median aim error
        # 54 -> 23 mm; capped at human_catch_learn_cap_mm = 60 mm).
        self.declare_parameter('human_catch_learned_landing', True)
        # I-LEARN-3 Unit 2: append each human Throw's rows (its Fit revisions
        # against the Tracker's true crossing) to the runtime rows file. On by
        # default: recording reads /human_throw_truth and writes a file off
        # the tick, and changes no aim; with the correction off it is the
        # record-only first flight (the A/B is then one parameter).
        self.declare_parameter('human_catch_learn_record', True)
        # One worker thread for the rows file and the refit (`_hc_learn_write`):
        # neither ever runs on the tick or a subscription thread.
        self._hc_learn_pool = None
        for _name in _HC_LEARN_NAMES:
            self.declare_parameter('human_catch_learn_' + _name,
                                   getattr(hcl.LawConfig(), _name))
        self.declare_parameter('human_catch_home_y_mm',
                               float(_HC_DEFAULTS['home_xy_mm'][1]))
        # PWAY-11 P4 (`human_exchange`): the Throw back's seed Partner point,
        # aim height, mean, Apex, Dwell, release lead and bounds (owner
        # decisions 2026-12-11/12), each `exchange.ExchangeConfig`'s own
        # default. Every `human_catch_*` parameter applies too. Read at goal
        # accept ONLY by that pattern (`_hx_config`).
        for _name, _default in _HX_PARAMS:
            self.declare_parameter('human_exchange_' + _name, _default)
        # JP-10 (`columns_turned`): the Site pair's angle about the Platform
        # origin, degrees. Read ONLY by the `columns_turned` goal (every other
        # pattern builds the straight pair); refused live while a goal is
        # active (`_on_set_parameters`), like `planner_mode`.
        self.declare_parameter('columns_angle_deg', 0.0)
        # JP-11 (`columns_rotating`): the Site pair's turn per Beat, degrees,
        # in (0, 20]; 0.0 = unset, which that goal refuses by name. Read ONLY
        # by the `columns_rotating` goal; refused live while a goal is active
        # and out of range at once (`_on_set_parameters`).
        self.declare_parameter('columns_step_deg', 0.0)
        # Ball 2's own Apex (m) for the `columns_highlow` goal ONLY (JP-9, map
        # IDEA-10; the Juggle goal has no second Apex field). 0.0 = unset, which
        # that goal refuses by name; every other goal ignores it. Refused while
        # a goal is active (`_on_set_parameters`), like `planner_mode`.
        self.declare_parameter('apex_m_ball2', 0.0)
        # BUG-80: a commanded landing offset for a `self_toss` goal, mm, Robot
        # frame, added to every Throw's commanded landing (default 0 = today).
        # The offset is bounded per axis by `learner_lateral_authority_mm`, but
        # the Catch clamp and the Learner cap are centred on it, so the reach
        # from the Site is offset plus authority. A non-zero value refuses any
        # other Pattern by name (`nominate.landing_offset_refusal`), and it is
        # refused while a goal is active (`_on_set_parameters`). Only a goal's
        # FIRST Throw flies the offset's Tilt (a same-Site fold releases at
        # the caught xy): for a from-rest check, fly single-Throw goals
        # (`num_cycles: 1`) and set this between them.
        self.declare_parameter('landing_offset_x_mm', 0.0)
        self.declare_parameter('landing_offset_y_mm', 0.0)
        # The segment planner this session runs ('level' | 'pose', two-ball-oval
        # P3): rides on the executor. Settable live
        # (`ros2 param set /skill_node planner_mode pose`, validated in
        # `_on_set_parameters`); a bad launch override is refused at start.
        self.declare_parameter('planner_mode', uc.PLANNER_MODE_DEFAULT)
        self._planner_mode()
        # carry-ring-zvd P1c (FEAT-32): the pose planner's ZVD ring rows, ONE
        # live switch exactly like `planner_mode`: inert in level mode, and
        # rides on every InstallSegment request. Default from the yaml
        # (`trajectory_op.carry_zvd`); settable between attempts only.
        self.declare_parameter('carry_zvd', sk_seg.CARRY_ZVD_DEFAULT)
        self._carry_zvd()
        # P3a: let a carried catch's command be checked early (up to 0.30 s
        # before its dispatch) instead of at dispatch; read at goal start.
        self.declare_parameter('admissibility_early_command', True)
        self.declare_parameter('n_throws', _DEFAULT_N_THROWS)
        # The records ledger (IDEA-3, `jugglebot/records.py`): the file each
        # juggling Attempt's end is offered to. '' (the default) = disabled,
        # so a bare node and the mocked-ROS tests never touch the committed
        # `docs/records.md`. `jugglebot_launch.py` points `records_path` at
        # the gitignored runtime copy `temp/runtime/records.md` and
        # `records_tracked_path` at `docs/records.md`, the file the runtime
        # copy is seeded from before the first write (`jugglebot/
        # runtime_paths.py`, Phase C8: the robot never dirties the checkout).
        # `records_tracked_path` '' = no seeding (write `records_path` as is).
        self.declare_parameter('records_path', '')
        self.declare_parameter('records_tracked_path', '')
        self.declare_parameter('site_x_mm', _DEFAULT_SITE_X_MM)
        self.declare_parameter('site_y_mm', _DEFAULT_SITE_Y_MM)
        self.declare_parameter('plant_id', _DEFAULT_PLANT_ID)
        # Where a CATCH's aim comes from (owner decision 2026-09-18). The
        # LIVE default is `tracker`: the catch is aimed at the tracker's
        # CONVERGED ballistic fit, with the schedule's commanded landing as
        # the prior at dispatch, and no step of that order waits (the
        # 2026-09-15 NO_LANDING sitting was an aim that DEPENDED on a mocap
        # marker; since `ce6d603` the tracker confirms every flight, 22/22 on
        # 2026-09-17, and the release slips 0.019-0.137 s from its knot,
        # which only an observation can see). `schedule` stays selectable
        # as the open-loop A/B arm — see
        # `executor.AIM_SOURCES` and `executor._catch_aim`.
        self.declare_parameter('catch_aim_source', ex.AIM_TRACKER)
        # Owner 2026-09-16 pinned this at 0 (the learner corrects FLIGHT
        # only) until the planner's small-lateral-offset banking defect was
        # fixed; owner 2026-09-21 lifted the pin once the cup-contact
        # contract landed banking that is amplitude-aware rather than a
        # scale-free 12 degree clamp (plans/archived/cup-contact-contract.md
        # § 6): the box admits +/-40 mm at 0.9 m, and the session-start
        # mocap-vs-commanded frame check (`_frame_check_error`) is what now
        # guards a live authority against an unverified mocap frame. mm per
        # axis, applied by SkillExecutor.lateral_authority_m; `:=0` re-pins
        # it for a sitting or a bench check. Owner 2026-09-23, after the
        # first unpinned sitting (Block B): 40 mm dropped balls on the 25-throw
        # chains at 0.9 m (the learner's y command reached +29 mm against a
        # 17.6 mm plant scatter — two drops in 51), 20 mm was stable at both
        # apexes — 20 mm was the launch default. Owner 2026-11-02 (BUG-52):
        # 30 mm. Ball 2's Columns throw lands ~(+22, +17) mm off its aim, a
        # stable plant bias since 2026-10-04, and the learner sat pinned at
        # 20; shipped in the SAME commit as the offline Admissible box swept to
        # +/-30 mm (that box was retired 2026-11-06; the Throw's online check,
        # I-ADMIT-1, bounds the landing now). This knob also sets the
        # tracker catch's ACROSS-axis clamp and the one-site catch clamp
        # (executor._clamp_lateral_to_schedule), hence cup_cycle.
        # CAPTURE_MAX_OFFSET_M = hypot(inward 35, 30).
        self.declare_parameter('learner_lateral_authority_mm', 30.0)
        # The Hop's OWN lateral authority, mm per axis about its y_d (owner
        # 2026-12-06): the Hop (the Holding start's Throw 0, release kind
        # holding_start) lands about (+64, -17) mm off its command, and at
        # the 30 mm above it would settle about 34 mm off in x. Applied ONLY
        # to the Hop, at both places the 30 mm is applied to it: the
        # executor's clip about y_d (SkillExecutor.hop_lateral_authority_m)
        # and the Learner's cap about the model command
        # (LearnerConfig.c_max_xy_hop_m, read when the Learner is built).
        # Every other Throw and every Catch clamp keep
        # learner_lateral_authority_mm. Offline 2026-12-06: the Hop THROW and
        # the Feed Catch after it planned at every corner of the +-70 mm box,
        # fixed and rotating Columns (logbook 2026-12-06-hop-learns-its-offset).
        self.declare_parameter('learner_hop_lateral_authority_mm', 70.0)
        # BUG-198 (owner decision 2026-12-07): the Hop's commanded landing
        # sits this many mm OUTWARD of its target Site, along the line from
        # the Feed Site (where Ball 2's first Throw rises) through the Hop's
        # target, so an accurate Hop no longer passes Ball 2's first Throw
        # with about 29 mm of clearance (5 of 25 fed Attempts lost both
        # balls on 2026-12-07). Default 15 mm (owner 2026-12-07); range 0 to
        # 30; 0 disables (the Hop aimed at its Site). The Hop's Catch
        # measures its outward re-aim authority (catch_outward_authority_mm)
        # from the SITE, not from this biased point: it is never aimed
        # outward of the Site by more than max(bias, authority).
        # Fed two-ball Columns and rotating Columns with EQUAL Apexes only
        # (never columns_highlow or unequal apex_m_ball2: nominate._hop_bias_m); read once per
        # goal into the Pattern (nominate.build_pattern), so the executor,
        # the Learner's desired landing, the Hop's Catch and a nomination
        # all use the one biased point. Bounded by
        # schedule.HOP_OUTWARD_BIAS_MAX_M (30 mm): a larger value refuses
        # the goal at its Pattern build.
        self.declare_parameter('hop_outward_bias_mm', 15.0)
        # DEBUG catch-time offset (ms), added to every catch's touch-down time
        # AT DISPATCH (executor `_clamp_lateral_to_schedule`).  Default 0 =
        # bit-identical.  The Ball Butler A/B of the catch-learner decision
        # (rehearsal row 48).  Out of +/-40 is ignored with a log.
        self.declare_parameter(_CATCH_TIME_OFFSET_PARAM, 0.0)
        self._catch_offset_bad_logged = set()
        # The magazine program (U2c): '' = magazine_target.default_config_path()
        # (config/bb_magazine.yaml, re-read per request), the oldest
        # bb/base_frame_pose it will map a target through, and the lead
        # (s) from request to release -- must clear
        # magazine_throw's MAGAZINE_WINDOW minimum (~1.11 s).
        self.declare_parameter('magazine_config_path', '')
        self.declare_parameter('magazine_base_frame_max_age_s', 60.0)
        self.declare_parameter('magazine_release_lead_s', 1.3)
        # The console's on-the-fly target nudge (owner ask, 2026-10-13): a
        # non-zero triple (elbow frame, mm) / a positive flight REPLACES the
        # yaml's value for every following magazine request —
        #   ros2 param set /skill_node magazine_target_base_mm "[560.0, 300.0, 750.0]"
        #   ros2 param set /skill_node magazine_flight_s 0.8
        # — read per request like the file. The all-zero / 0.0 defaults mean
        # "the file's value" (`magazine_target.with_overrides`). The yaml
        # stays the persistent record: the final numbers belong back in it.
        self.declare_parameter('magazine_target_base_mm', [0.0, 0.0, 0.0])
        self.declare_parameter('magazine_flight_s', 0.0)
        # How far (mm) a tracker CATCH re-aim may move the landing OUTWARD --
        # away from the pattern's other site -- about the schedule's landing
        # (executor.catch_outward_authority_m; the learner's lateral command
        # and the hop's keep learner_lateral_authority_mm). 2026-10-12: an
        # outward re-aim lengthens the next transit (+20 mm on 125 mm = +16 %)
        # and 2 of the 2026-10-11 sitting's 3 LIMIT refusals were exactly that;
        # offline replay (q_drive) passes with >= 2 % margin to 10 mm, fails
        # at 20. Inward re-aims keep the full authority. >= the lateral
        # authority = symmetric (no effect). 15.0 since 2026-11-29 (owner,
        # BUG-78): 15 flew 8 Attempts cleanly on 2026-11-28 and 25 lifted
        # Leg 1 off its Base joint; ex.CATCH_OUTWARD_AUTHORITY_MAX_MM (15) is
        # also the hard bound (`_catch_outward_authority_m`). A literal
        # because test_gate_lateral_authorities_match_the_launch parses it.
        self.declare_parameter('catch_outward_authority_mm', 15.0)
        # How far (mm) a CATCH aim -- the dispatch prior or a tracker re-aim
        # -- may move the landing INWARD, toward the pattern's other site,
        # about the schedule's landing (executor.catch_inward_authority_m;
        # the learner's lateral THROW command and the hop keep
        # learner_lateral_authority_mm). Owner decision 2026-10-13: the
        # catch prior is now the learner's forward prediction of the
        # (then box-clipped; now online-checked) command sent, and sitting 7's P1 landings sat +27 mm
        # inward of y_d, so a 20 mm clamp would cut the prior short. Inward
        # moves shorten the transit to the next catch. One-site patterns
        # ignore it.
        self.declare_parameter('catch_inward_authority_mm', 35.0)
        # How many re-solves one committed CATCH may spend re-aiming from later
        # fits (executor.resend_max_per_catch; 2 since 2026-09-18). 0 disables
        # re-aiming outright -- the A/B knob for a sitting: on 2026-09-18 16:16
        # 18 of 21 timing-only re-sends were refused LIMIT_JERK, each a solve.
        self.declare_parameter('catch_resend_max', 2)
        # The R5 owner's held-catch tilt experiment (2026-09-30): the receive
        # attitude `compile_reload` derives for the PRE-TILT REST and the
        # held-axis CATCH is clamped here rather than at the planner's own
        # 12 deg ceiling (`tilt_geometry.MAX_TILT_DEG`) -- a runsheet-tunable
        # cap, default unchanged from the ceiling so an un-set launch flies
        # exactly as before.
        self.declare_parameter('hold_tilt_max_deg', float(tg.MAX_TILT_DEG))
        # R5 sitting 2 (owner decision, 2026-10-02): which `columns_sites`
        # site a FED columns start holds ball A at and feeds -- 'P1' is the
        # NEW default (A at P2, feed at P1), the site NEAREST Ball Butler
        # along its feed bearing, so B's descent never crosses A's own
        # column (the flown P1-holds/P2-feeds layout let the two balls'
        # mocap markers merge in flight on 4/4 attempts, 2026-10-02 sitting
        # 2). 'P2' restores that flown layout for an A/B comparison.
        self.declare_parameter('columns_feed_site', 'P1')
        # How far Ball Butler's aim is walked from the feed site TOWARD
        # ball A's site (`_columns_feed_aim_site`) -- the swapped layout's
        # UNDISPLACED feed catch refuses LIMIT_ACC at 101 % (the cup must
        # reverse against Ball Butler's own +x lateral arrival to match it
        # at touch-down); 20 mm toward A clears at 80/83/73 %
        # vel/acc/jerk, with the refusing cliff 30 mm further away on the
        # far side (2026-10-02 sitting 2 margins). 20 -> 10 mm on 2026-10-04:
        # the balls pass 490 mm up where the falling ball still carries 84 %
        # of its landing error, and at 100 mm separation the 20 mm aim spent
        # 17 of the 26 mm of surface clearance on the pass right after the
        # feed (sitting 3: 2 of 6 ground-truthed attempts collided). At the
        # 125 mm separation flown from sitting 4 the clearance is 51 mm; 10 mm
        # keeps the feed catch inside the leg limits (aim 0 demands 98 % of
        # the 5000 mm/s^2 acceleration limit) while spending 8 mm of it.
        self.declare_parameter('columns_feed_aim_toward_a_mm', 10.0)
        # B4 (R5 sitting 4, 2026-10-04): where Ball Butler's own ball
        # actually lands relative to the point it is asked to hit, schedule
        # frame, mm (the probe read [+25.8, +27.3] on the 2026-10-04 L3 bag,
        # n=14 -- A2's hand analysis of the same feeds gave (+29, +25);
        # re-measure with tools/probes/feed_lateral_miss.py every sitting). Applied at
        # exactly two points, both only on the fed-columns path
        # (`_run_columns`, `ctx.kind == 'columns'` -- covers both `columns`
        # and `columns_1ball_fed`; see `_fire_reload_throw` and
        # `_install_announced_reload`): the point sent to Ball Butler is
        # walked BACK by this bias (so Ball Butler's own landing error
        # cancels), and the announced landing used as the feed catch's
        # `LandingPrior` is walked FORWARD by it (the announcement reports
        # Ball Butler's belief -- the request point -- not where the ball
        # actually lands). The Feed's LANDING SCORE (IDEA-21, TKT-66) is
        # NOT walked: it is measured against the raw announcement, the point
        # Ball Butler was aimed at (`executor.feed_score_target_xy_mm`).
        # Reload (`columns_1ball`, `reload`) and
        # hop/self_toss are untouched -- Ball Butler's bias there is folded
        # into the ordinary tracker-fit catch, not a schedule-frame prior.
        self.declare_parameter('columns_feed_bb_bias_mm', [0.0, 0.0])
        # D2 DEBUG hook (2026-10-19): True arms exactly ONE forced CATCH
        # refusal (code CATCH_AXIS, never reaching the wire) at the next CATCH
        # dispatch, so the END -> decay-to-level path (executor
        # `_plan_closing`) can be dress-rehearsed on the loaded Jetson without
        # a ball (rehearsal row 40). It is refused if set while a goal is
        # active, logs a WARN every time it fires, and resets itself to False
        # after firing. Default False; NEVER set in a production launch.
        self.declare_parameter(_DEBUG_FORCE_CATCH_REFUSAL_PARAM, False)
        self._debug_force_catch_refusal_armed = False
        self._debug_force_catch_lock = threading.Lock()
        self.add_on_set_parameters_callback(self._on_set_parameters)
        if bool(self.get_parameter(_DEBUG_FORCE_CATCH_REFUSAL_PARAM).value):
            # A launch-time value bypasses the set-callback above.
            self._debug_force_catch_refusal_armed = True
            self.get_logger().warning(
                'DEBUG %s=True at launch: the first CATCH dispatch will be '
                'REFUSED on purpose (CATCH_AXIS) -- a production launch must '
                'not set this' % _DEBUG_FORCE_CATCH_REFUSAL_PARAM)
        # The fed columns entry is always the Holding start (owner decision,
        # 2026-10-05, R5 sitting-6 prep -- `schedule.compile_columns`): ball A
        # is parked at the FEED site through the opening REST and THROW 0
        # releases it FROM THERE, cross-site, to ball A's own site -- the cup
        # is already at the feed site for the feed catch instead of having to
        # transit there after the launch (measured, bag 2026-10-05_16-42-57:
        # 13/21 `columns_1ball_fed` runs under the old transit entry never
        # even reached the feed catch window). Applies to the fed paths of
        # `columns` and `columns_1ball_fed` only (`_run_columns`'s
        # Ball-Butler-fed path); `columns_1ball` (`_run_columns_1ball`, its own reload
        # into a parked cup, no feed) is untouched.
        # The 'transit' entry (pre-R5 self-toss) was retired 2026-10-14 after
        # the Holding start met the R5 gate at sitting 8; `columns_entry` no
        # longer exists.

        # ── the install client + tick timer share ONE reentrant group ──────
        # Fixed 2026-09-13 (found by reading, never exercised live): `main`
        # used to run a plain single-threaded `rclpy.spin`, and `_installer`
        # blocks the tick callback in `_wait_future`'s poll loop waiting for
        # the SAME node's client response — a response only the executor can
        # ever deliver. Under a single-threaded spin nothing is left to
        # process that response while the tick callback is busy-waiting for
        # it: every install times out, forever. Mirrors
        # `reload_coordinator_node`'s `_hold_cbg` / `trajectory_node`'s
        # `_hold_cbg` narrow-reentrant pattern — here the WHOLE install path
        # (client + timer) moves together, because the tick callback and the
        # client response are the two halves of the one blocking call that
        # needed unblocking, not two independent throughput concerns.
        self._cbgroup = ReentrantCallbackGroup()
        # Guards against the tick RE-ENTERING itself: a `ReentrantCallbackGroup`
        # lets the executor run the SAME timer callback again on another
        # thread while the first invocation is still blocked inside
        # `_wait_future` — that would start a second dispatch on top of one
        # already in flight. `acquire(blocking=False)` in `_on_tick` makes a
        # still-busy tick a no-op tick rather than a second install.
        self._tick_lock = threading.Lock()

        # ── every blocking-waited CLIENT lives on a dedicated helper node ──
        # 2026-10-11 (sitting 7 re-fly): all four pool threads of `main`'s
        # MultiThreadedExecutor were parked in blocking waits (`_wait_future`
        # sleep-polls on the BB throw and the REST install, `_tick_lock`
        # acquires in the announcement / feed compile, the Juggle action
        # wait), so NO thread was left to dispatch the service RESPONSES:
        # the install (planned in 82 ms) and bb/throw_at_target (answered in
        # ~5 ms) both timed out at 2.0 s and the attempt ended SERVICE_TIMEOUT.
        # The blocker count is NOT bounded (the Reentrant 25 ms tick timer
        # takes another thread per fire while earlier ones block), so raising
        # `num_threads` only moves the cliff, and Foxy lets any pool thread
        # take any ready entity, so no callback group can reserve one. The
        # fix is to take response delivery out of the pool: these clients sit
        # on `self._client_node`, which `main` spins on its OWN
        # single-threaded executor in a daemon thread. `_wait_future` keeps
        # polling the (thread-safe) future unchanged. The helper's name does
        # not matter to the servers; topic/service names are unchanged.
        self._client_node = Node('skill_node_clients')

        self._install_cli = self._client_node.create_client(
            InstallSegment, 'trajectory/install_segment')
        # Shares the SAME reentrant group as the install client (item 7,
        # `_prelevel`): `_run_one_ball` runs on the node's default
        # (non-reentrant) service group and blocks in `_wait_future` waiting
        # for THIS client's response, exactly the shape `__init__`'s comment
        # above documents for the install client — a different group is what
        # lets the MultiThreadedExecutor process that response concurrently.
        # (Superseded 2026-10-11: ALL these clients are now on
        # `self._client_node` with its own executor thread -- see above.)
        self._go_to_pose_cli = self._client_node.create_client(
            GoToPose, 'trajectory/go_to_pose')
        # Shares the SAME reentrant group too (Unit A, R3 first sitting,
        # 2026-09-13): `_maybe_hold_pending_event` blocks in `_wait_future`
        # for THIS client's response, called from `_on_tick` (already on the
        # group) and from `_stop_attempt` (the default group) -- the response
        # still needs the MultiThreadedExecutor to process it concurrently.
        self._hold_cli = self._client_node.create_client(
            Trigger, 'trajectory/hold')
        # R4 reload (brief step 1b): the SAME reason every other blocking
        # client on this node shares `self._cbgroup` (see the comment on
        # `_install_cli` above) — `_start_reload` blocks in `_wait_future`
        # for both, from the self-toss/hop Juggle goal's own default
        # (non-reentrant) group.
        self._reload_cli = self._client_node.create_client(
            Trigger, 'bb/reload')
        self._bb_throw_cli = self._client_node.create_client(
            BallButlerThrow, 'bb/throw_at_target')
        # Never waited on (`_maybe_cancel_bb_throw` is fire-and-forget from
        # the end paths, the tick included); its done-callback logs the line.
        self._bb_cancel_cli = self._client_node.create_client(
            Trigger, 'bb/cancel_throw')
        # Fire-and-forget like the cancel (Unit C2): the bridge's automatic
        # lane-latch recovery takes seconds, never waited on; its
        # done-callback logs the ONE accepted/declined line.
        self._lane_recovery_cli = self._client_node.create_client(
            Trigger, 'recover_lane')

        self._announce_pub = self.create_publisher(
            ThrowAnnouncement, 'throw_announcements', 10)
        self._attempt_pub = self.create_publisher(
            DiagnosticStatus, ATTEMPT_TOPIC, 10)
        # ATTEMPT_MOTION bookkeeping: the goal being started (armed in
        # `_start_pattern`, consumed by `_note_motion_start`, dropped at
        # ATTEMPT_END or a refusal) and whether this goal's end went out.
        self._motion_note_lock = threading.Lock()
        self._motion_note = None   # {'token', 'pattern', 'moved'} or None
        self._attempt_end_sent = True

        # ── every subscription gets its OWN callback group (finding 4, R3
        # audit, 2026-09-13) ────────────────────────────────────────────────
        # All subscriptions used to share the node's default MutuallyExclusive
        # group. `_run_one_ball` blocks in `_prelevel` (a `go_to_pose`
        # round trip whose wait can run past a second) on the SERVICE's own
        # default group, and rclpy Foxy's executor yields ready timers before
        # subscriptions -- so while `_prelevel` blocks, no subscription
        # callback runs, and the first `_on_tick` after it can read a
        # `trajectory/status` sample older than `_TRAJ_STATUS_STALE_S`,
        # aborting `ABORTED_MODE_CHANGED` before the opening REST even
        # dispatches. A dedicated non-default group per subscription (plus the
        # `MultiThreadedExecutor(num_threads=3)` in `main` below) lets them run
        # concurrently with a blocked service call instead of queuing behind
        # it.
        self._sub_cbgroup = MutuallyExclusiveCallbackGroup()
        # The two-ball association contract keys every release on the
        # track's (source, throw_time) — refuse to start against a stale
        # interface build rather than never correlating a release
        # (`ball_possession.require_identity_fields`).
        require_identity_fields(BallState)
        self.create_subscription(BallStateArray, 'balls', self._on_balls, 10,
                                 callback_group=self._sub_cbgroup)
        self.create_subscription(
            HandTelemetryMessage, 'hand_telemetry', self._on_hand_telemetry, 10,
            callback_group=self._sub_cbgroup)
        self.create_subscription(
            TrajectoryStatus, 'trajectory/status', self._on_traj_status, 10,
            callback_group=self._sub_cbgroup)
        self.create_subscription(
            RigidBodyPoses, 'rigid_body_poses', self._on_mocap, 10,
            callback_group=self._sub_cbgroup)
        self.create_subscription(
            Point, 'trajectory/commanded_position',
            self._on_commanded_position, 10, callback_group=self._sub_cbgroup)
        # The bridge's own 10 Hz link diagnostic, for ONE key: `sched_refused`,
        # the firmware's count of streamed lanes it REFUSED and is now holding
        # (`executor.LANE_REFUSED`). Read HERE rather than routed through
        # `trajectory/status`: the counter is a BRIDGE fact that only this
        # node acts on, the decider is one hop from the publisher instead of
        # two (10 Hz, not the status timer's 5), and it needs no new field on
        # a typed interface — so a branch that flies tonight needs no
        # `jugglebot_interfaces` rebuild to be safe.
        self.create_subscription(
            DiagnosticStatus, 'link_status', self._on_link_status, 10,
            callback_group=self._sub_cbgroup)
        # R4 reload (brief step 1c): this node only ever PUBLISHED on
        # `throw_announcements` before (`_maybe_announce`, our own throws) —
        # this is its one SUBSCRIBER, for Ball Butler's announcement of a
        # reload throw. Own callback group, same reason as every other
        # subscription here (finding 4, R3 audit): `_on_announcement` must
        # run while `_start_reload` is blocked in a `bb/*` round trip on the
        # service's default group.
        self.create_subscription(
            ThrowAnnouncement, 'throw_announcements', self._on_announcement,
            10, callback_group=self._sub_cbgroup)
        # PWAY-11 P1/P2: the Tracker's human Throw events, read ONLY by a
        # live `human_catch` Attempt (`_on_human_throw`); a plain cache
        # update into the policy under `_reload_lock`, never blocking.
        self.create_subscription(
            HumanThrowEvent, 'human_throws', self._on_human_throw, 10,
            callback_group=self._sub_cbgroup)
        # I-LEARN-3 Unit 2: the Tracker's true crossing of each human Throw,
        # read ONLY by a live `human_catch` Attempt that records rows; the
        # callback makes the rows under `_reload_lock` and hands the file
        # write to the worker (`_hc_learn_submit`), never blocking.
        self.create_subscription(
            HumanThrowTruth, 'human_throw_truth', self._on_human_truth, 10,
            callback_group=self._sub_cbgroup)
        # R4 reload C1 (2026-09-28): Ball Butler's own state, cached (never
        # blocking, same reason every other subscription here is on its own
        # group) for `_maybe_fire_reload_throw` to read every tick.
        self.create_subscription(
            BallButlerHeartbeat, 'bb/heartbeat', self._on_bb_heartbeat, 10,
            callback_group=self._sub_cbgroup)
        # R4 reload C3 (2026-09-28): the firmware's terminal CMD_RESULT for a
        # reload throw, relayed by `ball_butler_node._on_throw_result` — a
        # rejection ends the reload wait THIS tick instead of waiting out
        # `RELOAD_ANNOUNCE_TIMEOUT_S` for an announcement that a rejected
        # throw will never produce (the 22:37 sitting waited 4.6 s for
        # exactly this).
        self.create_subscription(
            String, 'bb/throw_outcome', self._on_bb_throw_outcome, 10,
            callback_group=self._sub_cbgroup)

        # Magazine program (U2c): the latched base-marker frame pose
        # (mocap_node: position = elbow C in world mm, orientation =
        # R_base_to_world) and a second /balls reader for the miss report.
        self.create_subscription(
            PoseStamped, 'bb/base_frame_pose', self._on_base_frame_pose,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self._sub_cbgroup)
        self.create_subscription(
            BallStateArray, 'balls', self._on_magazine_balls, 10,
            callback_group=self._sub_cbgroup)
        # The robot frame (bb-calibration-one-attempt § Phase 3): mocap_node's
        # latched fit of the robot's base markers -- position = robot origin
        # in world mm, orientation = R robot -> world. Published only while
        # the fit is OK; same latched QoS as `bb/base_frame_pose`.
        self.create_subscription(
            PoseStamped, 'robot_frame', self._on_robot_frame,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self._sub_cbgroup)
        # Ball Butler's online aim learner (BUG-160): its latched status, read
        # only to WARN when `columns_feed_bb_bias_mm` is non-zero while the
        # learner is ON (two integrators on the same Feed error). The status
        # is cached so the Feed's own bias read can WARN too, once per goal.
        self._bb_aim_learner_on = False
        self._bb_bias_warned_this_goal = False   # reset per goal (_start_pattern_body)
        self.create_subscription(
            String, 'bb/aim_learner_status', self._on_bb_aim_learner_status,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=self._sub_cbgroup)

        self.create_subscription(
            DiagnosticStatus, 'mocap/status', self._on_mocap_status, 10,
            callback_group=self._sub_cbgroup)

        # Platform IMU upload gate (IDEA-20 P3c): refuses an Attempt-starting goal from ANY source (the GUI
        # relay, `ros2 action send_goal`, a script) while an upload runs. Cached status only, fail-open.
        self._imu_gate = imu_gate.ImuGate()
        self.create_subscription(
            DiagnosticStatus, 'platform_imu/status', self._on_platform_imu_status, 10,
            callback_group=self._sub_cbgroup)

        self.create_service(Trigger, 'skills/check', self._svc_check)
        # `skills/nominate` (P3b): a dry-run nomination of a Juggle request,
        # in the `jugglebot/juggle_request` grammar. Its OWN
        # MutuallyExclusiveCallbackGroup: a solve takes seconds and must not
        # sit behind a goal accept (`_juggle_cbgroup`) or the tick
        # (`_cbgroup`), nor starve the subscriptions (`_sub_cbgroup`); mutual
        # exclusion serialises debounced GUI calls (the second hits the
        # cache). It never touches the executor, and while an Attempt runs it
        # answers 'unavailable' WITHOUT solving (a solve would contend for the
        # GIL with the tick that drives every dispatch).
        self._nominate_cbgroup = MutuallyExclusiveCallbackGroup()
        self.create_service(SetString, 'skills/nominate', self._svc_nominate,
                            callback_group=self._nominate_cbgroup)

        # The Juggle action's OWN callback group (R4 owner decision D3, U5):
        # a goal accept (`_juggle_goal` -> `_start_pattern`) and an accepted
        # goal's `_juggle_execute` both block in `_wait_future` round trips
        # on the SAME clients the tick shares `self._cbgroup` with (see that
        # group's own comment above) -- a SEPARATE reentrant group (not
        # `self._cbgroup` itself) is what lets a goal accept still run --
        # and reject a concurrent second goal -- while an already-accepted
        # goal's execute callback is mid-wait on another thread. `main`'s
        # `MultiThreadedExecutor` grew a 4th thread for it (see that
        # function's comment).
        self._juggle_cbgroup = ReentrantCallbackGroup()
        self._juggle_action = ActionServer(
            self, Juggle, 'jugglebot/juggle',
            execute_callback=self._juggle_execute,
            goal_callback=self._juggle_goal,
            cancel_callback=self._juggle_cancel,
            callback_group=self._juggle_cbgroup)

        self.create_timer(1.0 / _TICK_HZ, self._on_tick,
                          callback_group=self._cbgroup)

        # The pool size is folded into the one "ready" line below (the full
        # `blas threads: N (source)` line is DEBUG; a WARN follows if the pool
        # is uncapped) — the launch file's `_planner_blas_env` cap is otherwise
        # invisible here.
        self._blas_threads, self._blas_source = blas_threads.check_blas_threads(
            self.get_logger(), 'skill_node')
        self.get_logger().info(
            'wire budget: emit_lead_knots=%d WIRE_READ_KNOTS=%d LEAD_KNOTS=%d '
            'HANDOFF_LEAD_KNOTS=%d FRESH_THROW_LEAD_KNOTS=%d '
            'CATCH_FREEZE_S=%.3f BUMP_FREEZE_LEAD_S=%.3f '
            'FRESH_REST_REBASE_S=%.3f'
            % (ex.EMIT_LEAD_KNOTS, ex.WIRE_READ_KNOTS, ex.LEAD_KNOTS,
               ex.HANDOFF_LEAD_KNOTS, ex.FRESH_THROW_LEAD_KNOTS,
               ex.CATCH_FREEZE_S, sk_bump.BUMP_FREEZE_LEAD_S,
               ex.FRESH_REST_REBASE_S))
        self.get_logger().info(
            'skill_node ready · %s'
            % (blas_threads.format_blas_short(self._blas_threads),))

    # ── tracking ──────────────────────────────────────────────────────────

    def _on_balls(self, msg):
        """Cache ``/balls`` landings, keyed by ball id, for the executor's
        tracker callable. Mirrors `catch_coordinator_node._msg_to_ball`'s
        field reads.

        THE one point where the tracker's (mocap, WORLD) frame becomes the
        schedule's: the landing is carried world -> robot frame with the
        attempt's SNAPSHOT `(R, t)` (`_world_to_schedule`; velocity rotates
        only), THEN the session-start offset `_mocap_to_schedule_mm` --
        measured in the robot frame -- is subtracted from its xy, so the
        executor's catch aim and the learner's outcome row both see a landing
        relative to the cup's real position (frame-offset note on
        `_FRAME_CHECK_WINDOW_S`). With no snapshot yet (between launches and
        the first goal accept / `skills/check`) the transform is the identity
        -- a goal cannot start without a snapshot (the ladder refuses
        `REJECTED_ROBOT_FRAME_UNKNOWN`), so nothing aims on such a landing."""
        self._raw_balls = list(msg.balls)
        for b in msg.balls:
            t_land = float(b.time_at_land.sec) + float(b.time_at_land.nanosec) * 1e-9
            pos_mm, vel_mm_s = self._world_to_schedule(
                (b.landing_position.x, b.landing_position.y,
                 b.landing_position.z),
                (b.landing_velocity.x, b.landing_velocity.y,
                 b.landing_velocity.z))
            self._balls[int(b.id)] = Landing(
                pos_mm=pos_mm, vel_mm_s=vel_mm_s, t_land_abs_s=t_land,
                from_fit=bool(b.landing_from_fit))
        self._advance_correlation()

    def _snapshot_frame(self) -> RobotFrame:
        """The attempt's frozen robot frame, or the identity before any
        snapshot (see `_attempt_robot_frame` in `__init__`)."""
        frame = self._attempt_robot_frame
        return RobotFrame.IDENTITY if frame is None else frame

    def _world_to_schedule(self, pos_world, vel_world):
        """``(pos_mm, vel_mm_s)`` float arrays: a WORLD landing (tracker or
        Ball Butler announcement) in the schedule frame -- world -> robot
        frame with the snapshot (`RobotFrame.to_robot`; the velocity rotates
        only, `vel_to_robot`), then the robot-frame Platform offset
        `_mocap_to_schedule_mm` subtracted from x/y (z and velocity carry no
        offset: it is lateral, plan § 1). With the exact identity snapshot
        the result is bit-for-bit the pre-2026-10-19 ``(x - dx, y - dy, z)``."""
        frame = self._snapshot_frame()
        p = frame.to_robot(np.array([float(pos_world[0]), float(pos_world[1]),
                                     float(pos_world[2])], dtype=float))
        v = frame.vel_to_robot(np.array([float(vel_world[0]),
                                         float(vel_world[1]),
                                         float(vel_world[2])], dtype=float))
        off = self._mocap_to_schedule_mm
        dx, dy = (0.0, 0.0) if off is None else (float(off[0]), float(off[1]))
        pos_mm = np.array([p[0] - dx, p[1] - dy, p[2]], dtype=float)
        return pos_mm, np.array(v, dtype=float)

    def _on_mocap_status(self, msg) -> None:
        """`mocap/status` -> `_robot_frame_settled` only. Absent key or any
        value but '0' leaves/sets True; a quiet topic keeps the last value
        (no staleness refusals invented here)."""
        for kv in msg.values:
            if kv.key == mocap_st.KEY_ROBOT_FRAME_SETTLED:
                self._robot_frame_settled = (str(kv.value).strip() != '0')
                return

    def _on_robot_frame(self, msg) -> None:
        """Cache the latched ``robot_frame`` (mocap_node: position = robot
        origin in world mm, orientation = R robot -> world, published only
        while its fit is OK). Pure compute, no I/O. A malformed pose (zero or
        non-finite quaternion / position) is dropped and the previous frame
        kept -- a bad message is not evidence the robot moved."""
        try:
            p = msg.pose.position
            q = msg.pose.orientation
            stamp_ns = None
            try:
                stamp_ns = (int(msg.header.stamp.sec) * 1000000000
                            + int(msg.header.stamp.nanosec))
            except (AttributeError, TypeError, ValueError):
                stamp_ns = None
            frame = RobotFrame.from_pose(
                (float(p.x), float(p.y), float(p.z)),
                (float(q.x), float(q.y), float(q.z), float(q.w)),
                stamp_ns=stamp_ns)
        except (ValueError, AttributeError, TypeError) as exc:
            self.get_logger().warning(
                'robot_frame message DROPPED (%s) -- keeping the previous '
                'frame' % (exc,))
            return
        self._robot_frame = frame
        self._robot_frame_mono = time.perf_counter()

    def _now_s(self) -> float:
        """Now, in ROS epoch seconds — the clock the announcements' own
        ``throw_time`` is on, and therefore the only clock a "has this release
        happened?" comparison may use (`_advance_correlation`, `_tracker`)."""
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _advance_correlation(self) -> None:
        """Refine every live schedule-ball-id -> tracker-id correlation
        against the latest ``/balls`` snapshot (item 3, plan § 2.7).

        ``jugglebot.ball_possession`` owns the RULE — an identity latch
        resolves only to the track minted for its own announcement
        (`match_announced_track`: source + throw_time), a legacy latch
        (id already known) keeps `latch_announced_ball`
        (shared with `reload_coordinator_node`'s FSM latch), and
        `advance_correlation` runs every per-release queue at once against
        ONE claimed set; this method owns the per-schedule-ball-id state the
        rule threads through."""
        with self._correlation_lock:
            self._advance_correlation_locked(self._now_s())

    def _advance_correlation_locked(self, now_s: float) -> None:
        """`_advance_correlation`'s body, for a caller already holding
        ``_correlation_lock`` (every site that queues a latch). ALL schedule
        balls advance together through `ball_possession.advance_correlation`,
        so one claimed set spans both columns balls: a tracker id latched by
        one schedule ball can never be latched by the other (the 2026-10-02
        fed-columns mis-association, where each ball's re-release latched the
        OTHER ball's flight)."""
        self._correlation = dict(advance_correlation(
            self._raw_balls, robot_name=self._robot_name,
            correlation=self._correlation, now_s=float(now_s),
            in_flight_status=_BALL_STATUS_IN_FLIGHT))

    def _tracker(self, ball_id: int):
        """The executor's tracker callable — keyed by SCHEDULE ball id.

        `/balls` ids are the tracker's OWN (item 3): a schedule ball id must
        first be correlated to one via `_maybe_announce` / `_advance_correlation`
        before a landing can be returned, and then only for the flight
        ACTUALLY IN PROGRESS — the latest announced release that has happened,
        whose id is both IN_FLIGHT and CONFIRMED (a raw IN_FLIGHT status alone
        is time-based and proves nothing — see `_BALL_TRACKING_CONFIRMED`;
        `ball_possession.flight_in_progress` holds the whole rule and the
        reason an earlier latch is never a fallback)."""
        latches = self._correlation.get(int(ball_id))
        if not latches:
            return None
        tracker_id = flight_in_progress(
            self._raw_balls, latches=latches, now_s=self._now_s(),
            in_flight_status=_BALL_STATUS_IN_FLIGHT,
            confirmed_tracking=_BALL_TRACKING_CONFIRMED)
        if tracker_id is None:
            return None
        return self._balls.get(int(tracker_id))

    def _hop_lateral_authority_m(self) -> float:
        """`learner_hop_lateral_authority_mm` in metres, read exactly as
        `learner_lateral_authority_mm` is (no floor, no bound: the executor
        takes its magnitude and `LearnerConfig` refuses a negative value).
        Every executor build and the Learner's build read it here.

        ``learner_lateral_authority_mm <= 0`` (the explicit ``:=0`` re-pin)
        pins the Hop too and returns 0: that re-pin is also what skips the
        session-start frame check (`_frame_check_error`, `_prelevel`) on
        the ground that no lateral command is flown, and a 70 mm Hop command
        against an unverified mocap frame would break that ground."""
        if float(self.get_parameter(
                'learner_lateral_authority_mm').value) <= 0.0:
            return 0.0
        return float(self.get_parameter(
            'learner_hop_lateral_authority_mm').value) / 1000.0

    def _catch_outward_authority_m(self) -> float:
        """`catch_outward_authority_mm` in metres, floored at 0 (a negative
        value is meaningless -- 'outward' is a magnitude bound) and CLAMPED to
        ``ex.CATCH_OUTWARD_AUTHORITY_MAX_MM`` (15) with an ERROR above it
        (BUG-78, owner 2026-11-29). Every executor build and the nomination's
        re-aim figure read the authority here, so a larger value is never
        flown. Clamped, not refused: the nomination already refuses it at goal
        accept (`_nominate`) and a ``ros2 param set`` above it is not applied
        (`_on_set_parameters`), so only a launch override reaches this, and
        refusing a dispatch mid-Attempt would end the Attempt with Balls in
        the air; the smaller re-aim is the safe direction (same shape as
        `_catch_resend_max`). A non-finite value uses the bound."""
        raw = float(self.get_parameter('catch_outward_authority_mm').value)
        cap = float(ex.CATCH_OUTWARD_AUTHORITY_MAX_MM)
        mm = min(max(raw, 0.0), cap) if math.isfinite(raw) else cap
        if mm < raw or not math.isfinite(raw):
            self.get_logger().error(
                'catch_outward_authority_mm %r above the %.0f mm bound '
                '(BUG-78) -- using %.1f' % (raw, cap, mm))
        return mm / 1000.0

    def _catch_inward_authority_m(self) -> float:
        """`catch_inward_authority_mm` in metres, floored at 0 (a magnitude
        bound, like `catch_outward_authority_mm`)."""
        return max(float(self.get_parameter(
            'catch_inward_authority_mm').value), 0.0) / 1000.0

    def _catch_resend_max(self) -> int:
        """`catch_resend_max`, clamped to 0..5 with a WARN outside it -- a
        bound on a cost (solves per catch), never a policy, so an out-of-range
        value is clamped rather than refused."""
        raw = int(self.get_parameter('catch_resend_max').value)
        cap = min(max(raw, 0), 5)
        if cap != raw:
            self.get_logger().warn('catch_resend_max %d outside 0..5 -- using %d'
                                   % (raw, cap))
        return cap

    def _hold_tilt_max_deg(self) -> float:
        """`hold_tilt_max_deg`, clamped to ``(0, tilt_geometry.MAX_TILT_DEG]``
        with a WARN outside it -- same shape as `_catch_resend_max`: a bound
        on the held-catch attitude, not a policy, so an out-of-range launch
        override is clamped rather than refused (this reads at reload-
        announcement time, well after any attempt has been accepted)."""
        raw = float(self.get_parameter('hold_tilt_max_deg').value)
        cap = min(max(raw, 1e-6), float(tg.MAX_TILT_DEG))
        if abs(cap - raw) > 1e-9:
            self.get_logger().warn(
                'hold_tilt_max_deg %.3f outside (0, %.1f] -- using %.3f'
                % (raw, float(tg.MAX_TILT_DEG), cap))
        return cap

    def _columns_feed_site_name(self) -> str:
        """`columns_feed_site`, validated against ``{'P1', 'P2'}`` -- which
        `columns_sites` site a FED columns start feeds (`_run_columns`'s
        R5 sitting 2 generalisation, 2026-10-02). An unknown value falls
        back to the LIVE default ('P1') with an error logged, same shape
        as `_catch_aim_source`: a typo in a launch override must not leave
        the operator with no columns start at all."""
        value = str(self.get_parameter('columns_feed_site').value)
        if value not in ('P1', 'P2'):
            self.get_logger().error(
                "columns_feed_site=%r is not one of ('P1', 'P2') -- using "
                "'P1'" % (value,))
            return 'P1'
        return value

    def _columns_turned_feed_index(self, sites) -> Optional[int]:
        """Index into a turned pair of the Site NEAREST Ball Butler (its
        Base marker C, ``bb/base_frame_pose``, carried world -> robot frame
        with the live ``robot_frame``); a tie (within 1 mm) picks ``0`` (P1).
        ``None`` when either input is missing -- the caller refuses. The
        Platform-offset correction (a few mm) is below the tie band's
        purpose here: only the ORDER of the two distances matters."""
        base = self._bb_base_pose
        frame = self._robot_frame
        if base is None or frame is None:
            return None
        bb = np.asarray(frame.to_robot(np.asarray(base[0], dtype=float)),
                        dtype=float)
        d = [float(np.hypot(float(st.cup_mm[0]) - bb[0],
                            float(st.cup_mm[1]) - bb[1])) for st in sites]
        return 1 if d[1] < d[0] - 1.0 else 0

    def _columns_feed_aim_toward_a_mm(self) -> float:
        """`columns_feed_aim_toward_a_mm`, clamped to ``[0, 40]`` with a
        WARN outside it -- same shape as `_catch_resend_max`: a bound on
        how far Ball Butler's aim is walked off the feed site toward ball
        A's site, not a policy (2026-10-02 sitting 2 margins: 20 mm clears
        at 80/83/73 % vel/acc/jerk, the refusing cliff is 30 mm further
        away on the far side)."""
        raw = float(self.get_parameter('columns_feed_aim_toward_a_mm').value)
        cap = min(max(raw, 0.0), 40.0)
        if abs(cap - raw) > 1e-9:
            self.get_logger().warn(
                'columns_feed_aim_toward_a_mm %.3f outside [0, 40] -- using '
                '%.3f' % (raw, cap))
        return cap

    def _columns_feed_bb_bias_mm(self) -> Tuple[float, float]:
        """`columns_feed_bb_bias_mm`, clamped per-axis to ``[-60, 60]`` with
        a WARN outside it -- same shape as `_columns_feed_aim_toward_a_mm`:
        where Ball Butler's own ball actually lands relative to the point
        it is asked to hit (``bias = landing - request``, schedule frame;
        `tools/probes/feed_lateral_miss.py` read ``[+25.8, +27.3]`` mm on the
        2026-10-04 L3 bag, n=14; A2's hand analysis of the same feeds, a
        cross-check by a different script, gave ``(+29, +25)``). A malformed value (not a
        finite 2-element array) is REFUSED (ERROR) and ``(0.0, 0.0)`` is
        used -- never a silently-carried-forward prior value, same rule
        `trajectory_node._apply_level_trim_param` applies to its own
        ``[x, y]`` parameter."""
        raw = self.get_parameter('columns_feed_bb_bias_mm').value
        try:
            bx_raw, by_raw = float(raw[0]), float(raw[1])
        except (TypeError, ValueError, IndexError):
            self.get_logger().error(
                'columns_feed_bb_bias_mm %r is not a 2-element array -- '
                'using [0.0, 0.0]' % (raw,))
            return (0.0, 0.0)
        if not (math.isfinite(bx_raw) and math.isfinite(by_raw)):
            self.get_logger().error(
                'columns_feed_bb_bias_mm %r is not finite -- using '
                '[0.0, 0.0]' % (raw,))
            return (0.0, 0.0)
        bx = min(max(bx_raw, -60.0), 60.0)
        by = min(max(by_raw, -60.0), 60.0)
        if abs(bx - bx_raw) > 1e-9 or abs(by - by_raw) > 1e-9:
            self.get_logger().warn(
                'columns_feed_bb_bias_mm %r outside +-60 mm per axis -- '
                'using [%.3f, %.3f]' % (raw, bx, by))
        return (bx, by)

    def _on_bb_aim_learner_status(self, msg) -> None:
        """`bb/aim_learner_status` (latched; ball_butler_node republishes it
        after every Feed it learns from): WARN when it reads ON and
        `columns_feed_bb_bias_mm` is non-zero. The learner already moves Ball
        Butler's aim by the Feed error this bias walks the Catch prior by, so
        the two would integrate one error twice; the bias must be [0, 0]."""
        words = (getattr(msg, 'data', '') or '').split()
        self._bb_aim_learner_on = bool(words) and words[0] == 'ON'
        if not self._bb_aim_learner_on:
            return
        bx, by = self._columns_feed_bb_bias_mm()
        if bx != 0.0 or by != 0.0:
            self.get_logger().warn(
                'columns_feed_bb_bias_mm is [%.1f, %.1f] while Ball Butler\'s aim '
                'learner is ON: both correct the same Feed error -- set it to '
                '[0, 0]' % (bx, by))

    def _warn_bias_with_aim_learner(self, bias) -> None:
        """At the Feed's own bias read: WARN, once per goal (the flag is reset
        in `_start_pattern_body`), when the cached aim-learner status is ON
        and the bias applied is non-zero (`_on_bb_aim_learner_status`)."""
        if (bias is None or not self._bb_aim_learner_on
                or (bias[0] == 0.0 and bias[1] == 0.0)
                or self._bb_bias_warned_this_goal):
            return
        self._bb_bias_warned_this_goal = True
        self.get_logger().warn(
            'Feed aimed with columns_feed_bb_bias_mm [%.1f, %.1f] while Ball '
            'Butler\'s aim learner is ON: both correct the same Feed error -- '
            'set it to [0, 0]' % (bias[0], bias[1]))

    def _catch_aim_source(self) -> str:
        """The validated ``catch_aim_source`` parameter. An unknown value
        falls back to the LIVE default (:data:`executor.AIM_TRACKER`) with an
        error logged, rather than refusing the attempt: a typo in a launch
        override must not leave the operator with no catch at all, and the
        default is the only value a session can fly without having chosen
        it — falling back to the OTHER arm of an A/B would fly a policy the
        runsheet does not name."""
        value = str(self.get_parameter('catch_aim_source').value)
        if value not in ex.AIM_SOURCES:
            self.get_logger().error(
                'catch_aim_source=%r is not one of %s — using %r'
                % (value, list(ex.AIM_SOURCES), ex.AIM_TRACKER))
            return ex.AIM_TRACKER
        return value

    def _planner_mode(self) -> str:
        """The validated ``planner_mode`` parameter (``uc.PLANNER_MODES``).
        Refuses by name: a typo would silently select the other planner,
        so there is no fall-back."""
        value = str(self.get_parameter('planner_mode').value)
        if value not in uc.PLANNER_MODES:
            raise ValueError('planner_mode=%r is not one of %s'
                             % (value, list(uc.PLANNER_MODES)))
        return value

    def _carry_zvd(self) -> bool:
        """The validated ``carry_zvd`` parameter (a bool; every InstallSegment request read it here, never the yaml directly)."""
        value = self.get_parameter('carry_zvd').value
        if not isinstance(value, bool):
            raise ValueError('carry_zvd=%r is not a bool' % (value,))
        return value

    def _on_traj_status(self, msg) -> None:
        """Cache the latest `trajectory/status` for `_run_one_ball`'s
        limits check and the R3 ladder's `levelled`/`in_trajectory_mode`
        fields (`_observations`, item 6). Perf-stamped like every other
        freshness-gated cache in this node."""
        self._traj_status = msg
        self._traj_status_mono = self._obs_clock()

    def _traj_release_acc_step(self) -> bool:
        """trajectory_node's LIVE release shape (C-HAND-5, its
        ``release_acc_step`` parameter) off the latest ``trajectory/status``:
        ``'true'`` / ``'false'``; ``''`` (no status yet, an old publisher or a
        stale interface build) = the module default, today's behaviour. A
        value that is stale by one status period is caught by the request's
        assertion (``RELEASE_ACC_STEP``), never planned silently."""
        raw = str(getattr(self._traj_status, 'release_acc_step', '') or '')
        if raw in ('true', 'false'):
            return raw == 'true'
        return bool(uc.RELEASE_ACC_STEP)

    def _warn_if_release_shape_unconfirmed(self, where: str) -> None:
        """ONE warning when the release shape in use is the module default
        because trajectory_node did not confirm it: no status yet, an empty
        ``release_acc_step`` field (old publisher / stale interfaces build) or
        a status older than `_TRAJ_STATUS_STALE_S`. Visibility only: what is
        planned is unchanged and nothing is refused here (the first request's
        ``RELEASE_ACC_STEP`` refusal is the enforcement)."""
        raw = str(getattr(self._traj_status, 'release_acc_step', '') or '')
        mono = self._traj_status_mono
        age = self._obs_clock() - mono
        if mono <= 0.0:
            why = 'no trajectory/status received yet'
        elif age >= _TRAJ_STATUS_STALE_S:
            why = 'last trajectory/status is %.1f s old' % age
        elif raw not in ('true', 'false'):
            why = 'trajectory/status release_acc_step field is empty'
        else:
            return
        self.get_logger().warning(
            'release shape not confirmed by trajectory_node (%s, %s): '
            'assuming release_acc_step=%s' % (
                where, why,
                'true' if self._traj_release_acc_step() else 'false'))

    def _release_acc_step(self) -> bool:
        """The release shape every plan this node makes or requests uses
        (FEAT-77): the goal's latch while a goal is starting or running (so the
        nomination, the first-cycle check and every install / check request
        of one Attempt agree), else the live value (``skills/nominate`` /
        ``skills/check`` between Attempts rehearse what the NEXT goal will
        latch)."""
        latched = self._release_acc_step_goal
        # `_attempt_running`'s three facts read LOCK-FREE (single attribute
        # reads): this is called from request builders that may already hold
        # the non-reentrant `_reload_lock`.
        live_goal = (self._goal_starting or self._executor is not None
                     or getattr(self, '_reload_ctx', None) is not None
                     or getattr(self, '_magazine_ctx', None) is not None)
        if latched is not None and live_goal:
            return latched
        return self._traj_release_acc_step()

    def _on_mocap(self, msg) -> None:
        """`rigid_body_poses` freshness (the R3 ladder's `mocap_fresh`, item
        6 — is the mocap graph publishing AT ALL) PLUS a bounded buffer of
        the `Platform` body's position (plan `cup-contact-contract.md` § 1,
        the session-start frame check) — the one per-body read this node
        makes, mirroring `reload_coordinator_node`'s toss positioning
        cross-check (`_on_mocap` there). Stored as a WORLD point: x/y as
        published, z with `mocap_interface`'s platform shift
        (`hw.GEOM_INITIAL_HEIGHT_MM`, subtracted from every non-base body)
        added back, so `_frame_check` can carry it world -> robot frame
        through the attempt's snapshot (frame/units note on
        `_FRAME_CHECK_WINDOW_S`, 2026-10-19). No transform here: the snapshot
        is chosen at the check, not at receive."""
        self._mocap_mono = self._obs_clock()
        for body in msg.bodies:
            if body.name == 'Platform':
                p = body.pose.pose.position
                t_frame = self._frame_clock()
                self._platform_mocap_xyz.append(
                    (t_frame, float(p.x), float(p.y),
                     float(p.z) + float(hw.GEOM_INITIAL_HEIGHT_MM)))
                o = body.pose.pose.orientation
                self._platform_mocap_quat.append(
                    (t_frame, float(o.x), float(o.y), float(o.z), float(o.w)))
                break

    def _on_commanded_position(self, msg) -> None:
        """`trajectory/commanded_position`: the platform's live commanded
        (x, y, z) in STOW mm — restated from
        `reload_coordinator_node._on_commanded_position` (same NaN-drop
        discipline: a poisoned pose must never seed a pre-level move).
        `_prelevel` (item 7) and the magazine start are the readers, both
        through `_live_commanded_position` on `_commanded_clock`."""
        p = (float(msg.x), float(msg.y), float(msg.z))
        if not all(math.isfinite(v) for v in p):
            self.get_logger().error(
                'trajectory/commanded_position %r is non-finite — DISCARDED'
                % (p,))
            return
        self._commanded_pos_mm = p
        self._commanded_pos_mono = self._commanded_clock()
        # Session-start frame check's own at-rest window (plan
        # `cup-contact-contract.md` § 1) — xy only, same buffer shape as
        # `_platform_mocap_xyz` (xy only: the command is robot-frame already).
        self._commanded_xy_hist.append((self._frame_clock(), p[0], p[1]))

    def _live_commanded_position(self, now: float):
        """The live commanded platform (x, y, z) mm, or ``None`` when absent
        or stale — fail-closed, same shape as
        `reload_coordinator_node._live_commanded_position`."""
        pos = self._commanded_pos_mm
        mono = self._commanded_pos_mono
        if pos is None or mono <= 0.0 or (now - mono) >= _TRAJ_STATUS_STALE_S:
            return None
        return pos

    def _on_link_status(self, msg) -> None:
        """`/link_status` -> `sched_refused` only (2026-09-18).

        The bridge publishes the can-bridge heartbeat's ``sched_refused`` as a
        ``KeyValue`` at 10 Hz; it counts the times the firmware REFUSED a
        streamed lane's promotion and LATCHED the hold instead — after which
        the guard measures the refused command against the encoder and the
        deviation grows with every knot the plan walks on
        (``executor.LANE_REFUSED``, and ``leg_interp.cpp:497-520`` /
        ``:1226-1228`` for the firmware's side of it).

        Absent or unparseable key -> the cache is left UNOBSERVED (-1), which
        reads as "no refusal": the alternative (treating an unreadable
        diagnostic as a refusal) would end every attempt on a bridge that
        simply has an older wire format, and the value is defence in depth
        behind the lane SIZING (`_opening_rest_period`), not the only thing
        keeping the hand inside the envelope.
        """
        now = time.perf_counter()
        for kv in getattr(msg, 'values', ()):
            key = getattr(kv, 'key', '')
            if key == 'lane_recovery':
                self._lane_recovery = str(kv.value).strip() or 'idle'
                continue
            if key == 'lane_recovery_stage':
                self._lane_recovery_stage = str(kv.value).strip()
                continue
            if key == 'sched_hold_latched':
                try:
                    self._sched_hold_latched = int(float(kv.value))
                except (TypeError, ValueError):
                    pass
                continue
            if key == 'fault_state':
                self._guard_fault_state = str(kv.value).strip()
                self._guard_fault_state_mono = now
                continue
            if key in ('fwd_hold_active_hand', 'fwd_hold_active_legs'):
                grp = 'hand' if key.endswith('hand') else 'legs'
                try:
                    act = 1 if int(float(kv.value)) else 0
                except (TypeError, ValueError):
                    continue
                if act and not self._fwd_hold_active[grp]:
                    self._fwd_hold_rises += 1
                    self._sched_refused_rise_mono = now
                    self.get_logger().warning(
                        'the stream forwarder is HOLDING the %s lane group at a firmware STOP '
                        '(fwd_hold_active_%s rose): treated as a refused lane' % (grp, grp))
                self._fwd_hold_active[grp] = act
                continue
            if key != 'sched_refused':
                continue
            try:
                value = int(float(kv.value))
            except (TypeError, ValueError):
                continue
            if 0 <= self._sched_refused < value:
                self._sched_refused_rise_mono = now
            self._sched_refused = value
            self._sched_refused_mono = now
        self._lane_latch_watch()

    def _lane_latch_watch(self) -> None:
        """T2 (Unit C2): one sample of the latch bit per `/link_status`.

        Counts consecutive samples with the bit up; a latch with NO executor
        running (go_home, GUI, a goal that already ended) is invisible to T1,
        so after `_LANE_AUTO_SAMPLES` of them (~0.3 s at 10 Hz) ask the
        bridge to recover it. The bit falling re-arms the once-per-episode
        trigger. Never blocks (the request is `call_async`)."""
        if self._sched_hold_latched != 1:
            self._lane_latch_samples = 0
            self._lane_auto_fired = False
            return
        self._lane_latch_samples += 1
        if (self._lane_latch_samples >= _LANE_AUTO_SAMPLES
                and self._executor is None):
            self._request_lane_recovery('latch persisted %d samples with no '
                                        'executor' % self._lane_latch_samples)

    def _request_lane_recovery(self, why: str) -> bool:
        """Ask the bridge to recover a latched lane -- at most ONCE per latch
        episode (T1 and T2 share the flag). True when a request went out.

        Service unavailable -> ONE error line and today's behaviour (hold
        only). Never blocks: `call_async`, result logged by
        `_on_lane_recovery_done`."""
        with self._lane_auto_lock:
            if self._lane_auto_fired or self._lane_recovery == 'in_progress':
                return False
            self._lane_auto_fired = True
        if not self._lane_recovery_cli.service_is_ready():
            if not self._lane_cli_unavail_logged:
                self._lane_cli_unavail_logged = True
                self.get_logger().error(
                    'lane latched (%s) but recover_lane is unavailable -- '
                    'hold only; DEACTIVATE then ACTIVATE (IDLE then '
                    'TRAJECTORY in the GUI) to clear it' % why)
            return False
        future = _call_service(self._lane_recovery_cli, Trigger.Request())
        future.add_done_callback(
            lambda fut, w=why: self._on_lane_recovery_done(fut, w))
        return True

    def _on_lane_recovery_done(self, future, why: str) -> None:
        """The ONE line for a `_request_lane_recovery` call (one call site per
        severity -- Foxy rclpy). `success` means the bridge ran (or declined)
        the recovery; its stage lines are the bridge's own."""
        try:
            res = future.result()
        except Exception as exc:                                  # noqa: BLE001
            res = SimpleNamespace(success=False, message='call raised: %s' % (exc,))
        if bool(getattr(res, 'success', False)):
            self.get_logger().info(
                'lane recovery (%s): %s' % (why, res.message))
        else:
            self.get_logger().error(
                'lane recovery (%s) FAILED: %s -- fallback: DEACTIVATE then '
                'ACTIVATE (IDLE then TRAJECTORY in the GUI)'
                % (why, res.message))

    def _hand_lane_refused(self, now: float) -> bool:
        """Has the firmware refused a streamed lane (legs or hand -- the
        counter is shared) since this attempt
        started? ``_sched_refused`` past the latched baseline, on a FRESH
        sample. Staleness is not itself a refusal — a stale `/link_status`
        means the bridge stopped publishing, which the ladder's own
        `in_trajectory_mode`/`levelled` rows already end the attempt on one
        level up (both ride `trajectory/status`, whose own publisher needs the
        same graph)."""
        fresh = (self._sched_refused_mono > 0.0
                 and (now - self._sched_refused_mono) < _TRAJ_STATUS_STALE_S)
        # FW 56: a forwarder hold that ROSE since the attempt started is a refused lane in
        # effect (the firmware STOPPED the group; the held group is withheld from the plan).
        if fresh and self._fwd_hold_rises > self._fwd_hold_rises_at_start:
            return True
        if self._sched_refused_at_start < 0 or self._sched_refused < 0:
            return False
        if not fresh:
            return False
        return self._sched_refused > self._sched_refused_at_start

    def _guard_latched(self, now: float) -> bool:
        """BUG-68: is the Teensy guard latched (`/link_status` `fault_state`
        not NONE/UNKNOWN/'') on a FRESH sample? Same staleness rule as
        `_hand_lane_refused`; absent or stale reads as not latched (fail
        open: a bridge without the key must not end every attempt)."""
        if (self._guard_fault_state_mono <= 0.0
                or (now - self._guard_fault_state_mono)
                >= _TRAJ_STATUS_STALE_S):
            return False
        return self._guard_fault_state not in ('NONE', 'UNKNOWN', '')

    def _on_bb_heartbeat(self, msg) -> None:
        """Cache Ball Butler's own state (R4 reload C1, 2026-09-28) —
        `_maybe_fire_reload_throw` reads it every tick to decide when to
        fire `bb/throw_at_target`, and `_check_reload_timeout` names it in
        `ABORTED_BB_NOT_READY` on a timeout. Never blocks (no service calls
        here): same reason every other subscription on `_sub_cbgroup` is a
        plain cache update."""
        self._bb_state = int(getattr(msg, 'state', 0))
        self._bb_ball_in_hand = bool(getattr(msg, 'ball_in_hand', False))
        self._bb_connected = bool(getattr(msg, 'connected', False))
        self._bb_heartbeat_mono = time.perf_counter()
        # A reload that sent `bb/reload` must see BB LEAVE IDLE before an IDLE
        # heartbeat counts as "ready": the 2026-09-28 21:41 sitting fired the
        # throw ~20 ms after `bb/reload` answered, on a heartbeat still
        # reporting the IDLE from BEFORE the ball check began (the check's
        # first CHECKING_BALL heartbeat arrived 73-121 ms later, bag
        # 2026-09-28_21-41-10). Plain attribute write on the live ctx; the
        # tick reads it under `_reload_lock`.
        with self._reload_lock:
            ctx = self._reload_ctx
            if (ctx is not None and ctx.phase == 'await_bb_idle'
                    and self._bb_state != int(proto.BallButlerStates.IDLE)):
                ctx.bb_left_idle = True

    def _bb_heartbeat_fresh(self) -> bool:
        """True when the cached Ball Butler heartbeat is recent enough to act on."""
        return (self._bb_heartbeat_mono > 0.0
                and time.perf_counter() - self._bb_heartbeat_mono
                <= _BB_HEARTBEAT_FRESH_S)

    def _bb_state_name(self) -> str:
        """The cached `_bb_state` as a `BallButlerStates` member name, for
        `ABORTED_BB_NOT_READY(<name>, ...)` — mirrors
        `teensy_bridge_node._bb_outcome_text`'s own fallback shape for a
        value outside the enum."""
        try:
            return proto.BallButlerStates(int(self._bb_state)).name
        except ValueError:
            return 'UNKNOWN(%d)' % (int(self._bb_state),)

    def _on_bb_throw_outcome(self, msg) -> None:
        """`bb/throw_outcome` (R4 reload C3, 2026-09-28): the firmware's
        terminal CMD_RESULT for a reload throw, relayed by
        `ball_butler_node._on_throw_result` as a `String` whose LEADING
        TOKEN is the `BallButlerCommandOutcome` member name (that node's own
        `_bb_outcome_text` builds it as ``"NAME (axis=..., detail1=...)"``).

        Compared against the enum member NAME, never a substring of the
        sentence (plan § 0's precondition-refusal discipline) — a token
        that is not ``OK`` while this attempt is `await_announcement` ends
        it THIS tick: the 2026-09-27 22:37 sitting waited out the full
        `RELOAD_ANNOUNCE_TIMEOUT_S`-bounded deadline (4.6 s) for an
        announcement a `THROW_REJECTED_BAD_STATE` throw was never going to
        produce (BB never threw — `_on_announcement`'s own contract is that
        a `ThrowAnnouncement` only ever follows a real release), when the
        firmware had already told us the outcome.

        Reload throws are the only ones this node ever asks Ball Butler
        for, but `bb/throw_outcome` is a NODE-WIDE topic (calibration
        throws / a future consumer share it) — gating on
        ``phase == 'await_announcement'`` OR `_reload_throw_inflight` means a
        message this attempt never asked for is ignored, not misattributed.

        The second gate is the announced-then-refused case: `ball_butler_node`
        announces at dispatch (the Teensy's CMD_RESULT is TERMINAL — `OK`
        arrives only once the ball has left, so an announcement gated on it
        would come after the flight began and starve `compile_reload` of its
        pre-tilt lead), so on 2026-09-27 every rejected throw was announced
        first and refused 20 ms later. A schedule compiled from such an
        announcement is waiting at the receive attitude for a ball that is
        not coming; the outcome ends it through its rest tail.

        ``THROW_ABORTED_NOT_SETTLED`` (Ball Butler's yaw-settle abort) FAILS
        CLOSED like every other non-``OK`` token: the attempt ends
        ``REJECTED_BB(THROW_ABORTED_NOT_SETTLED)``. A once-per-attempt retry
        (R5, 2026-09-30) was retired 2026-11-01 (BUG-6): it was dead in the
        field, because the announcement swap retires the `reload` ctx before
        Ball Butler's terminal verdict arrives (bb-self-cancel finding F1).
        A yaw-settle false positive therefore costs one attempt.

        BUG-2 (2026-11-01, throw identity): the String may END with
        `` release_wall_s=<epoch>`` (`throw_identity.tag_message`, the
        goal's absolute release instant). While a reload throw is in
        flight, a verdict whose suffix lies outside the window this attempt
        recorded at `_fire_reload_throw` (`_bb_throw_release_window`,
        `throw_identity.release_window`) reports a DIFFERENT throw: it is
        logged and dropped before any of the paths below run (no end, no
        retry, `_bb_pending_release_mono` kept). A verdict without a suffix,
        or arriving with no window recorded, takes the paths below exactly
        as before.

        ``THROW_ABORTED_BY_HOST`` (2026-10-13, phantom-catch guard): BB
        dropped the throw on a host cancel. It is ignored ONLY when no
        attempt waiting on that ball is still live (`_bb_throw_awaited_live`
        false) -- the echo of our own `_maybe_cancel_bb_throw` on an end
        path, which always makes its end visible before sending the
        cancel. Arriving while such an attempt IS live, it ends it
        ``REJECTED_BB(THROW_ABORTED_BY_HOST)`` like any other NOT-thrown
        verdict, so JB never runs a CATCH for a ball that will not come.
        Every acted-on verdict also drops `_bb_pending_release_mono`: the
        throw is already dead, nothing is left to cancel."""
        token = str(getattr(msg, 'data', '')).split(' ', 1)[0]
        if token == proto.BallButlerCommandOutcome.OK.name:
            return
        by_host = (token
                   == proto.BallButlerCommandOutcome.THROW_ABORTED_BY_HOST.name)
        with self._reload_lock:
            ctx = self._reload_ctx
            reloading = ((ctx is not None and ctx.phase == 'await_announcement')
                         or self._reload_throw_inflight)
            # BUG-2: a verdict that carries the identity of a DIFFERENT throw
            # (a late verdict from the previous attempt) is logged and
            # dropped -- never ends this attempt, never retries, never
            # clears the pending-release record. No suffix = today's path.
            if reloading and not ti.verdict_matches(
                    getattr(msg, 'data', ''), self._bb_throw_release_window):
                self.get_logger().info(
                    'bb/throw_outcome ignored: it reports a different throw '
                    'than this attempt asked for (%s)'
                    % (str(getattr(msg, 'data', '')),))
                return
            # Phantom-catch guard (2026-10-13 22:29 launch): BY_HOST is
            # ignored ONLY as the echo of an end that already happened (our
            # own `_maybe_cancel_bb_throw` on an end path -- every end path
            # makes its end visible here before it sends the cancel). While
            # an attempt waiting on that ball is still live, BY_HOST is a
            # NOT-thrown verdict like any other: the ball is not coming, so
            # the attempt ends below instead of running its CATCH against an
            # empty sky (the owner watched REST -> CATCH -> REST run on
            # after every cancelled throw).
            if by_host and not self._bb_throw_awaited_live():
                return
        if not reloading:
            return
        # A NOT-thrown verdict: the dispatched throw is dead (aborted,
        # refused, or dropped on a cancel), so nothing is left for an end
        # path's `_maybe_cancel_bb_throw` to cancel -- drop the record
        # rather than send BB a cancel for a throw it already discarded.
        with self._bb_cancel_lock:
            self._bb_pending_release_mono = None
        end_code = 'REJECTED_BB(%s)' % (token,)
        self._end_attempt(end_code, end_code)

    def _on_hand_telemetry(self, msg):
        """Track the hand's live position and possession evidence — the same
        tri-state `reload_coordinator_node._on_hand_telemetry` feeds into
        `ball_possession.HandBallSensorSource`. `pos_meas`/`pos_cmd` and the
        perf stamp feed the R3 ladder's `hand_fresh` (`_observations`,
        item 6); `_possession_evidence` is unused at R2
        beyond logging but IS the R3 ladder's `ball_evidence` and outcome
        capture's `observer` read (`_ball_evidence`) — one value, two
        readers, stored directly here rather than standing up the source's
        full arrival/retention state machine for a value nothing else
        consumes."""
        self._hand_pos_meas = float(getattr(msg, 'pos_meas', 0.0))
        self._hand_pos_cmd = float(getattr(msg, 'pos_cmd', 0.0))
        self._hand_telemetry_mono = self._hand_clock()
        valid = bool(getattr(msg, 'ball_held_valid', False))
        raw = getattr(msg, 'ball_held_raw', None)
        if not valid or raw is None:
            self._possession_evidence = ball_possession.EVIDENCE_UNKNOWN
        else:
            self._possession_evidence = (
                ball_possession.EVIDENCE_SEATED if bool(raw)
                else ball_possession.EVIDENCE_EMPTY)
        # The DEBOUNCED bit feeds the precondition ladder (2026-09-16): the raw
        # bit is right for release/catch EDGES (the debounce lags a departing
        # ball by ~240 ms, ball_possession.py) but it chatters while the hand
        # moves — two of the sitting's three REJECTED_NO_BALL refusals were a
        # single raw-sample carry-flicker during the post-hold park motion with
        # the debounced bit True throughout. A fresh THROW asks "is a ball
        # seated", a state question the debounced bit answers.
        held = getattr(msg, 'ball_held', None)
        if not valid or held is None:
            self._possession_evidence_stable = ball_possession.EVIDENCE_UNKNOWN
        else:
            self._possession_evidence_stable = (
                ball_possession.EVIDENCE_SEATED if bool(held)
                else ball_possession.EVIDENCE_EMPTY)
        # MISSED_CATCH's own history (R5 sitting 4, `report_a1.md` Q3/brief
        # item 3): one entry per callback, O(1), on THIS node's wall clock
        # (the schedule's own clock -- `_PendingCatch`'s window is stamped
        # on it, never `time.perf_counter()`). `maxlen` is the memory bound;
        # the deque is additionally trimmed by AGE so `_seat_window`'s
        # coverage check means what it says regardless of this topic's rate.
        t_wall = self.get_clock().now().nanoseconds / 1e9
        with self._hand_hist_lock:
            self._hand_telemetry_hist.append((
                t_wall, valid,
                (bool(raw) if (valid and raw is not None) else None),
                (bool(held) if (valid and held is not None) else None),
                float(getattr(msg, 'vel_ff_cmd', 0.0)),
                float(getattr(msg, 'vel_meas', 0.0)),
                # BUG-183: the Cup sensor READ this sample carries (the
                # bridge polls it every 20 ms; the 100 Hz telemetry repeats
                # each read), so `_seat_window` can count distinct reads.
                (_read_stamp_s(getattr(msg, 'ball_held_stamp', None))
                 if valid else None)))
            while (self._hand_telemetry_hist
                  and self._hand_telemetry_hist[0][0]
                     < t_wall - _SEAT_WINDOW_HIST_S):
                self._hand_telemetry_hist.popleft()

    def _observations(self, t_abs_s: float) -> Observations:
        """The R3 precondition ladder's snapshot of the whole machine at one
        instant (item 6; fields per `executor.Observations`'s docstring).

        Staleness is judged on THIS node's own perf clock (`_obs_clock` for
        mocap, status and the last install, `_hand_clock` for the Hand,
        both `time.perf_counter` in production) — the SAME monotonic
        domain each cache is stamped in — never on
        ``t_abs_s`` (the schedule's own wall clock, read off
        `self.get_clock()` in `_on_tick`/`_svc_check`, which may carry a
        CAN-offset the perf-clock caches know nothing about).

        Fed to BOTH the executor's ``observations=`` and, via
        `_ball_evidence`, its ``observer=`` — one builder, no second copy of
        the evidence read.
        """
        now = self._obs_clock()
        mocap_fresh = (self._mocap_mono > 0.0
                       and (now - self._mocap_mono) < _MOCAP_STALE_S)
        status_fresh = (self._traj_status_mono > 0.0
                        and (now - self._traj_status_mono)
                        < _TRAJ_STATUS_STALE_S)
        levelled = bool(status_fresh
                        and self._traj_status.gravity_correction_loaded)
        in_trajectory_mode = bool(status_fresh
                                  and self._traj_status.mode == 'TRAJECTORY')
        # BUG-68: the orchestrator publishes control mode 'ERROR' only on a
        # real FAULT (`state_machine`: a guard-only latch keeps the streaming
        # mode, an operator disarm blanks it to ''), so on a FRESH status it
        # names the fault that `in_trajectory_mode` would call a mode change.
        machine_fault = bool(status_fresh
                             and self._traj_status.mode == 'ERROR')
        hand_fresh = (self._hand_telemetry_mono > 0.0
                     and (self._hand_clock() - self._hand_telemetry_mono)
                     < _HAND_STATE_STALE_S)
        # NO hand-POSITION predicate here (RETIRED 2026-09-16, owner
        # decision). `REJECTED_HAND_NOT_PARKED` used to be built from
        # `pos_meas` against `pos_cmd` AND against the ACTIVATE park, and on
        # 2026-09-16 it refused nine schedules at skill 0 on a hand that was
        # genuinely parked: the bridge's `pos_cmd` echo had gone stale at
        # +0.5639 rev across an ACTIVATE re-park while `pos_meas` read
        # +0.0001. The honest enforcement point for "the plan's hand seed is
        # not where the hand is" is the SEED, and it now RECONCILES rather
        # than refuses (`trajectory_node._cycle_start_state`) — the opening
        # REST carries the hand home — from ANY position, over a period SIZED
        # to the firmware's resume-and-follow envelope
        # (`_opening_rest_period` / `schedule.floor_lift_s`), which is the
        # part that was missing when a REST handed 9.63 rev E-STOPPED the
        # machine three times on 2026-09-18. (That day's first answer, a
        # blocking `/park_hand` before the pre-level plus a PARK-BAND
        # precondition, lasted one day: the band was measured against the
        # ACTIVATE park at 0.0 rev while a schedule's REST leaves the hand at
        # `sites.REST_HAND_REV` = 0.3071 rev, so it refused every attempt
        # after the first by construction.) The ladder still has no hand
        # POSITION row: homing is an ACTION, not a refusal. `hand_fresh`
        # stays, and now carries the sizing too — a window sized from a stale
        # encoder is the same defect as a seed reconciled against one.
        # D2: go_home / go_to_pose / hold install a NON-cycle plan and leave
        # the mode at TRAJECTORY, so `in_trajectory_mode` cannot see them;
        # `cycle_active` (False once a non-cycle plan is active) can -- but
        # only on a status received well AFTER this node's last accepted
        # install (a 5 Hz status stamped just after it can predate the swap).
        plan_superseded = bool(
            status_fresh
            and self._last_install_mono > 0.0
            and self._traj_status_mono
            > self._last_install_mono + _SUPERSEDE_STATUS_SETTLE_S
            and not bool(getattr(self._traj_status, 'cycle_active', True)))
        return Observations(
            mocap_fresh=mocap_fresh, hand_fresh=hand_fresh,
            levelled=levelled, ball_evidence=self._possession_evidence_stable,
            in_trajectory_mode=in_trajectory_mode,
            machine_fault=machine_fault,
            # `/link_status` stamps `_sched_refused_mono` on the raw
            # perf clock, so its judge reads that clock, not `_obs_clock`.
            hand_lane_refused=self._hand_lane_refused(time.perf_counter()),
            guard_latched=self._guard_latched(time.perf_counter()),
            guard_fault=self._guard_fault_state,
            robot_frame_known=self._robot_frame is not None,
            # Accept-time only: the per-attempt frame is FROZEN at the snapshot,
            # so a mid-attempt unsettle (a transient marker loss clearing the
            # window, or a bias step over 5 mm) must not END a running attempt
            # - the owner's rule that a later loss WARNs rather than refuses.
            robot_frame_settled=(self._robot_frame_settled
                                 or self._attempt_running()),
            plan_superseded=plan_superseded)

    def _ball_evidence(self, ball_id: int, t_abs_s: float) -> str:
        """The executor's ``observer`` callable (item 6): the live possession
        evidence from the RAW sensor bit — one hand sensor, ``ball_id`` unused
        (there is exactly one cup). Raw, not debounced, on purpose: this read
        detects release and catch EDGES, and the debounce lags a departing
        ball by ~240 ms (ball_possession.py). The ladder's SEATED precondition
        reads the debounced twin instead (`_observations`, 2026-09-16)."""
        return self._possession_evidence

    @property
    def _catch_time_offset_s(self) -> float:
        """The DEBUG catch-time offset in seconds, read fresh per executor
        build (so per goal).  A value outside +/-40 ms is IGNORED (0.0) with
        a log -- one line of guard, never clamped to the edge: an offset the
        operator did not ask for is worse than none."""
        try:
            ms = float(self.get_parameter(_CATCH_TIME_OFFSET_PARAM).value)
        except Exception:                                     # noqa: BLE001
            return 0.0
        if not math.isfinite(ms) or abs(ms) > _CATCH_TIME_OFFSET_MAX_MS:
            if ms not in self._catch_offset_bad_logged:
                self._catch_offset_bad_logged.add(ms)
                self.get_logger().error(
                    '%s=%r is outside +/-%.0f ms -- IGNORED (offset 0)'
                    % (_CATCH_TIME_OFFSET_PARAM, ms,
                       _CATCH_TIME_OFFSET_MAX_MS))
            return 0.0
        return ms / 1000.0

    def _contact_time(self, t0_s: float, t1_s: float) -> Optional[float]:
        """The executor's ``contact_probe``: the wall stamp of the first
        hand-velocity KICK in ``[t0_s, t1_s]`` -- measured velocity more than
        ``_CONTACT_KICK_REV_S`` below the commanded feedforward while the
        cup is not rising (the ball striking a descending cup pushes it
        down; the detector the 2026-10-21 bag analysis used,
        ``scratchpad/hand/smooth/catch_metrics.py``).  ``None`` when the
        history does not cover the span or no sample qualifies.  Online and
        passive: the 4 s ring is already held; nothing reads this for a
        decision."""
        with self._hand_hist_lock:
            hist = list(self._hand_telemetry_hist)
        if not hist or hist[0][0] > float(t0_s) or hist[-1][0] < float(t1_s):
            return None
        for entry in hist:
            t, valid, _raw, _held, vff, vmeas = entry[:6]
            if (valid and float(t0_s) <= t <= float(t1_s)
                    and vmeas - vff < -_CONTACT_KICK_REV_S and vff < 1.0):
                return float(t)
        return None

    def _seat_window(self, t0_s: float, t1_s: float
                     ) -> Optional[SeatWindow]:
        """The executor's ``seat_window`` callable (R5 sitting 4,
        2026-10-04 evening, `report_a1.md` Q3/brief item 3): a SAMPLE-
        COMPLETE possession count over ``[t0_s, t1_s]`` on the schedule's
        own wall clock, from `_hand_telemetry_hist`.

        ``None`` when the buffer does not COVER the window -- its oldest
        sample is already after ``t0_s`` (history has not reached back
        that far, or was trimmed/empty), or its newest is still before
        ``t1_s`` (this tick is asking before the telemetry for the window's
        own close has arrived). Both read as BLIND to the caller (no
        verdict either way) rather than a false miss. A SEATED sample
        counts on the RAW bit ONLY (B1c, R5 sitting 4: the debounced
        `held` twin still goes into the ring buffer below, for the
        operator line / diagnostics, but it is not counted here -- against
        the real raw-bit sequences in `missed_catch_20261004.csv`, `held`'s
        debounce lingers ~0.14 s past the PREVIOUS ball's release, inside
        this catch's own window, and vetoed every one of 14 genuine
        misses. `held` is derived from `raw` and never seats before it, so
        counting raw alone loses no sensitivity to a real catch -- see
        `executor.SeatWindow`'s docstring for the full argument).
        """
        with self._hand_hist_lock:
            hist = list(self._hand_telemetry_hist)   # snapshot: see __init__
        if not hist:
            return None
        if hist[0][0] > float(t0_s) or hist[-1][0] < float(t1_s):
            return None
        n_valid = 0
        n_seated = 0
        max_gap_s = 0.0
        t_prev = None
        t_first_seated = None
        reads = set()
        reads_known = True
        for entry in hist:
            t, valid, raw, _held = entry[:4]
            if t < float(t0_s) or t > float(t1_s):
                continue
            if t_prev is not None:
                max_gap_s = max(max_gap_s, t - t_prev)
            t_prev = t
            if valid:
                n_valid += 1
                stamp = entry[6] if len(entry) > 6 else None
                if stamp is None:
                    reads_known = False
                else:
                    reads.add(stamp)
                if bool(raw):
                    n_seated += 1
                    if t_first_seated is None:
                        t_first_seated = float(t)
        # BUG-183: the sensor's own reads, distinct by their stamp. Unknown
        # (None) when any valid sample lacks one: the executor then judges on
        # the telemetry count alone, as before.
        n_reads = None
        max_read_gap_s = None
        if reads_known and reads:
            ordered = sorted(reads)
            n_reads = len(ordered)
            max_read_gap_s = max(
                (b - a for a, b in zip(ordered, ordered[1:])), default=0.0)
        return SeatWindow(n_valid=n_valid, n_seated=n_seated,
                          max_gap_s=max_gap_s,
                          t_first_seated_s=t_first_seated,
                          n_reads=n_reads, max_read_gap_s=max_read_gap_s)

    # ── the installer callable SkillExecutor dispatches through ────────────

    def _installer(self, kind, terminal, t_abs_s, *, ball_id) -> InstallResult:
        if kind == CATCH and self._consume_debug_force_catch_refusal():
            # A real-looking refusal that never reaches the wire: the
            # streaming plan stays what it was, exactly as after a genuine
            # `CATCH_AXIS` refusal (`trajectory_node._reject_segment`).
            return InstallResult(
                False, 'CATCH_AXIS',
                'DEBUG %s: this CATCH was refused on purpose (nothing was '
                'sent to trajectory/install_segment)'
                % _DEBUG_FORCE_CATCH_REFUSAL_PARAM, 0.0)
        stale = self._wire_lacks_field(kind, terminal)
        if stale is not None:
            return stale
        req = self._segment_request(kind, terminal, ball_id=ball_id)

        if not self._install_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            self.get_logger().error('trajectory/install_segment unavailable')
            return InstallResult(False, 'SERVICE_UNAVAILABLE',
                                 'trajectory/install_segment unavailable', 0.0)
        self._note_motion_start(str(getattr(kind, 'name', kind)))
        resp = self._wait_future(_call_service(self._install_cli, req))
        if resp is None:
            return InstallResult(
                False, 'SERVICE_TIMEOUT',
                'trajectory/install_segment did not answer in %.1f s'
                % (_SERVICE_WAIT_S,), 0.0)
        skew = _honour_error(req, resp, terminal)
        if skew is not None:
            # The segment may already be streaming as the old emitter planned
            # it; reporting it refused ends the Attempt on a named code (the
            # executor's next REST splices from the live state).
            self.get_logger().error('install_segment %s: %s'
                                    % (TILT_NOT_HONOURED, skew))
            return InstallResult(False, TILT_NOT_HONOURED, skew,
                                 float(resp.plan_wall_ms) / 1e3)
        if (resp.accepted and int(req.kind) == InstallSegment.Request.KIND_CATCH
                and float(req.t_release_s) > 0.0
                and str(resp.planner_mode) == 'pose'
                and bool(resp.carry_zvd) != bool(req.carry_zvd)):
            # Same class as the planner_mode check below: the emitter must
            # plan with the request's flag.
            self.get_logger().warning(
                'install_segment carry_zvd MISMATCH: requested %r, solved %r'
                % (bool(req.carry_zvd), bool(resp.carry_zvd)))
        if (resp.accepted and str(resp.planner_mode)
                and str(resp.planner_mode) != req.planner_mode
                and int(req.kind) == InstallSegment.Request.KIND_CATCH
                and float(req.t_release_s) > 0.0):
            # The emitter solved the FOLDED catch under a different planner
            # than the nomination / online check planned under: never expected (it plans with
            # the request's).  Only the folded CATCH+throw can be solved under
            # `pose`; a LAUNCH / REST / plain CATCH in a pose session reports
            # `level` by design (I-PLAN-13 b) and is not a mismatch.
            self.get_logger().warning(
                'install_segment planner_mode MISMATCH: requested %r, solved %r'
                % (req.planner_mode, str(resp.planner_mode)))
        result = InstallResult(bool(resp.accepted), str(resp.code),
                               str(resp.message),
                               float(resp.plan_wall_ms) / 1e3,
                               splice_k=int(resp.splice_k),
                               t0_s=float(resp.t0_mono),
                               event_t_s=float(resp.t_event_mono),
                               seeded_post_release=bool(resp.seeded_post_release),
                               duration_s=float(resp.duration_s),
                               margin=float(getattr(resp, 'margin',
                                                    math.nan)))
        # The release instant ON THE WIRE: a THROW's release IS its event
        # (`t_event_mono`); only a CATCH-with-throw carries a second event,
        # which rides `t_release_mono` (0.0 for every other shape — a plain
        # THROW included, so reading it here announced NOTHING for a
        # standalone throw: five single self-tosses on 2026-09-13 ended
        # NO_LANDING with a CONFIRMED track and a valid landing in /balls).
        release_mono = (float(resp.t_event_mono) if kind in (THROW, MAGAZINE)
                        else float(resp.t_release_mono))
        # Unit A (R3 first sitting, 2026-09-13, L1): the SAME instant, kept
        # as the streaming plan's own future event -- a THROW's release, or
        # a CATCH-with-throw's carried one. 0.0 (a plain CATCH, a REST)
        # clears it: that install carries no future event, so whatever an
        # EARLIER accepted install left pending is now stale (this one
        # superseded it on the wire). Only an ACCEPTED install updates this
        # -- a refusal changes nothing about what is actually streaming.
        if result.accepted:
            self._pending_event_mono = release_mono if release_mono > 0.0 else 0.0
            self._pending_event_next_mono = 0.0
            self._last_install_mono = self._obs_clock()
        self._maybe_announce(kind, terminal, result, release_mono,
                             ball_id=ball_id)
        return result

    @staticmethod
    def _wire_lacks_field(kind, terminal) -> Optional[InstallResult]:
        """A refusal (nothing sent) when ``terminal`` carries a CATCH field
        the BUILT ``InstallSegment`` type cannot carry, else ``None``.

        FEAT-74 P6 put ``fixed_tilt`` and ``banking_scale`` on the wire; these
        two codes now fire only on a ``jugglebot`` package rebuilt against a
        ``jugglebot_interfaces`` that was not (the generated Request has no
        such slot): dropping the field would plan an auto-banked catch from
        a tilted seed, or the full Banking the caller asked to avoid. A
        default-valued terminal (no Tilt, scale 1.0) never touches the new
        fields and is never refused here."""
        if kind == REST and getattr(terminal, 'frame_at_site', False):
            # I-LEVEL-4: dropping the flag would level a human_catch REST at
            # its seed, the frame error this field exists to remove.
            if 'rest_frame_at_site' not in _request_fields(
                    InstallSegment.Request):
                return InstallResult(
                    False, 'REST_FRAME_NOT_ON_WIRE',
                    'a REST levelled at its rest Site cannot be installed: '
                    'the built InstallSegment type has no rest_frame_at_site '
                    'field (rebuild jugglebot_interfaces and jugglebot, '
                    'relaunch; nothing was sent)', 0.0)
            return None
        if kind != CATCH:
            return None
        if (getattr(terminal, 'rest_tail_s', None) is not None
                and 'rest_tail_s_set' not in _request_fields(
                    InstallSegment.Request)):
            # dropping it would plan the joined Throw's 10 deg un-tilt in the
            # global 0.30 s tail, the plan the design measured inadmissible
            return InstallResult(
                False, 'REST_TAIL_NOT_ON_WIRE',
                'a CATCH with a %.2f s SETTLE tail cannot be installed: the '
                'built InstallSegment type has no rest_tail_s field (rebuild '
                'jugglebot_interfaces and jugglebot, relaunch; nothing was '
                'sent)' % (float(terminal.rest_tail_s),), 0.0)
        if (getattr(terminal, 'lateral_lever_box', False)
                and 'lateral_lever_box' not in _request_fields(
                    InstallSegment.Request)):
            # dropping it would plan the joined Throw under the plain box,
            # which the 2026-12-13 study measured infeasible past 400 mm
            return InstallResult(
                False, 'LEVER_BOX_NOT_ON_WIRE',
                'a CATCH with the release-lever jerk box cannot be '
                'installed: the built InstallSegment type has no '
                'lateral_lever_box field (rebuild jugglebot_interfaces and '
                'jugglebot, relaunch; nothing was sent)', 0.0)
        if (getattr(terminal, 'require_margin', False)
                and 'require_margin' not in _request_fields(
                    InstallSegment.Request)):
            # I-EXCH-4: dropping it would install the joined upgrade with
            # no admissibility verdict at all (fail closed)
            return InstallResult(
                False, 'REQUIRE_MARGIN_NOT_ON_WIRE',
                'the joined upgrade cannot be installed: the built '
                'InstallSegment type has no require_margin field (rebuild '
                'jugglebot_interfaces and jugglebot, relaunch; nothing was '
                'sent)', 0.0)
        tilted = getattr(terminal, 'fixed_tilt', None) is not None
        scaled = float(getattr(terminal, 'banking_scale', 1.0)) != 1.0
        if not (tilted or scaled):
            return None          # the default path: no type probe at all
        has = _request_fields(InstallSegment.Request)
        if tilted and 'fixed_tilt_set' not in has:
            return InstallResult(
                False, 'FIXED_TILT_NOT_ON_WIRE',
                'a CATCH with a fixed_tilt cannot be installed: the built '
                'InstallSegment type has no fixed_tilt field (rebuild '
                'jugglebot_interfaces and jugglebot, relaunch; nothing was '
                'sent)', 0.0)
        if scaled and 'banking_scale_set' not in has:
            return InstallResult(
                False, 'BANKING_SCALE_NOT_ON_WIRE',
                'a CATCH with banking_scale %r cannot be installed: the built '
                'InstallSegment type has no banking_scale field (rebuild '
                'jugglebot_interfaces and jugglebot, relaunch; nothing was '
                'sent)' % (float(terminal.banking_scale),), 0.0)
        return None

    def _segment_request(self, kind, terminal, *, ball_id):
        """The ONE builder of an `InstallSegment.Request` for a segment kind:
        shared by `_installer` (an install) and `_checker` (a P3a check)."""
        req = InstallSegment.Request()
        req.kind = _WIRE_KIND[kind]
        req.ball_id = int(ball_id)
        # ONE live switch: the SAME value the nomination and the online check
        # plan under rides every request, and trajectory_node plans with it.
        req.planner_mode = self._planner_mode()
        req.carry_zvd = self._carry_zvd()
        # FEAT-77: ASSERT the release shape this Attempt was nominated with;
        # trajectory_node plans with its own parameter and refuses a mismatch
        # by name (RELEASE_ACC_STEP). A stale interface build has no slot:
        # the request then goes as before the field existed.
        if 'release_acc_step' in _request_fields(InstallSegment.Request):
            req.release_acc_step = ('true' if self._release_acc_step()
                                    else 'false')
        if kind == THROW:
            req.t_event_s = float(terminal.t_release_s)
            req.site_mm = [float(v) for v in terminal.site_mm]
            req.target_mm = [float(v) for v in terminal.target_mm]
            req.flight_s = float(terminal.flight_s)
        elif kind == MAGAZINE:
            req.t_event_s = float(terminal.t_release_s)
            req.site_mm = [float(v) for v in terminal.release_site_mm]
            req.target_mm = [float(v) for v in terminal.target_mm]
            req.flight_s = float(terminal.flight_s)
            req.rest_site_mm = [float(v) for v in terminal.rest_site_mm]
        elif kind == CATCH:
            req.t_event_s = float(terminal.t_land_s)
            req.site_mm = [float(v) for v in terminal.landing_mm]
            req.landing_vel_mm_s = [float(v) for v in terminal.landing_vel_mm_s]
            req.rest_site_mm = [float(v) for v in terminal.rest_site_mm]
            req.hold_tilt_set, req.hold_tilt_rad = _wire_tilt_out(terminal.hold_tilt)
            req.receive_tilt_set, req.receive_tilt_rad = _wire_tilt_out(
                terminal.receive_tilt)
            # FEAT-74 P6: written ONLY when not the default, so a level,
            # full-Banking CATCH leaves all four fields at their rosidl
            # defaults -- the request every catch sent before they existed.
            if getattr(terminal, 'fixed_tilt', None) is not None:
                req.fixed_tilt_set, req.fixed_tilt_rad = _wire_tilt_out(
                    terminal.fixed_tilt)
            scale = float(getattr(terminal, 'banking_scale', 1.0))
            if scale != 1.0:
                req.banking_scale_set = True
                req.banking_scale = scale
            tt = terminal.then_throw
            if tt is not None:
                req.t_release_s = float(tt.t_release_s)
                req.release_site_mm = [float(v) for v in tt.site_mm]
                req.target_mm = [float(v) for v in tt.target_mm]
                req.flight_s = float(tt.flight_s)
            # joined exchange Throw: written ONLY when given, so every other
            # CATCH leaves both fields at their rosidl defaults
            if getattr(terminal, 'rest_tail_s', None) is not None:
                req.rest_tail_s_set = True
                req.rest_tail_s = float(terminal.rest_tail_s)
            # I-EXCH-3: written ONLY when set (the joined exchange Throw)
            if getattr(terminal, 'lateral_lever_box', False):
                req.lateral_lever_box = True
            # I-EXCH-4: written ONLY when set (the joined upgrade)
            if getattr(terminal, 'require_margin', False):
                req.require_margin = True
        else:
            req.t_event_s = float(terminal.t_rest_s)
            req.rest_site_mm = [float(v) for v in terminal.rest_site_mm]
            req.rest_tilt_set, req.rest_tilt_rad = _wire_tilt_out(terminal.tilt)
            # I-LEVEL-4: written ONLY when set, so every other REST leaves the
            # field at its rosidl default (the request before it existed).
            if getattr(terminal, 'frame_at_site', False):
                req.rest_frame_at_site = True
        return req

    def _checker(self, kind, terminal, t_abs_s, *, ball_id) -> 'adm.CommandVerdict':
        """P3a: PLAN the segment on trajectory_node and install nothing
        (`check_only`), returning an `admissible.CommandVerdict`.

        Handed to every executor as `checker=` (`_online_kwargs`).
        The debug forced-catch-refusal hook of `_installer` deliberately does
        not apply here (it fakes an install refusal, not a planner verdict)."""
        stale = self._wire_lacks_field(kind, terminal)
        if stale is not None:
            return adm.CommandVerdict(ok=False, margin=math.nan,
                                      code=stale.code, evaluated=False)
        req = self._segment_request(kind, terminal, ball_id=ball_id)
        req.check_only = True
        nan = math.nan
        if not self._install_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            self.get_logger().error('trajectory/install_segment unavailable')
            return adm.CommandVerdict(ok=False, margin=nan,
                                      code='SERVICE_UNAVAILABLE',
                                      evaluated=False)
        resp = self._wait_future(_call_service(self._install_cli, req))
        if resp is None:
            return adm.CommandVerdict(ok=False, margin=nan,
                                      code='SERVICE_TIMEOUT', evaluated=False)
        skew = _honour_error(req, resp, terminal)
        if skew is not None:
            self.get_logger().error('install_segment check %s: %s'
                                    % (TILT_NOT_HONOURED, skew))
            return adm.CommandVerdict(ok=False, margin=nan,
                                      code=TILT_NOT_HONOURED, evaluated=False)
        code = str(resp.code)
        margin = float(resp.margin)
        if code in _CHECK_NOT_EVALUATED_CODES:
            return adm.CommandVerdict(ok=False, margin=margin, code=code,
                                      evaluated=False)
        if bool(resp.accepted) and not str(resp.message).startswith(
                ex.CHECK_OK_PREFIX):
            # Version skew: an older trajectory_node ignores `check_only`
            # and may have INSTALLED the segment. Fail closed.
            self.get_logger().error(
                'the emitter answered an install reply to a check_only '
                'request: rebuild jugglebot_interfaces and jugglebot and '
                'relaunch the whole stack')
            return adm.CommandVerdict(ok=False, margin=nan,
                                      code='CHECK_NOT_HONOURED',
                                      evaluated=False)
        if bool(resp.accepted):
            ok = margin >= 0.0     # NaN compares False: no report = not ok
            return adm.CommandVerdict(
                ok=ok, margin=margin, code='OK' if ok else 'MARGIN',
                evaluated=True,
                detail='' if ok else _binding_of(resp.message))
        return adm.CommandVerdict(ok=False, margin=margin, code=code,
                                  evaluated=True,
                                  detail=_binding_of(resp.message))

    def _bump_kwargs(self) -> dict:
        """``SkillExecutor`` kwargs for the catch bump: the goal's per-pattern
        switch (``_start_pattern``) and the service-backed bumper."""
        return dict(catch_bump_enabled=bool(getattr(self, '_bump_enabled', False)),
                    bumper=self._bumper)

    def _online_kwargs(self) -> dict:
        """``SkillExecutor`` kwargs for the P3a online admissibility check:
        the service-backed `_checker` and the `admissibility_early_command`
        parameter (read at construction, i.e. at goal start)."""
        return dict(checker=self._checker,
                    early_command=bool(self.get_parameter(
                        'admissibility_early_command').value))

    def _bumper(self, idx, ball_id, delta_xy_mm, t_catch_abs_s,
                t_dispatch_s) -> 'sk_bump.BumpResult':
        """The executor's bump apply half on hardware: ``KIND_BUMP`` on
        ``trajectory/install_segment`` (the node holds the record).  A dead
        service is a TERMINAL decline (the catch keeps its committed aim)."""
        delta = np.asarray(delta_xy_mm, dtype=float).reshape(2)
        req = InstallSegment.Request()
        req.kind = InstallSegment.Request.KIND_BUMP
        req.ball_id = int(ball_id)
        req.t_event_s = float(t_catch_abs_s)
        req.t_dispatch_s = float(t_dispatch_s)
        req.bump_delta_xy_mm = [float(delta[0]), float(delta[1])]
        if not self._install_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            self.get_logger().error('trajectory/install_segment unavailable')
            return sk_bump.BumpResult(False, 'SERVICE_UNAVAILABLE', True,
                                      'trajectory/install_segment unavailable',
                                      -1, delta_xy_mm=delta)
        # BUG-221: the bump is optional (the catch keeps its committed aim),
        # and its answer is worthless past the freeze instant
        # `t_catch - BUMP_FREEZE_LEAD_S`; waiting longer holds the tick lock
        # past the next dispatch.  Bound the wait by that instant.
        wait_s = min(_SERVICE_WAIT_S,
                     max(0.0, float(t_catch_abs_s)
                         - sk_bump.BUMP_FREEZE_LEAD_S - self._now_s()))
        resp = self._wait_future(_call_service(self._install_cli, req),
                                 wait_s)
        if resp is None:
            # Non-terminal: the bump is dropped, the Attempt goes on.
            self.get_logger().warning(
                'BUMP-DECLINED SERVICE_TIMEOUT dropped: no answer in %.3f s '
                '(schedule bound; the catch keeps its committed plan)'
                % (wait_s,))
            return sk_bump.BumpResult(
                False, 'SERVICE_TIMEOUT', False,
                'trajectory/install_segment did not answer in %.3f s; bump '
                'dropped' % (wait_s,), -1, delta_xy_mm=delta)
        return sk_bump.BumpResult(
            bool(resp.accepted), str(resp.code),
            bool(resp.terminal) and not bool(resp.accepted), str(resp.message),
            int(resp.splice_k), delta_xy_mm=delta,
            release_offset_xy_mm=np.asarray(resp.release_offset_xy_mm,
                                            dtype=float).reshape(2),
            launch_bias_xy_mm_s=np.asarray(resp.launch_bias_xy_mm_s,
                                           dtype=float).reshape(2))

    @staticmethod
    def _release_physics(kind, terminal):
        """``(release_abs_s, site_mm, target_mm, flight_s)`` for the ball
        ``terminal`` releases, or ``None`` when it releases nothing (a plain
        CATCH, a REST). ``release_abs_s`` is the ABSOLUTE wall-clock instant
        the terminal itself carries (the same field `_installer` puts on the
        wire), used by `_maybe_announce` to de-duplicate a CATCH re-send."""
        if kind == THROW:
            return (float(terminal.t_release_s),
                   np.asarray(terminal.site_mm, dtype=float),
                   np.asarray(terminal.target_mm, dtype=float),
                   float(terminal.flight_s))
        if kind == CATCH and terminal.then_throw is not None:
            tt = terminal.then_throw
            return (float(tt.t_release_s), np.asarray(tt.site_mm, dtype=float),
                   np.asarray(tt.target_mm, dtype=float), float(tt.flight_s))
        return None

    def _maybe_announce(self, kind, terminal, result: InstallResult,
                        t_release_mono: float, *, ball_id) -> None:
        """Publish a ``ThrowAnnouncement`` for every ACCEPTED install that
        releases a ball — a THROW, or a CATCH carrying ``then_throw`` (item 3).

        Same six physics fields, same units/frame, same ``thrower_name ==
        target_id == robot_name`` discipline as `reload_coordinator_node.
        _announce_unified`, so every downstream consumer (tracker correlation,
        possession, suppression) is unaffected by which node announced it. The
        release VELOCITY is not on the wire (`InstallSegment.srv` carries the
        commanded site/target/flight, not a realized velocity — there is no
        trim to un-trim here, unlike the FSM path), so it is recomputed from
        exactly those three fields via `ballistics_bc.launch_velocity` — the
        same boundary condition the segment itself was planned to satisfy.

        QUEUES a FRESH, unlatched `FlightLatch` for this release — it does
        NOT reset the schedule ball's correlation. The physical ball a
        self-toss re-throws gets a NEW tracker id each flight, so this
        release needs its own latch; but the next throw is announced at its
        DISPATCH, ~1.25 s before its release, while the PREVIOUS flight of the
        same schedule ball is still in the air — so a reset would throw away
        the correlation of the flight in progress and (via `preexisting`,
        which excludes exactly the airborne id) re-latch onto the NEXT
        flight's id the moment it goes IN_FLIGHT. That is how the 2026-09-16
        sitting's outcome rows came to hold the NEXT flight's landing
        (`logbook/2026-09-16-tracker-correlation-follows-the-flight-in-progress.md`).
        The latch carries the release on the ROS clock — the announcement's
        own `throw_time`, the same instant the tracker flips the ball to
        IN_FLIGHT — because `flight_in_progress` may only read a release that
        has already happened.

        **Exactly once per throw** (never on a CATCH re-send of the same
        carried release): a re-send calls this too, with a terminal whose
        carried `then_throw` is bit-identical to the one already announced
        (the executor's own `_u_cache` caches it by skill index — see
        `SkillExecutor._catch_terminal`'s docstring), so de-duplicating on the
        release's own absolute wall-clock instant is exact, not a heuristic.

        **B2's phantom ball (`schedule.is_phantom`) is never announced, and
        arms no `FlightLatch`.** The enforcement point for "a phantom ball
        produces motion and nothing else" on the tracker-correlation side:
        there is no physical ball for this release to correlate to, so
        publishing a `ThrowAnnouncement` for it would have the tracker (and
        Ball Butler, and any other `thrower_name`/`target_id` subscriber)
        waiting on a track that can never appear, and latching
        `self._correlation[ball_id]` would arm a catch-side identity check
        this ball's catch never needs (it is never tracked at all — see
        `SkillExecutor._tracked_landing`). Checked first, before the
        de-duplication cache below, so a phantom release never occupies a
        slot in it either.
        """
        if self._executor is not None and self._executor.schedule.is_phantom(ball_id):
            return
        physics = self._release_physics(kind, terminal)
        if physics is None or not result.accepted or t_release_mono <= 0.0:
            return
        # BUG-167: no Throw is announced once the firmware STOP / Guard latch
        # is known. The install was planned before the refusal and can come
        # back accepted after it (2026-11-30: announced 325 ms after the STOP,
        # 107 ms after the latch), but the Hand is held and the release will
        # never happen: an announcement would mint a Tracker track and a
        # FlightLatch for a ball that cannot fly.
        now_mono = time.perf_counter()
        if self._hand_lane_refused(now_mono) or self._guard_latched(now_mono):
            self.get_logger().debug(
                'skill NOT announced %s: the firmware lane is refused / the '
                'Guard latched, the release will not happen'
                % (ball_label(ball_id),))
            return
        release_abs_s, site_mm, target_mm, flight_s_ = physics
        # The JOINED exchange Catch (and only it) rebuilds the release Site
        # (and so the launch velocity) from the re-aimed Landing on every
        # install while the release INSTANT stays frozen, so its dedup key
        # also carries the Site (1 mm): a re-aim re-announces. The Tracker
        # has no update path (every announcement mints a new track;
        # `match_announced_track` tolerates duplicates and takes the nearest
        # throw_time), so the stale unresolved latch is replaced below.
        # Columns keeps the release-instant key (its carried Throw is
        # bit-identical across re-sends).
        jx_ctx = self._reload_ctx
        jx_hx = getattr(jx_ctx, 'hx', None) if jx_ctx is not None else None
        joined_ann = bool(jx_hx is not None
                          and getattr(jx_hx, 'joined', False))
        jx_site_key = (tuple(int(round(float(v))) for v in site_mm)
                       if joined_ann else None)
        if self._announced_release_s.get(int(ball_id)) == release_abs_s:
            if (not joined_ann
                    or self._announced_jx_site.get(int(ball_id))
                    == jx_site_key):
                return
        self._announced_release_s[int(ball_id)] = release_abs_s
        if joined_ann:
            self._announced_jx_site[int(ball_id)] = jx_site_key
        else:
            self._announced_jx_site.pop(int(ball_id), None)
        vel = ballistics_bc.launch_velocity(site_mm, target_mm, flight_s_)
        lv = ballistics_bc.arrival_velocity(vel, flight_s_)
        # The announcement is a WORLD message (frame_id 'world'; the tracker
        # seeds its track from it against world detections), the physics
        # above is schedule (robot) frame: carry positions robot -> world and
        # rotate velocities with the attempt's snapshot (2026-10-19). The
        # Platform offset is NOT added (unchanged from before the robot
        # frame: the announcement never carried it); the exact identity
        # returns every value bit for bit.
        frame = self._snapshot_frame()
        if not frame.is_identity():
            site_mm = frame.to_world(site_mm)
            target_mm = frame.to_world(target_mm)
            vel = frame.vel_to_world(vel)
            lv = frame.vel_to_world(lv)
        now_perf = time.perf_counter()
        now_ros = self.get_clock().now()
        delta_s = float(t_release_mono) - now_perf
        ann = ThrowAnnouncement()
        ann.header.stamp = now_ros.to_msg()
        ann.header.frame_id = 'world'
        ann.thrower_name = self._robot_name
        ann.target_id = self._robot_name
        ann.initial_position = Point(x=float(site_mm[0]), y=float(site_mm[1]),
                                     z=float(site_mm[2]))
        ann.initial_velocity = Vector3(x=float(vel[0]), y=float(vel[1]),
                                       z=float(vel[2]))
        ann.landing_position = Point(x=float(target_mm[0]), y=float(target_mm[1]),
                                     z=float(target_mm[2]))
        ann.landing_velocity = Vector3(x=float(lv[0]), y=float(lv[1]),
                                       z=float(lv[2]))
        ann.predicted_tof_sec = flight_s_
        ann.throw_time = (now_ros + rclpy.time.Duration(seconds=delta_s)).to_msg()
        ann.landing_time = (now_ros + rclpy.time.Duration(
            seconds=delta_s + flight_s_)).to_msg()
        # Ids already IN_FLIGHT at THIS release are phantoms, never our new
        # ball — the same hardening pass `latch_announced_ball` documents.
        # (A previous flight of THIS schedule ball is one of them, and keeps
        # its own latch below: this set is what stops the new release from
        # stealing it, now that the latch is no longer reset.)
        preexisting = tuple(sorted(int(b.id) for b in self._raw_balls
                                   if int(b.status) == _BALL_STATUS_IN_FLIGHT))
        t_release_ros_s = (float(now_ros.nanoseconds) * 1e-9) + delta_s
        # An IDENTITY latch (`thrower` set): it resolves only to the track
        # the tracker mints for THIS announcement — source == our name,
        # throw_time == this very instant (`ball_possession.
        # match_announced_track`) — never to whichever of our balls happens
        # to be IN_FLIGHT when the release comes due.
        with self._correlation_lock:
            stale_t = self._announced_jx_latch.pop(int(ball_id), None)
            prior = tuple(self._correlation.get(int(ball_id), ()))
            if joined_ann:
                if stale_t is not None:
                    # a re-aim's re-announcement supersedes the unresolved
                    # latch of the first one (same release, older Site)
                    prior = tuple(l for l in prior
                                  if not (l.announced_id is None
                                          and abs(l.t_release_s - stale_t)
                                          < 0.05))
                self._announced_jx_latch[int(ball_id)] = t_release_ros_s
            self._correlation[int(ball_id)] = (
                prior
                + (FlightLatch(t_release_s=t_release_ros_s,
                               preexisting=preexisting,
                               thrower=announced_source(self._robot_name)),))
            self._advance_correlation_locked(
                float(now_ros.nanoseconds) * 1e-9)
        self._announce_pub.publish(ann)
        self.get_logger().debug(
            'skill announced %s: release in %.3f s, |v| %.3f m/s'
            % (ball_label(ball_id), delta_s,
               float(np.linalg.norm(vel)) / 1000.0))

    def _log_service_timeout(self, future, timeout_s: float) -> None:
        """BUG-221 instrumentation: one line per timed-out wait with the
        request id and the send / registration / receive stamps (seconds
        before now; 'none' = no reply seen by the client), so a third
        occurrence decides lost-reply against slow-server."""
        trace = getattr(future, '_jb_trace', None)
        if not trace:
            self.get_logger().warning(
                'service wait timed out after %.2f s (plain call_async, no '
                'request trace)' % (timeout_s,))
            return
        now = time.perf_counter()

        def ago(t):
            return 'none' if t is None else '%.4f s ago' % (now - t,)
        self.get_logger().warning(
            'service wait timed out after %.2f s: request id %d, sent %s, '
            'registered %s, reply received %s%s'
            % (timeout_s, trace['id'], ago(trace['t_send']),
               ago(trace['t_reg']), ago(trace['t_recv']),
               ' (the reply BEAT registration and was parked)'
               if trace['early'] else ''))

    def _wait_future(self, future, timeout_s: float = _SERVICE_WAIT_S):
        """Poll a service future to completion. Mirrors
        `reload_coordinator_node._wait_future` (the MultiThreadedExecutor
        services it on another thread)."""
        deadline = time.perf_counter() + timeout_s
        while not future.done() and time.perf_counter() < deadline and rclpy.ok():
            time.sleep(0.005)
        if not future.done():
            self._log_service_timeout(future, timeout_s)
            return None
        try:
            return future.result()
        except Exception as exc:                                  # noqa: BLE001
            self.get_logger().error('install_segment call raised: %s' % (exc,))
            return None

    def _maybe_hold_pending_event(self, end_code: str, *,
                                  executor=None) -> None:
        """``trajectory/hold`` once when the streaming plan still carries a
        future event (Unit A, R3 first sitting, 2026-09-13, L1): at
        1789304571.365 the executor ended ``ABORTED_NO_RELEASE``, but the
        last accepted install (a CATCH-with-throw) kept streaming -- the
        hand ran two more full strokes after END, the second at the
        session's own acceleration ceiling, and the guard latched.
        ``_stop_attempt``'s docstring says "whatever is streaming already ends
        at rest" -- true of every segment's TERMINAL, but a streaming
        segment can still carry a RELEASE ahead of it, and ending the
        attempt does nothing to that.

        Called from `_on_tick` (every tick while ``attempt_ended`` is True)
        and from `_stop_attempt` (an operator stop is a stop of the MACHINE,
        not only of dispatch) -- idempotent either way, because
        ``_pending_event_mono`` is cleared the moment a hold is attempted,
        so a later call with nothing left pending is a no-op.

        A pending release is stopped with a REST first (`_stop_with_rest`,
        2026-09-29), and the legacy hold below is its fallback. The forced
        case below never tries a REST.

        TWO reasons to hold, one op. The second is ``_force_hold``, set by
        `_on_tick` on an ``executor.LANE_REFUSED`` END (2026-09-18):
        there the streaming plan's rest tail is NOT a safe end, because the
        firmware is HOLDING a lane (legs or hand) rather than following it and every knot
        the plan walks on widens the deviation the guard measures. The hold is
        the fix precisely because ``trajectory/hold`` installs a HAND-LESS
        plan: no further hand frame reaches the wire, so the refused command
        stops walking. ``_force_hold`` is consumed on read, so this stays
        once-per-attempt however many ticks call it.
        """
        # `_pending_event_mono` is on the WIRE's clock — `time.perf_counter()`
        # (`trajectory_node`'s `t0_mono`/`t_event_mono`, the same domain
        # `_maybe_announce` differences against) — NOT the ROS clock the
        # executor ticks on; comparing it to the tick's `now` (ROS epoch,
        # ~1.79e9) would read every pending event as already past.
        with self._pending_lock:
            forced, self._force_hold = self._force_hold, False
            now_mono = time.perf_counter()
            pending = ((self._pending_event_mono > 0.0
                        and self._pending_event_mono > now_mono)
                       or self._pending_event_next_mono > now_mono)
            if pending:
                self._pending_event_mono = 0.0
                self._pending_event_next_mono = 0.0
            if not (forced or pending):
                return
        why = ('the firmware is holding a REFUSED lane (legs or hand)' if forced
               else '1 pending event(s) cancelled')
        if not forced and self._stop_with_rest(
                end_code, self._executor if executor is None else executor):
            return
        if not self._hold_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            self.get_logger().error(
                'END %s: trajectory/hold unavailable -- %s'
                % (end_code, why))
            return
        resp = self._wait_future(
            _call_service(self._hold_cli, Trigger.Request()))
        if resp is None or not bool(resp.success):
            self.get_logger().error(
                'END %s: trajectory/hold failed (%s)'
                % (end_code, '' if resp is None else resp.message))
            return
        if self._lane_recovery != 'idle':
            self.get_logger().info(
                'END %s: hold installed — %s (lane_recovery=%s)'
                % (end_code, why, self._lane_recovery))
        else:
            self.get_logger().info(
                'END %s: hold installed — %s' % (end_code, why))
        if forced:
            # T1: the lane-refused END has stopped the walk; ask the bridge
            # to clear the latch (once per episode, fire-and-forget).
            self._request_lane_recovery('END %s' % end_code)

    def _stop_with_rest(self, end_code: str, executor) -> bool:
        """Stop a pending release with a REST spliced into the running plan
        (owner decision 2026-09-29) -- True once one is installed.

        Tries `SkillExecutor.stop_terminals` in order: the REST that is at
        rest just BEFORE the next release (the throw never runs), then the
        one just after it (that throw runs, nothing after it does). Both
        bring the platform AND the hand to rest, the hand at home, through
        the same planner and install path every schedule REST uses.

        Why not only the legacy `trajectory/hold`: it moves the platform
        alone, back to the pose it held when the stop was asked for, in
        `min_move_duration_s` (0.2 s), and drops the hand track. From
        mid-swing that U-turn broke the leg jerk limit (157-158 k against
        150 k) on all three attempt-ending drops of the R4 gate sitting
        (2026-09-29), and the next empty throw then ran anyway. It stays the
        fallback, which the caller runs when this returns False (no pending
        release known to the executor, or every REST refused).

        ``executor`` is passed in rather than read from ``self._executor``:
        `_on_tick` calls this after releasing `_tick_lock`, by which time the
        same tick may already have retired the executor."""
        if executor is None:
            return False
        now = self.get_clock().now().nanoseconds / 1e9
        stops = executor.stop_terminals(now)
        if executor.stop_before_declined:
            # One severity per call site (Foxy rclpy). Tells the operator why
            # only the 'after' REST is on offer for a carried throw.
            self.get_logger().info(
                'END %s: no REST before the next release (%s) -- the carried '
                'throw completes' % (end_code, executor.stop_before_declined))
        for label, terminal in stops:
            res = self._installer(REST, terminal, now, ball_id=0)
            if res.accepted:
                self.get_logger().info(
                    'END %s: stopped with a REST at (%.0f, %.0f) mm, at rest '
                    '%s the next release%s'
                    % (end_code, terminal.rest_site_mm[0],
                       terminal.rest_site_mm[1],
                       'BEFORE' if label == 'before' else 'just after',
                       ' (that throw is cancelled)' if label == 'before'
                       else ' (that throw runs, nothing after it)'))
                return True
            self.get_logger().warning(
                'END %s: the stop REST %s the next release was refused '
                '(%s: %s)' % (end_code, 'before' if label == 'before'
                              else 'after', res.code, res.message))
        return False

    def _ended_code_for_swap(self) -> str:
        """The code of an END that already decided this goal, or ''.

        Called under ``_tick_lock`` + ``_reload_lock`` by every reload
        executor swap (2026-10-11, sitting 7 re-fly). ``_reload_ctx is ctx``
        alone is not enough: ``threading.Lock`` is unfair, so a compile can
        win the tick lock after an END and before ``_end_attempt`` clears the
        ctx, and would arm a fresh executor behind a decided outcome. An END
        shows up either as a retired executor's captured ``_goal_end_code``
        or as a still-live executor with ``attempt_ended`` (which flips only
        on a refusal -- ``SkillExecutor.done``'s docstring).
        """
        if self._goal_end_code:
            return self._goal_end_code
        # ONE read: `_on_tick` nulls `_executor` on the timer thread while
        # `_on_human_throw` calls this holding only `_reload_lock`.
        executor = self._executor
        if executor is not None and executor.attempt_ended:
            return executor.end_code or 'ATTEMPT_ENDED'
        return ''

    # ── the tick ────────────────────────────────────────────────────────

    def _maybe_cancel_bb_throw(self, end_code: str) -> None:
        """Cancel a Ball Butler throw this node dispatched whose release is
        still ahead (R5 sitting 7 decision 5, 2026-10-13): an attempt ended
        (lane latch) 0.5 s after a 6.8 s-lead `bb/throw_at_target`, and BB
        threw at the frozen platform 6.8 s later because its countdown could
        not be aborted. Called from EVERY end path -- `_end_attempt`,
        `_on_tick`'s ended-executor branch (every tick until it retires,
        hence the pop), `_stop_attempt` -- and from `_fire_reload_throw` when
        the throw's own response lost the race to an end, and not when the
        announcement's schedule swap retired the ctx
        (`_swapped_in_and_live`).

        At most ONE cancel per dispatched throw (the record is popped under
        `_bb_cancel_lock`). A release already in the past is not cancelled
        (the ball has left, or BB refused and said so on `bb/throw_outcome`).
        Fire-and-forget: the request goes out on `_client_node`'s own
        executor thread and `_on_bb_cancel_done` logs the ONE result line,
        so no end path (the 40 Hz tick included) ever blocks on it. BB drops
        a throw only before its wind-up starts (~0.6 s before release); a
        later cancel answers CANCEL_TOO_LATE and the ball comes."""
        with self._bb_cancel_lock:
            release_mono = self._bb_pending_release_mono
            self._bb_pending_release_mono = None
        if release_mono is None:
            return
        left_s = release_mono - time.perf_counter()
        if left_s <= 0.0:
            return
        if not self._bb_cancel_cli.service_is_ready():
            self.get_logger().error(
                'END %s: Ball Butler throw still pending (release in %.2f s) '
                'but bb/cancel_throw is unavailable -- the ball WILL come'
                % (end_code, left_s))
            return
        future = _call_service(self._bb_cancel_cli, Trigger.Request())
        future.add_done_callback(
            lambda fut, code=end_code, left=left_s:
                self._on_bb_cancel_done(fut, code, left))

    def _on_bb_cancel_done(self, future, end_code: str, left_s: float) -> None:
        """The ONE line for a `_maybe_cancel_bb_throw` request (one call site
        per severity -- Foxy rclpy). ``success`` is ball_butler_node's: the
        cancel was SENT (or deferred to the goal's acceptance); BB's own
        verdict is that node's next line."""
        try:
            res = future.result()
        except Exception as exc:                                  # noqa: BLE001
            res = SimpleNamespace(success=False, message='call raised: %s' % (exc,))
        if bool(getattr(res, 'success', False)):
            self.get_logger().info(
                'END %s: Ball Butler throw cancel (release was %.2f s away): %s'
                % (end_code, left_s, res.message))
            # D2: the cancel was accepted with the release still outside BB's
            # wind-up + latency margin -- no ball is coming, so a pending closing decay need
            # not wait for the announced landing. (`success` is "SENT", not
            # BB's verdict; a release inside the wind-up may answer
            # CANCEL_TOO_LATE, so it keeps the landing-relative timing.)
            executor = self._executor
            if left_s > _BB_CANCEL_TRUST_S and executor is not None:
                executor.note_ball_cancelled()
        else:
            self.get_logger().error(
                'END %s: Ball Butler throw cancel FAILED (release %.2f s '
                'away) -- the ball may still come: %s'
                % (end_code, left_s, res.message))

    def _end_attempt(self, end_code: str, message: str, *,
                     force_hold: bool = False) -> None:
        """End the current attempt with `end_code` (R4 reload C1/C3/C4/C5b,
        2026-09-28) — the ONE enforcement point every automatic reload
        refusal/timeout routes through, so `_goal_end_code` always reflects
        the true end instead of being silently overwritten by whatever the
        executor (if any) does next.

        Mirrors `_stop_attempt`'s two-branch shape (a live, not-yet-ended
        executor gets `attempt_ended`/`end_code` set, so `_on_tick`'s own
        capture — `self._goal_end_code = self._executor.end_code` once
        `done` — carries it through normally) but generalised to any code,
        not only an operator `STOPPED`, and to the case `_stop_attempt`
        does not need to handle: NO live executor at all (`_executor is
        None`, e.g. every reload timeout/refusal once the bridge REST has
        already retired itself — C5b's own finding, see `_reload_ctx`'s
        `__init__` comment) or one that already ended a moment earlier this
        same tick. In BOTH of those cases nothing will ever call `_on_tick`'s
        capture line again for this attempt, so `_goal_end_code` is set
        HERE, directly — the same thing the pre-C1 `_check_reload_timeout`
        already did for `ABORTED_NO_ANNOUNCEMENT`, now the general case.

        `force_hold`, like `_on_tick`'s own `LANE_REFUSED` branch: the
        streaming plan's rest tail is not a safe end when the firmware is
        HOLDING a refused hand lane rather than following it — every knot
        the plan walks on widens the deviation the guard measures, so the
        hold must fire regardless of whether a release happens to be
        pending too. `_maybe_hold_pending_event` is idempotent either way
        (called unconditionally below), so a `False` here still holds a
        genuinely pending release, exactly as an ordinary abort does.

        Takes `_tick_lock` first (same reason `_stop_attempt` does — this
        can race a tick mid-dispatch on the timer thread), bounded by
        `_STOP_LOCK_WAIT_S`; a failure to acquire is logged and the end
        proceeds anyway, same tradeoff `_stop_attempt` makes."""
        got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
        if not got_lock:
            self.get_logger().warning(
                'END %s: could not acquire the tick lock within %.1f s -- '
                'proceeding without it' % (end_code, _STOP_LOCK_WAIT_S))
        executor_reports = False
        closing, note = False, ''
        try:
            if self._executor is not None and not self._executor.attempt_ended:
                self._executor.attempt_ended = True
                self._executor.end_code = end_code
                # Its retirement prints the attempt's end line
                # (`_log_attempt_end`) -- with THIS reason.
                self._executor.end_message = message
                executor_reports = True
            elif self._goal_end_code:
                # First end wins (2026-10-11): an earlier end (e.g.
                # SERVICE_TIMEOUT) already decided the outcome; a later,
                # derived label must not overwrite it.
                self.get_logger().info(
                    'END %s ignored: the attempt already ended %s'
                    % (end_code, self._goal_end_code))
            else:
                self._goal_end_code = end_code
            if force_hold:
                with self._pending_lock:
                    self._force_hold = True
                # `_on_tick`'s own inline LANE_REFUSED branch arms
                # `_force_hold` again on the SAME tick if the executor above
                # was still alive (its `attempt_ended` check runs right
                # after this method returns, inside the SAME `_on_tick`
                # invocation that called `_check_reload_lane_refused`) --
                # `_hold_forced_code` is the "once per attempt" gate BOTH
                # paths read, so it must be set here too, or the hold fires
                # twice.
                self._hold_forced_code = end_code
            with self._reload_lock:
                ctx = self._reload_ctx
                if ctx is not None:
                    # I-PLAN-19: a human_catch ctx goes through `_hc_close`
                    # (at a Tilt it may be KEPT for its level REST, which
                    # then prints this end's line).
                    closing, note = self._release_reload_ctx(
                        ctx, end_code, message,
                        report=('line', end_code, message),
                        live=self._executor is not None)
                self._reload_throw_inflight = False
                self._bb_throw_dispatched = False
                self._bb_throw_release_window = None
        finally:
            if got_lock:
                self._tick_lock.release()
        self._maybe_hold_pending_event(end_code)
        self._maybe_cancel_bb_throw(end_code)
        if not executor_reports and not closing:
            severity, text = rp.end_line(
                self._end_label() or 'attempt', end_code,
                '' if message == end_code else message, self._goal_reports,
                fed=self._attempt_fed,
                missed_catches=int(self._goal_missed_catches),
                human_tally=self._human_tally())
            self._log_at(severity, text + note)

    def _release_reload_ctx(self, ctx, code: str, message: str, *,
                            report=None, live: bool = False):
        """Release ``ctx`` (`_reload_ctx`; caller holds `_reload_lock`) on
        the shared end paths (`_end_attempt`, `_stop_attempt`): a human_catch
        ctx goes to `_hc_close` (I-PLAN-19, the only code that releases one),
        any other is released here. Returns `_hc_close`'s ``(closing,
        note)``; ``(False, '')`` for any other ctx."""
        if getattr(ctx, 'kind', '') == 'human_catch':
            return self._hc_close(ctx, code, message, report=report,
                                  live=live)
        self._reload_ctx = None
        return False, ''

    def _check_reload_timeout(self) -> None:
        """R4 reload fail-closed (C1, 2026-09-28): once `_reload_ctx.
        deadline_mono` has passed, the attempt ends and `_reload_ctx` is
        cleared (via `_end_attempt`) — the only action this takes, because
        BB's own countdown/state cannot be aborted from here (the ball may
        still come, or BB may still become ready) and the safe end is
        already streaming: the bridge REST's rest tail, holding level under
        the exact point BB was asked to aim at.

        Two BB phases, two codes, read off the SAME field: `await_bb_idle`
        (armed by `_start_reload`, waiting on BB's OWN heartbeat —
        `_maybe_fire_reload_throw`) times out `ABORTED_BB_NOT_READY`,
        naming BB's last-seen state and ball-in-hand bit — one physical
        fact, not a generic abort (the 2026-09-27 22:37 sitting's
        `THROW_REJECTED_BAD_STATE` x5 was exactly BB not being IDLE yet).
        `await_announcement` (armed once `bb/throw_at_target` is accepted)
        times out `ABORTED_NO_ANNOUNCEMENT`, unchanged from the pre-C1
        code. Never fires during
        `firing` — `_maybe_fire_reload_throw`'s own blocking round trip is
        still using this SAME `ctx`, and yanking it out from under that
        call would leave a throw request answered by nothing. Nor on a
        context an announcement has CLAIMED (`ctx.announced`,
        2026-09-29): it did arrive, and `_on_announcement` alone resolves
        the claim (install the
        schedule, or end the attempt naming why)."""
        timed_out_phase = None
        with self._reload_lock:
            ctx = self._reload_ctx
            # Columns chain (P3): 'chaining' is skipped like 'firing' (its
            # blocking step still holds this ctx); 'await_chain_gate' is
            # timed out although `announced` (A's claim) is set;
            # 'await_reload_a' never times out (announced, deadline inf --
            # A's own executor is live and ends itself).
            if (ctx is not None and ctx.phase not in ('firing', 'chaining')
                    and (ctx.phase == 'await_chain_gate'
                         or not getattr(ctx, 'announced', False))
                    and time.perf_counter() >= ctx.deadline_mono):
                self._reload_ctx = None
                timed_out_phase = ctx.phase
        if timed_out_phase is None:
            return
        # `_end_attempt` also clears `_reload_ctx` (already `None` here —
        # harmless, `with self._reload_lock: self._reload_ctx = None` twice
        # is idempotent) and captures `_goal_end_code` the same way for
        # every phase, so one call covers both.
        if timed_out_phase == 'await_chain_gate':
            # Name the ONE physical fact that held the gate shut, cup first
            # (a cup that never read SEATED is ball A's fault, not BB's).
            evidence = self._cup_state()[0]
            if evidence == ball_possession.EVIDENCE_UNKNOWN:
                self._end_attempt(
                    ex.REJECTED_BALL_UNKNOWN,
                    'columns chain: the cup state stayed UNKNOWN after %s\'s '
                    'reload -- %s is not fed; the platform rests at the feed '
                    'site' % (ball_label(0), ball_label(1)))
            elif evidence == ball_possession.EVIDENCE_EMPTY:
                self._end_attempt(
                    ex.REJECTED_NO_BALL,
                    'columns chain: the cup reads EMPTY after %s\'s reload '
                    '-- %s is not fed; the platform rests at the feed site'
                    % (ball_label(0), ball_label(1)))
            else:
                self._end_attempt(
                    'ABORTED_BB_NOT_READY(%s, ball_in_hand=%s)'
                    % (self._bb_state_name(), bool(self._bb_ball_in_hand)),
                    'columns chain: Ball Butler never reported ready again '
                    '(IDLE, ball in hand, connected) within %.0f s of %s\'s '
                    'reload -- %s is not fed; %s rests seated at the feed '
                    'site' % (COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S, ball_label(0),
                              ball_label(1), ball_label(0)))
        elif timed_out_phase == 'await_bb_idle':
            self._end_attempt(
                'ABORTED_BB_NOT_READY(%s, ball_in_hand=%s)'
                % (self._bb_state_name(), bool(self._bb_ball_in_hand)),
                'Ball Butler never reported ready (IDLE, ball in hand, '
                'connected) within the deadline -- the platform is at rest '
                'under the aim point (the bridge REST\'s rest tail)')
        else:
            self._end_attempt(
                'ABORTED_NO_ANNOUNCEMENT',
                'no ThrowAnnouncement from ball_butler within the deadline '
                '-- BB\'s own countdown cannot be aborted and the ball may '
                'still come; the platform is at rest under the aim point '
                '(the bridge REST\'s rest tail), the safest place to wait')

    def _check_reload_lane_refused(self) -> None:
        """C5b (2026-09-28): the 2026-09-27 22:37 sitting's guard latch
        fired with NO `LANE_REFUSED` END ever logged. Root cause: the
        reload bridge (`compile_reload_wait`) is a ONE-skill schedule, and
        `SkillExecutor.done` is "every skill dispatched" — true the INSTANT
        the REST is sent to `trajectory/install_segment`, not once it has
        physically settled. `_on_tick` therefore nulls `self._executor` the
        same tick it dispatches (measured: the REST's own hand-homing move
        ran 6.42 s in the field), and `hand_lane_refused` is read from
        INSIDE `self._executor.tick`'s own `observations` callback — with
        no executor left, it is never read again for the rest of that move.
        An ordinary self-toss/hop schedule has THROW/CATCH/REST left to
        dispatch after its own opening REST, so this gap is unique to the
        reload bridge.

        Runs every tick while `_reload_ctx` is armed (ANY phase — the
        bridge REST or its rest tail is what is physically streaming for
        the whole reload wait, not only `await_bb_idle`), independent of
        `self._executor`: the same fail-closed fact `LANE_REFUSED`
        already names, checked at the one place still watching once the
        bridge's own executor has retired."""
        with self._reload_lock:
            ctx = self._reload_ctx
            reloading = ctx is not None
            # human_catch with a LIVE executor (a per-Throw CATCH or a REST):
            # that executor's own observation owns the refusal. Ending here
            # too would, when the counter moves between this check and the
            # executor's tick, arm a second hold and print a second end line.
            hc_live = (reloading and getattr(ctx, 'kind', '') == 'human_catch'
                       and self._executor is not None)
        if (not reloading or hc_live
                or not self._hand_lane_refused(time.perf_counter())):
            return
        self._end_attempt(
            ex.LANE_REFUSED,
            'the firmware refused a streamed lane (legs or hand; '
            'sched_refused moved) during a reload wait and is HOLDING it -- '
            'holding the plan before the refused command walks into '
            'MAX_DEVIATION', force_hold=True)

    def _maybe_fire_reload_throw(self) -> None:
        """C1 (2026-09-28): fire `bb/throw_at_target` the moment Ball
        Butler's own heartbeat reports ready (IDLE, ball in hand,
        connected) — called from `_on_tick`, after the timeout/lane-refused
        checks above, so a `ctx` they just ended is never fired on.

        Marks `ctx.phase = 'firing'` under `_reload_lock` BEFORE releasing
        it and making the blocking `bb/throw_at_target` round trip in
        `_fire_reload_throw`: `_on_tick` re-enters on `_cbgroup`'s
        `ReentrantCallbackGroup` (the same reason the install client
        tolerates a concurrent tick), so without this a second concurrent
        tick would see the SAME `await_bb_idle` phase and fire a second
        throw while the first is still in flight."""
        with self._reload_lock:
            ctx = self._reload_ctx
            ready = (ctx is not None and ctx.phase == 'await_bb_idle'
                    and self._bb_state == int(proto.BallButlerStates.IDLE)
                    and self._bb_ball_in_hand and self._bb_connected
                    and self._bb_heartbeat_fresh()
                    and (ctx.bb_left_idle or not ctx.reload_sent))
            if not ready:
                return
            ctx.phase = 'firing'
        self._fire_reload_throw(ctx)

    def _chain_guarded(self, chain_ctx, apply, what: str) -> bool:
        """Run ``apply()`` under ``_tick_lock`` + ``_reload_lock`` only while
        ``chain_ctx`` is still THE reload context and no END decided the goal
        (`_ended_code_for_swap`) -- the columns chain's own copy of the
        reload executor swaps' guard (plan `columns-empty-cup-two-feed.md`
        P3). True when applied; False drops the chain step (a Stop, timeout,
        refused lane or other END already took the attempt and must not be
        resurrected by a step the tick started before it landed)."""
        got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
        if not got_lock:
            self.get_logger().warning(
                'columns chain: could not acquire the tick lock within %.1f s '
                '-- installing %s without it' % (_STOP_LOCK_WAIT_S, what))
        try:
            with self._reload_lock:
                ended = self._ended_code_for_swap()
                current = self._reload_ctx is chain_ctx and not ended
                if current:
                    apply()
        finally:
            if got_lock:
                self._tick_lock.release()
        if not current:
            self.get_logger().info(
                'columns chain: %s dropped -- the attempt already ended (%s)'
                % (what, ended or 'stopped, timed out or refused'))
        return current

    def _resolve_chain_on_retire(self, executor) -> None:
        """Ball A's reload executor retired (`_on_tick`'s ``done`` block,
        under ``_tick_lock``, BEFORE `_log_attempt_end`): a columns chain ctx
        in ``await_reload_a`` either ENDS with it (an ``end_code`` -- a
        missed catch, a refused lane, a Stop: the attempt is over, Ball
        Butler is never asked for B) or opens the chain GATE
        (``await_chain_gate``, deadline `COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S`
        from now). No-op for every other ctx/executor."""
        with self._reload_lock:
            ctx = self._reload_ctx
            if (ctx is None or getattr(ctx, 'kind', '') != 'columns_chain'
                    or ctx.phase != 'await_reload_a'
                    or ctx.a_executor is not executor):
                return
            if executor.end_code:
                self._reload_ctx = None
                return
            ctx.phase = 'await_chain_gate'
            ctx.deadline_mono = (time.perf_counter()
                                 + COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S)
        self.get_logger().info(
            'columns: %s reloaded -- waiting for it to settle and for Ball '
            'Butler to refill (up to %.0f s), then feeding %s'
            % (ball_label(0), COLUMNS_CHAIN_BB_REFILL_TIMEOUT_S, ball_label(1)))

    def _chain_gate_open(self, ctx) -> bool:
        """The columns chain GATE (plan P3 § 1.2), caller holds
        ``_reload_lock``: ball A's DECAY REST has ended (``now >=
        ctx.decay_end_abs``, node clock), the debounced cup reads SEATED,
        and Ball Butler is ready for B -- heartbeat fresh, connected, IDLE,
        ball in hand (it refills on its own after A's throw, ~5-10 s, owner
        O1). A's clean retire is implied by the phase."""
        now = self.get_clock().now().nanoseconds / 1e9
        return (now >= ctx.decay_end_abs
                and self._cup_state()[0] == ball_possession.EVIDENCE_SEATED
                and self._bb_heartbeat_fresh() and self._bb_connected
                and self._bb_state == int(proto.BallButlerStates.IDLE)
                and bool(self._bb_ball_in_hand))

    def _maybe_advance_chain(self) -> None:
        """The columns chain's tick step (next to `_maybe_fire_reload_throw`):
        once the gate opens (`_chain_gate_open`), mark the ctx ``chaining``
        under ``_reload_lock`` (a concurrent reentrant tick must not start
        the step twice; `_check_reload_timeout` skips it) and run the SAME
        tail the SEATED path runs, `_start_columns_feed(ctx.then_columns,
        chain_ctx=ctx)`, OUTSIDE the lock (it may block on ``bb/reload``).
        A step a Stop overtook is dropped inside `_start_reload`; a bridge
        compile refusal with the chain still current ends the attempt."""
        with self._reload_lock:
            ctx = self._reload_ctx
            if (ctx is None or getattr(ctx, 'kind', '') != 'columns_chain'
                    or ctx.phase != 'await_chain_gate'
                    or self._ended_code_for_swap()
                    or not self._chain_gate_open(ctx)):
                return
            ctx.phase = 'chaining'
        try:
            res = self._start_columns_feed(ctx.then_columns, chain_ctx=ctx)
        except Exception as exc:  # noqa: BLE001 -- 'chaining' is skipped by
            # `_check_reload_timeout`, so an escape here would hang the goal.
            self.get_logger().error(
                'columns chain: unexpected error feeding %s: %r\n%s'
                % (ball_label(1), exc, traceback.format_exc()))
            if self._still_current(ctx) and not self._ended_code_for_swap():
                self._end_attempt(
                    'ABORTED_RELOAD_ERROR(%s)' % type(exc).__name__,
                    'columns chain: %r while feeding %s -- %s rests at the '
                    'feed site (the DECAY REST terminal)'
                    % (exc, ball_label(1), ball_label(0)))
            return
        if res.success:
            self.get_logger().info(
                'columns: %s seated, Ball Butler ready -- feeding %s (%s)'
                % (ball_label(0), ball_label(1), res.message))
            return
        if self._still_current(ctx):
            self._end_attempt(
                'REJECTED_COLUMNS_UNSCHEDULABLE',
                'columns chain: %s -- %s is held seated at rest at the feed '
                'site (the DECAY REST terminal)' % (res.message, ball_label(0)))

    def _swapped_in_and_live(self, ctx) -> bool:
        """True when ``ctx`` stopped being current because ITS announcement
        swapped the compiled executor in (``ctx.installed_executor``, set by
        the three swaps under both locks) and that attempt has NOT ended
        since: the executor is still the live one, `_reload_throw_inflight`
        still armed (every end path clears it, or the executor's retirement
        does), and no END decided the goal (`_ended_code_for_swap`). False
        for every other way a ctx stops being current -- a Stop / timeout /
        refused lane / compile refusal clears it without installing
        anything. Read under `_reload_lock` only: `_fire_reload_throw` runs
        on a tick thread that does NOT hold `_tick_lock` (`_on_tick` calls
        it before acquiring), and every field read here is written before
        the writer's own `_maybe_cancel_bb_throw`, which is all the
        exactly-one-cancel argument needs."""
        with self._reload_lock:
            installed = getattr(ctx, 'installed_executor', None)
            return (installed is not None
                    and self._executor is installed
                    and self._reload_throw_inflight
                    and not self._ended_code_for_swap())

    def _bb_throw_awaited_live(self) -> bool:
        """True while an attempt that is WAITING ON Ball Butler's ball is
        live and has not ended -- either still in the pre-announcement
        wait (`_reload_ctx` in ``await_announcement``) or with the announced
        executor swapped in (`_reload_throw_inflight` AND
        `_bb_throw_dispatched`) -- and no END has
        decided the goal (`_ended_code_for_swap`). The phantom-catch
        guard's predicate (`_on_bb_throw_outcome`): a NOT-thrown verdict
        arriving while this holds ends the attempt; one arriving after it
        stops holding is the echo of an end that already happened. Caller
        holds `_reload_lock`."""
        if self._ended_code_for_swap():
            return False
        ctx = self._reload_ctx
        if ctx is not None and ctx.phase == 'await_announcement':
            return True
        return bool(self._reload_throw_inflight and self._bb_throw_dispatched)

    def _still_current(self, ctx) -> bool:
        """True while ``ctx`` is still THE reload context -- the guard every
        blocking step of `_fire_reload_throw` re-checks before it ends the
        attempt, because the tick keeps running (ReentrantCallbackGroup) while
        that method waits on Ball Butler."""
        with self._reload_lock:
            return self._reload_ctx is ctx

    def _fire_reload_throw(self, ctx) -> None:
        """`bb/throw_at_target`, fired once by `_maybe_fire_reload_throw`
        (`ctx` already marked `firing`). Any failure below ENDS the attempt
        through `_end_attempt` (C4: this runs well after the bridge
        executor exists, exactly the "after the bridge executor exists"
        case that must never leave a live executor behind an already-
        decided outcome) rather than returning anything — there is no
        service response left to return to; the Juggle goal was ACCEPTED
        back when `_start_reload` armed `await_bb_idle`.

        `delay_s` reads `ctx.bridge`'s OWN end instant
        (`Skill.t_abs_s` — "the wall-clock instant the [REST reaches
        rest]", `schedule.Skill`'s own docstring) rather than
        `pattern.floor_lift_s` (the pre-C1 code's proxy): BB's own
        CHECKING_BALL cycle plus this call's own service round trip both
        elapse BETWEEN `_start_reload` arming `await_bb_idle` and this
        method running, so "now" here is not "now" at `_start_reload` --
        using the bridge's own absolute settle instant is the one number
        that stays correct regardless of how long that wait took."""
        now = self.get_clock().now().nanoseconds / 1e9
        bridge_end_abs = float(ctx.bridge.skills[-1].t_abs_s)
        # `PRETILT_S` covers `compile_reload`'s own PRE-TILT REST, which
        # runs AFTER the bridge and BEFORE the reload CATCH — a reload-only
        # phase. Columns has no such phase (the bridge hands straight into
        # the FEED WAIT; `compile_columns`'s initial CATCH is the very next
        # thing), so it is not added there (R5, 2026-09-30).
        pretilt_margin_s = PRETILT_S if ctx.kind == 'reload' else 0.0
        delay_s = max(bridge_end_abs - now + pretilt_margin_s + LEAD_S,
                     _BB_THROW_DELAY_FLOOR_S)
        # B4 (columns only): walk Ball Butler's own request BACK by its
        # measured landing bias (`bias = landing - request`) so its landing
        # error cancels -- `columns_feed_bb_bias_mm`'s own docstring. The
        # bias is robot-frame xy, so it is subtracted IN THE ROBOT FRAME,
        # before `_mocap_aim_point_mm` carries the aim robot -> world with
        # the attempt's snapshot (until 2026-10-19 it was subtracted after,
        # in the mocap frame -- the same thing only while R is the identity).
        bias = (self._columns_feed_bb_bias_mm() if ctx.kind == 'columns'
                else None)
        self._warn_bias_with_aim_learner(bias)
        frame = self._snapshot_frame()
        aim_x, aim_y, aim_z = _mocap_aim_point_mm(
            ctx.aim_site, CATCH_CUP_Z_MM, self._mocap_to_schedule_mm,
            frame=frame, bias_mm=bias)
        if not frame.is_identity():
            self.get_logger().debug(
                'BB aim: robot frame (%.1f, %.1f, %.1f) mm -> world (%.1f, '
                '%.1f, %.1f) mm' % (
                    *frame.to_robot((aim_x, aim_y, aim_z)).tolist(),
                    aim_x, aim_y, aim_z))
        req = BallButlerThrow.Request()
        req.use_target_point = True
        req.target_name = self._robot_name
        req.target_point_global_mm = Point(x=aim_x, y=aim_y, z=aim_z)
        req.throw_delay_s = float(delay_s)

        if not self._bb_throw_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            if self._still_current(ctx):
                self._end_attempt('ABORTED_BB_THROW_UNAVAILABLE',
                                  'reload refused: bb/throw_at_target unavailable')
            return
        # BUG-2 (audit 2026-11-03): the identity window opens from a clock
        # read taken HERE, after `wait_for_service` returned -- `now` above
        # predates a wait of up to `_SERVICE_WAIT_S`, and Ball Butler stamps
        # its release from ITS OWN `now` inside the handler, after the wait.
        window_now = self.get_clock().now().nanoseconds / 1e9

        # C2: armed BEFORE the call (not after `_wait_future` returns) so an
        # announcement delivered while the call is in flight is accepted,
        # not read as "no reload awaiting one" (`_on_announcement`'s pop-
        # first-then-check-None shape) -- the 2026-09-27 field bug this
        # closes armed AFTER the call returned, and the announcement (then
        # published synchronously inside `bb/throw_at_target`'s OWN service
        # handler, C2b) arrived first. `_RELOAD_TOF_CEILING_S` stands in for
        # the real `predicted_tof_s` (not known until the call below
        # returns) -- every reload throw targets the same catch cup from
        # the same BB mount, so a fixed ceiling on its own reachable-
        # workspace ToF is a closed form, not a guess threaded through a
        # second call.
        deadline_mono = (time.perf_counter() + delay_s + _RELOAD_TOF_CEILING_S
                         + RELOAD_ANNOUNCE_TIMEOUT_S)
        with self._reload_lock:
            ctx.phase = 'await_announcement'
            ctx.deadline_mono = deadline_mono
            # This attempt has now asked Ball Butler for a throw: the
            # phantom-catch guard may attribute a BY_HOST verdict to it.
            self._bb_throw_dispatched = True
            # BUG-2: the identity the verdict must carry; `window_now` is
            # wall time (the ROS clock, read after `wait_for_service`), the
            # same clock `ball_butler_node` stamps `goal.release_wall_s` on,
            # and `delay_s` is exactly what `req` asks it for. Set in the
            # SAME lock block that arms `_reload_throw_inflight` (audit
            # 2026-11-03): from the handler's view the window exists the
            # moment the flag is True, so no suffixed verdict can take the
            # unfiltered path in a gap. Every end path clears both.
            self._reload_throw_inflight = True
            self._bb_throw_release_window = ti.release_window(
                window_now, delay_s)

        throw_resp = self._wait_future(_call_service(self._bb_throw_cli, req))
        # Record the pending release BEFORE any end path below can run: an
        # accepted throw, or an unanswered one (it may still have executed --
        # a cancel answered NOTHING_PENDING costs nothing). Not a refusal.
        if throw_resp is None or bool(throw_resp.success):
            pending_delay_s = (float(throw_resp.throw_delay_s)
                               if throw_resp is not None else float(delay_s))
            with self._bb_cancel_lock:
                self._bb_pending_release_mono = (
                    time.perf_counter() + pending_delay_s)
        if not self._still_current(ctx):
            # "ctx no longer current" has TWO causes, and only one is an end
            # (2026-10-13 22:29 launch: every Ball Butler throw cancelled the
            # instant it was dispatched, then JB caught a phantom):
            #
            # (a) the announcement's executor SWAP retired the ctx. Ball
            #     Butler publishes its ThrowAnnouncement synchronously inside
            #     the `bb/throw_at_target` handler, so this is the NORMAL
            #     success ordering -- the attempt is live, the throw is ours,
            #     and the release just recorded stays pending for whichever
            #     real end comes later. Nothing to do.
            # (b) another path (a `sched_refused` bump via
            #     `_check_reload_lane_refused`, a Stop, the timeout, a compile
            #     refusal) ENDED this attempt while we were blocked. With the
            #     bridge executor retired, `_end_attempt` would write
            #     `_goal_end_code` a second time and the Juggle result would
            #     lose the reason that actually stopped the machine
            #     (2026-09-28 audit), so no second END here; the hold that
            #     path armed stays. If that end ran its cancel BEFORE this
            #     throw was recorded it found nothing to cancel, so the throw
            #     it overtook is cancelled here (at most once: the record is
            #     popped, so an end that ran AFTER the record already took it).
            #
            # Exactly one path cancels: the record above is written BEFORE
            # this check, and every end path makes its end visible to
            # `_swapped_in_and_live` BEFORE it calls `_maybe_cancel_bb_throw`.
            if self._swapped_in_and_live(ctx):
                self.get_logger().debug(
                    'reload: bb/throw_at_target answered after the '
                    'announcement swapped the schedule in -- the attempt is '
                    'live, the throw stays pending')
                return
            self._maybe_cancel_bb_throw('ENDED_DURING_BB_DISPATCH')
            return
        if throw_resp is None:
            self._end_attempt(
                'ABORTED_BB_THROW_TIMEOUT',
                'reload refused: no response from bb/throw_at_target within '
                '%.1f s (the request may still have been executed -- check '
                "ball_butler_node's log; this node does not know whether "
                'Ball Butler threw)' % (_SERVICE_WAIT_S,))
            return
        if not bool(throw_resp.success):
            # Same INVARIANTS.md row `_start_reload`'s bb/reload refusal
            # surfaces: an external thrower's OWN refusal, verbatim.
            end_code = 'REJECTED_BB(%s)' % (throw_resp.message,)
            self._end_attempt(end_code, end_code)
            return
        self.get_logger().debug(
            'reload: bb/throw_at_target OK (predicted_tof=%.3f s, '
            'delay=%.3f s) -- awaiting ThrowAnnouncement'
            % (throw_resp.predicted_tof_s, throw_resp.throw_delay_s))
        self.get_logger().info(
            'reload: Ball Butler throws in %.2f s (flight %.2f s)'
            % (throw_resp.throw_delay_s, throw_resp.predicted_tof_s))

    def _on_tick(self):
        """Dispatch everything due, then retire a finished executor.

        Guarded against RE-ENTRY: the install client and this timer share one
        `ReentrantCallbackGroup` (see `__init__`) so the client's response can
        be processed WHILE a tick is blocked in `_installer._wait_future` —
        the fix for the single-threaded deadlock this replaces. But that same
        reentrancy would let the executor run a SECOND tick on another thread
        while the first is still mid-install; `acquire(blocking=False)` makes
        an already-busy tick a no-op instead of a second dispatch.

        Retires on `executor.done`, not `attempt_ended` — a released ball's
        outcome can still be finalising after the attempt ends (plan § 2.7),
        and `done` is exactly `attempt_ended` when nothing is listening for
        outcomes (`on_experience is None`), so this is a strict generalisation
        of the R2 behaviour, not a change to it.

        Services the R4 reload (`_check_reload_timeout`, then
        `_check_reload_lane_refused`, then `_maybe_fire_reload_throw`, then
        the columns chain's `_maybe_advance_chain`)
        FIRST, unconditionally, in that order: all four read/write only
        `_reload_ctx` under `_reload_lock`, not `_executor`/`_tick_lock`, so
        none may be skipped when the tick lock is busy or `_executor` is
        `None` — exactly the state for most of a reload wait (see
        `_reload_ctx`'s `__init__` comment). Order matters only in that a
        `ctx` a timeout or a refused lane just ended must never also be
        fired on the same tick — each of the three re-reads `_reload_ctx`
        fresh, so an earlier one clearing it makes a later one a no-op.
        """
        self._check_reload_timeout()
        self._check_reload_lane_refused()
        self._maybe_fire_reload_throw()
        self._maybe_advance_chain()
        if not self._tick_lock.acquire(blocking=False):
            return
        # The stop an ended attempt may need runs AFTER the lock is released
        # (2026-09-29): it can be up to three blocking round trips
        # (`_stop_with_rest`'s two RESTs, then the legacy hold), and holding
        # `_tick_lock` through them would outlast the `_STOP_LOCK_WAIT_S` an
        # operator Stop waits for -- the same reason `_stop_attempt` and
        # `_end_attempt` call `_maybe_hold_pending_event` outside it.
        stop_code = None
        stop_executor = None
        hc_end = None
        try:
            # PWAY-11 P2: a `human_catch` Attempt's between-Executor steps
            # (WAITING plans, HOLDING watches the cup, RETURNING compiles
            # the REST), under the tick lock so this is the ONE writer that
            # swaps its executors in; BEFORE the executor block, so a CATCH
            # planned here is ticked (dispatched) on this same tick.
            hc_end = self._hc_service(
                self.get_clock().now().nanoseconds / 1e9)
            # I-EXCH-5: the set-aside executor's evidence-only tick (None
            # with the chained switch off)
            if self._jx_aside is not None:
                aside_end = self._jx_aside_service(
                    self.get_clock().now().nanoseconds / 1e9)
                if aside_end is not None and hc_end is None:
                    hc_end = aside_end
            if self._executor is not None:
                now = self.get_clock().now().nanoseconds / 1e9
                for line in self._executor.tick(now):
                    if _tick_line_is_evidence(line):
                        self.get_logger().info(line)
                    else:
                        self.get_logger().debug(line)
                self._drain_notices(self._executor)
                # The Juggle goal result's `per_throw`/`throws`/`caught`
                # (R4 U5): every finalised release gets exactly one
                # ThrowReport (`executor._finalise_outcome`), and its screen
                # line is the operator's one line for that throw.
                self._drain_reports(self._executor)
                # I-EXCH-4: the joined upgrade splices onto the plain Catch
                # this tick (or an earlier one) installed; outside
                # `_reload_lock`, as the install blocks on the service
                jx_end = self._jx_upgrade_service()
                if jx_end is not None and hc_end is None:
                    hc_end = jx_end
                if self._executor.attempt_ended:
                    if (self._executor.end_code == ex.LANE_REFUSED
                            and not self._hold_forced_code):
                        # Armed once per attempt (the flag below), consumed by
                        # `_maybe_hold_pending_event` on the same call.
                        self._hold_forced_code = ex.LANE_REFUSED
                        with self._pending_lock:
                            self._force_hold = True
                    stop_code = self._executor.end_code
                    stop_executor = self._executor
                if self._executor.done:
                    # Captured HERE (R4 U5) — `self._executor.end_code` is
                    # gone the instant the line below runs, and
                    # `_juggle_execute` reads `_goal_end_code` only after
                    # `_goal_done_event` fires (`_maybe_signal_goal_done`).
                    #
                    # READ `end_code` DIRECTLY, not gated on `attempt_ended`
                    # (R5, D3 fix, 2026-09-30): every code setter used to
                    # pair with `attempt_ended = True` in the same block, so
                    # the two were interchangeable -- D3's
                    # `DROPPED_SURVIVOR_STOPPED` is the one exception
                    # (`attempt_ended` deliberately stays False so `tick`
                    # keeps dispatching the survivor's tail), and the old
                    # ternary silently laundered it back to '' here, so the
                    # Juggle result never carried the drop. `end_code`
                    # defaults to '' (`SkillExecutor.__init__`) and is set
                    # ONLY on these named paths, so reading it straight is
                    # equivalent for every pre-D3 path and correct for D3.
                    self._goal_end_code = self._executor.end_code
                    self._goal_feed_missed += int(getattr(
                        self._executor, 'missed_feed_catches', 0) or 0)
                    self._goal_missed_catches += int(getattr(
                        self._executor, 'missed_catch_drops', 0) or 0)
                    # human_catch's own booking (never the Feed's, above)
                    self._goal_human_caught += int(getattr(
                        self._executor, 'human_caught', 0) or 0)
                    self._goal_human_missed += int(getattr(
                        self._executor, 'missed_human_catches', 0) or 0)
                    # Columns two-feed chain (P3): ball A's clean retire
                    # opens the chain gate (ctx stays armed, so the line
                    # below stays silent and the goal stays running); an
                    # ended A clears the ctx so the line below reports it.
                    self._resolve_chain_on_retire(self._executor)
                    # human_catch: a per-Throw / REST executor retired; an
                    # ending code clears the ctx so the line below reports
                    # it, a continuing one keeps the Attempt (and the goal)
                    # running.
                    # I-PLAN-19: a closing ctx's level REST retiring hands
                    # back the exit's own end line (printed after the lock).
                    hc_report = self._hc_on_retire(self._executor)
                    if hc_report is None:
                        self._log_attempt_end(self._executor)
                    else:
                        hc_end = hc_report
                    self._executor = None
                    with self._reload_lock:
                        self._reload_throw_inflight = False
                        # Not while a reload/feed wait is still armed: the
                        # bridge REST's own executor retires mid-wait (C5b),
                        # possibly AFTER the throw was dispatched, and the
                        # announced executor has yet to swap in.
                        if self._reload_ctx is None:
                            self._bb_throw_dispatched = False
                            self._bb_throw_release_window = None
                    # human_catch: the tick that retires an executor also
                    # runs the between-executor step, so a missed Ball's
                    # return REST (or the next plan) is swapped in on this
                    # tick rather than one tick later. No-op without an hc
                    # ctx; `hc_end` is None here (the first call saw a live
                    # executor and returned at once).
                    if hc_end is None:
                        hc_end = self._hc_service(
                            self.get_clock().now().nanoseconds / 1e9)
        finally:
            self._tick_lock.release()
        if stop_code is not None:
            self._maybe_hold_pending_event(stop_code, executor=stop_executor)
            self._maybe_cancel_bb_throw(stop_code)
        if hc_end is not None:
            self._hc_finish(hc_end)
        self._maybe_signal_goal_done()

    def _frame_offset_mm(self):
        """The session's mocap-vs-commanded platform offset magnitude (mm),
        or ``None`` when the frame check has not produced one."""
        if self._mocap_to_schedule_mm is None:
            return None
        return math.hypot(*self._mocap_to_schedule_mm)

    def _log_at(self, severity: str, text: str) -> None:
        """Log ``text`` at ``severity`` -- ONE CALL SITE PER SEVERITY, and it
        must stay that way: Foxy's rclpy remembers the severity each call site
        (file, line, bytecode offset) first logged at and raises ``ValueError:
        Logger severity cannot be changed between calls`` if it changes. A
        single dispatching call here killed skill_node mid-attempt on
        2026-09-29 (the first MISSED throw, WARN, after a CAUGHT one, INFO).
        tests/ros/conftest.py's MockLogger enforces the same rule."""
        logger = self.get_logger()
        if severity == 'ERROR':
            logger.error(text)
        elif severity == 'WARN':
            logger.warning(text)
        else:
            logger.info(text)

    def _drain_notices(self, executor) -> None:
        """Log the executor's operator-level notices (the D2 closing decay's
        plan / dispatch / refusal / cancellation, which `tick` returns only as
        debug lines) at their severity, once each. Consumes `executor.notices`."""
        notices = getattr(executor, 'notices', None)
        if not isinstance(notices, list):
            return
        while notices:
            severity, text = notices.pop(0)
            self._log_at(severity, text)

    def _on_set_parameters(self, params):
        """Validation hook for the runtime-settable parameters:
        `planner_mode` (accepted only inside `uc.PLANNER_MODES`, refused by
        name otherwise) and `debug_force_catch_refusal_once` (D2 rehearsal
        hook): the latter is REFUSED
        (logged, ignored, prior value kept) while a goal is active -- arming a
        refusal under a live attempt would end it -- and otherwise arms (True)
        or disarms (False) the one-shot. Everything else passes through."""
        from rcl_interfaces.msg import SetParametersResult
        for param in params:
            if param.name == 'planner_mode':
                if str(param.value) not in uc.PLANNER_MODES:
                    self.get_logger().warning(
                        'REFUSED planner_mode=%r: not one of %s (param NOT '
                        'applied)' % (param.value, list(uc.PLANNER_MODES)))
                    return SetParametersResult(
                        successful=False,
                        reason='planner_mode must be one of %s'
                        % list(uc.PLANNER_MODES))
                # Between attempts only: the executor's planner choice is frozen
                # at goal accept while every InstallSegment request re-reads the
                # live value, so a mid-goal flip would solve the remaining
                # installs under a planner the online check was not made under
                # (until 2026-11-06: the box and the learner's clipping were not
                # selected under — the twin the stamp existed to close).
                # Runsheet P3-3 ("applies from the NEXT goal") by construction.
                if (self._attempt_running()
                        and str(param.value) != self._planner_mode()):
                    self.get_logger().warning(
                        'REFUSED planner_mode=%r: a goal is active (param NOT '
                        'applied) -- set it between attempts' % (param.value,))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set planner_mode between '
                               'attempts')
                continue
            if param.name == 'carry_zvd':
                if not isinstance(param.value, bool):
                    self.get_logger().warning(
                        'REFUSED carry_zvd=%r: not a bool (param NOT applied)'
                        % (param.value,))
                    return SetParametersResult(
                        successful=False, reason='carry_zvd must be a bool')
                # Between attempts only, for the same reason as planner_mode:
                # the executor's planner choice is frozen at goal accept.
                if (self._attempt_running()
                        and bool(param.value) != self._carry_zvd()):
                    self.get_logger().warning(
                        'REFUSED carry_zvd=%r: a goal is active (param NOT '
                        'applied) -- set it between attempts' % (param.value,))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set carry_zvd between '
                               'attempts')
                continue
            if param.name == 'catch_outward_authority_mm':
                # BUG-78 (owner 2026-11-29): above the bound is refused here
                # by name; `_catch_outward_authority_m` still clamps what a
                # launch override (which bypasses this hook) brings in.
                why = nom.outward_authority_refusal(param.value)
                if why is not None:
                    self.get_logger().warning(
                        'REFUSED catch_outward_authority_mm=%r (param NOT '
                        'applied): %s' % (param.value, why))
                    return SetParametersResult(successful=False, reason=why)
                continue
            if param.name == 'columns_angle_deg':
                if (self._attempt_running()
                        and float(param.value)
                        != float(self.get_parameter('columns_angle_deg').value)):
                    self.get_logger().warning(
                        'REFUSED columns_angle_deg=%r: a goal is active '
                        '(param NOT applied) -- set it between attempts'
                        % (param.value,))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set columns_angle_deg '
                               'between attempts')
                if not math.isfinite(float(param.value)):
                    return SetParametersResult(
                        successful=False,
                        reason='columns_angle_deg must be finite')
            if param.name == 'columns_step_deg':
                v_ = float(param.value)
                if v_ != 0.0:
                    try:
                        check_rotating_step(v_)
                    except ValueError as exc:
                        self.get_logger().warning(
                            'REFUSED columns_step_deg=%r: %s (param NOT '
                            'applied)' % (param.value, exc))
                        return SetParametersResult(successful=False,
                                                   reason=str(exc))
                if (self._attempt_running()
                        and v_ != float(
                            self.get_parameter('columns_step_deg').value)):
                    self.get_logger().warning(
                        'REFUSED columns_step_deg=%r: a goal is active '
                        '(param NOT applied) -- set it between attempts'
                        % (param.value,))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set columns_step_deg '
                               'between attempts')
                continue
            if param.name == 'apex_m_ball2':
                # Between attempts only: the high-low schedule is compiled at
                # accept, so a mid-goal change would not apply anyway -- refuse
                # it rather than let the operator believe it did.
                if (self._attempt_running()
                        and float(param.value)
                        != float(self.get_parameter('apex_m_ball2').value)):
                    self.get_logger().warning(
                        'REFUSED apex_m_ball2=%r: a goal is active (param NOT '
                        'applied) -- set it between attempts' % (param.value,))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set apex_m_ball2 between '
                               'attempts')
                continue
            if param.name in ('landing_offset_x_mm', 'landing_offset_y_mm'):
                # BUG-80. The range is the same bound goal accept re-checks
                # (the authority can change after this is set); between
                # attempts only, because the schedule is compiled at accept.
                cur_x, cur_y = self._landing_offset_mm()
                is_x = param.name == 'landing_offset_x_mm'
                refusal = nom.landing_offset_refusal(
                    param.value if is_x else cur_x,
                    cur_y if is_x else param.value,
                    float(self.get_parameter(
                        'learner_lateral_authority_mm').value))
                if refusal is not None:
                    self.get_logger().warning(
                        'REFUSED %s=%r: %s (param NOT applied)'
                        % (param.name, param.value, refusal))
                    return SetParametersResult(successful=False, reason=refusal)
                # _goal_starting too: goal accept reads this parameter twice (the
                # check and the record, then the Pattern), and the two must agree.
                if ((self._attempt_running() or self._goal_starting)
                        and float(param.value) != (cur_x if is_x else cur_y)):
                    self.get_logger().warning(
                        'REFUSED %s=%r: a goal is active (param NOT applied) '
                        '-- set it between attempts' % (param.name, param.value))
                    return SetParametersResult(
                        successful=False,
                        reason='a goal is active -- set %s between attempts'
                        % (param.name,))
                continue
            if param.name != _DEBUG_FORCE_CATCH_REFUSAL_PARAM:
                continue
            want = bool(param.value)
            if want and self._attempt_running():
                self.get_logger().warning(
                    'REFUSED %s=True: a goal is active -- set it between '
                    'attempts (param NOT applied)'
                    % _DEBUG_FORCE_CATCH_REFUSAL_PARAM)
                return SetParametersResult(
                    successful=False,
                    reason='a goal is active -- set %s between attempts'
                    % _DEBUG_FORCE_CATCH_REFUSAL_PARAM)
            with self._debug_force_catch_lock:
                self._debug_force_catch_refusal_armed = want
        return SetParametersResult(successful=True)

    def _landing_offset_mm(self):
        """BUG-80: the node's commanded landing offset ``(x, y)``, mm."""
        return (float(self.get_parameter('landing_offset_x_mm').value),
                float(self.get_parameter('landing_offset_y_mm').value))

    def _consume_debug_force_catch_refusal(self) -> bool:
        """True exactly once per arming: the next CATCH install is to be
        refused on purpose. Logs the WARN (one call site, every firing) and
        resets the parameter to False."""
        with self._debug_force_catch_lock:
            if not self._debug_force_catch_refusal_armed:
                return False
            self._debug_force_catch_refusal_armed = False
        self.get_logger().warning(
            'DEBUG %s FIRED: refusing this CATCH on purpose (CATCH_AXIS) -- '
            'resetting the parameter to False' % _DEBUG_FORCE_CATCH_REFUSAL_PARAM)
        self._reset_debug_force_catch_param()
        return True

    def _reset_debug_force_catch_param(self) -> None:
        """Write the debug parameter back to False through the node's own
        parameter store (so `ros2 param get` reads False, not a stale True)."""
        try:
            from rclpy.parameter import Parameter
            param = Parameter(_DEBUG_FORCE_CATCH_REFUSAL_PARAM,
                              Parameter.Type.BOOL, False)
        except ImportError:
            # Offline (mocked rclpy): the mock store reads .name / .value.
            param = SimpleNamespace(name=_DEBUG_FORCE_CATCH_REFUSAL_PARAM,
                                    value=False)
        try:
            self.set_parameters([param])
        except Exception as exc:                                  # noqa: BLE001
            self.get_logger().error(
                'could not reset %s to False (%s) -- the one-shot is spent '
                'regardless' % (_DEBUG_FORCE_CATCH_REFUSAL_PARAM, exc))

    def _drain_reports(self, executor) -> None:
        """Log each newly finalised throw ONCE -- the operator's line for
        it (`report.throw_line`: INFO, WARN for a miss) -- and keep it for
        the Juggle result. Consumes `executor.reports`."""
        feeds = getattr(executor, 'feed_reports', None)
        while isinstance(feeds, list) and feeds:
            # Ball Butler feed catches: an INFO line, and a count for the
            # records ledger's caught figure (the feed is not one of the
            # attempt's throws, so no Juggle-result bookkeeping).
            feed = feeds.pop(0)
            self._log_at('INFO', rp.feed_line(feed))
            self._goal_feeds_caught += 1
            fs = rp.landing_score_mm(getattr(feed, 'landing_err_mm', None))
            if fs is not None:
                self._goal_feed_scores.append(fs)
        reports = getattr(executor, 'reports', None)
        if not isinstance(reports, list):
            return
        while reports:
            report = reports.pop(0)
            severity, text = rp.throw_line(report)
            self._log_at(severity, text)
            self._goal_reports.append(report)
            self._goal_outcome_lines.append(text)

    def _human_tally(self):
        """``(claimed, caught)`` human Throws for a ``human_catch`` goal's end
        line (BUG-169), else ``None``: the Throws are a person's, booked on
        their own, so the generic Feed tally would read ``0/0``."""
        if self._end_label() not in _HC_LABELS:
            return None
        return (int(self._goal_human_claimed), int(self._goal_human_caught))

    def _end_label(self) -> str:
        """The label an END line prints (BUG-77): the bare pattern, so a
        search for `<pattern> ENDED` finds a goal a Feed entered too; the
        Feed is said at the line's tail (`report.end_line(fed=)`)."""
        if self._attempt_fed and self._attempt_label.endswith(' (reload)'):
            return self._attempt_label[:-len(' (reload)')]
        return self._attempt_label

    def _release_declined_claim(self, ctx, ended: str) -> bool:
        """A compile whose executor swap was DECLINED because an END already
        decided the goal resolves its claim (sitting 2026-11-18 L3 hang): a
        claimed ``_reload_ctx`` left behind kept `_log_attempt_end` silent,
        `_maybe_signal_goal_done` false and `_refuse_if_running` true forever,
        so the Juggle goal never returned. Caller holds `_reload_lock`. Clears
        ``ctx`` only if it is still current and returns True when no executor
        is left to report the end (it retired itself on its own tick, before
        the swap): the caller then prints the end line with ``ended``, the
        real end code. A still-live refused executor reports through its own
        retire, which prints the line now that the ctx is gone."""
        if not ended or self._reload_ctx is not ctx:
            return False
        self._reload_ctx = None
        if self._executor is not None:
            return False
        self._reload_throw_inflight = False
        self._bb_throw_dispatched = False
        self._bb_throw_release_window = None
        return True

    def _log_declined_end(self, ended: str, note: str = '') -> None:
        """The attempt's end line for `_release_declined_claim` (the
        executor-less form `_end_attempt` prints). ``note`` (I-PLAN-19: a
        Tilt left behind) is appended; '' leaves the line as before."""
        severity, text = rp.end_line(
            self._end_label() or 'attempt', ended, '', self._goal_reports,
            fed=self._attempt_fed,
            missed_catches=int(self._goal_missed_catches),
            human_tally=self._human_tally())
        self._log_at(severity, text + note)

    def _log_attempt_end(self, executor, note: str = '') -> None:
        """The attempt's last line (`report.end_line`), as its executor
        retires -- unless this is the reload's opening REST retiring while
        the announcement is still awaited: that attempt is not over.

        `end_code` is read directly (R5, D3 fix, 2026-09-30) -- see the
        comment beside `_goal_end_code`'s own assignment in `_on_tick` for
        why gating on `attempt_ended` silently dropped
        `DROPPED_SURVIVOR_STOPPED`. `shadow_landing_stop` (D2) is only
        asked when nothing else ended the attempt (`end_code` empty) --
        `report.end_line`'s own docstring on the parameter."""
        with self._reload_lock:
            if self._reload_ctx is not None:
                return
        severity, text = rp.end_line(
            self._end_label() or executor.schedule.pattern,
            executor.end_code,
            executor.end_message, self._goal_reports,
            end_kind=executor.end_kind,
            shadow_landing_stop=(not executor.end_code
                                 and schedule_has_shadow_landing(
                                     executor.schedule)),
            final_catch_unverifiable=isinstance(
                getattr(executor, 'final_catch_unverifiable', None), int),
            fed=self._attempt_fed,
            missed_catches=int(self._goal_missed_catches),
            human_tally=self._human_tally())
        self._log_at(severity, text + note)

    def _maybe_signal_goal_done(self) -> None:
        """Set `_goal_done_event` the instant nothing is left running for the
        Juggle goal in progress (R4 U5) — `self._executor is None and
        self._reload_ctx is None`, NOT merely the former (see
        `_goal_done_event`'s `__init__` comment: the latter is also true
        mid-reload-wait, between the bridge REST finishing and the real
        reload schedule swapping in) — and only once `_goal_armed` (the
        goal's attempt has been installed; the start window before that is
        also "no executor, no reload"). Called at the end of every `_on_tick`
        that took the tick lock, so `_juggle_execute`'s wait can never miss
        the transition — including the one `_check_reload_timeout` alone
        causes (that function runs before the lock, in the SAME `_on_tick`
        call this method ends)."""
        with self._reload_lock:
            if (self._goal_armed and self._executor is None
                    and self._reload_ctx is None
                    and self._jx_aside is None):
                if (not self._goal_done_event.is_set()
                        and self._juggle_execute_active):
                    self._goal_result_pending = True
                self._goal_done_event.set()

    # ── attempt lifecycle ──────────────────────────────────────────────

    def _refuse_if_running(self, response):
        """``response`` refused with the shared "already running" message, or
        ``None`` when no attempt is running (the caller may proceed).

        R4 reload (brief step 1): a reload wait counts as running too, even
        while `_executor` briefly reads `None` between the bridge REST's own
        `SkillExecutor` finishing (`done`, once its one skill dispatches —
        it releases nothing, so nothing keeps it alive) and the
        announcement swapping in the real one — the whole reason
        `_reload_ctx` exists (see its `__init__` comment)."""
        with self._reload_lock:
            reloading = self._reload_ctx is not None
        # A magazine throw runs without a SkillExecutor (one rest-terminal
        # segment, then a timer collecting the miss report), so it is
        # "running" until _magazine_finish clears its context.
        if (self._executor is None and not reloading
                and self._jx_aside is None
                and self._magazine_ctx is None and not self._goal_starting
                and not self._goal_result_pending):
            return None
        response.success = False
        response.message = ('an attempt is already running — cancel the '
                            'jugglebot/juggle goal first')
        return response

    def _refuse_if_lane_latched(self, response):
        """``response`` refused when the firmware is HOLDING a latched
        scheduled lane, or ``None`` (the caller may proceed).

        R5 sitting 7 (2026-10-13): a Jetson stream stall latched the LEG
        lane mid-throw; the attempt ended, but the latch only clears on a
        disarm/arm edge, so the operator's next goal was accepted, dispatched
        Ball Butler (whose countdown cannot be aborted), and ended 0.5 s
        later on the same latch -- BB then threw at a frozen robot. Refused
        here, before any segment or `bb/throw_at_target`, on either fact on a
        FRESH `/link_status`: the latch bit (bridge >= the 2026-10-13
        publish), or `sched_refused` having risen within
        `_LANE_LATCH_RISE_WINDOW_S` (a latched lane refuses every frame,
        so the counter climbs ~40/s; works against an older bridge node).
        A stale or never-seen `/link_status` does not refuse -- the same
        "unobserved is not a refusal" choice as `_hand_lane_refused`.
        """
        now = time.perf_counter()
        if (self._sched_refused_mono <= 0.0
                or (now - self._sched_refused_mono) >= _TRAJ_STATUS_STALE_S):
            return None
        if self._lane_recovery == 'in_progress':
            response.success = False
            response.message = (
                'refused: lane recovery in progress (stage %s) -- retry in a '
                'few seconds' % (self._lane_recovery_stage or '?'))
            return response
        latched = (self._sched_hold_latched == 1
                   or any(self._fwd_hold_active.values()))   # FW 56: a held group is a latched one
        rising = (self._sched_refused_rise_mono > 0.0
                  and (now - self._sched_refused_rise_mono)
                  < _LANE_LATCH_RISE_WINDOW_S)
        if not (latched or rising):
            return None
        response.success = False
        response.message = (
            'refused: the firmware is holding a LATCHED streamed lane (%s) -- '
            'automatic recovery is pending (lane_recovery=%s); retry in a few '
            'seconds%s'
            % ('sched_hold_latched set' if latched else
               'sched_refused still rising', self._lane_recovery,
               ' -- recovery FAILED: DEACTIVATE then ACTIVATE (IDLE then '
               'TRAJECTORY in the GUI)' if self._lane_recovery == 'failed'
               else ''))
        return response

    #: Pattern names the Juggle goal accepts — `schedule.Schedule.pattern`'s
    #: own set (R4 owner decision D1), plus B2's ``columns_1ball`` (columns
    #: motion flown with one real ball — `_run_columns_1ball`) and R5
    #: sitting 4's ``columns_1ball_fed`` (the other half: ball B real and
    #: fed by Ball Butler, ball A phantom — `_run_columns(...,
    #: phantom_a=True)`). NEITHER becomes a `Schedule.pattern` value of its
    #: own: `compile_columns` always labels it 'columns' (the nomination
    #: has no separate 'columns_1ball'/'columns_1ball_fed' pattern kind —
    #: see `_run_columns_1ball`'s docstring and `_run_columns`'s own
    #: ``phantom_a`` paragraph), so this tuple names two more GOAL-facing
    #: strings than `Schedule.pattern` has values. ``magazine`` (one
    #: formulaic throw at Ball Butler's magazine, `_run_magazine`) and
    #: ``reload`` (Ball Butler feeds one ball, caught and held at the level
    #: rest, no throw — `_run_reload_only`, 2026-10-13) are the two halves
    #: of the magazine -> BB -> JB -> magazine tuning loop; neither has a
    #: box of its own (nothing the learner commands flies in either).
    #: ``oval_1ball`` / ``oval_1ball_fed`` (the fixed-role one-ball oval,
    #: ``OneBallPattern(roles='fixed')`` on the columns sites, T = sites[0]
    #: near Ball Butler) share the box label ``oval_1ball``
    #: (``_run_one_ball``); the fed variant is the same attempt that accepts
    #: only an EMPTY cup (its reload-first opening is the ordinary
    #: ``_start_reload`` -- no entry-specific code).
    #: ``columns_turned`` (JP-10): Columns on the Site pair rotated by the
    #: ``columns_angle_deg`` parameter (pose planner only; box label
    #: ``columns``, Sites named ``P1@<angle>`` / ``P2@<angle>``).
    #: ``columns_rotating`` (JP-11, map IDEA-12): Columns whose Site pair turns
    #: ``columns_step_deg`` per Beat (pose planner only; Sites ``R<k>@<angle>``;
    #: Feed Site always P1; box label ``schedule.COLUMNS_ROTATING``).
    #: ``columns_highlow`` (JP-9, map IDEA-10) is two-ball Columns with Ball 2
    #: thrown to its own Apex (node parameter ``apex_m_ball2``); its schedule
    #: and box label is ``schedule.COLUMNS_HIGHLOW``.
    _PATTERNS = ('self_toss', 'hop', 'columns', 'columns_1ball',
                'columns_1ball_fed', 'columns_turned', 'columns_highlow',
                'oval_1ball', 'oval_1ball_fed', 'polygon_walk', 'magazine',
                'reload', 'human_catch', 'centre_orbit', 'columns_rotating',
                'human_exchange')

    def _record_params(self, pattern, apex_m, separation_mm, dwell_s,
                       turned_angle_deg, apex_m_ball2,
                       landing_offset_mm=(0.0, 0.0), step_deg=None):
        """The ordered ((key, value), ...) the records ledger stores for this
        goal (FEAT-29): only what shapes the run. Apex, dwell and the planner
        mode for every Pattern; the Site separation for all but the
        single-Site ``self_toss``; ``turned_angle_deg`` for columns_turned;
        ``apex_m_ball2`` for columns_highlow. Never raises (``()`` on any
        failure): a formatting slip must not fault the goal."""
        try:
            out = [('apex_m', '%g' % round(apex_m, 3))]
            if pattern != 'self_toss':
                out.append(('separation_mm', '%g' % round(separation_mm, 1)))
            out.append(('dwell_s', '%g' % round(dwell_s, 3)))
            if pattern == 'polygon_walk':
                out.append(('polygon_n',
                            '%d' % int(self.get_parameter('polygon_n').value)))
            if pattern == 'centre_orbit':
                out.append(('orbit_n',
                            '%d' % int(self.get_parameter('orbit_n').value)))
            if pattern == 'columns_turned':
                out.append(('turned_angle_deg', '%g' % round(turned_angle_deg, 2)))
            if pattern == 'columns_rotating' and step_deg is not None:
                out.append(('step_deg', '%g' % round(step_deg, 3)))
            if pattern == 'columns_highlow' and apex_m_ball2 is not None:
                out.append(('apex_m_ball2', '%g' % round(apex_m_ball2, 3)))
            if any(landing_offset_mm):      # BUG-80: only non-zero shapes it
                out.append(('landing_offset_x_mm',
                            '%g' % round(landing_offset_mm[0], 1)))
                out.append(('landing_offset_y_mm',
                            '%g' % round(landing_offset_mm[1], 1)))
            out.append(('planner', self._planner_mode()))
            if self._planner_mode() == 'pose' and self._carry_zvd():
                out.append(('carry_zvd', 'true'))
            # FEAT-77: off the default only, so a default record is unchanged
            if self._release_acc_step() != bool(uc.RELEASE_ACC_STEP):
                out.append(('release_acc_step',
                            'true' if self._release_acc_step() else 'false'))
            return tuple(out)
        except Exception:  # noqa: BLE001 -- never the goal's fault
            return ()

    def _start_pattern(self, goal) -> SimpleNamespace:
        """The Juggle goal's shared no-motion refusal ladder + schedule
        compile (R4 owner decision D3, U5): merges the R2/R3
        the deleted columns-start and self-toss-start Trigger
        services (deleted — one path, plan § 0) into one method, branching
        only where the compilers differ. Called synchronously from the
        action's ``goal_callback`` (``_juggle_goal``), never from
        ``execute_callback`` — a refusal must reject the GOAL, not abort an
        already-accepted one.

        Returns ``SimpleNamespace(success, message)`` — the same shape the
        deleted Trigger services returned, so every existing assertion on
        ``.success``/``.message`` reads unchanged.
        """
        pattern = str(getattr(goal, 'pattern', ''))
        if pattern not in self._PATTERNS:
            return SimpleNamespace(
                success=False,
                message=('refused: pattern %r is not one of %s'
                         % (pattern, self._PATTERNS)))
        # The running test and the `starting` mark are ONE atomic step.
        with self._goal_start_lock:
            refused = self._refuse_if_running(SimpleNamespace(success=None,
                                                              message=None))
            if refused is not None:
                return refused
            self._goal_starting = True
            # FEAT-77: ONE read of trajectory_node's release shape per goal,
            # inside the start lock: the nomination below, the first-cycle
            # check and every InstallSegment request of this goal use it.
            self._release_acc_step_goal = self._traj_release_acc_step()
            self._warn_if_release_shape_unconfirmed('goal start')
            token = self._arm_motion_note(pattern)
        try:
            result = self._start_pattern_body(goal, pattern)
            result.motion_token = token
            return result
        finally:
            self._goal_starting = False

    def _start_pattern_body(self, goal, pattern) -> SimpleNamespace:
        """:meth:`_start_pattern`'s ladder after the atomic running test
        (the ``_goal_starting`` mark is held by the caller)."""
        refused = self._refuse_if_lane_latched(SimpleNamespace(success=None,
                                                               message=None))
        if refused is not None:
            return refused
        # Cup decision at ACCEPT (owner ask 2026-10-14; cup-keyed 2026-10-17):
        # the debounced cup evidence picks the attempt's FIRST skill (EMPTY ->
        # Ball Butler reload catch, SEATED -> throw of the held ball) and
        # refuses what no first skill fits. the goal has no reload flag: the
        # derived `reload` below is the only one. After the running/lane
        # refusals (they keep their own reason), BEFORE the bookkeeping reset
        # below and before the per-pattern dispatch (`_start_reload` asks
        # Ball Butler -- a refused goal never does).
        cup_msg, reload = self._accept_cup_decision(pattern)
        if cup_msg is not None:
            return SimpleNamespace(success=False, message=cup_msg)
        # BUG-113 (owner 2026-11-18): a FED goal (`reload`: it opens by waiting
        # for a Ball Butler Feed) outside TRAJECTORY would end itself
        # ABORTED_MODE_CHANGED on the executor's first tick while Ball
        # Butler's announcement claimed the Feed context. The fact is the
        # executor's own (`_observations`: a FRESH `trajectory/status` saying
        # TRAJECTORY), so a never-seen or stale status refuses too -- exactly
        # what the first tick would conclude. Before the bookkeeping reset and
        # any Ball Butler request.
        if reload and not (
                self._traj_status_mono > 0.0
                and (self._obs_clock() - self._traj_status_mono)
                < _TRAJ_STATUS_STALE_S
                and self._traj_status.mode == 'TRAJECTORY'):
            return SimpleNamespace(
                success=False,
                message=('%s -- refused: the orchestrator is not in TRAJECTORY '
                         '(no fresh trajectory/status says so), and %s opens '
                         'with a Ball Butler Feed that a mode change would '
                         'strand; switch to TRAJECTORY (Activate), then send '
                         'the goal again; nothing moves and Ball Butler is not '
                         'asked' % (ex.REJECTED_NOT_TRAJECTORY, pattern)))
        if pattern in _HC_LABELS:
            refusal = self._hc_accept_refusal()
            if refusal is None and pattern == 'human_exchange':
                refusal = self._hx_accept_refusal()
            if refusal is not None:
                return SimpleNamespace(success=False, message=refusal)

        apex_m =(float(goal.apex_m) or float(self.get_parameter('apex_m').value))
        separation_mm = (float(goal.separation_mm)
                         or float(self.get_parameter('separation_mm').value))
        # One dwell per goal (2026-10-21, owner): the goal's, else the Pattern's default.
        dwell_s = (float(goal.dwell_s) or _pattern_default_dwell_s(pattern))
        n_throws = (int(goal.num_cycles)
                   or int(self.get_parameter('n_throws').value))
        if pattern in _HC_LABELS:
            # The goal's own count of claimed human Throws: 0 = until Stop
            # (never the self-toss `n_throws` parameter).
            n_throws = max(0, int(goal.num_cycles))
        turned_angle_deg = 0.0
        if pattern == 'columns_turned':
            # No-motion refusals by name, before anything is built. The level
            # planner is direction-sensitive (owner, 2026-10-30): every
            # turned cell is planned under `pose` only.
            turned_angle_deg = float(self.get_parameter('columns_angle_deg').value)
            refusal = self._turned_refusal(turned_angle_deg)
            if refusal is not None:
                return SimpleNamespace(success=False, message=refusal)
        step_deg = None
        if pattern == 'columns_rotating':
            step_deg = float(self.get_parameter('columns_step_deg').value)
            refusal = self._rotating_refusal(
                step_deg, apex_m, separation_mm, dwell_s)
            if refusal is not None:
                return SimpleNamespace(success=False, message=refusal)
        # BUG-80: re-checked here because the authority may have moved since
        # the offset was set, and only a goal knows its Pattern.
        landing_offset_mm = self._landing_offset_mm()
        refusal = nom.landing_offset_refusal(
            landing_offset_mm[0], landing_offset_mm[1],
            float(self.get_parameter('learner_lateral_authority_mm').value),
            pattern=pattern)
        if refusal is not None:
            return SimpleNamespace(success=False, message=refusal)
        if any(landing_offset_mm) and reload:
            # BUG-80 audit finding 2: an EMPTY cup opens with the Ball Butler
            # reload catch, so the first Throw is released from a carried
            # catch, not from rest -- the shape the offset check intends is
            # absent. Refusal only; a zero offset never reaches here.
            return SimpleNamespace(
                success=False,
                message=('refused: landing offset (%+.1f, %+.1f) mm applies '
                         'only to a from-rest %s, and the cup is EMPTY so this '
                         'goal opens with the Ball Butler reload catch -- put '
                         'a ball in the Cup, or set landing_offset_x_mm and '
                         'landing_offset_y_mm back to 0.0'
                         % (landing_offset_mm[0], landing_offset_mm[1],
                            pattern)))
        if any(landing_offset_mm):
            # The OUTCOME lines measure from the Site, so they will read this.
            # Memory rows are written under the live plant_id (BUG-80 audit
            # finding 1). The row is self-consistent (u = the command sent,
            # offset included; y = landing minus the Site's catch point, so a
            # landing that follows the command has zero innovation), but a
            # plant gain error at the offset is stored as plant evidence, and
            # a block of one sign would leave a residual in later goals.
            plant_id = str(self.get_parameter('plant_id').value)
            self.get_logger().warning(
                'LANDING OFFSET (%+.1f, %+.1f) mm on this %s goal: every '
                'Throw is commanded that far off its Site, and the OUTCOME '
                'lines read about that far. Memory rows from this Attempt '
                'are written to plant_id %r: set plant_id to a fresh name '
                'for offset Attempts and restore it afterwards. Set both '
                'landing_offset params back to 0.0 after this Attempt.'
                % (landing_offset_mm[0], landing_offset_mm[1], pattern,
                   plant_id))

        # Fresh bookkeeping for THIS goal (U5): the executor's OUTCOME lines
        # accumulate here across the whole attempt (`_on_tick`), for the
        # Juggle result's `per_throw`/`throws`/`caught`; `_goal_end_code` is
        # captured the moment `_on_tick` nulls `self._executor` (see that
        # field's `__init__` comment); the event gates `_juggle_execute`'s
        # wait. Reset here, before anything moves, so a refusal below never
        # touches a previous goal's still-unread result.
        self._goal_outcome_lines = []
        self._goal_reports = []
        self._goal_end_code = ''
        self._goal_feed_missed = 0
        self._goal_missed_catches = 0
        self._goal_human_claimed = 0
        self._goal_human_caught = 0
        self._goal_human_missed = 0
        self._goal_human_refused = 0
        self._goal_hx = _hx_new_tally()
        self._goal_feeds_caught = 0
        self._goal_feed_scores = []
        self._goal_record_params = ()
        with self._reload_lock:
            self._goal_armed = False
            self._goal_done_event.clear()
        self._attempt_fed = bool(reload and pattern != 'reload')
        self._bb_bias_warned_this_goal = False
        self._attempt_label = pattern + (' (reload)' if self._attempt_fed
                                         else '')
        # The late catch re-aim BUMP's per-pattern switch (I-CATCH-5, owner
        # 2026-10-16): fixed at goal accept for every executor this attempt
        # builds (`_bump_kwargs`) — the columns family only.
        self._bump_enabled = sk_bump.bump_enabled_for(pattern)
        # Which segment planner this goal runs under is NOT a second operator
        # line (the one-start-line contract, TestOperatorLines): the nomination
        # and every InstallSegment request carry it, every install log line
        # names the mode solved, and `skills/check` prints it.

        apex_m_ball2 = None
        result = None
        if pattern == 'columns_highlow':
            apex_m_ball2 = float(self.get_parameter('apex_m_ball2').value)
            result = self._highlow_refusal(apex_m, apex_m_ball2)
        # human_catch IS nominated (I-ADMIT-2, PWAY-11 P2 U5b): the nominal
        # CATCH at the wait Site from the nominal arrival (D9, PROPOSED);
        # each live per-Throw CATCH is judged again by the install's gate.
        if result is None and pattern not in ('magazine', 'reload'):
            result = self._nominate_at_accept(
                pattern, apex_m, separation_mm, dwell_s,
                apex_m_ball2=apex_m_ball2, angle_deg=turned_angle_deg,
                step_deg=step_deg, n_throws=n_throws)
        if result is not None:
            pass   # refused (columns_highlow's own ladder or the nomination)
        elif pattern == 'columns':
            result = self._run_columns(apex_m, separation_mm, dwell_s,
                                       n_throws, reload_a=reload)
        elif pattern == 'columns_turned':
            result = self._run_columns(apex_m, separation_mm, dwell_s,
                                       n_throws, reload_a=reload,
                                       angle_deg=turned_angle_deg)
        elif pattern == 'columns_highlow':
            result = self._run_columns(apex_m, separation_mm, dwell_s,
                                       n_throws, reload_a=reload,
                                       apex_m_ball2=apex_m_ball2)
        elif pattern == 'centre_orbit':
            result = self._run_columns(
                apex_m, separation_mm, dwell_s, n_throws, reload_a=reload,
                orbit_n=int(self.get_parameter('orbit_n').value))
        elif pattern == 'columns_rotating':
            result = self._run_columns(apex_m, separation_mm, dwell_s,
                                       n_throws, reload_a=reload,
                                       step_deg=step_deg)
        elif pattern == 'columns_1ball_fed':
            # `reload` is True here by construction (the cup rule: EMPTY ->
            # RELOAD_FIRST, SEATED refused), so ball A is phantom and ball B
            # is the BB feed.
            result = self._run_columns(apex_m, separation_mm, dwell_s,
                                       n_throws, reload_a=False,
                                       phantom_a=True)
        elif pattern == 'columns_1ball':
            result = self._run_columns_1ball(apex_m, separation_mm, dwell_s,
                                             n_throws, reload)
        elif pattern == 'magazine':
            # One formulaic throw at Ball Butler's magazine (U2c): no
            # executor, so the goal is armed (and ended) by the miss-report
            # timer, not by `_maybe_signal_goal_done`.
            result = self._run_magazine()
        elif pattern == 'reload':
            result = self._run_reload_only(dwell_s)
        elif pattern in _HC_LABELS:
            result = self._run_human_catch(
                n_throws, self._nomination_config(pattern, apex_m,
                                                  separation_mm, dwell_s),
                label=pattern)
        else:
            result = self._run_one_ball(pattern, apex_m, separation_mm,
                                        dwell_s, n_throws, reload)
        # The RESOLVED request (goal fields, else this node's params), for
        # `_juggle_goal`'s skills/attempt start event. On the result, not on
        # `self`: goal callbacks run on a reentrant group.
        result.attempt = dict(pattern=pattern, n_throws=n_throws,
                              reload=reload, apex_m=apex_m,
                              separation_mm=separation_mm, dwell_s=dwell_s,
                              angle_deg=(turned_angle_deg
                                         if pattern == 'columns_turned'
                                         else None))
        if apex_m_ball2 is not None:
            result.attempt['apex_m_ball2'] = apex_m_ball2
        if step_deg is not None:
            result.attempt['step_deg'] = step_deg
        if result.success:
            self._goal_record_params = self._record_params(
                pattern, apex_m, separation_mm, dwell_s, turned_angle_deg,
                apex_m_ball2, landing_offset_mm=landing_offset_mm,
                step_deg=step_deg)
        if result.success and pattern != 'magazine':
            # The attempt is installed now -- from here `_maybe_signal_goal_
            # done` may end the goal (see `_goal_armed`'s `__init__` comment).
            with self._reload_lock:
                self._goal_armed = True
        return result

    # ── nomination (P3b): goal acceptance is a real plan, not a box lookup ──

    def _nomination_limits(self) -> TrajectoryLimits:
        """The planner's :class:`TrajectoryLimits` at the LIVE Sitting limits:
        :meth:`_live_limits` (leg vel / acc / jerk off the latest
        ``trajectory/status``, Hand acc from the YAML) converted by
        :func:`nominate.sitting_limits` -- ``TrajectoryLimits.from_config(hw)
        .with_sitting_limits(...)``, the very chain ``trajectory_node.
        _svc_set_limits`` (``self._limits.with_sitting_limits``, seeded by
        ``TrajectoryLimits.from_config(hw)`` at construction) and this node's
        own first-cycle check (:meth:`_install_columns_schedule`) build with,
        so a nomination judges the limits the planner will really run."""
        ll = self._live_limits()
        return nom.sitting_limits(ll.leg_vel_mmps, ll.leg_acc_mmps2,
                                  ll.leg_jerk_mmps3, ll.hand_acc_limit_rps2)

    def _nomination_config(self, pattern, apex_m, separation_mm, dwell_s, *,
                           apex_m_ball2=None, angle_deg=0.0, feed_site=None,
                           polygon_n=None, orbit_n=None, step_deg=None,
                           n_throws=None, hc_overrides=None,
                           hx_overrides=None):
        """The :class:`nominate.NominationConfig` for one goal: the goal /
        resolved fields plus the node parameters that shape the plan
        (``planner_mode``, ``carry_zvd``, ``columns_feed_site``,
        ``site_x_mm`` / ``site_y_mm``). ``feed_site`` = the fed Site's name
        when the caller already picked it (a turned pair's geometric pick);
        else ``columns_feed_site``."""
        return nom.NominationConfig(
            pattern=pattern, apex_m=float(apex_m),
            separation_mm=float(separation_mm), dwell_s=float(dwell_s),
            apex_m_ball2=(None if apex_m_ball2 is None
                          else float(apex_m_ball2)),
            angle_deg=float(angle_deg),
            step_deg=(0.0 if step_deg is None else float(step_deg)),
            n_throws=(int(n_throws) if n_throws and pattern
                      == 'columns_rotating' else None),
            polygon_n=(int(polygon_n) if polygon_n is not None
                       else int(self.get_parameter('polygon_n').value)),
            orbit_n=(int(orbit_n) if orbit_n is not None
                     else int(self.get_parameter('orbit_n').value)),
            planner_mode=self._planner_mode(), carry_zvd=self._carry_zvd(),
            # FEAT-77: the shape trajectory_node will plan with (the goal's
            # latch), so a nomination never judges the other release.
            release_acc_step=self._release_acc_step(),
            entry=('hop' if _FED_COLUMNS_HOLDING_START
                   and pattern in nom.COLUMNS_FED else 't0'),
            landing_offset_mm=(self._landing_offset_mm()
                               if pattern in nom.LANDING_OFFSET_PATTERNS
                               else (0.0, 0.0)),
            hop_outward_bias_mm=float(
                self.get_parameter('hop_outward_bias_mm').value),
            feed_site=(feed_site if feed_site is not None
                       else self._columns_feed_site_name()),
            self_toss_site_xy_mm=(float(self.get_parameter('site_x_mm').value),
                                  float(self.get_parameter('site_y_mm').value)),
            # human_catch (PWAY-11 P2 U5b): the wait Site, D3 and D9
            hc_home_xy_mm=(
                float(self.get_parameter('human_catch_home_x_mm').value),
                float(self.get_parameter('human_catch_home_y_mm').value)),
            hc_first_lead_s=float(
                self.get_parameter('human_catch_first_lead_s').value),
            hc_nominal_apex_m=float(
                self.get_parameter('human_catch_nominal_apex_m').value),
            # FEAT-74 P6: the held Tilt and the Banking scale (I-ADMIT-2: a
            # tilted goal is nominated as its whole chain before motion);
            # `skills/nominate` may override them for one nomination.
            **self._hc_nomination_fields(hc_overrides),
            # PWAY-11 P4: the Throw back (I-ADMIT-2: the nominal CATCH plus
            # the five-seed MAGAZINE to the seed Partner point); only that
            # Pattern reads it, every other keeps the default.
            **({'hx': self._hx_config(hx_overrides)}
               if pattern == 'human_exchange'
               else {}))

    def _hc_nomination_fields(self, overrides=None) -> dict:
        """``NominationConfig`` ``hc_tilt_deg`` / ``hc_tilt_az_deg`` /
        ``hc_banking_scale``: the ``human_catch_*`` parameters, each replaced
        by ``overrides[tilt_deg|tilt_az_deg|banking_scale]`` when that key is
        present (``skills/nominate``; present, so 0 means 0 there: a level or
        Banking-off rehearsal, never "the default")."""
        out = {}
        for key, name in (('hc_tilt_deg', 'tilt_deg'),
                          ('hc_tilt_az_deg', 'tilt_az_deg'),
                          ('hc_banking_scale', 'banking_scale')):
            if overrides and name in overrides:
                out[key] = float(overrides[name])
            else:
                out[key] = float(
                    self.get_parameter('human_catch_' + name).value)
        return out

    def _turned_feed_site_name(self, separation_mm, angle_deg):
        """``(name, error)``: the fed Site's name for a turned pair (the one
        nearest Ball Butler, :meth:`_columns_turned_feed_index`), or an error
        text when Ball Butler's position is unknown. A ``columns_sites``
        ValueError is left to the nomination's ``COMPILE`` line."""
        try:
            sites = columns_sites(separation_mm, angle_deg)
        except ValueError:
            return 'P1', None
        idx = self._columns_turned_feed_index(sites)
        if idx is None:
            return None, ('columns_turned refused: Ball Butler\'s position '
                          'is unknown (no bb/base_frame_pose or robot_frame '
                          'this launch), so the fed Site cannot be chosen by '
                          'geometry')
        return sites[idx].name, None

    def _turned_refusal(self, angle_deg) -> Optional[str]:
        """The ``columns_turned`` goal's own no-motion refusals by name (pose
        planner only; a non-zero angle), or ``None``. The level planner is
        direction-sensitive (owner, 2026-10-30)."""
        if self._planner_mode() != 'pose':
            return ('refused: columns_turned is pose-planner only '
                    "(planner_mode=%r) -- set planner_mode to "
                    "'pose' between attempts" % (self._planner_mode(),))
        if not math.isfinite(angle_deg) or angle_deg == 0.0:
            return ('refused: columns_turned needs a non-zero '
                    'columns_angle_deg (got %r) -- angle 0 is plain '
                    "Columns, use the 'columns' goal" % (angle_deg,))
        return None

    def _rotating_refusal(self, step_deg, apex_m, separation_mm, dwell_s
                          ) -> Optional[str]:
        """The ``columns_rotating`` goal's own no-motion refusals by name
        (JP-11; pose planner only; a step in ``(0, 20]``; no turned pair; one
        Apex), or ``None``.  The step and Apex checks are the Pattern's own
        (``ROTATING_*`` codes), so this builds it: what refuses here is what
        the nomination would refuse, and its code reaches the operator."""
        if self._planner_mode() != 'pose':
            return ('refused: columns_rotating is pose-planner only '
                    "(planner_mode=%r) -- set planner_mode to "
                    "'pose' between attempts" % (self._planner_mode(),))
        angle = float(self.get_parameter('columns_angle_deg').value)
        if angle != 0.0:
            return ('refused: ROTATING_WITH_ANGLE: columns_rotating turns the '
                    'pair itself; columns_angle_deg is %g (set it to 0.0 '
                    'between attempts)' % (angle,))
        apex2 = float(self.get_parameter('apex_m_ball2').value)
        try:
            nom.build_pattern(self._nomination_config(
                'columns_rotating', apex_m, separation_mm, dwell_s,
                step_deg=step_deg,
                apex_m_ball2=(apex2 if apex2 > 0.0 else None)))
        except ValueError as exc:
            return 'refused: columns_rotating: %s' % (exc,)
        return None

    def _workspace_refusal(self, config) -> Optional[str]:
        """``REJECTED_SITE_OUTSIDE_WORKSPACE`` when any Site of ``config``
        lies outside ``CupCycleConfig().workspace_xy_m`` with half-extent ZERO
        (:func:`nominate.workspace_ok`; decided without the owner, 2026-11-06,
        open question 3 in the P3b logbook entry: no box
        half-extent any more -- the per-Throw online check refuses or steps
        back a command the planner cannot reach), else ``None``. A
        ``columns_sites`` ValueError is not a workspace question: the
        nomination reports it as ``COMPILE``."""
        if nom.workspace_ok(config):
            return None
        try:
            if config.pattern == 'centre_orbit':
                # JP-14: a radius / orbit_n outside the compiled range is the
                # nomination's COMPILE refusal (ORBIT_*_OUT_OF_RANGE), named
                # there, not a workspace question.
                sites = centre_orbit_sites(config.separation_mm,
                                           config.orbit_n)
            else:
                sites = columns_sites(
                    config.separation_mm,
                    config.angle_deg if config.pattern == 'columns_turned'
                    else 0.0)
        except ValueError:
            return None
        lim_mm = float(cup_cycle.CupCycleConfig().workspace_xy_m) * 1000.0
        out = ['%s at (%.1f, %.1f) mm is %.1f mm from the origin'
               % (s_.name, s_.cup_mm[0], s_.cup_mm[1],
                  math.hypot(s_.cup_mm[0], s_.cup_mm[1]))
               for s_ in sites
               if math.hypot(s_.cup_mm[0], s_.cup_mm[1]) > lim_mm + 1e-9]
        return ('%s refused: %s -- %s, beyond the %.0f mm cup-cycle '
                'workspace (separation %.1f mm)'
                % (config.pattern, ex.REJECTED_SITE_OUTSIDE_WORKSPACE,
                   '; '.join(out), lim_mm, config.separation_mm))

    def _nomination_aim(self) -> nom.AimAuthority:
        """The LIVE lateral authorities the nomination's re-aim figure walks
        (BUG-73, display only): the same three parameters every
        ``SkillExecutor(...)`` build of this node is handed, so the printed figure
        follows ``ros2 param set`` exactly."""
        return nom.AimAuthority(
            lateral_mm=abs(float(self.get_parameter(
                'learner_lateral_authority_mm').value)),
            outward_mm=self._catch_outward_authority_m() * 1000.0,
            inward_mm=self._catch_inward_authority_m() * 1000.0)

    def _nominate(self, config, *, with_aim: bool = False) -> SimpleNamespace:
        """Nominate ``config`` at the live limits -- the goal-accept and
        ``skills/nominate`` / ``skills/check`` entry. Returns
        ``SimpleNamespace(ok, summary, lines, report, seconds)``; never moves
        anything. A Site outside the workspace is refused first, by name,
        without a solve. Serialised by ``_nominate_lock`` (the module cache
        is shared and a second concurrent solve of the same config would be
        wasted work). ``report`` is ``None`` for a workspace refusal."""
        ws = self._workspace_refusal(config)
        if ws is None:
            # BUG-78: the RAW parameter, before `_catch_outward_authority_m`'s
            # clamp, so a launch override above the bound is named here
            # instead of being flown clamped without the operator knowing.
            ws = nom.outward_authority_refusal(float(self.get_parameter(
                'catch_outward_authority_mm').value))
            if ws is not None:
                ws = '%s %s' % (config.pattern, ws)
        if ws is not None:
            return SimpleNamespace(ok=False, summary=ws, lines=[ws],
                                   report=None, seconds=0.0)
        t0 = time.perf_counter()
        try:
            with self._nominate_lock:
                # BUG-73: the re-aim figure is walked ONLY when the caller
                # asks (`skills/nominate`, never an Attempt); the goal accept
                # (with_aim False) costs what it did before it and prints the
                # figure only when a service call already walked it for the
                # CURRENT authorities.
                aim = self._nomination_aim()
                # Re-read under the lock: a goal that began starting while
                # this call waited must not queue behind the second walk.
                # (A goal that starts once the walk is under way waits for
                # it: about 0.4 s on an idle box. Outcomes are unaffected.)
                walk_aim = with_aim and not self._goal_starting
                report = nom.nominate(config, self._nomination_limits(),
                                      aim=aim if walk_aim else None)
                # a cached report may carry a figure walked for OTHER
                # authorities: print it only for the current ones
                stale_aim = (bool(getattr(report, 'aim_verdicts', None))
                             and not report.has_aim_for(aim))
        except Exception as exc:  # noqa: BLE001 -- a goal / call must be answered
            msg = 'nomination failed: %s: %s' % (type(exc).__name__, exc)
            self.get_logger().error(msg)
            return SimpleNamespace(ok=False, summary=msg, lines=[msg],
                                   report=None,
                                   seconds=time.perf_counter() - t0)
        return SimpleNamespace(ok=bool(report.ok),
                               summary=(report.summary(False) if stale_aim
                                        else report.summary()),
                               lines=list(report.lines()), report=report,
                               seconds=time.perf_counter() - t0)

    def _nominate_at_accept(self, pattern, apex_m, separation_mm, dwell_s, *,
                            apex_m_ball2=None, angle_deg=0.0, step_deg=None,
                            n_throws=None) -> Optional[SimpleNamespace]:
        """THE goal-acceptance decision (P3b, owner D8): nominate the
        resolved configuration (the Pattern's nominal Segments planned and
        gated for real at the LIVE Sitting limits) before anything moves.
        ``None`` = viable (the caller goes on to the start ladder); else the
        refused ``SimpleNamespace(success=False, message=<one line>)`` --
        ``message`` is ``report.summary()`` (nearest viable configuration
        included) and every refusal line is logged and kept in
        ``_last_nomination_lines``. Replaces the three accept-time box blocks
        and the self-toss site pin."""
        feed_site = None
        if pattern == 'columns_turned':
            feed_site, err = self._turned_feed_site_name(separation_mm,
                                                         angle_deg)
            if err:
                self.get_logger().debug(err)
                return SimpleNamespace(success=False, message=err)
        if pattern == 'centre_orbit':
            # the run path (`_run_columns`) feeds Ball 2 at O1, the orbit's
            # first Site: nominate the config it builds, feed Site and all
            try:
                feed_site = centre_orbit_sites(
                    float(separation_mm),
                    int(self.get_parameter('orbit_n').value))[1].name
            except ValueError:
                pass   # out of range: the nomination refuses it BY NAME
        config = self._nomination_config(
            pattern, apex_m, separation_mm, dwell_s,
            apex_m_ball2=apex_m_ball2, angle_deg=angle_deg,
            feed_site=feed_site, step_deg=step_deg, n_throws=n_throws)
        res = self._nominate(config)
        self._last_nomination_lines = list(res.lines)
        if res.ok:
            self.get_logger().debug(
                '%s in %.1f s (%d solves)'
                % (res.summary, res.seconds, res.report.solves))
            return None
        self.get_logger().warning(
            'nomination refused %s: %s' % (pattern, ' | '.join(res.lines)))
        return SimpleNamespace(success=False, message=res.summary)

    def _highlow_refusal(self, apex_m: float,
                         apex_m_ball2: float) -> Optional[SimpleNamespace]:
        """The ``columns_highlow`` goal's own no-motion refusals (JP-9), or
        ``None``: Ball 2's Apex unset (``apex_m_ball2`` 0) or equal to Ball
        1's (that is plain ``columns``), and the ``level`` planner (high-low
        is planned and flown under ``pose`` only; the level planner is
        direction-sensitive -- owner, 2026-10-30)."""
        problems = []
        if not apex_m_ball2 > 0.0:
            problems.append('apex_m_ball2 is unset (0) -- `ros2 param set '
                            '/skill_node apex_m_ball2 <m>` before the goal')
        elif abs(apex_m_ball2 - apex_m) < 1e-9:
            problems.append('apex_m_ball2 %.3f m equals the goal Apex -- that '
                            'is plain columns' % (apex_m_ball2,))
        if self._planner_mode() != 'pose':
            problems.append('planner_mode is %r -- columns_highlow is planned '
                            'and flown under pose only' % (self._planner_mode(),))
        if not problems:
            return None
        msg = 'columns_highlow refused: %s' % ('; '.join(problems),)
        self.get_logger().debug(msg)
        return SimpleNamespace(success=False, message=msg)

    def _run_columns(self, apex_m: float, separation_mm: float,
                     dwell_s: float, n_throws: int,
                     reload_a: bool = False,
                     phantom_a: bool = False,
                     angle_deg: float = 0.0,
                     apex_m_ball2: Optional[float] = None,
                     orbit_n: Optional[int] = None,
                     step_deg: Optional[float] = None) -> SimpleNamespace:
        """The ``columns`` branch of :meth:`_start_pattern` — R5's
        feed-triggered two-phase start (owner decision D1, 2026-09-30),
        replacing the R2-R4 body that refused outright (`_hand_home_error`,
        deleted): an opening REST BRIDGE (`compile_reload_wait(...,
        holds_ball=True)`, `_start_reload`'s own bridge shape) homes the
        hand and lifts the cup onto ball A's site holding ball A, then a
        FEED WAIT for ball B's real arrival at the feed site — a Ball
        Butler `ThrowAnnouncement` (routed through `_start_reload`'s own BB
        choreography, generalised by ``kind='columns'``). Columns is
        Ball-Butler-fed ONLY (plan `columns-empty-cup-two-feed.md` D2,
        2026-10-17: the human-lob / tracker-landing feed is retired).
        On resolution, `_install_columns_schedule` compiles
        ``compile_columns(pattern, feed=...)`` and swaps the executor.

        TWO INSTALLS, ONE SHARED TAIL (plan `columns-empty-cup-two-feed.md`
        P3, owner decision D1, 2026-10-17). Everything above the motion is
        the no-motion ladder below; what follows it is packed into ONE
        ``plan`` and handed to `_start_columns_feed`, the single tail both
        cup states reach:

        * ``reload_a`` False (cup SEATED, and ``columns_1ball_fed``): the
          tail runs at once -- bridge REST holding A at the feed site, Ball
          Butler feeds B.
        * ``reload_a`` True (cup EMPTY): ball A is first fed by Ball Butler
          as a catch-only RELOAD -- `_run_reload_only`'s own flow
          (`_prelevel`, then `_start_reload(kind='reload')`, PRE-TILT REST,
          held-tilt CATCH, DECAY REST, ends seated and level) at
          ``a_reload_site`` (the FEED site, owner decision O2) -- with
          ``then_columns=plan`` riding the ctx. A's executor swap arms a
          ``kind='columns_chain'`` ctx (`_install_announced_reload`); A's
          clean retire opens the chain GATE (`_resolve_chain_on_retire`);
          the tick (`_maybe_advance_chain`) calls the SAME
          `_start_columns_feed(plan, chain_ctx=ctx)` once A's DECAY REST has
          ended, the cup reads SEATED and Ball Butler is ready again. One
          up-front schedule is impossible: B's timing is only known from
          B's own announcement.

        Which `columns_sites` site holds A and which is fed is
        `columns_feed_site` (R5 sitting 2, owner decision, 2026-10-02): the
        NEW default is 'P1' (A at P2, feed at P1) — P1 is the site NEAREST
        Ball Butler along its feed bearing, so B's descent never crosses
        A's own column (the OLD default, 'P2', let the two balls' mocap
        markers merge in flight on 4/4 attempts, 2026-10-02 sitting 2). The
        swapped layout's own cost: the feed catch must reverse the cup
        against Ball Butler's +x lateral arrival to match it at touch-down,
        so the UNDISPLACED catch refuses LIMIT_ACC at 101 % — Ball Butler's
        aim is therefore walked `columns_feed_aim_toward_a_mm` (20 mm
        default) from the feed site TOWARD A's site (`_columns_feed_aim_
        site`), which clears at 80/83/73 % vel/acc/jerk with the refusing
        cliff 30 mm further away on the far side. The catch SITE (OUTCOME
        lines) stays keyed to the feed site's own name —
        only Ball Butler's aim point moves.

        Acceptance (is this configuration flyable at the live limits?) was
        decided BEFORE this runs, by `_start_pattern`'s nomination
        (`_nominate_at_accept`); the offline box no longer gates a goal and
        no box rides on the executors. What remains here is the no-motion
        ladder, `_run_one_ball`'s own order: the Pattern (built by
        `nominate.build_pattern`, the very Pattern the nomination planned),
        memory, THEN the opening REST's sizing (`_opening_rest_period`) and
        the frame check.

        ``phantom_a`` (B2, R5 sitting 4, ``columns_1ball_fed``, default
        ``False``): ball A (schedule id 0, this method's own ``a_site``) is
        motion-only -- the opposite half of the already-landed
        ``columns_1ball`` (which flies ball B's strokes empty while ball A
        is real). The bridge REST never holds a ball for it
        (``holds_ball=not phantom_a``, both below) and the compiled
        ``Pattern`` carries ``phantom_balls=(0,)`` so every downstream
        phantom enforcement point (``schedule.Schedule.is_phantom``'s own
        three call sites, plus the precondition ladder and the D3 survivor
        policy in ``executor.py``) applies to it. Ball Butler is the ONLY feed (columns has no other since D2).

        The Holding start (owner decision, 2026-10-05, R5 sitting-6 prep) parks
        ball A at the FEED site through the bridge REST and has THROW 0
        release it cross-site, from there -- the cup is already parked for
        the feed catch instead of having to transit there after the launch
        (``schedule.compile_columns``'s docstring has the full mechanism and
        the measured reason). The 'transit' entry (pre-R5 self-toss) was
        retired 2026-10-14 after the Holding start met the R5 gate at sitting 8;
        `columns_entry` no longer exists.

        ``apex_m_ball2`` (``columns_highlow``, JP-9; default ``None`` = plain
        Columns): Ball 2's (ball B, the FED ball) own Apex. The Apex rides
        with the BALL: ball A (``apex_m``) cycles at ``a_site`` and ball B
        (``apex_m_ball2``) at the FEED Site, so which physical Site flies high
        follows ``columns_feed_site`` (default 'P1' = feed: Ball 2's Apex at
        P1, Ball 1's at P2). The nomination plans each Site at its own
        ball's Apex and Dwell (``schedule.columns_ball_timing``).
        """
        if _REPO_ROOT is None:
            msg = ('cannot find the repo root from %r -- the memory path '
                   'cannot be resolved' % (__file__,))
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        plant_id = str(self.get_parameter('plant_id').value)
        if orbit_n is not None:
            # JP-14 Centre and orbit: Ball 2 is fed at O1 (the Site nearest
            # Ball Butler, where columns' P1 is) and Ball 1 keeps the centre
            # C; `columns_feed_site` is not read.
            try:
                orbit_all = centre_orbit_sites(separation_mm, orbit_n)
            except ValueError as exc:
                msg = 'centre_orbit refused: %s' % (exc,)
                self.get_logger().debug(msg)
                return SimpleNamespace(success=False, message=msg)
            sites = (orbit_all[1], orbit_all[0])
        else:
            sites = columns_sites(separation_mm, angle_deg)
        # R5 sitting 2 (2026-10-02): `columns_feed_site` picks which of the
        # two named sites ball B is fed at; the other holds ball A (see the
        # docstring above). `columns_sites` always returns `(P1, P2)` (a
        # turned pair: `P1@<angle>`, `P2@<angle>`), so this is a plain pick
        # by index, never a guess from xy.
        if orbit_n is not None:
            feed_site, a_site = sites[0], sites[1]
        elif step_deg is not None:
            # JP-11: the Feed Site is ALWAYS P1 (S(1) = P1: Ball Butler's
            # lane and the Holding start are Columns' own); `columns_feed_site`
            # is not read.
            feed_site, a_site = sites[0], sites[1]
        elif angle_deg != 0.0:
            # JP-10: the fed Site is GEOMETRIC for a turned pair -- the one
            # nearest Ball Butler (tie -> P1), so the incoming ball's descent
            # never crosses the held ball's column. `columns_feed_site`
            # (a straight-pair choice) is not read.
            feed_idx = self._columns_turned_feed_index(sites)
            if feed_idx is None:
                msg = ('columns_turned refused: Ball Butler\'s position is '
                       'unknown (no bb/base_frame_pose or robot_frame this '
                       'launch), so the fed Site cannot be chosen by '
                       'geometry')
                self.get_logger().debug(msg)
                return SimpleNamespace(success=False, message=msg)
            feed_site, a_site = sites[feed_idx], sites[1 - feed_idx]
        elif self._columns_feed_site_name() == 'P1':
            feed_site, a_site = sites[0], sites[1]
        else:
            feed_site, a_site = sites[1], sites[0]
        # The Holding start (owner decision, 2026-10-05, R5 sitting-6 prep --
        # `schedule.compile_columns`): the bridge REST parks at the FEED
        # site (not `a_site`) and Ball Butler's aim is the UN-walked feed
        # site -- the `columns_feed_aim_toward_a_mm` walk existed only
        # because the retired transit entry's catch reversed the cup against
        # Ball Butler's own +x arrival; the Holding start never makes that
        # reversal, and walking it anyway would cost 10 mm of ball-ball
        # clearance for nothing.
        bridge_site = feed_site
        feed_aim_site = _columns_feed_aim_site(feed_site, a_site, 0.0)
        entry_tag = ('Holding start: %s thrown from %s to %s, cup parked for '
                    '%s -- ' % (ball_label(0), feed_site.name, a_site.name,
                                ball_label(1)))
        # ONE builder for the node and the nomination (P3b): the Pattern a
        # nomination planned is this Pattern, Sites / Apexes / Dwell and all.
        # Acceptance is decided by `_start_pattern`'s nomination (the offline
        # box no longer gates a goal); the executor's own online check
        # (`_checker`) covers every command, so no box rides on it.
        columns_name = ('columns_1ball_fed' if phantom_a
                        else 'centre_orbit' if orbit_n is not None
                        else 'columns_rotating' if step_deg is not None
                        else 'columns_highlow' if apex_m_ball2 is not None
                        else 'columns_turned' if angle_deg != 0.0
                        else 'columns')
        try:
            pattern = nom.build_pattern(
                self._nomination_config(
                    columns_name, apex_m, separation_mm, dwell_s,
                    apex_m_ball2=apex_m_ball2, angle_deg=angle_deg,
                    feed_site=feed_site.name, orbit_n=orbit_n,
                    step_deg=step_deg,
                    # the nomination's config carries the count too (capped
                    # there at one full turn), so the two configs are equal
                    n_throws=n_throws), n_throws)
        except ValueError as exc:
            msg = 'columns pattern refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        try:
            memory = self._open_memory(plant_id)
            # The Learner is built and its memory replayed HERE, at goal
            # start before anything moves (~1 s on the 3276-row corpus), never
            # on an announcement or feed callback (`_make_learner` memoises).
            self._make_learner(memory, site_x=_single_site_x(pattern))
        except (ValueError, OSError, csv.Error) as exc:
            msg = 'memory refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        # The opening REST BRIDGE homes the hand — sized exactly like
        # self-toss/hop's own opening REST (`_opening_rest_period`), read
        # here (after every no-motion refusal, before anything moves), same
        # placement as `_run_one_ball`.
        lift_s, lift_err = self._opening_rest_period()
        if lift_err:
            msg = 'columns refused: %s' % (lift_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        frame_err = self._frame_check_error()
        if frame_err:
            msg = 'columns refused: %s' % (frame_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        # A new attempt reuses small ball ids: drop any flight latch an
        # earlier (possibly early-ended) attempt left for them (audit,
        # 2026-09-16) — before the bridge is built, exactly like
        # `_run_one_ball`/`_start_reload`.
        with self._correlation_lock:
            self._correlation.pop(0, None)
            self._correlation.pop(1, None)

        # Everything the shared tail (`_start_columns_feed`) needs, built
        # ONCE here so the SEATED path and the two-feed chain cannot drift.
        plan = SimpleNamespace(
            site=bridge_site, lift_s=lift_s, memory=memory,
            aim_site=feed_aim_site, columns_pattern=pattern,
            holds_ball=not phantom_a, entry_tag=entry_tag)
        if not reload_a:
            return self._start_columns_feed(plan)

        # Cup EMPTY (P3 two-feed chain): ball A first, as a catch-only
        # reload -- `_run_reload_only`'s own tail (`_prelevel` as the last
        # thing before the bridge streams, then `_start_reload`).
        # Ball A's reload catch site. Owner decision O2 (2026-10-17): the
        # FEED site, so the chain's bridge REST for B is a pure hold at the
        # same xy as A's DECAY REST terminal. O2 FALLBACK (if the sim probe
        # refuses the held-tilt catch there): the proven reload site,
        #     a_reload_site = Site(_DEFAULT_SITE_NAME, np.array(
        #         [_DEFAULT_SITE_X_MM, _DEFAULT_SITE_Y_MM, CATCH_CUP_Z_MM]))
        # and B's bridge REST (`compile_reload_wait`, fresh origin,
        # holds_ball=True) becomes a held-ball transit to the feed site.
        a_reload_site = bridge_site
        prelevel_err = self._prelevel()
        if prelevel_err:
            msg = 'columns refused: %s' % (prelevel_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        try:
            a_pattern = OneBallPattern(
                sites=(a_reload_site,), apex_m=apex_m, dwell_s=dwell_s,
                n_throws=0, floor_lift_s=lift_s)
        except ValueError as exc:
            msg = 'columns refused: ball A reload pattern: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        return self._start_reload(
            SimpleNamespace(success=None, message=None), site=a_reload_site,
            lift_s=lift_s, pattern=a_pattern, memory=memory,
            kind='reload', then_columns=plan)

    def _start_columns_feed(self, plan, *, chain_ctx=None):
        """The ONE tail of a ``columns`` start (plan
        `columns-empty-cup-two-feed.md` A3): ball B comes from Ball Butler
        through the bridge-then-BB-round-trip choreography `_start_reload`
        runs for the one-ball reload, generalised (``kind='columns'``): the
        bridge holds at the feed site WITH ball A (``holds_ball=not
        phantom_a`` -- A's cup is empty by design when it is the phantom),
        BB is asked to aim at ``plan.aim_site``.

        Called by `_run_columns` at ACCEPT (cup SEATED, ``chain_ctx=None``)
        and by `_maybe_advance_chain` from the tick once ball A's reload has
        retired cleanly and the chain gate passed (``chain_ctx`` = the
        ``columns_chain`` ctx in phase ``chaining``) -- the same arguments
        either way, from the one ``plan`` `_run_columns` built."""
        return self._start_reload(
            SimpleNamespace(success=None, message=None), site=plan.site,
            lift_s=plan.lift_s, memory=plan.memory,
            kind='columns', aim_site=plan.aim_site,
            columns_pattern=plan.columns_pattern,
            holds_ball=plan.holds_ball, chain_ctx=chain_ctx)

    def _run_columns_1ball(self, apex_m: float, separation_mm: float,
                           dwell_s: float, n_throws: int,
                           reload: bool) -> SimpleNamespace:
        """B2's ``columns_1ball`` branch of `_start_pattern`: columns motion
        flown with ball A real and ball B a PHANTOM
        (`schedule.Pattern.phantom_balls`) -- the owner's own framing: "JB
        running columns with just a single ball (to test the vertical
        throws while the Platform zips from side to side)". The cup still
        transits to the phantom's site and the hand still strokes there --
        the legs see identical dynamics to a real two-ball columns attempt
        -- but nothing is ever caught or thrown there; see
        `schedule.Schedule.is_phantom`'s docstring for the three
        enforcement points the "produces motion and nothing else" invariant
        is held at.

        Site pick mirrors `_run_columns`'s own (`_columns_feed_site_name`)
        -- not because anything is fed here, but so an operator sees the
        same two named sites an ordinary columns attempt would use. The
        nomination (`_nominate_at_accept`, before this runs) plans the
        ``columns_1ball`` Pattern itself: this IS columns motion
        (`compile_columns`, unchanged in MOTION), its `Schedule.pattern`
        label stays 'columns', phantom or not.

        Start: the derived ``reload`` (EMPTY cup) reuses the self-toss reload choreography
        verbatim for ball A ALONE (`_start_reload`, ``kind='columns_1ball'``)
        -- Ball Butler feeds and the robot catches ball A exactly as a
        plain self-toss reload would, and only once that reload's own
        DECAY REST leaves ball A resting, level, at its site does the
        columns schedule begin (`schedule.compile_reload_columns`,
        `_install_announced_reload`'s own branch) -- NOT the fed columns
        start (`_run_columns`, which feeds ball B).
        SEATED (throw first) compiles the whole schedule at once --
        `_run_one_ball`'s own non-reload shape, ball A assumed already
        held in the cup: an opening REST that homes the hand, levels the
        platform and carries the cup to ball A's site, then the columns
        schedule (`schedule.compile_rest_columns`; R5 sitting 6,
        2026-10-05 -- without the REST, THROW 0 was planned from the
        ACTIVATE park and refused on every attempt).
        """
        if _REPO_ROOT is None:
            msg = ('cannot find the repo root from %r -- the memory path '
                   'cannot be resolved' % (__file__,))
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        plant_id = str(self.get_parameter('plant_id').value)
        sites = columns_sites(separation_mm)
        # Same site pick as `_run_columns` (2026-10-02 sitting 2's default),
        # purely for naming consistency -- nothing is fed at `phantom_site`
        # here, so none of that sitting's collision/aim-walk concerns apply.
        if self._columns_feed_site_name() == sites[0].name:
            phantom_site, a_site = sites[0], sites[1]
        else:
            phantom_site, a_site = sites[1], sites[0]
        try:
            pattern = nom.build_pattern(
                self._nomination_config(
                    'columns_1ball', apex_m, separation_mm, dwell_s,
                    feed_site=phantom_site.name), n_throws)
        except ValueError as exc:
            msg = 'columns_1ball pattern refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        try:
            memory = self._open_memory(plant_id)
            # The Learner is built and its memory replayed HERE, at goal
            # start before anything moves (~1 s on the 3276-row corpus), never
            # on an announcement or feed callback (`_make_learner` memoises).
            self._make_learner(memory, site_x=_single_site_x(pattern))
        except (ValueError, OSError, csv.Error) as exc:
            msg = 'memory refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        lift_s, lift_err = self._opening_rest_period()
        if lift_err:
            msg = 'columns_1ball refused: %s' % (lift_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        frame_err = self._frame_check_error()
        if frame_err:
            msg = 'columns_1ball refused: %s' % (frame_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        # A new attempt reuses small ball ids -- drop any flight latch an
        # earlier (possibly early-ended) attempt left for them, same as
        # `_run_columns`/`_run_one_ball`/`_start_reload`.
        with self._correlation_lock:
            self._correlation.pop(0, None)
            self._correlation.pop(1, None)

        if reload:
            return self._start_reload(
                SimpleNamespace(success=None, message=None), site=a_site,
                lift_s=lift_s, memory=memory,
                kind='columns_1ball', columns_pattern=pattern)

        # The phantom's first catch takes the FED start's aim point (the
        # feed site walked `columns_feed_aim_toward_a_mm` toward A) and
        # its level pin, via `compile_columns`'s own `feed=` branch
        # (`schedule.phantom_feed_prior`): at the nominal site the first
        # catch refused LIMIT_JERK on every sim seed at the sitting-4
        # geometry while the fed start passed 5/5 (2026-10-04). The
        # schedule's t0 is derived from the prior's landing instant exactly
        # as the fed start derives it from Ball Butler's.
        #
        # THE SCHEDULE OPENS ON A REST (`compile_rest_columns`, R5 sitting 6,
        # 2026-10-05): the hand-homing move `_opening_rest_period` sized
        # above was logged here and never scheduled, so THROW 0 was planned
        # straight from the live state -- 7 attempts refused INFEASIBLE from
        # the ACTIVATE park (hand 0.0 rev, the cup 10 mm under the planner
        # floor) and 2 refused LIMIT_JERK from the tilted pose a failed
        # reload catch had left. The REST homes the hand, levels the
        # platform and carries the cup onto ball A's site first, exactly as
        # `_run_columns`'s bridge and `_run_one_ball`'s opening REST do; t0
        # is the REST's start, same idiom as `_run_columns`'s bridge compile.
        aim_site = _columns_feed_aim_site(
            phantom_site, a_site, self._columns_feed_aim_toward_a_mm())
        now = self.get_clock().now().nanoseconds / 1e9
        try:
            probe = compile_rest_columns(pattern, aim_site, lift_s, now)
            deficit = now - probe.skills[0].dispatch_s()
            t0 = (now + max(deficit, 0.0) + (1.0 / _TICK_HZ)
                  + _DISPATCH_LOOKAHEAD_S)
            schedule = compile_rest_columns(pattern, aim_site, lift_s, t0)
        except ValueError as exc:
            msg = 'columns_1ball schedule refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        learner = self._make_learner(memory)
        self._sched_refused_at_start = self._sched_refused
        self._fwd_hold_rises_at_start = self._fwd_hold_rises
        self._force_hold = False
        self._hold_forced_code = ''
        self._executor = SkillExecutor(
            schedule, self._installer, tracker=self._tracker,
            **self._bump_kwargs(),
            **self._online_kwargs(),
            catch_aim_source=self._catch_aim_source(),
            planner_mode=self._planner_mode(),
            carry_zvd=self._carry_zvd(),
            resend_max_per_catch=self._catch_resend_max(),
            learner=learner,
            lateral_authority_m=float(self.get_parameter(
                'learner_lateral_authority_mm').value) / 1000.0,
            hop_lateral_authority_m=self._hop_lateral_authority_m(),
            catch_outward_authority_m=self._catch_outward_authority_m(),
            catch_inward_authority_m=self._catch_inward_authority_m(),
            observer=self._ball_evidence, observations=self._observations,
            on_experience=self._bind_on_experience(memory, learner),
            dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
            seat_window=self._seat_window,
            contact_probe=self._contact_time,
            catch_time_offset_s=self._catch_time_offset_s)
        msg = (
            'columns_1ball schedule compiled: %d skills, %d throws, '
            'plant_id=%r, memory rows=%d, t0=%.3f'
            % (len(schedule.skills), n_throws, plant_id, len(memory), t0))
        self.get_logger().debug(msg)
        return SimpleNamespace(
            success=True, message=msg,
            start_line=rp.start_line(
                self._attempt_label or 'columns_1ball',
                self._executor.n_throws, apex_m, memory_rows=len(memory),
                catch_time_offset_ms=self._catch_time_offset_s * 1000.0,
                frame_offset_mm=self._frame_offset_mm(),
                extra='(%s -> %s phantom)' % (a_site.name, phantom_site.name)))

    def _live_limits(self):
        """The sitting limits the nomination judges (`_nomination_limits`): LEG limits off the latest `trajectory/status`
        (`leg_*_limit_*`), falling back to the YAML module default on a field
        that reads 0.0 — the message's own documented "field absent" sentinel
        (`TrajectoryStatus.msg`) — and the HAND accel cap, which the status
        message does not carry at all (no live topic publishes a session hand
        cap), so it is the static session default (`hw.
        JB_TRAJ_HAND_ACC_LIMIT_RPS2`) rather than a value read off the wire."""
        status = self._traj_status
        leg_vel = float(status.leg_vel_limit_mmps) or float(hw.JB_TRAJ_LEG_VEL_LIMIT_MMPS)
        leg_acc = float(status.leg_acc_limit_mmps2) or float(hw.JB_TRAJ_LEG_ACC_LIMIT_MMPS2)
        leg_jerk = float(status.leg_jerk_limit_mmps3) or float(hw.JB_TRAJ_LEG_JERK_LIMIT_MMPS3)
        return SimpleNamespace(leg_vel_mmps=leg_vel, leg_acc_mmps2=leg_acc,
                               leg_jerk_mmps3=leg_jerk,
                               hand_acc_limit_rps2=float(hw.JB_TRAJ_HAND_ACC_LIMIT_RPS2))

    def _live_hand_rev(self):
        """The MEASURED hand position (rev) if `/hand_telemetry` is fresh, else
        ``None`` — fail-closed, the same cache-plus-freshness shape
        `_live_commanded_position` uses for the platform."""
        if (self._hand_telemetry_mono <= 0.0
                or (self._hand_clock() - self._hand_telemetry_mono)
                >= _HAND_STATE_STALE_S):
            return None
        return float(self._hand_pos_meas)

    def _cup_state(self):
        """``(evidence, age_s, why_unknown)`` -- the cup as the goal-ACCEPT
        possession check (and `skills/check`'s ``cup:`` line) sees it: the
        DEBOUNCED `ball_held` (`_possession_evidence_stable`, a state
        question -- the raw bit chatters while the hand moves, see
        `_on_hand_telemetry`), forced to UNKNOWN when `/hand_telemetry` is
        absent or older than `_HAND_STATE_STALE_S` (the SAME freshness window
        `_observations`' ``hand_fresh`` uses). ``age_s`` is ``None`` before
        the first sample; ``why_unknown`` is ``''`` unless UNKNOWN."""
        if self._hand_telemetry_mono <= 0.0:
            return (ball_possession.EVIDENCE_UNKNOWN, None,
                    'no /hand_telemetry received yet')
        age_s = self._hand_clock() - self._hand_telemetry_mono
        if age_s >= _HAND_STATE_STALE_S:
            return (ball_possession.EVIDENCE_UNKNOWN, age_s,
                    '/hand_telemetry stale (age %d ms >= %d ms)'
                    % (round(age_s * 1e3), round(_HAND_STATE_STALE_S * 1e3)))
        evidence = self._possession_evidence_stable
        if evidence == ball_possession.EVIDENCE_UNKNOWN:
            return (evidence, age_s, 'the hand ball sensor cannot answer '
                    '(ball_held_valid false)')
        return evidence, age_s, ''

    def _cup_changed_refusal(self) -> Optional[str]:
        """BUG-168: a refusal message when the debounced cup no longer reads
        what the goal-ACCEPT decision was made on, else ``None``. Called at
        the top of :meth:`_start_reload` (the one place a Ball Butler Feed is
        requested), because nomination, the memory load and the Learner fit
        run between the accept read and that request (about 10 s on
        2026-11-30) and a Feed already asked for cannot be cancelled once
        thrown. Nothing has moved and Ball Butler has not been asked when it
        refuses. SEATED -> EMPTY: `REJECTED_NO_BALL` (the Holding start would
        throw an empty cup). EMPTY -> SEATED: `REJECTED_BALL_IN_HAND` (the
        goal was built to open with a catch-only reload, which a seated Ball
        would collide with; send the goal again and the cup decides afresh).
        UNKNOWN: `REJECTED_BALL_UNKNOWN`, as at accept. ``None`` (no accept
        read recorded) skips the check."""
        before = self._accept_cup_evidence
        if before is None:
            return None
        now, _age_s, why = self._cup_state()
        if now == before:
            return None
        if now == ball_possession.EVIDENCE_UNKNOWN:
            return ('%s -- refused: the cup read %s at accept but now cannot '
                    'be read (%s); the bridge REST is not started and Ball '
                    'Butler is not asked'
                    % (ex.REJECTED_BALL_UNKNOWN, before, why))
        if now == ball_possession.EVIDENCE_EMPTY:
            return ('%s -- refused: the cup read %s at accept but is EMPTY '
                    'now (the Ball left during goal setup); a Feed would '
                    'meet an empty Cup, so the bridge REST is not started and '
                    'Ball Butler is not asked' % (ex.REJECTED_NO_BALL, before))
        return ('%s -- refused: the cup read %s at accept but holds a Ball '
                'now; this goal opens with a Ball Butler reload catch. '
                'Send the goal again (the cup decides afresh); the bridge REST '
                'is not started and Ball Butler is not asked'
                % (ex.REJECTED_BALL_IN_HAND, before))

    def _accept_cup_decision(self, pattern: str) -> Tuple[Optional[str], bool]:
        """The goal-ACCEPT cup check (owner ask 2026-10-14; cup-keyed since
        2026-10-17): ``(refusal_message | None, reload)``. The cup's debounced
        evidence goes through :func:`accept_cup_decision`; ``reload`` is the
        DERIVED "attempt opens with the Ball Butler reload catch" flag. Checked
        before any motion and before any Ball Butler dispatch.

        A dead or stale sensor REFUSES (`REJECTED_BALL_UNKNOWN`), it does not
        pass -- the launch-time ladder's philosophy (`executor.
        precondition_refusals`), which stays as the second line at every
        THROW."""
        evidence, _age_s, why = self._cup_state()
        self._accept_cup_evidence = evidence
        code, reload = accept_cup_decision(pattern, evidence)
        if code is None:
            return None, reload
        if code == ex.REJECTED_BALL_UNKNOWN:
            return ('%s -- refused: cup state unknown, %s; %s needs a known '
                    'cup state at start, so nothing moves and Ball Butler is '
                    'not asked' % (code, why, pattern)), False
        if code == ex.REJECTED_BALL_IN_HAND and pattern in _HC_LABELS:
            return ('%s -- refused: ball already in hand -- %s '
                    'catches a human Throw and needs an EMPTY cup; empty the '
                    'cup first' % (code, pattern)), False
        if code == ex.REJECTED_BALL_IN_HAND:
            return ('%s -- refused: ball already in hand -- %s opens with the '
                    'Ball Butler reload catch and needs an EMPTY cup; empty '
                    'the cup (or run a throwing pattern) first'
                    % (code, pattern)), False
        if code == ex.REJECTED_NO_BALL:
            return ('%s -- refused: no ball in hand -- %s opens by throwing a '
                    'held ball; seat a ball in the cup first'
                    % (code, pattern)), False
        raise AssertionError('unmapped cup decision %r' % (code,))

    def _opening_rest_period(self):
        """``(period_s, why_not)`` for the opening REST that RETURNS THE HAND
        TO REST — the schedule's first window, sized to the hand's measured
        displacement from `sites.REST_HAND_REV`.

        NOT HOMING (owner, 2026-10-31): the ODrive keeps its homed position
        across a `LANE_REFUSED` end, so a hand left mid-stroke (8.6174 rev on
        2026-10-31) needs an ordinary smooth move, not a re-home. THE ONE
        REST POSITION (owner instruction, 2026-09-18: *"if the hand isn't
        where it needs to be at the start, it should smooth-move down to the
        start position before beginning the cycle"*): every REST in a
        schedule leaves the hand at ``REST_HAND_REV`` (the cup at
        ``uc.SETTLE_CUP_Z_MM``), so that is the one position a schedule starts
        from and the one reference this sizes against. The bridge's ACTIVATE
        park (0.0 rev) stays what `/recover` parks to; a hand sitting
        anywhere else simply gets a longer opening REST, with no special case.

        WHY A SIZED WINDOW AND NOT A FASTER MOVE. On a healthy ARMED lane the
        hand follows the stream at full C2 speed (90 rev/s through a Throw), so
        the bound here is not about following — it is about RESUMING. After a
        hand-less hold (every attempt END installs one) the firmware hand group
        holds its last knot and promotes a resumed lane only if the frame at
        the handover instant is within ``SCHED_RESUME_TOL_POS_HAND_REV`` =
        0.05 rev of the held state (unchanged at bridge FW 34); the first frame
        reaches the wire up to ~100 ms after the plan's origin, so a lane that
        has moved further than that by then is REFUSED and the guard then
        measures the refused command against the encoder until MAX_DEVIATION
        E-STOPS the machine (2026-09-18, three times in one Sitting).
        `schedule.floor_lift_s` therefore bounds the move's ACCELERATION
        (``REST_RETURN_HAND_ACC_LIMIT_RPS2``, 5 rev/s², which keeps the
        planned lane within 0.0225 rev at 100 ms) and caps its velocity at an
        ordinary 15 rev/s (``REST_RETURN_HAND_VEL_LIMIT_RPS``); an 8.56 rev
        return (8.6174 rev hand to the 0.0614 rev rest) is ~3.2 s (6.42 s
        under the retired 2.5 rev/s park-rate cap).

        Refuses on ONE fact only, and pre-motion: an unknown or stale hand
        position. A window sized from a stale encoder is the same defect as the
        seed reconciled against one, and there is nothing else here to guess
        with.
        """
        rev = self._live_hand_rev()
        if rev is None:
            return (0.0, 'hand_telemetry is stale or absent (no sample in '
                         '%.1f s) — the opening REST cannot be sized to '
                         'return to rest a hand position nobody has read'
                         % (_HAND_STATE_STALE_S,))
        period = floor_lift_s(rev)
        peak_v, peak_a = rest_return_bounds(rev, period)
        self.get_logger().debug(
            'opening REST returns the Hand to rest: %+.4f → %+.4f rev over '
            '%.2f s (peak <= %.2f rev/s, %.2f rev/s²)'
            % (rev, REST_HAND_REV, period, peak_v, peak_a))
        return (period, '')

    def _frame_check(self) -> FrameCheckResult:
        """Snapshot the two buffers and run the pure check
        (`_frame_offset_check`) — the node-side half of the session-start
        mocap-vs-commanded frame check (plan `cup-contact-contract.md`
        § 1). Read-only, no motion, safe to call from either start path
        before anything moves.

        Each buffered Platform sample is a WORLD point and is carried world
        -> robot frame with the attempt's snapshot (`_snapshot_frame`, the
        identity before one exists) BEFORE the pure check subtracts the
        commanded (robot-frame) xy; the pure check itself is unchanged and
        still sees ``(mono_s, x_mm, y_mm)``. The exact identity returns the
        published x/y bit for bit."""
        samples = tuple(self._platform_mocap_xyz)
        frame = self._snapshot_frame()
        if samples and not frame.is_identity():
            xyz = frame.to_robot(np.array([s_[1:4] for s_ in samples],
                                          dtype=float))
            platform = tuple((s_[0], float(r[0]), float(r[1]))
                             for s_, r in zip(samples, xyz))
        else:
            platform = tuple((s_[0], s_[1], s_[2]) for s_ in samples)
        return _frame_offset_check(platform,
                                   tuple(self._commanded_xy_hist),
                                   self._frame_clock())

    def _attempt_running(self) -> bool:
        """True while an attempt holds the node -- the same three facts
        `_refuse_if_running` refuses on (an executor, a reload wait, a
        magazine throw)."""
        with self._reload_lock:
            reloading = self._reload_ctx is not None
        return (self._executor is not None or reloading
                or self._magazine_ctx is not None
                or self._jx_aside is not None)

    def _snapshot_robot_frame(self) -> str:
        """Freeze the robot frame for the attempt about to start (owner
        decision 4, bb-calibration-one-attempt § Phase 3): copy the latest
        `robot_frame` into `_attempt_robot_frame` -- BEFORE the Platform-offset
        evaluation, which is measured through it. ``''`` on success, else the
        `REJECTED_ROBOT_FRAME_UNKNOWN` refusal (no `robot_frame` this launch:
        ALWAYS refuses, any authority).

        Never re-snapshots while an attempt runs (`_attempt_running`): a
        `skills/check` dry run mid-attempt reports against the attempt's own
        frozen frame instead of moving it. A frame received more than
        `_ROBOT_FRAME_STALE_WARN_S` ago WARNS (once per snapshot, i.e. once
        per attempt) and does not refuse."""
        frame = self._robot_frame
        if frame is None:
            return ('%s: no robot_frame received this launch -- mocap_node '
                    'publishes it only while its fit of the robot\'s base '
                    'markers (Base - 1..7) is OK; check those markers are '
                    'visible and labelled, then retry'
                    % (ex.REJECTED_ROBOT_FRAME_UNKNOWN,))
        if self._attempt_running():
            return ''
        if not self._robot_frame_settled:
            return ('%s: Robot frame is settling (moved < 2 s ago or being '
                    'moved) - wait a few seconds and retry; mocap_node logs '
                    '\'Robot frame MOVED\' with the size'
                    % (ex.REJECTED_ROBOT_FRAME_SETTLING,))
        self._attempt_robot_frame = frame
        age_s = time.perf_counter() - self._robot_frame_mono
        yaw_deg = math.degrees(math.atan2(float(frame.R[1, 0]),
                                          float(frame.R[0, 0])))
        self.get_logger().debug(
            'robot frame snapshotted for this attempt: origin (%.1f, %.1f, '
            '%.1f) mm, yaw %+.3f deg, tilt+yaw %.3f deg, rms %.2f mm, age '
            '%.1f s' % (float(frame.t[0]), float(frame.t[1]),
                        float(frame.t[2]), yaw_deg,
                        rotation_angle_deg(frame.R), float(frame.rms_mm),
                        age_s))
        if age_s > _ROBOT_FRAME_STALE_WARN_S:
            self.get_logger().warning(
                'robot frame is %.0f s old; the robot has not moved unless '
                'someone moved it' % (age_s,))
        return ''

    def _log_platform_attitude(self) -> None:
        """REPORT ONLY (owner, 2026-11-08): log the Platform body's attitude
        in the robot frame and its change since the previous check of this
        launch. Refuses nothing and never raises into the check: a bad sample
        or an unexpected frame object only costs this line."""
        try:
            frame = self._snapshot_frame()
            R = None if frame.is_identity() else frame.R
            att = _platform_attitude(tuple(self._platform_mocap_quat),
                                     self._frame_clock(), R)
        except Exception as exc:  # noqa: BLE001 — report-only, never fatal
            att, line = None, ('Platform attitude: not measurable (%s); '
                               'report only' % (exc,))
        else:
            line = _attitude_line(att, self._platform_attitude_prev)
        # Its own prefix: 'frame check:' lines are the offset line, and
        # consumers count exactly one per check.
        self.get_logger().debug(line)
        if att is not None:
            self._platform_attitude_prev = att

    def _frame_check_error(self) -> str:
        """The session-start frame check (plan `cup-contact-contract.md`
        § 1): ALWAYS logs the offset — or why it could not be measured, so
        every sitting records it whether or not lateral authority is live —
        and returns ``''`` unless `learner_lateral_authority_mm` is nonzero
        AND the offset is over the limit or cannot be measured. Fail-closed:
        a cannot-evaluate result refuses exactly like an over-limit one,
        never a silent pass; a `REJECTED_FRAME_OFFSET:` message always
        carries the number (or names the missing input).

        `learner_lateral_authority_mm == 0` (an explicit re-pin, no longer
        the default since 2026-09-21) still runs the check and still logs
        it, but never refuses on it — lateral authority is pinned, so there
        is nothing here to protect the attempt from.

        An evaluable, within-limit result is also ADOPTED as the
        mocap-to-schedule correction `_on_balls` subtracts from every tracker
        landing from now on (`_mocap_to_schedule_mm`, 2026-09-23) — at any
        authority, since the learner rows and the OUTCOME lines are written
        at authority 0 too and must mean the same thing either way. An
        over-limit or cannot-evaluate result leaves the previous correction
        in place (a stale good number beats none) and says so.

        FIRST (2026-10-19) the robot frame is snapshotted for the attempt
        (`_snapshot_robot_frame`); no `robot_frame` this launch returns the
        `REJECTED_ROBOT_FRAME_UNKNOWN` refusal at ANY authority, before the
        offset is evaluated (the offset is measured through the snapshot, so
        it has no meaning without one)."""
        frame_err = self._snapshot_robot_frame()
        if frame_err:
            self.get_logger().debug('frame check: %s' % (frame_err,))
            return frame_err
        result = self._frame_check()
        if result.evaluable:
            self.get_logger().debug('frame check: %s' % (result.detail,))
        else:
            self.get_logger().debug(
                'frame check: cannot evaluate — %s' % (result.detail,))
        self._log_platform_attitude()
        if result.evaluable and result.within_limit:
            self._mocap_to_schedule_mm = (float(result.dx_mm),
                                          float(result.dy_mm))
            self.get_logger().debug(
                'tracker landings are now corrected by (x %+.1f, y %+.1f) mm '
                '(mocap -> schedule frame): the OUTCOME lines, learner rows '
                'and catch aims measure from the cup\'s real position'
                % (-result.dx_mm, -result.dy_mm))
        else:
            prev = self._mocap_to_schedule_mm
            self.get_logger().warning(
                'tracker landing correction NOT updated (%s) — %s'
                % ('offset over limit' if result.evaluable
                   else 'cannot evaluate',
                   'no correction is applied' if prev is None else
                   'keeping the earlier (x %+.1f, y %+.1f) mm'
                   % (-prev[0], -prev[1])))
        authority_mm = float(
            self.get_parameter('learner_lateral_authority_mm').value)
        if authority_mm <= 0.0:
            return ''
        if not result.evaluable:
            return ('REJECTED_FRAME_OFFSET: cannot evaluate the mocap-vs-'
                    'command offset (%s) with learner_lateral_authority_mm='
                    '%.1f > 0 — fix the named input (a moving platform, a '
                    'stale or missing Platform body), or start with '
                    'learner_lateral_authority_mm:=0'
                    % (result.detail, authority_mm))
        if not result.within_limit:
            return ('REJECTED_FRAME_OFFSET: %s — an offset this large is a '
                    'wrong base alignment, not the lever arm: check '
                    "mocap_node's 'Robot frame OK' line and the QTM Platform "
                    'body definition, or start with '
                    'learner_lateral_authority_mm:=0'
                    % (result.detail,))
        return ''

    def _prelevel(self) -> str:
        """Bring the platform to gravity-level rest before compiling the R3
        self-toss schedule (item 7; plan R3 carried note, ``''`` on success
        else why not). Mirrors
        `reload_coordinator_node._unified_prelevel`: the
        session-start schedule is planned from the seed the machine is
        ALREADY holding, and an un-prelevelled seed refuses ``LIMIT_JERK`` at
        174 772 mm/s^3 against the 150 000 sitting limit (prelevelled: 19 773
        — probe 2026-09-13). A pure attitude move: the live commanded xy/z is
        held exactly, only the attitude comes to gravity-level (the E3
        ingest, `trajectory_node`'s `GoToPose` handler, turns an IDENTITY
        intent into the gravity-level counter-tilt — C-LEVEL-1)."""
        if not self._go_to_pose_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
            return 'trajectory/go_to_pose unavailable'
        live = self._live_commanded_position(self._commanded_clock())
        if live is None:
            return ('trajectory/commanded_position is stale — the pre-level '
                    'move has no xy/z to hold and one that guessed a pose '
                    'would move the platform')
        req = GoToPose.Request()
        req.pose = Pose(position=Point(x=float(live[0]), y=float(live[1]),
                                       z=float(live[2])),
                        orientation=Quaternion())
        req.duration_s = 0.0
        self._note_motion_start('prelevel')
        resp = self._wait_future(_call_service(self._go_to_pose_cli, req))
        if resp is None:
            return ('trajectory/go_to_pose did not answer in %.1f s'
                    % (_SERVICE_WAIT_S,))
        if not bool(resp.accepted):
            return ('the pre-level move was refused: %s (%s)'
                    % (resp.code, resp.message))
        self.get_logger().debug(
            'platform pre-levelled to gravity-level over %.2f s before the '
            'self-toss schedule (identity intent, E3-corrected)'
            % (float(resp.planned_duration_s),))
        # go_to_pose returns at plan INSTALL; wait out the planned move so the
        # schedule compiles from a STOPPED, gravity-level machine.
        end_at = time.perf_counter() + float(resp.planned_duration_s)
        while rclpy.ok() and time.perf_counter() < end_at:
            time.sleep(min(1.0 / _TICK_HZ, max(0.0, end_at - time.perf_counter())))
        return ''

    def _run_one_ball(self, kind: str, apex_m: float, separation_mm: float,
                      dwell_s: float, n_throws: int,
                      reload: bool) -> SimpleNamespace:
        """The ``self_toss``/``hop`` branch of :meth:`_start_pattern` (R4,
        generalises the deleted self-toss-start Trigger service to
        ``kind in ('self_toss', 'hop', 'oval_1ball', 'oval_1ball_fed')`` — one site for ``self_toss``, the
        two :func:`~jugglebot.motion.skills.sites.columns_sites` sites for
        ``hop``, same compiler either way
        (:func:`~jugglebot.motion.skills.schedule.compile_one_ball`)):
        THROW -> CATCH -> ... -> REST, the learner on, memory at the runtime
        copy ``temp/runtime/learn/<plant_id>/memory_v2.csv`` seeded from the
        tracked ``temp/learn/<plant_id>/memory_v2.csv`` (`_open_memory`;
        schema v2 since 2026-11-06).

        Order: refuse fast on anything that does not need the platform to
        move (running / repo root / pattern / nomination) BEFORE
        `_prelevel` (item 7) moves anything, then compile the schedule —
        pre-levelling is the last check before compilation, per the R3
        carried note ("a healthy launch rests the cup at the gravity-level
        counter-tilt").
        """
        if _REPO_ROOT is None:
            msg = ('cannot find the repo root from %r -- the memory path '
                   'cannot be resolved' % (__file__,))
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        plant_id = str(self.get_parameter('plant_id').value)

        # ONE builder for the node and the nomination (P3b): the Site(s) and
        # the Pattern are exactly what the nomination planned, including the
        # self-toss Site at the node's `site_x_mm` / `site_y_mm` (the old
        # swept-default pin is gone with the box: a nomination plans whatever
        # Site it is given). sites[0] = T (near Ball Butler), sites[1] = C
        # for the oval.
        try:
            pattern = nom.build_pattern(
                self._nomination_config(kind, apex_m, separation_mm, dwell_s),
                n_throws)
        except ValueError as exc:
            msg = '%s pattern refused: %s' % (kind, exc)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        sites = pattern.sites

        # Finding 11, R3 audit (2026-09-13): built here, before `_prelevel`
        # actually moves the platform, and guarded — `_open_memory` raises
        # `ValueError` on a bad `plant_id`, and `Memory(...)` can raise
        # `OSError` (unreadable file) or `csv.Error` (malformed rows); left
        # uncaught in a goal accept either kills the node AFTER the platform
        # has already moved.
        try:
            memory = self._open_memory(plant_id)
            # The Learner is built and its memory replayed HERE, at goal
            # start before anything moves (~1 s on the 3276-row corpus), never
            # on an announcement or feed callback (`_make_learner` memoises).
            self._make_learner(memory, site_x=_single_site_x(pattern))
        except (ValueError, OSError, csv.Error) as exc:
            msg = 'memory refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        # The opening REST HOMES THE HAND, over a period sized to the hand's
        # measured displacement (`_opening_rest_period`). Read here, after
        # every no-motion refusal and before the first thing that moves, for
        # the same reason `_prelevel` is: its one refusal (a hand position
        # nobody has read) must fire with nothing having moved. Nothing
        # commands the hand between here and the compile — `_prelevel` is a
        # platform-attitude move with no hand track — so the measurement is
        # still the hand's position when the schedule streams.
        lift_s, lift_err = self._opening_rest_period()
        if lift_err:
            msg = '%s refused: %s' % (kind, lift_err)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        pattern = dataclasses.replace(pattern, floor_lift_s=lift_s)

        # Session-start mocap-vs-commanded frame check (plan
        # `cup-contact-contract.md` § 1) — read-only, beside the opening-REST
        # (park-analogue) check above and before `_prelevel` moves anything.
        frame_err = self._frame_check_error()
        if frame_err:
            msg = '%s refused: %s' % (kind, frame_err)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        prelevel_err = self._prelevel()
        if prelevel_err:
            msg = '%s refused: %s' % (kind, prelevel_err)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        # R4 reload (owner decision D4, brief step 1): everything above is
        # shared with the ordinary self-toss/hop (same site(s)/pattern, same
        # memory) — only how the schedule gets COMPILED differs,
        # because the reload's real schedule cannot be built until Ball
        # Butler's announcement supplies the receive tilt. `reload` is derived
        # from the cup decision (`_accept_cup_decision`) (the deleted per-node reload parameter it replaced is
        # deleted — one path, plan § 0).
        if reload:
            return self._start_reload(
                SimpleNamespace(success=None, message=None), site=sites[0],
                lift_s=float(pattern.floor_lift_s), pattern=pattern,
                memory=memory)

        now = self.get_clock().now().nanoseconds / 1e9
        try:
            # Compile once to read the opening REST's own dispatch lead (the
            # floor lift + Skill.lead_s arithmetic — schedule.FLOOR_LIFT_S /
            # _assign_leads), rather than restating it as a fixed margin: a
            # PROBE compile at t0=now puts the first dispatch `lead_s` (0.15 s
            # at the current grid) before `now`, so shifting t0 by exactly
            # that deficit plus one tick period of operational margin (the
            # call/dispatch latency `_START_LEAD_S` names for columns) lands
            # the real schedule's first dispatch at or after "now".
            probe = compile_one_ball(pattern, now)
            deficit = now - probe.skills[0].dispatch_s()
            # + _DISPATCH_LOOKAHEAD_S: the executor dispatches that far ahead
            # of its tick, so without it the first skill would go out on
            # the start tick itself rather than one tick after it.
            t0 = (now + max(deficit, 0.0) + (1.0 / _TICK_HZ)
                  + _DISPATCH_LOOKAHEAD_S)
            schedule = compile_one_ball(pattern, t0)
        except ValueError as exc:
            msg = '%s schedule refused: %s' % (kind, exc)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)

        learner = self._make_learner(memory)

        # A new schedule reuses small ball ids: drop any flight latch an
        # earlier (possibly early-ended) attempt left for them, so a catch
        # with no in-schedule release can never read a previous attempt's
        # flight (audit, 2026-09-16).
        with self._correlation_lock:
            for _bid in {sk.ball_id for sk in schedule.skills}:
                self._correlation.pop(_bid, None)
        # Latch the firmware's refused-lane counter as this attempt's BASELINE
        # (`_hand_lane_refused`): a refusal an earlier attempt provoked is
        # history, and only a bump from here on ends this one.
        self._sched_refused_at_start = self._sched_refused
        self._fwd_hold_rises_at_start = self._fwd_hold_rises
        self._force_hold = False
        self._hold_forced_code = ''
        self._executor = SkillExecutor(
            schedule, self._installer, tracker=self._tracker,
            **self._bump_kwargs(),
            **self._online_kwargs(),
            catch_aim_source=self._catch_aim_source(),
            planner_mode=self._planner_mode(),
            carry_zvd=self._carry_zvd(),
            resend_max_per_catch=self._catch_resend_max(),
            learner=learner,
            lateral_authority_m=float(self.get_parameter(
                'learner_lateral_authority_mm').value) / 1000.0,
            hop_lateral_authority_m=self._hop_lateral_authority_m(),
            catch_outward_authority_m=self._catch_outward_authority_m(),
            catch_inward_authority_m=self._catch_inward_authority_m(),
            observer=self._ball_evidence, observations=self._observations,
            on_experience=self._bind_on_experience(memory, learner),
            dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
            seat_window=self._seat_window,
            contact_probe=self._contact_time,
            catch_time_offset_s=self._catch_time_offset_s)
        msg = (
            '%s schedule compiled: %d skills, %d throws, plant_id=%r, '
            'memory rows=%d, t0=%.3f'
            % (kind, len(schedule.skills), n_throws, plant_id, len(memory), t0))
        self.get_logger().debug(msg)
        return SimpleNamespace(
            success=True, message=msg,
            start_line=rp.start_line(
                self._attempt_label or kind, self._executor.n_throws, apex_m,
                memory_rows=len(memory),
                catch_time_offset_ms=self._catch_time_offset_s * 1000.0,
                frame_offset_mm=self._frame_offset_mm(),
                extra=('(%s)' % ' -> '.join(st.name for st in sites)
                       if len(sites) > 1 else '')))

    # ── the magazine program (U2c) ──────────────────────────────────────
    #
    # ONE formulaic throw at Ball Butler's magazine: no SkillExecutor (a
    # one-segment "schedule" has no catch, no learner row and no dispatch
    # sequencing to add -- the installer is called directly, the SAME
    # `_installer` the executor would be handed). The goal ends from a timer
    # (`_magazine_poll`) once the flight window has closed, because with no
    # executor `_maybe_signal_goal_done` has nothing to wait for.

    def _on_base_frame_pose(self, msg) -> None:
        """Cache the latched ``bb/base_frame_pose`` (mocap_node: position =
        marker C in world mm, orientation = R_base_to_world, stamp = newest
        frame time). Pure compute, no I/O."""
        try:
            q = msg.pose.orientation
            R = mt.quat_to_rotation(q.x, q.y, q.z, q.w)
            p = msg.pose.position
            stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            self._bb_base_pose = (np.array([p.x, p.y, p.z], dtype=float), R, stamp)
        except (ValueError, AttributeError, TypeError):
            self._bb_base_pose = None

    def _on_magazine_balls(self, msg) -> None:
        """Collect the released ball's tracked positions for the miss report
        (only while a magazine attempt is live; ids that existed at install
        are not the thrown ball)."""
        # PWAY-11 P4: a human_exchange Throw back's Ball, scored the same way
        self._hx_collect(msg)
        ctx = self._magazine_ctx
        if ctx is None or not ctx['collecting']:
            return
        for b in msg.balls:
            bid = int(b.id)
            if bid in ctx['preexisting']:
                continue
            t = float(b.header.stamp.sec) + float(b.header.stamp.nanosec) * 1e-9
            if t < ctx['t_rel'] - 0.2 or t > ctx['t_end']:
                continue
            ctx['samples'].setdefault(bid, []).append(
                (t, float(b.position.x), float(b.position.y), float(b.position.z)))

    def _run_magazine(self) -> SimpleNamespace:
        """The ``magazine`` branch of :meth:`_start_pattern` (after its common
        refusal ladder). Each refusal is a named code in the message; the
        config is re-read per request (a small file; goal-callback context,
        not the tick). Installs ONE MAGAZINE segment from the platform's
        current rest site; the planner's refusal (e.g. WORKSPACE at an
        unreachable target) is returned verbatim."""
        def refuse(text):
            self.get_logger().debug(text)
            return SimpleNamespace(success=False, message=text)

        if self._magazine_ctx is not None:
            return refuse('an attempt is already running — cancel the '
                          'jugglebot/juggle goal first')
        now_ros = self._now_s()
        base = self._bb_base_pose
        max_age = float(self.get_parameter('magazine_base_frame_max_age_s').value)
        if base is None:
            return refuse('MAGAZINE_BASE_FRAME_STALE: no bb/base_frame_pose has '
                          'been received (is mocap_node up and the base '
                          'markers visible?)')
        age = now_ros - base[2]
        if not age <= max_age:
            return refuse('MAGAZINE_BASE_FRAME_STALE: the base frame pose is '
                          '%.1f s old (limit %.1f s)' % (age, max_age))
        path = str(self.get_parameter('magazine_config_path').value) \
            or mt.default_config_path()
        p_target = self.get_parameter('magazine_target_base_mm').value
        p_flight = self.get_parameter('magazine_flight_s').value
        try:
            cfg = mt.load_magazine_config(path)
            cfg = mt.with_overrides(cfg, target_base_mm=p_target,
                                    flight_s=p_flight)
        except (ValueError, OSError, TypeError) as exc:
            msg = str(exc)
            return refuse(msg if msg.startswith('MAGAZINE_CONFIG')
                          else 'MAGAZINE_CONFIG: %s' % (msg,))
        t_param = list(p_target or [])
        target_src = ('param magazine_target_base_mm'
                      if len(t_param) == 3 and any(float(v) != 0.0 for v in t_param)
                      else path)
        flight_src = ('param magazine_flight_s'
                      if float(p_flight or 0.0) != 0.0 else path)
        codes = precondition_refusals(self._observations(now_ros), launch=True)
        if codes:
            return refuse('magazine refused: %s' % (', '.join(codes),))
        frame_err = self._frame_check_error()
        if frame_err:
            return refuse('magazine refused: %s' % (frame_err,))
        live = self._live_commanded_position(self._commanded_clock())
        if live is None:
            return refuse('magazine refused: trajectory/commanded_position is '
                          'stale — the rest site is unknown')
        off = self._mocap_to_schedule_mm
        off_xy = (0.0, 0.0) if off is None else (float(off[0]), float(off[1]))
        origin, R, _ = base
        # The shelf base frame is WORLD (mocap_node, owner decision 1): the
        # target goes shelf-base -> world -> robot frame (the attempt's
        # snapshot), then minus the robot-frame Platform offset. With the
        # identity snapshot this is `mt.base_to_plan_mm` bit for bit.
        frame = self._snapshot_frame()
        p_world = mt.base_to_world_mm(cfg.target_base_mm, R, origin)
        p_plan = (np.asarray(frame.to_robot(p_world), dtype=float)
                  - np.array([off_xy[0], off_xy[1], 0.0]))

        prelevel_err = self._prelevel()
        if prelevel_err:
            return refuse('magazine refused: %s' % (prelevel_err,))

        lead = float(self.get_parameter('magazine_release_lead_s').value)
        now_ros = self._now_s()
        t_rel = now_ros + lead
        terminal = MagazineTerminal(
            target_mm=p_plan, flight_s=cfg.flight_s, t_release_s=t_rel,
            release_site_mm=np.array([live[0], live[1], RELEASE_CUP_Z_MM]),
            rest_site_mm=np.array([live[0], live[1], REST_CUP_Z_MM]))
        preexisting = frozenset(int(b.id) for b in self._raw_balls)
        res = self._installer(MAGAZINE, terminal, now_ros, ball_id=0)
        if not res.accepted:
            return refuse('magazine refused: %s: %s' % (res.code, res.message))
        # The actual (knot-quantised) release, when the wire gave one.
        rel_ros = t_rel
        mono = float(self._pending_event_mono)
        if mono > 0.0:
            cand = self._now_s() + (mono - time.perf_counter())
            if abs(cand - t_rel) < 0.5:
                rel_ros = cand
        t_end = rel_ros + cfg.flight_s + 0.3
        self._magazine_ctx = dict(
            cfg=cfg, R=R, origin=origin, off_xy=off_xy, p_plan=p_plan,
            frame=frame,
            t_rel=rel_ros, t_end=t_end, samples={}, preexisting=preexisting,
            collecting=True, timer=None)
        self._magazine_ctx['timer'] = self.create_timer(
            0.1, self._magazine_poll, callback_group=self._sub_cbgroup)
        msg = ('magazine accepted: target base %s mm (%s), world %s mm, plan '
               '%s mm, flight %.2f s (%s), release in %.2f s (t=%.3f)'
               % (np.round(cfg.target_base_mm, 1).tolist(), target_src,
                  np.round(p_world, 1).tolist(), np.round(p_plan, 1).tolist(),
                  cfg.flight_s, flight_src, rel_ros - now_ros, rel_ros))
        self.get_logger().info('MAGAZINE ' + msg)
        return SimpleNamespace(success=True, message=msg)

    def _magazine_poll(self) -> None:
        ctx = self._magazine_ctx
        if ctx is None or self._now_s() < ctx['t_end']:
            return
        ctx['collecting'] = False
        self._magazine_finish(ctx)

    def _magazine_miss(self, ctx):
        """``(ok, text, fields)``: the miss in the elbow frame from the
        collected samples (`magazine_target.fit_descending_crossing`)."""
        if not ctx['samples']:
            return False, 'NO_TRACK: no ball track appeared after the release', {}
        bid = max(ctx['samples'], key=lambda k: len(ctx['samples'][k]))
        arr = np.array(sorted(ctx['samples'][bid]), dtype=float)
        # World samples -> robot frame (the attempt's snapshot, frozen in the
        # ctx at accept) -> minus the Platform offset: the plan frame.
        frame = ctx.get('frame') or RobotFrame.IDENTITY
        pos = np.array(frame.to_robot(arr[:, 1:4]), dtype=float).copy()
        pos[:, 0] -= ctx['off_xy'][0]
        pos[:, 1] -= ctx['off_xy'][1]
        tz = float(ctx['p_plan'][2])
        keep = pos[:, 2] > tz - 30.0
        try:
            fit = mt.fit_descending_crossing(
                arr[keep, 0], pos[keep], tz, t_from_s=ctx['t_rel'] + 0.05)
        except ValueError as exc:
            return False, 'NO_TRACK: %s' % (exc,), {}
        cross = np.array([fit.xy_mm[0], fit.xy_mm[1], tz])
        if frame.is_identity():
            cross_base = mt.plan_to_base_mm(cross, ctx['R'], ctx['origin'],
                                            ctx['off_xy'])
        else:
            cross_world = frame.to_world(
                cross + np.array([ctx['off_xy'][0], ctx['off_xy'][1], 0.0]))
            cross_base = mt.world_to_base_mm(cross_world, ctx['R'],
                                             ctx['origin'])
        miss = cross_base - np.asarray(ctx['cfg'].target_base_mm, dtype=float)
        dt_ms = (fit.t_cross_s - (ctx['t_rel'] + ctx['cfg'].flight_s)) * 1e3
        text = ('MAGAZINE miss: dx=%+.0f dy=%+.0f mm (elbow frame), crossing '
                'time vs predicted %+.0f ms, %d samples'
                % (miss[0], miss[1], dt_ms, fit.n_samples))
        return True, text, dict(dx_mm='%.1f' % miss[0], dy_mm='%.1f' % miss[1],
                                dt_ms='%.1f' % dt_ms, n_samples=str(fit.n_samples))

    def _magazine_finish(self, ctx) -> None:
        """End the goal: THROWN, one throw, none caught, per_throw = the miss."""
        timer = ctx.get('timer')
        if timer is not None:
            self.destroy_timer(timer)
        ok, text, fields = self._magazine_miss(ctx)
        self.get_logger().info(text if ok else 'MAGAZINE ' + text)
        self._publish_attempt_event('MAGAZINE_MISS', text, DiagnosticStatus.OK
                                    if ok else DiagnosticStatus.WARN,
                                    outcome='THROWN' if ok else 'NO_TRACK',
                                    **fields)
        self._goal_outcome_lines = [text]
        self._goal_reports = [rp.ThrowReport(
            throw_no=1, n_throws=1, ball_id=0, caught=False, row=False,
            no_row_reason='magazine', apex_m=None, landing_err_mm=None,
            release_err_s=None, arrival_err_s=None, seat_s=None)]
        self._goal_end_code = 'THROWN'
        self._magazine_ctx = None
        with self._reload_lock:
            self._goal_armed = True
            if self._juggle_execute_active:
                self._goal_result_pending = True
            self._goal_done_event.set()

    def _run_reload_only(self, dwell_s: float) -> SimpleNamespace:
        """The ``reload`` branch of :meth:`_start_pattern` (owner ask,
        2026-10-13, the GUI's plain "Reload" button): Ball Butler feeds one
        ball, Jugglebot catches it and settles back to the level rest at
        P1 — hand home, ball seated — and the attempt ends there, nothing
        thrown. The feed half of the magazine -> BB -> JB -> magazine
        tuning loop (`_run_magazine` is the other half; it plans from
        exactly the rest this leaves).

        The SAME choreography as a ``self_toss`` reload (`_start_reload`'s
        bridge REST -> `bb/reload` -> `bb/throw_at_target` ->
        `compile_reload` from Ball Butler's announcement), with
        ``n_throws=0`` so the compiled schedule ends at its DECAY REST
        (`schedule.compile_reload`). What `_run_one_ball` checks for its
        throws does NOT apply — no nomination (`_start_pattern` skips it for
        ``reload``) — because nothing the learner commands flies; memory rides
        the ctx because `_install_announced_reload` builds every reload executor
        with it. Same order otherwise: every
        no-motion refusal, then the opening-REST sizing, the frame check,
        and `_prelevel` as the last thing before the bridge streams."""
        if _REPO_ROOT is None:
            msg = ('cannot find the repo root from %r -- the memory path '
                   'cannot be resolved' % (__file__,))
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        plant_id = str(self.get_parameter('plant_id').value)
        sites = (Site(_DEFAULT_SITE_NAME,
                      np.array([_DEFAULT_SITE_X_MM, _DEFAULT_SITE_Y_MM,
                                CATCH_CUP_Z_MM])),)
        pattern = OneBallPattern(
            sites=sites, apex_m=float(self.get_parameter('apex_m').value),
            dwell_s=dwell_s, n_throws=0)
        try:
            memory = self._open_memory(plant_id)
            # The Learner is built and its memory replayed HERE, at goal
            # start before anything moves (~1 s on the 3276-row corpus), never
            # on an announcement or feed callback (`_make_learner` memoises).
            self._make_learner(memory, site_x=_single_site_x(pattern))
        except (ValueError, OSError, csv.Error) as exc:
            msg = 'memory refused: %s' % (exc,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        lift_s, lift_err = self._opening_rest_period()
        if lift_err:
            msg = 'reload refused: %s' % (lift_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        pattern = dataclasses.replace(pattern, floor_lift_s=lift_s)
        frame_err = self._frame_check_error()
        if frame_err:
            msg = 'reload refused: %s' % (frame_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        prelevel_err = self._prelevel()
        if prelevel_err:
            msg = 'reload refused: %s' % (prelevel_err,)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        return self._start_reload(
            SimpleNamespace(success=None, message=None), site=sites[0],
            lift_s=float(pattern.floor_lift_s), pattern=pattern,
            memory=memory)

    def _start_reload(self, response, *, site: Site, lift_s: float,
                      memory: Memory,
                      pattern: Optional[OneBallPattern] = None,
                      kind: str = 'reload',
                      aim_site: Optional[Site] = None,
                      columns_pattern: Optional[Pattern] = None,
                      holds_ball: bool = False,
                      then_columns=None, chain_ctx=None):
        """R4 reload start path (owner decision D4; C1/C4 rework,
        2026-09-28): installs the opening-REST-only bridge
        (`schedule.compile_reload_wait` — homes the hand, holds level at
        ``site``, since the receive tilt is not yet known), asks Ball
        Butler to reload, then ARMS the `await_bb_idle` wait rather than
        asking for the throw inline (`_maybe_fire_reload_throw`, the tick,
        fires it once BB's own heartbeat reports ready — see `_reload_ctx`'s
        `__init__` comment for the full phase sequence and why: the
        2026-09-27 22:37 sitting measured BB's own CHECKING_BALL cycle at
        ~1.1 s while the old code asked to throw 5 ms after `bb/reload`
        answered, drawing `THROW_REJECTED_BAD_STATE` on every attempt).

        Called from `_run_one_ball`, after every no-motion refusal, the
        memory build and `_prelevel` — see that method's R4 branch.
        ``site``/``lift_s``/``pattern``/``memory`` are exactly
        what the ordinary self-toss path would compile with; the reload's
        own DECAY REST hands off into the SAME one-ball pattern
        (`schedule.compile_reload`'s docstring), so it needs the identical
        memory the tail throws will be judged and learned against.

        R5 (owner decision D1, 2026-09-30): also called from
        `_run_columns` with ``kind='columns'`` — the SAME bridge-then-BB-
        round-trip choreography, generalised rather than duplicated (plan
        § 0, one path per function): ``site`` is where the bridge REST
        holds (ball A's site, already holding it — ``holds_ball=True``),
        ``aim_site`` is where Ball Butler is asked to throw — ball B's
        feed site, walked toward A's site by `_run_columns`'s own
        `columns_feed_aim_toward_a_mm` (R5 sitting 2, 2026-10-02:
        `_columns_feed_aim_site`) — and ``columns_pattern`` (a
        `schedule.Pattern`,
        columns' own shape) rides the ctx in place of ``pattern`` — the two
        are mutually exclusive, selected by ``kind``, because
        `_install_announced_reload` compiles a different schedule
        (`compile_reload` vs `compile_columns`) for each and must know
        which one this ctx wants without guessing from which pattern
        object is not ``None``. ``aim_site``/``holds_ball`` default to the
        reload's own pre-R5 behaviour (``aim_site = site``,
        ``holds_ball = False``) so this call is byte-for-byte unchanged
        for `kind='reload'`.

        C4: once the bridge `SkillExecutor` below is constructed, the
        machine has a COMMITTED, already-ticking plan (the 40 Hz timer
        dispatches it independently of whether this goal is ever
        accepted) — a `bb/reload` refusal from here on must not REJECT the
        goal (the 2026-09-27 field bug: the orchestrator read "an attempt
        is already in progress?" while the REST streamed on with nothing
        tracking it, and its fresh-origin solve lag walked into
        MAX_DEVIATION). It ACCEPTS instead and ends the attempt through
        `_end_attempt`, exactly like every other in-flight reload
        refusal (`_fire_reload_throw`, `_check_reload_timeout`,
        `_check_reload_lane_refused`, `_on_bb_throw_outcome`) — one
        enforcement point, not a second copy of "reject vs end" logic per
        call site.

        Columns two-feed chain (plan `columns-empty-cup-two-feed.md` P3,
        2026-10-17). ``then_columns`` (the ``plan`` `_run_columns` built, or
        ``None``) rides the ctx: ball A's reload executor swap reads it to
        arm the chain instead of retiring the ctx
        (`_install_announced_reload`). ``chain_ctx`` is set only by
        `_maybe_advance_chain` (the tick, mid-attempt, no goal to reject):
        the bridge executor install AND the new ctx arming then each happen
        under ``_tick_lock`` + ``_reload_lock`` ONLY while ``self.
        _reload_ctx is chain_ctx`` and no END decided the goal
        (`_ended_code_for_swap`); otherwise the result is DROPPED -- a Stop
        that landed during the chain step is never resurrected. With
        ``chain_ctx=None`` (every accept-path call) the behaviour is the
        pre-P3 one, unchanged.
        """
        if chain_ctx is None:
            # BUG-168: before the bridge streams and before any Ball Butler
            # request -- the accept read may be seconds old by now. (A chain
            # step is a later phase of an accepted goal, the cup legitimately
            # differs there.)
            stale = self._cup_changed_refusal()
            if stale is not None:
                response.success = False
                response.message = stale
                self.get_logger().warning(stale)
                return response
        aim_site = site if aim_site is None else aim_site
        now = self.get_clock().now().nanoseconds / 1e9
        lift_s = float(lift_s)
        try:
            # Same t0 idiom as the ordinary self-toss path just above (a
            # probe compile to read the bridge's own dispatch lead, then
            # shift so the real compile's first dispatch lands at/after
            # "now") — one schedule, two skills long, so restating it here
            # rather than threading a third compiler through that block.
            probe = compile_reload_wait(site, lift_s, now, holds_ball=holds_ball)
            deficit = now - probe.skills[0].dispatch_s()
            # + _DISPATCH_LOOKAHEAD_S: the executor dispatches that far ahead
            # of its tick, so without it the first skill would go out on
            # the start tick itself rather than one tick after it.
            t0 = (now + max(deficit, 0.0) + (1.0 / _TICK_HZ)
                  + _DISPATCH_LOOKAHEAD_S)
            bridge = compile_reload_wait(site, lift_s, t0, holds_ball=holds_ball)
        except ValueError as exc:
            # No motion has been committed yet -- an ordinary goal REJECT
            # is correct here (nothing for `_end_attempt` to end).
            response.success = False
            response.message = 'reload bridge schedule refused: %s' % (exc,)
            self.get_logger().debug(response.message)
            return response

        if chain_ctx is None:
            with self._correlation_lock:
                self._correlation.pop(0, None)
                self._correlation.pop(1, None)
            self._sched_refused_at_start = self._sched_refused
            self._fwd_hold_rises_at_start = self._fwd_hold_rises
            self._force_hold = False
            self._hold_forced_code = ''
            self._executor = SkillExecutor(
                bridge, self._installer, tracker=self._tracker,
                **self._bump_kwargs(),
                **self._online_kwargs(),
                catch_aim_source=self._catch_aim_source(),
                planner_mode=self._planner_mode(),
                carry_zvd=self._carry_zvd(),
                resend_max_per_catch=self._catch_resend_max(),
                observer=self._ball_evidence, observations=self._observations,
                dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
                seat_window=self._seat_window,
                contact_probe=self._contact_time,
                catch_time_offset_s=self._catch_time_offset_s)
        else:
            bridge_executor = SkillExecutor(
                bridge, self._installer, tracker=self._tracker,
                **self._bump_kwargs(),
                **self._online_kwargs(),
                catch_aim_source=self._catch_aim_source(),
                planner_mode=self._planner_mode(),
                carry_zvd=self._carry_zvd(),
                resend_max_per_catch=self._catch_resend_max(),
                observer=self._ball_evidence, observations=self._observations,
                dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
                seat_window=self._seat_window,
                contact_probe=self._contact_time,
                catch_time_offset_s=self._catch_time_offset_s)

            def _install_bridge():
                with self._correlation_lock:
                    self._correlation.pop(0, None)
                    self._correlation.pop(1, None)
                self._sched_refused_at_start = self._sched_refused
                self._fwd_hold_rises_at_start = self._fwd_hold_rises
                self._force_hold = False
                self._hold_forced_code = ''
                self._executor = bridge_executor
            if not self._chain_guarded(chain_ctx, _install_bridge,
                                       'the bridge REST for %s'
                                       % (ball_label(1),)):
                response.success = False
                response.message = ('columns chain: dropped -- the attempt '
                                    'ended before the bridge REST installed')
                return response

        def end_unless_dropped(code, msg):
            # A chain step a Stop / END already overtook ends nothing more
            # (the first END wins); an accept-path call always ends.
            if chain_ctx is None or self._still_current(chain_ctx):
                self._end_attempt(code, msg)

        # From HERE ON (C4): the bridge REST is a committed physical fact.
        # A refusal below ACCEPTS the goal and ends the attempt through
        # `_end_attempt`, never rejects it.
        #
        # `bb/reload` ONLY for an empty hand (2026-09-28 21:41 sitting, owner):
        # Ball Butler's RELOAD_CMD runs its ~1 s ball check, and a ball already
        # in hand needs none -- BB feeds as soon as its axes are in position.
        # The decision reads a FRESH heartbeat only; a stale or absent one is
        # not evidence of a ball, so it falls through to `bb/reload`.
        ball_ready = (self._bb_heartbeat_fresh() and self._bb_connected
                      and self._bb_ball_in_hand)
        if ball_ready:
            reload_sent = False
            ready_timeout_s = RELOAD_BB_READY_TIMEOUT_S
            head = ('reload: Ball Butler already holds a ball -- bb/reload '
                    'skipped (its ball check is for an empty hand)')
        else:
            if not self._reload_cli.wait_for_service(timeout_sec=_SERVICE_WAIT_S):
                msg = 'reload refused: bb/reload unavailable'
                end_unless_dropped('ABORTED_BB_RELOAD_UNAVAILABLE', msg)
                response.success = True
                response.message = (
                    msg + ' -- the bridge REST already streaming is the safe '
                    'rest tail')
                return response
            reload_resp = self._wait_future(
                _call_service(self._reload_cli, Trigger.Request()))
            if reload_resp is None:
                msg = ('reload refused: bb/reload did not answer in %.1f s'
                      % (_SERVICE_WAIT_S,))
                end_unless_dropped('ABORTED_BB_RELOAD_TIMEOUT', msg)
                response.success = True
                response.message = (
                    msg + ' -- the bridge REST already streaming is the safe '
                    'rest tail')
                return response
            if not bool(reload_resp.success):
                # INVARIANTS.md `REJECTED_BB(<message>)`: an external thrower's
                # OWN refusal surfaces verbatim, not laundered into a generic
                # abort — `reload_resp.message` is BB's own diagnostic sentence
                # (`teensy_bridge_node._svc_bb_reload`), unedited.
                end_code = 'REJECTED_BB(%s)' % (reload_resp.message,)
                end_unless_dropped(end_code, end_code)
                response.success = True
                response.message = (
                    end_code + ' -- the bridge REST already streaming is the '
                    'safe rest tail')
                return response
            reload_sent = True
            ready_timeout_s = RELOAD_BB_FETCH_TIMEOUT_S
            head = ('reload requested: Ball Butler reports %s -- bb/reload OK'
                    % ('an EMPTY hand' if self._bb_heartbeat_fresh()
                       else 'no fresh heartbeat'))

        # C1: do NOT ask bb/throw_at_target here — arm `await_bb_idle` and
        # let `_maybe_fire_reload_throw` (the tick) fire it once BB's own
        # heartbeat reports ready. `bridge`/`site` ride the ctx so
        # `_fire_reload_throw` can derive `delay_s` from the bridge's own
        # settle instant and the aim point from `site`, whenever it runs.
        # `reload_sent` makes the gate also require `bb_left_idle` (set by
        # `_on_bb_heartbeat`): after a `bb/reload` the IDLE that counts is
        # the one AFTER BB's own reload/check cycle, never the one before it.
        new_ctx = SimpleNamespace(
                kind=kind, phase='await_bb_idle', pattern=pattern,
                columns_pattern=columns_pattern,
                memory=memory, site=site, aim_site=aim_site, bridge=bridge,
                reload_sent=reload_sent, bb_left_idle=False,
                announced=False,
                # P3 two-feed chain: the columns plan ball A's reload hands
                # off to (`_install_announced_reload` arms the chain from
                # it), or None.
                then_columns=then_columns,
                # B2 (`kind='columns_1ball'`): `_install_announced_reload`'s
                # own branch needs this bridge REST's lift period again to
                # build `compile_reload_columns`'s throwaway lead-in pattern
                # (`OneBallPattern.floor_lift_s`) -- carried on every ctx
                # (harmless for every other kind, which never reads it)
                # rather than threaded through as a second parameter.
                lift_s=float(lift_s),
                deadline_mono=time.perf_counter() + ready_timeout_s)

        def _arm_ctx():
            self._reload_throw_inflight = False
            self._bb_throw_dispatched = False
            self._bb_throw_release_window = None
            self._reload_ctx = new_ctx
        if chain_ctx is None:
            with self._reload_lock:
                _arm_ctx()
        elif not self._chain_guarded(chain_ctx, _arm_ctx,
                                     'the Ball Butler wait for %s'
                                     % (ball_label(1),)):
            response.success = False
            response.message = ('columns chain: dropped -- the attempt ended '
                                'before the Ball Butler wait armed')
            return response
        response.success = True
        # The Holding start's own name, `kind='columns'` only (`_run_columns`'s
        # own `entry_tag` -- restated here rather than threaded through as a
        # parameter, since this response text has nothing else in common
        # with that method's).
        entry_tag = ('Holding start: %s held at %s, thrown cross-site at the '
                    'feed -- ' % (ball_label(0), site.name)
                    if kind == 'columns' else '')
        response.message = (
            '%s%s -- awaiting Ball Butler ready (IDLE, ball in hand, '
            'connected) within %.1f s'
            % (entry_tag, head, ready_timeout_s))
        self.get_logger().debug(response.message)
        offset = self._frame_offset_mm()
        response.start_line = (
            '%s started: %sBall Butler %s — waiting up to %.1f s for it to '
            'be ready, then catching its throw · memory %d rows%s'
            % (self._attempt_label or 'reload', entry_tag,
               'is fetching a ball' if reload_sent else 'already holds a ball',
               ready_timeout_s, len(memory),
               '' if offset is None
               else ' · mocap frame offset %.1f mm' % (offset,)))
        return response

    # ── human_catch (PWAY-11 P2): Catch a human Throw ───────────────────
    #
    # One Attempt = one `_reload_ctx` with ``kind == 'human_catch'`` (never
    # a Feed phase, so no Ball Butler reader acts on it; the reader table is
    # in the U5a handoff) carrying the `HumanCatchPolicy`. Its executors (the
    # opening REST, one CATCH per claimed Throw, the RETURNING REST) are
    # swapped in ONLY by `_hc_service` on the tick, under `_tick_lock` then
    # `_reload_lock`; `_on_human_throw` only feeds the policy. Every policy
    # call and ctx field is read and written under `_reload_lock`. The ctx is
    # released ONLY by `_hc_close` (I-PLAN-19), reached from: Stop
    # (`_stop_attempt`), `_end_attempt` (lane refusal), an unschedulable
    # return or a plan error (`_hc_end_in_lock`), an ending per-Throw / REST
    # code at retire (`_hc_on_retire`), or the goal's Throw count
    # (`_hc_service`). At a Tilt it may keep the ctx for a level REST.

    def _hc_accept_refusal(self) -> Optional[str]:
        """The accept refusal of a ``human_catch`` goal, or None: a FRESH
        `trajectory/status` saying TRAJECTORY (BUG-113's test) and the
        Platform levelled (the executor's own ``levelled`` row), both before
        anything moves."""
        status_fresh = (self._traj_status_mono > 0.0
                        and (self._obs_clock() - self._traj_status_mono)
                        < _TRAJ_STATUS_STALE_S)
        if not (status_fresh and self._traj_status.mode == 'TRAJECTORY'):
            return ('%s -- refused: the orchestrator is not in TRAJECTORY (no '
                    'fresh trajectory/status says so) and human_catch moves '
                    'the Platform to Catch; switch to TRAJECTORY (Activate), '
                    'then send the goal again; nothing moves'
                    % (ex.REJECTED_NOT_TRAJECTORY,))
        if not bool(getattr(self._traj_status, 'gravity_correction_loaded',
                            False)):
            return ('%s -- refused: the Platform is not levelled (no tilt map '
                    'applied) and human_catch Catches level; run level, then '
                    'send the goal again; nothing moves'
                    % (ex.REJECTED_NOT_LEVELLED,))
        return None

    def _hx_config(self, overrides=None) -> 'xc.ExchangeConfig':
        """The ``human_exchange`` goal's `exchange.ExchangeConfig` from the
        ``human_exchange_*`` parameters (raises ``ValueError`` on a bad value:
        the goal is refused before motion). ``overrides`` (``skills/nominate``
        only: ``joined``, ``joined_dwell_s``, ``joined_rest_tail_s``) replace
        a parameter for that nomination."""
        v = {name: self.get_parameter('human_exchange_' + name).value
             for name, _d in _HX_PARAMS}
        v.update(overrides or {})
        bounds = xc.ExchangeBounds(
            point_min_mm=float(v['point_min_mm']),
            point_max_mm=float(v['point_max_mm']),
            keepout_mm=float(v['keepout_mm']),
            point_z_min_mm=float(v['point_z_min_mm']),
            point_z_max_mm=float(v['point_z_max_mm']),
            apex_max_m=float(v['apex_max_m']))
        return xc.ExchangeConfig(
            point_xy_mm=(float(v['point_x_mm']), float(v['point_y_mm'])),
            point_z_mm=float(v['point_z_mm']), mean_n=int(v['mean_n']),
            apex_m=float(v['apex_m']), dwell_s=float(v['dwell_s']),
            release_lead_s=float(v['release_lead_s']),
            own_origin_margin_mm=float(v['own_origin_margin_mm']),
            own_floor_z_mm=float(v['own_floor_z_mm']),
            own_throw_window=bool(v['own_throw_window']),
            joined=bool(v['joined']),
            joined_dwell_s=float(v['joined_dwell_s']),
            joined_rest_tail_s=float(v['joined_rest_tail_s']), bounds=bounds,
            chained=bool(v['chained']),
            chain_delta_min_s=float(v['chain_delta_min_s']),
            chain_delta_max_s=float(v['chain_delta_max_s']),
            chain_splice_after_release_s=float(
                v['chain_splice_after_release_s']),
            chain_max_splice_to_catch_s=float(
                v['chain_max_splice_to_catch_s']),
            chain_min_plan_lead_s=float(v['chain_min_plan_lead_s']),
            release_lateral_mm=float(v['release_lateral_mm']),
            aim_lateral_mm=float(v['aim_lateral_mm']))

    def _hx_accept_refusal(self) -> Optional[str]:
        """The ``human_exchange`` goal's own accept refusals, or None:
        Level only in P4 (owner decision 5: a non-zero held Tilt or the
        adaptive Tilt is refused under this label), and a config the
        policy cannot take. Nothing moves either way."""
        tilt = float(self.get_parameter('human_catch_tilt_deg').value)
        adaptive = bool(self.get_parameter('human_catch_adaptive_tilt').value)
        if tilt != 0.0 or adaptive:
            return ('human_exchange refused: the Throw back is Level only in '
                    'P4 (human_catch_tilt_deg is %g, human_catch_adaptive_'
                    'tilt is %s); set human_catch_tilt_deg to 0 and '
                    'human_catch_adaptive_tilt to false, then send the goal '
                    'again; nothing moves'
                    % (tilt, 'true' if adaptive else 'false'))
        try:
            hx = self._hx_config()
        except (ValueError, TypeError) as exc:
            return ('human_exchange refused: a human_exchange_* parameter is '
                    'bad (%s); nothing moves' % (exc,))
        if hx.joined and not (sk_seg.REST_TAIL_MIN_S
                              <= hx.joined_rest_tail_s
                              <= sk_seg.REST_TAIL_MAX_S):
            # I-EXCH-2: every joined install would be refused by name
            # (CatchTerminal's range): refuse once, before motion
            return ('human_exchange refused: human_exchange_joined_rest_'
                    'tail_s is %g s, outside the per-request SETTLE tail '
                    'range %.2f-%.2f s; nothing moves'
                    % (hx.joined_rest_tail_s, sk_seg.REST_TAIL_MIN_S,
                       sk_seg.REST_TAIL_MAX_S))
        return None

    def _jx_goal_line(self, policy) -> str:
        """``HUMAN-EXCHANGE-JOINED`` at goal start (I-EXCH-2, joined mode
        on): the Dwell (= Catch-to-release), the SETTLE tail, the seed
        Partner point and the fallback rule."""
        x = policy.exchange
        pt = policy.partner.point_mm()
        w = policy.wait_xy_mm
        return ("HUMAN-EXCHANGE-JOINED mode on: each lob's Level Catch "
                'carries the Throw back as ONE Segment; Dwell (Catch-to-'
                'release) %.2f s, SETTLE tail %.2f s, rest at W (%.0f, %.0f) '
                'mm; Partner point seed (%.0f, %.0f, %.0f) mm, %.0f mm from '
                'W, frozen per lob at its claim; a missed Catch strokes '
                'empty; a refused joined plan falls back, for that lob, to '
                'the plain Catch then the stand-still Throw back'
                % (x.joined_dwell_s, x.joined_rest_tail_s, w[0], w[1], pt[0],
                   pt[1], pt[2], float(np.hypot(pt[0] - w[0],
                                                pt[1] - w[1]))))

    def _chain_goal_line(self, policy) -> str:
        """``HUMAN-EXCHANGE-CHAINED`` at goal start (I-EXCH-5, chained mode
        on): the lob C's Catch is planned while B's joined Segment still
        streams, the Delta band, the plan instant and its Splice rule, the
        lateral offsets, and what is declined by name."""
        x = policy.exchange
        return ("HUMAN-EXCHANGE-CHAINED mode on: the next lob's Level Catch "
                'is planned while the previous Ball is still in the Cup and '
                'spliced after its release (one writer; the earlier executor '
                'only observes its verdict); touch-down %.3f-%.3f s after '
                'that release; planned at the first poll %.3f s before that '
                'release (the plain Splice lands >= %.3f s after it, past the '
                "Hand's post-release transient, and at most %.3f s before the "
                'touch-down) while the lead is >= %.3f s; '
                'release lateral %+.0f mm, aim lateral %+.0f mm; the '
                "own-Throw window is off (identity alone); declined by name: "
                '%s (too early), %s (plan instant passed), %s (no CAUGHT '
                'evidence for the previous Ball); a chained plan the planner '
                'refuses moves nothing and the previous Segment finishes'
                % (float(x.chain_delta_min_s), float(x.chain_delta_max_s),
                   LEAD_S - float(x.chain_splice_after_release_s),
                   float(x.chain_splice_after_release_s),
                   float(x.chain_max_splice_to_catch_s),
                   float(x.chain_min_plan_lead_s),
                   float(x.release_lateral_mm), float(x.aim_lateral_mm),
                   xc.CHAIN_TOO_EARLY, xc.CHAIN_MISSED_INSTANT,
                   xc.CHAIN_NOT_OPEN))

    def _hx_goal_line(self, policy) -> str:
        """``HUMAN-EXCHANGE-GOAL``: the Throw back this goal starts with, in
        the style of ``HC-ATTITUDE``: the seed Partner point, its distance and
        bearing from the wait Site, the release Tilt (the Cup axis along the
        take-off velocity: the stand-still Throw strokes along it), the
        flight, the arrival speed, the Apex and the Catch-to-release time."""
        x = policy.exchange
        w = policy.wait_xy_mm
        rel = np.array([w[0], w[1], RELEASE_CUP_Z_MM], dtype=float)
        pt = policy.partner.point_mm()
        d = float(np.hypot(pt[0] - w[0], pt[1] - w[1]))
        try:
            flight = xc.flight_to_point_s(rel[2], pt[2], x.apex_m)
            v = sk_mag.takeoff_velocity(rel, pt, flight)
            tilt = math.degrees(math.atan2(float(np.hypot(v[0], v[1])),
                                           float(v[2])))
            arrival = xc.arrival_speed_mm_s(rel, pt, flight) / 1000.0
            figures = ('release Tilt %.1f deg, flight %.3f s, arrival %.2f '
                       'm/s' % (tilt, flight, arrival))
        except ValueError as exc:
            figures = 'no flight (%s)' % (exc,)
        c2r = xc.shortest_catch_to_release_s(
            max(xc.T_RELEASE_MIN_S, x.release_lead_s - LEAD_S), x.dwell_s)
        b = x.bounds
        return ('HUMAN-EXCHANGE-GOAL Throw back to the Partner point (%.0f, '
                '%.0f, %.0f) mm (seed; then the mean of the last %d lob '
                'origins at z %.0f), %.0f mm from the wait Site (%.0f, %.0f) '
                'at bearing %.0f deg: %s, Apex %.2f m above the Catch plane; '
                'Dwell %.2f s SEATED after a CAUGHT verdict, release %.2f s '
                'after the install, Catch-to-release about %.2f s; bounds '
                '%.0f-%.0f mm from W, z %.0f-%.0f mm, keep-out %.0f mm, Apex '
                'cap %.2f m; Level only'
                % (pt[0], pt[1], pt[2], x.mean_n, x.point_z_mm, d, w[0], w[1],
                   xc.bearing_deg(w, pt), figures, x.apex_m, x.dwell_s,
                   x.release_lead_s, c2r, b.point_min_mm, b.point_max_mm,
                   b.point_z_min_mm, b.point_z_max_mm, b.keepout_mm,
                   b.apex_max_m))

    def _hc_policy(self, n_throws: int, learn=None,
                   exchange=None) -> 'hcp.HumanCatchPolicy':
        """The Attempt's policy from the ``human_catch_*`` parameters (a bad
        value raises ``ValueError`` from the policy: the goal is refused).
        ``learn`` is `_hc_learn_open`'s state (its ``law`` goes in as the
        policy's ``landing_law``); None = no learned correction.
        ``exchange`` (``human_exchange``): `_hx_config`'s config, rule H on."""
        kw = {name: self.get_parameter('human_catch_' + name).value
              for name in _HC_PARAM_NAMES}
        kw['resend_max'] = int(kw['resend_max'])
        kw['mean_n'] = int(kw['mean_n'])
        kw['max_reaims_per_throw'] = int(kw['max_reaims_per_throw'])
        kw['adaptive_tilt'] = bool(kw['adaptive_tilt'])
        kw['axis_rest'] = bool(kw['axis_rest'])
        home = (float(self.get_parameter('human_catch_home_x_mm').value),
                float(self.get_parameter('human_catch_home_y_mm').value))
        kw['landing_law'] = None if learn is None else learn.law
        if exchange is not None:
            # only for human_exchange: a human_catch policy is built with
            # exactly the keywords it always was
            kw['exchange'] = exchange
        policy = hcp.HumanCatchPolicy(home_xy_mm=home, n_throws=int(n_throws),
                                      **kw)
        law = kw['landing_law']
        if law is not None and policy.landing_drag_k != 0.0:
            # audit 2026-12-07: the law's rows are errors against the Fit
            # WITHOUT the drag term, so an active law replaces it (the
            # policy's `learned_replaces_drag`), never stacks on it
            self.get_logger().warning(
                'HUMAN-CATCH-LAW human_catch_landing_drag_k=%g is set with '
                'the learned Landing correction on: the learned law REPLACES '
                'the drag term on every Throw claimed while the law is active '
                '(now %s); the drag term applies only while it is not'
                % (policy.landing_drag_k,
                   'active' if bool(getattr(law, 'active', False))
                   else 'inactive'))
        return policy

    def _hc_learn_open(self):
        """I-LEARN-3 at goal accept: the Attempt's learning state, or None
        when both ``human_catch_learned_landing`` and
        ``human_catch_learn_record`` are false. Loads the RUNTIME rows file
        ``temp/runtime/learn/<plant_id>/human_catch_v1.csv``, seeded from the
        tracked ``temp/learn/<plant_id>/human_catch_v1.csv`` like the Memory
        (`runtime_paths.live_human_catch_path`), fits the law when learning
        is on, and logs ONE ``HUMAN-CATCH-LAW`` line (rows, and whether the
        correction is active: at least ``min_throws`` learned Throws).
        Learning on: a bad limit or an unreadable file raises ``ValueError``
        (the goal is refused before anything moves). Record only: the same
        failure is one WARN and the goal runs without recording (recording
        is passive and must never stop a Sitting)."""
        learning = bool(self.get_parameter(
            'human_catch_learned_landing').value)
        recording = bool(self.get_parameter('human_catch_learn_record').value)
        if not (learning or recording):
            return None
        try:
            cfg = hcl.LawConfig(**{
                name: (int if name == 'min_throws' else float)(
                    self.get_parameter('human_catch_learn_' + name).value)
                for name in _HC_LEARN_NAMES})
            path, tracked, seeding = rtp.live_human_catch_path(
                _REPO_ROOT, str(self.get_parameter('plant_id').value))
            self._note_seeding(seeding)
            mem = hcl.HumanCatchMemory(path)
            # the fit is inside the try: ANY exception from opening or
            # fitting the rows (an OverflowError from a hostile row, audit
            # 2026-12-07) is refused by name, never the action server's
            # generic failure
            law = hcl.HumanCatchLaw.fit(mem.rows, cfg) if learning else None
        except Exception as exc:    # noqa: BLE001 -- refused by name below
            why = (exc if isinstance(exc, (OSError, csv.Error, ValueError,
                                           TypeError))
                   else '%s: %s' % (type(exc).__name__, exc))
            if learning:
                raise ValueError('human_catch learned Landing file: %s'
                                 % (why,))
            self.get_logger().warning(
                'HUMAN-CATCH-LAW record-only: not recording this Attempt '
                '(%s); the aim is the Fit as always' % (why,))
            return None
        mode = 'learning' if learning else 'record-only'
        if not recording:
            mode = 'frozen'
        if law is not None:
            line = law.summary(path, mem.n_dropped) + (
                ' correction=%s record=%s' % (
                    'active' if law.active else
                    'inactive (%d of min %d Throws)' % (
                        law.n_throws, max(1, cfg.min_throws)),
                    'on' if recording else 'off (the law stays as loaded)'))
        else:
            line = ('HUMAN-CATCH-LAW record-only rows=%d dropped=%d '
                    'correction=off (human_catch_learned_landing false: the '
                    'aim is the Fit) record=on file=%s'
                    % (len(mem), mem.n_dropped, path))
        self.get_logger().info(line)
        return SimpleNamespace(
            learning=learning, recording=recording, mode=mode, cfg=cfg,
            path=path, tracked=tracked, memory=mem, law=law,
            recorder=hcl.ThrowRecorder())

    def _hc_learn_submit(self, fn, *args) -> None:
        """Run ``fn(*args)`` on the one learning worker thread (created on
        first use). Never on the tick: the rows file's write and the refit
        must not delay a plan or an emit."""
        if self._hc_learn_pool is None:
            self._hc_learn_pool = concurrent.futures.ThreadPoolExecutor(
                max_workers=1, thread_name_prefix='hc_learn')
        self._hc_learn_pool.submit(fn, *args)

    def _on_human_truth(self, msg) -> None:
        """`human_throw_truth` (I-LEARN-3 Unit 2): one human Throw's true
        crossing. While a ``human_catch`` Attempt records, its revisions kept
        by `_on_human_throw` become rows (schedule frame, the SAME transform
        as the Landing) with the aim the Catch held, and the worker appends
        them and refits (`_hc_learn_write`). A gated truth (no x, y) gives
        one line and no rows. Nothing here touches an executor or an aim."""
        with self._reload_lock:
            ctx = self._reload_ctx
            if ctx is None or getattr(ctx, 'kind', '') != 'human_catch':
                return
            learn = getattr(ctx, 'learn', None)
        key = (int(msg.track_id), int(msg.flight_seq))
        if learn is None or not learn.recording:
            return
        x, y = float(msg.crossing.x), float(msg.crossing.y)
        reason = str(msg.reason)
        usable = math.isfinite(x) and math.isfinite(y)
        if usable:
            pos, _v = self._world_to_schedule(
                (x, y, float(msg.crossing.z)), (0.0, 0.0, 0.0))
            truth_xy = (float(pos[0]), float(pos[1]))
        with self._reload_lock:
            if self._reload_ctx is not ctx or key not in learn.recorder:
                return          # a flight this Attempt never saw
            if not usable:
                learn.recorder.forget(key)
                line = hcl.format_truth_line(key, reason=reason,
                                             mode=learn.mode)
            else:
                latest = getattr(ctx, 'latest', None)
                end = learn.recorder.end_of(key)
                if latest is not None and ctx.key == key:
                    aim = tuple(latest.landing_mm[:2])
                    corr = ctx.policy.corrections.get(key)
                    outcome = 'CATCHING'
                elif end is not None:
                    aim, corr, outcome = end.aim_xy, end.corr, end.outcome
                else:
                    aim, corr, outcome = None, None, 'UNCLAIMED'
                t_abs = (float(msg.crossing_time.sec)
                         + float(msg.crossing_time.nanosec) * 1e-9)
                extrap_ms = float(msg.extrap_s) * 1000.0
                rows = learn.recorder.rows(key, truth_xy, t_abs, extrap_ms,
                                           outcome)
                line = None
        if line is not None:
            self.get_logger().info(line)
            return
        self._hc_learn_submit(self._hc_learn_write, ctx, learn, key, rows,
                              dict(truth_xy=truth_xy, extrap_ms=extrap_ms,
                                   reason=reason, aim_xy=aim, corr=corr))

    def _hc_learn_write(self, ctx, learn, key, rows, info) -> None:
        """The worker's half (`_hc_learn_submit`): append ``rows`` to the
        runtime rows file (re-seeded first if it vanished), then, learning
        on, refit the law on every row and swap it into the live policy for
        the NEXT Throw (`HumanCatchPolicy.set_landing_law`: a Throw already
        claimed keeps its own law). One ``HUMAN-CATCH-TRUTH`` line. A write
        failure is one WARN and the Sitting carries on with the law
        unchanged; nothing raised here reaches anything else."""
        try:
            try:
                rtp.ensure_seeded(learn.path, learn.tracked, memory=True)
                n = learn.memory.append(rows) if rows else 0
            except Exception as exc:  # noqa: BLE001 - a lost row never stops a Sitting
                self.get_logger().warning(
                    'HUMAN-CATCH-ROWS-NOT-WRITTEN id %d seq %d: %d rows to %s '
                    'lost (%s: %s); the Sitting carries on and the law is '
                    'unchanged' % (key[0], key[1], len(rows), learn.path,
                                   type(exc).__name__, exc))
                self.get_logger().info(hcl.format_truth_line(
                    key, rows_new=0, rows_total=len(learn.memory),
                    law=learn.law, mode=learn.mode + ' write-failed', **info))
                return
            if learn.learning and n:
                law = hcl.HumanCatchLaw.fit(learn.memory.rows, learn.cfg)
                with self._reload_lock:
                    learn.law = law
                    if self._reload_ctx is ctx:
                        ctx.policy.set_landing_law(law)
            self.get_logger().info(hcl.format_truth_line(
                key, rows_new=n, rows_total=len(learn.memory), law=learn.law,
                mode=learn.mode, **info))
        except Exception as exc:  # noqa: BLE001 - the worker must never die silently
            self.get_logger().error(
                'HUMAN-CATCH-LEARN-ERROR id %d seq %d: %s: %s'
                % (key[0], key[1], type(exc).__name__, exc))

    def _build_hc_executor(self, sched, policy) -> SkillExecutor:
        """An executor for one ``human_catch`` Schedule (a REST or the
        per-Throw CATCH): the reload executor's kwargs, the event as its
        tracker, no Learner and no experience sink (rule G), the policy's
        re-aim authority (D5, lateral only) and re-send cap (D6)."""
        return SkillExecutor(
            sched, self._installer, tracker=self._human_tracker,
            **self._bump_kwargs(),
            **self._online_kwargs(),
            catch_aim_source=self._catch_aim_source(),
            planner_mode=self._planner_mode(),
            carry_zvd=self._carry_zvd(),
            # the re-aim count rule (IDEA-16): the executor's own CAP-SPENT
            # decline is the exact enforcement, the policy's COUNT line the
            # visible one
            resend_max_per_catch=min(int(policy.resend_max),
                                     int(policy.max_reaims_per_throw)),
            learner=None, on_experience=None,
            lateral_authority_m=float(policy.reaim_authority_mm) / 1000.0,
            catch_outward_authority_m=None, catch_inward_authority_m=None,
            observer=self._ball_evidence, observations=self._observations,
            dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
            seat_window=self._seat_window,
            contact_probe=self._contact_time,
            catch_time_offset_s=self._catch_time_offset_s)

    @staticmethod
    def _hc_rest_schedule(xy, period_s: float, now: float, rest_tilt=None,
                          level_target: bool = False,
                          frame_at_site: bool = False):
        """A one-REST Schedule to the wait Site ``xy`` (level, hand home, no
        Ball) with the reload bridge's t0 idiom (`_start_reload`): its
        dispatch lands one tick after ``now``. ``rest_tilt`` (FEAT-74 P3, the
        policy's held Tilt as (rx, ry) rad, ``None`` = level, today's REST bit
        for bit) is the attitude the REST ENDS at; a non-level one stretches
        the period to at least ``PRETILT_S`` (the Feed's flown pre-tilt).
        ``level_target`` (I-PLAN-19's closing REST, and since 2026-12-11 the
        RETURN REST of a Level goal, I-LEVEL-7): the REST ends at an
        EXPLICIT level attitude (0, 0), over at least ``PRETILT_S``: the
        smooth slew the nomination's closing level REST is planned with
        (`nominate.walk_held_tilt_chain` step 3), on the wire as
        ``rest_tilt_set`` True with zeros, so it carries no Banking. ``frame_at_site`` (I-LEVEL-4,
        the opening, return and re-seat RESTs): the REST is levelled at the
        wait Site it ends at, not at its seed. Raises ``ValueError``."""
        site = Site('W', np.array([float(xy[0]), float(xy[1]),
                                   CATCH_CUP_Z_MM]))
        if rest_tilt is not None and float(np.hypot(*rest_tilt)) > 0.0:
            period_s = max(float(period_s), PRETILT_S)
        else:
            rest_tilt = None
        if level_target:
            period_s = max(float(period_s), PRETILT_S)
        probe = compile_reload_wait(site, period_s, now, holds_ball=False,
                                    rest_tilt=rest_tilt,
                                    level_target=level_target,
                                    frame_at_site=frame_at_site)
        deficit = now - probe.skills[0].dispatch_s()
        t0 = (now + max(deficit, 0.0) + (1.0 / _TICK_HZ)
              + _DISPATCH_LOOKAHEAD_S)
        return compile_reload_wait(site, period_s, t0, holds_ball=False,
                                   rest_tilt=rest_tilt,
                                   level_target=level_target,
                                   frame_at_site=frame_at_site)

    def _run_human_catch(self, n_throws: int, config=None,
                         label: str = 'human_catch') -> SimpleNamespace:
        """The ``human_catch`` branch of :meth:`_start_pattern`: the policy
        from the parameters, the reload's no-motion refusals (opening-REST
        sizing, frame check, `_prelevel`), then the opening REST to the wait
        Site and the Attempt's ctx. Nothing is dispatched after that REST
        until an event passes the policy."""
        try:
            learn = self._hc_learn_open()
            # human_catch calls `_hc_policy(n, learn)` exactly as before
            policy = (self._hc_policy(n_throws, learn,
                                      exchange=self._hx_config())
                      if label == 'human_exchange'
                      else self._hc_policy(n_throws, learn))
        except (ValueError, TypeError) as exc:
            msg = '%s refused: %s' % (label, exc)
            self.get_logger().debug(msg)
            return SimpleNamespace(success=False, message=msg)
        lift_s, lift_err = self._opening_rest_period()
        if lift_err:
            return SimpleNamespace(success=False,
                                   message='human_catch refused: %s' % lift_err)
        frame_err = self._frame_check_error()
        if frame_err:
            return SimpleNamespace(success=False,
                                   message='human_catch refused: %s' % frame_err)
        prelevel_err = self._prelevel()
        if prelevel_err:
            return SimpleNamespace(
                success=False, message='human_catch refused: %s' % prelevel_err)
        now = self.get_clock().now().nanoseconds / 1e9
        xy = policy.wait_xy_mm.copy()
        if config is not None:
            # the wait Site is the nomination's: ONE builder (I-ADMIT-2)
            try:
                pat = nom.build_pattern(config, n_throws)
            except ValueError as exc:
                return SimpleNamespace(
                    success=False, message='human_catch refused: %s' % (exc,))
            if not np.allclose(pat.sites[0].cup_mm[:2], xy, atol=1e-9):
                return SimpleNamespace(
                    success=False,
                    message='human_catch refused: the wait Site of the '
                            'nomination %s differs from the policy\'s %s'
                            % (tuple(pat.sites[0].cup_mm[:2]), tuple(xy)))
            if (tuple(pat.tilt) != tuple(policy.held_tilt_rad())
                    or float(pat.banking_scale) != policy.banking_scale):
                # a parameter changed between the nomination and here
                return SimpleNamespace(
                    success=False,
                    message='human_catch refused: the nominated Tilt / '
                            'Banking scale %s / %g differs from the '
                            'policy\'s %s / %g (a human_catch_* parameter '
                            'changed while the goal was accepted); send the '
                            'goal again'
                            % (tuple(pat.tilt), pat.banking_scale,
                               tuple(policy.held_tilt_rad()),
                               policy.banking_scale))
        try:
            sched = self._hc_rest_schedule(
                xy, float(lift_s), now,
                rest_tilt=policy.held_tilt_rad() if policy.tilted else None,
                frame_at_site=True)
        except ValueError as exc:
            return SimpleNamespace(
                success=False,
                message='human_catch opening REST refused: %s' % (exc,))
        executor = self._build_hc_executor(sched, policy)
        ctx = SimpleNamespace(
            kind='human_catch', phase='human_catch', announced=True,
            deadline_mono=math.inf, policy=policy, executor=executor,
            rest_until_s=float(sched.skills[0].t_abs_s), key=None,
            latest=None, plan_due=None, return_due=False,
            # 2026-12-06: a TILT_PIN refusal at a held Tilt asks for ONE
            # in-place re-seat REST, due once the refused lob has landed
            # (`reseat_after_s`); `reseat` marks the RETURNING REST as it.
            reseat_after_s=None, reseat=False, lob_land_max_s=-math.inf,
            return_xy=None, return_retry=None,
            bb_ignored_logged=False, hold_since_s=None, hold_log_s=None,
            plan_error=None,
            # I-PLAN-19 (FEAT-74 P4): the last accepted install's terminal
            # (`_hc_note_terminal`) and the pending level-on-exit
            # (`_hc_close`); both stay None while the policy's Tilt is 0.
            terminal=None, closing=None,
            # I-LEARN-3: the learned correction's file, law and row recorder
            # (`_hc_learn_open`); None = neither learning nor recording.
            learn=learn,
            # PWAY-11 P4: the goal's label; the Throw back in flight
            # (`_hx_install`: its release, record end and the miss samples)
            # and whether this Catch's Ball got its Throw-back try.
            label=label, hx=None, hx_try=True, hx_caught=False,
            hx_record_end_s=-math.inf)
        with self._correlation_lock:
            self._correlation.pop(0, None)
            self._correlation.pop(1, None)
        # The lane baseline for the WHOLE Attempt: never reset at a per-Throw
        # swap, or a lane refusal between Throws would be hidden.
        self._sched_refused_at_start = self._sched_refused
        self._fwd_hold_rises_at_start = self._fwd_hold_rises
        self._force_hold = False
        self._hold_forced_code = ''
        self._executor = executor
        with self._reload_lock:
            self._reload_throw_inflight = False
            self._bb_throw_dispatched = False
            self._bb_throw_release_window = None
            self._reload_ctx = ctx
        self.get_logger().info('HC-ATTITUDE %s goal: %s'
                               % (label, policy.attitude_text()))
        if policy.exchange is not None:
            self.get_logger().info(self._hx_goal_line(policy))
            if policy.joined_mode:
                self.get_logger().info(self._jx_goal_line(policy))
            if policy.chained_mode:
                self._goal_hx.policy = policy
                self.get_logger().info(self._chain_goal_line(policy))
        return SimpleNamespace(
            success=True,
            message=('%s started: waiting at (%.0f, %.0f) mm for a '
                     'human Throw · %s' % (label, xy[0], xy[1],
                                           ('up to %d Throws' % n_throws)
                                           if n_throws else 'until Stop')))

    def _human_tracker(self, ball_id) -> Optional[Landing]:
        """The per-Throw executor's tracker: the latest revision of the
        CLAIMED event key, already in the schedule frame, or None. Called
        from `executor.tick` under `_tick_lock` (then `_reload_lock` here:
        the established order). The identity is the event key, never /balls."""
        with self._reload_lock:
            ctx = self._reload_ctx
            if (ctx is None or getattr(ctx, 'kind', '') != 'human_catch'
                    or ctx.latest is None):
                return None
            evt = ctx.latest
        return Landing(pos_mm=np.array(evt.landing_mm, dtype=float),
                       vel_mm_s=np.array(evt.landing_vel_mm_s, dtype=float),
                       t_land_abs_s=float(evt.landing_time_s), from_fit=True)

    def _on_human_throw(self, msg) -> None:
        """`human_throws` (PWAY-11 P1): one Tracker event into the policy of
        a live ``human_catch`` Attempt; ignored otherwise. The Landing goes
        through the SAME world -> schedule transform as /balls and Ball
        Butler's announcement; ``fit_age_s`` is used as published. A PLAN is
        only RECORDED here (``ctx.plan_due``): the tick compiles and swaps it
        in (`_hc_service`), the one writer of this Attempt's executors."""
        with self._reload_lock:
            ctx = self._reload_ctx
            if ctx is None or getattr(ctx, 'kind', '') != 'human_catch':
                return
        pos, vel = self._world_to_schedule(
            (msg.landing_position.x, msg.landing_position.y,
             msg.landing_position.z),
            (msg.landing_velocity.x, msg.landing_velocity.y,
             msg.landing_velocity.z))
        evt = hcp.HumanThrowEvt(
            track_id=int(msg.track_id), flight_seq=int(msg.flight_seq),
            revision=int(msg.revision),
            landing_mm=tuple(float(v) for v in pos),
            landing_vel_mm_s=tuple(float(v) for v in vel),
            landing_time_s=(float(msg.landing_time.sec)
                            + float(msg.landing_time.nanosec) * 1e-9),
            fit_age_s=float(msg.fit_age_s), final=bool(msg.final),
            span_s=float(msg.span_s),
            t_last_s=(float(msg.header.stamp.sec)
                      + float(msg.header.stamp.nanosec) * 1e-9
                      - float(msg.fit_age_s)),
            flight_start_s=_stamp_or_nan(msg.flight_start))
        now = self.get_clock().now().nanoseconds / 1e9
        edge_line = None
        with self._reload_lock:
            if (self._reload_ctx is not ctx or self._ended_code_for_swap()
                    or getattr(ctx, 'closing', None) is not None):
                return
            if evt.key == ctx.key:
                ctx.last_fit = evt      # the lob summary line's final Fit
            self._hc_note_lob_landing(ctx, evt.landing_time_s)
            learn = getattr(ctx, 'learn', None)
            if (learn is not None and learn.recording
                    and not ctx.policy.is_own_throw(evt.key)):
                learn.recorder.revision(evt)    # raw Fit, for the rows
            if (ctx.latest is not None and evt.key == ctx.key
                    and evt.revision > ctx.latest.revision):
                # the live CATCH re-aims on it, through the SAME edge-aim
                # rule as its first plan (the policy's `edge_aim`), unless
                # the re-aim rule declines the ask before the solve (lead
                # under `reaim_min_lead_s` or the Throw's re-aim spent): the
                # Catch then keeps the aim it holds, as after a refused
                # install; the revision still counts as the latest Fit.
                installed, _solved = self._hc_reaim_counts(ctx.executor)
                reason, edge_line = ctx.policy.reaim_declined(
                    evt, now, installed, ctx.latest)
                if reason is None:
                    ctx.latest, edge_line = ctx.policy.reaim_target(evt, now)
            d = ctx.policy.on_event(evt, now)
            if d.kind == hcp.PLAN:
                ctx.plan_due = d
            if d.reason == hcp.OWN_THROW and learn is not None:
                # I-EXCH-1 / I-LEARN-3: the robot's own Throw back is never a
                # human Throw: no row is ever written for its key (the
                # revision above was not kept; a key first marked by THIS
                # event is dropped here, before any truth can arrive).
                learn.recorder.forget(evt.key)
            if d.reason == hcp.OWN_THROW and d.log:
                # I-HX-OWN-1: which rule declined the own Ball (the first
                # decline of its key only), for the result line
                rule = ctx.policy.own_rule(evt.key)
                if 'OWN-THROW-BACKSTOP' in d.log:
                    rule = 'OWN-THROW-BACKSTOP'
                self._goal_hx.own[rule or 'unknown'] += 1
        if edge_line:
            self.get_logger().info(edge_line)
        if d.log:
            self.get_logger().info(d.log)

    @staticmethod
    def _hc_note_lob_landing(ctx, landing_time_s) -> None:
        """A human lob was seen landing at ``landing_time_s`` (caller holds
        `_reload_lock`): keep the latest landing of the Attempt
        (``lob_land_max_s``) and push a pending re-seat to at least that
        landing plus `_HC_RESEAT_AFTER_LAND_S`, whatever the lob's outcome
        (claimed, refused, declined). The Platform never moves under a Ball
        still arriving (audit 2026-12-07). A non-finite time is ignored."""
        land = float(landing_time_s)
        if not math.isfinite(land):
            return
        ctx.lob_land_max_s = max(getattr(ctx, 'lob_land_max_s', -math.inf),
                                 land)
        if getattr(ctx, 'reseat_after_s', None) is not None:
            ctx.reseat_after_s = max(ctx.reseat_after_s,
                                     land + _HC_RESEAT_AFTER_LAND_S)

    @staticmethod
    def _hc_reaim_counts(executor) -> Tuple[int, int]:
        """``(installed, solved)`` re-aims of a per-Throw CATCH executor: its
        install results after the first (the plan), accepted and all."""
        up = getattr(executor, 'upgrade_rows', None) or set()
        rs = [r for i, r in enumerate(
            list(getattr(executor, 'results', None) or [])) if i not in up][1:]
        return sum(1 for r in rs if bool(r[2].accepted)), len(rs)

    def _hc_lob_line(self, ctx, executor, outcome: str,
                     aim_evt=None) -> Optional[str]:
        """The ``HUMAN-CATCH-LOB`` summary of the claimed Throw (caller holds
        `_reload_lock`; ``aim_evt`` the last admitted aim). None
        when there is no claimed decision. Values the node has: no Tracker
        field is added."""
        d = getattr(ctx, 'decision', None)
        if d is None:
            return None
        last = getattr(ctx, 'last_fit', None)
        plan_fit = d.plan_fit_mm
        err = None
        if last is not None and plan_fit is not None:
            err = float(np.linalg.norm(
                np.asarray(last.landing_mm[:2], dtype=float)
                - np.asarray(plan_fit[:2], dtype=float)))
        aim = aim_evt if aim_evt is not None else d.evt
        installed, solved = self._hc_reaim_counts(executor)
        asked = solved + int(ctx.policy.reaims_declined.get(d.key, 0))
        return hcp.format_lob_line(
            d.key, outcome,
            lead_first_s=ctx.policy.lead_at_first_event(d.key),
            lead_plan_s=getattr(ctx, 'plan_lead_s', None),
            fit_err_plan_mm=err,
            aim_xy=None if aim is None else aim.landing_mm[:2],
            reaims_installed=installed, reaims_asked=asked,
            arrival_deg=(None if last is None else
                         hcp.arrival_deg_from_vel(last.landing_vel_mm_s)),
            landing_xy=None if last is None else last.landing_mm[:2],
            cup_tilt_deg=hcp.tilt_deg_of(getattr(ctx, 'cup_tilt', None)),
            cup_res_deg=(None if last is None
                         or getattr(ctx, 'cup_tilt', None) is None
                         else hcp.cup_residual_deg(ctx.cup_tilt,
                                                   last.landing_vel_mm_s)))

    def _hc_plan(self, ctx, d, now: float, plain: bool = False) -> List[str]:
        """Compile and swap in the per-Throw CATCH for PLAN decision ``d``
        (caller holds `_tick_lock` and `_reload_lock`). A window too short to
        compile moves nothing and continues (WINDOW_TOO_SHORT). Returns the
        lines to log.

        I-EXCH-4 (``human_exchange_joined`` on, and not ``plain``): the lob's
        plain Catch below is compiled and swapped in EXACTLY as in
        stand-still mode -- same plan lead, nothing in front of it. The
        joined Throw is only frozen here (`_jx_prepare`, no solve): its
        claim-time reasons fall back at once (the lob stays plain, then the
        flown MAGAZINE Throw back); otherwise it waits in ``ctx.jx_upgrade``
        and `_jx_upgrade_service` splices it onto the STREAMING plain Catch
        once that install was accepted. ``plain`` (or ``ctx.jx_plain_key ==
        d.key``): a lob the joined path already handed back."""
        evt = d.evt
        lead = float(evt.landing_time_s) - now
        pre: List[str] = []
        plain = plain or getattr(ctx, 'jx_plain_key', None) == d.key
        ctx.jx_upgrade = None
        upgrade = None
        if (ctx.policy.joined_mode and not plain
                and ctx.policy.phase == hcp.CATCHING):
            upgrade, pre = self._jx_prepare(ctx, d, now, lead)
        # a lob the joined path already counted (its joined CATCH was
        # swapped in, then refused with nothing moved) is not counted again
        counted = getattr(ctx, 'jx_counted_key', None) == d.key
        try:
            sched = compile_human_catch(evt.landing_mm, evt.landing_vel_mm_s,
                                        evt.landing_time_s, now,
                                        _DISPATCH_LOOKAHEAD_S,
                                        fixed_tilt=(
                                            ctx.policy.held_tilt_rad()
                                            if ctx.policy.tilted else None),
                                        banking_scale=(
                                            ctx.policy.banking_scale),
                                        # I-LEVEL-6: inert while Level
                                        axis_rest=ctx.policy.axis_rest,
                                        # 3B2H chained: the window opens
                                        # after the previous Ball's release
                                        # (None on every other PLAN: today)
                                        catch_open_abs_s=getattr(
                                            d, 'window_open_abs_s', None))
            executor = self._build_hc_executor(sched, ctx.policy)
            # the lob's own key for the executor's log lines (its one-skill
            # Schedule has ball_id 0 and skill index 0 for every lob)
            executor.lob_label = 'id %d seq %d' % (d.key[0], d.key[1])
            if getattr(d, 'chained', False):
                # I-EXCH-5: keeps B's still-pending release for the stops
                executor.installer = self._chained_installer
        except ValueError as exc:
            ctx.policy.on_executor_done(ex.WINDOW_TOO_SHORT, moved=False)
            if counted:
                self._goal_human_refused += 1
            # I-EXCH-5: a chained C refused at compile gives B back JOINED
            unwound = self._jx_chain_unwind(ctx, d, ex.WINDOW_TOO_SHORT)
            if unwound:
                pre = pre + [unwound]
            return pre + ['HUMAN-CATCH-REFUSED %s id %d seq %d: dist %.0f mm lead '
                    '%.3f s -- nothing moved (%s)'
                    % (ex.WINDOW_TOO_SHORT, d.key[0], d.key[1], d.dist_mm,
                       lead, exc),
                    hcp.format_lob_line(
                        d.key, 'REFUSED_%s' % ex.WINDOW_TOO_SHORT,
                        lead_first_s=ctx.policy.lead_at_first_event(d.key),
                        lead_plan_s=lead, aim_xy=evt.landing_mm[:2],
                        arrival_deg=hcp.arrival_deg_from_vel(
                            evt.landing_vel_mm_s),
                        landing_xy=evt.landing_mm[:2])]
        except Exception as exc:  # noqa: BLE001 -- the claim must not leak
            # The policy already claimed this event (phase CATCHING): release
            # it through its done path with a code OUTSIDE the allowlist, so
            # rule E ends the Attempt (a defect, unlike a window too short, is
            # not retried on the next Throw). The caller ends it.
            ctx.policy.on_executor_done(HC_PLAN_ERROR, moved=False)
            text = '%s: %s' % (type(exc).__name__, exc)
            self.get_logger().error(
                'HUMAN-CATCH-PLAN-ERROR id %d seq %d: %s'
                % (d.key[0], d.key[1], text))
            ctx.plan_error = text
            return []
        ctx.executor = executor
        ctx.key = d.key
        ctx.latest = evt
        ctx.last_fit = None
        ctx.plan_lead_s = lead
        # IDEA-34: the commanded Cup attitude at the Catch knot (the held
        # Tilt, or the level touch-down pin), for the LOB line
        sk0 = sched.skills[0]
        ctx.cup_tilt = (sk0.fixed_tilt if sk0.fixed_tilt is not None
                        else sk0.receive_tilt)
        ctx.decision = d
        self._executor = executor
        # I-EXCH-4: queued only behind a plain Catch actually swapped in
        ctx.jx_upgrade = upgrade
        if not counted:
            self._goal_human_claimed += 1
        return pre + ['HUMAN-CATCH-PLANNED id %d seq %d rev %d: lead %.3f s, '
                      '%.0f mm from the wait Site'
                      % (d.key[0], d.key[1], evt.revision, lead, d.dist_mm)]

    # ── human_exchange joined mode (I-EXCH-2, owner 2026-12-12) ──────────
    #
    # With ``human_exchange_joined`` on, a claimed lob's Level Catch carries
    # the Throw back as ONE Segment (STEADY window + per-request SETTLE tail,
    # the Columns fold): released ``joined_dwell_s`` after touch-down from
    # the caught xy to the Partner point frozen at the claim, at rest at W at
    # the end. Order per lob (I-EXCH-4, 2026-12-13): `_hc_plan` swaps in
    # the PLAIN Catch exactly as stand-still mode does, and `_jx_prepare`
    # freezes the joined Throw (claim-time reasons) -> the executor installs
    # the plain Catch at the plan lead -> `_jx_upgrade_service` splices the
    # joined Segment onto it with ONE solve that is its own verdict
    # (``require_margin``; THE verdict `exchange.joined_refusals`), the
    # install announcing the carried release (`_maybe_announce`) ->
    # `_jx_on_retire` (the per-lob result) -> `_hc_service`'s JOINED branch
    # at the record end (WAITING, or the RETURN REST). Any refusal leaves
    # the streaming plain Catch untouched: the lob takes the flown path, the
    # stand-still MAGAZINE Throw back on a CAUGHT verdict.
    #
    # Why not check first and install after (the flow flown 2026-12-13):
    # the check and the install were two solves ~0.1-0.15 s apart, and the
    # Catch from rest has a lead cliff at ~0.50 s, so 8 lobs checked OK at
    # lead ~0.61 and were refused at the install (Hand acc 4810 > 4500
    # rev/s^2, Leg acc up to 6070 > 5200 mm/s^2), then the plain fallback
    # was planned below the cliff and refused too: nothing moved on any lob.

    def _jx_prepare(self, ctx, d, now: float, lead: float):
        """``(upgrade, lines)``: freeze this lob's joined Throw
        (`HumanCatchPolicy.begin_joined`, no solve). ``upgrade`` is the
        pending joined upgrade `_hc_plan` queues behind the plain Catch, or
        None when a claim-time reason already handed the lob back
        (``lines`` carry that ``HUMAN-EXCHANGE-JOINED-REFUSED`` line)."""
        pol = ctx.policy
        j = pol.begin_joined(d.evt)
        if not j.ok:
            self._goal_hx.joined_fallbacks.update(c for c, _t in j.refusals)
            return None, [j.log]
        return SimpleNamespace(d=d, cj=j, lead_claim=lead), []

    def _jx_upgrade_service(self):
        """I-EXCH-4: the pending joined upgrade of the live executor's lob,
        run by `_on_tick` under `_tick_lock` right after the executor's tick
        and NOT under `_reload_lock` (the install blocks on the planner
        service, as `_hx_install` does). Waits until the plain Catch's own
        install was ACCEPTED (it streams), then asks the executor ONCE
        (`SkillExecutor.upgrade_live_catch`): a splice of the joined Segment
        onto the streaming Catch whose own plan is THE admissibility verdict
        (``require_margin``: margin >= 0 of the plan that installs; one solve
        at one instant, never a check at one lead and an install at
        another -- the 2026-12-13 Sitting's 8 refused lobs). Then, under the
        lock, `HumanCatchPolicy.joined_checked` folds the result in through
        `exchange.joined_refusals`: accepted -> JOINED (the Throw back rides
        the Segment); anything else -> the lob stays on the streaming plain
        Catch, untouched, and takes the stand-still MAGAZINE Throw back on a
        CAUGHT verdict, with one ``HUMAN-EXCHANGE-JOINED-REFUSED`` line naming
        the code, the binding quantity, and the lead at the check and at the
        install. Returns None or an end for `_hc_finish`."""
        executor = self._executor
        with self._reload_lock:
            ctx = self._reload_ctx
            ju = (None if ctx is None or getattr(ctx, 'kind', '') !=
                  'human_catch' else getattr(ctx, 'jx_upgrade', None))
            if ju is None:
                return None
            if (executor is None or ctx.executor is not executor
                    or getattr(ctx, 'closing', None) is not None
                    or ctx.policy.phase != hcp.CATCHING
                    or ctx.policy.claimed_key != ju.d.key
                    or executor.attempt_ended):
                # the plain Catch was refused (its own lines say so), or the
                # goal moved on: nothing to upgrade
                ctx.jx_upgrade = None
                return None
            if getattr(executor, '_committed_catch', None) is None:
                return None          # the plain install has not run yet
            ctx.jx_upgrade = None
        d = ju.d
        t_ask = self._now_s()
        try:
            up = executor.upgrade_live_catch(
                t_ask, ju.cj.point_throw,
                min_lead_s=float(ctx.policy.reaim_min_lead_s))
        except Exception as exc:  # noqa: BLE001 -- nothing was installed
            # (the executor raises only before its installer call or after
            # a refusal): the lob stays on its plain Catch
            self.get_logger().error(
                'HUMAN-EXCHANGE-JOINED-ERROR id %d seq %d: %s: %s in the '
                'joined upgrade; the plain Catch streams on'
                % (d.key[0], d.key[1], type(exc).__name__, exc))
            up = ex.CatchUpgrade(False, 'UPGRADE_ERROR', '%s: %s' % (
                type(exc).__name__, exc), math.nan, math.nan)
        t_rep = self._now_s()
        lines: List[str] = []
        end = None
        t_land = float(d.evt.landing_time_s)
        leads = ('; one solve: lead %.3f s at the check (the ask), %.3f s at '
                 'the install (the reply)'
                 % (float(up.lead_s) if math.isfinite(up.lead_s)
                    else t_land - t_ask, t_land - t_rep))
        with self._reload_lock:
            pol = ctx.policy
            moved_on = (self._reload_ctx is not ctx
                        or self._executor is not executor
                        or getattr(ctx, 'closing', None) is not None
                        or pol.phase != hcp.CATCHING
                        or pol.claimed_key != d.key)
            if moved_on:
                lines.append('HUMAN-EXCHANGE-JOINED id %d seq %d: the goal '
                             'moved on during the upgrade (a Stop or an '
                             'end); %s' % (d.key[0], d.key[1], (
                                 'the stop path owns the streaming joined '
                                 'Segment' if up.accepted
                                 else 'nothing changed')))
            elif not up.accepted:
                check = SimpleNamespace(planned=up.code == ex.MARGIN,
                                        margin=float(up.margin),
                                        code=str(up.code),
                                        message=str(up.message))
                res = pol.joined_checked(d.key, check)
                self._goal_hx.joined_fallbacks.update(
                    c for c, _t in res.refusals)
                binding = _binding_of(up.message)
                lines.append(res.log + leads + (
                    '; %s' % binding if binding else '')
                    + '; the plain Catch streams on unchanged')
            else:
                try:
                    end = self._jx_installed(ctx, executor, ju, up, t_ask,
                                             t_rep, leads, lines)
                except Exception as exc:  # noqa: BLE001 -- fail closed
                    # the joined Segment IS streaming: never leave the goal
                    # half-booked in JOINED; end the Attempt through the
                    # executor (the tick's ended-attempt path holds its
                    # pending release and stops), never plan on top of it
                    text = '%s: %s' % (type(exc).__name__, exc)
                    self.get_logger().error(
                        'HUMAN-EXCHANGE-JOINED-ERROR id %d seq %d: %s after '
                        'the upgrade installed; ending the Attempt'
                        % (ju.d.key[0], ju.d.key[1], text))
                    executor.attempt_ended = True
                    executor.end_code = HC_PLAN_ERROR
                    executor.end_message = text
                    ctx.plan_error = text
                    end = None
        for line in lines:
            self.get_logger().info(line)
        return end

    def _jx_installed(self, ctx, executor, ju, up, t_ask: float,
                      t_rep: float, leads: str, lines: list):
        """The joined upgrade was ACCEPTED (caller holds `_reload_lock`; the
        joined Segment streams): THE I-EXCH-2 verdict on that one plan, then
        the joined bookkeeping. A verdict that refuses an installed plan (a
        NaN margin: an emitter that did not honour ``require_margin``) ends
        the Attempt through the executor (fail closed: its pending release
        is held by the tick's ended-attempt path). Returns None."""
        d = ju.d
        pol = ctx.policy
        res = pol.joined_checked(d.key, SimpleNamespace(
            planned=True, margin=float(up.margin), code='OK',
            message=str(up.message)))
        if not res.ok:
            self.get_logger().error(
                'HUMAN-EXCHANGE-JOINED-ERROR id %d seq %d: the joined upgrade '
                'installed but its verdict refused it (%s); ending the '
                'Attempt' % (d.key[0], d.key[1], res.log))
            executor.attempt_ended = True
            executor.end_code = HC_PLAN_ERROR
            executor.end_message = 'joined upgrade verdict: %s' % (res.log,)
            ctx.plan_error = executor.end_message
            return None
        evt = d.evt
        pt = res.point_throw
        sk0 = executor.schedule.skills[0]
        ctx.cup_tilt = sk0.receive_tilt
        ctx.jx_counted_key = d.key
        # the OWN_THROW backstop opens at the commit (I-HX-OWN-1's identity
        # rule already declines a flight that began at the Cup)
        pol.joined_installed(t_rep)
        rel = np.asarray(up.terminal.then_throw.site_mm, dtype=float)
        tail = float(pt.rest_tail_s if pt.rest_tail_s is not None
                     else sk_seg.REST_TAIL_S)
        t_rel = float(pt.t_release_abs_s)
        old = getattr(ctx, 'hx', None)
        if old is not None and not old.scored:
            if pol.chained_mode:
                # 3B2H chained: the previous Ball is still in the air toward
                # the person; it is scored on its own clock (`_hx_poll_miss`)
                ctx.hx_prev = list(getattr(ctx, 'hx_prev', ()) or ()) + [old]
            else:
                self._goal_hx.misses.append(None)
        # the miss at the Partner point is measured exactly as the MAGAZINE
        # Throw back's (`_hx_collect` / `_hx_poll_miss`)
        ctx.hx = SimpleNamespace(
            throw=SimpleNamespace(point_mm=np.asarray(pt.target_mm,
                                                      dtype=float),
                                  release_site_mm=rel,
                                  flight_s=float(pt.flight_s),
                                  rest_site_mm=np.asarray(
                                      pt.rest_site_mm, dtype=float)),
            t_install=t_rep, t_rel=t_rel, t_end=t_rel + tail,
            t_score=t_rel + float(pt.flight_s) + _HX_MISS_TAIL_S,
            samples={},
            preexisting=frozenset(int(b.id) for b in self._raw_balls),
            scored=False, joined=True, retired=None,
            margin=float(up.margin))
        p3 = ctx.hx.throw.point_mm
        # J+ (2026-12-13): the stand as measured, the capped aim
        stand = getattr(ju.cj, 'point_mm', None) or tuple(p3)
        splice_k = (-1 if up.result is None
                    else int(getattr(up.result, 'splice_k', -1)))
        lines.append(
            'HUMAN-EXCHANGE-JOINED-PLANNED id %d seq %d rev %d: lead %.3f '
            's, release at (%.0f, %.0f) mm; Throw back toward the '
            'Partner point (%.0f, %.0f, %.0f) mm, aim (%.0f, %.0f, %.0f) '
            'mm, %.0f mm short of the Partner point, %.0f mm from the '
            'release xy, release '
            'Tilt %.1f deg, Dwell (Catch-to-release) %.2f s, tail %.2f s, '
            'margin %.3f; release at t=%.3f, at rest at W (%.0f, %.0f) mm '
            'at t=%.3f; upgrade of the streaming plain Catch spliced at '
            'knot %d%s'
            % (d.key[0], d.key[1], evt.revision,
               float(evt.landing_time_s) - t_rep, rel[0], rel[1],
               stand[0], stand[1], stand[2], p3[0], p3[1], p3[2],
               float(getattr(ju.cj, 'short_mm', 0.0) or 0.0),
               float(np.hypot(p3[0] - rel[0], p3[1] - rel[1])),
               self._hx_release_tilt_deg(rel, p3, pt.flight_s),
               t_rel - float(evt.landing_time_s), tail,
               float(up.margin), t_rel, pt.rest_site_mm[0],
               pt.rest_site_mm[1], t_rel + tail, splice_k, leads))
        return None

    # ── 3B2H chained exchange: the executor hand-off (I-EXCH-5, unit 2) ──
    #
    # With `human_exchange_chained` on, the next lob C is claimed at ITS plan
    # instant while the streaming Ball B's joined executor still owes B's
    # Catch verdict (B's release + 0.15 s). `_jx_chain_service` (inside
    # `_hc_service`, both locks held) polls the held lob with B's EARLY
    # evidence; on the chained PLAN, `_jx_set_aside` makes B's executor a
    # verdict-only observer (its installer replaced by a `_SetAsideInstaller`,
    # its tracker frozen) BEFORE `_hc_plan` swaps C's executor in: exactly
    # one executor can write Knots. `_jx_aside_service` ticks the observer
    # for its evidence only, propagates an Attempt-ending code to the live
    # writer and books B once at its retire (`_jx_aside_retire`). With the
    # switch off none of this runs (`_jx_aside` stays None).

    def _jx_early_caught(self, executor, now: float) -> Optional[bool]:
        """B's CAUGHT evidence at ``now`` for the chained claim (I-CATCH-10,
        BUG-205): the raw SEATED count of B's OWN pending human Catch window
        so far, ``[t_open, min(t_close, now - MISSED_CATCH_DECIDE_LAG_S)]``,
        through the node's real cup history (`_seat_window`). True on any
        SEATED sample (a raw SEATED sample vetoes B's miss, so B's verdict
        can no longer be MISSED); False on none; None when the history does
        not cover the span (blind) or the window is not open yet. Once B's
        window has resolved, the executor's own count: ``human_caught``."""
        pend = None
        for p in (getattr(executor, '_pending_catches', None) or ()):
            if getattr(p, 'is_human', False):
                pend = p
                break
        if pend is None:
            if int(getattr(executor, 'human_caught', 0) or 0) > 0:
                return True
            if int(getattr(executor, 'missed_human_catches', 0) or 0) > 0:
                return False
            return None
        t0 = float(pend.t_open_s)
        t1 = min(float(pend.t_close_s),
                 float(now) - ex.MISSED_CATCH_DECIDE_LAG_S)
        if not t1 > t0:
            return None
        window = self._seat_window(t0, t1)
        if window is None:
            return None
        return int(window.n_seated) > 0

    def _jx_chain_service(self, ctx, pol, now: float, obs, lines: list):
        """I-EXCH-5, chained mode, phase JOINED with B's joined executor
        still LIVE (caller `_hc_service`, both locks held): poll the held lob
        at its plan instant with B's early evidence; on the chained PLAN set
        B's executor aside and swap C's in (`_hc_plan`). Returns None when
        this tick is not its business (the caller goes on exactly as today),
        else ``('handled', end)``."""
        b = self._executor
        hx = getattr(ctx, 'hx', None)
        if not (pol.chained_mode and pol.phase == hcp.JOINED
                and pol.pending is not None and b is not None
                and ctx.executor is b and self._jx_aside is None
                and not b.attempt_ended
                and getattr(ctx, 'jx_upgrade', None) is None
                and getattr(ctx, 'closing', None) is None
                and hx is not None and getattr(hx, 'joined', False)
                and getattr(hx, 'retired', None) is None):
            return None
        if (self._ended_code_for_swap() or obs.machine_fault
                or obs.guard_latched or obs.hand_lane_refused
                or not obs.in_trajectory_mode):
            # B's own tick ends the Attempt on this tick: claim nothing
            return ('handled', None)
        ctx.jx_chain_cj = pol.current_joined
        d = pol.poll(now, prev_caught=self._jx_early_caught(b, now))
        if d is not None and d.log:
            lines.append(d.log)
        if d is None or d.kind != hcp.PLAN:
            return ('handled', None)
        self._jx_set_aside(ctx, b, now)
        lines.append('HUMAN-EXCHANGE-CHAIN-HANDOFF: the executor of %s is set '
                     'aside (it observes its Catch verdict only and cannot '
                     'install); the executor of id %d seq %d becomes the '
                     'single writer' % (self._jx_aside.label, d.key[0],
                                        d.key[1]))
        lines.extend(self._hc_plan(ctx, d, now))
        if ctx.plan_error:
            return ('handled', self._hc_end_in_lock(ctx, lines, HC_PLAN_ERROR,
                                                    now=now))
        return ('handled', None)

    def _jx_set_aside(self, ctx, executor, now: float) -> None:
        """Make B's joined executor a verdict-only observer (I-EXCH-5; caller
        holds both locks, B is `self._executor` and `ctx.executor`): its
        installer becomes a `_SetAsideInstaller` (the one-writer enforcement:
        nothing it does can reach the wire), its tracker is frozen to B's own
        last aim (the ctx's `latest` becomes C's), and B's per-lob state is
        snapshotted for its one booking at its retire. Then neither
        `self._executor` nor `ctx.executor` names it."""
        label = getattr(executor, 'lob_label', '') or 'the streaming Ball'
        guard = _SetAsideInstaller(label, self.get_logger().error)
        executor.installer = guard
        latest = ctx.latest
        landing = (None if latest is None else Landing(
            pos_mm=np.array(latest.landing_mm, dtype=float),
            vel_mm_s=np.array(latest.landing_vel_mm_s, dtype=float),
            t_land_abs_s=float(latest.landing_time_s), from_fit=True))
        executor.tracker = lambda _ball_id, _l=landing: _l
        # the bump route is a SECOND writer (`bumper` sends KIND_BUMP straight
        # to `trajectory/install_segment`, not through `installer`): a
        # set-aside executor holds no writer at all (I-EXCH-5)
        executor.bumper = None
        executor.catch_bump_enabled = False
        lob = SimpleNamespace(
            policy=ctx.policy, decision=getattr(ctx, 'decision', None),
            latest=latest, last_fit=getattr(ctx, 'last_fit', None),
            plan_lead_s=getattr(ctx, 'plan_lead_s', None),
            cup_tilt=getattr(ctx, 'cup_tilt', None), hx=ctx.hx,
            learn=getattr(ctx, 'learn', None))
        self._jx_aside = SimpleNamespace(
            executor=executor, guard=guard, ctx=ctx, lob=lob, label=label,
            since_s=float(now), propagated=False)
        ctx.executor = None
        self._executor = None

    def _chained_installer(self, kind, terminal, t_abs_s, *,
                           ball_id) -> InstallResult:
        """A chained Catch's installer (I-EXCH-5): `_installer`, then keep
        the streaming Ball B's release as the stop paths' pending event while
        it is still ahead. Every splice by the chained writer lands after B's
        release (the claim's instant + LEAD_S), so B's release is still on
        the wire, but an accepted plain Catch reports "no future event" and
        `_installer` would clear it: a Stop in that gap would then not hold
        B's release. The earlier event is pending, a later one (C's carried
        release) is kept in `_pending_event_next_mono` for after it."""
        with self._pending_lock:
            prev = float(self._pending_event_mono)
        res = self._installer(kind, terminal, t_abs_s, ball_id=ball_id)
        if res.accepted and prev > time.perf_counter():
            with self._pending_lock:
                new = float(self._pending_event_mono)
                self._pending_event_mono = prev
                self._pending_event_next_mono = new if new > prev else 0.0
        return res

    def _jx_chain_unwind(self, ctx, d, code: str) -> Optional[str]:
        """C's chained plan moved nothing (``code``: its compile or its plain
        install refused; the policy is in WAITING): give B back its JOINED
        phase (`HumanCatchPolicy.chain_unwind`) so B's joined Segment streams
        on untouched to its rest tail and today's JOINED branch books B once
        at its record end. Returns the named line, or None (not chained)."""
        cj = getattr(ctx, 'jx_chain_cj', None)
        pol = ctx.policy
        if (not getattr(d, 'chained', False) or cj is None
                or pol.phase != hcp.WAITING):
            return None
        ctx.jx_chain_cj = None
        pol.chain_unwind(cj)
        aside = self._jx_aside
        if aside is not None and aside.ctx is ctx:
            ctx.hx = aside.lob.hx
        hx = getattr(ctx, 'hx', None)
        t_rel = float(cj.point_throw.t_release_abs_s)
        self._goal_hx.chain_refused[str(code)] += 1
        return ('HUMAN-EXCHANGE-CHAIN-REFUSED id %d seq %d: %s, nothing moved '
                '(lead %.3f s at the plan, touch-down %.3f s after the release '
                'at t=%.3f); the streaming joined Segment continues untouched '
                'to rest at W at t=%.3f'
                % (d.key[0], d.key[1], code, float(d.lead_s),
                   float(d.evt.landing_time_s) - t_rel, t_rel,
                   math.nan if hx is None else float(hx.t_end)))

    def _jx_aside_service(self, now: float):
        """Tick the set-aside executor (I-EXCH-5; `_on_tick`, under
        `_tick_lock`, before the live executor's tick) for its Catch
        evidence only: its lines, notices and reports as the live
        executor's; an Attempt-ending code is propagated once to the live
        writer (`_jx_aside_propagate`); at ``done`` B is booked once
        (`_jx_aside_retire`). Returns None or an end for `_hc_finish`."""
        aside = self._jx_aside
        if aside is None:
            return None
        b = aside.executor
        for line in b.tick(now):
            if _tick_line_is_evidence(line):
                self.get_logger().info(line)
            else:
                self.get_logger().debug(line)
        self._drain_notices(b)
        self._drain_reports(b)
        end = None
        if b.attempt_ended and not aside.propagated:
            aside.propagated = True
            code = str(b.end_code or '')
            if (code and code not in hcp.CONTINUE_CODES
                    and code not in hcp.CAUGHT_CODES):
                end = self._jx_aside_propagate(aside, code, now)
        if b.done:
            end2 = self._jx_aside_retire(aside)
            if end is None:
                end = end2
        return end

    def _jx_aside_propagate(self, aside, code: str, now: float):
        """The set-aside executor ended with ``code`` outside the allowlist
        (a Fault, a mode change, a refused lane, no release): it never ends
        the Attempt itself. The live writer is ended with the same code
        (the `_jx_upgrade_service` precedent: the tick's ended-attempt path
        then stops and holds), or, with no live writer, the Attempt ends
        here (`_hc_end_in_lock`, a refused lane arming the forced hold as
        `_on_tick` does)."""
        b = aside.executor
        msg = ('the set-aside executor of %s ended %s: %s'
               % (aside.label, code, getattr(b, 'end_message', '')))
        self.get_logger().error('HUMAN-EXCHANGE-CHAIN-END %s' % (msg,))
        with self._reload_lock:
            live = self._executor
            if live is not None:
                if not live.attempt_ended:
                    live.attempt_ended = True
                    live.end_code = code
                    live.end_message = msg
                return None
            ctx = self._reload_ctx
            if ctx is None or ctx is not aside.ctx:
                return None
            if code == ex.LANE_REFUSED and not self._hold_forced_code:
                self._hold_forced_code = ex.LANE_REFUSED
                with self._pending_lock:
                    self._force_hold = True
            return self._hc_end_in_lock(ctx, [], code, 'human_catch: %s'
                                        % (msg,), now=now)

    def _jx_aside_retire(self, aside):
        """The set-aside executor is done: B is booked ONCE. Goal totals as
        `_on_tick`'s done block books a live executor's; while its Attempt is
        still live, `_jx_on_retire` on B's snapshot (its per-lob result, the
        Throw's `hx.retired`); the Attempt gone (ended, cancelled): the
        executor's own end line, as when an Attempt ends with B live. The
        aside is released here on every path. Returns None or an end."""
        b = aside.executor
        try:
            return self._jx_aside_retire_booked(aside, b)
        finally:
            # cleared LAST: `_attempt_running` / `_maybe_signal_goal_done`
            # read it from other threads and must not see the aside gone
            # before B's totals are in the goal's result
            self._jx_aside = None

    def _jx_aside_retire_booked(self, aside, b):
        self._goal_feed_missed += int(getattr(b, 'missed_feed_catches', 0)
                                      or 0)
        self._goal_missed_catches += int(getattr(b, 'missed_catch_drops', 0)
                                         or 0)
        self._goal_human_caught += int(getattr(b, 'human_caught', 0) or 0)
        self._goal_human_missed += int(getattr(b, 'missed_human_catches', 0)
                                       or 0)
        if aside.guard.calls:
            self.get_logger().error(
                'HUMAN-EXCHANGE-CHAIN: the set-aside executor of %s asked to '
                'install %d time(s); every one was refused %s'
                % (aside.label, len(aside.guard.calls), SET_ASIDE))
        lines: List[str] = []
        booked = False
        with self._reload_lock:
            ctx = self._reload_ctx
            code = str(b.end_code or '')
            code_ = code or 'COMPLETED'
            if (ctx is not None and ctx is aside.ctx
                    and getattr(ctx, 'closing', None) is None
                    and (code_ in hcp.CONTINUE_CODES
                         or code_ in hcp.CAUGHT_CODES)):
                keep = self._goal_end_code
                self._jx_on_retire(aside.lob, ctx.policy, b, code, lines)
                self._goal_end_code = keep
                booked = True
        for line in lines:
            self.get_logger().info(line)
        if not booked:
            self._log_attempt_end(b)
        return None

    # ── human_exchange (PWAY-11 P4, I-EXCH-1): the Throw back ────────────
    #
    # The same Attempt as `human_catch` (one ctx, kind 'human_catch', label
    # 'human_exchange') with rule H on in its policy. After a CAUGHT verdict
    # and `dwell_s` of debounced SEATED in HOLDING, `_hc_service` freezes the
    # Partner point (`begin_throw`) and `_hx_install` installs ONE stand-still
    # MAGAZINE Segment from the Catch rest: the PRE carries the Ball to W and
    # tilts, the Hand alone strokes, the Segment ends at rest at W. It is NOT
    # an executor (the `magazine` Pattern's precedent): while it streams the
    # policy is THROWING, no executor is live, and `_hc_service`'s BUG-197
    # machine check watches the machine every tick. Its record end hands
    # over to WAITING directly when it ended at rest, Level, at W with the
    # Hand at REST (`_hx_ready_at_w`, owner 2026-12-12), else to the existing
    # RETURN REST and then WAITING. Nothing splices onto it
    # (MAGAZINE_NEEDS_REST): it starts from the CATCH's ended record, and the
    # next CATCH or the RETURN REST waits for its own end.

    def _hx_on_catch_done(self, ctx, pol, out, caught: bool, final_aim,
                          lines) -> None:
        """Rule H's half of a per-Throw CATCH's retire (caller holds
        `_reload_lock`): the lob's origin line, and for a Catch that goes to
        HOLDING the Ball's one Throw-back try and the CATCH record's end
        (touch-down + REST_TAIL_S, its last aim's Landing), which the Throw
        must not splice onto."""
        line = pol.origin_line()
        if line:
            lines.append(line)
        if out.next != hcp.TO_HOLDING:
            return
        ctx.hx_try = False
        ctx.hx_caught = bool(caught)
        aim = final_aim if final_aim is not None else getattr(
            getattr(ctx, 'decision', None), 'evt', None)
        land = (float(aim.landing_time_s) if aim is not None
                else math.inf)       # no known touch-down: never thrown
        ctx.hx_record_end_s = (land + sk_seg.REST_TAIL_S
                               if math.isfinite(land) else math.inf)

    @staticmethod
    def _hx_stand_hint(thr, pol) -> str:
        """The operator instruction for a bounds refusal: how far to move so
        the Partner point (the mean of the lob origins) falls inside."""
        b = pol.exchange.bounds
        w = pol.wait_xy_mm
        d = float(np.hypot(thr.point_mm[0] - w[0], thr.point_mm[1] - w[1]))
        if thr.code == xc.POINT_TOO_FAR:
            return ('; stand about %.0f mm closer to the robot (lobs from '
                    'within %.0f mm of the wait Site are thrown back)'
                    % (math.ceil(d - b.point_max_mm), b.point_max_mm))
        if thr.code == xc.POINT_TOO_NEAR:
            return ('; stand about %.0f mm farther from the robot'
                    % (math.ceil(b.point_min_mm - d),))
        if thr.code == xc.POINT_Z:
            return ('; throw from between z %.0f and %.0f mm'
                    % (b.point_z_min_mm, b.point_z_max_mm))
        if thr.code == xc.POINT_KEEPOUT:
            return '; stand farther out from the Cup box'
        return ''

    @staticmethod
    def _hx_release_tilt_deg(release_site_mm, point_mm, flight_s) -> float:
        """The stand-still Throw's release Tilt: the Cup axis lies along the
        take-off velocity (the Hand strokes along it)."""
        v = sk_mag.takeoff_velocity(release_site_mm, point_mm, flight_s)
        return math.degrees(math.atan2(float(np.hypot(v[0], v[1])),
                                       float(v[2])))

    def _hx_install(self, ctx, thr, now: float, lines: list):
        """Install the Throw back ``thr`` (`begin_throw`'s, phase THROWING).
        Caller holds `_tick_lock` and NOT `_reload_lock`: the install blocks
        on the service, and `_human_tracker` / `_on_human_throw` take that
        lock. The launch ladder first (`precondition_refusals(launch=True)`,
        every row: SEATED, mocap, Robot frame, levelled, Hand fresh), then
        `_installer(MAGAZINE)`, the same path the `magazine` Pattern installs
        through (release lead, `_pending_event_mono` for the stop paths).

        Accepted: the actual release (the wire's, else the planned one), the
        record end and the OWN_THROW window (`throw_installed`); returns
        None. Refused: `throw_refused` decides (design 3.5): a hold code keeps
        the Ball (HOLDING; rule F then returns), any other code ends the
        Attempt with the Ball held at rest (the `_hc_end_in_lock` end). A Stop
        that released the ctx while the install was in flight: an accepted
        Throw's release is held (``('hold', 'STOPPED')``).

        An outcome in :data:`_HX_UNKNOWN_INSTALL_CODES` arms the requested
        release (``perf0 + release_lead_s`` on the wire clock, no earlier than
        the real one) as `_pending_event_mono` before the end is decided, so
        the end (`_hc_finish`, or ``('hold', 'STOPPED')`` after a Stop) holds
        it if it is still ahead.  With the default lead (1.25 s) under the
        2.0 s service wait a SERVICE_TIMEOUT arrives after the requested
        release, so the hold is a no-op there; it binds for a lead over the
        wait or an exception raised before the wait ran out."""
        perf0 = time.perf_counter()
        res = None
        code = why = ''
        preexisting = frozenset()
        codes = precondition_refusals(self._observations(now), launch=True)
        if codes:
            code = str(codes[0])
            why = 'the launch ladder refused: %s' % (', '.join(codes),)
        else:
            try:
                term = thr.terminal(now)
                preexisting = frozenset(int(b.id) for b in self._raw_balls)
                res = self._installer(MAGAZINE, term, now, ball_id=0)
            except Exception as exc:  # noqa: BLE001 -- the phase must resolve
                code = HX_INSTALL_ERROR
                why = '%s: %s' % (type(exc).__name__, exc)
                self.get_logger().error('HUMAN-EXCHANGE-INSTALL-ERROR %s'
                                        % (why,))
            else:
                if not res.accepted:
                    code, why = str(res.code), str(res.message)
        accepted = res is not None and bool(res.accepted)
        unknown = not accepted and code in _HX_UNKNOWN_INSTALL_CODES
        if unknown:
            rel_mono = perf0 + float(thr.release_lead_s)
            with self._pending_lock:
                self._pending_event_mono = max(self._pending_event_mono,
                                               rel_mono)
            lines.append('HUMAN-EXCHANGE-THROW install outcome unknown (%s): '
                         'the requested release (%+.3f s from now) is armed '
                         'as the pending event, so the end holds it if it '
                         'is still ahead' % (code, rel_mono - time.perf_counter()))
        with self._reload_lock:
            if self._reload_ctx is not ctx or ctx.policy.phase != hcp.THROWING:
                if accepted or unknown:
                    lines.append('HUMAN-EXCHANGE-THROW %s after the goal '
                                 'ended (a Stop during the install): its '
                                 'release is held'
                                 % ('accepted' if accepted else
                                    'unanswered (%s)' % code))
                    return ('hold', 'STOPPED')
                return None
            pol = ctx.policy
            if accepted:
                t_rel = now + float(thr.release_lead_s)
                mono = float(res.event_t_s)
                if mono > 0.0:
                    # BOTH clocks read together, after the install returned
                    # (the `magazine` Pattern's mapping): `now` is the tick's
                    # start, before the blocking install, and mapping with it
                    # put the release, the record end, the miss window and
                    # the OWN_THROW window ~50 ms early (Sitting 2026-12-12)
                    cand = self._now_s() + (mono - time.perf_counter())
                    if abs(cand - t_rel) < 0.5:
                        t_rel = cand
                post = float(res.duration_s) - (float(res.event_t_s)
                                                - float(res.t0_s))
                if not (float(res.duration_s) > 0.0 and math.isfinite(post)
                        and post >= 0.0):
                    post = _HX_END_FALLBACK_S
                pol.throw_installed(now, t_rel)
                old = getattr(ctx, 'hx', None)
                if old is not None and not old.scored:
                    if pol.chained_mode:
                        # B's Throw back is still in the air: scored on its
                        # own clock (`_hx_poll_miss`), as `_jx_installed`
                        ctx.hx_prev = (list(getattr(ctx, 'hx_prev', ()) or ())
                                       + [old])
                    else:
                        self._goal_hx.misses.append(None)
                ctx.hx = SimpleNamespace(
                    throw=thr, t_install=now, t_rel=t_rel, t_end=t_rel + post,
                    t_score=t_rel + float(thr.flight_s) + _HX_MISS_TAIL_S,
                    samples={}, preexisting=preexisting, scored=False)
                self._goal_hx.thrown += 1
                if thr.requested_mm is not None:
                    self._goal_hx.clamped += 1      # FEAT-83
                pt = thr.point_mm
                lines.append(
                    'HUMAN-EXCHANGE-THROW installed: Partner point (%.0f, '
                    '%.0f, %.0f) mm, release Tilt %.1f deg, release at '
                    't=%.3f (%.2f s after the install), record ends at rest '
                    'at (%.0f, %.0f) mm at t=%.3f'
                    % (pt[0], pt[1], pt[2], self._hx_release_tilt_deg(
                        thr.release_site_mm, pt, thr.flight_s),
                       t_rel, t_rel - now, thr.rest_site_mm[0],
                       thr.rest_site_mm[1], t_rel + post))
                return None
            out = pol.throw_refused(code)
            self._goal_hx.not_thrown[code] += 1
            if out.next == hcp.TO_HOLD:
                lines.append('%s: %s' % (out.log, why))
                return None
            end_lines = list(lines) + ['%s (%s)' % (out.log, why)]
            del lines[:]
            return self._hc_end_in_lock(
                ctx, end_lines, code,
                'human_exchange: the Throw back was refused (%s: %s) -- the '
                'Ball is held at rest; nothing more is sent' % (code, why),
                now=now)

    def _hx_ready_at_w(self, hx, pol):
        """``(ready, why_not)``: may the goal skip the RETURN REST after this
        Throw back (owner, 2026-12-12)? Ready when the MAGAZINE's record ended
        at rest at the wait Site (its rest Site is W; the shape ends Level,
        rest-terminal, `magazine_throw` POST) and the Hand is MEASURED at
        REST (`_HX_READY_HAND_TOL_REV`). `throw_done` adds the goal's half:
        Level (`level_return`) and W not about to move.

        Why nothing else is needed (the control-cycle walk, logbook
        2026-12-12-exchange-ready-gap-and-release-clock): in WAITING no
        executor is live and the emitter holds the record's last knot,
        exactly as after a RETURN REST; the next CATCH installs FRESH from
        that terminal rest (the record ended `_HX_END_MARGIN_S` before,
        `install_is_fresh`), so nothing splices onto the MAGAZINE
        (MAGAZINE_NEEDS_REST never arises); a Level CATCH looks its frame up
        live and slews the few-mrad difference between the MAGAZINE's frame
        and W's inside its own gated window (I-LEVEL-3: only a HELD Catch
        inherits its seed's frame, and this goal is Level only); and the lane
        resume bound `FLOOR_LIFT_S` protects is a Hand away from REST, which
        is exactly what this refuses."""
        w = pol.wait_xy_mm
        r = hx.throw.rest_site_mm
        if float(np.hypot(r[0] - w[0], r[1] - w[1])) > 1e-6:
            return False, 'the record rests at (%.0f, %.0f) mm, not at W' % (
                r[0], r[1])
        rev = self._live_hand_rev()
        if rev is None:
            return False, 'the Hand telemetry is stale'
        if abs(rev - REST_HAND_REV) > _HX_READY_HAND_TOL_REV:
            return False, ('the Hand is at %.3f rev, %.3f from REST'
                           % (rev, rev - REST_HAND_REV))
        return True, ''

    def _hx_collect(self, msg) -> None:
        """`/balls` samples of the thrown-back Ball for its miss (ids that
        existed at the install are not it), between 0.2 s before the release
        and the scoring instant. World frame, as published. Lock-free no-op
        unless a Throw back is in the air (`/balls` arrives at the mocap
        rate)."""
        ctx = self._reload_ctx
        if (getattr(getattr(ctx, 'hx', None), 'scored', True)
                and not getattr(ctx, 'hx_prev', None)):
            return
        with self._reload_lock:
            ctx = self._reload_ctx
            hxs = [h for h in ([getattr(ctx, 'hx', None)]
                               + list(getattr(ctx, 'hx_prev', None) or ()))
                   if h is not None and not h.scored] if ctx is not None else []
            for hx in hxs:
                self._hx_collect_into(hx, msg)

    @staticmethod
    def _hx_collect_into(hx, msg) -> None:
        """`_hx_collect`'s per-Throw-back body (caller holds the lock)."""
        for b in msg.balls:
            bid = int(b.id)
            if bid in hx.preexisting:
                continue
            t = (float(b.header.stamp.sec)
                 + float(b.header.stamp.nanosec) * 1e-9)
            if t < hx.t_rel - 0.2 or t > hx.t_score:
                continue
            hx.samples.setdefault(bid, []).append(
                (t, float(b.position.x), float(b.position.y),
                 float(b.position.z)))

    def _hx_poll_miss(self, now: float) -> Optional[str]:
        """Score the Throw back once its Ball is past the Partner point
        (``HUMAN-EXCHANGE-MISS``), at most once per Throw; None otherwise.
        Logged only: nothing trains on it and no drop is ever booked."""
        with self._reload_lock:
            ctx = self._reload_ctx
            hx = (getattr(ctx, 'hx', None) if ctx is not None
                  and getattr(ctx, 'kind', '') == 'human_catch' else None)
            prev = (getattr(ctx, 'hx_prev', None) if hx is not None
                    else None)
            if prev:
                # 3B2H chained: a previous Throw back still to be scored
                # (one per call; the live one waits a tick)
                due = [h for h in prev if not h.scored and now >= h.t_score]
                ctx.hx_prev = [h for h in prev if not h.scored]
                if due:
                    hx = due[0]
            if hx is None or hx.scored or now < hx.t_score:
                return None
            hx.scored = True
            samples = {k: list(v) for k, v in hx.samples.items()}
            own = ctx.policy.own_track_ids(getattr(hx, 't_install', hx.t_rel))
        text, miss = self._hx_miss(hx, samples, own)
        with self._reload_lock:
            self._goal_hx.misses.append(miss)
        return text

    def _hx_miss(self, hx, samples, own_ids=()):
        """``(text, (dx, dy) | None)``: the measured crossing at the Partner
        point's z (`magazine_target.fit_descending_crossing`, the `magazine`
        Pattern's scoring) against the frozen point, in the schedule frame
        (the SAME transform as every human Landing). The track scored is
        `exchange.pick_flight_track`'s: the one rule H declined as this
        Throw's own Ball (``own_ids``), else a plausible free flight, never
        the track with the most samples (2026-12-12: phantoms won that)."""
        pt = np.asarray(hx.throw.point_mm, dtype=float)
        where = ('at the Partner point (%.0f, %.0f, %.0f) mm'
                 % (pt[0], pt[1], pt[2]))
        req = getattr(hx.throw, 'requested_mm', None)
        if req is not None:
            # FEAT-83: scored against the CLAMPED aim, and says so
            where = ('at the clamped aim point (%.0f, %.0f, %.0f) mm, the '
                     'Partner point was (%.0f, %.0f, %.0f) mm'
                     % (pt[0], pt[1], pt[2], req[0], req[1], req[2]))
        if not samples:
            return ('HUMAN-EXCHANGE-MISS not measured %s: NO_TRACK (no new '
                    'Ball track after the release); nothing trains on it'
                    % (where,), None)
        tracks = {}
        for k, rows in samples.items():
            a = np.array(sorted(rows), dtype=float)
            p = np.array([self._world_to_schedule(row[1:4],
                                                  (0.0, 0.0, 0.0))[0]
                          for row in a], dtype=float).reshape(-1, 3)
            tracks[k] = np.column_stack([a[:, 0], p])
        bid, how = xc.pick_flight_track(
            tracks, hx.t_rel, hx.throw.release_site_mm, own_ids,
            t_until_s=hx.t_rel + float(hx.throw.flight_s) + 0.05)
        if bid is None:
            return ('HUMAN-EXCHANGE-MISS not measured %s: NO_TRACK (no '
                    'plausible flight: %s); nothing trains on it'
                    % (where, how), None)
        arr = tracks[bid]
        pos = arr[:, 1:4]
        keep = pos[:, 2] > pt[2] - 30.0
        try:
            fit = mt.fit_descending_crossing(arr[keep, 0], pos[keep], pt[2],
                                             t_from_s=hx.t_rel + 0.05)
        except ValueError as exc:
            return ('HUMAN-EXCHANGE-MISS not measured %s: NO_TRACK (%s); '
                    'nothing trains on it' % (where, exc), None)
        dx = float(fit.xy_mm[0] - pt[0])
        dy = float(fit.xy_mm[1] - pt[1])
        dt_ms = (float(fit.t_cross_s)
                 - (hx.t_rel + float(hx.throw.flight_s))) * 1e3
        return ('HUMAN-EXCHANGE-MISS dx %+.0f dy %+.0f mm (%.0f mm) %s, '
                'crossing %+.0f ms against the plan, %d samples of %s; '
                'nothing trains on it' % (dx, dy, math.hypot(dx, dy), where,
                                          dt_ms, fit.n_samples, how),
                (dx, dy))

    def _hx_result_text(self, caught: int) -> str:
        """The result line's Throw-back half: "B thrown back (miss p50/max mm
        at the Partner point when the Tracker saw the flight), K not thrown
        (reasons)"; K = CAUGHT-verdict Catches with no Throw back."""
        t = self._goal_hx
        seen = [m for m in t.misses if m is not None]
        if seen:
            d = sorted(math.hypot(m[0], m[1]) for m in seen)
            miss = ('miss at the Partner point p50 %.0f / max %.0f mm over %d '
                    'seen flight%s' % (float(np.median(d)), d[-1], len(d),
                                       '' if len(d) == 1 else 's'))
        else:
            miss = 'miss not measured: the Tracker saw no flight'
        k = max(0, int(caught) - int(t.thrown))
        reasons = ', '.join('%s %d' % (r, n)
                            for r, n in sorted(t.not_thrown.items()))
        own = getattr(t, 'own', None) or {}
        own_text = ''
        if own:
            # I-HX-OWN-1: the own Balls by the rule that declined them; any
            # OWN-THROW-BACKSTOP is a partner lob only the window declined
            own_text = '; own Balls declined: %s' % ', '.join(
                '%s %d' % (r, n) for r, n in sorted(own.items()))
        joined_text = ''
        if t.joined or t.joined_fallbacks:
            # I-EXCH-2: the joined Throws, the empty strokes and the lobs
            # that fell back to the flown path (by reason)
            fb = sum(t.joined_fallbacks.values())
            joined_text = (
                '; joined: %d Segments flown, %d caught and thrown, %d empty '
                'strokes (missed), %d not confirmed; %d fallback%s to the '
                'stand-still Throw back%s'
                % (t.joined, t.joined_caught, t.empty_strokes,
                   t.joined_unconfirmed, fb, '' if fb == 1 else 's',
                   ' (%s)' % ', '.join('%s %d' % (r, n) for r, n in
                                       sorted(t.joined_fallbacks.items()))
                   if fb else ''))
        pol = getattr(t, 'policy', None)
        if pol is not None:
            # I-EXCH-5: chained plans made, lobs the chain declined by code,
            # and chained plans the planner refused (nothing moved)
            dec = pol.chain_declines
            ref = t.chain_refused
            joined_text += (
                '; chained: %d Catch%s planned behind the previous Ball, %d '
                'declined%s, %d refused by the planner with nothing moved%s'
                % (int(pol.chained_planned),
                   '' if int(pol.chained_planned) == 1 else 'es',
                   sum(dec.values()),
                   ' (%s)' % ', '.join('%s %d' % (r, n)
                                       for r, n in sorted(dec.items()))
                   if dec else '', sum(ref.values()),
                   ' (%s)' % ', '.join('%s %d' % (r, n)
                                       for r, n in sorted(ref.items()))
                   if ref else ''))
        clamped = int(getattr(t, 'clamped', 0))
        return ('%d thrown back (%s)%s, %d not thrown%s%s%s'
                % (t.thrown, miss,
                   (', %d of them clamped to the reach limit' % clamped
                    if clamped else ''),
                   k, ' (%s)' % reasons if reasons else '',
                   own_text, joined_text))

    def _hc_service(self, now: float):
        """The Attempt's between-executor step, every tick under
        `_tick_lock` (no-op while an executor is live or after an END):
        OPENING / RETURNING at rest -> WAITING (or the Throw count is done);
        WAITING plans an event (`plan_due`, or the policy's plan window);
        HOLDING watches the debounced cup (rule F); RETURNING compiles the
        REST to the wait Site. Returns None or the end to run after the
        lock is released (`_hc_finish`)."""
        lines = []
        end = None
        # BUG-201: the machine snapshot for BUG-197's check is taken HERE,
        # before `_reload_lock`. `_observations` reads `_attempt_running()`
        # whenever the Robot frame is unsettled, and that takes
        # `_reload_lock`, which is not reentrant: built inside the lock it
        # deadlocked the tick (and with it every callback of the node) the
        # first time mocap reported the frame unsettled between lobs
        # (Sitting 2026-12-09, twice).
        obs = self._observations(now)
        # PWAY-11 P4: a Throw back's miss is scored on its own clock, also
        # while the RETURN REST's executor is live (the early returns below)
        miss_line = self._hx_poll_miss(now)
        if miss_line:
            self.get_logger().info(miss_line)
        throw_go = None
        with self._reload_lock:
            ctx = self._reload_ctx
            if ctx is None or getattr(ctx, 'kind', '') != 'human_catch':
                return None
            cl = getattr(ctx, 'closing', None)
            if cl is not None:
                # I-PLAN-19: an ended Attempt left at a Tilt. Its level REST
                # is swapped in HERE (this tick's one writer of the
                # Attempt's executors), once no executor is live and the
                # exit's own retire has decided (`deferred`).
                if (self._executor is not None or cl.deferred
                        or cl.executor is not None
                        or self._jx_aside is not None):
                    # I-EXCH-5: a set-aside Ball's verdict is still owed
                    return None
                return self._hc_install_closing(ctx, now)
            if self._executor is not None:
                # I-EXCH-5 (chained mode only): B's joined executor is live
                # and C's plan instant may be now (B's verdict comes later)
                handled = self._jx_chain_service(ctx, ctx.policy, now, obs,
                                                 lines)
                for line in lines:
                    self.get_logger().info(line)
                return None if handled is None else handled[1]
            if self._ended_code_for_swap():
                return None
            # BUG-197: between executors nothing else watches the machine
            # (SkillExecutor.tick does only while an executor is live), so
            # a goal WAITING between lobs survived a FAULT, the Stow and a
            # re-arm on 2026-12-07. Read the executor's own Observations
            # and end exactly as its tick would, before anything is planned
            # or installed: a Fault or a Guard latch ABORTED_FAULT (its
            # wording, `ex.fault_cause`), a machine out of TRAJECTORY mode
            # ABORTED_MODE_CHANGED. Both are CLOSING_EXCLUDED_END_CODES, so
            # no level REST is swapped in after them.
            end = self._hc_machine_end(ctx, now, obs)
            if end is not None:
                return end
            pol = ctx.policy
            # An event the subscription already claimed (the policy moved to
            # CATCHING on its PLAN): compile and swap it in now.
            d, ctx.plan_due = ctx.plan_due, None
            if d is not None and pol.phase == hcp.CATCHING:
                lines.extend(self._hc_plan(ctx, d, now))
                if ctx.plan_error:
                    return self._hc_end_in_lock(ctx, lines, HC_PLAN_ERROR,
                                                now=now)
            if (pol.phase in (hcp.OPENING, hcp.RETURNING)
                    and not ctx.return_due):
                if now < ctx.rest_until_s:
                    return None
                if pol.phase == hcp.OPENING:
                    pol.opening_done()
                else:
                    pol.return_done()
                lines.append('HUMAN-CATCH-WAITING at (%.0f, %.0f) mm'
                             % (pol.wait_xy_mm[0], pol.wait_xy_mm[1]))
            if pol.phase == hcp.WAITING:
                # The cap counts Throws the planner ACCEPTED (2026-12-06): a
                # refused Catch moved nothing and is not one of the goal's
                # Throws (it stays in the result line's refused count).
                hx_open = getattr(ctx, 'hx', None)
                if (hx_open is not None and not hx_open.scored
                        and pol.finished(self._goal_human_claimed
                                         - self._goal_human_refused)):
                    # the last Throw back's miss is scored first (WAITING
                    # can now begin before its Ball reaches the Partner
                    # point, `_hx_ready_at_w`); `_hx_poll_miss` above scores
                    # it at `t_score`, then the goal ends
                    pass
                elif pol.finished(self._goal_human_claimed
                                  - self._goal_human_refused):
                    closing, _note = self._hc_close(ctx, '', '',
                                                    report=('done',))
                    end = (self._hc_install_closing(ctx, now) if closing
                           else ('done',))
                elif (ctx.reseat_after_s is not None
                      and now >= ctx.reseat_after_s
                      and now >= (getattr(ctx, 'lob_land_max_s', -math.inf)
                                  + _HC_RESEAT_AFTER_LAND_S)
                      and pol.pending is None):
                    # The TILT_PIN safety net: ONE in-place re-seat, only
                    # in WAITING (no Throw claimed: a claim moves the policy
                    # to CATCHING) with no executor live (no Catch committed,
                    # checked above) and no event pending, and only once
                    # EVERY human lob seen this Attempt has landed (refused,
                    # declined or ignored alike). The RETURNING branch below
                    # compiles it this same tick.
                    ctx.reseat_after_s = None
                    pol.begin_reseat()
                    ctx.reseat = True
                    ctx.return_due = True
                else:
                    d = pol.poll(now)
                    if d is not None and d.log:
                        lines.append(d.log)
                    if d is not None and d.kind == hcp.PLAN:
                        lines.extend(self._hc_plan(ctx, d, now))
                        if ctx.plan_error:
                            return self._hc_end_in_lock(ctx, lines,
                                                        HC_PLAN_ERROR,
                                                        now=now)
            elif pol.phase == hcp.HOLDING:
                cup = self._cup_state()[0]
                if pol.observe_cup(cup, now):
                    ctx.return_due = True
                    ctx.hold_since_s = None
                    if pol.exchange is not None and not ctx.hx_try:
                        # rule H: the Ball left before its Throw back
                        ctx.hx_try = True
                        self._goal_hx.not_thrown[
                            'EMPTY_BEFORE_THE_THROW' if ctx.hx_caught
                            else 'NOT_CONFIRMED'] += 1
                elif (pol.exchange is not None and pol.exchange_due(
                        now, record_ended=(now + LEAD_S >= ctx.hx_record_end_s
                                           + _HX_END_MARGIN_S))):
                    # rule H (I-EXCH-1): CAUGHT, SEATED for dwell_s, the
                    # CATCH's record ended: the Partner point is FROZEN now
                    # and bounds-checked; the install runs below, after this
                    # lock (it blocks on the service).
                    ctx.hx_try = True
                    thr = pol.begin_throw(now)
                    if thr.ok:
                        throw_go = thr
                        lines.append(thr.log)
                        if thr.clamp_log:
                            lines.append(thr.clamp_log)
                    else:
                        self._goal_hx.not_thrown[thr.code] += 1
                        lines.append(thr.log + self._hx_stand_hint(
                            thr, pol))
                elif ctx.hold_since_s is None:
                    ctx.hold_since_s = ctx.hold_log_s = float(now)
                elif now - ctx.hold_log_s >= _HC_HOLDING_LOG_S:
                    # Visibility only (a dead Cup sensor, a Ball never
                    # removed): no timeout -- that is the owner's decision.
                    ctx.hold_log_s = float(now)
                    lines.append('HUMAN-CATCH-HOLDING cup=%s for %.0f s'
                                 % (cup, now - ctx.hold_since_s))
            elif pol.phase == hcp.THROWING:
                # The Throw back is streaming with NO executor: this branch
                # (and BUG-197's machine check above, every tick) is its
                # watcher. Its record ends at rest at W; once it has (plus
                # the fresh-origin margin) the goal is WAITING at once when
                # `_hx_ready_at_w` holds (no padded RETURN REST, owner
                # 2026-12-12), else the RETURN REST below re-levels at W
                # (I-LEVEL-4) on this same tick.
                hx = getattr(ctx, 'hx', None)
                if hx is not None and now >= hx.t_end + _HX_END_MARGIN_S:
                    ready, why_not = self._hx_ready_at_w(hx, pol)
                    out = pol.throw_done(ready_at_w=ready)
                    rx, ry = hx.throw.rest_site_mm[0], hx.throw.rest_site_mm[1]
                    if out.next == hcp.TO_WAITING:
                        # owner 2026-12-12: no padded RETURN REST; the
                        # Platform is already at rest, Level, at W
                        lines.append('HUMAN-EXCHANGE-THROWN: the Throw back\'s '
                                     'record ended at rest, Level, at (%.0f, '
                                     '%.0f) mm with the Hand at REST; ready, '
                                     'no RETURN REST' % (rx, ry))
                        lines.append('HUMAN-CATCH-WAITING at (%.0f, %.0f) mm'
                                     % (pol.wait_xy_mm[0], pol.wait_xy_mm[1]))
                    else:
                        ctx.return_due = True
                        lines.append('HUMAN-EXCHANGE-THROWN: the Throw back\'s '
                                     'record ended at rest at (%.0f, %.0f) mm; '
                                     'returning (%s)'
                                     % (rx, ry, why_not or 'the wait Site '
                                        'moves'))
            elif pol.phase == hcp.JOINED:
                # I-EXCH-2: the joined CATCH's executor has retired
                # (`_jx_on_retire`) but its Segment may still be streaming
                # (a CAUGHT verdict can come before the release): nothing is
                # planned or installed until its record has ended at rest at
                # W (plus the fresh-origin margin, as after the MAGAZINE);
                # then WAITING at once when ready at W, else the RETURN REST.
                # 3B2H chained mode (`human_exchange_chained`) is the one
                # exception: a lob the policy holds is planned at ITS plan
                # instant (`HumanCatchPolicy._chain_poll`) as a splice onto
                # this streaming Segment, after its release (I-EXCH-5).
                hx = getattr(ctx, 'hx', None)
                if pol.chained_mode and pol.pending is not None:
                    retired = (None if hx is None
                               else getattr(hx, 'retired', None))
                    aside = self._jx_aside
                    if retired is not None:
                        prev_caught = bool(retired[1])
                    elif (aside is not None and aside.ctx is ctx
                          and aside.lob.hx is hx):
                        # B set aside (a chained C was refused): its early
                        # evidence, as at the first claim
                        prev_caught = self._jx_early_caught(aside.executor,
                                                            now)
                    else:
                        prev_caught = None
                    ctx.jx_chain_cj = pol.current_joined
                    d = pol.poll(now, prev_caught=prev_caught)
                    if d is not None and d.log:
                        lines.append(d.log)
                    if d is not None and d.kind == hcp.PLAN:
                        lines.extend(self._hc_plan(ctx, d, now))
                        if ctx.plan_error:
                            return self._hc_end_in_lock(ctx, lines,
                                                        HC_PLAN_ERROR,
                                                        now=now)
                if (pol.phase == hcp.JOINED and hx is not None and getattr(hx, 'retired', None) is not None
                        and now >= hx.t_end + _HX_END_MARGIN_S):
                    ready, why_not = self._hx_ready_at_w(hx, pol)
                    code_, caught_ = hx.retired
                    out = pol.on_executor_done(code_, True, caught=caught_,
                                               ready_at_w=ready)
                    if out.next == hcp.END_ATTEMPT:
                        return self._hc_end_in_lock(ctx, lines, code_,
                                                    now=now)
                    if out.next == hcp.TO_WAITING:
                        lines.append('HUMAN-EXCHANGE-JOINED-DONE: the joined '
                                     'Segment ended at rest, Level, at W with '
                                     'the Hand at REST; ready, no RETURN REST')
                        lines.append('HUMAN-CATCH-WAITING at (%.0f, %.0f) mm'
                                     % (pol.wait_xy_mm[0], pol.wait_xy_mm[1]))
                    else:
                        ctx.return_due = True
                        lines.append('HUMAN-EXCHANGE-JOINED-DONE: the joined '
                                     'Segment ended at rest at W; returning '
                                     '(%s)' % (why_not or 'the wait Site '
                                               'moves'))
            if pol.phase == hcp.RETURNING and ctx.return_due:
                ctx.return_due = False
                # Any REST to W re-levels the Platform there (I-LEVEL-4), so
                # it also discharges a re-seat still waiting.
                ctx.reseat_after_s = None
                reseat, ctx.reseat = bool(ctx.reseat), False
                retry = getattr(ctx, 'return_retry', None)
                ctx.return_retry = None
                if reseat:
                    xy, moved = pol.wait_xy_mm.copy(), False
                elif retry is not None:
                    # I-LEVEL-5 Rollback: the install refused the retilted
                    # RETURN REST (`_hc_on_retire`); the attitude is already
                    # restored, so re-issue to the SAME xy, no begin_return.
                    xy, moved = retry
                else:
                    # I-LEVEL-5: begin_return is the ONE place the adaptive
                    # held Tilt changes; the REST below ends at it and every
                    # CATCH until the next RETURN holds it (fixed_tilt).
                    xy, moved = pol.begin_return()
                    if pol.retilt_log:
                        lines.append(pol.retilt_log)
                ctx.return_xy = (xy.copy(), moved)
                lift_s, lift_err = self._opening_rest_period()
                why = lift_err
                while not why:
                    try:
                        # I-LEVEL-7 (owner, 2026-12-11): a Level goal's
                        # RETURN REST carries no Banking (the Cup is empty):
                        # an EXPLICIT level target, the smooth slew the
                        # closing level REST flies; same period, same Site.
                        sched = self._hc_rest_schedule(
                            xy, max(float(pol.return_s), float(lift_s)), now,
                            rest_tilt=(pol.held_tilt_rad() if pol.tilted
                                       else None),
                            level_target=pol.level_return,
                            frame_at_site=True)
                        break
                    except ValueError as exc:
                        why = 'the return REST is refused: %s' % (exc,)
                    # I-LEVEL-5 Rollback (owner, 2026-12-10): a retilted
                    # RETURN REST refused at compile (nothing sent) restores
                    # the previous attitude and compiles ONCE more at it;
                    # None (no retilt, already rolled back, a re-seat) ends.
                    rb = (None if reseat else pol.rollback_retilt(
                        HC_RETURN_UNSCHEDULABLE, 'compile'))
                    if rb is None:
                        break
                    lines.append(rb)
                    why = ''
                if why:
                    # Decided HERE, under the lock: the ctx is released
                    # before another tick can read the stale `rest_until_s`
                    # as "REST arrived" and plan a CATCH.
                    return self._hc_end_in_lock(
                        ctx, lines, HC_RETURN_UNSCHEDULABLE,
                        'human_catch: %s -- nothing more is sent; the '
                        'platform rests where the last Segment left it'
                        % (why,), now=now)
                else:
                    executor = self._build_hc_executor(sched, pol)
                    ctx.executor = executor
                    ctx.rest_until_s = float(sched.skills[0].t_abs_s)
                    self._executor = executor
                    if reseat:
                        lines.append(
                            'HUMAN-CATCH-RESEAT in place at (%.0f, %.0f) mm: '
                            'a pre-tilt REST re-levels the Platform at the '
                            'wait Site after a TILT_PIN refusal'
                            % (xy[0], xy[1]))
                    else:
                        lines.append('HUMAN-CATCH-RETURNING to (%.0f, %.0f) mm%s'
                                     % (xy[0], xy[1], ' (the wait Site moved)'
                                        if moved else ''))
        if throw_go is not None:
            end = self._hx_install(ctx, throw_go, now, lines)
        for line in lines:
            self.get_logger().info(line)
        return end

    def _hc_machine_end(self, ctx, now: float, obs):
        """BUG-197: the between-executor half of `SkillExecutor.tick`'s
        machine checks (caller holds `_reload_lock`, no executor is live):
        ``None`` while the machine is armed and streaming, else the
        `_hc_end_in_lock` end. Same predicates, same order and the same
        words as the executor's tick: ``machine_fault`` first, the Guard
        latch with it (`ex.fault_cause` names which), then a mode change.

        ``obs`` is the caller's `_observations` snapshot, taken BEFORE
        `_reload_lock` (BUG-201): building it here, under the lock, calls
        `_attempt_running()`, which takes the same non-reentrant lock."""
        if obs.machine_fault or obs.guard_latched:
            cause = ex.fault_cause(obs)
            message = ('human_catch: %s between Throws -- nothing more is '
                       'planned or sent' % (cause,))
            return self._hc_end_in_lock(
                ctx, ['%.3f END %s: %s while the goal waited between '
                      'executors' % (now, ex.ABORTED_FAULT, cause)],
                ex.ABORTED_FAULT, message, now=now)
        if not obs.in_trajectory_mode:
            message = ('human_catch: left the streaming mode that owns the '
                       'platform between Throws -- nothing more is planned '
                       'or sent')
            return self._hc_end_in_lock(
                ctx, ['%.3f END %s: left the streaming mode that owns the '
                      'platform while the goal waited between executors'
                      % (now, ex.ABORTED_MODE_CHANGED)],
                ex.ABORTED_MODE_CHANGED, message, now=now)
        return None

    def _hc_end_in_lock(self, ctx, lines, code: str, message: str = '',
                        now: Optional[float] = None):
        """Decide an Attempt-ending end INSIDE `_hc_service`'s locks (no
        executor is live): close the ctx (`_hc_close`) and set the goal's end
        code the way `_end_attempt`'s no-executor branch does, so no other
        tick acts on a stale phase. Logs ``lines`` and returns the
        ('ended', ...) tuple `_hc_finish` prints the end line for, outside
        the tick lock -- or, at a Tilt (I-PLAN-19), None once the level REST
        is swapped in (its retire prints the line)."""
        if not message:
            message = ('human_catch: a per-Throw plan failed (%s) -- nothing '
                       'more is sent' % (ctx.plan_error,))
        closing, note = self._hc_close(ctx, code, message,
                                       report=('ended', code, message))
        self._reload_throw_inflight = False
        self._bb_throw_dispatched = False
        self._bb_throw_release_window = None
        if not self._goal_end_code:
            self._goal_end_code = code
        for line in lines:
            self.get_logger().info(line)
        if closing:
            return self._hc_install_closing(ctx, now)
        return ('ended', code, message, note) if note else (
            'ended', code, message)

    def _hc_finish(self, end) -> None:
        """Run `_hc_service`'s end outside the tick lock: the Throw count's
        COMPLETED line (the ctx is already released), the end line of an end
        decided in the lock (`_hc_end_in_lock`), or (I-PLAN-19) the deferred
        line of an exit whose level REST has retired or was refused: kinds
        ``done`` / ``ended`` as before, ``declined`` (a Stop between
        executors), ``report`` (a retired executor's own line) and ``line``
        (an `_end_attempt` end); a trailing note names a Tilt left behind."""
        kind = end[0]
        if kind == 'hold':
            # PWAY-11 P4: a Throw back accepted after a Stop already ended
            # the goal (`_hx_install`): its release is held like any other
            # pending event of a stopped Attempt; the end line was printed.
            self._maybe_hold_pending_event(end[1])
            return
        if kind == 'done':
            self._log_declined_end('', note=end[1] if len(end) > 1 else '')
            return
        if kind == 'declined':
            self._log_declined_end(end[1], note=end[2])
            return
        if kind == 'report':
            self._log_attempt_end(end[1], note=end[2])
            return
        code, message = end[1], end[2]
        note = end[3] if len(end) > 3 else ''
        if kind == 'ended':
            self._maybe_hold_pending_event(code)
            self._maybe_cancel_bb_throw(code)
        severity, text = rp.end_line(
            self._end_label() or 'attempt', code,
            '' if message == code else message, self._goal_reports,
            fed=self._attempt_fed,
            missed_catches=int(self._goal_missed_catches),
            human_tally=self._human_tally())
        self._log_at(severity, text + note)

    # ── I-PLAN-19 (FEAT-74 P4): a human_catch Attempt at a Tilt ends Level ──
    #
    # `_hc_close` is the ONLY code that releases a human_catch ctx (the
    # shared end paths reach it through `_release_reload_ctx`; pinned by
    # tests/ros/test_skill_node_human_catch_tilt.py::
    # test_only_hc_close_releases_a_human_catch_ctx). It never touches
    # `_executor` and takes no lock: its callers hold `_reload_lock`, and the
    # level REST it asks for is swapped in only by `_hc_service` on the tick
    # (under `_tick_lock` then `_reload_lock`, the Attempt's one executor
    # writer), so a Stop or an `_end_attempt` that proceeded without the tick
    # lock can neither race a dispatch nor deadlock against the tick.

    def _hc_close(self, ctx, code: str, message: str, *, report=None,
                  live: bool = False, level: Optional[str] = None):
        """Close the human_catch ``ctx`` on the exit ``code`` (caller holds
        `_reload_lock`; ``ctx`` is `_reload_ctx`). Returns ``(closing,
        note)``:

        * ``closing`` False: the ctx is RELEASED now; the caller prints its
          end line as it always has, with ``note`` appended ('' unless a
          Tilt is left behind: an excluded code, or the level REST's own
          outcome ``level``).
        * ``closing`` True: the ctx is KEPT (the goal stays running, the end
          line waits) and ``ctx.closing`` records the exit; `_hc_service`
          swaps the level REST in on the tick. ``live`` (an executor is
          still running, e.g. a Stop mid-CATCH): the decision waits for its
          retire (`_hc_on_retire`), where the terminal is known.

        Tilt 0 (``policy.tilted`` False): released at once, note '', exactly
        the pre-P4 behaviour at every site. ``level`` (the level REST's own
        outcome, from `_hc_level_done`): released, with ``level`` as the
        note."""
        closing, note = self._hc_close_decide(ctx, code, live, level)
        if closing:
            if getattr(ctx, 'closing', None) is None:
                ctx.closing = SimpleNamespace(
                    code=code, message=message, report=report, deferred=live,
                    executor=None, goal_code=None)
            return True, ''
        ctx.closing = None
        self._reload_ctx = None
        return False, note

    def _hc_close_decide(self, ctx, code: str, live: bool,
                         level: Optional[str]):
        """``(keep, note)`` for `_hc_close`; no side effects."""
        if level is not None:
            return False, level
        cl = getattr(ctx, 'closing', None)
        if cl is not None:
            # Already closing. An excluded code before the level REST is
            # swapped in cancels it (never command after a lane / Guard
            # fault or a mode change); once installed, its executor's own
            # observations own the fault.
            if (code in ex.CLOSING_EXCLUDED_END_CODES and cl.executor is None
                    and not cl.deferred):
                return False, self._hc_tilt_note(ctx.terminal, code)
            return True, ''
        if not ctx.policy.tilted:
            return False, ''
        if live:
            return True, ''
        t = ctx.terminal
        if t is None or not ex.SkillExecutor._tilted(t.tilt):
            return False, ''
        if code in ex.CLOSING_EXCLUDED_END_CODES:
            return False, self._hc_tilt_note(t, code)
        return True, ''

    @staticmethod
    def _hc_tilt_note(t, code: str, refused: str = '', ended: str = '') -> str:
        """The end line's tail naming the Tilt left behind and the remedy."""
        deg = math.degrees(math.hypot(float(t.tilt[0]), float(t.tilt[1])))
        where = (' · the Platform is left at its Tilt (%.1f deg at (%.0f, '
                 '%.0f) mm)' % (deg, t.xy[0], t.xy[1]))
        if ended:
            return where + (': the level REST ended %s after its install and '
                            'may not have levelled it -- %s'
                            % (ended, '/recover, then go_home'
                               if ended in ex.CLOSING_EXCLUDED_END_CODES
                               else 'go_home'))
        if refused:
            return where + ': the level REST was refused (%s) -- go_home' % (
                refused,)
        if code == ex.ABORTED_MODE_CHANGED:
            return where + (': nothing commanded (%s, the operator has the '
                            'Platform) -- go_home once back in TRAJECTORY'
                            % (code,))
        return where + (': nothing commanded (%s) -- /recover, then go_home'
                        % (code,))

    def _hc_note_terminal(self, ctx, executor, fits=()) -> None:
        """Record ``executor``'s last ACCEPTED install as the Attempt's
        terminal (caller holds `_reload_lock`): its xy (the Skill's Site: a
        CATCH rests at its first Landing's xy whatever the re-aims,
        `compile_human_catch`; under ``human_catch_axis_rest`` a tilted
        CATCH rests on the axis line of its last installed Landing,
        `executor.installed_rest_mm`, I-LEVEL-6), its attitude, and the earliest instant a
        level REST may be dispatched from it (``floor_s``): a REST's arrival;
        a CATCH's I-PLAN-9 decay instant, touch-down + REST_TAIL_S +
        REST_FRESH_MARGIN_S - LEAD_S, from the latest of its planned Landing
        and every later Fit in ``fits`` (never un-tilt under a falling
        Ball). No accepted install leaves the terminal unchanged. Tilt 0:
        returns at once, reading nothing from ``executor`` (the terminal
        stays None; `_hc_close_decide` releases before it would read it)."""
        if not ctx.policy.tilted:
            return
        last = None
        pos = -1
        for k, (_i, sk, res) in enumerate(executor.results):
            if res.accepted:
                last, pos = sk, k
        if last is None:
            return
        xy = (float(last.site.cup_mm[0]), float(last.site.cup_mm[1]))
        if last.kind == REST:
            tilt = last.rest_tilt
            floor = float(last.t_abs_s)
        elif last.kind == CATCH:
            tilt = (last.fixed_tilt if last.fixed_tilt is not None
                    else last.hold_tilt)
            land = (float(last.landing_prior.t_land_abs_s)
                    if last.landing_prior is not None
                    else float(last.t_abs_s))
            for evt in fits:
                if evt is not None:
                    land = max(land, float(evt.landing_time_s))
            floor = land + sk_seg.REST_TAIL_S + REST_FRESH_MARGIN_S - LEAD_S
            if last.rest_site_mm is not None:
                # I-LEVEL-6 (human_catch_axis_rest): the CATCH rests on the
                # axis line through the Landing it was last INSTALLED at
                # (re-aims included), not at its Site; the level REST then
                # levels in place where the Cup is.
                rest = getattr(executor, 'installed_rest_mm', {}).get(pos)
                if rest is not None:
                    xy = (float(rest[0]), float(rest[1]))
        else:
            return
        ctx.terminal = SimpleNamespace(xy=xy, tilt=tilt, floor_s=floor,
                                       kind=last.kind)

    def _hc_install_closing(self, ctx, now: float):
        """Swap in the level REST of a closing ctx (`_hc_service`, under
        `_tick_lock` then `_reload_lock`, no executor live): in place at the
        terminal's xy, over at least ``PRETILT_S`` (the hand's return
        ``lift_s`` if longer), dispatched one tick after ``max(now,
        floor_s)``. Returns None once installed, else (refused) the end
        tuple `_hc_finish` prints, the ctx released."""
        t = ctx.terminal
        lift_s, stale = self._opening_rest_period()
        if stale:
            # Owner decision 8 (2026-12-01): ending Level matters more than
            # the exact period. Every Segment of the Attempt was rest-terminal
            # at the Hand's rest, so the reading only sizes a return that is
            # normally zero; the nominated chain already plans this very REST
            # (Tilt to level over PRETILT_S, `nominate.walk_held_tilt_chain`
            # step 3). One WARN names the fallback.
            lift_s = PRETILT_S
            self.get_logger().warning(
                'HC-LEVEL-ON-END: the Hand reading is unavailable (%s) -- the '
                'level REST is sized to the fallback PRETILT_S %.1f s instead'
                % (stale, PRETILT_S))
        executor = None
        why = ''
        try:
            # An EXPLICIT level target (0, 0): the nominated closing REST's
            # smooth slew, not the untargeted ramp (I-PLAN-19).
            sched = self._hc_rest_schedule(
                t.xy, max(PRETILT_S, float(lift_s)),
                max(float(now), float(t.floor_s)), level_target=True)
            executor = self._build_hc_executor(sched, ctx.policy)
        except ValueError as exc:
            why = str(exc)
        if executor is None:
            return self._hc_level_done(ctx, why or 'not compiled', '')
        cl = ctx.closing
        cl.executor = executor
        cl.goal_code = self._goal_end_code
        ctx.executor = executor
        self._executor = executor
        rest = sched.skills[0]
        self.get_logger().info(
            'HC-LEVEL-ON-END: END %s left the Platform at its Tilt (%.1f deg '
            'at (%.0f, %.0f) mm) -- a level REST in place, dispatched at %.3f '
            '(no earlier than %.3f), level at %.3f; the goal ends after it'
            % (cl.code or 'COMPLETED',
               math.degrees(math.hypot(*[float(v) for v in t.tilt])),
               t.xy[0], t.xy[1], rest.dispatch_s(), t.floor_s,
               rest.t_abs_s))
        return None

    def _hc_level_done(self, ctx, refused: str, end_code: str):
        """The level REST's outcome (caller holds `_reload_lock`):
        ``refused`` '' = levelled. Restores the exit's goal end code (the
        level REST's retire overwrote it), logs a refusal ONCE, releases the
        ctx through `_hc_close` and returns the exit's deferred end tuple
        with the note."""
        cl = ctx.closing
        if cl.goal_code is not None:
            self._goal_end_code = cl.goal_code
        note = ''
        what = 'refused'
        if refused:
            if end_code in ex.CLOSING_EXCLUDED_END_CODES:
                note = self._hc_tilt_note(ctx.terminal, end_code)
            else:
                note = self._hc_tilt_note(ctx.terminal, cl.code,
                                          refused=refused)
        elif end_code:
            # Installed, then ended with its own code (a fault seen on the
            # install tick): the Platform may still be at the Tilt. The code
            # must not vanish behind a clean exit -- it becomes the goal's
            # when the exit's was empty (first END wins otherwise) -- and the
            # line names the Tilt and the remedy like a refusal.
            what = 'ended %s after its install' % (end_code,)
            if not self._goal_end_code:
                self._goal_end_code = end_code
                if cl.report[0] == 'done':
                    # the end line says ENDED (code), not "done"
                    cl.report = ('declined', end_code)
            note = self._hc_tilt_note(ctx.terminal, end_code, ended=end_code)
        if note:
            self.get_logger().error('HC-LEVEL-ON-END %s (END %s)%s'
                                    % (what, cl.code or 'COMPLETED', note))
        self._hc_close(ctx, cl.code, cl.message, level=note)
        return self._hc_with_note(cl.report, note)

    @staticmethod
    def _hc_with_note(report, note: str):
        """``report`` (an `_hc_finish` tuple) carrying ``note``."""
        kind = report[0]
        if kind == 'done':
            return ('done', note)
        if kind in ('declined', 'report'):
            return (kind, report[1], note)
        return (kind, report[1], report[2], note)

    def _jx_on_retire(self, ctx, pol, executor, code: str, lines: list):
        """The joined CATCH's executor retired (caller holds `_reload_lock`,
        phase JOINED). Nothing moved (the install refused): the lob falls
        back NOW to its plain Catch (``TO_PLAIN``: `_hc_service` plans it on
        this tick). A code outside the allowlist ends the Attempt (rule E).
        Otherwise the per-lob result is logged now (caught and thrown, or
        missed: the Hand stroked empty, owner decision 2) and the policy's
        decision waits for the record end (`_hc_service`'s JOINED branch).
        Returns None or an end tuple for `_hc_finish`."""
        final_aim = ctx.latest
        ctx.latest = None
        moved = any(bool(r.accepted) for _i, _s, r in executor.results)
        caught = bool(getattr(executor, 'human_caught', 0))
        code_ = code or 'COMPLETED'
        hx = getattr(ctx, 'hx', None)
        d = getattr(ctx, 'decision', None)
        key = d.key if d is not None else (-1, -1)
        allowed = code_ in hcp.CONTINUE_CODES or code_ in hcp.CAUGHT_CODES
        if not moved or not allowed:
            if hx is not None and getattr(hx, 'joined', False):
                hx.scored = True          # no Throw flew: nothing to score
            out = pol.on_executor_done(code_, moved=moved, caught=caught)
            if out.next == hcp.TO_PLAIN:
                lines.append(pol.joined_fallbacks[-1][1])
                self._goal_hx.joined_fallbacks[code_] += 1
                self._goal_end_code = ''
                ctx.jx_plain_key = key
                ctx.plan_due = d
                return None
            lob_line = self._hc_lob_line(ctx, executor, 'JOINED_%s' % code_,
                                         final_aim)
            if lob_line:
                lines.append(lob_line)
            if out.log:
                lines.append(out.log)
            closing, note = self._hc_close(
                ctx, code_, getattr(executor, 'end_message', ''),
                report=('report', executor))
            if not closing and note:
                return ('report', executor, note)
            return None
        self._goal_end_code = ''
        self._goal_hx.joined += 1
        if caught:
            outcome, truth = 'JOINED_THROWN', 'CAUGHT'
            self._goal_hx.joined_caught += 1
            self._goal_hx.thrown += 1
            text = ('CAUGHT and thrown to the Partner point (the miss is '
                    'scored once the Ball is past it)')
        elif code_ in hcp.CAUGHT_CODES:
            outcome, truth = 'JOINED_NOT_CONFIRMED', 'NOT_CONFIRMED'
            self._goal_hx.joined_unconfirmed += 1
            text = ('NOT CONFIRMED by the cup history: the Hand stroked; a '
                    'Ball, if one seated unseen, was thrown')
        else:
            outcome, truth = 'JOINED_EMPTY', 'MISSED'
            self._goal_hx.empty_strokes += 1
            text = ('MISSED (%s): the Hand stroked empty and the goal carries '
                    'on' % code_)
            if hx is not None:
                hx.scored = True          # no Ball flew
        if hx is not None:
            hx.retired = (code_, caught)
        lines.append('HUMAN-EXCHANGE-JOINED-RESULT id %d seq %d: %s; the '
                     'Segment ends at rest at W at t=%.3f'
                     % (key[0], key[1], text,
                        hx.t_end if hx is not None else math.nan))
        lob_line = self._hc_lob_line(ctx, executor, outcome, final_aim)
        if lob_line:
            lines.append(lob_line)
        arr = getattr(ctx, 'last_fit', None) or final_aim
        if arr is not None:
            pol.observe_arrival(arr.landing_vel_mm_s)
        learn = getattr(ctx, 'learn', None)
        if (learn is not None and learn.recording and d is not None
                and final_aim is not None):
            learn.recorder.note_end(d.key, hcl.ThrowEnd(
                tuple(float(v) for v in final_aim.landing_mm[:2]), truth,
                pol.corrections.get(d.key)))
        return None

    def _hc_on_retire(self, executor) -> Optional[tuple]:
        """A ``human_catch`` executor retired (`_on_tick`'s ``done`` block,
        under `_tick_lock`, BEFORE `_log_attempt_end`). A per-Throw CATCH's
        code goes to the policy (``code or 'COMPLETED'``: a caught CATCH ends
        with ''): rule E's END releases the ctx so the end line prints now;
        every continuing code clears the captured `_goal_end_code` (or
        `_ended_code_for_swap` would block every later swap) and HOLDING /
        RETURNING / WAITING follow. A REST that ended with a code ends the
        Attempt. No-op for any other executor.

        I-PLAN-19: every ending code goes through `_hc_close`; the retire of
        a closing ctx's level REST releases it. Returns None (the caller
        prints `_log_attempt_end` for ``executor`` as before; silent while the
        ctx is kept) or an end tuple for `_hc_finish` (the caller then skips
        `_log_attempt_end`)."""
        lines = []
        end = None
        with self._reload_lock:
            ctx = self._reload_ctx
            if (ctx is None or getattr(ctx, 'kind', '') != 'human_catch'
                    or ctx.executor is not executor):
                return None
            ctx.executor = None
            pol = ctx.policy
            code = str(executor.end_code or '')
            cl = getattr(ctx, 'closing', None)
            if cl is not None and cl.executor is executor:
                # the level REST retired: accepted = levelled, else refused
                # (or ended before its dispatch)
                if any(bool(r.accepted) for _i, _s, r in executor.results):
                    refused = ''
                else:
                    refused = (code or 'NOT_DISPATCHED') + (
                        ': %s' % (executor.end_message,)
                        if getattr(executor, 'end_message', '') else '')
                end = self._hc_level_done(ctx, refused, code)
                cl = None
                pol = None
            else:
                self._hc_note_terminal(ctx, executor,
                                       fits=(ctx.latest,
                                             getattr(ctx, 'last_fit', None)))
            if cl is not None and cl.deferred:
                # An end (Stop, `_end_attempt`) landed while this executor
                # was live: decide now that its terminal is known. The
                # executor's own fault re-label (BUG-68 settle) wins over the
                # Stop's code when it is an excluded one.
                ctx.closing = None
                eff = code if code in ex.CLOSING_EXCLUDED_END_CODES else cl.code
                closing, note = self._hc_close(ctx, eff, cl.message,
                                               report=('report', executor))
                if not closing and note:
                    end = ('report', executor, note)
            elif cl is not None or pol is None:
                pass        # closing: nothing but its own level REST runs
            elif pol.phase == hcp.CATCHING:
                final_aim = ctx.latest
                ctx.latest = None
                moved = any(bool(r.accepted) for _i, _s, r in executor.results)
                # rule H reads the VERDICT (the executor's own CAUGHT count);
                # inert without the throw-back mode
                caught = bool(getattr(executor, 'human_caught', 0))
                out = pol.on_executor_done(code or 'COMPLETED', moved,
                                           caught=caught)
                if pol.exchange is not None:
                    self._hx_on_catch_done(ctx, pol, out, caught, final_aim,
                                           lines)
                # I-EXCH-5: a chained C refused at its install (nothing
                # moved) gives B back JOINED; B's tail streams on untouched
                unwound = (self._jx_chain_unwind(
                    ctx, getattr(ctx, 'decision', None), code or 'COMPLETED')
                    if out.next == hcp.TO_WAITING and not moved else None)
                if unwound:
                    lines.append(unwound)
                if out.next == hcp.TO_WAITING:
                    # a continuing refusal with nothing moved (TILT_PIN,
                    # SETTLE_SITE, ...): the planner took no install, so the
                    # Throw leaves the goal's cap. A Stop or a non-allowlisted
                    # code ends the Attempt instead and is not counted here.
                    self._goal_human_refused += 1
                    aim = final_aim if final_aim is not None else (
                        getattr(getattr(ctx, 'decision', None), 'evt', None))
                    if aim is not None:
                        # every refusal that returns to WAITING moves a
                        # pending re-seat past ITS lob too (audit
                        # 2026-12-07), not only a TILT_PIN one
                        self._hc_note_lob_landing(ctx, aim.landing_time_s)
                    if code == 'TILT_PIN' and pol.tilted:
                        # 2026-12-06 owner decision: re-seat in place so the
                        # next lob can plan. One per refusal (a later one
                        # moves the due time, never adds a second), due
                        # once every lob seen has landed.
                        if aim is None:
                            # No aim, no known landing: schedule NO re-seat
                            # (the only choice that can never move the
                            # Platform under this lob; a timer from now
                            # could). The next TILT_PIN refusal with an aim
                            # schedules it.
                            lines.append(
                                'HUMAN-CATCH-RESEAT-SKIPPED after TILT_PIN: '
                                'no aim, so no known landing; no re-seat is '
                                'scheduled for this refusal')
                        else:
                            due = (max(float(aim.landing_time_s),
                                       getattr(ctx, 'lob_land_max_s',
                                               -math.inf))
                                   + _HC_RESEAT_AFTER_LAND_S)
                            if ctx.reseat_after_s is not None:
                                due = max(due, ctx.reseat_after_s)
                            ctx.reseat_after_s = due
                            lines.append(
                                'HUMAN-CATCH-RESEAT-DUE after TILT_PIN: the '
                                'Platform re-seats in place at the wait Site '
                                'once every lob seen has landed')
                if out.next == hcp.TO_HOLDING:
                    outcome = ('CAUGHT' if getattr(executor, 'human_caught', 0)
                               else 'NOT_CONFIRMED')
                elif out.next == hcp.TO_RETURNING:
                    outcome = 'MISSED'
                else:
                    outcome = 'REFUSED_%s' % (code or 'COMPLETED',)
                lob_line = self._hc_lob_line(ctx, executor, outcome, final_aim)
                if lob_line:
                    lines.append(lob_line)
                # IDEA-34 (I-LEVEL-5): the Throw's arrival direction joins the
                # adaptive held Tilt's running mean (its final Fit, else the
                # planned one); a no-op unless human_catch_adaptive_tilt. The
                # attitude itself changes only at the next RETURN REST.
                arr = getattr(ctx, 'last_fit', None)
                if arr is None:
                    arr = final_aim
                if arr is None:
                    arr = getattr(getattr(ctx, 'decision', None), 'evt', None)
                if arr is not None:
                    pol.observe_arrival(arr.landing_vel_mm_s)
                learn = getattr(ctx, 'learn', None)
                d = getattr(ctx, 'decision', None)
                if (learn is not None and learn.recording and d is not None
                        and final_aim is not None):
                    learn.recorder.note_end(d.key, hcl.ThrowEnd(
                        tuple(float(v) for v in final_aim.landing_mm[:2]),
                        outcome, pol.corrections.get(d.key)))
                if out.next == hcp.END_ATTEMPT:
                    closing, note = self._hc_close(
                        ctx, code, getattr(executor, 'end_message', ''),
                        report=('report', executor))
                    if not closing and note:
                        end = ('report', executor, note)
                else:
                    self._goal_end_code = ''
                    if out.next == hcp.TO_RETURNING:
                        ctx.return_due = True
                        lines.append('HUMAN-CATCH-NOT-CAUGHT %s: returning to the '
                                     'wait Site' % (code,))
                    elif out.next == hcp.TO_HOLDING:
                        lines.append('HUMAN-CATCH-CAUGHT%s: holding until the '
                                     'cup reads EMPTY for %.1f s%s'
                                     % ('' if getattr(executor, 'human_caught',
                                                      0)
                                        else ' (not confirmed by the cup '
                                             'history)', pol.clear_s,
                                        '' if pol.exchange is None else
                                        ' or, CAUGHT, SEATED for %.2f s: then '
                                        'the Throw back'
                                        % pol.exchange.dwell_s))
                if out.log:
                    lines.append(out.log)
            elif pol.phase == hcp.JOINED:
                end = self._jx_on_retire(ctx, pol, executor, code, lines)
            elif code:
                # I-LEVEL-5 Rollback (owner, 2026-12-10): the planner refused
                # a retilted RETURN REST and NOTHING was commanded (no
                # accepted install; a ROLLBACK_CODES refusal leaves the
                # active plan untouched): restore the previous attitude and
                # re-issue the REST once at it (`_hc_service`'s RETURNING
                # branch, this same tick). Anything else ends, as before.
                rb = None
                retry = getattr(ctx, 'return_xy', None)
                if (pol.phase == hcp.RETURNING and retry is not None
                        and code in hcp.ROLLBACK_CODES
                        and not any(bool(r.accepted)
                                    for _i, _s, r in executor.results)):
                    rb = pol.rollback_retilt(code, 'install')
                if rb is not None:
                    lines.append(rb)
                    self._goal_end_code = ''
                    ctx.return_retry = retry
                    ctx.return_due = True
                else:
                    closing, note = self._hc_close(
                        ctx, code, getattr(executor, 'end_message', ''),
                        report=('report', executor))
                    if not closing and note:
                        end = ('report', executor, note)
        for line in lines:
            self.get_logger().info(line)
        return end

    def _on_announcement(self, msg: ThrowAnnouncement) -> None:
        """Ball Butler's `ThrowAnnouncement` for a reload throw (R4, brief
        step 1c) — the AUTHORITY the reload schedule is compiled from,
        never compiled before it arrives (`schedule.compile_reload`'s own
        docstring).

        Filters on `thrower_name == 'ball_butler'` so this never mistakes
        one of THIS node's own self-toss announcements for a reload
        (`_maybe_announce` publishes those with `thrower_name ==
        self._robot_name`, never `'ball_butler'`), and on `target_id ==
        self._robot_name` so an announcement not naming us is ignored.

        CLAIMS `_reload_ctx` (`ctx.announced`) before doing anything else,
        and clears it only in the same `_reload_lock` section that installs
        the compiled executor. Until 2026-09-29 this popped the context
        first and compiled after, and for those few ms the node read as idle
        (no executor, no reload context): the tick's `_maybe_signal_goal_done`
        ended the Juggle goal "COMPLETED (0/0 caught)" on every reload of the
        R4 gate sitting, and a Stop landing in that window found "no attempt
        was running" and was then overwritten by the swap. An announcement
        that arrives with nothing awaiting it (already timed out, stopped,
        already claimed by an earlier announcement, or none was requested)
        is logged, not acted on.
        """
        if (str(msg.thrower_name) != 'ball_butler'
                or str(msg.target_id) != self._robot_name):
            return
        # human_catch (PWAY-11 P2) has no Feed: Ball Butler's announcement is
        # never claimed for it (its ctx never reaches 'await_announcement'),
        # and this says so ONCE per Attempt instead of the reload WARN below.
        with self._reload_lock:
            ctx = self._reload_ctx
            hc = ctx is not None and getattr(ctx, 'kind', '') == 'human_catch'
            hc_first = hc and not ctx.bb_ignored_logged
            if hc:
                ctx.bb_ignored_logged = True
        if hc:
            if hc_first:
                self.get_logger().info(
                    'human_catch: a Ball Butler announcement is ignored (no '
                    'Feed in this Pattern; Ball Butler is never asked to '
                    'throw)')
            return
        with self._reload_lock:
            ctx = self._reload_ctx
            # Only a ctx actually WAITING for an announcement (P3, 2026-10-17):
            # a late ball-A announcement must not be claimed by ball B's
            # `await_bb_idle` ctx, nor by the columns chain ctx. The phase is
            # set BEFORE `bb/throw_at_target` is invoked (C2), so an
            # announcement published inside that call still claims.
            claimed = (ctx is not None
                       and ctx.phase == 'await_announcement'
                       and not getattr(ctx, 'announced', False))
            if claimed:
                ctx.announced = True
        if not claimed:
            self.get_logger().warning(
                'reload: a ball_butler announcement for us arrived with no '
                'reload awaiting one (already timed out or stopped, already '
                'announced, or none was requested) -- ignored')
            return

        # The claim is resolved HERE and nowhere else (the timeout skips a
        # claimed context): the schedule installs, or the attempt ends
        # naming why. An unexpected error ends it too, never leaving the
        # attempt claimed until a Stop.
        try:
            self._install_announced_reload(ctx, msg)
        except Exception as exc:  # noqa: BLE001 -- see the comment above
            self.get_logger().error(
                'reload: unexpected error while compiling the announced '
                'schedule:\n%s' % traceback.format_exc())
            if self._still_current(ctx):
                self._end_attempt(
                    'ABORTED_RELOAD_ERROR(%s)' % type(exc).__name__,
                    'reload: %r while compiling the announced schedule -- no '
                    'reload schedule installed; the platform stays at rest '
                    'under the aim point (the bridge REST is already '
                    'streaming)' % (exc,))

    def _install_announced_reload(self, ctx, msg: ThrowAnnouncement) -> None:
        """Compile the reload schedule from BB's announcement and install it
        for the context ``ctx`` that `_on_announcement` has claimed -- only
        if the claim is still current at the install (see the swap below).
        Every path out of here resolves the claim or leaves it to a Stop /
        refused hand lane / BB refusal that already ended the attempt."""
        # THE JOIN: `_on_balls` carries a tracker LANDING world -> robot
        # frame (the attempt's snapshot) and subtracts the robot-frame
        # Platform offset to reach the schedule frame (see that method's
        # docstring) -- the announcement's landing is the SAME physical fact
        # (BB's own predicted touch-down, a WORLD point), so it gets the SAME
        # transform through the same helper. Velocity rotates only.
        landing_mm, landing_vel_mm_s = self._world_to_schedule(
            (msg.landing_position.x, msg.landing_position.y,
             msg.landing_position.z),
            (msg.landing_velocity.x, msg.landing_velocity.y,
             msg.landing_velocity.z))
        t_land_abs_s = (float(msg.landing_time.sec)
                        + float(msg.landing_time.nanosec) * 1e-9)
        throw_time_s = (float(msg.throw_time.sec)
                       + float(msg.throw_time.nanosec) * 1e-9)

        # B2 (`columns_1ball`, owner's words: "A is fed, held, then the
        # pattern starts"): this is ball A's OWN reload -- the identical
        # choreography a plain self-toss reload runs -- but the schedule
        # that follows it is columns motion with a phantom at the other
        # site, not a second self-toss loop. `compile_reload_columns` reuses
        # `compile_reload` for the PRE-TILT/CATCH/DECAY lead-in and hands
        # off into `compile_columns` itself (see that function's docstring
        # for why the two compose safely). A separate branch from
        # `kind == 'columns'` below -- that one is ball B's REAL feed
        # (`compile_columns(..., feed=...)`); this one is ball A's reload
        # (`compile_reload_columns`, no `feed` anywhere, because ball B
        # never arrives at all).
        if ctx.kind == 'columns_1ball':
            now = self.get_clock().now().nanoseconds / 1e9
            cap_deg = self._hold_tilt_max_deg()
            try:
                schedule = compile_reload_columns(
                    landing_mm, landing_vel_mm_s, t_land_abs_s, ctx.lift_s,
                    ctx.columns_pattern, now, max_tilt_deg=cap_deg)
            except (ValueError, AssertionError) as exc:
                if self._still_current(ctx):
                    self._end_attempt(
                        'REJECTED_RELOAD_UNSCHEDULABLE',
                        'columns_1ball reload: the announced landing could '
                        'not be scheduled (%s) -- no schedule installed; '
                        'the platform stays at rest under the aim point '
                        '(the bridge REST is already streaming)' % (exc,))
                return
            # Ball A is schedule ball id 0 -- the SAME FlightLatch rule the
            # plain reload branch below applies to its own release.
            preexisting = tuple(sorted(int(b.id) for b in self._raw_balls
                                       if int(b.status) == _BALL_STATUS_IN_FLIGHT))
            with self._correlation_lock:
                self._correlation[0] = (FlightLatch(
                    t_release_s=throw_time_s, preexisting=preexisting,
                    thrower=announced_source(msg.thrower_name)),)
                self._advance_correlation_locked(self._now_s())
            learner = self._make_learner(ctx.memory)
            executor = SkillExecutor(
                schedule, self._installer, tracker=self._tracker,
                **self._bump_kwargs(),
                **self._online_kwargs(),
                catch_aim_source=self._catch_aim_source(),
                planner_mode=self._planner_mode(),
                carry_zvd=self._carry_zvd(),
                resend_max_per_catch=self._catch_resend_max(),
                learner=learner,
                lateral_authority_m=float(self.get_parameter(
                    'learner_lateral_authority_mm').value) / 1000.0,
                hop_lateral_authority_m=self._hop_lateral_authority_m(),
                catch_outward_authority_m=self._catch_outward_authority_m(),
                catch_inward_authority_m=self._catch_inward_authority_m(),
                observer=self._ball_evidence, observations=self._observations,
                on_experience=self._bind_on_experience(ctx.memory, learner),
                dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
                seat_window=self._seat_window,
                contact_probe=self._contact_time,
                catch_time_offset_s=self._catch_time_offset_s)
            # Same tick-locked claim-then-swap as the plain reload branch
            # below (duplicated rather than shared -- that branch is
            # heavily tested and touching it to extract a helper is out of
            # scope for this unit).
            got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
            if not got_lock:
                self.get_logger().warning(
                    'columns_1ball reload: could not acquire the tick lock '
                    'within %.1f s -- swapping the executor without it'
                    % (_STOP_LOCK_WAIT_S,))
            try:
                with self._reload_lock:
                    ended = self._ended_code_for_swap()
                    installed = self._reload_ctx is ctx and not ended
                    if ended:
                        self.get_logger().info(
                            'columns_1ball reload: declining the executor '
                            'swap -- the attempt already ended (%s)' % (ended,))
                    release_line = self._release_declined_claim(ctx, ended)
                    if installed:
                        self._sched_refused_at_start = self._sched_refused
                        self._fwd_hold_rises_at_start = self._fwd_hold_rises
                        self._force_hold = False
                        self._hold_forced_code = ''
                        self._executor = executor
                        # `_swapped_in_and_live`: THIS swap retired the ctx.
                        ctx.installed_executor = executor
                        self._reload_ctx = None
                        self._reload_throw_inflight = True
            finally:
                if got_lock:
                    self._tick_lock.release()
            if release_line:
                self._log_declined_end(ended)
            if not installed:
                self.get_logger().info(
                    'columns_1ball reload: the attempt ended (stop, timeout '
                    'or a refused hand lane) while the announced schedule '
                    'was compiling -- not installed')
                return
            self.get_logger().info(
                'columns_1ball reload: Ball Butler\'s ball is in the air -- '
                'catching %s, then starting the columns pattern '
                '(phantom at %s)' % (ball_label(0),
                                     ctx.columns_pattern.sites[1].name))
            return

        # R5 (owner decision D1, 2026-09-30): a columns feed arriving as a
        # Ball Butler announcement compiles `compile_columns`, not
        # `compile_reload` -- `_install_columns_schedule` is the compile-then-swap
        # tail it calls once the
        # correlation for ball B (schedule id 1, `compile_columns`'s own
        # convention) is set. Same FlightLatch rule `_maybe_announce`
        # applies to our own releases -- a fresh, unlatched latch, not
        # appended to whatever an earlier attempt left (already dropped in
        # `_run_columns`/`_start_reload`).
        if ctx.kind == 'columns':
            preexisting = tuple(sorted(int(b.id) for b in self._raw_balls
                                       if int(b.status) == _BALL_STATUS_IN_FLIGHT))
            with self._correlation_lock:
                # Identity-keyed on Ball Butler's own (thrower_name,
                # throw_time): a BB track can never satisfy one of OUR
                # latches, nor ours this one.
                self._correlation[1] = (FlightLatch(
                    t_release_s=throw_time_s, preexisting=preexisting,
                    thrower=announced_source(msg.thrower_name)),)
                self._advance_correlation_locked(self._now_s())
            # B4: the announcement reports Ball Butler's own belief -- the
            # request point `_fire_reload_throw` sent it, walked BACK by
            # the same bias -- not where the ball actually lands, so the
            # feed `LandingPrior` the catch plans against is walked FORWARD
            # by it (`columns_feed_bb_bias_mm`'s own docstring). Request
            # point restated here (not reread from the request actually
            # sent) from `ctx.aim_site.cup_mm` directly, schedule frame,
            # for the INFO line below -- `ctx.aim_site` is unchanged state
            # between the two calls.
            bias_x, bias_y = self._columns_feed_bb_bias_mm()
            req_x, req_y = (float(ctx.aim_site.cup_mm[0]),
                            float(ctx.aim_site.cup_mm[1]))
            # TKT-66: the Feed's score target is the point Ball Butler was
            # asked to hit, `aim_site - columns_feed_bb_bias_mm` (what
            # `_fire_reload_throw` sent), which it announces: this raw
            # announcement BEFORE the Catch-side walk. With a configured
            # bias the Feed score therefore includes Ball Butler's own
            # landing bias (about |bias| when the compensation works), by
            # the owner's TKT-66 answer. NB the INFO line's "request"
            # figure below is the aim Site BEFORE the bias walk, not the
            # point sent; the log string is left as is because
            # `tools/probes/feed_lateral_miss.py` parses its prefix.
            score_target_xy = (float(landing_mm[0]), float(landing_mm[1]))
            landing_mm = landing_mm + np.array([bias_x, bias_y, 0.0])
            self.get_logger().info(
                # The literal prefix up to '... mm, bias [...] mm' is matched
                # by `tools/probes/feed_lateral_miss.py`'s `_RE_BIAS` --
                # ball naming is appended AFTER it, not interleaved, so that
                # probe keeps parsing this line unchanged.
                'columns feed bias: request (%.1f, %.1f) mm, bias '
                '[%+.1f, %+.1f] mm, corrected prior (%.1f, %.1f) mm '
                '(schedule frame; columns_feed_bb_bias_mm) for %s'
                % (req_x, req_y, bias_x, bias_y, landing_mm[0], landing_mm[1],
                   ball_label(1)))
            feed = LandingPrior(pos_mm=landing_mm, vel_mm_s=landing_vel_mm_s,
                                t_land_abs_s=t_land_abs_s)
            self._install_columns_schedule(
                ctx, feed, score_target_xy_mm=score_target_xy)
            return

        now = self.get_clock().now().nanoseconds / 1e9
        cap_deg = self._hold_tilt_max_deg()
        try:
            schedule = compile_reload(landing_mm, landing_vel_mm_s,
                                      t_land_abs_s, ctx.pattern, now,
                                      max_tilt_deg=cap_deg)
        except ValueError as exc:
            # The claim above holds `_reload_ctx`, so this attempt must be
            # ended here, not left to time out as ABORTED_NO_ANNOUNCEMENT
            # (the announcement DID arrive).
            if self._still_current(ctx):
                self._end_attempt(
                    'REJECTED_RELOAD_UNSCHEDULABLE',
                    'reload: the announced landing could not be scheduled '
                    '(%s) -- no reload schedule installed; the platform stays '
                    'at rest under the aim point (the bridge REST is already '
                    'streaming)' % (exc,))
            return

        # Same FlightLatch rule `_maybe_announce` applies to our own
        # releases (`advance_correlation`, ball_possession's one RULE) —
        # a fresh, unlatched latch for the reload's schedule ball id (0,
        # `compile_reload`'s own convention), not appended to whatever an
        # earlier attempt left (already dropped in `_start_reload`).
        preexisting = tuple(sorted(int(b.id) for b in self._raw_balls
                                   if int(b.status) == _BALL_STATUS_IN_FLIGHT))
        with self._correlation_lock:
            self._correlation[0] = (FlightLatch(
                t_release_s=throw_time_s, preexisting=preexisting,
                thrower=announced_source(msg.thrower_name)),)
            self._advance_correlation_locked(self._now_s())

        learner = self._make_learner(ctx.memory)
        executor = SkillExecutor(
            schedule, self._installer, tracker=self._tracker,
            **self._bump_kwargs(),
            **self._online_kwargs(),
            catch_aim_source=self._catch_aim_source(),
            planner_mode=self._planner_mode(),
            carry_zvd=self._carry_zvd(),
            resend_max_per_catch=self._catch_resend_max(),
            learner=learner,
            lateral_authority_m=float(self.get_parameter(
                'learner_lateral_authority_mm').value) / 1000.0,
            hop_lateral_authority_m=self._hop_lateral_authority_m(),
            catch_outward_authority_m=self._catch_outward_authority_m(),
            catch_inward_authority_m=self._catch_inward_authority_m(),
            observer=self._ball_evidence, observations=self._observations,
            on_experience=self._bind_on_experience(ctx.memory, learner),
            dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
            seat_window=self._seat_window,
            contact_probe=self._contact_time,
            catch_time_offset_s=self._catch_time_offset_s)
        # The SkillExecutor SWAP (brief step 1c): the bridge's own executor
        # is done by now in every ordinary case (its one REST dispatched
        # ticks ago) — this still takes `_tick_lock` first, same reason
        # `_stop_attempt` does (finding 12, R3 audit): a tick mid-dispatch on
        # another thread must not read `_executor` half-swapped. Installing
        # the executor and clearing the claimed `_reload_ctx` happen in ONE
        # `_reload_lock` section (the lock `_maybe_signal_goal_done` reads
        # both under), and only if the claim is still current: a Stop, the
        # timeout or a refused hand lane that ended the attempt during the
        # compile wins, and the compiled schedule is dropped.
        got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
        if not got_lock:
            self.get_logger().warning(
                'reload: could not acquire the tick lock within %.1f s -- '
                'swapping the executor without it' % (_STOP_LOCK_WAIT_S,))
        try:
            with self._reload_lock:
                ended = self._ended_code_for_swap()
                installed = self._reload_ctx is ctx and not ended
                if ended:
                    self.get_logger().info(
                        'reload: declining the executor swap -- the attempt '
                        'already ended (%s)' % (ended,))
                release_line = self._release_declined_claim(ctx, ended)
                if installed:
                    self._sched_refused_at_start = self._sched_refused
                    self._fwd_hold_rises_at_start = self._fwd_hold_rises
                    self._force_hold = False
                    self._hold_forced_code = ''
                    self._executor = executor
                    # `_swapped_in_and_live`: THIS swap retired the ctx.
                    ctx.installed_executor = executor
                    if getattr(ctx, 'then_columns', None) is not None:
                        # Columns two-feed chain (P3): ball A's reload is
                        # live; the attempt is NOT over at its retire. The
                        # chain ctx keeps `_maybe_signal_goal_done`,
                        # `_log_attempt_end` and `_refuse_if_running`
                        # reading the attempt as running, and cannot be
                        # claimed by an announcement (phase, `announced`).
                        self._reload_ctx = SimpleNamespace(
                            kind='columns_chain', phase='await_reload_a',
                            announced=True, then_columns=ctx.then_columns,
                            a_executor=executor,
                            decay_end_abs=float(schedule.skills[-1].t_abs_s),
                            deadline_mono=math.inf)
                    else:
                        self._reload_ctx = None
                    self._reload_throw_inflight = True
        finally:
            if got_lock:
                self._tick_lock.release()
        if release_line:
            self._log_declined_end(ended)
        if not installed:
            self.get_logger().info(
                'reload: the attempt ended (stop, timeout or a refused hand '
                'lane) while the announced schedule was compiling -- not '
                'installed')
            return
        hold_tilt = next((sk.hold_tilt for sk in schedule.skills
                          if sk.kind == CATCH and sk.hold_tilt is not None),
                         None)
        hold_deg = (0.0 if hold_tilt is None
                    else float(np.degrees(np.hypot(*hold_tilt))))
        self.get_logger().debug(
            'reload: ThrowAnnouncement received -- compiled the reload '
            'schedule (%d skills) and swapped the executor -- hold tilt '
            'capped at %.1f deg, resulting hold %.3f deg'
            % (len(schedule.skills), cap_deg, hold_deg))
        n_after = sum(1 for sk in schedule.skills
                      if sk.kind == THROW
                      or (sk.kind == CATCH and sk.then_throw is not None))
        self.get_logger().info(
            'reload: Ball Butler\'s ball is in the air (hold tilt %.1f deg, '
            'cap %.1f deg) — catching it, then %d throw%s'
            % (hold_deg, cap_deg, n_after, '' if n_after == 1 else 's'))

    def _install_columns_schedule(
            self, ctx, feed: LandingPrior,
            score_target_xy_mm: Optional[Tuple[float, float]] = None
    ) -> None:
        """Compile ``compile_columns(..., feed=feed, holding_start=True)`` and
        install it for ``ctx`` -- the columns counterpart of
        `_install_announced_reload`'s reload compile-then-swap tail (R5, owner decision D1, 2026-09-30), sharing its
        claim-then-swap shape exactly (the 2026-09-29 race fix: the caller
        claims ``ctx`` BEFORE this runs, and the swap below installs only if
        the claim is still current -- a Stop, the deadline or a refused hand
        lane that ended the attempt during the compile wins and the
        compiled schedule is dropped, unchanged from the reload path).

        Called from `_install_announced_reload`'s columns branch (a Ball
        Butler announcement) once the caller has already set ``self._correlation[1]`` for ball B
        by whichever means that source supports (see each caller): this
        method does not touch correlation itself, because the two sources
        resolve it differently (a fresh, unlatched `FlightLatch` search for
        the announcement path vs. a KNOWN tracker id for the tracker path).

        A fed `compile_columns` is always the Holding start (owner decision,
        2026-10-05; the transit entry was retired 2026-10-14): the bridge
        REST this ctx's own schedule already committed to (`_run_columns`'s
        ``bridge_site``, the feed site) matches the site the compiled
        schedule plans THROW 0 from.

        ``score_target_xy_mm`` (report-only, TKT-66): the (x, y) mm point the
        Feed's landing score is measured against, stored on
        ``executor.feed_score_target_xy_mm``. The announcement branch passes
        the point Ball Butler was asked to hit and announces
        (``aim_site - columns_feed_bb_bias_mm``); ``None`` leaves the score
        on ``feed.pos_mm``.
        """
        # B2 (`columns_1ball_fed`): ball A's cup may be phantom-empty
        # (`ctx.columns_pattern.phantom_balls`) rather than actually
        # holding it -- the two refusal messages below describe the
        # bridge REST's real physical state either way.
        _a_state = ('phantom-empty (no %s)' % (ball_label(0),)
                   if ctx.columns_pattern.phantom_balls
                   else 'holding %s' % (ball_label(0),))
        try:
            schedule = compile_columns(ctx.columns_pattern, feed=feed,
                                       holding_start=_FED_COLUMNS_HOLDING_START)
        except ValueError as exc:
            # The claim already holds `_reload_ctx`, so this attempt must be
            # ended here, not left to time out.
            if self._still_current(ctx):
                self._end_attempt(
                    'REJECTED_COLUMNS_UNSCHEDULABLE',
                    'columns feed: the observed landing could not be '
                    'scheduled (%s) -- no columns schedule installed; the '
                    'platform stays at rest %s (the bridge REST '
                    'is already streaming)' % (exc, _a_state))
            return

        # R5 pre-throw feasibility (2026-09-30, day-1 announcement gap):
        # `compile_columns` succeeding only means the SCHEDULE's timing is
        # consistent -- nothing above has actually solved the QP ball A's
        # own THROW and the level-pinned feed CATCH need, and the feed
        # catch has a real cliff (`level_pinned_feed_report.md` sec 3,
        # scratchpad): a landing far enough from site1 in the direction
        # that extends the platform's required transit refuses LIMIT_VEL --
        # squarely inside Ball Butler's aim scatter. Checked HERE, before
        # the executor swap below, so a doomed cycle refuses before ball A
        # is thrown rather than stranding it in the air under an
        # uncatchable feed. Uses THIS node's live limits (`_live_limits()`)
        # -- the same session ceilings the swapped-in executor's segments
        # will actually be planned against.
        ll = self._live_limits()
        check_limits = TrajectoryLimits.from_config(hw).with_sitting_limits(
            leg_vel_mmps=ll.leg_vel_mmps, leg_acc_mmps2=ll.leg_acc_mmps2,
            leg_jerk_mmps3=ll.leg_jerk_mmps3,
            hand_acc_rps2=ll.hand_acc_limit_rps2)
        try:
            refusal = ex.plan_columns_first_cycle(
                schedule, check_limits,
                cfg=sk_seg.SegmentConfig(
                    release_acc_step=self._release_acc_step()))
        except ValueError as exc:
            refusal = 'could not check feasibility (%s)' % (exc,)
        if refusal is not None:
            if self._still_current(ctx):
                _site1 = ctx.columns_pattern.sites[1]
                _off = (np.asarray(feed.pos_mm, dtype=float)[:2]
                        - np.asarray(_site1.catch_site_mm(), dtype=float)[:2])
                self._end_attempt(
                    'REJECTED_COLUMNS_FEED_UNCATCHABLE',
                    'columns feed: the feed catch of %s cannot be '
                    'planned -- %s -- announced landing %.1f mm off site %s '
                    '(dx %+.1f, dy %+.1f mm) -- no columns schedule '
                    'installed; the platform stays at rest %s '
                    '(the bridge REST is already streaming)'
                    % (ball_label(1), refusal, float(np.linalg.norm(_off)),
                       _site1.name, _off[0], _off[1], _a_state))
            return

        learner = self._make_learner(ctx.memory)
        executor = SkillExecutor(
            schedule, self._installer, tracker=self._tracker,
            **self._bump_kwargs(),
            **self._online_kwargs(),
            catch_aim_source=self._catch_aim_source(),
            planner_mode=self._planner_mode(),
            carry_zvd=self._carry_zvd(),
            resend_max_per_catch=self._catch_resend_max(),
            learner=learner,
            lateral_authority_m=float(self.get_parameter(
                'learner_lateral_authority_mm').value) / 1000.0,
            hop_lateral_authority_m=self._hop_lateral_authority_m(),
            catch_outward_authority_m=self._catch_outward_authority_m(),
            catch_inward_authority_m=self._catch_inward_authority_m(),
            observer=self._ball_evidence, observations=self._observations,
            on_experience=self._bind_on_experience(ctx.memory, learner),
            dispatch_lookahead_s=_DISPATCH_LOOKAHEAD_S,
            seat_window=self._seat_window,
            contact_probe=self._contact_time,
            catch_time_offset_s=self._catch_time_offset_s)
        # Report-only (TKT-66): the Feed's landing score is measured against
        # the point Ball Butler was aimed at, not the bias-corrected prior.
        if score_target_xy_mm is not None:
            executor.feed_score_target_xy_mm = (
                float(score_target_xy_mm[0]), float(score_target_xy_mm[1]))
        # The SkillExecutor SWAP, `_install_announced_reload`'s shape
        # exactly: `_tick_lock` first (a tick mid-dispatch on another
        # thread must not read `_executor` half-swapped), then ONE
        # `_reload_lock` section installs the executor and clears the
        # claimed `_reload_ctx` together, only if the claim is still
        # current.
        got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
        if not got_lock:
            self.get_logger().warning(
                'columns feed: could not acquire the tick lock within %.1f s '
                '-- swapping the executor without it' % (_STOP_LOCK_WAIT_S,))
        try:
            with self._reload_lock:
                # 2026-10-11: also require the goal has NOT ended
                # (`_ended_code_for_swap`).
                ended = self._ended_code_for_swap()
                installed = self._reload_ctx is ctx and not ended
                if ended:
                    self.get_logger().info(
                        'columns feed: declining the executor swap -- the '
                        'attempt already ended (%s)' % (ended,))
                release_line = self._release_declined_claim(ctx, ended)
                if installed:
                    self._sched_refused_at_start = self._sched_refused
                    self._fwd_hold_rises_at_start = self._fwd_hold_rises
                    self._force_hold = False
                    self._hold_forced_code = ''
                    self._executor = executor
                    # `_swapped_in_and_live`: THIS swap retired the ctx.
                    ctx.installed_executor = executor
                    self._reload_ctx = None
                    self._reload_throw_inflight = True
        finally:
            if got_lock:
                self._tick_lock.release()
        if release_line:
            self._log_declined_end(ended)
        if not installed:
            self.get_logger().info(
                'columns feed: the attempt ended (stop, timeout or a '
                'refused hand lane) while the fed schedule was compiling -- '
                'not installed')
            return
        n_after = sum(1 for sk in schedule.skills
                      if sk.kind == THROW
                      or (sk.kind == CATCH and sk.then_throw is not None))
        now = self.get_clock().now().nanoseconds / 1e9
        self.get_logger().debug(
            'columns feed: compiled the fed schedule (%d skills) and '
            'swapped the executor -- %s landing (%.1f, %.1f, %.1f) mm '
            'in %.3f s' % (len(schedule.skills), ball_label(1),
                          feed.pos_mm[0], feed.pos_mm[1], feed.pos_mm[2],
                          float(feed.t_land_abs_s) - now))
        self.get_logger().info(
            'columns feed accepted (Holding start): %s lands in %.2f s -- '
            'catching it, then %d throw%s'
            % (ball_label(1), float(feed.t_land_abs_s) - now,
               n_after, '' if n_after == 1 else 's'))

    def _note_seeding(self, seeding) -> None:
        """Log one `runtime_paths.Seeding`: DEBUG when a runtime copy was just
        seeded (the operator console keeps its one learner line and one start
        line per goal, `TestOperatorLines`), WARN (once per runtime file and
        message, per node) when it is stale or has no seed."""
        if seeding.action in (rtp.SEEDED, rtp.SEEDED_EMPTY):
            self.get_logger().debug('runtime copy %s: %s' % (
                seeding.runtime, rtp.describe(seeding)))
        if seeding.warning:
            key = (seeding.runtime, seeding.warning)
            if key not in self._seed_warned:
                self._seed_warned.add(key)
                self.get_logger().warning(seeding.warning)

    def _open_memory(self, plant_id: str) -> Memory:
        """THE Memory for ``plant_id`` (Phase C8): the gitignored runtime copy
        ``temp/runtime/learn/<plant_id>/memory_v2.csv``, seeded byte-for-byte
        from the tracked ``temp/learn/<plant_id>/memory_v2.csv`` when absent
        (`runtime_paths.live_memory_path`, which also owns the stale-seed
        rule), then ONE DEBUG line ``memory loaded N rows from <path> (...)``.
        On a fresh seed N is the tracked file's row count; the operator's
        INFO check is the Learner's goal-start line (`_make_learner`,
        ``rows N``), which counts the same rows. Raises what `Memory` and the path resolution
        raise (ValueError, OSError, csv.Error); every caller turns those into
        "memory refused: ..." before anything moves."""
        path, seeding = rtp.live_memory_path(_REPO_ROOT, plant_id)
        self._note_seeding(seeding)
        memory = Memory(path)
        self.get_logger().debug(
            'memory loaded %d rows from %s (%s; %d dropped)'
            % (len(memory), path, rtp.describe(seeding), memory.n_dropped))
        return memory

    def _make_learner(self, memory: Memory, site_x: Optional[float] = None):
        """THE Learner for ``memory`` (P1, 2026-11-06): a fresh
        ``plant_model.PlantModel`` + ``learner.Learner`` with its lateral cap
        from ``learner_lateral_authority_mm``, the memory's rows replayed
        through ``observe`` in file order, then ONE INFO line (the plant
        model's summary at ``site_x``, the goal's single Site when it has
        one, and the replay's accepted / rejected counts).

        Memoised ON the ``memory`` object (attribute ``_jb_learner``), under
        a lock: the goal-start site builds it, every executor of the same
        goal (the announcement and feed callbacks included, on other threads
        of the MultiThreadedExecutor) gets the same, already replayed
        Learner, which ``_bind_on_experience`` keeps current. Keyed on the
        object, not on a node-level slot, so a later goal that builds its own
        ``Memory`` and is then refused can never evict the running goal's
        Learner (a callback would otherwise rebuild it, about 1 s of replay
        on a callback thread, and the two executors would hold different
        Learners). A row the Learner cannot use (``observe`` raising
        ``ValueError``: e.g. a non-positive commanded apex in a hand-edited
        file) is skipped and counted, never a refused goal: one bad row must
        not ground a plant."""
        with _LEARNER_LOCK:
            held = getattr(memory, '_jb_learner', None)
            if held is not None:
                return held
            model = pm.PlantModel()
            learner = lr.Learner(model, lr.LearnerConfig(
                c_max_xy_m=float(self.get_parameter(
                    'learner_lateral_authority_mm').value) / 1000.0,
                c_max_xy_hop_m=self._hop_lateral_authority_m()))
            accepted = rejected = unusable = 0
            for exp in memory.rows():
                try:
                    if learner.observe(exp):
                        accepted += 1
                    else:
                        rejected += 1
                except ValueError:
                    unusable += 1
            memory._jb_learner = learner
            self.get_logger().info(
                'learner: %s; rows %d (accepted %d, rejected %d, unusable %d)'
                % (model.summary(site_x), accepted + rejected + unusable,
                   accepted, rejected, unusable))
            return learner

    def _bind_on_experience(self, memory: Memory, learner=None):
        """``on_experience`` callable bound to ``memory`` (plan § 2.5 step 6):
        appends the row (file I/O, orchestrator thread only — never the 40 Hz
        emitter, plan § 0) and logs it, one line per throw; then (P1) the
        ``learner`` observes it. Append FIRST: a row the memory refuses is
        logged and never observed, so the Learner never knows a row the file
        does not hold."""
        def _on_experience(exp):
            # `Memory.append` REFUSES a row outside `APEX_RATIO_BAND`
            # (2026-09-16) — the executor drops such a row first, so this is
            # the belt-and-braces path, and it must never raise into the tick
            # loop: an exception here would surface as an executor fault and
            # end an attempt over a bookkeeping refusal.
            try:
                memory.append(exp)
            except ValueError as exc:
                self.get_logger().error(
                    'memory row REFUSED (not appended): %s — u=%s y=%s'
                    % (exc, exp.u.tolist(), exp.y.tolist()))
                return
            self.get_logger().debug(
                'memory row appended: site=%s release=%s seat=%s kind=%s '
                'u=%s y=%s caught=%s'
                % (exp.site_xy_m.tolist(), exp.release_m.tolist(),
                   exp.seat_offset_m.tolist(), exp.release_kind,
                   exp.u.tolist(), exp.y.tolist(), exp.caught))
            if learner is None:
                return
            try:
                learner.observe(exp)
            except ValueError as exc:
                self.get_logger().error(
                    'learner REFUSED an appended row (not observed): %s' % (exc,))
        return _on_experience

    def _stop_attempt(self) -> str:
        """End the current attempt (the deleted stop-service Trigger
        service's body, unchanged — R4 U5 now reaches it from the Juggle
        action's ``cancel_callback``/``execute_callback`` pair,
        ``_juggle_cancel``/``_juggle_execute``, instead of a service
        handler). Every segment is rest-terminal, so whatever is streaming
        already ends at rest — but rest-terminal is not event-free: a
        streaming segment can still carry a RELEASE ahead of it (a THROW, or
        a CATCH-with-throw), and ending the attempt does nothing to that on
        its own. `_maybe_hold_pending_event` (Unit A) installs one
        `trajectory/hold` when that is the case; otherwise this issues no
        motion command of its own.

        Does NOT discard the executor: a released ball's outcome can still
        be finalising after the attempt ends (plan § 2.7, "outcomes keep
        finalising after the attempt ends") — clearing `_executor` here
        (the earlier behaviour) silently dropped that flight's memory row.
        `_on_tick` already retires on `executor.done`, not `attempt_ended`
        alone, so setting the two flags and leaving the executor live is
        enough: a stopped attempt's observable flight still produces its
        memory row, and `_refuse_if_running`'s existing `_executor is not
        None` check refuses a new start for as long as that finalisation is
        still pending.

        Takes `_tick_lock` first (finding 12, R3 audit, 2026-09-13, bounded
        by `_STOP_LOCK_WAIT_S`): without it, this can race a tick mid-
        `_dispatch` on the timer thread — this method sets `attempt_ended` /
        `end_code` from the action's thread while `_on_tick` may be about to
        overwrite them with a dispatch's own refusal code, or STOPPED may
        itself overwrite a genuine abort the same tick produced a moment
        earlier. A failure to acquire within the bound is logged and the stop
        proceeds anyway — a stop that never lands is worse than one that
        loses this one race.

        Returns ``SimpleNamespace(success=True, message=...)`` — the same
        shape the deleted Trigger service returned (always a "success" in
        that sense — a stop can be a no-op, but it never fails), so every
        existing assertion on ``.success``/``.message`` reads unchanged."""
        got_lock = self._tick_lock.acquire(timeout=_STOP_LOCK_WAIT_S)
        if not got_lock:
            self.get_logger().warning(
                'cancel: could not acquire the tick lock within %.1f s '
                '— proceeding without it' % _STOP_LOCK_WAIT_S)
        ended_now = False
        message = ''
        hc_phase = ''
        hc_closing = False
        hx_hold = False
        try:
            if self._executor is not None:
                with self._reload_lock:
                    ctx = self._reload_ctx
                    levelling = (ctx is not None
                                 and getattr(ctx, 'kind', '') == 'human_catch'
                                 and getattr(ctx, 'closing', None) is not None
                                 and ctx.closing.executor is self._executor)
                if levelling:
                    # I-PLAN-19: the live executor IS the level REST of an
                    # Attempt that already ended at a Tilt; like I-PLAN-9's
                    # decay, a Stop keeps it (ending it would leave the
                    # Platform tilted).
                    message = ('human_catch is levelling the Platform from its '
                               'Tilt (HC-LEVEL-ON-END) -- a Stop keeps that '
                               'level REST; the goal ends after it')
                elif not self._executor.attempt_ended:
                    self._executor.attempt_ended = True
                    self._executor.end_code = 'STOPPED'
                    ended_now = True
                    message = (
                        'attempt stopped — the rest tail is already streaming')
                else:
                    message = (
                        'attempt already ended (end_code=%r) — stop is a '
                        'no-op' % self._executor.end_code)
                # D2: a Stop does NOT cancel the closing decay -- the tilted
                # rest followed by the level decay IS the machine coming to
                # rest, and cancelling it recreates Defect 2. (A Ball Butler
                # cancel receipt that arrives afterwards levels it at once.)
                closing_due = getattr(self._executor, 'closing_due_s', None)
                due = closing_due() if callable(closing_due) else None
                if isinstance(due, float):
                    message += (' (the decay to level is still due in '
                                '%.2f s -- a Stop keeps it)'
                                % max(0.0, due - self.get_clock().now()
                                      .nanoseconds / 1e9))
                # A stop is a stop of the WHOLE attempt, its feed/reload wait
                # included (R5, 2026-09-30): a Stop that lands while the
                # bridge REST's executor is still live used to leave
                # `_reload_ctx` armed, so `_maybe_signal_goal_done` (which
                # needs BOTH cleared) never fired and the Juggle goal hung
                # until the wait's own deadline ended it with the wrong code
                # (the wait's own deadline, e.g. 4.6 s for a reload). Clear it here, under the same lock the
                # readers take, exactly as the no-executor branch does.
                with self._reload_lock:
                    ctx = self._reload_ctx
                    if ctx is not None:
                        closing, _note = self._release_reload_ctx(
                            ctx, 'STOPPED', message, live=True)
                        if not closing:
                            message += (' (the feed/reload wait is cancelled '
                                        'too)')
                        elif not levelling:
                            message += (' (human_catch levels the Platform '
                                        'from its Tilt before the goal ends)')
            else:
                # R4 reload (brief step 1): a reload wait leaves `_executor`
                # `None` (the bridge REST's own executor is `done` well
                # before the announcement can arrive — see `_reload_ctx`'s
                # `__init__` comment), so it is not "no attempt" — clear it
                # so a new start is not refused by `_refuse_if_running`.
                # BB's own countdown cannot be aborted (the ball may still
                # come) and the platform is already resting at the aim
                # point (the bridge REST's rest tail), so there is nothing
                # else to command.
                with self._reload_lock:
                    ctx = self._reload_ctx
                    was_reloading = ctx is not None
                    # human_catch between executors (WAITING / HOLDING / a
                    # RETURNING REST not yet compiled): no executor is left
                    # to report the end, so the goal's code is set and the
                    # end line printed here (after the lock release below).
                    hc_phase = (ctx.policy.phase if was_reloading
                                and getattr(ctx, 'kind', '') == 'human_catch'
                                else '')
                    if hc_phase and not self._goal_end_code:
                        self._goal_end_code = 'STOPPED'
                    if ctx is not None:
                        hc_closing, _note = self._release_reload_ctx(
                            ctx, 'STOPPED', '',
                            report=('declined', self._goal_end_code))
                if hc_phase and hc_closing:
                    # I-PLAN-19: at a Tilt the level REST is swapped in on
                    # the next tick; its retire prints the end line.
                    message = ('human_catch stopped while %s -- levelling the '
                               'Platform from its Tilt first '
                               '(HC-LEVEL-ON-END); the goal ends after that '
                               'level REST' % hc_phase)
                elif hc_phase == hcp.JOINED:
                    # I-EXCH-2, the joined CATCH's executor already retired
                    # (a live one takes the executor Stop path:
                    # `_stop_with_rest`, the 'before' REST while the
                    # release is far enough ahead, else 'after'): a release
                    # still ahead is cancelled by the same hold as THROWING
                    hx_hold = True
                    message = ('human_exchange stopped while JOINED -- a '
                               'release still ahead is cancelled by a hold '
                               '(the Ball stays in the Cup and the Platform '
                               'holds where it is; go_home after); a Ball '
                               'already released flies, and its Segment ends '
                               'at rest at the wait Site')
                elif hc_phase == hcp.THROWING:
                    # PWAY-11 P4: the Throw back streams with no executor. A
                    # Stop is a stop of the MACHINE: a release still ahead is
                    # cancelled by the existing stop path below (no REST can
                    # splice onto a MAGAZINE, so `trajectory/hold`: the Ball
                    # stays in the Cup, the Platform holds where it is); once
                    # released, the Segment ends at rest at the wait Site.
                    hx_hold = True
                    message = ('human_exchange stopped while THROWING -- a '
                               'release still ahead is cancelled by a hold '
                               '(the Ball stays in the Cup and the Platform '
                               'holds where it is; go_home after); a Ball '
                               'already released flies, and its Segment ends '
                               'at rest at the wait Site')
                elif hc_phase:
                    message = ('human_catch stopped while %s -- no new move '
                               'is sent; the last REST (if any) completes '
                               'to rest'
                               % hc_phase)
                else:
                    message = (
                        'reload wait cancelled -- BB\'s countdown cannot be '
                        'aborted once its wind-up starts, so a still-pending '
                        'throw is sent bb/cancel_throw (see the cancel line); '
                        'the platform is at rest under the aim point'
                        if was_reloading else 'no attempt was running')
        finally:
            if got_lock:
                self._tick_lock.release()
        if hc_phase and not hc_closing:
            self._log_declined_end(self._goal_end_code)
        if hx_hold:
            self._maybe_hold_pending_event('STOPPED')
        if ended_now:
            # An operator stop is a stop of the MACHINE, not only of
            # dispatch (Unit A) — the same hold `_on_tick` installs on an
            # abort, called here outside the tick lock so a blocked
            # `trajectory/hold` round trip cannot stall ticking.
            self._maybe_hold_pending_event('STOPPED')
        # Any stop, the executor-less reload/feed wait included.
        self._maybe_cancel_bb_throw('STOPPED')
        self.get_logger().info(message)
        return SimpleNamespace(success=True, message=message)

    # ── the Juggle action (R4 owner decision D3, U5) ────────────────────

    def _arm_motion_note(self, pattern: str):
        """A goal is starting: its first motion command publishes
        ATTEMPT_MOTION. Returns the token `_disarm_motion_note` takes."""
        token = object()
        with self._motion_note_lock:
            self._motion_note = {'token': token, 'pattern': pattern, 'moved': False}
            self._attempt_end_sent = False
        return token

    def _disarm_motion_note(self, token) -> bool:
        """The goal armed with ``token`` was refused: drop its note (never a
        newer goal's) and return whether it had already moved."""
        with self._motion_note_lock:
            note = self._motion_note
            if note is None or note['token'] is not token:
                return False
            self._motion_note = None
            self._attempt_end_sent = True
            return bool(note['moved'])

    def _note_motion_start(self, via: str) -> None:
        """Called just before a motion request goes out: publishes
        ATTEMPT_MOTION once per armed goal; a no-op otherwise (a motion
        command outside an Attempt, or the goal's second one). Never raises."""
        try:
            with self._motion_note_lock:
                note = self._motion_note
                if note is None or note['moved']:
                    return
                note['moved'] = True
                pattern = note['pattern']
            self._publish_attempt_event(ATTEMPT_MOTION, 'moving',
                                        DiagnosticStatus.OK,
                                        pattern=pattern, via=str(via))
        except Exception as exc:  # noqa: BLE001 -- a notice never stops motion
            self.get_logger().warning('motion_start notice failed: %s' % (exc,))

    def _publish_attempt_event(self, event: str, message: str, level,
                               **fields: str) -> None:
        """One skills/attempt message (see `ATTEMPT_TOPIC`)."""
        if event == ATTEMPT_END:
            with self._motion_note_lock:
                self._motion_note = None
                self._attempt_end_sent = True
        msg = DiagnosticStatus()
        msg.name = event
        msg.hardware_id = 'skill_node'
        msg.level = level
        msg.message = message
        msg.values = [KeyValue(key=k, value=v) for k, v in fields.items()]
        self._attempt_pub.publish(msg)

    def _juggle_goal(self, goal_request):
        """``goal_callback``: accept iff `_start_pattern` compiles a
        schedule — the SAME no-motion refusal ladder the deleted
        the deleted columns-start/self-toss-start Trigger services
        ran. Runs on `_juggle_cbgroup`, not the tick/install pair's
        `_cbgroup`, so a second goal is rejected promptly even while a first
        goal's `_juggle_execute` is mid-wait on another thread."""
        gate = self._imu_gate_check()
        if not gate.allow:
            self.get_logger().error('jugglebot/juggle REJECTED: %s' % (gate.reason,))
            self._publish_attempt_event(
                ATTEMPT_REFUSED, str(gate.reason), DiagnosticStatus.WARN,
                pattern=str(getattr(goal_request, 'pattern', '')))
            return GoalResponse.REJECT
        result = self._start_pattern(goal_request)
        if not result.success:
            self.get_logger().error('jugglebot/juggle REJECTED: %s'
                                    % (result.message,))
            token = getattr(result, 'motion_token', None)
            moved = ({'moved': '1'} if token is not None
                     and self._disarm_motion_note(token) else {})
            self._publish_attempt_event(
                ATTEMPT_REFUSED, str(result.message), DiagnosticStatus.WARN,
                pattern=str(getattr(goal_request, 'pattern', '')), **moved)
            return GoalResponse.REJECT
        attempt = result.attempt
        # `apex_m_ball2` is an extra trailing key on a columns_highlow start
        # only; every other goal's event is unchanged.
        extra = ({'apex_m_ball2': '%.3f' % attempt['apex_m_ball2']}
                 if 'apex_m_ball2' in attempt else {})
        if attempt.get('step_deg') is not None:
            extra['step_deg'] = '%g' % attempt['step_deg']
        self._publish_attempt_event(
            ATTEMPT_START, 'accepted', DiagnosticStatus.OK,
            pattern=attempt['pattern'],
            n_throws=str(attempt['n_throws']),
            reload='1' if attempt['reload'] else '0',
            apex_m='%.3f' % attempt['apex_m'],
            separation_mm='%.1f' % attempt['separation_mm'],
            dwell_s='%.3f' % attempt['dwell_s'],
            **dict(extra, **({'angle_deg': '%g' % attempt['angle_deg']}
                            if attempt.get('angle_deg') is not None else {})))
        start = getattr(result, 'start_line', '')
        if start:
            self.get_logger().debug('jugglebot/juggle ACCEPTED: %s'
                                    % (result.message,))
            # dwell / separation the schedule was compiled with (goal field,
            # dwell falling back to the node parameter) — the hold-rung probe
            # reads them instead of inferring from goal order.
            # A trailing field only (the parsers search, never anchor the
            # end): Ball 2's Apex of a columns_highlow goal.
            # BUG-77: a one-ball self_toss prints the Site it throws at (the
            # node's `site_x_mm` / `site_y_mm`, set by hand between goals and
            # shown nowhere else before the first Memory row). Trailing, and
            # on that pattern only, so every other start line is unchanged.
            site = ''
            if attempt['pattern'] == 'self_toss':
                site = ' · site (%g, %g) mm' % (
                    float(self.get_parameter('site_x_mm').value),
                    float(self.get_parameter('site_y_mm').value))
            self.get_logger().info(
                '%s · dwell %.2f s · sep %g mm%s'
                % (start, attempt['dwell_s'], attempt['separation_mm'],
                   (' · angle %g deg' % attempt['angle_deg'])
                   if attempt.get('angle_deg') is not None else '')
                   + (' · apex2 %.2f m' % attempt['apex_m_ball2']
                      if 'apex_m_ball2' in attempt else '')
                   + (' · step %g deg' % attempt['step_deg']
                      if attempt.get('step_deg') is not None else '')
                   + site)
        else:
            self.get_logger().info('jugglebot/juggle ACCEPTED: %s'
                                   % (result.message,))
        return GoalResponse.ACCEPT

    def _on_platform_imu_status(self, msg) -> None:
        try:
            self._imu_gate.observe({kv.key: kv.value for kv in msg.values}, time.monotonic())
        except Exception:  # noqa: BLE001 -- the cache can never break the node
            pass

    def _imu_gate_check(self):
        """The one gate call for an Attempt start; never raises, fails open. A ceiling abort is left to the
        orchestrator's gate (same status, same rate limit): this node has no abort client by design."""
        try:
            return self._imu_gate.check('juggle', time.monotonic())
        except Exception:  # noqa: BLE001
            return imu_gate.GateDecision(True, '', False)

    def _juggle_cancel(self, goal_handle):
        """``cancel_callback``: always ACCEPTs — an operator cancel must
        always be able to end the running attempt (mirrors the deleted
        the deleted stop service's unconditional ``response.success = True``).
        Mirrors `reload_coordinator_node._cancel_callback`'s split: this
        callback only decides accept/reject; `_juggle_execute`'s wait loop
        is what actually calls `_stop_attempt` once it observes
        ``goal_handle.is_cancel_requested``."""
        return CancelResponse.ACCEPT

    def _offer_record(self, pattern: str, throws, caught,
                      end_code: str, drops: int = 0,
                      ball_caught: int = 0, scores=(), no_fit: int = 0,
                      feed_scores=()) -> Tuple[bool, str]:
        """Offer a finished Attempt to the records ledger (IDEA-3,
        `jugglebot/records.py`). Returns (beaten, the Pattern's record Catches
        as a string, '' when not known). Disabled when `records_path` is ''.
        A Feed (`reload`/`magazine`) is not juggling: it books its `drops`
        (FEAT-47, `rp.drop_count`) and never a record. `ball_caught` is the
        Catches that pair with `drops` (`rp.caught_count`, one shared base):
        the ledger's caught side, so an Attempt with catches and no drops
        still updates it. Never raises:
        it runs on the goal's own thread after the Result is built, a small
        local-file write, and any failure (a malformed ledger is never
        overwritten, `records.record_attempt`) is a WARN, not a goal fault.
        `scores` / `no_fit` / `feed_scores` are the Attempt's landing scores
        (IDEA-21, `rp.landing_scores`): written whether or not a record is
        beaten."""
        path = str(self.get_parameter('records_path').value or '')
        if not path:
            return False, ''
        try:
            tracked = str(
                self.get_parameter('records_tracked_path').value or '')
            if tracked:
                self._note_seeding(rtp.ensure_seeded(path, tracked))
            beaten, best = rec.record_attempt(path, rec.Attempt(
                when_local=time.strftime(rec.WHEN_FORMAT, time.localtime()),
                pattern=pattern, throws=int(throws), catches=int(caught),
                end_code=str(end_code),
                params=tuple(self._goal_record_params), drops=int(drops),
                caught=int(ball_caught),
                scores=tuple(float(x) for x in scores), no_fit=int(no_fit),
                feed_scores=tuple(float(x) for x in feed_scores)))
            if beaten:
                self.get_logger().info(
                    'records: NEW RECORD %s -- %d Catches in %d Throws (%s) '
                    'in %s (merged into docs/records.md at the debrief)'
                    % (pattern, int(caught), int(throws), end_code, path))
            if drops > 0:
                try:
                    total = rec.total_drops(path)
                except Exception:  # noqa: BLE001 -- the log line only
                    total = None
                self.get_logger().info(
                    'records: +%d drops (total %s)'
                    % (int(drops), '?' if total is None else total))
        except Exception as exc:  # noqa: BLE001 -- never the goal's fault
            self.get_logger().warning(
                'records: %s not updated for %s (%d/%d %s): %s'
                % (path, pattern, int(caught), int(throws), end_code, exc))
            return False, ''
        return beaten, str(best)

    def _juggle_execute(self, goal_handle):
        """``execute_callback``: :meth:`_juggle_execute_body` under an outer
        guard (BUG-97). Whatever raises while the Result is built, the action
        is ended (aborted, a clear message in the log), the goal-armed state
        is cleared and the pending-Result mark dropped, so the next request is
        not refused until a relaunch. The success path is the body unchanged."""
        with self._reload_lock:
            self._juggle_execute_active = True
            # Done before this callback started: the Result is still owed.
            if self._goal_done_event.is_set():
                self._goal_result_pending = True
        try:
            return self._juggle_execute_body(goal_handle)
        except Exception as exc:  # noqa: BLE001 -- the action must always end
            try:
                self.get_logger().error(
                    'jugglebot/juggle: building the Result raised %s: %s; '
                    'aborting the goal' % (type(exc).__name__, exc))
            except Exception:
                pass
            try:
                # Only when the attempt is still running (the raise was in
                # the wait loop): bring it to its rest tail. Never moves
                # anything on a finished attempt.
                if not self._goal_done_event.is_set():
                    self._stop_attempt()
            except Exception:
                pass
            try:
                goal_handle.abort()
            except Exception:
                pass
            try:
                # Every accepted goal ends with ATTEMPT_END, this path too
                # (Record each Attempt stops the camera on it).
                if not self._attempt_end_sent:
                    self._publish_attempt_event(
                        ATTEMPT_END, 'ERROR', DiagnosticStatus.ERROR,
                        pattern=str(getattr(goal_handle.request, 'pattern', '')),
                        outcome='ERROR', throws='0', caught='0',
                        record_beaten='0', record_catches='')
            except Exception:
                pass
            with self._reload_lock:
                if self._goal_done_event.is_set():
                    self._goal_armed = False
            result = Juggle.Result()
            result.outcome = 'ERROR'
            result.success = False
            return result
        finally:
            with self._reload_lock:
                self._goal_result_pending = False
                self._juggle_execute_active = False

    def _juggle_execute_body(self, goal_handle):
        """``execute_callback``: wait for the attempt `_juggle_goal` already
        started (through `_start_pattern`) to finish, publishing feedback at
        <= `_FEEDBACK_HZ`, and return the `Juggle.Result`.

        Does NOT tick — the 40 Hz timer (`_on_tick`, `_cbgroup`) is the only
        dispatcher; this callback only waits on `_goal_done_event` (set by
        `_on_tick`'s `_maybe_signal_goal_done` the instant the attempt is
        truly idle — see that method's docstring for why "truly idle" is
        not just "`_executor is None`"). A cancel calls `_stop_attempt` (the
        deleted stop-service body) and then keeps waiting on the SAME
        event — a cancel does not itself end the attempt this tick (every
        segment is rest-terminal, `_stop_attempt`'s own docstring), it only
        starts the rest tail that will.
        """
        result = Juggle.Result()
        feedback = Juggle.Feedback()
        cancelled = False
        period_s = 1.0 / _FEEDBACK_HZ
        while not self._goal_done_event.wait(timeout=period_s):
            if goal_handle.is_cancel_requested and not cancelled:
                cancelled = True
                self._stop_attempt()
            if not rclpy.ok():
                break
            feedback.phase = 'RUNNING'
            feedback.throw_index, feedback.caught = rp.summarise(
                self._goal_reports)
            goal_handle.publish_feedback(feedback)
        end_code = self._goal_end_code
        outcome = 'STOPPED' if end_code == 'STOPPED' else (end_code or 'COMPLETED')
        result.outcome = outcome
        result.success = bool(outcome in ('COMPLETED', 'THROWN'))
        pattern = str(goal_handle.request.pattern)
        # FEAT-48 (owner, 2026-11-11): a Throw lost to an EMPTY Cup has no
        # ThrowReport but IS a Throw -- M counts it, N does not. The same
        # recorded fact `drop_count` takes below (`_goal_missed_catches`),
        # so the end line, this Result, the Attempt event and the ledger
        # agree. A missed Feed is NOT added (M counts Jugglebot's Throws).
        missed_catches = (0 if pattern == 'magazine'
                          else int(self._goal_missed_catches))
        # From the ThrowReports, never by parsing log text; `per_throw` is
        # each throw's operator line.
        result.throws, result.caught = rp.summarise(
            self._goal_reports, missed_catches=missed_catches)
        result.per_throw = list(self._goal_outcome_lines)
        hc_line = ''
        if pattern in _HC_LABELS:
            # PWAY-11 P2 U5b: the Throws are a PERSON's, booked on their own
            # (`SkillExecutor.human_caught` / `missed_human_catches`), never
            # as Feeds: planned / confirmed seated here, the rest abstained.
            hc_n = int(self._goal_human_claimed)
            hc_c = int(self._goal_human_caught)
            hc_m = int(self._goal_human_missed)
            hc_r = int(self._goal_human_refused)
            result.throws, result.caught = hc_n, hc_c
            # The leading 'C of N human Throws caught, M missed, X not
            # confirmed' is read by tests and Sitting sheets: the refused
            # count (2026-12-06) is appended, never inserted before it.
            hc_line = ('human_catch result: %d of %d human Throws caught, %d '
                       'missed, %d not confirmed (cup history blind or the '
                       'Attempt ended first), %d refused by the planner '
                       '(nothing moved); not counted as Feeds'
                       % (hc_c, hc_n, hc_m,
                          max(0, hc_n - hc_c - hc_m - hc_r), hc_r))
            if pattern == 'human_exchange':
                hc_line += '; ' + self._hx_result_text(hc_c)
            result.per_throw = list(result.per_throw) + [hc_line]
            self._log_at('INFO', hc_line)
        # The ledger counts an unverifiable final Catch (TKT-42, option 2);
        # the Result above and the end line keep the operator's tally. Only a
        # COMPLETED goal, and only a row with a landing (TKT-44).
        rec_throws, rec_caught = rp.record_counts(
            self._goal_reports, outcome, missed_catches=missed_catches)
        if pattern in _HC_LABELS:
            # the ledger row: Throws the planner ACCEPTED (claimed minus
            # refused with nothing moved, owner decision 2026-12-06) /
            # Catches confirmed seated. The Result and its line above keep N.
            rec_throws = max(0, int(result.throws)
                             - int(self._goal_human_refused))
            rec_caught = result.caught
        # Drops to date (FEAT-47): each unreleased-or-uncaught Throw, plus a
        # Ball Butler Feed that missed the Cup (the executor's
        # `missed_feed_catches`, captured at retire as `_goal_feed_missed`; a
        # Feed miss ends the Attempt MISSED_CATCH with no ThrowReport), plus
        # each Throw lost to an EMPTY Cup (`missed_catch_drops`, captured as
        # `_goal_missed_catches`): that verdict drops the ball's outcome rows,
        # so the lost Throw has no ThrowReport either. A Throw that never
        # released (ABORTED_NO_RELEASE, DROPPED_SURVIVOR_STOPPED) is NOT a
        # drop: it is not shown to have been thrown.
        # (BUG-33: an empty-Cup Throw now ends MISSED_CATCH instead of
        # ABORTED_NO_RELEASE and is booked exactly the same: no counter moves.)
        # A `magazine` run books ZERO drops, always (owner, TKT-64): its Throw
        # goes from Jugglebot into Ball Butler's magazine and nothing is meant
        # to catch it, so it is never a drop (its one ThrowReport is a
        # placeholder, `_magazine_finish`, caught=False). The Feed that
        # precedes it is a separate `reload` goal on the executor path, which
        # is counted there.
        feed_missed = int(self._goal_feed_missed)
        drops = (0 if pattern == 'magazine'
                 else rp.drop_count(self._goal_reports,
                                    feed_missed=feed_missed,
                                    missed_catches=missed_catches))
        # The caught side, one base with `drops` (`rp.caught_count`): the
        # Catches of the same balls, plus the Ball Butler Feeds that seated
        # (a Feed has no ThrowReport, so there is no double count). A
        # `magazine` run books 0 caught as it books 0 drops.
        ball_caught = (0 if pattern == 'magazine'
                       else rp.caught_count(
                           self._goal_reports,
                           feeds_caught=int(self._goal_feeds_caught)))
        if missed_catches and pattern != 'magazine':
            try:
                self.get_logger().info(
                    'records: %d lost Throw(s) (cup EMPTY) counted as drops '
                    '(%s)' % (missed_catches, pattern))
            except Exception:
                pass
        # Landing scores (IDEA-21, owner's decision in TKT-63): a Throw's
        # score is the distance of the Fit's landing from its target Site.
        # A `magazine` Throw is never a catch target (TKT-64): no score.
        try:
            if pattern == 'magazine':
                scores, no_fit = [], 0
            else:
                # TKT-66 (b): the same base as `rec_throws` above, so scored
                # plus no_fit equals the ledger's Throws: a Throw lost to an
                # EMPTY Cup (FEAT-48) is "without a Fit", and the unverified
                # final Catch `record_counts` adds is scored.
                scores, no_fit = rp.record_landing_scores(
                    self._goal_reports, outcome,
                    missed_catches=missed_catches)
            feed_scores = list(self._goal_feed_scores)
        except Exception:  # noqa: BLE001 -- a score never faults the goal
            scores, no_fit, feed_scores = [], 0, []
        beaten, record_catches = self._offer_record(
            pattern, rec_throws, rec_caught, outcome, drops=drops,
            ball_caught=ball_caught, scores=scores, no_fit=no_fit,
            feed_scores=feed_scores)
        self._publish_attempt_event(
            ATTEMPT_END, outcome,
            DiagnosticStatus.OK if outcome in ('COMPLETED', 'STOPPED')
            else DiagnosticStatus.WARN,
            pattern=pattern,
            outcome=outcome, throws=str(result.throws),
            caught=str(result.caught),
            record_beaten='1' if beaten else '0',
            record_catches=record_catches)
        if cancelled:
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _svc_nominate(self, request, response):
        """``skills/nominate`` (P3b): a dry-run nomination of a Juggle
        request, in the ``jugglebot/juggle_request`` grammar plus the two
        optional keys ``apex_m_ball2=``, ``columns_angle_deg=``, (JP-11
        ``columns_rotating``) ``step_deg=`` and (``human_catch``, FEAT-74 P6)
        ``tilt_deg=`` / ``tilt_az_deg=`` / ``banking_scale=``, where a
        present 0 is 0, not the default (each
        overrides the node parameter of the same name for THIS nomination
        only; nothing is written). Blank / 0 fields fall back to the node
        parameters (a zero ``dwell_s`` the Pattern's default dwell) exactly as a
        goal's zero fields do. ``chained=1`` (human_exchange, joined on, own-
        Throw window off; I-EXCH-5) appends the chained walk's summary line
        and every refused (cell, Delta, latency) after the joined cells
        (``nominate.chained_reply_lines``, the FULL grid, about 15-20 s idle;
        its refusals do not change ``success``). Reply: ``success`` =
        viable, ``message`` = the one-line summary, then one refusal line per
        line. Never moves anything, never touches ``_executor``, runs while
        own callback group. While an Attempt is running (the predicate
        :meth:`_refuse_if_running` uses) it answers at once WITHOUT
        nominating and without reading the cache: a 1-5 s in-process solve
        would contend for the GIL with the tick. The cup / lane checks are
        NOT part of it: they are plant state, not configuration."""
        busy = self._refuse_if_running(SimpleNamespace(success=None,
                                                       message=None))
        if busy is not None:
            response.success = False
            response.message = ('nomination unavailable: an Attempt is '
                                'running (ask again when it has ended)')
            self.get_logger().debug(response.message)
            return response
        try:
            pattern, vals = jr.parse_juggle_request(
                request.data, extra_keys=jr.NOMINATE_EXTRA_FIELDS)
        except ValueError as exc:
            response.success = False
            response.message = ('nominate request refused: %s in %r'
                                % (exc, request.data))
            return response
        if pattern not in self._PATTERNS:
            response.success = False
            response.message = ('refused: pattern %r is not one of %s'
                                % (pattern, self._PATTERNS))
            return response
        hc_keys = sorted(k for k in ('tilt_deg', 'tilt_az_deg',
                                     'banking_scale') if k in vals)
        if hc_keys and pattern != 'human_catch':
            # FEAT-74 P6: accepted and ignored would read as if a Tilt applied
            response.success = False
            response.message = ('nominate request refused: %s %s only for '
                                'human_catch, not %s, in %r'
                                % (', '.join(hc_keys),
                                   'applies' if len(hc_keys) == 1 else 'apply',
                                   pattern, request.data))
            return response
        hx_keys = sorted(k for k in ('joined', 'tail_s', 'chained')
                         if k in vals)
        if hx_keys and pattern != 'human_exchange':
            response.success = False
            response.message = ('nominate request refused: %s only for '
                                'human_exchange, not %s, in %r'
                                % (', '.join(hx_keys), pattern, request.data))
            return response
        hx_over = {}
        if pattern == 'human_exchange':
            # I-EXCH-2 rehearsal: joined=1 nominates the joined Throw;
            # under it dwell_s= is its Catch-to-release and tail_s= its
            # SETTLE tail (both refused without joined)
            if 'joined' in vals:
                hx_over['joined'] = bool(int(vals['joined']))
            joined_on = bool(hx_over.get('joined', self.get_parameter(
                'human_exchange_joined').value))
            if joined_on and float(vals.get('dwell_s', 0.0) or 0.0) > 0.0:
                hx_over['joined_dwell_s'] = float(vals['dwell_s'])
            if 'tail_s' in vals:
                if not joined_on:
                    response.success = False
                    response.message = ('nominate request refused: tail_s '
                                        'is the joined Throw\'s SETTLE tail; '
                                        'add joined=1, in %r'
                                        % (request.data,))
                    return response
                hx_over['joined_rest_tail_s'] = float(vals['tail_s'])
            if 'chained' in vals:
                # I-EXCH-5 rehearsal: chained=1 also walks the chained
                # exchange (the config refuses it without joined or with
                # the own-Throw window on: said here, before any solve)
                hx_over['chained'] = bool(int(vals['chained']))
                try:
                    self._hx_config(hx_over)
                except (ValueError, TypeError) as exc:
                    response.success = False
                    response.message = ('nominate request refused: chained=1 '
                                        'needs joined=1 (or the parameter) '
                                        'and human_exchange_own_throw_window '
                                        'false (%s), in %r'
                                        % (exc, request.data))
                    return response
        if pattern in nom.NOT_NOMINATED_PATTERNS:
            response.success = True
            response.message = ('%s: not nominated (%s); goal acceptance '
                                'does not nominate it'
                                % (pattern, nom.NOT_NOMINATED_PATTERNS[pattern]))
            return response
        self._warn_if_release_shape_unconfirmed('skills/nominate')
        apex_m = (vals.get('apex_m', 0.0)
                  or float(self.get_parameter('apex_m').value))
        separation_mm = (vals.get('separation_mm', 0.0)
                         or float(self.get_parameter('separation_mm').value))
        dwell_s = (vals.get('dwell_s', 0.0)
                   or _pattern_default_dwell_s(pattern))
        apex_m_ball2 = None
        angle_deg = 0.0
        polygon_n = None
        orbit_n = None
        step_deg = None
        n_nom = None
        feed_site = None
        refusal = None
        if pattern == 'columns_rotating':
            step_deg = (vals.get('step_deg', 0.0)
                        or float(self.get_parameter('columns_step_deg').value))
            refusal = self._rotating_refusal(
                step_deg, apex_m, separation_mm, dwell_s)
            n_nom = int(vals.get('num_cycles', 0)
                        or self.get_parameter('n_throws').value)
        elif pattern == 'columns_highlow':
            apex_m_ball2 = (vals.get('apex_m_ball2', 0.0)
                            or float(self.get_parameter('apex_m_ball2').value))
            res_ = self._highlow_refusal(apex_m, apex_m_ball2)
            refusal = None if res_ is None else res_.message
        elif pattern == 'polygon_walk':
            polygon_n = int(vals.get('polygon_n', 0)
                            or self.get_parameter('polygon_n').value)
        elif pattern == 'centre_orbit':
            orbit_n = int(vals.get('orbit_n', 0)
                          or self.get_parameter('orbit_n').value)
        elif pattern == 'columns_turned':
            angle_deg = (vals.get('columns_angle_deg', 0.0)
                         or float(self.get_parameter('columns_angle_deg').value))
            refusal = self._turned_refusal(angle_deg)
            if refusal is None:
                feed_site, refusal = self._turned_feed_site_name(
                    separation_mm, angle_deg)
        if refusal is None:
            offset_mm = self._landing_offset_mm()
            refusal = nom.landing_offset_refusal(
                offset_mm[0], offset_mm[1],
                float(self.get_parameter('learner_lateral_authority_mm').value),
                pattern=pattern)
        if refusal is not None:
            response.success = False
            response.message = refusal
            return response
        # `_refuse_if_running` above answered 'unavailable' for any live or
        # starting goal, so this branch only runs with no Attempt: the one
        # place the second (re-aim) figure is walked (BUG-73).
        res = self._nominate(self._nomination_config(
            pattern, apex_m, separation_mm, dwell_s,
            apex_m_ball2=apex_m_ball2, angle_deg=angle_deg,
            feed_site=feed_site, polygon_n=polygon_n, orbit_n=orbit_n,
            step_deg=step_deg, n_throws=n_nom,
            hc_overrides={k: vals[k] for k in ('tilt_deg', 'tilt_az_deg',
                                               'banking_scale')
                          if k in vals},
            hx_overrides=hx_over),
            with_aim=True)
        response.success = res.ok
        response.message = '\n'.join([res.summary] + (
            [] if res.ok else list(res.lines)) + [
                # I-EXCH-2: every joined cell, passed or refused, with its
                # Catch-to-release, release Tilt and margin
                '%s %s' % ('OK' if v.ok else 'REFUSED', v.message)
                for v in getattr(getattr(res, 'report', None), 'verdicts',
                                 None) or ()
                if v.idx >= 200 and str(v.message).startswith('joined ')])
        if hx_over.get('chained'):
            # I-EXCH-5: the chained walk on the real planner, every refusal
            # at once (a separate walk: it never gates the goal accept)
            try:
                hx_c = self._hx_config(hx_over)
                config_c = self._nomination_config(
                    pattern, apex_m, separation_mm, dwell_s,
                    hx_overrides=hx_over)
                pat_c = nom.build_pattern(config_c)
                response.message += '\n' + '\n'.join(nom.chained_reply_lines(
                    hx_c, pat_c.sites[0].catch_site_mm()[:2],
                    self._nomination_limits(), nom._default_geom(),
                    nom.segment_config(config_c)))
            except Exception as exc:  # noqa: BLE001 -- a call must be answered
                response.success = False
                response.message += ('\nchained walk failed: %s: %s'
                                     % (type(exc).__name__, exc))
        self.get_logger().debug(
            'skills/nominate %r: %s (%.1f s)' % (request.data, res.summary,
                                                 res.seconds))
        return response

    def _svc_check(self, request, response):
        """``skills/check`` (item 8): every current R3 precondition-ladder
        refusal at once, plus the nomination status and the
        session-start frame check (`_frame_check_error`, plan
        `cup-contact-contract.md` § 1) — the dress-rehearsal runsheet calls
        this before any powered attempt (Rigor: "make gates report every
        refusal at once", plan Workflow Rules). Never moves the platform and
        never touches ``_executor``.
        """
        now = self.get_clock().now().nanoseconds / 1e9
        obs = self._observations(now)
        # `launch=True`: a self-toss attempt's opening THROW carries every
        # row this ladder has, so rehearsing with it reports the widest set.
        # The retired `fresh_origin=` argument is gone with the hand-position
        # row it gated (2026-09-16) — a fresh origin now RECONCILES its hand
        # seed in `trajectory_node._cycle_start_state` instead of refusing.
        codes = precondition_refusals(obs, launch=True)
        ok = True
        lines = []
        if codes:
            ok = False
            lines.append('ladder REFUSED: %s' % (', '.join(codes),))
        else:
            lines.append('ladder OK')
        # The cup as the goal-ACCEPT possession check sees it (owner ask,
        # 2026-10-14): REPORTED, not gated here -- whether SEATED or EMPTY is
        # right depends on the pattern (`accept_cup_decision`); the
        # ladder line above already carries UNKNOWN/NO_BALL for a throw.
        cup_evidence, cup_age_s, cup_why = self._cup_state()
        if cup_age_s is None:
            lines.append('cup: %s (no /hand_telemetry yet)' % (cup_evidence,))
        else:
            lines.append('cup: %s (age %d ms)%s'
                         % (cup_evidence, round(cup_age_s * 1e3),
                            (' -- %s' % (cup_why,)) if cup_why else ''))
        # The hand's POSITION is REPORTED, never gated (2026-09-16): a hand
        # away from home is a thing the opening REST carries there, and the
        # rehearsal's job is to let the operator SEE it — and now also SEE the
        # period that homing will take, which is the one number a displaced
        # hand changes about the schedule (2026-09-18). Reported against
        # `sites.REST_HAND_REV`, the home a schedule actually starts from, not
        # against the bridge's ACTIVATE park: measuring the start against the
        # park is exactly what refused every attempt after the first. `pos_cmd`
        # is the bridge's own echo and is the channel that went stale in the
        # 2026-09-16 sitting — named next to `pos_meas` so a disagreement is
        # visible rather than inferred.
        lines.append(
            'hand pos_meas %+.4f rev (home %+.4f rev, cup %.1f mm), bridge '
            'echo pos_cmd %+.4f rev — REPORTED, not gated: the opening REST '
            'plans from the MEASURED hand and would take %.2f s to home it'
            % (self._hand_pos_meas, REST_HAND_REV, REST_CUP_Z_MM,
               self._hand_pos_cmd, floor_lift_s(self._hand_pos_meas)))
        # Session-start mocap-vs-commanded frame check (plan
        # `cup-contact-contract.md` § 1), same string and the same
        # fail-closed semantics as the start paths (`_run_columns` and
        # `_run_one_ball` both gate on this beside their own
        # `_opening_rest_period` check, R5 — columns gained an opening REST
        # of its own and no longer has a separate `_hand_home_error`
        # check): a refusal the operator would
        # meet at `start_*` must be reported by the dry-run path too (UH-3,
        # 2026-09-06 — "make gates report every refusal at once"), not
        # discovered only on the powered robot. `learner_lateral_authority_mm
        # == 0` (an explicit re-pin, no longer the default since 2026-09-21)
        # never refuses on this — nothing here needs protecting when
        # authority is pinned — so it is reported as an informational line
        # carrying the measured offset instead.
        frame_err = self._frame_check_error()
        if frame_err:
            ok = False
            lines.append(frame_err)
        else:
            frame_result = self._frame_check()
            authority_mm = float(
                self.get_parameter('learner_lateral_authority_mm').value)
            if authority_mm <= 0.0:
                lines.append(
                    'frame check: %s (informational — '
                    'learner_lateral_authority_mm=0)'
                    % (frame_result.detail if frame_result.evaluable
                       else 'cannot evaluate — %s' % (frame_result.detail,)))
            else:
                lines.append('frame check OK: %s' % (frame_result.detail,))
        # Goal ACCEPTANCE is decided by nomination (P3b): the Pattern's nominal
        # Segments planned and gated for real at the live Sitting limits, no
        # offline box. One line per configuration this check has always
        # reported (self-toss at the node's Site, the hop at the node's
        # separation, the oval at the node parameters), every refusal at once.
        check_apex_m = float(self.get_parameter('apex_m').value)
        sep_mm = float(self.get_parameter('separation_mm').value)
        lines.append('planner_mode: %s' % self._planner_mode())
        lines.append('carry_zvd: %s' % str(self._carry_zvd()).lower())
        running = self._refuse_if_running(SimpleNamespace(success=None,
                                                          message=None))
        if running is not None:
            # A solve would contend for the GIL with the tick (as in
            # `skills/nominate`): say so, leave `ok` to the other lines.
            lines.append('nomination: not evaluated (an Attempt is running)')
        for name in (() if running is not None
                     else ('self_toss', 'hop', 'oval_1ball')):
            res = self._nominate(self._nomination_config(
                name, check_apex_m, sep_mm, _pattern_default_dwell_s(name)))
            line = re.sub(r'^nomination (OK|REFUSED)',
                          r'nomination %s: \1' % name, res.summary)
            if res.ok:
                lines.append(line)
            elif name == 'oval_1ball' and res.report is not None:
                # The oval is optional (as it was under the retired box: "not swept ...
                # informational"): a node that never flies it must not be
                # failed by it. A Site OUTSIDE the workspace still fails
                # (that was a refusal before too).
                lines.append(line + ' (informational: the oval is optional)')
            else:
                ok = False
                lines.append(line)
        lines.append(
            'admissibility: acceptance is decided by nomination (a real plan '
            'of the Pattern at the live limits); online check on the command '
            'path (margin 0.9, Leg acceleration 0.94, early_command=%s)'
            % (str(bool(self.get_parameter(
                'admissibility_early_command').value)).lower(),))
        response.success = ok
        response.message = '; '.join(lines)
        if ok:
            self.get_logger().info('skills/check: %s' % (response.message,))
        else:
            self.get_logger().warning('skills/check: %s' % (response.message,))
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SkillNode()
    # ── MultiThreadedExecutor, not plain spin ─────────────────────────────
    # `_installer` blocks the tick timer in `_wait_future`'s poll loop,
    # waiting for THIS node's own install-client response — a response only
    # the executor can deliver. Under `rclpy.spin` (single-threaded) the same
    # thread that is busy-waiting is the only thread that could ever process
    # it: every install times out, forever (found 2026-09-13 by reading, never
    # exercised live). Two threads is what unblocks it: the client and the
    # tick timer share a `ReentrantCallbackGroup` (`SkillNode.__init__`), and
    # a MultiThreadedExecutor with more than one thread lets the response be
    # processed on a thread OTHER than the one blocked in the tick. The tick
    # itself is guarded against re-entering its own dispatch (`_on_tick`'s
    # `_tick_lock`), so extra threads cannot start a second install.
    # A third thread (finding 4, R3 audit, 2026-09-13) is for the
    # subscriptions' own `MutuallyExclusiveCallbackGroup` (`SkillNode.
    # __init__`'s `_sub_cbgroup`): with only two threads, both could be
    # occupied by the reentrant install-client/tick pair while a blocked
    # service call (`_prelevel`) starves every subscription callback.
    # A fourth (R4 owner decision D3, U5) is for the Juggle action's OWN
    # `_juggle_cbgroup`: `_juggle_goal` (a goal accept) and `_juggle_execute`
    # (an accepted goal's wait/feedback loop) both need to run concurrently
    # with each other (a second goal must be rejectable while the first is
    # still executing) AND with the tick — without a fourth thread the three
    # existing threads could all be occupied (tick, a blocked install
    # response, a blocked subscription) while `_juggle_goal` waits for one to
    # free up, which would delay every goal accept behind whatever the other
    # three threads are doing.
    # 2026-10-11 (sitting 7 re-fly): FOUR is NOT enough on its own -- all four
    # pool threads were blocked (tick polling the BB call, tick polling the
    # REST install, the announcement callback waiting `_tick_lock`, the Juggle
    # execute loop) and nobody could dispatch the service responses. The
    # number of blockers is unbounded (the Reentrant 25 ms timer takes another
    # thread per fire), so response delivery is moved OFF this pool: every
    # waited client lives on `node._client_node`, spun below on its own
    # SingleThreadedExecutor in a daemon thread. num_threads stays 4.
    # 2026-11-06 (P3b): a FIFTH for `skills/nominate`'s own callback group --
    # a nomination solve takes seconds on its thread and must not cost the
    # other four (tick / Juggle / subscriptions / install responses) one.
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    client_executor = SingleThreadedExecutor()
    client_executor.add_node(node._client_node)
    client_thread = threading.Thread(
        target=client_executor.spin, name='skill_node_clients', daemon=True)
    client_thread.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            client_executor.shutdown()
        except Exception:  # noqa: BLE001 — shutdown must stay quiet
            pass
        # Foxy destroys the node before the action server is garbage-collected;
        # ActionServer.__del__ then raises InvalidHandle at exit. Destroy it
        # first (a second destroy is harmless).
        try:
            node._juggle_action.destroy()
        except Exception:  # noqa: BLE001 — shutdown must stay quiet
            pass
        try:
            node._client_node.destroy_node()
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
