"""Teensy can-bridge ROS 2 node — UDP-sourced mirror of ``can_node.py``.

This is the can-bridge successor to ``can_node.py``: it exposes the
same observable surface (robot state, hand telemetry, link/fault health) but
sources everything from the can-bridge Teensy over the dedicated UDP link
(``teensy_link``) instead of socketcan. ``can_node`` was DELETED in
the SocketCAN decommission (2026-07-06; see
logbook/2026-07-06-phase13-socketcan-decommission.md) — the many
``can_node.py:NNN`` parity
citations throughout this file refer to the last pre-deletion revision in git
history (the capability mapping lives in
``ros_ws/docs/can-node-teensy-parity.md``). The bridge owns the
**production topic/service names** directly (legs/hand promoted off the
side-by-side ``/teensy/*`` namespace during the leg/hand cutover; BB + cone in a later cutover).

Safety invariants this node upholds (non-negotiable):

* **``mpc_active`` defaults to 0.** The J→T heartbeat carries ``flags=0``
  (``mpc_active`` clear) on every startup path. The ONLY 0→1 path is the
  ``/set_setpoint_output`` service's stream-then-arm pre-check
  (ARMING_CONTRACT A1; automatic on ACTIVE entry via the orchestrator, A2).
  The old ``~enable_setpoint_output`` boot-arm is retained but INERT (loud
  ERROR — it armed with zero preconditions, the arm-before-stream trap).
  While disabled, no ``Setpoint`` frame is ever sent and the Teensy will not
  enable leg output. There is no code path through ``__init__`` that sets
  ``mpc_active`` at all.
* **Never command a dead link.** The link health monitor (Commit 2) mirrors
  ``can_node._watchdog_check``'s deferred-stow latch
  (``logbook/2026-05-19-can-loss-fault-response-safety-inversion.md``): it does
  not command the Teensy while the link is down; a stow is deferred to confirmed
  reconnect.

Threading model: the :class:`TeensyLinkClient` RX thread decodes frames and
invokes our callbacks. Those callbacks are kept short — they only stash the
latest decoded frame under a lock. All ROS publishing happens on the executor
thread via timers, mirroring ``can_node``'s "poll on one thread, publish on a
timer" split. This respects the teensy_link callback contract ("keep them fast;
enqueue heavy work").

Build order: Commit 1 adds the read side (this file). Commit 2 adds the link
watchdog + deferred-stow latch. Commit 3 adds the gated setpoint downlink.
Commit 4 adds the RPC service surface. Each is a separate, test-gated commit.
"""

from __future__ import annotations

import hashlib
import math
import os
import re
import struct
import queue
import threading
from types import SimpleNamespace
import time
from collections import deque, namedtuple

import quaternion  # numpy-quaternion; same library can_node uses for tilt→quat

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.logging import LoggingSeverity

from jugglebot_interfaces.msg import (
    BallButlerHeartbeat,
    CatchEvent,
    CatchingConeHeartbeat,
    HandFanStatus,
    HandTelemetryMessage,
    MotorStateSingle,
    RobotState,
    SetMotorVelCurrLimitsMessage,
    WaveCameraHeartbeat,
    WaveRecordEvent,
)
from jugglebot_interfaces.srv import (
    ODriveCommandService,
    SetFloat,
    SetHandFan,
    SetHandGains,
    SetString,
    ActivateOrDeactivate,
    GetTiltReadingService,
)
from jugglebot_interfaces.action import BallButlerThrowCmd, HomeMotors
from geometry_msgs.msg import Quaternion
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from std_msgs.msg import Float32MultiArray, Float64MultiArray
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger, SetBool
from rcl_interfaces.msg import SetParametersResult

from teensy_link import (
    TeensyLinkClient,
    RpcClient,
    RpcServer,
    TimeOfDayServer,
    RpcMethod,
    RpcError,
    MsgType,
    LinkState,
    BusHealth,
    FaultState,
    HeartbeatT2J,
    Telemetry,
    Diagnostic,
    Profile,
    ConeFrame,
    CmdResultFrame,
    BbAxisEstimates,
    BbYawEstimate,
    LegCmd,
    PlatformFrame,
    HandCmdEcho,
    HandSensor,
    CanErrors,
    BridgeTxDiag,
    LegClampDiag,
    BridgeIdentity,
    ClockDiag,
    CacheDiag,
    RingDiag,
)
from teensy_link import protocol as p
from teensy_link.bridge_stamp import bridge_stamp_or_none
from teensy_link import activate as activate_mod
from teensy_link import rpc_args
from teensy_link.rpc import HandMoveToUnavailable, RpcTimeout
from teensy_link.fault_logic import LinkLossLatch
from jugglebot import stream_tuning as _tuning
from jugglebot import can_bus_log as _can_log
from jugglebot import timer_merge as _timer_merge
from teensy_link.gap_monitor import (
    EMPTY_STATS, GapStats, HAND_C1_COVER_MS, RX_AGE_EDGES_MS, SCHED_COVER_LEG_MS,
    SCHED_COVER_MS, SCHED_COVER_SPAN_MS,
    DownlinkLossTracker, EpisodeLatch, GapTracker, StallRing)
from teensy_link.hand_feedback_watch import HandFeedbackWatch
from teensy_link import ladder_event as _ladder_event   # FW 57 LADDER_EVENT decode + ladder state readers
from teensy_link import stop_event as _stop_event   # FW 56 (the stall work, formerly called FW 54) STOP_EVENT decode (forwarder relay)
from jugglebot import platform_imu_gate as _imu_gate
from jugglebot.reference_loss import ReferenceLossWatch
from jugglebot.state_machine import leg_idle_blockers
from jugglebot.leg_reference import shutdown_standing_text
from teensy_link.platform_imu import (PlatformImuService, UploadConfig as _ImuUploadConfig,
                                      format_upload_end as _imu_format_upload_end,
                                      read_gap_check as _imu_read_gap_check,
                                      BRIDGE_ARMED_MIN_GAP_10US as _IMU_ARMED_MIN_GAP_10US)
from teensy_link.platform_imu_capture import ImuCaptureWriter
from teensy_link.setpoint_pump import SetpointPump, FLAG_HAS_HAND, HAND_FF_GAIN_MAX
from teensy_link.stop_record import StopRecordLog
from teensy_link.encoder_search import (
    EncoderSearch, AxisStatus, AXIS_STATE_ENCODER_INDEX_SEARCH,
)
from teensy_link.homing import (
    HomingMonitor, AxisStatus as HomingAxisStatus,
)
from teensy_link.activate import (
    ActivateMonitor, AxisStatus as ActivateAxisStatus,
    DIAG_FLAG_LEG_HELD, DIAG_FLAG_RIG_BENCH,
    REASON_HELD as ACTIVATE_REASON_HELD, REASON_RETURNED as ACTIVATE_REASON_RETURNED,
)
from teensy_link.deactivate import (
    DeactivateMonitor, AxisStatus as DeactivateAxisStatus,
)
from jugglebot.can import catching_cone
from jugglebot.can.ball_butler_status import BallButlerStatus
from jugglebot.can import odrive
from jugglebot.can import wave_camera
from jugglebot.can import camera_auto_record
from jugglebot.can.motor_state import MotorStateTracker
from jugglebot import mocap_status as mocap_st
import jugglebot.hardware_config as hw
import jugglebot.protocol_config as proto
from jugglebot.motion import hand_jam as hj
from jugglebot.hand_capture import HandCaptureWriter  # TEMPORARY (BUG-57 diagnostic capture)


#: /cache_diag WARN threshold on the per-axis encoder-cache age FLOOR
#: (``CacheDiag.age_min_us``), microseconds.
#:
#: The floor is what the bridge-temporal investigation is hunting: between two
#: ODrive ``get_encoder_estimate`` broadcasts the cache age ramps from ~0 to one
#: broadcast period (a few ms), so a healthy floor sits near zero at ANY uptime,
#: and a floor of tens or hundreds of ms means the cache is not being written.
#:
#: 20 ms is chosen from both ends rather than picked round. Below: it is several
#: times the broadcast period, so ordinary jitter, a missed frame or a late
#: telemetry tick cannot reach it. Above: the firmware's own feedback-staleness
#: guard (``canbridge_config.h MOTOR_FB_STALENESS_US``) fires at 150 ms and
#: suppresses commands, so this WARNs at roughly a seventh of the level at which
#: the bridge would already be defending itself — early enough to be a warning
#: rather than a post-mortem, which is the entire class this arc exists to close
#: ("command-latency drift is invisible until a session is already degraded").
#: The 290-340 ms lag S1 measured is an order of magnitude above it.
#:
#: ADVISORY ONLY: this sets a DiagnosticStatus level on an instrumentation
#: topic. Nothing gates, refuses or actuates on it.
CACHE_AGE_FLOOR_WARN_US = 20_000

#: ``CacheDiag`` age fields saturate here rather than wrapping (u32 max, ~71.6
#: min). Also what an axis that has never been cached reports — read
#: ``seen_mask`` before treating the rail as staleness.
CACHE_AGE_SATURATED_US = 0xFFFF_FFFF

#: /ring_diag WARN threshold on the CAN RX-ring LEAK — the number of frames the
#: ring is holding that its own ``_available`` counter does not know about
#: (``true_depth - avail_reported``, sampled immediately after the drain loop, so
#: ``_available`` is 0 by definition at that instant and the residue IS the leak).
#:
#: 2 rather than 0, and the choice is the whole calibration. The probe is taken
#: from task context while the CAN ISR can push concurrently, and the accessor's
#: read ordering makes that skew UNDER-reporting: a concurrent push advances
#: tail and ``_available`` together, so reading head/tail first and
#: ``_available`` last can only make the reported leak SMALLER than the truth,
#: never larger (see ``Circular_Buffer::probe``; the node's negative-leak clamp
#: is the same property from the other side). So a reported leak of 1 is already
#: a real stranded frame. The one over-reporting path is the full-ring overwrite
#: edge (the ISR's head advance straddling the h/t reads) — reachable only with
#: the ring at 256/256, i.e. long after any threshold fired. 2 keeps one frame
#: of margin against that edge while conceding nothing that matters: an analyst
#: must still treat 1 as real. The predicted signature is not marginal: a ratcheting leak
#: saturates the 256-slot ring, i.e. two orders of magnitude above this line.
#:
#: ADVISORY ONLY: this sets a DiagnosticStatus level on an instrumentation topic.
#: Nothing gates, refuses or actuates on it.
RING_LEAK_WARN_FRAMES = 2


# ── bb/calibrate's QTM readiness gate (F4/Q2) ──────────────────────────
#
# The calibrate COMMAND path (this service → BB_CALIBRATE_LOC RPC → BB sweeps)
# and the calibrate DATA path (QTM → mocap_node accumulates markers → the
# circle fit) share no edge. So until now the service happily dispatched a
# sweep with QTM dark: the robot moved, produced nothing, and the operator
# found out minutes later — or worse, a partially-visible constellation
# produced a plausible BB pose that ball_butler_node then aimed every throw
# with. mocap_node's `mocap/status` (5 Hz) is the missing signal.
#
# The thresholds and the predicate live in `jugglebot.mocap_status`, NOT here:
# orchestrator_node gates the HOMING step on the same question, and two copies
# of "ready" that can drift apart fail silently and asymmetrically (see that
# module's docstring). This node owns only the cached snapshot and its age.


# ── The alarmed command-latency monitor (2026-07-24 closure contract) ──
#
# WHAT IS BEING CLOSED. `logbook/2026-07-18-teensy-uptime-tracking-degradation.md`
# § Addendum (2026-07-24) makes closure conditional on TWO deliverables, not
# one: the fix, AND "a continuously-measured, alarmed end-to-end command-latency
# monitor (logged with uptime_ms)". The class is not "the ring leaked" — it is
# **latency drift is invisible until a session is already degraded**. Every
# measurement layer that class needs now exists (RING_DIAG's leak, CACHE_DIAG's
# age floor, the lead-clamp mask, all bagged beside uptime_ms) and all of them
# are still SILENT: a WARN level on a 1 Hz diagnostics topic is invisible unless
# somebody is watching that topic, and nobody watches a topic during a sitting.
# What follows is the LOUD half — the operator-facing alarm — and nothing else.
#
# ADVISORY, NEVER A GATE. Identical policy to BRIDGE_FW_CHECK and the
# install-skew check: this logs and it publishes a row, and it refuses,
# suppresses and faults exactly nothing. A latency monitor wired into the leg
# command path would convert a REPORTING gap into an outage, which is a strictly
# worse failure than the one being reported.

#: Cadence of the throttled latency-monitor WARNING while any condition holds.
#: Rate-EXACT off a monotonic timestamp rather than rclpy
#: ``throttle_duration_sec`` — same reason as _GUARD_LATCH_REPEAT_S (its
#: first-call bookkeeping can silently drop the initial repeat), plus this way
#: the throttle is observable from a test instead of living inside rcutils.
#: 30 s against a session measured in minutes-to-hours keeps the line
#: unmissable in a scrollback without drowning the leg/hand traffic.
_LATENCY_MONITOR_LOG_PERIOD_S = 30.0

#: How long a RING_DIAG / CACHE_DIAG verdict stays valid for the monitor. Both
#: frames arrive at 1 Hz, so 5 s is five missed windows. Past that the input is
#: STALE and stops being evaluated — a 1 Hz input that stopped arriving must not
#: keep asserting its last value, in either direction.
_LATENCY_MONITOR_INPUT_STALE_S = 5.0

#: Lead-clamp DUTY that raises the alarm: the fraction of sampled heartbeats
#: whose ``lead_clamp_mask`` was nonzero while setpoints were streaming.
#:
#: Calibrated on the SAME statistic this code computes (mask-any, streaming-
#: gated, trailing 10 s window with the sample floor below), re-measured across
#: the 2026-08-15 bags: a LEAKING FW 13 bridge at 4.04 h reads duty 0.4441 with
#: a worst window of 0.68 (fires), while FW 14 at 5.80 / 5.84 / 15.19 h reads
#: 0.0183 / 0.0198 / 0.0039 with worst windows 0.0667 / 0.0333 / 0.0200 (quiet).
#: 0.15 sits above every healthy worst-window and well below the degraded mean.
#: The margin is sample-count dependent and worth stating honestly: against a
#: 0.06 plant it is ~2.1 binomial SD at the 30-sample floor and ~3.8 SD at 100
#: samples — which is why the floor below is not left at 30.
#:
#: (Earlier drafts of this comment quoted a "healthy 0.00-0.06" band. That mixed
#: a whole-bag mask-any figure with a per-leg in-moves figure — two different
#: statistics — and only the mask-any numbers above back this threshold.)
#:
#: WHY DUTY AND NOT A LAG THRESHOLD. S1 method correction (c): the lead clamp
#: pins the commanded position to feedback, so a lag-only monitor reads
#: HEALTHIEST exactly when the clamp is doing the most damage. Duty is the
#: behavioural symptom that made every degradation visible late, and it is the
#: only one of the three inputs that works on ANY firmware — the other two need
#: FW >= 12 / >= 13 frames.
_CLAMP_DUTY_WARN = 0.15

#: Trailing window the duty is measured over. Long enough that a single clamped
#: move onset (which is normal, and is what a healthy sub-0.02 duty is largely
#: made of) cannot fire it; short enough that the alarm lands DURING the session
#: rather than after it, which is the entire point of the contract.
_CLAMP_DUTY_WINDOW_S = 10.0

#: Minimum samples in that window before the duty is evaluated at all — 5 s of
#: streaming at the 10 Hz heartbeat.
#:
#: 50 rather than 30, for two reasons that point the same way. Statistically, 30
#: samples put a 0.06 plant only ~2.1 binomial SD below the threshold, and 50
#: takes that to ~2.7. Physically, clamping CONCENTRATES at move onset (S1: 94 %
#: of clamping moves clamp within 100 ms of onset), so the first seconds of a
#: stream are exactly where the transient lives — evaluating from 3 s makes the
#: first verdict a move-onset detector. 5 s spans several onsets and amortises
#: them. The cost is a 2 s later first verdict against a 10 s window, which is
#: nothing on the timescale the contract cares about, and the healthy record
#: (worst window 0.0667) has margin at either setting.
_CLAMP_DUTY_MIN_SAMPLES = 50

#: The summary token published on /link_status, highest active condition first.
#: The order is CAUSAL, not severity: the ring leak is the earliest precursor
#: (it is the mechanism the S3 soak convicted), the cache-age floor is the
#: stale-feedback symptom downstream of it, and the clamp duty is the last and
#: most visible link in the same chain. Naming the most UPSTREAM active
#: condition points the operator at the one whose fix subsumes the others.
LATENCY_MONITOR_OK = 'OK'
LATENCY_MONITOR_RING_LEAK = 'RING_LEAK'
LATENCY_MONITOR_CACHE_AGE = 'CACHE_AGE'
LATENCY_MONITOR_CLAMP_DUTY = 'CLAMP_DUTY'

#: The same precedence as an ordinal, so the log throttle can tell an ESCALATION
#: (a newly-active, more upstream cause — the operator's next action changes)
#: from a de-escalation or a flap (it does not). An escalation bypasses the
#: throttle; nothing else does, which bounds the bypasses at one per step up the
#: chain rather than one per threshold crossing.
_LATENCY_MONITOR_RANK = {
    LATENCY_MONITOR_OK: 0,
    LATENCY_MONITOR_CLAMP_DUTY: 1,
    LATENCY_MONITOR_CACHE_AGE: 2,
    LATENCY_MONITOR_RING_LEAK: 3,
}


#: Bound on consecutive /robot_state freshness-gate skips (~0.5 s at the 100 Hz
#: timer). Rationale at the gate in _publish_robot_state: telemetry and
#: heartbeats come from separate firmware tasks, so "link up" does not prove
#: telemetry flows — an unbounded gate could silence the orchestrator's
#: fault-content channel in that double-failure.
_ROBOT_STATE_MAX_CONSEC_SKIPS = 50


# ── Config identity ────────────────────────────────────────────
def hardware_config_identity() -> str:
    """Identify the hardware_config module this PROCESS actually imported.

    Production is build-frozen: `jugglebot.hardware_config` resolves to the
    colcon-INSTALLED copy, not the repo source and certainly not
    `config/hardware_config.yaml`. Editing the YAML and relaunching therefore
    changes nothing, silently — the single most confusing failure mode on this
    robot ("I changed the gain and it did nothing"). Logging the resolved path,
    a content hash and the mtime at boot turns that into something an operator
    can check against a bag or a screenshot after the fact.

    Reads `hw.__file__` rather than recomputing a path so the answer is the
    module that is really bound, whatever PYTHONPATH did.

    Deliberately scoped to hardware_config only (the tuning surface).
    `friction_ff_params.py`'s env -> ament-share -> source-tree resolution
    order is a landed 2026-06-24 crash fix in motor_guard's import chain and is
    NOT touched here — see plans/parked/refactor-2026-07.md Phase 5 item 3.

    Never raises: a diagnostic must not be able to stop the bridge booting.
    """
    try:
        path = getattr(hw, '__file__', None)
        if not path:
            return 'hardware_config: UNKNOWN source (module has no __file__)'
        with open(path, 'rb') as f:
            digest = hashlib.sha256(f.read()).hexdigest()
        # %z, not a bare local timestamp: the whole point is reconciling a bag
        # or a screenshot against a specific artifact after the fact, and an
        # offset-less local time is ambiguous across a DST change or a
        # differently-configured box.
        stamp = time.strftime('%Y-%m-%dT%H:%M:%S%z',
                              time.localtime(os.path.getmtime(path)))
        return ('hardware_config: %s sha256=%s mtime=%s'
                % (path, digest[:16], stamp))
    except Exception as exc:  # noqa: BLE001 — identity is best-effort
        return ('hardware_config: identity unavailable (%s: %s)'
                % (type(exc).__name__, exc))


# ── Install-skew self-check ────────────────────────────────────
#
# THE INCIDENT THIS CLOSES (2026-08-14, S3 of bridge-temporal-trustworthiness).
# The operator flashed can-bridge FW 13, relaunched, and the conviction bag
# recorded no /ring_diag at all: `colcon build` had not taken effect, so this
# node ran from a two-day-old `install/` tree that predates the RING_DIAG
# subscribe. BRIDGE_FW_CHECK reported OK throughout — and it was RIGHT to,
# which is the whole problem: it compares the board's FW_VERSION against
# `rpc_args.EXPECTED_BRIDGE_FW_VERSION` read from the LIVE repo-root
# `teensy_link/` tree (injected on PYTHONPATH by the launch, deliberately NOT
# colcon-installed), so it is structurally blind to the currency of the NODE's
# own build. Firmware currency and host currency are two independent halves and
# only one of them had a detector.
#
# jugglebot_launch.py already carries the sibling check for the GENERATED CONFIG
# modules (`_install_drift`, link B) — but its scope is exactly
# `hardware_config.py` + `protocol_config.py`, so a stale node source with
# unchanged config passes it green. This check covers the node's own source.
#
# ADVISORY ONLY, same policy as BRIDGE_FW_CHECK and the launch banner: a stale
# install is a CONFUSION failure, not a danger one (build-frozen is the safe
# direction), and putting a hash comparison in front of the leg/hand command
# path would convert a reporting gap into an outage.
_SOURCE_TREE_REL = ('ros_ws', 'src', 'jugglebot', 'jugglebot',
                    'teensy_bridge_node.py')

#: The three verdicts, never collapsed. 'unknown' is NOT a synonym for clean —
#: a check that could not run must read differently from one that ran and
#: agreed, or the row manufactures reassurance (the launch banner's
#: PARTIAL-vs-OK rule, same reasoning).
INSTALL_SKEW_CLEAN = '0'
INSTALL_SKEW_STALE = '1'
INSTALL_SKEW_UNKNOWN = 'unknown'


def _repo_source_copy(running_path: str) -> str | None:
    """Locate the repo-source copy of this module, or None.

    Resolution: ``JUGGLEBOT_REPO`` override (EXCLUSIVE when set — a missing
    file under it yields None/unknown, never a fall-through to a different
    tree), else walk up from the RUNNING file.

    The walk is what makes this work under colcon: the running file is
    ``<repo>/ros_ws/install/jugglebot/lib/python3.N/site-packages/jugglebot/
    teensy_bridge_node.py``, so the first ancestor that carries
    ``ros_ws/src/jugglebot/jugglebot/teensy_bridge_node.py`` is the repo that
    produced this install. Anchoring on the compared file itself (rather than on
    `config/generate_config.py`, the launch's anchor) means a resolved root can
    never lack the file the verdict is about. Running live from the source tree
    resolves to the file itself, which is a true clean verdict, not a special
    case.

    The env override mirrors ``jugglebot_launch._repo_root`` so a worktree
    session can pin its own tree. Unlike the launch this does NOT fall back to
    the canonical ``/home/jetson/Desktop/Jugglebot``: for a deploy whose source
    tree is genuinely absent, comparing against whatever unrelated checkout sits
    at a hard-coded path would manufacture a skew verdict about a tree this
    process never came from. An honest ``unknown`` is the weaker claim and the
    correct one.
    """
    override = os.environ.get('JUGGLEBOT_REPO')
    if override:
        # The override is AUTHORITATIVE, never a hint: an operator who pinned a
        # worktree must get a verdict about THAT tree or no verdict at all. A
        # silent fall-through to the walk-up would verdict against a different
        # repo and log CLEAN — the same manufactured-reassurance class this
        # check exists to close (a typo'd override yields `unknown` naming the
        # override path, not a plausible-looking answer about the wrong tree).
        cand = os.path.join(override, *_SOURCE_TREE_REL)
        return cand if os.path.isfile(cand) else None
    roots = []
    here = os.path.dirname(os.path.abspath(running_path))
    while True:
        roots.append(here)
        parent = os.path.dirname(here)
        if parent == here:
            break
        here = parent
    for root in roots:
        cand = os.path.join(root, *_SOURCE_TREE_REL)
        if os.path.isfile(cand):
            return cand
    return None


def install_skew_verdict(running_path: str | None = None) -> tuple[str, str]:
    """Compare the RUNNING module's source against the repo-source copy.

    Returns ``(verdict, detail)`` where verdict is one of the three
    ``INSTALL_SKEW_*`` tokens and detail is the operator-facing explanation
    (both paths and their mtimes on a skew; the reason on ``unknown``).

    Content hash, not mtime: colcon copies the ``.py`` verbatim, so equal bytes
    is exactly "this process is running the code the repo says it is", while
    mtimes differ on every build and would false-positive constantly. The mtimes
    are REPORTED (never compared) because they are what tells the operator which
    side is behind, which is the difference between "run colcon build" and
    "your checkout is stale".

    Never raises: a diagnostic must not be able to stop the bridge booting.
    """
    try:
        running = os.path.abspath(running_path if running_path is not None
                                  else __file__)
        source = _repo_source_copy(running)
        if source is None:
            override = os.environ.get('JUGGLEBOT_REPO')
            if override:
                return (INSTALL_SKEW_UNKNOWN,
                        'JUGGLEBOT_REPO=%s carries no %s — the override is '
                        'authoritative, so no other tree was consulted — '
                        'install currency NOT checked' %
                        (override, os.path.join(*_SOURCE_TREE_REL)))
            return (INSTALL_SKEW_UNKNOWN,
                    'no repo source tree found from %s (deploy without a '
                    'checkout, or an unexpected install layout) — install '
                    'currency NOT checked' % running)
        with open(running, 'rb') as f_run:
            run_digest = hashlib.sha256(f_run.read()).hexdigest()
        with open(source, 'rb') as f_src:
            src_digest = hashlib.sha256(f_src.read()).hexdigest()
        if run_digest == src_digest:
            return (INSTALL_SKEW_CLEAN,
                    'running %s matches repo source %s (sha256=%s)'
                    % (running, source, run_digest[:16]))
        return (INSTALL_SKEW_STALE,
                'running %s (mtime %s) DIFFERS from repo source %s (mtime %s)'
                % (running, _mtime_stamp(running), source,
                   _mtime_stamp(source)))
    except Exception as exc:  # noqa: BLE001 — the check is best-effort
        return (INSTALL_SKEW_UNKNOWN,
                'install check errored (%s: %s) — install currency NOT checked'
                % (type(exc).__name__, exc))


def _mtime_stamp(path: str) -> str:
    """Local mtime with a UTC offset (see hardware_config_identity on why %z)."""
    try:
        return time.strftime('%Y-%m-%dT%H:%M:%S%z',
                             time.localtime(os.path.getmtime(path)))
    except OSError:
        return 'unknown'


# ── RING_DIAG delivery-lag normaliser (S3 residual (a)) ────────
#
# THE RESIDUAL THIS CLOSES. FW 13's RING_DIAG delivery-lag integral
# (``lag_now_us``) read 151-183 ms on the S3 conviction bag and CREPT ~0.35 ms/s
# across it, against a naive expectation of 129 ms — an absolute value the entry
# recorded as "the trend is the instrument, the absolute is not", with the creep
# explicitly unexplained (logbook/2026-08-14-s3-conviction-ring-leak-measured.md
# § "Why the residuals are recorded rather than resolved", residual (a)).
#
# THE MECHANISM, measured 2026-08-15 across four bags to <1 %: the FlexCAN
# hardware capture clock runs SLOW against ``micros64()``. Per window the ratio
# ``cap_span_us / window_us`` measures that rate directly, and it is strongly
# LOAD-DEPENDENT: ~237 ppm with no setpoint stream (bag 10-06-14) against
# ~582 ppm while streaming (bag 10-08-06), and the same step appears WITHIN one
# bag (00-44-59: windows 0-27 at ~0.117 us/frame, windows 28-38 at
# 0.34-0.46). So the integral's absolute value is (time since the last reseed) x
# (whatever the rate was doing over that time) and is NOT delivery latency: it
# exceeded the 135 ms one-lap physical cap on a plant whose leak was
# identically 0.
#
# WHY THE OBVIOUS CORRECTION IS A TAUTOLOGY, and is deliberately NOT what this
# implements. ``lag_now_us`` is, in the firmware, exactly
# ``(micros64 since seed) - (arrival clock since seed)``, and ``window_us`` /
# ``cap_span_us`` are the per-window advances of those SAME two clocks
# (can_buses.cpp::jb_lag_fold, telemetry.cpp::ring_diag_uplink_step). Therefore
#
#     lag_now - lag_prev  ==  window_us - cap_span_us     (identity, +/- one
#                                                          inter-frame gap of
#                                                          sampling offset)
#
# and subtracting the MEASURED per-window divergence from the measured
# per-window lag change yields ~0 for every input — a number that would read
# "healthy" through a fully-leaked ring. The two S3 numbers are the same number
# seen twice: the creep of 0.35 ms/s and the ratio of 230-665 ppm agree because
# they are algebraically one quantity, not because two instruments concurred.
# A real delay line is not exempt: stranding N frames means N frames' worth of
# capture time is NOT folded in that window, so a genuine lag step lands in
# ``window_us - cap_span_us`` identically to the clock artefact. Nothing in this
# pair of fields can separate them.
#
# WHAT SEPARATES THEM is a MODEL plus an independent channel. The artefact is
# proportional to folded frames and is present always; a delivery lag is
# proportional to stranded frames, is bounded by one 256-slot ring lap, and is
# visible in the OCCUPANCY channel (``true_depth`` vs ``avail_reported``), which
# is derived from the ring indices and not from any clock. So:
#
#   1. CALIBRATE the artefact rate ONLY on windows the instrument itself calls
#      clean (the jugglebot spot leak within RING_LEAK_WARN_FRAMES and NO fresh
#      advance of its leak high-water this window). On those windows no
#      stranding is accumulating, so the whole divergence is artefact, by the
#      same reasoning the 2026-08-15 forensics used when it read the rate off a
#      leak-free plant.
#   2. SUBTRACT ``rate x frames folded`` from the raw integral, PER WINDOW and
#      accumulated. A leaking window is EXCLUDED from (1) but still accumulated
#      in (2), which is precisely why a real lag step survives the correction
#      while the clock drift does not.
#
# THE RATE IS TRAILING, NOT POOLED — the correction's single most important
# property, and the one an earlier draft of this class got wrong. The artefact
# is load-dependent (~237 ppm quiet / ~582 ppm streaming, measured) while the
# FOLD RATE IS NOT: ``jb_lag_fold`` folds jugglebot-bus RX frames (ODrive
# broadcasts, ~1950 per window in EVERY bag, streaming or not) and the 500 Hz
# setpoint stream is TX, which is never folded. Both the ppm figure and the
# per-frame figure therefore step by the SAME factor across a load change
# (x2.46 and x2.47 in the two bags above) — per-frame and per-second are one
# normaliser up to the constant ~1950, and choosing between them buys nothing.
# What DOES matter is that a rate pooled since node start applies a quiet-plant
# 0.1215 us/frame to a streaming plant whose true rate is 0.3000: an
# under-correction of ~348 ppm which, over a segment running to the firmware's
# |lag| > 200 ms forced reseed (~344 s at 582 ppm), leaves ~120 ms of
# uncorrected artefact — i.e. it MANUFACTURES a one-lap ring delay (114-135 ms)
# in the row labelled "the row to trend", on a plant with leak identically 0.
# A trailing estimator over _LAG_CAL_TRAIL_WINDOWS bounds that residual by the
# estimator's own lag instead: ~348 ppm x half the trailing span ≈ 10 ms.
#
# Per-frame is kept as the INTERNAL unit because the divergence and the fold
# count arrive in the same frame and it degrades gracefully if the fold rate
# ever does move; it is NOT a load-independence claim. ``lag_corr_rate_ppm`` is
# published in the forensics' units as a REPORT.
#
# The raw ``lag_now_us`` row is published UNCHANGED beside the corrected one.
# The correction rests on a calibration this class performs live; a reader must
# always be able to see the number the firmware actually sent.

#: Trailing span of the rate estimator, in eligible windows. Long enough that
#: the ~11 us/window leak ratchet stays buried in the per-window noise (see
#: _LAG_CAL_MIN_WINDOWS) and cannot be tracked out as if it were clock rate;
#: short enough that a load change is followed within a minute, which bounds the
#: post-transition residual at ~10 ms rather than the ~120 ms a pooled estimator
#: accrues. Do NOT shorten below ~30.
_LAG_CAL_TRAIL_WINDOWS = 60

#: Eligible windows required before a rate is published at all.
#:
#: A NOISE argument, and the noise is real: ``window_us`` is emit-to-emit but
#: ``cap_span_us`` is FOLD-to-fold (telemetry.cpp differences ``lag.arrival_us``,
#: whose value is stamped at the last folded frame), so every window's
#: divergence carries +/- one inter-frame gap. Measured on the quiet bag
#: 10-06-14: sigma ~12 us on a ~229 us divergence (per-window rate spread
#: -0.2393 to +0.4756 us/frame around a 0.1215 mean). Averaging improves as
#: 1/sqrt(N), so 30 windows put the rate's own error near 2 us/window — an order
#: below the artefact it estimates. Below this bar the corrected row renders
#: 'n/a'; an uncalibrated correction must not render as a measured zero.
_LAG_CAL_MIN_WINDOWS = 30

#: Sanity bound on a single window's |window_us - cap_span_us|, as a fraction of
#: the window. The artefact is 230-670 ppm and a one-lap delay step is ~135 ms;
#: 1 % (10 ms in a 1 s window) is far above the former and is only reached by a
#: corrupt or saturated sample, which must not be allowed to set the rate.
_LAG_CAL_MAX_DIVERGENCE_FRAC = 0.01


class LagClockNormalizer:
    """Turn RING_DIAG's raw lag integral into a clock-artefact-free number.

    One instance per node, driven from the 1 Hz ``/ring_diag`` drain. Pure
    Python, no ROS — the whole point is that it is exercisable from a test
    without a bridge (see tests/ros/test_teensy_bridge_node_lag_normalizer.py).

    Contract, in three parts:

    * **Calibration** holds the last ``_LAG_CAL_TRAIL_WINDOWS`` windows the
      caller flagged clean and reports ``rate_us_per_frame`` once
      ``_LAG_CAL_MIN_WINDOWS`` have EVER been seen. TRAILING, not pooled: the
      artefact tracks load and a pooled rate would silently under-correct a
      streaming session by ~348 ppm (the header carries the arithmetic). It is
      never reset by a reseed — a reseed moves the LAG series' zero, not the
      crystal's rate — and it FREEZES rather than expiring when clean windows
      stop arriving, so the correction keeps running at the last rate the plant
      actually justified.
    * **Segmentation** restarts the corrected series at 0 whenever the raw
      series' reference moves (a reseed) or the node's view of it breaks (a
      ``seq`` gap = a dropped uplink frame, an unseeded arrival clock). Imputing
      across a hole would silently widen the frame count and under-correct.
    * **Correction** is accumulated PER WINDOW:
      ``corrected += (lag_now - lag_prev) - rate_now x lag_frames``. Per window
      and not as one subtraction over the whole segment, because the rate is
      time-varying: applying today's rate to an hour of history would
      re-introduce exactly the error the trailing estimator exists to avoid.
      Accumulation starts at the window where the rate first exists, so the
      value is growth since the later of (segment start, calibration).
    """

    def __init__(self):
        # Trailing calibration window: (divergence_us, frames, window_us) per
        # eligible sample, oldest evicted automatically.
        self._cal = deque(maxlen=_LAG_CAL_TRAIL_WINDOWS)
        # Cumulative count, for the warm-up gate ONLY — the estimate itself
        # never sees more than the trailing span.
        self._cal_seen = 0
        # Segment state.
        self._seq_prev: int | None = None
        self._prev_lag_us: int | None = None
        self._base_t_local_us = 0
        self._segment_frames = 0
        self._segment_t_local_us = 0
        self._corrected_us = 0.0

    @property
    def cal_windows(self) -> int:
        """Eligible windows currently BACKING the rate (saturates at the span)."""
        return len(self._cal)

    @property
    def rate_us_per_frame(self) -> float | None:
        """Calibrated artefact, microseconds of drift per folded frame."""
        if self._cal_seen < _LAG_CAL_MIN_WINDOWS or not self._cal:
            return None
        frames = sum(c[1] for c in self._cal)
        if frames <= 0:
            return None
        return sum(c[0] for c in self._cal) / float(frames)

    @property
    def rate_ppm(self) -> float | None:
        """The same calibration expressed as the forensics' ppm. Report only."""
        if self._cal_seen < _LAG_CAL_MIN_WINDOWS or not self._cal:
            return None
        span = sum(c[2] for c in self._cal)
        if span <= 0:
            return None
        return 1e6 * sum(c[0] for c in self._cal) / float(span)

    def update(self, *, seeded: bool, reseed_in_window: bool, seq: int,
               t_local_us: int, window_us: int, cap_span_us: int,
               lag_now_us: int, lag_frames: int, ring_clean: bool) -> dict:
        """Fold one RING_DIAG window in; return the rows to render.

        ``ring_clean`` is the caller's verdict that no stranding was
        accumulating in this window (the jugglebot SPOT leak within
        ``RING_LEAK_WARN_FRAMES`` and no fresh advance of its leak high-water).
        It gates CALIBRATION only — a dirty window is still accumulated into the
        correction, which is what lets a real delivery-lag step survive it.

        Returns a dict with ``corrected_us`` (float or None), ``state``,
        ``segment_us``, ``segment_frames``, and the rate reports.
        """
        # ── 1. Calibration ────────────────────────────────────────────────
        # Self-contained in this window: window_us and cap_span_us both describe
        # THIS window, so eligibility needs no continuity with the previous
        # sample and a dropped uplink frame costs one window, not the estimate.
        if (seeded and not reseed_in_window and ring_clean
                and window_us > 0 and cap_span_us > 0 and lag_frames > 0):
            div = int(window_us) - int(cap_span_us)
            if abs(div) <= _LAG_CAL_MAX_DIVERGENCE_FRAC * window_us:
                self._cal.append((div, int(lag_frames), int(window_us)))
                self._cal_seen += 1

        # ── 2. Segmentation ───────────────────────────────────────────────
        # Wrap-safe: seq is a u32 emitted-frame counter. Contiguity is the only
        # proof that this window's lag_frames covers ALL the frames folded since
        # the previous sample.
        contiguous = (self._seq_prev is not None
                      and self._prev_lag_us is not None
                      and ((int(seq) - self._seq_prev) & 0xFFFFFFFF) == 1)
        self._seq_prev = int(seq)

        if not seeded:
            # No reference exists on the wire, so none exists here either. The
            # previous lag is dropped so the first seeded window starts fresh.
            self._prev_lag_us = None
            self._segment_frames = 0
            self._corrected_us = 0.0
            return self._result(None, 'unseeded', 0, 0)

        rate = self.rate_us_per_frame
        if reseed_in_window or not contiguous:
            self._base_t_local_us = int(t_local_us)
            self._segment_frames = 0
            self._segment_t_local_us = 0
            self._corrected_us = 0.0
            state = 'segment_start'
        else:
            self._segment_frames += int(lag_frames)
            self._segment_t_local_us = int(t_local_us) - self._base_t_local_us
            # ── 3. Correction, accumulated at THIS window's rate ──────────
            # Nothing accumulates before the rate exists: a correction applied
            # with a rate that does not yet exist is not a smaller correction,
            # it is a raw drift wearing the corrected row's name.
            if rate is not None:
                self._corrected_us += ((int(lag_now_us) - self._prev_lag_us)
                                       - rate * int(lag_frames))
            state = 'ok'
        self._prev_lag_us = int(lag_now_us)

        if rate is None:
            return self._result(None, 'uncalibrated',
                                self._segment_t_local_us, self._segment_frames)
        return self._result(self._corrected_us, state,
                            self._segment_t_local_us, self._segment_frames)

    def _result(self, corrected, state, segment_us, segment_frames) -> dict:
        return {
            'corrected_us': corrected,
            'state': state,
            'segment_us': segment_us,
            'segment_frames': segment_frames,
            'rate_us_per_frame': self.rate_us_per_frame,
            'rate_ppm': self.rate_ppm,
            'cal_windows': self.cal_windows,
        }


# ── Constants ──────────────────────────────────────────────────
# Mirror of can_node._HEARTBEAT_TIMEOUT_S: the can-bridge link is declared lost
# after this long without a T→J heartbeat. 2 s matches the CAN watchdog so the
# two nodes agree on what "lost" means during the side-by-side window.
_HEARTBEAT_TIMEOUT_S = 2.0

# Cadence of the persistent "TEENSY GUARD LATCHED" reminder while a guard fault
# stays latched. The fault EDGE logs once (loud, detailed); this repeats every
# _GUARD_LATCH_REPEAT_S so a latched E-STOP stays unmissable in a long log
# instead of scrolling out of sight after a single line. Enforced off a
# monotonic last-log timestamp (rate-EXACT) rather than rclpy
# throttle_duration_sec, whose first-call bookkeeping can silently drop the
# initial repeat.
_GUARD_LATCH_REPEAT_S = 5.0

# HeartbeatJ2T.flags bit0 = mpc_active (guard ENABLED). Sending this set tells
# the Teensy the Jetson is driving setpoints. It MUST stay 0 unless the operator
# has explicitly enabled setpoint output (Commit 3).
_FLAG_MPC_ACTIVE = 0x1

# Staleness window for the leg_setpoint_echo GUI topic: if no setpoint frame has
# been ACCEPTED by the pump within this window, the echo publishes NOTHING — so a
# stopped stream reads as silence downstream (the GUI gaps the dashed Pos (cmd)
# series out), never a stale flatline at the last commanded value.
_SETPOINT_ECHO_STALE_S = 0.5

# HeartbeatT2J.flags bits (T→J), per the protocol SPEC.
_T2J_FLAG_TIME_SYNCED = 0x1
_T2J_FLAG_STOW_PENDING = 0x2
_T2J_FLAG_ALL_AXIS_HB_OK = 0x4
# bit3: firmware-side mpc_active (udp_protocol HeartbeatFlagsT2J.MPC_ACTIVE) —
# the arm-took verification bit. Surfaced on /link_status as 'teensy_mpc_active'
# (ARMING_CONTRACT A5) so a host-armed / firmware-not-armed split is visible.
_T2J_FLAG_MPC_ACTIVE = int(p.HeartbeatT2JFlags.MPC_ACTIVE)
# FW 52 (BUG-99 D1): the methods the bridge's Armed gate can refuse (the exact
# per-axis/state rule is rpc_args.refused_while_armed); used only to name the gate
# in an ERR_REJECTED message.
_ARMED_GATED_METHODS = frozenset(int(m) for m in (
    RpcMethod.SET_ABSOLUTE_POSITION, RpcMethod.SDO_WRITE, RpcMethod.SET_CONTROLLER_MODE,
    RpcMethod.SET_VEL_GAINS, RpcMethod.SET_POS_GAIN, RpcMethod.SET_AXIS_STATE,
    RpcMethod.REBOOT_ODRIVES))
# Bits 4-5 carry the cone (CAN2) BusHealth value (generated single source:
# p.HeartbeatT2JFlags.CONE_HEALTH_MASK / p.HEARTBEAT_CONE_HEALTH_SHIFT).
# BusHealth.UNKNOWN == 0, so a flash older than the cone-health uplink reads
# as UNKNOWN — surfacing it is backward-compatible with an unflashed bridge.
_T2J_CONE_HEALTH_MASK = int(p.HeartbeatT2JFlags.CONE_HEALTH_MASK)
_T2J_CONE_HEALTH_SHIFT = 4
# Bit 6 was the FW 17 hand-mastery latch (HAND_SOURCE_STREAMED); retired at
# PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1) with the latch itself — the
# bridge is now the one hand master and the lane follows the HAS_HAND Setpoint
# bit alone. Reserved, not reused.
# Bits 8-13 carry the per-leg torque_ff ingest-clamp mask (bit 8+i = leg i clamped
# at UDP ingest on the last ACCEPTED setpoint) — generated single source:
# p.HeartbeatT2JFlags.TORQUE_CLAMP_MASK / p.HEARTBEAT_TORQUE_CLAMP_SHIFT.
# Reads 0 from a firmware older than the 2026-07-14 ingest clamp (bits unused
# there), so surfacing it is backward-compatible with an unflashed bridge.
_T2J_TORQUE_CLAMP_MASK = int(p.HeartbeatT2JFlags.TORQUE_CLAMP_MASK)
_T2J_TORQUE_CLAMP_SHIFT = int(p.HEARTBEAT_TORQUE_CLAMP_SHIFT)
# Bit 15: a scheduled lane group (legs or hand) is in the LATCHED hold — its
# cover exhausted, it ran the C2 stop, and it refused a discontinuous resume
# while armed (leg_interp.cpp `sched_apply`). Clears only on an accepted
# continuous promotion or the next disarm/arm edge. On the wire since FW 22,
# surfaced 2026-10-13 after R5 sitting 7's latch went unread by every node.
_T2J_FLAG_SCHED_HOLD_LATCHED = int(p.HeartbeatT2JFlags.SCHED_HOLD_LATCHED)
# FW 56 hold glue (stream_forwarder:=true only; teensy_link/stream_hold.py). A heartbeat STOP
# record is sent to the forwarder as a `group_state` stop only if no relayed STOP_EVENT of that
# group covers it this long after the record's entry (the events were lost, not merely queued
# behind the 10 Hz relay drain), and an event "covers" a record when its ISR edge is no more
# than _FWD_EV_COVER_US before the record's entry.
_FWD_GS_EVENT_GRACE_US = 250_000
_FWD_EV_COVER_US = 2_000
_FWD_EV_GROUP_NAME = {0: 'Legs', 1: 'Hand'}
# The ONE value of `stream_forwarder_fault_injection` that arms the BENCH-ONLY fault hook.
_FAULT_INJECTION_MARKER = 'bench-only-i-understand'
# BUG-58 (FW 38 / PROTOCOL_VERSION 11): firmware scheduled-lane counters the
# STOP WARN differences over its ~1 s sample ring, the per-heartbeat frame-age
# buckets, and the rx_age_max_us sentinel of a window with no stamped frame.
_SCHED_FW_COUNTERS = ('sched_expired', 'sched_superseded', 'sched_stale',
                      'sched_refused', 'sched_hand_c1_stops',
                      'sched_future_drops', 'sched_q_overflow')
_RX_AGE_BUCKETS = ('rx_age_le25', 'rx_age_le50', 'rx_age_le70', 'rx_age_gt70')
_RX_AGE_NONE = -2 ** 31
_SCHED_HIST_LEN = 11            # 10 heartbeat windows (~1 s) + the baseline
_SCHED_DISARM_EDGE_S = 0.5      # a STOP this soon after the 1->0 fall is "at" it
_SP_DROP_WINDOW_S = 1.0         # a :5557 drain drop this recent is named by the STOP WARN (= the gap window)
_STALL_LOG_LINES_PER_TICK = 16   # stall-ring INFO lines per 10 Hz tick; the rest is counted in one line
# FEAT-41 (FW 40 / PROTOCOL_VERSION 12): the firmware's downlink ledger. Until
# FW 39 the stream socket held ONE packet, so a host heartbeat landing in the
# same 1 ms firmware tick as a setpoint overwrote it (about 1.5 % of setpoints,
# measured in three Sittings), and no uplinked number could count it. These are
# cumulative since the bridge booted; `setpoints_lost` is the host's sent count
# minus dn_rx_setpoints (DownlinkLossTracker).
_DN_FW_COUNTERS = ('dn_rx_setpoints', 'dn_queue_dropped', 'dn_seq_gaps',
                   'dn_crc_errors', 'sched_frames', 'sp_seq_drops',
                   'sp_no_hand', 'sp_no_sched')
# BUG-99 row 2: promotion-continuity fields of HeartbeatT2J (units in the
# /link_status build comment); the max fields are floats, the over fields u32.
_PROMO_MAX_FIELDS = ('hand_promo_dp_max', 'hand_promo_dv_max',
                     'hand_promo_da_max', 'leg_promo_dp_max',
                     'leg_promo_dv_max', 'leg_promo_da_max')
_PROMO_OVER_FIELDS = ('hand_promo_over', 'leg_promo_over')
_DN_SETTLE_HEARTBEATS = 5       # after streaming ends, before the summary line
# BUG-119: a Hand-only STOP while frames without a Hand arrived in the last this
# many heartbeat windows (~300 ms, the STOP's report latency plus margin) is the
# Hand cover lapsing under a plan with no Hand track, not a fault.
_HANDLESS_WINDOW_HB = 3

# Bits 16-22 carry the report-only per-axis ODrive heartbeat-staleness mask
# (bit 16+i = axis i's CAN heartbeat older than CAN_HEARTBEAT_STALE_US = 0.5 s;
# i in 0-5 legs, 6 = hand) — generated single source:
# p.HeartbeatT2JFlags.HB_STALE_MASK / p.HEARTBEAT_HB_STALE_SHIFT. Added at
# FW 23 (2026-09-15, logbook/2026-09-15-fw23-axis-silence-watchdog.md) after
# the fatal CAN_BUS_DOWN predicate moved off the heartbeat: nothing on the
# wire carried per-axis heartbeat age before this, so a load-gated dropout
# like the one that caused the double trip was invisible while the robot kept
# flying. DIAGNOSTIC ONLY — never gates leg output, and reads 0 from a
# firmware older than FW 23 (bits unused there), so surfacing it is
# backward-compatible with an unflashed bridge.
_T2J_HB_STALE_MASK = int(p.HeartbeatT2JFlags.HB_STALE_MASK)
_T2J_HB_STALE_SHIFT = int(p.HEARTBEAT_HB_STALE_SHIFT)
# Throttle for the "heartbeats stale" advisory WARN (2d below) — diagnostic
# noise must not compete with the guard-latch ERROR cadence.
_HB_STALE_WARN_REPEAT_S = 5.0
# ── WARN shape: one line per dropout EPISODE (2026-09-17) ────────────────────
# The 2026-09-17 census (bags `…18-45-10` / `…18-50-45`, FW 23 hb_frames /
# enc_frames) settled what these WARNs are: REAL per-axis frame loss on the leg
# bus, 15 episodes across 536 s, each ~0.9-1.9 s on ONE axis while the other six
# sit at exactly 10/100 Hz, and the ENCODER stream collapses with the heartbeat
# (e.g. axis 3: hb 6 -> 0 -> 6 Hz with enc 89 -> 25 -> 50 Hz). rx_cap_hits_jb,
# decode_errors, crc_errors and seq_gaps are all 0 — it is not the RX ring, not
# UDP, not the host's derivation. The 500 ms threshold is therefore CORRECT and
# stays (heartbeats are 10 Hz, so it is 5 consecutive losses, nowhere near
# period jitter) and the class is owned by plans/active/leg-bus-frame-drops.md.
# What was wrong was the WARN's SHAPE: the throttle anchor reset every time the
# mask cleared, so every episode re-warned with no magnitude in the text and the
# operator learned to ignore it.
#
# Now: ONE line per episode, on the CLEARING edge, naming the axis, the measured
# episode length and the encoder frames that dropped with it — a completed
# episode is the only point at which those numbers exist. A long episode would
# otherwise be silent while it mattered, so an episode still running after
# _HB_STALE_ONSET_WARN_S also warns at onset (throttled per axis by
# _HB_STALE_WARN_REPEAT_S). 2.0 s is not arbitrary: it is
# CAN_AXIS_SILENCE_TIMEOUT_US, the point at which a dropout that took EVERY
# frame type with it would have E-STOPPED, so an episode reaching it is
# qualitatively different from the 0.9-1.9 s population.
_HB_STALE_ONSET_WARN_S = 2.0
# Shortest episode whose encoder frame count means anything: the census that
# supplies the count is 1 Hz, so a shorter difference is mostly its sampling.
_HB_STALE_ENC_COUNT_MIN_MS = 3000.0

# HandSensor.flags bits (T→J, hand ball-present sensor) — generated single
# source: p.HandSensorFlags. An older bridge never sends the frame
# (never-seen ⇒ UNKNOWN).
_HAND_SENSOR_FLAG_RAW_HELD = int(p.HandSensorFlags.RAW_HELD)
_HAND_SENSOR_FLAG_DEBOUNCED_HELD = int(p.HandSensorFlags.DEBOUNCED_HELD)
_HAND_SENSOR_FLAG_VALID = int(p.HandSensorFlags.VALID)
_HAND_SENSOR_FLAG_STALE = int(p.HandSensorFlags.STALE)
_HAND_SENSOR_FLAG_TIME_SYNCED = int(p.HandSensorFlags.TIME_SYNCED)

# Jetson-side RX-age window for HAND_SENSOR. The bridge sends a 1 Hz keepalive
# whenever no new good reply lands, so ~3 missed keepalives means the FRAME
# SOURCE died — not that the sensor went quiet. Measured against the Jetson's
# own monotonic clock at RX, NEVER against HandSensor.t_bridge_us (a foreign
# wall clock that can step). Without this gate a dead bridge or a dropped link
# would leave the free-running 100 Hz hand_telemetry timer republishing
# ball_held=True, ball_held_valid=True from cache forever.
_HAND_SENSOR_RX_FRESH_S = 3.0

# HeartbeatT2J.bb_flags bits (T→J, Ball Butler cutover).
_T2J_BB_FLAG_BALL_IN_HAND  = 0x1
_T2J_BB_FLAG_HEARTBEAT_SEEN  = 0x2
_T2J_BB_FLAG_HEARTBEAT_STALE = 0x4

# Axis layout (from the generated protocol): legs 0..5, hand = 6, NUM_AXES = 7.
_NUM_LEGS = p.NUM_LEGS
_HAND_AXIS = p.NUM_LEGS         # 6
_NUM_AXES = p.NUM_AXES          # 7

# Ball Butler ODrive axes (CAN1 node ids). NOT part of the 7-axis Telemetry
# frame — their pos/vel ride BB_AXIS_ESTIMATES and their diagnostics ride
# DIAGNOSTIC frames with these axis_ids. When live, they are appended to
# robot_state.motor_states as trailing entries [7]=pitch, [8]=hand (the
# can_node-era 9-axis layout the GUI charts/fault-viz index positionally).
_BB_PITCH_AXIS = proto.NODE_ID_BB_PITCH   # 7
_BB_HAND_AXIS = proto.NODE_ID_BB_HAND     # 8

# DIAGNOSTIC.flags bits, mirrored by hand from the generated udp_protocol spec.
# Deliberately not version-stamped: a stamped comment rots on every bump (this
# one still said "PROTOCOL_VERSION 4" after the 4→5 bump). The spec is the
# source of truth; these bits have been stable since they were introduced.
_DIAG_FLAG_HB_STALE = 0x1   # ODrive CAN heartbeat older than CAN_AXIS_SILENCE_TIMEOUT_US (2.0 s);
                            # HeartbeatT2J HB_STALE_MASK is the sharper 0.5 s diagnostic (FW 23)
_AXIS_STATE_CLOSED_LOOP = 8   # ODrive AXIS_STATE_CLOSED_LOOP_CONTROL
_DIAG_FLAG_HB_SEEN = 0x2    # ODrive has heartbeated at least once this firmware boot
_DIAG_FLAG_ACTIVATE_STALL = 0x4  # FW 36 (BUG-56): the cold-start ladder's stall guard IDLEd
                                 # this axis (sticky until the next ladder targeting it)
_DIAG_FLAG_LANE_STALL = 0x8  # FW 48 (BUG-123): the Hand stall guard on the streamed lane / a
                             # latched hold IDLEd the Hand (sticky until the next ladder)


def _legs_held_str(diag):
    """The Legs whose Diagnostic carries DIAG_FLAG_LEG_HELD (FW 53), as a
    comma list in Leg order, or 'none'."""
    held = sorted(int(a) for a, d in diag.items()
                  if int(a) < p.NUM_LEGS and int(d.flags) & DIAG_FLAG_LEG_HELD)
    return ','.join(str(a) for a in held) if held else 'none'


# BB-axis liveness windows for the robot_state append. BB diag is a fixed 1 Hz
# per axis (send_bb_diag), so 3 s = three missed frames; BB estimates ride the
# 100 Hz telemetry tick, so 0.5 s of silence means the stream (not the bus) died.
_BB_DIAG_FRESH_S = 3.0
# Freshness budget for NARRATING a cached diagnostic — F3/C2's shell logging and
# F3/C3's robot_state.error[] decode. Same 3 s as the BB honesty gate above, and
# for the same reason: DIAGNOSTIC frames arrive at a fixed 1 Hz per axis, so
# three missed frames is silence, not jitter.
#
# WHY NARRATION NEEDS A BUDGET AT ALL. _latest_diag is a last-value cache with
# no eviction: when the UDP link dies it FREEZES, and C2/C3 then keep decoding
# that frozen snapshot forever. The operator reads a live-looking 'ODrive error
# on leg 2: …' line, and robot_state.error[] keeps carrying a decoded string,
# describing a bitfield that may be minutes old — at exactly the moment the
# bridge is ALSO reporting the link as lost, so the loudest thing on screen is
# the least current. Silence is the honest output for a cache that stopped
# updating (the leg_setpoint_echo philosophy, applied to error narration).
#
# ⚠ DELIBERATELY NOT APPLIED TO _guard_fault_leg_hint (C1). At latch time the
# sticky disarm_reason is frequently the ONLY surviving record of the cause, and
# the guard-latch edge log is the one line an operator gets; suppressing it on
# age would trade a stale-but-real attribution for no attribution at all.
_DIAG_NARRATE_FRESH_S = _BB_DIAG_FRESH_S
_BB_EST_FRESH_S = 0.5

# "Already at STOW" band for the deactivate no-op guard: a leg is considered stowed
# when it is IDLE and within this of the STOW pose (DeactivateMonitor stow_rev = 0.0,
# so |pos| <= this). 0.2 rev sits just above the monitor's 0.15 arrival tolerance to
# allow the small foam-relaxed drift a leg takes the instant it IDLEs.
_STOW_POS_MAX_REV = 0.2

# ODrive undervoltage error/disarm bit (matches odrive.ERR_DC_BUS_UNDER_VOLTAGE).
_ERR_DC_BUS_UNDER_VOLTAGE = 512

# ODrive CLOSED_LOOP axis state (matches odrive.AXIS_STATES['CLOSED_LOOP']).
_AXIS_STATE_CLOSED_LOOP = 8

# ── ODrive error decode (F3) ──────────────────────────────────────────────
# The full 32-bit active_errors/disarm_reason masks reach this node on every
# DIAGNOSTIC frame, but until F3 nothing on the Jetson turned them back into
# names: robot_state collapsed them to booleans, the guard-latch hint printed
# only '(leg 3)', and the decode table (odrive.ERROR_CODES / odrive.error_names)
# had ZERO consumers in the launched node graph. These two helpers are the one
# formatting point shared by the three restored consumers (_guard_fault_leg_hint,
# _log_odrive_errors, _publish_robot_state) so the operator sees one shape in the
# shell, the bag and the GUI.
#
# BOTH MASKS, ALWAYS. The 2026-08-10 leg-0 spinout had active_errors == 0 and
# the truth (SPINOUT_DETECTED) only in disarm_reason: active_errors self-heals,
# disarm_reason is sticky until CLEAR_ERRORS. A decoder that reads one mask is
# blind to exactly the class of fault that already bit this robot.
_AXIS_LABELS = {
    _HAND_AXIS: 'hand',
    _BB_PITCH_AXIS: 'bb_pitch',
    _BB_HAND_AXIS: 'bb_hand',
}


def _axis_label(axis: int) -> str:
    """Human label for an ODrive axis id: 'leg 0'..'leg 5', hand, bb_pitch, bb_hand.

    Legs keep the SPACED 'leg N' form the pre-F3 guard hint and the frozen
    MAX_DEVIATION fallback already printed — the operator (and the existing
    tests) read that shape, and one hint string must not mix two leg spellings.
    """
    if 0 <= axis < _NUM_LEGS:
        return f'leg {axis}'
    return _AXIS_LABELS.get(axis, f'axis {axis}')


def _decode_axis_errors(active: int, disarm: int) -> str:
    """'active=[NAME,...] disarm=[NAME,...] 0x<active>/0x<disarm>'.

    Names come from ``odrive.error_names`` (unknown bits survive as one
    ``UNKNOWN(0x…)`` entry rather than being silently eaten). The raw hex pair
    is kept alongside the names so a bag/log line stays decodable even if the
    table later gains a bit this build did not know about.
    """
    act_names = odrive.error_names(int(active))
    dis_names = odrive.error_names(int(disarm))
    return (f'active=[{",".join(act_names)}] disarm=[{",".join(dis_names)}] '
            f'0x{int(active):X}/0x{int(disarm):X}')


# ── Safe-shutdown sequencing (Task 3.3: Ctrl-C must ALWAYS profiled-stow) ──
# on_shutdown runs an ordered, bounded, best-effort sequence: DISARM (mpc_active→0)
# → SETTLE → profiled DEACTIVATE. The settle exists because set_heartbeat_flags(0)
# only takes effect on the heartbeat thread's NEXT tick (≤ 1/HEARTBEAT_HZ away): the
# firmware REJECTS DEACTIVATE while mpc_active=1 (leg_deactivate.cpp guard), so
# firing the DEACTIVATE RPC immediately would race ahead of the flags=0 J→T
# heartbeat and get bounced with ERR_BUS_DOWN — leaving the legs standing. Waiting a
# couple of heartbeat periods lets the disarm land first. Bounded — never hangs.
_SHUTDOWN_DISARM_SETTLE_S = 2.0 / float(p.HEARTBEAT_HZ)   # ≈ 0.2 s at 10 Hz
# A forced Hand fan goes back to AUTO on shutdown (owner, 2026-11-08), so a fan
# switched on by hand stops once the motor cools instead of running until the
# Platform Teensy next reboots. One fast RPC, no wait for the status echo; the worst
# case (no bridge) is timeout x (1 + retries), inside the launch's SIGTERM window
# (tests/ros/test_bridge_launch_sigterm.py counts it).
_SHUTDOWN_HAND_FAN_RPC_TIMEOUT_S = 0.3
_SHUTDOWN_HAND_FAN_RPC_RETRIES = 1
_SHUTDOWN_HAND_FAN_BUDGET_S = _SHUTDOWN_HAND_FAN_RPC_TIMEOUT_S * (1 + _SHUTDOWN_HAND_FAN_RPC_RETRIES)
# Cap the shutdown DEACTIVATE so a stalled descent can't blow the ~8 s teardown
# budget. A healthy profiled stow reaches STOW+IDLE in ~2-4 s; this only bounds the
# stall case (DeactivateMonitor declares FAILED at timeout_s, the poll loop breaks).
_SHUTDOWN_DEACTIVATE_TIMEOUT_S = 6.0
# BUG-47: on_shutdown waits at most this long (just before the transport closes) for an
# aborted homing to finish its is_homed=False write; worst case for that worker is its
# current RPC + the IDLE RPC + the write (3 x 0.5 s x 3 attempts, the RPC defaults).
_SHUTDOWN_HOMING_ABORT_WAIT_S = 5.0

# ── One-call guard recovery (/recover, FIX 3) ──
# Recovery convergence gate: after trajectory_node reseeds its hold at the measured
# encoder, /recover (and the rerouted armed /clear_errors) clears the guard ONLY once
# the streamed u0 is within this of every leg — so the clear cannot re-trip the latch.
# Tightened 0.25 → 0.03 rev (2026-07-11 clear-errors jolt forensics): the old 0.25 was
# 2.5× the firmware 0.10 rev lead clamp, so a "converged" clear could still leave u0 up
# to 0.25 rev off the drifted encoder → the lead clamp SATURATED at re-enable and
# injected pos_gain × 0.10 = 40 × 0.10 = a 4 rev/s velocity step to the −10 A current
# rail on every leg (measured on both clear events). 0.03 rev is well under the lead
# clamp, so the firmware re-enable slew barely engages — the two fixes COMPOSE (Jetson
# minimises the residual; firmware bounds the worst case at the single choke point).
_RECOVER_U0_TOL_REV = 0.03
# Arming pre-check margin — a SEPARATE, deliberately looser gate than the recovery
# convergence one above. Kept at 0.25 rev: arming seeds trajectory_node's hold at the
# measured pose so u0 already sits ≈ the encoder, AND the firmware re-enable slew now
# bounds any residual at the arm edge too, so tightening this would only risk spurious
# arm rejections without a safety gain. (A quarter of the firmware 1.0 rev MAX_DEVIATION
# backstop — was half of the pre-2026-07-16 0.5 rev; the arm gate deliberately stays
# 0.25.) The recovery path does NOT reuse this — a diverged command cleared onto a
# latched guard is exactly what the tight 0.03 gate above must catch.
_ARM_U0_TOL_REV = 0.25
# The HAND lane's arm pre-check margin (FW 17): the same quarter-of-the-firmware-
# deviation-backstop derivation as the leg 0.25 above, against the hand's OWN
# MAX_DEVIATION_HAND_REV = 2.5 rev — 0.625 rev. NEVER the leg 0.25: the hand's
# honest telemetry lag at speed dwarfs a leg's, and the firmware constants this
# derives from are per-axis by design (the leg numbers must not touch axis 6).
_ARM_U0_HAND_TOL_REV = 0.625
# Bounded block on trajectory_node's reseed reply. The bridge runs a
# MultiThreadedExecutor, so a bounded wait here (in a ReentrantCallbackGroup) is safe.
_RECOVER_RESEED_TIMEOUT_S = 2.0
# Window /recover WAITS for trajectory_node's PROFILED DESCENT to walk the streamed
# u0 down onto the frozen encoder (u0 collapses over ~0.5-3 s at the sitting limits,
# each 40 Hz knot inside the pump gate — NOT the old instant one-frame reseed). Bounds
# the wait so a descent that never converges (froze in place) refuses rather than
# blocking the executor thread indefinitely.
_RECOVER_VERIFY_TIMEOUT_S = 4.0
# Bounded re-descend retries: the profiled descent targets the encoder SAMPLED AT
# INSTALL time, but during suppression the leg keeps drifting (~0.1 rev, closing the
# frozen lead offset — the Event-1 −0.102 rev plateau). If the descent converges u0
# onto that stale snapshot while the LIVE encoder has moved on, the convergence verify
# (which compares u0 vs live telemetry) plateaus above tol. Each retry re-samples the
# now-current encoder and re-installs the descent, chasing the settling leg; refuse
# after this many so a genuinely stuck leg does not block the executor thread forever.
_RECOVER_MAX_RESEED_ATTEMPTS = 3
# Manual-recovery hint appended to every armed-recovery REFUSAL (F5, 2026-07-11). When
# converge-first cannot complete (reseed timed out / refused / the descent never
# converged onto a stuck leg), the guard is left latched — so the refusal must tell the
# operator the always-available escape: DISARM (set_setpoint_output false → mpc_active=0,
# which has no external dependency and cannot deadlock) and then the plain /clear_errors
# clears straight through. Without this, an operator facing a stuck leg is left guessing.
_MANUAL_RECOVERY_HINT = ("manual recovery: disarm with set_setpoint_output=false, then "
                         "/clear_errors clears directly")


class _ConvergeAborted(Exception):
    """Unwinds ``_converge_command_onto_measured`` when its ``abort_check`` fires
    (``/recover_lane``: a real fault, an operator cancel or the deviation escape)."""


# ── /recover_lane: automatic recovery from a LATCHED streamed lane (2026-10-13) ──
# Owner decision 4 of R5 sitting 7 (`logbook/2026-10-13-skill-stack-r5-sitting-7-
# columns-pb.md`): a 45-57 ms Jetson stall latched the leg scheduled-playback group
# (HeartbeatT2J flags bit 15); the firmware then refuses every non-continuous frame
# and only a frame continuous with the held curve, or the out_en false→true ARM
# EDGE, clears it (leg_interp.cpp:504-543, 891-902). The sequence is converge (the
# `/recover` core, still ARMED) → rest → disarm → dwell → re-arm → confirm, with NO
# CLEAR_ERRORS and NO hand park. While disarmed the firmware transmits nothing
# (leg_interp.cpp:1512, the hand frame inside the same gate) and the ODrives hold
# their last input (watchdog disabled, `config/ODrive config Files/odrive_pro_*`),
# and the deviation/staleness guard is inert (fault_machine.cpp:440,450,503).
# Escape: a leg whose live guard residual passes HALF the 1.0 rev MAX_DEVIATION
# skips straight to the disarm — an abrupt disarm beats an E-STOP, which suppresses
# output just as abruptly. Judgement value, not measured (design open question 2).
_LANE_ESCAPE_DEV_REV = 0.5
# Rest check after converge: every leg |vel| below 0.05 rev/s and the hand below
# 0.2 rev/s on 3 consecutive FRESH telemetry samples, bounded at 1.0 s. Disarm only
# with both groups at rest: a disarm under a moving hand freezes its ODrive input
# mid-stroke (an abrupt stop). Judgement values, not measured.
_LANE_REST_TIMEOUT_S = 1.0
_LANE_REST_LEG_VEL_RPS = 0.05
_LANE_REST_HAND_VEL_RPS = 0.2
_LANE_REST_SAMPLES = 3
# Disarm: firmware-confirmed (bit 3 drops) within 1.0 s, then a 0.4 s dwell = four
# 10 Hz fault ticks, so the fault task gates out_en off and an ISR tick records it
# (without that the false→true arm edge never fires and the latch survives). 0.4 s (was 0.2 s,
# 2026-11-29): the forwarder-hold release needs two consecutive disarmed heartbeats at 10 Hz and
# must land inside the dwell with margin (0.2 s left ~100 ms).
_LANE_DISARM_TIMEOUT_S = 1.0
# FW 57 (U7b): how long the host waits for a firmware ladder to end. ACTIVATE: the
# firmware's own 10 s clock (A_TIMEOUT_US = GENTLE_MOVE_TIMEOUT_S, running since the
# request) plus 2 s of heartbeat and relay margin, counted from the Legs' arrival, so it
# can only be longer than the firmware needs. DEACTIVATE: its Legs are Idle at Stow when
# the monitor is done, so only heartbeat latency remains. Pre-wait: configure and the Hand
# jam current change expect no ladder at all; 2 s covers a HOME or HAND_MOVE_TO end edge.
_ACTIVATE_LADDER_END_S = float(hw.JB_OP_GENTLE_MOVE_TIMEOUT_S) + 2.0
_DEACTIVATE_LADDER_END_S = 3.0
_LADDER_PRE_WAIT_S = 2.0
# Heartbeats newer than the ladder request before an un-flagged one counts as its end: two,
# so a heartbeat built before the request but received after its reply cannot pass.
_LADDER_FRESH_HEARTBEATS = 2
_LANE_DISARM_DWELL_S = 0.4
# Re-arm: retried ONLY while another arm attempt holds `_arm_lock`; a precondition
# refusal fails at once (it is the operator or a fault taking over).
_LANE_ARM_TRIES = 3
_LANE_ARM_RETRY_S = 0.2
# Confirm: two consecutive FRESH heartbeats with bit 15 clear, fault NONE,
# MPC_ACTIVE set and `sched_refused` unchanged. 1.0 s, not the design's 0.5 s: the
# arm reaches the firmware on the next 10 Hz J2T heartbeat and comes back on a later
# T2J one, so two clean T2J beats after the edge can take ~0.5 s on their own.
_LANE_CONFIRM_TIMEOUT_S = 1.0
_LANE_CONFIRM_HEARTBEATS = 2
# The fallback every FAILED recovery names. It works from both end states (ARMED +
# latched: deactivate disarms first; DISARMED: the normal A3 path, and ActiveHandler
# re-arms on entry).
_LANE_FALLBACK_HINT = 'DEACTIVATE → ACTIVATE (IDLE then TRAJECTORY in the GUI)'

# ── Hand park: the RECOVERY way the hand leaves the stroke (2026-09-17/18) ──
# CONTRACT (amended 2026-09-18 evening): A STREAMED LANE MAY HOME THE HAND ONLY
# INSIDE THE FIRMWARE'S RESUME AND FOLLOW ENVELOPE — continuous from the knot
# the hand group is holding, peak <= JB_OP_GENTLE_MOVE_VEL_LIMIT_RPS (2.5 rev/s)
# and <= RECOVER_SLEW_ACCEL_RPS2 (5 rev/s²). OUTSIDE a disarm/arm edge, nothing
# else may move the hand. A schedule's opening REST is sized to that envelope by
# `schedule.floor_lift_s` (the node reads the measured hand and grows the REST's
# period: 9.63 rev takes 7.0 s), so homing is a WINDOW, not an op — and there is
# no band a schedule has to be inside before it may start.
#
# What this op is FOR, then: RECOVERY. One enforcement point (`_park_hand`) and
# two callers — guard-latch recovery, which DISARMS the wire, parks and reports
# (`_park_hand_disarmed`: `_svc_recover` both paths and the armed `/clear_errors`
# fallback, 2026-09-23), and the operator's `/park_hand` (which REFUSES an
# off-band hand on an ARMED wire: the firmware's command-stream interlock rejects
# the op, and a live lane would drag the parked axis back to its last knot). The 2026-09-18 first
# answer — a blocking `/park_hand` before every schedule plus a park-band
# precondition in `skill_node` — is DELETED: the band was measured against the
# ACTIVATE park (0.0 rev) while a schedule's REST leaves the hand at
# `sites.REST_HAND_REV` (0.3071 rev), so it refused every attempt after the
# first by construction ("the hand is at +0.3063 rev ... but the wire is ARMED").
#
# Why (2026-09-17 sitting, bag `2026-09-17_18-45-10`, latches at t=143.744 and
# 161.544): a latch leaves the hand wherever the stroke was — that sitting left
# it at 8.7382 rev, near full extension, with cmd and encoder agreeing to 1e-4
# (so the seed reconciliation had nothing to reconcile and correctly did
# nothing). `/clear_errors` cleared the latch and left it there. The next
# schedule's opening REST then planned the hand home over its own 1.625 s — a
# mean lane rate of ~5.4 rev/s — while the hand under the bridge's 2.0 rev lead
# authority physically follows at only ~0.83 rev/s. The command ran 3.07 rev
# BELOW the encoder and MAX_DEVIATION_HAND_REV (2.5) E-STOPPED the machine
# 0.69 s in. It happened twice, identically. What finally cleared it was the
# operator's DEACTIVATE → ACTIVATE: ACTIVATE fires AXIS_ALL, whose COMMAND phase
# TRAP_TRAJs axis 6 to HAND_ACTIVATE_POSITION_REV at GENTLE_MOVE_VEL_LIMIT_RPS
# (2.5 rev/s) and hands the axis back in PASSTHROUGH. The two schedules after it
# ran clean. This encodes that by hand-free.
#
# Fired as a SINGLE-AXIS ACTIVATE(HAND_AXIS): `leg_activate.cpp::resolve_targets`
# maps a single axis to that axis alone, so the legs are never commanded — they
# stay exactly where the converged descent left them. Safe against the live
# stream for two reasons, both firmware-side: the guard descent installs a
# HoldPlan that carries NO hand track (trajectory_node), so no streamed frame is
# commanding the hand across a recovery, and the interp's exceed-tick counting
# is gated on `out_en` (FW 18), which a firmware op suppresses. Afterwards the
# next plan's hand seed falls through to the MEASURED encoder — the parked
# position — because a hand-less frame clears `_last_hand_rev`.
#
# No-op band for "already parked". Wider than the firmware's own arrival
# tolerance (JB_OP_TARGET_REACHED_POS_TOL_REV = 0.01 rev) so encoder noise at
# the park cannot fire a pointless 10 s-budget op, and far below anything the
# next opening REST would have to walk out (0.1 rev ~= 3.3 mm of carriage travel
# at hand_mm_per_rev 32.567).
_HAND_PARK_BAND_REV = 0.10

# The park never fires ACTIVATE while a guard fault is still LATCHED — and
# CLEAR_ERRORS is acked by the LINK, not by the 10 Hz fault task that owns the
# latch. 2026-09-18 sitting (`temp/logs/launch_r2gate_20260918_1325.log`, lines
# 977-982 and 1010-1015): `armed /clear_errors` -> `_svc_recover` -> `CLEAR_ERRORS
# fired` -> the park's ACTIVATE(6) came back `ERR_BUS_DOWN` ("... and
# fault_state=MAX_DEVIATION is currently latched") -> `HAND NOT PARKED`, and the
# VERY NEXT line was `Teensy guard fault cleared (fault_state=NONE)`. The park
# lost a race it did not know it was in, by less than one fault tick, and the
# refusal then escalated through the armed `/clear_errors` disarm+direct-clear
# fallback — which is why the operator had to ACTIVATE/TRAJECTORY by hand twice.
# So: poll the SAME cached `HeartbeatT2J.fault_state` that
# "Teensy guard fault cleared" is derived from until it reads NONE, then park.
# 1.0 s = 10 heartbeats at the T->J 10 Hz rate against a latch the fault task
# clears on its own next tick (~100 ms), i.e. an order of magnitude of margin
# over the mechanism, and still far inside the operator's patience for a verb
# whose park itself takes ~4 s.
_GUARD_CLEAR_WAIT_S = 1.0

_HAND_NOT_PARKED_HINT = (
    "the next schedule's opening REST would walk the hand home at a rate the "
    "lead authority cannot follow and re-trip MAX_DEVIATION — DEACTIVATE then "
    "ACTIVATE (the AXIS_ALL park) before commanding motion")

# Decoded Platform-Teensy RobotState (relay read). Fields mirror
# Teensy_code_platform.ino RobotState (is_homed / levelling_complete / pose offset, rad).
RelayRobotState = namedtuple(
    "RelayRobotState",
    ["is_homed", "levelling_complete", "pose_offset_tiltX", "pose_offset_tiltY"])


def _decode_relay_robot_state(data: bytes) -> RelayRobotState:
    """Decode a 0x6E0 RobotState reply exactly as Teensy_code_platform.ino
    decodeStateCANMessage packs it: byte0 flags (bit0 is_homed, bit1 levelling),
    int16 LE tilt counts about X (bytes 1-2) and Y (bytes 3-4), converted to
    radians with the generated ``PLATFORM_STATE_TILT_COUNTS_PER_RAD``.

    Bytes 5-6 of the same frame carry the Platform Teensy's FW_VERSION and are
    decoded separately by ``rpc_args.decode_platform_fw_version`` — deliberately
    NOT folded into this namedtuple; see ``_platform_fw_version`` in ``__init__``
    for why. Byte 7 is reserved."""
    if len(data) < 5:
        raise ValueError(f"RobotState reply too short: {len(data)} bytes")
    flags = data[0]
    x = int.from_bytes(data[1:3], "little", signed=True)
    y = int.from_bytes(data[3:5], "little", signed=True)
    return RelayRobotState(
        is_homed=bool(flags & 0x1),
        levelling_complete=bool(flags & 0x2),
        pose_offset_tiltX=x / proto.PLATFORM_STATE_TILT_COUNTS_PER_RAD,
        pose_offset_tiltY=y / proto.PLATFORM_STATE_TILT_COUNTS_PER_RAD)


def _tilt_to_quat(tilt_x: float, tilt_y: float) -> Quaternion:
    """Convert inclinometer tilt readings to a ROS Quaternion — byte-identical to
    ``can_node._tilt_to_quat`` (can_node.py:1667), so ``robot_state.pose_offset_quat``
    carries the SAME value can_node published.

    ``tilt_x`` / ``tilt_y`` are absolute tilt angles (radians), not deltas. The
    conversion is stateless (no accumulation drift)."""
    q_roll = quaternion.from_rotation_vector([-tilt_x, 0, 0])
    q_pitch = quaternion.from_rotation_vector([0, -tilt_y, 0])
    result = (q_roll * q_pitch).normalized()
    quat = Quaternion()
    quat.x = result.x
    quat.y = result.y
    quat.z = result.z
    quat.w = result.w
    return quat


def _enum_name(enum_cls, value: int) -> str:
    """Best-effort enum-member name for a wire value (falls back to ``v<n>``)."""
    try:
        return enum_cls(value).name
    except ValueError:
        return f"v{value}"


class _ForwardedPump(SetpointPump):
    """Node-side mirror of the stream forwarder's pump (``stream_forwarder:=true``).

    The pump that builds frames runs in the forwarder process. This object keeps the
    attributes the node's readers use (``frames_built``, ``_prev_pos``,
    ``hand_ff_gain``, ``torque_ff_ramp_scale()`` ...), refreshed from the forwarder's
    10 Hz stats, and turns each mutator the node calls into the matching edge message
    (``pump_reset`` / ``torque_ramp`` / ``hand_ff``). It never builds a frame.
    """

    _notify = None        # set by the node: callable(t, **fields) -> bool (False = not delivered)
    _reset_gen = 0        # node-side reset generation, sent with pump_reset, echoed in stats

    def _tell(self, t, **fields):
        n = self._notify
        if n is not None:
            return n(t, **fields)
        return None

    def reset(self):
        super().reset()
        if self._notify is None:
            return                  # construction / flag-on spawn not done: no forwarder to tell
        # A stats message the forwarder built BEFORE it processed this reset still carries
        # the old _prev_pos / last_u0; the node ignores stats older than this generation.
        self._reset_gen += 1
        if self._tell('pump_reset', gen=self._reset_gen) is False:
            self._reset_gen -= 1    # never delivered: the forwarder's own state stands

    def restart_torque_ramp(self):
        super().restart_torque_ramp()
        self._tell('torque_ramp')

    def set_hand_ff_gain(self, k):
        super().set_hand_ff_gain(k)
        self._tell('hand_ff', k=float(self.hand_ff_gain))

    def build(self, cmd, t_origin_us):
        raise RuntimeError('frames are built in the stream forwarder process')


class _SetpointCommandSource:
    """SUB-only connection to the setpoint command PUB (trajectory_node) (tcp://127.0.0.1:5557).

    **The Jetson-relay→Teensy-side switch.** Previously this read motor_guard's
    *already-interpolated* 500 Hz telemetry on :5556 (the Jetson-relay path); it now reads
    the **40 Hz setpoint command stream** on :5557 (``ipc.SETPOINT_COMMAND_ADDR``,
    ``ipc.TOPIC_SETPOINT_CMD``) — the same ``make_setpoint_command`` dicts motor_guard
    consumes — so the Teensy does the 500 Hz interpolation (Teensy-side path). motor_guard
    leaves the leg path; its :5556 output simply goes unconsumed.

    Subscribes to the ``setpoint`` topic specifically (not ``b''``): :5557 also
    carried the HardwarePlant fallback-enable message, which is not a setpoint
    (HardwarePlant was removed with the MPC chain 2026-09-01, tag mpc-final; the topic filter stays
    because it is the correct thing to do regardless).

    Deliberately does NOT reuse ``jugglebot.motion.ipc.BridgeIPC`` (that BINDS the
    command PUB on :5555, which ``motion_bridge_node`` used to bind — two binds
    on one address fail; that node was removed 2026-09-01, tag mpc-final, but the
    BindIPC reuse is still wrong for other reasons below) and does NOT import
    ``ipc`` at module scope (``ipc``
    imports zmq/msgpack eagerly; the address/topic literals below mirror
    ``ipc.SETPOINT_COMMAND_ADDR`` / ``ipc.TOPIC_SETPOINT_CMD``). Mirrors BridgeIPC's SUB
    tuning (RCVHWM=2 + drain-to-latest) and the msgpack wire format
    (``[topic, msgpack(dict)]``). zmq/msgpack are imported lazily so a read-only
    / setpoint-disabled bridge has no hard dependency on them.
    """

    def __init__(self, addr: str = 'tcp://127.0.0.1:5557',
                 topic: bytes = b'setpoint'):   # = ipc.SETPOINT_COMMAND_ADDR / TOPIC_SETPOINT_CMD
        import zmq  # lazy — only when setpoint output is enabled
        self._zmq = zmq
        import msgpack
        self._msgpack = msgpack
        self._ctx = zmq.Context()
        self._sub = self._ctx.socket(zmq.SUB)
        self._sub.setsockopt(zmq.RECONNECT_IVL, 100)       # match BridgeIPC
        self._sub.setsockopt(zmq.RECONNECT_IVL_MAX, 200)
        self._sub.setsockopt(zmq.RCVHWM, 2)                # bounded queue
        self._sub.connect(addr)
        self._sub.setsockopt(zmq.SUBSCRIBE, topic)         # setpoint_cmd frames only
        self._sub.setsockopt(zmq.RCVTIMEO, 0)              # non-blocking
        # Drain accounting (2026-11-13 Sitting debrief): every frame this drain
        # discards in favour of a newer one. Forwarding stays newest-only; these
        # only make the discard visible. Written by the one thread that calls
        # recv_latest; `last_drops` is overwritten on EVERY call (0 on the common
        # path), the rest only when a frame was discarded (no allocation then:
        # the discarded dicts are kept by reference, formatted by the caller).
        self.drops_total = 0          # cumulative older frames discarded
        self.last_drops = 0           # discarded by the LAST recv_latest call
        self.last_drop_oldest = None  # oldest discarded frame dict of that call
        self.last_drop_newest = None  # newest discarded frame dict of that call
        self.last_drop_wall_s = 0.0   # time.time() at that drain

    def recv_latest(self) -> dict | None:
        """Drain the SUB and return the latest setpoint command dict, or None.

        TWIN: ``teensy_link.stream_forwarder.drain_newest`` is the same newest-only
        drain for the forwarder process (``stream_forwarder:=true``). The two are kept
        independent on purpose (the A/B needs both paths selectable);
        ``tests/ros/test_teensy_bridge_node_stream_forwarder.py`` asserts they agree.

        Newest-only by design: under the stamped-knot protocol (FW 22) each frame
        carries three knots (u0, u1, u2) of the same plan and the firmware itself
        promotes the newest DUE frame (leg_interp.cpp sched_tick_begin), so an
        older frame drained in the same call as a newer, already-due one could
        only ever be superseded. Each discarded frame is still COUNTED
        (``drops_total`` / ``last_drops``) so a thinned stream is visible.
        """
        latest = None
        n = 0
        oldest = None
        while True:
            try:
                frames = self._sub.recv_multipart(flags=self._zmq.NOBLOCK)
                cmd = self._msgpack.unpackb(frames[1], raw=False)
            except self._zmq.Again:
                break
            if latest is not None:
                if n == 0:
                    oldest = latest
                n += 1
                self.last_drop_newest = latest
            latest = cmd
        self.last_drops = n
        if n:
            self.drops_total += n
            self.last_drop_oldest = oldest
            self.last_drop_wall_s = time.time()
        return latest

    def close(self) -> None:
        try:
            self._sub.close()
            self._ctx.term()
        except Exception:  # noqa: BLE001
            pass


# ── Hand-jam recovery (motion/hand_jam.py, 2026-10-04) ──
# The client-side bound on one HAND_MOVE_TO round trip: the firmware's own
# op timeout is 10 s (then IDLE + ERR_TIMEOUT), so 12 s always sees its reply.
_HAND_MOVE_TO_TIMEOUT_S = 12.0
# A Ball Butler throw counts as "pending" for this long after its goal ends
# (the CMD_RESULT arrives at the release): <= ~1 s of flight for the apexes
# flown, plus the design's 1 s margin. The jam's lower waits it out (<= 5 s).
_HAND_JAM_BB_LAND_S = 2.0
# How long /recover blocks on a resumed jam sequence (lower <= ~4 s at
# 2.5 rev/s, plus a stall's raise + the final raise).
_HAND_JAM_RESUME_WAIT_S = 60.0


class _HandMoveSlot:
    """The jam worker's one live HAND_MOVE_TO (jam worker thread only).

    HAND_MOVE_TO's reply is DEFERRED to the move's end, so the move is sent
    with ``hand_move_to_nowait`` and polled here while the worker watches the
    telemetry (the raise-tracking check and the lower's stall monitor must
    run DURING the move). A newer move RETARGETS the running one in the
    firmware (its reply comes back OK/SUPERSEDED): the older call is
    released on the spot, so its late reply can never be read as the newer
    move's outcome. That retarget is how the hold-at-measured and the
    raise-again are commanded — never by waiting on the firmware's 10 s move
    timeout, which IDLEs the hand onto whatever is under it.
    """

    def __init__(self, node):
        self._node = node
        self._call = None
        self._t0 = 0.0
        self._result = (True, False, '', '')   # (done, ok, status, msg)

    def snapshot(self):
        call = self._call
        if call is not None:
            if call.done():
                self._call = None
                self._result = (True,) + self._node._hand_move_reply(call.result)
            elif time.monotonic() - self._t0 > _HAND_MOVE_TO_TIMEOUT_S:
                call.release()
                self._call = None
                self._result = (True, False, 'RPC_TIMEOUT',
                                f'no HAND_MOVE_TO reply in {_HAND_MOVE_TO_TIMEOUT_S:.0f} s '
                                f'— move state unknown')
        return self._result

    def start(self, target_rev, vel_rps):
        old, self._call = self._call, None
        if old is not None:
            old.release()      # superseded: its late SUPERSEDED reply is dropped
        ok, status, msg, call = self._node.teensy_hand_move_to_nowait(target_rev, vel_rps)
        if not ok:
            self._result = (True, False, status, msg)
            return hj.IntentResult(False, status, msg)
        self._call, self._t0 = call, time.monotonic()
        self._result = (False, False, '', '')
        return hj.IntentResult(True, 'STARTED')


def classify_tilt_reply(data):
    """Classify a 0x7DE TILT_READING reply from its RAW words, before any float comparison (a NaN
    fails every bound check, which would hide the reason). Returns ``(kind, value)``:

    * ``('not_ready', None)`` / ``('read_failed', None)``: the FW 11 invalid reply, bytes 0-3 =
      ``PLATFORM_TILT_INVALID_NAN_BITS`` and bytes 4-7 = that | reason (both u32 LE, both quiet NaNs);
    * ``('legacy_failure', None)``: FW <= 10's failure reply, (pi, pi);
    * ``('ok', (tiltX, tiltY))``: anything else (the caller still applies its |tilt| bound).
    """
    w0, w1 = struct.unpack('<II', bytes(data[:8]))
    nan = proto.PLATFORM_TILT_INVALID_NAN_BITS
    if w0 == nan and (w1 & ~0xFF) == nan:
        reason = w1 & 0xFF
        if reason == proto.PLATFORM_TILT_REASON_NOT_READY:
            return 'not_ready', None
        return 'read_failed', None          # READ_FAILED, and any reason this host does not know
    x, y = struct.unpack('<ff', bytes(data[:8]))
    if abs(x - math.pi) < 1e-4 and abs(y - math.pi) < 1e-4:
        return 'legacy_failure', None
    return 'ok', (x, y)


class TeensyBridgeNode(Node):
    """ROS 2 node bridging the can-bridge Teensy UDP link to production topics.

    Args:
        client: An optional already-constructed :class:`TeensyLinkClient`. When
            ``None`` (production), one is built from the node's parameters and
            started. Tests inject a loopback client paired with ``FakeTeensy``.
            When injected, the node does NOT take ownership — it will not stop
            the client on shutdown (the test fixture owns its lifecycle).
    """

    # stream_forwarder:=true: an undelivered disable / link(False) to a LIVE forwarder is
    # retried every 10 Hz tick; past this it is killed (a dead forwarder is the safe state).
    _FWD_UNREACH_KILL_S = 0.5

    def __init__(self, client: TeensyLinkClient | None = None,
                 setpoint_source=None, boot_state_read: bool = True,
                 stow_on_shutdown: bool = True):
        super().__init__('teensy_bridge_node')
        # BUG-58 cpu_partition (opt-in, default OFF): pin this process FIRST,
        # before the client's RX/heartbeat threads and the forwarder exist, so
        # all of them inherit the stream cores.
        self.declare_parameter('cpu_partition', False)
        self.declare_parameter('stream_cpus', list(_tuning.DEFAULT_STREAM_CPUS))
        if bool(self.get_parameter('cpu_partition').value):
            ok, txt = _tuning.pin_process(
                self.get_parameter('stream_cpus').value)
            if ok:
                self.get_logger().info(
                    'BUG-58 cpu_partition ON: teensy_bridge_node pinned to '
                    'cpus %s' % txt)
            else:
                self.get_logger().warning(
                    'BUG-58 cpu_partition requested but NOT applied '
                    '(fail-open, scheduling unchanged): %s' % txt)
        # Record DEBUG detail in the node log (the launch shell filters it out of
        # the screen). Safe here: this node has no per-frame / per-tick debug()
        # call, and every debug() line is an event-level line.
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        # On a clean shutdown (Ctrl-C of the launch), profiled-stow the platform
        # before transport teardown — the Teensy-side analogue of can_node.on_shutdown's
        # _gently_move_to_setpoint(0.0, deactivating=True). Default True in
        # production; unit tests (which call on_shutdown against a FakeTeensy that
        # never completes the descent) pass False via _build_paired_node.
        self._stow_on_shutdown = bool(stow_on_shutdown)

        # ── Install-skew self-check ────────────────────────────
        # Runs FIRST, before the RX thread exists: _record_bridge_fw_version
        # renders this verdict from the RX thread, and the check must not be a
        # value that thread can observe half-written. Two file reads, once.
        # One log call per verdict, each at a FIXED severity on its own source
        # line — Foxy's rcutils logger caches severity per line and RAISES on a
        # flip (971d12c), so a single call site with a computed level would be a
        # crash waiting for the first stale install.
        self._install_skew, self._install_skew_detail = install_skew_verdict()
        if self._install_skew == INSTALL_SKEW_STALE:
            self.get_logger().error(
                'INSTALL_SKEW: FAIL — this node is NOT running the repo source. '
                + self._install_skew_detail + '. BRIDGE_FW_CHECK cannot see '
                'this: it compares the flashed firmware against the LIVE '
                'teensy_link tree, so it reads OK while this node runs a stale '
                'build (2026-08-14: an S3 conviction bag recorded no /ring_diag '
                'for exactly this reason). FIX: cd ros_ws && colcon build '
                '--packages-select jugglebot, then RELAUNCH. Nothing is '
                'refused — advisory only.')
        elif self._install_skew == INSTALL_SKEW_UNKNOWN:
            self.get_logger().warning(
                'INSTALL_SKEW: INCONCLUSIVE — ' + self._install_skew_detail
                + '. Treat this node build as UNVERIFIED; it is not evidence '
                'that the install is fresh.')
        else:
            self.get_logger().info(
                'INSTALL_SKEW: OK — node build matches repo source')
            self.get_logger().debug(
                'INSTALL_SKEW: OK — ' + self._install_skew_detail)

        # ── Parameters ─────────────────────────────────────────
        self.declare_parameter('teensy_ip', p.TEENSY_IP)
        # SAFETY-CRITICAL: setpoint output is OFF by default. Wired in Commit 3.
        self.declare_parameter('enable_setpoint_output', False)
        self.declare_parameter('heartbeat_timeout_s', _HEARTBEAT_TIMEOUT_S)
        # which axes the encoder_search service runs index
        # search on. Default = all legs; set to e.g. [0] for the standalone-leg
        # bench rig (node 0 = axis 0).
        self.declare_parameter('encoder_search_axes', list(range(p.NUM_LEGS)))
        # which axes the home service homes (sequentially — the
        # firmware homes one axis at a time). Default = all legs + the HAND (axis 6),
        # matching can_node._home_robot (JUGGLEBOT_AXES = legs + hand). The hand homes
        # with Homing::HAND_* params after its gains are applied host-side; a leg-only
        # bench rig sets e.g. [0], which then excludes the hand automatically.
        self.declare_parameter('home_axes', list(range(p.NUM_LEGS)) + [_HAND_AXIS])
        # which axes the configure + activate services act on.
        # configure applies gains + vel/curr limits + POSITION/PASSTHROUGH (the
        # Teensy-side _setup_odrives, for the hand too — closes the "configure the hand"
        # parity gap). activate fires the TRAP_TRAJ move to the active pose (legs
        # only; ACTIVATE is rejected on the hand). Default = all legs + the hand;
        # set to e.g. [0] for the standalone-leg bench rig.
        self.declare_parameter('configure_axes', list(range(p.NUM_LEGS)) + [_HAND_AXIS])
        self.declare_parameter('activate_axes', list(range(p.NUM_LEGS)))
        self.declare_parameter('deactivate_axes', list(range(p.NUM_LEGS)))
        # Hand torque-FF gain K (dimensionless, wire.hand_ff_gain — C2FF spec,
        # U3a). Declared default stays 0.0 = arm A (no hand torque
        # feedforward) as the bare-launch fail-safe — a `ros2 run` with no
        # launch file, or a launch file that doesn't override it, gets no
        # torque FF. The real launch (jugglebot_launch.py) has set 0.7 since
        # 2026-09-16, the R3 apex-ladder-adopted operating value (see
        # logbook/2026-09-16-apex-ladder-k07-ab-result.md). Live-updatable
        # (see _on_set_parameters); an out-of-range/non-finite `ros2 param set`
        # REFUSES the set (rather than silently clamping) so a bad value
        # surfaces immediately instead of applying a different number than
        # requested. Goes straight to the wire (2026-09-15: the readback gate
        # was removed — see logbook/2026-09-15-hand-torque-ff-gate-removed.md;
        # the operator must confirm the hand ODrive's `input_torque_scale`
        # matches the wire scale before arming K > 0).
        self.declare_parameter('hand_torque_ff_gain', 0.0)
        # Hand-jam detector + recovery (motion/hand_jam.py). Bridge parameters,
        # not YAML, for now (until 2026-11-06 a YAML edit + regen changed the
        # Admissible box's gate hash and forced a ~22 min re-sweep; the box is
        # gone, the placement stands unreviewed). Each is
        # validated together in `_hand_jam_load_config`.
        _hj_defaults = hj.JamConfig()
        for _hj_name in hj.JamConfig.ROS_PARAMS:
            _hj_v = getattr(_hj_defaults, _hj_name)
            self.declare_parameter(f'hand_jam.{_hj_name}',
                                   list(_hj_v) if isinstance(_hj_v, tuple) else _hj_v)
        # The bench handle's cruise (/hand_move_to): the ACTIVATE park's own
        # 2.5 rev/s is the firmware ceiling; 1.0 rev/s (33 mm/s) is slow
        # enough for the operator to watch the detector fire and the relief
        # land before the pinch builds. Not a JamConfig field: the recovery
        # itself never reads it.
        self.declare_parameter('hand_jam.bench_vel_rps', 1.0)

        self._heartbeat_timeout_s = float(
            self.get_parameter('heartbeat_timeout_s').value)

        # hand_torque_ff_gain's declared/launch-override value bypasses the
        # add_on_set_parameters_callback below (that only fires on a LATER
        # ros2-param-set, not on declare/launch-override) — validate the
        # initial value the same way here, falling back to the safe 0.0
        # rather than raising out of __init__ on a bad launch file.
        _initial_hand_ff_gain = self.get_parameter('hand_torque_ff_gain').value
        try:
            _initial_hand_ff_gain = float(_initial_hand_ff_gain)
            if not (math.isfinite(_initial_hand_ff_gain)
                    and 0.0 <= _initial_hand_ff_gain <= HAND_FF_GAIN_MAX):
                raise ValueError('out of range')
        except (TypeError, ValueError):
            self.get_logger().error(
                f'hand_torque_ff_gain initial value {_initial_hand_ff_gain!r} is '
                f'invalid (must be finite, 0 <= K <= {HAND_FF_GAIN_MAX}) — '
                'falling back to the safe default 0.0')
            _initial_hand_ff_gain = 0.0
        self.add_on_set_parameters_callback(self._on_set_parameters)

        # ── Transport client ───────────────────────────────────
        if client is None:
            teensy_ip = str(self.get_parameter('teensy_ip').value)
            self._client = TeensyLinkClient(
                teensy_addr=(teensy_ip, p.PORT_STREAM))
            self._own_client = True
        else:
            self._client = client
            self._own_client = False
        # start() is idempotent — safe whether the client is fresh or injected.
        self._client.start()

        # Inbound RPC server + the wall-clock anchor (ADR-0008). The Teensy is
        # the time-sync master; we answer its TIME_OF_DAY_QUERY with our
        # CLOCK_REALTIME. Registered unconditionally — it is read-only and safe.
        self._rpc_server = RpcServer(self._client)
        self._tod = TimeOfDayServer(self._rpc_server)

        # Outbound RPC client (used by the service surface in Commit 4).
        self._rpc = RpcClient(self._client)

        # ── Hand config state (byte-identical to can_node) ────────────
        # The gains/limits the bridge applies to the HAND ODrive (axis 6). Seeded
        # from config defaults (odrive.DEFAULT_*), updated by set_hand_gains. Used by
        # the cold-start hand configure/home path (refuse-flash-defaults) + the
        # set_hand_gains service. Mirrors can_node.py:135-137.
        self._hand_gains = dict(odrive.DEFAULT_HAND_GAINS)
        self._hand_vel_limit = odrive.DEFAULT_VEL_CURR['hand_vel']
        self._hand_curr_limit = odrive.DEFAULT_VEL_CURR['hand_curr']
        # Latest sniffed hand command (HAND_CMD_ECHO) → hand_telemetry cmd fields.
        # Mirrors can_node._last_hand_cmd (can_node.py:159).
        self._last_hand_cmd = {'pos': 0.0, 'vel': 0.0, 'tor': 0.0}

        # ── Latest-frame state (written on RX thread, read on ROS thread) ──
        self._lock = threading.Lock()
        self._latest_telemetry: Telemetry | None = None
        # Freshness bookkeeping for the /robot_state honesty gate (see
        # _publish_robot_state). _telemetry_gen advances on every accepted
        # TELEMETRY frame; _robot_state_pub_gen records which generation was last
        # published, so equality means "nothing new arrived since". -1 seeds a
        # value no generation can equal, so the first real publish always goes.
        self._telemetry_gen = 0
        self._robot_state_pub_gen = -1
        self._robot_state_stale_skips = 0
        self._robot_state_consec_skips = 0
        # /udp_diag level state: the CRC + decode error total at the previous
        # tick. The level is derived from the DELTA, not the total, because the
        # totals are cumulative-since-node-start — one corrupted frame at boot
        # would otherwise latch WARN for the whole session and stop meaning
        # anything. -1 seeds a value no total can equal; the first tick
        # therefore establishes the baseline and never WARNs off it.
        self._udp_diag_prev_errors = -1
        self._latest_heartbeat: HeartbeatT2J | None = None
        # Generation counter on the heartbeat, same idea as _telemetry_gen: the
        # latency monitor samples lead_clamp_mask off the LATEST heartbeat at
        # 10 Hz, and without this it could not tell a fresh heartbeat from the
        # same one read twice. Counting a stale repeat would let a link that
        # died mid-clamp hold the duty at 1.0 forever.
        self._heartbeat_gen = 0
        # Latest HAND_SENSOR frame (hand ball-present switch) + the JETSON
        # MONOTONIC arrival time. None until the first frame: that is the
        # tri-state UNKNOWN, and it is also what an unflashed bridge (no Phase
        # 3/4 firmware) looks like forever. The arrival time is deliberately
        # host-monotonic — t_bridge_us is a foreign wall clock (§ Architecture).
        self._latest_hand_sensor: HandSensor | None = None
        self._latest_hand_sensor_mono = 0.0
        # Latest CAN_ERRORS frame (CAN3 wire-error + fault-confinement counters,
        # 1 Hz from the bridge). Read-only instrument: nothing gates on it — it
        # exists so the CAN3 error CLASS is visible from a rosbag instead of only
        # over a USB serial console (2026-07-29 CAN3 flap, layer 2). A bridge
        # older than FW 5 never sends it, so None is a normal steady state.
        self._latest_can_errors: CanErrors | None = None
        # Latest BRIDGE_TX_DIAG frame (per-bus CAN TX deferral/queue pressure,
        # 1 Hz from the bridge; its hand_* per-stage exit tally was removed at
        # PROTOCOL_VERSION 7 with the hand_ops conduit it measured). Read-only
        # instrument on the same terms as _latest_can_errors: cumulative
        # counters, so no arrival stamp is kept — a stale copy is a truthful
        # floor. A bridge older than FW 9 never sends it, so None is a normal
        # steady state and must render as such rather than as zeros.
        self._latest_bridge_tx_diag: BridgeTxDiag | None = None
        # Latest LEG_CLAMP_DIAG frame (per-leg lead-clamp engagement and
        # stale-anchor tick counts, 1 Hz from can-bridge FW 31+). Same terms as
        # _latest_bridge_tx_diag: cumulative since boot, no arrival stamp, and
        # None is the normal steady state against an older bridge.
        self._latest_leg_clamp_diag: LegClampDiag | None = None
        # Latest BRIDGE_IDENTITY frame + the version verdict derived from it.
        # The verdict is recorded once per CHANGE (see _record_bridge_fw_version)
        # rather than on every 1 Hz frame, so a skew logs once instead of 3600
        # times an hour; _bridge_fw_version_seen is what makes "same value again"
        # distinguishable from "first value".
        self._latest_bridge_identity: BridgeIdentity | None = None
        self._bridge_fw_version_seen: int | None = None
        # FW 57 bus role map: last map the board reported (announce-on-change) and
        # the latched mismatch text the arm gate refuses on (None = no mismatch).
        self._bridge_roles_seen: dict | None = None
        self._bridge_role_mismatch: str | None = None
        # Last fault_state seen on the T→J heartbeat, for edge-triggered logging in
        # _publish_link_status. None = nothing seen yet (so the first NONE is silent).
        self._last_fault_state: int | None = None
        # Monotonic timestamp of the last persistent "GUARD LATCHED" reminder (see
        # _GUARD_LATCH_REPEAT_S). None while no fault is latched; anchored to the
        # fault edge so the first repeat lands _GUARD_LATCH_REPEAT_S after it.
        self._last_guard_latch_log_t: float | None = None
        # Per-axis dropout-EPISODE state for the reshaped WARN above.
        # `_hb_stale_since[i]`: monotonic onset of axis i's current episode
        # (None = not stale). `_hb_stale_enc_at_onset[i]`: that axis's
        # cumulative enc_frames census at onset (None = no /cache_diag yet), so
        # the clearing line can report how many ENCODER frames went with the
        # heartbeats. `_hb_stale_episodes[i]`: cumulative completed episodes,
        # surfaced on /link_status. `_hb_stale_onset_warn_t[i]`: per-axis
        # throttle anchor for the >= _HB_STALE_ONSET_WARN_S onset WARN.
        self._hb_stale_since: list = [None] * _NUM_AXES
        self._hb_stale_enc_at_onset: list = [None] * _NUM_AXES
        self._hb_stale_episodes: list = [0] * _NUM_AXES
        self._hb_stale_ms_max: list = [0] * _NUM_AXES
        self._hb_stale_onset_warn_t: list = [None] * _NUM_AXES
        # Latest per-axis enc_frames census (FW 23 CacheDiag), kept so an
        # episode's encoder count can be differenced across it.
        self._latest_enc_frames: list | None = None
        # Latest per-axis encoder AGE max (us, /cache_diag 1 s window) and its
        # max over the current hb-stale episode: a frame COUNT hid 100 ms stalls.
        self._latest_enc_age_max_us: list | None = None
        self._hb_stale_age_max_us: list = [0] * _NUM_AXES
        self._latest_profile: Profile | None = None
        # Per-axis latest Diagnostic (one axis per frame on the wire), plus its
        # host-arrival time (monotonic). The arrival times gate the BB axes'
        # robot_state append (_build_bb_motor_states): BB diag is a fixed 1 Hz,
        # so "no BB diag for 3 s" means the uplink slot died and a frozen stash
        # must not keep the BB entries alive. Platform axes (0..6) don't read
        # their arrival times today (the Telemetry-gate covers them).
        self._latest_diag: dict[int, Diagnostic] = {}
        self._latest_diag_mono: dict[int, float] = {}

        # Catching cone state (cone uplink). Catch events are
        # DISCRETE — every one is queued and published exactly once (the
        # stash-latest pattern above would drop impacts that arrive between
        # timer ticks); heartbeats are state — latest wins. The connected
        # gate mirrors can_node: a cone heartbeat within the CAN timeout.
        self._cone_catch_queue: list = []   # [(decoded CatchEvent, host_arrival_us)]
        self._latest_cone_hb = catching_cone.ConeHeartbeat()
        self._cone_hb_received = False
        self._cone_last_hb_mono = 0.0
        self._cone_hb_timeout_s = proto.CC_HEARTBEAT_TIMEOUT_MS / 1000.0

        # Wave camera adapter (ESP32 on the cone-role bus, ADR-0014). Its
        # uplink rides CONE_FRAME like the cone's; IDs 0x7E2-0x7E7. Heartbeat
        # and INFO pages are state (latest wins); REC_EVENTs are discrete
        # (queued, published once) AND kept in a short recent list the
        # record_start/record_stop services wait on for their cmd_seq echo.
        # Everything below is guarded by _wave_cv (its own lock: a service
        # waits on it for seconds, and must not hold self._lock).
        self._wave_cv = threading.Condition()
        self._wave_hb = wave_camera.WaveHeartbeat()
        self._wave_hb_received = False
        self._wave_last_hb_mono = 0.0
        self._wave_hb_count = 0         # heartbeats received; camera/clear_faults waits on it
        self._wave_hb_timeout_s = proto.WAVE_HEARTBEAT_TIMEOUT_MS / 1000.0
        self._wave_info = {}            # page -> WaveInfoPage (latest)
        self._wave_event_queue = []     # [(WaveRecEvent, wall_us, rec_seq_u32)] for the drain
        self._wave_recent_events = []   # [(arrival_index, WaveRecEvent)] for the services
        self._wave_event_index = 0
        self._wave_tracker = wave_camera.WaveRecordingTracker()
        self._wave_recordings_total = 0
        # Intent stream state. session_id = this node's start time (Unix s):
        # a change tells the adapter to reset recordings_this_session.
        self._wave_desired = 0
        self._wave_cmd_seq = 0
        self._wave_session_id = int(time.time()) & 0xFFFFFFFF

        # Link-loss deferred-stow latch (the bridge's UDP-link watchdog — the
        # Jetson↔Teensy analog of can_node._watchdog_check; the CAN-side latch is
        # owned by the Teensy firmware). See teensy_link/fault_logic.py.
        self._link_latch = LinkLossLatch()
        self._last_link_lost = False  # edge detector for logging
        # CAN3 (Jugglebot core) bus-health edge detector for the firmware-validation cold-start
        # reconnect re-trigger. None until the first heartbeat; only a recovery from
        # a DEGRADED state (WARN/BUS_OFF → OK) fires the conservative re-read — the
        # boot UNKNOWN→OK first-connection is excluded (the boot read already ran).
        self._last_bus1_health = None
        # Logging-only edge detectors for the core-bus health word and the firmware
        # CAN-fault latch (jugglebot/can_bus_log.py); fed at 10 Hz from
        # _publish_link_status, never read by any Fault decision.
        self._bus_health_log = _can_log.BusHealthTracker()
        self._can_fault_watch = _can_log.CanFaultWatch()
        # FW 57: the sustained-BUS_OFF verdict (the only bus-off Fault source), the safety
        # counter rises and the ladder state transitions (console only).
        self._busoff_sustain = _can_log.BusOffSustain()
        self._safety_watch = _can_log.SafetyCounterWatch()
        self._ladder_watch = _can_log.LadderStateWatch()
        self._ladder_ev_dedup = _ladder_event.LadderEventDeduper()
        # FW 57 (U7b): the last LADDER_EVENTs (index, record), the index being
        # _ladder_ev_logged at receipt; one lock serialises the forwarder take (timer and
        # the operation threads both drain). _activate_abnormal: the failure text of the
        # last ACTIVATE that ended abnormally (None after a clean one): arming is refused
        # while it is set. _arm_refused_base: arm_refused_ladder while disarmed.
        self._ladder_ev_lock = threading.Lock()
        self._ladder_ev_recent = deque(maxlen=32)
        self._last_ladder_event = None
        self._last_ladder_event_mono = None
        self._activate_abnormal = None
        self._arm_refused_base = None
        self._ladder_ev_logged = 0
        # The CAN3-reconnect conservative re-read does bounded retries + sleeps
        # (~1.9 s worst case), so it runs on a short-lived daemon thread and never
        # stalls the 100 Hz publish (which shares _health_check's callback group;
        # audit 2026-06-29 MEDIUM). This guard keeps at most one re-read in flight
        # (the recovery edge is one-shot). See _read_cold_start_state_conservative_async.
        self._cold_start_reread_inflight = False

        # ── Heartbeat: ALWAYS mpc_active=0 at startup ──────────
        # flags=0 ⇒ mpc_active clear. set_heartbeat_flags(0) AFTER start_heartbeat
        # makes the pin STRUCTURAL: start_heartbeat is a no-op against an already-
        # running heartbeat thread (an injected, pre-started client), so without
        # this explicit clear a stale flags=1 could survive construction. The
        # defensive 0-write closes that — mpc_active=0 on every startup path.
        self._mpc_active = False
        # FEAT-31 follow-up: firmware sched_stops baseline / WARN rate limit.
        self._sched_stops_seen = None
        # BUG-119: the per-group STOP record sequence numbers (legs, Hand) at the
        # last WARN check, so the WARN can say which group stopped.
        self._sched_sr_seen = None
        # FEAT-46 (FW 42): one line per firmware STOP record, classified.
        self._stop_record_log = StopRecordLog()
        self._sched_stops_warn_mono = 0.0
        # BUG-58 (FW 38 / PROTOCOL 11): the last ~1 s of heartbeat samples of the
        # firmware scheduled-lane counters + frame-age windows, for the STOP WARN,
        # and the disarm-edge state (a STOP at the 1->0 fall WARNs once).
        self._sched_hist = deque(maxlen=_SCHED_HIST_LEN)
        self._sched_hist_gen = None
        self._sched_prev_armed = False
        self._sched_fall_mono = None
        # FEAT-41 (FW 40 / PROTOCOL 12): downlink loss accounting. The host's
        # sent count is sampled on the RX thread when a heartbeat lands (so at
        # most a frame or two is in flight), the tracker and the ring are fed
        # from the 10 Hz link_status timer, and one summary line is logged each
        # time streaming ends.
        self._latest_heartbeat_sent = 0
        self._dn_loss = DownlinkLossTracker()
        self._dn_hist = deque(maxlen=_SCHED_HIST_LEN)
        self._dn_hist_gen = None
        self._dn_prev_armed = False
        self._dn_episode = None     # (t0, sent, lost, counters) at the arm edge
        self._dn_settle = 0         # heartbeats left before the summary
        # 2026-11-01 observability (BUG-34): forwarding-thread gap monitors. The
        # emitter's max_emit_gap_ms cannot see a stall of THIS process; these
        # can. fwd = spacing of successful sends; loop = spacing of
        # _setpoint_loop iterations (~1 kHz idle poll, so a long one = starved).
        self._fwd_gap = GapTracker(window_s=1.0, idle_s=1.0)
        self._loop_gap = GapTracker(window_s=1.0, idle_s=5.0)
        self._fwd_gap_latch = EpisodeLatch(SCHED_COVER_MS)
        self._gap_snap = (EMPTY_STATS, EMPTY_STATS)   # (forward, loop)
        # 2026-11-29: loop stalls over setpoint_stall_log_ms are recorded with their
        # own wall-clock end time by the setpoint thread (no logging there) and
        # logged by the 10 Hz timer (_drain_stall_ring). Observability only.
        self.declare_parameter('setpoint_stall_log_ms', 20.0)
        self._stall_ring = StallRing(
            threshold_s=float(self.get_parameter('setpoint_stall_log_ms').value) * 1e-3)
        # 2026-11-13 debrief: frames the :5557 drain discarded (newest-only
        # forward). Written ONLY by the setpoint thread (_note_setpoint_drops),
        # read by the 10 Hz timer: the total is an int and the last drop is one
        # tuple (mono, n, seq_first, seq_last, drop_lag_ms, fwd_seq, fwd_lag_ms),
        # each replaced by a single assignment.
        self._sp_drops_total = 0
        self._sp_last_drop = None
        self._sp_drop_warn_mono = -1e9
        self._sp_drop_suppressed = 0
        self._client.start_heartbeat(hz=float(p.HEARTBEAT_HZ), flags=0)
        self._client.set_heartbeat_flags(0)

        # RX-thread queues MUST exist before any subscribe() below: the client's
        # RX thread is already live, so a frame arriving between subscribe() and
        # a later __init__ line would hit an unset attribute (startup race).
        self._bb_est_queue = []   # list of (BbAxisEstimates, BbYawEstimate | None), drained by timer
        # Latest BB_YAW_ESTIMATE (can-bridge FW >= 28): the bridge sends it just
        # BEFORE the BB_AXIS_ESTIMATES of the same tick with the IDENTICAL
        # t_bridge_us, so _on_bb_estimates pairs by exact stamp match on the RX
        # thread (in-order, one socket) — never by drain timing.
        self._bb_yaw_last: BbYawEstimate | None = None
        # Latest BB estimate sample + host-arrival time, for the robot_state BB
        # append (pos/vel source). Kept separate from the queue: the queue is
        # drained (emptied) by _publish_bb_axis_estimates, so "latest" must not
        # depend on drain timing.
        self._latest_bb_est: BbAxisEstimates | None = None
        self._latest_bb_est_mono = 0.0
        # Same queue-then-drain shape for the Teensy's POST-CLAMP executed leg
        # command (LEG_CMD, 100 Hz), drained by _publish_leg_cmd_executed. Also
        # declared before the subscribe block for the same startup-race reason.
        self._leg_cmd_queue = []  # list of LegCmd, drained by timer
        # And again for the can-bridge's per-anchor clock diagnostics (CLOCK_DIAG,
        # ~1 per 30 s), drained by _publish_clock_diag. Same declare-before-
        # subscribe rule. An FW 10 board never sends 0x8F, so on the pre-flash
        # bridge this queue simply stays empty forever and /clock_diag records as
        # a silent topic — the visible-absence the record list explicitly blesses.
        self._clock_diag_queue = []  # list of ClockDiag, drained by timer
        # And once more for the encoder-cache freshness census (CACHE_DIAG,
        # 1 Hz), drained by _publish_cache_diag. Same declare-before-subscribe
        # rule. An FW <= 11 board never sends 0x91, so on a pre-flash bridge this
        # queue stays empty forever and /cache_diag records as a silent topic.
        self._cache_diag_queue = []  # list of CacheDiag, drained by timer
        # And once more for the CAN RX-ring true-occupancy census (RING_DIAG,
        # 1 Hz), drained by _publish_ring_diag. Same declare-before-subscribe
        # rule. An FW <= 12 board never sends 0x92, so on a pre-flash bridge this
        # queue stays empty forever and /ring_diag records as a silent topic.
        self._ring_diag_queue = []  # list of RingDiag, drained by timer
        # Node-side normaliser for RING_DIAG's delivery-lag integral (S3
        # residual (a)). Lives on the node rather than inside the drain because
        # its calibration and its segment base must survive across windows;
        # touched ONLY from _publish_ring_diag (executor thread), never the RX
        # thread, so it needs no lock.
        self._lag_norm = LagClockNormalizer()
        # Previous window's per-bus leak high-water, so a SINCE-BOOT maximum can
        # be turned into a THIS-WINDOW event (see _publish_ring_diag). None
        # until the first window: no baseline, so no advance is claimed.
        self._ring_leak_hwm_prev = None

        # ── Alarmed command-latency monitor (2026-07-24 closure contract) ──
        # Three inputs, all already measured and bagged, none of them previously
        # LOUD. The two diagnostics inputs are written by their own 1 Hz drains
        # and read by the 10 Hz link_status timer; all three are timer callbacks
        # in the node's default (mutually-exclusive) group, so they serialise and
        # need no lock. Each carries its own arrival stamp — a 1 Hz input that
        # stopped arriving must stop asserting its last value.
        self._lm_ring_leak = 0            # worst jugglebot/bb/cone leak, last window
        self._lm_ring_t = 0.0             # monotonic arrival of that verdict
        self._lm_cache_floor_us = 0       # worst per-axis cache age FLOOR, last window
        self._lm_cache_t = 0.0
        # (monotonic, clamped?) samples of lead_clamp_mask, trimmed to
        # _CLAMP_DUTY_WINDOW_S. Sampled ONLY while setpoints are streaming and
        # only once per heartbeat — see _latency_monitor_sample_clamp.
        self._lm_clamp_samples = deque()
        self._lm_last_hb_gen = None
        self._lm_last_sp_frames = None
        self._lm_last_log_t = None        # monotonic; None ⇒ the next onset logs at once
        # The condition the last log line NAMED (not the current one): an
        # escalation past it bypasses the throttle. Never reset to OK on
        # recovery — that would let a threshold flap re-log at 10 Hz.
        self._lm_logged_state = LATENCY_MONITOR_OK

        # ── BB loud command-outcome channel (CMD_RESULT relay) ──
        # One outstanding throw at a time (firmware is serialized → no correlation
        # token). The bb/throw action's execute_callback waits on _bb_throw_event;
        # the RX-thread _on_cmd_result handler stores the firmware outcome and sets
        # it. _bb_throw_active gates a second concurrent goal (rejected in
        # goal_callback). Guarded by _bb_throw_lock; the event lives outside it.
        self._bb_throw_lock = threading.Lock()
        self._bb_throw_event = threading.Event()
        self._bb_throw_active = False
        self._bb_throw_result = None   # (outcome:int, detail0:int, detail1:int)
        # Throw CANCEL (bridge FW 30 / BB FW 9, 2026-10-13). `bb/cancel` sends
        # BB_CANCEL and waits (bounded) for BB's CANCEL CMD_RESULT, stored here by
        # _on_cmd_result. Two ordering guards against the cancel overtaking the
        # throw it is meant to stop: a cancel that lands after a throw goal was
        # ACCEPTED but before its BB_THROW RPC left this node sets
        # _bb_cancel_requested and the execute callback refuses to dispatch; one
        # that lands while that RPC is in flight waits for _bb_throw_rpc_done
        # first, so THROW_CMD is on CAN1 before CANCEL_CMD. All under
        # _bb_throw_lock except the events.
        self._bb_cancel_event = threading.Event()
        self._bb_cancel_waiting = False
        self._bb_cancel_result = None  # (outcome:int, detail0:int, detail1:int)
        self._bb_cancel_requested = False
        self._bb_throw_dispatched = False
        self._bb_throw_rpc_done = threading.Event()
        self._bb_throw_rpc_done.set()

        # ── Platform-Teensy relay replies (PLATFORM_FRAME) ──
        # The relay READ RPCs (TILT_READ / STATE_READ) only TRIGGER a Platform
        # reply; the reply arrives async as a PLATFORM_FRAME on the RX thread. A
        # relay read clears the latched reply for its can_id, sends the RPC, then
        # blocks on this condition for a fresh reply. Correlation is by
        # (can_id, dlc) — sound only if CAN3 SRX_DIS suppresses the bridge's own
        # 0x6E0 write echo (bench-probe gate; see _await_platform_reply).
        self._platform_reply_cv = threading.Condition()
        self._platform_replies = {}    # can_id -> (data: bytes, dlc: int)
        self._hand_fan_status_frame = None   # newest HAND_FAN_STATUS bytes, unpublished
        self._hand_fan_status = None         # last decoded rpc_args.HandFanStatus
        # Concurrency hardening: serialize whole relay round-trips. Two concurrent
        # relay ops (e.g. a boot/reconnect STATE_READ racing a home's STATE_WRITE)
        # would otherwise (a) clear + await the same can_id's latched reply and
        # cross-correlate, and (b) lose a read-modify-write update
        # (cache-vs-Platform-Teensy divergence). One lock around each op closes both.
        # Held only for the rare (~ms) relay round-trip, never on the 100 Hz path.
        # RLock (re-entrant) so the read-modify-write helpers (_write_is_homed /
        # _write_level_state / _clear_cold_start_state_on_reboot) can hold it across
        # their whole cache-read → wire-write → cache-update sequence — which itself
        # calls relay_write_robot_state (also lock-guarded) — fully closing the
        # lost-update, not just serializing the two wire writes.
        self._relay_lock = threading.RLock()

        # ── Cold-start state cache (relay-sourced is_homed/level/pose) ──
        # The Platform Teensy OWNS the persisted cold-start state; it shares the
        # ODrive supply so it "forgets when they forget" (there is no can-bridge
        # store and no invalidation rule). The bridge READS that state
        # via the relay STATE_READ at boot + on each confirmed CAN3 (UDP-link)
        # reconnect, CACHES it here, and surfaces is_homed / levelling_complete /
        # pose_offset on robot_state FROM THE CACHE — the 100 Hz publish path NEVER
        # does a CAN3 round-trip. The bridge is the SOLE writer and does
        # read-modify-write THROUGH this cache (a homing write preserves levelling +
        # pose, and vice versa). Guarded by self._lock (same as the telemetry cache;
        # written off the publish thread, read on it under a MultiThreadedExecutor).
        # The default is the CONSERVATIVE cold value (is_homed=False) so that, until
        # an authoritative read lands (or if every boot read fails), robot_state
        # forces a re-home — wasteful but SAFE; NEVER the reverse (which could skip
        # homing on an unhomed robot).
        self._cold_start_state = RelayRobotState(
            is_homed=False, levelling_complete=False,
            pose_offset_tiltX=0.0, pose_offset_tiltY=0.0)
        # True once an authoritative relay read (or a bridge-issued write) has set
        # the cache; surfaced on link_status for the operator (the powered bring-up sitting).
        self._cold_start_authoritative = False
        # Platform-Teensy FW_VERSION, read out of bytes 5-6 of the SAME 0x6E0
        # RobotState reply that feeds the cache above (see relay_read_robot_state).
        #   None = no authoritative read has landed yet (we know NOTHING)
        #   0    = the board ANSWERED and carries pre-versioning firmware — i.e. it
        #          has not been flashed since 2026-07-27. A definite verdict, not
        #          an absence: every older firmware zero-fills those bytes.
        #   >=1  = the board's own release number.
        # DELIBERATELY NOT A FIELD OF RelayRobotState: that namedtuple is rebuilt
        # from scratch at three conservative-fallback sites whose meaning is "the
        # ODrive references may be gone" (boot default, total-read-failure fallback,
        # REBOOT_ODRIVES clear). The Platform Teensy stays powered through all
        # three and its firmware cannot change without a flash, so folding the
        # version in would make a REBOOT_ODRIVES silently erase a known-good
        # version and raise a false skew alarm — and would make every future
        # fallback site one more place to remember to preserve it.
        self._platform_fw_version = None
        # encoder_search_complete is DERIVED (no wire field): is_homed OR a search
        # that completed THIS process. This in-session bit tracks the OR term; it is
        # sticky-True for the process once set (exact can_node parity — can_node only
        # ever sets encoder_search_complete True, never clears it mid-run).
        self._encoder_search_done_session = False
        # BUG-122: a drive that loses its position reference (MISSING_ESTIMATE,
        # or a reboot seen as INITIALIZING) clears is_homed through the relay
        # write, so the FAULT exit routes BOOT -> HOMING instead of BOOT -> IDLE.
        # The watch (pure, jugglebot/reference_loss.py) owns edge detection and
        # the "a clear is owed" latch; _kick_reference_loss_clear owns the I/O,
        # one worker at a time, retried from the 1 Hz _health_check until the
        # write lands. All watch calls run under self._lock.
        self._ref_loss = ReferenceLossWatch()
        self._ref_loss_inflight = False
        # pose_offset_quat memo: _tilt_to_quat runs the (numpy-allocating) quaternion
        # composition only when the cached tilt CHANGES (it changes on a relay read,
        # not per publish) — can_node likewise computed it on-change, not per publish.
        # Touched only on the publish thread (the timer's MutuallyExclusiveCallbackGroup
        # serializes it), so no lock needed.
        self._pose_quat_key = None
        self._pose_quat_xyzw = (0.0, 0.0, 0.0, 1.0)

        # ── Firmware version validation ──────────────
        # Restores can_node's Get_Version handshake (_handle_get_version:474-495).
        # The firmware sweeps Get_Version + caches the raw versions; the bridge
        # pulls them via GET_AXIS_VERSIONS (a cheap UDP RPC reading a bridge-LOCAL
        # cache — NO CAN3 round-trip) and runs the EXISTING tested
        # MotorStateTracker.validate_group against EXPECTED_HW_VERSIONS, latching:
        #   firmware_validated=True  → orchestrator BOOT proceeds (un-gates the
        #                              is_homed skip, state_machine.py:228-235),
        #   mismatch string latched   → kept firmware_validated=False AND surfaced
        #                              on robot_state.error → orchestrator force-
        #                              FAULT (exact can_node:489-492 / 1085 parity).
        # Until validation lands, firmware_validated stays False (BOOT waits, then
        # FAULTs on BOOT_TIMEOUT_S — can_node's behaviour when versions never come).
        # _versions is used for record_version + validate_group + the per-axis fw
        # rendering (_odrive_fw_versions_str); the latched bools are read on the
        # publish path under self._lock. The tracker has no lock: both version polls
        # (its only writers) share _blocking_rpc_cbgroup so never run concurrently
        # with each other, and the link_status reader (default group) does only
        # atomic dict .get() reads (BUG-98; see the group's comment).
        self._versions = MotorStateTracker()
        self._firmware_validated = False
        self._firmware_mismatch_error = None     # str once a mismatch is latched (sticky)
        # Get_Version's fourth byte (fw_unreleased) per axis, kept node-local —
        # the tracker stores only the (major, minor, rev) triple.
        self._fw_unreleased = {}
        # Ball Butler ODrive version handshake (FW 20+). Separate state from the
        # Jugglebot one on purpose: BB is OPTIONAL hardware on a different bus,
        # so its verdict is ADVISORY and must never touch _firmware_validated /
        # _firmware_mismatch_error — those gate the orchestrator out of BOOT,
        # and an absent or mismatched Ball Butler must not stop the robot.
        # None = not yet resolved; True = pulled + validated; a string = the
        # reason the pull cannot resolve (rendered on link_status verbatim).
        self._bb_versions_resolved = None
        self._bb_version_unavailable = None
        # Ball Butler's OWN Teensy firmware (FwUpdate.h FW_VERSION), read by
        # the side-effect-free BB_FW_INFO relay (_bb_fw_info_poll). Advisory,
        # like the ODrive half above. Written on the RX thread (the 0x7D7 reply)
        # and the timer thread (the ask counter), so both under self._lock.
        #   _bb_fw_version             int once an INFO reply landed
        #   _bb_fw_version_unavailable str reason the question cannot be asked
        #   _bb_fw_info_asks           INFO RPCs ACKed with no reply yet
        self._bb_fw_version = None
        self._bb_fw_version_unavailable = None
        self._bb_fw_info_asks = 0
        # Ball Butler receive-path status (BB FW 10+, BUG-133): the latest
        # CMD_RESULT type STATUS frame (every 500 ms) and the monotonic time it
        # landed. None until the first one: an FW 9 board never sends it, and
        # /link_status then reports the bb_status keys as 'absent', never 0.
        # Written on the RX thread, read on the link_status timer: self._lock.
        self._bb_status = None
        self._bb_status_mono = 0.0

        # ── F3/C2: per-(axis, error-code) log throttle for _log_odrive_errors ──
        # A SECOND tracker, deliberately NOT self._versions. The tracker above is
        # bound to the firmware-version handshake (record_version/validate_group);
        # overloading it would put two unrelated lifetimes on one object and make
        # a future reset of either one silently clobber the other. All this
        # instance is used for is last_error_log_times() + error_log_throttle_sec
        # — the throttle scaffolding can_node used, which survived the port
        # unused. It is touched only from the 10 Hz _publish_link_status timer
        # (node-default MutuallyExclusiveCallbackGroup), so it needs no lock.
        self._error_log = MotorStateTracker()

        # TEMPORARY (BUG-57 diagnostic capture): opt-in full-rate Hand CSV capture.
        # Default '' = off (no writer, no thread, hot-path cost is one None test).
        self.declare_parameter('hand_capture_dir', '')
        self._hand_capture = None
        # Hand feedback-starvation episode lines (BUG-50 diagnostic; no actuation).
        self._hand_fb_watch = HandFeedbackWatch()
        self._hfw_last_frames = None
        self._hand_capture_start(self.get_parameter('hand_capture_dir').value)
        # FEAT-72 arm D (BUG-58), node default OFF, launch default ON since 2026-12-02: true -> the static default-group
        # timers (every _default_group_timer call below) are merged per period
        # into one executor timer each, built once after the last of them
        # (jugglebot.timer_merge). Off: _default_group_timer is create_timer.
        self.declare_parameter('bridge_merge_timers', False)
        self._timer_merge = (_timer_merge.TimerMerge()
                             if bool(self.get_parameter('bridge_merge_timers').value) else None)
        # BUG-58: opt-in GC pause probe (default off: nothing installed).
        self._gc_probe = None
        self.declare_parameter('gc_probe', False)
        if bool(self.get_parameter('gc_probe').value):
            from jugglebot import gc_probe as _gcp
            self._gc_probe = _gcp.GcProbe()
            self._gc_probe.install()
            self._default_group_timer(1.0, self._gc_probe_tick)   # 1 Hz, not the 500 Hz path
        # BUG-129: stall watchdog (default off here; the launch turns it on). When
        # the whole process, or the setpoint loop alone, stops for longer than
        # stall_watchdog_timeout_s, a GIL-free faulthandler timer writes every
        # Python thread's stack mid-stall; one WARN after recovery names the file
        # under temp/logs/. Its own 20 Hz thread re-arms it: nothing on the
        # setpoint path. Started in _stall_watchdog_start below.
        self._stall_wd = None
        # U6b (I-STREAM-3): forward the :5557 stream from the stream_forwarder
        # PROCESS instead of the in-process setpoint thread. Default OFF: with it
        # off nothing below is constructed and the node is byte-for-byte as before.
        self.declare_parameter('stream_forwarder', False)
        self.declare_parameter('stream_forwarder_sub_addr', 'tcp://127.0.0.1:5557')
        self._stream_fwd_on = bool(self.get_parameter('stream_forwarder').value)
        self._fwd = None                      # ForwarderProcess (flag on only)
        # Guards _fwd_stats/_fwd_win/_fwd_hist/_fwd_lat and the seen counters (written by
        # the 10 Hz timer AND service threads, read by the snapshot). Short sections, never
        # held across a call that can block (the control socket is non-blocking). Re-entrant:
        # _fwd_poll holds it across _fwd_apply_stats.
        self._fwd_lock = threading.RLock()
        self._fwd_edge_lock = threading.RLock()   # edge sends vs the 10 Hz safety-edge retry
        self._fwd_unreach_since = None        # first failed safety-edge send not yet delivered
        self._fwd_last_fwd_mono = None        # the forwarder's last forward (STOP verdict open gap)
        self._fwd_dead_logged = False
        self._fwd_enabled_sent = False
        self._fwd_link_sent = None
        self._fwd_base = {'built': 0, 'rejected': 0, 'without_ff': 0}
        self._fwd_seen_forwarded = 0
        self._fwd_seen_dropped = 0
        self._fwd_base_drops = 0
        self._fwd_win = deque()               # (mono, loop_max_ms, fwd_max_ms, loop_n, fwd_n)
        self._fwd_hist = {}                   # cumulative loop-gap > edge counts
        self._fwd_stats = None                # newest stats dict
        self._fwd_lat = None                  # newest latency summary seen
        # FW 56 hold glue (I-STREAM-2 proposed), all under _fwd_edge_lock; inert with the flag off.
        # hold_clear: the forwarder's ONLY hold release, sent once per CONFIRMED firmware DISARM
        # (two consecutive disarmed heartbeats while this node is disarmed too).
        self._hc_disarm_run = 0               # consecutive heartbeats with bit 3 clear
        self._hc_sent_this_disarm = False     # the clear for the current disarm episode went out / is owed
        self._hc_released_since_disarm = False  # a hold_clear was delivered since the node last armed
        self._hc_pending = None               # release wall us owed to the forwarder (retried at 10 Hz)
        self._hc_sent = []                    # arm_wall_us values delivered (bounded, for tests)
        # group_state: heartbeat STOP records not covered by a relayed event (lost events).
        self._gs_seen_seq = [None, None]      # per group: last sr_seq seen
        self._gs_owed = [None, None]          # per group: (sr_seq, sr_entry_wall_us) not yet sent
        # stop_event relay: one WARN per ev_seq; the newest relayed edge per group (wall us)
        self._fwd_ev_dedup = _stop_event.StopEventDeduper()
        self._fwd_ev_newest_edge_us = [-1, -1]
        self._fwd_ev_logged = 0
        if self._stream_fwd_on:
            # The event socket the forwarder binds: the generated PORT_EVENT, overridable so
            # tests bind an ephemeral port (this node never binds it).
            self.declare_parameter('stream_forwarder_event_port', int(_stop_event._gen.PORT_EVENT))
            # False (default): the arm is REFUSED while the forwarder has no event socket (PORT_EVENT
            # could not be bound), because without STOP_EVENTs the hold runs on the exhaustion
            # prediction alone. True: that is a deliberate A/B or flight choice, the refusal becomes a
            # WARN. NOTE: FW 53 and FW 55 never send events at all, so on them the socket is irrelevant,
            # but this PROTOCOL 15 host cannot talk to them anyway (PROTOCOL 14 vs 15 mismatch).
            self.declare_parameter('stream_forwarder_allow_no_events', False)
            # BENCH ONLY (FW 56 stall validation, tests/hardware/session_fw54_bench_b1.md).
            # '' (default) = off: the forwarder is spawned WITHOUT --allow-fault-injection and
            # the /fwd_fault_delay service does not exist. The ONE accepted non-empty value is
            # the explicit marker below; anything else (true, 1, a typo) refuses to start, so a
            # flight launch cannot arm it by accident. Even then the service refuses unless the
            # can-bridge firmware itself reports RIG_BENCH (the one-Leg bench rig).
            self.declare_parameter('stream_forwarder_fault_injection', '')
        self._fwd_fault_inj = False
        if self._stream_fwd_on:
            _fi = self.get_parameter('stream_forwarder_fault_injection').value
            if _fi not in ('', None):
                if _fi != _FAULT_INJECTION_MARKER:
                    raise RuntimeError(
                        'stream_forwarder_fault_injection=%r REFUSED: the only accepted value is %r '
                        '(BENCH ONLY: it lets a service stall the stream forwarder)'
                        % (_fi, _FAULT_INJECTION_MARKER))
                self._fwd_fault_inj = True
                self.get_logger().warning(
                    'FAULT INJECTION ARMED (stream_forwarder_fault_injection): the stream forwarder '
                    'accepts /fwd_fault_delay and WILL stall the Hand stream on request. BENCH ONLY; '
                    'never fly this launch.')
        self.declare_parameter('stall_watchdog', False)
        self.declare_parameter('stall_watchdog_timeout_s', 0.15)
        self.declare_parameter('stall_watchdog_dir', '')   # '' = <repo>/temp/logs
        # (started as the LAST statement of __init__: the heartbeat reads _sp_thread
        # and _loop_gap, and a slow init is not a stall)

        self._setup_platform_imu()

        # ── Publishers (production names — leg-side cutover) ──
        # Promoted from the /teensy/* namespace to the production topic names
        # can_node used: with USB-CAN gone (can_node out of the launch), the
        # dual-publisher risk that drove the /teensy/* namespacing
        # is moot, and the GUI / orchestrator / consumers subscribe to these
        # production names — so the rename RECONNECTS them to the bridge.
        self.robot_state_pub = self.create_publisher(
            RobotState, 'robot_state', 10)
        self._warn_if_robot_state_msg_is_stale()
        self.hand_telemetry_pub = self.create_publisher(
            HandTelemetryMessage, 'hand_telemetry', 10)
        self.link_status_pub = self.create_publisher(
            DiagnosticStatus, 'link_status', 10)
        self.profile_pub = self.create_publisher(
            DiagnosticStatus, 'profile', 10)
        # Per-MESSAGE-TYPE UDP link census (F2/R2). Distinct from 'profile',
        # which carries the Teensy's own CAN-side instrumentation: this one is
        # the HOST's view of the Jetson↔can-bridge UDP link, one row per
        # MsgType per direction. Cumulative counters, never rates — a counter
        # is the honest rosbag artefact (differenceable offline, immune to the
        # publisher's own scheduling jitter), and the GUI differentiates.
        self.udp_diag_pub = self.create_publisher(
            DiagnosticStatus, 'udp_diag', 10)
        # GUI observability: the last ACCEPTED leg setpoint u0 (6 floats, motor
        # revs), source-agnostic — trajectory_node feeds the :5557 funnel this
        # echoes (run_mpc.py did too until it was removed 2026-09-01, tag
        # mpc-final). No ROS topic otherwise carries commanded leg positions on
        # the Teensy-side path (the GUI's old datasource, leg_lengths_topic,
        # only published while the now-removed run_mpc/motor_guard stack
        # streamed). See _publish_leg_setpoint_echo for the freshness gate.
        self.leg_setpoint_echo_pub = self.create_publisher(
            Float64MultiArray, 'leg_setpoint_echo', 10)

        # The Teensy's OWN report of what it actually commanded to the leg
        # ODrives: the 500 Hz interp ladder's output (axes[i].target_pos_rev /
        # target_vel_rps) AFTER the lead and stroke clamps, sampled at the 100 Hz
        # telemetry rate and stamped with the bridge wall clock (t_teensy_us,
        # time-synced to the Jetson). NOT the same thing as leg_setpoint_echo
        # above — that is the ACCEPTED u0 knot as it entered the :5557 funnel on
        # THIS box, i.e. the far end of the same wire. The pair is the point:
        #   /leg_setpoint_echo  → what the Jetson asked for, when it asked
        #   /leg_cmd_executed   → what the Teensy commanded, when it commanded it
        #   robot_state         → what the encoders did
        # Those three timelines are the three-way discriminator
        # logbook/2026-07-18-teensy-uptime-tracking-degradation.md needed and did
        # not have: without the middle one, a lag that grows with bridge uptime
        # (10 ms fresh → ~240 ms at 30 h) cannot be attributed to Jetson→Teensy
        # transport vs the interp ladder vs the ODrives, and the entry's Addendum
        # names "LEG_CMD not published" as the first of its telemetry gaps. It is
        # also the input to the alarmed end-to-end command-latency monitor that
        # closure Addendum requires (delivered and validated 2026-08-15 —
        # logbook/2026-08-15-fw14-validated-arc-closed.md; the plan that carried
        # it, bridge-temporal-trustworthiness P0 → P3, is archived).
        self.leg_cmd_executed_pub = self.create_publisher(
            JointState, 'leg_cmd_executed', 50)
        # (_leg_cmd_queue is initialized above, before the subscribe block, to
        # avoid a startup race with the already-live RX thread.)

        # The can-bridge's per-anchor wall-clock discipline sample plus the 500 Hz
        # interp ladder's fallback occupancy (CLOCK_DIAG 0x8F, FW 11), one message
        # per accepted time-of-day anchor: ~1 per 30 s in steady state, ~2 Hz
        # during the pre-first-anchor fast retry.
        #
        # WHY A TOPIC AND NOT A /link_status KeyValue ROW, unlike its 1 Hz
        # siblings can3_errors / bridge_tx_diag: those carry CUMULATIVE counters,
        # where re-rendering the latest value at 10 Hz loses nothing because the
        # operator reads them by DIFFERENCING two captures. This frame is the
        # opposite — a SERIES of independent per-anchor MEASUREMENTS whose whole
        # purpose is a fit over hours (the crystal's ppm and its thermal
        # coefficient, per plans/active/bridge-clock-frequency-discipline.md
        # Phase 1). On a KeyValue row every sample would land in the bag ~300
        # times and the analysis would begin by de-duplicating a string; on a
        # topic each sample is published exactly once, in order. That is the same
        # split already drawn between /profile (latest-wins cache) and
        # /bb/axis_estimates + /leg_cmd_executed (queue→drain series).
        #
        # DiagnosticStatus, matching /profile: this is firmware instrumentation,
        # and the KeyValue keys make the wire fields self-describing in the bag.
        # Its lack of a header stamp is not a gap here — the sample carries its
        # OWN x-axis in t_local_us (the bridge's raw micros64 crystal). A ROS
        # header stamp would be host-arrival time, and a wall stamp would be the
        # very quantity under measurement folded into its own time base.
        self.clock_diag_pub = self.create_publisher(
            DiagnosticStatus, 'clock_diag', 20)

        # The can-bridge's encoder-cache freshness census (CACHE_DIAG 0x91,
        # FW 12), one message per 1 s window. Same queue→drain series shape as
        # /clock_diag above, and for the same reason: each window is an
        # independent MEASUREMENT (a per-axis cache-age floor and peak reduced
        # from ~100 samples), and the conclusion is a trend across an hours-long
        # soak, so a latest-wins row would delete most of the evidence.
        #
        # WHAT IT ANSWERS. S1 (2026-08-12) put the uptime command-latency drift
        # inside the Teensy — RTT flat at 1-3 ms, interp deadline misses 0, heap
        # and CAN throughput flat, ODrives and the Jetson-side link exonerated —
        # leaving one fork: is axes[i].pos_timestamp_us (the encoder cache the
        # leg_interp lead clamp measures `fb` against) going stale with uptime,
        # or does the leg genuinely trail? /robot_state and /leg_cmd_executed
        # BOTH read that cache, so they move together under a stale cache and
        # cannot separate the two. age_min_us can: it is a floor, and a floor
        # that grows with uptime is a cache that is not being written. The
        # per-axis enc_frames counters then say WHOSE fault the stall is —
        # frames arriving through it (stale value on the wire) or not arriving
        # at all (the ODrive's broadcast, or per-axis loss on the bus).
        #
        # No header stamp, again deliberately: the sample carries its own x-axis
        # in t_local_us, which is the bridge's raw micros64 — i.e. its power-on
        # UPTIME, the independent variable of the whole investigation.
        self.cache_diag_pub = self.create_publisher(
            DiagnosticStatus, 'cache_diag', 20)

        # The can-bridge's CAN RX-ring TRUE-occupancy census (RING_DIAG 0x92,
        # FW 13), one message per 1 s window. Same queue-then-drain series shape
        # as /cache_diag and /clock_diag above, and for the same reason: each
        # window is an independent measurement reduced from ~1000 on-chip probes,
        # and the conclusion is a trend across an hours-long soak, so a
        # latest-wins row would delete most of the evidence.
        #
        # WHAT IT ANSWERS. S2 (2026-08-13) killed the encoder-cache AGE
        # hypothesis — the cache was FRESHER at 28 h than at 1.3 h — and left the
        # mechanism as ~100-150 ms bit-identical per-axis telemetry freezes that
        # the freshness-blind lead clamp amplifies. The surviving candidate is a
        # defect in the vendored FlexCAN_T4: events() pops the RX ring BEFORE its
        # NVIC_DISABLE_IRQ guard, so the CAN ISR's `_available++` races the
        # task-side `_available--` one-directionally, increments are swallowed,
        # and the bridge's drain loop exits believing the ring is empty while a
        # residue is stranded — making every later delivery that many frames old,
        # ratcheting with uptime, capped at the 256-slot ring (~114-135 ms).
        # NOTHING ALREADY ON THE WIRE CAN SEE THIS: getRXQueueCount() returns
        # `_available`, so /cache_diag's rx_depth_hwm and rx_cap_hits are computed
        # from the corrupted number itself and read healthy through a fully-leaked
        # ring. This topic carries the ring's TRUE occupancy, taken from head/tail
        # at the instant after the drain, beside the `_available` that the rest of
        # the firmware believes.
        #
        # No header stamp, again deliberately: the sample carries its own x-axis
        # in t_local_us, the bridge's raw micros64 — i.e. its power-on UPTIME,
        # which is the independent variable the leak is theorised to ratchet with.
        self.ring_diag_pub = self.create_publisher(
            DiagnosticStatus, 'ring_diag', 20)

        # ── Ball Butler (cutover, production names) ────
        # Intentional naming deviation from the earlier "all under /teensy/*"
        # convention: with USB-CAN removed, the dual-publisher risk that namespacing was
        # preventing is moot (can_node is gone for BB). The bridge inherits
        # the production names so the GUI / orchestrator / mocap_node /
        # throw_director see no name change across the cutover. (The leg/hand
        # topics + services followed onto production names in the leg/hand cutover.)
        self.bb_heartbeat_pub = self.create_publisher(
            BallButlerHeartbeat, 'bb/heartbeat', 10)

        # ── Catching cone (cone uplink, production names) ────
        # Same naming rationale as bb/*: can_node's cone path is dead — the
        # cone lives on the can-bridge's CAN2, which USB-CAN never sees — so
        # the bridge inherits the production names and the existing consumers
        # (catch_correlation_node, analysis tooling) see no change. CONE_FRAME
        # relays carry the raw CAN payloads; decode reuses the same
        # jugglebot.can.catching_cone helpers can_node used.
        self.catch_event_pub = self.create_publisher(
            CatchEvent, 'cone/catch_event', 10)
        self.cone_heartbeat_pub = self.create_publisher(
            CatchingConeHeartbeat, 'cone/heartbeat', 10)

        # ── Wave camera adapter (cone-role bus, ADR-0014) ────
        # camera/heartbeat at 10 Hz (connected=False before the first frame),
        # camera/record_event per START/STOP/AUTO_STOP/REFUSED, and a 1 Hz
        # camera_diag DiagnosticStatus carrying the WAVE_INFO pages.
        # hand_fan/status: the Platform Teensy's 1 Hz fan frame, so a bag says which
        # arm of an A/B test each stretch belongs to.
        self.hand_fan_status_pub = self.create_publisher(HandFanStatus, 'hand_fan/status', 10)
        self.wave_heartbeat_pub = self.create_publisher(
            WaveCameraHeartbeat, 'camera/heartbeat', 10)
        self.wave_record_event_pub = self.create_publisher(
            WaveRecordEvent, 'camera/record_event', 10)
        self.wave_diag_pub = self.create_publisher(
            DiagnosticStatus, 'camera_diag', 10)

        # Ball Butler ODrive diagnostics (CAN1 nodes 7=pitch, 8=hand). The bridge
        # emits these as DIAGNOSTIC frames with axis_id 7/8, stashed in
        # self._latest_diag[7|8] by _on_diagnostic; republished as a flat array.
        # Layout: [pitch_fet, pitch_motor, pitch_iq, pitch_state,
        #          hand_fet,  hand_motor,  hand_iq,  hand_state]  (degC, degC, A, enum).
        self.bb_odrive_pub = self.create_publisher(
            Float32MultiArray, 'bb/odrive_diag', 10)

        # Ball Butler high-rate pitch/hand encoder estimates (BB_AXIS_ESTIMATES,
        # CAN1 nodes 7/8) for during-throw diagnostics: launch angle vs commanded
        # pitch, hand launch speed vs commanded. Published as JointState
        # (name=[bb_pitch, bb_hand], position=rev, velocity=rev/s), stamped with
        # the bridge wall-clock at sample time. Since can-bridge FW 28 / BB FW 6 a
        # third name, bb_yaw (deg, deg/s), rides along when the paired
        # BB_YAW_ESTIMATE arrived — see _publish_bb_axis_estimates. Every sample is queued in
        # _on_bb_estimates and drained on the executor thread by
        # _publish_bb_axis_estimates (publishing off the RX thread, per the
        # other RX callbacks' contract).
        self.bb_estimates_pub = self.create_publisher(
            JointState, 'bb/axis_estimates', 50)
        # (_bb_est_queue is initialized above, before the subscribe block, to
        # avoid a startup race with the already-live RX thread.)

        # ── RPC service surface (production names — leg/hand cutover) ──
        # ODrive control issued over the can-bridge link via RpcClient. The
        # can-bridge owns CAN3 — legs 0-5 AND the hand ODrive (axis 6). Leg ops
        # target legs/broadcast; the hand surface is registered below.
        # Promoted from /teensy/* to the production names can_node served
        # (encoder_search, odrive_command, set_motor_vel_curr_limits) so the
        # orchestrator's existing service clients reach the bridge; clear_errors,
        # reboot_odrives and home are new bridge ops, named bare for consistency.
        #
        # ── Cold-start verb callback group ────────────────────────
        # Every BLOCKING cold-start verb — the manual encoder_search / home /
        # configure / activate / deactivate services (each a multi-second _run_*
        # poll loop) AND the orchestrator-facing home_motors action /
        # activate_or_deactivate / get_platform_tilt / set_level_state below — runs
        # in ONE ReentrantCallbackGroup so a multi-second move never starves the
        # 100 Hz robot_state publish + heartbeat (those stay in the node's default
        # MutuallyExclusiveCallbackGroup, dispatched on OTHER MultiThreadedExecutor
        # threads). Without this, a blocking verb in the default group serializes with
        # — and stalls — the telemetry timers for the whole move. Reentrancy is safe
        # here: the firmware busy-rejects a second concurrent move and the orchestrator
        # drives strictly sequentially; the one remaining race (two home_motors goals)
        # is closed by _home_action_goal's in-progress guard. reboot_odrives /
        # odrive_command is in the /recover group below and reboot_odrives in
        # _blocking_rpc_cbgroup (BUG-98). clear_errors is created LATER, in the /recover
        # ReentrantCallbackGroup, because the armed reroute (F1) blocks multi-second.
        self._coldstart_cbgroup = ReentrantCallbackGroup()

        # ── Short-blocking RPC callback group (BUG-98) ────────────
        # The quick-but-BLOCKING services (reboot_odrives, set_hand_state,
        # set_hand_gains, bb/reload, bb/reset, bb/calibrate) and the two 1 Hz
        # firmware-version polls each park an executor thread in _call_rpc for up
        # to the RPC budget (0.5 s x 3 attempts = 1.5 s default; 0.3 s x 2 for the
        # polls). In the node-default MutuallyExclusiveCallbackGroup that serialized
        # them with the 100 Hz robot_state publisher, the 10 Hz link status and the
        # 1 Hz _health_check link-loss latch, so one call against a dead bridge
        # stalled all three. Their OWN MutuallyExclusiveCallbackGroup keeps them off
        # the publishers' group (the node runs a MultiThreadedExecutor, see main())
        # and still serializes them with EACH OTHER, which the version-poll state
        # relies on (both polls write self._versions / _fw_unreleased, unlocked).
        # Readers of that state on the default group (_publish_link_status via
        # _odrive_fw_versions_str) now run concurrently with the writer: they only
        # .get() single dict entries (atomic under the GIL) and render '?' for a
        # missing one, so a torn read is a one-tick advisory string, never a crash.
        # The latched verdict bools are still written/read under self._lock.
        self._blocking_rpc_cbgroup = MutuallyExclusiveCallbackGroup()

        self.create_service(Trigger, 'reboot_odrives', self._svc_reboot_odrives,
                            callback_group=self._blocking_rpc_cbgroup)
        self.create_service(Trigger, 'encoder_search', self._svc_encoder_search,
                            callback_group=self._coldstart_cbgroup)
        self.create_service(Trigger, 'home', self._svc_home,
                            callback_group=self._coldstart_cbgroup)
        self.create_service(Trigger, 'configure', self._svc_configure,
                            callback_group=self._coldstart_cbgroup)
        self.create_service(Trigger, 'activate', self._svc_activate,
                            callback_group=self._coldstart_cbgroup)
        self.create_service(Trigger, 'deactivate', self._svc_deactivate,
                            callback_group=self._coldstart_cbgroup)
        # 'odrive_command' is created below, in the recover group — it is the
        # orchestrator's conduit for 'clear_errors', so it runs the same
        # multi-second recovery as /clear_errors (2026-09-23).
        self.create_subscription(
            SetMotorVelCurrLimitsMessage, 'set_motor_vel_curr_limits',
            self._sub_vel_curr_limits, 10)

        # ── Orchestrator-facing cold-start conduit ────────────────
        # Makes the bridge a drop-in for the retired can_node from the LOCKED
        # orchestrator_node's view — ZERO edits to orchestrator_node / state_machine
        # (behaviour parity, not orchestrator churn). Each of the
        # four wrappers registers the exact (name, type) interface the orchestrator
        # drives cold-start through and delegates to the bridge's existing verbs:
        #   home_motors (HomeMotors action)      → _do_home (homes legs + hand)
        #   activate_or_deactivate (srv)         → _run_activate + _run_configure /
        #                                          _run_deactivate
        #   get_platform_tilt (srv)              → relay_read_tilt (NaN-on-failure)
        #   set_level_state (Float64MultiArray)  → _write_level_state (STATE_WRITE)
        # Registered directly on the bridge (not a separate conduit node/module): the
        # bridge owns CAN3 + the RPC client + these verbs; there is no existing
        # actions/services module to join, and grouping four verbs into one only
        # because they land together would be cohesion-by-implementation-moment (a
        # future teensy_bridge_node split should cut along the relay / hand /
        # cold-start seams instead). The drift-guard test
        # (tests/ros/test_orchestrator_conduit_contract.py) pins this (name, type) set
        # to the orchestrator's declared clients so a future rename fails the suite,
        # not the bench.
        self._home_lock = threading.Lock()
        # BUG-47 / BUG-141: set by on_shutdown() (first thing) so a long-running
        # executor callback (the homing monitor loop) can see that the process is
        # going down and return, instead of the process joining it at exit.
        self._shutdown_event = threading.Event()
        # BUG-141: a SIGINT during the boot-state read is caught there and recorded
        # here; main() then skips the spin and takes the normal shutdown path.
        self._boot_interrupted = False
        # BUG-47: SET while no _do_home is in flight (cleared for its whole body,
        # including the is_homed persist). on_shutdown waits on it before closing
        # the transport so an aborted homing's is_homed=False write is not lost.
        self._home_idle = threading.Event()
        self._home_idle.set()
        self._home_in_progress = False   # guards concurrent home_motors goals
        self._home_action = ActionServer(
            self, HomeMotors, 'home_motors',
            execute_callback=self._home_action_execute,
            goal_callback=self._home_action_goal,
            callback_group=self._coldstart_cbgroup)
        self.create_service(
            ActivateOrDeactivate, 'activate_or_deactivate',
            self._svc_activate_or_deactivate,
            callback_group=self._coldstart_cbgroup)
        self.create_service(
            GetTiltReadingService, 'get_platform_tilt',
            self._svc_get_platform_tilt,
            callback_group=self._coldstart_cbgroup)
        self.create_subscription(
            Float64MultiArray, 'set_level_state', self._sub_set_level_state, 10,
            callback_group=self._coldstart_cbgroup)

        # ── Hand command surface ──────────────────────────────────
        # The can-bridge owns CAN3, which carries the hand ODrive (axis 6), so it
        # restores the hand conduit can_node held (silently no-op'd against the
        # bridge until now — catch_coordinator's hand services were GAPs). Same ROS
        # names + srv types can_node registered (can_node.py:198-201), so
        # catch_coordinator_node reaches the bridge UNCHANGED: set_hand_state/gains
        # ride the relay-seam axis-6 allow-table. set_hand_traj_cmd, smooth_move_hand
        # and the FW 17 hand-mastery latch (set_hand_source) were removed at
        # PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1) with the HAND_TRAJ_CMD /
        # HAND_SOURCE_SET conduit — the hand is the 7th streamed Setpoint lane now,
        # with no RPC service in the loop.
        self.create_service(SetString, 'set_hand_state', self._svc_set_hand_state,
                            callback_group=self._blocking_rpc_cbgroup)
        self.create_service(SetHandGains, 'set_hand_gains', self._svc_set_hand_gains,
                            callback_group=self._blocking_rpc_cbgroup)

        # ── Ball Butler services (production names, cutover) ────
        # The bb/* services formerly served by can_node. The firmware
        # gates each TX on bb_present(); we translate the ERR_BUS_DOWN that
        # gate produces into a silent-success for bb/calibrate to preserve
        # can_node._svc_bb_calibrate's HOMING semantics (allows homing to
        # complete without BB attached). The other two propagate the
        # error so an operator sees a failed reload/reset.
        self.create_service(Trigger, 'bb/reload',    self._svc_bb_reload,
                            callback_group=self._blocking_rpc_cbgroup)
        self.create_service(Trigger, 'bb/reset',     self._svc_bb_reset,
                            callback_group=self._blocking_rpc_cbgroup)
        self.create_service(Trigger, 'bb/calibrate', self._svc_bb_calibrate,
                            callback_group=self._blocking_rpc_cbgroup)
        # Throw CANCEL (FW 30): its own ReentrantCallbackGroup because it waits —
        # bounded — on BB's CANCEL CMD_RESULT and, in the in-flight case, on the
        # throw's own RPC; it must never stall the 100 Hz timers in the default
        # group, and it must run while the throw action's execute is blocked.
        self._bb_cancel_cbgroup = ReentrantCallbackGroup()
        self.create_service(Trigger, 'bb/cancel', self._svc_bb_cancel,
                            callback_group=self._bb_cancel_cbgroup)
        # Wave camera record_start / record_stop: each sends one WAVE_CMD and
        # waits (bounded, _WAVE_ACK_TIMEOUT_S) for the matching REC_EVENT, so
        # they get their own ReentrantCallbackGroup, as does the 5 Hz intent
        # stream (its RPC can block up to 0.2 s and must never stall the
        # default group's 100 Hz timers).
        self._wave_cbgroup = ReentrantCallbackGroup()
        # hand_fan/set waits (bounded) for the Platform's status frame, so like the
        # Wave services it must not sit in the default group with the 100 Hz timers.
        self._hand_fan_cbgroup = ReentrantCallbackGroup()
        self.create_service(SetHandFan, 'hand_fan/set', self._svc_hand_fan_set,
                            callback_group=self._hand_fan_cbgroup)
        self._default_group_timer(self._HAND_FAN_PUBLISH_PERIOD_S, self._hand_fan_status_tick)
        self.create_service(Trigger, 'camera/record_start', self._svc_wave_record_start,
                            callback_group=self._wave_cbgroup)
        self.create_service(Trigger, 'camera/record_stop', self._svc_wave_record_stop,
                            callback_group=self._wave_cbgroup)
        self.create_service(Trigger, 'camera/clear_faults', self._svc_wave_clear_faults,
                            callback_group=self._wave_cbgroup)
        self.create_timer(1.0 / proto.WAVE_INTENT_RATE_HZ, self._wave_intent_tick,
                          callback_group=self._wave_cbgroup)
        self._setup_camera_auto_record()

        # F4/Q2 — mocap_node's QTM view, the DATA-path half of bb/calibrate's
        # preconditions (see the module note above). Read-only: it feeds
        # _qtm_ready() and nothing else, so a mocap_node that never starts costs
        # exactly one thing — bb/calibrate refuses instead of sweeping blind.
        self._mocap_status_kv: dict | None = None
        self._mocap_status_mono = 0.0
        # String literal, not mocap_st.MOCAP_STATUS_TOPIC — see the note at
        # mocap_node's matching create_publisher: the choreography map resolves
        # by AST and will not follow an attribute expression.
        self.create_subscription(
            DiagnosticStatus, 'mocap/status', self._on_mocap_status, 10)

        # ── Ball Butler throw ACTION (replaces bb/send_throw_command) ──
        # The action awaits the firmware's terminal outcome (relayed back as a
        # CMD_RESULT CAN frame) instead of the bridge-side "frame queued" ack the
        # service returned. Its callbacks share a ReentrantCallbackGroup so a
        # result-wait in execute_callback never stalls the 100 Hz telemetry timers
        # (which run in the default group on other MultiThreadedExecutor threads),
        # and a second goal's goal_callback can run (and be rejected) while a throw
        # is still outstanding.
        self._bb_throw_cbgroup = ReentrantCallbackGroup()
        self._bb_throw_action = ActionServer(
            self, BallButlerThrowCmd, 'bb/throw',
            execute_callback=self._bb_throw_execute,
            goal_callback=self._bb_throw_goal,
            cancel_callback=self._bb_throw_cancel,
            callback_group=self._bb_throw_cbgroup)

        # ── Timers (publish on the executor thread) ────────────
        self._default_group_timer(0.01, self._publish_robot_state)     # 100 Hz (telem rate)
        self._default_group_timer(0.01, self._publish_hand_telemetry)  # 100 Hz
        self._default_group_timer(0.1, self._publish_link_status)      # 10 Hz (heartbeat rate)
        self._default_group_timer(0.1, self._publish_bb_heartbeat)     # 10 Hz BB (matches CAN1 rate)
        self._default_group_timer(0.01, self._drain_cone_catch_events) # 100 Hz cone events (cheap when idle)
        self._default_group_timer(0.1, self._publish_cone_heartbeat)   # 10 Hz cone (matches the cone heartbeat)
        self._default_group_timer(0.01, self._drain_wave_record_events)  # 100 Hz camera events (cheap when idle)
        self._default_group_timer(0.1, self._publish_wave_heartbeat)   # 10 Hz camera (matches WAVE_HEARTBEAT)
        self._default_group_timer(1.0, self._publish_wave_diag)        # 1 Hz camera_diag (WAVE_INFO pages)
        self._default_group_timer(0.01, self._publish_bb_axis_estimates)  # 100 Hz drain (BB pitch/hand est.)
        self._default_group_timer(0.01, self._publish_leg_cmd_executed)   # 100 Hz drain (Teensy post-clamp leg cmd)
        # 1 Hz is ample for a ~30 s (worst case 500 ms) anchor cadence, and keeps
        # a queue that is empty 99 % of the time off the 100 Hz timer group.
        self._default_group_timer(1.0, self._publish_clock_diag)          # 1 Hz drain (per-anchor clock diag)
        # Matches the frame's own 1 Hz emit cadence: at most one sample is ever
        # waiting, so the queue exists for thread hand-off, not for buffering.
        self._default_group_timer(1.0, self._publish_cache_diag)          # 1 Hz drain (encoder-cache census)
        # Matches the frame's own 1 Hz emit cadence, as with /cache_diag above.
        self._default_group_timer(1.0, self._publish_ring_diag)           # 1 Hz drain (RX-ring occupancy census)
        self._default_group_timer(0.5, self._publish_bb_odrive)        # 2 Hz BB ODrive diag (CAN1 ~1 Hz src)
        self._default_group_timer(1.0, self._publish_profile)          # 1 Hz (profile rate)
        self._default_group_timer(1.0, self._publish_udp_diag)         # 1 Hz per-type UDP census
        self._default_group_timer(1.0, self._health_check)             # 1 Hz link watchdog
        # FEAT-72 arm D: switch on, create the merged timers here, before the
        # blocking-RPC timers below (no-op with the switch off).
        self._build_merged_timers()
        self.create_timer(1.0, self._version_check_poll,
                          callback_group=self._blocking_rpc_cbgroup)  # 1 Hz firmware-version handshake (no-op once resolved)
        self.create_timer(1.0, self._bb_version_check_poll,
                          callback_group=self._blocking_rpc_cbgroup)  # 1 Hz Ball Butler ODrive versions (advisory; no-op once resolved)

        # ── Setpoint downlink (Commit 3) — STARTS DISARMED ────
        # The 40/500 Hz hot path. The SetpointPump (pure packing + per-step
        # safety gate) is always constructed (cheap), but the ZMQ source and the
        # ingest thread are created ONLY by _arm_setpoint_output's
        # stream-then-arm pre-check (ARMING_CONTRACT A1 — automatic on ACTIVE
        # entry via the orchestrator, or a manual /set_setpoint_output call).
        # While disarmed there is NO setpoint thread and the heartbeat keeps
        # mpc_active=0, so the Teensy will not enable leg output.
        #
        # LEG TORQUE FEEDFORWARD — independently gated (ships ENABLED since
        # the 2026-07-16 arming session)
        # (dynamics.torque_ff_enabled, shipped false). The pump is the SINGLE wire
        # enforcement point for it: clamp (TRUE Nm) → ramp → Kt wire scale. With the
        # flag off it packs torque_ff = zeros and never reads cmd['torque_Nm'], so
        # the frame is byte-identical to the pre-feature one. The ramp is expressed
        # in ACCEPTED FRAMES (deterministic, and a dropped frame lengthens it — the
        # safe direction), derived here from the ramp seconds and the fixed 40 Hz
        # knot spacing.
        _ff_ramp_frames = int(math.ceil(
            float(hw.DYNAMICS_TORQUE_FF_RAMP_S) / float(hw.JB_TRAJ_KNOT_DT_S)))
        _sp_pump_kw = dict(
            mm_to_rev=hw.GEOM_MM_TO_REV,
            num_legs=p.NUM_LEGS, max_step_rev=hw.JB_OP_MAX_POSITION_STEP_REV,
            # Hand step gate: the ONE derivation chain (hand_vel_limit_rps ×
            # knot dt = 5.0 rev at the shipped config) — passed from the config
            # like max_step_rev, never left riding the module default.
            max_step_hand_rev=(float(hw.JB_TRAJ_HAND_VEL_LIMIT_RPS)
                               * float(hw.JB_TRAJ_KNOT_DT_S)),
            # The gate is a VELOCITY bound (2026-09-17): it divides the two
            # step limits above by THIS knot period to get the rates it
            # enforces, so the period comes from the same generated config the
            # limits do rather than riding the module default.
            knot_dt_s=float(hw.JB_TRAJ_KNOT_DT_S),
            torque_ff_enabled=bool(hw.DYNAMICS_TORQUE_FF_ENABLED),
            torque_ff_max_nm=float(hw.DYNAMICS_TORQUE_FF_MAX_NM),
            torque_wire_scale=float(hw.ODRIVE_LEG_TORQUE_WIRE_SCALE),
            torque_ff_ramp_frames=_ff_ramp_frames,
            # Hand torque-FF (C2FF, U3a) — see the hand_torque_ff_gain param
            # block above.
            hand_ff_gain=_initial_hand_ff_gain)
        self._sp_pump_kw = _sp_pump_kw
        # Flag ON: the pump that BUILDS frames lives in the forwarder process; this
        # node-side object mirrors it (same validation, same attributes the readers
        # use) and turns every mutator call into the matching edge message.
        self._sp_pump = (_ForwardedPump if self._stream_fwd_on
                         else SetpointPump)(**_sp_pump_kw)
        if hw.DYNAMICS_TORQUE_FF_ENABLED:
            self.get_logger().warn(
                'LEG TORQUE FEEDFORWARD IS ENABLED '
                f'(clamp ±{hw.DYNAMICS_TORQUE_FF_MAX_NM} N·m)')
            self.get_logger().debug(
                f'leg torque FF detail: wire scale '
                f'{hw.ODRIVE_LEG_TORQUE_WIRE_SCALE:.6f}, ramp {_ff_ramp_frames} '
                f'frames ≈ {hw.DYNAMICS_TORQUE_FF_RAMP_S} s; disable with '
                'dynamics.torque_ff_enabled=false + regenerate + colcon build')
        # ── leg_setpoint_echo stash (GUI observability) ────────
        # Written by _process_setpoint on the SETPOINT THREAD (the production
        # leg hot path) — the write is the absolute minimum under self._lock:
        # one tuple ref + one float + one int. NO message construction and NO
        # publishing happen on that thread; _publish_leg_setpoint_echo (100 Hz
        # robot_state timer, executor thread) does both, gated on freshness
        # (_SETPOINT_ECHO_STALE_S) and deduped by seq so each accepted 40 Hz
        # frame is echoed at most once.
        self._last_accepted_u0 = None        # tuple[float x6], motor revs
        self._last_accepted_u0_mono = 0.0    # time.monotonic() at accept
        self._last_accepted_u0_seq = 0       # bumps once per ACCEPTED frame
        # Timer-thread-only (the timer's MutuallyExclusiveCallbackGroup
        # serializes it — same argument as _pose_quat_key): no lock needed.
        self._echo_last_pub_seq = 0
        self._sp_source = None
        self._sp_thread = None
        self._sp_stop = threading.Event()
        # True while _run_deactivate is mid-descent (any entry point). The arm
        # pre-check refuses while set: an arm landing mid-descent would hand the
        # descending legs to the setpoint stream partway down (ARMING_CONTRACT
        # A1, review 2026-07-15). Written/cleared on the deactivate's executor
        # thread, read on the arm service's thread — plain bool, GIL-atomic.
        self._deactivate_in_progress = False
        # True while `_park_hand_disarmed` (the guard-recovery park) runs. The
        # arm pre-check refuses while set (the firmware rejects the park's
        # ACTIVATE under an armed stream), and `_publish_link_status` reports
        # ``fault_state=RECOVERING`` so the orchestrator stays in FAULT and
        # trajectory_node stays frozen until the hand is parked (2026-09-23).
        # Same threading posture as `_deactivate_in_progress`.
        self._recovery_park_in_progress = False
        # Hand-jam recovery state (motion/hand_jam.py). `_hand_jam_hold` is the
        # jam's own RECOVERING word, deliberately NOT `_recovery_park_in_progress`:
        # that flag's owner clears it in a `finally`, and a jam held UNRECOVERED
        # (hand raised off a ball) must outlive any park. Set by the RX thread at
        # the fire edge (step 0, same tick) and by the jam worker; read by the
        # link-status timer and the arm pre-check. Plain bools, GIL-atomic; the
        # busy/hold claim itself is serialised by `_hand_jam_lock`.
        self._hand_jam_cfg = self._hand_jam_load_config()
        self._hand_jam_detector = hj.JamDetector(self._hand_jam_cfg)
        self._hand_jam_lock = threading.Lock()
        self._hand_jam_busy = False
        self._hand_jam_hold = False
        self._hand_jam_rec = None
        self._hand_jam_thread = None
        self._hand_jam_status = 'IDLE' if self._hand_jam_cfg.enabled else 'DISABLED'
        self._hand_jam_telem_mono = 0.0
        self._hand_jam_bb_end_mono = -math.inf
        self._hand_jam_poll_dt = 0.02
        # Serializes _arm_setpoint_output (audit 2026-07-15): the arm service
        # lives in the Reentrant group, so without this two overlapping arms
        # could both pass the mpc_active check and double-start the ingest.
        self._arm_lock = threading.Lock()
        # /recover_lane (2026-10-13). The lock makes a second call refuse instead
        # of queueing; the Event is the CANCEL every other arm/disarm/fault entry
        # point raises (`_cancel_lane_recovery`), checked at each checkpoint and
        # inside `_arm_lock` before the re-arm, so the operator and a real fault
        # always win. State + stage are published on /link_status
        # (`lane_recovery` idle|in_progress|done|failed, `lane_recovery_stage`
        # none|converge|rest|disarm|arm|confirm — the stage last entered).
        self._lane_recovery_lock = threading.Lock()
        self._lane_recovery_cancel = threading.Event()
        self._lane_recovery_cancel_why = ''
        self._lane_recovery = 'idle'
        self._lane_recovery_stage = 'none'
        # Instance-level so tests can shorten the bounded waits.
        self._lane_rest_timeout_s = _LANE_REST_TIMEOUT_S
        self._lane_disarm_timeout_s = _LANE_DISARM_TIMEOUT_S
        self._lane_disarm_dwell_s = _LANE_DISARM_DWELL_S
        self._lane_arm_retry_s = _LANE_ARM_RETRY_S
        self._lane_confirm_timeout_s = _LANE_CONFIRM_TIMEOUT_S
        # ARMING_CONTRACT A1 — the boot-arm path is REMOVED. Arming at __init__
        # ran ZERO preconditions: nothing can legitimately stream at BOOT (the
        # workspace gate refuses to seed at STOW), so `enable_setpoint_output:=true`
        # armed onto a silent :5557 and the firmware command-staleness watchdog
        # latched within one guard tick — every leg command then refused
        # (reconfirmed live 2026-07-15 21:32). The ONLY arming path is the
        # runtime service below, whose stream-then-arm pre-check is the
        # contract's single safe-to-arm gate. The parameter is retained but
        # inert so stale launch invocations fail loud, not weird.
        if bool(self.get_parameter('enable_setpoint_output').value):
            self.get_logger().error(
                "enable_setpoint_output:=true is INERT since the arming contract "
                "(2026-07-15): boot-arming had zero preconditions and self-E-STOPd "
                "(SETPOINT_STALE) before any producer could stream. The bridge starts "
                "DISARMED; arming is runtime-only via /set_setpoint_output — "
                "automatic on ACTIVE entry (orchestrator auto-arm) or manual. "
                "Remove the launch arg.")
        # Injected source retained so runtime arming (set_setpoint_output) can reuse
        # it in tests instead of opening a real ZMQ SUB on :5557.
        self._injected_setpoint_source = setpoint_source

        # ── Runtime arming service (fixes the arm-before-stream trap) ──
        # The documented PRODUCTION arming flow (the launch parameter stays for
        # bench use). On true: require (a) Teensy link up + fresh heartbeat, (b) a
        # fresh setpoint frame on :5557 within 0.5 s, (c) that frame's u0 within
        # _ARM_U0_TOL_REV (0.25 rev, a quarter of the firmware 1.0 rev MAX_DEVIATION backstop) of
        # every leg's live pos_estimate — THEN stream-then-arm (start the thread, set
        # mpc_active=1). This is the pattern validated in
        # tests/hardware/teensy_guard_validation.py: never arm before a matching
        # stream is confirmed flowing, so the Teensy never E-STOPs at the arm edge.
        # The recovery/arming callback group is created HERE (before the arm
        # service) so both can share it — see the /recover comment below for the
        # full rationale.
        self._recover_cbgroup = ReentrantCallbackGroup()
        # The arm handler blocks up to 0.5 s per attempt on the :5557 frame-wait;
        # in the node-default MutuallyExclusiveCallbackGroup that block would
        # SERIALIZE with (and starve) the 100 Hz robot_state / 10 Hz link_status
        # timers on every refused auto-arm retry (review 2026-07-15) — freezing
        # exactly the telemetry the producer needs to seed. Reentrant group keeps
        # the timers running through the wait.
        self.create_service(
            SetBool, 'set_setpoint_output', self._svc_set_setpoint_output,
            callback_group=self._recover_cbgroup)

        # ── One-call guard recovery (/recover, FIX 3) ──
        # The 2026-07-10 runaway left the streamed u0 diverged ~0.5+ rev from the
        # frozen encoder, so every bare /clear_errors re-latched MAX_DEVIATION within
        # one 10 Hz fault tick. /recover does the recovery in the ONLY order that
        # survives: reseed trajectory_node's hold at the measured encoder → VERIFY the
        # streamed u0 has collapsed to within _RECOVER_U0_TOL_REV (0.03 rev) of every
        # encoder → THEN CLEAR_ERRORS. Hosted HERE (not trajectory_node) because the bridge runs a
        # MultiThreadedExecutor and already blocks executor threads for multi-second
        # cold-start verbs, so the bounded block on the reseed future is safe;
        # trajectory_node runs a single-threaded rclpy.spin() executor where blocking
        # a callback on a cross-process future would deadlock its sole thread. The
        # service + the cross-process reseed client share a ReentrantCallbackGroup so
        # the reseed reply is dispatched on another executor thread while /recover
        # blocks on the future. (The group itself is created above, next to the
        # arm service that shares it.)
        self._reseed_client = self.create_client(
            Trigger, 'trajectory/reseed_from_measured',
            callback_group=self._recover_cbgroup)
        self.create_service(Trigger, 'recover', self._svc_recover_logged,
                            callback_group=self._recover_cbgroup)
        # /recover_lane (2026-10-13): clears a LATCHED streamed lane (flags bit 15)
        # without an operator DEACTIVATE → ACTIVATE. Same Reentrant group as
        # /recover, for the same reasons: it blocks its thread for seconds on the
        # shared converge core's reseed future, and the disarm service + telemetry
        # timers it observes must keep running underneath it. Called by
        # skill_node (after the lane-refused hold, or on a latch outside a goal)
        # or by the operator directly. Logs its own stage/terminal lines.
        self.create_service(Trigger, 'recover_lane', self._svc_recover_lane,
                            callback_group=self._recover_cbgroup)
        # clear_errors shares the /recover ReentrantCallbackGroup (F1, 2026-07-11).
        # WHY not the node-default MutuallyExclusiveCallbackGroup: the armed bare
        # /clear_errors reroutes INLINE through _svc_recover, which blocks up to
        # _RECOVER_MAX_RESEED_ATTEMPTS × (reseed_timeout + verify_timeout) ≈ 18 s. In the
        # default group that block would SERIALIZE with — and starve — the 100 Hz
        # telemetry timers AND the set_setpoint_output disarm service, making the disarm
        # escape hatch unreachable for the whole block. In the reentrant group the reseed
        # reply dispatches on another executor thread and the disarm/telemetry callbacks
        # keep running, so the operator can always disarm out.
        self.create_service(Trigger, 'clear_errors', self._svc_clear_errors_logged,
                            callback_group=self._recover_cbgroup)
        # 'odrive_command' is the ORCHESTRATOR's conduit for 'clear_errors'
        # (`_svc_odrive_command` -> `_svc_clear_errors`), so it runs the same
        # inline recovery — and, since 2026-09-23, the recovery hand park. It
        # sat in the node-default MutuallyExclusiveCallbackGroup until
        # 2026-09-23: the 2026-09-23 13:53 recovery park (20 s) ran inside it
        # and every default-group publish timer (robot_state, hand_telemetry,
        # link_status, ...) waited for it — the operator's instruments went
        # dark for exactly the park's duration, the three recovery parks being
        # the only /robot_state gaps > 0.3 s in the whole bag (`logbook/
        # 2026-09-23-block-b-lateral-learner-and-hand-endstop-push.md`). The
        # reason above for /clear_errors applies verbatim here.
        self.create_service(ODriveCommandService, 'odrive_command',
                            self._svc_odrive_command,
                            callback_group=self._recover_cbgroup)
        # /park_hand — the OPERATOR/recovery caller of the hand-park contract
        # (2026-09-18). Same ReentrantCallbackGroup as /recover, for the same
        # reason: the park blocks its executor thread for the up to ~4 s the
        # firmware TRAP_TRAJ takes, and the telemetry timers it observes the op
        # through must keep running underneath it.
        self.create_service(Trigger, 'park_hand', self._svc_park_hand_logged,
                            callback_group=self._recover_cbgroup)
        # /hand_jam_dry_run — validate-only: the live P1-P6 inputs and the
        # steps a jam fired now would run (the bench check's step 1).
        self.create_service(Trigger, 'hand_jam_dry_run', self._svc_hand_jam_dry_run,
                            callback_group=self._recover_cbgroup)
        # /hand_move_to — the OPERATOR's bench handle on HAND_MOVE_TO (FW 26):
        # a profiled axis-6 move to `data` rev at `hand_jam.bench_vel_rps`,
        # for the jam-recovery bench check (raise the hand, place a ball on
        # the funnel ring, command a slow descent and watch the detector).
        # Refused on an armed wire or while a jam is held, exactly as
        # /park_hand is: the firmware refuses those too, this just says why.
        self.create_service(SetFloat, 'hand_move_to', self._svc_hand_move_to_logged,
                            callback_group=self._recover_cbgroup)
        if self._fwd_fault_inj:
            # BENCH ONLY (see stream_forwarder_fault_injection): SetFloat.data = delay in ms.
            self.create_service(SetFloat, 'fwd_fault_delay', self._svc_fwd_fault_delay,
                                callback_group=self._recover_cbgroup)
        # Instance-level so tests can shorten the descent-convergence wait (a
        # never-converging descent otherwise blocks the test for the full timeout).
        self._recover_verify_timeout_s = _RECOVER_VERIFY_TIMEOUT_S

        # ── Subscriptions to T→J streams (RX-thread callbacks) ──
        # REGISTERED LAST, deliberately (homelock-race, 2026-11-25): the client's RX
        # thread is live since start() above, and a callback registered here can run
        # the instant it is subscribed. Registered up near the client, a DIAGNOSTIC
        # reaching _on_reference_loss before _home_lock existed raised AttributeError
        # (swallowed by the client) and LOST the BUG-122 edge, which ReferenceLossWatch
        # had already consumed. Every attribute any callback path reads is assigned
        # above this line; tests/ros/test_teensy_bridge_node_ctor_ordering.py pins it.
        # The cold-start boot read below needs CMD_RESULT / PLATFORM_FRAME live, so
        # this block stays ahead of it.
        self._client.subscribe(int(MsgType.HEARTBEAT_T2J), self._on_heartbeat_t2j)
        self._client.subscribe(int(MsgType.TELEMETRY), self._on_telemetry)
        self._client.subscribe(int(MsgType.DIAGNOSTIC), self._on_diagnostic)
        self._client.subscribe(int(MsgType.PROFILE), self._on_profile)
        self._client.subscribe(int(MsgType.CONE_FRAME), self._on_cone_frame)
        self._client.subscribe(int(MsgType.BB_YAW_ESTIMATE), self._on_bb_yaw_estimate)
        self._client.subscribe(int(MsgType.BB_AXIS_ESTIMATES), self._on_bb_estimates)
        self._client.subscribe(int(MsgType.CMD_RESULT), self._on_cmd_result)
        self._client.subscribe(int(MsgType.PLATFORM_FRAME), self._on_platform_frame)
        self._client.subscribe(int(MsgType.HAND_CMD_ECHO), self._on_hand_cmd_echo)  # hand conduit
        self._client.subscribe(int(MsgType.HAND_SENSOR), self._on_hand_sensor)  # ball-present switch
        self._client.subscribe(int(MsgType.CAN_ERRORS), self._on_can_errors)    # CAN3 wire-error counters
        self._client.subscribe(int(MsgType.BRIDGE_TX_DIAG), self._on_bridge_tx_diag)      # TX pressure + hand stages
        self._client.subscribe(int(MsgType.LEG_CLAMP_DIAG), self._on_leg_clamp_diag)      # per-leg lead-clamp census
        self._client.subscribe(int(MsgType.BRIDGE_IDENTITY), self._on_bridge_identity)    # bridge FW identity
        self._client.subscribe(int(MsgType.LEG_CMD), self._on_leg_cmd)          # post-clamp executed leg cmd
        self._client.subscribe(int(MsgType.CLOCK_DIAG), self._on_clock_diag)    # per-anchor clock + interp occupancy
        self._client.subscribe(int(MsgType.CACHE_DIAG), self._on_cache_diag)    # encoder-cache age + CAN RX ring
        self._client.subscribe(int(MsgType.RING_DIAG), self._on_ring_diag)      # TRUE RX-ring occupancy + delivery lag
        self._client.subscribe(int(MsgType.PLATFORM_IMU_BATCH), self._on_platform_imu_batch)  # Platform IMU upload data

        # ── Cold-start boot read ─────────────────────
        # Read the Platform Teensy's persisted RobotState BEFORE construction
        # returns — i.e. before the executor spins and the first robot_state is
        # published — so the orchestrator never acts on a wrong is_homed. Bounded
        # (a few retries × _RELAY_READ_TIMEOUT_S); on total failure the cache stays
        # at the CONSERVATIVE default (is_homed=False → forces a re-home, SAFE).
        # Disabled in unit tests (boot_state_read=False) that don't wire a Platform
        # responder — they exercise _refresh_cold_start_state directly instead.
        if boot_state_read:
            try:
                self._boot_read_cold_start_state()
            except KeyboardInterrupt:
                # BUG-141: SIGINT during the (up to ~5 s) boot read. Finish the
                # constructor with the conservative cold cache (is_homed=False) and
                # let main() run on_shutdown() instead of dying with a traceback.
                self._boot_interrupted = True
                self.get_logger().warning(
                    "SIGINT during the boot-state read: skipping the spin, "
                    "running the normal shutdown")

        peer = (self.get_parameter('teensy_ip').value
                if client is None else 'injected')
        self.get_logger().info(
            f"TeensyBridgeNode up — peer={peer}, setpoint output DISARMED "
            f"(arm via /set_setpoint_output)")
        self.get_logger().debug(
            f"TeensyBridgeNode ports: stream={p.PORT_STREAM} rpc={p.PORT_RPC}; "
            f"mpc_active=0, see ARMING_CONTRACT.md")
        # Boot-time config identity, logged ONCE. Its own call site at a FIXED
        # severity: Foxy's rcutils logger caches severity per source line and
        # raises on a flip (971d12c). Pairs with jugglebot_launch.py's drift
        # banner — the launch says whether the INSTALLED copy is stale, this
        # says which file this process actually got.
        self.get_logger().debug("config identity — " + hardware_config_identity())
        # BUG-58 gc_freeze (node default OFF, launch default ON since 2026-12-01): init is complete; the
        # forwarder thread starts at arm, after this.
        self.declare_parameter('gc_freeze', False)
        if bool(self.get_parameter('gc_freeze').value):
            n, th = _tuning.freeze_gc()
            self.get_logger().info(
                'BUG-58 gc_freeze ON: teensy_bridge_node froze %d objects, '
                'gc thresholds %r' % (n, th))
        # FEAT-72 arm C (BUG-58): the GIL switch interval, applied by main() just
        # before the executor spins (_apply_gil_switch_interval). 0 (default) = the
        # Python default stays, nothing is called or logged, and /link_status
        # carries no gil_switch_interval_ms key.
        self.declare_parameter('bridge_gil_switch_interval_ms', 0.0)
        self._gil_switch_ms = None            # interval in force once a non-zero value was asked
        # U6b: spawned from this (the long-lived main) thread: PR_SET_PDEATHSIG is per
        # spawning thread. Raises when the flag is on and the forwarder cannot start.
        if self._stream_fwd_on:
            self._fwd_start_initial()
        # BUG-129: last statement of __init__, after everything the heartbeat reads exists.
        self._stall_watchdog_start()

    def _default_group_timer(self, period_s, callback):
        """A static timer in the node's default callback group (FEAT-72 arm D).

        Switch off (``bridge_merge_timers`` false, the node default; the launch default is true since 2026-12-02): exactly
        ``self.create_timer(period_s, callback)``, today's call. Switch on: the
        callback is registered with the :class:`~jugglebot.timer_merge.TimerMerge`
        and created by :meth:`_build_merged_timers`. Only for timers created once in
        ``__init__`` whose handle nobody keeps: nothing may cancel, reset or destroy
        a merged timer, because it no longer exists on its own.
        """
        if self._timer_merge is None:
            return self.create_timer(period_s, callback)
        self._timer_merge.add(period_s, callback)
        return None

    def _build_merged_timers(self) -> None:
        """FEAT-72 arm D: create one timer per period for the registered callbacks, once.

        No-op with the switch off. On: one INFO line naming the counts, so a launch
        log proves which arm flew.
        """
        if self._timer_merge is None:
            return
        merged, dispatchers, plain = self._timer_merge.build(self.create_timer)
        self.get_logger().info(
            'FEAT-72 bridge_merge_timers ON: %d default-group timers merged into %d '
            'dispatchers (periods %s s); %d left as plain timers'
            % (merged, dispatchers,
               ', '.join('%g' % p for p, cbs in self._timer_merge.plan() if len(cbs) > 1),
               plain))

    def _apply_gil_switch_interval(self, setter=None, getter=None) -> None:
        """FEAT-72 arm C: set ``sys.setswitchinterval`` from ``bridge_gil_switch_interval_ms``.

        Called ONCE by :func:`main` before the executor spins. The interval is
        process-global and takes effect at once for every thread (the RX and
        watchdog threads already run; the setpoint thread starts at arm). 0 = do
        nothing, no log line. In ``[0.5, 5]`` ms: applied, one INFO line. Anything
        else: one ERROR line and the Python default stays. With a non-zero value
        /link_status carries ``gil_switch_interval_ms`` (the interval in force), so
        a bag names the arm. A shorter interval only bounds how long a thread that
        WANTS the GIL waits before the holder is asked to drop it; it changes no
        guard, cover, timer rate or callback group.
        """
        ms = self.get_parameter('bridge_gil_switch_interval_ms').value
        outcome, in_force_ms, text = _tuning.apply_switch_interval(ms, setter, getter)
        if outcome == _tuning.SWITCH_DEFAULT:
            return
        self._gil_switch_ms = in_force_ms
        if outcome == _tuning.SWITCH_APPLIED:
            self.get_logger().info(
                'FEAT-72 bridge_gil_switch_interval_ms ON: GIL switch interval %s '
                '(in force %.3f ms; Python default 5 ms)' % (text, in_force_ms))
        else:
            self.get_logger().error(
                'FEAT-72 bridge_gil_switch_interval_ms REJECTED (%s): the GIL switch '
                'interval stays %.3f ms; accepted range %.1f..%.1f ms, 0 = off'
                % (text, in_force_ms, _tuning.SWITCH_INTERVAL_MIN_MS,
                   _tuning.SWITCH_INTERVAL_MAX_MS))

    # ═══════════════════════════════════════════════════════════
    # RX-thread frame callbacks — keep these short (stash + return)
    # ═══════════════════════════════════════════════════════════

    def _on_heartbeat_t2j(self, msg_type, seq, payload, addr):
        try:
            hb = HeartbeatT2J.unpack(payload)
        except Exception:  # noqa: BLE001 — never let a bad frame kill the RX thread
            return
        # FEAT-41: the sent count as of THIS heartbeat's arrival (RX thread), so
        # the loss figure compares like with like. The pump is built after the
        # subscription, hence the getattr.
        pump = getattr(self, '_sp_pump', None)
        sent = int(pump.frames_built) if pump is not None else 0
        with self._lock:
            self._latest_heartbeat = hb
            self._latest_heartbeat_sent = sent
            self._heartbeat_gen += 1
        if self._fwd is not None:             # FW 56 hold glue; flag off: never reached
            try:
                self._fwd_hold_on_heartbeat(hb)
            except Exception as e:  # noqa: BLE001 -- must never raise into the receive path
                self.get_logger().error('stream forwarder hold glue error: %r' % (e,),
                                        throttle_duration_sec=5.0)
        # BUG-50 diagnostic: must never raise into the receive path.
        try:
            watch = getattr(self, '_hand_fb_watch', None)
            if watch is not None:
                for line in watch.on_heartbeat(int(hb.lead_clamp_mask),
                                               time.time()):
                    self.get_logger().warning(line)
        except Exception:  # noqa: BLE001 -- a diagnostic only
            pass

    def _on_telemetry(self, msg_type, seq, payload, addr):
        try:
            tm = Telemetry.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_telemetry = tm
            # Generation, not a timestamp: _publish_robot_state needs to know
            # whether the latch it is about to serialise is the SAME one it
            # already published, and a monotonic counter answers that exactly,
            # with no clock read and no threshold to tune. See the honesty gate
            # there. Unbounded in Python, so no wrap case exists.
            self._telemetry_gen += 1
        # The hand-jam detector is fed HERE, on the RX thread, not from an
        # executor timer: an executor thread blocked for seconds (`_park_hand`,
        # a cold-start verb) must not blind it. Non-blocking by contract.
        self._hand_jam_feed(tm)
        # BUG-50: episode lines for Hand feedback starvation. A few compares
        # per frame; logs only on an episode edge. 'streaming' = the setpoint
        # pump built frames since the previous Telemetry frame.
        # Must never raise into the receive path (it would skip the capture
        # below on every frame).
        try:
            pump = getattr(self, '_sp_pump', None)
            if (pump is not None
                    and getattr(self, '_hand_fb_watch', None) is not None):
                fb = pump.frames_built
                streaming = (self._hfw_last_frames is not None
                             and fb != self._hfw_last_frames)
                self._hfw_last_frames = fb
                for line in self._hand_fb_watch.on_telemetry(
                        tm.t_teensy_us, tm.pos_rev[_HAND_AXIS],
                        tm.vel_rps[_HAND_AXIS], time.time(), streaming):
                    self.get_logger().warning(line)
        except Exception:  # noqa: BLE001 -- a diagnostic only
            pass
        cap = self._hand_capture  # TEMPORARY (BUG-57 diagnostic capture)
        if cap is not None:
            cap.offer('telem', t_src_us=tm.t_teensy_us, pos=tm.pos_rev[_HAND_AXIS],
                      vel=tm.vel_rps[_HAND_AXIS])

    def _on_diagnostic(self, msg_type, seq, payload, addr):
        try:
            dg = Diagnostic.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        axis = int(dg.axis_id)
        with self._lock:
            prev = self._latest_diag.get(axis)
            self._latest_diag[axis] = dg
            self._latest_diag_mono[axis] = time.monotonic()
            ref_loss = self._ref_loss.observe(
                axis, int(dg.active_errors), int(dg.disarm_reason))
        if ref_loss is not None:
            self._on_reference_loss(ref_loss)
        cap = self._hand_capture  # TEMPORARY (BUG-57 diagnostic capture)
        if cap is not None and axis == _HAND_AXIS:
            cap.offer('diag', iq_sp=dg.iq_setpoint, iq_meas=dg.iq_measured,
                      axis_state=dg.axis_state, active_errors=dg.active_errors,
                      diag_flags=dg.flags)
        # FW 36 (BUG-56): name a stall-guard abort in the operator log on the
        # bit's RISING edge. An ACTIVATE's RPC reply went out before the move, so
        # this frame is the only place the bridge can say why the Hand went IDLE.
        stalled = bool(int(dg.flags) & _DIAG_FLAG_ACTIVATE_STALL)
        was = prev is not None and bool(int(prev.flags) & _DIAG_FLAG_ACTIVATE_STALL)
        if stalled and not was and axis <= _HAND_AXIS:
            name = 'Hand' if axis == _HAND_AXIS else f'leg {axis}'
            # First Diagnostic since this node started: the sticky bit may be
            # from a ladder that ran before it, so say so rather than call it live.
            when = (' (sticky: from a ladder before this node started)'
                    if prev is None else '')
            self.get_logger().error(
                f'STALL{when}: the can-bridge stall guard commanded axis {axis} ({name}) '
                f'IDLE during ACTIVATE / HAND_MOVE_TO: high current without motion '
                f'for 300 ms (iq now {float(dg.iq_measured):+.1f} A, motor '
                f'{float(dg.temp_motor):.0f} C). Check the Hand zero (an ODrive GUI '
                f'save resets it, BUG-56) and re-home before the next ACTIVATE.')
        # FW 48 (BUG-123): the lane stall guard's bit, same rising-edge rule. The
        # HAND_STALL fault edge in the link-status timer says it too; this line
        # survives a higher-priority fault (ODRIVE_FATAL) masking that word.
        lane = bool(int(dg.flags) & _DIAG_FLAG_LANE_STALL)
        lane_was = prev is not None and bool(int(prev.flags) & _DIAG_FLAG_LANE_STALL)
        if lane and not lane_was and axis == _HAND_AXIS:
            when = (' (sticky: from before this node started)'
                    if prev is None else '')
            self.get_logger().error(
                f'STALL{when}: '
                + activate_mod.hand_lane_stall_line(float(dg.iq_measured),
                                                    float(dg.temp_motor)))

    def _on_profile(self, msg_type, seq, payload, addr):
        try:
            pr = Profile.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_profile = pr

    def _on_cone_frame(self, msg_type, seq, payload, addr):
        # Decode the relayed CAN payload here (cheap struct unpack) so the
        # drain timer publishes ready-made events; anything malformed or
        # unrecognised (future cone frame types) is dropped silently, matching
        # the other RX callbacks' never-kill-the-RX-thread contract.
        try:
            cf = ConeFrame.unpack(payload)
            data = bytes(cf.data[:cf.dlc])
            # Wave camera adapter first (ADR-0014): its block 0x7E2-0x7E7 is
            # disjoint from the cone's 0x7E0/0x7E1, and the two devices are
            # mutually exclusive on the drop, so order is only for clarity.
            if cf.can_id == wave_camera.HEARTBEAT_ID:
                whb = wave_camera.WaveHeartbeat.from_can_frame(data)
                with self._wave_cv:
                    self._wave_hb = whb
                    self._wave_hb_received = True
                    self._wave_last_hb_mono = time.monotonic()
                    self._wave_recordings_total = self._wave_tracker.recordings(whb)
                    self._wave_hb_count += 1
                    self._wave_cv.notify_all()
            elif cf.can_id == wave_camera.REC_EVENT_ID:
                wevt = wave_camera.WaveRecEvent.from_can_frame(data)
                wall_us = wave_camera.event_wall_us(
                    wevt, int(cf.t_bridge_us), int(time.time() * 1e6))
                with self._wave_cv:
                    rec_seq = self._wave_tracker.on_event(wevt, wall_us)
                    q = self._wave_event_queue
                    q.append((wevt, wall_us, rec_seq))
                    if len(q) > 1000:
                        del q[:len(q) - 1000]
                    self._wave_event_index += 1
                    self._wave_recent_events.append((self._wave_event_index, wevt))
                    del self._wave_recent_events[:-32]
                    # The adapter stopped by itself (TICK_LOST, INTENT_TIMEOUT):
                    # drop desired to 0 so the stream stops asking to record.
                    # Left at 1, an adapter reboot would read the next frame as
                    # a new session and START from IDLE unasked. No seq bump: a
                    # desired 1->0 edge in IDLE is a no-op at the adapter. Only
                    # for the CURRENT seq, so a newer operator start stands.
                    if (wevt.kind == wave_camera.WaveEventKind.AUTO_STOP
                            and wevt.cmd_seq_echo == self._wave_cmd_seq):
                        self._wave_desired = 0
                    self._wave_cv.notify_all()
            elif cf.can_id == wave_camera.INFO_ID:
                page = wave_camera.WaveInfoPage.from_can_frame(data)
                with self._wave_cv:
                    self._wave_info[page.page] = page
            elif cf.can_id == catching_cone.CATCH_EVENT_ID:
                evt = catching_cone.CatchEvent.from_can_frame(data)
                arrival_us = int(time.time() * 1e6)
                with self._lock:
                    q = self._cone_catch_queue
                    q.append((evt, arrival_us))
                    # Concurrency hardening: bound the queue if the 100 Hz drain stalls, same
                    # as the BB-estimates sibling (drop-oldest). Catches are discrete
                    # + rare, so 4000 (~unbounded in practice) only guards a stuck drain.
                    if len(q) > 4000:
                        del q[:len(q) - 4000]
            elif cf.can_id == catching_cone.HEARTBEAT_ID:
                hb = catching_cone.ConeHeartbeat.from_can_frame(data)
                with self._lock:
                    self._latest_cone_hb = hb
                    self._cone_hb_received = True
                    self._cone_last_hb_mono = time.monotonic()
        except Exception:  # noqa: BLE001
            return

    def _on_platform_frame(self, msg_type, seq, payload, addr):
        # RX-thread callback: a Platform-Teensy relay reply (CAN3 0x6E0 RobotState
        # / 0x7DE tilt) the bridge forwarded verbatim. Latch the latest reply by
        # can_id and wake any relay read blocked on it. Malformed frames dropped
        # (never kill the RX thread). Decode lives in the relay read methods so the
        # bridge stays decoupled from the Platform-Teensy byte layout.
        try:
            pf = PlatformFrame.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        data = bytes(pf.data[:pf.dlc])
        with self._platform_reply_cv:
            self._platform_replies[int(pf.can_id)] = (data, int(pf.dlc))
            if int(pf.can_id) == proto.CAN_ID_PLATFORM_HAND_FAN_STATUS:
                self._hand_fan_status_frame = data
            self._platform_reply_cv.notify_all()
        # Platform IMU verdicts (IMU_REPLY 0x6E4 / IMU_STATUS 0x6E5) go to the IMU worker's own bounded
        # queue (O(1), never blocks); the latch above is for the one-shot relay reads, never for data.
        if int(pf.can_id) in (proto.CAN_ID_PLATFORM_IMU_REPLY, proto.CAN_ID_PLATFORM_IMU_STATUS):
            imu = getattr(self, '_imu', None)
            if imu is not None:
                imu.offer_frame(int(pf.can_id), data)
        # Ball Butler's FW-update reply (0x7D7) rides the same uplink. Only the
        # INFO answer is consumed here (_bb_fw_info_poll asked for it); recorded
        # outside the cv so the verdict log never runs under the relay lock.
        if int(pf.can_id) == proto.CAN_ID_BB_FW_UPDATE_REPLY:
            self._record_bb_fw_info_reply(data)

    # ── Platform IMU capture upload (IDEA-20 P3b) ──
    # Contract: ros_ws/docs/platform_imu_protocol.md. Logic lives in teensy_link.platform_imu (pure
    # Python); this node only wires it. Threads: the UDP RX thread calls _on_platform_imu_batch /
    # _on_platform_frame, which do O(1) work (one fixed struct unpack + one slice + one put_nowait per
    # PLATFORM_IMU_BATCH datagram, about 50-70 per second at 1250-1600 frames/s). One worker thread
    # ("platform_imu_worker") owns the upload state machine and issues every IMU RPC (blocking up to
    # 0.3 s each, on that thread only, so no ROS callback group is occupied by an upload). The
    # capture writer has its own thread. Nothing here touches the setpoint emit path or the 100 Hz
    # publishers; the 2 Hz status timer and the three services run in their own ReentrantCallbackGroup
    # and only read a snapshot / enqueue an event (BUG-98: not in the blocking-RPC group).

    def _setup_platform_imu(self):
        import json as _json  # noqa: F401  (used by the upload service)
        # Default OFF at every node start (owner, 2026-12-01; it was ON until then). The GUI toggle is NOT
        # persisted: a restart turns the post-Attempt upload off again, and with it the gate's refusal of
        # motion-starting commands while an upload runs. Documented in ros_ws/docs/platform_imu_protocol.md section 6.
        self.declare_parameter('imu_upload_after_attempt', False)
        # A Fault / Soft E-stop freezes the ring at once but starts the READ stream this many seconds later
        # (and, while Armed, up to fault_hold_max_s) so it never competes with the deactivate response.
        # Clamped to 0..60 s so the gate's 180 s busy ceiling still covers delay + a typical 20-50 s upload.
        self.declare_parameter('imu_fault_upload_delay_s', 5.0)
        self.declare_parameter('imu_capture_dir', '')
        # The upload's requested frame pace, x 10 us. Default 63 (0.63 ms, about 1590 frames/s, the bridge's Armed
        # clamp) since the Sitting of 2026-11-23: a whole ring Armed took 49.3 s at 63 against 57.7 s at 80
        # (owner decision, IDEA-25; the library's own UploadConfig default stays 80). Settable at run time
        # (`ros2 param set /teensy_bridge_node imu_read_gap_10us 80`), validated in _on_set_parameters, and
        # used from the next READ the upload machine sends (an upload running now changes pace at its next
        # block; the bridge's Armed clamp and the board's 400 us floor still apply per READ).
        self.declare_parameter('imu_read_gap_10us', 63)
        directory = str(self.get_parameter('imu_capture_dir').value or '')
        if not directory:
            import teensy_link as _tl
            root = os.path.dirname(os.path.dirname(os.path.abspath(_tl.__file__)))
            directory = os.path.join(root, 'temp', 'imu_capture')
        self._imu_writer = ImuCaptureWriter(directory).start()
        delay = min(max(float(self.get_parameter('imu_fault_upload_delay_s').value), 0.0), 60.0)
        gap = self.get_parameter('imu_read_gap_10us').value
        ok_gap, why = _imu_read_gap_check(gap)
        if not ok_gap:
            self.get_logger().error('imu_read_gap_10us initial value %r refused (%s): using 63' % (gap, why))
            gap = 63
        cfg = _ImuUploadConfig(gap_10us=int(gap), fault_upload_delay_s=delay)
        self._imu = PlatformImuService(
            self._imu_send_ctrl, self._imu_send_read, writer=self._imu_writer,
            is_armed=lambda: bool(self._mpc_active), config=cfg,
            on_state_change=self._publish_platform_imu_status, on_upload_end=self._imu_on_upload_end)
        self._imu.set_upload_after_attempt(bool(self.get_parameter('imu_upload_after_attempt').value))
        self._imu_cbgroup = ReentrantCallbackGroup()
        self.platform_imu_status_pub = self.create_publisher(DiagnosticStatus, 'platform_imu/status', 10)
        self.create_timer(0.5, self._publish_platform_imu_status, callback_group=self._imu_cbgroup)
        # The Attempt's wall-clock span comes from skills/attempt (every goal source publishes it), so skill_node
        # is untouched and a dead skill_node cannot reach this node. See _imu_on_attempt_event.
        self._imu_span = _imu_gate.AttemptSpanTracker(ring_s=self._imu.ring_s)   # 32 s at 1 kHz, 16 s at 2 kHz
        self.create_subscription(DiagnosticStatus, 'skills/attempt', self._imu_on_attempt_event, 10,
                                 callback_group=self._imu_cbgroup)
        self.create_service(SetBool, 'platform_imu/set_upload_after_attempt',
                            self._svc_imu_set_upload_after_attempt, callback_group=self._imu_cbgroup)
        self.create_service(SetString, 'platform_imu/upload', self._svc_imu_upload,
                            callback_group=self._imu_cbgroup)
        self.create_service(Trigger, 'platform_imu/abort', self._svc_imu_abort,
                            callback_group=self._imu_cbgroup)
        # SET_ODR (Platform FW 13). Its callback WAITS (up to about 2 s) for the worker's verdict, so it has its
        # own mutually exclusive group: never in the snapshot-only IMU group, never two rate changes at once.
        self._imu_rate_cbgroup = MutuallyExclusiveCallbackGroup()
        self.create_service(SetString, 'platform_imu/set_rate', self._svc_imu_set_rate,
                            callback_group=self._imu_rate_cbgroup)

    def _imu_on_upload_end(self, summary):
        """IMU worker thread, once per upload end on every path (PlatformImuService._on_result is the only
        consumer of the machine's result): the launch-log partner of 'Platform IMU upload started'. The
        teensy_link module logger does not reach the launch log at INFO, so the line goes through rclpy."""
        try:
            ok, text = _imu_format_upload_end(summary)
            if ok:
                self.get_logger().info(text)
            else:
                self.get_logger().warning(text)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning('IMU upload-end log swallowed: %s' % e)

    def _imu_send_ctrl(self, op, reason, capture_id):
        """Worker-thread RPC: one PLATFORM_IMU_CTRL. OK = queued on the bus; the verdict is the IMU_REPLY.
        retries=0: the upload machine owns resend policy (FREEZE/RESUME are safe to resend by capture_id)."""
        ok, msg, _ = self._call_rpc(
            RpcMethod.PLATFORM_IMU_CTRL,
            p.ArgPlatformImuCtrl(op=int(op), reason=int(reason), capture_id=int(capture_id)).pack(),
            timeout=0.3, retries=0)
        return ok, msg

    def _imu_send_read(self, capture_id, first_seq, count, gap_10us):
        ok, msg, _ = self._call_rpc(
            RpcMethod.PLATFORM_IMU_READ,
            p.ArgPlatformImuRead(capture_id=int(capture_id), first_seq=int(first_seq), count=int(count),
                                 frame_gap_10us=int(gap_10us)).pack(),
            timeout=0.3, retries=0)
        return ok, msg

    def _on_platform_imu_batch(self, msg_type, seq, payload, addr):
        # RX-thread callback: bounded O(1) hand-off to the IMU worker's data queue.
        imu = getattr(self, '_imu', None)
        if imu is not None:
            imu.offer_batch(payload)

    # -- the API unit P3c wires to the Attempt lifecycle and the command gate --
    def attempt_ended(self, t_start_wall, t_end_wall, reason='attempt_end', attempt_id=None):
        """Freeze the ring and upload the Attempt's span plus margin (wall seconds), if 'upload after each
        Attempt' is ON and an IMU is recording. Returns True if an upload was started. Never blocks."""
        return self._imu.attempt_ended(t_start_wall, t_end_wall, reason, attempt_id)

    def upload_in_progress(self):
        """True from the moment an upload is requested until its capture is handed to the writer and the
        ring is RESUMEd. P3c refuses motion-starting commands while this is True and the toggle is ON."""
        return self._imu.upload_in_progress()

    def abort_upload(self, reason='abort'):
        """Stop an upload (pacifying command, Attempt start). Returns at once; the capture so far is written
        flagged complete = false and the ring RESUMEd."""
        self._imu.abort_upload(reason)

    def imu_upload_status(self):
        """Snapshot dict (what the status topic publishes)."""
        return self._imu.status_snapshot()

    def set_imu_upload_after_attempt(self, on):
        self._imu.set_upload_after_attempt(bool(on))

    # -- IDEA-20 P3c: the automatic trigger. Fire-and-forget: nothing here can raise into, wait on, or delay
    #    the Attempt's own end handling, a Soft E-stop or a deactivate (a subscriber callback on this node's own
    #    reentrant group, every body wrapped; attempt_ended only queues work for the IMU worker thread).
    def _imu_on_attempt_event(self, msg, now_wall=None):
        try:
            t = time.time() if now_wall is None else now_wall
            if msg.name == 'juggle_start':
                # An Attempt starting while an upload runs (the gate refused every normal start; this is a
                # belt for a start the gate let through, e.g. fail-open): the capture so far is kept
                # incomplete and the ring resumes, so the Attempt is recorded.
                if self.upload_in_progress():
                    self.abort_upload('attempt_start')
                self._imu_span.started(t)
            elif msg.name == 'juggle_end':
                span = self._imu_span.ended(t)
                if span is not None:
                    self._imu_trigger(span)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning('IMU attempt trigger swallowed: %s' % e)

    def _imu_on_fault(self, now_wall=None, from_none=True):
        """A Fault / Soft E-stop edge. During an Attempt: upload its span now. Otherwise an upload that is
        running is a pacifying case and is aborted (the capture is kept, flagged incomplete) -- but only on
        an edge FROM NONE: a second non-NONE value in a cascade must not abort the fault-span upload the
        first edge started (audit B1)."""
        try:
            t = time.time() if now_wall is None else now_wall
            span = self._imu_span.fault(t)
            if span is not None:
                self._imu_trigger(span)
            elif from_none and self.upload_in_progress():
                self.abort_upload('fault')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning('IMU fault trigger swallowed: %s' % e)

    def _imu_trigger(self, span):
        try:
            started = self.attempt_ended(span.t_start, span.t_end, span.reason)
            self.get_logger().info('Platform IMU upload %s (%s, %.1f s span)' % (
                'started' if started else 'not started (toggle OFF, no IMU, or one already running)',
                span.reason, span.t_end - span.t_start))
            if started:
                self._publish_platform_imu_status()    # the gate sees busy now, not at the next 2 Hz tick
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning('IMU upload trigger swallowed: %s' % e)

    def _svc_imu_set_upload_after_attempt(self, req, res):
        self.set_imu_upload_after_attempt(req.data)
        if not req.data and self.upload_in_progress():
            # Toggle OFF mid-upload aborts it: OFF means nothing frozen and nothing refused, and an upload left
            # running with the gate off would let an Attempt start over a frozen ring on a loaded bus.
            self.abort_upload('toggle_off')
        res.success = True
        res.message = 'upload after each Attempt: %s' % ('ON' if req.data else 'OFF')
        return res

    def _svc_imu_upload(self, req, res):
        """platform_imu/upload: JSON in ``data``: {"t_start": s, "t_end": s, "attempt_id": str}, wall
        seconds; an empty string or {} uploads the whole frozen capture. Freezes now (reason OPERATOR)."""
        import json as _json
        try:
            spec = _json.loads(req.data) if req.data.strip() else {}
            t0, t1 = spec.get('t_start'), spec.get('t_end')
            ok = self._imu.request_upload(
                None if t0 is None else float(t0), None if t1 is None else float(t1),
                attempt_id=spec.get('attempt_id'), label='operator')
            res.success = bool(ok)
            res.message = 'upload started' if ok else (
                'refused: an upload is already running' if self._imu.upload_in_progress()
                else 'refused: ' + (self._imu.status_snapshot().get('last_skip') or 'no IMU'))
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, 'bad request: %s' % e
        return res

    def _svc_imu_set_rate(self, req, res):
        """platform_imu/set_rate: ``data`` "1000" or "2000" (also "1", "2", "1k", "2k", "2000hz"). Refused
        while an upload or an Attempt runs or a capture is frozen; otherwise the IMU worker sends SET_ODR and
        the reply names the verdict: the Platform's, or the can-bridge's refusal (a bridge older than FW 47 does
        not relay it)."""
        try:
            text = (req.data or '').strip().lower().replace(' ', '')
            if text.endswith('hz'):
                text = text[:-2]
            mult = 1000 if text.endswith('k') else 1
            hz = int(float(text.rstrip('k')) * mult)
            if hz in (1, 2):
                hz *= 1000
        except (TypeError, ValueError):
            res.success, res.message = False, 'bad request %r: send "1000" or "2000"' % (req.data,)
            return res
        if self._imu_span.open:
            res.success, res.message = False, 'refused: an Attempt is running (a rate change discards the ring)'
        else:
            res.success, res.message = self._imu.set_odr(hz, timeout=2.0)
        self.get_logger().info('platform_imu/set_rate %s: %s' % (req.data, res.message))
        return res

    def _svc_imu_abort(self, req, res):
        self.abort_upload('operator')
        res.success, res.message = True, 'abort queued'
        return res

    def _publish_platform_imu_status(self):
        try:
            snap = self._imu.status_snapshot()
            prog = snap['progress']
            last = snap.get('last_result') or {}
            msg = DiagnosticStatus()
            msg.name = 'platform_imu/status'
            msg.hardware_id = 'platform_teensy'
            wr = snap.get('writer') or {}
            bad = bool(last.get('failure')) or (last.get('flags') or {}).get('crc_ok') is False \
                or bool(last.get('write_failed'))
            rxq = last.get('rx_quality') or {}
            # BUG-132: a ring leak on an FW 15 board means the Platform clock can be early again. The diag region
            # is read per upload (not polled), so this reflects the last capture's header.
            if (rxq.get('rx_ring_leak_max') or 0) > 0:
                bad = True
            hl = snap.get('health') or {}
            # WARN also when the board's I2C-error or FIFO-overflow counter rose within the last 60 s (same boot).
            for ck in ('i2c_errors', 'fifo_overflows'):
                age = hl.get(ck + '_increase_age_s')
                if age is not None and age < 60.0:
                    bad = True
            msg.level = DiagnosticStatus.WARN if bad else DiagnosticStatus.OK
            msg.message = '%s %d/%d' % (prog['phase'], prog['frames_done'], prog['frames_total']) if snap['busy'] \
                else 'idle'
            kv = {
                'busy': int(snap['busy']), 'upload_after_attempt': int(snap['upload_after_attempt']),
                'phase': prog['phase'], 'frames_done': prog['frames_done'], 'frames_total': prog['frames_total'],
                'eta_s': '' if prog['eta_s'] is None else '%.1f' % prog['eta_s'],
                'rate_fps': '%.0f' % prog['rate_fps'],
                'platform_state': snap['platform_state'] or '', 'platform_flags': snap['platform_flags'] if snap['platform_flags'] is not None else '',
                'platform_boot': snap['platform_boot'] if snap['platform_boot'] is not None else '',
                'status_age_s': '' if snap['status_age_s'] is None else '%.1f' % snap['status_age_s'],
                'last_label': last.get('label', ''), 'last_attempt_id': last.get('attempt_id') or '',
                'last_complete': int(bool((last.get('flags') or {}).get('complete'))
                                     and not last.get('write_failed')) if last else '',
                'last_crc_ok': str((last.get('flags') or {}).get('crc_ok')) if last else '',
                'last_failure': last.get('failure', ''), 'last_capture_id': last.get('capture_id') if last.get('capture_id') is not None else '',
                'last_skip': snap.get('last_skip', ''), 'dropped_batches': snap['dropped_batches'],
                'writer_written': wr.get('written', 0), 'writer_dropped': wr.get('dropped', 0),
                'writer_errors': wr.get('errors', 0), 'writer_last_error': wr.get('last_error', ''),
                'heals_started': snap.get('heals_started', 0),
                'last_clock_suspect': str((last.get('flags') or {}).get('clock_suspect')) if last else '',
                'last_sync_rx_delay_ms': '' if rxq.get('sync_rx_delay_ms') is None
                else '%.2f' % rxq['sync_rx_delay_ms'],
                'last_rx_ring_depth_max': '' if rxq.get('rx_ring_depth_max') is None else rxq['rx_ring_depth_max'],
                'last_rx_ring_leak_max': '' if rxq.get('rx_ring_leak_max') is None else rxq['rx_ring_leak_max'],
                'odr_hz': snap.get('odr_hz') if snap.get('odr_hz') is not None else '',
            }
            if hl:
                for k, v in hl.items():
                    if k.endswith('_age_s'):
                        v = '' if v is None else '%.1f' % v
                    elif k.endswith('_ms'):
                        v = '' if v is None else '%.2f' % v
                    elif isinstance(v, bool):
                        v = int(v)
                    elif v is None:
                        v = ''
                    kv[k] = v
            kv.update({'bridge_' + k: v for k, v in (snap.get('bridge') or {}).items()})
            msg.values = [KeyValue(key=k, value=str(v)) for k, v in kv.items()]
            self.platform_imu_status_pub.publish(msg)
        except Exception as e:  # noqa: BLE001 -- a status publisher never raises into the executor
            self.get_logger().debug('platform_imu status publish failed: %s' % e)

    def _on_hand_cmd_echo(self, msg_type, seq, payload, addr):
        # RX-thread callback (hand conduit): the bridge sniffed the Platform Teensy's
        # Set_Input_Pos to the hand ODrive (axis 6) on CAN3. Decode the commanded
        # pos/vel_ff/tor_ff and stash them so _publish_hand_telemetry can echo them
        # (byte-identical to can_node._handle_hand_input_pos: <f h h> then vel/tor
        # ÷ INPUT_SCALE_HAND_VEL/_TOR). Malformed frames dropped (never kill the RX
        # thread). Stash under the shared lock; the publish timer reads it.
        try:
            ce = HandCmdEcho.unpack(payload)
            pos, vel, tor = rpc_args.decode_hand_cmd_echo(
                bytes(ce.data),
                proto.INPUT_SCALE_HAND_VEL, proto.INPUT_SCALE_HAND_TOR)
        except Exception:  # noqa: BLE001
            return
        # The SNIFF/interp uplink is one of TWO writers of this cache: the
        # ACTIVATE park writes it too (`_run_activate`, 2026-09-16), because
        # the firmware's echo is event-driven off the streamed lane and the
        # park never touches that lane — see the comment there for the bag
        # numbers. Last writer wins, which is correct: whichever of the two
        # commanded the hand most recently IS the command.
        with self._lock:
            self._last_hand_cmd = {'pos': pos, 'vel': vel, 'tor': tor}
        cap = self._hand_capture  # TEMPORARY (BUG-57 diagnostic capture)
        if cap is not None:
            cap.offer('echo', t_src_us=ce.t_bridge_us, cmd_pos=pos, cmd_vel=vel,
                      cmd_tor=tor)

    # TEMPORARY (BUG-57 diagnostic capture)
    def _hand_capture_start(self, directory):
        """Start the opt-in Hand capture writer (no-op for '' / None)."""
        if not directory:
            return
        try:
            self._hand_capture = HandCaptureWriter(str(directory)).start()
            self.get_logger().warn(
                f'BUG-57 hand capture ON -> {self._hand_capture.path}')
        except Exception as e:  # noqa: BLE001 -- a diagnostic must not stop the bridge
            self._hand_capture = None
            self.get_logger().error(f'hand capture failed to start: {e}')

    def _on_hand_sensor(self, msg_type, seq, payload, addr):
        # RX-thread callback (hand ball-present sensor): stash the decoded frame
        # AND the host monotonic arrival time — the arrival time is the only
        # thing that can tell a live bridge from a dead one (the frame's own
        # flags describe the bridge's SDO cache and say nothing about the link).
        # Malformed frames dropped (never kill the RX thread).
        try:
            hs = HandSensor.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_hand_sensor = hs
            self._latest_hand_sensor_mono = time.monotonic()

    def _on_can_errors(self, msg_type, seq, payload, addr):
        # RX-thread callback (CAN3 wire-error counters). Pure diagnostics: cached
        # under the lock and rendered into one /link_status row. No RX stamp is
        # kept — unlike HAND_SENSOR these counters are cumulative-since-boot, so a
        # stale copy is still a truthful floor rather than a misleading verdict,
        # and the operator differences them across an A/B anyway.
        # Malformed frames dropped (never kill the RX thread).
        try:
            ce = CanErrors.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_can_errors = ce

    def _on_bridge_tx_diag(self, msg_type, seq, payload, addr):
        # RX-thread callback (CAN TX-path pressure + hand-stage attribution).
        # Same contract as _on_can_errors: pure diagnostics, cached under the
        # lock, no arrival stamp (cumulative counters make a stale copy a
        # truthful floor). Malformed frames dropped (never kill the RX thread) —
        # and the except is broad ON PURPOSE: a short payload from a bridge
        # built against an older header raises struct.error, which is NOT a
        # ValueError, so a narrow clause would let it escape to the client's
        # per-callback handler and log a traceback at 1 Hz forever.
        try:
            d = BridgeTxDiag.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_bridge_tx_diag = d

    def _on_leg_clamp_diag(self, msg_type, seq, payload, addr):
        # RX-thread callback (per-leg lead-clamp census). Same contract as
        # _on_bridge_tx_diag: pure diagnostics, cached under the lock, no
        # logging, no arrival stamp (cumulative counters make a stale copy a
        # truthful floor). The except is broad ON PURPOSE for the reason spelled
        # out there: a short payload raises struct.error, which is not a
        # ValueError, and would otherwise escape to the client's per-callback
        # handler at 1 Hz forever.
        try:
            d = LegClampDiag.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_leg_clamp_diag = d

    def _on_bridge_identity(self, msg_type, seq, payload, addr):
        # RX-thread callback (can-bridge firmware identity). Caches the frame and
        # runs the FW-version verdict; _record_bridge_fw_version is announce-on-
        # change, so this arriving at 1 Hz forever costs one log line per change.
        # Malformed frames dropped — see _on_bridge_tx_diag for why the except is
        # broad.
        try:
            bi = BridgeIdentity.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._latest_bridge_identity = bi
        self._record_bridge_fw_version(int(bi.fw_version))
        self._record_bridge_roles(bi)

    def _record_bridge_roles(self, bi):
        """FW 57: log the board's bus role map once per change; latch a mismatch.

        Announce-on-change like _record_bridge_fw_version (1 Hz frame). Unlike the
        FW check this one REFUSES: a board whose Jugglebot role sits on a different
        controller than this tree expects is a board flashed from another table,
        so the looms and the firmware disagree about where the drives are, and the
        arm gate refuses on self._bridge_role_mismatch.
        """
        reported = _can_log.role_map_from_identity(bi)
        if reported == self._bridge_roles_seen:
            return
        self._bridge_roles_seen = reported
        _can_log.set_reported_role_map(reported)
        if reported is None:
            return
        self.get_logger().info(_can_log.role_map_line(reported))
        why = _can_log.role_map_mismatch(reported, _can_log.expected_role_map())
        self._bridge_role_mismatch = why
        if why:
            self.get_logger().error(why)

    # ── Can-bridge firmware-identity check ──
    # THE single capture + verdict point for the can-bridge's FW_VERSION, and it
    # sits inside the RX callback for the same reason _record_platform_fw_version
    # sits inside relay_read_robot_state: that is the only place holding the raw
    # frame, so a future second consumer of BRIDGE_IDENTITY cannot bypass the
    # check by reading the cache instead.
    #
    # WARN, NEVER REFUSE — identical policy to the Platform Teensy check
    # (ros_ws/docs/platform_fw_version.md). Refusing on skew would put a version
    # comparison in front of the hand/leg command path, i.e. it would convert a
    # reporting defect into an outage; and the skew that matters here is a
    # DIAGNOSTIC one (an FW 8 bridge simply sends no counters), so there is
    # nothing unsafe to protect against.
    #
    # DEVIATION, recorded deliberately: this is the ONLY rclpy log call made
    # from the RX thread in this node — every other _on_* callback is log-free,
    # decodes, stashes under the lock and returns, so a malformed-frame storm
    # can never turn into a logging storm on the frame-receive path. The
    # carve-out is justified by the announce-on-change guard below, which bounds
    # this to at most one line per VERSION CHANGE (realistically one per launch)
    # rather than one per frame. If a future field here ever logs per-frame,
    # that reasoning is void and the log belongs on the 10 Hz publish timer
    # instead.

    def _record_bridge_fw_version(self, version: int):
        """Log the can-bridge FW_VERSION verdict. Called on the RX thread at 1 Hz.

        Announce-on-change in BOTH directions: at 1 Hz an unconditional log would
        be 3600 lines an hour, and an operator who sees the same line every second
        stops reading it — which is how a detector dies.
        """
        previous = self._bridge_fw_version_seen
        if previous == version:
            return
        self._bridge_fw_version_seen = version
        expected = rpc_args.EXPECTED_BRIDGE_FW_VERSION
        if version == expected:
            self.get_logger().info(
                f'BRIDGE_FW_CHECK: OK — can-bridge v{version}'
                f'{self._install_skew_note()}')
            return
        # Skew. ERROR level with one greppable token, and the older/newer
        # direction named because they fail differently: an older board is
        # missing counters this session's conclusions may rest on, a newer one
        # means the host checkout is behind the flashed board.
        direction = ('OLDER than' if version < expected else 'NEWER than')
        self.get_logger().error(
            f'BRIDGE_FW_CHECK: FAIL — can-bridge Teensy reports v{version}, '
            f'{direction} the v{expected} this host tree expects. Commands are '
            f'NOT refused (the skew is reported, never enforced — the same '
            f'warn-never-refuse policy as ros_ws/docs/platform_fw_version.md), '
            f'but any bench conclusion that reads the bridge_tx_diag counters is '
            f'untrustworthy until the can-bridge is re-flashed.'
            f'{self._install_skew_note()}')

    def _install_skew_note(self) -> str:
        """The host half of the currency verdict, appended to BRIDGE_FW_CHECK.

        The two halves are reported in ONE line because they are one question —
        "is what is running what the repo says?" — and the 2026-08-14 S3 miss is
        precisely what happens when an operator reads the firmware half as an
        answer to both. Rendered on the OK line too: a green firmware verdict
        beside a silent host verdict is the shape of the original trap.
        """
        if self._install_skew == INSTALL_SKEW_STALE:
            # Phrased to read correctly after BOTH call sites' punctuation —
            # '(expected v13)' and 'until the can-bridge is re-flashed.'
            return (' BUT NOTE — install_skew=1: this NODE is running a stale '
                    'colcon install, so nothing it reports about the bridge is '
                    'trustworthy. ' + self._install_skew_detail)
        if self._install_skew == INSTALL_SKEW_UNKNOWN:
            return (' [install_skew=unknown — the node build could not be '
                    'checked against a repo source tree]')
        return ' [install_skew=0]'

    def _on_bb_estimates(self, msg_type, seq, payload, addr):
        # RX-thread callback: decode + queue every sample. The drain timer
        # publishes on the executor thread (never publish from the RX thread,
        # matching the other RX callbacks' contract). Malformed frames dropped.
        try:
            e = BbAxisEstimates.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            y = self._bb_yaw_last
            # Exact-stamp pairing: the bridge stamps both frames of a tick with
            # one t_bridge_us. A mismatch (old bridge FW, a lost yaw datagram,
            # BB dark) publishes this sample without bb_yaw — never a yaw from
            # another tick.
            yaw = y if (y is not None and y.t_bridge_us == e.t_bridge_us) else None
            q = self._bb_est_queue
            q.append((e, yaw))
            if len(q) > 4000:        # ~40 s at 100 Hz — bound if the drain stalls
                del q[:len(q) - 4000]
            # Latest-wins stash for the robot_state BB append (the queue above is
            # drained/emptied by the bb/axis_estimates publisher, so it can't
            # serve as "latest").
            self._latest_bb_est = e
            self._latest_bb_est_mono = time.monotonic()

    def _on_bb_yaw_estimate(self, msg_type, seq, payload, addr):
        # RX-thread callback: stash only. The partner BB_AXIS_ESTIMATES of the
        # same tick follows on the same socket and does the pairing + queueing.
        # Malformed frames dropped.
        try:
            y = BbYawEstimate.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            self._bb_yaw_last = y

    def _on_leg_cmd(self, msg_type, seq, payload, addr):
        # RX-thread callback: decode + queue every sample. Same contract as
        # _on_bb_estimates — the drain timer publishes on the executor thread,
        # NEVER this one (a rclpy publish here would put DDS work on the socket
        # RX path that also carries the 100 Hz telemetry and the RPC replies).
        # Malformed frames dropped.
        try:
            c = LegCmd.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            q = self._leg_cmd_queue
            q.append(c)
            if len(q) > 4000:        # ~40 s at 100 Hz — bound if the drain stalls
                del q[:len(q) - 4000]

    def _on_clock_diag(self, msg_type, seq, payload, addr):
        # RX-thread callback: decode + queue every per-anchor clock sample. Same
        # contract as _on_leg_cmd — the drain timer publishes on the executor
        # thread, NEVER this one. Malformed frames dropped; the except is broad
        # for the reason spelled out on _on_bridge_tx_diag (a short payload raises
        # struct.error, which is not a ValueError).
        #
        # EVERY sample is queued, never latest-wins: anchors are ~30 s apart and
        # each one is an independent measurement, so dropping one to keep the
        # newest would delete a data point from a fit that has only ~120 of them
        # per hour.
        try:
            cd = ClockDiag.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            q = self._clock_diag_queue
            q.append(cd)
            # ~17 h of anchors at the 30 s cadence, or ~17 min of the 500 ms fast
            # retry. Bounds a stalled drain without ever plausibly truncating a
            # real session (drop-oldest, matching the other queues).
            if len(q) > 2000:
                del q[:len(q) - 2000]

    def _on_cache_diag(self, msg_type, seq, payload, addr):
        # RX-thread callback: decode + queue every encoder-cache census window.
        # Identical contract to _on_clock_diag — queue here, publish on the
        # executor thread in the drain timer, never on this socket thread, which
        # also carries the 100 Hz telemetry and every RPC reply. Malformed frames
        # dropped, with the same broad except: a short payload raises
        # struct.error, which is NOT a ValueError, and an exception escaping an
        # RX callback poisons the shared thread.
        #
        # EVERY window is queued, never latest-wins. Each frame is a reduction
        # over ~100 samples that no longer exist anywhere else — dropping one to
        # keep the newest deletes a second of evidence from a soak whose entire
        # conclusion is a trend line.
        try:
            cd = CacheDiag.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            q = self._cache_diag_queue
            q.append(cd)
            # Latest per-axis encoder census, kept live for the hb-stale
            # EPISODE lines (2026-09-17): the 2026-09-17 dropouts take the
            # encoder stream with the heartbeat, and that count is the single
            # most diagnostic number the WARN can carry. Cumulative-since-boot
            # and differenced across the episode, exactly as /cache_diag
            # renders it. Cheap: a list copy at 1 Hz on the RX thread.
            try:
                self._latest_enc_frames = [int(v) for v in cd.enc_frames]
                self._latest_enc_age_max_us = [int(v) for v in cd.age_max_us]
            except Exception:  # noqa: BLE001 — a census miss must never poison RX
                pass
            # ~1 h at the 1 Hz emit cadence. Bounds a stalled drain (the drain is
            # also 1 Hz, so in health this queue holds 0 or 1 entries) without
            # truncating anything a real session would produce. Drop-oldest,
            # matching the other queues.
            if len(q) > 3600:
                del q[:len(q) - 3600]

    def _on_ring_diag(self, msg_type, seq, payload, addr):
        # RX-thread callback: decode + queue every RX-ring census window.
        # Identical contract to _on_cache_diag / _on_clock_diag — queue here,
        # publish on the executor thread in the drain timer, never on this socket
        # thread, which also carries the 100 Hz telemetry and every RPC reply.
        # Malformed frames dropped, with the same broad except: a short payload
        # raises struct.error, which is NOT a ValueError, and an exception
        # escaping an RX callback poisons the shared thread.
        #
        # EVERY window is queued, never latest-wins. Each frame reduces ~1000
        # service-tick probes that exist nowhere else, and the verdict is a trend
        # across hours — dropping one to keep the newest deletes a second of the
        # only evidence there is.
        try:
            rd = RingDiag.unpack(payload)
        except Exception:  # noqa: BLE001
            return
        with self._lock:
            q = self._ring_diag_queue
            q.append(rd)
            # ~1 h at the 1 Hz emit cadence. Bounds a stalled drain (the drain is
            # also 1 Hz, so in health this queue holds 0 or 1 entries) without
            # truncating anything a real session would produce. Drop-oldest,
            # matching the other queues.
            if len(q) > 3600:
                del q[:len(q) - 3600]

    def _on_cmd_result(self, msg_type, seq, payload, addr):
        # RX-thread callback (loud command-outcome channel). Decode the relayed CMD_RESULT
        # CAN frame; if it's a THROW outcome and a throw goal is outstanding, hand
        # the (outcome, detail0, detail1) to the waiting bb/throw execute_callback
        # and wake it. Never publish / never block here (RX-thread contract); any
        # malformed or unsolicited frame is dropped silently.
        try:
            cf = CmdResultFrame.unpack(payload)
            data = bytes(cf.data[:cf.dlc])
            if len(data) < 6:
                return
            cmd_type = data[0]
            outcome = data[1]
            detail0 = int.from_bytes(data[2:4], 'little', signed=True)
            detail1 = int.from_bytes(data[4:6], 'little', signed=True)
        except Exception:  # noqa: BLE001
            return
        if BallButlerStatus.is_status_frame(data):
            self._record_bb_status(data)   # BB FW 10 receive-path status, no waiter
            return
        if cmd_type == int(proto.BallButlerCommandType.CANCEL):
            with self._bb_throw_lock:
                if not self._bb_cancel_waiting:
                    return  # no bb/cancel waiting — drop
                self._bb_cancel_result = (outcome, detail0, detail1)
            self._bb_cancel_event.set()
            return
        if cmd_type != int(proto.BallButlerCommandType.THROW):
            return  # the throw and the throw cancel are the only consumers
        with self._bb_throw_lock:
            if not self._bb_throw_active:
                return  # no waiter — stale/duplicate frame, drop
            self._bb_throw_result = (outcome, detail0, detail1)
        self._bb_throw_event.set()

    def _publish_bb_axis_estimates(self):
        """Drain queued BB pitch/hand(/yaw) estimates → /bb/axis_estimates (JointState).

        Each sample is stamped with the bridge wall-clock at sample time
        (e.t_bridge_us, time-synced to the Jetson), so per-sample timing is
        correct regardless of when this drain runs. bb_pitch / bb_hand:
        position=rev, velocity=rev/s. Pitch deg = 90 + 360*pos_rev
        (PitchAxis.h); ball speed = vel_rps * 2*pi*HAND_SPOOL_RADIUS_M.

        bb_yaw (can-bridge FW >= 28 + BB FW >= 6; appended third, only when the
        paired BB_YAW_ESTIMATE arrived — otherwise the message keeps the
        two-name shape): position = BB-local yaw in DEGREES, velocity = deg/s —
        the same quantity /bb/heartbeat reports, but unwrapped and untruncated
        (the heartbeat wraps to [0, 360) and truncates to 0.01 deg). Same stamp
        as pitch/hand. Like them it is the latest sample as of the stamp: BB
        samples yaw at 150 Hz, so the sample itself is ``yaw_age_us`` older
        (0-6.7 ms hold + BB loop/CAN transit; carried on the wire, not here).
        """
        with self._lock:
            batch = self._bb_est_queue
            self._bb_est_queue = []
        for e, yaw in batch:
            js = JointState()
            t_us = int(e.t_bridge_us)
            js.header.stamp.sec = t_us // 1_000_000
            js.header.stamp.nanosec = (t_us % 1_000_000) * 1000
            js.name = ['bb_pitch', 'bb_hand']
            js.position = [float(e.pitch_pos_rev), float(e.hand_pos_rev)]
            js.velocity = [float(e.pitch_vel_rps), float(e.hand_vel_rps)]
            if yaw is not None:
                js.name.append('bb_yaw')
                js.position.append(float(yaw.yaw_deg))
                js.velocity.append(float(yaw.yaw_vel_dps))
            self.bb_estimates_pub.publish(js)

    def _publish_leg_cmd_executed(self):
        """Drain queued LEG_CMD samples → /leg_cmd_executed (JointState).

        WHAT this is: the can-bridge Teensy's own report of what its 500 Hz
        interp ladder commanded to the leg ODrives — axes[i].target_pos_rev /
        target_vel_rps AFTER the lead and stroke clamps
        (telemetry.cpp::send_leg_cmd, sampled at the 100 Hz telemetry rate).
        It is NOT /leg_setpoint_echo, which is the ACCEPTED u0 knot at the
        Jetson end of the same wire.

        WHY it exists: it is the missing middle timeline of the
        commanded → executed → measured chain, so a bag can attribute the
        uptime-growing command lag of
        logbook/2026-07-18-teensy-uptime-tracking-degradation.md to
        Jetson→Teensy transport, the interp ladder, or the ODrives, instead of
        only observing the total. It is also the input the alarmed end-to-end
        latency monitor that entry's closure Addendum requires will consume.

        Each sample is stamped with the bridge wall-clock at sample time
        (c.t_teensy_us, time-synced to the Jetson), so per-sample timing is
        correct regardless of when this drain runs — and, critically, the
        stamp is the TEENSY's clock, which is what makes a Jetson-vs-Teensy
        one-way delay measurable at all. position=motor rev, velocity=rev/s,
        Jugglebot convention (positive = extension); name=[leg0..leg5].
        """
        with self._lock:
            batch = self._leg_cmd_queue
            self._leg_cmd_queue = []
        for c in batch:
            js = JointState()
            t_us = int(c.t_teensy_us)
            js.header.stamp.sec = t_us // 1_000_000
            js.header.stamp.nanosec = (t_us % 1_000_000) * 1000
            js.name = [f'leg{i}' for i in range(_NUM_LEGS)]
            js.position = [float(v) for v in c.cmd_pos_rev]
            js.velocity = [float(v) for v in c.cmd_vel_rps]
            self.leg_cmd_executed_pub.publish(js)

    def _publish_clock_diag(self):
        """Drain queued CLOCK_DIAG samples → /clock_diag (DiagnosticStatus).

        One message per accepted time-of-day anchor, each carrying the bridge's
        wall-clock discipline state at that anchor plus the 500 Hz interp
        ladder's fallback occupancy over the window since the previous one.

        WHAT MAKES IT USABLE: every sample is self-contained. ``t_local_us`` is
        the bridge's raw ``micros64()`` — the pure crystal, the only honest
        x-axis for a clock fit, since the wall clock is the measurand and it
        STEPS. ``jetson_wall_us`` is the anchor actually applied, so a consumer
        derives the measured offset itself (``jetson_wall_us - t_local_us``)
        rather than trusting a firmware subtraction, and can re-derive
        ``freq_ppb`` from consecutive samples. ``anchor_seq`` is what makes a
        LOST frame visible: this is one-shot-per-anchor on a lossy transport, so
        without it a dropped sample would silently widen an interval and corrupt
        a rate fit while looking like clean data.

        ``flags`` is rendered BEFORE the values it qualifies, and ``freq_ppb`` is
        rendered as ``n/a`` when FREQ_VALID is clear. That is deliberate: the
        wire carries 0 in that case, and a bare ``0`` reads as "no frequency
        error" — the exact opposite of "no measurement". Closing that misread at
        the render site is cheaper than trusting every future consumer to check
        a bit.

        An FW 10 board never sends 0x8F, so on the pre-flash bridge this drains
        nothing and the topic records EMPTY — the visible absence the record
        list's add-never-trim rule is built around, not an error.
        """
        with self._lock:
            batch = self._clock_diag_queue
            self._clock_diag_queue = []
        for cd in batch:
            flags = int(cd.flags)
            stepped = bool(flags & int(p.ClockDiagFlags.STEPPED))
            first = bool(flags & int(p.ClockDiagFlags.FIRST_ANCHOR))
            freq_valid = bool(flags & int(p.ClockDiagFlags.FREQ_VALID))
            msg = DiagnosticStatus()
            msg.name = 'teensy/clock_diag'
            msg.hardware_id = 'can_bridge_teensy'
            # A STEP outside the first anchor is the one state worth flagging: it
            # means the measured offset moved further in one interval than any
            # crystal can explain, i.e. a link gap or a host clock jump. The first
            # anchor of a session steps by construction and is not a problem.
            msg.level = (DiagnosticStatus.WARN
                         if (stepped and not first) else DiagnosticStatus.OK)
            msg.message = (
                f'seq={int(cd.anchor_seq)} rtt={int(cd.rtt_us)}us '
                f'err={int(cd.err_us)}us '
                f'freq={int(cd.freq_ppb) if freq_valid else "n/a"}ppb')
            msg.values = [
                # Read these first — they qualify everything below.
                KeyValue(key='stepped', value=str(int(stepped))),
                KeyValue(key='first_anchor', value=str(int(first))),
                KeyValue(key='freq_valid', value=str(int(freq_valid))),
                KeyValue(key='anchor_seq', value=str(int(cd.anchor_seq))),
                KeyValue(key='t_local_us', value=str(int(cd.t_local_us))),
                KeyValue(key='jetson_wall_us', value=str(int(cd.jetson_wall_us))),
                KeyValue(key='dt_local_us', value=str(int(cd.dt_local_us))),
                KeyValue(key='rtt_us', value=str(int(cd.rtt_us))),
                KeyValue(key='err_us', value=str(int(cd.err_us))),
                KeyValue(key='freq_ppb',
                         value=str(int(cd.freq_ppb)) if freq_valid else 'n/a'),
                KeyValue(key='interp_ticks', value=str(int(cd.interp_ticks))),
                KeyValue(key='recover_slew_ticks',
                         value=str(int(cd.recover_slew_ticks))),
                KeyValue(key='extrap_ticks', value=str(int(cd.extrap_ticks))),
            ]
            self.clock_diag_pub.publish(msg)

    def _publish_cache_diag(self):
        """Drain queued CACHE_DIAG windows → /cache_diag (DiagnosticStatus).

        One message per 1 s window, each carrying the can-bridge's per-axis
        ENCODER-CACHE AGE floor and peak (reduced on-chip from a sample per
        100 Hz telemetry tick) plus the CAN RX-ring occupancy and decode-discard
        counters that have existed on the Teensy since 2026-06-04 / 2026-07-05
        and were never uplinked.

        WHAT IT DECIDES. S1 (2026-08-12) localized the uptime command-latency
        drift to the Teensy and exonerated everything measurable around it —
        RTT flat at 1-3 ms, zero interp deadline misses, flat heap, flat CAN
        throughput, ODrives and the Jetson-side link cleared. Two candidates
        survived: the encoder cache the ``leg_interp`` lead clamp measures
        ``fb`` against is going stale with uptime, or the leg genuinely trails.
        ``/robot_state`` and ``/leg_cmd_executed`` both read that same cache, so
        under a stale cache they move together and look exactly like real lag.
        ``age_min_us`` breaks the tie, because it is a FLOOR: jitter, sampling
        luck and a late tick can raise a maximum but none of them can raise a
        minimum. A floor that grows with uptime confirms the stale cache; a
        floor that stays at the broadcast period while the lag grows refutes it.

        ``enc_frames_*`` then splits the confirming case in two. The S1 bag
        forensics found the per-axis cache VALUE stalling for 30-500 ms in a fat
        tail (9-18 % of refresh intervals > 30 ms on an aged bridge against 4.3 %
        fresh) while every AGGREGATE CAN RX counter stayed flat — which is not a
        contradiction, because an aggregate cannot see one axis of seven go
        quiet. Differenced across a stall window, a counter that kept ADVANCING
        means the frames arrived and the decode ran, so the frozen value came in
        over the wire; a counter that PAUSED means nothing arrived for that axis.
        Different faults, different owners, and no other field separates them.

        ``seen_mask`` is rendered FIRST and the ages are qualified by it. An
        axis that has never been cached (the single-leg bench rig, a dark hand
        ODrive) reports the u32 saturation rail, which is honest but reads
        identically to a catastrophically stale cache — and it must not raise
        the level, or a bench session would WARN continuously and teach the
        operator to ignore the row.

        An FW <= 11 board never sends 0x91, so on the pre-flash bridge this
        drains nothing and the topic records EMPTY — the visible absence the
        record list's add-never-trim rule is built around, not an error.
        """
        with self._lock:
            batch = self._cache_diag_queue
            self._cache_diag_queue = []
        for cd in batch:
            seen = int(cd.seen_mask)
            ages_min = [int(v) for v in cd.age_min_us]
            ages_max = [int(v) for v in cd.age_max_us]
            # Only axes that have ever been cached can be judged. An unseen axis
            # is absent, not stale.
            seen_idx = [i for i in range(len(ages_min)) if seen & (1 << i)]
            worst_floor = max((ages_min[i] for i in seen_idx), default=0)
            # Feed the alarmed latency monitor (the LOUD half of the 2026-07-24
            # contract). Deliberately the seen_mask-qualified floor, not the raw
            # one: an axis that has never been cached rides the u32 saturation
            # rail, and alarming on a dark hand ODrive at a single-leg bench rig
            # is how an alarm teaches the operator to ignore it. Last window in
            # the batch wins — this is a live state, not a tally.
            self._lm_cache_floor_us = worst_floor
            self._lm_cache_t = time.monotonic()
            msg = DiagnosticStatus()
            msg.name = 'teensy/cache_diag'
            msg.hardware_id = 'can_bridge_teensy'
            msg.level = (DiagnosticStatus.WARN
                         if worst_floor >= CACHE_AGE_FLOOR_WARN_US
                         else DiagnosticStatus.OK)
            msg.message = (
                f'seq={int(cd.seq)} uptime={int(cd.t_local_us) // 1000}ms '
                f'worst_age_floor={worst_floor}us '
                f'samples={int(cd.samples)}/{int(cd.window_us)}us')
            values = [
                # Read this first — it qualifies every age below.
                KeyValue(key='seen_mask', value=str(seen)),
                KeyValue(key='seq', value=str(int(cd.seq))),
                KeyValue(key='t_local_us', value=str(int(cd.t_local_us))),
                KeyValue(key='window_us', value=str(int(cd.window_us))),
                KeyValue(key='samples', value=str(int(cd.samples))),
                # The single number an operator watches during a soak.
                KeyValue(key='worst_age_floor_us', value=str(worst_floor)),
            ]
            # Per-axis rows, 0-5 legs and 6 the hand. Rendered as 'n/a' for an
            # axis outside seen_mask: the wire carries the saturation rail
            # there, and a bare 4294967295 in a bag reads as a measured age.
            for i in range(len(ages_min)):
                ok = bool(seen & (1 << i))
                values.append(KeyValue(
                    key=f'age_min_us_{i}',
                    value=str(ages_min[i]) if ok else 'n/a'))
            for i in range(len(ages_max)):
                ok = bool(seen & (1 << i))
                values.append(KeyValue(
                    key=f'age_max_us_{i}',
                    value=str(ages_max[i]) if ok else 'n/a'))
            # Per-axis get_encoder_estimate frames decoded AND cached, CUMULATIVE
            # since the bridge booted. Rendered RAW and differenced by the
            # consumer, matching the can3_errors / bridge_tx_diag counters — the
            # node holds no previous sample, so a node-side delta would silently
            # widen across a dropped frame, which is the failure `seq` exists to
            # make visible rather than to paper over.
            #
            # The 'n/a' discipline above deliberately does NOT extend here: for an
            # age, the wire's saturation rail on an unseen axis is a MISSING
            # measurement; for a frame count, 0 is a measurement — that axis
            # received nothing — and it is the single most diagnostic value the
            # field can carry. Blanking it would erase the answer.
            for i in range(len(cd.enc_frames)):
                values.append(KeyValue(
                    key=f'enc_frames_{i}', value=str(int(cd.enc_frames[i]))))
            # Per-axis ODrive heartbeat frames decoded AND cached, same
            # cumulative-since-boot/raw/differenced-by-consumer contract as
            # enc_frames above (FW 23, 2026-09-15). Sits right beside it because
            # they answer the same question for two different streams: is THIS
            # axis's traffic of THIS kind still arriving. 0 from a pre-FW-23
            # firmware (field unset there).
            for i in range(len(cd.hb_frames)):
                values.append(KeyValue(
                    key=f'hb_frames_{i}', value=str(int(cd.hb_frames[i]))))
            values.extend([
                KeyValue(key='rx_depth_hwm_jb',
                         value=str(int(cd.rx_depth_hwm_jb))),
                KeyValue(key='rx_depth_hwm_bb',
                         value=str(int(cd.rx_depth_hwm_bb))),
                KeyValue(key='rx_depth_hwm_cone',
                         value=str(int(cd.rx_depth_hwm_cone))),
                KeyValue(key='rx_cap_hits_jb',
                         value=str(int(cd.rx_cap_hits_jb))),
                KeyValue(key='rx_cap_hits_bb',
                         value=str(int(cd.rx_cap_hits_bb))),
                KeyValue(key='rx_cap_hits_cone',
                         value=str(int(cd.rx_cap_hits_cone))),
                KeyValue(key='decode_short', value=str(int(cd.decode_short))),
                KeyValue(key='decode_bad_axis',
                         value=str(int(cd.decode_bad_axis))),
            ])
            msg.values = values
            self.cache_diag_pub.publish(msg)

    def _publish_ring_diag(self):
        """Drain queued RING_DIAG windows → /ring_diag (DiagnosticStatus).

        One message per 1 s window, each carrying the can-bridge's CAN RX-ring
        TRUE occupancy beside the ``_available`` count the rest of the firmware
        believes, the hardware FIFO overflow/warning counts, and two independent
        jugglebot-bus cross-checks (delivery lag off the FlexCAN hardware capture
        timestamp, and the hand-sensor SDO round-trip floor).

        WHAT IT DECIDES. S2 (2026-08-13) killed the encoder-cache AGE hypothesis
        — the cache read FRESHER at 28 h than at 1.3 h — leaving the observed
        mechanism as ~100-150 ms bit-identical per-axis telemetry freezes that the
        freshness-blind lead clamp amplifies into commanded stops. The surviving
        candidate cause is a concurrency defect in the vendored FlexCAN_T4:
        ``events()`` pops the RX ring BEFORE its ``NVIC_DISABLE_IRQ`` guard, so
        the CAN ISR's ``_available++`` races the unguarded task-side
        ``_available--`` one-directionally (the ISR preempts the task, never the
        reverse). Increments get swallowed, ``_available`` monotonically
        under-counts, and the bridge's drain loop stops with a residue still in
        the ring — after which every frame it delivers is that many frames old,
        ratcheting with uptime and capping at the 256-slot ring depth
        (~114-135 ms at jugglebot-bus rates).

        WHY A NEW TOPIC RATHER THAN A FIELD ON /cache_diag. ``getRXQueueCount()``
        returns ``_available``, so ``rx_depth_hwm`` and ``rx_cap_hits`` — the
        ring fields /cache_diag already publishes — are computed from the very
        number the race corrupts. They are blind to this failure by construction
        and would read perfectly healthy through a fully-leaked ring.

        THE HEADLINE ROW is ``leak_jb`` = ``true_depth_jb - avail_reported_jb``,
        rendered first. It is sampled immediately after the drain loop, where
        ``_available`` is 0 by definition (that is why the loop exited), so the
        residual true depth IS the leak rather than an inference from it.
        ``leak_hwm_jb`` is the same quantity maximised over every 1 kHz service
        tick since boot, so the verdict does not rest on the 1 Hz sample landing
        luckily.

        LEVEL. WARN when the leak exceeds ``RING_LEAK_WARN_FRAMES`` on any bus, or
        when any hardware FIFO overflow has been recorded. The overflow term is
        not redundant with the leak: a leaked frame is merely LATE, an overflowed
        one is GONE, and the second is both worse and — until FW 13's vendored
        patch counted it — completely invisible.

        ``flags`` is read BEFORE the lag fields, and the lag is rendered ``n/a``
        while unseeded: an unseeded 0 means no reference exists, not zero lag.
        Likewise ``sdo_rtt_count == 0`` blanks the three RTT rows rather than
        publishing a 0 µs round trip that never happened.

        THE LAG INTEGRAL IS NORMALISED HERE (S3 residual (a), closed
        2026-08-15). ``lag_now_us`` is published RAW and unchanged, but the row
        to read is ``lag_now_corrected_us``: the raw integral also accumulates
        the FlexCAN capture clock's drift against ``micros64()``, measured at
        **~237 ppm quiet and ~582 ppm streaming** — LOAD-dependent, while the
        fold rate that scales it is not — which is why it exceeded the 135 ms
        one-lap physical cap on a plant whose leak was identically 0. The caveat
        this replaces — "the trend is the measurement, the absolute is not" —
        now reads: **the trend AFTER the clock-ratio correction is the
        measurement; the RAW integral drifts at the measured 230-670 ppm and its
        absolute value is not a delivery lag.** ``LagClockNormalizer`` carries
        the derivation, including why subtracting the measured per-window
        divergence would be a tautology, why the rate is calibrated on leak-free
        windows, and why that calibration has to be TRAILING rather than pooled.

        An FW <= 12 board never sends 0x92, so on the pre-flash bridge this drains
        nothing and the topic records EMPTY — the visible absence the record
        list's add-never-trim rule is built around, not an error.
        """
        with self._lock:
            batch = self._ring_diag_queue
            self._ring_diag_queue = []
        for rd in batch:
            # Signed, and clamped at 0 for display only where a negative reading
            # is meaningless: the leak cannot be negative in the mechanism, and a
            # -1 here is the documented +/-1 probe race (see Circular_Buffer::probe)
            # rather than a measurement. Clamping keeps a race artefact from
            # rendering as a number an operator would try to explain.
            leaks = {}
            for bus in ('jb', 'bb', 'cone'):
                depth = int(getattr(rd, f'true_depth_{bus}'))
                avail = int(getattr(rd, f'avail_reported_{bus}'))
                leaks[bus] = max(0, depth - avail)
            leak_hwms = {bus: int(getattr(rd, f'leak_hwm_{bus}'))
                         for bus in ('jb', 'bb', 'cone')}
            overflows = {bus: int(getattr(rd, f'fifo_overflows_{bus}'))
                         for bus in ('jb', 'bb', 'cone')}
            flags = int(rd.flags)
            lag_seeded = bool(flags & int(p.RingDiagFlags.LAG_SEEDED))
            reseeded = bool(flags & int(p.RingDiagFlags.LAG_RESEED_IN_WINDOW))
            rtt_n = int(rd.sdo_rtt_count)

            worst_leak = max(max(leaks.values()), max(leak_hwms.values()))
            any_overflow = any(v > 0 for v in overflows.values())

            # ── SINCE-BOOT vs THIS WINDOW ────────────────────────────────
            # leak_hwm_* is a maximum since BOOT — can_buses_ring_probe never
            # resets it. That is right for a diagnostics LEVEL (a verdict may be
            # cumulative) and wrong for everything below, both of which have to
            # be live: an alarm keyed on a since-boot maximum latches for the
            # rest of the session, and a calibration gate keyed on one goes dark
            # for the rest of the session. So the high-water is used only where
            # it ADVANCES this window, which is an event, and the spot leak
            # carries the level test.
            hwm_prev = self._ring_leak_hwm_prev
            hwm_fresh = {bus: (hwm_prev is not None
                               and leak_hwms[bus] > hwm_prev[bus])
                         for bus in ('jb', 'bb', 'cone')}
            # No baseline on the first window after node start: an advance
            # cannot be observed, so none is claimed. A plant that is STILL
            # leaking shows it in the spot leak within a window or two (S3 read
            # 247 on the spot pair), and a plant that leaked before this node
            # existed is history, not a live alarm.
            self._ring_leak_hwm_prev = dict(leak_hwms)

            # Feed the alarmed latency monitor. LIVE, not cumulative: the spot
            # leak, plus the high-water only in the window it advances in (the
            # spot pair is one sample out of ~1000 service-tick probes, so a
            # short excursion can hide between two 1 Hz reads — but only in the
            # window it actually happened in). The LEAK only — the summary token
            # set has no name for a FIFO overflow, and inventing one here would
            # report a lost frame under a label that means a late one;
            # /ring_diag's own level still WARNs on the overflow.
            spot_leak = max(leaks.values())
            self._lm_ring_leak = (max(spot_leak, max(leak_hwms.values()))
                                  if any(hwm_fresh.values()) else spot_leak)
            self._lm_ring_t = time.monotonic()

            # Normalise the delivery-lag integral (S3 residual (a)). The
            # calibration gate is the JUGGLEBOT bus only — that is the bus the
            # arrival clock folds — and it reuses RING_LEAK_WARN_FRAMES so
            # "clean enough to calibrate on" and "clean enough not to WARN" are
            # one definition rather than two that can drift apart. The
            # high-water term is the FRESH-ADVANCE form for the reason above: a
            # single historical excursion must not bar calibration for the rest
            # of the boot, or the instrument goes dark exactly at the uptime it
            # is wanted at. A fresh advance within the threshold still bars the
            # window — a 2-frame stranding that persists is ~1 ms in a 1 s
            # window, four times the artefact being estimated — and costing an
            # occasional window is the cheap side of that trade. A jugglebot
            # FIFO overflow is deliberately NOT part of the gate: a frame lost
            # inside the peripheral is never folded, so the unwrap simply spans
            # it and the capture-vs-decode divergence is unbiased; a loss long
            # enough to threaten the 16-bit wrap forces a reseed, which the
            # normaliser already segments at.
            ring_clean = (leaks['jb'] <= RING_LEAK_WARN_FRAMES
                          and not hwm_fresh['jb'])
            lagc = self._lag_norm.update(
                seeded=lag_seeded, reseed_in_window=reseeded,
                seq=int(rd.seq), t_local_us=int(rd.t_local_us),
                window_us=int(rd.window_us), cap_span_us=int(rd.cap_span_us),
                lag_now_us=int(rd.lag_now_us), lag_frames=int(rd.lag_frames),
                ring_clean=ring_clean)
            lag_corr = ('n/a' if lagc['corrected_us'] is None
                        else str(int(round(lagc['corrected_us']))))

            msg = DiagnosticStatus()
            msg.name = 'teensy/ring_diag'
            msg.hardware_id = 'can_bridge_teensy'
            msg.level = (DiagnosticStatus.WARN
                         if (worst_leak > RING_LEAK_WARN_FRAMES or any_overflow)
                         else DiagnosticStatus.OK)
            msg.message = (
                f'seq={int(rd.seq)} uptime={int(rd.t_local_us) // 1000}ms '
                f'leak_jb={leaks["jb"]} leak_hwm_jb={leak_hwms["jb"]} '
                f'lag_now={int(rd.lag_now_us) if lag_seeded else "n/a"}us '
                f'lag_corr={lag_corr}us '
                f'probes={int(rd.probe_ticks)}/{int(rd.window_us)}us')
            values = [
                # THE CONVICTION ROW, first: everything else is corroboration.
                KeyValue(key='leak_jb', value=str(leaks['jb'])),
                KeyValue(key='leak_hwm_jb', value=str(leak_hwms['jb'])),
                KeyValue(key='true_depth_jb', value=str(int(rd.true_depth_jb))),
                KeyValue(key='avail_reported_jb',
                         value=str(int(rd.avail_reported_jb))),
                KeyValue(key='true_depth_hwm_jb',
                         value=str(int(rd.true_depth_hwm_jb))),
                KeyValue(key='seq', value=str(int(rd.seq))),
                KeyValue(key='t_local_us', value=str(int(rd.t_local_us))),
                KeyValue(key='window_us', value=str(int(rd.window_us))),
                KeyValue(key='probe_ticks', value=str(int(rd.probe_ticks))),
                KeyValue(key='flags', value=str(flags)),
            ]
            for bus in ('bb', 'cone'):
                values.extend([
                    KeyValue(key=f'leak_{bus}', value=str(leaks[bus])),
                    KeyValue(key=f'leak_hwm_{bus}', value=str(leak_hwms[bus])),
                    KeyValue(key=f'true_depth_{bus}',
                             value=str(int(getattr(rd, f'true_depth_{bus}')))),
                    KeyValue(key=f'avail_reported_{bus}',
                             value=str(int(getattr(rd, f'avail_reported_{bus}')))),
                    KeyValue(key=f'true_depth_hwm_{bus}',
                             value=str(int(getattr(rd, f'true_depth_hwm_{bus}')))),
                ])
            # Hardware-FIFO counters: cumulative since boot, rendered RAW and
            # differenced by the consumer (the can3_errors / bridge_tx_diag
            # idiom). These are ISR-counted and therefore exact, unlike every
            # `_available`-derived number this frame exists to distrust.
            for bus in ('jb', 'bb', 'cone'):
                values.extend([
                    KeyValue(key=f'fifo_overflows_{bus}',
                             value=str(overflows[bus])),
                    KeyValue(key=f'fifo_warns_{bus}',
                             value=str(int(getattr(rd, f'fifo_warns_{bus}')))),
                ])
            # Delivery lag, jugglebot bus. 'n/a' while unseeded: the wire carries
            # 0 there, and a bare 0 reads as a healthy measured lag rather than as
            # the absence of a reference to measure against.
            values.extend([
                KeyValue(key='lag_seeded', value=str(int(lag_seeded))),
                KeyValue(key='lag_now_us',
                         value=str(int(rd.lag_now_us)) if lag_seeded else 'n/a'),
                KeyValue(key='lag_hwm_us',
                         value=str(int(rd.lag_hwm_us)) if lag_seeded else 'n/a'),
                KeyValue(key='lag_frames', value=str(int(rd.lag_frames))),
                KeyValue(key='cap_span_us', value=str(int(rd.cap_span_us))),
                KeyValue(key='lag_reseeds', value=str(int(rd.lag_reseeds))),
                # ── The normalised lag (S3 residual (a)) ──
                # THIS is the row to trend, not lag_now_us above. 'n/a' whenever
                # the correction cannot be made honestly: unseeded (no
                # reference on the wire) or uncalibrated (fewer than
                # _LAG_CAL_MIN_WINDOWS leak-free windows seen), never a 0 that
                # would read as a measured zero lag — the same discipline the
                # unseeded lag rows above follow.
                #
                # IT IS THE GROWTH CHANNEL, not an absolute lag: the value is
                # accumulated since the segment base, and the firmware reseeds
                # routinely mid-session, so a delay line that SATURATED before
                # this segment began reads ~0 here. `leak_jb` is the
                # absolute-occupancy channel; read them together.
                KeyValue(key='lag_now_corrected_us', value=lag_corr),
                # Which of those cases produced the value: 'ok' (accumulating),
                # 'segment_start' (this window restarted the series — a reseed
                # or a dropped uplink frame, so the 0 is a definition not a
                # measurement), 'uncalibrated', 'unseeded'.
                KeyValue(key='lag_corr_state', value=lagc['state']),
                # The calibration itself, published so the correction is
                # auditable from the bag alone rather than only reproducible
                # from the code — and because the rate is TRAILING, its value
                # over time is the record of the load state the plant was in.
                # us/frame is the internal unit; ppm is the same estimate in the
                # forensics' units. Both move together across a load change (the
                # fold rate is load-invariant), so neither is "the
                # load-independent one" — see LagClockNormalizer.
                KeyValue(key='lag_corr_rate_us_per_frame',
                         value=('n/a' if lagc['rate_us_per_frame'] is None
                                else f"{lagc['rate_us_per_frame']:.4f}")),
                KeyValue(key='lag_corr_rate_ppm',
                         value=('n/a' if lagc['rate_ppm'] is None
                                else f"{lagc['rate_ppm']:.1f}")),
                # Windows currently BACKING the rate. It saturates at
                # _LAG_CAL_TRAIL_WINDOWS by design (the estimator is trailing,
                # not pooled), so a value below that on a long-running session
                # means clean windows are scarce — itself diagnostic.
                KeyValue(key='lag_corr_windows',
                         value=str(int(lagc['cal_windows']))),
                # The correction's two denominators: frames folded and decode
                # time elapsed since the segment base. They are how a reader
                # tells a long clean segment from a freshly restarted one. (The
                # correction is accumulated per window at each window's own
                # rate, so these reproduce it only when the rate held steady.)
                KeyValue(key='lag_corr_frames',
                         value=str(int(lagc['segment_frames']))),
                KeyValue(key='lag_corr_segment_us',
                         value=str(int(lagc['segment_us']))),
                # A reseed moves the lag series' zero, so this window is not
                # comparable with the previous one. Surfaced per-window because
                # the cumulative counter alone cannot say WHICH sample to segment.
                KeyValue(key='lag_reseed_in_window', value=str(int(reseeded))),
            ])
            # SDO round trip. Count first, and it blanks the rest: 0 means no
            # round trip closed (poller off, parked, or every request timed out),
            # and a 0 us round trip is not a thing that can happen.
            values.append(KeyValue(key='sdo_rtt_count', value=str(rtt_n)))
            for key in ('sdo_rtt_min_us', 'sdo_rtt_max_us', 'sdo_rtt_last_us'):
                values.append(KeyValue(
                    key=key,
                    value=str(int(getattr(rd, key))) if rtt_n else 'n/a'))
            msg.values = values
            self.ring_diag_pub.publish(msg)

    # ═══════════════════════════════════════════════════════════
    # Read-side publishers (mirror can_node field-by-field)
    # ═══════════════════════════════════════════════════════════

    def _build_motor_states(self, telem: Telemetry,
                            diag: dict[int, Diagnostic]) -> list:
        """Build a NUM_AXES list of MotorStateSingle from telemetry + diagnostics.

        pos/vel come from the 100 Hz Telemetry frame; per-axis state, errors,
        currents, temps, and bus voltage/current come from the on-change
        Diagnostic frame for that axis. Fields the can-bridge link does not
        carry (procedure_result, trajectory_done) are left at their
        MotorStateSingle defaults — documented in the handoff. Mirrors the
        construction can_node feeds into RobotState.motor_states.
        """
        states = []
        for axis in range(_NUM_AXES):
            s = MotorStateSingle()
            # pos/vel are already in Jugglebot convention (positive = extension)
            # — the Teensy sign-corrects from ODrive convention before sending.
            s.pos_estimate = float(telem.pos_rev[axis])
            s.vel_estimate = float(telem.vel_rps[axis])
            d = diag.get(axis)
            if d is not None:
                s.current_state = int(d.axis_state)
                s.active_errors = int(d.active_errors)
                s.disarm_reason = int(d.disarm_reason)
                s.iq_setpoint = float(d.iq_setpoint)
                s.iq_measured = float(d.iq_measured)
                s.fet_temp = float(d.temp_fet)
                s.motor_temp = float(d.temp_motor)
                s.bus_voltage = float(d.bus_voltage)
                s.bus_current = float(d.bus_current)
            states.append(s)
        return states

    def _build_bb_motor_states(self, diag: dict[int, Diagnostic],
                               diag_mono: dict[int, float],
                               bb_est: BbAxisEstimates | None,
                               bb_est_mono: float,
                               now_mono: float) -> list:
        """Build the trailing BB entries for robot_state ([7]=pitch, [8]=hand), or [].

        Restores the can_node-era 9-axis motor_states layout the GUI indexes
        positionally (charts stores 7/8, BB fault dots). pos/vel come from the
        latest BB_AXIS_ESTIMATES sample (100 Hz, same cadence as this publish);
        everything else — state, errors, Iq, temps, bus V/I — from the 1 Hz BB
        DIAGNOSTIC stash (axis_ids 7/8).

        All-or-nothing, honest-silence gating (the leg_setpoint_echo
        philosophy: silence, never a stale flatline or a phantom zero):
          * BOTH axes must pass, else neither is appended — a lone surviving
            hand entry would land at index 7 and be read as the pitch motor
            (positional integrity beats partial data).
          * heartbeat_seen (flags bit1) must be set — a dark/absent BB axis
            still produces zero-filled diag frames; without this gate they
            would surface as a live all-zero motor.
          * heartbeat_stale (flags bit0) must be clear — a mid-session BB
            death freezes the last values; stale entries must vanish, not
            flatline. An ODrive with an ACTIVE error still heartbeats, so
            real faults remain visible (GUI dots) rather than gated away.
          * both the diag stash and the estimate sample must be recent
            (_BB_DIAG_FRESH_S / _BB_EST_FRESH_S) — a frozen stash from a dead
            uplink slot or a previous link session must not keep BB alive.
        """
        if bb_est is None or (now_mono - bb_est_mono) > _BB_EST_FRESH_S:
            return []
        states = []
        for axis in (_BB_PITCH_AXIS, _BB_HAND_AXIS):
            d = diag.get(axis)
            if d is None or (now_mono - diag_mono.get(axis, 0.0)) > _BB_DIAG_FRESH_S:
                return []
            flags = int(d.flags)
            if not (flags & _DIAG_FLAG_HB_SEEN) or (flags & _DIAG_FLAG_HB_STALE):
                return []
            s = MotorStateSingle()
            if axis == _BB_PITCH_AXIS:
                s.pos_estimate = float(bb_est.pitch_pos_rev)
                s.vel_estimate = float(bb_est.pitch_vel_rps)
            else:
                s.pos_estimate = float(bb_est.hand_pos_rev)
                s.vel_estimate = float(bb_est.hand_vel_rps)
            s.current_state = int(d.axis_state)
            s.active_errors = int(d.active_errors)
            s.disarm_reason = int(d.disarm_reason)
            s.iq_setpoint = float(d.iq_setpoint)
            s.iq_measured = float(d.iq_measured)
            s.fet_temp = float(d.temp_fet)
            s.motor_temp = float(d.temp_motor)
            s.bus_voltage = float(d.bus_voltage)
            s.bus_current = float(d.bus_current)
            states.append(s)
        return states

    def _publish_leg_setpoint_echo(self):
        """Echo the last ACCEPTED leg setpoint u0 (6 floats, motor revs) for the GUI.

        Rides the 100 Hz robot_state timer (executor thread) — the setpoint
        thread only stashes (see _process_setpoint); it NEVER publishes. Two
        gates keep the topic honest:
          * freshness — no accepted frame within _SETPOINT_ECHO_STALE_S ⇒
            publish nothing, so downstream sees silence (chart gap), not a
            stale flatline;
          * dedup — each accepted frame (seq) is published at most once, so
            the topic carries the real ~40 Hz stream, not 100 Hz repeats.
        """
        try:
            with self._lock:
                u0 = self._last_accepted_u0
                mono = self._last_accepted_u0_mono
                seq = self._last_accepted_u0_seq
            if u0 is None or seq == self._echo_last_pub_seq:
                return  # nothing accepted yet / this frame already echoed
            if (time.monotonic() - mono) > _SETPOINT_ECHO_STALE_S:
                return  # stream stopped — silence, never a stale flatline
            msg = Float64MultiArray()
            msg.data = [float(v) for v in u0]
            self.leg_setpoint_echo_pub.publish(msg)
            self._echo_last_pub_seq = seq
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Setpoint echo publish error: {e}",
                                    throttle_duration_sec=5.0)

    # Fields this node assigns on RobotState that a STALE jugglebot_interfaces
    # build will not have. Keep in step with _publish_robot_state's assignments.
    _ROBOT_STATE_REQUIRED_FIELDS = ('platform_fw_version', 'platform_fw_version_read',
                                    'bridge_stamp', 'bridge_stamp_valid')

    def _warn_if_robot_state_msg_is_stale(self):
        """Name a half-rebuilt tree AT LAUNCH, once, instead of at BOOT timeout.

        A stale ``jugglebot_interfaces`` build is the row-B deployment skip, and it
        is NOT self-announcing on this node the way it is on ``trajectory_node``.
        The difference is a ``try/except``: ``trajectory_node._publish_status`` has
        no handler, so rclpy re-raises out of ``spin()`` and the process EXITS ~200
        ms after launch (e36d60d) — impossible to miss. ``_publish_robot_state``
        catches its own exceptions (it must: it also drives the setpoint echo, and
        a 100 Hz publisher that dies on one bad frame would take the leg-command
        observability path down with it). So the same stale build here degrades to
        ONE throttled ERROR per 5 s while ``/robot_state`` silently stops at 100 Hz
        — and the orchestrator, which waits on ``robot_state``, then reports
        "Check power and CAN connections", routing the operator to the CAN bus for
        a pure deployment fault.

        This check closes that gap without adding a refusal: it does not raise, it
        does not gate publishing, it runs once at construction. Same principle as
        the Platform FW_VERSION check this phase adds — a skipped deployment step
        must NAME ITSELF, not present as a hardware fault.
        """
        # hasattr on a constructed instance, deliberately: it is the one probe that
        # is correct for BOTH a real rosidl message (a missing field is absent from
        # __slots__, so hasattr is False) and the dataclass stand-in in
        # tests/ros/conftest.py. Introspecting the class (__slots__ /
        # get_fields_and_field_types) is correct for only one of the two.
        try:
            probe = RobotState()
            missing = [f for f in self._ROBOT_STATE_REQUIRED_FIELDS
                       if not hasattr(probe, f)]
        except Exception as e:  # noqa: BLE001 — a probe must never block construction
            self.get_logger().warning(
                f'could not introspect RobotState for a staleness check: {e}')
            return
        if not missing:
            return
        self.get_logger().error(
            'INTERFACES_STALE: the installed jugglebot_interfaces RobotState is '
            f'missing {missing} — robot_state will STOP PUBLISHING (one throttled '
            '"Robot state publish error" per 5 s) and the orchestrator will stall '
            'in BOOT reporting a power/CAN fault that does not exist. This is a '
            'HALF-REBUILT TREE, not a hardware fault. Fix: colcon build '
            '--packages-select jugglebot_interfaces jugglebot && source '
            'install/setup.bash, then relaunch.')

    def _bridge_stamp_us(self, telem, hb):
        """Bridge wall-clock us of ``telem``'s tick for ``bridge_stamp``, or None (BUG-134).

        ``telem.t_teensy_us`` is the tick that produced the sample being
        published, gated by ``bridge_stamp_or_none`` (TIME_SYNCED from the latest
        heartbeat, within 1 s of the Jetson clock). The caller assigns the
        fields itself (``msg.bridge_stamp`` / ``msg.bridge_stamp_valid``) so the
        INTERFACES_STALE drift guard sees the assignment. Never raises.
        """
        try:
            synced = hb is not None and bool(int(hb.flags) & _T2J_FLAG_TIME_SYNCED)
            return bridge_stamp_or_none(telem.t_teensy_us, synced,
                                        time.time_ns() // 1000)
        except Exception:  # noqa: BLE001 -- a stamp must never stop the publish
            return None

    def _publish_robot_state(self):
        """Publish robot_state, mirroring can_node._publish_robot_state.

        Suppressed until the first Telemetry frame arrives so the topic never
        carries a misleading all-zero / all-IDLE snapshot before the link is up.

        Also drives the leg_setpoint_echo publish off this same 100 Hz timer
        (see _publish_leg_setpoint_echo) — deliberately BEFORE the telemetry
        suppression gate, since the echo has its own freshness gate.
        """
        try:
            # Echo first (before the telemetry gate below): the echo has its
            # own freshness gate and must publish even while robot_state is
            # suppressed pre-telemetry.  Inside this try as containment —
            # _publish_leg_setpoint_echo catches its own exceptions, but a
            # pathological escape (e.g. the attribute itself broken) must not
            # take robot_state publishing down with it.
            self._publish_leg_setpoint_echo()
            with self._lock:
                telem = self._latest_telemetry
                telem_gen = self._telemetry_gen
                hb = self._latest_heartbeat
                diag = dict(self._latest_diag)
                diag_mono = dict(self._latest_diag_mono)
                bb_est = self._latest_bb_est
                bb_est_mono = self._latest_bb_est_mono
                cold = self._cold_start_state            # immutable namedtuple
                fw_version = self._platform_fw_version   # int | None
                search_session = self._encoder_search_done_session
                fw_validated = self._firmware_validated
                fw_mismatch = self._firmware_mismatch_error
            if telem is None:
                return  # No real data yet — don't publish a phantom snapshot.

            # ── Honesty gate: never republish a latch that has not moved ──────
            # This 100 Hz timer and the ~100 Hz TELEMETRY arrival are
            # independent, so they beat: some periods carry two telemetry frames
            # and some carry none, and on the "none" periods the pre-gate code
            # re-serialised the SAME latch under a fresh header stamp. That
            # manufactured a duplicate sample which is indistinguishable, in a
            # bag, from the robot genuinely holding still — and it is why
            # measured "97 % identical consecutive samples" was an artefact of
            # this publisher rather than a property of the plant. Skipping the
            # duplicate makes the published series follow the TELEMETRY rate
            # instead of the timer, so the fabricated rows disappear. The mean
            # is BELOW 100 Hz: a period that carried two frames publishes only
            # the latest, and a tick lost to this callback group publishes
            # nothing (measured 80-93 Hz in Attempts, BUG-112; no consumer
            # depends on the rate).
            #
            # THE LINK-LOST CARVE-OUT IS NOT OPTIONAL. When the UDP link dies,
            # telemetry stops, so the generation freezes — and a gate on
            # freshness alone would then suppress /robot_state entirely, exactly
            # when has_fatal_can_error below is being raised BECAUSE the link
            # died. The orchestrator has no arrival-based watchdog on this topic
            # (its liveness input is the message CONTENT), so that would turn the
            # loudest failure the bridge can report into total silence — strictly
            # worse than the duplicate this gate exists to remove. While the link
            # is lost we therefore keep publishing at the full timer rate, which
            # is the pre-existing behaviour on precisely the path that needs it.
            #
            # Placed AFTER _publish_leg_setpoint_echo() above, deliberately: that
            # echo has its own freshness gate, feeds the GUI's quiescence
            # detector (which counts samples in a fixed window), and must keep
            # publishing even while robot_state is suppressed pre-telemetry.
            #
            # Non-telemetry inputs (diagnostics, heartbeat, BB, cold-start) can
            # change without a new telemetry frame; they are delayed by at most
            # one telemetry period (~10 ms) because telemetry arrives at 100 Hz
            # whenever the link is up — and when it is NOT up, the carve-out
            # above publishes them anyway.
            #
            # THE SUPPRESSION IS BOUNDED (50 consecutive skips ≈ 0.5 s): the
            # 10 ms claim above assumes telemetry flows whenever heartbeats do,
            # but the firmware emits them from SEPARATE tasks (task_telem vs
            # task_heartbeat). If task_telem wedges while heartbeats keep the
            # link "up", an unbounded gate would silence /robot_state — and the
            # orchestrator's fatal-fault inputs ride this topic's CONTENT, so
            # heartbeat-carried fault transitions would never arrive. Publishing
            # a (stale-telemetry) frame every 0.5 s keeps the dedup property for
            # the artifact this gate exists to remove while capping the fault
            # latency of the double-failure case.
            link_lost = bool(self._link_latch.link_lost)
            if (telem_gen == self._robot_state_pub_gen and not link_lost
                    and self._robot_state_consec_skips < _ROBOT_STATE_MAX_CONSEC_SKIPS):
                self._robot_state_stale_skips += 1
                self._robot_state_consec_skips += 1
                return
            self._robot_state_consec_skips = 0
            self._robot_state_pub_gen = telem_gen

            states = self._build_motor_states(telem, diag)
            # Append the BB axes ([7]=pitch, [8]=hand) when live — the GUI's
            # charts/fault-viz consume them positionally from robot_state
            # (can_node 9-axis parity). Gated to honest-silence when BB is
            # dark/stale (see _build_bb_motor_states); every leg/hand
            # computation below slices states[:_NUM_LEGS] or indexes 0..6,
            # so the trailing entries never feed the fatal-fault logic.
            # One monotonic read for every freshness test in this publish (the
            # BB honesty gate and C3's error-narration gate below), so the two
            # cannot disagree about how old the same cached diagnostic is.
            now_mono = time.monotonic()
            states += self._build_bb_motor_states(
                diag, diag_mono, bb_est, bb_est_mono, now_mono)

            msg = RobotState()
            msg.timestamp = self.get_clock().now().to_msg()
            # BUG-134: the bridge tick time of THIS `telem` (the local read under
            # the lock above, the same object that built `states`); `timestamp`
            # keeps its meaning.
            t_us = self._bridge_stamp_us(telem, hb)
            try:
                msg.bridge_stamp_valid = t_us is not None
                if t_us is not None:
                    msg.bridge_stamp.sec = t_us // 1_000_000
                    msg.bridge_stamp.nanosec = (t_us % 1_000_000) * 1000
            except AttributeError:
                # A stale jugglebot_interfaces build has no such slots. This
                # stamp is an analysis aid: never let it stop /robot_state
                # (INTERFACES_STALE already names the half-rebuilt tree).
                pass
            msg.motor_states = states

            # Typed fault flags. The Teensy owns the fault state machine, so the
            # headline determination is its single-valued HeartbeatT2J.fault_state.
            # But fault_state is single-valued, so a higher-priority fault (e.g.
            # CAN_BUS_DOWN) can MASK a concurrent ODrive fault — which would make
            # robot_state under-report a real per-leg fault for the same hardware
            # state. So we also OR in the
            # raw per-leg fatal conditions can_node uses (active error on any leg,
            # or disarm-while-CLOSED_LOOP — can_node._handle_error:416-421), keeping
            # the comparison faithful WITHOUT re-running the Teensy's stateful
            # soft-reset machine on the Jetson (which fault_state already reports).
            fault_state = int(hb.fault_state) if hb is not None else 0
            # After the three-bus remap (ADR-0013) the on-wire
            # bus1_health slot carries the Jugglebot CORE bus (CAN3: 6 legs + hand) --
            # the bus whose BUS_OFF is fatal for the legs. (bus2_health is now Ball
            # Butler; the cone bus health is not yet on the uplink -- TODO (cone-uplink work).)
            core_bus_health = int(hb.bus1_health) if hb is not None else 0
            legs = states[:_NUM_LEGS]  # the can-bridge owns legs 0-5 (hand = platform Teensy)
            any_leg_active_err = any(s.active_errors != 0 for s in legs)
            # CROSS-AXIS disarm-while-CLOSED_LOOP (fault-parity hardening; exact
            # parity with fault_logic.py:117 `any_disarmed and any_cl` + can_node):
            # ANY leg disarmed while ANY leg still holds CLOSED_LOOP is fatal. The
            # previous per-leg conjunction (the SAME leg disarmed AND CLOSED_LOOP)
            # essentially never fired — a disarmed ODrive leaves CLOSED_LOOP almost
            # immediately — so the common real event (one leg drops torque while the
            # others keep holding) was missed by exactly the OR-term that exists to
            # un-mask a fault while fault_state carries a higher-priority code.
            any_leg_disarmed = any(s.disarm_reason != 0 for s in legs)
            any_leg_in_cl = any(
                s.current_state == _AXIS_STATE_CLOSED_LOOP for s in legs)
            disarm_while_cl = any_leg_disarmed and any_leg_in_cl
            # A firmware-version MISMATCH is a fatal ODrive condition (can_node set
            # fatal_error=True → has_fatal_odrive_error=True, can_node:491/1080). It
            # is a latched OR-term recomputed each publish (sticky for the session).
            # NOTE (audit 2026-06-29 LOW, intentional): because the latch is sticky,
            # this stays True even after a CLEAR_ERRORS, where can_node's
            # has_fatal_odrive_error (= fatal_error) would drop to False. The
            # divergence is deliberate — a wrong-firmware ODrive IS a hard config
            # error that must stay fatal until the firmware is fixed + the bridge
            # restarted (the plan's "latched OR-term" instruction); both behaviours
            # still force-FAULT via the sticky error string in robot_state.error.
            fw_mismatch_present = fw_mismatch is not None
            msg.has_fatal_odrive_error = (
                fault_state == int(FaultState.ODRIVE_FATAL)
                or any_leg_active_err or disarm_while_cl
                or fw_mismatch_present)
            # Safety hardening: surface a dead Jetson↔Teensy UDP link as a fatal
            # CAN error. The orchestrator's ONLY health input is robot_state; without
            # this, a lost link leaves it consuming FROZEN motor states stamped with
            # fresh clock times + healthy flags indefinitely (can_node coupled 2 s
            # silence → fatal_can_error; that coupling drove the 2026-05-19 stow work
            # and was dropped in the port). The LinkLossLatch never arms before the
            # first heartbeat, so this OR is boot-safe. Read outside self._lock (the
            # latch is a separate object, updated by the 1 Hz _health_check).
            # link_lost was read at the honesty gate above — reused rather than
            # re-sampled, so the flag published here cannot disagree with the
            # flag that decided this message would be published at all.
            # A bus-off is fatal ONLY as the firmware's SUSTAINED episode (flags bit 28 or
            # a rise of busoff_episodes_sustained, FW 57, owner 2026-12-07): never from the
            # instantaneous bus1_health == BUS_OFF sample, which a 1.4 ms entry can set.
            busoff_sustained = self._busoff_sustained(hb, now_mono)
            msg.has_fatal_can_error = (
                fault_state == int(FaultState.CAN_BUS_DOWN)
                or busoff_sustained
                or link_lost)
            # Undervoltage: matches can_node, which sets undervoltage_error ONLY
            # from a BITWISE test on active_errors (can_node._handle_error:436);
            # disarm_reason==UV is used by can_node solely in its clear predicate,
            # never to ASSERT UV. active_errors/disarm are ODrive bitfields, so use
            # bitwise & (not ==), active_errors only.
            msg.has_undervoltage = any(
                s.active_errors & _ERR_DC_BUS_UNDER_VOLTAGE for s in legs)
            # firmware_validated (version handshake): latched by the GET_AXIS_VERSIONS
            # handshake (_version_check_poll → validate_group). False until the
            # bridge has pulled + validated the ODrive versions; un-gates the
            # orchestrator's is_homed skip (state_machine.py:228-235) when True.
            msg.firmware_validated = fw_validated

            # Human-readable error strings (logging/rosbag parity with can_node).
            errors = []
            # Firmware-version mismatch FIRST (can_node:1085-1086 order) — its
            # presence in robot_state.error force-FAULTs the orchestrator
            # (orchestrator_node.py:137-139), the parity stop for a wrong-firmware
            # ODrive. Recomputed each publish from the sticky latch.
            if fw_mismatch_present:
                errors.append(fw_mismatch)
            if msg.has_undervoltage:
                errors.append("Undervoltage detected. Was the E-stop hit?")
            if msg.has_fatal_odrive_error:
                errors.append(
                    f"Fatal ODrive issue (Teensy fault_state="
                    f"{_enum_name(FaultState, fault_state)}).")
                # F3/C3 — name the actual ODrive error(s) beside the coarse
                # fault_state string, so a bag or the GUI's error[0]-and-friends
                # readouts say WHICH axis and WHICH condition instead of leaving
                # every consumer to re-decode the raw bitfields.
                #
                # STRICTLY INSIDE THE FATAL BRANCH — non-negotiable.
                # orchestrator_node._tick force-FAULTs on ANY non-empty
                # robot_state.error[], so a decoded line appended for a
                # NON-fatal bit (a hand/BB axis error, a leg disarm with no leg
                # in CLOSED_LOOP) would manufacture a brand-new FAULT path out
                # of pure observability. The decode adds detail to a fault that
                # has already been declared; it never declares one.
                #
                # APPENDED, never prepended: state-minimap.js reads error[0] as
                # the headline, and that headline must stay the coarse cause.
                #
                # STALE AXES ARE OMITTED (_DIAG_NARRATE_FRESH_S). _latest_diag
                # is a never-evicting last-value cache, so on a link loss it
                # freezes — and has_fatal_can_error is raised BY that same link
                # loss, which means without this gate every published
                # robot_state would carry a decoded per-axis line describing a
                # bitfield frozen minutes ago, indistinguishable from a live
                # one. The coarse fault_state headline above still publishes;
                # only the detail that can no longer be corroborated drops out.
                for axis in sorted(diag):
                    if (now_mono - diag_mono.get(axis, 0.0)) > _DIAG_NARRATE_FRESH_S:
                        continue
                    d = diag[axis]
                    a_err, d_err = int(d.active_errors), int(d.disarm_reason)
                    if a_err == 0 and d_err == 0:
                        continue
                    errors.append(
                        f"ODrive {_axis_label(axis)}: "
                        f"{_decode_axis_errors(a_err, d_err)}")
            if msg.has_fatal_can_error:
                # Distinguish the UDP-link-loss cause (safety hardening) from a CAN3
                # bus fault, so an operator sees WHY robot_state went fatal.
                # Name the condition that fired and append the Jugglebot bus counters
                # (logging only: the same has_fatal_can_error decided above).
                # self._latest_can_errors is read without the lock: a reference
                # read is atomic and the frame object is replaced, never mutated.
                if link_lost:
                    errors.append("Teensy link lost (UDP) — telemetry is stale.")
                else:
                    _axis_no = int(hb.can_fault_leg) if hb is not None else 0xFF
                    errors.append(_can_log.fatal_can_text(
                        bus_off_sustained=busoff_sustained,
                        can_bus_down=fault_state == int(FaultState.CAN_BUS_DOWN),
                        axis_label=('leg unknown' if _axis_no == 0xFF
                                    else _axis_label(_axis_no)),
                        silent_ms=int(hb.can_fault_age_ms) if hb is not None else 0,
                        trip_count=int(hb.can_fault_count) if hb is not None else 0,
                        ce=self._latest_can_errors,
                        episode_open_ms=int(hb.busoff_episode_open_ms) if hb is not None else 0,
                        episode_max_ms=int(hb.busoff_episode_max_ms) if hb is not None else 0,
                        entries=int(hb.busoff_entries) if hb is not None else 0,
                        episodes_sustained=(int(hb.busoff_episodes_sustained)
                                            if hb is not None else 0)))
            msg.error = errors

            # Teensy-persisted cold-start state — sourced from the
            # Platform Teensy's RobotState via the relay STATE_READ (cached at boot
            # + on CAN3 reconnect; the publish path is non-blocking — it reads only
            # the cache, never a CAN3 round-trip). Replaces the hardcoded
            # conservative defaults of the earlier side-by-side bring-up.
            is_homed = bool(cold.is_homed)
            msg.is_homed = is_homed
            msg.levelling_complete = bool(cold.levelling_complete)
            # encoder_search_complete is DERIVED, not independently persisted —
            # exact can_node parity (can_node.py:549-550 sets it True whenever
            # is_homed; homing requires a prior search, so is_homed ⇒ search done)
            # plus the in-session bit set on a successful /encoder_search.
            msg.encoder_search_complete = is_homed or search_session
            tilt_x = float(cold.pose_offset_tiltX)
            tilt_y = float(cold.pose_offset_tiltY)
            msg.pose_offset_rad = [tilt_x, tilt_y]
            # Recompute the quat only when the tilt changes (memo — see __init__);
            # the publish-thread serialization makes the bare reads/writes safe.
            key = (tilt_x, tilt_y)
            if key != self._pose_quat_key:
                q = _tilt_to_quat(tilt_x, tilt_y)
                self._pose_quat_key = key
                self._pose_quat_xyzw = (q.x, q.y, q.z, q.w)
            qx, qy, qz, qw = self._pose_quat_xyzw
            msg.pose_offset_quat = Quaternion(x=qx, y=qy, z=qz, w=qw)

            # Platform-Teensy firmware identity, out of the SAME 0x6E0 frame as
            # is_homed / levelling / pose above — one frame, one message.
            # Assigned as PLAIN ATTRIBUTES (never setattr-with-default), the
            # gravity_correction_loaded precedent from e36d60d: a stale
            # jugglebot_interfaces build must FAIL, not be papered over.
            # BUT NOTE THE LIMIT, and do not repeat the claim this comment used to
            # make: unlike trajectory_node (whose timer has no handler, so rclpy
            # re-raises out of spin() and the process exits ~200 ms after launch),
            # this function catches its own exceptions below. A stale build here
            # therefore yields ONE throttled ERROR per 5 s and a silently-dead
            # /robot_state — NOT a dead node. That gap is what
            # _warn_if_robot_state_msg_is_stale() closes, at construction, by name.
            # Explicit None test, not `fw_version or 0`: 0 is a MEANINGFUL value
            # here (a pre-versioning board) and the falsy-0 idiom would read as if
            # it were being treated as "missing".
            msg.platform_fw_version = 0 if fw_version is None else int(fw_version)
            msg.platform_fw_version_read = fw_version is not None

            self.robot_state_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Robot state publish error: {e}",
                                    throttle_duration_sec=5.0)

    def _hand_sensor_snapshot(self):
        """Cached HAND_SENSOR frame + the Jetson-side freshness verdicts.

        Returns ``(frame, rx_fresh, valid)``. ``frame`` is None until the first
        HAND_SENSOR arrives — tri-state UNKNOWN (boot, or a bridge running
        firmware older than the Phase 3/4 poller, which never sends one).

        ``valid`` is the Jetson-side gate and closes the hop the bridge cannot
        see: the frame's own ``VALID`` (a gated good SDO reply) and
        ``TIME_SYNCED`` (the bridge's wall anchor is set, so ``t_bridge_us``
        means something) flags must BOTH be set, AND the frame must have
        arrived within ``_HAND_SENSOR_RX_FRESH_S`` of now on the HOST monotonic
        clock. The publisher is a free-running timer over this cache, so
        without the RX-age term a dead link republishes a stale "ball held"
        forever.
        """
        with self._lock:
            hs = self._latest_hand_sensor
            rx_mono = self._latest_hand_sensor_mono
        if hs is None:
            return None, False, False
        rx_fresh = (time.monotonic() - rx_mono) <= _HAND_SENSOR_RX_FRESH_S
        flags = int(hs.flags)
        valid = bool(rx_fresh
                     and flags & _HAND_SENSOR_FLAG_VALID
                     and flags & _HAND_SENSOR_FLAG_TIME_SYNCED)
        return hs, rx_fresh, valid

    def _publish_hand_telemetry(self):
        """Publish hand_telemetry from axis 6 of the Telemetry frame.

        Mirrors can_node._publish_hand_telemetry: the MEASURED side from the
        Telemetry/Diagnostic cache, and (hand conduit) the COMMAND side (pos_cmd/
        vel_ff_cmd/tor_ff_cmd) from the last sniffed HAND_CMD_ECHO — the hand's
        commanded-vs-measured tracking-error diagnostic (catch-tuning) that was
        dropped to 0 on the bridge until now. Also carries the hand ball-present
        sensor as a TRI-STATE (ball_held is meaningless unless ball_held_valid).
        """
        try:
            with self._lock:
                telem = self._latest_telemetry
                diag = self._latest_diag.get(_HAND_AXIS)
                cmd = dict(self._last_hand_cmd)
            if telem is None:
                return
            msg = HandTelemetryMessage()
            msg.timestamp = self.get_clock().now().to_msg()
            # BUG-134: the bridge tick time of THIS `telem` (read under the lock
            # above, the object pos_meas/vel_meas come from).
            with self._lock:
                hb_stamp = self._latest_heartbeat
            t_us = self._bridge_stamp_us(telem, hb_stamp)
            try:
                msg.bridge_stamp_valid = t_us is not None
                if t_us is not None:
                    msg.bridge_stamp.sec = t_us // 1_000_000
                    msg.bridge_stamp.nanosec = (t_us % 1_000_000) * 1000
            except AttributeError:
                # Stale jugglebot_interfaces build: publish without the stamp
                # (see _publish_robot_state).
                pass
            msg.pos_cmd = float(cmd['pos'])
            msg.vel_ff_cmd = float(cmd['vel'])
            msg.tor_ff_cmd = float(cmd['tor'])
            msg.pos_meas = float(telem.pos_rev[_HAND_AXIS])
            msg.vel_meas = float(telem.vel_rps[_HAND_AXIS])
            msg.iq_meas = float(diag.iq_measured) if diag is not None else 0.0
            # Ball-present sensor. Never-seen leaves the message defaults
            # (False/False/False + a zero stamp) — an unflashed bridge must not
            # look like a confident "no ball". A seen-but-not-valid frame keeps
            # its last-known bits and stamp (the "how stale, and what was it?"
            # diagnostic) with ball_held_valid False marking them untrustworthy.
            hs, _rx_fresh, hs_valid = self._hand_sensor_snapshot()
            msg.ball_held_valid = hs_valid
            if hs is not None:
                flags = int(hs.flags)
                msg.ball_held = bool(flags & _HAND_SENSOR_FLAG_DEBOUNCED_HELD)
                msg.ball_held_raw = bool(flags & _HAND_SENSOR_FLAG_RAW_HELD)
                # Bridge wall-clock, already Jetson-epoch microseconds (the
                # bridge is the time-sync master) — same conversion as
                # _publish_bb_axis_estimates, NO Jetson-side offset.
                t_us = int(hs.t_bridge_us)
                msg.ball_held_stamp.sec = t_us // 1_000_000
                msg.ball_held_stamp.nanosec = (t_us % 1_000_000) * 1000
            self.hand_telemetry_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Hand telemetry error: {e}",
                                    throttle_duration_sec=5.0)

    def _link_age_us(self) -> int | None:
        """Microseconds since the last T→J heartbeat, or None if never seen."""
        return self._client.time_since_last_t2j_heartbeat_us()

    # ═══════════════════════════════════════════════════════════
    # Link-loss watchdog + deferred-stow latch (Commit 2)
    # ═══════════════════════════════════════════════════════════

    def _health_check(self):
        """1 Hz link-loss watchdog — the Jetson↔Teensy analog of can_node's
        _watchdog_check. Drives the deferred-stow latch.

        Invariant (ported from logbook/2026-05-19-can-loss-fault-response-
        safety-inversion.md): on confirmed link loss, ARM the deferred-stow
        latch and do NOT command the Teensy (the firmware's own fault machine
        holds the legs safely while the link is down — and frames wouldn't be
        delivered anyway). On confirmed reconnect, the latch stays ``stow_pending``
        and the bridge SURFACES it on link_status for the operator /
        orchestrator. The bridge does NOT auto-execute a stow: there is no stow
        RPC until a future firmware release, and the Teensy already owns the profiled
        CAN-side stow. This is the "always stow on confirmed
        reconnect, never command a dead link" invariant, minus the executor the
        bridge does not have.
        """
        # BUG-122: retry an owed is_homed clear at 1 Hz until it lands.
        try:
            self._kick_reference_loss_clear()
        except Exception as e:  # noqa: BLE001 -- never let the watchdog timer die
            self.get_logger().error(f'homed flag clear kick failed: {e}',
                                    throttle_duration_sec=5.0)
        try:
            age_us = self._link_age_us()
            seen = age_us is not None
            stale = seen and age_us > self._heartbeat_timeout_s * 1e6
            self._link_latch.update(stale=bool(stale), seen=bool(seen))
            if self._link_latch.link_lost:
                self._fwd_link(False)    # never command a dead link: tell the forwarder at once

            if self._link_latch.link_lost and not self._last_link_lost:
                self.get_logger().error(
                    "Teensy link LOST — deferred stow armed; NOT commanding "
                    "the Teensy while the link is down (firmware holds the legs).")
            elif not self._link_latch.link_lost and self._last_link_lost:
                if self._link_latch.stow_pending:
                    self.get_logger().error(
                        "Teensy link RESTORED — a mid-run loss occurred. "
                        "STOW PENDING: no stow RPC exists yet (future firmware); "
                        "operator/orchestrator must stow the platform. Surfaced "
                        "on link_status (bridge_stow_pending=1).")
                else:
                    self.get_logger().info("Teensy link RESTORED.")
                # Safety hardening: forget the pre-loss setpoint so the per-step
                # gate can't wedge after a firmware stow. During the loss the firmware
                # may have stowed the legs to ~0 rev, but the pump's _prev_pos still
                # holds the pre-loss active pose (~2.2 rev) — so the first
                # post-reconnect command frame would fail the 0.3 rev step gate FOREVER
                # (reject loop until a node restart). reset() drops _prev_pos so the
                # next frame is accepted; the firmware MAX_DEVIATION gate remains the
                # complementary command-vs-encoder layer (setpoint_pump's documented
                # two-layer design). SAFE — it only forgets the prior frame, never
                # relaxes a bound.
                self._sp_pump.reset()
                self._fwd_link(True)     # AFTER the reset, as process_setpoint sees it today
                # Cold-start refresh: on a confirmed UDP-link reconnect, re-read the Platform
                # Teensy's cold-start state (it is the authoritative store; a
                # reconnect only triggers a re-read, never INFERS reference state).
                # Refresh off the publish path; KEEP the cached value if the read
                # fails — a Jetson↔Teensy link blip leaves the Platform Teensy (and
                # its references) powered, so a re-home would be wrong (can_node
                # passive last-known parity). Dispatched to a daemon thread
                # so the relay round-trip can't stall the 100 Hz publish (shared
                # callback group). Best-effort: if a conservative CAN3-recovery
                # re-read already holds the shared guard, this keep-stale read is
                # simply skipped — the conservative read is the stronger refresh.
                self._dispatch_cold_start_reread(
                    self._refresh_cold_start_state, 'reconnect', 'cs-udp-reread')
            self._last_link_lost = self._link_latch.link_lost

            # Firmware-validation precondition (audit 2026-06-29): CAN3-bus-health reconnect
            # re-trigger. The UDP-watchdog edge above does NOT fire for a CAN3-only
            # drop — if Jugglebot is disconnected while the Jetson + can-bridge stay
            # powered, the UDP link never drops, so the UDP-reconnect re-read
            # never runs and the cache could hold a STALE is_homed=True against a
            # de-referenced robot (the hole that goes LIVE once firmware validation ungates the
            # orchestrator's is_homed skip). bus1_health (CAN3, the Jugglebot core
            # bus) recovering to OK from a DEGRADED state (WARN/BUS_OFF) signals the
            # Platform Teensy may have lost + regained power (it shares the ODrive
            # supply), so re-read CONSERVATIVELY (retry,
            # then is_homed=False on failure — NOT keep-stale). UNKNOWN→OK (the boot
            # first-connection) is excluded: it is not a loss, and the __init__ boot
            # read already covered it (re-reading there could needlessly clobber a
            # good boot value with the conservative fallback).
            with self._lock:
                hb = self._latest_heartbeat
            cur_bus1 = int(hb.bus1_health) if hb is not None else None
            _degraded = (int(BusHealth.WARN), int(BusHealth.BUS_OFF))
            if (cur_bus1 == int(BusHealth.OK)
                    and self._last_bus1_health in _degraded):
                # The episode itself (onset, duration, counters) is logged by
                # BusHealthTracker at 10 Hz; this line only announces the re-read.
                # An error-passive flap does not mean Jugglebot lost power.
                self.get_logger().warning(
                    "Jugglebot core bus health back to OK (was "
                    f"{_enum_name(BusHealth, self._last_bus1_health)}); running the "
                    "conservative cold-start re-read in case the Platform Teensy "
                    "lost power (a BUS_OFF or a power loss can look the same here).")
                # OFF the 1 Hz timer thread — the re-read can take ~1.9 s and must
                # not stall the 100 Hz publish (shared callback group; audit MEDIUM).
                dispatched = self._dispatch_cold_start_reread(
                    self._read_cold_start_state_conservative,
                    'can3_reconnect', 'cs-can3-reread')
                # Consume the recovery edge ONLY once the conservative re-read is
                # under way. If a same-tick UDP-reconnect keep-stale read won the
                # shared guard (dispatched=False), leave _last_bus1_health DEGRADED
                # so the edge re-fires next tick — the conservative read (is_homed=
                # False on failure) must never be permanently preempted by the
                # weaker keep-stale path.
                if dispatched:
                    self._last_bus1_health = cur_bus1
            elif cur_bus1 is not None:
                self._last_bus1_health = cur_bus1
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Health check error: {e}",
                                    throttle_duration_sec=5.0)

    # ═══════════════════════════════════════════════════════════
    # Firmware-version handshake — Get_Version → validate_group
    # ═══════════════════════════════════════════════════════════

    def _version_check_poll(self):
        """Pull the bridge's cached ODrive versions (GET_AXIS_VERSIONS) and run the
        tested validate_group, latching firmware_validated / the mismatch string.

        No-op once resolved (validated, or a mismatch latched). Runs OFF the publish
        path: GET_AXIS_VERSIONS reads a bridge-LOCAL cache (no CAN3 round-trip), so
        the RPC is a cheap UDP round-trip. A failed pull — old firmware
        (ERR_UNKNOWN_METHOD / ERR_NOT_IMPL) or the firmware sweep not yet complete —
        just retries next tick; the orchestrator's BOOT_TIMEOUT_S governs the
        give-up, exactly as can_node validated asynchronously as Get_Version replies
        arrived (can_node._handle_get_version:487-495)."""
        with self._lock:
            if self._firmware_validated or self._firmware_mismatch_error:
                return
        try:
            # GET_AXIS_VERSIONS is a bridge-LOCAL cache read (sub-ms RTT normally),
            # but a degraded link can still block: the poll runs in
            # _blocking_rpc_cbgroup (off _publish_robot_state's group, BUG-98) and
            # the worst case is bounded (audit 2026-06-29 LOW): one short timeout
            # + one retry rather than the default budget. A miss just
            # retries next 1 Hz tick (BOOT_TIMEOUT governs the give-up).
            ok, msg, blob = self._call_rpc(
                RpcMethod.GET_AXIS_VERSIONS, timeout=0.3, retries=1)
        except Exception as e:  # noqa: BLE001 — never let a timer die
            self.get_logger().error(f"version check pull errored: {e}",
                                    throttle_duration_sec=5.0)
            return
        if not ok or not blob:
            # Old firmware (ERR_UNKNOWN_METHOD/ERR_NOT_IMPL) or sweep not done →
            # cannot validate yet; keep firmware_validated=False and retry.
            self.get_logger().warning(
                f"firmware version pull unavailable ({msg}) — cannot validate yet",
                throttle_duration_sec=10.0)
            return
        try:
            per_axis = rpc_args.decode_axis_versions_result(blob)
            for axis, raw in per_axis.items():
                (_proto, hw_product, hw_ver, hw_variant,
                 fw_major, fw_minor, fw_rev, unrel) = odrive.decode_get_version(raw)
                # unrel first, so an axis never renders '-?' once record_version
                # lands (the renderer is total either way).
                self._fw_unreleased[axis] = unrel
                self._versions.record_version(
                    axis, (fw_major, fw_minor, fw_rev),
                    (hw_product, hw_ver, hw_variant))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"version decode errored: {e}",
                                    throttle_duration_sec=5.0)
            return
        if not self._versions.all_jugglebot_versions_received():
            return  # firmware still sweeping — try again next tick
        # All present-and-expected Jugglebot axes reported — make a single
        # determination (can_node._handle_get_version:487-495 parity).
        error = self._versions.validate_group(odrive.JUGGLEBOT_AXES, "Jugglebot")
        with self._lock:
            if error:
                self._firmware_mismatch_error = error   # sticky; forces FAULT
            else:
                self._firmware_validated = True
        versions = self._odrive_fw_versions_str()
        if error:
            self.get_logger().error(
                f"Jugglebot firmware check FAILED: {error} (fw {versions})")
        else:
            self.get_logger().info(
                "Jugglebot firmware check PASSED — all axes match expected "
                "versions")
            self.get_logger().debug(f"Jugglebot ODrive fw {versions}")

    def _odrive_fw_versions_str(self) -> str:
        """Per-axis ODrive firmware rendering, ``axis:major.minor.rev-unreleased``.

        The fourth Get_Version byte is rendered unconditionally so a reported zero
        is distinguishable from a byte that was never surfaced (which renders
        ``-?``, never a fabricated ``-0``). Axes with no
        version read show ``?`` rather than being dropped — a partial bench rig
        legitimately sweeps fewer axes (only those that heartbeat).
        """
        parts = []
        for axis in odrive.JUGGLEBOT_AXES:
            fw = self._versions.firmware_versions.get(axis)
            if fw is None:
                parts.append(f'{axis}:?')
            else:
                unrel = self._fw_unreleased.get(axis)
                parts.append(f'{axis}:{fw[0]}.{fw[1]}.{fw[2]}'
                             f"-{'?' if unrel is None else unrel}")
        return ' '.join(parts)

    def _bb_version_check_poll(self):
        """Pull the bridge's cached BALL BUTLER ODrive versions and validate them.

        The Ball Butler twin of :meth:`_version_check_poll`, restoring the half
        of can_node's BOOT firmware check that commit 5875531 dropped when BB
        moved off USB-CAN ("phase B ... by decoding axes 7+8 on CAN1 and
        surfacing the result via teensy_bridge_node (a new T2J flag or RPC)").

        THREE DELIBERATE DIFFERENCES FROM THE JUGGLEBOT POLL:

        1. **Advisory, never a gate.** The verdict is logged and surfaced on
           link_status; it never touches ``_firmware_validated`` or
           ``_firmware_mismatch_error``. Those hold the orchestrator out of BOOT
           (state_machine waits on them), and the Ball Butler is optional
           hardware on a different bus — a missing or mismatched BB must not
           stop the robot from juggling. can_node drew the same line.
        2. **ERR_UNKNOWN_METHOD is a RESOLVED state, not a retry.** Against a
           bridge older than FW 20 the method does not exist, and retrying at
           1 Hz forever would be a permanent pointless RPC. The reason is
           latched and rendered, so the row says WHY it is empty.
        3. **Absence is not failure.** With no Ball Butler powered, no BB axis
           heartbeats, the firmware sweep never queries, and the mask stays 0.
           That keeps retrying (a BB switched on later must still resolve) but
           is never logged as an error.
        """
        # Ball Butler's own Teensy rides the same 1 Hz tick (no new timer); it
        # resolves independently of the ODrive pull below.
        self._bb_fw_info_poll()
        if self._bb_versions_resolved or self._bb_version_unavailable:
            return
        try:
            ok, msg, blob = self._call_rpc(
                RpcMethod.GET_BB_AXIS_VERSIONS, timeout=0.3, retries=1)
        except Exception as e:  # noqa: BLE001 — never let a timer die
            self.get_logger().error(f"BB version check pull errored: {e}",
                                    throttle_duration_sec=5.0)
            return
        if not ok:
            # A bridge older than FW 20 has no such method. Latch it: the answer
            # will not change until the board is reflashed, and this node does
            # not outlive a flash.
            if 'UNKNOWN_METHOD' in str(msg).upper() or 'NOT_IMPL' in str(msg).upper():
                self._bb_version_unavailable = (
                    f'unsupported (bridge FW < {rpc_args.EXPECTED_BRIDGE_FW_VERSION})')
                self.get_logger().info(
                    'Ball Butler ODrive version check unavailable: the bridge '
                    f'answered GET_BB_AXIS_VERSIONS with "{msg}" — this board '
                    f'predates FW {rpc_args.EXPECTED_BRIDGE_FW_VERSION}. Advisory '
                    'only; BB commands are unaffected.')
            return
        if not blob:
            return  # transient — retry next tick
        try:
            per_axis = rpc_args.decode_bb_axis_versions_result(blob)
            for axis, raw in per_axis.items():
                (_proto, hw_product, hw_ver, hw_variant,
                 fw_major, fw_minor, fw_rev, unrel) = odrive.decode_get_version(raw)
                self._fw_unreleased[axis] = unrel
                self._versions.record_version(
                    axis, (fw_major, fw_minor, fw_rev),
                    (hw_product, hw_ver, hw_variant))
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"BB version decode errored: {e}",
                                    throttle_duration_sec=5.0)
            return
        if not self._versions.all_bb_versions_received():
            # Either the sweep is still running or no Ball Butler is powered.
            # Both keep retrying; neither is an error.
            return
        error = self._versions.validate_group(odrive.BB_AXES, "Ball Butler")
        self._bb_versions_resolved = True
        versions = self._bb_odrive_fw_versions_str()
        if error:
            # WARNING, not ERROR: nothing downstream refuses on this.
            self.get_logger().warning(
                f"Ball Butler firmware check MISMATCH: {error} (fw {versions}) "
                f"— advisory only, BB commands are not refused")
        else:
            self.get_logger().info(
                "Ball Butler firmware check PASSED — both axes match expected "
                "versions")
            self.get_logger().debug(f"Ball Butler ODrive fw {versions}")

    def _bb_odrive_fw_versions_str(self) -> str:
        """``/link_status`` rendering of the Ball Butler ODrive firmware.

        Same ``axis:major.minor.rev-unreleased`` shape as
        :meth:`_odrive_fw_versions_str` so one consumer parser serves both. The
        unavailable case renders its REASON rather than a row of ``?``: against
        a pre-FW-20 bridge the axes are not silent, the question was never
        asked, and those are different facts.
        """
        if self._bb_version_unavailable:
            return self._bb_version_unavailable
        parts = []
        for axis in odrive.BB_AXES:
            fw = self._versions.firmware_versions.get(axis)
            if fw is None:
                parts.append(f'{axis}:?')
            else:
                unrel = self._fw_unreleased.get(axis)
                parts.append(f'{axis}:{fw[0]}.{fw[1]}.{fw[2]}'
                             f"-{'?' if unrel is None else unrel}")
        return ' '.join(parts)

    def _hand_ball_sensor_str(self) -> str:
        """``/link_status`` rendering of the hand ball sensor.

        Tri-state by construction: UNKNOWN is rendered explicitly (and
        ``never seen`` distinguishes "no frame has ever arrived" from "a frame
        arrived but could not be trusted") and is NEVER rendered as ``empty``
        — boot, staleness and an un-anchored bridge clock all mean "we don't
        know", not "no ball" (§ Architecture, normative).

        The raw ``get_gpio_states`` word rides along in hex because it is the
        Phase 7 step 2 gate's observable: a wrong-but-existing endpoint id
        answers with a plausible CONSTANT, so only watching bit 2 of this word
        move on both edges proves the id, the pin mode and the wiring.
        """
        hs, rx_fresh, valid = self._hand_sensor_snapshot()
        if hs is None:
            return 'unknown (never seen)'
        flags = int(hs.flags)
        if valid:
            state = 'held' if flags & _HAND_SENSOR_FLAG_DEBOUNCED_HELD else 'empty'
        elif not rx_fresh or flags & _HAND_SENSOR_FLAG_STALE:
            # Distinguish "the reading aged out" (either hop) from "the bridge
            # has a fresh frame it still won't vouch for" (e.g. no wall anchor).
            state = 'stale'
        else:
            state = 'unknown'
        # Lowercase hex to match the bridge console's %08lx — Phase 7 step 2
        # compares the two surfaces textually.
        return (f'{state} miss={int(hs.miss_count)} '
                f'raw=0x{int(hs.raw_states):08x}')

    @staticmethod
    def _busoff_row(hb) -> str:
        if hb is None:
            return 'absent'
        return ('sustained=%d entries=%d episodes_sustained=%d max_ms=%d open_ms=%d' % (
            int(_ladder_event.busoff_sustained(hb)), int(hb.busoff_entries),
            int(hb.busoff_episodes_sustained), int(hb.busoff_episode_max_ms),
            int(hb.busoff_episode_open_ms)))

    @staticmethod
    def _ladder_row(hb) -> str:
        if hb is None:
            return 'absent'
        names = [l.name for l in _ladder_event.active_ladders(int(hb.flags))]
        return ('active=%s phase=%d owned=%s holding=%s' % (
            '+'.join(names) if names else 'none', int(hb.ladder_phase),
            _ladder_event.axes_text(int(hb.ladder_owned_mask)),
            _ladder_event.axes_text(int(hb.ladder_holding_mask))))

    @staticmethod
    def _safety_row(hb) -> str:
        if hb is None:
            return 'absent'
        return ' '.join('%s=%d' % (a, int(getattr(hb, a))) for a, _, _ in _can_log.SAFETY_COUNTERS) + (
            ' slew_excess_max=%.4f' % float(hb.leg_slew_excess_max))

    def _busoff_sustained(self, hb, now: float) -> bool:
        """The firmware's sustained BUS_OFF verdict for this heartbeat (the one bus-off
        Fault input). Idempotent for a repeated heartbeat; False with no heartbeat."""
        if hb is None:
            return False
        return self._busoff_sustain.update(
            now, int(hb.flags) & _ladder_event.BUSOFF_SUSTAINED_FLAG,
            int(hb.busoff_episodes_sustained))

    def _log_can_bus_edges(self, hb) -> None:
        """Console lines for core-bus health transitions and the firmware CAN-fault
        latch (logging only; see ``can_bus_log``). Called at 10 Hz from the link
        status publisher: on the quiet path the trackers return a shared empty
        tuple after integer compares, so nothing is formatted and nothing blocks."""
        try:
            now = time.monotonic()
            lines = self._bus_health_log.update(
                now, int(hb.bus1_health), self._latest_can_errors,
                self._busoff_sustained(hb, now))
            lines += self._safety_watch.update(now, hb)
            lines += self._ladder_watch.update(
                now, int(hb.flags), int(hb.ladder_phase), int(hb.ladder_owned_mask),
                int(hb.ladder_holding_mask))
            axis_no = int(hb.can_fault_leg)
            lines += self._can_fault_watch.update(
                int(hb.can_fault_count),
                'leg unknown' if axis_no == 0xFF else _axis_label(axis_no),
                int(hb.can_fault_age_ms),
                bool(int(hb.flags) & _T2J_FLAG_STOW_PENDING))
            if lines:
                log = self.get_logger()
                for level, text in lines:
                    getattr(log, level)(text)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'CAN bus edge logging failed: {e}',
                                    throttle_duration_sec=5.0)

    def _can3_errors_str(self) -> str:
        """``/link_status`` rendering of the CAN3 wire-error counters.

        One compact row, because this is an INSTRUMENT rather than a status:
        the operator reads it by differencing two captures (poller on vs off)
        rather than by looking at any single value. It is the Jetson-side half
        of the discriminator table in
        ``logbook/2026-07-29-can3-bus-health-flap-hand-sensor-poller.md`` — the
        2026-07-29 flap could be SEEN in a bag (``bus1_health`` at 42.4 % WARN)
        but not EXPLAINED from one, because these counters existed only on the
        bridge's serial console.

        ``flt``/``sust`` are the two that matter at a glance: ``flt=1`` is an
        instantaneous error-passive reading (a transient, and normal), while
        ``sust=1`` means it has persisted past ``CAN_PASSIVE_SUSTAIN_US`` and
        the command gate is actually refusing CAN3 commands.
        """
        with self._lock:
            ce = self._latest_can_errors
        if ce is None:
            # Never-seen is a real, expected state: any bridge older than FW 5.
            return 'unknown (never seen)'
        return (f'flt={int(ce.flt_live)} sust={int(ce.flt_sustained)} '
                f'tec={int(ce.tec_live)} rec={int(ce.rec_live)} '
                f'tecInc={int(ce.tec_inc_sum)} recInc={int(ce.rec_inc_sum)} '
                f'ack={int(ce.ack_cnt)} crc={int(ce.crc_cnt)} '
                f'form={int(ce.form_cnt)} stuff={int(ce.stuff_cnt)} '
                f'bit0={int(ce.bit0_cnt)} bit1={int(ce.bit1_cnt)} '
                f'txctx={int(ce.err_tx_ctx)} rxctx={int(ce.err_rx_ctx)} '
                f'gated={int(ce.tx_gated)}')

    def _bridge_tx_diag_str(self) -> str:
        """``/link_status`` rendering of the bridge's TX-pressure counters.

        One compact row, an INSTRUMENT rather than a status — read by
        differencing two captures (e.g. with and without the 500 Hz leg stream),
        never by looking at a single value.

        ``defer`` is the count of sends whose ``FlexCAN_T4::write()`` returned
        -1. That is a DEFERRAL into the 64-slot software TX queue, drained by the
        TX-complete ISR ~0.1-1 ms later — **not** a dropped frame. The two paths
        that genuinely lose a frame are TX-queue overflow (a 65th pending entry
        overwrites the oldest) and the vendored ``events()`` drain defect; ``txq``
        approaching 64 is the observable for the first.

        The struct's per-stage ``hand_*`` exit tally (built for the 2026-08-01
        ERR_TIMEOUT recount) was removed at PROTOCOL_VERSION 7 (2026-09-11,
        skill-stack R1) with the ``hand_ops`` request/ack conduit it measured —
        there is no dispatch left to attribute; the hand is the 7th lane of the
        2 ms interp tick and its health is that lane's own telemetry.

        Total by construction: field reads and integer arithmetic only. A
        renderer that raises takes the WHOLE ``/link_status`` message down, not
        just its own row.
        """
        with self._lock:
            d = self._latest_bridge_tx_diag
        if d is None:
            # Never-seen is a real, expected state: any bridge older than FW 9.
            return 'unknown (never seen)'
        return (f'defer jb={int(d.tx_deferred_jb)} bb={int(d.tx_deferred_bb)} '
                f'cone={int(d.tx_deferred_cone)} '
                f'txq jb={int(d.tx_q_hwm_jb)} bb={int(d.tx_q_hwm_bb)} '
                f'cone={int(d.tx_q_hwm_cone)}')

    def _leg_clamp_diag_str(self) -> str:
        """``/link_status`` rendering of the per-leg lead-clamp census.

        ``clamp`` is, per leg (leg order, six ints), the cumulative count of
        500 Hz interp ticks on which the leg lead clamp engaged while output was
        enabled (not cold-start); ``stale`` is the cumulative count of ticks on
        which that leg's encoder frame was older than ``LEG_ANCHOR_STALE_US``
        (30 ms), counted whether or not output was enabled. Both are since
        can-bridge boot and are read by DIFFERENCING two captures, never from a
        single value: a clamp count that climbs together with a stale count says
        the clamp anchor was aged feedback, not the command running away.

        Never-seen is explicit (``unknown (never seen)``): any bridge older than
        FW 31 sends no such frame, and a row of zeros would impersonate a healthy
        board that has never clamped.

        Total by construction: field reads and ``int()`` only. A renderer that
        raises takes the WHOLE ``/link_status`` message down, not just its row.
        """
        with self._lock:
            d = self._latest_leg_clamp_diag
        if d is None:
            return 'unknown (never seen)'
        clamp = ' '.join(str(int(v)) for v in d.lead_clamp_ticks)
        stale = ' '.join(str(int(v)) for v in d.stale_anchor_ticks)
        return f'clamp {clamp} | stale {stale}'

    # ── Ball Butler Teensy firmware identity (BB_FW_INFO) ──
    # The can-bridge relays BB_FW_INFO (FW 21+) as one 0x7D6 frame on CAN1;
    # Ball Butler's FwUpdate::handleCommand answers INFO BEFORE touching any
    # session state ("INFO is a read — no session, no state change, answered
    # any time"), so the ask never parks, never freezes the state machine and
    # never arms the 60 s abandoned-session reboot. The reply comes back as a
    # PLATFORM_FRAME on 0x7D7 and is recorded on the RX thread; the poll never
    # waits for it, so its only block is the RPC ACK, bounded exactly like the
    # GET_BB_AXIS_VERSIONS pull it shares a tick with.

    #: The can-bridge build that added the BB_FW_* relay (rpc.cpp, 2026-09-28).
    _BB_FW_INFO_MIN_BRIDGE_FW = 21

    def _bb_fw_info_poll(self):
        """Ask Ball Butler's Teensy for its FW_VERSION until it answers.

        No-op once answered or once the bridge proved it cannot relay the ask.
        Skipped while Ball Butler is not heartbeating: the relay only needs a
        heartbeat SEEN since bridge boot, so asking a BB that has since gone
        stale would put an un-ACKed frame on CAN1 for nothing.
        """
        with self._lock:
            if (self._bb_fw_version is not None
                    or self._bb_fw_version_unavailable):
                return
        if not self._bb_present():
            return
        try:
            ok, msg, _ = self._call_rpc(
                RpcMethod.BB_FW_INFO, timeout=0.3, retries=1)
        except Exception as e:  # noqa: BLE001 — never let a timer die
            self.get_logger().error(f"BB firmware INFO ask errored: {e}",
                                    throttle_duration_sec=5.0)
            return
        if not ok:
            if 'UNKNOWN_METHOD' in str(msg).upper() or 'NOT_IMPL' in str(msg).upper():
                with self._lock:
                    self._bb_fw_version_unavailable = (
                        f'unsupported (bridge FW < {self._BB_FW_INFO_MIN_BRIDGE_FW})')
                self.get_logger().info(
                    'Ball Butler Teensy firmware check unavailable: the bridge '
                    f'answered BB_FW_INFO with "{msg}". Advisory only; BB '
                    'commands are unaffected.')
            return   # ERR_BUS_DOWN / timeout: transient, ask again next tick
        with self._lock:
            if self._bb_fw_version is None:
                self._bb_fw_info_asks += 1

    def _record_bb_fw_info_reply(self, data: bytes):
        """Capture an INFO answer from a 0x7D7 frame and log the verdict.

        Any other opcode on 0x7D7 (a flasher session's BEGIN/DATA replies) is
        not ours and is ignored. Advisory: a skew logs a WARNING and renders on
        link_status; nothing refuses on it.
        """
        try:
            opcode, status, _seq, detail = rpc_args.decode_platform_fw_reply(data)
        except Exception:  # noqa: BLE001 — never kill the RX thread
            return
        if opcode != rpc_args.FW_OP_INFO or status != rpc_args.PLATFORM_FW_STATUS_OK:
            return
        version = int(detail)
        with self._lock:
            previous = self._bb_fw_version
            self._bb_fw_version = version
        if previous == version:
            return
        expected = rpc_args.BB_FW_VERSION_EXPECTED
        if version == expected:
            self.get_logger().info(f'BB_FW_CHECK: OK — Ball Butler Teensy v{version}')
        else:
            self.get_logger().warning(
                f'BB_FW_CHECK: SKEW — Ball Butler Teensy reports v{version}, host '
                f'tree expects v{expected}. Advisory only, BB commands are not '
                f'refused; re-flash with tools/teensy_link_bridge.py --fw-update '
                f'--target bb or update BB_FW_VERSION_EXPECTED.')

    #: /link_status keys of the Ball Butler STATUS frame, in render order.
    _BB_STATUS_KEYS = ('bb_uptime_s', 'bb_rx_ring_depth_min', 'bb_rx_ring_depth_max',
                       'bb_rx_ring_leak_max', 'bb_rx_fifo_overflows', 'bb_status_age_s')

    def _record_bb_status(self, data: bytes):
        """Keep the latest Ball Butler STATUS frame (RX thread; never raises).

        Logs the first frame once (uptime and ring numbers at launch) and warns,
        throttled, when ``rx_ring_leak_max`` is above 0: the patched FlexCAN_T4
        pop cannot strand a frame, so a leak means the board is not running the
        FW 10 build. A standing queue (``rx_ring_depth_min`` above 0) is data
        for the BUG-133 analysis, not a warning: a long blocking step in the
        Ball Butler loop raises it without any leak. Advisory only.
        """
        try:
            st = BallButlerStatus.from_cmd_result(data)
        except Exception:  # noqa: BLE001 — never kill the RX thread
            return
        with self._lock:
            first = self._bb_status is None
            self._bb_status = st
            self._bb_status_mono = time.monotonic()
        if first:
            self.get_logger().info(
                f'BB_STATUS: first frame: uptime {st.uptime_s} s, RX ring depth '
                f'min {st.rx_ring_depth_min} / max {st.rx_ring_depth_max}, leak '
                f'{st.rx_ring_leak_max}, FIFO overruns {st.fifo_overflows}')
        if st.rx_ring_leak_max > 0:
            self.get_logger().warning(
                f'BB_STATUS: Ball Butler RX ring leak {st.rx_ring_leak_max} frame(s) '
                f'(uptime {st.uptime_s} s): stranded frames delay its clock and '
                f'every command (BUG-133). Advisory only.',
                throttle_duration_sec=30.0)

    def _bb_status_kvs(self) -> list:
        """/link_status rows for the latest Ball Butler STATUS frame.

        Every key is present on every publish. Before the first frame each reads
        ``absent`` (an FW 9 board never sends one, or no Ball Butler), never 0.
        ``bb_status_age_s`` is the time since that frame landed, so a board that
        went quiet shows its last numbers with a growing age.
        """
        with self._lock:
            st = self._bb_status
            mono = self._bb_status_mono
        if st is None:
            return [KeyValue(key=k, value='absent') for k in self._BB_STATUS_KEYS]
        values = (st.uptime_s, st.rx_ring_depth_min, st.rx_ring_depth_max,
                  st.rx_ring_leak_max, st.fifo_overflows)
        rows = [KeyValue(key=k, value=str(int(v)))
                for k, v in zip(self._BB_STATUS_KEYS, values)]
        rows.append(KeyValue(key='bb_status_age_s',
                             value=f'{time.monotonic() - mono:.1f}'))
        return rows

    def _bb_fw_version_str(self) -> str:
        """``/link_status`` rendering of Ball Butler's Teensy FW_VERSION.

        Same shape as :meth:`_bridge_fw_version_str` so the panel's one parser
        serves it: the number, ``N (SKEW — expected vM)`` on a mismatch, or a
        reason when there is no number. The reasons stay distinct:
        ``unsupported (bridge FW < 21)`` (the bridge cannot relay the ask),
        ``unknown (no Ball Butler heartbeat)`` (never asked: BB absent),
        ``unknown`` (asked once, reply in flight) and ``unknown (not answered)``
        (asked repeatedly, no INFO reply: an image older than the CAN receiver,
        or the reply is being lost).
        """
        with self._lock:
            version = self._bb_fw_version
            unavailable = self._bb_fw_version_unavailable
            asks = self._bb_fw_info_asks
        if version is not None:
            expected = rpc_args.BB_FW_VERSION_EXPECTED
            if version == expected:
                return str(version)
            return f'{version} (SKEW — expected v{expected})'
        if unavailable:
            return unavailable
        if asks == 0:
            return 'unknown (no Ball Butler heartbeat)'
        if asks == 1:
            return 'unknown'
        return 'unknown (not answered)'

    def _bridge_fw_version_str(self) -> str:
        """Human/runbook rendering of the can-bridge's reported ``FW_VERSION``.

        Three distinct verdicts, never collapsed: ``unknown (never seen)`` (no
        BRIDGE_IDENTITY frame has arrived — either a bridge older than FW 9 or
        no bridge at all), the number plus the protocol version when it matches,
        and an explicit ``(expected vN)`` suffix when it does not. The skew is
        spelled out in the row and not only in the log, because the log line is
        announce-on-change and an operator joining mid-session would otherwise
        never see it.

        ``proto`` is rendered so the wire byte has a read site at all. It cannot
        detect protocol skew — a mismatch makes ``decode_frame`` reject every
        frame in both directions, including this one, so a value shown here is
        by construction a value that already agreed. What it documents is which
        protocol the running build was COMPILED against, which is the question
        the 24608bb stale-object flash (a v4 binary announcing itself as FW 8)
        left an operator unable to answer from the Jetson side.
        """
        with self._lock:
            bi = self._latest_bridge_identity
        if bi is None:
            return 'unknown (never seen)'
        version = int(bi.fw_version)
        expected = rpc_args.EXPECTED_BRIDGE_FW_VERSION
        if version == expected:
            return f'{version} (proto {int(bi.protocol_version)})'
        return (f'{version} (SKEW — expected v{expected}, '
                f'proto {int(bi.protocol_version)})')

    # ═══════════════════════════════════════════════════════════
    # Setpoint downlink (Commit 3) — gated, default disabled
    # ═══════════════════════════════════════════════════════════

    def _set_mpc_active(self, active: bool):
        """Set the mpc_active state AND the J→T heartbeat flag together.

        This is the ONLY place mpc_active becomes 1. The heartbeat flag tells the
        Teensy the Jetson is driving setpoints (the firmware's guard-ENABLE
        precondition). Reached only through _arm_setpoint_output's stream-then-arm
        pre-check (ARMING_CONTRACT A1 — the boot-arm path is removed).
        """
        if active and not self._mpc_active:
            # Safety hardening: on the 0→1 re-enable edge, forget any stale
            # prior setpoint so the per-step gate starts fresh (the pump may hold a
            # _prev_pos from a prior session/pose). Same rationale as the reconnect
            # reset; the firmware MAX_DEVIATION gate is the complementary layer.
            self._sp_pump.reset()
            if self._fwd is not None:
                self._fwd_hold_on_arm()
        if not active:
            self._fwd_set_enabled(False)   # flag off: no-op. Before the wire flag drops, like the thread join today.
        self._mpc_active = bool(active)
        self._client.set_heartbeat_flags(_FLAG_MPC_ACTIVE if active else 0)
        if active:
            self._fwd_set_enabled(True)    # after the flag is staged, like the thread start today
        # Enable is the safety-relevant transition (warning); disable is benign.
        # Two DISTINCT call sites, not one line behind a severity-switching bound
        # method: Foxy's rcutils logger caches severity per source line and raises
        # 'Logger severity cannot be changed between calls' on a flip — which
        # killed the node mid-arm (STANDBY) on 2026-07-31, triggering the
        # safe-shutdown stow.
        if active:
            # WARN on purpose: the leg path goes live here, and the yellow line is
            # the operator's cue (DISARMED stays INFO; separate call sites).
            self.get_logger().warning("setpoint output ARMED")
        else:
            self.get_logger().info("setpoint output DISARMED")

    def _start_setpoint_output(self, setpoint_source=None):
        """Bring up the setpoint source + ingest thread and set mpc_active=1.

        Called ONLY from _arm_setpoint_output after its preconditions pass
        (ARMING_CONTRACT A1; the zero-precondition __init__ boot-arm is removed).
        ``setpoint_source`` may be injected (tests); otherwise a real
        ``_SetpointCommandSource`` is created — a ZMQ SUB on the **:5557**
        command stream (``setpoint``), which trajectory_node publishes and the
        Teensy interpolates. It is NOT motor_guard's :5556 telemetry: that was
        the pre-cutover Jetson-relay path, and motor_guard has not been on the
        leg path since (see the ``_SetpointCommandSource`` docstring above,
        and the launch file — motor_guard stopped launching 2026-08-01).
        """
        if self._fwd is not None:
            # U6b: the forwarder process owns :5557 and the forwarding loop. The arm
            # pre-check's source (if the node opened it) was only the precondition read.
            if (setpoint_source is not None
                    and setpoint_source is not self._injected_setpoint_source):
                try:
                    setpoint_source.close()
                except Exception:  # noqa: BLE001
                    pass
            self._sp_source = None
            self._set_mpc_active(True)
            self._fwd_gap.reset()
            self._loop_gap.reset()
            self._stall_ring.reset()
            self._fwd_gap_latch = EpisodeLatch(SCHED_COVER_MS)
            with self._fwd_lock:
                self._fwd_win.clear()
                self._fwd_last_fwd_mono = None     # a new arm's open forward gap starts at 0
            return
        if setpoint_source is not None:
            self._sp_source = setpoint_source
        else:
            self._sp_source = _SetpointCommandSource()
        # Set mpc_active BEFORE starting the thread so the first tick it drains
        # is not silently dropped by the mpc_active gate (and so the Teensy is
        # told we are driving before any setpoint can flow).
        self._set_mpc_active(True)
        # Gap trackers measure THIS arm's stream only: without the reset the first
        # record after a re-arm spans the whole disarmed interval and reads as a
        # starved-bridge gap (false WARNs, 2026-11-02 S1/S2 debrief).
        self._fwd_gap.reset()
        self._loop_gap.reset()
        self._stall_ring.reset()
        self._fwd_gap_latch = EpisodeLatch(SCHED_COVER_MS)
        self._sp_stop.clear()
        self._sp_thread = threading.Thread(
            target=self._setpoint_loop, name="teensy_bridge_setpoint", daemon=True)
        self._sp_thread.start()

    def _armed_anywhere(self) -> bool:
        """True if this node is Armed OR the bridge still reports Armed (T2J bit 3).

        The firmware's Armed flag follows the J2T heartbeat, staged until the next
        10 Hz tick, so for ~100-200 ms after a disarm the bridge can still be Armed
        while the host is not. FW 52's reconfiguration gate (BUG-99 D1) keys on the
        bridge's view, so a host-side refusal must consult both."""
        if self._mpc_active:
            return True
        with self._lock:
            hb = self._latest_heartbeat
        return hb is not None and bool(int(hb.flags) & _T2J_FLAG_MPC_ACTIVE)

    def _armed_refusal(self, what: str):
        """FW 52 (BUG-99 D1): the operator-facing refusal for a reconfiguration
        service called while Armed, or None when disarmed (on both sides)."""
        if not self._armed_anywhere():
            return None
        return (f'{what} REFUSED: the robot is Armed. The can-bridge (since FW 52, BUG-99) refuses '
                f'gain, mode, state (other than IDLE), absolute-position and SDO writes and ODrive '
                f'reboots under a live stream. Disarm first (/set_setpoint_output false), then retry.')

    def _present_leg_states(self) -> dict:
        """The Leg IDLE rule's inputs from this bridge's own diagnostic cache
        (ARMING_CONTRACT A7): ``{leg: axis_state or None}`` for every PRESENT
        Leg. A Leg is present once its drive has heartbeated this can-bridge
        boot (DIAGNOSTIC flags HB_SEEN); a Leg never seen (a one-Leg bench rig's
        other five) is left out. A present Leg reads None, unknown, when its
        DIAGNOSTIC is missing or older than _DIAG_NARRATE_FRESH_S (they arrive
        on change and at a forced 1 Hz per axis) or its drive heartbeat is stale
        (flags HB_STALE). No DIAGNOSTIC at all for a Leg also reads None: the
        firmware sends one per axis at 1 Hz, present or not, so silence is not
        absence."""
        with self._lock:
            diag = dict(self._latest_diag)
            diag_mono = dict(self._latest_diag_mono)
        now = time.monotonic()
        out = {}
        for leg in range(p.NUM_LEGS):
            d = diag.get(leg)
            if d is None or now - diag_mono.get(leg, 0.0) > _DIAG_NARRATE_FRESH_S:
                out[leg] = None
                continue
            flags = int(d.flags)
            if not flags & _DIAG_FLAG_HB_SEEN:
                continue                                   # not on this rig
            out[leg] = None if flags & _DIAG_FLAG_HB_STALE else int(d.axis_state)
        if not out:
            # No Leg has heartbeated this can-bridge boot (just after a
            # can-bridge reboot, or the drives are off the bus): that is
            # "unknown", never "no Legs on this rig", or the gate would pass
            # with the Platform up. A Hand-only request never gets here.
            return {leg: None for leg in range(p.NUM_LEGS)}
        return out

    def _leg_idle_rule_refusal(self, what: str, axes, *, exempt_target=False):
        """The owner's Leg IDLE rule (2026-11-25, ARMING_CONTRACT A7) for an
        operator service that IDLEs, reboots or moves the Legs in ``axes``:
        None when allowed, else the refusal. Allowed only when every present Leg
        reads Idle on fresh state (``exempt_target``: a Home of ONE Leg, which
        may itself be held, needs only every OTHER present Leg Idle). Hand-only
        requests are exempt. The classifier is state_machine.leg_idle_blockers,
        the one the orchestrator's BOOT gate uses."""
        legs = sorted({int(a) for a in axes if 0 <= int(a) < p.NUM_LEGS})
        if not legs:
            return None
        exempt = set(legs) if (exempt_target and len(legs) == 1) else set()
        blockers = leg_idle_blockers(self._present_leg_states(), exempt)
        if not blockers:
            return None
        named = ', '.join(
            f'Leg {i} {"state unknown" if s is None else f"state {s}"}'
            for i, s in blockers)
        closed = [i for i, st in blockers if st == _AXIS_STATE_CLOSED_LOOP]
        parts = []
        if closed:
            parts.append('Stow it first with the profiled deactivate (ros2 service '
                         'call /deactivate std_srvs/srv/Trigger), then retry.')
        if len(closed) < len(blockers):
            parts.append('A Leg whose state is unknown or not Closed-loop or Idle '
                         '(searching, calibrating) cannot be Stowed by a deactivate: '
                         'wait for its fresh Idle state and retry, or power-cycle '
                         'the drives with the E-stop button, then clear_errors.')
        return (f'{what} REFUSED: {named} (not Idle), so the Platform cannot be '
                f'shown to be at Stow, and a Leg must never be made Idle or moved '
                f'alone while others may hold it up (ARMING_CONTRACT A7). '
                + ' '.join(parts))

    def _wait_wire_disarmed(self, timeout_s: float = 1.0) -> bool:
        """Wait until the FIRMWARE confirms disarmed (HeartbeatT2J bit3 drops).

        ``_set_mpc_active(False)`` only STAGES flags=0 — the 10 Hz heartbeat
        thread puts it on the wire on its NEXT tick (≤100 ms), and the firmware's
        own state comes back one T2J heartbeat later. Any action that must land
        disarmed (the A3 DEACTIVATE, the disarm-then-clear fallback) would race
        ``s_mpc_active=1`` on the Teensy without this wait — the review-caught
        staging race, same class as the bench harness's teardown-disarm race.
        Returns True once the firmware reports disarmed (or no heartbeat exists
        to consult); False on timeout.
        """
        deadline = time.monotonic() + timeout_s
        while True:
            with self._lock:
                hb = self._latest_heartbeat
            if hb is None or not (int(hb.flags) & _T2J_FLAG_MPC_ACTIVE):
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.02)

    def _stop_setpoint_output(self):
        """Stop the setpoint thread, drop mpc_active on the wire, close the source.

        The disarm half of the runtime arming service. Mirrors on_shutdown's
        setpoint teardown (thread first, then flags=0 on the wire), but leaves the
        node otherwise live (no stow, no transport teardown) so the operator can
        re-arm later in the same session.
        """
        self._sp_stop.set()
        if self._sp_thread is not None and self._sp_thread.is_alive():
            self._sp_thread.join(timeout=1.0)
        self._sp_thread = None
        try:
            self._set_mpc_active(False)
        except Exception:  # noqa: BLE001
            self._mpc_active = False
            self._fwd_set_enabled(False)
        self._fwd_confirm_disabled()
        if self._sp_source is not None:
            # Ownership: an injected setpoint source belongs to the test fixture
            # (same convention as the injected client — see the __init__ docstring
            # around client ownership), so disarm must NOT close it; only close a
            # source the node itself opened.
            if self._sp_source is not self._injected_setpoint_source:
                try:
                    self._sp_source.close()
                except Exception:  # noqa: BLE001
                    pass
            self._sp_source = None

    # ═══════════════════════════════════════════════════════════
    # Stream forwarder process (U6b, I-STREAM-3) — flag `stream_forwarder`: node default OFF, robot launch default ON since 2026-12-06
    # ═══════════════════════════════════════════════════════════
    # With the flag ON the :5557 -> can-bridge forwarding runs in
    # teensy_link/stream_forwarder.py (a child process, no rclpy, no GIL shared with this
    # executor). Every place this node mutates forwarding state is an edge message:
    #   _set_mpc_active 0->1 / 1->0 (+ the two direct `_mpc_active = False` fallbacks)
    #       -> _fwd_set_enabled -> enable / disable
    #   _link_latch.command_allowed() change (_health_check) -> _fwd_link -> link
    #   self._sp_pump.reset()            (reconnect, 0->1 edge)  -> pump_reset
    #   self._sp_pump.restart_torque_ramp() (/recover, /recover_lane) -> torque_ramp
    #   self._sp_pump.set_hand_ff_gain() (param callback)        -> hand_ff
    #   a CONFIRMED firmware disarm (2 heartbeats, _fwd_hold_on_heartbeat) -> hold_clear
    #   a heartbeat STOP record no relayed event covered               -> group_state
    # The three pump calls reach the forwarder through _ForwardedPump, so no call site
    # changed. With the flag OFF every _fwd_* method below is a no-op.

    @staticmethod
    def _plain(v):
        """msgpack-safe copy of a pump kwarg (sequences -> list of floats)."""
        if isinstance(v, (bool, int, float, str)):
            return v
        return [float(x) for x in v]

    def _fwd_stall_file(self) -> str:
        if not bool(self.get_parameter('stall_watchdog').value):
            return ''
        out_dir = str(self.get_parameter('stall_watchdog_dir').value or '')
        if not out_dir:
            import teensy_link as _tl
            out_dir = os.path.join(os.path.dirname(os.path.dirname(
                os.path.abspath(_tl.__file__))), 'temp', 'logs')
        os.makedirs(out_dir, exist_ok=True)
        return os.path.join(out_dir, 'stream_forwarder_stall.txt')

    def _fwd_spawn(self, pdeathsig: bool = True) -> None:
        """Spawn + configure the forwarder. Raises on failure.

        ``pdeathsig=False`` on the respawn-at-arm path: PR_SET_PDEATHSIG follows the
        spawning THREAD, and that path runs on an executor thread that may exit (the
        child would be killed with it). Control-socket EOF and the child's parent-pid
        check still end it when the node dies."""
        from teensy_link.stream_forwarder import ForwarderProcess
        peer = getattr(self._client, '_peer_stream', None) or (p.TEENSY_IP, p.PORT_STREAM)
        fp = ForwarderProcess(
            sub_addr=str(self.get_parameter('stream_forwarder_sub_addr').value),
            teensy_addr=(str(peer[0]), int(peer[1])),
            stall_file=self._fwd_stall_file(),
            extra_args=(['--stall-report-ms', '%g' % (self._stall_ring.threshold_s * 1e3)]
                        + (['--allow-fault-injection'] if self._fwd_fault_inj else [])),
            pdeathsig=bool(pdeathsig),
            event_addr=self._fwd_event_addr())
        self._fwd = fp
        self._sp_pump._notify = self._fwd_send
        self._sp_pump._reset_gen = 0          # the new child counts from 0 too
        with self._fwd_lock:
            self._fwd_dead_logged = False
            self._fwd_enabled_sent = False
            self._fwd_link_sent = None
            self._fwd_stats = None
            self._fwd_seen_forwarded = 0
            self._fwd_seen_dropped = 0
            self._fwd_unreach_since = None
            self._fwd_last_fwd_mono = None
            self._fwd_win.clear()
        cfg = {k: self._plain(v) for k, v in self._sp_pump_kw.items()}
        cfg['hand_ff_gain'] = float(self._sp_pump.hand_ff_gain)   # the live value, not the boot one
        fp.send('config', pump=cfg)
        self._fwd_link(bool(self._link_latch.command_allowed()))

    def _fwd_start_initial(self, pdeathsig: bool = True) -> None:
        """Startup: spawn, and prove it is up (first stats) or refuse to start."""
        try:
            self._fwd_spawn(pdeathsig=pdeathsig)
            fp = self._fwd
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                got = fp.drain_stats()
                if got:
                    self._fwd_apply_stats(got[-1], time.monotonic())
                    break
                if fp.eof or not fp.alive():
                    raise RuntimeError('the forwarder exited during startup')
                time.sleep(0.02)
            else:
                raise RuntimeError('the forwarder sent no stats within 15 s')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(
                'stream_forwarder:=true but the stream forwarder could NOT be started: %r. '
                'REFUSING TO START: there is no silent fallback to the in-process path '
                '(an A/B arm that silently ran the other path is worse than no run).' % (e,))
            try:
                if self._fwd is not None:
                    self._fwd.kill()
            except Exception:  # noqa: BLE001
                pass
            self._fwd = None
            raise RuntimeError('stream_forwarder:=true but the forwarder could not be started: %r' % (e,))
        self._fwd_log_started()

    def _fwd_log_started(self) -> None:
        sched = str((self._fwd_stats or {}).get('sched', '?'))
        if not sched.startswith('FIFO'):
            self.get_logger().warning(
                'stream forwarder is NOT running SCHED_FIFO (scheduling class %s, pid %d): '
                'the forwarding loop can be pre-empted like any normal process; a stall '
                'here is not the GIL, check the box load and the rt priority grant'
                % (sched, self._fwd.pid))
        self.get_logger().info('stream forwarder started (pid %d, %s): :5557 forwarding runs '
                               'in that process, not in this node' % (self._fwd.pid, sched))

    def _fwd_send(self, t: str, **fields) -> bool:
        """One edge message to the forwarder. Never raises, never blocks meaningfully."""
        fp = self._fwd
        if fp is None or fp.eof:
            return False
        try:
            fp.send(t, **fields)
            return True
        except OSError as e:
            # A failed control send is a failed EDGE: say which. The safety-relevant ones
            # (disable, link False) are retried every 10 Hz tick (_fwd_retry_safety_edges).
            self.get_logger().error('stream forwarder control send (%s) FAILED, edge not '
                                    'delivered: %s' % (t, e))
            if (t == 'disable' or (t == 'link' and fields.get('allowed') is False)) \
                    and self._fwd_unreach_since is None:
                self._fwd_unreach_since = time.monotonic()
            return False

    def _fwd_link(self, allowed: bool) -> None:
        """``_link_latch.command_allowed()`` edge -> ``link`` (idempotent)."""
        if self._fwd is None or self._fwd_link_sent == bool(allowed):
            return
        with self._fwd_edge_lock:
            if self._fwd_send('link', allowed=bool(allowed)):
                self._fwd_link_sent = bool(allowed)

    def _fwd_set_enabled(self, on: bool) -> None:
        """``_mpc_active`` edge -> ``enable`` / ``disable`` (idempotent)."""
        if self._fwd is None or self._fwd_enabled_sent == bool(on):
            return
        with self._fwd_edge_lock:
            if on:
                self._fwd_link(bool(self._link_latch.command_allowed()))
            if self._fwd_send('enable' if on else 'disable'):
                self._fwd_enabled_sent = bool(on)

    def _fwd_confirm_disabled(self, timeout_s: float = 0.25) -> None:
        """Bounded wait for the forwarder to report ``enabled == False`` (the in-process
        path joins its thread here, so a frame cannot follow the disarm)."""
        fp = self._fwd
        if fp is None or fp.eof:
            return
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            for s in fp.drain_stats():
                self._fwd_apply_stats(s, time.monotonic())
                if not s.get('enabled'):
                    return
            time.sleep(0.005)
        self.get_logger().warning('stream forwarder did not confirm DISABLED within %.0f ms '
                                  '(a frame may still follow; the firmware gates on mpc_active)'
                                  % (timeout_s * 1e3))

    def _fwd_ensure_running(self) -> tuple:
        """Arm precondition: a live forwarder, respawned here (disarmed) if it died."""
        fp = self._fwd
        if fp is not None and not fp.eof and fp.alive():
            return True, ''
        self.get_logger().warning(
            'stream forwarder is not running; respawning it now at arm, from a DISARMED '
            'state (it is never respawned mid-Attempt)')
        v = self._sp_pump
        self._fwd_base = {'built': int(v.frames_built), 'rejected': int(v.frames_rejected),
                          'without_ff': int(v.frames_without_ff)}
        self._fwd_base_drops = int(self._sp_drops_total)
        try:
            if fp is not None:
                fp.kill()
            self._fwd = None
            self._fwd_start_initial(pdeathsig=False)   # executor thread: PDEATHSIG would follow it
        except Exception as e:  # noqa: BLE001
            return False, 'stream forwarder could not be respawned: %s — refuse to arm' % (e,)
        return True, ''

    def _fwd_check_event_socket(self) -> tuple:
        """Arm precondition (flag on): the forwarder must have bound the STOP_EVENT socket, or the
        operator must have chosen prediction-only (`stream_forwarder_allow_no_events`)."""
        s = self._fwd_stats or {}
        if s.get('event_socket', True) is not False:   # key absent: an injected stats mirror, unknown
            return True, ''
        port = int(self.get_parameter('stream_forwarder_event_port').value)
        if bool(self.get_parameter('stream_forwarder_allow_no_events').value):
            self.get_logger().warning(
                'stream forwarder has NO event socket (UDP port %d could not be bound): the hold runs '
                'on the exhaustion prediction ALONE (stream_forwarder_allow_no_events:=true)' % port)
            return True, ''
        msg = ('stream forwarder has no STOP_EVENT socket (UDP port %d could not be bound): refusing to '
               'arm, the hold would run on prediction alone. Free the port, or set '
               'stream_forwarder_allow_no_events:=true to choose prediction-only deliberately' % port)
        self.get_logger().error(msg)
        return False, msg

    def _fwd_shutdown(self) -> None:
        fp = self._fwd
        if fp is None:
            return
        try:
            self._fwd_send('shutdown')
            if not fp.wait(1.0):
                self.get_logger().warning('stream forwarder did not exit on shutdown; killing it')
        finally:
            try:
                fp.kill()
            except Exception:  # noqa: BLE001
                pass
            self._fwd = None

    def _fwd_poll(self) -> None:
        """Consume the forwarder's stats (non-blocking; 10 Hz timer or any caller)."""
        fp = self._fwd
        if fp is None or not self._fwd_lock.acquire(blocking=False):
            return
        try:
            now = time.monotonic()
            for s in fp.drain_stats():
                self._fwd_apply_stats(s, now)
            self._fwd_retry_safety_edges(fp, now)
            self._fwd_take_stop_events(fp)
            self._fwd_take_ladder_events(fp)
            self._fwd_retry_hold_clear(fp)
            if (fp.eof or not fp.alive()) and not self._fwd_dead_logged:
                self._fwd_dead_logged = True
                # Two call sites, fixed severities (Foxy rcutils caches severity per line).
                if self._mpc_active:
                    self.get_logger().error(
                        'stream forwarder process (pid %d) EXITED / control socket EOF while '
                        'ARMED: the 40 Hz stream is no longer forwarded. Leaving the armed '
                        'state as it is when frames stop (the firmware cover STOP, then its '
                        '250 ms stale-setpoint E-stop, are the safe state). NOT respawning '
                        'mid-Attempt; it is respawned at the next arm from a disarmed state.'
                        % fp.pid)
                else:
                    self.get_logger().warning(
                        'stream forwarder process (pid %d) exited while disarmed; it is '
                        'respawned at the next arm.' % fp.pid)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error('stream forwarder stats error: %r' % (e,),
                                    throttle_duration_sec=5.0)
        finally:
            self._fwd_lock.release()

    def _fwd_retry_safety_edges(self, fp, now: float) -> None:
        """10 Hz: re-send an undelivered ``disable`` / ``link(False)`` (the safety-relevant
        edges). If the child is alive but still unreachable after ``_FWD_UNREACH_KILL_S``,
        kill it: a dead forwarder is the safe state (the firmware STOPs, then E-stops on a
        silent stream), a live one that cannot be told to stop is not. Non-blocking."""
        if fp.eof or not fp.alive():
            return
        failed = None
        with self._fwd_edge_lock:
            pend = []
            if self._fwd_enabled_sent and not self._mpc_active:
                pend.append('disable')
            if self._fwd_link_sent is not False and not self._link_latch.command_allowed():
                pend.append('link')
            for t in pend:
                try:
                    if t == 'disable':
                        fp.send('disable')
                        self._fwd_enabled_sent = False
                    else:
                        fp.send('link', allowed=False)
                        self._fwd_link_sent = False
                except OSError as e:
                    failed = t
                    self.get_logger().error(
                        'stream forwarder control send (%s) FAILED again on retry: %s' % (t, e),
                        throttle_duration_sec=1.0)
        if failed is None:
            self._fwd_unreach_since = None
            return
        if self._fwd_unreach_since is None:
            self._fwd_unreach_since = now
        elif now - self._fwd_unreach_since >= self._FWD_UNREACH_KILL_S:
            self.get_logger().error(
                'stream forwarder (pid %d) is alive but unreachable: the %s edge could not be '
                'delivered for %.0f ms; killing it (a dead forwarder is the safe state: the '
                'firmware STOPs, then E-stops, on a silent stream)'
                % (fp.pid, failed, (now - self._fwd_unreach_since) * 1e3))
            fp.kill()

    def _fwd_apply_stats(self, s: dict, now: float) -> None:
        with self._fwd_lock:
            self._fwd_apply_stats_locked(s, now)

    def _fwd_apply_stats_locked(self, s: dict, now: float) -> None:
        self._fwd_stats = s
        v = self._sp_pump
        b = self._fwd_base
        v.frames_built = b['built'] + int(s.get('frames_built', 0))
        v.frames_rejected = b['rejected'] + int(s.get('frames_rejected', 0))
        v.frames_without_ff = b['without_ff'] + int(s.get('frames_without_ff', 0))
        # Stats built before the forwarder processed our latest pump_reset still carry the
        # old _prev_pos / last_u0: ignore those two (everything else is monotonic or advisory).
        fresh = int(s.get('reset_gen', 0)) >= int(getattr(v, '_reset_gen', 0))
        if fresh:
            pp = s.get('pump_prev_pos')
            v._prev_pos = None if pp is None else list(pp)
        v._ff_frames = int(s.get('ff_frames', 0))
        if s.get('enabled'):
            self._fwd_last_fwd_mono = s.get('last_fwd_mono')
        lg = s.get('loop_gap') or {}
        fmax = float(s.get('fwd_gap_max_ms') or 0.0)
        lmax = float(lg.get('max_ms') or 0.0)
        # GapTracker's idle rule: a spacing >= idle_s is a stream restart, not a gap.
        fmax = fmax if fmax < 1000.0 else 0.0
        lmax = lmax if lmax < 5000.0 else 0.0
        self._fwd_win.append((now, lmax, fmax, int(lg.get('n', 0)), int(s.get('forwarded', 0))))
        for k, val in lg.items():
            if k.startswith('gt'):
                self._fwd_hist[k] = self._fwd_hist.get(k, 0) + int(val)
        if s.get('lat_ms'):
            self._fwd_lat = s['lat_ms']
        ft = int(s.get('forwarded_total', 0))
        delta = ft - self._fwd_seen_forwarded
        if fresh:                      # a stale message's forwards are counted by the next fresh one
            self._fwd_seen_forwarded = ft
        u0 = s.get('last_u0')
        if fresh and delta > 0 and u0 is not None:
            with self._lock:           # /leg_setpoint_echo stash (read by the 100 Hz timer)
                self._last_accepted_u0 = tuple(float(x) for x in u0)
                self._last_accepted_u0_mono = now
                self._last_accepted_u0_seq += delta
        self._note_forwarder_drops(s, now)
        # One INFO line per loop stall, stamped with the stall's OWN end time (recorded in
        # the forwarder), in the in-process line's format: laid against solve times.
        for epoch, gap_ms, fwd_ms in (s.get('stalls') or ())[:_STALL_LOG_LINES_PER_TICK]:
            fwd_txt = '' if fwd_ms is None else ' (forward gap %.1f ms)' % fwd_ms
            self.get_logger().info(
                'forwarder loop stall: gap %.1f ms ending at %.6f%s' % (gap_ms, epoch, fwd_txt))
        if s.get('stalls_lost'):
            self.get_logger().info(
                'forwarder loop stall: %d older event(s) overwritten before they were logged'
                % int(s['stalls_lost']))

    def _note_forwarder_drops(self, s: dict, now: float) -> None:
        """The drain-drop WARN, from the forwarder's ``last_drop`` (same text and rate
        limit as ``_note_setpoint_drops``)."""
        try:
            dt = int(s.get('dropped_total', 0))
            delta = dt - self._fwd_seen_dropped
            self._fwd_seen_dropped = dt
            self._sp_drops_total = getattr(self, '_fwd_base_drops', 0) + dt
            if delta <= 0:
                return
            ld = s.get('last_drop') or {}
            n = int(ld.get('n') or delta)
            self._sp_last_drop = (now, n, ld.get('seq_first'), ld.get('seq_last'),
                                  ld.get('lag_ms'), ld.get('fwd_seq'), ld.get('fwd_lag_ms'))
            if not self._mpc_active:
                return
            if now - self._sp_drop_warn_mono < 1.0:
                self._sp_drop_suppressed += delta
                return
            more = self._sp_drop_suppressed + max(0, delta - n)
            self._sp_drop_warn_mono = now
            self._sp_drop_suppressed = 0
            self.get_logger().warning(self._drop_warn_text(
                n, ld.get('seq_first'), ld.get('seq_last'), ld.get('stamp_us'),
                ld.get('lag_ms'), ld.get('fwd_seq'), ld.get('fwd_lag_ms'),
                self._sp_drops_total, more))
        except Exception:  # noqa: BLE001 -- diagnostic only
            return

    def _fwd_gap_snapshot(self, now: float):
        """(forward, loop) GapStats over the last 1 s of forwarder windows."""
        with self._fwd_lock:
            w = self._fwd_win
            while w and w[0][0] < now - 1.0:
                w.popleft()
            if not w:
                return EMPTY_STATS, EMPTY_STATS
            lmax = max(x[1] for x in w)
            fmax = max(x[2] for x in w)
            ln = sum(x[3] for x in w)
            fn = sum(x[4] for x in w)
        # p99 is not carried by the stats (max per 100 ms window); the max stands in for it.
        return GapStats(fn, fmax, fmax), GapStats(ln, lmax, lmax)

    def _fwd_open_gap_ms(self, now_mono: float) -> float:
        """Time since the last forward (ms) for the STOP verdict: the in-process tracker
        with the flag off; the forwarder's reported last-forward time (CLOCK_MONOTONIC is
        shared between processes) with it on. 0.0 before the first forward of an arm."""
        if self._fwd is None:
            return self._fwd_gap.open_gap_ms(now_mono)
        with self._fwd_lock:
            last = self._fwd_last_fwd_mono
        return 0.0 if last is None else max(0.0, (now_mono - float(last)) * 1e3)

    def _fwd_link_status_values(self) -> list:
        """The forwarder's additive /link_status keys (flag on only)."""
        with self._fwd_lock:
            s = self._fwd_stats or {}
            lat = self._fwd_lat or {}
            hist = dict(self._fwd_hist)
        fp = self._fwd

        def f(x, fmt='%.1f'):
            return 'n/a' if x is None else fmt % x
        kv = [
            KeyValue(key='stream_forwarder', value='1'),
            KeyValue(key='fwd_alive', value=str(int(bool(fp is not None and not fp.eof
                                                         and fp.alive())))),
            KeyValue(key='fwd_pid', value=str(fp.pid if fp is not None else 0)),
            KeyValue(key='fwd_sched', value=str(s.get('sched', 'n/a'))),
            KeyValue(key='fwd_seq', value=str(int(s.get('setpoint_seq', 0)))),
            KeyValue(key='fwd_enabled', value=str(int(bool(s.get('enabled'))))),
            KeyValue(key='fwd_drops_total', value=str(int(self._sp_drops_total))),
            KeyValue(key='fwd_rejected_total', value=str(int(s.get('rejected_total', 0)))),
            KeyValue(key='fwd_send_errors_total', value=str(int(s.get('send_errors_total', 0)))),
            KeyValue(key='fwd_loop_gap_max_ms', value=f'{self._gap_snap[1].max_ms:.1f}'),
            KeyValue(key='fwd_fwd_gap_max_ms', value=f'{self._gap_snap[0].max_ms:.1f}'),
            KeyValue(key='fwd_lat_min_ms', value=f(lat.get('min'))),
            KeyValue(key='fwd_lat_p50_ms', value=f(lat.get('p50'))),
            KeyValue(key='fwd_lat_max_ms', value=f(lat.get('max'))),
        ]
        # FW 56 hold (stream_hold.HoldLogic.stats via the forwarder's stats)
        ha = s.get('hold_active') or [False, False]
        ev2h = s.get('hold_ev_to_hold_ms') or {}
        kv += [
            KeyValue(key='fwd_hold_active_hand', value=str(int(bool(ha[1])))),
            KeyValue(key='fwd_hold_active_legs', value=str(int(bool(ha[0])))),
            # active = held OR pending; pending = stopped with the final unknown, frames withheld
            KeyValue(key='fwd_hold_pending_hand', value=str(int(bool((s.get('hold_pending') or [0, 0])[1])))),
            KeyValue(key='fwd_hold_pending_legs', value=str(int(bool((s.get('hold_pending') or [0, 0])[0])))),
            KeyValue(key='fwd_hold_events_nonfinite', value=str(int(s.get('hold_events_nonfinite', 0)))),
            KeyValue(key='fwd_hold_events_rx', value=str(int(s.get('hold_events_rx', 0)))),
            KeyValue(key='fwd_hold_frames', value=str(int(s.get('hold_frames', 0)))),
            # arm edges that dropped a hold, stop or pending group (BUG-182 fix; the bench probe's record)
            KeyValue(key='fwd_hold_arm_releases', value=str(int(s.get('hold_arm_releases', 0)))),
            KeyValue(key='fwd_hold_ev_to_hold_ms_max', value=f(ev2h.get('max'))),
            KeyValue(key='fwd_hold_predicted', value=str(int(s.get('hold_predicted_activations', 0)))),
            KeyValue(key='fwd_fault_injection', value=str(int(bool(self._fwd_fault_inj)))),
            KeyValue(key='fwd_fault_delays', value=str(int(s.get('fault_delays', 0)))),
            KeyValue(key='fwd_fault_refused', value=str(int(s.get('fault_refused', 0)))),
            KeyValue(key='fwd_event_socket', value=str(int(bool(s.get('event_socket'))))),
        ]
        for e in (5, 10, 25, 50):
            kv.append(KeyValue(key='fwd_loop_gap_gt%d' % e,
                               value=str(int(hist.get('gt%d' % e, 0)))))
        return kv

    # ── FW 56 hold glue (I-STREAM-2 proposed; teensy_link/stream_hold.py) ──────────────────────
    # The forwarder holds a lane group the firmware STOPPED at the stop's final position. A hold
    # lives at most one armed period: the forwarder releases EVERY hold at its own ENABLE edge and
    # ignores any stop whose entry precedes that edge (HoldLogic.arm_edge; bench 2026-12-05: the
    # firmware's disarm-edge STOP can land after this node's hold_clear cutoff, and was then held
    # into the next arm). It also releases, on `hold_clear {arm_wall_us}`, a hold begun before that
    # instant. This node sends hold_clear once per CONFIRMED firmware DISARM: two consecutive heartbeats with bit 3
    # (MPC_ACTIVE) clear while this node is disarmed too (_mpc_active false, so the forwarder is
    # disabled and sends nothing). The hold exists to stop the plan walking away from a stopped
    # group WHILE ARMED; once the firmware's output is off no frame can move anything, and the next
    # arm then runs exactly the FW 53 arm path: the forwarder forwards the emitter's frames and the
    # firmware's output-enable rise (leg_interp.cpp `out_en && !s_output_enabled_prev`) resets both
    # scheduled groups and the bit-15 latch and slews from the live encoder. Releasing AFTER the
    # re-arm would let the firmware open its output on a pure (fully committed) hold frame and spend
    # that slew on it, so the emitter's first frame would be promoted as a step; arm_edge runs in the
    # forwarder's ENABLE handler, before any frame of the new period, for the same reason.
    # release instant = time.time() at the second disarmed heartbeat's receipt: CLOCK_REALTIME, the
    # domain HoldLogic stamps hold_since with (the forwarder's time.time()). Never on a RESUME event,
    # never on the node's request alone, never while the firmware is armed; a re-arm faster than two
    # disarmed heartbeats is released by the forwarder's enable edge all the same (one WARN,
    # _fwd_hold_on_arm).

    def _fwd_event_addr(self):
        """(host, port) of the forwarder's STOP_EVENT socket: the host the link client binds
        (TeensyLinkClient bind_host) and the generated PORT_EVENT (parameter override for tests)."""
        host = getattr(self._client, '_bind_host', None)
        if host is None:
            return None                       # an injected client with no bind host: child default
        return (str(host), int(self.get_parameter('stream_forwarder_event_port').value))

    def _fwd_hold_on_heartbeat(self, hb) -> None:
        """RX thread, every HeartbeatT2J (flag on only). Non-blocking: one MSG_DONTWAIT send at most.

        Release rule: TWO consecutive heartbeats with bit 3 (MPC_ACTIVE) clear while this node is
        disarmed too (``_mpc_active`` false: the forwarder is disabled and sends nothing).
        The release instant is the second heartbeat's receipt, time.time() = CLOCK_REALTIME, the
        domain HoldLogic stamps ``hold_since`` with."""
        fp = self._fwd
        if fp is None:
            return
        flags = int(hb.flags)
        with self._fwd_edge_lock:
            if not (flags & _T2J_FLAG_MPC_ACTIVE):
                self._hc_disarm_run += 1
                if (self._hc_disarm_run >= 2 and not self._mpc_active
                        and not self._hc_sent_this_disarm):
                    self._hc_sent_this_disarm = True
                    self._hc_pending = int(time.time() * 1_000_000)
                    self._fwd_deliver_hold_clear(fp)
            else:
                self._hc_disarm_run = 0       # the firmware is armed: never a release
                self._hc_sent_this_disarm = False
                self._hc_pending = None
            self._fwd_group_state(fp, hb, flags)

    def _fwd_hold_any_active(self) -> bool:
        s = self._fwd_stats or {}
        return any(bool(x) for x in (s.get('hold_active') or ()))

    def _fwd_hold_on_arm(self) -> None:
        """The node's 0->1 arm edge (flag on). A hold the confirmed-disarm hold_clear did not
        release (a re-arm faster than two disarmed heartbeats) is released by the forwarder's own
        enable edge (HoldLogic.arm_edge); one WARN, because the firmware may not have seen the disarm."""
        with self._fwd_edge_lock:
            released = self._hc_released_since_disarm
            self._hc_released_since_disarm = False
            self._hc_pending = None           # an unsent clear for a disarm that is over
            self._gs_owed = [None, None]      # a stop record owed from BEFORE this arm is over too
            if not released and self._fwd_hold_any_active():
                self.get_logger().warning(
                    'armed while the stream forwarder is still HOLDING a lane group: the re-arm '
                    'came before two disarmed heartbeats confirmed the firmware disarm. The '
                    'forwarder releases the hold at this arm edge; if the firmware never saw the '
                    'disarm its stopped group refuses the new frames. Disarm and re-arm '
                    '(/recover_lane) if the lane does not play.')

    def _fwd_deliver_hold_clear(self, fp) -> None:
        """Send the owed hold_clear (caller holds _fwd_edge_lock). A failed send stays owed."""
        arm = self._hc_pending
        if arm is None or fp.eof:
            return                            # a dead forwarder holds nothing; a respawn starts clean
        try:
            fp.send('hold_clear', arm_wall_us=int(arm))
        except OSError as e:
            self.get_logger().error(
                'stream forwarder control send (hold_clear) FAILED, retried on the 10 Hz tick '
                '(the hold stays until it lands): %s' % (e,), throttle_duration_sec=1.0)
            return
        self._hc_pending = None
        self._hc_released_since_disarm = True
        self._gs_owed = [None, None]          # records owed before the confirmed disarm must not follow it
        self._hc_sent = (self._hc_sent + [int(arm)])[-16:]
        self.get_logger().info(
            'stream forwarder hold_clear sent: two consecutive disarmed heartbeats with the node '
            'disarmed; holds begun before %.6f are released' % (arm / 1e6))

    def _fwd_retry_hold_clear(self, fp) -> None:
        """10 Hz: an owed hold_clear is re-sent while the node is disarmed (dropped on an arm)."""
        with self._fwd_edge_lock:
            if self._hc_pending is None:
                return
            if self._mpc_active:
                self._hc_pending = None
                return
            if fp.eof or not fp.alive():
                return
            self._fwd_deliver_hold_clear(fp)

    def _fwd_group_state(self, fp, hb, flags: int) -> None:
        """Heartbeat-derived lane-group state -> `group_state` (caller holds _fwd_edge_lock).

        The HeartbeatT2J carries NO per-group phase and no stop curve: only the global bit-15 latch,
        global counters and one STOP record per group (sr_seq / sr_entry_wall_us; exhaustion C1/C2
        stops only). So the one thing sent is phase 'stop' (no curve: HoldLogic withholds the group,
        it cannot build a hold) for a NEW record that no relayed STOP_EVENT of that group covers
        _FWD_GS_EVENT_GRACE_US after its entry, i.e. a stop whose events were lost. Never 'play' /
        'off' (they would refute a stop the heartbeat cannot see), never 'latched' (bit 15 is not
        per group; sent as 'latched_any', which HoldLogic ignores). snap_wall_us is the heartbeat's
        own t_teensy_us (bridge wall clock = Jetson CLOCK_REALTIME once TIME_SYNCED), not send time."""
        if not (flags & _T2J_FLAG_TIME_SYNCED):
            return
        now_us = int(time.time() * 1_000_000)
        for g in (0, 1):
            seq = int(hb.sr_seq[g])
            prev = self._gs_seen_seq[g]
            self._gs_seen_seq[g] = seq
            if prev is None or seq < prev:
                self._gs_owed[g] = None       # baseline (records from before we looked) / bridge reboot
                continue
            if seq != prev and seq != 0:
                self._gs_owed[g] = (seq, int(hb.sr_entry_wall_us[g]))
            owed = self._gs_owed[g]
            if owed is None:
                continue
            if self._fwd_ev_newest_edge_us[g] >= owed[1] - _FWD_EV_COVER_US:
                self._gs_owed[g] = None       # an event of this group reached the forwarder
                continue
            if now_us - owed[1] < _FWD_GS_EVENT_GRACE_US:
                continue                      # its events may still be on the 10 Hz relay
            try:
                fp.send('group_state', group=g, phase='stop', snap_wall_us=int(hb.t_teensy_us),
                        sr_seq=owed[0], sr_entry_wall_us=owed[1],
                        latched_any=bool(flags & _T2J_FLAG_SCHED_HOLD_LATCHED))
            except OSError:
                continue                      # stays owed: the next heartbeat retries
            self._gs_owed[g] = None
            self.get_logger().warning(
                'firmware STOP record #%d (%s) had no STOP_EVENT at the forwarder %.0f ms after '
                'its entry: told the forwarder the group is stopped (it withholds that group '
                'until the next arm edge)' % (owed[0], _FWD_EV_GROUP_NAME[g],
                                              (now_us - owed[1]) / 1e3))

    def _fwd_take_stop_events(self, fp) -> None:
        """10 Hz: the forwarder's relayed STOP_EVENTs -> one WARN per ev_seq + the per-group
        newest edge (group_state's coverage test). Diagnostic: never raises."""
        for m in fp.take_stop_events():
            try:
                rec = _stop_event.decode_stop_event_frame(bytes(m.get('raw') or b''))
            except Exception:  # noqa: BLE001 -- the forwarder already counted it
                continue
            g = int(rec.group)
            if g not in (0, 1):
                continue
            edge_us = int(rec.entry_wall_us) + (int(rec.isr_mono_us) - int(rec.entry_mono_us))
            rx_us = int(m.get('rx_wall_us') or time.time() * 1_000_000)
            with self._fwd_edge_lock:
                if edge_us > self._fwd_ev_newest_edge_us[g]:
                    self._fwd_ev_newest_edge_us[g] = edge_us
            if not self._fwd_ev_dedup.accept(rec):
                continue                      # a repeat copy (+2 / +5 ms) of a logged edge
            self._fwd_ev_logged += 1
            final = ' '.join('%.3f' % rec.final_p[i] for i in rec.axes)
            self.get_logger().warning(
                'firmware STOP_EVENT #%d %s %s: entry %.6f, final [%s] rev, latched %d, '
                'event->forwarder %.1f ms' % (
                    rec.ev_seq, _FWD_EV_GROUP_NAME[g], rec.kind.name, rec.entry_wall_us / 1e6,
                    final, int(rec.latched), (rx_us - edge_us) / 1e3))

    def _fwd_take_ladder_events(self, fp) -> None:
        """10 Hz: the forwarder's relayed LADDER_EVENTs -> one ERROR line per ev_seq (the
        +2 / +5 ms repeats are dropped). Diagnostic: never raises."""
        with self._ladder_ev_lock:
            try:
                events = fp.take_ladder_events()
            except AttributeError:      # a forwarder build without the relay
                return
            for m in events:
                try:
                    rec = _ladder_event.decode_ladder_event_frame(bytes(m.get('raw') or b''))
                except Exception:  # noqa: BLE001 -- the forwarder already counted it
                    continue
                if not self._ladder_ev_dedup.accept(rec):
                    continue
                self._ladder_ev_logged += 1
                self._ladder_ev_recent.append((self._ladder_ev_logged, rec))
                self._last_ladder_event = rec
                self._last_ladder_event_mono = time.monotonic()
                if (rec.ladder == _ladder_event.LadderId.ACTIVATE
                        and rec.kind in _ladder_event.ABNORMAL_END_KINDS):
                    # Arming is refused until an ACTIVATE ends cleanly (U7b).
                    self._activate_abnormal = _ladder_event.ladder_end_text(rec)
                self.get_logger().error(_ladder_event.describe_ladder_event(rec))

    def _svc_set_setpoint_output(self, request, response):
        """SetBool: arm (true) / disarm (false) the 40 Hz setpoint downlink."""
        # Both branches cancel a running /recover_lane: the operator or the
        # orchestrator (its real-fault disarm and A2 arm come through here) wins.
        self._cancel_lane_recovery('set_setpoint_output')
        if bool(request.data):
            ok, msg = self._arm_setpoint_output()
            response.success = ok
            response.message = msg
            if not ok:
                self.get_logger().warning(f'setpoint output NOT armed: {msg}')
        else:
            self._stop_setpoint_output()
            response.success = True
            response.message = 'setpoint output disabled (mpc_active=0)'
        return response

    def _arm_setpoint_output(self) -> tuple:
        """Run the arming preconditions; on all-pass, stream-then-arm.

        Returns ``(ok, message)``. The message carries the reject reason on
        failure (surfaced in the service response AND logged) so an operator sees
        exactly which precondition blocked the arm.

        Serialized by ``_arm_lock``: the service moved to the Reentrant group
        (so its 0.5 s frame-wait can't starve the telemetry timers), which
        removed the implicit mutual exclusion — two overlapping arms (a manual
        operator call racing an orchestrator auto-arm retry) would both pass
        the ``_mpc_active`` check and double-start the ingest thread.
        """
        if not self._arm_lock.acquire(blocking=False):
            return False, 'an arm attempt is already in progress — retry'
        try:
            return self._arm_setpoint_output_locked()
        finally:
            self._arm_lock.release()

    def _arm_setpoint_output_locked(self) -> tuple:
        if self._mpc_active:
            return True, 'setpoint output already enabled'

        # (00) FW 57: the board's bus role map must match this tree's table
        # (can_bus.bridge_roles). Checked first: nothing else matters if the
        # firmware drives the Legs on a different controller than the looms.
        if self._bridge_role_mismatch:
            return False, self._bridge_role_mismatch

        # (0) U6b: the forwarder process must be alive. A dead one is respawned HERE,
        # from a disarmed state, never mid-Attempt; a respawn that fails refuses the arm.
        if self._stream_fwd_on:
            ok, why = self._fwd_ensure_running()
            if not ok:
                return False, why
            ok, why = self._fwd_check_event_socket()
            if not ok:
                return False, why

        # (a) Teensy link up + a fresh heartbeat (never arm onto a dead/silent link).
        age_us = self._link_age_us()
        if age_us is None or age_us > self._heartbeat_timeout_s * 1e6:
            return False, ('Teensy link down / no fresh heartbeat — refuse to arm '
                           '(never command a dead link)')
        if not self._link_latch.command_allowed():
            return False, 'Teensy link latched lost — refuse to arm'

        # (a2) The Teensy guard must not already be faulted. A latched E-STOP
        # silently DISCARDS leg output, so without this check the arm reports
        # "setpoint output ENABLED (armed)" onto a robot that cannot move — the
        # 40 Hz stream flows, setpoints_sent climbs, setpoints_rejected stays 0,
        # and nothing happens. That exact false-success cost a bench session on
        # 2026-07-09. The other preconditions cannot catch it: they check link
        # freshness, stream freshness, and u0-vs-encoder, none of which depend on
        # the guard latch.
        with self._lock:
            hb = self._latest_heartbeat
        if hb is not None and int(hb.fault_state) != int(FaultState.NONE):
            name = _enum_name(FaultState, int(hb.fault_state))
            return False, (
                f'Teensy guard fault latched (fault_state={name}) — refuse to arm; '
                f'leg output is suppressed until it is cleared. Recover with: '
                f'ros2 service call /clear_errors std_srvs/srv/Trigger')

        # (a3) No deactivate mid-flight. An arm landing during the descent would
        # hand the descending legs to the setpoint stream partway down (and the
        # early-descent u0 can still be within the 0.25 rev tolerance, so
        # precondition (c) alone does not cover it).
        if self._deactivate_in_progress:
            return False, ('deactivate in progress — refuse to arm mid-descent; '
                           'retry once the stow completes')
        # (a4) No guard-recovery hand park mid-flight (2026-09-23): the park's
        # single-axis ACTIVATE is rejected by the firmware under an armed
        # stream, and arming under it would hand a moving hand to a stream
        # whose last knot is wherever the latch left it.
        if self._recovery_park_in_progress:
            return False, ('guard-recovery hand park in progress — refuse to '
                           'arm until it completes; retry')
        # (a5) No arm under a hand-jam recovery or its held terminal: the
        # firmware refuses HAND_MOVE_TO under an armed stream, and a stream
        # would drag a hand raised off a ball back down onto it.
        if self._hand_jam_hold or self._hand_jam_busy:
            return False, (f'hand-jam recovery holds the hand ({self._hand_jam_status}) '
                           f'— refuse to arm; /recover first')
        # (a6) FW 57 (U7b): no arm while a firmware ladder runs or after an ACTIVATE that
        # ended abnormally. The can-bridge refuses the arm itself while a ladder owns a
        # drive and suppresses the stream while one runs (2026-12-07: 8.6 s of silence).
        refusal = self._ladder_arm_refusal(hb)
        if refusal is not None:
            return False, refusal

        # (b) a fresh setpoint frame on :5557 within 0.5 s (is trajectory_node up?).
        source, created_here = self._acquire_setpoint_source()
        if source is None:
            return False, 'could not open the :5557 setpoint source'
        try:
            frame = None
            deadline = time.time() + 0.5
            while time.time() < deadline:
                frame = source.recv_latest()
                if frame is not None:
                    break
                time.sleep(0.02)
            if frame is None:
                if created_here:
                    source.close()
                return False, ('no setpoint frame on :5557 within 0.5 s — is '
                               'trajectory_node running and streaming?')

            # Derive u0 exactly as the production pump would (rejects a malformed
            # frame, and guarantees the frame we arm on is itself pump-acceptable).
            # torque_ff_enabled is mirrored so the ACCEPTANCE decision matches the
            # production pump's — with the FF on, a malformed torque_Nm is a reject,
            # and we must not arm on a frame the production pump would refuse.
            probe = SetpointPump(mm_to_rev=hw.GEOM_MM_TO_REV, num_legs=p.NUM_LEGS,
                                 # Hand gate mirrored from the config chain for the
                                 # same reason as torque_ff_enabled: the ACCEPTANCE
                                 # decision must match the production pump's.
                                 max_step_hand_rev=(
                                     float(hw.JB_TRAJ_HAND_VEL_LIMIT_RPS)
                                     * float(hw.JB_TRAJ_KNOT_DT_S)),
                                 knot_dt_s=float(hw.JB_TRAJ_KNOT_DT_S),
                                 torque_ff_enabled=bool(hw.DYNAMICS_TORQUE_FF_ENABLED))
            sp, reason = probe.build(frame, 0)
            if sp is None:
                if created_here:
                    source.close()
                return False, (f'setpoint frame not pump-acceptable: '
                               f'{reason or "no position command"}')
            u0 = sp.u0

            # (c) u0 within _ARM_U0_TOL_REV of every leg's live pos_estimate.
            with self._lock:
                telem = self._latest_telemetry
            if telem is None:
                if created_here:
                    source.close()
                return False, 'no telemetry yet — cannot verify u0 vs encoder'
            ok, why = self._u0_within_encoder_tol(u0, telem.pos_rev,
                                                  _ARM_U0_TOL_REV)
            if not ok:
                if created_here:
                    source.close()
                return False, (f'{why} — non-finite or mismatched encoder — refuse '
                               'to arm (would risk MAX_DEVIATION E-STOP)')

            # (c2) Hand lane (R1: one hand master, no mastery latch). Arming
            # always hands the interp's 7th lane a live hand whenever the
            # frame carries one, so a hand-bearing frame joins the same
            # stream-then-arm contract as the legs:
            #   * the hand ODrive must be brought to CLOSED_LOOP +
            #     POSITION/PASSTHROUGH BEFORE mpc_active is raised — a hand
            #     left IDLE would silently swallow the streamed lane (the
            #     idle-axis trap: an IDLE ODrive ignores every set_input_pos
            #     and is backdrivable, so a bad preamble looks like a healthy
            #     hold — logbook/2026-09-04-fw17-hand-sitting-unflashed-idle-axis.md);
            #   * a hand-bearing frame's u0[6] must sit within the hand's own
            #     arm tolerance of the live hand encoder (quarter of
            #     MAX_DEVIATION_HAND_REV — never the leg 0.25).
            frame_has_hand = bool(int(sp.flags) & FLAG_HAS_HAND)
            if frame_has_hand:
                d = abs(float(sp.u0[6]) - float(telem.pos_rev[6]))
                if not (d <= _ARM_U0_HAND_TOL_REV):
                    if created_here:
                        source.close()
                    return False, (
                        f'hand u0 {float(sp.u0[6]):.3f} rev vs encoder '
                        f'{float(telem.pos_rev[6]):.3f} rev = {d:.3f} rev '
                        f'(> {_ARM_U0_HAND_TOL_REV} rev) — refuse to arm the '
                        f'streamed hand lane (would risk the hand deviation '
                        f'guard / a lead-clamped lurch)')
                # FW 52 (BUG-99 D1): the bridge refuses CLOSED_LOOP and a mode
                # change while IT is Armed, and a disarm reaches it only on the next
                # heartbeat tick: a re-arm within ~100-200 ms of a disarm would meet
                # the stale bit. Wait for the bridge to report disarmed (at once in
                # the normal case), then send the preamble.
                if not self._wait_wire_disarmed(1.0):
                    if created_here:
                        source.close()
                    return False, ('the can-bridge still reports Armed (T2J bit 3) 1 s after '
                                   'the last disarm: refuse to arm (FW 52 refuses the Hand '
                                   'CLOSED_LOOP preamble while Armed)')
                ok1, m1, _ = self.teensy_set_axis_state(
                    _HAND_AXIS, proto.ODRIVE_STATES['CLOSED_LOOP'])
                ok2, m2, _ = (self.teensy_set_controller_mode(
                    _HAND_AXIS, proto.ODRIVE_CONTROL_MODES['POSITION'],
                    proto.ODRIVE_INPUT_MODES['PASSTHROUGH'])
                    if ok1 else (False, 'skipped (set_state failed)', b''))
                if not (ok1 and ok2):
                    if created_here:
                        source.close()
                    return False, ('hand arming preamble failed: '
                                   + '; '.join(m for okx, m in ((ok1, m1), (ok2, m2))
                                               if not okx))
        except Exception as e:  # noqa: BLE001 — arming must never crash the node
            if created_here:
                try:
                    source.close()
                except Exception:  # noqa: BLE001
                    pass
            return False, f'arming check error: {e}'

        # TOCTOU re-check: the frame-wait above is up to 0.5 s — a deactivate
        # that STARTED during it would fire its TRAP_TRAJ believing the wire
        # disarmed, and arming now would land the stream mid-descent (the exact
        # hazard precondition (a3) exists to prevent).
        if self._deactivate_in_progress:
            if created_here:
                try:
                    source.close()
                except Exception:  # noqa: BLE001
                    pass
            return False, ('deactivate started during the arm pre-check — '
                           'refuse to arm mid-descent; retry once the stow '
                           'completes')

        # FW 57 (U7b) TOCTOU: a ladder that started during the frame-wait refuses too.
        with self._lock:
            hb_now = self._latest_heartbeat
        refusal = self._ladder_arm_refusal(hb_now)
        if refusal is not None:
            if created_here:
                try:
                    source.close()
                except Exception:  # noqa: BLE001
                    pass
            return False, refusal

        # All preconditions met — stream-then-arm using the SAME source the check
        # observed (so the ingest thread continues from the confirmed stream).
        self._start_setpoint_output(source)
        return True, ('setpoint output ENABLED (armed): fresh stream confirmed, '
                      f'u0 within {_ARM_U0_TOL_REV} rev of every encoder')

    def _u0_within_encoder_tol(self, u0, pos_rev, tol) -> tuple:
        """Return ``(ok, reason)``: every leg's ``u0`` within ``tol`` rev of its
        encoder ``pos_rev``. NaN-safe — ``not (d <= tol)`` rejects a non-finite
        encoder (``d > tol`` would PASS a NaN, since every NaN comparison is False).
        Tolerance-agnostic, so it is shared by the arming pre-check (``_ARM_U0_TOL_REV``,
        0.25 rev) and /recover's convergence verify (``_RECOVER_U0_TOL_REV``, the tighter
        0.03 rev) — each passes its own ``tol`` (FIX 3)."""
        for i in range(p.NUM_LEGS):
            d = abs(float(u0[i]) - float(pos_rev[i]))
            if not (d <= tol):
                return False, (f'leg {i} u0 {float(u0[i]):.3f} rev vs encoder '
                               f'{float(pos_rev[i]):.3f} rev = {d:.3f} rev '
                               f'(> {tol} rev)')
        return True, ''

    def _verify_streamed_u0_converged(self, tol, timeout_s, abort_check=None) -> tuple:
        """Poll until the streamed u0 is within ``tol`` rev of every live encoder, or
        ``timeout_s`` elapses. Returns ``(ok, reason)`` (FIX 3).

        This WAITS for trajectory_node's profiled descent to converge — u0 walks down
        onto the encoder over ~0.5-3 s (each 40 Hz knot inside the pump gate), so a
        single sample would race the still-descending command; the poll re-reads until
        it lands. Sources u0 from ``self._sp_pump._prev_pos`` — the exact LAST frame
        the bridge sent to the Teensy, which is what the firmware MAX_DEVIATION guard
        compares against — rather than re-reading the :5557 stream, so it never races
        the live setpoint-ingest thread during armed recovery. Reuses the same NaN-safe
        per-leg comparison as the arming pre-check (``_u0_within_encoder_tol``).

        ``abort_check`` (``/recover_lane`` only; None everywhere else) is polled
        each iteration and raises ``_ConvergeAborted`` to unwind the wait.
        """
        deadline = time.monotonic() + timeout_s
        last = 'no setpoint frame built yet'
        while True:
            if abort_check is not None:
                abort_check()
            self._fwd_poll()                  # flag on: refresh the mirror's _prev_pos (no-op off)
            u0 = self._sp_pump._prev_pos      # last accepted u0 (None until first send)
            with self._lock:
                telem = self._latest_telemetry
            if telem is None:
                last = 'no telemetry — cannot verify u0 vs encoder'
            elif u0 is None:
                last = 'no setpoint frame built yet (is the stream armed + flowing?)'
            else:
                ok, why = self._u0_within_encoder_tol(u0, telem.pos_rev, tol)
                if ok:
                    return True, ''
                last = why
            if time.monotonic() >= deadline:
                return False, last
            time.sleep(0.02)

    def _converge_command_onto_measured(self, abort_check=None) -> tuple:
        """Steps 1-3 of ``/recover``, shared with ``/recover_lane`` (2026-10-13).

        Ask trajectory_node for a PROFILED DESCENT onto the measured encoder
        (``trajectory/reseed_from_measured``), then WAIT until the streamed u0 is
        within ``_RECOVER_U0_TOL_REV`` of every live encoder, re-descending up to
        ``_RECOVER_MAX_RESEED_ATTEMPTS`` times (see ``_svc_recover`` for why each
        step exists). Fires nothing on the wire itself: no clear, no disarm.

        Returns ``(ok, why, kind)``. ``kind`` is one of ``ok``, ``unavailable``
        (the reseed service is not ready: trajectory_node down), ``timeout``,
        ``error``, ``refused``, ``not_converged`` or ``aborted``. ``why`` is the
        reason WITHOUT a caller-specific suffix, so ``/recover`` composes its
        messages byte-identically to before the extraction. ``abort_check`` is
        a callable that raises ``_ConvergeAborted(why)`` to stop early; it is
        polled in both bounded waits. ``/recover`` passes None.
        """
        last_why = 'descent not yet attempted'
        try:
            for _attempt in range(_RECOVER_MAX_RESEED_ATTEMPTS):
                # 1. (Re-)install a profiled descent onto the CURRENT measured
                #    encoder. Re-sampling each attempt is load-bearing: a descent
                #    onto a stale snapshot leaves u0 off the live (drifted)
                #    encoder; a fresh reseed chases the settling leg.
                if not self._reseed_client.service_is_ready():
                    return (False, 'trajectory/reseed_from_measured unavailable '
                            '(trajectory_node down)', 'unavailable')
                try:
                    future = self._reseed_client.call_async(Trigger.Request())
                    deadline = time.monotonic() + _RECOVER_RESEED_TIMEOUT_S
                    while not future.done() and time.monotonic() < deadline:
                        if abort_check is not None:
                            abort_check()
                        time.sleep(0.02)
                    if not future.done():
                        return (False, 'trajectory_node reseed timed out '
                                f'(> {_RECOVER_RESEED_TIMEOUT_S:.0f} s)', 'timeout')
                    reseed = future.result()
                except _ConvergeAborted:
                    raise
                except Exception as e:  # noqa: BLE001 — recovery must never crash the node
                    return False, f'reseed call error: {e}', 'error'
                if not getattr(reseed, 'success', False):
                    # A reseed refusal (stale telemetry / not streaming) will not be
                    # cured by retrying — refuse now rather than burn the budget.
                    return (False, 'trajectory_node reseed refused: '
                            f'{getattr(reseed, "message", "unknown")}', 'refused')
                # 2. WAIT for the descent to walk u0 onto every LIVE encoder (it
                #    collapses over ~0.5-3 s, not in one frame).
                ok, last_why = self._verify_streamed_u0_converged(
                    _RECOVER_U0_TOL_REV, self._recover_verify_timeout_s,
                    abort_check=abort_check)
                if ok:
                    return True, '', 'ok'
                # 3. Plateaued off the live encoder — loop to re-descend onto the
                #    now-current encoder (bounded retries).
        except _ConvergeAborted as e:
            return False, str(e), 'aborted'
        return (False,
                'reseed done but the profiled descent did not converge u0 onto the '
                f'encoder within {self._recover_verify_timeout_s:.1f}s × '
                f'{_RECOVER_MAX_RESEED_ATTEMPTS} attempts ({last_why})',
                'not_converged')

    def _svc_recover(self, req, res, *, park_hand=True):
        """``/recover`` (Trigger, FIX 3): one-call recovery from a latched Teensy guard.

        The 2026-07-10 stuttering-stroke runaway left the streamed u0 diverged
        ~0.5+ rev from the frozen encoder, so every bare /clear_errors re-latched
        MAX_DEVIATION within one 10 Hz fault tick. This does the recovery in the ONLY
        order that survives, ARMED through the clear (mpc_active stays 1 — stopping
        the stream while latched would trip SETPOINT_STALE at 250 ms):
          1. ask trajectory_node to install a PROFILED DESCENT that walks the
             commanded u0 down onto the frozen encoder
             (``trajectory/reseed_from_measured``);
          2. WAIT (bounded) for that descent to converge — poll the pump's last-built
             u0 until it is within ``_RECOVER_U0_TOL_REV`` (0.03 rev) of every live
             encoder — so the clear cannot re-trip OR jolt at re-enable;
          3. if it plateaus above tol (the descent converged onto a STALE encoder
             snapshot while the leg drifted on during suppression — the Event-1
             −0.102 rev plateau), RE-INSTALL onto the now-current encoder and re-wait,
             up to ``_RECOVER_MAX_RESEED_ATTEMPTS`` times;
          4. only THEN fire CLEAR_ERRORS, and report precisely;
          5. then DISARM and park the hand (`_park_hand_disarmed`, 2026-09-23):
             the guard is cleared so the disarm cannot strand a latch, and the
             firmware rejects the park's ACTIVATE under an armed stream. The
             wire is left disarmed; the orchestrator re-arms on ACTIVE.
        If the reseed client is UNAVAILABLE (trajectory_node down), converge-first is
        IMPOSSIBLE — there is no node to install the descent, and with the setpoint
        source gone no fresh stream can jolt at re-enable — so it CLEARS DIRECTLY as an
        explicit escape hatch (with a loud WARN) rather than stranding the operator with
        a latched guard (F5). It still REFUSES (leaving the guard latched) when a live
        trajectory_node refuses/times out or the descent never converges — it NEVER
        clears onto a diverged command; those refusals state the manual disarm→clear
        recovery. Also the shared converge-first sequence the armed bare ``/clear_errors``
        reroutes through.

        ``park_hand=False`` is the hand-jam recovery's call (steps 1-4 only): the
        jam sequence owns the hand and must not have it TRAP_TRAJ'd down onto a
        ball that may still be pinched. With ``park_hand=True`` (every service
        entry) a HELD hand jam is resumed instead (`_hand_jam_resume`).
        """
        self._cancel_lane_recovery('recover')
        if park_hand and (self._hand_jam_hold or self._hand_jam_busy):
            return self._hand_jam_resume(res)
        # 1-3. Converge-first: the shared core (`_converge_command_onto_measured`,
        #      extracted 2026-10-13 for `/recover_lane`; behaviour unchanged).
        ok, why, kind = self._converge_command_onto_measured()
        if kind == 'unavailable':
            # trajectory_node (the setpoint source) is DOWN — converge-first cannot
            # help (nothing to install the descent, and no live stream to jolt at
            # re-enable). Refusing here would strand the operator with a latched guard
            # and no reachable converge path, so CLEAR DIRECTLY as the escape hatch,
            # with a loud WARN (F5). This is the raw-clear behaviour the pre-reroute
            # bare /clear_errors always had, now scoped to exactly the case where
            # converge-first is impossible.
            self.get_logger().warning(
                'trajectory/reseed_from_measured UNAVAILABLE (trajectory_node down) '
                '— converge-first impossible; clearing errors DIRECTLY (escape hatch)')
            cok, cmsg, _ = self.teensy_clear_errors()
            if cok:
                # The ODrive integrator re-wound gravity while the guard was
                # latched; restart the torque-FF ramp so the feedforward
                # re-enters over the configured window instead of stepping
                # (review 2026-07-14 — the wire is still in whatever arm
                # state it had at this point in the sequence; the
                # disarm-for-park comes AFTER, and a 1->0 edge does not
                # call reset() either, so neither of reset()'s 0->1
                # triggers fires on this path).
                self._sp_pump.restart_torque_ramp()
            if not cok:
                res.success = False
                res.message = ('reseed unavailable AND direct CLEAR_ERRORS '
                               f'failed: {cmsg} — {_MANUAL_RECOVERY_HINT}')
                return res
            # Same hand-park obligation as the converge-first path below —
            # more so here: with trajectory_node down nothing is streaming
            # the hand at all. Disarm-then-park (2026-09-23): the firmware
            # rejects the op under an armed stream — see
            # `_park_hand_disarmed`.
            if not park_hand:
                res.success = True
                res.message = ('reseed unavailable — cleared DIRECTLY (escape '
                               f'hatch): {cmsg}; hand left to the caller')
                return res
            pok, pmsg = self._park_hand_disarmed()
            res.success = pok
            res.message = (
                ('reseed unavailable (trajectory_node down) — cleared DIRECTLY '
                 f'(escape hatch): {cmsg}, {pmsg}') if pok else
                ('reseed unavailable — cleared DIRECTLY (escape hatch) but '
                 f'HAND NOT PARKED — {pmsg}; {_HAND_NOT_PARKED_HINT}'))
            return res
        if not ok:
            res.success = False
            if kind == 'not_converged':
                res.message = (f'{why} — refusing to clear (a clear now would '
                               f're-latch); guard left latched; {_MANUAL_RECOVERY_HINT}')
            else:
                res.message = f'{why} — guard left latched; {_MANUAL_RECOVERY_HINT}'
            return res

        # 4. Safe to clear now: u0 is within tol of every encoder.
        cok, cmsg, _ = self.teensy_clear_errors()
        if not cok:
            res.success = False
            res.message = f'reseed+converge OK but CLEAR_ERRORS failed: {cmsg}'
            return res
        # Restart the torque-FF ramp: the velocity integrator re-wound gravity
        # during the latch + firmware recovery slew (which zeroes cmd_tor), and
        # the wire is still armed at this point in the sequence (the
        # disarm-for-park is step 5, below, and a 1->0 edge does not call
        # reset()), so neither of reset()'s 0->1 triggers fires on this path
        # — without this the feedforward returns as a full-magnitude
        # single-tick step at slew hand-back (review 2026-07-14). The ramp
        # begins at the clear, so the residual step at hand-back is bounded by
        # ramp_scale(t_slew) x FF ~= (0.3 s / 2 s) x 0.04 Nm ~= 0.1 A — noise.
        self._sp_pump.restart_torque_ramp()
        # The hand half of the recovery (2026-09-17): the latch left the hand
        # wherever the stroke was, and nothing downstream can walk it home
        # inside the lead authority. Park it here, on the profiled firmware
        # path, before any schedule can stream it. See _HAND_PARK_BAND_REV.
        # Disarm-then-park (2026-09-23): the firmware's command-stream interlock
        # rejected every armed park before — see `_park_hand_disarmed`.
        if not park_hand:
            res.success = True
            res.message = ('reseeded, converged, CLEAR_ERRORS fired; hand left to '
                           'the caller')
            return res
        pok, pmsg = self._park_hand_disarmed()
        if not pok:
            # The guard IS cleared, but reporting success would send the
            # operator straight into the E-STOP this park exists to prevent.
            res.success = False
            res.message = (f'CLEAR_ERRORS fired but HAND NOT PARKED — {pmsg}; '
                           f'{_HAND_NOT_PARKED_HINT}')
            return res
        res.success = True
        res.message = ('recovered: reseeded hold at measured, streamed u0 within '
                       f'{_RECOVER_U0_TOL_REV} rev of every encoder, CLEAR_ERRORS '
                       f'fired, {pmsg}')
        return res

    # ═══════════════════════════════════════════════════════════
    # /recover_lane — automatic recovery from a latched streamed lane (2026-10-13)
    # ═══════════════════════════════════════════════════════════

    def _cancel_lane_recovery(self, who):
        """Cancel a running ``/recover_lane`` (no-op when none runs: the next
        recovery clears the Event at its start). Called by every other
        arm/disarm/fault entry point, so the operator and a real fault win."""
        self._lane_recovery_cancel_why = str(who)
        self._lane_recovery_cancel.set()

    def _lane_hb(self):
        with self._lock:
            return self._latest_heartbeat

    @staticmethod
    def _lane_latched(hb) -> bool:
        return bool(int(hb.flags) & _T2J_FLAG_SCHED_HOLD_LATCHED)

    def _lane_abort_reason(self):
        """A reason to stop now (cancel or a real fault), else None."""
        if self._lane_recovery_cancel.is_set():
            return f'cancelled by {self._lane_recovery_cancel_why or "an operator action"}'
        hb = self._lane_hb()
        if hb is not None and int(hb.fault_state) != int(FaultState.NONE):
            return (f'Teensy fault {_enum_name(FaultState, int(hb.fault_state))} '
                    '(a real fault wins)')
        return None

    def _lane_stage(self, stage):
        self._lane_recovery_stage = stage

    def _lane_stage_log(self, text):
        # One INFO call site (Foxy: one severity per call site).
        self.get_logger().info(f'lane recovery: {text}')

    def _lane_refuse(self, res, why):
        """Entry refusal: no action taken, state unchanged."""
        res.success = False
        res.message = f'recover_lane refused: {why}'
        self.get_logger().warning(res.message)
        return res

    def _lane_noop(self, res, why):
        res.success = True
        res.message = f'recover_lane: nothing to do — {why}'
        self.get_logger().info(res.message)
        return res

    def _lane_fail(self, res, why, t0):
        """Terminal FAILED: one ERROR line naming the stage, the wire state the
        failure leaves and the operator fallback."""
        self._lane_recovery = 'failed'
        wire = 'ARMED' if self._mpc_active else 'DISARMED'
        res.success = False
        res.message = (f'lane recovery FAILED at {self._lane_recovery_stage} after '
                       f'{time.monotonic() - t0:.1f} s: {why} (wire left {wire}) — '
                       f'fallback: {_LANE_FALLBACK_HINT}')
        self.get_logger().error(res.message)
        return res

    def _lane_sleep(self, seconds):
        """Bounded dwell that still honours a cancel or a real fault."""
        deadline = time.monotonic() + seconds
        while True:
            why = self._lane_abort_reason()
            if why:
                return why
            left = deadline - time.monotonic()
            if left <= 0:
                return None
            time.sleep(min(0.02, left))

    def _lane_wait_rest(self):
        """Every leg below _LANE_REST_LEG_VEL_RPS and the hand below
        _LANE_REST_HAND_VEL_RPS on _LANE_REST_SAMPLES consecutive FRESH telemetry
        samples. Returns ``(ok, why)``; a NaN velocity counts as moving."""
        deadline = time.monotonic() + self._lane_rest_timeout_s
        with self._lock:
            gen = self._telemetry_gen
        run = 0
        last = 'no fresh telemetry'
        while True:
            why = self._lane_abort_reason()
            if why:
                return False, why
            with self._lock:
                g, tm = self._telemetry_gen, self._latest_telemetry
            if g != gen and tm is not None:
                gen = g
                vel = [float(v) for v in tm.vel_rps]
                legs = vel[:p.NUM_LEGS]
                hand = vel[p.NUM_LEGS:p.NUM_LEGS + 1]
                legs_ok = all(abs(v) < _LANE_REST_LEG_VEL_RPS for v in legs)
                hand_ok = all(abs(v) < _LANE_REST_HAND_VEL_RPS for v in hand)
                run = run + 1 if (legs_ok and hand_ok) else 0
                if run >= _LANE_REST_SAMPLES:
                    return True, ''
                last = ('legs |vel| max {:.3f} rev/s, hand {} rev/s'.format(
                    max((abs(v) for v in legs), default=0.0),
                    f'{abs(hand[0]):.3f}' if hand else 'n/a'))
            if time.monotonic() >= deadline:
                return False, (f'not at rest within {self._lane_rest_timeout_s:.1f} s '
                               f'({last}) — something else owns the motion')
            time.sleep(0.01)

    def _lane_confirm(self):
        """Wait for _LANE_CONFIRM_HEARTBEATS consecutive FRESH heartbeats showing
        bit 15 clear, fault NONE, MPC_ACTIVE set and ``sched_refused`` unchanged.
        Heartbeats that still show the pre-edge state (bit 15 set or MPC_ACTIVE
        not yet back) are waited through until the bound. Returns
        ``(ok, kind, why)``: kind ``ok`` | ``fault`` | ``cancelled`` | ``latched``
        | ``timeout``."""
        deadline = time.monotonic() + self._lane_confirm_timeout_s
        with self._lock:
            gen = self._heartbeat_gen
        run, refused = 0, None
        last = 'no fresh heartbeat'
        last_kind = 'timeout'
        while True:
            if self._lane_recovery_cancel.is_set():
                return False, 'cancelled', self._lane_abort_reason()
            with self._lock:
                g, hb = self._heartbeat_gen, self._latest_heartbeat
            if g != gen and hb is not None:
                gen = g
                if int(hb.fault_state) != int(FaultState.NONE):
                    return False, 'fault', self._lane_abort_reason() or 'Teensy fault'
                if self._lane_latched(hb):
                    run, refused = 0, None
                    last, last_kind = 'flags bit 15 (lane latch) still set', 'latched'
                elif not (int(hb.flags) & _T2J_FLAG_MPC_ACTIVE):
                    run, refused = 0, None
                    last, last_kind = 'firmware not reporting MPC_ACTIVE', 'timeout'
                elif refused is not None and int(hb.sched_refused) != refused:
                    run, refused = 1, int(hb.sched_refused)
                    last, last_kind = 'sched_refused still climbing', 'latched'
                else:
                    refused = int(hb.sched_refused)
                    run += 1
                    if run >= _LANE_CONFIRM_HEARTBEATS:
                        return True, 'ok', ''
            if time.monotonic() >= deadline:
                return False, last_kind, (
                    f'{last} after {self._lane_confirm_timeout_s:.1f} s')
            time.sleep(0.01)

    def _svc_recover_lane(self, req, res):
        """``/recover_lane`` (Trigger): clear a LATCHED streamed lane (HeartbeatT2J
        flags bit 15) without an operator DEACTIVATE → ACTIVATE.

        Sequence (design `unitC_design.md` § 2; every wait bounded, ~1.5-4 s
        nominal, ~15 s worst case):
          0. entry — refuse a second call; no-op if not latched or not armed;
             refuse with no action on a fault, a deactivate, a hand park or a
             hand-jam hold;
          1. converge (ARMED) — the `/recover` core: reseed a profiled descent
             onto the measured encoder, wait for u0 within 0.03 rev. ESCAPE to
             the disarm if any leg's live_deviation passes 0.5 rev;
          2. rest — legs and hand still (a disarm freezes a moving hand). If bit
             15 already cleared (a frame continuous with the held curve was
             accepted), confirm and finish with no edge at all;
          3. disarm + firmware confirmation + 0.4 s dwell (so the fault task gates
             out_en off and an ISR tick records it);
          4. re-arm through the normal preconditions, inside `_arm_lock` after a
             last cancel check — the out_en false→true edge clears the latch and
             slews both lanes from the live encoder (a no-op: u0 is within 0.03);
          5. confirm — bit 15 clear on fresh heartbeats; if it is still set the
             edge premise failed, so disarm again and fail.
        NO CLEAR_ERRORS (nothing is in error, and a clear could mask a real fault
        racing in) and NO hand park (the hand stays where its C2 stop left it;
        the next goal's opening REST homes it inside the 2.5 rev/s envelope —
        owner question 1 open). A real fault or a cancel aborts at any stage
        without arming. Every FAILED names the stage, the wire state left and
        the fallback ``_LANE_FALLBACK_HINT``.
        """
        if not self._lane_recovery_lock.acquire(blocking=False):
            return self._lane_refuse(
                res, f'lane recovery in progress (stage {self._lane_recovery_stage})')
        try:
            return self._recover_lane_locked(res)
        finally:
            self._lane_recovery_lock.release()

    def _recover_lane_locked(self, res):
        hb = self._lane_hb()
        if hb is None:
            return self._lane_refuse(res, 'no Teensy heartbeat yet')
        # FW 56: a forwarder hold is a latched group in effect even with bit 15 clear (the
        # withheld plan never reaches the firmware as a refusal); the same sequence runs and the
        # hold is released during its disarm dwell (_fwd_hold_on_heartbeat).
        held = self._fwd_hold_any_active()
        if not self._lane_latched(hb) and not held:
            return self._lane_noop(res, 'not latched (flags bit 15 clear)')
        if not self._mpc_active:
            return self._lane_noop(
                res, 'not armed: the next arm edge clears the latch')
        if int(hb.fault_state) != int(FaultState.NONE):
            return self._lane_refuse(
                res, f'Teensy fault {_enum_name(FaultState, int(hb.fault_state))} '
                     'latched — /recover owns that')
        if self._deactivate_in_progress:
            return self._lane_refuse(res, 'deactivate in progress')
        if self._recovery_park_in_progress:
            return self._lane_refuse(res, 'hand park in progress')
        if self._hand_jam_hold or self._hand_jam_busy:
            return self._lane_refuse(
                res, f'hand-jam recovery holds the hand ({self._hand_jam_status})')

        t0 = time.monotonic()
        self._lane_recovery_cancel.clear()
        self._lane_recovery_cancel_why = ''
        self._lane_recovery = 'in_progress'
        escape = {}

        def _abort():
            why = self._lane_abort_reason()
            if why:
                raise _ConvergeAborted(why)
            hb_ = self._lane_hb()
            if hb_ is not None:
                devs = [abs(float(d)) for d in list(hb_.live_deviation)[:p.NUM_LEGS]]
                worst = max((d for d in devs if d == d), default=0.0)
                if worst > _LANE_ESCAPE_DEV_REV:
                    escape['dev'] = worst
                    raise _ConvergeAborted(
                        f'leg live_deviation {worst:.3f} rev > {_LANE_ESCAPE_DEV_REV} rev')

        # 1. converge, still ARMED.
        self._lane_stage('converge')
        self._lane_stage_log('converge → reseeding a profiled descent onto the encoder')
        ok, why, _kind = self._converge_command_onto_measured(abort_check=_abort)
        if not ok and 'dev' not in escape:
            return self._lane_fail(res, why, t0)
        if 'dev' in escape:
            self._lane_stage_log(f'converge → ESCAPE ({why}): disarming now')
        else:
            self._lane_stage_log(f'converge → u0 within {_RECOVER_U0_TOL_REV} rev')
            done = self._lane_try_short_circuit()
            if done is not None:
                return self._lane_finish(res, done, t0)
            # 2. rest.
            self._lane_stage('rest')
            ok, why = self._lane_wait_rest()
            if not ok:
                return self._lane_fail(res, why, t0)
            self._lane_stage_log('rest → at rest')
            done = self._lane_try_short_circuit()
            if done is not None:
                return self._lane_finish(res, done, t0)

        # 3. disarm. Last check while the wire is still ARMED.
        self._lane_stage('disarm')
        why = self._lane_abort_reason()
        if why:
            return self._lane_fail(res, why, t0)
        self._stop_setpoint_output()
        if not self._wait_wire_disarmed(self._lane_disarm_timeout_s):
            return self._lane_fail(
                res, f'firmware did not report disarmed within '
                     f'{self._lane_disarm_timeout_s:.1f} s', t0)
        why = self._lane_sleep(self._lane_disarm_dwell_s)
        if why:
            return self._lane_fail(res, why, t0)
        self._lane_stage_log('disarm → disarmed')

        # 4. re-arm (retry only while another arm attempt holds the lock).
        self._lane_stage('arm')
        msg = 'an arm attempt is already in progress'
        armed = False
        for attempt in range(_LANE_ARM_TRIES):
            if attempt:
                why = self._lane_sleep(self._lane_arm_retry_s)
                if why:
                    return self._lane_fail(res, why, t0)
            if not self._arm_lock.acquire(blocking=False):
                continue
            try:
                why = self._lane_abort_reason()
                if why:
                    return self._lane_fail(res, why, t0)
                armed, msg = self._arm_setpoint_output_locked()
            finally:
                self._arm_lock.release()
            break
        if not armed:
            return self._lane_fail(res, f're-arm refused: {msg}', t0)
        self._lane_stage_log('arm → re-armed')

        # 5. confirm.
        self._lane_stage('confirm')
        ok, kind, why = self._lane_confirm()
        if not ok:
            if kind in ('latched', 'timeout'):
                # The arm-edge premise failed: never leave an armed wire walking
                # a latched lane's guard residual.
                self._stop_setpoint_output()
            return self._lane_fail(res, why, t0)
        return self._lane_finish(res, 'latch cleared by the arm edge', t0)

    def _lane_try_short_circuit(self):
        """Bit 15 already clear while still ARMED (the firmware accepted a frame
        continuous with the held curve): confirm and finish with no edge. Returns
        the DONE detail, or None to continue the disarm path."""
        hb = self._lane_hb()
        if hb is None or self._lane_latched(hb):
            return None
        if self._fwd_hold_any_active():
            return None                       # a held group needs the disarm edge: no short circuit
        stage = self._lane_recovery_stage
        self._lane_stage('confirm')
        ok, _kind, _why = self._lane_confirm()
        self._lane_stage(stage)
        return 'latch cleared without an arm edge' if ok else None

    def _lane_finish(self, res, detail, t0):
        self._lane_recovery = 'done'
        with self._lock:
            tm = self._latest_telemetry
        hand = 'unknown'
        if tm is not None and len(tm.pos_rev) > p.NUM_LEGS:
            hand = f'{float(tm.pos_rev[p.NUM_LEGS]):.2f}'
        res.success = True
        res.message = (f'lane recovery DONE in {time.monotonic() - t0:.1f} s — '
                       f'{detail}, hand held at {hand} rev (next REST homes it)')
        if self._stream_fwd_on and self._fwd_hold_any_active():
            res.message += (' — WARNING: the stream forwarder STILL reports a hold (the hold_clear was '
                            'not delivered or has not landed); that lane group stays held or withheld '
                            'until the next arm edge or a confirmed firmware disarm')
        self.get_logger().warning(res.message)
        return res

    def _acquire_setpoint_source(self) -> tuple:
        """Return ``(source, created_here)`` for the arming check.

        Reuses an injected source (tests) or an already-open one; otherwise opens a
        fresh ``_SetpointCommandSource`` (SUB on :5557), flagged so a failed arm
        closes it (no leak). A source opened here becomes the production ingest
        source only on a successful arm (``_start_setpoint_output`` adopts it).
        """
        if self._sp_source is not None:
            return self._sp_source, False
        if self._injected_setpoint_source is not None:
            return self._injected_setpoint_source, False
        try:
            return _SetpointCommandSource(), True
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"could not open :5557 setpoint source: {e}")
            return None, False

    def _setpoint_loop(self):
        """Dedicated thread: drain the 40 Hz setpoint command → pack Teensy-side knots → gate → send."""
        while not self._sp_stop.is_set():
            _t = time.monotonic()
            self._loop_gap.record(_t)
            self._stall_ring.observe(_t, self._fwd_gap.last_unlocked())   # no lock, no I/O
            try:
                cmd = self._sp_source.recv_latest()
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"Setpoint source error: {e}",
                                        throttle_duration_sec=5.0)
                cmd = None
            if cmd is not None:
                self._process_setpoint(cmd)
                # Drop accounting AFTER the forward, so it never delays a send;
                # the common path is one attribute read (getattr: injected test
                # sources have no counters).
                if getattr(self._sp_source, 'last_drops', 0):
                    self._note_setpoint_drops(self._sp_source, cmd)
            else:
                # ~1 kHz idle poll (the setpoint command stream arrives at 40 Hz; the
                # Teensy interpolates to 500 Hz from the knots).
                self._sp_stop.wait(0.001)

    def _note_setpoint_drops(self, src, cmd: dict, now=None) -> None:
        """Count and report the older frames the last :5557 drain discarded.

        Observability only (2026-11-13 Sitting debrief): what is forwarded and
        when is unchanged. Runs on the setpoint thread, after the send, and only
        when a drain discarded a frame. WARN at most once a second while armed,
        naming the dropped seq range, the newest dropped frame's stamp and its
        receive lag (drain wall time minus knot_epoch_us), and the forwarded
        frame's seq and lag; drops in between are counted in the next line.
        Never raises (a diagnostic must not kill the setpoint thread).
        """
        try:
            t = time.monotonic() if now is None else float(now)
            n = int(src.last_drops)
            self._sp_drops_total = int(src.drops_total)
            wall_us = float(src.last_drop_wall_s) * 1e6
            oldest = src.last_drop_oldest or {}
            newest = src.last_drop_newest or {}

            def _lag_ms(frame):
                ep = frame.get('knot_epoch_us')
                return None if ep is None else (wall_us - float(ep)) / 1e3

            drop_lag = _lag_ms(newest)
            fwd_lag = _lag_ms(cmd)
            self._sp_last_drop = (t, n, oldest.get('seq'), newest.get('seq'),
                                  drop_lag, cmd.get('seq'), fwd_lag)
            if not self._mpc_active:
                return
            if t - self._sp_drop_warn_mono < 1.0:
                self._sp_drop_suppressed += n
                return
            more = self._sp_drop_suppressed
            self._sp_drop_warn_mono = t
            self._sp_drop_suppressed = 0
            self.get_logger().warning(self._drop_warn_text(
                n, oldest.get('seq'), newest.get('seq'), newest.get('knot_epoch_us'),
                drop_lag, cmd.get('seq'), fwd_lag, self._sp_drops_total, more))
        except Exception:  # noqa: BLE001 -- diagnostic only
            return

    @staticmethod
    def _drop_warn_text(n, seq_first, seq_last, stamp_us, drop_lag, fwd_seq, fwd_lag,
                        total, more) -> str:
        """The one format of the drain-drop WARN (in-process and forwarder paths)."""
        seqs = ('%s' % seq_last if n == 1 else '%s..%s' % (seq_first, seq_last))
        return ('setpoint drain dropped %d older frame(s) (newest-only forward): '
                'dropped seq %s, stamp %s, lag %s at drain; forwarded seq %s, '
                'lag %s; total %d (%d more since the last such line)'
                % (n, seqs,
                   'n/a' if stamp_us is None else '%.6f' % (float(stamp_us) / 1e6),
                   'n/a' if drop_lag is None else '%.1f ms' % drop_lag,
                   fwd_seq,
                   'n/a' if fwd_lag is None else '%.1f ms' % fwd_lag,
                   total, more))

    def _sp_drop_note(self, now_mono: float) -> tuple:
        """``(recent, text)`` for the STOP WARNs: whether the :5557 drain
        discarded a frame within the last ``_SP_DROP_WINDOW_S``, and a clause
        naming the last drop (age, seq, lag) and the running total."""
        last = self._sp_last_drop
        total = self._sp_drops_total
        if last is None:
            return False, ('bridge :5557 drain dropped 0 frames since start '
                           '(newest-only forward)')
        t, n, _s0, s1, lag, _fs, _fl = last
        age_ms = (now_mono - t) * 1e3
        recent = 0.0 <= age_ms <= _SP_DROP_WINDOW_S * 1e3
        return recent, (
            'bridge :5557 drain dropped %d frame(s) in total (newest-only '
            'forward); last drop %.0f ms ago: %d frame(s), seq %s, lag %s at drain'
            % (total, age_ms, n, s1,
               'n/a' if lag is None else '%.1f ms' % lag))

    def _process_setpoint(self, cmd: dict):
        """Pack one 40 Hz setpoint command into a Teensy-side knot Setpoint frame, gate it, send.

        SAFETY gates, in order:
          1. mpc_active must be set (operator opt-in). Belt-and-suspenders — the
             ingest thread only runs when enabled, but a direct caller is gated
             here too.
          2. Never command a dead link (the deferred-stow latch's command gate).
          3. The SetpointPump's per-step clamp + NaN/short-vector rejection.
        Only a clean, accepted frame is transmitted.

        FULLY EXCEPTION-CONTAINED (safety hardening): this runs on the dedicated
        'teensy_bridge_setpoint' daemon thread, so one malformed command or a
        transient send error (e.g. ENETUNREACH during the pre-latch window) must
        NOT kill the thread while mpc_active stays 1 — that would turn a one-frame
        problem into a restart-only outage of the production leg path with
        misleading telemetry. build() already REJECTS (not raises) malformed input;
        the send is OSError-guarded (mirroring the heartbeat thread); the outer
        guard is the backstop so no unexpected error escapes to the loop.
        """
        try:
            if not self._mpc_active:
                return
            if not self._link_latch.command_allowed():
                return  # never command a dead link
            t_origin_us = int(time.time() * 1_000_000)
            sp, reason = self._sp_pump.build(cmd, t_origin_us)
            if reason is not None:
                self.get_logger().error(
                    f"Setpoint REJECTED (not sent): {reason}",
                    throttle_duration_sec=1.0)
                return
            if sp is None:
                return  # feedback-only telemetry — nothing to send
            # Stash the ACCEPTED u0 for the leg_setpoint_echo GUI topic.
            # "Accepted" = passed the pump's validation + per-step gate (the
            # pump REJECTS, it never clamps — an accepted u0 is the exact
            # motor-rev vector packed into the frame). Stashed before the send
            # so a transient send error doesn't retract the echo (the link
            # watchdog owns real outages). HOT-PATH MINIMUM: three plain
            # assignments under the lock — message construction + publishing
            # happen on the executor timer (_publish_leg_setpoint_echo), never
            # on this thread.
            with self._lock:
                # Leg lanes only: the v6 Setpoint is 7-wide (index 6 = hand),
                # but /leg_setpoint_echo is a 6-wide LEG observable and its GUI
                # consumer stays so. A hand echo is Phase 3/4 territory.
                self._last_accepted_u0 = sp.u0[:p.NUM_LEGS]
                self._last_accepted_u0_mono = time.monotonic()
                self._last_accepted_u0_seq += 1
            try:
                self._client.send_stream(int(MsgType.SETPOINT), sp.pack())
                self._fwd_gap.record(time.monotonic())
            except OSError as e:
                # Transient link error (ENETUNREACH/EHOSTUNREACH before the peer
                # is up, or a mid-run drop). The link watchdog owns the stow; here
                # we just drop this frame and keep the thread alive.
                self.get_logger().error(
                    f"Setpoint send failed (link down?): {e}",
                    throttle_duration_sec=1.0)
        except Exception as e:  # noqa: BLE001 — never let one frame kill the setpoint thread
            self.get_logger().error(
                f"Setpoint processing error (contained): {e}",
                throttle_duration_sec=1.0)

    def _guard_fault_leg_hint(self) -> str:
        """Best-effort ' (leg 3: active=[…] disarm=[…] 0x…/0x…)' culprit suffix.

        HeartbeatT2J.fault_state carries the guard REASON but no axis, so the
        edge log names the axis from the latest per-axis Diagnostic cache: an
        axis with a non-zero active error or disarm reason is the likely
        culprit for an ODRIVE_FATAL/MAX_DEVIATION/OVERSPEED latch. That scan is
        the primary path and is correct for ODRIVE_FATAL.

        F3 widened it twice. (a) It now DECODES both masks to names instead of
        printing a bare '(leg 3)' — the axis alone told an operator nothing
        about whether they were looking at an under-voltage, a spinout or a
        thermistor, and the names were already sitting unused in
        odrive.ERROR_CODES. (b) It scans EVERY axis present in _latest_diag,
        not range(_NUM_LEGS): a hand (6) or Ball Butler (7/8) fault produced a
        completely empty hint before, so the loudest line the bridge prints
        stayed silent about the one axis that was broken. Multiple culprits are
        joined with '; ' in axis order.

        MAX_DEVIATION attribution is ADDITIVE, not a fallback. A MAX_DEVIATION
        latch trips on command↔encoder divergence, not an ODrive error, so
        active_errors/disarm_reason are frequently zero (all three 2026-07-16 S4
        latches had active_errors==0 → the diag scan found nothing). The firmware
        freezes the FIRST leg to cross in HeartbeatT2J.max_dev_leg (0xFF = none
        since boot) with the trip deviation in max_dev_value — that frozen
        snapshot is the ground-truth attribution and it is appended whenever the
        active fault is MAX_DEVIATION, regardless of what the diag scan found.
        ⚠ It CANNOT be an else-branch on the scan: widening (b) above made the
        scan see axes 7/8 (hand/Ball Butler), whose disarm_reason is STICKY and
        routinely non-zero for entirely benign historical reasons. Gating the
        snapshot on "the scan found nothing" therefore deleted the S4 attribution
        — the one line that names the leg — on any machine where BB had ever
        disarmed. The two sources answer different questions ("which axis reports
        an ODrive error" vs "which leg crossed the deviation limit first"), so
        both are printed, joined with ' | '.

        Returns '' when no leg-specific cause is identifiable (e.g. a bus-level
        CAN_BUS_DOWN or an command-staleness fault) so the message stays honest rather
        than guessing a leg.
        """
        with self._lock:
            diag = dict(self._latest_diag)
            hb = self._latest_heartbeat
        parts = []
        culprits = []
        for axis in sorted(diag):
            d = diag[axis]
            active, disarm = int(d.active_errors), int(d.disarm_reason)
            if active != 0 or disarm != 0:
                culprits.append(f'{_axis_label(axis)}: '
                                f'{_decode_axis_errors(active, disarm)}')
        if culprits:
            parts.append('; '.join(culprits))
        if (hb is not None
                and int(hb.fault_state) == int(FaultState.MAX_DEVIATION)
                and int(hb.max_dev_leg) != 0xFF):
            # `max_dev_leg` is an AXIS id: 0..5 the legs, 6 the hand (the
            # firmware's hand-lane guard sets `md_leg = HAND_AXIS`). Naming
            # axis 6 "leg 6" cost the 2026-09-13 latch diagnosis its first
            # hour; the `live_dev` array that follows is legs-only.
            parts.append(f'{_axis_label(int(hb.max_dev_leg))} first to cross, '
                         f'dev={hb.max_dev_value:+.3f} rev at trip')
        if not parts:
            return ''
        return f' ({" | ".join(parts)})'

    def _log_odrive_errors(self):
        """F3/C2 — throttled per-axis ODrive error logging (can_node parity).

        Ported from ``can_node._handle_error`` (``7c7f61b^:can_node.py:419-447``),
        whose throttle scaffolding survived the cutover unused in
        ``can/motor_state.py``. Without it an ODrive error was visible ONLY as a
        boolean on /robot_state and a raw bitfield in the bag: an operator
        watching the launch shell got no line at all unless the Teensy guard
        also latched.

        WHICH TIMER. Called from the 10 Hz ``_publish_link_status``. Not the
        100 Hz ``_publish_robot_state`` (ten times the scan for no extra
        information — the throttle floor is 10 s), and not the 1 Hz
        ``_health_check`` (a fresh error would wait up to a second behind the
        link watchdog's own work). 10 Hz makes the first line effectively
        immediate while the scan itself is nine dict lookups.

        ONE LINE PER AXIS, NOT PER CODE. can_node emitted a separate line per
        set bit, which turns a bus-wide undervoltage into six near-identical
        lines. The message here is axis-level (``active=[…] disarm=[…]``), so a
        per-code line would just repeat itself. Throttling stays per
        (axis, code) exactly as before: a line is emitted when ANY currently-set
        code on that axis is outside its 10 s window, and every set code is then
        stamped — so a NEW code appearing mid-window still logs immediately,
        which is the property the per-code throttle exists for.

        Stamps are deliberately NOT pruned when a code clears. active_errors
        self-heals, so a flapping bit with pruning would log at the full 10 Hz;
        keeping the stamp costs one stale float and bounds the worst case at one
        line per 10 s per axis, which is what the throttle is for.

        STALE AXES ARE SILENT (_DIAG_NARRATE_FRESH_S). _latest_diag never
        evicts, so after a link loss this scan would otherwise keep printing
        'ODrive error on leg 2: …' at one line per 10 s per axis forever, from a
        snapshot frozen at the moment the link died — a live-sounding present
        tense over minute-old data, printed alongside the bridge's own "link
        lost" line. An axis whose diagnostic stopped arriving gets silence.
        """
        try:
            with self._lock:
                diag = dict(self._latest_diag)
                diag_mono = dict(self._latest_diag_mono)
            now = time.time()
            now_mono = time.monotonic()   # separate clock: _latest_diag_mono is monotonic
            throttle = self._error_log.error_log_throttle_sec
            for axis in sorted(diag):
                if (now_mono - diag_mono.get(axis, 0.0)) > _DIAG_NARRATE_FRESH_S:
                    continue  # frozen cache — say nothing rather than narrate the past
                d = diag[axis]
                active, disarm = int(d.active_errors), int(d.disarm_reason)
                if active == 0 and disarm == 0:
                    continue
                both = active | disarm
                # Throttle keys: every KNOWN set bit, plus one aggregate key for
                # the unknown residue (which can never collide with a known
                # single-bit code, since the residue excludes known bits). The
                # residue is keyed too so a future firmware error code is
                # throttled like any other rather than logging every 100 ms.
                known_mask = 0
                codes = []
                for code in odrive.ERROR_CODES:
                    known_mask |= code
                    if both & code:
                        codes.append(code)
                unknown = both & ~known_mask
                if unknown:
                    codes.append(unknown)
                log_times = self._error_log.last_error_log_times(axis)
                due = [c for c in codes if now - log_times.get(c, 0.0) > throttle]
                if not due:
                    continue
                for c in codes:
                    log_times[c] = now
                self.get_logger().error(
                    f'ODrive error on {_axis_label(axis)}: '
                    f'{_decode_axis_errors(active, disarm)}')
        except Exception as e:  # noqa: BLE001 — observability must never break the timer
            self.get_logger().error(f'ODrive error logging failed: {e}',
                                    throttle_duration_sec=10.0)

    # ═══════════════════════════════════════════════════════════
    # The alarmed command-latency monitor (2026-07-24 closure contract)
    # ═══════════════════════════════════════════════════════════

    def _latency_monitor_sample_clamp(self, hb, hb_gen):
        """Fold one ``lead_clamp_mask`` observation into the duty window.

        TWO GATES, both load-bearing:

        * **One sample per HEARTBEAT.** ``_latest_heartbeat`` is a latest-value
          latch, so a 10 Hz timer reading it after the link dies would resample
          the same frame forever — pinning the duty at whatever the last frame
          said. The generation counter makes "new frame" a fact rather than an
          assumption.
        * **Only while setpoints are STREAMING**, detected as the pump's frame
          counter advancing since the previous tick. The lead clamp acts on the
          leg interpolator's setpoint stream; with no stream there is nothing to
          clamp, and counting those samples as "not clamped" would dilute the
          duty of a short move to nothing. Measured off ``frames_built`` rather
          than ``mpc_active`` deliberately: the question is whether frames are
          actually going out, not whether an arm flag is set.

        Sampled at the heartbeat rate — the rate at which the firmware reports
        the mask at all, and the rate at which ``/link_status`` has always
        published it, which is the series the mask-any duty figures backing
        ``_CLAMP_DUTY_WARN`` were re-measured on.
        """
        now = time.monotonic()
        samples = self._lm_clamp_samples
        while samples and (now - samples[0][0]) > _CLAMP_DUTY_WINDOW_S:
            samples.popleft()
        sp_frames = self._sp_pump.frames_built
        streaming = (self._lm_last_sp_frames is not None
                     and sp_frames > self._lm_last_sp_frames)
        self._lm_last_sp_frames = sp_frames
        fresh_hb = (hb is not None and hb_gen != self._lm_last_hb_gen)
        if fresh_hb:
            self._lm_last_hb_gen = hb_gen
        if streaming and fresh_hb:
            samples.append((now, int(hb.lead_clamp_mask) != 0))

    def _clamp_duty(self):
        """Clamped fraction over the trailing window, or None if too few samples."""
        samples = self._lm_clamp_samples
        if len(samples) < _CLAMP_DUTY_MIN_SAMPLES:
            return None
        clamped = sum(1 for _t, c in samples if c)
        return clamped / float(len(samples))

    def _latency_monitor_step(self, hb, hb_gen) -> str:
        """Sample, evaluate, and LOG the command-latency monitor. Returns the token.

        The 2026-07-24 Addendum's second deliverable, and the only part of it
        that was missing: every input here was already measured, already
        levelled on a diagnostics topic and already bagged beside ``uptime_ms``
        — and therefore still invisible during a sitting, which is the exact
        failure class ("latency drift is invisible until a session is already
        degraded") the contract exists to close.

        Precedence is CAUSAL (see the LATENCY_MONITOR_* tokens): ring leak, then
        cache-age floor, then clamp duty. A stale input (its 1 Hz frame stopped
        arriving, or the board is too old to send it) is SKIPPED rather than
        held or zeroed — it cannot raise the alarm and it cannot silence a
        different condition either.

        EVERY INPUT IS LIVE, which precedence makes load-bearing: because the
        ring is ranked first, a ring term keyed on a since-boot maximum would
        not merely latch its own alarm, it would mask CACHE_AGE and CLAMP_DUTY
        for the rest of the session. ``_publish_ring_diag`` therefore feeds the
        SPOT leak plus a high-water only in the window it advances in, and
        "continuously-measured" in the contract is read as "recovery is
        observable", not just "sampled often". The blind spot that leaves is deliberate and
        bounded: a pre-FW-13 board sends no RING_DIAG at all, and on such a
        board the clamp-duty input — which needs no firmware support beyond the
        heartbeat — is the one that still fires.

        ADVISORY. This sets no DiagnosticStatus level, gates nothing and
        actuates nothing; it logs, and it returns a token for one KeyValue.
        """
        self._latency_monitor_sample_clamp(hb, hb_gen)
        now = time.monotonic()
        ring_fresh = (self._lm_ring_t > 0.0
                      and (now - self._lm_ring_t) <= _LATENCY_MONITOR_INPUT_STALE_S)
        cache_fresh = (self._lm_cache_t > 0.0
                       and (now - self._lm_cache_t) <= _LATENCY_MONITOR_INPUT_STALE_S)
        duty = self._clamp_duty()
        uptime = ('n/a' if hb is None else f'{int(hb.uptime_ms)}')

        if ring_fresh and self._lm_ring_leak > RING_LEAK_WARN_FRAMES:
            state = LATENCY_MONITOR_RING_LEAK
            detail = (f'CAN RX-ring leak {self._lm_ring_leak} frames '
                      f'(warns above {RING_LEAK_WARN_FRAMES}) — frames are '
                      f'being DELIVERED LATE; every consumer of bridge '
                      f'telemetry is that far behind')
        elif cache_fresh and self._lm_cache_floor_us >= CACHE_AGE_FLOOR_WARN_US:
            state = LATENCY_MONITOR_CACHE_AGE
            detail = (f'encoder-cache age floor '
                      f'{self._lm_cache_floor_us / 1000.0:.0f} ms '
                      f'(warns at {CACHE_AGE_FLOOR_WARN_US / 1000.0:.0f} ms) — '
                      f'the feedback the lead clamp measures against is stale')
        elif duty is not None and duty > _CLAMP_DUTY_WARN:
            state = LATENCY_MONITOR_CLAMP_DUTY
            detail = (f'lead-clamp duty {duty:.2f} over the last '
                      f'{_CLAMP_DUTY_WINDOW_S:.0f} s of streaming '
                      f'(warns above {_CLAMP_DUTY_WARN:.2f}; a healthy bridge '
                      f'measures 0.004-0.02, a leaking one 0.44) — commanded '
                      f'motion is being pinned to stale feedback')
        else:
            state = LATENCY_MONITOR_OK
            detail = ''

        # Rate-EXACT throttle off a monotonic stamp. ONE call site, fixed
        # severity (Foxy's rcutils logger caches severity per source line and
        # raises if a line changes it). The stamp is NOT reset when the
        # condition clears: a duty hovering at the threshold would otherwise
        # re-log on every 10 Hz tick that crossed it.
        #
        # An ESCALATION speaks immediately. Without that, CLAMP_DUTY followed by
        # RING_LEAK — the symptom, then the cause that explains it and changes
        # what the operator should do — could sit silent for 30 s behind a
        # throttle keyed on "some condition is active". Keyed on RANK rather
        # than on inequality so a flap between two conditions cannot use the
        # same door repeatedly.
        if state != LATENCY_MONITOR_OK:
            escalated = (_LATENCY_MONITOR_RANK[state]
                         > _LATENCY_MONITOR_RANK[self._lm_logged_state])
            if (self._lm_last_log_t is None or escalated
                    or (now - self._lm_last_log_t) >= _LATENCY_MONITOR_LOG_PERIOD_S):
                self._lm_last_log_t = now
                self._lm_logged_state = state
                self.get_logger().warning(
                    f'LATENCY MONITOR {state} (uptime_ms={uptime}): {detail}. '
                    f'ADVISORY — nothing is gated or suppressed; see '
                    f'/ring_diag, /cache_diag and /link_status lead_clamp_mask '
                    f'for the underlying numbers.')
        return state

    def _published_fault_state(self, hb) -> str:
        """The ``fault_state`` string `/link_status` carries: the firmware's
        own (``NONE``/``MAX_DEVIATION``/...), ``UNKNOWN`` with no heartbeat,
        and ``RECOVERING`` while the guard-recovery hand park runs
        (`_recovery_park_in_progress`, 2026-09-23) on a firmware that already
        reads ``NONE``. Both `orchestrator_node` (``guard_latched``) and
        `trajectory_node` (``_guard_frozen``) treat anything but
        ``NONE``/``UNKNOWN`` as latched, which is the point: the orchestrator
        stays in FAULT (guard-only, control mode preserved) and the trajectory
        node stays at its measured hold until the hand is parked, and the
        NONE edge that follows re-arms the wire (A2) and reseeds the hold
        exactly as a plain clear would have. A real firmware fault always wins
        (it is never masked by the recovery word)."""
        if hb is None:
            return 'UNKNOWN'
        fault = _enum_name(FaultState, hb.fault_state)
        if fault == 'NONE' and (self._recovery_park_in_progress
                                or self._hand_jam_hold):
            return 'RECOVERING'
        return fault

    def _note_sched_sample(self, hb, hb_gen) -> None:
        """Keep the last ~1 s of firmware scheduled-lane samples (BUG-58).

        One entry per NEW heartbeat (``hb_gen`` changes): the cumulative
        counters and that heartbeat window's frame-age census. Read by the
        STOP WARN only; never gates anything.
        """
        if hb is None or hb_gen == self._sched_hist_gen:
            return
        self._sched_hist_gen = hb_gen
        self._sched_hist.append((
            tuple(int(getattr(hb, k, 0)) for k in _SCHED_FW_COUNTERS),
            int(getattr(hb, 'rx_age_max_us', _RX_AGE_NONE)),
            tuple(int(getattr(hb, k, 0)) for k in _RX_AGE_BUCKETS)))

    def _sched_fw_summary(self) -> str:
        """The firmware side of a STOP over the samples held (~1 s):
        counter deltas, frame-age max and summed buckets. '' with < 2 samples."""
        h = self._sched_hist
        if len(h) < 2:
            return ''
        first, last = h[0][0], h[-1][0]
        deltas = ' '.join('%s +%d' % (k[len('sched_'):], (b - a) & 0xFFFFFFFF)
                          for k, a, b in zip(_SCHED_FW_COUNTERS, first, last))
        windows = list(h)[1:]   # the first entry is only the counter baseline
        ages = [m for (_c, m, bk) in windows if sum(bk) > 0 and m != _RX_AGE_NONE]
        bsum = [sum(w[2][i] for w in windows) for i in range(4)]
        age = ('none' if not ages else '%.1f ms' % (max(ages) / 1e3))
        return ('fw_sched last %d heartbeats: %s; frame age at bridge receipt '
                'max %s, <=%d ms %d, <=%d ms %d, <=%d ms %d, >%d ms %d%s'
                % (len(windows), deltas, age,
                   RX_AGE_EDGES_MS[0], bsum[0], RX_AGE_EDGES_MS[1], bsum[1],
                   RX_AGE_EDGES_MS[2], bsum[2], RX_AGE_EDGES_MS[2], bsum[3],
                   self._downlink_summary()))

    def _note_downlink_sample(self, hb, hb_gen, hb_sent, now=None) -> None:
        """Feed the downlink loss tracker and ring, once per NEW heartbeat, and
        log one summary line each time streaming ends (FEAT-41, FW 40).

        Advisory only: runs on the 10 Hz link_status timer and writes to the
        logger and /link_status, never to a gate. The summary waits
        ``_DN_SETTLE_HEARTBEATS`` after ``mpc_active`` falls so the last frames
        in flight are counted, and a re-arm inside that wait flushes it first.
        """
        if hb is None or hb_gen == self._dn_hist_gen:
            return
        self._dn_hist_gen = hb_gen
        counters = tuple(int(getattr(hb, k, 0)) for k in _DN_FW_COUNTERS)
        lost = self._dn_loss.update(int(hb_sent), counters[0])
        entry = (int(hb_sent), lost, counters)
        self._dn_hist.append(entry)
        t = time.monotonic() if now is None else float(now)
        armed = bool(self._mpc_active)
        if armed and not self._dn_prev_armed:
            if self._dn_episode is not None:
                self._log_downlink_episode(entry, t)
            self._dn_episode = (t,) + entry
            self._dn_settle = 0
        elif not armed and self._dn_prev_armed:
            self._dn_settle = _DN_SETTLE_HEARTBEATS
        elif not armed and self._dn_settle > 0:
            self._dn_settle -= 1
            if self._dn_settle == 0 and self._dn_episode is not None:
                self._log_downlink_episode(entry, t)
        self._dn_prev_armed = armed

    def _log_downlink_episode(self, entry, t) -> None:
        """One line per streaming episode: INFO when nothing was lost, WARN
        otherwise. The Sitting row of FEAT-41 reads these lines."""
        t0, sent0, lost0, c0 = self._dn_episode
        self._dn_episode = None
        sent, lost, c = entry
        if sent - sent0 <= 0:
            return
        d = {k: (b - a) & 0xFFFFFFFF for k, a, b in zip(_DN_FW_COUNTERS, c0, c)}
        text = ('downlink summary: %d setpoints sent in %.1f s, lost %d, '
                'queue_dropped +%d, seq_gaps +%d, crc_errors +%d, seq_drops +%d'
                % (sent - sent0, t - t0, lost - lost0, d['dn_queue_dropped'],
                   d['dn_seq_gaps'], d['dn_crc_errors'], d['sp_seq_drops']))
        if (lost - lost0 or d['dn_queue_dropped'] or d['dn_seq_gaps']
                or d['dn_crc_errors'] or d['sp_seq_drops']):
            self.get_logger().warning(
                text + ' (a setpoint that left this node did not reach the '
                'firmware scheduler: queue_dropped = overwritten in the '
                'firmware socket queue, seq_gaps with queue_dropped +0 = lost '
                'before the firmware socket)')
        else:
            self.get_logger().info(text)

    def _downlink_summary(self) -> str:
        """The downlink ledger over the held heartbeats (~1 s) for the STOP
        WARN. '' with < 2 samples (and against a pre-FW 40 heartbeat)."""
        h = self._dn_hist
        if len(h) < 2:
            return ''
        (s0, l0, c0), (s1, l1, c1) = h[0], h[-1]
        d = {k: (b - a) & 0xFFFFFFFF for k, a, b in zip(_DN_FW_COUNTERS, c0, c1)}
        return ('; downlink last %d heartbeats: sent +%d received +%d '
                'unacknowledged now %d (change %+d; a gauge, it rises and falls, '
                'not a loss count) queue_dropped +%d seq_gaps +%d no_hand +%d '
                'no_sched +%d'
                % (len(h) - 1, s1 - s0, d['dn_rx_setpoints'], l1, l1 - l0,
                   d['dn_queue_dropped'], d['dn_seq_gaps'], d['sp_no_hand'],
                   d['sp_no_sched']))

    def _sched_c1_delta(self) -> int:
        """``hand_c1_stops`` rise over the held fw_sched samples (0 with < 2)."""
        h = self._sched_hist
        if len(h) < 2:
            return 0
        i = _SCHED_FW_COUNTERS.index('sched_hand_c1_stops')
        return (h[-1][0][i] - h[0][0][i]) & 0xFFFFFFFF

    def _sp_no_hand_recent(self) -> int:
        """Frames parsed with HAS_HAND clear over the last
        ``_HANDLESS_WINDOW_HB`` downlink samples (0 with < 2, or pre-FW 40)."""
        h = self._dn_hist
        if len(h) < 2:
            return 0
        i = _DN_FW_COUNTERS.index('sp_no_hand')
        a = h[max(0, len(h) - 1 - _HANDLESS_WINDOW_HB)][2][i]
        return (h[-1][2][i] - a) & 0xFFFFFFFF

    def _warn_on_sched_stop(self, total: int, now=None, sr_seq=None) -> None:
        """WARN (<= 1/s) when the firmware's ``sched_stops`` rises while armed,
        and ONCE at a disarm edge.

        A rise while streaming means a group's cover ((frame_knots - 1) knots x
        25 ms + the group's grace: at the default depth 3 that is 50 ms + Hand
        20 ms = ~70 ms, legs 30 ms = ~80 ms since FW 44; the numbers come from
        ``gap_monitor`` and follow ``trajectory_op.frame_knots``) expired; the verdicts judge against the Hand's, the earlier one
        (``SCHED_COVER_MS``). Three verdicts, and this WARN prints the
        measured host maxima for the last ~1 s window (published on
        /link_status as max_forward_gap_ms / max_loop_gap_ms) plus, from FW 38
        (BUG-58), the firmware's own counters and frame ages:

        * **host forward cadence clean, no knot dropped at the drain** when the
          forward gap tracker saw frames, its max, its OPEN gap (time since the
          last forward) and the loop gap max are all below the cover AND the
          :5557 drain discarded no frame in the last ``_SP_DROP_WINDOW_S``: the
          frames left this node in time and unthinned, so the cover ran out
          between the send and the promotion (link, net task, stamps, ISR).
          The fw_sched segment says which (frame ages > the cover span, 50 ms
          at depth 3 = late arrival,
          dropped as expired). What it does NOT check: an emitter-side stamp
          skip (trajectory_node's overrun skip; /trajectory/status).
        * **forward cadence below the cover BUT this node dropped a knot** when
          the same gap checks pass but the drain discarded an older frame in
          the window (2026-11-13: both LANE_REFUSED ends were this case and the
          old verdict called them clean, because it tested send spacing, not
          stamp continuity).
        * otherwise the two host candidates as before: emitter gap (setpoints
          arrived late) vs bridge forwarding gap (this node starved).

        Ahead of all three (BUG-119): when ``sr_seq`` (the heartbeat's per-group
        STOP record sequence numbers, legs then Hand, FW 42) says only the Hand
        group stopped, the stop is not a C1 stop, and frames without a Hand
        arrived in the last ``_HANDLESS_WINDOW_HB`` heartbeats, the verdict is
        **Hand cover lapsed under a plan with no Hand track**: go_to_pose,
        Level and the guard descents send legs only, so the Hand group's cover
        runs out by design. The host maxima do not bear on it. On 2026-11-18
        43 of 44 "clean" verdicts were this.

        Disarm edge: a STOP rise seen within ``_SCHED_DISARM_EDGE_S`` of
        ``mpc_active`` falling 1->0 WARNs once for that fall, rate limit
        bypassed (the host flag falls a heartbeat or two before the firmware
        reports the stop, so "the same sample" alone would miss most of them).
        Advisory only; runs on the 10 Hz link_status timer, never the RX path.
        """
        prev = self._sched_stops_seen
        self._sched_stops_seen = total
        prev_sr = self._sched_sr_seen
        self._sched_sr_seen = sr_seq
        t = time.monotonic() if now is None else float(now)
        armed = bool(self._mpc_active)
        if self._sched_prev_armed and not armed:
            self._sched_fall_mono = t
        self._sched_prev_armed = armed
        if prev is None or total <= prev:
            return
        edge = (not armed and self._sched_fall_mono is not None
                and t - self._sched_fall_mono <= _SCHED_DISARM_EDGE_S)
        if not armed and not edge:
            return
        if not edge and t - self._sched_stops_warn_mono < 1.0:
            return
        if edge:
            self._sched_fall_mono = None   # once per fall
        self._sched_stops_warn_mono = t
        fwd, loop = self._gap_snap
        open_ms = self._fwd_open_gap_ms(time.monotonic())   # flag off: _fwd_gap, as before
        # A Hand C1 stop (FW 37, fast upstroke) fires at the cover span (50 ms
        # at depth 3) + the short C1 grace, not at the 70 ms Hand lane cover
        # (legs 80 ms): judge against that. All from gap_monitor, at the depth.
        c1 = self._sched_c1_delta() > 0
        cover_ms = HAND_C1_COVER_MS if c1 else SCHED_COVER_MS
        clean = (fwd.n > 0 and fwd.max_ms < cover_ms
                 and loop.max_ms < cover_ms and open_ms < cover_ms)
        where = ('at the disarm edge (mpc_active 1->0)' if edge
                 else 'while streaming')
        dropped, drop_note = self._sp_drop_note(time.monotonic())
        hand_only = (sr_seq is not None and prev_sr is not None
                     and len(sr_seq) == 2 and len(prev_sr) == 2
                     and sr_seq[1] != prev_sr[1] and sr_seq[0] == prev_sr[0])
        no_hand = self._sp_no_hand_recent()
        if hand_only and not c1 and no_hand > 0:
            verdict = (
                'Hand cover lapsed under a plan with no Hand track: only the '
                'Hand group stopped (legs did not), and %d frames without a '
                'Hand arrived in the last %d heartbeats, so the Hand holds '
                'where it was by design until the next Hand frame; not a link '
                'or firmware fault (BUG-119)' % (no_hand, _HANDLESS_WINDOW_HB))
        elif clean and dropped:
            # 2026-11-13: the forward-gap check alone called both LANE_REFUSED
            # ends "clean" while the drain had discarded the knot between the
            # playing frame and its successor (a 50 ms stamp gap on the wire).
            verdict = (
                'host forward cadence below the cover BUT this node dropped a '
                'knot: forward gap %.1f ms (p99 %.1f, open %.1f), bridge loop '
                'gap %.1f ms, all below the ~%.0f ms cover, yet the :5557 drain '
                'discarded an older frame in the last ~%.0f s, so the forwarded '
                'stamps skipped a knot and the surviving frame had to arrive '
                'before the playing cover ran out; read the STOP record (stamp '
                'gap, successor arrival) and fw_sched'
                % (fwd.max_ms, fwd.p99_ms, open_ms, loop.max_ms, cover_ms,
                   _SP_DROP_WINDOW_S))
        elif clean:
            verdict = (
                'host forward cadence clean, no knot dropped at the drain, '
                'cover expired downstream or at a stamp: forward gap '
                '%.1f ms (p99 %.1f, open %.1f), bridge loop gap %.1f ms, all '
                'below the ~%.0f ms cover, and the :5557 drain discarded no '
                'frame in the last ~%.0f s (checked: send spacing and drain '
                'discards; NOT checked: an emitter-side stamp skip, see '
                '/trajectory/status); read fw_sched (frame age > %.0f ms = '
                'arrived late and dropped as expired: link or net task; small '
                'ages = stamps or the ISR)'
                % (fwd.max_ms, fwd.p99_ms, open_ms, loop.max_ms,
                   cover_ms, _SP_DROP_WINDOW_S, SCHED_COVER_SPAN_MS))
        else:
            verdict = (
                'a lane cover (Hand ~%.0f ms, legs ~%.0f ms) expired. Candidates: emitter gap '
                '(setpoints arrived late) vs bridge forwarding gap (this node '
                'starved). Window maxima: forward gap %.1f ms (p99 %.1f, open '
                '%.1f), bridge loop gap %.1f ms. Loop gap near the forward gap '
                '= bridge stall; loop gap small = the stream itself was late '
                '(see /trajectory/status max_emit_gap_ms)'
                % (cover_ms, SCHED_COVER_LEG_MS, fwd.max_ms, fwd.p99_ms,
                   open_ms, loop.max_ms))
        if c1:
            verdict = (
                'Hand C1 stop (fast upstroke): the Hand\'s cover ended at '
                '%.0f ms with no newer frame; ' % HAND_C1_COVER_MS) + verdict
        fw = self._sched_fw_summary()
        self.get_logger().warning(
            'firmware scheduler STOP (+%d, total %d) %s: %s%s. %s'
            % (total - prev, total, where, verdict,
               ('. ' + fw) if fw else '', drop_note))

    def _log_stop_records(self, hb, now=None) -> None:
        """FEAT-46: log each new firmware STOP record once, classified (stamp
        gap / mapping step / queued, not promoted / none of these, with the
        numbers), when its next-frame part arrives or 1 s after the record
        first appears. The STOP WARN above stays as it is; this line follows
        it. Advisory only, on the 10 Hz link_status timer; never raises."""
        t = time.monotonic() if now is None else float(now)
        try:
            lines = self._stop_record_log.update(hb, t)
        except Exception:  # noqa: BLE001 -- a diagnostic must not kill the timer
            return
        if not lines:
            return
        _recent, drop_note = self._sp_drop_note(time.monotonic())
        for line in lines:
            self.get_logger().warning('firmware ' + line + '; ' + drop_note)

    def _drain_stall_ring(self) -> None:
        """Log one INFO line per recorded setpoint-loop stall (10 Hz timer).

        The line carries the stall's own end time (epoch s), not the log time.
        """
        events, lost = self._stall_ring.drain()
        for epoch, gap_ms, fwd_ms in events[:_STALL_LOG_LINES_PER_TICK]:
            fwd = '' if fwd_ms is None else ' (forward gap %.1f ms)' % fwd_ms
            self.get_logger().info(
                'setpoint loop stall: gap %.1f ms ending at %.6f%s' % (gap_ms, epoch, fwd))
        if len(events) > _STALL_LOG_LINES_PER_TICK:
            self.get_logger().info(
                'setpoint loop stall: %d further event(s) not listed (cap %d lines per tick)'
                % (len(events) - _STALL_LOG_LINES_PER_TICK, _STALL_LOG_LINES_PER_TICK))
        if lost:
            self.get_logger().info(
                'setpoint loop stall: %d older event(s) overwritten before they were logged' % lost)

    def _update_gap_snapshot(self) -> None:
        """Snapshot the forwarding-gap monitors (10 Hz timer) and WARN once per
        episode when the forward or loop gap exceeds the firmware STOP cover."""
        try:
            self._drain_stall_ring()
        except Exception:  # noqa: BLE001 -- a diagnostic must not skip the cover WARN below
            pass
        now = time.monotonic()
        if self._fwd is not None:
            self._fwd_poll()
            fwd, loop = self._fwd_gap_snapshot(now)
        else:
            fwd = self._fwd_gap.snapshot(now)
            loop = self._loop_gap.snapshot(now, with_p99=False)
        self._gap_snap = (fwd, loop)
        if (self._mpc_active
                and self._fwd_gap_latch.update(max(fwd.max_ms, loop.max_ms))):
            self.get_logger().warning(
                'setpoint forwarding gap exceeded the ~%.0f ms firmware STOP '
                'cover: forward gap %.1f ms, bridge loop gap %.1f ms (loop '
                'gap large = this node was starved; small = the stream was '
                'late)' % (SCHED_COVER_MS, fwd.max_ms, loop.max_ms))

    def _publish_link_status(self):
        """Publish link_status as a DiagnosticStatus.

        Surfaces the Teensy's reported link/fault/bus health AND the bridge's
        own view of link liveness (heartbeat age) plus — critically — the
        ``mpc_active`` flag we are sending, so an operator can confirm at a
        glance that setpoint output is disabled.
        """
        # FEAT-72: wall time this 10 Hz callback started (the bag's receive time is
        # the END of it, after ~590 lines): the stall-phase probe's tick reference.
        tick_wall = time.time()
        try:
            with self._lock:
                hb = self._latest_heartbeat
                hb_gen = self._heartbeat_gen
                hb_sent = self._latest_heartbeat_sent
                diag = dict(self._latest_diag)
                diag_mono = dict(self._latest_diag_mono)
            age_us = self._link_age_us()
            # The alarmed latency monitor's one evaluation point (it needs the
            # 10 Hz heartbeat this method already holds). Runs BEFORE the level
            # is decided and never touches it — advisory, by contract.
            latency_monitor = self._latency_monitor_step(hb, hb_gen)
            self._update_gap_snapshot()
            # F3/C2 — throttled per-axis ODrive error decode onto the node log.
            # Rides this 10 Hz timer (see _log_odrive_errors for why this one)
            # and, like the latency monitor, is ADVISORY: it reads the diag
            # cache and writes only to the logger, never to msg.level.
            self._log_odrive_errors()

            # FW 23 HB_STALE_MASK (2d/2c above) — throttled diagnostic WARN when
            # any axis's ODrive heartbeat is stale. NEVER a fault: the axis's
            # other CAN traffic (encoder, iq, ...) keeps the axis-silence
            # watchdog (CAN_BUS_DOWN) from tripping, and this mask exists
            # precisely to make that class of dropout visible while it stays
            # non-fatal. See logbook/2026-09-15-fw23-axis-silence-watchdog.md.
            if hb is not None:
                hb_stale_mask = ((int(hb.flags) & _T2J_HB_STALE_MASK)
                                  >> _T2J_HB_STALE_SHIFT)
                self._track_hb_stale_episodes(hb_stale_mask)
                self._note_sched_sample(hb, hb_gen)
                self._note_downlink_sample(hb, hb_gen, hb_sent)
                sr = getattr(hb, 'sr_seq', None)
                self._warn_on_sched_stop(
                    int(hb.sched_stops),
                    sr_seq=None if sr is None else tuple(int(v) for v in sr))
                self._log_stop_records(hb)

            msg = DiagnosticStatus()
            msg.name = 'teensy/link'
            msg.hardware_id = 'can_bridge_teensy'

            # Bridge-side liveness view (independent of the Teensy's self-report).
            if age_us is None:
                bridge_link = 'NO_HEARTBEAT'
            elif age_us > self._heartbeat_timeout_s * 1e6:
                bridge_link = 'LOST'
            else:
                bridge_link = 'UP'

            teensy_link = (_enum_name(LinkState, hb.link_state)
                           if hb is not None else 'UNKNOWN')
            teensy_fault = self._published_fault_state(hb)

            # Level: ERROR on lost link or any non-NONE Teensy fault; OK otherwise.
            fault_active = hb is not None and int(hb.fault_state) != int(FaultState.NONE)

            # Announce guard fault-state EDGES on the node log. Until this landed the
            # firmware could latch an E-STOP in total silence: /link_status carried
            # fault_state but was not recorded in the rosbag, and nothing was logged,
            # so an operator saw only "the robot stopped responding" and DEACTIVATE
            # coming back ERR_BUS_DOWN. Edge-triggered (not per-tick) so a latched
            # fault does not spam the 5 Hz timer.
            if hb is not None:
                self._log_can_bus_edges(hb)
                self._check_arm_refused(hb)
                fs = int(hb.fault_state)
                if fs != self._last_fault_state:
                    if fs != int(FaultState.NONE):
                        self._imu_on_fault(from_none=self._last_fault_state in (None, int(FaultState.NONE)))
                        leg_hint = self._guard_fault_leg_hint()
                        # For a MAX_DEVIATION latch the single culprit leg is not
                        # the whole story — a fast coordinated move loads every
                        # leg, so the raw per-leg deviation vector gives the
                        # multi-leg context (which OTHER legs were near the limit)
                        # that the frozen single-leg snapshot cannot. Never
                        # re-threshold MAX_DEVIATION_REV here (hand-authored
                        # firmware constant, no generated mirror, changing today).
                        dev_ctx = ''
                        if fs == int(FaultState.MAX_DEVIATION):
                            dev_ctx = (' live_dev=['
                                       + ','.join(f'{d:+.2f}'
                                                  for d in hb.live_deviation)
                                       + '] rev')
                        if fs == int(FaultState.HAND_STALL):
                            # FW 48 (BUG-123): one unambiguous line naming the
                            # guard, the action (Hand IDLE, Legs held) and the
                            # recovery. The Hand's Diagnostic carries the iq.
                            dg6 = self._latest_diag.get(_HAND_AXIS)
                            self.get_logger().error(
                                'Teensy guard FAULT: '
                                + activate_mod.hand_lane_stall_line(
                                    float(dg6.iq_measured) if dg6 is not None else float('nan'),
                                    float(dg6.temp_motor) if dg6 is not None else float('nan')))
                        elif fs == int(FaultState.CAN_BUS_DOWN):
                            # FW 23 (2026-09-15): CAN_BUS_DOWN is the axis-silence
                            # watchdog, not a latched-until-CLEAR_ERRORS fault — it
                            # self-clears once every present leg is alive again, and
                            # the firmware stows on the clear. Telling the operator to
                            # run /clear_errors here is actively wrong (there is
                            # nothing to clear) and was the exact gap the 2026-09-15
                            # R3 double-trip forensics flagged
                            # (logbook/2026-09-15-fw23-axis-silence-watchdog.md, "Host
                            # follow-on"). Use the trip latch HeartbeatT2J carries
                            # for this fault alone (can_fault_leg/_age_ms/_count) —
                            # NOT cleared by the self-clear, so it still names the
                            # culprit after the stow.
                            # `can_fault_leg` is an AXIS id (6 = the Hand):
                            # name it through _axis_label so the Hand is never
                            # reported as "leg 6" (BUG-1).
                            axis_no = int(hb.can_fault_leg)
                            axis_str = ('leg unknown' if axis_no == 0xFF
                                        else _axis_label(axis_no))
                            self.get_logger().error(
                                f'Teensy guard FAULT: CAN_BUS_DOWN — {axis_str} '
                                f'silent on the Jugglebot bus for '
                                f'{int(hb.can_fault_age_ms)} ms (trip #'
                                f'{int(hb.can_fault_count)} since boot): leg output '
                                f'suppressed; the firmware stows and self-clears '
                                f'when every leg is alive again — no CLEAR_ERRORS '
                                f'needed; re-ACTIVATE after the stow')
                        else:
                            self.get_logger().error(
                                f'Teensy guard FAULT LATCHED: fault_state={teensy_fault}'
                                f'{leg_hint}{dev_ctx} — leg output is now SUPPRESSED '
                                f'and every leg command (incl. DEACTIVATE, which '
                                f'returns ERR_BUS_DOWN) will be refused. Recover with: '
                                f'ros2 service call /clear_errors std_srvs/srv/Trigger')
                        # Anchor the persistent-reminder cadence to this edge so the
                        # first repeat lands _GUARD_LATCH_REPEAT_S later, not on the
                        # very next 10 Hz tick.
                        self._last_guard_latch_log_t = time.monotonic()
                    elif self._last_fault_state is not None:
                        if self._last_fault_state == int(FaultState.CAN_BUS_DOWN):
                            self.get_logger().info(
                                'Teensy guard fault cleared (fault_state=NONE) — '
                                'CAN_BUS_DOWN self-cleared and the firmware stowed; '
                                'leg output re-enabled (no CLEAR_ERRORS was needed).')
                        else:
                            self.get_logger().info(
                                'Teensy guard fault cleared (fault_state=NONE) — leg '
                                'output re-enabled.')
                        self._last_guard_latch_log_t = None
                    self._last_fault_state = fs

            # Persistent reminder while the latch PERSISTS: the edge log above fires
            # once, so without this a latched E-STOP goes silent after one line. Emit
            # a short unmissable ERROR every _GUARD_LATCH_REPEAT_S until CLEAR_ERRORS.
            # Rate-EXACT off a monotonic timestamp (never throttle_duration_sec).
            if fault_active:
                now = time.monotonic()
                if (self._last_guard_latch_log_t is None
                        or now - self._last_guard_latch_log_t >= _GUARD_LATCH_REPEAT_S):
                    self._last_guard_latch_log_t = now
                    leg_hint = self._guard_fault_leg_hint()
                    self.get_logger().error(
                        f'TEENSY GUARD LATCHED ({teensy_fault}){leg_hint} — leg '
                        f'output suppressed; CLEAR_ERRORS required')
            if bridge_link in ('LOST', 'NO_HEARTBEAT') or fault_active:
                msg.level = DiagnosticStatus.ERROR
                msg.message = f'link={bridge_link} fault={teensy_fault}'
            elif teensy_link == 'DEGRADED':
                msg.level = DiagnosticStatus.WARN
                msg.message = 'link degraded'
            else:
                msg.level = DiagnosticStatus.OK
                msg.message = 'OK'

            # Surface the bridge's own deferred-stow latch (Commit 2). When
            # bridge_stow_pending=1 after a reconnect, a mid-run link loss
            # happened and the platform needs stowing (no auto-stow RPC yet).
            if self._link_latch.stow_pending:
                msg.level = DiagnosticStatus.ERROR
                if msg.message == 'OK':
                    msg.message = 'stow pending (mid-run link loss)'

            stats = self._client.stats
            values = [
                KeyValue(key='bridge_link', value=bridge_link),
                KeyValue(key='teensy_link', value=teensy_link),
                KeyValue(key='fault_state', value=teensy_fault),
                KeyValue(key='mpc_active', value=str(int(self._mpc_active))),
                KeyValue(key='bridge_link_lost',
                         value=str(int(self._link_latch.link_lost))),
                KeyValue(key='bridge_stow_pending',
                         value=str(int(self._link_latch.stow_pending))),
                # cold-start cache visibility (the powered bring-up sitting
                # confirms the boot read landed and the right is_homed surfaced).
                KeyValue(key='cold_start_is_homed',
                         value=str(int(self._cold_start_state.is_homed))),
                KeyValue(key='cold_start_authoritative',
                         value=str(int(self._cold_start_authoritative))),
                # /robot_state publishes that were SKIPPED because the
                # telemetry latch had not moved since the previous one (see the
                # honesty gate in _publish_robot_state). Cumulative since node
                # start; the consumer differences two samples. Nominal is a
                # steady trickle — the 100 Hz publish timer and the ~100 Hz
                # TELEMETRY arrival beat against each other, so a few skips per
                # second is the two rates staying honest, not a fault. A count
                # that climbs toward the full 100/s means telemetry has slowed or
                # stopped, which /link_status's own staleness rows explain.
                KeyValue(key='robot_state_stale_skips',
                         value=str(int(self._robot_state_stale_skips))),
                # Platform-Teensy firmware identity. On THIS box `ros2 topic echo`
                # gives false negatives on high-rate RELIABLE topics
                # (reference_ros2_topic_echo_flaky_foxy), and robot_state runs at
                # 100 Hz — so link_status at 10 Hz is the surface a bench operator
                # can actually read, and it is the one the runbook cites.
                KeyValue(key='platform_fw_version',
                         value=self._platform_fw_version_str()),
                # ODrive firmware per axis — distinct from the Platform-Teensy row
                # above. The firmware_validated bool only asserts group consistency,
                # so the actual triples (plus Get_Version's fourth byte) are the only
                # bench evidence of what the drives are running.
                KeyValue(key='odrive_fw_versions',
                         value=self._odrive_fw_versions_str()),
                # Ball Butler ODrives (axes 7-8, CAN1) — a SEPARATE row from the
                # Jugglebot one above because they come from a separate RPC on a
                # separate bus with a separate (advisory) verdict, and because a
                # pre-FW-20 bridge can answer one and not the other. Merging them
                # would make "the bridge cannot be asked" indistinguishable from
                # "the axes did not answer".
                KeyValue(key='bb_odrive_fw_versions',
                         value=self._bb_odrive_fw_versions_str()),
                # Ball Butler's own Teensy (FwUpdate.h FW_VERSION), read by the
                # side-effect-free BB_FW_INFO relay. Its own row for the same
                # reason as the line above: a different board, a different ask.
                KeyValue(key='bb_fw_version',
                         value=self._bb_fw_version_str()),
                # Ball Butler receive-ring health + uptime (BB FW 10, BUG-133):
                # 'absent' until the first STATUS frame (an FW 9 board never
                # sends one), so a missing number never reads as a clean ring.
                *self._bb_status_kvs(),
                # Hand ball-present sensor: tri-state word + miss count + the
                # RAW get_gpio_states word in hex. Rendered unconditionally
                # (never-seen reads 'unknown (never seen)') so an unflashed or
                # dead bridge is visible here rather than absent.
                # Hand-jam detector/recovery: IDLE / DISABLED / RUNNING:<step> /
                # the last outcome and its reason (motion/hand_jam.py).
                KeyValue(key='hand_jam', value=str(self._hand_jam_status)),
                KeyValue(key='hand_ball_sensor',
                         value=self._hand_ball_sensor_str()),
                # CAN3 wire-error instrument (bridge FW 5+). Renders
                # 'unknown (never seen)' against an older bridge rather than
                # vanishing, so a missing row never reads as a clean bus.
                KeyValue(key='can3_errors',
                         value=self._can3_errors_str()),
                # FW 57 (protocol 16): the sustained BUS_OFF verdict, the firmware
                # ladder state and the safety counters, one compact instrument row
                # each ('absent' before the first heartbeat). The same numbers the
                # console lines announce; read by differencing two captures.
                KeyValue(key='busoff_episodes',
                         value=self._busoff_row(hb)),
                KeyValue(key='fw_ladder',
                         value=self._ladder_row(hb)),
                KeyValue(key='fw_safety_counters',
                         value=self._safety_row(hb)),
                # Bridge TX-path pressure (bridge FW 9+; its hand_ops ack
                # tally was removed at PROTOCOL_VERSION 7 with the hand_ops
                # conduit — see teensy_link/rpc_args.py history). Renders
                # 'unknown (never seen)' against an older bridge rather than
                # vanishing, so a missing row never reads as no pressure.
                KeyValue(key='bridge_tx_diag',
                         value=self._bridge_tx_diag_str()),
                # Per-leg lead-clamp census (can-bridge FW 31+); renders
                # 'unknown (never seen)' against an older bridge, never zeros.
                KeyValue(key='leg_clamp_diag',
                         value=self._leg_clamp_diag_str()),
                # FW 53 (I-FW-19) Diagnostic flags: the Legs the can-bridge holds
                # Closed-loop above Stow after an aborted ladder (LEG_HELD), and
                # whether it reads the rig as the one-Leg bench (RIG_BENCH, Stow
                # gate exempt). From the same diag cache; '0' / 'none' on an
                # older board.
                KeyValue(key='legs_held', value=_legs_held_str(diag)),
                KeyValue(key='rig_bench', value=str(int(any(
                    int(d.flags) & DIAG_FLAG_RIG_BENCH
                    for a, d in diag.items() if int(a) <= _HAND_AXIS)))),
                # Can-bridge firmware identity, beside platform_fw_version
                # above — three Teensys share this bench and until now only one
                # of them said which build it was running. Warn-never-refuse:
                # a skew shows up here and in a BRIDGE_FW_CHECK log line, and
                # is never enforced.
                KeyValue(key='bridge_fw_version',
                         value=self._bridge_fw_version_str()),
                # The HOST half of the same currency question, deliberately
                # adjacent to the firmware half: '0' clean, '1' this node is
                # running a stale colcon install, 'unknown' the check could not
                # run. A bare token so a bag consumer can compare it exactly.
                #
                # WHY A PERSISTENT ROW AND NOT ONLY THE STARTUP LOG. The verdict
                # is logged once, at construction; /rosout recording races node
                # startup, and an operator (or an analysis script) joining a
                # bag mid-session would otherwise have no way to tell a fresh
                # node from the stale one that produced the 2026-08-14 S3 bag.
                # Same argument as bridge_fw_version's above.
                KeyValue(key='install_skew', value=self._install_skew),
                # The token alone cannot distinguish "source absent" from
                # "check errored", and on a '1' it cannot say WHICH side is
                # behind — which is the difference between rebuilding and
                # updating the checkout. The detail is static per process, so
                # it costs one string per publish and makes the bag
                # self-explanatory without the log.
                KeyValue(key='install_skew_detail',
                         value=self._install_skew_detail),
                # THE LATENCY MONITOR'S SUMMARY (2026-07-24 contract): the
                # highest active condition, 'OK' when clean. One token, in the
                # same message as uptime_ms below, so a bag or a GUI has a
                # single field to trend against bridge uptime instead of having
                # to join three diagnostics topics to notice a degrading
                # session. Published UNCONDITIONALLY (unlike uptime_ms, which
                # needs a heartbeat) — the monitor's clamp-duty input is exactly
                # the one that matters when heartbeats are patchy, and a row
                # that vanishes reads as no data, not as OK.
                #
                # The individual numbers behind the token are deliberately NOT
                # repeated here: leak, cache floor and lead_clamp_mask are all
                # already bagged (on /ring_diag, /cache_diag and this very
                # message), so the duty is reconstructible offline from the
                # sampling rule in _latency_monitor_sample_clamp.
                #
                # ADVISORY: it never touches msg.level. /link_status's level is
                # the link/fault channel the orchestrator reads, and a latency
                # advisory must not be able to colour it.
                KeyValue(key='latency_monitor', value=latency_monitor),
                # How the wall-clock ANCHOR the Teensy time-syncs to was stamped
                # (bridge-temporal-trustworthiness P2). 'kernel-midpoint' =
                # (kernel RX t2 + pre-send userspace t3)/2, which cancels this
                # node's processing delay out of the firmware's stamp + rtt/2.
                # 'userspace' = the pre-P2 t3-only stamp, i.e. the anchor carries
                # a +processing/2 bias again — a fallback that MUST be visible in
                # the bag rather than inferred. 'unknown' until the Teensy's
                # first TIME_OF_DAY_QUERY (boot, then every ~30 s).
                KeyValue(key='tod_stamp_mode',
                         value=self._tod.stamp_mode),
                # stamp_mode reports only the LAST query; a guard that fires
                # intermittently (e.g. NTP slew) leaves the mode reading
                # 'kernel-midpoint' while some anchors were userspace-stamped —
                # this count is the only artefact that reveals the flapping.
                KeyValue(key='tod_implausible_rx_stamps',
                         value=str(self._tod.implausible_rx_stamps)),
                KeyValue(key='setpoints_sent',
                         value=str(self._sp_pump.frames_built)),
                KeyValue(key='setpoints_rejected',
                         value=str(self._sp_pump.frames_rejected)),
                # Older frames the :5557 drain discarded in favour of a newer
                # one (newest-only forward; cumulative since node start). A
                # rise = a 50 ms stamp gap on the wire (2026-11-13 debrief).
                KeyValue(key='setpoints_coalesced',
                         value=str(self._sp_drops_total)),
                # Leg torque FF (ships ON since 2026-07-16). torque_ff_ramp is the live 0→1 ramp
                # multiplier — the operator watches this climb during the first arming
                # (tests/hardware/session_torque_ff.md, step S3). It reads 0 whenever
                # the feature is off, so a 0 here on an armed robot means "no FF", full
                # stop, with no ambiguity.
                KeyValue(key='torque_ff_enabled',
                         value=str(int(self._sp_pump.torque_ff_enabled))),
                KeyValue(key='torque_ff_ramp',
                         value=f'{self._sp_pump.torque_ff_ramp_scale():.3f}'),
                KeyValue(key='setpoints_without_ff',
                         value=str(self._sp_pump.frames_without_ff)),
                # Hand torque FF (C2FF, U3a). requested = the raw pump attribute
                # (what the ROS param asked for); effective = what actually
                # reaches the wire on a hand-bearing frame right now (see
                # SetpointPump._build — 0.0 on a legs-only frame, otherwise
                # this same value; the torque-scale readback gate was removed
                # 2026-09-15, see logbook/2026-09-15-hand-torque-ff-gate-removed.md).
                KeyValue(key='hand_torque_ff_gain_requested',
                         value=f'{self._sp_pump.hand_ff_gain:.4f}'),
                KeyValue(key='hand_torque_ff_gain_effective',
                         value=f'{self._sp_pump.hand_ff_gain:.4f}'),
                KeyValue(key='heartbeat_age_ms',
                         value=('n/a' if age_us is None else f'{age_us / 1000.0:.0f}')),
                KeyValue(key='rx_frames', value=str(stats.rx_frames)),
                KeyValue(key='tx_frames', value=str(stats.tx_frames)),
                KeyValue(key='crc_errors', value=str(stats.crc_errors)),
                KeyValue(key='decode_errors', value=str(stats.decode_errors)),
                # Aggregate RX sequence skips (teensy_link's _track_seq). It
                # rides HERE, not only on the 1 Hz /udp_diag, because the one
                # signal that separates a real dropped frame from a peer reboot
                # — uptime_ms, a few rows below — is on this message: a Teensy
                # restart costs exactly one gap (its TX seq statics have no
                # reset path, udp_link.cpp:41-42), and the two numbers must be
                # read from the same tick to tell those apart.
                KeyValue(key='seq_gaps', value=str(stats.seq_gaps)),
            ]
            if self._fwd is not None:
                values += self._fwd_link_status_values()
            if self._gil_switch_ms is not None:   # FEAT-72 arm C (absent = Python default)
                values.append(KeyValue(key='gil_switch_interval_ms',
                                       value='%.3f' % self._gil_switch_ms))
            # FEAT-72 stall-phase evidence (tools/probes/bridge_stall_phase.py).
            values.append(KeyValue(key='tick_wall_s', value='%.6f' % tick_wall))
            if hb is not None:
                values += [
                    KeyValue(key='bus1_health',
                             value=_enum_name(BusHealth, hb.bus1_health)),
                    KeyValue(key='bus2_health',
                             value=_enum_name(BusHealth, hb.bus2_health)),
                    # Cone (CAN2) health rides HeartbeatT2J.flags bits 4-5; an
                    # old flash leaves them 0 = UNKNOWN (BusHealth's zero value).
                    KeyValue(key='bus3_health',
                             value=_enum_name(BusHealth,
                                              (int(hb.flags) & _T2J_CONE_HEALTH_MASK)
                                              >> _T2J_CONE_HEALTH_SHIFT)),
                    KeyValue(key='uptime_ms', value=str(int(hb.uptime_ms))),
                    KeyValue(key='time_synced',
                             value=str(int(bool(hb.flags & _T2J_FLAG_TIME_SYNCED)))),
                    KeyValue(key='teensy_stow_pending',
                             value=str(int(bool(hb.flags & _T2J_FLAG_STOW_PENDING)))),
                    # A5 — the firmware's own arm state (bit3). Normally mirrors
                    # the host 'mpc_active' KeyValue one heartbeat late; a
                    # persistent split means the arm/disarm never took on the wire.
                    KeyValue(key='teensy_mpc_active',
                             value=str(int(bool(hb.flags & _T2J_FLAG_MPC_ACTIVE)))),
                    # Leg guard-deviation diagnostics (2026-07-10 forensics). Per-leg
                    # live deviation (u0-encoder, the MAX_DEVIATION guard quantity) +
                    # the lead-clamp bitmask, plus the frozen latch-event snapshot
                    # (which leg crossed + dev/u0/encoder at the trip). Recorded on
                    # /link_status so a future stutter/latch bag is self-diagnosing.
                    KeyValue(key='lead_clamp_mask',
                             value=str(int(hb.lead_clamp_mask))),
                    # Per-leg torque_ff ingest-clamp mask (firmware backstop,
                    # 2026-07-14): bit i = leg i's |torque_ff| was clamped to
                    # TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM at UDP ingest on the last
                    # accepted setpoint. Rides HeartbeatT2J.flags bits 8-13 (no
                    # wire-size change); 0 from a pre-clamp firmware. Nonzero
                    # means a producer exceeded the 0.25 wire-Nm backstop — the
                    # pump clamp (0.1451 wire-Nm at the 2026-07-15 scale) should always bind first, so
                    # any nonzero value here is a torque-path bug to chase.
                    KeyValue(key='torque_clamp_mask',
                             value=str((int(hb.flags) & _T2J_TORQUE_CLAMP_MASK)
                                       >> _T2J_TORQUE_CLAMP_SHIFT)),
                    # FW 22 scheduled-playback counters (surfaced 2026-09-18).
                    # `sched_refused` is the LATCHED SCHEDULED HOLD: a group in
                    # a stop/hold refused a discontinuous promotion
                    # (leg_interp.cpp:514-520), keeps holding, and the hand
                    # guard then deliberately measures the REFUSED incoming
                    # command against the encoder (leg_interp.cpp:1226-1228)
                    # instead of going quiet. That is exactly the first
                    # MAX_DEVIATION latch of the 2026-09-18 sitting — the hand
                    # did not move at all (held), `vel_ff_cmd` 0.00, the
                    # `pos_cmd` echo flat, and the guard tripped on a plan lane
                    # nobody was following. The counter names that state
                    # unambiguously and was on the wire all along, unread;
                    # `sched_stops` is how a group gets into the hold it then
                    # refuses out of (its cover expired), so the pair reads as
                    # one story in a bag.
                    KeyValue(key='sched_stops', value=str(int(hb.sched_stops))),
                    # Forwarding-thread gap monitors (1 s rolling window,
                    # 2026-11-01): the bridge's own view, independent of the
                    # emitter's max_emit_gap_ms (/trajectory/status).
                    KeyValue(key='max_forward_gap_ms',
                             value=f'{self._gap_snap[0].max_ms:.1f}'),
                    KeyValue(key='forward_gap_p99_ms',
                             value=f'{self._gap_snap[0].p99_ms:.1f}'),
                    KeyValue(key='max_loop_gap_ms',
                             value=f'{self._gap_snap[1].max_ms:.1f}'),
                    KeyValue(key='sched_refused',
                             value=str(int(hb.sched_refused))),
                    # The latch itself (flags bit 15), not just its counter:
                    # `sched_refused` keeps climbing one per refused frame,
                    # but only this bit says the latch is STILL set — what
                    # skill_node's goal-start refusal reads (R5 sitting 7).
                    KeyValue(key='sched_hold_latched',
                             value=str(int(bool(int(hb.flags)
                                                & _T2J_FLAG_SCHED_HOLD_LATCHED)))),
                    # FW 38 / PROTOCOL 11 (BUG-58): the rest of the firmware's
                    # scheduled-lane census (cumulative since boot, difference
                    # two samples) and this heartbeat window's frame-age census
                    # (rx_age = bridge now - the frame's t_start at queue entry;
                    # reset every heartbeat, so a bag holds every window).
                    *[KeyValue(key=k, value=str(int(getattr(hb, k))))
                      for k in ('sched_demoted',) + _SCHED_FW_COUNTERS
                      if k not in ('sched_refused',)],
                    KeyValue(key='rx_age_max_us',
                             value=('none' if int(hb.rx_age_max_us)
                                    == _RX_AGE_NONE
                                    else str(int(hb.rx_age_max_us)))),
                    *[KeyValue(key=k, value=str(int(getattr(hb, k))))
                      for k in _RX_AGE_BUCKETS],
                    # FW 40 / PROTOCOL 12 (FEAT-41): the firmware's downlink
                    # ledger (cumulative since the bridge booted) and the
                    # host's verdict on it. setpoints_lost = setpoints this
                    # node sent that never reached the firmware dispatcher,
                    # since this node first heard the bridge; 0 is the
                    # invariant, and so is dn_queue_dropped.
                    *[KeyValue(key=k, value=str(int(getattr(hb, k))))
                      for k in _DN_FW_COUNTERS],
                    KeyValue(key='setpoints_lost',
                             value=str(self._dn_loss.lost)),
                    # BUG-99 row 2: the scheduled-promotion discontinuity
                    # fields, uplinked since FW 22 and recorded nowhere. The
                    # *_dp_max / dv_max / da_max floats are armed-session
                    # maxima of |dp| (rev), |dv| (rev/s) and |da| (rev/s^2)
                    # at a scheduled promotion (Hand, and the max over Legs);
                    # *_promo_over are cumulative-since-boot counts of
                    # promotions over the firmware's continuity tolerance.
                    # Names are the wire fields'. Report-only.
                    *[KeyValue(key=k, value=f'{float(getattr(hb, k)):.6f}')
                      for k in _PROMO_MAX_FIELDS],
                    *[KeyValue(key=k, value=str(int(getattr(hb, k))))
                      for k in _PROMO_OVER_FIELDS],
                    # /recover_lane's progress (2026-10-13): idle|in_progress|
                    # done|failed, and the stage last entered (none|converge|
                    # rest|disarm|arm|confirm). trajectory_node and skill_node
                    # refuse new motion while `in_progress`.
                    KeyValue(key='lane_recovery', value=self._lane_recovery),
                    KeyValue(key='lane_recovery_stage',
                             value=self._lane_recovery_stage),
                    KeyValue(key='live_deviation',
                             value=','.join(f'{d:.4f}' for d in hb.live_deviation)),
                    KeyValue(key='max_dev_leg',
                             value=('none' if int(hb.max_dev_leg) == 0xFF
                                    else str(int(hb.max_dev_leg)))),
                    KeyValue(key='max_dev_value', value=f'{hb.max_dev_value:.4f}'),
                    KeyValue(key='max_dev_u0', value=f'{hb.max_dev_u0:.4f}'),
                    KeyValue(key='max_dev_enc', value=f'{hb.max_dev_enc:.4f}'),
                    # Direct culprit-leg field for rosbags/GUI: the frozen
                    # max_dev_leg snapshot BUT gated on an ACTIVE MAX_DEVIATION
                    # latch, so downstream consumers don't have to re-derive the
                    # gating. max_dev_leg alone persists after /clear_errors (it
                    # is 'last latch since boot'), which would read as a live
                    # culprit forever; this key is '' unless a MAX_DEVIATION latch
                    # is currently held.
                    KeyValue(key='guard_fault_leg',
                             value=(str(int(hb.max_dev_leg))
                                    if (int(hb.fault_state)
                                        == int(FaultState.MAX_DEVIATION)
                                        and int(hb.max_dev_leg) != 0xFF)
                                    else '')),
                    # CAN_BUS_DOWN trip latch (FW 23, 2026-09-15): WHICH leg went
                    # silent, how stale it was at the trip and how many trips this
                    # boot. Latched on the trip edge and, unlike fault_state, NOT
                    # cleared by the self-clear — so it still names the culprit
                    # after the stow. 255/0/0 from a pre-FW-23 firmware or a boot
                    # with no trip yet.
                    KeyValue(key='can_fault_leg',
                             value=str(int(hb.can_fault_leg))),
                    KeyValue(key='can_fault_age_ms',
                             value=str(int(hb.can_fault_age_ms))),
                    KeyValue(key='can_fault_count',
                             value=str(int(hb.can_fault_count))),
                    # HB_STALE_MASK (FW 23) — report-only per-axis heartbeat
                    # staleness, deliberately sharper (0.5 s) than the 2.0 s
                    # axis-silence watchdog and never fatal on its own. 0 from a
                    # pre-FW-23 firmware.
                    KeyValue(key='hb_stale_mask',
                             value=str((int(hb.flags) & _T2J_HB_STALE_MASK)
                                       >> _T2J_HB_STALE_SHIFT)),
                    KeyValue(key='hb_stale_axes',
                             value=(','.join(
                                 str(i) for i in range(_NUM_AXES)
                                 if ((int(hb.flags) & _T2J_HB_STALE_MASK)
                                     >> _T2J_HB_STALE_SHIFT) & (1 << i))
                                 or '-')),
                    # Cumulative COMPLETED dropout episodes per axis, and the
                    # longest one, both in axis order 0..6 (2026-09-17). The
                    # episode WARN is one line at a clearing edge, so a session
                    # needs a running census to answer "how often, and how bad"
                    # without grepping the whole log — and the 2026-09-17
                    # cadence (~15-35 s, rotating axes) is exactly what a
                    # before/after comparison on the frame-drop plan needs.
                    # TWO joined keys, not 14 per-axis ones: this 10 Hz callback
                    # already publishes ~60 KeyValues and is the prime suspect
                    # for the 64 ms publish stall that caused the SETPOINT_STALE
                    # latch in the same sitting — it must not grow for
                    # cosmetics.
                    KeyValue(key='hb_stale_episodes',
                             value=','.join(str(int(v))
                                            for v in self._hb_stale_episodes)),
                    KeyValue(key='hb_stale_episode_ms_max',
                             value=','.join(str(int(v))
                                            for v in self._hb_stale_ms_max)),
                ]
            # Per-axis DIAGNOSTIC.flags bit0 (heartbeat stale) for legs 0-5 —
            # the leg-axis equivalent of the BB 7/8 gate in
            # _bb_motor_states_for_robot_state (flags & _DIAG_FLAG_HB_STALE).
            # Freshness-gated the same way _log_odrive_errors is: a frozen diag
            # cache from a dead link must read silent, not perpetually stale.
            now_mono = time.monotonic()
            stale_legs = [
                axis for axis in range(_NUM_LEGS)
                if axis in diag
                and (now_mono - diag_mono.get(axis, 0.0)) <= _DIAG_NARRATE_FRESH_S
                and (int(diag[axis].flags) & _DIAG_FLAG_HB_STALE)
            ]
            # 2.0 s threshold (per-axis DiagnosticPayload bit 0, 1 Hz) — the
            # coarse sibling of hb_stale_axes above (HeartbeatT2J HB_STALE_MASK,
            # 0.5 s, 10 Hz). Neither is a fault since FW 23.
            values.append(KeyValue(
                key='diag_hb_stale_legs',
                value=(','.join(str(a) for a in stale_legs) or '-')))
            msg.values = values
            self.link_status_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Link status publish error: {e}",
                                    throttle_duration_sec=5.0)

    def _publish_bb_odrive(self):
        """Publish /bb/odrive_diag: BB pitch(7)/hand(8) ODrive temps, current, state.

        The can-bridge sends these on CAN1 as DIAGNOSTIC frames with axis_id 7/8,
        which _on_diagnostic stashes in self._latest_diag. Flat-array layout (8
        floats): [pitch_fet, pitch_motor, pitch_iq_meas, pitch_state,
                  hand_fet,  hand_motor,  hand_iq_meas,  hand_state]. Suppressed
        until at least one BB ODrive frame has arrived (avoids phantom zeros).
        """
        with self._lock:
            dp = self._latest_diag.get(7)
            dh = self._latest_diag.get(8)
        if dp is None and dh is None:
            return
        def quad(d):
            if d is None:
                return [float('nan')] * 4
            return [float(d.temp_fet), float(d.temp_motor),
                    float(d.iq_measured), float(d.axis_state)]
        msg = Float32MultiArray()
        msg.data = quad(dp) + quad(dh)
        self.bb_odrive_pub.publish(msg)

    def _publish_profile(self):
        """Publish profile (firmware instrumentation) as DiagnosticStatus."""
        try:
            with self._lock:
                pr = self._latest_profile
            if pr is None:
                return
            msg = DiagnosticStatus()
            msg.name = 'teensy/profile'
            msg.hardware_id = 'can_bridge_teensy'
            # interp deadline misses are the headline health signal.
            msg.level = (DiagnosticStatus.WARN
                         if pr.interp_deadline_misses > 0
                         else DiagnosticStatus.OK)
            msg.message = (f'interp_misses={pr.interp_deadline_misses} '
                           f'heap={pr.free_heap_bytes}B')
            msg.values = [
                KeyValue(key='free_heap_bytes', value=str(pr.free_heap_bytes)),
                KeyValue(key='interp_deadline_misses',
                         value=str(pr.interp_deadline_misses)),
                KeyValue(key='interp_max_jitter_us',
                         value=str(pr.interp_max_jitter_us)),
                KeyValue(key='udp_rtt_us', value=str(pr.udp_rtt_us)),
                KeyValue(key='udp_jitter_us', value=str(pr.udp_jitter_us)),
                KeyValue(key='can1_util_pct', value=f'{pr.can1_util_x100 / 100.0:.1f}'),
                KeyValue(key='can2_util_pct', value=f'{pr.can2_util_x100 / 100.0:.1f}'),
                KeyValue(key='can3_util_pct', value=f'{pr.can3_util_x100 / 100.0:.1f}'),
                KeyValue(key='can1_rx', value=str(pr.can1_rx)),
                KeyValue(key='can1_tx', value=str(pr.can1_tx)),
                KeyValue(key='can2_rx', value=str(pr.can2_rx)),
                KeyValue(key='can2_tx', value=str(pr.can2_tx)),
                KeyValue(key='can3_rx', value=str(pr.can3_rx)),
                KeyValue(key='can3_tx', value=str(pr.can3_tx)),
                KeyValue(key='cpu_pct_x100',
                         value=','.join(str(c) for c in pr.cpu_pct_x100)),
            ]
            self.profile_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Profile publish error: {e}",
                                    throttle_duration_sec=5.0)

    def _stall_watchdog_start(self) -> None:
        """BUG-129: start the stall watchdog when the ``stall_watchdog`` parameter is true.

        Never raises: a diagnostic that fails to start logs one WARN and leaves
        the node exactly as it would be with the parameter off.
        """
        if not bool(self.get_parameter('stall_watchdog').value):
            return
        try:
            from jugglebot.stall_watchdog import StallWatchdog
            out_dir = str(self.get_parameter('stall_watchdog_dir').value or '')
            if not out_dir:
                import teensy_link as _tl
                root = os.path.dirname(os.path.dirname(os.path.abspath(_tl.__file__)))
                out_dir = os.path.join(root, 'temp', 'logs')
            self._stall_wd = StallWatchdog(
                out_dir, 'teensy_bridge_node',
                timeout_s=float(self.get_parameter('stall_watchdog_timeout_s').value),
                heartbeat=self._setpoint_loop_age_s,
                log_warn=lambda m: self.get_logger().warn(m)).start()
            self.get_logger().info(
                f'stall watchdog on: timeout {self._stall_wd.timeout_s * 1e3:.0f} ms, '
                f'stacks to {self._stall_wd.out_dir} (BUG-129)')
        except Exception as e:  # noqa: BLE001
            self._stall_wd = None
            self.get_logger().warn(f'stall watchdog not started: {e!r}')

    def _setpoint_loop_age_s(self):
        """Seconds since the setpoint loop's last iteration; None while it is not running.

        Watchdog thread only. Lock-free on purpose: it must never make the
        setpoint thread wait (GapTracker.last_unlocked).
        """
        t = getattr(self, '_sp_thread', None)
        if t is None or not t.is_alive():
            return None
        last = self._loop_gap.last_unlocked()
        return None if last is None else max(0.0, time.monotonic() - last)

    def _gc_probe_tick(self):
        """BUG-58: drain the GC probe and log it (1 Hz timer; probe on only)."""
        from jugglebot import gc_probe as _gcp
        s = self._gc_probe.summary()
        line = _gcp.format_summary('teensy_bridge_node', s,
                                  self._gc_probe.state())
        # DEBUG: recorded in launch.log and the bag's /rosout, hidden on the operator's
        # screen (owner, 2026-11-22). A pause over WARN_PAUSE_MS still prints as a WARN.
        self.get_logger().debug(line)
        if s['max_ms'] > _gcp.WARN_PAUSE_MS:
            self.get_logger().warning(line)

    def _publish_udp_diag(self):
        """Publish the per-message-type UDP link census as DiagnosticStatus.

        One row per :class:`MsgType` per direction, by enum NAME:
        ``rx_<TYPE_NAME>`` / ``tx_<TYPE_NAME>`` (every type, every tick — a
        never-seen type is an honest ``0``, not an absent row).
        There is deliberately NO per-type ``gap_<TYPE_NAME>`` row: the wire
        carries one shared sequence counter per (channel, direction), so a
        per-type gap count only measured how often another type interleaved
        (``logbook/2026-08-25-udp-gap-column-artifact.md``).
        Aggregates ride alongside in lower case — ``rx_frames``/``tx_frames``/
        ``crc_errors``/``decode_errors``/``drain_capped``/``seq_gaps``
        — and the case split is load-bearing: it is what lets a consumer tell a
        per-type row from an aggregate with a pattern rather than a hardcoded
        inventory (``udp-traffic.js``'s ``PER_TYPE_KEY_RE``).

        **Counters, not rates.** A rate computed here would be a rate over
        whatever interval this timer actually fired on, and the rosbag would
        record the derived number with the divisor thrown away. Cumulative
        counters are differenceable offline by anything, at any window; the GUI
        does exactly that (Δcount/Δt over its own arrival timestamps).

        ``sum(rx_<TYPE>) <= rx_frames``: the difference is the frames that
        failed CRC or structural decode, plus any frame whose msg_type this
        build's enum does not name. See :class:`teensy_link.LinkStats`.

        The stats object is snapshotted ONCE per tick so every row in a message
        comes from the same instant — a per-row read would let the RX thread
        advance underneath the loop and publish an internally inconsistent
        census (rx_frames from before a burst, per-type counts from after).
        """
        try:
            stats = self._client.stats.snapshot()

            values = []
            for t in MsgType:
                name = t.name
                tid = int(t)
                values.append(KeyValue(key=f'rx_{name}',
                                       value=str(stats.rx_count_by_type.get(tid, 0))))
                values.append(KeyValue(key=f'tx_{name}',
                                       value=str(stats.tx_count_by_type.get(tid, 0))))

            values += [
                KeyValue(key='rx_frames', value=str(stats.rx_frames)),
                KeyValue(key='tx_frames', value=str(stats.tx_frames)),
                KeyValue(key='crc_errors', value=str(stats.crc_errors)),
                KeyValue(key='decode_errors', value=str(stats.decode_errors)),
                KeyValue(key='drain_capped', value=str(stats.drain_capped)),
                # Aggregate RX sequence skips, both sockets tracked apart.
                # The STREAM half is the same quantity the Teensy counts for
                # the downlink (track_downlink_seq, udp_link.cpp:72) and the
                # two ends are directly comparable there. The RPC half has NO
                # far-end counterpart — the Teensy's counter is gated
                # `if (!is_rpc)` (udp_link.cpp:107) — so this TOTAL can carry
                # RPC gaps the far end never counted. LOWER case, like its
                # neighbours: the case split is what routes it to the GUI's
                # aggregate footer instead of a per-type row.
                KeyValue(key='seq_gaps', value=str(stats.seq_gaps)),
            ]

            # Level off the error DELTA (see _udp_diag_prev_errors). ADVISORY,
            # like /profile's: nothing gates on this topic, and the link/fault
            # channel an orchestrator reads is /link_status.
            errors = int(stats.crc_errors) + int(stats.decode_errors)
            new_errors = (0 if self._udp_diag_prev_errors < 0
                          else errors - self._udp_diag_prev_errors)
            self._udp_diag_prev_errors = errors

            msg = DiagnosticStatus()
            msg.name = 'teensy/udp'
            msg.hardware_id = 'can_bridge_teensy'
            msg.level = (DiagnosticStatus.WARN if new_errors > 0
                         else DiagnosticStatus.OK)
            msg.message = (f'rx={stats.rx_frames} tx={stats.tx_frames} '
                           f'crc={stats.crc_errors} decode={stats.decode_errors}')
            msg.values = values
            self.udp_diag_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"UDP diag publish error: {e}",
                                    throttle_duration_sec=5.0)

    # ═══════════════════════════════════════════════════════════
    # RPC service surface (Commit 4)
    # ═══════════════════════════════════════════════════════════

    def _call_rpc(self, method, args=b"", *, timeout=None, retries=None,
                  stow_gate=None):
        """Issue an RPC; return (success, message, result_blob).

        Blocks on the calling thread until the response arrives (decoded on the
        RX thread) or the timeout × retries budget expires. RpcError (RpcTimeout
        included, as a subclass) is caught and reported as (False, message).

        This is the single choke point every outbound RPC passes through.

        ``stow_gate``: ``(axis, requested_state)`` for the per-axis requests the
        can-bridge FW 53 Stow gate can refuse (SET_AXIS_STATE, REBOOT_ODRIVES,
        SDO_WRITE). An ERR_REJECTED that ``rpc_args.requires_platform_at_stow``
        covers, and that the Armed gate does not already explain, is named as
        "Platform not at Stow" with ``rpc_args.STOW_REFUSAL_HINT``.
        """
        try:
            result = self._rpc.call(int(method), args,
                                    timeout=timeout, retries=retries)
            return True, 'OK', result
        except RpcError as e:
            msg = self._annotate_rpc_error(str(e))
            # FW 52 (BUG-99 D1): name the Armed reconfiguration gate at the point of
            # failure, so a refusal never reads as a mystery ERR_REJECTED.
            rejected = int(getattr(e, 'status', -1)) == int(p.RpcStatus.ERR_REJECTED)
            if (rejected and int(method) in _ARMED_GATED_METHODS
                    and self._armed_anywhere()
                    and (stow_gate is None
                         or rpc_args.refused_while_armed(method, *stow_gate))):
                msg = f'{msg} — {rpc_args.ARMED_REFUSAL_HINT}'
            elif (rejected and stow_gate is not None
                    and rpc_args.requires_platform_at_stow(method, *stow_gate)):
                msg = f'{msg} — Platform not at Stow: {rpc_args.STOW_REFUSAL_HINT}'
            # FW 57 (U7b): a firmware ladder owns the axis. Named, logged at ERROR with the
            # ladder, returned as a refusal; never retried here (the caller decides, and
            # the host's own operations wait for the ladder end before configuring).
            if int(getattr(e, 'status', -1)) == int(p.RpcStatus.ERR_LADDER_ACTIVE):
                msg = f'{msg} — {self._ladder_refusal_text()}'
                self.get_logger().error(f'RPC refused by a firmware ladder: {msg}')
            return False, msg, b""

    @staticmethod
    def _rpc_status_token(message: str) -> str:
        """The RpcStatus NAME inside a ``_call_rpc`` failure message
        (``RpcError`` renders ``"<METHOD>: <STATUS> ..."``); '' if absent."""
        hit = re.search(r'\b(ERR_[A-Z_]+)\b', message or '')
        return hit.group(1) if hit else ''

    def _annotate_rpc_error(self, message: str) -> str:
        """Disambiguate ERR_BUS_DOWN, which the firmware overloads three ways.

        ``leg_deactivate.cpp:deactivate_allowed`` (and the activate/relay/hand
        analogues) return ERR_BUS_DOWN for a WARN/BUS_OFF bus, for
        ``fault_can_bus_down()``, AND for ``fault_guard_mode() == ESTOP`` — a
        latched guard on a perfectly healthy bus. The bare status therefore sends
        an operator hunting a CAN fault that does not exist (2026-07-09: a
        MAX_DEVIATION E-STOP surfaced only as "DEACTIVATE rejected:
        ERR_BUS_DOWN"). Append the live fault_state so the real cause is named at
        the point of failure.
        """
        if 'ERR_BUS_DOWN' not in message:
            return message
        with self._lock:
            hb = self._latest_heartbeat
        if hb is None:
            return message
        fs = int(hb.fault_state)
        if fs != int(FaultState.NONE):
            return (f'{message} — NOTE: ERR_BUS_DOWN also covers a latched guard '
                    f'E-STOP, and fault_state={_enum_name(FaultState, fs)} is '
                    f'currently latched. The bus is likely fine. Clear it with: '
                    f'ros2 service call /clear_errors std_srvs/srv/Trigger')
        return (f'{message} — guard is not faulted (fault_state=NONE), so this is a '
                f'genuine bus condition (CAN3 WARN/BUS_OFF or down)')

    # ── Tested node methods (one per RpcMethod) — the reusable surface ──
    # Arg encoding (rpc_args, codegen-hoisted) + RpcClient call. ROS service
    # wrappers for the arg-bearing per-axis ops await new .srv types; the
    # encodings are fully covered by tests/ros/test_teensy_bridge_node_rpc.py.

    def teensy_set_axis_state(self, axis, state):
        return self._call_rpc(RpcMethod.SET_AXIS_STATE,
                              rpc_args.encode_set_axis_state(axis, state),
                              stow_gate=(axis, state))

    def teensy_set_controller_mode(self, axis, ctrl, input_mode):
        return self._call_rpc(RpcMethod.SET_CONTROLLER_MODE,
                              rpc_args.encode_set_controller_mode(axis, ctrl, input_mode))

    def teensy_set_vel_curr_limits(self, axis, vel_limit, curr_limit, **kw):
        return self._call_rpc(RpcMethod.SET_VEL_CURR_LIMITS,
                              rpc_args.encode_set_vel_curr_limits(axis, vel_limit, curr_limit),
                              **kw)

    def _hand_move_reply(self, get_blob):
        """Classify one HAND_MOVE_TO reply into ``(ok, status, message)``;
        ``get_blob()`` returns the reply blob or raises the client's exception.
        ``ok`` is True ONLY for outcome ARRIVED: the reply is deferred to the
        move's end and an OK status also covers SUPERSEDED, so the outcome is
        read, never the status alone. ``RpcTimeout`` is caught BEFORE
        ``RpcError`` (it is a subclass): no reply means the move state is
        UNKNOWN (status ``RPC_TIMEOUT``), which is not the firmware's own
        ERR_TIMEOUT (the move timed out and the hand was commanded IDLE)."""
        try:
            blob = get_blob()
        except HandMoveToUnavailable as e:
            return False, hj.STATUS_UNKNOWN_METHOD, str(e)
        except RpcTimeout as e:
            return False, 'RPC_TIMEOUT', f'no HAND_MOVE_TO reply ({e}) — move state unknown'
        except RpcError as e:
            if int(e.status) == int(p.RpcStatus.ERR_UNKNOWN_METHOD):
                return False, hj.STATUS_UNKNOWN_METHOD, 'firmware has no HAND_MOVE_TO'
            try:
                status = p.RpcStatus(int(e.status)).name
            except ValueError:
                status = f'status_{e.status}'
            return False, status, self._annotate_rpc_error(str(e))
        r = rpc_args.decode_hand_move_to_result(blob)
        name = rpc_args.HAND_MOVE_OUTCOME_NAMES.get(int(r.outcome), f'outcome_{r.outcome}')
        msg = (f'{name} at {r.pos_rev:+.3f} rev (target {r.target_rev:+.3f} rev, '
               f'{int(r.elapsed_ms)} ms)')
        return int(r.outcome) == rpc_args.HAND_MOVE_ARRIVED, name, msg

    def teensy_hand_move_to(self, target_rev, vel_rps=2.5,
                            timeout_s=_HAND_MOVE_TO_TIMEOUT_S):
        """HAND_MOVE_TO (can-bridge FW 26, additive RpcMethod): an axis-6-only
        TRAP_TRAJ to ``target_rev`` at ``vel_rps``, BLOCKING until the move
        ends. Returns ``(ok, status, message)`` per `_hand_move_reply`
        (``ERR_UNKNOWN_METHOD`` from a board older than FW 26;
        ``NO_CLIENT_METHOD`` from a teensy_link that predates the method).
        The method id lives only in protocol_config; never retried (a
        re-dispatch would retarget its own move)."""
        fn = getattr(self._rpc, 'hand_move_to', None)
        if fn is None:
            return (False, hj.STATUS_NO_CLIENT_METHOD,
                    'teensy_link RpcClient has no hand_move_to (client predates FW 26)')
        # Write the jam detector's command cache BEFORE the RPC is sent, same
        # as the ACTIVATE park (`_run_activate`, ~7378-7382): HAND_MOVE_TO is
        # a TRAP_TRAJ the ODrive plans and runs internally, and nothing echoes
        # it back (the HAND_CMD_ECHO sniff is event-driven off the STREAMED
        # lane only, `_on_hand_cmd_echo`), so the target IS the command — the
        # only place that knows it is the caller, here. Last writer wins,
        # which is correct: whichever of the streamed lane, ACTIVATE or
        # HAND_MOVE_TO commanded the hand most recently IS the command. The
        # jam recovery's own raise/lower moves dispatch through this same
        # method, and that is right too: the detector is held
        # (`_hand_jam_hold`) for the whole recovery, so this write cannot
        # retrigger it; after HAND_JAM_RECOVERED the streamed lane's next
        # echo overwrites it, and after UNRECOVERED the cache correctly says
        # the hand was last sent to wherever the recovery left it.
        with self._lock:
            self._last_hand_cmd = {'pos': float(target_rev), 'vel': 0.0, 'tor': 0.0}
        return self._hand_move_reply(lambda: fn(float(target_rev), vel_rps=float(vel_rps),
                                                timeout_s=float(timeout_s)))

    def teensy_hand_move_to_nowait(self, target_rev, vel_rps=2.5):
        """Send HAND_MOVE_TO and return ``(ok, status, message, call)`` at
        once; the jam worker polls ``call`` (`_HandMoveSlot`) while it watches
        the telemetry, and retargets with a newer move."""
        fn = getattr(self._rpc, 'hand_move_to_nowait', None)
        if fn is None:
            return (False, hj.STATUS_NO_CLIENT_METHOD,
                    'teensy_link RpcClient has no hand_move_to_nowait (client predates '
                    'FW 26)', None)
        # See `teensy_hand_move_to`'s comment: the target IS the command, and
        # this write must land before the RPC is sent.
        with self._lock:
            self._last_hand_cmd = {'pos': float(target_rev), 'vel': 0.0, 'tor': 0.0}
        try:
            return True, 'SENT', '', fn(float(target_rev), vel_rps=float(vel_rps))
        except RpcError as e:
            return False, 'SEND_FAILED', self._annotate_rpc_error(str(e)), None

    def teensy_set_pos_gain(self, axis, pos_gain):
        return self._call_rpc(RpcMethod.SET_POS_GAIN,
                              rpc_args.encode_set_pos_gain(axis, pos_gain))

    def teensy_set_vel_gains(self, axis, vel_gain, vel_int_gain):
        return self._call_rpc(RpcMethod.SET_VEL_GAINS,
                              rpc_args.encode_set_vel_gains(axis, vel_gain, vel_int_gain))

    def teensy_set_absolute_position(self, axis, position):
        return self._call_rpc(RpcMethod.SET_ABSOLUTE_POSITION,
                              rpc_args.encode_set_absolute_position(axis, position))

    def teensy_clear_errors(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.CLEAR_ERRORS,
                              rpc_args.encode_clear_errors(axis))

    def teensy_reboot(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.REBOOT_ODRIVES,
                              rpc_args.encode_reboot(axis),
                              stow_gate=(axis, None))

    def teensy_encoder_search(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.ENCODER_SEARCH,
                              rpc_args.encode_encoder_search(axis))

    def teensy_home(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.HOME, rpc_args.encode_home(axis))

    def teensy_activate(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.ACTIVATE, rpc_args.encode_activate(axis))

    def teensy_activate_to(self, leg_targets_rev):
        """ACTIVATE_TO (can-bridge FW 51, BUG-130): ACTIVATE(AXIS_ALL) to six
        Leg targets inside the firmware's band of the constant Active pose. An
        FW <= 50 board answers ERR_UNKNOWN_METHOD."""
        return self._call_rpc(RpcMethod.ACTIVATE_TO,
                              rpc_args.encode_activate_to(leg_targets_rev))

    def teensy_deactivate(self, axis=rpc_args.AXIS_ALL):
        return self._call_rpc(RpcMethod.DEACTIVATE, rpc_args.encode_deactivate(axis))

    def teensy_sdo_read(self, axis, endpoint):
        """SDO_READ — FIRE-AND-FORGET. The returned blob is ALWAYS empty: no SDO
        reply reaches the Jetson, and axis 6 is rejected outright. Not a way to
        read a register back — see rpc_args.encode_sdo_read for why."""
        return self._call_rpc(RpcMethod.SDO_READ,
                              rpc_args.encode_sdo_read(axis, endpoint))

    def teensy_sdo_write(self, axis, endpoint, value):
        return self._call_rpc(RpcMethod.SDO_WRITE,
                              rpc_args.encode_sdo_write(axis, endpoint, value),
                              stow_gate=(axis, None))

    # ── Platform-Teensy relay ──
    # The relay reads TRIGGER a Platform-Teensy reply over CAN3 (0x7DE tilt /
    # 0x6E0 RobotState); the firmware forwards the reply verbatim as a
    # PLATFORM_FRAME the bridge correlates by (can_id, dlc). These methods are the
    # tested mechanism; the cold-start cache + orchestrator conduit source robot_state.is_homed/levelling/pose +
    # get_platform_tilt from them. NOTE(bench): the (can_id, dlc) discriminator is
    # only sound if CAN3 SRX_DIS is set so the bridge's own 0x6E0 STATE_WRITE is
    # not looped back as a reply, and the await timeout must exceed the measured
    # Platform reply latency — both gated on a bench probe before hardware trust.
    _RELAY_READ_TIMEOUT_S = 0.5

    # Cold-start boot read: a few bounded retries so a momentarily
    # not-yet-synced CAN3 / link gets a second chance before the conservative
    # is_homed=False fallback. Worst-case construction delay when the Platform is
    # unresponsive ≈ 3 × _RELAY_READ_TIMEOUT_S + 2 × _BOOT_STATE_READ_RETRY_S ≈
    # 1.9 s (each attempt's STATE_READ is ACKed fast but no PLATFORM_FRAME reply
    # arrives, so the await runs to timeout), and more if the UDP link itself is
    # down (each attempt then also hits the RpcClient timeout × retries). This runs
    # synchronously in __init__ before the executor spins; the bound is acceptable
    # for a deliberate cold-start step (the legs are not yet moving).
    _BOOT_STATE_READ_ATTEMPTS = 3
    _BOOT_STATE_READ_RETRY_S = 0.2
    # Reboot cold-start clear: the Platform Teensy stays powered through
    # an ODrive reboot, so a dropped clear would leave a STALE is_homed=True against
    # rebooted (de-referenced) ODrives — the dangerous direction. Retry the clear a
    # few times to harden that durability.
    _REBOOT_CLEAR_ATTEMPTS = 3
    _REBOOT_CLEAR_RETRY_S = 0.2

    _HAND_FAN_PUBLISH_PERIOD_S = 0.25   # picks up the 1 Hz frame and fan changes promptly
    _HAND_FAN_ACK_TIMEOUT_S = 0.5

    def _hand_fan_status_tick(self):
        """Publish a new HAND_FAN_STATUS frame, and log any change of mode, fan state
        or thresholds so the launch log carries the A/B arms too. The frame is latched
        on the RX thread; a malformed one is dropped."""
        with self._platform_reply_cv:
            data = self._hand_fan_status_frame
            self._hand_fan_status_frame = None
        if data is None:
            return
        try:
            status = rpc_args.decode_hand_fan_status(data)
        except ValueError as e:
            self.get_logger().warning(f'hand fan status dropped: {e}',
                                      throttle_duration_sec=5.0)
            return
        previous = self._hand_fan_status
        self._hand_fan_status = status
        if previous is None or status[:2] != previous[:2] or status[3:5] != previous[3:5]:
            self.get_logger().info(
                f'hand fan: mode={status.mode} fan_on={status.fan_on} '
                f'on_above={status.on_above_c:.2f} off_below={status.off_below_c:.2f} '
                f'motor={status.motor_temp_c:.2f} C')
        msg = HandFanStatus()
        msg.mode = status.mode
        msg.fan_on = status.fan_on
        msg.reading_valid = status.reading_valid
        msg.on_above_c = float(status.on_above_c)
        msg.off_below_c = float(status.off_below_c)
        msg.motor_temp_c = float(status.motor_temp_c)
        self.hand_fan_status_pub.publish(msg)

    def set_hand_fan(self, mode, on_above_c=0.0, off_below_c=0.0):
        """Set the Platform Teensy's Hand fan and confirm from its status frame.
        A threshold of 0 keeps the current value, from the newest status frame or
        else the configured default. Returns (ok, message)."""
        if mode not in rpc_args.HAND_FAN_MODES:
            return False, f"unknown mode {mode!r}: use auto, on or off"
        current = self._hand_fan_status
        keep_on = current.on_above_c if current else hw.TEENSY_HAND_FAN_ON_ABOVE_C
        keep_off = current.off_below_c if current else hw.TEENSY_HAND_FAN_OFF_BELOW_C
        on_c = float(on_above_c) if on_above_c else keep_on
        off_c = float(off_below_c) if off_below_c else keep_off
        if not (hw.TEENSY_HAND_FAN_THRESHOLD_MIN_C <= off_c < on_c
                <= hw.TEENSY_HAND_FAN_THRESHOLD_MAX_C):
            return False, (f'thresholds need {hw.TEENSY_HAND_FAN_THRESHOLD_MIN_C} <= off '
                           f'< on <= {hw.TEENSY_HAND_FAN_THRESHOLD_MAX_C} C, got '
                           f'on_above={on_c} off_below={off_c}')

        can_id = proto.CAN_ID_PLATFORM_HAND_FAN_STATUS
        with self._relay_lock:   # serialize the whole relay round-trip
            with self._platform_reply_cv:
                self._platform_replies.pop(int(can_id), None)
            ok, message, _ = self._call_rpc(
                RpcMethod.HAND_FAN_SET, rpc_args.encode_hand_fan_set(mode, on_c, off_c))
            if not ok:
                return False, f'{message} (HAND_FAN_SET needs can-bridge FW 41)'
            # The 1 Hz frame can land between the pop and the command taking effect, so
            # keep reading until one matches or the time runs out.
            deadline = time.monotonic() + self._HAND_FAN_ACK_TIMEOUT_S
            status = None
            while True:
                remaining = deadline - time.monotonic()
                data = self._await_platform_reply(can_id, 8, max(remaining, 0.0))
                if data is not None:
                    try:
                        status = rpc_args.decode_hand_fan_status(data)
                    except ValueError:
                        status = None
                    if (status is not None and status.mode == mode
                            and abs(status.on_above_c - on_c) < 0.01
                            and abs(status.off_below_c - off_c) < 0.01):
                        return True, (f'mode={mode} fan_on={status.fan_on} on_above={on_c:.2f} '
                                      f'off_below={off_c:.2f} motor={status.motor_temp_c:.2f} C')
                    with self._platform_reply_cv:
                        self._platform_replies.pop(int(can_id), None)
                if remaining <= 0.0:
                    break
        if status is not None:
            return False, f'Platform Teensy kept {status}: command refused or still applying'
        return False, 'no HAND_FAN_STATUS within timeout (Platform Teensy needs FW 9)'

    def _svc_hand_fan_set(self, req, res):
        """hand_fan/set: mode auto, on or off, and optional AUTO thresholds, in RAM on
        the Platform Teensy until it next reboots."""
        res.success, res.message = self.set_hand_fan(
            req.mode, req.on_above_c, req.off_below_c)
        return self._log_service_outcome('hand_fan/set', res)

    def _await_platform_reply(self, can_id, expected_dlc, timeout):
        """Block (calling thread) for a fresh PLATFORM_FRAME on ``can_id`` with the
        expected dlc. Returns the raw reply bytes, or None on timeout. The caller
        clears the latch BEFORE sending the trigger RPC so a stale reply can't
        satisfy a new read."""
        deadline = time.monotonic() + timeout
        with self._platform_reply_cv:
            while True:
                entry = self._platform_replies.get(int(can_id))
                if entry is not None and entry[1] == expected_dlc:
                    return entry[0]
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._platform_reply_cv.wait(remaining)

    def relay_read_tilt(self, timeout=None):
        """TILT_READ: read the Platform-Teensy inclinometer. Returns
        (ok, message, (tiltX, tiltY)) in radians; tilt is None on failure (including
        an explicit invalid reply; use :meth:`relay_read_tilt_ex` for its reason)."""
        ok, msg, tilt, _ = self.relay_read_tilt_ex(timeout)
        return ok, msg, tilt

    def relay_read_tilt_ex(self, timeout=None):
        """As :meth:`relay_read_tilt` plus the invalid-reply reason:
        ``(ok, message, tilt, reason)`` with ``reason`` None, ``'not_ready'``,
        ``'read_failed'`` or ``'legacy_failure'`` (FW <= 10's (pi, pi)). The raw words are
        classified BEFORE any float bound check (see :func:`classify_tilt_reply`)."""
        timeout = self._RELAY_READ_TIMEOUT_S if timeout is None else timeout
        can_id = proto.CAN_ID_PLATFORM_TILT_READING
        with self._relay_lock:   # serialize the whole relay round-trip
            with self._platform_reply_cv:
                self._platform_replies.pop(int(can_id), None)
            ok, msg, _ = self._call_rpc(RpcMethod.TILT_READ)
            if not ok:
                return False, msg, None, None        # fail-fast (e.g. ERR_BUS_DOWN)
            data = self._await_platform_reply(can_id, expected_dlc=8, timeout=timeout)
            if data is None:
                return False, 'relay tilt read: no Platform reply within timeout', None, None
            kind, val = classify_tilt_reply(data)
            if kind == 'ok':
                return True, 'OK', val, None
            return False, 'relay tilt read: Platform replied %s' % kind.replace('_', ' '), None, kind

    def relay_read_robot_state(self, timeout=None):
        """STATE_READ: read the Platform-Teensy RobotState. Returns
        (ok, message, RelayRobotState | None). Decodes the 0x6E0 reply exactly as
        Teensy_code_platform.ino decodeStateCANMessage packs it."""
        timeout = self._RELAY_READ_TIMEOUT_S if timeout is None else timeout
        can_id = proto.CAN_ID_PLATFORM_STATE_UPDATE
        with self._relay_lock:   # serialize the whole relay round-trip
            with self._platform_reply_cv:
                self._platform_replies.pop(int(can_id), None)
            ok, msg, _ = self._call_rpc(RpcMethod.STATE_READ)
            if not ok:
                return False, msg, None        # fail-fast (e.g. ERR_BUS_DOWN)
            data = self._await_platform_reply(can_id, expected_dlc=8, timeout=timeout)
            if data is None:
                return False, 'relay state read: no Platform reply within timeout', None
            self._record_platform_fw_version(data)
            return True, 'OK', _decode_relay_robot_state(data)

    # ── Platform-Teensy firmware-identity check ──
    # THE single capture + verdict point for the Platform Teensy's FW_VERSION.
    # It sits in relay_read_robot_state (the only place holding the raw 0x6E0
    # bytes) rather than in _refresh_cold_start_state, so EVERY successful state
    # read refreshes it — a future second caller cannot bypass the check by not
    # going through the cache layer. Same reasoning as the stroke-window gate
    # living inside _arm_hand_catch rather than at its call site.

    def _record_platform_fw_version(self, data: bytes):
        """Capture the Platform Teensy's FW_VERSION from a 0x6E0 reply and log the
        verdict. Called with _relay_lock held (lock order _relay_lock → _lock,
        same as _write_is_homed)."""
        version = rpc_args.decode_platform_fw_version(data)
        with self._lock:
            previous = self._platform_fw_version
            self._platform_fw_version = version
        expected = rpc_args.PLATFORM_FW_VERSION_EXPECTED
        if version == expected:
            # Only announce OK on a CHANGE (incl. the first read), so a reconnect
            # storm cannot spam the log with good news.
            if previous != version:
                self.get_logger().info(
                    f'PLATFORM_FW_CHECK: OK — Platform Teensy v{version}')
            return
        # Skew. ERROR level, one greppable token, and the un-versioned case named
        # explicitly because that is the un-flashed-board signature.
        if version == rpc_args.PLATFORM_FW_VERSION_UNVERSIONED:
            detail = ('PRE-VERSIONING firmware (no FW_VERSION) — this board has '
                      'NOT been flashed since 2026-07-27')
        else:
            detail = f'v{version}'
        self.get_logger().error(
            f'PLATFORM_FW_CHECK: FAIL — Platform Teensy reports {detail}, host '
            f'tree expects v{expected}. Hand commands are NOT refused (the skew '
            f'is reported, never enforced — ros_ws/docs/platform_fw_version.md), '
            f'but bench results from Teensy_code_platform/ are not trustworthy until the '
            f'Platform Teensy is re-flashed.')

    def _platform_fw_version_str(self) -> str:
        """Human/runbook rendering of the cached Platform-Teensy FW_VERSION.

        Three distinct verdicts, never collapsed: ``unknown`` (no authoritative
        read — a CAN3/relay problem, which also forces a re-home), ``0
        (PRE-VERSIONING)`` (the board answered and is un-flashed), or the number.
        """
        version = self._platform_fw_version
        if version is None:
            return 'unknown'
        if version == rpc_args.PLATFORM_FW_VERSION_UNVERSIONED:
            return '0 (PRE-VERSIONING)'
        return str(version)

    def relay_write_robot_state(self, is_homed, levelling_complete,
                                pose_offset_tiltX=0.0, pose_offset_tiltY=0.0):
        """STATE_WRITE: write the whole Platform-Teensy RobotState (the bridge is
        the sole writer; the firmware re-encodes the 0x6E0 frame). No reply —
        returns (ok, message) from the synchronous RPC ack. Serialized with the relay
        reads via _relay_lock so the STATE_WRITE read-modify-write
        cannot interleave with a concurrent STATE_READ (lost update / cache skew)."""
        with self._relay_lock:
            ok, msg, _ = self._call_rpc(
                RpcMethod.STATE_WRITE,
                rpc_args.encode_state_write(is_homed, levelling_complete,
                                            pose_offset_tiltX, pose_offset_tiltY))
            return ok, msg

    # ── Cold-start state cache: read at boot + on reconnect, write on home/reboot ──
    # The Platform Teensy owns the persisted cold-start state. These methods keep
    # self._cold_start_state in sync with it: a relay
    # read REFRESHES the cache (off the publish path); a relay write does
    # read-modify-write THROUGH the cache so a homing write preserves levelling +
    # pose, and vice versa. The 100 Hz publish path only reads the cache.

    def _refresh_cold_start_state(self, reason: str) -> bool:
        """Read the Platform Teensy RobotState via the relay and refresh the cache.

        Runs the relay read WITHOUT holding self._lock (it blocks for the CAN3
        round-trip), then swaps the new value into the cache under the lock. On
        success the cache + the authoritative flag are updated; on FAILURE the
        cache is LEFT UNCHANGED (keep the last authoritative value — can_node's
        passive "last-known-state until a fresh frame" semantics; never downgrade a
        good read on a transient hiccup). Returns True iff a fresh state was read.

        NOT for the boot path's first read — see _boot_read_cold_start_state, which
        applies the conservative is_homed=False fallback when there is no prior
        authoritative value to keep.
        """
        with self._lock:
            # BUG-122: the newest reference-loss event number before the read.
            ref_loss_seq_before = self._ref_loss.seq
        try:
            ok, msg, state = self.relay_read_robot_state()
        except Exception as e:  # noqa: BLE001 — never let a relay read crash a timer
            self.get_logger().error(
                f"cold-start read ({reason}) errored: {e}",
                throttle_duration_sec=5.0)
            return False
        if not ok or state is None:
            self.get_logger().warning(
                f"cold-start read ({reason}) failed: {msg} — keeping cached state",
                throttle_duration_sec=5.0)
            return False
        with self._lock:
            pending = self._ref_loss.pending
            if pending is not None:
                if state.is_homed:
                    # BUG-122: a reference loss is still owed its clear, so the
                    # Platform Teensy's True is stale: publish the safe local
                    # view and let the worker land the write.
                    state = state._replace(is_homed=False)
                elif not self._home_in_progress:
                    # The Platform Teensy already holds False: nothing is owed.
                    # (Not while a Homing runs: its result write would make a
                    # loss seen during it stale, so that one stays owed.)
                    self._ref_loss.drop()
                    pending = None
            elif state.is_homed and self._ref_loss.seq != ref_loss_seq_before:
                # BUG-122: a loss arrived while this read was in flight and its
                # clear has ALREADY landed (pending is None again). The reply
                # predates that write (relay reads and writes serialise on
                # _relay_lock), so its True is stale: applying it would undo the
                # clear in the local view and let BOOT skip Homing.
                state = state._replace(is_homed=False)
            self._cold_start_state = state
            self._cold_start_authoritative = True
            if state.is_homed:
                # can_node.py:549-550 parity: homing requires a prior search, so a
                # read showing is_homed LATCHES encoder_search_complete True. Because
                # this bit is sticky (never cleared, incl. on reboot — can_node
                # leaves encoder_search_complete set), the DERIVED
                # encoder_search_complete = is_homed OR _encoder_search_done_session
                # is monotonic-True once homed/searched, exactly as can_node's field.
                self._encoder_search_done_session = True
        self.get_logger().debug(
            f"cold-start state ({reason}): is_homed={int(state.is_homed)} "
            f"levelling={int(state.levelling_complete)} "
            f"pose=({state.pose_offset_tiltX:.4f},{state.pose_offset_tiltY:.4f})")
        return True

    def _boot_read_cold_start_state(self) -> bool:
        """Boot read: refresh the cold-start cache before the first publish, with a
        few bounded retries and the CONSERVATIVE-on-total-failure fallback. Returns
        True iff an authoritative read landed."""
        return self._read_cold_start_state_conservative('boot')

    def _read_cold_start_state_conservative(self, reason: str) -> bool:
        """Refresh the cold-start cache with bounded retries; on TOTAL failure fall
        back to the CONSERVATIVE cold value (is_homed=False / levelling=False /
        pose=0). Forcing a re-home is wasteful but SAFE; the reverse (a stale
        is_homed=True after the references may have been lost) could skip homing on
        an unhomed / de-referenced robot. Returns True iff an authoritative read
        landed.

        Used by the boot read (reason='boot') AND the CAN3-bus-health reconnect
        re-read (reason='can3_reconnect', firmware-validation precondition). NOTE the deliberate
        asymmetry vs _refresh_cold_start_state (the UDP-watchdog reconnect path),
        which KEEPS the stale cache on a failed read: a Jetson↔Teensy link blip does
        NOT imply the Platform Teensy lost power (its references are intact), so a
        re-home there would be wrong — can_node passive last-known parity. A CAN3
        bus-health recovery (WARN/BUS_OFF→OK) DOES imply the Jugglebot supply may
        have cycled (the Platform Teensy shares the ODrive supply), so a failed
        re-read must NOT keep a possibly-stale is_homed=True."""
        for attempt in range(self._BOOT_STATE_READ_ATTEMPTS):
            if self._refresh_cold_start_state(reason):
                return True
            if attempt + 1 < self._BOOT_STATE_READ_ATTEMPTS:
                time.sleep(self._BOOT_STATE_READ_RETRY_S)
        with self._lock:
            self._cold_start_state = RelayRobotState(
                is_homed=False, levelling_complete=False,
                pose_offset_tiltX=0.0, pose_offset_tiltY=0.0)
            self._cold_start_authoritative = False
        self.get_logger().warning(
            f"cold-start {reason} read failed after "
            f"{self._BOOT_STATE_READ_ATTEMPTS} attempts — defaulting to "
            "is_homed=False (conservative; forces a re-home).")
        # A MISSING answer must be as findable as a WRONG one: the same
        # PLATFORM_FW_CHECK token, so one grep of launch.log returns all three
        # verdicts (OK / FAIL / UNKNOWN) rather than two of them. Note this is
        # NOT the un-flashed signature — an un-flashed board answers, with 0.
        # No read landing at all means the relay itself is broken, which the
        # is_homed=False fallback above already makes loud on its own.
        if self._platform_fw_version is None:
            self.get_logger().error(
                'PLATFORM_FW_CHECK: UNKNOWN — no authoritative RobotState read '
                'has landed, so the Platform Teensy firmware version cannot be '
                'confirmed either way. Fix the relay/CAN3 read first; do not '
                'read this as evidence of a stale flash.')
        return False

    def _dispatch_cold_start_reread(self, fn, reason: str, thread_name: str) -> bool:
        """Run a cold-start re-read (``fn(reason)``) OFF the calling timer thread.

        BOTH cold-start re-read triggers fire from the 1 Hz _health_check timer,
        which shares the node's default MutuallyExclusiveCallbackGroup with the
        100 Hz _publish_robot_state — so a synchronous relay round-trip would stall
        the robot_state stream (the CAN3 conservative re-read up to ~1.9 s: audit
        2026-06-29 MEDIUM; the same off-thread fix extends to the
        UDP-watchdog reconnect re-read, ~0.5 s single round-trip). Dispatch to a
        short-lived daemon thread: it touches only self._cold_start_state /
        _cold_start_authoritative / _encoder_search_done_session under self._lock,
        and the relay RPC + _await_platform_reply primitives are thread-safe (the
        RX thread already feeds them).

        A SINGLE _cold_start_reread_inflight guard keeps at most one re-read of
        EITHER kind running at once — this deliberately prevents the CONSERVATIVE
        (CAN3-recovery) and the KEEP-STALE (UDP-reconnect) reads from racing the
        same cache, where the weaker keep-stale read could land its is_homed=True
        write LAST and resurrect a stale reference after a power-cycle. Returns
        True iff a re-read was started; False iff one was already in flight. The
        CAN3 caller uses the return to AVOID consuming its recovery edge when it
        loses the shared guard, so the conservative re-read re-fires next tick
        rather than being permanently preempted by a keep-stale read."""
        with self._lock:
            if self._cold_start_reread_inflight:
                return False
            self._cold_start_reread_inflight = True

        def _run():
            try:
                fn(reason)
            except Exception as e:  # noqa: BLE001 — never let the worker thread die silently
                self.get_logger().error(
                    f"async cold-start re-read ({reason}) errored: {e}",
                    throttle_duration_sec=5.0)
            finally:
                with self._lock:
                    self._cold_start_reread_inflight = False

        threading.Thread(target=_run, daemon=True, name=thread_name).start()
        return True

    def _write_is_homed(self, is_homed: bool):
        """Persist is_homed via STATE_WRITE, read-modify-write THROUGH the cache so
        levelling_complete + pose_offset are preserved (the bridge is the sole
        writer — a homing write must not clobber a prior levelling result, and vice
        versa). Updates the cache on success. Returns (ok, message).

        The whole read→wire-write→cache-update runs under _relay_lock so a
        concurrent _write_level_state cannot read the same stale cache
        and land its wire write last, clobbering is_homed on the Platform Teensy —
        the RMW is atomic across writers, not just the two wire writes serialized."""
        with self._relay_lock:
            with self._lock:
                cs = self._cold_start_state
            ok, msg = self.relay_write_robot_state(
                is_homed=bool(is_homed),
                levelling_complete=cs.levelling_complete,
                pose_offset_tiltX=cs.pose_offset_tiltX,
                pose_offset_tiltY=cs.pose_offset_tiltY)
            if ok:
                with self._lock:
                    # _replace on the CURRENT cache (re-read) preserves any concurrent
                    # levelling update; only is_homed is changed here.
                    self._cold_start_state = self._cold_start_state._replace(
                        is_homed=bool(is_homed))
                    self._cold_start_authoritative = True
                    if not is_homed:
                        self._ref_loss.landed_false()   # BUG-122: the owed clear landed
        return ok, msg

    def _write_level_state(self, levelling_complete, tiltX, tiltY):
        """Persist the levelling result (levelling_complete + pose_offset) via
        STATE_WRITE, read-modify-write THROUGH the cache so is_homed is preserved (the
        bridge is the sole writer — a levelling write must not clobber a prior homing
        result, and vice versa). The orchestrator set_level_state subscriber's persist
        path; byte-parity with can_node._sub_set_level_state → _update_teensy_state
        (which merged into last_known_state, so is_homed carried through). Updates the
        cache on success. Returns ``(ok, message)``.

        Whole RMW under _relay_lock — see _write_is_homed; the
        symmetric case is a concurrent homing write being clobbered here."""
        with self._relay_lock:
            with self._lock:
                cs = self._cold_start_state
            ok, msg = self.relay_write_robot_state(
                is_homed=cs.is_homed,                 # preserve (read-modify-write)
                levelling_complete=bool(levelling_complete),
                pose_offset_tiltX=float(tiltX),
                pose_offset_tiltY=float(tiltY))
            if ok:
                with self._lock:
                    # _replace on the CURRENT cache (re-read) preserves any concurrent
                    # is_homed update; only levelling + pose are changed here.
                    self._cold_start_state = self._cold_start_state._replace(
                        levelling_complete=bool(levelling_complete),
                        pose_offset_tiltX=float(tiltX),
                        pose_offset_tiltY=float(tiltY))
                    self._cold_start_authoritative = True
        return ok, msg

    def _clear_cold_start_state_on_reboot(self):
        """REBOOT_ODRIVES shared-hook step 2 (cold-start clear): clear is_homed +
        levelling_complete + pose_offset on the Platform Teensy — the ODrives lose
        their references on reboot, so all three are cleared together (mirrors
        can_node.py:1559-1565). Retried (the Platform Teensy stays powered through
        the reboot, so a dropped clear would leave a dangerous stale is_homed=True).
        The cache is set to the cleared value regardless (the safe local view).
        Returns (ok, message).

        The retried wire clears + the cache reset run under _relay_lock so a
        concurrent homing/levelling write cannot land between a
        successful clear and the cache reset and resurrect a stale is_homed=True."""
        ok, msg = False, 'no attempt'
        with self._relay_lock:
            for attempt in range(self._REBOOT_CLEAR_ATTEMPTS):
                ok, msg = self.relay_write_robot_state(
                    is_homed=False, levelling_complete=False,
                    pose_offset_tiltX=0.0, pose_offset_tiltY=0.0)
                if ok:
                    break
                if attempt + 1 < self._REBOOT_CLEAR_ATTEMPTS:
                    time.sleep(self._REBOOT_CLEAR_RETRY_S)
            with self._lock:
                self._cold_start_state = RelayRobotState(
                    is_homed=False, levelling_complete=False,
                    pose_offset_tiltX=0.0, pose_offset_tiltY=0.0)
                self._cold_start_authoritative = True
                if ok:
                    self._ref_loss.landed_false()   # BUG-122: is_homed=False landed
                # Clear the in-session encoder-search bit too: a reboot resets the ODrive
                # MCUs, which lose their INCREMENTAL-ENCODER INDEX (not pre-calibrated to
                # flash — operator-confirmed 2026-07-02), so a re-encoder-search is
                # REQUIRED before the next home. The derived
                #   encoder_search_complete = is_homed OR _encoder_search_done_session
                # must therefore go False after a reboot (is_homed is already cleared
                # above). can_node.py:1552-1566 did NOT clear this — a LATENT BUG that only
                # bit once the orchestrator drove homing AUTOMATICALLY after a reboot
                # (orchestrator-driven auto-home): HomingHandler skipped encoder-search on the stale True and
                # homed on an un-indexed encoder → ODRIVE_FATAL → FAULT→BOOT→HOMING loop
                # (hardware, 2026-07-02; see logbook 2026-07-02-canbridge-reboot-encoder-
                # search-clear). Clearing it re-runs encoder-search on the next cold-start,
                # exactly as a fresh launch does. Deliberate divergence from can_node's
                # literal behaviour: the reboot must clear EVERYTHING the ODrive loses —
                # references (is_homed/levelling/pose) AND the encoder index.
                self._encoder_search_done_session = False
        return ok, msg

    # ── BUG-122: clear is_homed when a drive loses its position reference ──
    # The Diagnostic edge (jugglebot/reference_loss.py) arrives on the UDP
    # receive thread, which must never block on a relay round-trip, so the write
    # runs on a short worker thread, one at a time, re-kicked by the 1 Hz
    # _health_check until it lands. The write goes through _write_is_homed
    # (read-modify-write: levelling + pose are preserved, because Homing restores
    # the hardstop frame they are measured in).

    def _on_reference_loss(self, event):
        """React to one reference-loss edge. A robot that is known NOT homed and
        not Homing has nothing to clear (the start-up INITIALIZING of a fresh
        power-on, or a drive error before the first Homing). Otherwise the clear
        is owed: the local view drops to is_homed=False at once (when the cache
        is authoritative; before the boot read lands, the read-apply path
        applies it), one ERROR line names the axis, and the worker is kicked."""
        with self._lock:
            auth = self._cold_start_authoritative
            homed = bool(self._cold_start_state.is_homed)
        with self._home_lock:
            homing = self._home_in_progress
        if auth and not homed and not homing:
            self.get_logger().debug(
                f'{_axis_label(event.axis)} reported {event.reason} while not homed: '
                'nothing to clear')
            return
        with self._lock:
            self._ref_loss.arm(event)
            if self._cold_start_authoritative:
                self._cold_start_state = self._cold_start_state._replace(is_homed=False)
        self.get_logger().error(
            f'homed flag cleared: {_axis_label(event.axis)} reported {event.reason}, '
            'so its position reference may be lost; re-home required '
            '(BUG-122: a FAULT exit now goes BOOT -> HOMING, never BOOT -> IDLE)')
        self._kick_reference_loss_clear()

    def _kick_reference_loss_clear(self):
        """Start the clear worker if a clear is owed, none is running and the
        cache is authoritative (writing before the boot read would clobber
        levelling + pose with defaults). Returns True iff a worker started."""
        with self._lock:
            if (self._ref_loss.pending is None or self._ref_loss_inflight
                    or not self._cold_start_authoritative):
                return False
            self._ref_loss_inflight = True
        threading.Thread(target=self._reference_loss_clear_worker, daemon=True,
                         name='ref-loss-clear').start()
        return True

    def _reference_loss_clear_worker(self):
        """Land is_homed=False on the Platform Teensy. Skipped while a Homing
        runs (it writes its own result and _do_home resolves what it answers);
        on failure the latch stays armed and the next 1 Hz kick retries."""
        try:
            with self._relay_lock:
                with self._home_lock:
                    homing = self._home_in_progress
                with self._lock:
                    owed = self._ref_loss.pending
                if owed is None or homing:
                    return
                ok, msg = self._write_is_homed(False)   # landed -> watch.landed_false()
            if ok:
                self.get_logger().info(
                    f'homed flag clear landed on the Platform Teensy '
                    f'({_axis_label(owed.axis)}: {owed.reason})')
            else:
                self.get_logger().error(
                    f'homed flag clear did not land ({msg}); retrying at 1 Hz',
                    throttle_duration_sec=5.0)
        except Exception as e:  # noqa: BLE001 -- the retry must survive anything
            self.get_logger().error(
                f'homed flag clear errored: {e}; retrying at 1 Hz',
                throttle_duration_sec=5.0)
        finally:
            with self._lock:
                self._ref_loss_inflight = False

    # ── Encoder index search (Jetson-side orchestration) ──
    # The firmware ENCODER_SEARCH RPC is stubbed (ERR_NOT_IMPL); encoder index
    # search is an ODrive-autonomous axis state, so we orchestrate it from here
    # over the implemented SET_AXIS_STATE primitive + the telemetry/diagnostic
    # cache. The pure sequencing lives in teensy_link/encoder_search.py
    # (unit-tested); this method is the I/O loop around it. Homing (the firmware move) is
    # the part that must live in firmware (no per-leg motion RPC).

    def _encoder_axis_status(self, axes):
        """Build per-axis ``AxisStatus`` for the search state machine from the
        latest telemetry (pos → finite) + diagnostic (axis_state, active_errors)
        cache. An axis with no diagnostic yet is omitted — the state machine
        treats a missing axis as "no fresh status", aging it toward its timeout.
        """
        out = {}
        with self._lock:
            telem = self._latest_telemetry
            diag = dict(self._latest_diag)
        if telem is None:
            return out
        for axis in axes:
            d = diag.get(int(axis))
            if d is None:
                continue
            out[int(axis)] = AxisStatus(
                axis_state=int(d.axis_state),
                pos_finite=math.isfinite(float(telem.pos_rev[int(axis)])),
                active_errors=int(d.active_errors))
        return out

    def _run_encoder_search(self, axes, *, poll_dt=0.05):
        """Drive encoder index search on ``axes`` over the can-bridge link.

        Synchronous: blocks the calling (executor) thread until the search
        finishes — acceptable for a deliberate cold-start op; the RX + heartbeat
        threads keep the link alive and the telemetry cache fresh throughout, and
        the heartbeat stays ``mpc_active=0`` (no setpoint output). Returns
        ``(ok, message)``.
        """
        axes = [int(a) for a in axes]
        if not axes:
            return False, "no axes configured for encoder search"
        es = EncoderSearch(axes, timeout_s=2.0 * hw.JB_OP_ENCODER_SEARCH_TIMEOUT_S)
        # Belt-and-suspenders wall-clock bound; the state machine self-terminates
        # via its own per-axis timeout × (retries + 1) well inside this.
        hard_deadline = time.monotonic() + es.timeout_s * (es.max_retries + 1) + 5.0
        _t_search = time.monotonic()
        self.get_logger().debug(f"encoder search: starting on axes {axes}")
        while True:
            now = time.monotonic()
            res = es.step(now, self._encoder_axis_status(axes))
            for axis in res.clear_errors:
                self.teensy_clear_errors(axis)
            for axis in res.set_search:
                self.teensy_set_axis_state(axis, AXIS_STATE_ENCODER_INDEX_SEARCH)
            if res.done:
                break
            if now > hard_deadline:
                self.get_logger().error("encoder search: hard deadline exceeded")
                break
            time.sleep(poll_dt)
        if es.done and not es.failed:
            msg = f"encoder search complete on axes {es.succeeded}"
            self.get_logger().info(
                f"encoder search: {len(es.succeeded)} axes found index "
                f"({time.monotonic() - _t_search:.1f} s)")
            return True, msg
        parts = [f"axis {a}: {r}" for a, r in es.failed.items()]
        msg = "encoder search FAILED — " + "; ".join(parts)
        if es.succeeded:
            msg += f" (succeeded: {es.succeeded})"
        self.get_logger().error(msg)
        return False, msg

    # ── Homing (firmware move, Jetson-side observation) ──
    # Unlike encoder search, the homing *move* runs autonomously in the can-bridge
    # HOME handler (no per-leg motion RPC; the velocity-limited move-to-hardstop
    # must live in firmware). The Jetson fires HOME (fire-and-monitor) and watches
    # the telemetry + diagnostic cache for completion via HomingMonitor (pure,
    # unit-tested). The firmware homes one axis at a time, so axes are homed
    # sequentially.

    def _homing_axis_status(self, axis):
        """Build the :class:`HomingAxisStatus` for ``axis`` from the latest
        telemetry (pos) + diagnostic (axis_state, active_errors) cache, or None
        if no diagnostic has arrived yet."""
        with self._lock:
            telem = self._latest_telemetry
            d = self._latest_diag.get(int(axis))
        if telem is None or d is None:
            return None
        return HomingAxisStatus(
            axis_state=int(d.axis_state),
            pos_rev=float(telem.pos_rev[int(axis)]),
            active_errors=int(d.active_errors),
            homing_result=int(d.homing_result),   # authoritative outcome from the HomingResult uplink
            homing_epoch=int(d.homing_epoch))     # per-home epoch (FW 34, BUG-18): attributes a fast home's result

    def _home_abort_requested(self) -> bool:
        """BUG-47 stop check for the homing monitor loop: True once the node is
        shutting down. OWNER DECISION (2026-11-25): SIGINT aborts a homing in flight
        and Idles the axis (the Hand is not heavy enough to drop by itself and
        dropping would be no hazard). Returning False here would restore the old
        behaviour (homing runs to its own result, the process lingers up to ~20 s)."""
        return self._shutdown_event.is_set()

    def _abort_homing_axis(self, axis: int, home_accepted: bool) -> None:
        """Stop the axis a homing was driving: SET_AXIS_STATE(axis, IDLE). Only when
        the firmware had ACCEPTED the HOME (otherwise it is not driving anything).
        One bounded RPC, best-effort, logged."""
        self.get_logger().warning(
            f"homing: aborted on axis {axis} by shutdown"
            + ("; commanding the axis to IDLE" if home_accepted else ""))
        if not home_accepted:
            return
        try:
            ok, msg, _ = self.teensy_set_axis_state(axis, 1)   # AXIS_STATE_IDLE
            if not ok:
                self.get_logger().error(f"homing abort: IDLE on axis {axis} failed — {msg}")
        except Exception as e:  # noqa: BLE001 — best-effort during teardown
            self.get_logger().error(f"homing abort: IDLE on axis {axis} raised {e}")

    def _run_home(self, axes, *, poll_dt=0.05):
        """Home ``axes`` over the can-bridge link, one axis at a time.

        Synchronous: blocks the calling (executor) thread until homing finishes —
        acceptable for a deliberate cold-start op; the RX + heartbeat threads keep
        the link alive and the telemetry cache fresh throughout, and the heartbeat
        stays ``mpc_active=0`` (no setpoint output). Returns ``(ok, message)``.
        """
        axes = [int(a) for a in axes]
        if not axes:
            return False, "no axes configured for homing"
        # Per-axis observer timeout BACKSTOP. MUST sit BELOW the firmware per-axis
        # hard timeout (Homing::MOTOR_TIMEOUT_S = 30 s). Since the HomingResult uplink
        # landed (see logbook/2026-07-05-canhub-hardening-18a-homing-result-uplink.md),
        # the observer trusts the firmware's uplinked HomingResult, so a firmware abort —
        # including its own 30 s timeout — is reported as HOMING_FAILED directly; this
        # host timeout only catches a leg that never resolves at all (e.g. a lost
        # RUNNING→terminal transition). A real home completes in a few seconds, so 20 s
        # is generous and still below the firmware's 30 s.
        timeout_s = min(20.0, float(hw.HOMING_MOTOR_TIMEOUT_S) - 5.0)
        succeeded, failed = [], {}
        # The firmware briefly rejects a HOME (ERR_REJECTED, busy) while it finishes
        # the PREVIOUS axis: axis_state reads IDLE during STOP_SETTLE — before
        # set_absolute_position completes and s_phase returns to IDLE (~10-20 ms) —
        # and the observer (no longer gating on position; the legs relax off a foam
        # stop, 2026-06-26) can fire the next axis's HOME inside that window. Retry
        # across ticks until the firmware accepts it (the principled form of the
        # post-TX delays can_node used). Bounded so a genuinely-stuck axis fails.
        # FW 53 (I-FW-19) adds a second, longer expected refusal: HOME of a Leg is
        # ERR_REJECTED until every present Leg reads IDLE and fresh, and right
        # after Leg k's stall IDLE its last heartbeat still reads CLOSED_LOOP, so
        # HOME(Leg k+1) is refused for up to ~100 ms (one 10 Hz heartbeat), ~210 ms
        # with one lost heartbeat, ~310 ms with two (fw53-u4). The budget below
        # is >= 20 × poll_dt = 1.0 s of sleeps after the first refusal (each RPC
        # round trip only adds), so the margin over 310 ms is >= 3.2x: unchanged.
        _MAX_REJECT_RETRIES = 20   # × poll_dt ≈ 1 s; refusal window ≤ ~310 ms
        _t_home = time.monotonic()
        self.get_logger().debug(f"homing: starting on axes {axes} (sequential)")
        for axis in axes:
            is_hand = (axis == _HAND_AXIS)
            home_ref = abs(float(
                hw.HOMING_HAND_ABS_POS_REV if is_hand else hw.HOMING_LEG_ABS_POS_REV))
            # The hand (axis 6) homes with the SAME firmware move-to-hardstop
            # (Homing::HAND_* params) but its PID gains must be applied FIRST —
            # byte-identical to can_node._home_robot_steps' HAND branch
            # (_set_hand_gains() then the move). Refuse-flash-defaults: abort the
            # sequence if a gain write fails rather than drive the hand into a
            # hardstop on flash-default gains (can_node._set_hand_gains raised).
            if is_hand:
                gok, gmsg = self._apply_hand_gains()
                if not gok:
                    failed[axis] = gmsg
                    self.get_logger().error(f"homing: hand gain apply failed — {gmsg}")
                    break
            mon = HomingMonitor([axis], home_ref_rev=home_ref, timeout_s=timeout_s)
            hard_deadline = time.monotonic() + timeout_s + 5.0
            home_accepted = False     # firmware has ACCEPTED the HOME for this axis
            reject_retries = 0
            while True:
                if self._home_abort_requested():
                    self._abort_homing_axis(axis, home_accepted)
                    failed[axis] = "aborted by shutdown"
                    mon = None
                    break
                now = time.monotonic()
                st = self._homing_axis_status(axis)
                res = mon.step(now, {axis: st} if st is not None else {})
                # Fire on the monitor's request, then keep re-firing until accepted.
                if res.set_home or not home_accepted:
                    ok, msg, _ = self.teensy_home(axis)
                    if ok:
                        home_accepted = True
                    elif 'REJECTED' in msg.upper() and reject_retries < _MAX_REJECT_RETRIES:
                        # Expected, not a fault: the previous homing finishing, or
                        # (FW 53) the previous Leg not yet reading Idle. Say so
                        # once per axis at INFO, each retry at DEBUG.
                        if reject_retries == 0:
                            self.get_logger().info(
                                f"homing: HOME({axis}) refused for now, waiting for "
                                f"the previous Leg to read Idle (FW 53 homing gate; "
                                f"expected for up to ~0.3 s, retrying every "
                                f"{poll_dt * 1000:.0f} ms)")
                        else:
                            self.get_logger().debug(
                                f"homing: HOME({axis}) still refused "
                                f"(retry {reject_retries + 1}/{_MAX_REJECT_RETRIES})")
                        reject_retries += 1   # transient busy — retry next tick
                    else:
                        # Non-transient failure (bus down / bad axis), or retries
                        # exhausted (firmware stuck busy).
                        failed[axis] = f"HOME rejected: {msg}"
                        mon = None
                        break
                if mon is None or res.done:
                    break
                if now > hard_deadline:
                    self.get_logger().error(f"homing: hard deadline on axis {axis}")
                    failed[axis] = "hard deadline exceeded"
                    mon = None
                    break
                time.sleep(poll_dt)
            if mon is not None:
                succeeded.extend(mon.succeeded)
                failed.update(mon.failed)
            if axis in failed:
                # Abort the sequence on the first failure (matches can_node
                # _home_robot, which returns False on any motor's failure).
                break
        if failed:
            parts = [f"axis {a}: {r}" for a, r in failed.items()]
            msg = "homing FAILED — " + "; ".join(parts)
            if succeeded:
                msg += f" (succeeded: {succeeded})"
            self.get_logger().error(msg)
            return False, msg
        msg = f"homing complete on axes {succeeded}"
        self.get_logger().info(
            f"homing: {len(succeeded)} axes homed "
            f"({time.monotonic() - _t_home:.1f} s)")
        return True, msg

    def _apply_hand_gains(self):
        """Apply the hand PID gains to axis 6 (before HOME(6) and in _run_configure).
        Byte-identical to can_node._set_hand_gains: SET_POS_GAIN then SET_VEL_GAINS
        from self._hand_gains. Refuse-flash-defaults — returns ``(False, reason)`` if
        a gain RPC fails, so the caller aborts rather than home/configure the hand on
        flash-default gains (the safety can_node held; _set_hand_gains raised there).
        Returns ``(ok, message)``."""
        g = self._hand_gains
        ok1, m1, _ = self.teensy_set_pos_gain(_HAND_AXIS, g['pos_gain'])
        ok2, m2, _ = self.teensy_set_vel_gains(_HAND_AXIS, g['vel_gain'], g['vel_int_gain'])
        if ok1 and ok2:
            return True, "hand gains applied"
        failed = [nm for ok, nm in ((ok1, 'hand.pos_gain'), (ok2, 'hand.vel_gains')) if not ok]
        return False, ("hand gain write failed on CAN: " + ", ".join(failed)
                       + " — hand may be on flash defaults")

    # ── Configure + activate (Teensy-side cold-start) ──
    # The Teensy-side path has only one leg-motion path (the gated 40 Hz setpoint stream),
    # so the can_node `_setup_odrives_steps` (gains/limits/mode) and
    # `_gentle_move_steps` (move to active pose) have no equivalent until here.
    # `_run_configure` is the pure-config _setup_odrives analogue; `_run_activate`
    # fires the firmware TRAP_TRAJ activate op + observes it. `/home` calls
    # `_run_configure` at completion (the operator's "set after every homing").

    def _run_configure(self, axes):
        """Apply the Teensy-side cold-start config to ``axes`` (the _setup_odrives
        analogue): per-leg position/velocity gains + vel/curr limits +
        POSITION/PASSTHROUGH controller mode. Idempotent and motion-free — it does
        NOT change axis_state or command a position (that is /activate's job), so it
        is safe to run after homing (legs IDLE at the hardstop) AND again after
        activate (legs CLOSED_LOOP holding the active pose, switching TRAP_TRAJ →
        PASSTHROUGH for the interp). Returns ``(ok, message)``.
        """
        axes = [int(a) for a in axes]
        if not axes:
            return False, "no axes configured for configure"
        # FW 57 (U7b): never configure an axis a firmware ladder still owns (it would answer
        # ERR_LADDER_ACTIVE). After Homing and Activate the ladder is already over; this
        # closes the end edge (a HOME's result can read OK one heartbeat before its bit).
        w_ok, w_why = self._await_ladder_end('configure', axes=axes)
        if not w_ok:
            msg = f"configure REFUSED — {w_why}"
            self.get_logger().error(msg)
            return False, msg
        leg_axes = [a for a in axes if a < p.NUM_LEGS]
        do_hand = _HAND_AXIS in axes
        ctrl = proto.ODRIVE_CONTROL_MODES['POSITION']
        inp = proto.ODRIVE_INPUT_MODES['PASSTHROUGH']
        failed = []
        self.get_logger().debug(f"configure: applying gains/limits/PASSTHROUGH on axes {axes}")
        for axis in leg_axes:
            for name, (ok, m, _) in (
                ("pos_gain",
                 self.teensy_set_pos_gain(axis, hw.ODRIVE_LEG_POS_GAINS[axis])),
                ("vel_gains",
                 self.teensy_set_vel_gains(axis, hw.ODRIVE_LEG_VEL_GAINS[axis],
                                           hw.ODRIVE_LEG_VEL_INT_GAINS[axis])),
                ("vel_curr_limits",
                 self.teensy_set_vel_curr_limits(axis, hw.ODRIVE_LEG_VEL_LIMIT_RPS,
                                                 hw.ODRIVE_LEG_CURR_LIMIT_A)),
                ("controller_mode",
                 self.teensy_set_controller_mode(axis, ctrl, inp)),
            ):
                if not ok:
                    failed.append(f"axis {axis} {name}: {m}")
        if do_hand:
            # Configure the HAND (axis 6) — the hand half of can_node's cold-start
            # _setup_odrives (per the can_node<->Teensy parity audit): hand PID gains
            # (refuse-flash-defaults) + hand vel/curr limits + POSITION/PASSTHROUGH. Gains + limits
            # come from self._hand_gains / self._hand_vel_limit / self._hand_curr_limit
            # (config defaults, updatable via set_hand_gains / set_motor_vel_curr_limits).
            gok, gmsg = self._apply_hand_gains()
            if not gok:
                failed.append(f"axis {_HAND_AXIS} {gmsg}")
            for name, (ok, m, _) in (
                ("vel_curr_limits",
                 self.teensy_set_vel_curr_limits(_HAND_AXIS, self._hand_vel_limit,
                                                 self._hand_curr_limit)),
                ("controller_mode",
                 self.teensy_set_controller_mode(_HAND_AXIS, ctrl, inp)),
            ):
                if not ok:
                    failed.append(f"axis {_HAND_AXIS} {name}: {m}")
        if failed:
            msg = "configure FAILED — " + "; ".join(failed)
            self.get_logger().error(msg)
            return False, msg
        msg = f"configure complete on axes {axes}"
        self.get_logger().info(
            f"configure: gains and limits applied on {len(axes)} axes")
        return True, msg

    def _track_hb_stale_episodes(self, hb_stale_mask: int) -> None:
        """Per-axis HB_STALE_MASK episode tracker — ONE WARN per dropout episode.

        Called from the 10 Hz /link_status publish with the decoded mask. Rising
        edge: record the onset and the axis's cumulative enc_frames census.
        Clearing edge: WARN once, naming the axis, the measured episode length
        and the encoder frames that dropped with it, and bump the per-axis
        counter /link_status surfaces. Still-stale and past
        _HB_STALE_ONSET_WARN_S: one throttled onset WARN per axis, so an episode
        long enough to matter is not silent while it runs.

        NEVER a fault (mask is report-only, FW 23) and never the threshold's
        judge — see the _HB_STALE_ONSET_WARN_S block for why 500 ms stays.
        """
        now_mono = time.monotonic()
        with self._lock:
            enc_now = (list(self._latest_enc_frames)
                       if self._latest_enc_frames is not None else None)
            age_now = (list(self._latest_enc_age_max_us)
                       if self._latest_enc_age_max_us is not None else None)
        for i in range(_NUM_AXES):
            stale = bool(hb_stale_mask & (1 << i))
            since = self._hb_stale_since[i]
            if age_now is not None and i < len(age_now) and (stale or since is not None):
                # Max encoder age seen across the episode (the cache_diag
                # window that covers it can land just after the clearing edge,
                # so this is a lower bound).
                self._hb_stale_age_max_us[i] = max(
                    self._hb_stale_age_max_us[i], min(age_now[i], 60_000_000))
            if stale and since is None:
                self._hb_stale_age_max_us[i] = 0
                self._hb_stale_since[i] = now_mono
                self._hb_stale_enc_at_onset[i] = (
                    enc_now[i] if (enc_now is not None and i < len(enc_now))
                    else None)
                self._hb_stale_onset_warn_t[i] = None
            elif stale:
                held_s = now_mono - since
                last = self._hb_stale_onset_warn_t[i]
                if (held_s >= _HB_STALE_ONSET_WARN_S
                        and (last is None
                             or (now_mono - last) >= _HB_STALE_WARN_REPEAT_S)):
                    self._hb_stale_onset_warn_t[i] = now_mono
                    self.get_logger().warning(
                        f'{_axis_label(i)} heartbeats STILL stale after '
                        f'{held_s * 1e3:.0f} ms (>500 ms threshold; episode '
                        f'ongoing, longer than the {_HB_STALE_ONSET_WARN_S:.0f} s '
                        f'axis-silence timeout window) — diagnostic only, not a '
                        f'fault; the bus liveness watchdog reads every frame type')
            elif since is not None:
                # Clearing edge: the episode is over, so its length exists.
                episode_ms = (now_mono - since) * 1e3
                self._hb_stale_since[i] = None
                self._hb_stale_onset_warn_t[i] = None
                self._hb_stale_episodes[i] += 1
                if episode_ms > self._hb_stale_ms_max[i]:
                    self._hb_stale_ms_max[i] = int(episode_ms)
                enc_at_onset = self._hb_stale_enc_at_onset[i]
                self._hb_stale_enc_at_onset[i] = None
                if (enc_at_onset is not None and enc_now is not None
                        and i < len(enc_now)):
                    # enc_frames is a cumulative count from a 1 Hz census, so a
                    # difference over a short episode is 0, 1 or 2 snapshots of
                    # it, not a measurement (2026-11-06: `0/80 encoder frames`
                    # on a Hand that was sending 111 per s). Only an episode
                    # several windows long gets a rate; no nominal is assumed,
                    # because the drives' periods differ (Hand 9 ms). /cache_diag
                    # is the record for a short episode.
                    if episode_ms >= _HB_STALE_ENC_COUNT_MIN_MS:
                        got = max(0, enc_now[i] - enc_at_onset)
                        rate = got / (episode_ms * 1e-3)
                        enc_txt = (f'{got} encoder frames in the window '
                                   f'({rate:.0f} per s)')
                        enc_short = f'{got} encoder frames, {rate:.0f} per s'
                    else:
                        enc_txt = 'too short for the 1 Hz encoder count'
                        enc_short = 'too short for an encoder count'
                    age_ms = self._hb_stale_age_max_us[i] / 1e3
                    if age_now is not None:
                        enc_txt += f'; encoder age max {age_ms:.0f} ms'
                        enc_short += f', encoder age max {age_ms:.0f} ms'
                else:
                    enc_txt = 'encoder census unavailable'
                    enc_short = 'encoder census unavailable'
                self.get_logger().info(
                    f'{_axis_label(i)} heartbeat gap {episode_ms:.0f} ms '
                    f'({enc_short}) — episode '
                    f'{self._hb_stale_episodes[i]}, diagnostic')
                self.get_logger().debug(
                    f'{_axis_label(i)} heartbeat dropout episode ENDED: '
                    f'{episode_ms:.0f} ms stale (>500 ms threshold = 5 lost '
                    f'heartbeats at 10 Hz), {enc_txt}; episode '
                    f'{self._hb_stale_episodes[i]} for this axis since boot — '
                    f'diagnostic only, not a fault (real leg-bus frame loss, '
                    f'plans/active/leg-bus-frame-drops.md)')

    def _wait_for_guard_clear(self, *, timeout_s=_GUARD_CLEAR_WAIT_S,
                              poll_dt=0.05):
        """Block until the cached ``HeartbeatT2J.fault_state`` reads NONE.
        Returns ``(ok, why)`` — ``(True, '')`` immediately when no fault is
        latched, else polls to ``timeout_s`` and on expiry returns the latch
        that is still up.

        See the ``_GUARD_CLEAR_WAIT_S`` block: CLEAR_ERRORS is acked by the
        link, the latch is released by the firmware's 10 Hz fault task, and on
        2026-09-18 the park fired into that gap and was rejected ERR_BUS_DOWN.
        Reads the ONE cache the ``Teensy guard fault cleared`` log line is
        derived from — no second notion of "the guard is clear".
        """
        deadline = time.monotonic() + float(timeout_s)
        while True:
            with self._lock:
                hb = self._latest_heartbeat
            if hb is None:
                return False, ('no Teensy heartbeat — cannot confirm the guard '
                               'is clear')
            fs = int(hb.fault_state)
            if fs == int(FaultState.NONE):
                return True, ''
            if time.monotonic() >= deadline:
                return False, (
                    f'the guard is STILL latched '
                    f'(fault_state={_enum_name(FaultState, fs)}) '
                    f'{timeout_s:.1f} s after the clear')
            time.sleep(poll_dt)

    def _park_hand(self, *, poll_dt=0.05):
        """Park the hand at ``HAND_ACTIVATE_POSITION_REV`` through the firmware's
        profiled single-axis ACTIVATE. Returns ``(ok, message)``.

        THE single enforcement point of the hand-park contract — see the
        ``_HAND_PARK_BAND_REV`` block for the 2026-09-17 double-latch and the
        2026-09-18 repeat it encodes. Called by guard-latch recovery
        (``_park_hand_disarmed``: ``_svc_recover`` both paths and the armed
        ``/clear_errors`` fallback) and by the operator's ``/park_hand``
        (``_svc_park_hand``). Named ``_park_hand_after_guard_latch`` until
        2026-09-18, when the operator service became the second caller; a
        schedule was briefly the third that day and no longer calls it at all
        (its opening REST homes the hand — ``schedule.floor_lift_s``).

        A no-op (ok, "already parked") when the hand is already inside the band.

        WAITS for the guard to clear first (``_wait_for_guard_clear``): a
        latched guard rejects the op's ACTIVATE as ERR_BUS_DOWN, and firing it
        inside the 10 Hz fault task's own tick is how the 2026-09-18 park lost
        the race. No wait is spent when nothing is latched (the operator path).

        REFUSES on an ARMED wire, every caller. The firmware's command-stream
        interlock rejects a cold-start op while ``s_mpc_active`` is set
        (``leg_activate.cpp:129``, ``ERR_REJECTED``) — a single-axis ACTIVATE
        must not co-drive an ODrive the 500 Hz stream commands. Until
        2026-09-23 the recovery path asserted ``lane_cleared=True`` and fired
        the op anyway, reasoning that the latch's ``s_output_enabled`` edge
        had killed the hand lane; the lane WAS dead, but the interlock reads
        the arm state, not the lane, so every recovery park in every log came
        back ``ERR_REJECTED`` (2026-09-18 ×2, 2026-09-22 ×2 — never one
        success) and the hand was left mid-stroke for the next schedule's
        opening REST to walk home through the 1 rev/s recovery slew, which
        re-tripped MAX_DEVIATION at 7.3 rev on 2026-09-22. The recovery path
        now DISARMS first (``_park_hand_disarmed``); the operator's
        ``/park_hand`` path still gets the DEACTIVATE → ACTIVATE hint. An
        already-parked hand is a free no-op either way, which is every healthy
        schedule start.

        FAIL-SAFE on an unknown hand position: no telemetry, no per-axis
        diagnostic, or a non-finite ``pos_rev[6]`` (which is what a faulted
        encoder reports) means we cannot tell whether a park is needed, so this
        REFUSES rather than firing a 10 s TRAP_TRAJ at an axis whose position is
        a guess — and `/recover` reports it, so the operator learns that the
        DEACTIVATE/ACTIVATE dance is still required for the hand.

        Synchronous: blocks the calling (executor) thread for the up to ~4 s the
        park takes (8.7 rev at the op's 2.5 rev/s ceiling). That is the same
        posture ``_run_activate`` already has; the RX and heartbeat threads keep
        the link, the telemetry cache and ``mpc_active`` alive throughout, so the
        stream does not go stale underneath it.
        """
        target = float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV)
        gok, gwhy = self._wait_for_guard_clear(poll_dt=poll_dt)
        if not gok:
            return False, f'hand park SKIPPED — {gwhy}'
        with self._lock:
            telem = self._latest_telemetry
            have_diag = _HAND_AXIS in self._latest_diag
        if telem is None or not have_diag:
            return False, ('hand park SKIPPED — no hand telemetry/diagnostic yet, '
                           'so the hand position is unknown')
        pos = float(telem.pos_rev[_HAND_AXIS])
        if not math.isfinite(pos):
            return False, ('hand park SKIPPED — hand pos_rev is non-finite '
                           '(encoder not ready / faulted)')
        if abs(pos - target) <= _HAND_PARK_BAND_REV:
            self.get_logger().info(
                f'hand park not needed — hand at {pos:+.4f} rev, inside '
                f'{_HAND_PARK_BAND_REV} rev of the park ({target:+.4f} rev)')
            return True, f'hand already parked ({pos:+.4f} rev)'
        if self._mpc_active:
            return False, (
                f'hand park REFUSED — the hand is at {pos:+.4f} rev (outside '
                f'{_HAND_PARK_BAND_REV} rev of the park) but the wire is ARMED: '
                f'the firmware rejects a cold-start op under an armed stream '
                f'(leg_activate.cpp:129, ERR_REJECTED), and a streamed hand '
                f'lane would drag a parked hand back up at the recovery slew. '
                f'Disarm first (the recovery path does; the operator dance is '
                f'DEACTIVATE then ACTIVATE)')
        self.get_logger().debug(
            f'hand park: ACTIVATE(axis {_HAND_AXIS}) TRAP_TRAJ from {pos:+.4f} rev '
            f'to the park at {target:+.4f} rev at '
            f'{float(hw.JB_OP_GENTLE_MOVE_VEL_LIMIT_RPS)} rev/s — a guard latch '
            f'left the hand mid-stroke, and the next schedule\'s opening REST '
            f'cannot walk it home inside the lead authority')
        ev_mark = self._ladder_ev_seen()
        ok, msg, _ = self.teensy_activate(_HAND_AXIS)
        if not ok:
            return False, f'hand park ACTIVATE rejected: {msg}'
        gen_req = self._heartbeat_gen_now()
        mon = ActivateMonitor([_HAND_AXIS], {_HAND_AXIS: target})
        hard_deadline = time.monotonic() + mon.timeout_s + 5.0
        while True:
            now = time.monotonic()
            res = mon.step(now, self._activate_axis_status([_HAND_AXIS]))
            if res.done:
                break
            if now > hard_deadline:
                self.get_logger().error('hand park: hard deadline exceeded')
                break
            time.sleep(poll_dt)
        if mon.failed:
            why = '; '.join(f'axis {a}: {r}' for a, r in mon.failed.items())
            self.get_logger().error(f'hand park FAILED — {why}')
            return False, f'hand park FAILED ({why})'
        # FW 57 (U7b): the firmware holds the Hand until it is inside 0.03 rev; the re-arm
        # that follows would be refused (and its Hand preamble too) while it does.
        end_ok, end_why = self._await_ladder_end(
            # FW 57 audit finding 4: a heartbeat sent AFTER the request, as _run_activate
            # requires. A Hand just outside the band can satisfy the monitor within one
            # 10 Hz heartbeat of the request; the latest heartbeat then predates the
            # firmware's acceptance and shows "no ladder" while ACTIVATE(6) still owns
            # the Hand, and the re-arm's age-based freshness check can reuse it.
            'hand park', min_gen=gen_req + _LADDER_FRESH_HEARTBEATS,
            timeout_s=_ACTIVATE_LADDER_END_S, poll_dt=poll_dt)
        cause = self._ladder_end_cause(ev_mark, _ladder_event.LadderId.ACTIVATE)
        if not cause and end_ok:
            # Event-independent backstop (as _run_activate's hand_watch): the forwarder
            # relay drops a LADDER_EVENT on a full socket, so a park whose ladder ended
            # with the Hand out of Closed-loop is a failed park, event or not.
            with self._lock:
                d = self._latest_diag.get(_HAND_AXIS)
            if d is None or int(d.axis_state) != int(proto.ODRIVE_STATES['CLOSED_LOOP']):
                cause = ('the Hand is not Closed-loop after the park ladder ('
                         + ('no diagnostic' if d is None else f'axis_state {int(d.axis_state)}')
                         + '; no LADDER_EVENT received)')
        if cause or not end_ok:
            why = cause or end_why
            self._activate_abnormal = why
            self.get_logger().error(f'hand park FAILED — {why}')
            return False, f'hand park FAILED ({why})'
        with self._lock:
            telem = self._latest_telemetry
        landed = (float(telem.pos_rev[_HAND_AXIS]) if telem is not None
                  else float('nan'))
        self.get_logger().info(
            f'hand park: {pos:+.2f} -> {landed:+.2f} rev')
        return True, f'hand parked ({pos:+.4f} -> {landed:+.4f} rev)'

    def _park_hand_disarmed(self, *, poll_dt=0.05):
        """The RECOVERY park (2026-09-23): disarm the wire if it is armed, park
        the hand through `_park_hand`, and leave the wire DISARMED. Returns
        ``(ok, message)``; the message says what the wire state is.

        Why the disarm: the firmware's command-stream interlock rejects the park's
        single-axis ACTIVATE while ``s_mpc_active`` is set
        (``leg_activate.cpp:129``) — see `_park_hand`'s docstring for the four
        logged refusals that proved it. Disarming here is safe for the same
        reason the armed ``/clear_errors`` fallback already disarms: with
        ``mpc_active=0`` the firmware's guard terms are inert and the output
        gate is off, so nothing can re-latch or jolt, and the ODrives hold
        every axis in place. The disarm must CONFIRM on the wire
        (`_wait_wire_disarmed`) before the op is fired, or the op would race
        ``s_mpc_active=1`` and be rejected exactly as before.

        Why it stays disarmed: re-arming is the orchestrator's job. While this
        runs, `_publish_link_status` reports ``fault_state=RECOVERING``
        (`_recovery_park_in_progress`), which keeps the orchestrator in FAULT
        (guard-only) and `trajectory_node` frozen at its measured hold; when
        the flag drops the orchestrator resumes ACTIVE and its A2 arm phase
        arms the wire with bounded retries, exactly as it did after the
        2026-09-22 fallback disarm (`launch_r2gate_20260922_2321.log`
        1790084102.8-103.0). A manual-arm session (``auto_arm:=false``)
        re-arms via ``/set_setpoint_output``. The trajectory node's hold is
        hand-less after a latch (its descent/hold plans carry no hand track,
        so ``_last_hand_rev`` is None), so the A1 arm check does not compare
        the hand and the next schedule's opening REST plans the hand from the
        MEASURED, now parked, position.
        """
        self._cancel_lane_recovery('hand park')
        was_armed = bool(self._mpc_active)
        self._recovery_park_in_progress = True
        try:
            if was_armed:
                self.get_logger().info(
                    'recovery park: disarming the setpoint output first '
                    '(the orchestrator re-arms afterwards)')
                self._stop_setpoint_output()
                if not self._wait_wire_disarmed():
                    return False, (
                        'hand NOT parked — the disarm before the park did not '
                        'confirm on the wire (T2J bit3 still set), so the '
                        'firmware would reject the ACTIVATE; wire is '
                        'disarming, retry /recover')
            pok, pmsg = self._park_hand(poll_dt=poll_dt)
        finally:
            self._recovery_park_in_progress = False
        if not pok:
            return False, pmsg
        wire = ('wire DISARMED for the park — the orchestrator re-arms on '
                'ACTIVE (auto_arm), or re-arm via /set_setpoint_output'
                if was_armed else 'wire was already disarmed')
        return True, f'{pmsg}; {wire}'

    # ── Hand-jam detector + recovery (motion/hand_jam.py, 2026-10-04) ──────
    # The invariant (module docstring): a stalled hand at the clamp under a
    # descending command is relieved before anything else and never pushed
    # through. Detection runs on the RX thread (`_hand_jam_feed`); the
    # sequence runs on its own worker thread (`_hand_jam_run`), never on the
    # executor; the ORDER lives in `hj.JamRecovery`, and this block only
    # executes its intents through the existing primitives.

    def _hand_jam_load_config(self):
        """Read and validate the ``hand_jam.*`` parameters. One invalid value
        is an ERROR and the design defaults are used for ALL of them: a typo
        must never silently disable or detune a safety detector."""
        vals = {n: self.get_parameter(f'hand_jam.{n}').value
                for n in hj.JamConfig.ROS_PARAMS}
        try:
            cfg = hj.JamConfig.from_values(**vals)
        except ValueError as e:
            self.get_logger().error(
                f'hand_jam parameter REJECTED ({e}) — using the design defaults '
                f'for every hand_jam.* value')
            return hj.JamConfig()
        if not cfg.enabled:
            self.get_logger().warning(
                'hand_jam.enabled is false — the hand-jam detector is OFF: a ball '
                'pinched under the cup is pushed at the current clamp until the '
                'guard (if ever) latches, and the latch does not relieve it')
        return cfg

    def _hand_jam_sample(self, tm=None):
        """A `hj.HandSample` from the caches (``tm`` = the telemetry frame
        the RX thread just decoded). None until axis 6 has a diagnostic."""
        with self._lock:
            telem = tm if tm is not None else self._latest_telemetry
            diag = self._latest_diag.get(_HAND_AXIS)
            diag_mono = self._latest_diag_mono.get(_HAND_AXIS)
            cmd = dict(self._last_hand_cmd)
        if telem is None or diag is None or diag_mono is None:
            return None
        now = time.monotonic()
        return hj.HandSample(
            t=now, pos_cmd=float(cmd['pos']), vel_ff_cmd=float(cmd['vel']),
            pos_meas=float(telem.pos_rev[_HAND_AXIS]),
            vel_meas=float(telem.vel_rps[_HAND_AXIS]),
            iq_meas=float(diag.iq_measured), axis_state=int(diag.axis_state),
            active_errors=int(diag.active_errors), age_s=now - diag_mono,
            # P4 is a fraction of the SHIPPED limit, so a relieved hand
            # (10 A) can never read as "at the clamp" again.
            curr_limit_a=float(self._hand_curr_limit))

    def _hand_jam_feed(self, tm):
        """RX-thread detector step. Never blocks, never raises."""
        try:
            self._hand_jam_telem_mono = time.monotonic()
            cfg = getattr(self, '_hand_jam_cfg', None)   # RX may beat __init__
            if (cfg is None or not cfg.enabled or self._hand_jam_busy
                    or self._hand_jam_hold):
                return
            sample = self._hand_jam_sample(tm)
            if sample is None:
                return
            verdict = self._hand_jam_detector.step(sample)
            if verdict is not hj.Verdict.NONE:
                self._hand_jam_start(verdict, sample)
        except Exception as e:  # noqa: BLE001 — never kill the RX thread
            self.get_logger().error(f'hand_jam detector error: {e}',
                                    throttle_duration_sec=5.0)

    def _hand_jam_start(self, verdict, sample, *, resume=False):
        """Build the recovery, claim the worker, hold RECOVERING (step 0, in
        the firing tick) and start the worker thread. None if one runs."""
        rec = hj.JamRecovery(self._hand_jam_cfg, kind=verdict,
                             stall_pos=sample.pos_meas,
                             restore_curr_a=float(self._hand_curr_limit),
                             iq_at_trigger=sample.iq_meas, resume=resume)
        with self._hand_jam_lock:
            if self._hand_jam_busy:
                return None
            self._hand_jam_busy = True
            self._hand_jam_hold = True
        self._cancel_lane_recovery('hand-jam recovery')
        self._hand_jam_rec = rec
        self._hand_jam_status = f'RUNNING:{rec.step.name}'
        if not resume:
            self.get_logger().error(
                f'HAND JAM detected ({verdict.value}): hand stalled at '
                f'{sample.pos_meas:+.3f} rev under a descending command '
                f'(cmd {sample.pos_cmd:+.3f} rev), iq {sample.iq_meas:+.1f} A — '
                f'relieving to {rec.relief_curr_a:g} A first '
                f'[{self._hand_jam_detector.last.text()}]')
        t = threading.Thread(target=self._hand_jam_run, args=(rec,),
                             name='hand_jam', daemon=True)
        self._hand_jam_thread = t
        t.start()
        return rec

    def _hand_jam_obs(self, move):
        """What `hj.JamRecovery` reads each poll (jam worker thread)."""
        with self._lock:
            telem = self._latest_telemetry
            diag = self._latest_diag.get(_HAND_AXIS)
            hb = self._latest_heartbeat
        now = time.monotonic()
        done, ok, status, msg = move.snapshot()
        return hj.RecoveryObs(
            t=now,
            pos=float(telem.pos_rev[_HAND_AXIS]) if telem is not None else math.nan,
            vel=float(telem.vel_rps[_HAND_AXIS]) if telem is not None else math.nan,
            iq=float(diag.iq_measured) if diag is not None else math.nan,
            telem_age_s=now - self._hand_jam_telem_mono,
            latched=hb is not None and int(hb.fault_state) != int(FaultState.NONE),
            # Armed if WE stage it or the firmware still reports it.
            armed=bool(self._mpc_active) or (
                hb is not None and bool(int(hb.flags) & _T2J_FLAG_MPC_ACTIVE)),
            bb_pending=bool(self._bb_throw_active) or (
                now - self._hand_jam_bb_end_mono) < _HAND_JAM_BB_LAND_S,
            move_done=done, move_ok=ok, move_status=status, move_msg=msg)

    def _hand_jam_execute(self, it, move):
        """Carry out one synchronous intent through the existing primitives."""
        kind = it.kind
        if kind is hj.IntentKind.HOLD_RECOVERING:
            self._hand_jam_hold = True
            return hj.IntentResult(True)
        if kind is hj.IntentKind.SET_CURRENT:
            # FW 57 (U7b): the restore follows a HAND_MOVE_TO whose reply can land
            # before the ladder's ownership is published as released.
            w_ok, w_why = self._await_ladder_end('hand-jam current', axes=[_HAND_AXIS])
            if not w_ok:
                return hj.IntentResult(False, 'ERR_LADDER_ACTIVE', w_why)
            # The shipped vel limit rides along; the CACHED current limit is
            # left alone on purpose — it is what the restore puts back.
            ok, msg, _ = self.teensy_set_vel_curr_limits(
                _HAND_AXIS, float(self._hand_vel_limit), float(it.curr_a))
            return hj.IntentResult(ok, 'OK' if ok else 'ERR', msg)
        if kind is hj.IntentKind.CONVERGE_CLEAR:
            # FW 48 (BUG-123): never clear the Hand stall latch automatically. The
            # firmware IDLEd the Hand for pushing 150 ms without moving; a clear
            # here would release it and the recovery's raise would re-energise
            # the Hand with no operator in the loop. Only the operator's own
            # /recover (resume) or /clear_errors may clear it.
            hb_ = self._latest_heartbeat
            rec_ = self._hand_jam_rec
            if (hb_ is not None and int(hb_.fault_state) == int(FaultState.HAND_STALL)
                    and not (rec_ is not None and rec_.resume)):
                return hj.IntentResult(
                    False, 'ERR_REJECTED',
                    'the can-bridge Hand stall guard IDLEd the Hand (HAND_STALL): '
                    'not clearing it automatically; operator /clear_errors')
            r = self._svc_recover(Trigger.Request(), Trigger.Response(),
                                  park_hand=False)
            return hj.IntentResult(bool(r.success), 'OK' if r.success else 'ERR',
                                   str(r.message))
        if kind is hj.IntentKind.DISARM:
            if self._mpc_active:
                self.get_logger().info(
                    'hand jam: disarming the setpoint output before moving the '
                    'hand (the orchestrator re-arms after RECOVERED)')
                self._stop_setpoint_output()
            ok = self._wait_wire_disarmed()
            return hj.IntentResult(ok, 'OK' if ok else 'ERR_TIMEOUT',
                                   '' if ok else 'T2J bit3 still set after 1 s')
        if kind is hj.IntentKind.MOVE:
            return move.start(it.target_rev, it.vel_rps)
        raise RuntimeError(f'hand jam: unhandled intent {kind.value}')

    def _hand_jam_run(self, rec):
        """The jam worker. EVERY exit ends in an outcome: RECOVERED has
        restored the shipped current last; anything else (an exception
        included) leaves the relief applied and RECOVERING held."""
        move = _HandMoveSlot(self)
        try:
            while True:
                it = rec.next(self._hand_jam_obs(move))
                self._hand_jam_status = f'RUNNING:{rec.step.name}'
                if it.kind is hj.IntentKind.END:
                    break
                if it.kind is hj.IntentKind.WAIT:
                    time.sleep(self._hand_jam_poll_dt)
                    continue
                rec.result(self._hand_jam_execute(it, move))
        except Exception as e:  # noqa: BLE001 — the outcome must always land
            rec.abort(f'exception in the jam worker: {e!r} — relief left applied, '
                      f'nothing restored')
        finally:
            self._hand_jam_finish(rec)

    def _hand_jam_finish(self, rec):
        summary = rec.summary()
        if rec.outcome is hj.Outcome.HAND_JAM_RECOVERED:
            self._hand_jam_detector.reset()
            self.get_logger().info(
                f'HAND JAM {summary}; wire left disarmed (the orchestrator '
                f're-arms) — pick the ball up from under the ring')
        else:
            self.get_logger().error(
                f'HAND JAM {summary}; fault_state stays RECOVERING — keep fingers '
                f'out from under the powered hand, remove the ball, then /recover')
        self._hand_jam_status = (f'{rec.outcome.value}: {rec.reason}' if rec.reason
                                 else rec.outcome.value)
        with self._hand_jam_lock:
            self._hand_jam_hold = rec.holds_recovering
            self._hand_jam_busy = False

    def _hand_jam_resume(self, res):
        """``/recover`` (or ``/clear_errors``) while a hand jam is HELD — the
        operator's acknowledgement. Resumes the sequence at the lower (step 5)
        after the idempotent relief / clear / disarm prelude, and blocks for
        the outcome (this runs in the reentrant recovery group)."""
        if self._hand_jam_busy:
            res.success = False
            res.message = (f'hand-jam recovery is running ({self._hand_jam_status}) '
                           f'— wait for its outcome')
            return res
        sample = self._hand_jam_sample()
        if sample is None:
            res.success = False
            res.message = 'hand-jam resume refused: no hand telemetry/diagnostic'
            return res
        prev = self._hand_jam_rec
        kind = prev.kind if prev is not None else hj.Verdict.HAND_JAM
        rec = self._hand_jam_start(kind, sample, resume=True)
        if rec is None:
            res.success = False
            res.message = 'hand-jam recovery already running'
            return res
        t = self._hand_jam_thread
        t.join(timeout=_HAND_JAM_RESUME_WAIT_S)
        res.success = (not t.is_alive()
                       and rec.outcome is hj.Outcome.HAND_JAM_RECOVERED)
        res.message = ('hand-jam resume: ' + rec.summary() if not t.is_alive() else
                       f'hand-jam resume still running ({self._hand_jam_status})')
        return res

    def _svc_hand_jam_dry_run(self, req, res):
        """``/hand_jam_dry_run`` (validate-only): the live predicate inputs,
        P1-P6 as the detector would evaluate them now, and the steps a jam
        fired now would run. Commands nothing and steps nothing."""
        cfg = self._hand_jam_cfg
        sample = self._hand_jam_sample()
        lines = [f'hand_jam: {self._hand_jam_status}; enabled={cfg.enabled}; '
                 f'band={list(cfg.band_rev)} rev, stall<{cfg.stall_vel_rps} rev/s, '
                 f'lag>{cfg.lag_rev} rev, |iq|>={cfg.iq_frac}x{self._hand_curr_limit:g} A, '
                 f'sustain {cfg.sustain_s} s']
        if sample is None:
            lines.append('inputs: no hand telemetry/diagnostic yet — predicates unavailable')
            pos = math.nan
        else:
            preds = self._hand_jam_detector.peek(sample)
            pos = sample.pos_meas
            lines.append(
                f'inputs: pos_cmd={sample.pos_cmd:+.3f} vel_ff_cmd={sample.vel_ff_cmd:+.2f} '
                f'pos_meas={sample.pos_meas:+.3f} vel_meas={sample.vel_meas:+.2f} '
                f'iq={sample.iq_meas:+.1f} A state={sample.axis_state} '
                f'errors=0x{sample.active_errors:x} diag_age={sample.age_s * 1e3:.0f} ms')
            lines.append(f'predicates: {preds.text()} -> stall={preds.stall} '
                         f'jam={preds.jam} (held {self._hand_jam_detector.held_s:.3f} s)')
        with self._lock:
            hb = self._latest_heartbeat
        latched = hb is not None and int(hb.fault_state) != int(FaultState.NONE)
        armed = bool(self._mpc_active)
        lines += ['plan: ' + x for x in hj.planned_steps(
            cfg, stall_pos=pos, latched=latched, armed=armed,
            restore_curr_a=float(self._hand_curr_limit),
            vel_limit=float(self._hand_vel_limit))]
        text = '\n'.join(lines)
        self.get_logger().info('hand_jam_dry_run:\n' + text)
        res.success = True
        res.message = text
        return res

    def _svc_park_hand(self, req, res):
        """``/park_hand``: bring the hand home through the profiled ACTIVATE op
        if it is outside ``_HAND_PARK_BAND_REV``, else report it already parked.

        The OPERATOR/RECOVERY half of the hand-park contract (see the
        `_HAND_PARK_BAND_REV` block). No schedule calls this any more: a
        schedule's opening REST homes the hand itself, over a period sized to
        the firmware's resume-and-follow envelope
        (``schedule.floor_lift_s``). This is what a human runs when the hand
        needs to be AT the ACTIVATE park — before a bench op, or after a latch
        the recovery path did not clear — and on an ARMED wire it still
        refuses rather than park (the lane is commanding its last knot).
        """
        if self._hand_jam_hold or self._hand_jam_busy:
            res.success = False
            res.message = (f'hand-jam recovery holds the hand ({self._hand_jam_status}) '
                           f'— a park would push it down with no stall monitor; '
                           f'use /recover')
            return res
        ok, msg = self._park_hand()
        res.success = ok
        res.message = msg if ok else f'{msg}; {_HAND_NOT_PARKED_HINT}'
        return res

    # ── FW 57 (U7b): the host waits for the firmware ladder ─────────────────
    # A running ladder (HeartbeatT2J flags bits 23-27, ladder_owned_mask) owns its drives:
    # the can-bridge answers ERR_LADDER_ACTIVE to a configuration RPC on an owned axis and
    # refuses an arm. Every host operation that starts a ladder ends only when the ladder
    # does; configuration and arming wait for (or refuse on) it.

    def _ladder_ev_seen(self) -> int:
        with self._ladder_ev_lock:
            return self._ladder_ev_logged

    def _heartbeat_gen_now(self) -> int:
        with self._lock:
            return self._heartbeat_gen

    @staticmethod
    def _ladder_holds(hb, axes=None) -> bool:
        """True iff ``hb`` shows a ladder owning any of ``axes`` (None: any ladder at all)."""
        owned = int(getattr(hb, 'ladder_owned_mask', 0) or 0)
        if axes is None:
            flags = int(getattr(hb, 'flags', 0) or 0)
            return _ladder_event.ladder_active_bits(flags) != 0 or owned != 0
        return any(owned & (1 << int(a)) for a in axes)

    @staticmethod
    def _ladder_state_text(hb) -> str:
        flags = int(getattr(hb, 'flags', 0) or 0)
        names = ', '.join(l.name for l in _ladder_event.active_ladders(flags)) or 'no ladder flagged'
        return (f'{names}; owns {_ladder_event.axes_text(int(getattr(hb, "ladder_owned_mask", 0) or 0))}, '
                f'holding {_ladder_event.axes_text(int(getattr(hb, "ladder_holding_mask", 0) or 0))}, '
                f'phase {int(getattr(hb, "ladder_phase", 0) or 0)}')

    def _ladder_refusal_text(self) -> str:
        with self._lock:
            hb = self._latest_heartbeat
        state = self._ladder_state_text(hb) if hb is not None else 'no heartbeat'
        return f'ERR_LADDER_ACTIVE: the firmware ladder owns the axis ({state}); {rpc_args.LADDER_REFUSAL_HINT}'

    def _await_ladder_end(self, what, *, axes=None, min_gen=None,
                          timeout_s=_LADDER_PRE_WAIT_S, poll_dt=0.05):
        """Wait until a heartbeat (at least ``min_gen`` when given) shows no ladder owning
        ``axes`` (None: no ladder at all). Returns ``(ok, why)``. With no heartbeat ever
        received there is nothing to wait on (the link is not up; every RPC that follows
        fails on its own), so it returns ok."""
        deadline = time.monotonic() + float(timeout_s)
        told = False
        while True:
            with self._lock:
                gen, hb = self._heartbeat_gen, self._latest_heartbeat
            if hb is None:
                return True, ''
            fresh = min_gen is None or gen >= min_gen
            holds = self._ladder_holds(hb, axes)
            if fresh and not holds:
                return True, ''
            if time.monotonic() >= deadline:
                state = (self._ladder_state_text(hb) if holds
                         else 'no fresh heartbeat since the request')
                return False, (f'{what}: the firmware ladder did not end within '
                               f'{float(timeout_s):.1f} s ({state})')
            if holds and not told:
                told = True
                self.get_logger().info(
                    f'{what}: waiting for the firmware ladder to end ({self._ladder_state_text(hb)})')
            time.sleep(poll_dt)

    def _ladder_end_cause(self, ev_mark, ladder, elapsed_s=None, legs_text=None) -> str:
        """The failure text of the abnormal LADDER_EVENT(s) of ``ladder`` received after
        ``ev_mark`` ('' if none). Drains the forwarder relay first (twice, 50 ms apart: the
        event leaves the board before the end heartbeat, but the relay is polled)."""
        fp = self._fwd
        if fp is not None:
            self._fwd_take_ladder_events(fp)
            time.sleep(0.05)
            self._fwd_take_ladder_events(fp)
        with self._ladder_ev_lock:
            evs = [rec for idx, rec in self._ladder_ev_recent
                   if idx > ev_mark and rec.ladder == ladder
                   and rec.kind in _ladder_event.ABNORMAL_END_KINDS]
        if not evs:
            return ''
        text = _ladder_event.ladder_end_text(evs[0], elapsed_s=elapsed_s, legs_text=legs_text)
        if len(evs) > 1:
            text += ' (then: ' + ', '.join(getattr(r.kind, 'name', str(r.kind)) for r in evs[1:]) + ')'
        return text

    def _activate_end_failure(self, end_ok, end_why, cause, hand_watch) -> str:
        """'' for a clean ACTIVATE end; else the operator-facing failure text."""
        if not end_ok:
            return (f'activate FAILED — {end_why}; '
                    + (cause or 'Legs are at the Active pose'))
        if cause:
            return cause
        if hand_watch:
            # Event-independent backstop (the forwarder off, or a lost event): an AXIS_ALL
            # ACTIVATE that ended with the Hand not Closed-loop did not park it.
            with self._lock:
                d = self._latest_diag.get(_HAND_AXIS)
            if d is not None and int(d.axis_state) != int(proto.ODRIVE_STATES['CLOSED_LOOP']):
                return ('Activate ended: the Hand is not Closed-loop after the ACTIVATE ladder '
                        f'(axis_state {int(d.axis_state)}; no LADDER_EVENT received); '
                        'Legs are at the Active pose')
        return ''

    def _ladder_arm_refusal(self, hb):
        """The arm refusal while a firmware ladder runs or after an abnormal ACTIVATE; None if clear."""
        if hb is not None and self._ladder_holds(hb, None):
            return (f'a firmware ladder is running ({self._ladder_state_text(hb)}) — refuse to '
                    f'arm: the can-bridge (FW 57) refuses an arm while a ladder owns the drives '
                    f'and sends no stream while one runs; retry when it ends')
        if self._activate_abnormal:
            return (f'the last Activate ended abnormally ({self._activate_abnormal}) — refuse '
                    f'to arm; DEACTIVATE then ACTIVATE')
        return None

    def _check_arm_refused(self, hb) -> None:
        """5 Hz: the host never believes it is Armed when the firmware refused the arm.
        FW 57 refuses an arm while a ladder owns the drives (MPC_ACTIVE stays 0) and counts
        it in ``arm_refused_ladder``. A rise while this node is armed disarms the node (which
        also stops the firmware arming late, when the ladder ends, onto a stream the host
        has believed live all along)."""
        n = getattr(hb, 'arm_refused_ladder', None)
        if n is None:
            return
        n = int(n)
        base = self._arm_refused_base
        if not self._mpc_active or base is None or n < base:
            self._arm_refused_base = n          # disarmed, first sight, or a bridge reboot
            return
        if n > base:
            self._arm_refused_base = n
            self.get_logger().error(
                f'the can-bridge REFUSED the arm (arm_refused_ladder {base} -> {n}): a firmware '
                f'ladder owns the drives ({self._ladder_state_text(hb)}). Disarming this node so it '
                f'never believes it is Armed while the firmware is not; re-arm after the ladder ends')
            self._stop_setpoint_output()

    def _activate_axis_status(self, axes):
        """Build per-axis ``ActivateAxisStatus`` for the activate observer from the
        latest telemetry (pos/vel) + diagnostic (axis_state, active_errors) cache.
        An axis with no diagnostic yet is omitted (aged toward its timeout)."""
        out = {}
        with self._lock:
            telem = self._latest_telemetry
            diag = dict(self._latest_diag)
        if telem is None:
            return out
        for axis in axes:
            d = diag.get(int(axis))
            if d is None:
                continue
            out[int(axis)] = ActivateAxisStatus(
                axis_state=int(d.axis_state),
                pos_rev=float(telem.pos_rev[int(axis)]),
                vel_rps=float(telem.vel_rps[int(axis)]),
                active_errors=int(d.active_errors),
                stalled=bool(int(d.flags) & _DIAG_FLAG_ACTIVATE_STALL),
                held=bool(int(d.flags) & DIAG_FLAG_LEG_HELD))
        return out

    def _deactivate_axis_status(self, axes):
        """Build per-axis ``DeactivateAxisStatus`` for the deactivate observer from
        the latest telemetry (pos/vel) + diagnostic (axis_state, active_errors)
        cache. An axis with no diagnostic yet is omitted (aged toward its timeout)."""
        out = {}
        with self._lock:
            telem = self._latest_telemetry
            diag = dict(self._latest_diag)
        if telem is None:
            return out
        for axis in axes:
            d = diag.get(int(axis))
            if d is None:
                continue
            out[int(axis)] = DeactivateAxisStatus(
                axis_state=int(d.axis_state),
                pos_rev=float(telem.pos_rev[int(axis)]),
                vel_rps=float(telem.vel_rps[int(axis)]),
                active_errors=int(d.active_errors),
                held=bool(int(d.flags) & DIAG_FLAG_LEG_HELD))
        return out

    def _run_activate(self, axes, *, poll_dt=0.05, leg_targets_rev=None):
        """Fire the firmware ACTIVATE (TRAP_TRAJ move to the active pose) and
        observe it to completion. A single configured axis fires that leg; any
        larger set fires ``AXIS_ALL`` (every PRESENT leg, parallel even-rise). The
        ActivateMonitor watches each leg reach its active-pose target + settle.

        Synchronous: blocks the calling (executor) thread for the ~seconds the move
        takes; the RX + heartbeat threads keep the link + telemetry cache alive and
        the heartbeat stays ``mpc_active=0`` (no setpoint output). Returns
        ``(ok, message)``.

        Precondition: a prior ``/configure`` (gains/limits/mode). Without it the
        legs run on flash-default gains and the move fails safe (never reaches the
        target → ActivateMonitor timeout → FAILED).

        ``leg_targets_rev`` (BUG-130, can-bridge FW 51): six Leg targets, the
        Levelled Active pose, sent as ACTIVATE_TO instead of ACTIVATE. Refused
        here, by name and with no RPC sent, unless ``axes`` is the full Leg set
        and every target is inside ``rpc_args.ACTIVATE_TO_BAND_REV`` of the
        constant (the firmware enforces the same band; this only names the
        Leg). ``None`` is today's ACTIVATE, unchanged.
        """
        self._cancel_lane_recovery('activate')
        axes = [int(a) for a in axes]
        if not axes:
            return False, "no axes configured for activate"
        if leg_targets_rev is not None:
            leg_targets_rev = [float(t) for t in leg_targets_rev]
            if sorted(axes) != list(range(p.NUM_LEGS)) or len(leg_targets_rev) != p.NUM_LEGS:
                return False, (f"ACTIVATE_TO refused: needs all {p.NUM_LEGS} Legs "
                               f"(activate_axes={axes}, {len(leg_targets_rev)} targets)")
            bad = rpc_args.activate_to_out_of_band(
                leg_targets_rev, hw.JB_OP_ACTIVATE_POSITION_REVS)
            if bad:
                return False, (f"ACTIVATE_TO refused: Leg(s) {bad} outside "
                               f"{rpc_args.ACTIVATE_TO_BAND_REV} rev of the constant "
                               f"Active pose: {leg_targets_rev}")
            targets = {a: leg_targets_rev[a] for a in axes}
        else:
            targets = {a: float(hw.JB_OP_ACTIVATE_POSITION_REVS[a]) for a in axes}
        # Single configured axis → that leg only; otherwise AXIS_ALL (all present
        # legs in parallel — the platform rises straight up, no tilt).
        fire_axis = axes[0] if len(axes) == 1 else rpc_args.AXIS_ALL
        # Footgun guard: a partial multi-leg subset fires AXIS_ALL (every PRESENT
        # leg), so legs NOT in activate_axes are still driven but unobserved. Only
        # [single leg] or the full leg set are coherent; warn on anything else.
        if len(axes) > 1 and set(axes) != set(range(p.NUM_LEGS)):
            self.get_logger().warning(
                f"activate_axes={axes} is a partial subset — ACTIVATE(AXIS_ALL) "
                f"will move ALL present legs, but only {axes} are observed. Use a "
                f"single leg or the full leg set.")
        ev_mark = self._ladder_ev_seen()
        if leg_targets_rev is not None:
            ok, msg, _ = self.teensy_activate_to(leg_targets_rev)
            if not ok:
                return False, f"ACTIVATE_TO rejected: {msg}"
        else:
            ok, msg, _ = self.teensy_activate(fire_axis)
            if not ok:
                return False, f"ACTIVATE rejected: {msg}"
        gen_fire = self._heartbeat_gen_now()
        mon = ActivateMonitor(axes, targets)
        # AXIS_ALL also parks the Hand, which `axes` (the legs) does not observe.
        # Watch its FW 36 stall bit alongside so a stalled Hand fails the activate
        # by name instead of passing with the Hand IDLE (BUG-56). Same gate as
        # ActivateMonitor: honoured only after a clear bit was seen this run.
        hand_watch = fire_axis == rpc_args.AXIS_ALL and _HAND_AXIS not in axes
        hand_mon = (ActivateMonitor([_HAND_AXIS], {_HAND_AXIS: float(
                        hw.JB_OP_HAND_ACTIVATE_POSITION_REV)}) if hand_watch else None)
        _t_act = time.monotonic()
        self.get_logger().debug(f"activate: TRAP_TRAJ move to active pose on axes {axes}")
        while True:
            now = time.monotonic()
            res = mon.step(now, self._activate_axis_status(axes))
            if hand_mon is not None and not hand_mon.done:
                hand_mon.step(now, self._activate_axis_status([_HAND_AXIS]))
            if res.done:
                break
            # Tracks the monitor's own budget: an FW 53 abort mid-rise returns the
            # Platform to Stow (up to 10 s more), and the monitor extends its
            # deadline when it sees the return begin.
            if now > mon.deadline_s + 5.0:
                self.get_logger().error("activate: hard deadline exceeded")
                break
            time.sleep(poll_dt)
        # FW 57 (U7b): the Activate is over when the FIRMWARE ladder is, not when the Legs
        # look arrived. 2026-12-07: the ladder waited 8.6 s more for the Hand while the host
        # reconfigured the Legs and armed; its timeout then sent the Legs to Stow.
        end_ok, end_why = self._await_ladder_end(
            'activate', min_gen=gen_fire + _LADDER_FRESH_HEARTBEATS,
            timeout_s=_ACTIVATE_LADDER_END_S, poll_dt=poll_dt)
        ladder_cause = self._ladder_end_cause(
            ev_mark, _ladder_event.LadderId.ACTIVATE, time.monotonic() - _t_act,
            None if mon.failed else 'Legs are at the Active pose')
        hand_stall = (hand_mon.failed.get(_HAND_AXIS, '') if hand_mon is not None else '')
        if not hand_stall.startswith('STALL'):
            hand_stall = ''          # only the named stall fails the leg activate
        if mon.failed or hand_stall:
            parts = [f"axis {a}: {r}" for a, r in mon.failed.items()]
            if hand_stall:
                parts.append(f"axis {_HAND_AXIS}: {hand_stall}")
            msg = "activate FAILED — " + "; ".join(parts)
            reasons = list(mon.failed.values())
            if reasons and all(r.startswith(ACTIVATE_REASON_RETURNED) for r in reasons):
                # FW 53: the Platform is back at Stow with the Legs Idle; the
                # orchestrator's FAULT exit goes to BOOT -> IDLE, retry from there.
                msg = ("activate aborted, Platform returned to Stow (Legs Idle) — "
                       + "; ".join(parts))
            elif any(r.startswith(ACTIVATE_REASON_HELD) for r in reasons):
                msg = ("activate aborted, Legs held Closed-loop above Stow by the "
                       "can-bridge (FW 53 LEG_HELD) — " + "; ".join(parts))
            if mon.succeeded:
                msg += f" (succeeded: {mon.succeeded})"
            if ladder_cause:
                msg += f"; {ladder_cause}"
            if not end_ok:
                msg += f"; {end_why}"
            self._activate_abnormal = msg
            self.get_logger().error(msg)
            return False, msg
        end_fail = self._activate_end_failure(end_ok, end_why, ladder_cause, hand_watch)
        if end_fail:
            self._activate_abnormal = end_fail
            self.get_logger().error(end_fail)
            return False, end_fail
        # ── The hand-command ECHO follows the park (2026-09-16) ────────────
        # `pos_cmd` on /hand_telemetry is the last HAND_CMD_ECHO the bridge
        # firmware emitted, and that uplink is EVENT-DRIVEN off the streamed
        # lane: `telemetry.cpp::hand_cmd_echo_uplink_step` emits only when
        # `interp_hand_sent()` has changed, i.e. only when the 500 Hz interp
        # actually transmitted ("silent while the hand lane is idle"). The
        # ACTIVATE park is NOT that lane — `leg_activate.cpp`'s COMMAND phase
        # TRAP_TRAJs axis 6 to `HAND_ACTIVATE_POSITION_REV` straight onto the
        # Jugglebot bus, and CAN SRX_DIS means the bridge never sniffs its own
        # frame — so the echo keeps reporting whatever the last STREAMED
        # command was, for the rest of the session.
        #
        # MEASURED (2026-09-16, bag `2026-09-16_14-16-38`): an ended attempt
        # left a hold streaming at +0.5639 rev; across several
        # DEACTIVATE/ACTIVATE cycles /hand_telemetry read `pos_cmd = +0.5639`
        # against `pos_meas = +0.0001` — a 0.56 rev phantom tracking error on
        # a hand the firmware had just parked. That stale echo is what the
        # retired `REJECTED_HAND_NOT_PARKED` row was reading, and it refused
        # nine schedules at skill 0 on a healthy machine.
        #
        # ACTIVATE fires AXIS_ALL, so the firmware parks EVERY present axis
        # including the hand regardless of which ones `activate_axes` observes
        # — the host therefore knows the hand's commanded position exactly,
        # and says so here rather than letting the diagnostic lie until the
        # next streamed frame. `JB_OP_HAND_ACTIVATE_POSITION_REV` is the SAME
        # generated constant `hardware_config.h` gives the firmware, so the
        # two cannot drift. Vel/torque feedforward go to zero with it: the
        # park is a position-only TRAP_TRAJ target (`encode_leg_setpoint(i,
        # activate_target_rev(i), 0.0f, 0.0f)`).
        #
        # DIAGNOSTIC ONLY. Nothing gates on `pos_cmd` any more (the ladder row
        # that did is retired, and the seed reconciliation that replaced it
        # reads the ENCODER via /robot_state, never this echo). The firmware
        # emitting its own echo after the park would be strictly better and is
        # the durable fix; this is the host-side half that needs no flash.
        # Only when the firmware actually fired AXIS_ALL: a single-axis
        # activate (the bench rig, axes=[0]) parks that leg alone and never
        # touches the hand, so writing the park here would fabricate an echo
        # for a move that did not happen (audit, 2026-09-16).
        if fire_axis == rpc_args.AXIS_ALL:
            with self._lock:
                self._last_hand_cmd = {
                    'pos': float(hw.JB_OP_HAND_ACTIVATE_POSITION_REV),
                    'vel': 0.0, 'tor': 0.0}
        self._activate_abnormal = None       # a clean ACTIVATE end (U7b)
        msg = f"activate complete on axes {mon.succeeded}"
        self.get_logger().info(
            f"activate: platform at active pose, {len(mon.succeeded)} legs "
            f"({time.monotonic() - _t_act:.1f} s)")
        return True, msg

    def _legs_already_stowed(self, axes):
        """True iff every leg in ``axes`` is already IDLE and within
        ``_STOW_POS_MAX_REV`` of the STOW pose (``|pos| <= that``; STOW = 0.0 rev, the
        DeactivateMonitor convention) — i.e. the platform is already stowed, so a
        DEACTIVATE would be a redundant re-arm+lower. Fail-SAFE: a missing telemetry
        or per-axis diagnostic (cannot confirm) returns False, so the deactivate
        proceeds normally rather than silently skipping a real lower."""
        with self._lock:
            telem = self._latest_telemetry
            diag = dict(self._latest_diag)
        if telem is None:
            return False
        for axis in axes:
            d = diag.get(int(axis))
            if d is None:
                return False                                          # no diag → can't confirm
            if int(d.axis_state) != proto.ODRIVE_STATES['IDLE']:
                return False                                          # a leg is not IDLE
            pos = float(telem.pos_rev[int(axis)])
            # NaN-safe: pos_rev is NaN until the encoder is ready / after an encoder
            # fault (a faulted active leg drops to IDLE reporting NaN). `abs(nan) > x`
            # is False, so a bare `> _STOW_POS_MAX_REV` would MISCLASSIFY a NaN leg as
            # stowed and skip a needed lower — leaving the platform UP. Treat non-finite
            # as "cannot confirm" → not stowed (fail-safe), mirroring _encoder_search_axis_status.
            if not math.isfinite(pos) or abs(pos) > _STOW_POS_MAX_REV:
                return False                                          # extended or unknown
        return True

    def _run_deactivate(self, axes, *, poll_dt=0.05, timeout_s=None,
                        wire_wait_s=1.0):
        """Fire the firmware DEACTIVATE (TRAP_TRAJ controlled lower to STOW, then
        IDLE) and observe it to completion. A single configured axis fires that
        leg; any larger set fires ``AXIS_ALL`` (every PRESENT leg, parallel
        even-descent). The DeactivateMonitor watches each leg reach IDLE (the
        firmware's clean completion — not the foam-unreliable resting position).

        Synchronous: blocks the calling (executor) thread for the ~seconds the
        descent takes; the RX + heartbeat threads keep the link + telemetry cache
        alive and the heartbeat stays ``mpc_active=0`` (no setpoint output).
        Returns ``(ok, message)``.

        ``timeout_s`` overrides the DeactivateMonitor per-run budget (default None →
        the monitor's own default). The shutdown-stow path passes a tighter budget
        so a stalled descent can't blow the ~8 s teardown window.

        Precondition: the legs are holding the active pose in CLOSED_LOOP (a prior
        /activate). Without it the move fails safe (an errored or absent leg is
        rejected by the firmware; a stalled leg → DeactivateMonitor timeout).
        """
        self._cancel_lane_recovery('deactivate')
        axes = [int(a) for a in axes]
        if not axes:
            return False, "no axes configured for deactivate"
        self._deactivate_in_progress = True
        try:
            return self._run_deactivate_inner(axes, poll_dt=poll_dt,
                                              timeout_s=timeout_s,
                                              wire_wait_s=wire_wait_s)
        finally:
            self._deactivate_in_progress = False

    def _run_deactivate_inner(self, axes, *, poll_dt=0.05, timeout_s=None,
                              wire_wait_s=1.0):
        # ARMING_CONTRACT A3 — disarm-before-stow, in-process. This is the ONE
        # place the ordering is airtight (same thread, synchronous), and it covers
        # every deactivate entry point: the orchestrator's ACTIVE→IDLE, the direct
        # /deactivate service, and the shutdown stow. The producer keeps streaming
        # through the descent (A4 keeps the mode published) — once disarmed the
        # Teensy ignores the stream and its staleness watchdog is inert
        # (s_mpc_active gates it), so the still-flowing frames are harmless. The
        # firmware's reject-DEACTIVATE-while-armed gate remains as the backstop,
        # not the mechanism (its refusal used to strand the platform un-stowed —
        # Sharp Edge #6, observed 2026-07-09).
        if self._mpc_active:
            self.get_logger().warning(
                "deactivate requested while armed — disarming first "
                "(ARMING_CONTRACT A3: disarm-before-stow)")
            self._stop_setpoint_output()
        # The disarm is only STAGED until the next 10 Hz heartbeat tick — firing
        # DEACTIVATE before it lands races s_mpc_active=1 on the Teensy and is
        # rejected (ERR_REJECTED). Wait for the firmware's arm-took bit (T2J
        # bit3) UNCONDITIONALLY, not only when this call did the disarm: a disarm
        # through /set_setpoint_output (the GUI teardown's disarm-then-deactivate)
        # has already cleared the host _mpc_active, so the old `if
        # self._mpc_active` guard skipped the wait and the DEACTIVATE raced the
        # wire (2026-10-19, 65 ms after the disarm; 2026-10-23, 40 ms — both
        # ERR_REJECTED; the 100/130 ms re-tries passed). Returns at once when the
        # firmware already reports disarmed. ``wire_wait_s`` = 0 for the shutdown
        # stow: on_shutdown has already run its own settle + wire wait, and a
        # second 1 s budget would eat into the ~8 s teardown window.
        if not self._wait_wire_disarmed(wire_wait_s):
            self.get_logger().error(
                f"disarm did not confirm on the wire (T2J bit3 still set "
                f"after {wire_wait_s:.1f} s) — proceeding; the firmware rejects "
                f"DEACTIVATE if truly armed (loud failure, no motion)")
        # Already-at-STOW no-op guard: if every target leg is already IDLE and within
        # _STOW_POS_MAX_REV of STOW, the platform is stowed — a DEACTIVATE would
        # needlessly re-arm CLOSED_LOOP (a jolt) only to lower nothing, then IDLE. Skip
        # it and report success. (This also short-circuits a redundant stow-on-shutdown
        # when the platform was already brought down.)
        if self._legs_already_stowed(axes):
            self.get_logger().info(
                f"deactivate: axes {axes} already at STOW (IDLE, |pos| <= "
                f"{_STOW_POS_MAX_REV} rev) — skipping the leg move")
            # Only the redundant LEG re-arm+lower is skipped; DEACTIVATE still
            # de-energises the HAND (axis 6) to preserve can_node's "idle ALL
            # JUGGLEBOT_AXES" parity (so e.g. a stow-on-shutdown with legs already down
            # but the hand armed still drops the hand). Best-effort, as in the full path.
            hok, hmsg, _ = self.teensy_set_axis_state(_HAND_AXIS, proto.ODRIVE_STATES['IDLE'])
            if not hok:
                self.get_logger().warning(
                    f"deactivate (already stowed): hand IDLE failed — {hmsg}")
            return True, f"already at STOW (axes {axes})"
        # Single configured axis → that leg only; otherwise AXIS_ALL (all present
        # legs in parallel — the platform lowers straight down, no tilt).
        fire_axis = axes[0] if len(axes) == 1 else rpc_args.AXIS_ALL
        # Footgun guard: a partial multi-leg subset fires AXIS_ALL (every PRESENT
        # leg), so legs NOT in deactivate_axes are still driven but unobserved.
        if len(axes) > 1 and set(axes) != set(range(p.NUM_LEGS)):
            self.get_logger().warning(
                f"deactivate_axes={axes} is a partial subset — DEACTIVATE(AXIS_ALL) "
                f"will move ALL present legs, but only {axes} are observed. Use a "
                f"single leg or the full leg set.")
        ev_mark = self._ladder_ev_seen()
        ok, msg, _ = self.teensy_deactivate(fire_axis)
        gen_fire = self._heartbeat_gen_now()
        # ERR_REJECTED (and every other refusal code) = the firmware latched
        # nothing: return the refusal. ERR_TIMEOUT is different — the ack was
        # lost, and the DEACTIVATE may have latched and be lowering the legs
        # right now. Never report that as a refusal (the orchestrator would
        # re-send a move whose first copy may be running): OBSERVE it to a
        # verdict through the same DeactivateMonitor window instead (owner,
        # 2026-10-23). A descent that runs → success; nothing moved → the
        # monitor's timeout → a genuine "deactivate FAILED".
        lost_ack = (not ok) and ('ERR_TIMEOUT' in str(msg))
        if not ok and not lost_ack:
            return False, f"DEACTIVATE rejected: {msg}"
        if lost_ack:
            self.get_logger().warning(
                f"deactivate: DEACTIVATE ack lost ({msg}) — the lower may have "
                f"started; observing the legs before any verdict (no re-send)")
        mon = (DeactivateMonitor(axes, timeout_s=float(timeout_s))
               if timeout_s is not None else DeactivateMonitor(axes))
        _t_deact = time.monotonic()
        hard_deadline = _t_deact + mon.timeout_s + 5.0
        self.get_logger().debug(
            f"deactivate: TRAP_TRAJ lower to STOW + IDLE on axes {axes}")
        while True:
            now = time.monotonic()
            res = mon.step(now, self._deactivate_axis_status(axes))
            if res.done:
                break
            if now > hard_deadline:
                self.get_logger().error("deactivate: hard deadline exceeded")
                break
            time.sleep(poll_dt)
        if not mon.done:
            # Hard-deadline exit with NO verdict from the monitor: never report
            # it as success (the hand is left as-is — the legs' state is unknown).
            msg = "deactivate FAILED — no verdict (hard deadline)"
            if lost_ack:
                msg += " (DEACTIVATE ack lost; observed, not re-sent)"
            self.get_logger().error(msg)
            return False, msg
        # Idle the HAND (axis 6) too: can_node's deactivate de-energised ALL
        # JUGGLEBOT_AXES (legs via the TRAP_TRAJ→IDLE above; hand via
        # SET_AXIS_STATE(IDLE), can_node.py:1541-1543). ACTIVATE/DEACTIVATE are
        # rejected on axis 6 (leg-specific cold-start moves), so the hand is idled
        # explicitly here. Best-effort — a failure is logged but does not fail the
        # leg deactivate result (per the can_node<->Teensy parity audit).
        if lost_ack and mon.failed and self._legs_already_stowed(axes):
            # The descent finished before the monitor saw a CLOSED_LOOP sample at
            # STOW (its arrival evidence): the legs are IDLE inside the stow band,
            # so the lost-ack DEACTIVATE did run. Caveat: a leg resting OUTSIDE the
            # band (foam) still reads as a failure — the fail-safe direction.
            mon = None
        lost_ack_unmoved = lost_ack and mon is not None and not mon.succeeded
        if not lost_ack_unmoved:
            # (A lost-ack DEACTIVATE that moved no leg leaves the robot posed and
            # ACTIVE: do NOT de-energise the Hand under it.)
            hok, hmsg, _ = self.teensy_set_axis_state(
                _HAND_AXIS, proto.ODRIVE_STATES['IDLE'])
            if not hok:
                self.get_logger().warning(f"deactivate: hand IDLE failed — {hmsg}")
        if mon is None:
            msg = f"deactivate complete on axes {axes} (ack lost; legs found stowed)"
            self.get_logger().info(f"deactivate: {msg}")
            return True, msg
        if mon.failed:
            parts = [f"axis {a}: {r}" for a, r in mon.failed.items()]
            msg = "deactivate FAILED — " + "; ".join(parts)
            if lost_ack:
                msg += " (DEACTIVATE ack lost; observed, not re-sent)"
            if mon.succeeded:
                msg += f" (succeeded: {mon.succeeded})"
            cause = self._ladder_end_cause(ev_mark, _ladder_event.LadderId.DEACTIVATE)
            if cause:
                msg += f"; {cause}"
            self.get_logger().error(msg)
            return False, msg
        # FW 57 (U7b): success means the firmware DEACTIVATE ladder is over too, so the
        # next operation (Homing, Activate) never meets it.
        end_ok, end_why = self._await_ladder_end(
            'deactivate', min_gen=gen_fire + _LADDER_FRESH_HEARTBEATS,
            timeout_s=_DEACTIVATE_LADDER_END_S, poll_dt=poll_dt)
        if not end_ok:
            msg = f"deactivate FAILED — Legs at Stow but {end_why}"
            self.get_logger().error(msg)
            return False, msg
        msg = f"deactivate complete on axes {mon.succeeded}"
        self.get_logger().info(
            f"deactivate: platform stowed, {len(mon.succeeded)} legs "
            f"({time.monotonic() - _t_deact:.1f} s)")
        return True, msg

    # ── ROS service handlers (existing-type subset) ───────────

    def _svc_clear_errors(self, req, res):
        self._cancel_lane_recovery('clear_errors')
        if self._hand_jam_hold or self._hand_jam_busy:
            # A held hand jam: the operator's clear (the orchestrator's
            # clear_errors conduit lands here too) is its acknowledgement —
            # the same resume /recover runs, never a bare clear + park.
            return self._svc_recover(req, res)
        # 2026-07-11 clear-errors jolt: WHILE ARMED (mpc_active=1) the guard is actively
        # gating leg output, so a bare clear onto a diverged command re-enables output
        # with u0 off the drifted encoder → the pos_gain × lead velocity kick to the
        # current rail. Route the armed bare /clear_errors through the SAME converge-first
        # sequence as /recover (reseed → verify u0 on the encoder → clear) so no clear can
        # re-trip or jolt — there is no raw armed escape hatch (operator decision).
        # WHEN NOT ARMED (mpc_active=0 — e.g. the benign boot-time SETPOINT_STALE latch: output
        # is not being evaluated, no setpoint is streaming), there is nothing to converge
        # and no jolt is possible, so clear DIRECTLY as before (a reseed would refuse —
        # not streaming — and needlessly block the clear).
        if self._mpc_active:
            res = self._svc_recover(req, res)
            if res.success:
                return res
            # ARMING_CONTRACT defense-in-depth: /recover's converge-first sequence
            # needs a live seeded stream to reseed onto. Armed-with-no-healthy-
            # stream is structurally unreachable under the contract (A1 refuses to
            # arm without one; A3 disarms before the stream legitimately stops),
            # but when reached anyway the old behaviour was a hard dead end:
            # clear reroutes to recover → recover needs a reseed → reseed refused
            # → still latched, forever ("trajectory_node reseed refused",
            # 2026-07-15 21:32). Disarming makes the direct clear safe: at
            # mpc_active=0 the firmware's guard terms are inert and the output
            # gate is off, so the clear can neither re-latch nor jolt — the legs
            # stay position-held by the ODrives. Re-arming afterwards must pass
            # the full A1 pre-check again.
            prior = res.message
            self.get_logger().error(
                f"armed /clear_errors: recover failed ({prior}) — falling back "
                f"to disarm + direct clear (safe: guard terms inert at "
                f"mpc_active=0; re-arm via /set_setpoint_output)")
            self._stop_setpoint_output()
            # The no-jolt property of this fallback depends on the clear landing
            # AFTER the firmware sees the disarm — a clear racing s_mpc_active=1
            # is exactly the 2026-07-11 jolt class. Refuse rather than race.
            if not self._wait_wire_disarmed():
                res.success = False
                res.message = (f'recover failed ({prior}); disarm did not '
                               f'confirm on the wire (T2J bit3 still set) — '
                               f'REFUSING the direct clear (it could jolt). '
                               f'Wire is disarming; retry /clear_errors.')
                return res
            ok, msg, _ = self.teensy_clear_errors()
            if not ok:
                res.success = False
                res.message = (f'recover failed ({prior}); disarmed but the '
                               f'direct CLEAR_ERRORS failed — {msg}')
                return res
            # The same hand-park obligation as /recover (2026-09-23): this
            # fallback is exactly where the 2026-09-22 sitting left the hand
            # at 5.57 rev for the next schedule to walk into a 7.3 rev latch.
            # The wire is already disarmed here, so the park is unopposed.
            pok, pmsg = self._park_hand_disarmed()
            res.success = pok
            res.message = (
                f'recover failed ({prior}); disarmed and cleared directly — '
                f'{msg}; {pmsg}. Wire is DISARMED; re-arm via '
                f'/set_setpoint_output when a stream is live.' if pok else
                f'recover failed ({prior}); disarmed and cleared directly — '
                f'{msg}; but HAND NOT PARKED — {pmsg}; {_HAND_NOT_PARKED_HINT}')
            return res
        ok, msg, _ = self.teensy_clear_errors()
        res.success = ok
        res.message = msg
        return res

    def _reboot_odrives(self):
        """REBOOT_ODRIVES shared ordered hook (mirrors can_node._reboot_odrives_
        steps). Step 1 — the bounded watchdog-suppression latch — is owned elsewhere
        (see logbook/2026-06-30-canbridge-phase6-reboot-latch.md) and out of scope
        here. Step 2 (cold-start clear): after firing the reboot, clear the
        persisted cold-start state on the Platform Teensy (the ODrives lose their
        references on reboot). Returns (ok, message).

        FW 52 (BUG-99 D1, orchestrator 2026-11-25): refused while Armed, BEFORE the
        RPC and before step 2 — the bridge refuses the reboot anyway, and clearing
        is_homed / levelling under a live stream for a reboot that never happened
        would strand the operator in a re-home for nothing."""
        refusal = self._armed_refusal('reboot_odrives')
        if refusal is not None:
            return False, refusal
        # A7: a reboot IDLEs every drive, the Legs included (AXIS_ALL).
        refusal = self._leg_idle_rule_refusal('reboot_odrives', range(p.NUM_LEGS))
        if refusal is not None:
            return False, refusal
        ok, msg, _ = self.teensy_reboot()
        # FW 53 U6b: a reboot the firmware ANSWERED with a refusal (ERR_REJECTED
        # from the Stow gate, ERR_BUS_DOWN, ...) did not happen, so the drives kept
        # their references and nothing is cleared: clearing would strand the
        # operator in a re-home for nothing and, before FW 53, could not occur
        # between the A7 check above and the RPC. With no answer (ERR_TIMEOUT, or
        # no status at all) the reboot may have happened: clear, the SAFE
        # direction. (A reboot that did happen is also caught by the BUG-122
        # watch, INITIALIZING on every drive.)
        token = self._rpc_status_token(msg)
        if not ok and token and token != 'ERR_TIMEOUT':
            return ok, f"{msg}; cold-start state kept (the reboot was refused)"
        # Step 2: clear is_homed/levelling/pose together (parity with can_node) —
        # clearing is the SAFE direction (a re-home), never the reverse.
        cs_ok, cs_msg = self._clear_cold_start_state_on_reboot()
        if not cs_ok:
            self.get_logger().error(
                f"reboot: clearing cold-start state failed: {cs_msg}")
            msg = f"{msg}; WARNING cold-start clear failed: {cs_msg}"
        return ok, msg

    def _log_service_outcome(self, name, res, quiet_success=False):
        """ONE outcome line for an operator-triggered service: INFO on success,
        ERROR with the reason on failure. Logging only — ``res`` is returned
        untouched. Each severity is its own literal call site (Foxy rclpy raises
        if one call site ever logs at two severities)."""
        text = str(res.message)
        if len(text) > 200:
            text = text[:197] + '...'
        if res.success:
            if quiet_success:
                self.get_logger().debug(f'{name}: {text}')
            else:
                self.get_logger().info(f'{name}: {text}')
        else:
            self.get_logger().error(f'{name} FAILED: {text}')
        return res

    def _svc_recover_logged(self, req, res):
        return self._log_service_outcome('recover', self._svc_recover(req, res))

    def _svc_clear_errors_logged(self, req, res):
        # Success is already announced by the guard-cleared edge line, so only a
        # failure gets a line here.
        return self._log_service_outcome(
            'clear_errors', self._svc_clear_errors(req, res), quiet_success=True)

    def _svc_hand_move_to(self, req, res):
        """``/hand_move_to`` (SetFloat: ``data`` = target rev): the bench
        handle on the FW 26 HAND_MOVE_TO move, blocking until the move ends.
        Refused while the wire is armed (a stream owns the hand), while a jam
        is held or a jam recovery is running (its worker owns the hand), or
        for a non-finite target; the firmware repeats the arm/latch refusals
        and bounds the target itself. Nothing here changes the current limit."""
        target = float(req.data)
        if not math.isfinite(target):
            res.success, res.message = False, f'target {req.data!r} is not finite'
            return res
        if self._mpc_active:
            res.success, res.message = False, 'refused: wire is ARMED (a stream owns the hand)'
            return res
        if self._hand_jam_hold or self._hand_jam_busy:
            res.success, res.message = (
                False, 'refused: a hand-jam recovery holds the hand (/recover resumes it)')
            return res
        vel = float(self.get_parameter('hand_jam.bench_vel_rps').value)
        ok, status, msg = self.teensy_hand_move_to(target, vel_rps=vel)
        res.success = bool(ok)
        res.message = f'HAND_MOVE_TO {target:+.3f} rev at {vel:g} rev/s: {status} {msg}'
        return res

    def _svc_fwd_fault_delay(self, req, res):
        """``/fwd_fault_delay`` (SetFloat, BENCH ONLY): stall the stream forwarder ONCE by
        ``data`` ms at its next frame (the forwarder clamps to FAULT_DELAY_MAX_MS and counts a
        refusal). Exists only with ``stream_forwarder_fault_injection`` set; additionally
        refused unless the firmware reports RIG_BENCH, so the robot rig cannot take it."""
        ms = float(req.data)
        if not (math.isfinite(ms) and 0.0 < ms <= 300.0):
            res.success, res.message = False, 'delay %r ms outside (0, 300]' % (req.data,)
            return res
        if not any(int(d.flags) & DIAG_FLAG_RIG_BENCH
                   for a, d in dict(self._latest_diag).items() if int(a) <= _HAND_AXIS):
            res.success = False
            res.message = 'refused: the firmware does not report RIG_BENCH (not the bench rig)'
            return res
        if not self._fwd_send('fault_delay', ms=ms):
            res.success, res.message = False, 'the forwarder control send failed'
            return res
        self.get_logger().warning('FAULT INJECTION: forwarder stall of %.0f ms requested' % ms)
        res.success, res.message = True, 'fault_delay %.0f ms sent' % ms
        return res

    def _svc_hand_move_to_logged(self, req, res):
        return self._log_service_outcome('hand_move_to', self._svc_hand_move_to(req, res))

    def _svc_park_hand_logged(self, req, res):
        # _park_hand logs its own complete / failed / not-needed lines.
        return self._log_service_outcome(
            'park_hand', self._svc_park_hand(req, res), quiet_success=True)

    def _svc_reboot_odrives(self, req, res):
        ok, msg = self._reboot_odrives()
        res.success = ok
        res.message = msg
        return self._log_service_outcome('reboot_odrives', res)

    def _svc_encoder_search(self, req, res):
        # Jetson-side orchestration over SET_AXIS_STATE (the firmware
        # ENCODER_SEARCH RPC remains stubbed). Scope via the encoder_search_axes
        # parameter (default all legs; [0] for the standalone-leg bench rig).
        axes = list(self.get_parameter('encoder_search_axes').value or [])
        # A7: an index search takes each Leg out of Closed-loop and turns it.
        # The orchestrator's HOMING reaches here behind A6 (six Legs Idle).
        refusal = self._leg_idle_rule_refusal('encoder_search', axes)
        if refusal is not None:
            res.success = False
            res.message = refusal
            return res
        ok, msg = self._run_encoder_search(axes)
        if ok:
            # Cold-start state: track the in-session search-done bit so the DERIVED
            # encoder_search_complete = is_homed OR within-session-search-done
            # (can_node parity — see _publish_robot_state). Sticky-True for the run.
            with self._lock:
                self._encoder_search_done_session = True
        res.success = ok
        res.message = msg
        return res

    def _do_home(self):
        """Home the configured axes (legs + hand), persist the is_homed RESULT, and
        (on success) apply the Teensy-side cold-start config — the shared body behind BOTH
        the manual ``/home`` Trigger service AND the orchestrator-facing
        ``home_motors`` action. One definition, so the two entry points can
        never drift. Returns ``(ok, message)``.

        Scope via the ``home_axes`` parameter (default all legs + the hand; ``[0]``
        for the standalone-leg bench rig). The firmware HOME handler runs the
        velocity-limited move-to-hardstop autonomously; ``_run_home`` drives +
        observes it (applying the hand gains before HOME(6)).

        Persisting is_homed = the home RESULT (read-modify-write through the cache so
        levelling/pose are preserved) is the safety crux, EXACT can_node.py:847 parity
        (``_update_teensy_state({'is_homed': success})`` writes ``success``, i.e.
        False on a FAILED home too): a failed re-home of an already-homed robot MUST
        clear is_homed, or a stale is_homed=True would let the orchestrator skip
        homing on an unhomed robot (state_machine.py:238-239). A failed persist
        surfaces a warning but does not change the home result (a missed persist →
        next boot re-homes, the SAFE direction). On success, re-apply the cold-start
        config (gains/limits may have been changed in/since a prior session), scoped
        to the homed axes; a configure failure surfaces but does not undo homing.

        SINGLE-FLIGHT GUARDED HERE (the real enforcement point): the cold-start
        ReentrantCallbackGroup lets the /home Trigger service AND the home_motors
        action reach this concurrently, and two _run_home sequences would interleave
        HOME RPCs + race _write_is_homed. Guarding _do_home itself (not just
        _home_action_goal) covers action-vs-action, action-vs-/home, AND /home-vs-
        /home; a concurrent caller gets (False, "home already in progress").
        """
        with self._home_lock:
            if self._home_in_progress:
                return False, "home already in progress"
            self._home_in_progress = True
            self._home_idle.clear()
        try:
            with self._lock:
                # BUG-122: a reference loss seen before this Homing started is
                # answered by its result; one seen DURING it stays owed.
                ref_loss_seq_at_start = self._ref_loss.seq
            axes = list(self.get_parameter('home_axes').value or [])
            # A7: Homing retracts each Leg to its stop and IDLEs it there, so
            # every other present Leg must already be Idle. The orchestrator's
            # home_motors reaches here behind A6; a manual /home did not.
            # Refused before _write_is_homed: a refusal homes nothing and must
            # not clear the flag either.
            refusal = self._leg_idle_rule_refusal('home', axes, exempt_target=True)
            if refusal is not None:
                return False, refusal
            ok, msg = self._run_home(axes)
            w_ok, w_msg = self._write_is_homed(ok)
            if w_ok:
                with self._lock:
                    self._ref_loss.home_written(ref_loss_seq_at_start)
            if not w_ok:
                self.get_logger().error(
                    f"home: persisting is_homed={int(ok)} failed: {w_msg}")
                msg = f"{msg}; WARNING persist is_homed failed: {w_msg}"
            if ok:
                cfg_ok, cfg_msg = self._run_configure(axes)
                ok = ok and cfg_ok
                msg = f"{msg}; {cfg_msg}"
            return ok, msg
        finally:
            with self._home_lock:
                self._home_in_progress = False
                self._home_idle.set()

    def _svc_home(self, req, res):
        # the manual /home Trigger service shares _do_home() with
        # the orchestrator's home_motors action — one home+persist+configure body.
        ok, msg = self._do_home()
        res.success = ok
        res.message = msg
        return res

    def _svc_configure(self, req, res):
        # apply the Teensy-side cold-start config (gains + vel/curr limits
        # + POSITION/PASSTHROUGH) to the configure_axes. Run after homing (auto via
        # /home) and again before arming / after activate (TRAP_TRAJ → PASSTHROUGH).
        refusal = self._armed_refusal('/configure')
        if refusal is not None:
            res.success = False
            res.message = refusal
            return res
        axes = list(self.get_parameter('configure_axes').value or [])
        ok, msg = self._run_configure(axes)
        res.success = ok
        res.message = msg
        return res

    def _svc_activate(self, req, res):
        # fire the firmware TRAP_TRAJ move to the active pose +
        # observe completion. Scope via activate_axes (default all legs; [0] for
        # the standalone-leg bench rig). Precondition: a prior /configure.
        axes = list(self.get_parameter('activate_axes').value or [])
        ok, msg = self._run_activate(axes)
        res.success = ok
        res.message = msg
        return res

    def _svc_deactivate(self, req, res):
        # fire the firmware TRAP_TRAJ controlled lower to the STOW
        # pose + IDLE on arrival (the Teensy-side analogue of can_node deactivate),
        # then observe completion. Scope via deactivate_axes (default all legs;
        # [0] for the standalone-leg bench rig). Precondition: legs at the active
        # pose (a prior /activate).
        axes = list(self.get_parameter('deactivate_axes').value or [])
        ok, msg = self._run_deactivate(axes)
        res.success = ok
        res.message = msg
        return res

    # ── Hand command surface ──────────────────────────────────────
    # Byte-identical port of can_node's hand state service (can_node.py:782-829).
    # Jetson-side validation matches can_node exactly (reject invalid before a
    # byte hits CAN3); the RPC rides the relay-seam axis-6 allow-table. The
    # trajectory/smooth-move/mastery-latch services (HAND_TRAJ_CMD /
    # HAND_SOURCE_SET conduit) were removed at PROTOCOL_VERSION 7 (2026-09-11,
    # skill-stack R1) — the hand is now the 7th lane of the streamed Setpoint,
    # with no RPC in the loop and no latch to switch.

    def _svc_set_hand_state(self, req, res):
        # Set the hand ODrive axis state (IDLE / CLOSED_LOOP) directly on axis 6.
        # Reject an UNKNOWN state string Jetson-side: can_node passed the string to
        # encode_set_state (which KeyErrors on a bad key → caught as failure); we do
        # the same map + reject explicitly. SET_AXIS_STATE on axis 6 rides the
        # relay-seam allow-table.
        try:
            state = str(req.data)
            if state not in proto.ODRIVE_STATES:
                res.success = False
                res.message = f"Unknown hand state '{state}'"
                return self._log_service_outcome('set_hand_state', res, quiet_success=True)
            refusal = None if state == 'IDLE' else self._armed_refusal(f"set_hand_state {state}")
            if refusal is not None:   # FW 52 (BUG-99 D1): IDLE (a stop) is always allowed
                res.success = False
                res.message = refusal
                return self._log_service_outcome('set_hand_state', res, quiet_success=True)
            ok, m, _ = self.teensy_set_axis_state(_HAND_AXIS, proto.ODRIVE_STATES[state])
            res.success = ok
            res.message = f"Hand state set to {state}" if ok else m
        except Exception as e:  # noqa: BLE001
            res.success = False
            res.message = str(e)
        return self._log_service_outcome('set_hand_state', res, quiet_success=True)

    def _on_set_parameters(self, params):
        """ROS2 param-set validation hook.

        Only ``hand_torque_ff_gain`` is validated here (finite,
        ``0 <= K <= HAND_FF_GAIN_MAX``) — every other declared parameter on
        this node has no such contract and passes through unchanged. On a
        valid set this also pushes K straight into the ``SetpointPump`` (live
        update, takes effect on the next built frame — same "changes apply
        live" contract as ``enable_setpoint_output``'s poll-on-use pattern
        elsewhere in this node, just via the callback instead of a bare
        ``get_parameter`` read, since this one needs to REFUSE an invalid
        value rather than silently apply it). An out-of-range/non-finite
        request is REFUSED (``successful=False``) — the prior value is kept —
        rather than silently clamped, so a bad operator/launch-file value
        surfaces immediately instead of applying a different number than
        requested.
        """
        for param in params:
            if param.name == 'imu_read_gap_10us':
                ok_gap, why = _imu_read_gap_check(param.value)
                if not ok_gap:
                    self.get_logger().error('REFUSED imu_read_gap_10us=%r: %s; prior value kept' % (param.value, why))
                    return SetParametersResult(successful=False, reason='imu_read_gap_10us ' + why)
                imu = getattr(self, '_imu', None)
                if imu is not None:
                    imu.cfg.gap_10us = int(param.value)   # read per READ by the worker (an int store: atomic)
                self.get_logger().info(
                    'imu_read_gap_10us = %d (%.0f frames/s asked): from the next READ; while Armed the bridge '
                    'clamps to %d' % (int(param.value), 1e5 / int(param.value), _IMU_ARMED_MIN_GAP_10US))
                continue
            if param.name != 'hand_torque_ff_gain':
                continue
            try:
                k = float(param.value)
            except (TypeError, ValueError):
                return SetParametersResult(
                    successful=False,
                    reason=f'hand_torque_ff_gain must be a number, got {param.value!r}')
            if not (math.isfinite(k) and 0.0 <= k <= HAND_FF_GAIN_MAX):
                self.get_logger().error(
                    f'REFUSED hand_torque_ff_gain={k}: must be finite and in '
                    f'[0, {HAND_FF_GAIN_MAX}] — param NOT applied, prior value kept')
                return SetParametersResult(
                    successful=False,
                    reason=f'hand_torque_ff_gain must be finite and in [0, {HAND_FF_GAIN_MAX}]')
            self._sp_pump.set_hand_ff_gain(k)  # re-validated inside (belt-and-suspenders)
        return SetParametersResult(successful=True)

    def _svc_set_hand_gains(self, req, res):
        # Set hand PID gains (SetHandGains: pos_gain, vel_gain, vel_integrator_gain)
        # + remember them (the cold-start hand config/home path reapplies them).
        # Mirrors can_node._svc_set_hand_gains (SET_POS_GAIN then SET_VEL_GAINS on
        # axis 6, both riding the relay-seam allow-table), with ONE intentional
        # hardening: the remembered self._hand_gains is updated only on a successful
        # write (can_node cached unconditionally). This never caches gains that
        # failed to reach the ODrive — otherwise _apply_hand_gains would later
        # re-send stale values as if applied.
        try:
            pos_gain = float(req.pos_gain)
            vel_gain = float(req.vel_gain)
            vel_int_gain = float(req.vel_integrator_gain)
            # FW 52 (BUG-99 D1): refuse BOTH writes while Armed. The bridge refuses
            # SET_VEL_GAINS while Armed (and allows the Hand SET_POS_GAIN), so sending
            # them would leave a half-applied gain pair on the Hand.
            refusal = self._armed_refusal('set_hand_gains')
            if refusal is not None:
                res.success = False
                res.message = refusal
                return self._log_service_outcome('set_hand_gains', res, quiet_success=True)
            ok1, m1, _ = self.teensy_set_pos_gain(_HAND_AXIS, pos_gain)
            ok2, m2, _ = self.teensy_set_vel_gains(_HAND_AXIS, vel_gain, vel_int_gain)
            if ok1 and ok2:
                self._hand_gains = {'pos_gain': pos_gain, 'vel_gain': vel_gain,
                                    'vel_int_gain': vel_int_gain}
                res.success = True
                res.message = (f"Hand gains set: pos={pos_gain}, vel={vel_gain}, "
                               f"vel_int={vel_int_gain}")
            else:
                res.success = False
                res.message = "; ".join(m for ok, m in ((ok1, m1), (ok2, m2)) if not ok)
        except Exception as e:  # noqa: BLE001
            res.success = False
            res.message = str(e)
        return self._log_service_outcome('set_hand_gains', res, quiet_success=True)

    def _svc_odrive_command(self, req, res):
        cmd = req.command
        if cmd == 'clear_errors':
            # ONE canonical clear path (review 2026-07-15): route through
            # _svc_clear_errors unconditionally, so this conduit — the path the
            # ORCHESTRATOR's 'clear_errors' actually takes — shares the armed
            # converge-first reroute AND the recover-failed disarm+direct-clear
            # fallback. Before this, the fallback existed only on the Trigger
            # service, and the production command path could dead-end forever in
            # the armed-no-stream state (reseed refused → still latched → repeat).
            # res is duck-type compatible (success/message).
            return self._svc_clear_errors(req, res)
        elif cmd == 'reboot_odrives':
            # Route through the shared hook so this path ALSO clears the cold-start
            # state (cold-start clear) — the orchestrator reboots via odrive_command.
            ok, msg = self._reboot_odrives()
        else:
            ok, msg = False, f'Unknown command: {cmd}'
        res.success = ok
        res.message = msg
        return res

    # ═══════════════════════════════════════════════════════════
    # Orchestrator-facing cold-start conduit
    # ═══════════════════════════════════════════════════════════
    # Thin wrappers exposing the exact (name, type) interfaces the LOCKED
    # orchestrator drives cold-start through, delegating to the bridge's existing
    # verbs. Zero edits to orchestrator_node / state_machine.

    def _home_action_goal(self, goal_request):
        """Fast-reject a concurrent home_motors goal for a clean action REJECT. The
        AUTHORITATIVE single-flight guard lives in _do_home() (so it also covers the
        /home Trigger path); this is only the action-side optimization so a redundant
        goal is rejected up front rather than accepted-then-aborted. PEEK ONLY — it
        does not claim the guard (that happens in _do_home), so a goal that slips past
        this peek is still safely rejected by _do_home. Mirrors bb/throw's guard."""
        with self._home_lock:
            if self._home_in_progress:
                self.get_logger().warn(
                    'home_motors: rejecting goal — a home is already in progress')
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _home_action_execute(self, goal_handle):
        """home_motors action: the orchestrator's HomingHandler drives this
        (ActionClient(HomeMotors, 'home_motors'), orchestrator_node.py:61). Wraps the
        shared _do_home() (single-flight guarded; home legs + hand → persist is_homed →
        configure) and returns HomeMotors.Result(success) — byte-parity with
        can_node._action_home (can_node.py:843-861: home → persist → succeed/abort →
        Result(success)). The firmware HOME-axis-6 support + hand gains landed with
        the hand conduit, so this homes the hand too (parity with _home_robot_steps). A
        concurrent home (guard held) returns (False, …) → the goal aborts."""
        result = HomeMotors.Result()
        try:
            ok, msg = self._do_home()
            result.success = ok
            if ok:
                self.get_logger().debug(f"home_motors: {msg}")
                goal_handle.succeed()
            else:
                self.get_logger().error(f"home_motors FAILED: {msg}")
                goal_handle.abort()
            return result
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"home_motors error: {e}")
            result.success = False
            goal_handle.abort()
            return result

    def _svc_activate_or_deactivate(self, req, res):
        """activate_or_deactivate: the orchestrator's ActiveHandler / LevellingHandler
        drive this (ActivateOrDeactivate client, orchestrator_node.py:51-52; command=
        'activate'|'deactivate'). Dispatches to _run_activate / _run_deactivate on the
        configured axes — the analogue of can_node._svc_activate_or_deactivate
        (can_node.py:765-780).

        ACTIVATE folds a _run_configure AFTER the move (parity requirement per the
        can_node<->Teensy parity audit): _run_activate ends the legs in TRAP_TRAJ
        holding the active pose;
        _run_configure switches them to POSITION/PASSTHROUGH so the 40 Hz setpoint
        stream is the sole setpoint source (can_node ended PASSTHROUGH; the bridge's
        _run_activate alone ends TRAP_TRAJ). That stream is trajectory_node's — it
        was run_mpc.py's until the MPC chain was removed 2026-09-01, tag mpc-final.
        Order is activate-then-configure —
        configure is safe post-move (legs CLOSED_LOOP holding pose, motion-free; see
        _run_configure). A configure failure fails the result (legs at pose but not
        interp-ready is a real failure for the setpoint stream), mirroring _svc_home's fold. The
        configure scopes to activate_axes (the legs that moved; the hand is not part of
        ACTIVATE — it is rejected on axis 6)."""
        cmd = str(req.command)
        # BUG-130 (C-LEVEL-1.A): the operator's activate carries the six Levelled
        # Active pose Leg targets (ACTIVATE_TO); empty is the constant ACTIVATE
        # (level's own level_activate). _run_activate refuses them by name, with
        # no RPC, unless all six Legs are configured and every target is in band.
        leg_targets = [float(t) for t in (getattr(req, 'leg_targets_rev', None) or ())]
        if cmd == 'activate':
            axes = list(self.get_parameter('activate_axes').value or [])
            ok, msg = self._run_activate(
                axes, leg_targets_rev=(leg_targets if leg_targets else None))
            if ok:
                cfg_ok, cfg_msg = self._run_configure(axes)
                ok = ok and cfg_ok
                msg = f"{msg}; {cfg_msg}"
            res.success = ok
            res.message = f"Platform activated. {msg}" if ok else msg
        elif cmd == 'deactivate' and leg_targets:
            res.success = False
            res.message = ("deactivate refused: it takes no leg_targets_rev "
                           f"({len(leg_targets)} sent) -- a caller bug")
        elif cmd == 'deactivate':
            axes = list(self.get_parameter('deactivate_axes').value or [])
            ok, msg = self._run_deactivate(axes)
            res.success = ok
            res.message = f"Platform deactivated. {msg}" if ok else msg
        else:
            res.success = False
            res.message = f"Invalid command: {cmd}"
        return res

    # Tilt-read retry (orchestrator conduit): bounded retries on a failed/out-of-range relay read,
    # porting can_node's tilt robustness (can_node._tilt_reading_steps: resend on
    # timeout, retry on out-of-range, NaN after exhaustion — per the can_node<->Teensy parity audit).
    _TILT_READ_ATTEMPTS = 3
    # FW 11 "not ready" reply: ask again no sooner than this, at most this many tries in all (3 s of waiting).
    _TILT_NOT_READY_RETRY_S = 1.0
    _TILT_NOT_READY_ATTEMPTS = 4

    def _svc_get_platform_tilt(self, req, res):
        """get_platform_tilt: the orchestrator's LevellingHandler drives this
        (GetTiltReadingService client, orchestrator_node.py:57-58; the level_get_tilt
        phase). Reads the Platform-Teensy inclinometer via the relay TILT_READ (relay-seam
        relay_read_tilt) with bounded retry + a validity bound, and returns the
        NaN-on-failure shape the orchestrator already consumes (orchestrator_node.py:
        194-206: NaN in tilt_xy → operation_result=False → LevellingHandler → FAULT).
        Byte-parity with can_node._svc_get_tilt (can_node.py:749-763) + the
        _tilt_reading_steps validity bound (|tilt| ≤ JB_OP_MAX_VALID_TILT_RAD; see the can_node<->Teensy parity audit)."""
        try:
            tx = ty = None
            attempts = 0
            not_ready = 0
            while attempts < self._TILT_READ_ATTEMPTS:
                ok, msg, tilt, reason = self.relay_read_tilt_ex()
                if ok and tilt is not None:
                    attempts += 1
                    cand_x, cand_y = float(tilt[0]), float(tilt[1])
                    if (abs(cand_x) <= hw.JB_OP_MAX_VALID_TILT_RAD
                            and abs(cand_y) <= hw.JB_OP_MAX_VALID_TILT_RAD):
                        tx, ty = cand_x, cand_y
                        break
                    self.get_logger().warning(
                        f"tilt read out of range ([{cand_x:.3f}, {cand_y:.3f}] rad) "
                        "— retrying")
                elif reason == 'not_ready':
                    # FW 11: the inclinometer has no reading yet. Not a failed read: wait and ask again,
                    # at least _TILT_NOT_READY_RETRY_S apart, a bounded number of times.
                    not_ready += 1
                    if not_ready >= self._TILT_NOT_READY_ATTEMPTS:
                        self.get_logger().warning(
                            f"tilt read: Platform still not ready after {not_ready} tries — giving up")
                        break
                    self.get_logger().info(
                        f"tilt read: Platform reports not ready (try {not_ready}/"
                        f"{self._TILT_NOT_READY_ATTEMPTS}) — retrying in {self._TILT_NOT_READY_RETRY_S:.1f} s")
                    time.sleep(self._TILT_NOT_READY_RETRY_S)
                else:
                    attempts += 1
                    if reason == 'read_failed':
                        self.get_logger().warning("tilt read: Platform reports the inclinometer read failed — retrying")
                    elif reason == 'legacy_failure':
                        self.get_logger().warning("tilt read: (pi, pi) failure reply (Platform FW <= 10) — retrying")
                    else:
                        self.get_logger().warning(f"tilt read failed: {msg} — retrying")
            if tx is None:
                # Signal failure with NaN so the orchestrator doesn't mistake it for
                # real data (can_node._svc_get_tilt parity).
                res.tilt_xy = [float('nan'), float('nan')]
                res.tilt_quat = Quaternion(w=float('nan'))
                self.get_logger().error("get_platform_tilt: read failed (NaN returned)")
            else:
                res.tilt_xy = [tx, ty]
                res.tilt_quat = _tilt_to_quat(tx, ty)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"get_platform_tilt error: {e}")
            res.tilt_xy = [float('nan'), float('nan')]
            res.tilt_quat = Quaternion(w=float('nan'))
        return res

    def _sub_set_level_state(self, msg):
        """set_level_state: the orchestrator's LevellingHandler publishes
        [levelling_complete_flag, tiltX, tiltY] on the level_persist_state phase
        (orchestrator_node.py:76-77, 323-330). Persist it to the Platform Teensy via
        _write_level_state (relay STATE_WRITE, read-modify-write preserving is_homed).
        Byte-parity with can_node._sub_set_level_state (can_node.py:1052-1064)."""
        try:
            data = list(msg.data)
            if len(data) < 3:
                self.get_logger().warning(
                    f"set_level_state: expected [flag, tiltX, tiltY], got {data}")
                return
            levelling_complete = bool(data[0])
            tilt_x, tilt_y = float(data[1]), float(data[2])
            ok, wmsg = self._write_level_state(levelling_complete, tilt_x, tilt_y)
            if ok:
                self.get_logger().debug(
                    f"Level state persisted: complete={levelling_complete}, "
                    f"offset=[{tilt_x:.4f}, {tilt_y:.4f}] rad")
            else:
                self.get_logger().error(f"set_level_state persist failed: {wmsg}")
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"set_level_state error: {e}")

    # ═══════════════════════════════════════════════════════════
    # Ball Butler (cutover — replaces can_node bb/*)
    # ═══════════════════════════════════════════════════════════

    def _publish_bb_heartbeat(self):
        """Publish bb/heartbeat (10 Hz) from the BB fields on HeartbeatT2J.

        Mirror of can_node._publish_bb_heartbeat: same ROS message, same field
        semantics. ``connected`` is the firmware's bb_present() predicate
        (heartbeat_seen && !heartbeat_stale), so a stale BB shows connected=
        False without the bridge needing its own staleness clock.

        Suppressed until the first HeartbeatT2J arrives so the topic never
        carries a misleading all-zero / state=BOOT snapshot before the link
        is up (mirroring _publish_robot_state's "no phantom snapshot" rule).
        """
        try:
            with self._lock:
                hb = self._latest_heartbeat
            if hb is None:
                return
            seen   = bool(hb.bb_flags & _T2J_BB_FLAG_HEARTBEAT_SEEN)
            stale  = bool(hb.bb_flags & _T2J_BB_FLAG_HEARTBEAT_STALE)
            msg = BallButlerHeartbeat()
            msg.connected    = bool(seen and not stale)
            msg.ball_in_hand = bool(hb.bb_flags & _T2J_BB_FLAG_BALL_IN_HAND)
            msg.state        = int(hb.bb_state)
            msg.state_data   = int(hb.bb_state_data)
            msg.yaw_deg      = float(hb.bb_yaw_deg)
            msg.pitch_deg    = float(hb.bb_pitch_deg)
            msg.hand_pos_mm  = float(hb.bb_hand_mm)
            self.bb_heartbeat_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"BB heartbeat publish error: {e}",
                                    throttle_duration_sec=5.0)

    def _bb_present(self) -> bool:
        """Local view of the firmware's bb_present() — used by bb/calibrate's
        skip-if-absent semantics. False before the first HeartbeatT2J or
        whenever BB has gone stale."""
        with self._lock:
            hb = self._latest_heartbeat
        if hb is None:
            return False
        return (bool(hb.bb_flags & _T2J_BB_FLAG_HEARTBEAT_SEEN)
                and not bool(hb.bb_flags & _T2J_BB_FLAG_HEARTBEAT_STALE))

    def _on_mocap_status(self, msg):
        """Cache mocap_node's `mocap/status` KeyValues (F4/Q2).

        Snapshot only — decode the KeyValues into a plain dict and stamp the
        arrival with `time.monotonic()`. No decision is taken here; the gate
        reads this cache when the service is actually called, which is what
        makes staleness (rather than "the last thing we heard") the test.
        """
        try:
            kv = mocap_st.decode_status(msg.values)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"mocap/status decode error: {e}",
                                    throttle_duration_sec=5.0)
            return
        with self._lock:
            self._mocap_status_kv = kv
            self._mocap_status_mono = time.monotonic()

    def _qtm_ready(self) -> tuple[bool, str, str]:
        """Is QTM in a state where a BB calibration sweep can produce data?

        Returns ``(ready, code, detail)``; the predicate and both thresholds
        are `jugglebot.mocap_status.evaluate`, shared with orchestrator_node so
        the two gates cannot drift apart. Fails CLOSED — no status, an
        undecodable status, or a status that says QTM is dark all refuse.
        """
        with self._lock:
            kv = self._mocap_status_kv
            stamp = self._mocap_status_mono
        age_s = time.monotonic() - stamp
        return mocap_st.evaluate(kv, age_s)

    # ═══════════════════════════════════════════════════════════
    # Catching cone (cone uplink — mirrors can_node's
    # _handle_catch_event / _publish_cone_heartbeat field-by-field)
    # ═══════════════════════════════════════════════════════════

    def _drain_cone_catch_events(self):
        """Publish every queued catch event on cone/catch_event (100 Hz drain).

        Timestamp semantics mirror can_node._handle_catch_event: when the cone
        is time-synced, the frame's low-32 µs timestamp (latched in the cone's
        piezo ISR) is reconstructed into a full wall-clock instant against the
        host's clock at UDP arrival; when NOT synced the cone's counter is
        local-only and not comparable to wall time — fall back to host time so
        header.stamp / catch_time are at least a valid recent instant.
        Consumers must still check time_synced before treating catch_time as
        impact-truth.
        """
        with self._lock:
            if not self._cone_catch_queue:
                return
            queued = self._cone_catch_queue
            self._cone_catch_queue = []
        for evt, arrival_us in queued:
            try:
                msg = CatchEvent()
                msg.header.frame_id = 'catching_cone'
                if evt.time_synced:
                    catch_us = catching_cone.reconstruct_catch_time_us(
                        evt.catch_time_us_low32, arrival_us)
                    # Defensive: a host-clock jump (NTP step, manual `date`)
                    # between the last time-sync and this decode can place the
                    # reconstructed high bits in the wrong wrap window. Catches
                    # are necessarily within ms of UDP arrival; flag anything
                    # beyond ~1 s as a likely artefact.
                    delta_us = abs(catch_us - arrival_us)
                    if delta_us > 1_000_000:
                        self.get_logger().warning(
                            f"Catch seq {evt.sequence}: reconstructed time "
                            f"{delta_us / 1e6:.2f} s from host now — possible "
                            "host clock jump or stale time-sync.",
                            throttle_duration_sec=5.0)
                    stamp = rclpy.time.Time(nanoseconds=catch_us * 1000).to_msg()
                    msg.header.stamp = stamp
                    msg.catch_time = stamp
                else:
                    host_stamp = self.get_clock().now().to_msg()
                    msg.header.stamp = host_stamp
                    msg.catch_time = host_stamp
                msg.sequence = evt.sequence
                msg.time_synced = evt.time_synced
                msg.retrigger_suppressed = evt.retrigger_suppressed
                self.catch_event_pub.publish(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"Catch event publish error: {e}")

    def _publish_cone_heartbeat(self):
        """Publish cone/heartbeat (10 Hz) from the latest relayed CONE_HEARTBEAT.

        Mirror of can_node._publish_cone_heartbeat: ``connected`` requires a
        cone heartbeat within CC_HEARTBEAT_TIMEOUT_MS, measured on the host
        monotonic clock from UDP arrival. Publishes connected=False defaults
        before the first heartbeat (matching can_node, whose consumers rely on
        the topic being alive to display "cone disconnected").
        """
        try:
            with self._lock:
                hb = self._latest_cone_hb
                received = self._cone_hb_received
                last_mono = self._cone_last_hb_mono
            connected = (received
                         and (time.monotonic() - last_mono) < self._cone_hb_timeout_s)
            msg = CatchingConeHeartbeat()
            msg.connected = connected
            msg.state = int(hb.state)
            msg.state_data = hb.state_data
            msg.sync_rms_us = hb.sync_rms_us
            msg.last_catch_seq = hb.last_catch_seq
            msg.ms_since_last_catch = hb.ms_since_last_catch
            msg.time_synced = hb.time_synced
            msg.have_any_catch = hb.have_any_catch
            self.cone_heartbeat_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"Cone heartbeat publish error: {e}")

    # ═══════════════════════════════════════════════════════════
    # Wave camera adapter (cone-role bus, ADR-0014)
    # ═══════════════════════════════════════════════════════════

    #: Service wait for the REC_EVENT echoing its cmd_seq: the 500 ms GPI2
    #: minimum-low stretch + one 33 ms tick + the 150 ms clip-line window + a
    #: margin for the relay path. Kept under the adapter's 3 s intent timeout.
    _WAVE_ACK_TIMEOUT_S = 2.5
    #: The streamed intent's RPC budget: one shot, the next tick supersedes.
    _WAVE_INTENT_RPC_TIMEOUT_S = 0.2
    #: camera/clear_faults waits for this many heartbeats after its frame (10 Hz):
    #: the first may have left the adapter before the clear was processed.
    _WAVE_CLEAR_CONFIRM_HEARTBEATS = 2
    _WAVE_CLEAR_CONFIRM_TIMEOUT_S = 1.0

    def _wave_connected(self) -> bool:
        """Host-monotonic heartbeat freshness (caller must NOT hold _wave_cv)."""
        with self._wave_cv:
            return (self._wave_hb_received
                    and (time.monotonic() - self._wave_last_hb_mono) < self._wave_hb_timeout_s)

    def _wave_send_intent(self, *, timeout, retries, flags=0):
        """Send the current (desired, cmd_seq, session_id) as one WAVE_CMD RPC.

        ``flags`` rides this one frame only: the 5 Hz stream always sends 0, so
        CLEAR_FAULTS is a one-shot and can never keep wiping faults mid-take."""
        with self._wave_cv:
            args = rpc_args.encode_wave_cmd(self._wave_desired, self._wave_cmd_seq,
                                            flags, self._wave_session_id)
        return self._call_rpc(RpcMethod.WAVE_CMD, args, timeout=timeout, retries=retries)

    def _wave_intent_tick(self):
        """5 Hz intent stream: re-send the current WAVE_CMD while the adapter
        heartbeat is fresh, desired=0 included (a lost stop is repaired within
        one period, and the adapter auto-stops after 3 s of silence). Silent
        while disconnected: the bridge would refuse with ERR_BUS_DOWN anyway."""
        try:
            if not self._wave_connected():
                return
            ok, m, _ = self._wave_send_intent(
                timeout=self._WAVE_INTENT_RPC_TIMEOUT_S, retries=0)
            if not ok:
                self.get_logger().warning(f'camera intent WAVE_CMD failed: {m}',
                                          throttle_duration_sec=5.0)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'camera intent tick error: {e}',
                                    throttle_duration_sec=5.0)

    # ── Record each Attempt (camera_auto_record; wave_camera_can_adapter.md s8.1) ──
    # The policy is node-side so it holds with the GUI closed and for every goal
    # source. skill_node only PUBLISHES skills/attempt (motion_start / juggle_end /
    # juggle_refused moved=1) and never waits on this node, so no camera reply can
    # delay motion; here the subscriber only feeds the policy and queues its
    # decisions, and one worker thread runs them (record_start blocks up to
    # _WAVE_ACK_TIMEOUT_S) and ticks the 2 s tail.

    #: The worker's queue wait, i.e. the tail's stop granularity.
    _CAM_AUTO_TICK_S = 0.05

    def _setup_camera_auto_record(self):
        # Default OFF at every node start (not persisted); the GUI checkbox shows
        # what camera/auto_record reports, so a reload shows the truth.
        self.declare_parameter('camera_auto_record_attempts', False)
        self.declare_parameter('camera_auto_record_tail_s', camera_auto_record.TAIL_S)
        tail = float(self.get_parameter('camera_auto_record_tail_s').value)
        self._cam_auto_lock = threading.Lock()
        self._cam_auto = camera_auto_record.AutoRecordPolicy(
            enabled=bool(self.get_parameter('camera_auto_record_attempts').value),
            tail_s=min(max(tail, 0.0), 30.0))
        self.cam_auto_status_pub = self.create_publisher(
            DiagnosticStatus, 'camera/auto_record', 10)
        self.create_subscription(DiagnosticStatus, 'skills/attempt', self._cam_auto_on_attempt,
                                 10, callback_group=self._wave_cbgroup)
        self.create_service(SetBool, 'camera/auto_record_attempts', self._svc_cam_auto_set,
                            callback_group=self._wave_cbgroup)
        # camera/auto_record's 1 Hz publish rides the worker loop, not an executor
        # timer, so the bridge's timer set (FEAT-72 bridge_merge_timers) is unchanged.
        self._cam_auto_last_status = 0.0
        self._cam_auto_queue = queue.Queue()
        # Arrival index of the last WAVE_REC_EVENT fed to the policy; set to the
        # current index just before an auto START, so only events after it count.
        self._cam_auto_evt_mark = 0
        self._cam_auto_stop = threading.Event()
        self._cam_auto_thread = threading.Thread(
            target=self._cam_auto_worker, name='camera_auto_record', daemon=True)
        self._cam_auto_thread.start()

    def _cam_auto_view(self):
        """The policy's CameraView from the latest heartbeat (STARTING counts as recording)."""
        connected = self._wave_connected()
        with self._wave_cv:
            hb = self._wave_hb
        return camera_auto_record.CameraView(
            connected=connected, camera_on=hb.camera_on, console_owns=hb.console_owns,
            fault_state=hb.state == wave_camera.WaveState.FAULT,
            recording=hb.state in (wave_camera.WaveState.RECORDING,
                                   wave_camera.WaveState.STARTING),
            recording_live=hb.state == wave_camera.WaveState.RECORDING,
            cmd_seq_echo=int(hb.cmd_seq_echo))

    def _cam_auto_observe(self):
        """Feed the policy every REC_EVENT since the mark, then the heartbeat:
        ownership drops (silently) the moment the adapter stops reporting
        auto's take (camera_auto_record case (b))."""
        with self._wave_cv:
            fresh = [(i, e) for i, e in self._wave_recent_events if i > self._cam_auto_evt_mark]
            self._cam_auto_evt_mark = max([self._cam_auto_evt_mark] + [i for i, _ in fresh])
        view = self._cam_auto_view()
        for _, evt in fresh:
            with self._cam_auto_lock:
                result = self._cam_auto.on_rec_event(evt.kind_name, evt.cmd_seq_echo,
                                                     evt.recording_seq)
            self._cam_auto_apply(result)
        with self._cam_auto_lock:
            result = self._cam_auto.observe(view)
        self._cam_auto_apply(result)

    def _cam_auto_apply(self, result, publish=True):
        """Log a policy result and queue its decisions for the worker."""
        decisions, logs = result
        for level, text in logs:
            if level == 'warn':
                self.get_logger().warning(text)
            else:
                self.get_logger().info(text)
        for d in decisions:
            self._cam_auto_queue.put(d)
        if publish and (decisions or logs):
            self._publish_cam_auto_status()

    def _cam_auto_on_attempt(self, msg):
        """skills/attempt subscriber: feed the policy, never raise."""
        try:
            fields = {kv.key: kv.value for kv in (msg.values or [])}
            view = self._cam_auto_view()
            with self._cam_auto_lock:
                result = self._cam_auto.on_attempt_event(
                    str(msg.name), fields, time.monotonic(), view)
            self._cam_auto_apply(result)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'camera auto-record: attempt event swallowed: {e}')

    def _cam_auto_run(self, decision):
        """Run one Decision: the same path as the REC/STOP services."""
        res = SimpleNamespace(success=False, message='')
        if decision.kind == camera_auto_record.START:
            with self._wave_cv:
                self._cam_auto_evt_mark = self._wave_event_index
            acks = []
            self._wave_record(True, res, ack_out=acks)
            ack = acks[-1] if acks else None
            clip_missing = ack is not None and wave_camera.is_clip_missing_start(ack)
            with self._cam_auto_lock:
                result = self._cam_auto.on_start_result(
                    bool(res.success), str(res.message), clip_missing,
                    cmd_seq=ack.cmd_seq_echo if ack is not None else None,
                    rec_seq=(ack.recording_seq if ack is not None
                             and ack.kind == wave_camera.WaveEventKind.START else None))
            self._cam_auto_apply(result)
        else:
            # Re-check ownership against the latest events and heartbeat right
            # before stopping: on the EDGE-only adapter a stop is a toggle
            # pulse, so a stop for a take that already ended would restart it.
            self._cam_auto_observe()
            with self._cam_auto_lock:
                send, logs = self._cam_auto.begin_stop()
            self._cam_auto_apply(([], logs))
            if not send:
                return
            self._wave_record(False, res)
            if not res.success:
                self.get_logger().warning(
                    f'camera auto-record: STOP for {decision.label} failed: {res.message}')

    def _cam_auto_step(self, timeout_s):
        """One worker iteration: run a queued decision (if any), then tick."""
        try:
            decision = self._cam_auto_queue.get(timeout=timeout_s)
        except queue.Empty:
            decision = None
        try:
            if decision is not None:
                self._cam_auto_run(decision)
            self._cam_auto_observe()
            now = time.monotonic()
            with self._cam_auto_lock:
                result = self._cam_auto.tick(now)
            self._cam_auto_apply(result)
            if now - self._cam_auto_last_status >= 1.0:
                self._publish_cam_auto_status()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'camera auto-record worker error: {e}',
                                    throttle_duration_sec=5.0)
        finally:
            if decision is not None:
                self._cam_auto_queue.task_done()

    def _cam_auto_worker(self):
        while not self._cam_auto_stop.is_set():
            self._cam_auto_step(self._CAM_AUTO_TICK_S)

    def _svc_cam_auto_set(self, req, res):
        """camera/auto_record_attempts (SetBool): the 'Record each Attempt' toggle.
        OFF never cuts a take already running; ON clears the CLIP_MISSING warning."""
        with self._cam_auto_lock:
            result = self._cam_auto.set_enabled(bool(req.data))
        self._cam_auto_apply(result)
        res.success = True
        res.message = 'record each Attempt: %s' % ('ON' if req.data else 'OFF')
        return res

    def _publish_cam_auto_status(self):
        """camera/auto_record (1 Hz and on change): values enabled/state/attempt/
        tail_s/warning; WARN with the warning as message while one is latched."""
        try:
            with self._cam_auto_lock:
                snap = self._cam_auto.snapshot()
            msg = DiagnosticStatus()
            msg.name = 'camera_auto_record'
            msg.hardware_id = 'wave_camera'
            msg.level = DiagnosticStatus.WARN if snap['warning'] else DiagnosticStatus.OK
            msg.message = snap['warning'] or ('ON' if snap['enabled'] == '1' else 'OFF')
            msg.values = [KeyValue(key=k, value=str(v)) for k, v in snap.items()]
            self.cam_auto_status_pub.publish(msg)
            self._cam_auto_last_status = time.monotonic()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'camera auto-record status publish error: {e}',
                                    throttle_duration_sec=5.0)

    def _cam_auto_manual(self, record):
        try:
            with self._cam_auto_lock:
                result = self._cam_auto.on_manual(bool(record))
            self._cam_auto_apply(result)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f'camera auto-record: manual hook swallowed: {e}')

    def _svc_wave_record_start(self, req, res):
        """camera/record_start — set desired=1, bump cmd_seq, send one WAVE_CMD
        now and wait for the REC_EVENT echoing that seq. Success on START
        (reason NONE; CLIP_MISSING succeeds with a WARNING in the message) or on
        REFUSED/NO_CHANGE (already recording). On any failure or timeout desired
        goes back to 0, so the robot is never recording without a confirmation.
        A manual REC releases any auto take (camera_auto_record) to the operator."""
        self._cam_auto_manual(True)
        return self._log_service_outcome(
            'camera/record_start', self._wave_record(True, res))

    def _svc_wave_record_stop(self, req, res):
        """camera/record_stop — set desired=0, bump cmd_seq, send one WAVE_CMD
        now and wait for the matching REC_EVENT. Success on STOP or on
        REFUSED/NO_CHANGE (already stopped). desired stays 0 either way.
        A manual STOP wins over an auto take: the Attempt is not restarted."""
        self._cam_auto_manual(False)
        return self._log_service_outcome(
            'camera/record_stop', self._wave_record(False, res))

    def _svc_wave_clear_faults(self, req, res):
        """camera/clear_faults — clear the adapter's latched fault byte. Sends the
        CURRENT (desired, cmd_seq) with CLEAR_FAULTS: an unchanged seq is a
        keepalive to the adapter's state machine, so this never starts or stops
        a recording (a bumped seq with desired=1 would start one from IDLE).
        Success when a fresh heartbeat reads faults 0."""
        return self._log_service_outcome(
            'camera/clear_faults', self._wave_clear_faults(res))

    def _wave_clear_faults(self, res):
        if not self._wave_connected():
            res.success = False
            res.message = ('camera adapter not connected (no WAVE_HEARTBEAT within '
                           f'{proto.WAVE_HEARTBEAT_TIMEOUT_MS} ms)')
            return res
        with self._wave_cv:
            before = self._wave_hb.faults
        ok, m, _ = self._wave_send_intent(
            timeout=self._WAVE_INTENT_RPC_TIMEOUT_S, retries=2,
            flags=wave_camera.CMD_FLAG_CLEAR_FAULTS)
        if not ok:
            res.success = False
            res.message = f'WAVE_CMD failed: {m} (ERR_UNKNOWN_METHOD = bridge FW <= 32)'
            return res
        # Count from AFTER the send returns: heartbeats that arrived while a
        # slow or retried RPC was in flight predate the clear at the adapter.
        with self._wave_cv:
            want = self._wave_hb_count + self._WAVE_CLEAR_CONFIRM_HEARTBEATS
        deadline = time.monotonic() + self._WAVE_CLEAR_CONFIRM_TIMEOUT_S
        with self._wave_cv:
            while self._wave_hb_count < want:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    res.success = False
                    res.message = (f'no fresh heartbeat within {self._WAVE_CLEAR_CONFIRM_TIMEOUT_S:.1f} s '
                                   'to confirm the clear')
                    return res
                self._wave_cv.wait(timeout=remaining)
            after = self._wave_hb.faults
        if after:
            res.success = False
            res.message = (f'faults still latched: {wave_camera.fault_names(after)} '
                           '(re-latched: the condition is still present)')
        else:
            res.success = True
            res.message = (f'faults cleared (were: {wave_camera.fault_names(before)})' if before
                           else 'no faults were latched')
        return res

    def _wave_set_intent(self, desired: int) -> int:
        """Set desired and bump cmd_seq (u8); returns the new seq."""
        with self._wave_cv:
            self._wave_desired = 1 if desired else 0
            self._wave_cmd_seq = (self._wave_cmd_seq + 1) & 0xFF
            return self._wave_cmd_seq

    def _wave_record(self, want_record: bool, res, ack_out=None):
        if not self._wave_connected():
            if want_record:
                with self._wave_cv:
                    self._wave_desired = 0
            else:
                self._wave_set_intent(0)
            res.success = False
            res.message = ('camera adapter not connected (no WAVE_HEARTBEAT within '
                           f'{proto.WAVE_HEARTBEAT_TIMEOUT_MS} ms)')
            return res
        seq = self._wave_set_intent(1 if want_record else 0)
        with self._wave_cv:
            mark = self._wave_event_index
        # A start clears the latched fault byte on its own new-seq frame (the
        # adapter clears before it acts), so the faults shown during a take are
        # that take's. A stop leaves them for the operator to read.
        ok, m, _ = self._wave_send_intent(
            timeout=self._WAVE_INTENT_RPC_TIMEOUT_S, retries=2,
            flags=wave_camera.CMD_FLAG_CLEAR_FAULTS if want_record else 0)
        if not ok:
            if want_record:
                self._wave_set_intent(0)
            res.success = False
            res.message = f'WAVE_CMD failed: {m} (ERR_UNKNOWN_METHOD = bridge FW <= 32)'
            return res
        evt = self._wave_wait_event(seq, mark, self._WAVE_ACK_TIMEOUT_S)
        if evt is None:
            if want_record:
                self._wave_set_intent(0)
            res.success = False
            res.message = (f'no WAVE_REC_EVENT for cmd_seq {seq} within '
                           f'{self._WAVE_ACK_TIMEOUT_S:.1f} s'
                           + ('; desired reset to 0' if want_record else ''))
            return res
        if ack_out is not None:
            ack_out.append(evt)
        success, text = wave_camera.evaluate_ack(want_record, evt)
        if want_record and not success:
            self._wave_set_intent(0)
            text += '; desired reset to 0'
        if success and 'WARNING' in text:
            self.get_logger().warning(f'camera: {text}')
        res.success = success
        res.message = text
        return res

    def _wave_wait_event(self, seq: int, mark: int, timeout_s: float):
        """Block until a REC_EVENT with cmd_seq_echo == seq arrives after
        arrival index ``mark``; None on timeout."""
        deadline = time.monotonic() + timeout_s
        with self._wave_cv:
            while True:
                for idx, evt in self._wave_recent_events:
                    if idx > mark and evt.cmd_seq_echo == seq:
                        return evt
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._wave_cv.wait(timeout=remaining)

    def _drain_wave_record_events(self):
        """Publish every queued REC_EVENT on camera/record_event (100 Hz drain).
        header.stamp == event_time == the reconstructed event instant."""
        with self._wave_cv:
            if not self._wave_event_queue:
                return
            queued = self._wave_event_queue
            self._wave_event_queue = []
        for evt, wall_us, rec_seq in queued:
            try:
                msg = WaveRecordEvent()
                stamp = rclpy.time.Time(nanoseconds=int(wall_us) * 1000).to_msg()
                msg.header.stamp = stamp
                msg.header.frame_id = 'wave_camera'
                msg.kind = int(evt.kind)
                msg.reason = int(evt.reason)
                msg.event_time = stamp
                msg.event_time_us = int(wall_us)
                msg.time_synced = bool(evt.synced)
                msg.tick_stamped = bool(evt.tick_stamped)
                msg.recording_seq = int(rec_seq) & 0xFFFFFFFF
                msg.cmd_seq = int(evt.cmd_seq_echo)
                self.wave_record_event_pub.publish(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f'Camera record event publish error: {e}')

    def _publish_wave_heartbeat(self):
        """Publish camera/heartbeat (10 Hz). ``connected`` is host-monotonic
        staleness against WAVE_HEARTBEAT_TIMEOUT_MS; before the first frame the
        topic still publishes connected=False defaults (the GUI shows
        'disconnected' off it)."""
        try:
            now_mono = time.monotonic()
            with self._wave_cv:
                hb = self._wave_hb
                received = self._wave_hb_received
                last_mono = self._wave_last_hb_mono
                info0 = self._wave_info.get(wave_camera.INFO_PAGE_IDENTITY)
                info2 = self._wave_info.get(wave_camera.INFO_PAGE_SYNC)
                recordings = self._wave_recordings_total
                start_us = self._wave_tracker.start_wall_us
                elapsed_ms = self._wave_tracker.elapsed_ms(hb, now_mono)
            connected = received and (now_mono - last_mono) < self._wave_hb_timeout_s
            msg = WaveCameraHeartbeat()
            msg.connected = bool(connected)
            msg.state = int(hb.state)
            msg.camera_on = hb.camera_on
            msg.uart_seen = hb.uart_seen
            # A stale heartbeat says nothing about whether the camera is still
            # recording, so a disconnected adapter reports not-recording with a
            # zero elapsed and start_stamp rather than extrapolating the tracker.
            live_rec = bool(connected and hb.recording)
            msg.recording = live_rec
            msg.elapsed_ms = (int(elapsed_ms) & 0xFFFFFFFF) if live_rec else 0
            msg.start_stamp = rclpy.time.Time(
                nanoseconds=(int(start_us) * 1000 if (live_rec and start_us) else 0)).to_msg()
            msg.recordings_this_session = int(recordings) & 0xFFFFFFFF
            msg.time_synced = hb.time_synced
            msg.sync_age_ms = int(hb.sync_age_ms)
            msg.fw_version = int(info0.fields.get('fw_version', 0)) if info0 else 0
            msg.uptime_s = int(info0.fields.get('uptime_s', 0)) if info0 else 0
            msg.fault_bits = int(hb.faults)
            msg.console_owns = hb.console_owns
            msg.intent_fresh = hb.intent_fresh
            msg.offset_spread_us = int(info2.fields.get('offset_spread_us', 0)) if info2 else 0
            self.wave_heartbeat_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Camera heartbeat publish error: {e}',
                                    throttle_duration_sec=5.0)

    def _publish_wave_diag(self):
        """Publish camera_diag (1 Hz): the heartbeat summary plus every
        WAVE_INFO page seen. OK when connected, synced and fault-free; WARN on a
        latched fault, an unsynced adapter or the camera off; ERROR when the
        adapter is disconnected after having been seen; STALE before then."""
        try:
            now_mono = time.monotonic()
            with self._wave_cv:
                hb = self._wave_hb
                received = self._wave_hb_received
                last_mono = self._wave_last_hb_mono
                pages = dict(self._wave_info)
                desired = self._wave_desired
                seq = self._wave_cmd_seq
                session = self._wave_session_id
            connected = received and (now_mono - last_mono) < self._wave_hb_timeout_s
            msg = DiagnosticStatus()
            msg.name = 'wave_camera'
            msg.hardware_id = 'wave_camera_adapter'
            if not received:
                msg.level = DiagnosticStatus.STALE
                msg.message = 'no WAVE_HEARTBEAT seen'
            elif not connected:
                msg.level = DiagnosticStatus.ERROR
                msg.message = 'adapter disconnected (heartbeat stale)'
            elif hb.faults or not hb.time_synced or not hb.camera_on:
                msg.level = DiagnosticStatus.WARN
                msg.message = (f'{hb.state_name} faults=0x{hb.faults:02X} '
                               f'synced={hb.time_synced} camera_on={hb.camera_on}')
            else:
                msg.level = DiagnosticStatus.OK
                msg.message = hb.state_name
            values = [
                ('connected', connected), ('state', hb.state_name),
                ('status_bits', f'0x{hb.status:02X}'), ('fault_bits', f'0x{hb.faults:02X}'),
                ('sync_age_ms', hb.sync_age_ms), ('cmd_seq_echo', hb.cmd_seq_echo),
                ('host_desired', desired), ('host_cmd_seq', seq), ('session_id', session),
            ]
            for page_no in sorted(pages):
                page = pages[page_no]
                if page.fields:
                    for k, v in page.fields.items():
                        values.append((f'p{page_no}.{k}', v))
                else:
                    values.append((f'p{page_no}.raw', page.raw.hex()))
            msg.values = [KeyValue(key=str(k), value=str(v)) for k, v in values]
            self.wave_diag_pub.publish(msg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Camera diag publish error: {e}',
                                    throttle_duration_sec=5.0)

    # Extra wait (s) past the release instant before the action times out a result. Covers
    # the wind-up + release + the streamer completing and the firmware emitting OK.
    _BB_THROW_RESULT_MARGIN_S = 5.0

    @staticmethod
    def _bb_outcome_text(outcome, detail0, detail1):
        """Human-readable CMD_RESULT outcome (name + decoded details)."""
        try:
            name = proto.BallButlerCommandOutcome(int(outcome)).name
        except ValueError:
            name = f"UNKNOWN(0x{int(outcome):02x})"
        axis = {0: 'YAW', 1: 'PITCH', 2: 'BOTH'}.get(int(detail0), 'n/a')
        return f"{name} (axis={axis}, detail1={int(detail1)})"

    def _bb_throw_goal(self, goal_request):
        """Accept a throw goal only if none is outstanding (firmware is serialized).

        A speed==0 goal is an aim/track command (the firmware routes it to
        requestTracking — no throw, no CMD_RESULT); it does NOT consume the
        single-throw slot, so it is always accepted and completes immediately on
        dispatch (see execute_callback). Only real throws (speed>0) are gated.

        Runs in the action's ReentrantCallbackGroup, so it can reject a second
        throw promptly while execute_callback is still awaiting the first result.
        """
        if float(goal_request.throw_speed) == 0.0:
            return GoalResponse.ACCEPT
        with self._bb_throw_lock:
            if self._bb_throw_active:
                self.get_logger().warn(
                    'bb/throw: rejecting goal — a throw is already outstanding')
                return GoalResponse.REJECT
            self._bb_throw_active = True
            self._bb_throw_result = None
            self._bb_throw_event.clear()
            self._bb_cancel_requested = False
            self._bb_throw_dispatched = False
        return GoalResponse.ACCEPT

    def _bb_throw_cancel(self, goal_handle):
        """Reject ACTION cancellation. A throw is cancelled through the
        `bb/cancel` service (BB_CANCEL, bridge FW 30 / BB FW 9) instead: the
        abort is then reported as this goal's own terminal CMD_RESULT
        (THROW_ABORTED_BY_HOST), so the goal ends through the normal path."""
        return CancelResponse.REJECT

    def _bb_throw_execute(self, goal_handle):
        """Dispatch the throw and await the firmware's terminal CMD_RESULT.

        The BB_THROW RPC acks at the can-bridge (frame queued to CAN1), NOT at BB,
        so success/reject is learned only from the relayed CMD_RESULT — set on the
        RX thread by _on_cmd_result, which wakes the _bb_throw_event we wait on here.
        Times out (rather than hanging) if BB never answers.
        """
        req = goal_handle.request
        result = BallButlerThrowCmd.Result()

        # Aim/track command (speed 0): the firmware routes it to requestTracking —
        # no throw, no CMD_RESULT to await — so dispatch and complete immediately,
        # matching the retired service's fire-and-forget tracking behaviour. Does
        # not touch the single-throw slot (see goal_callback).
        if float(req.throw_speed) == 0.0:
            try:
                # An aim carries no release instant: the bridge stamps its own
                # now (FW 29), so the field is sent as 0 whatever the goal says.
                args = rpc_args.encode_bb_throw(
                    req.yaw_angle_rad, req.pitch_angle_rad, 0.0, 0)
            except Exception as e:  # noqa: BLE001
                result.success = False
                result.outcome = int(proto.BallButlerCommandOutcome.REJECTED)
                result.message = f"Aim arg encode failed: {e}"
                goal_handle.abort()
                return result
            ok, m, _ = self._call_rpc(RpcMethod.BB_THROW, args)
            result.success = ok
            result.outcome = int(proto.BallButlerCommandOutcome.OK if ok
                                 else proto.BallButlerCommandOutcome.REJECTED)
            result.message = ("Aim/track command dispatched (no throw)." if ok
                              else f"Aim dispatch failed (BB unreachable?): {m}")
            if ok:
                goal_handle.succeed()
            else:
                goal_handle.abort()
            return result

        try:
            # The release is ABSOLUTE (PROTOCOL_VERSION 10, bridge FW 29): the
            # caller computed it once, on the shared wall clock, from the same
            # `now` its ThrowAnnouncement carries. Nothing here re-times it —
            # this node's executor latency and the UDP hop spend lead margin
            # only (they used to move the release 1:1, logbook 2026-10-12).
            release_wall_s = float(req.release_wall_s)
            try:
                if not (math.isfinite(release_wall_s) and release_wall_s > 0.0):
                    raise ValueError(f"release_wall_s={release_wall_s!r} is not an epoch instant")
                release_wall_us = int(round(release_wall_s * 1e6))
                args = rpc_args.encode_bb_throw(
                    req.yaw_angle_rad, req.pitch_angle_rad,
                    req.throw_speed, release_wall_us)
            except Exception as e:  # noqa: BLE001 (Python-side range check failure)
                result.success = False
                result.outcome = int(proto.BallButlerCommandOutcome.REJECTED)
                result.message = f"Throw arg encode failed: {e}"
                goal_handle.abort()
                return result

            # Dispatch. A failed RPC means the bridge did not queue the frame —
            # no CMD_RESULT will ever come, so abort now. The bridge's own lead
            # gate refuses a release that is gone / too close / too far BY NAME
            # (ERR_RELEASE_*); that name LEADS the message, because
            # ball_butler_node relays it on bb/throw_outcome and skill_node ends
            # the attempt on its leading token (REJECTED_BB(ERR_RELEASE_...)).
            # A bb/cancel that landed between this goal's acceptance and here
            # wins: nothing is sent (see the _bb_cancel_requested note in
            # __init__). Otherwise mark the dispatch, so a later cancel waits for
            # this RPC before sending its own frame.
            with self._bb_throw_lock:
                cancelled_before_dispatch = self._bb_cancel_requested
                if not cancelled_before_dispatch:
                    self._bb_throw_dispatched = True
                    self._bb_throw_rpc_done.clear()
            if cancelled_before_dispatch:
                result.success = False
                result.outcome = int(
                    proto.BallButlerCommandOutcome.THROW_ABORTED_BY_HOST)
                result.message = (
                    'THROW_ABORTED_BY_HOST (axis=n/a, detail1=0) — bb/cancel '
                    'arrived before dispatch; nothing was sent to BB')
                self.get_logger().warn(f'bb/throw: {result.message}')
                goal_handle.abort()
                return result
            t_send_wall = time.time()
            t_send_mono = time.monotonic()
            try:
                ok, m, blob = self._call_rpc(RpcMethod.BB_THROW, args)
            finally:
                self._bb_throw_rpc_done.set()
            rpc_ms = (time.monotonic() - t_send_mono) * 1e3
            host_lead_ms = (release_wall_s - t_send_wall) * 1e3
            if not ok:
                result.success = False
                result.outcome = int(proto.BallButlerCommandOutcome.REJECTED)
                status = self._rpc_status_token(m)
                if status.startswith('ERR_RELEASE_'):
                    result.message = (
                        f"{status} (lead {host_lead_ms:.0f} ms at host send; bridge "
                        f"window {p.BB_RELEASE_MIN_LEAD_US / 1e3:.0f}.."
                        f"{p.BB_RELEASE_MAX_LEAD_US / 1e3:.0f} ms) — the bridge "
                        f"refused the absolute release; nothing was sent to BB")
                else:
                    result.message = f"Throw dispatch failed (BB unreachable?): {m}"
                self.get_logger().warn(f'bb/throw: {result.message}')
                goal_handle.abort()
                return result
            # C1 (logbook 2026-10-12): one line per dispatched throw — the host
            # send instant against the absolute release, and the lead the bridge
            # measured on receipt. host_lead − bridge_lead ≈ the one-way hop; the
            # announcement-to-send latency is release − send − (delay − 44 ms)
            # joined against the bag's ThrowAnnouncement stamp.
            try:
                bridge_lead_ms = rpc_args.decode_bb_throw_result(blob).lead_us / 1e3
                bridge_txt = f'{bridge_lead_ms:.1f} ms'
            except Exception:  # noqa: BLE001 — an old/short blob: log what we have
                bridge_txt = 'n/a'
            self.get_logger().info(
                f'bb/throw C1: release lead {host_lead_ms:.1f} ms at host send, '
                f'{bridge_txt} at bridge receipt (rpc {rpc_ms:.1f} ms) '
                f'send_wall={t_send_wall:.6f} release_wall={release_wall_s:.6f}')

            # Await the firmware's terminal outcome (set on the RX thread).
            timeout_s = (max(release_wall_s - time.time(), 0.0)
                         + self._BB_THROW_RESULT_MARGIN_S)
            if not self._bb_throw_event.wait(timeout=timeout_s):
                result.success = False
                result.outcome = int(proto.BallButlerCommandOutcome.TIMEOUT)
                result.message = (
                    f"No CMD_RESULT within {timeout_s:.1f}s — firmware silent "
                    f"(BB detached, or a terminal point missed an emit).")
                self.get_logger().warn(f'bb/throw: {result.message}')
                goal_handle.abort()
                return result

            with self._bb_throw_lock:
                outcome, detail0, detail1 = self._bb_throw_result
            result.outcome = int(outcome)
            result.detail0 = int(detail0)
            result.detail1 = int(detail1)
            result.message = self._bb_outcome_text(outcome, detail0, detail1)
            if int(outcome) == int(proto.BallButlerCommandOutcome.OK):
                result.success = True
                self.get_logger().debug(f'bb/throw: {result.message}')
                goal_handle.succeed()
            else:
                result.success = False
                self.get_logger().warn(f'bb/throw: {result.message}')
                goal_handle.abort()
            return result
        finally:
            with self._bb_throw_lock:
                self._bb_throw_active = False
            # The hand-jam lower waits out a ball still in the air.
            self._hand_jam_bb_end_mono = time.monotonic()

    def _svc_bb_reload(self, req, res):
        """bb/reload — BB_RELOAD RPC. ERR_BUS_DOWN surfaces as failure (the
        operator wants to know if BB isn't there for a reload attempt)."""
        ok, m, _ = self._call_rpc(RpcMethod.BB_RELOAD, b"")
        res.success = ok
        res.message = "Reload command sent." if ok else f"Reload failed: {m}"
        return self._log_service_outcome('bb/reload', res, quiet_success=True)

    def _svc_bb_reset(self, req, res):
        """bb/reset — BB_RESET RPC. ERR_BUS_DOWN surfaces as failure."""
        ok, m, _ = self._call_rpc(RpcMethod.BB_RESET, b"")
        res.success = ok
        res.message = "Reset command sent." if ok else f"Reset failed: {m}"
        return self._log_service_outcome('bb/reset', res, quiet_success=True)

    #: How long `bb/cancel` waits for BB's CANCEL CMD_RESULT once the RPC is
    #: acked. BB answers from its CAN RX dispatch in the main loop (ms); 0.5 s
    #: only has to separate "answered" from "BB FW <= 8 ignored the id".
    _BB_CANCEL_RESULT_TIMEOUT_S = 0.5
    #: Bound on waiting for an in-flight BB_THROW RPC before sending BB_CANCEL.
    _BB_CANCEL_THROW_RPC_WAIT_S = 1.0

    def _svc_bb_cancel(self, req, res):
        """bb/cancel — BB_CANCEL RPC (bridge FW 30 / BB FW 9): abort a Ball
        Butler throw whose wind-up has not started.

        ``success`` answers ONE question — "is BB now guaranteed not to throw
        the ball it was asked to?" — and the message LEADS with the verdict
        token: ``CANCELLED`` (BB dropped the throw; detail = ms that were left
        to the release; the throw goal itself ends THROW_ABORTED_BY_HOST),
        ``CANCELLED_BEFORE_DISPATCH`` (the goal was stopped before BB_THROW
        left this node), ``CANCEL_NOTHING_PENDING`` (BB had no throw) are
        success; ``CANCEL_TOO_LATE`` (wind-up already started — the ball WILL
        leave), ``NO_CANCEL_RESULT`` (no answer: BB FW <= 8 ignores the id)
        and an RPC failure (ERR_UNKNOWN_METHOD = bridge FW <= 29,
        ERR_BUS_DOWN = BB absent) are failure."""
        with self._bb_throw_lock:
            pre_dispatch = self._bb_throw_active and not self._bb_throw_dispatched
            if pre_dispatch:
                self._bb_cancel_requested = True
            in_flight = self._bb_throw_active and self._bb_throw_dispatched
        if pre_dispatch:
            res.success = True
            res.message = ('CANCELLED_BEFORE_DISPATCH: the throw goal was '
                           'stopped before BB_THROW left this node; nothing '
                           'reached BB')
            return self._log_service_outcome('bb/cancel', res)
        if in_flight:
            # THROW_CMD must be on CAN1 before CANCEL_CMD, or BB answers
            # NOTHING_PENDING and then throws.
            self._bb_throw_rpc_done.wait(timeout=self._BB_CANCEL_THROW_RPC_WAIT_S)
        with self._bb_throw_lock:
            self._bb_cancel_result = None
            self._bb_cancel_event.clear()
            self._bb_cancel_waiting = True
        try:
            ok, m, _ = self._call_rpc(RpcMethod.BB_CANCEL, b"")
            if not ok:
                res.success = False
                res.message = (f'Cancel failed: {m} (ERR_UNKNOWN_METHOD = '
                               f'bridge FW <= 29; the throw, if any, will fire)')
                return self._log_service_outcome('bb/cancel', res)
            if not self._bb_cancel_event.wait(
                    timeout=self._BB_CANCEL_RESULT_TIMEOUT_S):
                res.success = False
                res.message = (
                    f'NO_CANCEL_RESULT: CANCEL_CMD reached CAN1 but BB sent no '
                    f'CMD_RESULT within {self._BB_CANCEL_RESULT_TIMEOUT_S:.1f} s '
                    f'(BB FW <= 8 ignores it; the throw, if any, will fire)')
                return self._log_service_outcome('bb/cancel', res)
            with self._bb_throw_lock:
                outcome, _detail0, detail1 = self._bb_cancel_result
        finally:
            with self._bb_throw_lock:
                self._bb_cancel_waiting = False
        Outcome = proto.BallButlerCommandOutcome
        if int(outcome) == int(Outcome.OK):
            res.success = True
            res.message = (f'CANCELLED: BB dropped the throw {int(detail1)} ms '
                           f'before its release (ball retained, BB to IDLE)')
        elif int(outcome) == int(Outcome.CANCEL_NOTHING_PENDING):
            res.success = True
            res.message = 'CANCEL_NOTHING_PENDING: BB had no throw queued or armed'
        elif int(outcome) == int(Outcome.CANCEL_TOO_LATE):
            res.success = False
            res.message = (f'CANCEL_TOO_LATE: the wind-up had started '
                           f'(release in {int(detail1)} ms) — the ball WILL leave')
        else:
            res.success = False
            res.message = (f'CANCEL answered '
                           f'{self._bb_outcome_text(outcome, _detail0, detail1)}')
        return self._log_service_outcome('bb/cancel', res)

    def _svc_bb_calibrate(self, req, res):
        """bb/calibrate — BB_CALIBRATE_LOC RPC, gated on BB presence and QTM.

        Two gates, and their ORDER is load-bearing:

        1. BB absent → ``success=True`` silently (mirror
           can_node._svc_bb_calibrate). The state machine's HOMING phase uses
           this service; the silent-skip lets homing complete with no BB
           attached. Pinned by
           tests/ros/test_teensy_bridge_node_bb.py::test_bb_calibrate_silently_succeeds_when_bb_absent.
        2. QTM not ready (F4/Q2) → ``success=False`` with a named code and
           **no RPC dispatched**. This is second because "no BB" is not a
           calibration failure at all — it is a machine that does not have the
           subsystem — whereas "BB is here but mocap cannot see it" is a real
           refusal an operator must act on. Gating on QTM first would turn
           every BB-less homing into a hard failure.

        When both gates pass we forward the RPC's status.
        """
        if not self._bb_present():
            res.success = True
            res.message = "No BB heartbeat received — calibration skipped"
            return res
        ready, code, detail = self._qtm_ready()
        if not ready:
            # Fail closed: refuse BEFORE any RPC leaves the node. A sweep with
            # no usable marker stream moves the machine to produce nothing at
            # best, and a fittable fragment of garbage at worst.
            res.success = False
            # CODE FIRST, and it is a mocap_status constant (via _qtm_ready →
            # mocap_st.evaluate), never a literal spelled here. The orchestrator
            # matches this message's PREFIX against those same constants to tell
            # a lost-race refusal (skip) from a genuine RPC failure (fault) —
            # see orchestrator_node._is_qtm_refusal. Prepending anything to this
            # string, or spelling the code by hand, breaks that match silently
            # and turns "the mocap PC went quiet" back into a faulted robot.
            res.message = f"{code}: {detail} — calibration refused"
            self.get_logger().warning(f"bb/calibrate refused — {res.message}")
            return res
        ok, m, _ = self._call_rpc(RpcMethod.BB_CALIBRATE_LOC, b"")
        res.success = ok
        res.message = "Calibrate command sent." if ok else f"Calibrate failed: {m}"
        return res

    def _sub_vel_curr_limits(self, msg):
        """Apply leg AND hand vel/current limits over the can-bridge link.

        Mirrors can_node._sub_vel_curr_limits. The can-bridge owns CAN3 — legs 0-5
        AND the hand ODrive (axis 6) — so it applies the HAND limits too (parity
        hardening): the earlier "hand limits ignored" note was a can_node parity
        regression, false since the relay-seam axis-6 allow-table (the node already sends
        SET_VEL_CURR_LIMITS to axis 6 in _run_configure). On a successful hand write we
        also update the cached self._hand_vel_limit/_hand_curr_limit so a later
        _run_configure re-applies the operator's update, not the config default
        (parity with the self._hand_gains cache). Short-timeout RPCs keep a topic
        callback from stalling the executor on a dead link.
        """
        if msg.legs_vel_limit > 0 and msg.legs_curr_limit > 0:
            for axis in range(p.NUM_LEGS):
                ok, m, _ = self.teensy_set_vel_curr_limits(
                    axis, msg.legs_vel_limit, msg.legs_curr_limit,
                    timeout=0.2, retries=0)
                if not ok:
                    self.get_logger().error(
                        f"set_vel_curr_limits leg {axis} failed: {m}",
                        throttle_duration_sec=2.0)
                    break
        # Hand (axis 6): the can-bridge owns it on CAN3 (relay-seam allow-table).
        if msg.hand_vel_limit > 0 and msg.hand_curr_limit > 0:
            ok, m, _ = self.teensy_set_vel_curr_limits(
                _HAND_AXIS, msg.hand_vel_limit, msg.hand_curr_limit,
                timeout=0.2, retries=0)
            if ok:
                self._hand_vel_limit = float(msg.hand_vel_limit)
                self._hand_curr_limit = float(msg.hand_curr_limit)
            else:
                self.get_logger().error(
                    f"set_vel_curr_limits hand failed: {m}",
                    throttle_duration_sec=2.0)

    # ═══════════════════════════════════════════════════════════
    # Shutdown
    # ═══════════════════════════════════════════════════════════

    def _shutdown_hand_fan_auto(self):
        """Return a forced Hand fan to AUTO, keeping the Platform Teensy's current
        thresholds. Acts only when the newest status frame says the fan is forced: in
        AUTO there is nothing to undo, and with no status seen (no bridge, or a
        Platform Teensy older than FW 9) a command could not land. Best-effort and
        bounded at _SHUTDOWN_HAND_FAN_BUDGET_S; never raises."""
        try:
            with self._platform_reply_cv:
                data = self._hand_fan_status_frame
            status = self._hand_fan_status
            if data is not None:
                try:
                    status = rpc_args.decode_hand_fan_status(data)
                except ValueError:
                    pass
            if status is None or status.mode == 'auto':
                return
            ok, msg, _ = self._call_rpc(
                RpcMethod.HAND_FAN_SET,
                rpc_args.encode_hand_fan_set('auto', status.on_above_c, status.off_below_c),
                timeout=_SHUTDOWN_HAND_FAN_RPC_TIMEOUT_S,
                retries=_SHUTDOWN_HAND_FAN_RPC_RETRIES)
            if ok:
                self.get_logger().info(
                    f'shutdown: Hand fan {status.mode} -> auto (on above '
                    f'{status.on_above_c:.2f}, off below {status.off_below_c:.2f} C)')
            else:
                self.get_logger().warning(
                    f'shutdown: Hand fan left forced {status.mode}, HAND_FAN_SET failed: '
                    f'{msg}. It stays forced until the Platform Teensy reboots or '
                    'hand_fan/set is called.')
        except Exception as e:  # noqa: BLE001 — best-effort during teardown
            self.get_logger().error(f'shutdown Hand fan reset error: {e}')

    def _shutdown_stow(self):
        """Profiled controlled-lower to STOW + IDLE on a clean shutdown — the Teensy-side
        analogue of can_node.on_shutdown's ``_gently_move_to_setpoint(0.0,
        deactivating=True)`` (can_node.py:1693-1706). Best-effort and self-bounded:
        never raises and never hangs teardown. Guard *shape* follows can_node (skip
        when the bus is undrivable, else stow), scoped to the CAN3 bus-off /
        no-telemetry / stow-pending subset — a broader fatal-CAN (link-lost /
        CAN_BUS_DOWN) only makes the DEACTIVATE RPC fail fast (bounded by its
        timeout×retry budget, never a hang):
          * CAN3 core bus down / no telemetry → skip (can't drive a dead bus; the
            firmware's CAN3-loss deferred stow safes the platform on reconnect);
          * a deferred stow already pending → skip (the firmware completes it);
          * otherwise DEACTIVATE the configured legs (TRAP_TRAJ lower to STOW then
            IDLE; ``_run_deactivate`` idles the hand too), bounded by
            DeactivateMonitor's internal hard deadline so teardown can't hang.
        A leg that was never activated (not in CLOSED_LOOP) is rejected immediately
        by the firmware → clean no-op, no descent, no hang.
        """
        try:
            hb = self._latest_heartbeat
            core_bus = int(hb.bus1_health) if hb is not None else None   # CAN3
            if hb is None or core_bus == int(BusHealth.BUS_OFF):
                self.get_logger().warning(
                    "shutdown stow skipped — CAN3 core bus down/unseen; leaving the "
                    "firmware deferred-stow to safe the platform on reconnect.")
                return
            if int(hb.flags) & _T2J_FLAG_STOW_PENDING:
                self.get_logger().info(
                    "shutdown stow skipped — a deferred stow is already pending; the "
                    "firmware will complete it.")
                return
            axes = [int(a) for a in self.get_parameter('deactivate_axes').value]
            self.get_logger().info(
                f"shutdown: profiled stow (DEACTIVATE) on legs {axes} before teardown")
            # wire_wait_s=0: on_shutdown already settled and waited for the wire
            # disarm before calling here; keep the teardown inside its ~8 s window.
            ok, msg = self._run_deactivate(
                axes, timeout_s=_SHUTDOWN_DEACTIVATE_TIMEOUT_S, wire_wait_s=0.0)
            if ok:
                self.get_logger().info(f"shutdown stow complete — {msg}")
            else:
                self.get_logger().error(f"shutdown stow did not complete — {msg}")
                # If a guard E-STOP is latched, DEACTIVATE is IMPOSSIBLE (the firmware
                # bounces it ERR_BUS_DOWN) — leave the operator a loud, unmissable
                # final message rather than a quiet warning that scrolls away.
                self._warn_disarmed_but_standing_if_latched()
        except Exception as e:  # noqa: BLE001 — teardown must never raise
            self.get_logger().error(f"shutdown stow error (continuing teardown): {e}")

    def _warn_disarmed_but_standing_if_latched(self):
        """Loud final message when a latched guard made the shutdown DEACTIVATE
        impossible: the robot is DISARMED (mpc_active=0, no setpoint output — it will
        not move) but STILL STANDING at the active pose because the profiled stow
        could not run. A latched guard only clears with CLEAR_ERRORS, so tell the
        operator exactly that. No-op when no guard is latched (fault_state=NONE) — a
        non-guard stow failure (e.g. a stalled leg) gets the generic error above."""
        hb = self._latest_heartbeat
        fault = int(hb.fault_state) if hb is not None else int(FaultState.NONE)
        if fault == int(FaultState.NONE):
            return
        name = _enum_name(FaultState, fault)
        try:
            leg_states = self._present_leg_states()   # cache read, no I/O
        except Exception:  # noqa: BLE001 — a message must never raise
            leg_states = None
        self.get_logger().error(shutdown_standing_text(name, leg_states))

    def on_shutdown(self):
        """Ordered, bounded, best-effort safe-shutdown, THEN transport teardown.

        Task 3.3: a ``ros2 launch`` Ctrl-C must ALWAYS profiled-stow the robot — no
        matter what mode it was in (armed / streaming / already idle).

        WHY THIS SEQUENCE LIVES HERE (not the orchestrator, not a launch
        OnShutdown): on a launch Ctrl-C, launch broadcasts SIGINT to EVERY node
        process at once and each runs its own ``main()`` finally. A cross-process
        orchestration (orchestrator → bridge service call) would race THIS node's
        executor teardown — an rclpy service call from a shutdown hook on a dying
        executor is the classic deadlock — and a launch OnShutdown handler runs in
        the launch process, which has no link to the robot at all. The bridge is the
        ONE process that owns BOTH the disarm (``_stop_setpoint_output``) and the
        profiled stow (``_run_deactivate``) as IN-PROCESS methods, and its RX +
        heartbeat daemon threads keep the UDP link alive through this teardown — so
        the sequence runs deterministically with NO dependency on any other
        process's executor. Guarantee: it runs to completion (or its bounded
        timeout) as long as this process reaches its ``finally``. Limit: if launch
        SIGKILLs the process before the DEACTIVATE completes, the firmware's own
        CAN3-loss deferred stow is the backstop (the descent is a firmware-side
        TRAP_TRAJ move that continues autonomously even if the link dies mid-way).

        Sequence — each step best-effort (loud on failure, continue), total ≲ 8 s:
          1. DISARM — ``_stop_setpoint_output`` stops the 40 Hz setpoint thread THEN
             drops mpc_active=0 on the WIRE (the in-process 'set_setpoint_output
             false'). Done FIRST so mpc_active reaches 0 before the emitter-stop
             stream silence can latch SETPOINT_STALE (trajectory_node Sharp Edge #1).
          2. SETTLE — a bounded couple of heartbeat periods so the flags=0 J→T
             heartbeat is transmitted + registered before the DEACTIVATE RPC (the
             firmware rejects DEACTIVATE while mpc_active=1).
          3. STOW — profiled TRAP_TRAJ lower to STOW + IDLE (bounded), guarded for a
             dead bus / already-pending deferred stow; a latched guard makes this
             impossible → loud 'disarmed but standing, CLEAR_ERRORS required'.
          4. Transport teardown (only stops the client if we created it).
        """
        # Record each Attempt: stop the worker first (no auto start/stop during
        # teardown; a take still running auto-stops at the adapter after 3 s
        # without intents).
        stop = getattr(self, '_cam_auto_stop', None)
        if stop is not None:
            stop.set()
        self.get_logger().info("Shutting down TeensyBridgeNode...")
        # BUG-47: tell any in-flight homing callback to stop (see _home_abort_requested).
        # An Event.set() puts nothing on the wire; the disarm below is still first.
        self._shutdown_event.set()
        # 1. DISARM. _stop_setpoint_output stops the setpoint thread then drops
        # mpc_active on the WIRE (not just the local flag) — even for an injected
        # client whose heartbeat thread keeps running after on_shutdown. It is fully
        # internally guarded; wrap it so teardown never raises, and fall back to the
        # raw flag drop so mpc_active=0 is guaranteed on any path.
        try:
            self._stop_setpoint_output()
        except Exception as e:  # noqa: BLE001 — best-effort during teardown
            self.get_logger().error(
                f"shutdown disarm error (continuing to stow): {e}")
            try:
                self._set_mpc_active(False)
            except Exception:  # noqa: BLE001
                self._mpc_active = False
                self._fwd_set_enabled(False)
        # 1b. HAND FAN back to AUTO if it was forced. Before the stow: a few ms on a
        # healthy link, and a stow that runs long cannot then starve it of its slot.
        self._shutdown_hand_fan_auto()
        # 2. SETTLE + 3. STOW over the still-live link (RX + heartbeat threads keep
        # the telemetry cache + DEACTIVATE RPC alive; the setpoint stream is quiesced above so no
        # setpoint fights the descent). The settle is gated on actually stowing so a
        # stow-disabled node (unit tests) tears down instantly.
        if self._stow_on_shutdown:
            # Prefer the firmware's own arm-took confirmation (T2J bit3) over a
            # fixed settle — the same staging race as A3: a delayed heartbeat
            # tick means a fixed sleep can still race s_mpc_active=1 (audit
            # 2026-07-15). Returns immediately when no heartbeat exists, so a
            # dead-link teardown cannot hang; the fixed settle remains as the
            # floor for the flags=0 heartbeat itself to go out.
            time.sleep(_SHUTDOWN_DISARM_SETTLE_S)
            self._wait_wire_disarmed()
            self._shutdown_stow()
        if getattr(self, '_imu', None) is not None:
            try:
                self._imu.close()
            except Exception:  # noqa: BLE001
                pass
        # TEMPORARY (BUG-57 diagnostic capture): flush after the stow so it is in the file.
        if getattr(self, '_hand_capture', None) is not None:
            try:
                self._hand_capture.close()
                self.get_logger().warn(
                    f'BUG-57 hand capture closed: {self._hand_capture.written} rows, '
                    f'{self._hand_capture.dropped} dropped -> {self._hand_capture.path}')
            except Exception:  # noqa: BLE001
                pass
        self._fwd_shutdown()      # U6b (no-op with the flag off): after the stow, before transport teardown
        # BUG-129: the stall watchdog stops after the stow (a stall during the
        # stow is still worth a dump) and before the transport teardown.
        if getattr(self, '_stall_wd', None) is not None:
            try:
                self._stall_wd.stop()
            except Exception:  # noqa: BLE001
                pass
        # 3b. BUG-47: a homing aborted by this shutdown persists is_homed=False on its
        # worker thread; that write needs the RPC client, so wait (bounded) for it
        # BEFORE the transport closes. If the worker is still in flight at the bound,
        # write the not-homed state here (best-effort): a stale is_homed=True after an
        # aborted homing is the unsafe direction. No-op (instant) when no homing ran.
        if not self._home_idle.wait(_SHUTDOWN_HOMING_ABORT_WAIT_S):
            self.get_logger().error(
                "shutdown: homing abort did not finish in time; writing is_homed=False here")
            try:
                self._write_is_homed(False)
            except Exception as e:  # noqa: BLE001
                self.get_logger().error(f"shutdown is_homed=False write raised {e}")
        # 4. Transport teardown.
        try:
            self._tod.close()
            self._rpc_server.close()
            self._rpc.close()
        except Exception:  # noqa: BLE001
            pass
        if self._own_client:
            try:
                self._client.stop()
            except Exception:  # noqa: BLE001
                pass


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = None
    try:
        # BUG-141: constructed INSIDE the guarded block. A SIGINT during the boot
        # read is caught in the constructor (_boot_interrupted); one earlier in the
        # constructor leaves node None and only rclpy is shut down (nothing armed,
        # no client yet that matters).
        node = TeensyBridgeNode()
        if not node._boot_interrupted:
            # FEAT-72 arm C: once, before the executor's threads exist (default off).
            node._apply_gil_switch_interval()
            # MultiThreadedExecutor so the bb/throw action's result-wait (which can
            # block an executor thread for up to throw_time + margin in
            # execute_callback) never stalls the 100 Hz telemetry / heartbeat
            # timers — they run on other threads.
            executor = MultiThreadedExecutor()
            executor.add_node(node)
            executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is None:
            rclpy.shutdown()   # a constructor error still propagates
        else:
            node.on_shutdown()
            if executor is not None:
                executor.shutdown()
            # Foxy destroys the node before the action servers are garbage-collected,
            # and ActionServer.__del__ then raises InvalidHandle at exit. Destroy
            # them first; a double destroy is harmless.
            for _name in ('_home_action', '_bb_throw_action'):
                _srv = getattr(node, _name, None)
                try:
                    if _srv is not None and hasattr(_srv, 'destroy'):
                        _srv.destroy()
                except Exception:  # noqa: BLE001
                    pass
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
