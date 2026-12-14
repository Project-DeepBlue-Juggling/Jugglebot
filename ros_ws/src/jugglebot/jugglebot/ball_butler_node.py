"""ROS2 node: high-level Ball Butler commanding.

Single owner of Cartesian-target → joint-space throws for BallButler. Two
modes of operation:

  1. Single-shot aim-and-throw at a named QTM rigid body via
     ``bb/throw_at_target`` (BallButlerThrow.srv) — looks up the target by
     name in the latest ``/rigid_body_poses``, transforms into BB local
     frame, applies optional 2D affine aim correction, solves inverse
     ballistics, and sends the ``bb/throw`` action on teensy_bridge_node
     (whose result carries the firmware's terminal throw outcome).

  2. Accuracy-calibration session via ``bb/start_accuracy_calibration``
     (std_srvs/Trigger) — generates a 5×5 grid in the global frame,
     randomises the firing order (logged seed), and drives BB through 50
     throws using the same per-throw logic as (1), waiting on
     ``bb/heartbeat`` between throws for position-settle + reload.

Time-signal note: all timing flows through can_node's existing pipeline
(host ROS clock = CLOCK_REALTIME = Unix epoch; BB Teensy clock is TimeSync-
locked to the same epoch via bus.broadcast_time).  This node does not
introduce any new clocks.
"""
from __future__ import annotations

import json
import math
import os
import random
import time
from datetime import datetime
from pathlib import Path
from typing import Dict, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.logging import LoggingSeverity
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from geometry_msgs.msg import Point, Vector3
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from ament_index_python.packages import get_package_share_directory

from jugglebot_interfaces.msg import (
    BallButlerCalibrationResult,
    BallButlerHeartbeat,
    BallStateArray,
    RigidBodyPoses,
    ThrowAnnouncement,
)
from jugglebot_interfaces.srv import BallButlerAim, BallButlerThrow
from jugglebot_interfaces.action import BallButlerThrowCmd

import jugglebot.hardware_config as hw
from jugglebot import bb_aim_learner as bal
from jugglebot import runtime_paths as rtp
from jugglebot import throw_identity
from jugglebot.motion.tilt_map import find_repo_root
from jugglebot.can.throw_ballistics import (
    ThrowSolution,
    bb_release_state,
    global_to_bb_local,
    solve_throw_local,
)
from jugglebot.protocol_config import BallButlerStates


# Default release delay (s) from the bb/throw_at_target service call to the
# actual ball release.  Pitch is the slow axis: trap-traj caps at 1 rev/s
# (360°/s) with 0.5 rev/s² accel, so a 60° pitch change takes ~1.6 s of pure
# motion + settling.  The BB firmware does NOT check yaw/pitch settled before
# firing the hand — if the hand wind-up finishes while pitch is still
# traversing, the ball gets released at the wrong angle.  Default 2.5 s
# leaves ~2 s for axis motion + ~0.5 s margin; tune via the `throw_delay_s`
# ROS param (or the service request field, which still wins when > 0).
_DEFAULT_THROW_DELAY_S = 2.5

# Gravity (mm/s²) — for landing-velocity decay in published ThrowAnnouncement.
_G_MMPS2 = hw.GRAVITY_MPS2 * 1000.0

# Announcement timing bias. `throw_time = now + delay_s + BB_RELEASE_PUSH_LAG_S`
# and `landing_time = throw_time + sol.tof_s + BB_FLIGHT_BIAS_S` (below), where
# `now` is the instant the goal's absolute release is computed from. The feed
# catch is schedule-pinned to `landing_time`, so the SUM of the two constants
# is the load-bearing number: it must make `landing_time` the ball's real
# arrival at the catch plane.
#
# RE-CENTRED 2026-10-12 on the first absolute-release sitting (bridge FW 29,
# bag ~/Desktop/rosbags/2026-10-12_23-24-02, launch.log
# ~/.ros/log/2026-10-12-23-24-01-939035-jetson-3607045, n=17 BB throws).
# Measurement: the free-fall fit of the last ~0.25 s of raw unlabelled mocap,
# extrapolated to the catch plane. It does NOT use the 830 mm crossing that
# feed_catch_bag_probe.py reports, because that crossing includes cup contact.
# With the old 0.037 + 0.015 the ball arrived 50.6 ms EARLY against
# `landing_time` (sd 2.2 ms, n=17, range -54.6..-46.5). Two parts:
#   - Dispatch latency, now removed from the release. Before FW 29 the bridge
#     timed the release relative to its RECEIPT, so the old 37 ms contained the
#     mean announcement-`now` -> bridge-receipt latency. The per-throw
#     `bb/throw C1:` lines measure that latency at 35.7 ms (sd 14.1, range
#     20.6-61.0, n=17). The release is now absolute, so that latency no longer
#     delays it. BB_RELEASE_PUSH_LAG_S therefore goes 0.037 - 0.036 = 0.001.
#     BB's hand-stroke landmark (3.5 rev crossing) now sits 3.9 ms before the
#     commanded release_wall, sd 2.6 ms (the old relative path's sd was
#     14-22 ms).
#   - Flight: the remaining 14.9 ms. About 10 ms of it was already present
#     before FW 29: the 2026-10-11 free-fall fits read 10.5-10.9 ms early, and
#     the 2026-09-30 decomposition used the probe's contact-biased crossing.
#     The other ~5 ms comes from this sitting's lower flight (apex 2481 mm
#     against 2502 mm on 2026-10-11; hand stroke to arrival 931 ms against
#     938 ms). Sitting-to-sitting spread in that stroke-to-arrival time is
#     about +-5 ms (933-943 ms over the three 2026-10-11 sittings), which is
#     the expected residual for the next sitting. BB_FLIGHT_BIAS_S therefore
#     goes 0.015 - 0.015 = 0.000.
# Sum 0.001 s (was 0.052). Replaying this bag gives arrival - landing_time =
# +0.4 ms, sd 2.2 ms, n=17.
# Do not read BB_RELEASE_PUSH_LAG_S as the physical release instant. On the
# hand-velocity peak, BB's ball leaves about 40 ms before now + delay_s,
# because `hw.BB_OP_THROW_RELEASE_LATENCY_MS` (44 ms, cone-measured through
# the old relative path) also contained dispatch latency. That leaves the
# split between these two constants unidentified; only the sum is measured.
# Re-measure with the free-fall fit (2026-10-12 BB_drift_report method), not
# with the probe's 830 mm crossing.
BB_RELEASE_PUSH_LAG_S = 0.001

# See BB_RELEASE_PUSH_LAG_S above: the residual flight bias, re-centred
# 2026-10-12 to 0.000 from 0.015. The 0.015 came from the 2026-09-30 probe
# decomposition (+14.7 ms, sd 30.7, n=14), which timed the 830 mm crossing
# including cup contact. `sol.tof_s` is published unchanged as
# `predicted_tof_sec`; only the two derived clock fields move. Both constants
# are applied here, in the node that PUBLISHES the announcement. skill_node.py
# consumes `throw_time`/`landing_time` verbatim and does not correct them
# again.
BB_FLIGHT_BIAS_S = 0.000

# Default location of the 2D affine correction matrix (BB-local frame).
# The file maps desired-landing → commanded-target so that, when run
# through the BB hardware, the ball lands at the desired position.
# The default file is packaged as a share/jugglebot/resources/ artifact.
_DEFAULT_AIM_CORRECTION_FILE = 'throw_affine_correction.json'

# ── Online aim learner (BUG-160, 2026-11-30) ──
# The repo root for the learner's runtime state (`runtime_paths.runtime_base`,
# the same resolver the Memory uses: honours JUGGLEBOT_RUNTIME_DIR and refuses
# a real checkout under pytest). None for a detached install: the learner then
# runs in memory only.
_REPO_ROOT = find_repo_root(__file__)
# /balls BallState.status IN_FLIGHT (BallState.msg BallStatus).
_BALL_STATUS_IN_FLIGHT = 1
# A Fit sample counts only when received this long before the announced landing
# (the Cup or the floor is close after it; the offline dataset used 30 ms).
_AIM_FIT_CUTOFF_S = 0.02
# A Feed is finalised this long after its announced landing when it has a Fit...
_AIM_FINALISE_AFTER_S = 0.5
# ...and given up (NO_FIT) this long after it when it has none.
_AIM_GIVE_UP_AFTER_S = 5.0
# A /balls track matches a pending Feed when its throw_time is within this of
# the announcement's (the Tracker copies it verbatim; float round trip < 1 us).
_AIM_THROW_TIME_TOL_S = 1e-3
# Bound on Feeds awaiting their Fit (two are in flight at most: Ball 1, Ball 2).
_AIM_PENDING_MAX = 16
# use_target_point names that are never a Feed (the GUI's coordinate throw,
# the unnamed default): the learner neither corrects nor learns from them.
_AIM_LEARNER_EXCLUDED_NAMES = ('', 'point', 'coordinates')


def _stamp_s(t) -> float:
    """A builtin_interfaces/Time (sec, nanosec) as float seconds; NaN if not one."""
    try:
        return float(t.sec) + float(t.nanosec) * 1e-9
    except (AttributeError, TypeError, ValueError):
        return float('nan')


def _as_bool(v) -> bool:
    """A launch-substituted boolean parameter ('true'/'false' strings included)."""
    if isinstance(v, str):
        return v.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(v)


def _bb_state_name(state: Optional[int]) -> str:
    """BallButlerStates member name for a heartbeat state code (or its number)."""
    if state is None:
        return 'unknown'
    try:
        return BallButlerStates(state).name
    except ValueError:
        return str(state)


def _invert_affine_3x3(m):
    """Invert a 3x3 affine matrix (last row [0, 0, 1]).

    Returns the 3x3 inverse as a list of lists.  Raises ``ValueError`` if
    the upper-left 2x2 is singular.  Standalone module-level helper so the
    node code stays compact and the math is easy to unit-test.
    """
    a, b, tx = m[0]
    c, d, ty = m[1]
    det = a * d - b * c
    if abs(det) < 1e-12:
        raise ValueError(f"Affine matrix is singular (det={det:.2e})")
    inv_det = 1.0 / det
    # 2x2 inverse times -translation
    a2 =  d * inv_det
    b2 = -b * inv_det
    c2 = -c * inv_det
    d2 =  a * inv_det
    tx2 = -(a2 * tx + b2 * ty)
    ty2 = -(c2 * tx + d2 * ty)
    return [[a2, b2, tx2], [c2, d2, ty2], [0.0, 0.0, 1.0]]


def generate_grid_targets(
    center: Tuple[float, float, float],
    size: Tuple[float, float],
    divisions: Tuple[int, int],
) -> list[Tuple[float, float, float]]:
    """Regular grid of (x, y, z) targets in the global frame, row-by-row."""
    cx, cy, cz = center
    sx, sy = size
    dx, dy = divisions
    step_x = sx / (dx - 1) if dx > 1 else 0.0
    step_y = sy / (dy - 1) if dy > 1 else 0.0
    start_x = cx - sx / 2
    start_y = cy - sy / 2
    return [
        (start_x + i * step_x, start_y + j * step_y, cz)
        for j in range(dy)
        for i in range(dx)
    ]


class BallButlerNode(Node):
    """High-level BallButler commander.

    Owns Cartesian-target → joint-space IK for both single-shot throws
    (``bb/throw_at_target``) and the accuracy-calibration volley
    (``bb/start_accuracy_calibration``).
    """

    # Accuracy-calibration state machine phases
    _CAL_PHASE_IDLE = 0
    _CAL_PHASE_AWAITING_POSITION = 1
    _CAL_PHASE_WAITING_RELOAD = 2

    def __init__(self):
        super().__init__('ball_butler_node')
        # Detail lines (calibration echo, throw-OK confirmations, paths) log at
        # DEBUG; no .debug( call in this node fires at a sustained rate.
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        # Latest cache of rigid-body poses from mocap_node, keyed by name.
        # Stored as world-frame mm tuples (x, y, z).
        self._target_positions_mm: Dict[str, Tuple[float, float, float]] = {}

        # BB calibration (latched).  None until first /bb/calibration_result.
        self._bb_position_mm: Optional[Tuple[float, float, float]] = None
        self._bb_yaw_offset_rad: float = 0.0
        self._warned_release_fallback: bool = False

        # Latest heartbeat (used by the accuracy-calibration state machine)
        self._bb_state: Optional[int] = None
        self._bb_connected: bool = False
        self._bb_yaw_deg: float = 0.0
        self._bb_pitch_deg: float = 0.0
        self._last_commanded_yaw_deg: float = 0.0
        self._last_commanded_pitch_deg: float = 0.0

        # Orchestrator main state ("IDLE" of "IDLE" / "ACTIVE:SPACEMOUSE"), for
        # the bb/aim gate.  None until the first orchestrator_state message —
        # and None refuses, so a node that has not heard the orchestrator never
        # moves BB on a manual aim.
        self._orch_state: Optional[str] = None

        # ── Throw release delay (s) ──
        # See _DEFAULT_THROW_DELAY_S docstring at module scope for why the
        # default is 2.5 s (pitch is the slow axis; firmware doesn't gate
        # the hand on axis-settled).  Caller can also override per-call
        # via the service request's throw_delay_s field.
        self.declare_parameter('throw_delay_s', _DEFAULT_THROW_DELAY_S)
        self._default_throw_delay_s = float(
            self.get_parameter('throw_delay_s').value)

        # ── Affine aim-correction (2D) ──
        # Default: DISABLED.  The shipped session 1+2 matrix is in WORLD frame
        # and encodes biases (rotation, translation, scale) that subsequent
        # bug fixes (QTM cal, global_to_bb_frame rotation, FK s/d/l offsets,
        # pitch_z_offset) have already corrected in our code path.  Applying
        # it makes throws worse, not better — confirmed in the first live
        # session.  Enable explicitly when a fresh, BB-local calibration grid
        # is available.
        self.declare_parameter('apply_aim_correction', False)
        self.declare_parameter('aim_correction_file', _DEFAULT_AIM_CORRECTION_FILE)
        # `invert_aim_correction`: if True, the loaded matrix is inverted at
        # load time.  Diagnostic switch for testing whether the matrix is in
        # the wrong direction (caller-suggested fix when throws got worse).
        self.declare_parameter('invert_aim_correction', False)
        self._aim_correction_matrix: Optional[Tuple[Tuple[float, float, float],
                                                    Tuple[float, float, float]]] = None
        self._aim_correction_source: str = '(disabled)'

        # ── Online aim learner (BUG-160; bb_aim_learner.py) ──
        # One offset per target key, learned Feed by Feed from the Tracker's
        # Fit. It REPLACES the table above on a real throw; the two are never
        # stacked. `aim_learner` (launch arg `bb_aim_learner`) is the off
        # switch: off, the command is exactly what it was before the learner.
        self.declare_parameter('aim_learner', True)
        self.declare_parameter('aim_learner_gain', 0.3)
        self.declare_parameter('aim_learner_cap_mm', 40.0)
        self.declare_parameter('aim_learner_reject_mm', 60.0)
        self.declare_parameter('aim_learner_min_fit_samples', 20)
        self.declare_parameter('aim_learner_max_fit_spread_mm', 15.0)
        self.declare_parameter('aim_learner_stale_h', 12.0)
        self.declare_parameter('aim_learner_reset', False)
        self._aim_learner: Optional[bal.BBAimLearner] = None
        self._aim_learner_path: Optional[str] = None
        self._aim_learner_note = 'aim learner off'
        # Feeds awaiting their Fit, keyed by the announcement's throw_time (s).
        self._aim_pending: Dict[float, dict] = {}
        # What the last _throw_at_global_point commanded: (x_l, y_l, z_l,
        # x_cmd, y_cmd, source) with source 'learner' / 'table' / '' (none).
        self._last_aim: Optional[Tuple[float, float, float, float, float, str]] = None
        if _as_bool(self.get_parameter('aim_learner').value):
            self._init_aim_learner()
        if _as_bool(self.get_parameter('apply_aim_correction').value):
            if self._aim_learner is not None:
                self.get_logger().error(
                    'apply_aim_correction and aim_learner are both on: the aim '
                    'learner runs ALONE and the correction table is NOT loaded '
                    '(never stacked)')
            else:
                self._load_aim_correction(
                    self.get_parameter('aim_correction_file').value,
                    invert=bool(self.get_parameter('invert_aim_correction').value))

        # ── Accuracy-calibration session params ──
        self.declare_parameter('calib_grid_center_mm', [0.0, 0.0, 750.0])
        self.declare_parameter('calib_grid_size_mm', [1000.0, 1000.0])
        self.declare_parameter('calib_grid_divisions', [5, 5])
        self.declare_parameter('calib_throws_per_cell', 2)
        self.declare_parameter('calib_random_seed', 42)
        self.declare_parameter('calib_throw_delay_s', 2.5)
        self.declare_parameter('calib_yaw_tolerance_deg', 0.5)
        self.declare_parameter('calib_pitch_tolerance_deg', 0.5)
        self.declare_parameter('calib_settle_time_s', 0.1)
        self.declare_parameter('calib_min_reload_heartbeats', 3)
        self.declare_parameter('calib_tracking_keepalive_s', 0.5)
        self.declare_parameter(
            'calib_session_dir',
            os.path.join(os.path.expanduser('~'), 'bb_calibration_sessions'))

        # Accuracy-calibration runtime state
        self._cal_active: bool = False
        self._cal_cancelled: bool = False
        self._cal_phase: int = self._CAL_PHASE_IDLE
        self._cal_throws: list[Tuple[int, Tuple[float, float, float]]] = []
        self._cal_idx: int = 0
        self._cal_position_reached_t: Optional[float] = None
        self._cal_reload_heartbeats: int = 0
        self._cal_keepalive_timer: Optional[rclpy.timer.Timer] = None
        self._cal_session_path: Optional[Path] = None

        # ── Subscriptions ───────────────────────────────────────
        self.create_subscription(
            RigidBodyPoses, 'rigid_body_poses', self._on_rigid_bodies, 10)

        # BB calibration is published with latched QoS by mocap_node; subscribe
        # with matching transient-local durability so we pick it up on startup.
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            BallButlerCalibrationResult, 'bb/calibration_result',
            self._on_bb_calibration, latched)

        # Heartbeat: only used by the accuracy-calibration state machine,
        # but always subscribed so we have current state available.
        self.create_subscription(
            BallButlerHeartbeat, 'bb/heartbeat', self._on_heartbeat, 20)

        # Orchestrator state: gates bb/aim (manual aim only while IDLE).
        self.create_subscription(
            String, 'orchestrator_state', self._on_orchestrator_state, 10)

        # ── Action client (bb/throw — replaces bb/send_throw_command) ──
        # Fire-and-forget from the throw pipeline's view (we don't block on the
        # result), but the firmware's terminal outcome is logged when it arrives,
        # via the goal-response → result callback chain.
        self._throw_action = ActionClient(self, BallButlerThrowCmd, 'bb/throw')

        # ── Throw CANCEL (bridge FW 30 / BB FW 9, 2026-10-13) ──
        # `bb/cancel_throw` (served below) forwards to teensy_bridge_node's
        # `bb/cancel` (BB_CANCEL RPC). This node is single-threaded, so the
        # forward is async: the service answers at once and the bridge's verdict
        # (CANCELLED / CANCEL_TOO_LATE / ...) is logged here when it arrives. A
        # throw goal sent but not yet ACCEPTED by the bridge is not cancellable
        # there yet (the bridge would answer NOTHING_PENDING and then throw), so
        # a cancel in that window is DEFERRED to the goal's acceptance.
        self._bb_cancel_cli = self.create_client(Trigger, 'bb/cancel')
        self._throw_goals_unacked = 0
        self._cancel_on_accept = False

        # ── Publisher: ThrowAnnouncement (own, not can_node's) ──
        # We send suppress_announcement=True on bb/throw so the bridge / can_node
        # skips its predict_throw-based announcement (which uses the platform
        # default catch height; wrong for off-plane targets like the cone).  We
        # publish here using the solver's actual target z and serial-chain ToF.
        self.throw_announcement_pub = self.create_publisher(
            ThrowAnnouncement, 'throw_announcements', 10)

        # ── Publisher: the firmware's TERMINAL throw outcome ──
        # bb/throw_at_target is FIRE-AND-FORGET: it publishes the announcement and
        # returns success as soon as the goal is dispatched, so its caller never
        # learns what the firmware actually did. THROW_ABORTED_NOT_SETTLED (BB not
        # positioned in time — no ball ever left, observed on the 2026-07-23 and
        # 2026-07-24 sittings, both axis=YAW) was therefore visible only in this
        # node's log, and to a consumer it looked identical to an ordinary MISS.
        # Relaying it makes ONE consumer decision possible: TossContinuous's
        # auto-reload interlude retries that ONE code within its budget instead of
        # stopping the session on a known BB-side defect. Best-effort telemetry —
        # nothing here gates a throw, and a dropped message costs a retry, never
        # a safety property.
        self.throw_outcome_pub = self.create_publisher(
            String, 'bb/throw_outcome', 10)

        # ── Aim learner: latched status, the Fit feed and the finaliser ──
        # `bb/aim_learner_status` (latched): first token ON / OFF. skill_node
        # WARNs when it reads ON with a non-zero columns_feed_bb_bias_mm (two
        # integrators on one error); the GUI shows it. With the learner off
        # nothing else is created: no /balls subscription, no timer, no file.
        self.aim_learner_status_pub = self.create_publisher(
            String, 'bb/aim_learner_status', latched)
        # `bb/accuracy_calibration_active` (latched): True while an accuracy-
        # calibration session runs. The orchestrator's Ball Butler auto-
        # calibration waits on it: a fresh BB calibration mid-session would move
        # the frame the session is measuring in.
        self.accuracy_calibration_active_pub = self.create_publisher(
            Bool, 'bb/accuracy_calibration_active', latched)
        self._publish_accuracy_calibration_active()
        if self._aim_learner is not None:
            self.create_subscription(
                BallStateArray, 'balls', self._on_balls, 10)
            self._aim_learner_timer = self.create_timer(
                0.2, self._aim_learner_tick)
        self._publish_aim_learner_status()

        # ── Service servers ─────────────────────────────────────
        self.create_service(
            BallButlerThrow, 'bb/throw_at_target', self._svc_throw_at_target)
        self.create_service(
            BallButlerAim, 'bb/aim', self._svc_aim)
        self.create_service(
            Trigger, 'bb/start_accuracy_calibration',
            self._svc_start_accuracy_calibration)
        self.create_service(
            Trigger, 'bb/cancel_accuracy_calibration',
            self._svc_cancel_accuracy_calibration)
        self.create_service(
            Trigger, 'bb/cancel_throw', self._svc_cancel_throw)

        table = ('aim correction table ON' if self._aim_correction_matrix is not None
                 else 'aim correction table off')
        self.get_logger().info(
            f'Ball Butler node up: {self._aim_learner_note}; {table}')
        self.get_logger().debug(
            f'Aim correction source: {self._aim_correction_source}')
        # Registered LAST, after every declare_parameter (rclpy runs the
        # callback on each declare too).
        self.add_on_set_parameters_callback(self._on_set_parameters)

    # ─────────────────────────────────────────────────────────────────
    # Subscription handlers
    # ─────────────────────────────────────────────────────────────────

    def _on_rigid_bodies(self, msg: RigidBodyPoses):
        """Cache the latest world-frame position of every named rigid body."""
        for body in msg.bodies:
            p = body.pose.pose.position
            # QTM publishes in mm via mocap_node (per its docstring); store as-is.
            self._target_positions_mm[body.name] = (p.x, p.y, p.z)

    def _on_bb_calibration(self, msg: BallButlerCalibrationResult):
        """Store BB calibration so global→local transforms work.

        A failure never displaces a stored calibration. mocap_node also never
        latches a failure over a success on this topic (keep-last-good,
        2026-10-10: failures go to bb/calibration_attempt), so a node that
        (re)starts after a failed sweep still receives the last good one."""
        if not msg.success:
            return
        self._bb_position_mm = (msg.position_mm.x, msg.position_mm.y, msg.position_mm.z)
        self._bb_yaw_offset_rad = float(msg.yaw_offset_rad)
        # mocap_node owns the operator-facing calibration line; this is the
        # receiving side's confirmation, recorded only.
        self.get_logger().debug(
            f'BB calibration received: pos=({self._bb_position_mm[0]:.0f}, '
            f'{self._bb_position_mm[1]:.0f}, {self._bb_position_mm[2]:.0f}) mm, '
            f'yaw_offset={math.degrees(self._bb_yaw_offset_rad):.2f}°')

    def _on_heartbeat(self, msg: BallButlerHeartbeat):
        """Cache current BB state; drive the calibration FSM when active."""
        self._bb_state = msg.state
        self._bb_connected = bool(msg.connected)
        self._bb_yaw_deg = msg.yaw_deg
        self._bb_pitch_deg = msg.pitch_deg
        if self._cal_active:
            self._handle_calibration_heartbeat(msg)

    def _on_orchestrator_state(self, msg: String):
        """Cache the orchestrator's MAIN state (the part before any ':')."""
        self._orch_state = msg.data.split(':')[0].strip().upper()

    # ─────────────────────────────────────────────────────────────────
    # Aim correction (2D affine on BB-local target)
    # ─────────────────────────────────────────────────────────────────

    def _load_aim_correction(self, file_path_or_name: str,
                             invert: bool = False) -> None:
        """Load the 2D affine correction matrix from a JSON file.

        Looks up the file in this order:
          1. As an absolute or relative path (if it exists).
          2. As a basename inside `share/jugglebot/resources/`.

        ``invert``: if True, the loaded matrix is mathematically inverted
        before storage (3x3 affine inverse).  Useful as a diagnostic switch
        when a matrix's direction is suspect.

        On any failure, falls back to identity (no correction) and logs
        the reason — never raises, so the node still starts.
        """
        candidates = [file_path_or_name]
        try:
            share_dir = get_package_share_directory('jugglebot')
            candidates.append(os.path.join(share_dir, 'resources', file_path_or_name))
        except Exception:
            pass

        path = next((p for p in candidates if os.path.isfile(p)), None)
        if path is None:
            self.get_logger().warning(
                f'Aim-correction file not found ({file_path_or_name}); '
                f'proceeding without correction (identity).')
            return

        try:
            with open(path, 'r') as f:
                data = json.load(f)
            mat = data.get('matrix')
            if mat is None or len(mat) < 2 or any(len(row) != 3 for row in mat[:2]):
                raise ValueError("missing or malformed 'matrix' (need 2x3 or 3x3)")

            # A correction is only valid with the hand offset it was fitted
            # with: the 2026-10-09 matrix needs s > 0, every earlier one was
            # fitted with s < 0. A mismatched pair (half a deployment) aims
            # wrong silently, so refuse it and throw uncorrected, loudly.
            needs_positive_s = bool(data.get('provenance', {}).get('requires_corrected_positive_s'))
            if needs_positive_s != (hw.BB_GEOM_YAW_S_OFFSET_MM > 0):
                raise ValueError(
                    f"matrix fitted for {'positive' if needs_positive_s else 'negative'} s but "
                    f"BB_GEOM_YAW_S_OFFSET_MM = {hw.BB_GEOM_YAW_S_OFFSET_MM}; "
                    f"deploy the correction and the hand offset together")

            # Pad to 3x3 for inversion if needed
            mat3 = [
                [float(mat[0][0]), float(mat[0][1]), float(mat[0][2])],
                [float(mat[1][0]), float(mat[1][1]), float(mat[1][2])],
                [0.0, 0.0, 1.0],
            ]
            if invert:
                mat3 = _invert_affine_3x3(mat3)

            self._aim_correction_matrix = (
                (mat3[0][0], mat3[0][1], mat3[0][2]),
                (mat3[1][0], mat3[1][1], mat3[1][2]),
            )
            self._aim_correction_source = path + (' (inverted)' if invert else '')
            prov = data.get('provenance', {})
            warn = prov.get('warning')
            self.get_logger().debug(
                f'Aim correction loaded from {path}'
                f'{" (INVERTED)" if invert else ""} '
                f'(n_pairs={data.get("n_pairs", "?")}).')
            if warn:
                self.get_logger().warning(f'Aim correction warning: {warn}')
        except Exception as e:
            self.get_logger().error(
                f'Failed to load aim correction from {path}: {e}. '
                f'Proceeding without correction.')
            self._aim_correction_matrix = None

    def _apply_aim_correction(self, x_l: float, y_l: float) -> Tuple[float, float]:
        """Apply the loaded 2D affine to a BB-local (x, y) target.

        Returns (x, y) unchanged when no correction is loaded.
        """
        m = self._aim_correction_matrix
        if m is None:
            return x_l, y_l
        (a, b, tx), (c, d, ty) = m
        return a * x_l + b * y_l + tx, c * x_l + d * y_l + ty

    # ─────────────────────────────────────────────────────────────────
    # Online aim learner (BUG-160): state, Fit latch, finaliser
    # ─────────────────────────────────────────────────────────────────

    def _init_aim_learner(self) -> None:
        """Build the learner from the parameters and load its state. Never
        raises: a bad parameter leaves the learner OFF (ERROR); a bad state
        file starts it at zero (ERROR). Sets the startup note."""
        p = self.get_parameter
        try:
            cfg = bal.BBAimLearnerConfig(
                gain=p('aim_learner_gain').value,
                cap_mm=p('aim_learner_cap_mm').value,
                reject_mm=p('aim_learner_reject_mm').value,
                min_fit_samples=p('aim_learner_min_fit_samples').value,
                max_fit_spread_mm=p('aim_learner_max_fit_spread_mm').value,
                stale_after_s=float(p('aim_learner_stale_h').value) * 3600.0)
        except (TypeError, ValueError) as exc:
            self.get_logger().error(
                f'aim learner NOT started: bad parameter ({exc}); throws are '
                'uncorrected by it')
            self._aim_learner_note = 'aim learner off (bad parameter)'
            return
        learner = bal.BBAimLearner(cfg)
        why = ''
        if _REPO_ROOT is None:
            self.get_logger().warning(
                'aim learner: no repo root found; its state is kept in memory '
                'only this launch')
            why = 'in memory only'
        else:
            try:
                self._aim_learner_path = bal.state_path(rtp.runtime_base(_REPO_ROOT))
            except Exception as exc:  # noqa: BLE001 -- never crash on a path
                self.get_logger().error(
                    f'aim learner: state path refused ({exc}); in memory only')
                why = 'in memory only'
        if self._aim_learner_path is not None:
            if _as_bool(p('aim_learner_reset').value):
                why = 'aim_learner_reset'
            else:
                try:
                    d = bal.load_state(self._aim_learner_path)
                    if d is None:
                        why = 'no state yet'
                    else:
                        learner = bal.BBAimLearner.from_json(d, cfg)
                except (OSError, ValueError) as exc:
                    self.get_logger().error(
                        f'aim learner state {self._aim_learner_path} refused '
                        f'({exc}); every key starts at zero')
                    learner = bal.BBAimLearner(cfg)
                    why = 'state file refused'
        now_wall = time.time()
        ages = {k: now_wall - s.updated_wall_s for k, s in learner.states.items()}
        stale = dict(learner.expire_stale(now_wall))
        self._aim_learner = learner
        parts = []
        for k in sorted(ages):
            if k in stale:
                parts.append(f'{k} starts at zero (state {self._age_text(stale[k])})')
            elif learner.states[k].updated_wall_s <= 0.0:
                parts.append(f'{k} never learned')
            else:
                c = learner.correction(k)
                parts.append(f'{k} c=({c[0]:+.0f}, {c[1]:+.0f}) mm from '
                             f'{ages[k] / 3600.0:.1f} h ago, n={learner.states[k].n_learned}')
        if not parts:
            parts.append(f'starts at zero ({why or "no keys"})')
        self._aim_learner_note = (
            f'aim learner ON g={cfg.gain:g} cap {cfg.cap_mm:.0f} mm; ' + '; '.join(parts))

    @staticmethod
    def _age_text(age_s: float) -> str:
        return f'{age_s / 3600.0:.1f} h old' if math.isfinite(age_s) else 'age unknown'

    def _expire_stale_aim_keys(self) -> None:
        """Stale expiry at use (each learner throw): a key not learned for
        `aim_learner_stale_h` starts again at zero, said once at INFO."""
        for key, age in self._aim_learner.expire_stale(time.time()):
            self.get_logger().info(
                f'BB aim learner {key}: state {self._age_text(age)} -- correction '
                'reset to zero')

    def _on_set_parameters(self, params):
        """Refuse a runtime set of any `aim_learner*` parameter: they are read
        once at startup, so a set would report success and change nothing.
        Every other parameter is accepted exactly as before this callback."""
        for prm in params:
            if str(getattr(prm, 'name', '')).startswith('aim_learner'):
                return SetParametersResult(
                    successful=False,
                    reason=(f'{prm.name} is read at startup; relaunch with '
                            'bb_aim_learner:=... (or the parameter override)'))
        return SetParametersResult(successful=True)

    def _publish_aim_learner_status(self) -> None:
        """The latched `bb/aim_learner_status`: 'ON g=.. cap=.. key=(cx,cy)/nN ...' or 'OFF'."""
        L = self._aim_learner
        if L is None:
            text = 'OFF'
        else:
            keys = ' '.join(
                f'{k}=({L.correction(k)[0]:+.1f},{L.correction(k)[1]:+.1f})/n{s.n_learned}'
                for k, s in sorted(L.states.items()))
            text = f'ON g={L.cfg.gain:g} cap={L.cfg.cap_mm:g}' + (f' {keys}' if keys else '')
        self.aim_learner_status_pub.publish(String(data=text))

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _register_aim_feed(self, throw_time_s: float, landing_time_s: float,
                           key: str, target_g: Tuple[float, float, float],
                           target_l: Tuple[float, float], c_used) -> None:
        """A real throw the learner applied to: wait for its Fit."""
        if len(self._aim_pending) >= _AIM_PENDING_MAX:
            oldest = min(self._aim_pending)
            self._aim_pending.pop(oldest)
        self._aim_pending[float(throw_time_s)] = dict(
            key=key, target=tuple(float(v) for v in target_g),
            target_l=(float(target_l[0]), float(target_l[1])),
            yaw=float(self._bb_yaw_offset_rad), c=(float(c_used[0]), float(c_used[1])),
            t_land=float(landing_time_s), latch=bal.FitLatch())

    def _on_balls(self, msg) -> None:
        """Latch each pending Feed's converged Fit: source ball_butler, the
        Feed's own throw_time (within 1 ms), IN_FLIGHT, landing_from_fit,
        received before t_land - 20 ms."""
        if not self._aim_pending:
            return
        now_s = self._now_s()
        for b in msg.balls:
            if (b.source != 'ball_butler' or not b.landing_from_fit
                    or int(b.status) != _BALL_STATUS_IN_FLIGHT):
                continue
            tt = _stamp_s(b.throw_time)
            entry = next((e for k, e in self._aim_pending.items()
                          if abs(k - tt) <= _AIM_THROW_TIME_TOL_S), None)
            if entry is None or now_s >= entry['t_land'] - _AIM_FIT_CUTOFF_S:
                continue
            lp, lv = b.landing_position, b.landing_velocity
            entry['latch'].offer(now_s, (lp.x, lp.y, lp.z), (lv.x, lv.y, lv.z))

    def _aim_learner_tick(self) -> None:
        """5 Hz: finalise each Feed at t_land + 0.5 s with a Fit, or as NO_FIT
        at t_land + 5 s without one."""
        if not self._aim_pending or self._aim_learner is None:
            return
        now_s = self._now_s()
        for tt in sorted(self._aim_pending):
            e = self._aim_pending[tt]
            has_fit = e['latch'].n > 0
            if ((has_fit and now_s >= e['t_land'] + _AIM_FINALISE_AFTER_S)
                    or now_s >= e['t_land'] + _AIM_GIVE_UP_AFTER_S):
                del self._aim_pending[tt]
                self._finalise_aim_feed(tt, e)

    def _finalise_aim_feed(self, throw_time_s: float, e: dict) -> None:
        """Observe, save after a LEARNED, log one line, republish the status."""
        latch = e['latch']
        r = None
        fit_age_s = math.inf
        if latch.n > 0:
            r = bal.residual_bb_local(latch.last_landing, latch.last_velocity,
                                      e['target'], e['yaw'])
            fit_age_s = e['t_land'] - latch.last_t_s
        obs = self._aim_learner.observe(
            e['key'], r, n_fit=latch.n, spread_mm=latch.spread_mm(),
            fit_age_s=fit_age_s, wall_s=time.time(),
            last=dict(throw_time_s=float(throw_time_s),
                      c_used_mm=[e['c'][0], e['c'][1]]))
        if ((obs.verdict == bal.LEARNED or obs.outlier_reset)
                and self._aim_learner_path is not None):
            try:
                bal.save_atomic(self._aim_learner_path, self._aim_learner.to_json())
            except (OSError, ValueError) as exc:
                self.get_logger().error(
                    f'aim learner state NOT saved to {self._aim_learner_path}: {exc}')
        self.get_logger().info(self._aim_feed_line(e, obs))
        if obs.capped:
            self.get_logger().warning(
                f'BB aim learner {e["key"]}: correction at the '
                f'{self._aim_learner.cfg.cap_mm:.0f} mm cap (asked '
                f'{obs.asked_norm_mm:.0f}) -- check BB')
        if obs.outlier_reset:
            r = obs.residual_mm
            self.get_logger().warning(
                f'BB aim learner {e["key"]}: '
                f'{self._aim_learner.cfg.outlier_reset_count} consecutive OUTLIERs '
                f'(|r| ~{math.hypot(r[0], r[1]):.0f} mm) -- correction reset to zero')
        self._publish_aim_learner_status()

    @staticmethod
    def _aim_feed_line(e: dict, obs) -> str:
        """The per-Feed INFO line (text only)."""
        r = obs.residual_mm
        if r is not None and all(math.isfinite(v) for v in r):
            tx, ty = e['target_l']
            n = math.hypot(tx, ty)
            ux, uy = (tx / n, ty / n) if n > 1e-9 else (1.0, 0.0)
            along = r[0] * ux + r[1] * uy
            lat = -r[0] * uy + r[1] * ux
            landed = (f'landed ({r[0]:+.0f}, {r[1]:+.0f}) mm from the announcement '
                      f'(along {along:+.0f} / lateral {lat:+.0f})')
        else:
            landed = 'no converged Fit'
        c0, c1 = obs.c_before, obs.c_after
        return (f'BB aim learner {e["key"]}: {landed} · {obs.verdict} · correction '
                f'({c0[0]:+.0f}, {c0[1]:+.0f}) -> ({c1[0]:+.0f}, {c1[1]:+.0f}) mm · '
                f'n={obs.n_learned}')

    # ─────────────────────────────────────────────────────────────────
    # Core throw logic — shared by named-target service and calibration
    # ─────────────────────────────────────────────────────────────────

    def _throw_at_global_point(
        self,
        x_g: float,
        y_g: float,
        z_g: float,
        target_id: str,
        throw_delay_s: Optional[float] = None,
        throw: bool = True,
        aim_learner: bool = False,
    ) -> Tuple[bool, str, Optional[ThrowSolution], float]:
        """Solve IK and send a throw command for a global-frame target.

        Returns (ok, message, solution, delay_s). When ``throw`` is False the
        speed is sent as 0 (track-only / aim-only).

        ``aim_learner`` (True only from `bb/throw_at_target`, never from the
        accuracy-calibration grid): when the learner is ON, command at the
        target + its correction for ``target_id`` (capped, `bb_aim_learner`)
        in place of the table; a real throw also registers the Feed for
        learning. The ANNOUNCED landing stays the uncorrected target. With the
        learner off this is the table path exactly as before.
        """
        self._last_aim = None
        if self._bb_position_mm is None:
            return False, 'BB calibration not yet received', None, 0.0

        x_l, y_l, z_l = global_to_bb_local(
            x_g, y_g, z_g,
            bb_position_mm=self._bb_position_mm,
            yaw_offset_rad=self._bb_yaw_offset_rad,
        )
        use_learner = aim_learner and self._aim_learner is not None
        c_used = (0.0, 0.0)
        if use_learner:
            self._expire_stale_aim_keys()
            c_used = self._aim_learner.correction(target_id)
            x_cmd, y_cmd = x_l + c_used[0], y_l + c_used[1]
            source = 'learner'
        else:
            x_cmd, y_cmd = self._apply_aim_correction(x_l, y_l)
            source = 'table' if self._aim_correction_matrix is not None else ''

        try:
            sol = solve_throw_local(x_cmd, y_cmd, z_l)
        except ValueError as e:
            note = ''
            if use_learner and (c_used[0] or c_used[1]):
                note = (f' (aim learner correction ({c_used[0]:+.0f}, '
                        f'{c_used[1]:+.0f}) mm applied)')
            return False, f'Inverse-ballistics failed: {e}{note}', None, 0.0
        self._last_aim = (x_l, y_l, z_l, x_cmd, y_cmd, source)

        self._last_commanded_yaw_deg = math.degrees(sol.yaw_rad)
        self._last_commanded_pitch_deg = math.degrees(sol.pitch_rad)

        delay_s = (
            float(throw_delay_s)
            if (throw_delay_s is not None and throw_delay_s > 0)
            else self._default_throw_delay_s
        )

        if not self._throw_action.server_is_ready():
            return False, 'bb/throw action server not available', sol, delay_s

        goal = BallButlerThrowCmd.Goal()
        goal.yaw_angle_rad = float(sol.yaw_rad)
        goal.pitch_angle_rad = float(sol.pitch_rad)
        goal.throw_speed = float(sol.speed_mps) if throw else 0.0
        # Compensate the hand's constant command→release actuator latency: command the
        # throw this much EARLIER so the ball ARRIVES at the requested (pos, time),
        # rather than ~44 ms late. The announced landing time below is left equal to the
        # true arrival (now + delay_s + tof) — after compensation the actual release
        # lands at now + delay_s, so the announcement is correct. The latency is constant
        # across the workspace (no range/speed/pitch dependence), so one value suffices.
        # This is not exact. The 44 ms was measured through the old relative-on-receipt
        # path, so it contains that era's dispatch latency. With the absolute release
        # (FW 29), BB's hand peaks ~40 ms before now + delay_s (2026-10-12 bag). The
        # announcement absorbs the residual (BB_RELEASE_PUSH_LAG_S / BB_FLIGHT_BIAS_S,
        # re-centred 2026-10-12 so landing_time predicts the measured arrival). It is
        # not absorbed by changing release_latency_s here: that value is shared with
        # the firmware headers, and the two act on different things (the dispatch
        # instant vs. the announcement's belief), so there is no double-counting.
        release_latency_s = hw.BB_OP_THROW_RELEASE_LATENCY_MS / 1000.0
        # ABSOLUTE release (2026-10-12, can-bridge FW 29 / PROTOCOL_VERSION 10):
        # the release instant is computed ONCE, here, from the same `now` the
        # ThrowAnnouncement below is stamped with, and carried absolute through
        # the action, the RPC and the bridge to BB. Until then the goal carried
        # the RELATIVE `delay_s - latency` and the can-bridge added it to its
        # clock ON RECEIPT, so every ms of dispatch latency (DDS goal + accept,
        # teensy_bridge_node's executor under load, UDP) moved the release 1:1 —
        # 14-22 ms sd of release jitter (logbook
        # 2026-10-12-skill-stack-r5-bb-feed-no-drift-release-jitter.md). Now that
        # latency spends lead margin only; the bridge refuses (by name, never
        # re-times) a release that is gone, < 0.7 s or > 30 s away at receipt.
        # Clock domain: the ROS clock (no sim time) is CLOCK_REALTIME, the same
        # clock the bridge's now_wall_us is anchored to (TIME_OF_DAY_QUERY ←
        # teensy_link.tod_server's time.time()).
        now = self.get_clock().now()
        goal.release_wall_s = (
            now.nanoseconds * 1e-9 + max(0.0, delay_s - release_latency_s)
            if throw else 0.0)
        # Suppress the predict_throw-based announcement (platform default catch
        # height); we publish our own using the solver's actual target z + ToF.
        goal.suppress_announcement = True
        # Fire-and-forget: don't block the throw pipeline on the result. The
        # firmware outcome (relayed CMD_RESULT) is logged when it arrives.
        send_future = self._throw_action.send_goal_async(goal)
        if throw:
            self._throw_goals_unacked += 1
        send_future.add_done_callback(
            lambda fut, tid=target_id, counted=throw,
            rel=float(goal.release_wall_s):
                self._on_throw_goal_response(fut, tid, counted, rel))

        if throw:
            # The announcement carries the UNCORRECTED target (x_g, y_g, z_g):
            # the Catch is planned where the ball is wanted, never where BB
            # was told to aim to get it there.
            throw_time_s, landing_time_s = self._publish_throw_announcement(
                target_name=target_id,
                target_global_mm=(x_g, y_g, z_g),
                sol=sol,
                delay_s=delay_s,
                now=now,
            )
            if use_learner:
                self._register_aim_feed(throw_time_s, landing_time_s, target_id,
                                        (x_g, y_g, z_g), (x_l, y_l), c_used)

        correction_note = ''
        if source:
            dx, dy = x_cmd - x_l, y_cmd - y_l
            if abs(dx) > 0.5 or abs(dy) > 0.5:
                correction_note = (f' [aim {"learner" if use_learner else "corr"}: '
                                   f'Δxy=({dx:+.0f},{dy:+.0f}) mm BB-local]')

        verb = 'Throwing at' if throw else 'Aiming at'
        msg = (
            f'{verb} {target_id or f"({x_g:.0f},{y_g:.0f},{z_g:.0f}) mm"}: '
            f'yaw={math.degrees(sol.yaw_rad):.1f}°, '
            f'pitch={math.degrees(sol.pitch_rad):.1f}°, '
            f'speed={sol.speed_mps:.2f} m/s, delay={delay_s:.2f} s, '
            f'predicted ToF={sol.tof_s:.3f} s.{correction_note}'
        )
        return True, msg, sol, delay_s

    # ── bb/throw result chain (async, non-blocking — logs the firmware outcome) ──

    def _on_throw_goal_response(self, future, target_id: str,
                                counted: bool = False,
                                release_wall_s: float = 0.0):
        """Goal accepted/rejected by the bridge action server; chain to the result.

        ``counted`` (a real throw, not an aim): this response closes the
        not-yet-accepted window `bb/cancel_throw` defers across — a cancel
        that arrived inside it is sent now if the goal was accepted, and
        dropped if it was not (nothing will be thrown)."""
        fire_deferred_cancel = False
        if counted:
            self._throw_goals_unacked = max(0, self._throw_goals_unacked - 1)
            if self._throw_goals_unacked == 0 and self._cancel_on_accept:
                self._cancel_on_accept = False
                fire_deferred_cancel = True
        try:
            goal_handle = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Throw NOT sent: bb/throw goal send failed ({e})')
            return
        if not goal_handle.accepted:
            self.get_logger().error(
                f'Throw at {target_id or "point"} REFUSED by the bridge '
                '(a throw is already outstanding?)')
            return
        goal_handle.get_result_async().add_done_callback(
            lambda fut, tid=target_id, rel=release_wall_s:
                self._on_throw_result(fut, tid, rel))
        if fire_deferred_cancel:
            self._send_bb_cancel('deferred until the bridge accepted the throw')

    # ── bb/cancel_throw (bridge FW 30 / BB FW 9) ──

    def _svc_cancel_throw(self, request, response):
        """bb/cancel_throw — cancel a Ball Butler throw that has not started
        its wind-up (skill_node calls it whenever an attempt ends with a BB
        throw still counting down). Answers at once: ``success`` means the
        cancel was SENT (or deferred to the pending goal's acceptance), not
        that BB dropped the throw — the bridge's `bb/cancel` verdict is logged
        by `_on_bb_cancel_done`, and an aborted throw's own result arrives as
        THROW_ABORTED_BY_HOST on `bb/throw_outcome`."""
        if self._throw_goals_unacked > 0:
            self._cancel_on_accept = True
            response.success = True
            response.message = ('cancel DEFERRED: the throw goal is not yet '
                                'accepted by the bridge; bb/cancel fires on '
                                'acceptance')
            self.get_logger().info(f'bb/cancel_throw: {response.message}')
            return response
        if not self._send_bb_cancel('requested'):
            response.success = False
            response.message = ('bb/cancel unavailable (teensy_bridge_node '
                                'down?) -- a pending throw will still fire')
            self.get_logger().error(f'bb/cancel_throw: {response.message}')
            return response
        response.success = True
        response.message = ('cancel sent (bb/cancel); the verdict follows in '
                            "ball_butler_node's log")
        return response

    def _send_bb_cancel(self, why: str) -> bool:
        """Fire `bb/cancel` asynchronously; False when the service is down."""
        if not self._bb_cancel_cli.service_is_ready():
            return False
        self.get_logger().info(f'Throw cancel sent to the bridge ({why})')
        self._bb_cancel_cli.call_async(Trigger.Request()).add_done_callback(
            self._on_bb_cancel_done)
        return True

    def _on_bb_cancel_done(self, future):
        """The bridge's bb/cancel verdict — ONE line, its own call site per
        severity (Foxy rclpy)."""
        try:
            res = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Throw cancel: bb/cancel call failed ({e})')
            return
        if res.success:
            self.get_logger().info(f'Throw cancel: {res.message}')
        else:
            self.get_logger().error(f'Throw cancel FAILED: {res.message}')

    def _on_throw_result(self, future, target_id: str,
                         release_wall_s: float = 0.0):
        """Firmware terminal outcome (relayed CMD_RESULT) — log it AND relay it.

        The relay carries ``result.message``, whose LEADING TOKEN is the
        ``BallButlerCommandOutcome`` member name (``_bb_outcome_text`` builds it
        as ``NAME (axis=..., detail1=...)``), so a consumer compares against a
        named firmware code rather than pattern-matching a sentence.

        BUG-2: the String ends with `` release_wall_s=<%.6f>`` (the goal's
        absolute release instant, `throw_identity.tag_message`) so a consumer
        can tell WHICH throw the verdict reports; the leading token and the
        text up to it are untouched, and a goal with no release (0) is
        relayed unsuffixed."""
        try:
            result = future.result().result
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Throw result unknown: bb/throw result error ({e})')
            return
        tgt = target_id or 'point'
        try:
            self.throw_outcome_pub.publish(String(
                data=throw_identity.tag_message(result.message, release_wall_s)))
        except Exception as e:  # noqa: BLE001
            # Telemetry only — never let the relay break the result chain.
            self.get_logger().warn(f'bb/throw_outcome publish failed: {e}')
        if result.success:
            # The dispatch line ("Throw at ...") is the operator line; a clean
            # firmware outcome adds nothing, so it is recorded only.
            self.get_logger().debug(f'bb/throw OK for {tgt}: {result.message}')
        else:
            self.get_logger().error(f'Throw at {tgt} NOT thrown: {result.message}')

    # ─────────────────────────────────────────────────────────────────
    # Manual aim: bb/aim (the GUI's editable Yaw/Pitch readouts)
    # ─────────────────────────────────────────────────────────────────

    def _svc_aim(self, req: BallButlerAim.Request,
                 res: BallButlerAim.Response) -> BallButlerAim.Response:
        """bb/aim entry point: run the gate, and say so when it refuses.

        Success stays silent (the GUI renews the aim at 1 Hz); a refusal is one
        throttled WARN so a held-down refusal cannot flood the shell."""
        res = self._aim_impl(req, res)
        if not res.success:
            self.get_logger().warning(
                f'Aim refused: {res.message}', throttle_duration_sec=5.0)
        return res

    def _aim_impl(self, req: BallButlerAim.Request,
                  res: BallButlerAim.Response) -> BallButlerAim.Response:
        """Send BB to (yaw_deg, pitch_deg) — a speed-0 bb/throw goal, i.e. TRACKING.

        Stateless: every call is gated afresh and the HOLD lives in the caller,
        which re-sends to renew it (BB leaves TRACKING and returns pitch to rest 5 s after
        the last aim).  That makes the caller's renewal the lease — a GUI that
        closes or disconnects stops renewing and BB returns pitch on its own, so no pose
        outlives the operator.  The gate is enforced HERE, not only in the
        browser: orchestrator IDLE, BB connected and IDLE/TRACKING (the firmware
        silently drops an aim in any other state), and both angles in range.
        Out-of-range is refused, never clamped — the axis only goes where the
        operator typed.
        """
        res.success = False
        yaw = float(req.yaw_deg)
        pitch = float(req.pitch_deg)

        if self._orch_state != 'IDLE':
            res.message = (f'Manual aim needs the orchestrator IDLE '
                           f'(it is {self._orch_state or "unknown"})')
            return res
        if not self._bb_connected or self._bb_state not in (
                BallButlerStates.IDLE, BallButlerStates.TRACKING):
            state = ('disconnected' if not self._bb_connected
                     else _bb_state_name(self._bb_state))
            res.message = f'Manual aim needs BB IDLE or TRACKING (it is {state})'
            return res
        if not (math.isfinite(yaw)
                and hw.BB_YAW_LIM_MIN_DEG <= yaw <= hw.BB_YAW_LIM_MAX_DEG):
            res.message = (f'Yaw {yaw:g}° outside {hw.BB_YAW_LIM_MIN_DEG:g}–'
                           f'{hw.BB_YAW_LIM_MAX_DEG:g}°; nothing sent')
            return res
        if not (math.isfinite(pitch)
                and hw.BB_PITCH_DEG_MIN <= pitch <= hw.BB_PITCH_DEG_MAX):
            res.message = (f'Pitch {pitch:g}° outside {hw.BB_PITCH_DEG_MIN:g}–'
                           f'{hw.BB_PITCH_DEG_MAX:g}°; nothing sent')
            return res
        if not self._throw_action.server_is_ready():
            res.message = 'bb/throw action server not available'
            return res

        goal = BallButlerThrowCmd.Goal()
        goal.yaw_angle_rad = math.radians(yaw)
        goal.pitch_angle_rad = math.radians(pitch)
        goal.throw_speed = 0.0          # speed 0 = aim/track, no ball leaves
        goal.release_wall_s = 0.0       # an aim has no release (the bridge stamps now)
        goal.suppress_announcement = True
        # Own done-callback, NOT _on_throw_goal_response: an aim renewed at 1 Hz
        # must not publish on bb/throw_outcome, whose consumers read it as a
        # throw's terminal firmware outcome.
        self._throw_action.send_goal_async(goal).add_done_callback(
            self._on_aim_goal_response)

        res.success = True
        res.message = f'Aiming yaw {yaw:.1f}°, pitch {pitch:.1f}°'
        return res

    def _on_aim_goal_response(self, future):
        """Log an aim the bridge refused; success is silent (it renews at 1 Hz)."""
        try:
            goal_handle = future.result()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Aim NOT sent: bb/aim goal send failed ({e})')
            return
        if not goal_handle.accepted:
            self.get_logger().error('Aim REFUSED by the bridge')

    # ─────────────────────────────────────────────────────────────────
    # Single-shot service: bb/throw_at_target
    # ─────────────────────────────────────────────────────────────────

    def _svc_throw_at_target(self, req: BallButlerThrow.Request,
                             res: BallButlerThrow.Response) -> BallButlerThrow.Response:
        # Stage 1: BB calibration must be present.
        if self._bb_position_mm is None:
            res.success = False
            res.message = ('BB calibration not yet received — calibrate from '
                           'the GUI first.')
            self.get_logger().error(f'Throw refused: {res.message}')
            return res

        # Stage 2: resolve the aim point. Either a caller-supplied world-frame point
        # (use_target_point — the Phase-7 reload path, which computes the catch point
        # itself and skips QTM) or a QTM rigid-body lookup by name. Default-zero fields
        # keep every existing target_name caller on the lookup path.
        if req.use_target_point:
            p = req.target_point_global_mm
            x_g, y_g, z_g = float(p.x), float(p.y), float(p.z)
            # Guard the caller-supplied point: a NaN/inf here would flow through
            # world→BB-local + IK into a NaN yaw/pitch/speed command to the firmware.
            # Reject loudly instead — nothing leaves the hand.
            if not all(math.isfinite(v) for v in (x_g, y_g, z_g)):
                res.success = False
                res.message = (
                    f'Non-finite target_point_global_mm '
                    f'({x_g}, {y_g}, {z_g}) — refusing to throw.')
                self.get_logger().error(res.message)
                return res
            target_id = req.target_name or 'point'
        else:
            target = self._target_positions_mm.get(req.target_name)
            if target is None:
                known = sorted(self._target_positions_mm.keys()) or ['<none>']
                res.success = False
                res.message = (
                    f"Target '{req.target_name}' not in latest rigid_body_poses. "
                    f"Known: {', '.join(known)}.")
                self.get_logger().error(f'Throw refused: {res.message}')
                return res
            x_g, y_g, z_g = target
            target_id = req.target_name

        res.target_position_global_mm = Point(x=x_g, y=y_g, z=z_g)

        # Reject if a calibration session is currently driving throws.
        if self._cal_active:
            res.success = False
            res.message = 'Accuracy calibration in progress — cancel it first'
            self.get_logger().error(f'Throw refused: {res.message}')
            return res

        # The aim learner corrects and learns ONLY for a Feed: a caller-supplied
        # point with a real target name (skill_node's request, named after the
        # robot). Never for the GUI's 'Coordinates' throws (or an unnamed
        # 'point'), and never for a named-body lookup, which flies uncorrected
        # so it cannot share (or move) a Feed's key.
        learner_feed = bool(req.use_target_point) and (
            target_id.strip().lower() not in _AIM_LEARNER_EXCLUDED_NAMES)

        # Stages 3-5: world → BB local, aim correction, IK, send command. aim_only
        # commands speed 0 (track/aim geometry only, no ball leaves) — the Phase-7a
        # frame-convention verification fast-path; it also suppresses the throw
        # announcement (no ball => nothing to catch).
        ok, msg, sol, delay_s = self._throw_at_global_point(
            x_g, y_g, z_g,
            target_id=target_id,
            throw_delay_s=req.throw_delay_s,
            throw=not req.aim_only,
            aim_learner=learner_feed,
        )

        x_l = y_l = x_cmd = y_cmd = 0.0
        source = ''
        # Echo back the *commanded* (post-correction: table or learner)
        # BB-local position so callers can see where the solver actually aimed.
        if sol is not None and self._last_aim is not None:
            x_l, y_l, z_l, x_cmd, y_cmd, source = self._last_aim
            res.target_position_bb_local_mm = Point(x=x_cmd, y=y_cmd, z=z_l)
            res.yaw_rad = float(sol.yaw_rad)
            res.pitch_rad = float(sol.pitch_rad)
            res.throw_speed_mps = float(sol.speed_mps)
            res.throw_delay_s = float(delay_s)
            res.predicted_tof_s = float(sol.tof_s)

        res.success = ok
        res.message = msg
        # Distinct call sites per severity: Foxy's rcutils logger caches severity
        # by source line and raises on a flip (the teensy_bridge _set_mpc_active
        # crash, 2026-07-31) — a one-line conditional shares the cache key.
        if ok:
            self.get_logger().info(self._throw_summary(req, x_g, y_g, z_g, target_id,
                                                       x_l, y_l, x_cmd, y_cmd,
                                                       sol, delay_s, source,
                                                       learner_off=(
                                                           learner_feed
                                                           and self._aim_learner is None)))
            self.get_logger().debug(msg)
        else:
            if not all(math.isfinite(v) for v in (x_g, y_g, z_g)):
                msg = f'target position is NaN (not visible to QTM?): {msg}'
            self.get_logger().error(f'Throw refused: {msg}')
        return res

    def _throw_summary(self, req, x_g, y_g, z_g, target_id,
                       x_l, y_l, x_cmd, y_cmd, sol, delay_s,
                       source: str = '', learner_off: bool = False) -> str:
        """The ONE operator line for an accepted throw / aim (log text only)."""
        name = target_id or f'({x_g:.0f}, {y_g:.0f}, {z_g:.0f}) mm'
        dx, dy = x_cmd - x_l, y_cmd - y_l
        corr = ''
        if source and (abs(dx) > 0.5 or abs(dy) > 0.5):
            what = 'aim learner' if source == 'learner' else 'aim correction'
            corr = f' · {what} ({dx:+.0f}, {dy:+.0f}) mm'
        if learner_off:
            corr += ' · aim learner OFF'
        if req.aim_only:
            return (f'Aiming at {name}: yaw {math.degrees(sol.yaw_rad):.1f}°, '
                    f'pitch {math.degrees(sol.pitch_rad):.1f}°{corr}')
        return (f'Throw at {name}: in {delay_s:.1f} s · flight {sol.tof_s:.2f} s · '
                f'{sol.speed_mps:.2f} m/s{corr}')

    def _publish_throw_announcement(self, target_name: str,
                                    target_global_mm: Tuple[float, float, float],
                                    sol: ThrowSolution, delay_s: float,
                                    now: Optional[rclpy.time.Time] = None
                                    ) -> Tuple[float, float]:
        """Publish a ThrowAnnouncement with solver-correct landing geometry.

        Unlike can_node's predict_throw-based announcement (which uses the
        platform default catch height), this uses the solver's actual target z
        and serial-chain-aware ToF — so cone catches are correlated against
        the *actual* expected arrival time at the cone, not when the ball
        would have crossed the platform catch plane.
        """
        x_g, y_g, z_g = target_global_mm

        # Velocity at release (in world frame).  The solver yaws in BB local
        # frame; convert to world by adding yaw_offset.
        world_yaw = sol.yaw_rad + self._bb_yaw_offset_rad
        cos_p = math.cos(sol.pitch_rad)
        sin_p = math.sin(sol.pitch_rad)
        v_mmps = sol.speed_mps * 1000.0
        vx = v_mmps * cos_p * math.cos(world_yaw)
        vy = v_mmps * cos_p * math.sin(world_yaw)
        vz = v_mmps * sin_p
        # Landing velocity: horizontal unchanged, vertical decays under g.
        vz_land = vz - _G_MMPS2 * sol.tof_s

        # BB_RELEASE_PUSH_LAG_S / BB_FLIGHT_BIAS_S (defined above): correct the
        # announced throw_time/landing_time by the measured release-push and
        # residual-flight biases so a consumer's schedule is built against the
        # ball's true expected timing, not the bare command/physics instants.
        # `sol.tof_s` itself (ann.predicted_tof_sec below) is left as the raw
        # solver prediction -- only the two derived clock fields move.
        # `now` is the instant the goal's absolute release was computed from
        # (_throw_at_global_point), so the announcement and the release share it.
        if now is None:
            now = self.get_clock().now()
        throw_time = now + rclpy.time.Duration(
            seconds=delay_s + BB_RELEASE_PUSH_LAG_S)
        landing_time = throw_time + rclpy.time.Duration(
            seconds=sol.tof_s + BB_FLIGHT_BIAS_S)

        ann = ThrowAnnouncement()
        ann.header.stamp = now.to_msg()
        ann.header.frame_id = 'world'
        ann.thrower_name = 'ball_butler'
        # BUG-94: the ball starts at the RELEASE POINT (bb_release_state, the
        # single source of truth the solver's Landing already uses), not at the
        # calibrated BB origin; at the Feed aim that is ~179 mm away. The
        # velocity above is the release velocity, so the two now agree.
        try:
            release_mm, _ = bb_release_state(
                sol.yaw_rad, sol.pitch_rad, sol.speed_mps,
                self._bb_position_mm, self._bb_yaw_offset_rad)
        except Exception as exc:  # fall back to the old origin, warn once
            release_mm = tuple(self._bb_position_mm)
            if not self._warned_release_fallback:
                self._warned_release_fallback = True
                self.get_logger().warning(
                    f'bb_release_state failed ({exc!r}); announcing the BB '
                    'origin as the ball start (BUG-94 fallback)')
        ann.initial_position = Point(x=float(release_mm[0]),
                                     y=float(release_mm[1]),
                                     z=float(release_mm[2]))
        ann.initial_velocity = Vector3(x=vx, y=vy, z=vz)
        ann.target_id = target_name
        ann.throw_time = throw_time.to_msg()
        ann.predicted_tof_sec = float(sol.tof_s)
        ann.landing_position = Point(x=x_g, y=y_g, z=z_g)
        ann.landing_velocity = Vector3(x=vx, y=vy, z=vz_land)
        ann.landing_time = landing_time.to_msg()

        self.throw_announcement_pub.publish(ann)
        return throw_time.nanoseconds * 1e-9, landing_time.nanoseconds * 1e-9

    # ─────────────────────────────────────────────────────────────────
    # Accuracy-calibration session
    # ─────────────────────────────────────────────────────────────────

    def _svc_start_accuracy_calibration(self, request, response):
        if self._cal_active:
            response.success = False
            response.message = 'Accuracy calibration already in progress'
            self.get_logger().error(f'Accuracy calibration not started: {response.message}')
            return response
        if self._bb_position_mm is None:
            response.success = False
            response.message = 'BB calibration not yet received — calibrate first'
            self.get_logger().error(f'Accuracy calibration not started: {response.message}')
            return response

        center = tuple(self.get_parameter('calib_grid_center_mm').value)
        size = tuple(self.get_parameter('calib_grid_size_mm').value)
        divisions = tuple(int(d) for d in
                          self.get_parameter('calib_grid_divisions').value)
        throws_per_cell = int(self.get_parameter('calib_throws_per_cell').value)
        seed = int(self.get_parameter('calib_random_seed').value)

        targets = generate_grid_targets(center, size, divisions)

        # Pre-filter for reachability so we don't waste time mid-session.
        reachable: list[Tuple[int, Tuple[float, float, float]]] = []
        skipped: list[Tuple[int, Tuple[float, float, float], str]] = []
        for idx, t in enumerate(targets):
            x_l, y_l, z_l = global_to_bb_local(
                *t,
                bb_position_mm=self._bb_position_mm,
                yaw_offset_rad=self._bb_yaw_offset_rad,
            )
            x_cmd, y_cmd = self._apply_aim_correction(x_l, y_l)
            try:
                solve_throw_local(x_cmd, y_cmd, z_l)
            except ValueError as e:
                skipped.append((idx, t, str(e)))
                continue
            reachable.append((idx, t))

        if not reachable:
            response.success = False
            response.message = (
                f'All {len(targets)} grid targets unreachable — '
                f'check geometry / limits / BB calibration'
            )
            self.get_logger().error(f'Accuracy calibration not started: {response.message}')
            return response

        # Build randomised schedule (throws_per_cell × each reachable cell).
        schedule: list[Tuple[int, Tuple[float, float, float]]] = []
        for cell_idx, t in reachable:
            schedule.extend([(cell_idx, t)] * throws_per_cell)
        rng = random.Random(seed)
        rng.shuffle(schedule)

        # Persist a metadata JSON for the analysis script.
        session_dir = Path(self.get_parameter('calib_session_dir').value)
        session_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime('%Y-%m-%d_%H-%M-%S')
        self._cal_session_path = session_dir / f'accuracy_session_{stamp}.json'
        metadata = {
            'timestamp': stamp,
            'seed': seed,
            'grid_center_mm': list(center),
            'grid_size_mm': list(size),
            'grid_divisions': list(divisions),
            'throws_per_cell': throws_per_cell,
            'n_targets_total': len(targets),
            'n_targets_reachable': len(reachable),
            'n_throws_scheduled': len(schedule),
            'bb_mocap_position_mm': list(self._bb_position_mm),
            'bb_yaw_offset_rad': float(self._bb_yaw_offset_rad),
            'aim_correction_loaded': self._aim_correction_matrix is not None,
            'aim_correction_source': self._aim_correction_source,
            'skipped_targets': [
                {'cell_idx': i, 'target_mm': list(t), 'reason': r}
                for i, t, r in skipped
            ],
            'schedule': [
                {'throw_idx': k, 'cell_idx': ci, 'target_mm': list(t)}
                for k, (ci, t) in enumerate(schedule)
            ],
        }
        with open(self._cal_session_path, 'w') as f:
            json.dump(metadata, f, indent=2)

        self._cal_throws = schedule
        self._cal_idx = 0
        self._cal_active = True
        self._cal_cancelled = False
        self._cal_phase = self._CAL_PHASE_IDLE
        self._publish_accuracy_calibration_active()

        self.get_logger().info(
            f'Accuracy calibration starting: {len(schedule)} throws to '
            f'{len(reachable)}/{len(targets)} reachable cells'
        )
        self.get_logger().debug(
            f'Accuracy calibration seed={seed}, metadata: {self._cal_session_path}')
        if skipped:
            self.get_logger().warning(
                f'{len(skipped)} unreachable targets skipped (see session metadata)'
            )

        self._aim_at_current_calibration_throw()

        response.success = True
        response.message = (
            f'Accuracy calibration started: {len(schedule)} throws. '
            f'Metadata at {self._cal_session_path}'
        )
        return response

    def _svc_cancel_accuracy_calibration(self, request, response):
        if not self._cal_active:
            response.success = False
            response.message = 'No accuracy calibration in progress'
            self.get_logger().error(f'Cancel ignored: {response.message}')
            return response
        self._cal_cancelled = True
        completed = self._cal_idx
        total = len(self._cal_throws)
        self._stop_calibration()
        response.success = True
        response.message = f'Cancelled after {completed}/{total} throws'
        self.get_logger().info(response.message)
        return response

    def _aim_at_current_calibration_throw(self) -> None:
        if self._cal_cancelled or not self._cal_active:
            return
        if self._cal_idx >= len(self._cal_throws):
            self._complete_calibration()
            return

        cell_idx, (x_g, y_g, z_g) = self._cal_throws[self._cal_idx]
        self.get_logger().info(
            f'Calibration throw {self._cal_idx + 1}/{len(self._cal_throws)} '
            f'(cell {cell_idx}): aiming at ({x_g:.0f}, {y_g:.0f}, {z_g:.0f}) mm'
        )

        ok, msg, _sol, _delay = self._throw_at_global_point(
            x_g, y_g, z_g,
            target_id=f'cell_{cell_idx}',
            throw=False,  # aim only; firmware throw happens once position settles
        )
        if not ok:
            self.get_logger().error(
                f'Calibration throw {self._cal_idx + 1} skipped: {msg}'
            )
            # Skip this throw rather than abort the whole session.
            self._cal_idx += 1
            self._aim_at_current_calibration_throw()
            return

        self._cal_phase = self._CAL_PHASE_AWAITING_POSITION
        self._cal_position_reached_t = None
        self._start_calibration_keepalive()

    def _start_calibration_keepalive(self) -> None:
        """Re-send aim commands periodically to dodge firmware tracking timeout."""
        self._stop_calibration_keepalive()
        interval = float(
            self.get_parameter('calib_tracking_keepalive_s').value)
        self._cal_keepalive_timer = self.create_timer(
            interval, self._calibration_keepalive_tick)

    def _stop_calibration_keepalive(self) -> None:
        if self._cal_keepalive_timer is not None:
            self._cal_keepalive_timer.cancel()
            self._cal_keepalive_timer = None

    def _calibration_keepalive_tick(self) -> None:
        if (self._cal_phase != self._CAL_PHASE_AWAITING_POSITION
                or self._cal_cancelled
                or self._cal_idx >= len(self._cal_throws)):
            self._stop_calibration_keepalive()
            return
        cell_idx, (x_g, y_g, z_g) = self._cal_throws[self._cal_idx]
        self._throw_at_global_point(
            x_g, y_g, z_g,
            target_id=f'cell_{cell_idx}',
            throw=False,
        )

    def _execute_calibration_throw(self) -> None:
        if self._cal_cancelled or not self._cal_active:
            return
        self._stop_calibration_keepalive()

        cell_idx, (x_g, y_g, z_g) = self._cal_throws[self._cal_idx]
        delay_s = float(self.get_parameter('calib_throw_delay_s').value)
        ok, msg, _sol, _delay = self._throw_at_global_point(
            x_g, y_g, z_g,
            target_id=f'cell_{cell_idx}',
            throw_delay_s=delay_s,
            throw=True,
        )
        if not ok:
            self.get_logger().error(f'Calibration throw failed: {msg}')
        self._cal_idx += 1
        self._cal_phase = self._CAL_PHASE_WAITING_RELOAD
        self._cal_reload_heartbeats = 0

    def _handle_calibration_heartbeat(self, msg: BallButlerHeartbeat) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9

        if self._cal_phase == self._CAL_PHASE_AWAITING_POSITION:
            # If BB drops to IDLE we lost tracking — re-aim.
            if msg.state == BallButlerStates.IDLE:
                self.get_logger().warning(
                    'BB returned to IDLE while awaiting position; re-aiming'
                )
                self._aim_at_current_calibration_throw()
                return

            yaw_tol = float(self.get_parameter('calib_yaw_tolerance_deg').value)
            pitch_tol = float(self.get_parameter('calib_pitch_tolerance_deg').value)
            reached = (
                abs(msg.yaw_deg - self._last_commanded_yaw_deg) <= yaw_tol
                and abs(msg.pitch_deg - self._last_commanded_pitch_deg) <= pitch_tol
            )
            if reached:
                if self._cal_position_reached_t is None:
                    self._cal_position_reached_t = now
                elif (now - self._cal_position_reached_t
                      >= float(self.get_parameter('calib_settle_time_s').value)):
                    self._execute_calibration_throw()
            else:
                self._cal_position_reached_t = None

        elif self._cal_phase == self._CAL_PHASE_WAITING_RELOAD:
            if msg.state == BallButlerStates.RELOADING:
                self._cal_reload_heartbeats += 1
                return
            min_reloads = int(
                self.get_parameter('calib_min_reload_heartbeats').value)
            if self._cal_reload_heartbeats < min_reloads:
                return
            if msg.state not in (BallButlerStates.RELOADING,
                                 BallButlerStates.THROWING):
                if self._cal_idx >= len(self._cal_throws):
                    self._complete_calibration()
                else:
                    self._aim_at_current_calibration_throw()

    def _publish_accuracy_calibration_active(self) -> None:
        """Latch whether an accuracy-calibration session runs. Never raises."""
        try:
            msg = Bool()
            msg.data = bool(self._cal_active)
            self.accuracy_calibration_active_pub.publish(msg)
        except Exception as exc:  # noqa: BLE001 -- a status never stops a session
            self.get_logger().warning(
                f'bb/accuracy_calibration_active publish failed: {exc}')

    def _complete_calibration(self) -> None:
        self.get_logger().info(
            f'Accuracy calibration COMPLETE: {self._cal_idx} throws done'
        )
        self.get_logger().debug(f'Accuracy calibration metadata: {self._cal_session_path}')
        self._stop_calibration()

    def _stop_calibration(self) -> None:
        self._stop_calibration_keepalive()
        self._cal_active = False
        self._publish_accuracy_calibration_active()
        self._cal_phase = self._CAL_PHASE_IDLE
        self._cal_throws = []
        self._cal_idx = 0
        self._cal_position_reached_t = None
        self._cal_reload_heartbeats = 0


    def destroy_node(self):
        # Foxy destroys the node before the ActionClient is garbage-collected,
        # which prints "Exception ignored in ActionClient.__del__ ... InvalidHandle"
        # at Ctrl-C. Destroy the client first; a second call is harmless.
        action = getattr(self, '_throw_action', None)
        if action is not None:
            self._throw_action = None
            try:
                action.destroy()
            except Exception:  # noqa: BLE001
                pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = BallButlerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
