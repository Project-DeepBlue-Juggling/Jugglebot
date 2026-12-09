"""ROS2 wrapper for the tracking/ subpackage.

Subscribes to:
  - mocap_data (MocapDataMulti) — ALL mocap markers at ~200 Hz
    (labelled and unlabelled; the matcher excludes the robot's own bodies)
  - throw_announcements (ThrowAnnouncement) — Ball Butler throw events
  - rigid_body_poses (RigidBodyPoses) — the Platform pose, for the trapped-marker WARN
  - hand_telemetry (HandTelemetryMessage) — the Hand position, for the same WARN

Publishes:
  - balls (BallStateArray) — all tracked balls at mocap rate
"""

import math
import time

import rclpy
from rclpy.logging import LoggingSeverity
from rclpy.node import Node

import numpy as np

from rcl_interfaces.msg import SetParametersResult

from jugglebot_interfaces.msg import (
    HandTelemetryMessage,
    MocapDataMulti,
    RigidBodyPoses,
    ThrowAnnouncement,
    BallStateArray,
    BallState,
    HumanThrowEvent,
    HumanThrowTruth,
)
from geometry_msgs.msg import Point, PoseStamped, Vector3, Vector3Stamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from builtin_interfaces.msg import Time

import jugglebot.hardware_config as hw
from jugglebot.motion import blas_threads
from jugglebot.motion.skills import sites
from jugglebot.tracking.matcher import BallTracker, parse_label_prefixes
from jugglebot.tracking.ball import TERMINAL_STATUSES
from jugglebot.tracking.ballistics import GRAVITY_MMPS2
from jugglebot.tracking.ball import Ball
from jugglebot.tracking.human_throw_event import (
    HumanThrowEvent as _EmitterEvent,
    HumanThrowEventConfig,
    HumanThrowEventEmitter,
)
from jugglebot.tracking import trapped_ball
from jugglebot.tracking.crossing_truth import TruthCollector
from jugglebot.ball_possession import announced_source, require_identity_fields
from jugglebot.robot_frame import RobotFrame


class BallTrackerNode(Node):
    def __init__(self):
        super().__init__('ball_tracker_node')
        # Every published track carries its announcement's (source,
        # throw_time) — the two-ball association key. An un-rebuilt
        # jugglebot_interfaces would make `_ball_to_msg` raise on the first
        # publish; refuse here, once, with the fix in the message.
        require_identity_fields(BallState)
        # Detail lines (per-throw announcements, config dump) log at DEBUG; no
        # .debug( call here is per-frame.
        self.get_logger().set_level(LoggingSeverity.DEBUG)

        # The catch plane the tracker predicts landings AT — the skill stack's
        # ONE definition (`motion.skills.sites.CATCH_CUP_Z_MM`, plan §
        # "Owner decisions" 2026-09-13), imported rather than restated so this
        # node and every skill terminal aimed at a CATCH agree on the same
        # number by construction. Was the hand-computed
        # `GEOM_INITIAL_HEIGHT_MM + JB_OP_DEFAULT_ACTIVE_Z_MM +
        # HAND_CATCH_OFFSET_MM` (809.08 mm at the time; 812.98 mm since the
        # 2026-09-27 kinematic calibration) until this change — the FSM's own
        # catch plane moves with it (accepted by the owner; R4 re-points the
        # coordinator's copies at this same definition, plan § "Key
        # architectural boundaries").
        #
        # Phase 3 (bb-calibration-one-attempt): that number is a ROBOT-FRAME
        # height. The tracker itself stays in the mocap (world) frame -- gravity
        # is along world -z there -- so the plane it is handed is the WORLD z of
        # the robot-frame point (0, 0, z_robot), from the latched `robot_frame`
        # topic (see `_on_robot_frame`). Declared parameter `landing_z_mm` (the
        # robot-frame z) overrides the config default.
        self.declare_parameter('landing_z_mm', float(sites.CATCH_CUP_Z_MM))
        self._landing_z_robot = float(
            self.get_parameter('landing_z_mm').value)
        # Before any `robot_frame` arrives the plane is the robot-frame number
        # itself (identity transform) -- today's behaviour.
        self._landing_z = self._landing_z_robot
        self._robot_frame = None

        # R5 (brief_S.md step 2, 2026-09-30): a declared node parameter, not
        # just the config default baked into the constructor -- the R5 lob
        # block (an un-announced human throw feeding two-ball columns) needs
        # the runsheet to turn this on for one block without a relaunch
        # (`ros2 param set .../ball_tracker_node detect_human_throws true`),
        # and off again after. Config default unchanged (`hw.
        # TRACKING_DETECT_HUMAN_THROWS`, False) -- an un-set launch tracks
        # exactly as before this parameter existed.
        self.declare_parameter('detect_human_throws',
                               bool(hw.TRACKING_DETECT_HUMAN_THROWS))
        detect_human_throws = bool(
            self.get_parameter('detect_human_throws').value)

        # FEAT-27 (2026-11-26): gravity's horizontal part in the Mocap world
        # frame, mm/s^2, for the Fit and every published landing. Config
        # default is the measured [43.0, 83.0] since 2026-11-27 ([0, 0] is the
        # pre-FEAT-27 Tracker bit for bit); a declared parameter so a Sitting
        # can A/B it without a relaunch: `ros2 param set /ball_tracker_node
        # gravity_world_xy_mmps2 "[0.0, 0.0]"` (and "[43.0, 83.0]" back).
        self.declare_parameter(
            'gravity_world_xy_mmps2',
            [float(v) for v in hw.TRACKING_GRAVITY_WORLD_XY_MMPS2])
        gravity_xy = _gravity_xy_or_none(
            self.get_parameter('gravity_world_xy_mmps2').value)
        if gravity_xy is None:
            raise ValueError(
                'gravity_world_xy_mmps2 must be two finite numbers, got %r'
                % (self.get_parameter('gravity_world_xy_mmps2').value,))

        # BUG-92: Ball Butler frame box; min > max on either axis disables it.
        hx = (float(hw.TRACKING_HUMAN_THROW_EXCLUSION_X_MIN_MM),
              float(hw.TRACKING_HUMAN_THROW_EXCLUSION_X_MAX_MM))
        hz = (float(hw.TRACKING_HUMAN_THROW_EXCLUSION_Z_MIN_MM),
              float(hw.TRACKING_HUMAN_THROW_EXCLUSION_Z_MAX_MM))
        human_throw_box = (
            (hx[0], hx[1], hz[0], hz[1])
            if hx[0] <= hx[1] and hz[0] <= hz[1] else None)

        self._tracker = BallTracker(
            dt=hw.TRACKING_MOCAP_DT_S,
            landing_z=self._landing_z,
            match_threshold_base_mm=hw.TRACKING_MATCH_THRESHOLD_BASE_MM,
            parabolic_min_frames=hw.TRACKING_MIN_MATCHES_TO_CONFIRM,
            # 15 frames ~ 50 ms: mocap_node publishes every QTM frame (~300/s)
            # since 2026-10-10 (logbook 2026-10-10-mocap-frame-queue); 10 frames
            # meant ~50 ms at the old ~200 msgs/s and would now be ~33 ms.
            missed_frames_to_lose=15,
            max_frames_without_measurement=hw.TRACKING_MAX_FRAMES_WITHOUT_MEASUREMENT,
            process_noise=hw.TRACKING_PROCESS_NOISE,
            measurement_noise=hw.TRACKING_MEASUREMENT_NOISE,
            announced_gate_mm=hw.TRACKING_ANNOUNCED_GATE_MM,
            excluded_label_prefixes=parse_label_prefixes(
                hw.TRACKING_EXCLUDED_LABEL_PREFIXES),
            detect_human_throws=detect_human_throws,
            human_throw_exclusion_box=human_throw_box,
            human_throw_min_start_z_mm=float(hw.TRACKING_HUMAN_THROW_MIN_START_Z_MM),
            flight_fit_min_samples=hw.TRACKING_FLIGHT_FIT_MIN_SAMPLES,
            flight_fit_residual_mm=hw.TRACKING_FLIGHT_FIT_RESIDUAL_MM,
            flight_fit_freeze_above_plane_mm=hw.TRACKING_FLIGHT_FIT_FREEZE_ABOVE_PLANE_MM,
            gravity_world_xy_mmps2=gravity_xy,
            # One DEBUG line per announced-ball confirmation / demotion
            # (matcher, 2026-10-14): python-logging DEBUG does not reach
            # launch.log under rclpy, the node's own logger does.
            debug_log=self.get_logger().debug,
        )
        # Live-updatable (mirrors `teensy_bridge_node`'s
        # `hand_torque_ff_gain` pattern, `_on_set_parameters`): the tracker's
        # own flag is a plain mutable attribute (`BallTracker.
        # detect_human_throws`), so a later `ros2 param set` takes effect on
        # the next mocap frame with no node restart.
        self.add_on_set_parameters_callback(self._on_set_parameters)

        # Subscribers
        self._mocap_sub = self.create_subscription(
            MocapDataMulti, 'mocap_data', self._on_mocap, 10)
        # Live WARN for a marker dwelling under the Hand (FEAT-50, log-only;
        # logic in tracking/trapped_ball.py). Needs the Platform pose and the
        # Hand position; either missing/stale -> the detector idles.
        self._trapped = trapped_ball.OnlineDwellDetector()
        self._trapped_n = 0
        self._trapped_pose = None
        self._trapped_pose_mono = None
        self._trapped_hand_rev = None
        self._trapped_hand_mono = None
        self._trapped_err_logged = False
        self._poses_sub = self.create_subscription(
            RigidBodyPoses, 'rigid_body_poses', self._on_rigid_body_poses, 10)
        self._hand_sub = self.create_subscription(
            HandTelemetryMessage, 'hand_telemetry', self._on_hand_telemetry, 10)
        self._announcement_sub = self.create_subscription(
            ThrowAnnouncement, 'throw_announcements', self._on_announcement, 10)
        # mocap_node's latched robot-frame fit (TRANSIENT_LOCAL depth 1).
        self._robot_frame_sub = self.create_subscription(
            PoseStamped, 'robot_frame', self._on_robot_frame,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # FEAT-27: mocap_node's latched plumb-line vector (plumb_line_monitor.py;
        # published when a vector is adopted or the owner accepts one, and at its
        # start-up from the last accepted record). `plumb_line_gravity` False
        # ignores it (the Sitting's on/off arms); a later `ros2 param set
        # gravity_world_xy_mmps2` still wins (last writer).
        # The state comes BEFORE the declare: rclpy runs the set-parameters
        # callback inside declare_parameter, and _on_plumb_toggle reads it
        # (the Tracker died at start-up on 2026-11-29 with the order reversed).
        self._plumb_pending = None              # (gx, gy) waiting for a frame with no flight in progress
        self._pending_label = ''                # what the INFO line says it came from
        self._plumb_last = None                 # last VALID plumb vector, kept while the bool is False
        self.declare_parameter('plumb_line_gravity', True)
        self._plumb_gravity_sub = self.create_subscription(
            Vector3Stamped, 'plumb_line/gravity_world_xy', self._on_plumb_gravity,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.get_logger().debug(
            "landing plane: no robot_frame yet, using robot z "
            f"{self._landing_z_robot:.1f} mm as world z (identity)")

        # Publisher
        self._balls_pub = self.create_publisher(BallStateArray, 'balls', 10)

        # PWAY-11 P1: the Human Throw event. The publisher always exists (idle);
        # the emitter exists only while `detect_human_throws` is true and is
        # dropped when it goes false, so a re-enable starts from clean state.
        # D1/D2 values are node parameters (defaults = HumanThrowEventConfig,
        # the PROPOSED owner decisions), read once at construction.
        cfg = HumanThrowEventConfig()
        self.declare_parameter('human_throw_min_start_speed_mm_s',
                               float(cfg.min_start_speed_mm_s))
        self.declare_parameter('human_throw_min_start_vz_mm_s',
                               float(cfg.min_start_vz_mm_s))
        self.declare_parameter('human_throw_max_start_horizontal_mm_s',
                               float(cfg.max_start_horizontal_mm_s))
        self.declare_parameter('human_throw_event_rms_mm', float(cfg.rms_mm))
        self.declare_parameter('human_throw_event_stable_mm', float(cfg.stable_mm))
        self.declare_parameter('human_throw_event_stable_gap_ms',
                               float(cfg.stable_gap_ms))
        self.declare_parameter('human_throw_event_stable_time_ms',
                               float(cfg.stable_time_ms))
        self.declare_parameter('human_throw_event_refine_mm', float(cfg.refine_mm))
        self.declare_parameter('human_throw_event_refine_ms', float(cfg.refine_ms))
        self._human_pub = self.create_publisher(
            HumanThrowEvent, 'human_throws', 10)
        self._human_emitter = None
        # I-LEARN-3 (learned human Catch, Unit 2): each served human Throw's
        # true Catch-plane crossing from its RAW matched markers, published
        # once per flight on `human_throw_truth` for skill_node's rows. Log
        # only for the robot: nothing here changes /balls or /human_throws.
        self._human_truth_pub = self.create_publisher(
            HumanThrowTruth, 'human_throw_truth', 10)
        self._human_truth = TruthCollector()
        self._human_truth_failed = False
        # (track id -> flight_seq) in the air when the flag was last turned on:
        # those flights are stale to a fresh emitter and are never served.
        self._human_stale_flights = {}

        # Frame-stamp source tracking (2026-09-20, see _on_mocap): each of
        # these two transitions logs exactly ONCE, ever — not once per
        # occurrence — so a flapping clock sync doesn't spam the log.
        self._mocap_stamp_announced = False  # logged "stamped at the source"
        self._mocap_fallback_announced = False  # logged the fall-back warning
        self._mocap_had_stamps = False  # currently/ever in the stamped regime

        # The launch caps this node's OpenBLAS pool to one thread (2026-10-28,
        # BUG-21: the uncapped pool cost 148 % of a core live for 6x6 / (n, 2)
        # work). The cap has to be set before numpy is imported, so all this
        # can do is read back whether it landed and WARN if it did not.
        self._blas_threads, self._blas_source = blas_threads.check_blas_threads(
            self.get_logger(), 'ball_tracker_node')

        self.get_logger().info(
            f"Ball tracker up (landing plane z={self._landing_z:.0f} mm, "
            f"detect_human_throws={detect_human_throws}, "
            f"gravity_world_xy=({gravity_xy[0]:.1f}, {gravity_xy[1]:.1f}) mm/s^2, "
            f"human_throw_exclusion_box(x,z mm)={human_throw_box}, "
            f"human_throw_min_start_z={hw.TRACKING_HUMAN_THROW_MIN_START_Z_MM:.0f} mm, "
            f"{blas_threads.format_blas_short(self._blas_threads)})")
        self.get_logger().debug(
            f"BallTrackerNode ready: landing_z={self._landing_z:.1f}mm, "
            f"dt={hw.TRACKING_MOCAP_DT_S*1000:.1f}ms, "
            f"announced_gate={hw.TRACKING_ANNOUNCED_GATE_MM:.0f}mm, "
            f"excluded_labels={parse_label_prefixes(hw.TRACKING_EXCLUDED_LABEL_PREFIXES)}, "
            f"detect_human_throws={bool(hw.TRACKING_DETECT_HUMAN_THROWS)}, "
            f"flight_fit(min_samples={hw.TRACKING_FLIGHT_FIT_MIN_SAMPLES}, "
            f"residual={hw.TRACKING_FLIGHT_FIT_RESIDUAL_MM:.0f}mm, "
            f"freeze_above_plane={hw.TRACKING_FLIGHT_FIT_FREEZE_ABOVE_PLANE_MM:.0f}mm)")

    def _on_announcement(self, msg: ThrowAnnouncement):
        """Handle throw announcement from Ball Butler."""
        # Extract throw time
        throw_time = msg.throw_time.sec + msg.throw_time.nanosec * 1e-9
        current_time = self.get_clock().now().nanoseconds * 1e-9
        if throw_time < 1.0:
            throw_time = current_time  # Immediate throw

        initial_position = np.array([
            msg.initial_position.x,
            msg.initial_position.y,
            msg.initial_position.z,
        ])
        initial_velocity = np.array([
            msg.initial_velocity.x,
            msg.initial_velocity.y,
            msg.initial_velocity.z,
        ])

        # Pre-computed landing state from announcement
        landing_pos = np.array([
            msg.landing_position.x,
            msg.landing_position.y,
            msg.landing_position.z,
        ])
        landing_vel = np.array([
            msg.landing_velocity.x,
            msg.landing_velocity.y,
            msg.landing_velocity.z,
        ])
        landing_time_s = msg.landing_time.sec + msg.landing_time.nanosec * 1e-9

        # Destination comes from the announcement's target_id field.
        # Ball Butler sets this when throwing to a specific robot.
        # Empty target_id = unassigned (won't be caught).
        destination = msg.target_id if msg.target_id else ""

        ball_id = self._tracker.handle_announcement(
            initial_position=initial_position,
            initial_velocity=initial_velocity,
            throw_time=throw_time,
            source=announced_source(msg.thrower_name),
            destination=destination,
            landing_position=landing_pos if landing_time_s > 0 else None,
            landing_velocity=landing_vel if landing_time_s > 0 else None,
            landing_time=landing_time_s if landing_time_s > 0 else None,
        )

        delay = throw_time - current_time
        self.get_logger().debug(
            f"Ball {ball_id} announced by '{msg.thrower_name}', "
            f"throw in {delay:.2f}s")

    def _on_mocap(self, msg: MocapDataMulti):
        """Process mocap frame: forward EVERY marker to the tracker, publish.

        Every marker in the frame goes through — labelled and unlabelled alike
        — with its label alongside, and the matcher drops the ones belonging to
        the robot's own rigid bodies (`BallTracker.eligible_markers`).

        This node used to forward only markers with an EMPTY label. That
        silently blinded the tracker whenever the mocap system labelled the
        ball, which it does routinely: on 2026-09-15 QTM's AIM model claimed
        the flying ball as `Ball Butler - 1` on all 13 self-tosses (rising
        717 -> 1491 mm on armA-050, 716 -> 2002 mm on armA-090), so ZERO balls
        were ever CONFIRMED and every catch ended `NO_LANDING`. Which label
        QTM picks is a property of its model file, not of the ball, so the
        tracker must not depend on it.

        The frame is stamped at CALLBACK time only as a fallback. Measured
        2026-09-20 on bag ~/Desktop/rosbags/2026-09-18_16-16-17: under
        sitting load this callback runs late and unevenly, jittering the
        ballistic fit's sample times enough (10 ms -> 30 mm at 3 m/s, past
        the fit's 12 mm residual gate) that the fit never converges — 34/60
        throws in that bag left the learner no row. `msg.stamp` carries the
        QTM frame time through `MocapInterface`'s QTM<->ROS offset
        instead, so the fit sees the time the frame was actually captured
        at, not when this callback happened to run.
        """
        stamp_ns = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
        if stamp_ns != 0:
            current_time = stamp_ns * 1e-9
            if not self._mocap_stamp_announced:
                self._mocap_stamp_announced = True
                self.get_logger().debug("mocap frames stamped at the source")
            self._mocap_had_stamps = True
        else:
            current_time = self.get_clock().now().nanoseconds * 1e-9
            if self._mocap_had_stamps and not self._mocap_fallback_announced:
                self._mocap_fallback_announced = True
                self.get_logger().warning(
                    "mocap frame stamp fell back to callback time "
                    "(QTM clock sync not established)")

        markers = []
        labels = []
        for data in msg.markers:
            markers.append(np.array([
                data.position.x,
                data.position.y,
                data.position.z,
            ]))
            labels.append(data.label or "")

        # Run tracker
        balls = self._tracker.process_frame(markers, current_time, labels)
        if self._plumb_pending is not None:
            self._apply_plumb_pending()

        if self._tracker.detect_human_throws:
            self._publish_human_throws(balls, current_time)
        elif self._human_emitter is not None:
            self._human_emitter = None
            self._human_stale_flights = {}
            self._human_truth = TruthCollector()

        self._check_trapped(markers, labels, current_time)

        # Publish all active balls
        if balls:
            out = BallStateArray()
            for ball in balls:
                ball_msg = self._ball_to_msg(ball)
                if ball_msg is not None:
                    out.balls.append(ball_msg)
            if out.balls:
                self._balls_pub.publish(out)

    def _on_plumb_gravity(self, msg: Vector3Stamped):
        """The plumb line's horizontal gravity (mm/s^2, Mocap frame; z ignored).

        Applied through the same Tracker call as the live parameter path, but
        only while no ball is being fitted: `set_gravity_world_xy` also rewrites
        the Fit of every flight in progress (a step in that flight's estimate),
        so a vector that arrives mid-flight waits for the next frame with no
        flight in progress. The ROS parameter is NOT rewritten (that would
        re-enter the set-parameters callback): `ros2 param get
        gravity_world_xy_mmps2` shows the launch value; the INFO line below is
        the record of what is in force. The Tracker's own value is the truth.
        """
        g = _gravity_xy_or_none((msg.vector.x, msg.vector.y))
        if g is None or math.hypot(g[0], g[1]) > _PLUMB_GRAVITY_CAP_MMPS2:
            self.get_logger().warn(
                f"plumb line gravity ({msg.vector.x}, {msg.vector.y}) ignored: not two finite "
                f"numbers under the {_PLUMB_GRAVITY_CAP_MMPS2:.0f} mm/s^2 (21 mrad) sanity cap; "
                f"keeping ({self._tracker.gravity_world_xy_mmps2[0]:.1f}, "
                f"{self._tracker.gravity_world_xy_mmps2[1]:.1f})")
            return
        self._plumb_last = g                    # kept even while plumb_line_gravity is False
        if not bool(self.get_parameter('plumb_line_gravity').value):
            return
        self._plumb_pending, self._pending_label = g, 'plumb line; FEAT-27'
        self._apply_plumb_pending()

    def _flight_in_progress(self) -> bool:
        """Whether any not-yet-terminal ball has a flight Fit (cheap: one dict
        lookup per active ball)."""
        fits = self._tracker.flight_fits
        return any(b.id in fits and b.status not in TERMINAL_STATUSES
                   for b in self._tracker.active_balls)

    def _apply_plumb_pending(self):
        g = self._plumb_pending
        if g is None or self._flight_in_progress():
            return
        label = self._pending_label
        self._plumb_pending = None
        if g == tuple(self._tracker.gravity_world_xy_mmps2):
            return
        self._tracker.set_gravity_world_xy(g[0], g[1])
        self.get_logger().info(
            f"gravity_world_xy_mmps2 -> ({g[0]:.1f}, {g[1]:.1f}) ({label})")

    def _on_plumb_toggle(self, enabled: bool, restore_xy):
        """``plumb_line_gravity`` changed at run time. False: put the
        ``gravity_world_xy_mmps2`` parameter value back in force (the kept plumb
        vector stays remembered). True: re-apply the kept plumb vector. Both go
        through the pending mechanism, so a flight in progress finishes on the
        vector it started with. With no plumb vector ever received this is a
        no-op (the Tracker still holds the parameter value: launch behaviour)."""
        if self._plumb_last is None:
            return
        if enabled:
            self._plumb_pending, self._pending_label = (
                self._plumb_last, 'plumb line on again; FEAT-27')
        else:
            g = _gravity_xy_or_none(restore_xy)
            if g is None:
                return
            self._plumb_pending, self._pending_label = (
                g, 'plumb line off: gravity_world_xy_mmps2 parameter value restored; FEAT-27')
        self._apply_plumb_pending()

    def _ensure_human_emitter(self) -> HumanThrowEventEmitter:
        """Build the emitter on the first frame after the flag turns on.

        The flights already in the air at that moment are recorded as stale:
        a fresh emitter has no history for them and would serve a half-flown
        Throw as if it had just been seen, with a landing time that is nearly
        past. They are skipped until the track starts a later flight.
        """
        if self._human_emitter is None:
            def _p(name):
                return float(self.get_parameter(name).value)
            cfg = HumanThrowEventConfig(
                min_start_speed_mm_s=_p('human_throw_min_start_speed_mm_s'),
                min_start_vz_mm_s=_p('human_throw_min_start_vz_mm_s'),
                max_start_horizontal_mm_s=_p(
                    'human_throw_max_start_horizontal_mm_s'),
                rms_mm=_p('human_throw_event_rms_mm'),
                stable_mm=_p('human_throw_event_stable_mm'),
                stable_gap_ms=_p('human_throw_event_stable_gap_ms'),
                stable_time_ms=_p('human_throw_event_stable_time_ms'),
                refine_mm=_p('human_throw_event_refine_mm'),
                refine_ms=_p('human_throw_event_refine_ms'))
            self._human_emitter = HumanThrowEventEmitter(
                cfg, logger=_NodeLogAdapter(self))
            self._human_stale_flights = {
                bid: fit.flight_seq
                for bid, fit in self._tracker.flight_fits.items()}
        return self._human_emitter

    def _publish_human_throws(self, balls, current_time: float) -> None:
        emitter = self._ensure_human_emitter()
        fits = self._tracker.flight_fits
        stale = self._human_stale_flights
        if stale:
            for bid in list(stale):
                fit = fits.get(bid)
                if fit is None or fit.flight_seq != stale[bid]:
                    del stale[bid]  # track gone or on a later flight
            fits = {bid: f for bid, f in fits.items() if bid not in stale}
        events = emitter.step(self._tracker.active_balls, fits, current_time)
        for ev in events:
            self._human_pub.publish(self._human_event_to_msg(ev))
        self._step_human_truth(events, current_time)

    def _step_human_truth(self, events, current_time: float) -> None:
        """Feed and finish the served flights' truths (`TruthCollector`):
        open a key at its first published event, feed every ball the matcher
        matched THIS frame its raw marker, publish each flight that ended.
        Never raises into the Mocap callback: a failure is logged once and the
        truth stops for the rest of the run (/balls and /human_throws go on)."""
        if self._human_truth_failed:
            return
        try:
            col = self._human_truth
            fits = self._tracker.flight_fits
            g = self._tracker.gravity_world_xy_mmps2
            for ev in events:
                col.open((ev.track_id, ev.flight_seq), ev.landing_z_mm, g,
                         current_time)
            live = {}
            for ball in self._tracker.active_balls:
                fit = fits.get(ball.id)
                if fit is None:
                    continue
                live[ball.id] = fit.flight_seq
                if (ball.last_seen == current_time
                        and ball.last_marker_mm is not None):
                    col.sample(ball.id, fit.flight_seq, current_time,
                               ball.last_marker_mm)
            for done in col.step(current_time, live):
                self._human_truth_pub.publish(self._human_truth_to_msg(done))
        except Exception as exc:  # noqa: BLE001 - log-only feature must not hurt the tracker
            self._human_truth_failed = True
            self.get_logger().error(
                'human Throw truth disabled for this run (%s: %s); /balls and '
                '/human_throws are unaffected' % (type(exc).__name__, exc))

    @staticmethod
    def _human_truth_to_msg(done) -> HumanThrowTruth:
        msg = HumanThrowTruth()
        msg.header.stamp = _seconds_to_time(done.t_s)
        msg.header.frame_id = "base"
        msg.track_id = int(done.key[0])
        msg.flight_seq = int(done.key[1])
        r = done.result
        nan = float('nan')
        usable_xy = r is not None and math.isfinite(r.xy[0])
        msg.crossing = Point(x=float(r.xy[0]) if usable_xy else nan,
                             y=float(r.xy[1]) if usable_xy else nan,
                             z=float(done.plane_z_mm))
        if r is not None and math.isfinite(r.t_s):
            msg.crossing_time = _seconds_to_time(r.t_s)
        msg.extrap_s = float(r.extrap_s) if r is not None else nan
        msg.n_window = int(min(r.n_window, 65535)) if r is not None else 0
        msg.n_samples = int(min(done.n_samples, 65535))
        msg.reason = str(done.reason)
        return msg

    @staticmethod
    def _human_event_to_msg(ev: _EmitterEvent) -> HumanThrowEvent:
        msg = HumanThrowEvent()
        msg.header.stamp = _seconds_to_time(ev.stamp)
        msg.header.frame_id = "base"
        msg.track_id = int(ev.track_id)
        msg.flight_seq = int(ev.flight_seq)
        msg.revision = int(ev.revision)
        msg.flight_start = _seconds_to_time(ev.flight_start)
        msg.landing_position = Point(
            x=float(ev.landing_position[0]),
            y=float(ev.landing_position[1]),
            z=float(ev.landing_position[2]))
        msg.landing_velocity = Vector3(
            x=float(ev.landing_velocity[0]),
            y=float(ev.landing_velocity[1]),
            z=float(ev.landing_velocity[2]))
        msg.landing_time = _seconds_to_time(ev.landing_time)
        msg.landing_z_mm = float(ev.landing_z_mm)
        msg.n_samples = int(ev.n_samples)
        msg.rms_mm = float(ev.rms_mm)
        msg.span_s = float(ev.span_s)
        msg.fit_age_s = float(ev.fit_age_s)
        msg.start_speed_mm_s = float(ev.start_speed_mm_s)
        msg.final = bool(ev.final)
        return msg

    def _on_rigid_body_poses(self, msg: RigidBodyPoses):
        """Cache the Platform pose (x, y, z_rel, qx, qy, qz, qw) for the trapped-marker WARN."""
        for body in msg.bodies:
            if body.name == 'Platform':
                p = body.pose.pose.position
                q = body.pose.pose.orientation
                self._trapped_pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
                self._trapped_pose_mono = time.monotonic()
                return

    def _on_hand_telemetry(self, msg: HandTelemetryMessage):
        self._trapped_hand_rev = float(msg.pos_meas)
        self._trapped_hand_mono = time.monotonic()

    def _check_trapped(self, markers, labels, current_time):
        """Decimated, log-only: WARN while an unlabelled marker dwells under the Hand.

        No Hand-path action; the Hand's safety authority stays the Teensy guard.
        Pose or Hand telemetry missing/stale (each older than 0.5 s at receipt) -> nothing. Never raises into the
        tracker callback.
        """
        self._trapped_n += 1
        if self._trapped_n % trapped_ball.STRIDE:
            return
        pose, mono = self._trapped_pose, self._trapped_hand_mono
        now = time.monotonic()
        if (pose is None or mono is None
                or self._trapped_pose_mono is None
                or now - mono > trapped_ball.HAND_STALE_S
                or now - self._trapped_pose_mono > trapped_ball.POSE_STALE_S):
            return
        try:
            world = [m for m, lab in zip(markers, labels) if not lab]
            local = (trapped_ball.to_platform_frame(np.array(world), pose)
                     if world else [])
            events = self._trapped.update(current_time, local, self._trapped_hand_rev)
        except Exception as exc:  # noqa: BLE001 - log-only feature must not hurt the tracker
            if not self._trapped_err_logged:
                self._trapped_err_logged = True
                self.get_logger().warning(f"trapped-marker check failed: {exc!r}")
            return
        for ev in events:
            x, y, z = ev['local_mean']
            self.get_logger().warning(
                f"marker dwelling under the Hand at ({x:.0f}, {y:.0f}, {z:.0f}) mm "
                f"for {ev['dur_s'] * 1000:.0f} ms, Hand at {ev['hand_rev']:.2f} rev")

    def _ball_to_msg(self, ball: Ball) -> BallState:
        """Convert internal Ball to ROS2 BallState message."""
        msg = BallState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base"
        msg.id = ball.id
        msg.status = int(ball.status)
        msg.tracking = int(ball.tracking)
        msg.source = ball.source
        msg.destination = ball.destination

        msg.position = Point(
            x=float(ball.position[0]),
            y=float(ball.position[1]),
            z=float(ball.position[2]),
        )
        msg.velocity = Vector3(
            x=float(ball.velocity[0]),
            y=float(ball.velocity[1]),
            z=float(ball.velocity[2]),
        )

        msg.landing_position = Point(
            x=float(ball.landing_position[0]),
            y=float(ball.landing_position[1]),
            z=float(ball.landing_position[2]),
        )
        msg.landing_velocity = Vector3(
            x=float(ball.landing_velocity[0]),
            y=float(ball.landing_velocity[1]),
            z=float(ball.landing_velocity[2]),
        )

        msg.landing_from_fit = bool(ball.landing_from_fit)

        # The announcement's own throw_time, verbatim: with ``source`` it is
        # the identity key every consumer correlates a release on
        # (`ball_possession.match_announced_track`). Zero (left default) for
        # an un-announced (parabolic) track, which has no identity.
        if ball.throw_time > 0:
            msg.throw_time = Time()
            msg.throw_time.sec = int(ball.throw_time)
            msg.throw_time.nanosec = int((ball.throw_time % 1) * 1e9)

        # Convert absolute landing_time to ROS2 Time
        if ball.landing_time > 0:
            msg.time_at_land = Time()
            msg.time_at_land.sec = int(ball.landing_time)
            msg.time_at_land.nanosec = int((ball.landing_time % 1) * 1e9)

        return msg

    def _on_robot_frame(self, msg: PoseStamped):
        """Re-derive the tracker's landing plane from the robot frame.

        The plane is a horizontal WORLD plane through the robot-frame point
        (0, 0, z_robot): ``(R @ (0,0,z) + t)[2]``. A real plane through the
        robot frame is tilted by the (sub-degree) rotation of R; across the
        +-125 mm columns sites a 1 degree tilt moves the true plane by
        ~2 mm, well inside the 20 mm landing threshold, so a horizontal plane
        is kept (the tracker's ballistics are z-only). Identity -> bit-for-bit
        today's number. One INFO per change over 0.5 mm, never per message.
        """
        p, q = msg.pose.position, msg.pose.orientation
        try:
            frame = RobotFrame.from_pose(
                (p.x, p.y, p.z), (q.x, q.y, q.z, q.w))
        except ValueError as exc:
            self.get_logger().warning(
                f"robot_frame ignored (bad pose: {exc}); landing plane "
                f"stays at world z {self._landing_z:.1f} mm")
            return
        self._robot_frame = frame
        self._apply_landing_plane()

    def _apply_landing_plane(self):
        frame = self._robot_frame
        if frame is None:
            z_world = self._landing_z_robot
        else:
            z_world = float(frame.to_world((0.0, 0.0, self._landing_z_robot))[2])
        if not np.isfinite(z_world):
            return
        old = self._landing_z
        self._landing_z = z_world
        self._tracker.landing_z = z_world
        if frame is not None and abs(z_world - old) > 0.5:
            yaw = float(np.degrees(np.arctan2(frame.R[1, 0], frame.R[0, 0])))
            self.get_logger().info(
                f"landing plane: robot z {self._landing_z_robot:.1f} mm -> "
                f"world z {z_world:.1f} mm (robot frame origin "
                f"({frame.t[0]:.1f}, {frame.t[1]:.1f}, {frame.t[2]:.1f}) mm, "
                f"yaw {yaw:.2f} deg)")

    def _on_set_parameters(self, params):
        """ROS2 param-set live-update hook (R5, mirrors
        `teensy_bridge_node._on_set_parameters`'s pattern): only
        ``detect_human_throws`` is handled here; every other declared
        parameter on this node passes through unchanged. Pushes straight
        into the tracker's own mutable flag (`BallTracker.
        detect_human_throws`), so it takes effect on the very next mocap
        frame -- no node restart needed for the runsheet to turn the lob
        block on and off. One INFO line per change (operator-visible
        event), never per frame.
        """
        # A set that carries both parameters: the new gravity value is what a
        # plumb-off restores (the manual value is the last writer).
        restore_xy = self.get_parameter('gravity_world_xy_mmps2').value
        for param in params:
            if param.name == 'gravity_world_xy_mmps2':
                restore_xy = param.value
        for param in params:
            if param.name == 'landing_z_mm':
                self._landing_z_robot = float(param.value)
                self._apply_landing_plane()
                continue
            if param.name == 'gravity_world_xy_mmps2':
                g = _gravity_xy_or_none(param.value)
                if g is None:
                    return SetParametersResult(
                        successful=False,
                        reason='gravity_world_xy_mmps2 must be two finite '
                               'numbers (mm/s^2), got %r' % (param.value,))
                self._tracker.set_gravity_world_xy(g[0], g[1])
                self._plumb_pending = None      # last writer wins: a waiting plumb vector is dropped
                self.get_logger().info(
                    f"gravity_world_xy_mmps2 -> ({g[0]:.1f}, {g[1]:.1f}) "
                    f"(ros2 param set; FEAT-27)")
                continue
            if param.name == 'plumb_line_gravity':
                self._on_plumb_toggle(bool(param.value), restore_xy)
                continue
            if param.name != 'detect_human_throws':
                continue
            value = bool(param.value)
            if value != self._tracker.detect_human_throws:
                self.get_logger().info(
                    f"detect_human_throws -> {value} (ros2 param set)")
            self._tracker.detect_human_throws = value
            if not value:
                # Drop the emitter here, not only on the next frame, so an
                # off/on pair with no frame between still restarts clean.
                self._human_emitter = None
                self._human_stale_flights = {}
        return SetParametersResult(successful=True)

    def destroy_node(self):
        self.get_logger().debug("Shutting down BallTrackerNode.")
        super().destroy_node()


#: Largest horizontal plumb-line gravity the Tracker accepts, in mm/s^2. It must
#: sit strictly ABOVE everything mocap_node can adopt: its tilt gate is 20 mrad
#: of angle (plumb_line.MAX_TILT_MRAD), and the vector it publishes is
#: G * tan(angle), slightly more than G * 0.020 (a plain 0.020 * G cap refused
#: a 19.999 mrad line mocap_node had adopted). tan(21 mrad) leaves 1 mrad margin.
_PLUMB_GRAVITY_CAP_MMPS2 = math.tan(0.021) * GRAVITY_MMPS2


def _gravity_xy_or_none(value):
    """``(gx, gy)`` floats from a parameter value, or None unless it is
    exactly two finite numbers."""
    try:
        vals = [float(v) for v in value]
    except (TypeError, ValueError):
        return None
    if len(vals) != 2 or not all(math.isfinite(v) for v in vals):
        return None
    return vals[0], vals[1]


class _NodeLogAdapter:
    """The emitter logs python-logging style (``info(fmt, *args)``); the
    rclpy logger takes one preformatted string."""

    def __init__(self, node):
        self._node = node

    def info(self, fmt, *args):
        self._node.get_logger().info(fmt % args if args else fmt)


def _seconds_to_time(t: float) -> Time:
    ns = int(round(float(t) * 1e9))
    msg = Time()
    msg.sec = ns // 1_000_000_000
    msg.nanosec = ns % 1_000_000_000
    return msg


def main(args=None):
    rclpy.init(args=args)
    node = BallTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
