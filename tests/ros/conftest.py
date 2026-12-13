"""conftest.py — ROS2 mock injection and fixtures for CAN/node tests.

Injects fake ROS2 modules into sys.modules at import time so that
``import jugglebot.*`` resolves on Windows without a ROS2 installation.
Path setup is handled by the parent tests/conftest.py.

Injection is two-tier:

* **Unconditional** — ``rclpy``, ``jugglebot_interfaces``, ``geometry_msgs``,
  ``std_msgs``, ``std_srvs``. These have no non-ROS2 implementation, so a mock
  is the only option and the mock is always used, Jetson included.
  (``sensor_msgs`` was listed here until 2026-08-11 but has never actually been
  injected: ``teensy_bridge_node``'s two ``JointState`` publishers bind the REAL
  Foxy package. That is fine on the Jetson and load-bearing for the
  ``MockHeader`` stub below — the real ``JointState`` constructs a
  ``std_msgs.msg.Header``, which DOES resolve to the mock — but it does mean the
  bridge test family cannot import on a box with no ROS 2 install.)
* **Fallback only** — ``diagnostic_msgs``, ``ament_index_python`` and (added
  for ``teensy_bridge_node``'s ``hand_torque_ff_gain`` param-set validation
  hook, C2FF/U3a) ``rcl_interfaces``
  (registered at the bottom of this file, guarded by ``try: import``). All
  exist for real on the Jetson and are used for real there; the stubs exist
  so this module's opening claim holds on a box without ROS2. Until
  2026-08-02 that claim was false: neither was mocked, and five modules
  import them.
"""

import os
import struct
import inspect
import sys
import types
from dataclasses import dataclass, field
from unittest.mock import MagicMock


# ════════════════════════════════════════════════════════════════
# Phase 1: Inject mock ROS2 modules BEFORE any jugglebot imports
# ════════════════════════════════════════════════════════════════
# Must happen at module level — Python caches imports, so the mocks
# must be in sys.modules before conftest or test files trigger
# ``from jugglebot_interfaces.msg import MotorStateSingle``.


def _create_mock_module(name, attrs=None):
    """Create a fake module and register it in sys.modules."""
    mod = types.ModuleType(name)
    if attrs:
        for k, v in attrs.items():
            setattr(mod, k, v)
    sys.modules[name] = mod
    return mod


# ── ROS2 message mocks (dataclasses for field-name safety) ────


@dataclass
class MsgTime:
    """builtin_interfaces/Time stand-in for message FIELDS (not rclpy.time.Time).

    Default-constructed to zero exactly like the real message, so a producer
    that leaves a stamp untouched is distinguishable from one that wrote a
    value — the "never seen ⇒ zeroed stamp" contract on HandTelemetryMessage
    is asserted against these zeros.
    """
    sec: int = 0
    nanosec: int = 0


@dataclass
class MotorStateSingle:
    active_errors: int = 0
    disarm_reason: int = 0
    current_state: int = 0
    procedure_result: int = 0
    trajectory_done: bool = False
    pos_estimate: float = 0.0
    vel_estimate: float = 0.0
    iq_setpoint: float = 0.0
    iq_measured: float = 0.0
    fet_temp: float = 0.0
    motor_temp: float = 0.0
    bus_voltage: float = 0.0
    bus_current: float = 0.0

    def get_fields_and_field_types(self):
        """Mimic ROS2 message introspection for field-by-field copy."""
        import dataclasses as _dc
        return {f.name: str(f.type) for f in _dc.fields(self)}


@dataclass
class BallButlerHeartbeatMsg:
    connected: bool = False
    ball_in_hand: bool = False
    state: int = 0
    state_data: int = 0
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0
    hand_pos_mm: float = 0.0


@dataclass
class CatchEventMsg:
    header: object = field(default_factory=lambda: MagicMock())
    catch_time: object = None
    sequence: int = 0
    time_synced: bool = False
    retrigger_suppressed: bool = False


@dataclass
class CatchingConeHeartbeatMsg:
    connected: bool = False
    state: int = 0
    state_data: int = 0
    sync_rms_us: int = 0
    last_catch_seq: int = 0
    ms_since_last_catch: int = 0
    time_synced: bool = False
    have_any_catch: bool = False


@dataclass
class HandFanStatusMsg:
    mode: str = ''
    fan_on: bool = False
    reading_valid: bool = False
    on_above_c: float = 0.0
    off_below_c: float = 0.0
    motor_temp_c: float = 0.0


@dataclass
class WaveCameraHeartbeatMsg:
    connected: bool = False
    state: int = 0
    camera_on: bool = False
    uart_seen: bool = False
    recording: bool = False
    elapsed_ms: int = 0
    start_stamp: object = None
    recordings_this_session: int = 0
    time_synced: bool = False
    sync_age_ms: int = 0
    fw_version: int = 0
    uptime_s: int = 0
    fault_bits: int = 0
    console_owns: bool = False
    intent_fresh: bool = False
    offset_spread_us: int = 0


@dataclass
class WaveRecordEventMsg:
    START = 1
    STOP = 2
    AUTO_STOP = 3
    REFUSED = 4
    header: object = field(default_factory=lambda: MagicMock())
    kind: int = 0
    reason: int = 0
    event_time: object = None
    event_time_us: int = 0
    time_synced: bool = False
    tick_stamped: bool = False
    recording_seq: int = 0
    cmd_seq: int = 0


@dataclass
class CatchTimingResultMsg:
    header: object = field(default_factory=lambda: MagicMock())
    matched: bool = False
    thrower_name: str = ""
    predicted_landing_time: object = None
    actual_catch_time: object = None
    timing_error_ms: float = 0.0


@dataclass
class HandTelemetryMessage:
    timestamp: object = None
    pos_cmd: float = 0.0
    vel_ff_cmd: float = 0.0
    tor_ff_cmd: float = 0.0
    pos_meas: float = 0.0
    vel_meas: float = 0.0
    iq_meas: float = 0.0
    # Hand ball-present sensor (tri-state: ball_held is meaningless unless
    # ball_held_valid). Mirrors msg/HandTelemetryMessage.msg defaults.
    ball_held: bool = False
    ball_held_raw: bool = False
    ball_held_valid: bool = False
    ball_held_stamp: object = field(default_factory=MsgTime)
    # BUG-134 (appended at the end, like the real .msg).
    bridge_stamp: object = field(default_factory=MsgTime)
    bridge_stamp_valid: bool = False


@dataclass
class RobotState:
    timestamp: object = None
    motor_states: list = field(default_factory=list)
    error: list = field(default_factory=list)
    has_fatal_odrive_error: bool = False
    has_fatal_can_error: bool = False
    has_undervoltage: bool = False
    encoder_search_complete: bool = False
    is_homed: bool = False
    firmware_validated: bool = False
    levelling_complete: bool = False
    pose_offset_rad: list = field(default_factory=list)
    pose_offset_quat: object = None
    # Mirrors msg/RobotState.msg. The defaults are the real message's defaults
    # AND the honest boot state: nothing read yet, so nothing known.
    platform_fw_version: int = 0
    platform_fw_version_read: bool = False
    # BUG-134 (appended at the end, like the real .msg).
    bridge_stamp: object = field(default_factory=MsgTime)
    bridge_stamp_valid: bool = False


@dataclass
class SetMotorVelCurrLimitsMessage:
    legs_vel_limit: float = 0.0
    legs_curr_limit: float = 0.0
    hand_vel_limit: float = 0.0
    hand_curr_limit: float = 0.0


@dataclass
class BallButlerCalibrationResult:
    # ``Point`` is defined further down this file; the lambda defers the lookup
    # to construction time. A real message default-constructs its Point, and
    # mocap_node._publish_calibration_result writes position_mm.x/.y/.z — a
    # bare ``None`` default made the success path unconstructable under the mock.
    position_mm: object = field(default_factory=lambda: Point())
    yaw_offset_rad: float = 0.0
    yaw_offset_std_deg: float = 0.0
    axis_tilt_deg: float = 0.0
    success: bool = False
    message: str = ""


@dataclass
class MocapDataSingle:
    position: object = field(default_factory=lambda: Point())
    residual: float = 0.0
    label: str = ""


@dataclass
class MocapDataMulti:
    markers: list = field(default_factory=list)
    aligned: bool = False
    stamp: object = field(default_factory=lambda: MsgTime())


@dataclass
class ThrowAnnouncement:
    header: object = field(default_factory=lambda: MagicMock())
    thrower_name: str = ""
    initial_position: object = None
    initial_velocity: object = None
    target_id: str = ""
    throw_time: object = None
    predicted_tof_sec: float = 0.0
    landing_position: object = None
    landing_velocity: object = None
    landing_time: object = None


@dataclass
class TrajectoryStatus:
    streaming: bool = False
    mode: str = ''
    plan_kind: str = ''
    plan_time_remaining_s: float = 0.0
    seq: int = 0
    max_emit_gap_ms: float = 0.0
    last_rejection: str = ''
    # Mirrors msg/TrajectoryStatus.msg. Default False = the real message's
    # default too, and the fail-closed reading for the toss's
    # REJECTED_NOT_LEVELLED gate.
    gravity_correction_loaded: bool = False
    # C-LEVEL-2 observability (ros_ws/docs/levelling_frame.md). Defaults mirror
    # the real message again: no map loaded, empty version. The pair reports
    # LOADED, not applied — a loaded map is dormant until
    # gravity_correction_loaded is also true. Nothing gates on either — the
    # tilt map is a refinement, so a consumer that refuses to act without one
    # is a bug.
    tilt_map_loaded: bool = False
    tilt_map_version: str = ''
    # LIVE session leg limits (2026-08-14): the values the feasibility gate is
    # enforcing right now (YAML working point as ramped by set_limits). 0.0 =
    # absent, mirroring the real message — consumers fall back to the
    # YAML-default module copies.
    leg_vel_limit_mmps: float = 0.0
    leg_acc_limit_mmps2: float = 0.0
    leg_jerk_limit_mmps3: float = 0.0
    # Unified 7-DoF cycle observability (plan Phase 4). `plan_kind` cannot answer
    # "is a cycle running" — CyclePlan.kind is deliberately 'move' — so
    # cycle_active is the discriminator. Defaults mirror the real message: no
    # cycle, no measurement.
    cycle_active: bool = False
    cycle_plan_wall_ms: float = 0.0
    cycle_hand_peak_rev: float = 0.0
    cycle_hand_peak_vel_rps: float = 0.0
    cycle_supersede_deadline_s: float = 0.0
    # FEAT-77 (2026-12-05): trajectory_node's live release shape, 'true' |
    # 'false'; '' = absent (old publisher), the module default.
    release_acc_step: str = ''


# ── jugglebot_interfaces DynamicTargetCommand / TargetFeedback (Phase 5) ──


@dataclass
class DynamicTargetCommand:
    target_pos: 'Point' = field(default_factory=lambda: Point())
    target_quat: 'Quaternion' = field(default_factory=lambda: Quaternion())
    target_vel: 'Vector3' = field(default_factory=lambda: Vector3())
    arrival_time: float = 0.0


@dataclass
class TargetFeedback:
    accepted: bool = False
    code: str = ''
    reason: str = ''
    arrival_time: float = 0.0
    source: str = ''


@dataclass
class BallState:
    """Stand-in for jugglebot_interfaces/msg/BallState — needed to import
    `ball_tracker_node` under the mocked ROS2 layer (2026-09-20, added
    alongside MocapDataMulti.stamp; no prior test imported this module)."""
    header: object = field(default_factory=lambda: MagicMock())
    id: int = 0
    status: int = 0
    tracking: int = 0
    source: str = ''
    destination: str = ''
    # 2026-10-04: the announcement's own throw_time — with `source`, the
    # two-ball association key (`ball_possession.match_announced_track`).
    throw_time: object = field(default_factory=lambda: MsgTime())
    position: object = field(default_factory=lambda: Point())
    velocity: object = field(default_factory=lambda: Vector3())
    landing_position: object = field(default_factory=lambda: Point())
    landing_velocity: object = field(default_factory=lambda: Vector3())
    time_at_land: object = field(default_factory=lambda: MsgTime())
    landing_from_fit: bool = False


@dataclass
class BallStateArray:
    balls: list = field(default_factory=list)


@dataclass
class HumanThrowEvent:
    """Stand-in for jugglebot_interfaces/msg/HumanThrowEvent (PWAY-11 P1).
    Field set mirrors msg/HumanThrowEvent.msg; `__setattr__` rejects names
    outside it so a typo in the publisher fails here, not on hardware
    (BUG-116 class)."""
    header: object = field(default_factory=lambda: MockHeader())
    track_id: int = 0
    flight_seq: int = 0
    revision: int = 0
    flight_start: object = field(default_factory=lambda: MsgTime())
    landing_position: object = field(default_factory=lambda: Point())
    landing_velocity: object = field(default_factory=lambda: Vector3())
    landing_time: object = field(default_factory=lambda: MsgTime())
    landing_z_mm: float = 0.0
    n_samples: int = 0
    rms_mm: float = 0.0
    span_s: float = 0.0
    fit_age_s: float = 0.0
    start_speed_mm_s: float = 0.0
    final: bool = False

    def __setattr__(self, name, value):
        if name not in self.__dataclass_fields__:
            raise AttributeError(f"HumanThrowEvent has no field {name!r}")
        object.__setattr__(self, name, value)


@dataclass
class HumanThrowTruth:
    """Stand-in for jugglebot_interfaces/msg/HumanThrowTruth (I-LEARN-3, the
    learned human Catch's live truth). Field set mirrors the .msg; a typo in
    the publisher fails here, not on hardware (BUG-116 class)."""
    header: object = field(default_factory=lambda: MockHeader())
    track_id: int = 0
    flight_seq: int = 0
    crossing: object = field(default_factory=lambda: Point())
    crossing_time: object = field(default_factory=lambda: MsgTime())
    extrap_s: float = 0.0
    n_window: int = 0
    n_samples: int = 0
    reason: str = ''

    def __setattr__(self, name, value):
        if name not in self.__dataclass_fields__:
            raise AttributeError(f"HumanThrowTruth has no field {name!r}")
        object.__setattr__(self, name, value)


@dataclass
class RigidBodyPose:
    name: str = ""
    # A full PoseStamped (defined further down; the lambda defers the lookup),
    # as the real message default-constructs one: mocap_node fills this
    # default in place rather than building a second PoseStamped per body
    # per frame (logbook 2026-10-10-mocap-frame-queue).
    pose: object = field(default_factory=lambda: PoseStamped())


@dataclass
class RigidBodyPoses:
    header: object = field(default_factory=lambda: MagicMock())
    bodies: list = field(default_factory=list)


# ── geometry_msgs mock ────────────────────────────────────────


@dataclass
class Point:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Vector3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Quaternion:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    w: float = 1.0


@dataclass
class Pose:
    position: Point = field(default_factory=Point)
    orientation: Quaternion = field(default_factory=Quaternion)


@dataclass
class PoseStamped:
    header: object = field(default_factory=lambda: MagicMock())
    pose: Pose = field(default_factory=Pose)


@dataclass
class Vector3Stamped:
    """geometry_msgs/Vector3Stamped stand-in (mocap_node's latched
    ``plumb_line/gravity_world_xy``)."""
    header: object = field(default_factory=lambda: MagicMock())
    vector: Vector3 = field(default_factory=Vector3)


@dataclass
class Transform:
    translation: Vector3 = field(default_factory=Vector3)
    rotation: Quaternion = field(default_factory=Quaternion)


@dataclass
class TransformStamped:
    """geometry_msgs/TransformStamped stand-in — mocap_node's static world →
    platform_start TF. Added 2026-08-21 with tests/ros/test_mocap_node.py: the
    module-level ``from geometry_msgs.msg import TransformStamped`` in
    mocap_node.py made that node unimportable under the mock until now, which
    is why the node had no direct test coverage at all.
    """
    header: object = field(default_factory=lambda: MagicMock())
    child_frame_id: str = ""
    transform: Transform = field(default_factory=Transform)


# ── jugglebot_interfaces PlatformPoseCommand (SpaceMouse/GUI target) ──


@dataclass
class PlatformPoseCommand:
    pose_stamped: PoseStamped = field(default_factory=PoseStamped)
    publisher: str = ''


# ── std_msgs mocks ────────────────────────────────────────────


@dataclass
class Float64MultiArray:
    data: list = field(default_factory=list)


@dataclass
class MockFloat64:
    data: float = 0.0


@dataclass
class Float32MultiArray:
    data: list = field(default_factory=list)


@dataclass
class MockString:
    data: str = ''


@dataclass
class MockBool:
    data: bool = False


@dataclass
class MockHeader:
    """std_msgs/Header stand-in (fields: stamp, frame_id).

    Load-bearing for the REAL ``sensor_msgs`` messages. ``sensor_msgs`` is NOT
    mocked here (it is the real Foxy package on the Jetson), and the real
    ``JointState.__init__`` does ``from std_msgs.msg import Header`` — which
    resolves to THIS module, because std_msgs IS mocked unconditionally. Without
    a Header stub, ``JointState()`` raises ImportError, so no test could
    construct one and the node's two JointState publishers
    (``bb/axis_estimates`` since 2026-07, ``leg_cmd_executed`` from 2026-08-11)
    were unreachable from the suite. The real ``header`` setter asserts
    ``isinstance(value, Header)`` against this same stub, so the pairing is
    consistent.
    """
    stamp: MsgTime = field(default_factory=MsgTime)
    frame_id: str = ''


# ── std_srvs mock ─────────────────────────────────────────────


class _TriggerRequest:
    pass


class _TriggerResponse:
    def __init__(self):
        self.success = False
        self.message = ''


class Trigger:
    Request = _TriggerRequest
    Response = _TriggerResponse


class _SetBoolRequest:
    def __init__(self):
        self.data = False


class _SetBoolResponse:
    def __init__(self):
        self.success = False
        self.message = ''


class SetBool:
    Request = _SetBoolRequest
    Response = _SetBoolResponse


# ── Service / action type mocks ───────────────────────────────
# Each service needs a Request and Response class with the right fields.


def _make_service(req_fields=None, resp_fields=None):
    """Build a lightweight service type with Request/Response inner classes."""
    class Request:
        def __init__(self):
            for name, default in (req_fields or {}).items():
                setattr(self, name, default)
    class Response:
        def __init__(self):
            for name, default in (resp_fields or {}).items():
                setattr(self, name, default)
    class Service:
        pass
    Service.Request = Request
    Service.Response = Response
    return Service


ActivateOrDeactivate = _make_service(
    # leg_targets_rev: BUG-130, float64[] (empty = the constant Active pose).
    req_fields={'command': '', 'leg_targets_rev': ()},
    resp_fields={'success': False, 'message': ''},
)
LevelledActivateTargets = _make_service(
    resp_fields={'success': False, 'message': '', 'leg_targets_rev': ()},
)
GetTiltReadingService = _make_service(
    resp_fields={'tilt_xy': [], 'tilt_quat': None},
)
ODriveCommandService = _make_service(
    req_fields={'command': ''},
    resp_fields={'success': False, 'message': ''},
)
BallButlerThrow = _make_service(
    req_fields={'target_name': '', 'throw_delay_s': 0.0,
                # Phase-7 point-target extension (default-zero preserves name callers).
                'target_point_global_mm': None, 'use_target_point': False,
                'aim_only': False},
    resp_fields={
        'success': False, 'message': '',
        'yaw_rad': 0.0, 'pitch_rad': 0.0, 'throw_speed_mps': 0.0,
        'throw_delay_s': 0.0, 'predicted_tof_s': 0.0,
        'target_position_global_mm': None,
        'target_position_bb_local_mm': None,
    },
)
BallButlerAim = _make_service(
    req_fields={'yaw_deg': 0.0, 'pitch_deg': 0.0},
    resp_fields={'success': False, 'message': ''},
)
SetFloat = _make_service(
    req_fields={'data': 0.0},
    resp_fields={'success': False, 'message': ''},
)
SetHandGains = _make_service(
    req_fields={'pos_gain': 35.0, 'vel_gain': 0.007, 'vel_integrator_gain': 0.07},
    resp_fields={'success': False, 'message': ''},
)
SetHandFan = _make_service(
    req_fields={'mode': '', 'on_above_c': 0.0, 'off_below_c': 0.0},
    resp_fields={'success': False, 'message': ''},
)
SetString = _make_service(
    req_fields={'data': ''},
    resp_fields={'success': False, 'message': ''},
)
GoToPose = _make_service(
    # lean_gain default -1.0 mirrors the srv FIELD DEFAULT (since 2026-07-17):
    # a default-constructed request DEFERS to the config gain (JB_TRAJ_LEAN_GAIN,
    # ships 0.6 = lean ON); an explicit 0.0 forces lean OFF (see GoToPose.srv).
    req_fields={'pose': None, 'duration_s': 0.0, 'lean_gain': -1.0},
    resp_fields={'accepted': False, 'code': '', 'message': '',
                 'planned_duration_s': 0.0, 'min_duration_s': 0.0},
)
SetTrajectoryLimits = _make_service(
    req_fields={'leg_vel_limit_mmps': 0.0, 'leg_acc_limit_mmps2': 0.0,
                'leg_jerk_limit_mmps3': 0.0},
    resp_fields={'success': False, 'message': '',
                 'applied_vel_limit_mmps': 0.0, 'applied_acc_limit_mmps2': 0.0,
                 'applied_jerk_limit_mmps3': 0.0},
)


class InstallSegment:
    """Skill-segment install service mock (skill-stack R2, Unit D2).

    Mirrors ``srv/InstallSegment.srv`` field for field, INCLUDING the KIND_*
    constants — the node compares ``request.kind`` against
    ``InstallSegment.Request.KIND_THROW`` and friends, so a mock that carried
    only the fields would let a typo'd constant name pass silently in the
    mocked-ROS suite and fail only on the real generated type.
    """

    class Request:
        KIND_THROW = 0
        KIND_CATCH = 1
        KIND_REST = 2
        KIND_MAGAZINE = 3
        KIND_BUMP = 4

        def __init__(self):
            self.kind = 0
            self.ball_id = 0
            self.t_event_s = 0.0
            self.site_mm = [0.0, 0.0, 0.0]
            self.target_mm = [0.0, 0.0, 0.0]
            self.flight_s = 0.0
            self.landing_vel_mm_s = [0.0, 0.0, 0.0]
            self.rest_site_mm = [0.0, 0.0, 0.0]
            self.t_release_s = 0.0
            self.release_site_mm = [0.0, 0.0, 0.0]
            # R4 reload (Unit U3): NaN, not zero — the wire's "no tilt given"
            # sentinel (`trajectory_node._wire_tilt`); every pre-R4 test in
            # this suite builds a Request without touching these two fields
            # and expects the ordinary (untilted) catch/rest it always got,
            # so the MOCK's default must decode as `None`, matching what a
            # caller who never learned about R4 still gets.
            # rosidl-FAITHFUL defaults (R4 audit, 2026-09-24): the generated
            # type zero-initialises a float64[2] and false-initialises a bool,
            # so the mock must too — the flag, not a NaN, is what says "no
            # tilt" (trajectory_node._wire_tilt).
            self.hold_tilt_set = False
            self.hold_tilt_rad = [0.0, 0.0]
            # R5 (2026-10-02): same NaN/flag discipline as hold_tilt/rest_tilt
            # above -- the level touch-down pin (`Skill.receive_tilt`). A mock
            # missing this defaulted every pre-R5 test's decode correctly
            # (rosidl zero-fills), but it was also the gap that let the real
            # field go unplumbed on both wire halves for one sitting.
            self.receive_tilt_set = False
            self.receive_tilt_rad = [0.0, 0.0]
            self.rest_tilt_set = False
            self.rest_tilt_rad = [0.0, 0.0]
            # I-LEVEL-4 (2026-12-06): REST only, level at the rest Site.
            self.rest_frame_at_site = False
            # KIND_BUMP (I-CATCH-5, 2026-10-16).
            self.bump_delta_xy_mm = [0.0, 0.0]
            self.t_dispatch_s = 0.0
            # two-ball-oval P3: '' = the emitter's SegmentConfig default.
            self.planner_mode = ''
            # carry-ring-zvd P1c (FEAT-32).
            self.carry_zvd = False
            # P3a: plan only, install nothing (rosidl default false).
            self.check_only = False
            # FEAT-74 P6 (2026-12-01): the held Tilt and the Banking scale,
            # flag-gated, rosidl defaults (false / zeros / 0.0).
            self.fixed_tilt_set = False
            self.fixed_tilt_rad = [0.0, 0.0]
            self.banking_scale_set = False
            self.banking_scale = 0.0
            # FEAT-77 (2026-12-05): the asserted release shape; '' = not
            # asserted (rosidl string default).
            self.release_acc_step = ''
            # joined human_exchange Throw (2026-12-13): the per-request
            # SETTLE tail, flag-gated, rosidl defaults (false / 0.0).
            self.rest_tail_s_set = False
            self.rest_tail_s = 0.0
            # I-EXCH-3 (2026-12-13): the release-lever jerk box, rosidl
            # default false
            self.lateral_lever_box = False
            # I-EXCH-4 (2026-12-13): the joined upgrade's install-time
            # margin verdict, rosidl default false
            self.require_margin = False

    Response = _make_service(
        resp_fields={'accepted': False, 'code': '', 'message': '',
                     'plan_wall_ms': 0.0, 'splice_k': -1, 't0_mono': 0.0,
                     't_event_mono': 0.0, 'duration_s': 0.0,
                     'seeded_post_release': False, 't_release_mono': 0.0,
                     'planner_mode': '',
                     'carry_zvd': False,
                     'terminal': False,
                     'release_offset_xy_mm': [0.0, 0.0],
                     'launch_bias_xy_mm_s': [0.0, 0.0],
                     'margin': float('nan')}).Response


class TimedTarget:
    """Timed target service mock (Phase 5): relative lead_time_s per Request
    (seconds from service receipt — the node anchors the absolute arrival at
    handler entry on perf_counter)."""
    class Request:
        def __init__(self):
            self.pose = None
            self.velocity_mm_s = Vector3()
            self.lead_time_s = 0.0
            self.hold_after = False
    Response = _make_service(
        resp_fields={'accepted': False, 'code': '', 'message': '',
                     'planned_duration_s': 0.0, 'min_duration_s': 0.0}).Response


# ── HomeMotors action mock ────────────────────────────────────


class _HomeMotorsResult:
    def __init__(self):
        self.success = False
        self.message = ''


class _HomeMotorsFeedback:
    pass


class HomeMotors:
    class Goal:
        pass
    Result = _HomeMotorsResult
    Feedback = _HomeMotorsFeedback


# ── BallButlerThrowCmd action mock ──────────────────


class _BallButlerThrowCmdGoal:
    def __init__(self):
        self.yaw_angle_rad = 0.0
        self.pitch_angle_rad = 0.0
        self.throw_speed = 0.0
        self.release_wall_s = 0.0   # absolute epoch s (PROTOCOL_VERSION 10)
        self.suppress_announcement = False


class _BallButlerThrowCmdResult:
    def __init__(self):
        self.success = False
        self.outcome = 0
        self.detail0 = 0
        self.detail1 = 0
        self.message = ''


class _BallButlerThrowCmdFeedback:
    pass


class BallButlerThrowCmd:
    Goal = _BallButlerThrowCmdGoal
    Result = _BallButlerThrowCmdResult
    Feedback = _BallButlerThrowCmdFeedback


# ── Juggle action mock (R4, U5) ──────────────────
# The skill-stack start surface (skill_node, jugglebot/juggle) — replaces the
# deleted columns-start / self-toss-start / stop Trigger services.


class _JuggleGoal:
    def __init__(self):
        self.pattern = ''
        self.apex_m = 0.0
        self.separation_mm = 0.0
        self.dwell_s = 0.0
        self.num_cycles = 0


class _JuggleResult:
    def __init__(self):
        self.success = False
        self.outcome = ''
        self.throws = 0
        self.caught = 0
        self.per_throw = []


class _JuggleFeedback:
    def __init__(self):
        self.phase = ''
        self.throw_index = 0
        self.caught = 0


class Juggle:
    Goal = _JuggleGoal
    Result = _JuggleResult
    Feedback = _JuggleFeedback


# ── rclpy mock ────────────────────────────────────────────────


class MockLogger:
    """Logger that accepts throttle_duration_sec kwarg like rclpy loggers --
    and ENFORCES rclpy's per-call-site rule (Foxy
    ``rclpy/impl/rcutils_logger.py``, ``RcutilsLogger.log``): a call site
    (function, file, line, bytecode offset) keeps the severity and the
    filter kwargs it first logged with, or the call raises ``ValueError``.
    On the robot that ValueError is raised inside a timer callback and kills
    the node: skill_node died mid-attempt on 2026-09-29 when one dispatching
    call site logged a MISSED throw (WARN) after a CAUGHT one (INFO). The
    mock used to accept anything, which is why no test saw it."""

    def __init__(self):
        self._sites = {}

    def _log(self, severity, kw):
        frame = inspect.currentframe().f_back.f_back   # the caller of info() etc.
        site = (frame.f_code.co_name, frame.f_code.co_filename,
                frame.f_lineno, frame.f_lasti)
        first = self._sites.setdefault(site, (severity, frozenset(kw)))
        if first[0] != severity:
            raise ValueError('Logger severity cannot be changed between calls.')
        if first[1] != frozenset(kw):
            raise ValueError('Logger filters cannot be changed between calls.')

    def info(self, msg, **kw): self._log('INFO', kw)
    def warning(self, msg, **kw): self._log('WARN', kw)
    def warn(self, msg, **kw): self._log('WARN', kw)   # rclpy exposes both warn() and warning()
    def error(self, msg, **kw): self._log('ERROR', kw)
    def fatal(self, msg, **kw): self._log('FATAL', kw)
    def debug(self, msg, **kw): self._log('DEBUG', kw)
    def set_level(self, level): self.level = level


class MockTime:
    """Stand-in for rclpy.time.Time — supports to_msg() and Duration addition."""
    def __init__(self, nanoseconds=0):
        self._ns = nanoseconds
    @property
    def nanoseconds(self):
        return self._ns
    def to_msg(self):
        return self._ns
    def __add__(self, other):
        if isinstance(other, MockDuration):
            return MockTime(self._ns + other._ns)
        return NotImplemented


class MockDuration:
    """Stand-in for rclpy.time.Duration."""
    def __init__(self, seconds=0.0, nanoseconds=0):
        self._ns = int(seconds * 1e9) + nanoseconds


class MockClock:
    def now(self):
        return MockTime()


class MockPublisher:
    def __init__(self):
        self.published = []

    def publish(self, msg):
        self.published.append(msg)


class _MockParameter:
    def __init__(self, value, name=None):
        self.value = value
        self.name = name

    def get_parameter_value(self):
        return self

    @property
    def double_value(self):
        return float(self.value)

    @property
    def string_value(self):
        return str(self.value)

    @property
    def double_array_value(self):
        return list(self.value) if self.value is not None else []


class MockNode:
    """Stand-in for rclpy.node.Node."""
    def __init__(self, name='test_node'):
        self._name = name
        self._logger = MockLogger()
        self._clock = MockClock()
        self._publishers = {}
        self._services = {}
        self._subscriptions = {}
        self._clients = {}
        # Action server/client registries (for the orchestrator-conduit drift-guard): real rclpy hides an
        # action's sub-services from node.services/node.clients (they live in a
        # Waitable), and the mock ActionServer/ActionClient register nothing on the
        # node. Recording (name, type) here lets a contract test introspect the action
        # surface deterministically, offline, under the mock.
        self._action_servers = {}
        self._action_clients = {}
        self._params = {}
        self._param_set_callbacks = []

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return self._clock

    def declare_parameter(self, name, default_value):
        """As rclpy (Foxy): declaring a parameter runs every registered
        on-set-parameters callback with it, and a refusal raises. So a callback
        that reads node state set up AFTER the declare fails here as it does on
        the robot (ball_tracker_node died at start-up that way, 2026-11-29)."""
        self._params[name] = default_value
        for cb in list(self._param_set_callbacks):
            result = cb([_MockParameter(default_value, name=name)])
            if result is not None and not getattr(result, 'successful', True):
                raise ValueError(
                    f'declare_parameter({name!r}) refused by an on-set-parameters callback: '
                    f'{getattr(result, "reason", "")}')
        return _MockParameter(default_value)

    def get_parameter(self, name):
        return _MockParameter(self._params.get(name), name=name)

    def add_on_set_parameters_callback(self, callback):
        """Minimal stand-in for rclpy's validation-hook registry (teensy_bridge_node's
        hand_torque_ff_gain gate, C2FF/U3a). Real rclpy supports many registered
        callbacks combined; this mock only needs one at a time, in registration order —
        no production or test code here registers more than one."""
        self._param_set_callbacks.append(callback)

    def set_parameters(self, parameter_list):
        """Minimal stand-in for rclpy's Node.set_parameters: runs every registered
        add_on_set_parameters_callback hook (first failure wins, matching rclpy's
        AND-of-all-callbacks contract), applies to self._params on success. Tests
        pass a list of _MockParameter(value, name=...)."""
        from rcl_interfaces.msg import SetParametersResult
        results = []
        for param in parameter_list:
            result = SetParametersResult(successful=True)
            for cb in self._param_set_callbacks:
                result = cb([param])
                if not result.successful:
                    break
            if result.successful:
                self._params[param.name] = param.value
            results.append(result)
        return results

    def create_service(self, *a, **kw):
        # Record the service (name, type) so tests can assert the production service
        # surface AND its type — e.g. the leg/hand /teensy/* rename + the orchestrator conduit
        # (name, type) contract the orchestrator's clients depend on. srv_type is the
        # 1st positional (or 'srv_type' kwarg); srv_name the 2nd (or 'srv_name').
        srv_type = a[0] if len(a) >= 1 else kw.get('srv_type')
        name = a[1] if len(a) >= 2 else kw.get('srv_name')
        svc = MagicMock()
        svc.srv_name = name
        svc.srv_type = srv_type
        # Record the callback_group (default None) so a contract test can pin the
        # group a service was registered in — e.g. that the armed /clear_errors reroute
        # shares the /recover ReentrantCallbackGroup, not the node default (F1).
        svc.callback_group = kw.get('callback_group')
        if name is not None:
            self._services[name] = svc
        return svc

    def create_client(self, srv_type, name, **kw):
        client = MockServiceClient()
        client.srv_name = name
        client.srv_type = srv_type
        self._clients[name] = client
        return client

    def create_subscription(self, *a, **kw):
        # Record the subscription (topic, msg_type, qos) for the same reason as
        # create_service. msg_type is the 1st positional (or 'msg_type'); topic the
        # 2nd (or 'topic'); the QoS the 4th (or 'qos_profile') — recorded because
        # DURABILITY is behaviour, not decoration: a latched declaration published
        # once per session is invisible to a VOLATILE subscriber that connects
        # after it, so a test has to be able to see which one a node asked for.
        msg_type = a[0] if len(a) >= 1 else kw.get('msg_type')
        name = a[1] if len(a) >= 2 else kw.get('topic')
        sub = MagicMock()
        sub.topic_name = name
        sub.msg_type = msg_type
        sub.qos = a[3] if len(a) >= 4 else kw.get('qos_profile')
        if name is not None:
            self._subscriptions[name] = sub
        return sub

    def create_publisher(self, msg_type, topic, qos, **kw):
        pub = MockPublisher()
        pub.topic_name = topic
        pub.msg_type = msg_type
        pub.qos = qos                       # see create_subscription
        self._publishers[topic] = pub
        return pub

    def create_timer(self, *a, **kw):
        return MagicMock()

    def destroy_node(self):
        pass


class GoalResponse:
    """Stand-in for rclpy.action.GoalResponse."""
    REJECT = 1
    ACCEPT = 2


class CancelResponse:
    """Stand-in for rclpy.action.CancelResponse."""
    REJECT = 1
    ACCEPT = 2


class MockActionServer:
    """Stand-in for rclpy.action.ActionServer.

    Accepts both the simple positional-callback form (HomeMotors:
    ``ActionServer(node, type, name, execute_cb)``) and the keyword form the
    bb/throw action uses (execute/goal/cancel callbacks + callback_group).
    """
    def __init__(self, node, action_type, name, execute_callback=None,
                 goal_callback=None, cancel_callback=None, callback_group=None):
        self._action_type = action_type
        self._name = name
        self._execute_callback = execute_callback
        self._goal_callback = goal_callback
        self._cancel_callback = cancel_callback
        self._callback_group = callback_group
        # Conduit drift-guard: expose the action (name, type) and register on the node
        # so a contract test can introspect it (real rclpy hides these in a Waitable).
        self.action_name = name
        self.action_type = action_type
        if node is not None and hasattr(node, '_action_servers'):
            node._action_servers[name] = self


class MockActionClient:
    """Stand-in for rclpy.action.ActionClient."""
    def __init__(self, node, action_type, name):
        self._action_type = action_type
        self._name = name
        self._server_ready = True
        # Conduit drift-guard: expose (name, type) + register on the node.
        self.action_name = name
        self.action_type = action_type
        if node is not None and hasattr(node, '_action_clients'):
            node._action_clients[name] = self

    def server_is_ready(self):
        return self._server_ready

    def send_goal_async(self, goal):
        future = MockFuture()
        return future


class MockFuture:
    """Stand-in for rclpy Future."""
    def __init__(self):
        self._done = False
        self._result = None
        self._exception = None

    def done(self):
        return self._done

    def result(self):
        if self._exception:
            raise self._exception
        return self._result

    def set_result(self, result):
        self._result = result
        self._done = True

    def set_exception(self, exc):
        self._exception = exc
        self._done = True

    def add_done_callback(self, cb):
        # Mock futures never resolve on their own; if already done, fire now.
        if self._done:
            cb(self)


class MockServiceClient:
    """Stand-in for rclpy service client."""
    def __init__(self):
        self._ready = True
        self.srv_name = 'mock_service'

    def service_is_ready(self):
        return self._ready

    def call_async(self, request):
        future = MockFuture()
        return future

    def wait_for_service(self, timeout_sec=None):
        return self._ready


# ── Register all mock modules ─────────────────────────────────

_create_mock_module('jugglebot_interfaces')
_create_mock_module('jugglebot_interfaces.msg', {
    'MotorStateSingle': MotorStateSingle,
    'BallButlerCalibrationResult': BallButlerCalibrationResult,
    'BallButlerHeartbeat': BallButlerHeartbeatMsg,
    'CatchEvent': CatchEventMsg,
    'CatchingConeHeartbeat': CatchingConeHeartbeatMsg,
    'CatchTimingResult': CatchTimingResultMsg,
    'HandFanStatus': HandFanStatusMsg,
    'WaveCameraHeartbeat': WaveCameraHeartbeatMsg,
    'WaveRecordEvent': WaveRecordEventMsg,
    'HandTelemetryMessage': HandTelemetryMessage,
    'MocapDataMulti': MocapDataMulti,
    'MocapDataSingle': MocapDataSingle,
    'RigidBodyPose': RigidBodyPose,
    'RigidBodyPoses': RigidBodyPoses,
    'RobotState': RobotState,
    'SetMotorVelCurrLimitsMessage': SetMotorVelCurrLimitsMessage,
    'ThrowAnnouncement': ThrowAnnouncement,
    'TrajectoryStatus': TrajectoryStatus,
    'PlatformPoseCommand': PlatformPoseCommand,
    'DynamicTargetCommand': DynamicTargetCommand,
    'TargetFeedback': TargetFeedback,
    'BallState': BallState,
    'BallStateArray': BallStateArray,
    'HumanThrowEvent': HumanThrowEvent,
    'HumanThrowTruth': HumanThrowTruth,
})
_create_mock_module('jugglebot_interfaces.srv', {
    'ActivateOrDeactivate': ActivateOrDeactivate,
    'LevelledActivateTargets': LevelledActivateTargets,
    'GetTiltReadingService': GetTiltReadingService,
    'ODriveCommandService': ODriveCommandService,
    'SetFloat': SetFloat,
    'SetHandFan': SetHandFan,
    'SetHandGains': SetHandGains,
    'SetString': SetString,
    'BallButlerThrow': BallButlerThrow,
    'BallButlerAim': BallButlerAim,
    'GoToPose': GoToPose,
    'SetTrajectoryLimits': SetTrajectoryLimits,
    'TimedTarget': TimedTarget,
    'InstallSegment': InstallSegment,
})
_create_mock_module('jugglebot_interfaces.action', {
    'HomeMotors': HomeMotors,
    'BallButlerThrowCmd': BallButlerThrowCmd,
    'Juggle': Juggle,
})

_create_mock_module('geometry_msgs')
_create_mock_module('geometry_msgs.msg', {
    'Point': Point,
    'Quaternion': Quaternion,
    'Vector3': Vector3,
    'Vector3Stamped': Vector3Stamped,
    'Pose': Pose,
    'PoseStamped': PoseStamped,
    'Transform': Transform,
    'TransformStamped': TransformStamped,
})

_create_mock_module('std_msgs')
_create_mock_module('std_msgs.msg', {
    'Float64MultiArray': Float64MultiArray,
    'Float32MultiArray': Float32MultiArray,
    'Float64': MockFloat64,
    'String': MockString,
    'Bool': MockBool,
    'Header': MockHeader,
})

_create_mock_module('std_srvs')
_create_mock_module('std_srvs.srv', {'Trigger': Trigger, 'SetBool': SetBool})


# ── tf2_ros mock (UNCONDITIONAL, like rclpy) ──────────────────────────
# The REAL Foxy tf2_ros cannot be used here no matter what the box has
# installed: its first import line is `from rclpy.duration import Duration`,
# and this file replaces `rclpy` with a plain module (not a package), so the
# submodule import raises ModuleNotFoundError before tf2_ros finishes loading.
# mocap_node.py imports tf2_ros at module level, which is why that node was
# unimportable — and therefore untested — until 2026-08-21. Only
# StaticTransformBroadcaster is used in this tree.
class _MockStaticTransformBroadcaster:
    """Stand-in for tf2_ros.StaticTransformBroadcaster.

    Mirrors the real constructor's one observable effect — it creates a
    /tf_static publisher on the node — so a test can assert the static TF was
    broadcast without a running ROS graph.
    """

    def __init__(self, node, qos=None):
        self._node = node
        self.sent = []
        self.pub_tf = node.create_publisher(object, '/tf_static', 1)

    def sendTransform(self, transform):
        self.sent.append(transform)


_create_mock_module('tf2_ros', {
    'StaticTransformBroadcaster': _MockStaticTransformBroadcaster,
    'TransformBroadcaster': _MockStaticTransformBroadcaster,
})

# ── rclpy ────────────────────────────────────────────────────────────────────
# THE MODULE-LEVEL STAND-INS ARE PLAIN FUNCTIONS, NEVER Mocks.
#
# `rclpy.ok()` is the loop condition of twelve `while rclpy.ok():` waits in
# reload_coordinator_node alone, and the tests that drive those waits patch
# `time.sleep` to a no-op while the loop's exit stays a REAL wall-clock deadline
# — so a single test spins the condition millions of times. A MagicMock records
# every one of those calls in `mock_calls` forever, and this module is built ONCE
# per worker process, so nothing ever frees them. Measured 2026-09-07
# (`pytest tests/ros/test_toss_coordinator.py -q`): 2.41 M retained
# `unittest.mock._Call` objects and a 1.21 GB peak RSS in that one file, ~960 MB
# of it from four tier-8b tests that each spin a 5 s wait. Under
# `./run_tests.sh --full` (4 xdist workers, `--dist loadfile`, so a file's whole
# leak lands in one worker) that is what put a worker at 2.43 GB anon-rss and got
# it OOM-killed — the `[gwN] node down: Not properly terminated` that wedged the
# gate twice on 2026-09-06/07.
#
# Nothing is given up by dropping the Mock, and the reason is structural rather
# than incidental: this module lives for the whole worker, so its call record is
# SHARED by every test in every file that worker runs. A call-count assertion on
# it could never have been sound — the count depends on which tests ran before —
# and no test in this tree makes one. A test that needs `ok()` to go False
# replaces the attribute (`test_toss_coordinator.py`'s
# `monkeypatch.setattr(rclpy, 'ok', _ok)`), which behaves identically against a
# function. The invariant is pinned by
# `tests/ros/test_ros_mock_hygiene.py`.
def _rclpy_ok(*_args, **_kwargs):
    """``rclpy.ok()`` — always True, and deliberately NOT a Mock (see above)."""
    return True


def _rclpy_noop(*_args, **_kwargs):
    """``init`` / ``shutdown`` / ``spin_once`` — no-ops, NOT Mocks (see above).

    Same failure class as ``ok``: any ``while rclpy.ok(): spin_once`` driver
    would spin ``rclpy.spin_once`` the same way, so a Mock here is the same
    unbounded process-lifetime call record one driver away.
    """
    return None


mock_rclpy = _create_mock_module('rclpy')
mock_rclpy.ok = _rclpy_ok
mock_rclpy.init = _rclpy_noop
mock_rclpy.shutdown = _rclpy_noop
mock_rclpy.spin_once = _rclpy_noop
mock_rclpy.time = types.SimpleNamespace(Duration=MockDuration, Time=MockTime)

_create_mock_module('rclpy.node', {'Node': MockNode})
_create_mock_module('rclpy.action', {
    'ActionServer': MockActionServer,
    'ActionClient': MockActionClient,
    'GoalResponse': GoalResponse,
    'CancelResponse': CancelResponse,
})


# ── FALLBACK stubs: diagnostic_msgs / ament_index_python ──────────────
# Everything above is injected UNCONDITIONALLY — those packages have no
# non-ROS2 implementation, so a mock is the only option. These two are
# different, and are registered only when the real package is absent:
#
#   * ``diagnostic_msgs`` is DELIBERATELY the real package on the Jetson.
#     tests/ros/test_teensy_bridge_node_read.py's docstring says so
#     explicitly, and the real message classes are stricter than any stub
#     (see the ``level`` note below). Shadowing them unconditionally would
#     silently lower fidelity on the box that is authoritative for ROS
#     behaviour, to buy portability nothing on that box needs.
#   * ``ament_index_python`` is already handled where it matters:
#     ``motion/friction_ff_params.py`` wraps its import in try/except and
#     falls back to the source tree, and tests/motion/test_friction_ff_params.py
#     pins that fallback by simulating the ImportError. Only
#     ``ball_butler_node.py``'s TOP-LEVEL import is unguarded — its call
#     site (``:317``) is already inside try/except — so the stub exists
#     purely so that module can be imported.
#
# Together these make tests/ros/ importable without a ROS2 installation
# (this file's opening docstring claims exactly that, and until 2026-08-02
# the claim was false for the four modules importing these two packages:
# teensy_bridge_node, trajectory_node, orchestrator_node, motion_bridge_node
# (removed 2026-09-01 with the MPC chain), plus ball_butler_node).

try:  # pragma: no cover - exercised on the Jetson, where the real package wins
    import diagnostic_msgs.msg  # noqa: F401
except ImportError:
    class DiagnosticStatus:
        """Stand-in for diagnostic_msgs/DiagnosticStatus.

        The severity constants are ``bytes``, NOT ints — Foxy declares
        ``level`` as ``byte``, so the real class asserts
        ``bytes`` of length 1 and ``DiagnosticStatus(level=1)`` raises.
        Production assigns ``status.level = DiagnosticStatus.OK`` and tests
        compare against the same constants, so int constants here would
        compare equal to each other but never to a real-package value —
        divergence that only shows up when someone moves a test between
        platforms. Values verified against the installed Foxy package.
        """
        OK = b'\x00'
        WARN = b'\x01'
        ERROR = b'\x02'
        STALE = b'\x03'

        def __init__(self, level=b'\x00', name='', message='',
                     hardware_id='', values=None):
            self.level = level
            self.name = name
            self.message = message
            self.hardware_id = hardware_id
            self.values = values if values is not None else []

    class KeyValue:
        """Stand-in for diagnostic_msgs/KeyValue (fields: key, value)."""

        def __init__(self, key='', value=''):
            self.key = key
            self.value = value

    _create_mock_module('diagnostic_msgs')
    _create_mock_module('diagnostic_msgs.msg', {
        'DiagnosticStatus': DiagnosticStatus,
        'KeyValue': KeyValue,
    })

try:  # pragma: no cover - exercised on the Jetson, where the real package wins
    import ament_index_python.packages  # noqa: F401
except ImportError:
    class PackageNotFoundError(KeyError):
        """Real one subclasses KeyError -> LookupError; callers catch broadly."""

    def _get_package_share_directory(package_name, *_args, **_kwargs):
        # Raise rather than invent a path: without an ament index there IS no
        # share directory, and every call site in this repo is already inside
        # try/except and falls back to the source tree. Returning a plausible
        # but wrong path would turn a handled absence into a silent mislookup.
        raise PackageNotFoundError(package_name)

    _create_mock_module('ament_index_python')
    _create_mock_module('ament_index_python.packages', {
        'get_package_share_directory': _get_package_share_directory,
        'get_package_share_path': _get_package_share_directory,
        'PackageNotFoundError': PackageNotFoundError,
    })

try:  # pragma: no cover - exercised on the Jetson, where the real package wins
    import rcl_interfaces.msg  # noqa: F401
except ImportError:
    class SetParametersResult:
        """Stand-in for rcl_interfaces/SetParametersResult (fields: successful,
        reason) — teensy_bridge_node's hand_torque_ff_gain param-set
        validation hook (add_on_set_parameters_callback) returns one of
        these. Same pattern as the diagnostic_msgs/ament_index_python
        fallbacks above: real package wins on the Jetson."""

        def __init__(self, successful=True, reason=''):
            self.successful = successful
            self.reason = reason

    _create_mock_module('rcl_interfaces')
    _create_mock_module('rcl_interfaces.msg', {
        'SetParametersResult': SetParametersResult,
    })


class _MockReentrantCallbackGroup:
    pass


class _MockMutuallyExclusiveCallbackGroup:
    pass


_create_mock_module('rclpy.callback_groups', {
    'ReentrantCallbackGroup': _MockReentrantCallbackGroup,
    'MutuallyExclusiveCallbackGroup': _MockMutuallyExclusiveCallbackGroup,
})


class _MockMultiThreadedExecutor:
    def __init__(self, *a, **kw):
        self._nodes = []
    def add_node(self, node):
        self._nodes.append(node)
    def spin(self):
        pass
    def shutdown(self):
        pass


class _MockLoggingSeverity:
    """rclpy.logging.LoggingSeverity's values (rcutils' own numbers)."""
    UNSET, DEBUG, INFO, WARN, ERROR, FATAL = 0, 10, 20, 30, 40, 50


_create_mock_module('rclpy.logging', {
    'LoggingSeverity': _MockLoggingSeverity,
})
_create_mock_module('rclpy.executors', {
    'MultiThreadedExecutor': _MockMultiThreadedExecutor,
    'SingleThreadedExecutor': _MockMultiThreadedExecutor,
})
_create_mock_module('rclpy.time', {
    'Time': MockTime,
    'Duration': MockDuration,
})

# rclpy.qos — minimal mock for DurabilityPolicy, ReliabilityPolicy, QoSProfile
class _MockDurabilityPolicy:
    TRANSIENT_LOCAL = 1
    VOLATILE = 2

class _MockReliabilityPolicy:
    RELIABLE = 1
    BEST_EFFORT = 2

class _MockQoSProfile:
    def __init__(self, depth=10, durability=None, reliability=None, **kw):
        self.depth = depth
        self.durability = durability
        self.reliability = reliability

_create_mock_module('rclpy.qos', {
    'QoSProfile': _MockQoSProfile,
    'DurabilityPolicy': _MockDurabilityPolicy,
    'ReliabilityPolicy': _MockReliabilityPolicy,
})


# ════════════════════════════════════════════════════════════════
# Phase 2: Pytest fixtures (available after mock injection)
# ════════════════════════════════════════════════════════════════

import pytest  # noqa: E402 — must come after mock injection

# A path that cannot exist, used to pin the C-LEVEL-2 tilt-map loader OFF.
_NO_TILT_CAL = os.path.join(
    os.sep, 'nonexistent', 'jugglebot-tests', 'tilt_calibration.yaml')


@pytest.fixture(autouse=True)
def no_tilt_calibration(monkeypatch):
    """Every `tests/ros` node starts with NO tilt calibration map loaded.

    `trajectory_node` loads `config/tilt_calibration.yaml` in `__init__`
    (contract C-LEVEL-2, `ros_ws/docs/levelling_frame.md`), resolving the repo
    **source tree** before the ament share dir. That file is now REAL: the first
    machine-written capture was committed on 2026-08-10 (3df256b), which is the
    day this fixture stopped being anticipatory and started being the only thing
    holding the line. Without it, every TrajectoryNode built in this directory
    would silently apply a hardware calibration, and every test that pins an
    exact corrected rotvec (`test_levelling_frame.py::_expected_rotvec` and its
    whole E-row family) would fail with a diff of a few thousandths of a radian
    and no obvious cause.

    Both non-override candidates now resolve, so a test cannot manufacture
    absence by blanking one of them: `setup.py` installs the YAML whenever it
    exists, so `colcon build` populates `share/jugglebot/config/` too. Absence
    has to be pinned at `tilt_map_candidates` itself — see
    `test_trajectory_tilt_map.py::test_loader_absent_file_logs_info_not_error`,
    which learned that the expensive way.

    Worse than the noise is what it would mean: the suite's answers would depend
    on whether this particular machine had been calibrated, so the same commit
    would pass on one checkout and fail on another. A unit test must not read the
    robot's measurements. Tests that WANT a map set `$JUGGLEBOT_TILT_CAL`
    themselves (the env override is authoritative, so pointing it at a real file
    wins) — see `test_trajectory_tilt_map.py`.
    """
    # Read the env-var NAME from the module under test, never a literal: a rename
    # would otherwise leave this fixture green while it pins nothing at all, and
    # the failure it exists to prevent returns with no test naming it.
    from jugglebot.motion.tilt_map import TILT_MAP_ENV
    monkeypatch.setenv(TILT_MAP_ENV, _NO_TILT_CAL)


_MOCAP_NODE_USERS: dict = {}


def _module_uses_mocap_node(path) -> bool:
    """Whether the test module's source names ``MocapNode`` (cached text check)."""
    if path not in _MOCAP_NODE_USERS:
        try:
            with open(path, 'r', encoding='utf-8', errors='replace') as f:
                _MOCAP_NODE_USERS[path] = 'MocapNode' in f.read()
        except OSError:
            _MOCAP_NODE_USERS[path] = False
    return _MOCAP_NODE_USERS[path]


@pytest.fixture(autouse=True)
def no_real_plumb_line_state(request, monkeypatch, tmp_path):
    """No `tests/ros` MocapNode reads the robot's last accepted plumb-line record.

    `mocap_node.DEFAULT_PLUMB_LINE_STATE_FILE` is
    ``~/bb_calibration_sessions/plumb_line_last_accepted.json`` -- on the Jetson
    that file is REAL after the first adoption, and a MocapNode built in a test
    would publish its vector at start-up and change every plumb assertion
    (same class of failure as `no_tilt_calibration`). Pointed at a per-test tmp
    path. Patched only when `jugglebot.mocap_node` is already imported, or the
    test module itself names ``MocapNode`` (then imported here, cached by
    sys.modules); every other test never imports it because of this fixture.
    """
    import sys
    mn = sys.modules.get('jugglebot.mocap_node')
    if mn is None and _module_uses_mocap_node(str(request.node.fspath)):
        try:
            import importlib
            mn = importlib.import_module('jugglebot.mocap_node')
        except Exception:                      # pragma: no cover - a broken import fails its own test
            mn = None
    if mn is not None:
        monkeypatch.setattr(mn, 'DEFAULT_PLUMB_LINE_STATE_FILE',
                            str(tmp_path / 'plumb_line_last_accepted.json'))


@pytest.fixture(autouse=True)
def in_process_segment_solver(monkeypatch):
    """Every `tests/ros` TrajectoryNode solves `install_segment` IN-PROCESS.

    Production builds a `WorkerSegmentSolver` (a spawned planner process) so the
    60-206 ms solve never starves the 40 Hz emitter.  Spawning a worker per
    constructed node would make this directory slow and would hide every
    `monkeypatch(tn.sk_exec, 'install_segment', ...)` and `time.perf_counter`
    freeze in a child process, so the node's factory name is pointed at the
    test double, which looks both up at CALL time (existing monkeypatches keep
    their meaning).  The double REINSTATES the starvation by design -- a test in
    `test_install_segment.py` pins that the shipped default is the worker, so
    this fixture can never become production behaviour.  Modelled on
    `no_tilt_calibration` above.  Tests wanting a custom solver pass
    `TrajectoryNode(segment_solver=...)`, which bypasses the factory.
    """
    from jugglebot import trajectory_node as tn
    from jugglebot.motion.skills.solver_worker import InProcessSegmentSolver
    monkeypatch.setattr(tn, '_default_segment_solver_factory',
                        lambda **_kw: InProcessSegmentSolver())


@pytest.fixture
def motor_state_single():
    """Fresh MotorStateSingle mock instance."""
    return MotorStateSingle()


@pytest.fixture
def sample_heartbeat_data():
    """Valid 7+ byte ODrive heartbeat CAN frame.

    Layout: 4 bytes axis_error (uint32=0), byte4=current_state (8=CLOSED_LOOP),
    byte5=procedure_result (0=SUCCESS), byte6=traj_done flags (0x01=done),
    byte7=padding.
    """
    return struct.pack('<IBBBB', 0, 8, 0, 0x01, 0)


@pytest.fixture
def sample_error_data():
    """Valid 8-byte ODrive error frame: active_errors=512 (undervoltage), disarm=0."""
    return struct.pack('<II', 512, 0)


@pytest.fixture
def sample_encoder_data():
    """Valid 8-byte encoder estimate: pos=1.5 rev, vel=0.25 rev/s."""
    return struct.pack('<ff', 1.5, 0.25)


@pytest.fixture
def sample_bb_heartbeat_data():
    """Valid 8-byte Ball Butler heartbeat frame.

    ball_in_hand=True, state=IDLE(1), state_data=0,
    yaw_enc=1000, pitch_enc=500, hand_enc=200.
    """
    state_byte = (1 << 1) | 0x01  # state=1 (IDLE), ball_in_hand=True
    return struct.pack('<BBHHH', state_byte, 0, 1000, 500, 200)

