"""RPC method argument encoders for the can-bridge link.

Thin, typed wrappers over the codegen-emitted argument dataclasses (hoisted into
``config/generate_udp_protocol.py``). The
packed structs in the generated ``udp_protocol`` module are the single source of
truth; this module gives the bridge (and any future Jetson-side client) a clean
per-method encode API plus the ``AXIS_ALL`` broadcast sentinel, so the encoding
lives in one tested place.

Each ``encode_*`` returns the packed args ``bytes`` ready for
``RpcClient.call(method, args)``. The firmware ``rpc.h`` consumes the *same*
generated structs (via ``using JbUdp::RpcArgs::...``); byte layouts are validated
against the firmware in ``tests/teensy_link/test_rpc_args.py``.
"""

from __future__ import annotations

import math
import struct
from collections import namedtuple

from . import protocol as p
from .protocol import (
    AXIS_ALL,
    ArgAxisState,
    ArgControllerMode,
    ArgVelCurr,
    ArgPosGain,
    ArgVelGains,
    ArgAbsPosition,
    ArgAxisOnly,
    ArgSdoRead,
    ArgSdoWrite,
    ResultTimeOfDay,
    ArgBbThrow,
    ArgHandFanSet,
    ArgPlatformImuCtrl,
    ArgPlatformImuRead,
    ArgRobotState,
    ResultAxisVersions,
    ResultBbAxisVersions,
    ResultHandTorqueScale,
    ArgHandMoveTo,
    ArgActivateTo,
    ResultHandMoveTo,
    ResultBbThrow,
    ArgPlatformFwBegin,
    ArgPlatformFwData,
    ArgPlatformFwVerify,
    ArgWaveCmd,
    ArgRebootBridge,
    ResultRebootBridge,
    RebootRefuse,
    REBOOT_BRIDGE_MAGIC,
    REBOOT_BRIDGE_DELAY_MS,
)

RpcMethod = p.RpcMethod

__all__ = [
    "AXIS_ALL",
    # dataclasses (re-exported)
    "ArgAxisState", "ArgControllerMode", "ArgVelCurr", "ArgPosGain",
    "ArgVelGains", "ArgAbsPosition", "ArgAxisOnly", "ArgSdoRead", "ArgSdoWrite",
    "ResultTimeOfDay", "ArgBbThrow", "ArgRobotState",
    # encoders
    "encode_set_axis_state", "encode_set_controller_mode",
    "encode_set_vel_curr_limits", "encode_set_pos_gain", "encode_set_vel_gains",
    "encode_set_absolute_position", "encode_clear_errors", "encode_reboot",
    "encode_encoder_search", "encode_reboot_bridge", "decode_reboot_bridge_result",
    "describe_reboot_refusal", "REBOOT_REFUSE_WORDS", "encode_home", "encode_activate", "encode_activate_to",
    "ACTIVATE_TO_BAND_REV", "activate_to_out_of_band", "encode_deactivate",
    "encode_sdo_read", "encode_sdo_write", "encode_state_write",
    "ArgHandFanSet", "HAND_FAN_MODES", "HandFanStatus", "encode_hand_fan_set", "decode_hand_fan_status",
    "decode_hand_cmd_echo",
    "encode_bb_throw", "ResultBbThrow", "decode_bb_throw_result", "encode_bb_reload", "encode_bb_reset",
    "encode_bb_calibrate_loc", "encode_bb_cancel",
    "decode_time_of_day_result", "ResultAxisVersions",
    "ResultBbAxisVersions", "decode_bb_axis_versions_result", "BB_FIRST_NODE",
    "encode_axis_versions_result", "decode_axis_versions_result",
    # Platform firmware-over-CAN (2026-09-09)
    "encode_platform_fw_begin", "encode_platform_fw_data",
    "encode_platform_fw_verify", "encode_platform_fw_commit",
    "decode_platform_fw_reply", "platform_fw_rewind_frame",
    "PLATFORM_FW_STATUS_NAMES",
    "PLATFORM_FW_STATUS_OK", "PLATFORM_FW_STATUS_BUSY",
    "PLATFORM_FW_STATUS_BAD_STATE", "PLATFORM_FW_STATUS_BAD_SEQ",
    "PLATFORM_FW_STATUS_TOO_BIG", "PLATFORM_FW_STATUS_BAD_CRC",
    "PLATFORM_FW_STATUS_BAD_IDENTITY", "PLATFORM_FW_STATUS_FLASH_ERR",
    "PLATFORM_FW_STATUS_PARKING", "PLATFORM_FW_STATUS_PARK_FAILED",
    "FW_OP_INFO", "BB_FW_VERSION_EXPECTED",
    # HAND_MOVE_TO (FW 26)
    "ArgHandMoveTo", "ResultHandMoveTo", "encode_hand_move_to",
    "encode_hand_move_to_result", "decode_hand_move_to_result",
    "HAND_AXIS", "HAND_MOVE_ARRIVED", "HAND_MOVE_SUPERSEDED", "HAND_MOVE_TIMEOUT",
    "HAND_MOVE_STALLED",
    "HAND_MOVE_ABORTED", "HAND_MOVE_OUTCOME_NAMES",
    # WAVE_CMD (FW 33)
    "ArgWaveCmd", "encode_wave_cmd", "WAVE_CMD_FLAG_CLEAR_FAULTS",
    # method association
    "METHOD",
]


def encode_set_axis_state(axis: int, state: int) -> bytes:
    """SET_AXIS_STATE: set an ODrive axis's requested state (e.g. CLOSED_LOOP)."""
    return ArgAxisState(axis=int(axis), state=int(state)).pack()


def encode_set_controller_mode(axis: int, ctrl: int, input_mode: int) -> bytes:
    """SET_CONTROLLER_MODE: set control_mode + input_mode."""
    return ArgControllerMode(axis=int(axis), ctrl=int(ctrl),
                             input=int(input_mode)).pack()


def encode_set_vel_curr_limits(axis: int, vel_limit: float,
                               curr_limit: float) -> bytes:
    """SET_VEL_CURR_LIMITS: velocity (rev/s) + current (A) limits."""
    return ArgVelCurr(axis=int(axis), vel_limit=float(vel_limit),
                      curr_limit=float(curr_limit)).pack()


def encode_set_pos_gain(axis: int, pos_gain: float) -> bytes:
    """SET_POS_GAIN: position gain."""
    return ArgPosGain(axis=int(axis), pos_gain=float(pos_gain)).pack()


def encode_set_vel_gains(axis: int, vel_gain: float, vel_int_gain: float) -> bytes:
    """SET_VEL_GAINS: velocity gain + velocity integrator gain."""
    return ArgVelGains(axis=int(axis), vel_gain=float(vel_gain),
                       vel_int_gain=float(vel_int_gain)).pack()


def encode_set_absolute_position(axis: int, position: float) -> bytes:
    """SET_ABSOLUTE_POSITION: absolute position (rev), post-homing."""
    return ArgAbsPosition(axis=int(axis), position=float(position)).pack()


def encode_clear_errors(axis: int = AXIS_ALL) -> bytes:
    """CLEAR_ERRORS: clear errors on one axis or all (AXIS_ALL)."""
    return ArgAxisOnly(axis=int(axis)).pack()


def encode_reboot(axis: int = AXIS_ALL) -> bytes:
    """REBOOT_ODRIVES: reboot one axis or all (AXIS_ALL)."""
    return ArgAxisOnly(axis=int(axis)).pack()


def encode_reboot_bridge() -> bytes:
    """REBOOT_BRIDGE (can-bridge FW 58, FEAT-81): reset the can-bridge CPU, never the drives.

    The magic is supplied HERE, by the host function, never by the operator: a stray or
    mistyped call cannot reset the board by accident. There is deliberately no uptime
    argument (owner decision). The call is NON-IDEMPOTENT (``rpc.NON_IDEMPOTENT_METHODS``):
    a retry after a lost reply could land on the fresh boot and reset it again.
    """
    return ArgRebootBridge(magic=int(REBOOT_BRIDGE_MAGIC)).pack()


def decode_reboot_bridge_result(blob: bytes) -> ResultRebootBridge:
    """Decode the REBOOT_BRIDGE result (exact 2 B: refuse_mask, axis_mask). The firmware
    sends it with OK (both 0) and with ERR_REJECTED; it sends NONE with ERR_BAD_ARGS."""
    return ResultRebootBridge.unpack(blob)


#: Operator words for each ``RebootRefuse`` bit (glossary terms).
REBOOT_REFUSE_WORDS = {
    int(RebootRefuse.ARMED): "ARMED: the robot is Armed",
    int(RebootRefuse.LADDER): "LADDER: an Activate, Deactivate or Homing is pending or running",
    int(RebootRefuse.STOW): "STOW: a Stow is pending or its descent is running",
    int(RebootRefuse.STREAM): "STREAM: the setpoint stream output is enabled",
    int(RebootRefuse.DRIVE_NOT_IDLE): "DRIVE_NOT_IDLE: a drive last reported a state other than Idle",
    int(RebootRefuse.PENDING): "PENDING: a bridge reboot is already latched",
}


def describe_reboot_refusal(refuse_mask: int, axis_mask: int) -> list:
    """One line per set refuse bit, naming drives in glossary words (Leg 0-5, Hand =
    axis 6) after DRIVE_NOT_IDLE. Unknown bits are reported by number, never dropped."""
    out = []
    known = 0
    for bit, words in REBOOT_REFUSE_WORDS.items():
        known |= bit
        if refuse_mask & bit:
            line = words
            if bit == int(RebootRefuse.DRIVE_NOT_IDLE):
                names = [("Hand" if a == 6 else f"Leg {a}") for a in range(7) if axis_mask & (1 << a)]
                line += f" ({', '.join(names) if names else 'none named'})"
            out.append(line)
    extra = refuse_mask & ~known & 0xFF
    if extra:
        out.append(f"unknown refuse bits 0x{extra:02X}")
    return out


def encode_encoder_search(axis: int = AXIS_ALL) -> bytes:
    """ENCODER_SEARCH (firmware stub — returns ERR_NOT_IMPL today)."""
    return ArgAxisOnly(axis=int(axis)).pack()


def encode_home(axis: int = AXIS_ALL) -> bytes:
    """HOME (firmware stub — returns ERR_NOT_IMPL today)."""
    return ArgAxisOnly(axis=int(axis)).pack()


def encode_activate(axis: int = AXIS_ALL) -> bytes:
    """ACTIVATE: TRAP_TRAJ move to the active pose.

    ``AXIS_ALL`` activates every present leg in parallel (even platform rise); a
    single leg index activates just that leg iff present.
    """
    return ArgAxisOnly(axis=int(axis)).pack()


# ACTIVATE_TO (can-bridge FW 51, BUG-130). The Python twin of
# canbridge_config.h ACTIVATE_TO_BAND_REV, pinned equal by
# tests/teensy_link/test_activate_to_codec.py. The firmware is the enforcement
# point; this twin lets the host refuse by name BEFORE sending, instead of
# learning only ERR_BAD_ARGS.
ACTIVATE_TO_BAND_REV = 0.10


def activate_to_out_of_band(targets, constants) -> list:
    """The Leg indices whose target is non-finite or further than
    ``ACTIVATE_TO_BAND_REV`` from ``constants[i]`` (the firmware's
    JBOp::ACTIVATE_POSITION_REVS). Empty = the firmware will accept the band."""
    bad = []
    for i, (t, c) in enumerate(zip(targets, constants)):
        if not math.isfinite(float(t)) or abs(float(t) - float(c)) > ACTIVATE_TO_BAND_REV:
            bad.append(i)
    if len(list(targets)) != 6:
        bad.append(-1)
    return bad


def encode_activate_to(leg_targets_rev) -> bytes:
    """ACTIVATE_TO args: six Leg targets (rev, Jugglebot convention).

    ACTIVATE(AXIS_ALL) with these Leg targets instead of the constant Active pose;
    the firmware refuses (ERR_BAD_ARGS, nothing latched) a target outside its band.
    """
    t = tuple(float(x) for x in leg_targets_rev)
    if len(t) != 6:
        raise ValueError(f"ACTIVATE_TO needs six Leg targets, got {len(t)}")
    return ArgActivateTo(target_rev=t).pack()


def encode_deactivate(axis: int = AXIS_ALL) -> bytes:
    """DEACTIVATE: TRAP_TRAJ controlled lower to the STOW pose, then IDLE.

    ``AXIS_ALL`` deactivates every present leg in parallel (even platform descent);
    a single leg index deactivates just that leg iff present.
    """
    return ArgAxisOnly(axis=int(axis)).pack()


def encode_sdo_read(axis: int, endpoint: int) -> bytes:
    """SDO_READ: arbitrary parameter read — FIRE-AND-FORGET. The value never
    reaches the Jetson, so this CANNOT be used to read a register back.

    The ODrive does answer on TxSdo, but nothing correlates that reply to the
    caller: ``rpc.cpp``'s SDO_READ case returns an empty result blob, and
    ``can_buses.cpp``'s TxSdo decode consumes a reply ONLY for the hand's
    ``get_gpio_states`` (the ball sensor), discarding every other. No uplink frame
    carries an arbitrary SDO value. The hand is refused outright — SDO_READ is
    absent from ``hand_axis6_permitted``, so axis 6 gets ERR_REJECTED before
    anything leaves the Teensy.

    Reading a register back needs a firmware change, not a caller change; the
    analysis is in ``odrive-config-drift-assertion.md``.
    """
    return ArgSdoRead(axis=int(axis), endpoint=int(endpoint)).pack()


def encode_sdo_write(axis: int, endpoint: int, value: float) -> bytes:
    """SDO_WRITE: arbitrary parameter write."""
    return ArgSdoWrite(axis=int(axis), endpoint=int(endpoint),
                       value=float(value)).pack()


def decode_time_of_day_result(blob: bytes) -> int:
    """Decode a TIME_OF_DAY_QUERY result blob → Jetson wall-clock µs."""
    return int(ResultTimeOfDay.unpack(blob).jetson_wall_us)


def decode_hand_cmd_echo(data: bytes, vel_scale: float, tor_scale: float):
    """Decode a HAND_CMD_ECHO frame's 8-byte ``data`` (the sniffed ODrive
    Set_Input_Pos payload) → (pos_rev, vel_ff, tor_ff), byte-identical to
    can_node._handle_hand_input_pos: unpack ``<f h h>`` then divide vel/tor by
    INPUT_SCALE_HAND_VEL / INPUT_SCALE_HAND_TOR. The caller passes the scales (from
    protocol_config) so this module stays free of the ROS/codegen import graph."""
    pos, vel_ff, tor_ff = struct.unpack('<fhh', bytes(data[:8]))
    return float(pos), vel_ff / vel_scale, tor_ff / tor_scale


# ── Firmware version pull ─────────────────────────────────────────────────────
# GET_AXIS_VERSIONS takes NO args (the request is empty) and returns the
# ResultAxisVersions blob SYNCHRONOUSLY in the RPC response (a bridge-local cache
# read — no CAN3 round-trip). The firmware fills it with the raw 8-byte ODrive
# Get_Version payload per Jugglebot axis (axis-major) + a received bitmask. The
# bridge decodes the set-bit axes via jugglebot.can.odrive.decode_get_version and
# runs MotorStateTracker.validate_group — version semantics live in tested Python.

_VERSION_BYTES_PER_AXIS = 8
# Axis count = the raw-array length / 8 (NUM_AXES = 7 today), read from the struct
# so it tracks the codegen rather than a hardcoded literal.
_NUM_VERSION_AXES = len(ResultAxisVersions().raw) // _VERSION_BYTES_PER_AXIS


def encode_axis_versions_result(per_axis_raw: dict) -> bytes:
    """Pack a GET_AXIS_VERSIONS result blob from {axis: raw8} — the firmware-side
    mirror (used by the FakeTeensy responder + the round-trip test). Axes absent
    from the dict are zero-filled and their received bit stays clear."""
    n_axes = _NUM_VERSION_AXES
    mask = 0
    raw = bytearray(n_axes * _VERSION_BYTES_PER_AXIS)
    for axis, payload in per_axis_raw.items():
        if not (0 <= int(axis) < n_axes):
            raise ValueError(f"axis {axis} out of range [0,{n_axes})")
        b = bytes(payload)
        if len(b) != _VERSION_BYTES_PER_AXIS:
            raise ValueError(f"axis {axis} version payload must be 8 bytes, got {len(b)}")
        off = int(axis) * _VERSION_BYTES_PER_AXIS
        raw[off:off + _VERSION_BYTES_PER_AXIS] = b
        mask |= (1 << int(axis))
    return ResultAxisVersions(received_mask=mask, raw=tuple(raw)).pack()


def decode_axis_versions_result(blob: bytes) -> dict:
    """Decode a GET_AXIS_VERSIONS result blob → {axis: raw8} for every axis whose
    received bit is set. The caller decodes each 8-byte payload via
    jugglebot.can.odrive.decode_get_version (keeping ODrive semantics in one place)."""
    r = ResultAxisVersions.unpack(blob)
    raw = bytes(r.raw)
    out = {}
    n_axes = len(raw) // _VERSION_BYTES_PER_AXIS
    for axis in range(n_axes):
        if r.received_mask & (1 << axis):
            off = axis * _VERSION_BYTES_PER_AXIS
            out[axis] = raw[off:off + _VERSION_BYTES_PER_AXIS]
    return out


#: First Ball Butler CAN node id. The GET_BB_AXIS_VERSIONS mask is BB-RELATIVE
#: (bit i ⇒ the i-th axis of that blob), mirroring ResultAxisVersions bit-for-bit
#: so one decoder shape serves both; this is the base that turns it back into an
#: absolute axis id. Kept as a module constant rather than read from
#: protocol_config so teensy_link stays free of the ROS package's imports.
BB_FIRST_NODE = 7


def decode_bb_axis_versions_result(blob: bytes) -> dict:
    """Decode a GET_BB_AXIS_VERSIONS result blob → {absolute_axis: raw8} for
    every Ball Butler axis whose received bit is set.

    The Ball Butler twin of :func:`decode_axis_versions_result`, and the same
    contract: the caller decodes each 8-byte payload via
    ``jugglebot.can.odrive.decode_get_version`` (ODrive semantics stay in one
    place). The only difference is the mask base — the wire mask counts from
    ``BB_FIRST_NODE``, so bit 0 is axis 7 — which is converted here rather than
    at the call site, so no consumer has to remember the offset.
    """
    r = ResultBbAxisVersions.unpack(blob)
    raw = bytes(r.raw)
    out = {}
    n_axes = len(raw) // _VERSION_BYTES_PER_AXIS
    for i in range(n_axes):
        if r.received_mask & (1 << i):
            off = i * _VERSION_BYTES_PER_AXIS
            out[BB_FIRST_NODE + i] = raw[off:off + _VERSION_BYTES_PER_AXIS]
    return out


# ── Hand ODrive torque-scale readback (FW 22, additive) ──────────────────────
# GET_HAND_TORQUE_SCALE takes NO args and returns ResultHandTorqueScale: the
# bridge-local cache of the hand ODrive's axis0.config.can.input_torque_scale
# (uint32, Pro 0.6.11 endpoint 283) and, unless a read is in flight, triggers
# one fresh RxSdo read. The verdict (value == INPUT_SCALE_HAND_TOR) is the
# caller's; see RpcClient.read_hand_input_torque_scale.

#: ResultHandTorqueScale.state values (rpc.cpp hand_torque_scale_rpc).
HTS_STATE_NEVER = 0
HTS_STATE_IN_FLIGHT = 1
HTS_STATE_CACHED = 2
HTS_STATE_FW_MISMATCH = 3
HTS_STATE_BUS_DOWN = 4
HTS_AGE_NONE = 0xFFFFFFFF


def encode_hand_torque_scale_result(state: int, value: int, reply_seq: int,
                                    age_ms: int = HTS_AGE_NONE) -> bytes:
    """Pack a GET_HAND_TORQUE_SCALE result blob — the firmware-side mirror, for
    the FakeTeensy responder and the round-trip test."""
    return ResultHandTorqueScale(state=int(state), pad=(0, 0, 0), value=int(value),
                                 reply_seq=int(reply_seq), age_ms=int(age_ms)).pack()


def decode_hand_torque_scale_result(blob: bytes) -> ResultHandTorqueScale:
    """Decode a GET_HAND_TORQUE_SCALE result blob (exact-size unpack)."""
    return ResultHandTorqueScale.unpack(blob)


# ── HAND_MOVE_TO (can-bridge FW 26, additive RpcMethod) ──────────────────────
# ACTIVATE's axis-6 TRAP_TRAJ ladder with a caller target: the hand-jam
# recovery's raise and lower. The firmware is the validator (axis 6 only, finite
# target in [0, HAND_MOTOR_MAX_POSITION], 0 < vel <= GENTLE_MOVE_VEL_LIMIT_RPS)
# and answers ERR_BAD_ARGS otherwise; this encoder deliberately does NOT
# pre-validate, so the firmware's refusal stays the one enforcement point and a
# host-side check can never drift from it. The reply is DEFERRED to the move's
# end and carries ResultHandMoveTo. Outcome codes mirror the firmware's
# HandMoveOutcome enum (Teensy_code_canbridge/leg_activate.h, pinned by
# tests/teensy_link/test_rpc_args.py).
HAND_AXIS = 6
HAND_MOVE_ARRIVED = 0      # status OK: at target, settled, handed off to PASSTHROUGH
HAND_MOVE_SUPERSEDED = 1   # status OK: a newer HAND_MOVE_TO retargeted this move
HAND_MOVE_TIMEOUT = 2      # ERR_TIMEOUT: 10 s elapsed, the hand was commanded IDLE
HAND_MOVE_ABORTED = 3      # ERR_BUS_DOWN / ERR_REJECTED / ERR_TIMEOUT(TX): hand IDLE
HAND_MOVE_STALLED = 4      # ERR_REJECTED: the FW 36 stall guard (BUG-56) IDLEd the hand
HAND_MOVE_OUTCOME_NAMES = {
    HAND_MOVE_ARRIVED: "ARRIVED",
    HAND_MOVE_SUPERSEDED: "SUPERSEDED",
    HAND_MOVE_TIMEOUT: "TIMEOUT",
    HAND_MOVE_ABORTED: "ABORTED",
    HAND_MOVE_STALLED: "STALLED",
}


def encode_hand_move_to(target_rev: float, vel_rps: float, axis: int = HAND_AXIS) -> bytes:
    """HAND_MOVE_TO args: axis (must be 6), target (rev), TRAP_TRAJ cruise (rev/s)."""
    return ArgHandMoveTo(axis=int(axis), target_rev=float(target_rev),
                         vel_rps=float(vel_rps)).pack()


def encode_hand_move_to_result(outcome: int, pos_rev: float, vel_rps: float,
                               target_rev: float, elapsed_ms: int) -> bytes:
    """Pack a HAND_MOVE_TO result blob — the firmware-side mirror, for fakes and
    the round-trip test."""
    return ResultHandMoveTo(outcome=int(outcome), pad=(0, 0, 0), pos_rev=float(pos_rev),
                            vel_rps=float(vel_rps), target_rev=float(target_rev),
                            elapsed_ms=int(elapsed_ms)).pack()


def decode_hand_move_to_result(blob: bytes) -> ResultHandMoveTo:
    """Decode a HAND_MOVE_TO result blob (exact-size unpack)."""
    return ResultHandMoveTo.unpack(blob)


# ── WAVE_CMD (can-bridge FW 33, additive RpcMethod) ──────────────────────────
# One recording-intent frame for the Wave camera adapter on the cone-role bus
# (ADR-0014). The 8 arg bytes go out VERBATIM as the 0x7E2 CAN payload, so this
# encoder is byte-identical to jugglebot.can.wave_camera.encode_cmd (pinned by
# tests/ros/test_wave_camera.py). The firmware is the validator (desired > 1 or
# reserved != 0 -> ERR_BAD_ARGS); the encoder does not pre-validate, for the same
# one-enforcement-point reason as HAND_MOVE_TO. IDEMPOTENT: a re-dispatch resends
# the same cmd_seq, which the adapter treats as a keepalive, so WAVE_CMD is
# deliberately NOT in teensy_link.rpc.NON_IDEMPOTENT_METHODS.
WAVE_CMD_FLAG_CLEAR_FAULTS = 0x01


def encode_wave_cmd(desired: int, cmd_seq: int, flags: int = 0,
                    session_id: int = 0) -> bytes:
    """WAVE_CMD args: desired (0/1), cmd_seq (u8), flags (u8), session_id (u32)."""
    return ArgWaveCmd(desired=int(desired), cmd_seq=int(cmd_seq) & 0xFF,
                      flags=int(flags), reserved=0,
                      session_id=int(session_id) & 0xFFFFFFFF).pack()


# ── Platform-Teensy relay ─────────────────────────────────────────────────────
# TILT_READ / STATE_READ carry NO args — they only trigger a Platform-Teensy
# reply on CAN3 (0x7DE / 0x6E0); the reply arrives async as a PLATFORM_FRAME the
# bridge correlates by (can_id, dlc). STATE_WRITE carries the whole RobotState
# (the bridge is the sole writer and read-modify-writes through its cache so a
# homing write preserves levelling and vice versa); the firmware encodes the
# 0x6E0 frame itself (least-privilege — never a Jetson-supplied raw frame).

#: HAND_FAN_SET modes, by the name the hand_fan/set service takes. The numbers are
#: the wire values in Teensy_code_platform/hand_fan.h.
HAND_FAN_MODES = {"auto": 0, "on": 1, "off": 2}

HandFanStatus = namedtuple(
    "HandFanStatus",
    ("mode", "fan_on", "reading_valid", "on_above_c", "off_below_c", "motor_temp_c"))


def encode_hand_fan_set(mode: str, on_above_c: float, off_below_c: float) -> bytes:
    """HAND_FAN_SET: set the Platform Teensy's Hand fan mode and AUTO thresholds.
    The firmware validates and encodes the CAN frame; ``KeyError`` on an unknown mode."""
    return ArgHandFanSet(
        mode=HAND_FAN_MODES[mode],
        on_above_c=float(on_above_c),
        off_below_c=float(off_below_c),
    ).pack()


def decode_hand_fan_status(data: bytes) -> HandFanStatus:
    """Decode a HAND_FAN_STATUS frame (layout: Teensy_code_platform/hand_fan.h).
    ``ValueError`` on a wrong length or a mode this host does not know."""
    if len(data) != 8:
        raise ValueError(f"HAND_FAN_STATUS is 8 bytes, got {len(data)}")
    mode_id, flags, on_centi, off_centi, motor_centi = struct.unpack("<BBhhh", data)
    for name, value in HAND_FAN_MODES.items():
        if value == mode_id:
            return HandFanStatus(name, bool(flags & 0x01), bool(flags & 0x02),
                                 on_centi / 100.0, off_centi / 100.0, motor_centi / 100.0)
    raise ValueError(f"unknown Hand fan mode {mode_id}")


def encode_state_write(is_homed: bool, levelling_complete: bool,
                       pose_offset_tiltX: float = 0.0,
                       pose_offset_tiltY: float = 0.0) -> bytes:
    """STATE_WRITE: write the Platform-Teensy RobotState (is_homed / levelling /
    pose offset). The firmware re-encodes the 0x6E0 RobotState CAN frame.

    Note the asymmetry with :func:`decode_platform_fw_version` below: the write
    path carries NO version. Bytes 5-6 of the 0x6E0 frame are the Platform
    Teensy's own identity and are meaningful only Teensy→host; the can-bridge's
    ``state_write`` zero-fills them and the Teensy's ``decodeStateCANMessage``
    never reads them."""
    return ArgRobotState(
        is_homed=1 if is_homed else 0,
        levelling_complete=1 if levelling_complete else 0,
        pose_offset_tiltX=float(pose_offset_tiltX),
        pose_offset_tiltY=float(pose_offset_tiltY),
    ).pack()


# ── Platform-Teensy firmware identity (0x6E0 reply, bytes 5-6) ────────────────
# The Platform Teensy carries `FW_VERSION` in Teensy_code_platform/Teensy_code_platform.ino and
# reports it in the RobotState reply it already sends. THE HOST'S EXPECTED VALUE
# IS DELIBERATELY A SECOND, INDEPENDENTLY-AUTHORED CONSTANT rather than a shared
# generated one: the skew being detected is *board vs tree*, and a single codegen'd
# value would move in the source tree without the board ever being flashed — i.e.
# it would agree with itself in exactly the situation the check exists to catch.
# The two are pinned together by tests/firmware/test_platform_fw_version_xref.py.

#: What a pre-2026-07-27 (un-versioned) Platform Teensy reports. NOT a release
#: number — every firmware built before the identity block existed zero-filled
#: bytes 5-7 of the reply unconditionally, so this value arrives on the wire from
#: a real board rather than standing for its silence.
PLATFORM_FW_VERSION_UNVERSIONED = 0

#: The Platform Teensy firmware version this host tree expects.
#: Keep in lockstep with `FW_VERSION` in Teensy_code_platform/Teensy_code_platform.ino — that file
#: carries the bump history explaining what each version means.
#: 2 (2026-07-28) = the post-release deceleration feedforward, contract C-HAND-2
#: (ros_ws/docs/hand_decel_feedforward.md). A board still on 1 is not unsafe — it
#: simply coasts past the stroke end as it did before — but it invalidates every
#: § CHECK HAND-7 bench row, which is why the check warns loudly.
#: 3 (2026-08-18) = the hand END-STOP correction, Geometry::HAND_MOTOR_HARD_STOP_REVS
#: 11.1 -> 10.8 rev (operator-measured metal contact). The commanded profiles are
#: unchanged — SMOOTH_MOVE_POS_CEIL_REV holds at 10.60 rev because the margin moved
#: 0.5 -> 0.2 with the base — but smoothMoveMaxDuration() moves 0.80054 -> 0.78964 s,
#: so a board on 2 still emits preludes up to 0.8005 s and bench row H4.10 scores it
#: as unflashed.
#: 4 (2026-09-08) = FW 18 bundle hand-clip re-measurement, a host-side ripple of the
#: can-bridge's FW 18 (see ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h).
#: Geometry::HAND_MOTOR_HARD_STOP_REVS 10.8 -> 10.701 rev, this time with NO
#: compensating margin widening, so SMOOTH_MOVE_POS_CEIL_REV moves too: 10.60 ->
#: 10.501 rev, and smoothMoveMaxDuration() 0.78964 -> 0.78602 s. A board on 3 emits
#: preludes past the new ceiling.
#: 5 (2026-09-09) = FIRMWARE UPDATE OVER CAN: the board's USB port is damaged, so
#: every image after this one has to arrive over the 0x6F0/0x6F1 seam (see the
#: PLATFORM_FW_* encoders below) instead of a USB reflash. No behavioural change
#: to the flight code — a board on 4 flies identically — it simply has no
#: 0x6F0 listener yet, so it cannot be handed its own successor and the one
#: flash to 5 must happen over USB.
#: 6 (2026-09-09) = the first image built on the Jetson (`pio run -e teensy40
#: -t upload`) and flashed over CAN; no code change beyond the number, which is
#: the receipt: the STATE_READ version going 5 -> 6 is the only visible proof the
#: copy landed now that the boot banner cannot be read.
#: 7 (2026-09-11) = skill-stack R1: the stroke engine (Trajectory.h), the 0x6D0
#: decode and the 0x0C9 hand-encoder cache are deleted. The Platform never
#: transmits to node 6 (the hand ODrive) again — the bridge's 500 Hz interp is
#: the one hand master. Inclinometer, time-sync slave and 0x6E0 cold-start
#: state are unchanged; a board on 6 still answers STATE_READ/TILT_READ
#: identically, so this skew is advisory only, not a dark link.
#: 8 (2026-11-07) = Hand cooling fan, driven from the Hand ODrive's temperature
#: broadcast. Receive-only on CAN; every host-visible path is unchanged, so a
#: board on 7 is still fully usable and only lacks the fan control.
#: 9 (2026-11-07) = Hand fan runtime control and status frame, over can-bridge FW 41.
#: 10 (2026-11-10, BUG-7) = levelling offset held as raw int16 wire counts and
#: echoed exactly. A board on 9 still works: its float round trip can drop one
#: 0.1 mrad count, and it needs no knowledge of the scale.
#: 11 (2026-11-19, IDEA-20 P2a) = robustness ahead of the Platform IMU: the tilt
#: request is served from loop() instead of the CAN callback, a tilt the board
#: cannot read is answered with an explicit invalid reply (two quiet NaNs with a
#: reason, protocol_config.yaml platform_tilt) instead of (pi, pi), setup() no
#: longer waits for ever for the inclinometer, and loop() dispatches up to 32 CAN
#: frames per pass. A board on 10 still works: this host rejects its (pi, pi) and
#: the new invalid reply alike, through the |tilt| bound.
#: 12 (2026-11-20) = Platform IMU I2C robustness: a bus recovery before every
#: re-probe, and a failed FIFO transfer while RUNNING is recovered and retried
#: (BACKOFF only on the third in a row) instead of a 1 s BACKOFF hole. IMU-only:
#: a board on 11 still works, its captures just carry more DISCONTINUITY gaps.
#: 13 (2026-11-21) = Platform IMU upload and rate: a READ contiguous with the active
#: block extends it (READ_EXTENDED), DATA frames on a fixed schedule (due += gap, at most
#: 2 frames of catch-up), and IMU_CMD SET_ODR selects a 1 or 2 kHz capture. IMU-only: a
#: board on 12 still works, it answers a chained READ by replacing the block (OK) instead.
#: 14 (2026-11-23) = Platform IMU verification and transmit counters: a chunk-CRC table
#: (one CRC-32 per 512 words, READ at 0xFF40) so a span upload is verified, and a diag
#: region (READ at 0xFA40: IMU_DATA placed and sent, mailbox losses, CAN error counter
#: rises). IMU-only, no new op or frame: a board on 13 still works, its span uploads
#: are just reported "crc not checked" as before.
#: 15 (2026-11-23) = BUG-132: the Platform builds against the can-bridge's patched FlexCAN_T4
#: (its RX ring leaked counts and became a delay line, so the wall clock ran early and every
#: command was late), stamps the 0x7DD sync at reception, and exports sync_rx_delay_10us,
#: rx_ring_depth_max and rx_ring_leak_max in reserved capture-header and diag bytes. A board
#: on 14 still works; its captures are flagged clock_suspect.
PLATFORM_FW_VERSION_EXPECTED = 15


def decode_platform_fw_version(data: bytes) -> int:
    """Read the Platform Teensy's ``FW_VERSION`` out of a 0x6E0 RobotState reply.

    Bytes 5-6, uint16 little-endian, exactly as ``Teensy_code_platform.ino``
    ``createStateCANMessage`` packs it.

    A frame too short to carry the field decodes to
    :data:`PLATFORM_FW_VERSION_UNVERSIONED` rather than raising. That default is
    the LOUD direction, not the convenient one: an unversioned answer is reported
    as a skew, whereas raising would take down the caller's read (and with it the
    ``is_homed`` the same frame carries), and returning the expected version would
    manufacture false reassurance from a malformed frame. A real board cannot
    produce a short frame here — the dlc is 8 in every firmware ever flashed — so
    this branch is defence, not a supported path.
    """
    if len(data) < 7:
        return PLATFORM_FW_VERSION_UNVERSIONED
    return int.from_bytes(data[5:7], "little")


# ── Platform firmware-over-CAN (2026-09-09) ───────────────────────────────────
# The Platform Teensy's USB port is damaged, so every image after FW 5 arrives
# over CAN through the relay seam: PLATFORM_FW_BEGIN/DATA/VERIFY/COMMIT ride
# 0x6F0 (host -> board), and the board answers every op on 0x6F1 (dlc 8), which
# the bridge forwards verbatim as a PLATFORM_FRAME — the SAME (can_id, dlc)
# correlation TILT_READ/STATE_READ already use (see PlatformFrameWaiter in
# teensy_link/rpc.py). Wire contract (little-endian throughout) is the single
# document in Teensy_code_platform.ino's "FIRMWARE UPDATE OVER CAN" header
# comment; this module mirrors it, never re-derives it.

def encode_platform_fw_begin(image_len: int) -> bytes:
    """PLATFORM_FW_BEGIN: declare the image length (bytes) about to be staged."""
    return ArgPlatformFwBegin(image_len=int(image_len)).pack()


def encode_platform_fw_data(seq: int, payload: bytes) -> bytes:
    """PLATFORM_FW_DATA: one image chunk. ``seq`` counts DATA frames from 0 and
    wraps mod 65536 (the receiver tracks the absolute byte offset separately, so
    the wrap is invisible to the staged image). ``payload`` is 1..5 bytes —
    refused HOST-SIDE outside that range (ValueError) so a malformed chunk never
    reaches the wire; the firmware would ERR_BAD_ARGS the same call, but this is
    the cheaper place to catch it. Short payloads are zero-padded to the fixed
    5-byte wire slot; ``n`` (not the padding) tells the firmware how many of
    those bytes are real."""
    n = len(payload)
    if not (1 <= n <= 5):
        raise ValueError(f"platform fw data payload must be 1..5 bytes, got {n}")
    padded = bytes(payload) + bytes(5 - n)
    return ArgPlatformFwData(seq=int(seq) & 0xFFFF, n=n, payload=tuple(padded)).pack()


def encode_platform_fw_verify(crc32: int) -> bytes:
    """PLATFORM_FW_VERIFY: CRC-32 (zlib/``binascii.crc32`` flavour) over the
    whole staged image, computed host-side over the same bytes it sent."""
    return ArgPlatformFwVerify(crc32=int(crc32) & 0xFFFFFFFF).pack()


def encode_platform_fw_commit() -> bytes:
    """PLATFORM_FW_COMMIT: copy the verified staged image over program flash and
    reboot. Payloadless — matches the BB_RELOAD/RESET/CALIBRATE_LOC NOP shape."""
    return b""


#: Status codes, byte 1 of the 0x6F1 reply — mirrors
#: Teensy_code_platform.ino FwUpdate::ST_* VERBATIM (never renumber, only
#: append) and Teensy_code_canbridge/rpc.cpp's RpcStatus is a SEPARATE code
#: space: these travel inside the RPC result blob, once the RPC itself has
#: already returned OK.
PLATFORM_FW_STATUS_OK = 0
PLATFORM_FW_STATUS_BUSY = 1            # trajectory engine not idle (BEGIN, COMMIT)
PLATFORM_FW_STATUS_BAD_STATE = 2       # no session open, wrong phase, or malformed dlc
PLATFORM_FW_STATUS_BAD_SEQ = 3         # out-of-order DATA; seq field = the expected seq
PLATFORM_FW_STATUS_TOO_BIG = 4         # image_len > staging capacity, or DATA past image_len
PLATFORM_FW_STATUS_BAD_CRC = 5
PLATFORM_FW_STATUS_BAD_IDENTITY = 6    # staged image is not a jugglebot-platform build
PLATFORM_FW_STATUS_FLASH_ERR = 7       # staging write failed its read-back
# Appended 2026-09-28 for the Ball Butler receiver (the Platform never sends them):
PLATFORM_FW_STATUS_PARKING = 8         # BEGIN: BB is parking (pitch >= stow, axes IDLE) — re-send BEGIN
PLATFORM_FW_STATUS_PARK_FAILED = 9     # BEGIN: BB could not park within its timeout; it reboots

PLATFORM_FW_STATUS_NAMES = {
    PLATFORM_FW_STATUS_OK: "OK",
    PLATFORM_FW_STATUS_BUSY: "BUSY",
    PLATFORM_FW_STATUS_BAD_STATE: "BAD_STATE",
    PLATFORM_FW_STATUS_BAD_SEQ: "BAD_SEQ",
    PLATFORM_FW_STATUS_TOO_BIG: "TOO_BIG",
    PLATFORM_FW_STATUS_BAD_CRC: "BAD_CRC",
    PLATFORM_FW_STATUS_BAD_IDENTITY: "BAD_IDENTITY",
    PLATFORM_FW_STATUS_FLASH_ERR: "FLASH_ERR",
    PLATFORM_FW_STATUS_PARKING: "PARKING",
    PLATFORM_FW_STATUS_PARK_FAILED: "PARK_FAILED",
}


#: BB_FW_INFO (opcode 0x05, Ball Butler only): the reply's ``detail`` field is
#: the running image's FW_VERSION — the receipt that a COMMIT landed, since BB
#: has no other channel that carries it.
FW_OP_INFO = 0x05

#: The Ball Butler firmware version this host tree expects
#: (``ball_butler_main/FwUpdate.h`` FW_VERSION, in the BallButler repo).
#: 1 (2026-09-28) = the first image carrying the firmware-over-CAN receiver;
#: it goes in over USB, and every later image can arrive over CAN.
#: 2 (2026-09-28) = no code change: the first image flashed OVER CAN; the
#: version bump is the receipt (INFO 1 -> 2).
#: 3 (2026-09-28) = no code change: the receipt for the faster transfer (host
#: sector pause 0.5 -> 0.12 s; INFO 2 -> 3).
#: 4 (2026-09-28) = no code change: receipt for the pipelined CAN transfer
#: (can-bridge FW 22 RPC queue 8, host DATA depth 4).
#: 5 (2026-09-30) = the Layer C fire-time yaw settle confirm: settled = error
#: inside 1.0 deg for the last 15 samples (100 ms at 150 Hz) AND |rate| <=
#: 12 deg/s (was an instantaneous 3 deg/s, which a settled yaw's encoder dither
#: can cross — 4 of 5 THROW_ABORTED_NOT_SETTLED refusals at R5 2026-09-30 sat
#: on a flat < 0.4 deg plateau).
#: No wire change (THROW_ABORTED_NOT_SETTLED detail1 is still yaw error in
#: centidegrees). Nothing on the runtime path compares this value; it is read
#: only by tests/firmware/test_bb_fw_update_xref.py (tree vs tree) — the
#: flash receipt is the fw-update tool's ``FW version: 4 -> 5`` line.
#: 6 (2026-10-09) = the YAW_ESTIMATE frame (CAN1 0x7D8): one frame per fresh
#: 150 Hz yaw sample (f32 yaw_deg, i16 vel at 0.1 deg/s, u16 sample age at TX),
#: relayed by can-bridge FW 28 into /bb/axis_estimates name bb_yaw. The 0x7D1
#: heartbeat is unchanged.
#: 7 (2026-10-10) = BB's own CAN input scales: set_input_pos vel_ff/tor_ff
#: use InputScale::bb_hand_* (100/100, the S1's saved config) for the hand and
#: bb_pitch_* for pitch. FW 6 borrowed Jugglebot's hand_tor (1000) for BB's
#: hand drive (input_torque_scale 100): a 10x torque feedforward. No wire
#: change on the BB<->bridge link.
#: 8 (2026-10-10) = the hand input-scale guard: at every hand arm BB SDO-READs
#: node 8's axis0.config.can.input_torque_scale / input_vel_scale (S1 0.6.11-1
#: ids 273 / 272, EndpointId::odrive_s1_0_6_11) and zeroes that node's
#: set_input_pos vel_ff/tor_ff while a reply mismatches bb_hand_tor/bb_hand_vel
#: (USB-serial warning only; no wire change on the BB<->bridge link).
#: 9 (2026-10-13) = throw CANCEL: CANCEL_CMD (CAN1 0x7D9, payloadless) aborts a
#: queued/armed throw whose first wind-up frame has not been sent (ball
#: retained, back to IDLE; the throw's terminal CMD_RESULT is
#: THROW_ABORTED_BY_HOST) and answers CMD_RESULT command_type CANCEL (OK /
#: CANCEL_TOO_LATE / CANCEL_NOTHING_PENDING). Additive: an FW 8 board ignores
#: the id (no CMD_RESULT), so the host's cancel times out instead of answering.
#: 10 (2026-11-26, BUG-133) = builds against the can-bridge's patched FlexCAN_T4
#: (RX pop with the CAN interrupt masked) and sends an unsolicited CMD_RESULT
#: command_type STATUS every 500 ms (RX ring depth min/max, leak, FIFO overruns,
#: uptime; jugglebot.can.ball_butler_status). Additive: a host older than this
#: drops the unknown command_type; this host reports the fields 'absent' on FW 9.
BB_FW_VERSION_EXPECTED = 10


def decode_platform_fw_reply(data: bytes):
    """Decode a FW_UPDATE_REPLY (0x6F1, dlc 8) frame:
    ``[opcode][status][seq u16 LE][detail u32 LE]``. Returns
    ``(opcode, status, seq, detail)`` as raw ints — the caller maps ``status``
    via :data:`PLATFORM_FW_STATUS_NAMES`. ``seq`` is the last accepted DATA seq
    on OK, or the EXPECTED seq on BAD_SEQ; ``detail`` is the staged byte count
    (BEGIN/DATA), the computed CRC (VERIFY), or 0."""
    if len(data) < 8:
        raise ValueError(f"platform fw reply frame too short ({len(data)} bytes, need 8)")
    opcode, status, seq, detail = struct.unpack('<BBHI', bytes(data[:8]))
    return opcode, status, seq, detail


def platform_fw_rewind_frame(current_frame_idx: int, expected_seq: int) -> int:
    """On a BAD_SEQ reply, return the absolute DATA frame index to resume
    sending from. ``current_frame_idx`` is the host's own unwrapped frame
    counter (never wraps — only the wire ``seq`` does, mod 65536); the board's
    ``expected_seq`` is mod-65536, so recovering the absolute index means
    finding the frame at or before ``current_frame_idx`` whose wire seq matches.
    A NAK only ever looks back one or two windows (16-32 frames, per the
    ACK-every-16th cadence), so the true rewind distance is always tiny —
    assuming it is under 32768 frames (half the wrap period) resolves the
    ambiguity correctly with enormous margin, including across a seq wrap."""
    delta = (int(current_frame_idx) - int(expected_seq)) & 0xFFFF
    return int(current_frame_idx) - delta


PLATFORM_FW_ACK_CADENCE = 16
"""The Platform receiver ACKs a DATA frame only when ``seq % 16 == 15`` (and on
the frame that completes the image); every other accepted frame is silent."""


def platform_fw_window_end(window_start_frame: int, total_frames: int) -> int:
    """The exclusive end of the DATA window that starts at ``window_start_frame``
    (absolute, unwrapped): the next ACK point, i.e. the smallest multiple of 16
    above the start, capped at the image's last frame — so every window ends on a
    frame the board will answer.

    2026-09-09, first flash attempt: after a genuine BAD_SEQ rewind (a sector
    flush overran the board's RX queue) the host resumed with full 16-frame
    windows from the arbitrary seq the board named, so the window's last frame
    was no longer ``seq % 16 == 15``, the one ACK inside the window was thrown
    away, the host waited a full second for an ACK the board would never send,
    re-sent, took the retry's NAK as the rewind, and repeated that once per
    window until a retry's NAK was lost as well. A partial first window up to
    the next ACK point is the whole fix; 65536 is a multiple of 16, so the
    cadence is continuous across the seq wrap."""
    start = int(window_start_frame)
    aligned_end = (start // PLATFORM_FW_ACK_CADENCE + 1) * PLATFORM_FW_ACK_CADENCE
    return min(int(total_frames), aligned_end)


# ── Can-bridge firmware identity (BRIDGE_IDENTITY 0x8E, fw_version) ───────────
# The can-bridge Teensy has carried `FW_VERSION` in canbridge_config.h since the
# beginning, but it reached only the USB serial boot banner — so from a Jetson
# session there was no way to tell WHICH firmware answered, and every bench
# result was implicitly attributed to whatever the tree happened to say. The
# 0x8E uplink puts it on the wire; this is the host's side of the comparison.
#
# SAME "two independently-authored constants" reasoning as
# PLATFORM_FW_VERSION_EXPECTED above, and for the same reason: the skew being
# detected is BOARD vs TREE. A value shared with the firmware via codegen would
# move in the source tree without the board ever being flashed — i.e. it would
# agree with itself in exactly the situation the check exists to catch. The two
# are pinned together by tests/firmware/test_bridge_fw_version_xref.py.
#
# There is deliberately NO `UNVERSIONED` sentinel here, unlike the Platform
# Teensy: a bridge too old to know about 0x8E does not send a zero, it sends
# NOTHING, and absence is already the honest signal (rendered as
# 'unknown (never seen)'). Reserving a numeric sentinel would invent a wire
# value no firmware can produce.

#: The can-bridge Teensy firmware version this host tree expects.
#: Keep in lockstep with `FW_VERSION` in
#: ros_ws/src/jugglebot/Teensy_code_canbridge/canbridge_config.h — that line
#: carries the bump history explaining what each version means.
#: 9 (2026-08-02) = the ERR_TIMEOUT-attribution instrumentation: the additive
#: BridgeTxDiag (0x8D) and BridgeIdentity (0x8E) uplinks. A board still on 8 is
#: not unsafe — it simply sends neither frame, so both rows read never-seen —
#: but every conclusion drawn from tx_deferred / hand-stage attribution needs a
#: board that actually has the counters, which is why the check is loud.
#: 10 (2026-08-09) = the ERR_TIMEOUT FIX: 16 TX mailboxes on the Jugglebot bus
#: (setMaxMB 16→24) + the console-only [handphase] diagnostic. This bump is
#: WIRE-INVISIBLE — no MsgType, no payload, PROTOCOL_VERSION still 5 — so a board
#: still on 9 decodes identically and stays perfectly usable; what it does NOT
#: have is the fix, so it keeps failing ~37 % of hand dispatches under the 500 Hz
#: leg stream. That is exactly why the skew must be loud: the symptom of running
#: FW 9 here is a hand that intermittently does not stroke, not a dark link.
#: 11 (2026-08-11) = the bridge-temporal-trustworthiness P1 instrumentation: the
#: additive ClockDiag (0x8F) uplink — per-anchor clock-discipline sample plus the
#: 500 Hz interp occupancy census. Additive, so a board on 10 decodes every other
#: frame identically and stays fully usable; it simply sends no 0x8F, and
#: /clock_diag records EMPTY rather than erroring.
#: EXPECTED IS BUMPED WHILE THE BOARD IS STILL ON 10, ON PURPOSE. FW 11 is
#: committed unflashed until after the S1 aged-bridge experiment (a flash is a
#: reboot, and the aged state IS the experiment), so a loud
#: `10 (SKEW — expected v11)` row on /link_status for the whole pre-flash window
#: is the CORRECT report: the tree has FW 11, the board does not. Reporting
#: agreement in that window would be exactly the failure mode the
#: 0x8E frame was added to prevent — inferring a flash instead of confirming it.
#: 12 (2026-08-12) = the CacheDiag (0x91) encoder-cache freshness census: the
#: confirmation instrument for the one question the S1 aged-bridge experiment
#: left open (is the encoder cache the lead clamp measures against going STALE
#: with uptime, or does the leg genuinely trail?). Additive again, so an FW 11
#: board decodes every other frame identically and stays fully usable; it simply
#: sends no 0x91, and /cache_diag records EMPTY rather than erroring. The same
#: bumped-while-the-board-is-behind situation as 11 above applies until the
#: operator flashes: /link_status will read `11 (SKEW — expected v12)`, which is
#: the CORRECT report — the tree has FW 12, the board does not — and it is
#: advisory everywhere, never enforced.
#: 13 (2026-08-14) = the RingDiag (0x92) CAN RX-ring true-occupancy census: the
#: conviction instrument for the FlexCAN_T4 `_available` leak, which is the
#: surviving candidate mechanism after S2 killed the cache-AGE hypothesis. The
#: library's ``events()`` pops the RX ring before its ``NVIC_DISABLE_IRQ`` guard,
#: so the ISR's ``_available++`` races the task-side ``_available--``
#: one-directionally, the count under-reports, and the bridge's drain loop leaves
#: a residue that makes every delivery N frames old. ``getRXQueueCount()`` returns
#: that same corrupted count, so every counter the bridge already had is blind to
#: it — hence a new frame rather than a new field. Additive again, so an FW 12
#: board decodes every other frame identically and stays fully usable; it simply
#: sends no 0x92, and ``/ring_diag`` records EMPTY rather than erroring. The same
#: bumped-while-the-board-is-behind situation as 11 and 12 above applies until the
#: operator flashes: ``/link_status`` will read `12 (SKEW — expected v13)`, which
#: is the CORRECT report — the tree has FW 13, the board does not — and it is
#: advisory everywhere, never enforced.
#: 14 (2026-08-14) = THE FIX for that leak, now convicted on hardware rather than
#: suspected: FW 13's ``/ring_diag`` on a 4.03 h board read ``leak_jb`` = 247–248
#: (``true_depth`` 247–248 against ``avail_reported`` 0, hwm 249 ≈ 97 % of one
#: 256-slot lap) on the 500 Hz-loaded jugglebot bus, against 1 on bb and 0 on
#: cone — the arrival × pop ordering the mechanism predicts — with end-to-end leg
#: lag 19.9 ms fresh vs 252.2 ms at 3.80 h. Two vendored-library patches in
#: ``lib/FlexCAN_T4/FlexCAN_T4.tpp``'s ``events()``: the RX pop now runs inside the
#: bus's ``NVIC_DISABLE_IRQ`` mask (with ``dsb; isb``), so the ISR's
#: ``_available++`` can no longer be swallowed; and the dormant ``mb == -1``
#: TX-deferral refill loop gets its missing ``break`` (unreachable at
#: ``tx_deferred == 0``, so it cannot change live behaviour).
#: WIRE-INVISIBLE, like 9→10 — no MsgType, no payload, PROTOCOL_VERSION still 5 —
#: so a board on 13 decodes identically and keeps sending 0x92; what it does NOT
#: have is the fix, so its RX ring keeps ratcheting and its leg lag keeps growing
#: with uptime. RingDiag is retained UNCHANGED on purpose: it is the fix's own
#: proof, and post-fix acceptance is ``leak`` ≡ 0 on all three buses at any
#: uptime. Same bumped-while-the-board-is-behind situation until the operator
#: flashes: ``/link_status`` will read `13 (SKEW — expected v14)`, which is the
#: CORRECT report, and it is advisory everywhere, never enforced.
#: 15 (2026-08-18) = the hand END-STOP correction, and NOTHING ELSE:
#: ``hand_motor_hard_stop_revs`` 11.1 → 10.8 rev (the operator-measured metal
#: contact), which the bridge consumes as ``HAND_MOTOR_MAX_POSITION`` in
#: ``clip_position``, so an FW 14 board passes commanded setpoints up to 0.3 rev
#: (9.5 mm) PAST metal and an FW 15 board does not.  WIRE-INVISIBLE again —
#: no MsgType, no payload, PROTOCOL_VERSION still 5.  **FLASHED ~2026-08-20**:
#: the board has self-reported ``bridge_fw_version`` 15 on BRIDGE_IDENTITY ever
#: since, which is what makes 16 below a bump rather than a fold.
#: 16 (2026-08-24) = the hand ball-sensor POLLER CADENCE fix (consume-and-send in
#: one tick + an absolute schedule with a half-tick early-fire band, so the
#: poller finally reaches its configured 50 Hz instead of 20/30 ms bimodal) and
#: TRI-STATE TX ACCOUNTING (``TxResult{FAILED, MAILBOX, DEFERRED}`` — FlexCAN_T4's
#: ``write()`` returns −1 for QUEUED-and-will-transmit, which every caller had
#: been reading as failure: the mechanism behind the 2026-08-09 lying-ack).
#: WIRE-INVISIBLE once more, so an FW 15 board decodes identically; what it does
#: NOT have is a poller at cadence or a truthful TX verdict.
#: THIS ONE WAS BRIEFLY FOLDED INTO 15 (commit 2995855) ON A FALSE PREMISE —
#: that 15 was still unflashed.  It was not; the end-stop image went aboard
#: ~2026-08-20 and the board has been reporting 15 since, so a fold would have
#: made ``bridge_fw_version`` unable to tell the two images apart, which is the
#: single job this constant has.  Owner's re-decision 2026-08-24: bump to 16.
#: Same bumped-while-the-board-is-behind situation as 11–14, and here it is the
#: WHOLE POINT: until the operator flashes, ``/link_status`` reads
#: `15 (SKEW — expected v16)`, which is the CORRECT report — the tree has FW 16,
#: the bench has FW 15 — and it is advisory everywhere, never enforced (a
#: BRIDGE_FW_CHECK log line and a ``link_status`` row; no gate, no refusal —
#: pinned by ``tests/firmware/test_bridge_fw_version_xref.py``).
#: 17 (2026-09-02) = the unified-7dof HAND LANE (plan Phase 3) — and the first
#: INCOMPATIBLE wire bump since UDP protocol 4→5: FW 17 decodes the v6 Setpoint
#: (208 B, seven lanes + the exact-v1 array; PROTOCOL_VERSION 5→6), so against
#: an FW ≤ 16 board this host tree is in TOTAL LINK DARKNESS in both directions
#: until the lockstep flash sitting — loud and fail-closed by design
#: (decode_frame hard-rejects on version; there is no silent-struct-mismatch
#: failure mode). Content: the 500 Hz interp's 7th (hand) lane behind
#: HAS_HAND && hand_source == STREAMED, the owner-signed hand guard constants
#: (MAX_DEVIATION_HAND_REV 2.5 observe-first / MAX_LEAD_HAND_REV 2.0
#: freshness-aware + the lead-duty counter / HAND_VELFF_LIMIT_RPS 300 / hand
#: overspeed 345), the additive HAND_SOURCE_SET RPC + ERR_HAND_SOURCE status,
#: and the HeartbeatT2J HAND_SOURCE_STREAMED flag bit. Until the flash the live
#: board reporting ≤ 16 raises the BRIDGE_FW_CHECK skew advisory on every
#: launch — advisory only, never enforced, and CORRECT (the tree has FW 17, the
#: board does not); unlike the wire-invisible bumps 9→16 the skew here is ALSO
#: a dark link, so a v6 host against an old board shows no telemetry at all —
#: roll back with the pre-v6 host checkout, or flash FW 17, never half.
#:
#: 18 (2026-09-06) = the FW 18 bundle: the hand setpoint clip stands off the
#: metal (HAND_MOTOR_MAX_POSITION = hand_motor_hard_stop_revs 10.701 −
#: hand_clip_margin_rev 0.2 = 10.501 rev, where FW 17 clipped AT a stop that
#: itself read 0.099 rev high); homing restores axis 6 to POSITION/PASSTHROUGH
#: on the shipped vel/curr limits and every mode-commanding site now records
#: controller_mode/input_mode, which read 0 forever before; the cumulative hand
#: lead / dev_over counters count only ticks that actually transmitted; and
#: `hand7 reset` zeroes them without a Teensy reboot. **NO WIRE CHANGE —
#: PROTOCOL_VERSION STAYS 6**, so unlike 16→17 this skew is NOT a dark link: an
#: FW 17 board and this host tree still talk in both directions, and the only
#: symptom before the flash is the BRIDGE_FW_CHECK advisory. That makes a
#: healthy link no evidence at all that FW 18 is aboard — read
#: link_status/bridge_fw_version or the boot banner.
#: 19 (2026-09-09) = the Platform firmware-over-CAN RELAY: four ADDITIVE
#: RpcMethods (PLATFORM_FW_BEGIN/DATA/VERIFY/COMMIT) that the bridge turns into
#: 0x6F0 frames (byte 0 = opcode) and answers via the existing PLATFORM_FRAME
#: uplink of the board's 0x6F1 reply — see the PLATFORM_FW_* encoders and
#: decode_platform_fw_reply above. NO WIRE CHANGE of any kind — no MsgType, no
#: payload move, PROTOCOL_VERSION stays 6 — so an FW 18 board and an FW 19
#: board are wire-identical and a host that predates these ids is NOT dark
#: against either; what an FW 18 board does NOT have is the four methods, so
#: it answers them with ERR_UNKNOWN_METHOD. Same as every wire-invisible bump
#: before it: a healthy link is not evidence this build is aboard.
#: 20 (2026-09-09) = the BALL BUTLER Get_Version sweep on CAN1, restoring the
#: half of can_node's BOOT firmware check that commit 5875531 dropped: BB moved
#: to teensy_bridge_node over the now-removed USB-CAN and BB ODrive validation
#: was deferred to a "phase B ... by decoding axes 7+8 on CAN1 and surfacing the
#: result via teensy_bridge_node (a new T2J flag or RPC)". The RX decode landed
#: long ago; this is the version half, arriving as exactly the RPC that message
#: anticipated. ONE ADDITIVE RpcMethod (GET_BB_AXIS_VERSIONS) plus a new
#: ResultBbAxisVersions blob — NO wire change to any existing frame, so
#: PROTOCOL_VERSION stays 6 and an FW 19 board is wire-identical. What an FW 19
#: board lacks is the method, so it answers ERR_UNKNOWN_METHOD and both BB axes
#: read never-seen — the honest report, and the reason this bump is safe to land
#: unflashed. Deliberately NOT a widening of ResultAxisVersions: that blob is a
#: fixed NUM_AXES*8 array, so growing it would be an incompatible change needing
#: a lockstep flash to add two display rows.
#: 21 (2026-09-11) = skill-stack R1: the hand mastery latch (hand_source.cpp)
#: and hand_ops.cpp are deleted, so the hand lane is ACTIVE whenever a HAS_HAND
#: Setpoint frame is latched — no HAND_SOURCE_SET step. The hand deviation
#: guard now boots ARMED (was observe-first). HAND_TRAJ_CMD (0x54),
#: HAND_SOURCE_SET (0x55) and ERR_HAND_SOURCE (0x07) are deleted wire ids and
#: HeartbeatT2J flags bit 6 (HAND_SOURCE_STREAMED) is retired — an INCOMPATIBLE
#: wire change, so PROTOCOL_VERSION bumps 6 -> 7 alongside this and a board on
#: 20 is in TOTAL LINK DARKNESS against this host tree until the lockstep
#: flash, loud and fail-closed by design (decode_frame hard-rejects on
#: version).
#: FW 23 (2026-09-15): the axis-silence watchdog. The fatal CAN_BUS_DOWN
#: predicate reads AxisState::last_rx_us (ANY frame from the node) instead of
#: the 10 Hz heartbeat alone; heartbeat dropouts become diagnostic-only
#: (HeartbeatT2J flags bits 16-22) and the tripping leg/age/count are latched
#: and uplinked. HeartbeatT2J and CacheDiag both GROW, so PROTOCOL_VERSION
#: bumps 8 -> 9 alongside this and a board on 22 is in TOTAL LINK DARKNESS
#: against this host tree until the lockstep flash, loud and fail-closed by
#: design (decode_frame hard-rejects on version).
# 23 -> 24 (2026-09-27): STROKE_MIN/MAX_REV bind to the GENERATED Geometry arrays
# (kinematic calibration mm_to_rev). No wire change; PROTOCOL_VERSION stays 9.
# 24 -> 25 (2026-09-28): the Ball Butler firmware-over-CAN relay ported from
# mvp-trajectory-bringup (its FW 21 + 22): five ADDITIVE RpcMethods
# BB_FW_BEGIN/DATA/VERIFY/COMMIT/INFO (0x5C..0x60) relayed to BB's CAN1 0x7D6,
# replies uplinked as PLATFORM_FRAMEs, and the RPC socket receive queue 1 -> 8.
# No wire change; PROTOCOL_VERSION stays 9. That branch's FW 21/22 images are
# proto 6 and DARK against this tree despite the lower number.
# 25 -> 26 (2026-10-04): one ADDITIVE RpcMethod HAND_MOVE_TO (0x61) for the
# hand-jam recovery, the first RPC whose reply is deferred to the end of the move.
# No wire change to any existing message; PROTOCOL_VERSION stays 9; an FW 25
# board answers 0x61 with ERR_UNKNOWN_METHOD.
# 26 -> 27 (2026-10-04): the hand deviation guard counts an exceed only on an
# encoder anchor <= 30 ms old (HAND_DEV_FRESH_US; the R5 sitting-4 attempt-2
# false MAX_DEVIATION trip on a 99.9 ms-old anchor), and MOTOR_FB_STALE output
# suppression now covers the hand (axis 6) while its lane is active. No wire
# change; PROTOCOL_VERSION stays 9.
# 27 -> 28 (2026-10-09): stamped BB yaw. CAN1 YAW_ESTIMATE (0x7D8, BB FW 6) is
# decoded into a yaw cache and each 100 Hz telemetry tick emits one ADDITIVE
# BB_YAW_ESTIMATE (0x93) just before BB_AXIS_ESTIMATES with the identical
# t_bridge_us; the host pairs them into /bb/axis_estimates name bb_yaw. No wire
# change to any existing message; PROTOCOL_VERSION stays 9; an FW 27 board just
# never sends 0x93 (the topic keeps its two-name shape).
# 28 -> 29 (2026-10-12): BB absolute release. BB_THROW carries
# ArgBbThrow.release_wall_us (absolute, the shared wall clock) instead of the
# relative delay_s the bridge added to its clock ON RECEIPT; the bridge refuses
# a release whose lead at receipt is <= 0 / < 0.7 s / > 30 s by name
# (ERR_RELEASE_PAST / _TOO_SOON / _TOO_FAR) and returns ResultBbThrow.lead_us.
# A WIRE change: PROTOCOL_VERSION 9 -> 10, so an FW 28 board is DARK to this
# host (and vice versa) until the lockstep flash.
# 29 -> 30 (2026-10-13): BB throw cancel. One ADDITIVE RpcMethod BB_CANCEL
# (0x44, payloadless, presence-gated like BB_RESET) sends CANCEL_CMD 0x7D9 on
# CAN1. No wire change to any existing message; PROTOCOL_VERSION stays 10; an
# FW 29 board answers BB_CANCEL with ERR_UNKNOWN_METHOD.
# 30 -> 31 (2026-10-24): frame-age-aware leg lead clamp (plans/active/
# leg-lead-clamp-age-aware.md P1). The leg clamp anchors to a dead-reckoned
# encoder through an encoder-frame gap instead of pinning the command at the
# stale reading + MAX_LEAD_REV (the 2026-10-24 single-leg ~10 Hz staircases);
# two per-leg cumulative counters ride one ADDITIVE 1 Hz uplink LegClampDiag
# (0x94). No wire change to any existing message; PROTOCOL_VERSION stays 10.
# An FW 30 board is wire-compatible and simply never sends 0x94 (the
# /link_status leg_clamp_diag row reads never-seen) — AND it still carries the
# staircase amplifier, which is why the skew must be loud before a Sitting.
# 31 -> 32 (2026-10-25): the lead clamp's dead-reckoned shift is slew-bounded at
# vel_limit x tick (0.024 rev), so a command discontinuity inside a frame gap
# ramps at vel_limit behind the clamp instead of passing unclamped
# (leg-lead-clamp-age-aware.md P2). Behavioural only: no wire change,
# PROTOCOL_VERSION stays 10.
# 32 -> 33 (2026-10-19, renumbered from 31 at the 2026-10-25 merge with main): Wave camera adapter. One ADDITIVE RpcMethod WAVE_CMD
# (0x62, ArgWaveCmd 8 B) sends the args verbatim as WaveCameraCanId::CMD 0x7E2 on
# the cone-role bus (CAN3 peripheral); ERR_BUS_DOWN when no cone-bus partner has
# been heard. No wire change to any existing message; PROTOCOL_VERSION stays 10;
# an FW <= 32 board answers WAVE_CMD with ERR_UNKNOWN_METHOD.
# 33 -> 34 (2026-10-28, BUG-20 + BUG-18): SETPOINT_STALE measures from the arm edge
# when that is newer than the last setpoint, and output stays shut until a
# setpoint lands after the arm; the Diagnostic pad[0] byte becomes homing_epoch
# (bumped per accepted HOME). Same payload size, PROTOCOL_VERSION stays 10.
# 34 -> 35 (2026-11-01, BUG-19): on the first tick of a MOTOR_FB_STALE
# suppression the bridge re-sends each lane's last frame once with vel_ff = 0
# (same input_pos, legs keep torque_ff), so the ODrive holds AT the last command
# instead of input_pos + vel_ff/pos_gain. Behavioural only: no wire change,
# PROTOCOL_VERSION stays 10.
# 35 -> 36 (2026-11-02, BUG-56): the ACTIVATE / HAND_MOVE_TO ladder's hand stall
# guard: |iq| >= 25 A with |vel| <= 0.5 rev/s for 300 ms commands the Hand IDLE
# (the legs of an ACTIVATE carry on). Named as the HAND_MOVE_TO outcome
# HAND_MOVE_STALLED (4) and the Diagnostic flags bit2; both previously-zero
# values, so PROTOCOL_VERSION stays 10.
# 36 -> 37 (2026-11-03, BUG-55): a hand cover that ends with no newer frame while
# the Hand moves up faster than 50 rev/s skips the 20 ms grace and stops at the
# cover end (C1 entry, 4500 rev/s^2, jerk-limited ramp-out), so the stop fits
# the stroke. Behavioural only: no wire change, PROTOCOL_VERSION stays 10.
# 37 -> 38 (2026-11-03, BUG-58): scheduled-lane observability. HeartbeatT2J
# grows 126 -> 158 B with five more cumulative scheduled-lane counters
# (sched_superseded / _stale / _hand_c1_stops / _future_drops / _q_overflow) and
# a per-heartbeat-window frame-age census (rx_age_max_us + rx_age_le25/le50/
# le70/gt70, age = bridge now - the frame's t_start at queue entry). A WIRE
# change: PROTOCOL_VERSION 10 -> 11, so an FW 37 board is DARK to this host
# (and vice versa) until the lockstep flash. No lane behaviour changes.
# 38 -> 39 (2026-11-05, BUG-66): Hand C1 stop grace 6 -> 14 ms. Behavioural
# only: no wire change, PROTOCOL_VERSION stays 11.
# 39 -> 40 (2026-11-06, FEAT-41): the stream socket's receive queue goes from
# the library default of ONE packet to 8, and HeartbeatT2J grows 158 -> 190 B
# with the downlink ledger (dn_rx_setpoints, dn_queue_dropped, dn_seq_gaps,
# dn_crc_errors, sched_frames, sp_seq_drops, sp_no_hand, sp_no_sched). A WIRE
# change: PROTOCOL_VERSION 11 -> 12, so an FW 39 board is DARK to this host (and
# vice versa) until the lockstep flash. No lane behaviour changes.
# 40 -> 41 (2026-11-07): the additive HAND_FAN_SET relay and the HAND_FAN_STATUS
# uplink. No wire change to anything existing, PROTOCOL_VERSION stays 12, and an
# FW 40 board only answers HAND_FAN_SET with ERR_UNKNOWN_METHOD.
# 41 -> 42 (2026-11-08, FEAT-46): the firmware STOP record. HeartbeatT2J grows
# 190 -> 380 B with one record per lane group (sr_*: the playing t_start, the
# queue, the last four queued frames, the next one, the last time-base change).
# A WIRE change: PROTOCOL_VERSION 12 -> 13, so an FW 41 board is DARK to this
# host (and vice versa) until the lockstep flash. Observability only.
# 42 -> 43 (2026-11-10, BUG-7): STATE_WRITE encodes the levelling offset as
# rounded 0.1 mrad counts. PROTOCOL_VERSION 13 -> 14, so an FW 42 board is DARK
# to this host until the lockstep flash, not ten times wrong.
# 43 -> 44 (2026-11-18, owner decision): the scheduler grace per lane group,
# the LEG group 20 -> 30 ms (cover runs out 80 ms after the playing frame's
# stamp, was 70), the Hand group unchanged at 20 ms (70 ms) with its 14 ms
# fast-upstroke C1 stop.
# Behavioural only: no wire change, PROTOCOL_VERSION stays 14.
# 44 -> 45 (2026-11-19, IDEA-20 P3a): the Platform IMU relay. IMU_REPLY and
# IMU_STATUS uplink as PLATFORM_FRAMEs, IMU_DATA as the additive
# PLATFORM_IMU_BATCH stream, and the additive PLATFORM_IMU_CTRL / _READ RPCs
# (READ's gap clamped while Armed). PROTOCOL_VERSION stays 14: an FW 44 board
# answers the two RPCs with ERR_UNKNOWN_METHOD and sends no batch.
# 45 -> 46 (2026-11-15, BUG-93; renumbered from 44 on 2026-11-18 and from 45 on 2026-11-20): the silence predicates no longer wrap on a
# receive stamp newer than the fault task's clock read (one helper,
# rx_older_than), so a live Leg can no longer read silent for one tick and trip
# CAN_BUS_DOWN. Behavioural only: no wire change, PROTOCOL_VERSION stays 14.
# 46 -> 47 (2026-11-22, IDEA-20): PLATFORM_IMU_CTRL relays SET_ODR (op 0x07,
# odr_khz in ``reason``) to Platform FW 13, so platform_imu/set_rate switches
# the capture rate at run time; an FW 46 board answers it ERR_BAD_ARGS and
# sends nothing. Behavioural only: no wire change, PROTOCOL_VERSION stays 14.
# 47 -> 48 (2026-11-20, BUG-123): the Hand stall guard on the streamed lane and
# latched holds (40 A / 1 rev/s / 150 ms, then Hand IDLE and the FaultState
# HAND_STALL latch, released only by CLEAR_ERRORS; Diagnostic flags bit3).
# Additive on the wire: PROTOCOL_VERSION stays 14.
# 48 -> 49 (2026-11-23, BUG-105): the Hand's vel_ff is zeroed on EVERY suppress
# edge (Soft E-stop, disarm, link loss, not only MOTOR_FB_STALE): one hold frame
# at the last transmitted input_pos on a tau == 0 session, the tau drain carries
# vel_ff 0 otherwise. The Legs' flush is unchanged. Behavioural only: no wire
# change, PROTOCOL_VERSION stays 14.
# 49 -> 50 (2026-11-25, BUG-99): observability and pins only. A HAS_SCHED stamp
# more than 2^31 us (35.8 min) off the bridge wall clock is dropped at ingest
# (counted in sched_future_drops), closing a signed-overflow band at 2^63 + wall;
# a compiled lead-clamp headroom assert; a console-only [hand7] xfer= count of
# scheduled <-> legacy transitions. No live stamp is affected. FEAT-64: the
# additive ENCODER_AGE uplink (0x96, per-axis encoder sample age, paired to
# TELEMETRY by t_teensy_us). No existing frame changes, PROTOCOL_VERSION stays 14.
# 50 -> 51 (2026-11-25, BUG-130): the additive ACTIVATE_TO (0x66), ACTIVATE to six
# Leg targets within ACTIVATE_TO_BAND_REV of the constant Active pose (the Levelled
# Active pose). ACTIVATE unchanged; PROTOCOL_VERSION stays 14.
# 51 -> 52 (2026-11-25, BUG-99 D1-D5): reconfiguration RPCs refused while Armed
# (refused_while_armed below is the twin of the firmware predicate); only an
# AXIS_ALL CLEAR_ERRORS releases the Soft E-stop / HAND_STALL latches; a scheduled
# stream keeps its held clock offset through a sync loss and a legacy -> scheduled
# entry is checked like a resume; UDP from any source but the Jetson is dropped.
# Behavioural only: no wire change, PROTOCOL_VERSION stays 14.
# 52 -> 53 (2026-11-26, I-FW-19, owner rule 2026-11-25): "A Leg should never be
# made IDLE unless the Platform is already at the Stow position." The Stow gate
# (leg_stow_gate.cpp) is the one place a Leg Set_Axis_State, Reboot or SDO write is
# built. Every ladder abort holds the Legs instead of IDLEing them above Stow; HOME(Leg)
# needs every present Leg IDLE; the deferred stow IDLEs on encoder-confirmed Stow;
# SET_AXIS_STATE on a Leg (any state but CLOSED_LOOP), REBOOT_ODRIVES and SDO_WRITE on
# a Leg answer ERR_REJECTED (requires_platform_at_stow below) unless the Platform is at
# Stow or the rig is the one-Leg bench; Leg CLOSED_LOOP and Leg SDO_WRITE are refused
# while a Homing runs; Diagnostic flags bit4 LEG_HELD and bit5 RIG_BENCH (activate.py).
# Behavioural only: no wire change, PROTOCOL_VERSION stays 14.
# 53 -> 55 (2026-12-03, FEAT-76, I-FW-23; the owner confirmed 8 A): every return to Stow
# runs each Leg under the 8 A Stow current limit (stow_leg_curr_limit_a), restored on every
# end of the descent and at every Activate. 54 is skipped on purpose: it names the unlanded
# stream-delivery firmware (offline/stall-fw54-int). Behavioural only: no wire change,
# PROTOCOL_VERSION stays 14.
# 53 -> 54 (as built; renumbered 55 -> 56 below) (2026-11-29, BUG-89 / FEAT-40
# design A, units U2a/U2b/U4): deep Setpoint frames. The Setpoint grows 240 -> 466 B (u3..u6, v3..v6, frame_knots,
# committed_knots), PROTOCOL_VERSION 14 -> 15, so an FW <= 53 board and this host
# are dark to each other by design. The pump sends 3/3 frames (the FW 53 frame) until
# trajectory_op.frame_knots / committed_knots are raised; the board's own bytes for a
# 3-knot frame play as FW 53 did.
# 55 -> 56 (2026-12-03): the stall work formerly called "FW 54" above (deep frames,
# STOP_EVENT, PROTOCOL_VERSION 14 -> 15), merged onto main's FW 55 Stow current limit.
# The number 54 was never flashed and is skipped.
# 56 -> 58 (2026-12-15): BUG-213 the firmware's own Activate Leg current check (Diagnostic
# flags bit6 LEG_IQ_TRIP) and FEAT-81 REBOOT_BRIDGE. 57 is skipped on purpose: it names the
# held offline/fw57-ladder-lane build, which has never moved a motor. No wire-layout change,
# PROTOCOL_VERSION stays 15.
EXPECTED_BRIDGE_FW_VERSION = 58

# ── The Armed reconfiguration gate (can-bridge FW 52, BUG-99 D1) ─────────────
# Twin of rpc.cpp refused_while_armed, the firmware's one enforcement point
# (send_axis_frame, plus the REBOOT_ODRIVES AXIS_ALL broadcast). While the robot is
# Armed the bridge answers ERR_REJECTED, with nothing sent on CAN, for these ODrive
# methods, REBOOT_ODRIVES included (a reboot drops a live loop). Kept allowed:
# CLEAR_ERRORS (/recover), SET_VEL_CURR_LIMITS (the Hand jam relief, the GUI
# limits), SET_AXIS_STATE IDLE (a stop), SDO_READ. The Hand's SET_POS_GAIN stays allowed by
# the owner's decision (the Kp x MAX_LEAD_REV headroom is a Leg invariant).
# FW 53 changes what the kept-allowed Leg IDLE does while Armed: it still PASSES this
# gate (False below), and is then REFUSED by the Stow gate (requires_platform_at_stow),
# because Armed implies the Platform is posed. A Hand IDLE is untouched (the Hand is
# exempt from both).
_ODRIVE_STATE_IDLE = 1
ARMED_REFUSAL_HINT = ('refused while Armed (can-bridge since FW 52, BUG-99): the bridge does not '
                      're-zero, re-tune, re-mode or reboot an ODrive under a live stream; disarm first')


def refused_while_armed(method, axis, requested_state=None):
    """True iff the can-bridge refuses ``method`` on ``axis`` while Armed (FW 52).

    ``requested_state`` is SET_AXIS_STATE's target state (ignored otherwise).
    """
    m = int(method)
    if m in (int(RpcMethod.SET_ABSOLUTE_POSITION), int(RpcMethod.SDO_WRITE),
             int(RpcMethod.SET_CONTROLLER_MODE), int(RpcMethod.SET_VEL_GAINS),
             int(RpcMethod.REBOOT_ODRIVES)):
        return True
    if m == int(RpcMethod.SET_POS_GAIN):
        return 0 <= int(axis) < NUM_LEGS_FOR_ARMED_GATE
    if m == int(RpcMethod.SET_AXIS_STATE):
        return requested_state is None or int(requested_state) != _ODRIVE_STATE_IDLE
    return False


NUM_LEGS_FOR_ARMED_GATE = 6


# ── The Stow gate (can-bridge FW 53, I-FW-19) ────────────────────────────────
# Twins of rpc.cpp requires_platform_at_stow / home_requires_all_legs_idle (pinned
# by tests/firmware/test_stow_gate_xref.py). The firmware enforcement is
# leg_stow_gate.cpp's wrappers (the single point); a refusal is the EXISTING
# ERR_REJECTED with nothing on CAN, so the host names it through these classifiers:
# when one is True and the answer is ERR_REJECTED, the reason is "Platform not at Stow".
# The one-Leg bench (rig_is_bench, Diagnostic flag RIG_BENCH) is exempt in firmware.
_ODRIVE_STATE_CLOSED_LOOP = 8
STOW_REFUSAL_HINT = ('refused (can-bridge FW 53, I-FW-19): a Leg is never de-energised unless the '
                     'Platform is at Stow (every present Leg IDLE, or Closed-loop at rest in the Stow window)')


def requires_platform_at_stow(method, axis, requested_state=None):
    """True iff the can-bridge FW 53 refuses ``method`` on ``axis`` unless the Platform
    is at Stow (or the rig is the one-Leg bench): every request that can de-energise a Leg.

    SET_AXIS_STATE on a Leg to anything but CLOSED_LOOP (``requested_state`` None is
    treated as "could be IDLE": True); REBOOT_ODRIVES on a Leg or AXIS_ALL; SDO_WRITE on
    a Leg. The Hand is exempt. Leg CLOSED_LOOP is separately refused while a Homing runs
    (not a Stow question).
    """
    m, ax = int(method), int(axis)
    leg = 0 <= ax < NUM_LEGS_FOR_ARMED_GATE
    if m == int(RpcMethod.SET_AXIS_STATE):
        return leg and (requested_state is None or int(requested_state) != _ODRIVE_STATE_CLOSED_LOOP)
    if m == int(RpcMethod.REBOOT_ODRIVES):
        return leg or ax == int(AXIS_ALL)
    if m == int(RpcMethod.SDO_WRITE):
        return leg
    return False


def home_requires_all_legs_idle(axis):
    """True iff HOME(``axis``) is refused (ERR_REJECTED) unless every present Leg is IDLE
    and fresh (the firmware twin of ARMING_CONTRACT A6): HOME of a Leg. HOME(Hand) is not gated."""
    return 0 <= int(axis) < NUM_LEGS_FOR_ARMED_GATE


# ── Ball Butler ─────────────────────────────────────────────────────────────
# Firmware-owned encoding: the bridge passes typed args; the can-bridge Teensy
# range-checks + frame-builds before TX on CAN1.
# RELOAD/RESET/CALIBRATE_LOC are payloadless on the BB wire; the RPC carries no
# args either (caller sends b"" — matches the NOP shape).

def encode_bb_throw(yaw_rad: float, pitch_rad: float,
                    speed_mps: float, release_wall_us: int) -> bytes:
    """BB_THROW: typed throw command with an ABSOLUTE release instant
    (PROTOCOL_VERSION 10, can-bridge FW 29).

    ``release_wall_us`` is the release on the shared wall clock — µs since the
    epoch, Jetson CLOCK_REALTIME (the clock the bridge's ``now_wall_us`` is
    anchored to by TIME_OF_DAY_QUERY). It replaces the FW ≤ 28 relative
    ``delay_s``, which the bridge turned absolute ON RECEIPT, so Jetson
    dispatch latency moved the release 1:1. Ignored for an aim
    (``speed_mps == 0``; send 0).

    The firmware is the validator: ERR_BAD_ARGS for yaw outside [-pi, pi),
    pitch outside [0, pi/2] or speed > 6.5535, and the named refusals
    ERR_RELEASE_PAST / ERR_RELEASE_TOO_SOON / ERR_RELEASE_TOO_FAR when the
    lead at receipt is <= 0, < BB_RELEASE_MIN_LEAD_US or >
    BB_RELEASE_MAX_LEAD_US. This encoder only rejects what cannot be packed
    (a negative or non-integral release)."""
    rel = int(release_wall_us)
    if rel < 0 or rel != release_wall_us:
        raise ValueError(f"release_wall_us must be a non-negative integer, got {release_wall_us!r}")
    return ArgBbThrow(yaw_rad=float(yaw_rad), pitch_rad=float(pitch_rad),
                      speed_mps=float(speed_mps), release_wall_us=rel).pack()


def decode_bb_throw_result(blob: bytes) -> ResultBbThrow:
    """Decode a BB_THROW result blob (exact-size unpack): the release lead the
    bridge measured on receipt (µs)."""
    return ResultBbThrow.unpack(blob)


def encode_bb_reload() -> bytes:
    """BB_RELOAD: payloadless reload command."""
    return b""


def encode_bb_reset() -> bytes:
    """BB_RESET: payloadless reset command."""
    return b""


def encode_bb_calibrate_loc() -> bytes:
    """BB_CALIBRATE_LOC: payloadless calibrate-locations command."""
    return b""


def encode_bb_cancel() -> bytes:
    """BB_CANCEL: payloadless throw cancel (bridge FW 30, BB FW 9). The RPC's OK
    means the frame reached CAN1; BB's verdict arrives on CMD_RESULT
    (command_type CANCEL)."""
    return b""


# Method → arg-dataclass association (introspection / tests).
METHOD = {
    RpcMethod.SET_AXIS_STATE: ArgAxisState,
    RpcMethod.SET_CONTROLLER_MODE: ArgControllerMode,
    RpcMethod.SET_VEL_CURR_LIMITS: ArgVelCurr,
    RpcMethod.SET_POS_GAIN: ArgPosGain,
    RpcMethod.SET_VEL_GAINS: ArgVelGains,
    RpcMethod.SET_ABSOLUTE_POSITION: ArgAbsPosition,
    RpcMethod.CLEAR_ERRORS: ArgAxisOnly,
    RpcMethod.REBOOT_ODRIVES: ArgAxisOnly,
    RpcMethod.ENCODER_SEARCH: ArgAxisOnly,
    RpcMethod.HOME: ArgAxisOnly,
    RpcMethod.ACTIVATE: ArgAxisOnly,
    RpcMethod.ACTIVATE_TO: ArgActivateTo,          # FW 51, BUG-130
    RpcMethod.DEACTIVATE: ArgAxisOnly,   # was missing (axis-only, like ACTIVATE)
    RpcMethod.SDO_READ: ArgSdoRead,
    RpcMethod.SDO_WRITE: ArgSdoWrite,
    RpcMethod.BB_THROW: ArgBbThrow,
    RpcMethod.STATE_WRITE: ArgRobotState,
    RpcMethod.HAND_FAN_SET: ArgHandFanSet,
    RpcMethod.PLATFORM_IMU_CTRL: ArgPlatformImuCtrl,
    RpcMethod.PLATFORM_IMU_READ: ArgPlatformImuRead,
    # HAND_TRAJ_CMD / HAND_SOURCE_SET removed at PROTOCOL_VERSION 7 (2026-09-11,
    # skill-stack R1) with the hand-mastery latch and stroke-engine conduit they
    # served — the bridge is the one hand master and the lane follows the
    # HAS_HAND Setpoint bit alone.
    RpcMethod.PLATFORM_FW_BEGIN: ArgPlatformFwBegin,
    RpcMethod.PLATFORM_FW_DATA: ArgPlatformFwData,
    RpcMethod.PLATFORM_FW_VERIFY: ArgPlatformFwVerify,
    RpcMethod.BB_FW_BEGIN: ArgPlatformFwBegin,     # BB shares the Platform arg structs
    RpcMethod.BB_FW_DATA: ArgPlatformFwData,
    RpcMethod.BB_FW_VERIFY: ArgPlatformFwVerify,
    RpcMethod.HAND_MOVE_TO: ArgHandMoveTo,         # FW 26, deferred reply
    RpcMethod.WAVE_CMD: ArgWaveCmd,                # FW 33, cone-bus intent frame
    RpcMethod.REBOOT_BRIDGE: ArgRebootBridge,      # FW 58, FEAT-81 (magic-checked)
    # BB_RELOAD/RESET/CALIBRATE_LOC/CANCEL are payloadless — no entry (matches NOP).
    # TILT_READ/STATE_READ are payloadless too (reply arrives as a PLATFORM_FRAME).
    # PLATFORM_FW_COMMIT is payloadless too — no entry (matches NOP).
    # BB_FW_COMMIT / BB_FW_INFO are payloadless too — no entry.
}
