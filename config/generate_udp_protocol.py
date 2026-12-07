#!/usr/bin/env python3
"""
generate_udp_protocol.py -- Single-source generator for the Jetson <-> can-bridge
Teensy UDP wire protocol.

This is the **one** place the UDP protocol is defined. From the SPEC below it
emits three artifacts that are guaranteed byte-for-byte consistent:

    config/generated/udp_protocol.h    (C++ header — packed structs + framing)
    config/generated/udp_protocol.py   (Python module — struct fmts + framing)
    docs/teensy-udp-protocol.md        (human-readable spec)

and delivers copies of the C++ header and Python module to their consumers:

    ros_ws/src/jugglebot/Teensy_code_canbridge/udp_protocol.h
    tools/probes/teensy_link_profiling/jetson/udp_protocol.py

Run:  python config/generate_udp_protocol.py
Test: tests/firmware/test_udp_protocol_xlang.py  (cross-language consistency)

Design rationale (see docs/teensy-udp-protocol.md and the firmware-WIP handoff):
  * Fixed-length, typed frames — NOT COBS. UDP datagrams already carry message
    boundaries, so the stream-framing COBS solves is redundant here, and a
    fixed layout per message type is zero-allocation and deterministic-timing
    (mandatory for the hard-real-time firmware). COBS would add a byte-stuffing
    scan for no benefit on a datagram transport.
  * CRC-16/CCITT-FALSE over the whole frame except the trailing CRC field.
  * 8-byte header → payload starts 8-byte aligned (clean float access).
  * Little-endian throughout (Cortex-M7 + x86 both native LE; no byte-swaps).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
REPO_ROOT = SCRIPT_DIR.parent
OUTPUT_DIR = SCRIPT_DIR / "generated"
FIRMWARE_DIR = REPO_ROOT / "ros_ws" / "src" / "jugglebot" / "Teensy_code_canbridge"
JETSON_TOOLS_DIR = REPO_ROOT / "tools" / "probes" / "teensy_link_profiling" / "jetson"
DOCS_PATH = REPO_ROOT / "docs" / "teensy-udp-protocol.md"

# ───────────────────────────────────────────────────────────────────────────
# Type system: maps a spec type → (C++ type, Python struct char, byte width)
# ───────────────────────────────────────────────────────────────────────────

TYPES = {
    "u8":  ("uint8_t",  "B", 1),
    "i8":  ("int8_t",   "b", 1),
    "u16": ("uint16_t", "H", 2),
    "i16": ("int16_t",  "h", 2),
    "u32": ("uint32_t", "I", 4),
    "i32": ("int32_t",  "i", 4),
    "u64": ("uint64_t", "Q", 8),
    "f32": ("float",    "f", 4),
    "f64": ("double",   "d", 8),
}


@dataclass
class Field:
    name: str
    type: str
    count: int = 1
    comment: str = ""

    @property
    def width(self) -> int:
        return TYPES[self.type][2] * self.count

    @property
    def cpp_decl(self) -> str:
        ctype = TYPES[self.type][0]
        if self.count == 1:
            return f"{ctype} {self.name};"
        return f"{ctype} {self.name}[{self.count}];"

    @property
    def struct_fmt(self) -> str:
        return TYPES[self.type][1] * self.count


@dataclass
class Message:
    name: str            # CamelCase struct name (without "Payload" suffix)
    msg_type: str        # MsgType enum member name
    direction: str       # "J2T", "T2J", or "BOTH"
    port: str            # "STREAM" or "RPC"
    fields: list
    summary: str = ""

    @property
    def payload_size(self) -> int:
        return sum(f.width for f in self.fields)

    @property
    def struct_fmt(self) -> str:
        return "<" + "".join(f.struct_fmt for f in self.fields)


# ───────────────────────────────────────────────────────────────────────────
# CONSTANTS
# ───────────────────────────────────────────────────────────────────────────

CONSTANTS = [
    ("PROTOCOL_VERSION", 16,     "u8",  "Bumped on any incompatible wire change (4→5: 2026-07-31 Profile gains the 3rd CAN slot can3_* — cone traffic; 5→6: 2026-09-01 Setpoint widens 6→7 — index 6 = hand — and gains the v1[7] exact-knot-velocity array, unified-7dof-planner Phase 2; 6→7: 2026-09-11 skill-stack R1 — HAND_TRAJ_CMD/HAND_SOURCE_SET/ERR_HAND_SOURCE removed, HeartbeatT2J bit 6 retired, BridgeTxDiag hand_ops counters removed; 7→8: 2026-09-14 hand C2 (can-bridge FW 22) — Setpoint GROWS 208→240 B: v2[7] (exact u2-knot velocity, flags bit4 HAS_V2) + hand_ff_gain (K, clamped [0,1.5] at ingest), flags bit5 HAS_SCHED plays the frame on its t_origin_us stamp instead of on UDP arrival; HeartbeatT2J GROWS by the scheduled-playback promotion-continuity diagnostics and flags bits 14 HAND_TORQUE_CLAMP / 15 SCHED_HOLD_LATCHED. Growing a struct is as incompatible as shrinking one: darkness against any FW ≤ 21 board is the INTENDED failure. Removing message types and shrinking a struct are incompatible wire changes: darkness against any FW ≤ 20 board is the INTENDED failure. TOTAL LINK DARKNESS against any FW ≤ 16 board until the lockstep Phase 3 flash — loud and fail-closed by design) 8→9: 2026-09-15 axis-silence watchdog (can-bridge FW 23) — HeartbeatT2J GROWS by can_fault_leg/can_fault_age_ms/can_fault_count (the CAN_BUS_DOWN trip latch: WHICH leg went silent, how stale it was, how many trips this boot) and gains flags bits 16-22 HB_STALE_MASK (per-axis ODrive heartbeat staleness at CAN_HEARTBEAT_STALE_US = 0.5 s, report-only); CacheDiag GROWS by hb_frames[7], the per-axis heartbeat-frame census beside enc_frames. Both structs grow, so this is an incompatible wire change: darkness against any FW ≤ 22 board is the INTENDED failure. 9→10: 2026-10-12 BB absolute release (can-bridge FW 29) — ArgBbThrow.delay_s (f32, relative, converted to absolute ON RECEIPT, so Jetson dispatch latency moved the release 1:1) is replaced by release_wall_us (u64, absolute, the bridge wall clock = Jetson CLOCK_REALTIME), the arg GROWS 16→20 B, BB_THROW gains ResultBbThrow (lead at receipt) and three named refusals ERR_RELEASE_PAST/TOO_SOON/TOO_FAR. A delay_s read as an epoch would throw at the wrong instant, so darkness against any FW ≤ 28 board is the INTENDED failure; 10→11: 2026-11-03 scheduled-lane observability (can-bridge FW 38, BUG-58) — HeartbeatT2J GROWS 126→158 B: five more cumulative scheduled-lane counters (sched_superseded, sched_stale, sched_hand_c1_stops, sched_future_drops, sched_q_overflow) and a per-heartbeat-window frame-age census measured in the net task at queue entry (rx_age_max_us + four buckets at 25/50/70 ms, age = bridge monotonic now − the frame's t_start). Two LANE_REFUSED ends on 2026-11-03 had a clean host stream, so the cover was expiring between the bridge's send and the firmware's promotion, where no uplinked number could see it. A 126 B heartbeat decoded as 158 B (or the reverse) would misread every counter, so darkness against any FW ≤ 37 board is the INTENDED failure; 11→12: 2026-11-06 downlink loss accounting (can-bridge FW 40, FEAT-41) — HeartbeatT2J GROWS 158→190 B by eight cumulative u32 counters (dn_rx_setpoints, dn_queue_dropped, dn_seq_gaps, dn_crc_errors, sched_frames, sp_seq_drops, sp_no_hand, sp_no_sched). The stream socket's one-packet receive queue was overwriting about 1.5 % of setpoints and nothing uplinked could count it. A 158 B heartbeat decoded as 190 B (or the reverse) would misread or reject the frame, so darkness against any FW ≤ 39 board is the INTENDED failure; 12→13: 2026-11-08 firmware STOP record (can-bridge FW 42, FEAT-46) — HeartbeatT2J GROWS 190→380 B by one STOP record per lane group (legs, Hand): the playing frame's t_start, the queue depth and head, the last four queued frames' stamp / mapped t_start / arrival, the next frame's, and the last wall-offset change > 1 ms, plus a count of records overwritten before uplink. 20 of 23 STOPs on 2026-11-07 had on-time frames and no counter moving, so a stamp gap, a mapping step and an unpromoted frame could not be told apart. A 190 B heartbeat decoded as 380 B (or the reverse) would reject the frame, so darkness against any FW ≤ 41 board is the INTENDED failure; 13→14: 2026-11-10 BUG-7 the 0x6E0 RobotState tilt fields are 0.1 mrad counts, not whole mrad. No frame layout changes, but a stale peer would read the offset ten times wrong, and darkness is the only enforced refusal because Platform and bridge FW skew are logged, never refused; 14→15: 2026-11-29 deep Setpoint frames (can-bridge FW 56, the stall work formerly called FW 54, BUG-89 / FEAT-40 design A) — Setpoint GROWS 240→466 B by u3..u6 and v3..v6 (f32[7] each) and two mandatory u8 depth fields, frame_knots (knots carried, [3, 7]) and committed_knots (the leading knots the planner never changes once published, [2, frame_knots]); a frame whose depth is out of range is dropped whole like a non-finite one. A 240 B frame decoded as 466 B (or the reverse) is rejected by length, so darkness against any FW ≤ 55 board is the INTENDED failure (FW 55, the Stow current limit, still speaks 14); 15→16: 2026-12-07 FW 57 ladder ownership and safety counters (BUG-194/195/196) — HeartbeatT2J GROWS 380→428 B by the safety block (ladder_phase, ladder_holding_mask, ladder_owned_mask, ladder_tx_fail_site, leg_slew_clamps, leg_slew_excess_max, leg_tx_refused, lane_start_refused, stream_suppressed_ticks, ladder_tx_fail, txq_jb_overwrites, arm_refused_ladder, and the BUS_OFF episode fields busoff_entries / busoff_episodes_sustained / busoff_episode_max_ms / busoff_episode_open_ms, zero-filled until the unit that times the episode) and flags bits 23-27 ladder-active and bit 28 BUSOFF_SUSTAINED; new MsgType LADDER_EVENT 0x98 on PORT_EVENT; new RpcStatus ERR_LADDER_ACTIVE 0x000B. An FW 57 host paired with an FW 56 board would read BUSOFF_SUSTAINED as 0 forever and stop faulting on any BUS_OFF, so the skew must be dark: darkness against any FW ≤ 56 board is the INTENDED failure; BridgeIdentity also GROWS 3→6 B by the bus role map ctrl_jugglebot / ctrl_ball_butler / ctrl_wave_camera)."),
    # BB_THROW absolute-release lead bounds (2026-10-12, PROTOCOL_VERSION 10). The
    # can-bridge refuses a release whose lead at receipt (release_wall_us −
    # now_wall_us) is outside [MIN, MAX] with a NAMED status, before CAN1 sees a
    # byte. MIN = Ball Butler's hard floor: hand wind-up 0.6 s
    # (BallButler AxisSettleCfg::WINDUP_DURATION_S) + BB_OP_SCHEDULE_MARGIN_S
    # 0.1 s — any shorter lead is THROW_REJECTED_CANT_MAKE_LEAD at BB whatever the
    # settle. MAX = inside BB's low-16-bit epoch-ms reconstruction window: BB
    # reads bytes 6-7 as the nearest instant in (now − 32.768 s, now + 32.767 s]
    # (CanInterface.cpp HOST_THROW_CMD decode), so a lead past 32.767 s would be
    # decoded as a time in the PAST; 30 s leaves 2.7 s for bridge↔BB clock offset.
    ("BB_RELEASE_MIN_LEAD_US", 700000,   "u32", "BB_THROW: refuse a release closer than this at bridge receipt (ERR_RELEASE_TOO_SOON); BB wind-up 0.6 s + schedule margin 0.1 s"),
    ("BB_RELEASE_MAX_LEAD_US", 30000000, "u32", "BB_THROW: refuse a release further than this at bridge receipt (ERR_RELEASE_TOO_FAR); BB's 16-bit epoch-ms wrap is ±32.768 s"),
    # Platform IMU upload (IDEA-20 P3a, can-bridge FW 45). Slots in one
    # PLATFORM_IMU_BATCH: 24 x 8 B = 192 B of frames, 220 B payload, 230 B on
    # the wire. At the 1600 frames/s Armed cap a 10 ms telemetry tick holds 16
    # frames, so one datagram per tick carries the whole tick with room for
    # jitter; the fixed size keeps the struct a plain packed record.
    ("PLATFORM_IMU_BATCH_MAX_FRAMES", 24, "u8", "IMU_DATA frames one PLATFORM_IMU_BATCH can carry (frames[] holds this many 8-byte records)"),
    ("ENCODER_AGE_NONE", 0xFFFF, "u16", "ENCODER_AGE age_us value meaning no encoder sample has arrived on that axis yet this boot"),
    ("ENCODER_AGE_MAX",  0xFFFE, "u16", "ENCODER_AGE age_us saturation ceiling (65.534 ms): an age at or above it reads exactly this value, never wraps"),
    ("MAGIC",            0x4A42, "u16", '"JB" little-endian preamble (bytes 0x42 0x4A)'),
    ("HEADER_SIZE",      8,      "u16", "Bytes before payload"),
    ("CRC_SIZE",         2,      "u16", "Trailing CRC-16 bytes"),
    ("MAX_PAYLOAD",      1024,   "u16", "Largest payload we will encode/accept"),
    ("MAX_FRAME",        1034,   "u16", "HEADER_SIZE + MAX_PAYLOAD + CRC_SIZE"),
    ("PORT_STREAM",      5005,   "u16", "High-rate push: setpoint dn, telem/diag/profile/heartbeat up"),
    ("PORT_RPC",         5006,   "u16", "Request/response with retry-on-timeout"),
    # FW 56 (U5, I-FW-22 proposed): the bridge sends STOP_EVENT to the Jetson on
    # this port, a socket of its own so the forwarder process nearest the wire can
    # bind it without sharing the STREAM socket. Additive: no frame changes.
    ("PORT_EVENT",       5007,   "u16", "Edge push, T→J only: STOP_EVENT (lane-group STOP / refusal / resume edges, FW 56)"),
    ("TEENSY_IP_0",      192,    "u8",  "Static Teensy IP octet 0 (192.168.42.2)"),
    ("TEENSY_IP_1",      168,    "u8",  ""),
    ("TEENSY_IP_2",      42,     "u8",  ""),
    ("TEENSY_IP_3",      2,      "u8",  ""),
    ("JETSON_IP_3",      1,      "u8",  "Static Jetson teensy-link IP octet 3 (192.168.42.1)"),
    ("NUM_LEGS",         6,      "u8",  "Leg ODrive axes 0..5"),
    ("NUM_AXES",         7,      "u8",  "Legs + hand (cache + telemetry breadth)"),
    ("PROFILE_NUM_TASKS", 9,     "u8",  "Task slots reported in the profiling frame"),
    # Link/heartbeat health timing (mirrors motor_guard / can_node thresholds)
    ("HEARTBEAT_HZ",     10,     "u8",  "Both-direction liveness rate"),
    ("LINK_LOST_MISSES", 5,      "u8",  "Missed heartbeats before declaring link lost"),
    # HeartbeatT2J.flags bit offset of the per-leg torque_ff ingest-clamp mask
    # (HeartbeatT2JFlags::TORQUE_CLAMP_MASK, bits 8-13). Packed into the existing
    # u32 flags field ON PURPOSE: no payload-size change, no PROTOCOL_VERSION bump —
    # an old parser just ignores the new bits, a new parser reads 0 from an old
    # firmware (the clamp is dormant until the can-bridge is reflashed).
    ("HEARTBEAT_TORQUE_CLAMP_SHIFT", 8, "u8",
     "Bit offset of TORQUE_CLAMP_MASK inside HeartbeatT2J.flags (bits 8-13)"),
    # HeartbeatT2J.flags bit offset of the cone (physical CAN2) BusHealth value
    # (HeartbeatT2JFlags::CONE_HEALTH_MASK, bits 4-5). Same no-bump packing as the
    # torque-clamp mask above; BusHealth::UNKNOWN == 0, so a pre-cone-uplink
    # firmware (which never sets these bits) self-describes as UNKNOWN.
    ("HEARTBEAT_CONE_HEALTH_SHIFT", 4, "u8",
     "Bit offset of CONE_HEALTH_MASK inside HeartbeatT2J.flags (bits 4-5)"),
    # HeartbeatT2J.flags bit offset of the per-AXIS heartbeat-stale mask
    # (HeartbeatT2JFlags::HB_STALE_MASK, bits 16-22 — 7 axes, legs 0-5 + hand 6).
    # Same packing precedent as the two shifts above. NOTE the mask is 7 bits wide
    # against the other masks' 6: the hand axis is included because a hand ODrive
    # heartbeat dropout is exactly as invisible as a leg's was, and reporting it
    # costs one bit. The mask is REPORT-ONLY — nothing in the firmware faults on
    # it (that is the whole point of the FW 23 split).
    ("HEARTBEAT_HB_STALE_SHIFT", 16, "u8",
     "Bit offset of HB_STALE_MASK inside HeartbeatT2J.flags (bits 16-22)"),
]

# ───────────────────────────────────────────────────────────────────────────
# ENUMS  (name → list of (member, value, comment))
# ───────────────────────────────────────────────────────────────────────────

# C++ constant width per enum — must match the width of the wire field that
# carries it (RpcMethod/RpcStatus ride a u16 field; the rest ride u8 fields).
ENUM_WIDTH = {
    "MsgType": "u8", "RpcMethod": "u16", "RpcStatus": "u16",
    "LinkState": "u8", "BusHealth": "u8", "FaultState": "u8", "GuardMode": "u8",
    "HeartbeatT2JFlags": "u32",
    "HandSensorFlags": "u8",
    "ClockDiagFlags": "u8",
    "RingDiagFlags": "u8",
    "StopRecordFlags": "u8",
    "StopEventKind": "u8",
    "StopEventFlags": "u8",
    "LadderId": "u8",
    "LadderEventKind": "u8",
    "LadderReason": "u8",
}

ENUMS = {
    "MsgType": [
        # Downlink (Jetson → Teensy): high bit 0
        ("SETPOINT",       0x01, "40 Hz setpoint waypoints (STREAM, J→T)"),
        ("HEARTBEAT_J2T",  0x02, "Jetson liveness (STREAM, J→T)"),
        ("RPC_REQUEST",    0x10, "RPC request (RPC port, J→T)"),
        # Uplink (Teensy → Jetson): high bit 1
        ("TELEMETRY",      0x81, "100 Hz motor state (STREAM, T→J)"),
        ("DIAGNOSTIC",     0x82, "On-change per-axis diagnostics (STREAM, T→J)"),
        ("HEARTBEAT_T2J",  0x83, "Teensy liveness + link/bus health (STREAM, T→J)"),
        ("PROFILE",        0x84, "1 Hz profiling/instrumentation (STREAM, T→J)"),
        ("CONE_FRAME",     0x85, "Catching-cone CAN2 frame relay (STREAM, T→J)"),
        ("BB_AXIS_ESTIMATES", 0x86, "Ball Butler pitch/hand ODrive pos+vel estimates (STREAM, T→J)"),
        ("CMD_RESULT",     0x87, "Ball Butler command-outcome CAN1 frame relay (STREAM, T→J)"),
        ("LEG_CMD",        0x88, "Teensy commanded leg interp output @100Hz (STREAM, T→J) — float32 interp residual check"),
        # Reserved id block — fill the 0x89–0x8F
        # telemetry gap below RPC_RESPONSE 0x90. Owners noted; consumers land as each is implemented.
        ("PLATFORM_FRAME", 0x89, "Verbatim Platform-Teensy relay-reply uplink (STREAM, T→J)"),
        ("HAND_CMD_ECHO",  0x8A, "Hand command-echo telemetry (STREAM, T→J)"),
        ("HAND_SENSOR",    0x8B, "Hand ball-present sensor state (STREAM, T→J)"),
        ("CAN_ERRORS",     0x8C, "1 Hz CAN3 wire-error + fault-confinement counters (STREAM, T→J)"),
        ("BRIDGE_TX_DIAG", 0x8D, "1 Hz per-bus CAN TX deferral/queue pressure + per-stage hand-send attribution (STREAM, T→J)"),
        ("BRIDGE_IDENTITY", 0x8E, "1 Hz can-bridge firmware identity: FW_VERSION + PROTOCOL_VERSION echo (STREAM, T→J)"),
        # 0x8F is the LAST free uplink id below RPC_RESPONSE (0x90). Anything
        # after this needs a new id block, NOT a renumber of the ids above.
        ("CLOCK_DIAG",     0x8F, "Per-accepted-TOD-anchor wall-clock discipline sample + 500 Hz interp occupancy (STREAM, T→J)"),
        ("RPC_RESPONSE",   0x90, "RPC response (RPC port, T→J)"),
        # ── Uplink id block 2 — ABOVE RpcResponse (0x91-0xFF) ─────────────────
        # The block below 0x90 is FULL. Per the note on 0x8F, a new uplink takes
        # a fresh id here rather than renumbering an existing one: an id change
        # silently re-points every already-recorded frame at another message
        # type, so a bag spanning the change decodes as garbage instead of
        # failing. Nothing routes on the numeric value or on any 0x90 boundary —
        # the STREAM/RPC split is which SOCKET a frame was sent on
        # (udp_link.cpp send_to / drain_socket), and both ends dispatch through a
        # msg_type table, never a range test — so an uplink id above
        # RPC_RESPONSE is ordinary. Verified 2026-08-12 across teensy_link/,
        # the firmware and the generated headers: no comparison against a
        # MsgType value exists anywhere.
        ("CACHE_DIAG",     0x91, "1 Hz encoder-cache freshness census (per-axis age floor/peak) + CAN RX-ring occupancy (STREAM, T→J)"),
        ("RING_DIAG",      0x92, "1 Hz CAN RX-ring TRUE-occupancy census (true_depth vs reported _available = the leak) + jugglebot delivery lag + SDO RTT (STREAM, T→J)"),
        ("BB_YAW_ESTIMATE", 0x93, "Ball Butler yaw estimate @100Hz, paired 1:1 with BB_AXIS_ESTIMATES by t_bridge_us (STREAM, T→J)"),
        ("LEG_CLAMP_DIAG",  0x94, "1 Hz per-leg lead-clamp census: clamp-engaged ticks + stale-anchor ticks, cumulative since boot (STREAM, T→J)"),
        # ADDITIVE (2026-11-19, can-bridge FW 45, IDEA-20 P3a, no PROTOCOL_VERSION
        # bump: an older host counts and ignores the unknown type).
        ("PLATFORM_IMU_BATCH", 0x95, "Platform IMU_DATA frames batched off their dedicated bridge ring at the telemetry tick, plus the ring's counters (STREAM, T→J)"),
        # ADDITIVE (2026-11-25, can-bridge FW 50, FEAT-64, no PROTOCOL_VERSION bump).
        ("ENCODER_AGE",    0x96, "Per-axis encoder sample age at the TELEMETRY tick, paired 1:1 with TELEMETRY by t_teensy_us (STREAM, T→J)"),
        # ADDITIVE (2026-11-29, can-bridge FW 56, U5, I-FW-22 proposed): sent on
        # PORT_EVENT, not PORT_STREAM, within 2 ms of the interp ISR edge.
        ("LADDER_EVENT",   0x98, "A firmware ladder (ACTIVATE, DEACTIVATE, HOMING, HAND_MOVE_TO, deferred Stow) aborted or ended abnormally, or an arm / the stream was refused because a ladder owns the drives; sent as STOP_EVENT is: at once and repeated at +2 and +5 ms with the same ev_seq (EVENT port, T→J)"),
        ("STOP_EVENT",     0x97, "Lane-group STOP / refusal / resume edge, sent within 2 ms of the ISR edge and repeated at +2 and +5 ms (EVENT port, T→J)"),
    ],
    "RpcMethod": [
        ("NOP",                0x0000, "No-op (link test)"),
        ("TIME_OF_DAY_QUERY",  0x0001, "Wall-clock bootstrap + drift resync (time-sync master)"),
        ("SET_AXIS_STATE",     0x0010, "ODrive set_requested_state"),
        ("SET_CONTROLLER_MODE", 0x0011, "ODrive set_controller_mode"),
        ("SET_VEL_CURR_LIMITS", 0x0012, "ODrive set_vel_curr_limits"),
        ("SET_POS_GAIN",       0x0013, "ODrive set_pos_gain"),
        ("SET_VEL_GAINS",      0x0014, "ODrive set_vel_gains"),
        ("CLEAR_ERRORS",       0x0015, "ODrive clear_errors"),
        ("REBOOT_ODRIVES",     0x0016, "ODrive reboot"),
        ("SET_ABSOLUTE_POSITION", 0x0017, "ODrive set_absolute_position (post-homing)"),
        ("ENCODER_SEARCH",     0x0020, "Run encoder index search (firmware stub — returns ERR_NOT_IMPL)"),
        ("HOME",               0x0021, "Run homing (firmware stub — returns ERR_NOT_IMPL)"),
        ("ACTIVATE",           0x0022, "Run TRAP_TRAJ move to the active pose"),
        ("DEACTIVATE",         0x0023, "Run TRAP_TRAJ move to the STOW pose, then IDLE"),
        ("SDO_READ",           0x0030, "Arbitrary parameter read"),
        ("SDO_WRITE",          0x0031, "Arbitrary parameter write"),
        ("BB_THROW",           0x0040, "Ball Butler: send THROW_CMD on CAN1 (typed, validated)"),
        ("BB_RELOAD",          0x0041, "Ball Butler: send RELOAD_CMD on CAN1 (no payload)"),
        ("BB_RESET",           0x0042, "Ball Butler: send RESET_CMD on CAN1 (no payload)"),
        ("BB_CALIBRATE_LOC",   0x0043, "Ball Butler: send CALIBRATE_LOC_CMD on CAN1 (no payload)"),
        # ADDITIVE (2026-10-13, can-bridge FW 30 — no PROTOCOL_VERSION bump: no
        # existing message changes, and an FW <= 29 board answers the unknown id
        # through rpc.cpp's `default:` with ERR_UNKNOWN_METHOD, loudly; the host
        # then reports the cancel as unavailable). R5 sitting 7 decision 5: an
        # attempt that ENDS with a Ball Butler throw still counting down must be
        # able to stop it — BB's countdown lives on BB (absolute release), so the
        # cancel is a BB command, relayed like BB_RESET.
        ("BB_CANCEL",          0x0044, "Ball Butler: send CANCEL_CMD on CAN1 (no payload) — abort a throw that has not started its wind-up"),
        # Reserved id block — the relay /
        # version / hand-traj seams that later work owns. Allocated in ONE pass so
        # parallel sessions cannot mint colliding ids. rpc.cpp dispatches these to
        # ERR_NOT_IMPL stubs until each is implemented.
        ("GET_AXIS_VERSIONS",  0x0050, "Pull cached raw Get_Version bytes + received bitmask"),
        ("TILT_READ",          0x0051, "Relay: read Platform-Teensy inclinometer tilt"),
        ("STATE_READ",         0x0052, "Relay: read Platform-Teensy RobotState (is_homed/level/pose)"),
        ("STATE_WRITE",        0x0053, "Relay: write Platform-Teensy RobotState (read-modify-write via cache)"),
        # HOLES: 0x0054 (HAND_TRAJ_CMD) and 0x0055 (HAND_SOURCE_SET) were removed
        # at PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1). The Platform-Teensy
        # stroke engine and the hand-mastery latch are gone — the bridge's 500 Hz
        # interp is the ONE hand master and the lane follows the HAS_HAND
        # Setpoint bit alone. NEVER renumber a surviving id into these holes: a
        # stale host's 0x54/0x55 must answer ERR_UNKNOWN_METHOD, not something
        # else's behaviour.
        # ADDITIVE (2026-09-09, Platform firmware-over-CAN — no PROTOCOL_VERSION
        # bump, the FW 17 HAND_SOURCE_SET precedent above: a board that predates
        # these ids answers ERR_UNKNOWN_METHOD, loudly). The Platform Teensy's USB
        # port is damaged, so all future Platform firmware arrives over CAN3
        # through the TYPED relay (platform_relay.*): BEGIN (declare image length)
        # → DATA×N (≤5 image bytes per frame) → VERIFY (CRC-32 over the image) →
        # COMMIT (apply + reboot). The BRIDGE owns the 0x6F0 frame layout — the
        # host never supplies a raw frame (same least-privilege principle as
        # STATE_WRITE re-encoding 0x6E0). The Platform answers each op on 0x6F1
        # and on_jugglebot_rx forwards that reply verbatim as a PLATFORM_FRAME,
        # so these four RPCs return only the synchronous queued-on-CAN3 ack.
        # All four are refused while the setpoint output is armed (mpc_active).
        ("PLATFORM_FW_BEGIN",  0x0056, "Platform FW-over-CAN: declare image length (relay → 0x6F0 op 0x01)"),
        ("PLATFORM_FW_DATA",   0x0057, "Platform FW-over-CAN: one image chunk, 1..5 bytes (relay → 0x6F0 op 0x02)"),
        ("PLATFORM_FW_VERIFY", 0x0058, "Platform FW-over-CAN: CRC-32 over the staged image (relay → 0x6F0 op 0x03)"),
        ("PLATFORM_FW_COMMIT", 0x0059, "Platform FW-over-CAN: apply the staged image + reboot (relay → 0x6F0 op 0x04)"),
        # ADDITIVE (2026-09-09, FW 20 — no PROTOCOL_VERSION bump, the
        # HAND_SOURCE_SET / PLATFORM_FW_* precedent: an FW ≤ 19 board answers
        # the unknown method with ERR_UNKNOWN_METHOD, loudly).  The Ball Butler
        # half of the Get_Version sweep, deliberately a SEPARATE method rather
        # than a widening of GET_AXIS_VERSIONS: that blob is a fixed
        # NUM_AXES*8 = 56-byte array, so growing it to cover axes 7-8 would
        # change an existing result's size — an incompatible wire change
        # needing a PROTOCOL_VERSION bump and a lockstep flash, to add a
        # display row.  A new method costs neither.
        ("GET_BB_AXIS_VERSIONS", 0x005A, "Pull cached raw Get_Version bytes + received bitmask for the Ball Butler ODrives (CAN1 axes 7-8)"),
        # ADDITIVE (2026-09-14, FW 22 — rides the v8 bump but needs none of its
        # own: a board without it answers ERR_UNKNOWN_METHOD, and the host then
        # treats the scale as UNVERIFIED and forces the hand torque-FF gain to 0).
        # Returns the bridge-LOCAL cache of the hand ODrive's
        # axis0.config.can.input_torque_scale (endpoint id from the (board, fw)-
        # qualified protocol_config endpoints table) and, unless a read is already
        # in flight, fires ONE RxSdo OPCODE_READ for it on CAN3. The net task never
        # waits on CAN: the host polls until a reply newer than its trigger lands.
        ("GET_HAND_TORQUE_SCALE", 0x005B, "Hand ODrive can.input_torque_scale readback: return the cached SDO reply and trigger a fresh read"),
        # ADDITIVE (2026-09-28, FW 25 on skill-stack (FW 21 on mvp-trajectory-bringup), ids 0x5C..0x60 after GET_HAND_TORQUE_SCALE — no PROTOCOL_VERSION bump, the
        # PLATFORM_FW_* precedent above). Ball Butler firmware-over-CAN: the
        # Platform's BEGIN/DATA/VERIFY/COMMIT contract re-used verbatim (same
        # opcodes, statuses, frame layouts and arg structs) but relayed on CAN1
        # to BallButlerCanId::FW_UPDATE_CMD 0x7D6; BB answers on 0x7D7, which
        # on_bb_rx forwards verbatim as a PLATFORM_FRAME. BB_FW_INFO (op 0x05)
        # is BB-only: a read of the running image's FW_VERSION, the receipt that
        # a COMMIT landed. BEGIN is refused unless BB's heartbeat is fresh and
        # its state is IDLE or ERROR; BB parks itself (pitch >= 80 deg, ODrives
        # IDLE, yaw e-stopped) before it accepts the image.
        ("BB_FW_BEGIN",  0x005C, "Ball Butler FW-over-CAN: declare image length (relay → CAN1 0x7D6 op 0x01)"),
        ("BB_FW_DATA",   0x005D, "Ball Butler FW-over-CAN: one image chunk, 1..5 bytes (relay → CAN1 0x7D6 op 0x02)"),
        ("BB_FW_VERIFY", 0x005E, "Ball Butler FW-over-CAN: CRC-32 over the staged image (relay → CAN1 0x7D6 op 0x03)"),
        ("BB_FW_COMMIT", 0x005F, "Ball Butler FW-over-CAN: apply the staged image + reboot (relay → CAN1 0x7D6 op 0x04)"),
        ("BB_FW_INFO",   0x0060, "Ball Butler FW-over-CAN: read the running FW_VERSION (relay → CAN1 0x7D6 op 0x05)"),
        # ADDITIVE (2026-10-04, FW 26 — no PROTOCOL_VERSION bump, the
        # GET_BB_AXIS_VERSIONS precedent: an FW <= 25 board answers this id with
        # ERR_UNKNOWN_METHOD, loudly, and the host treats the method as
        # unavailable). The ONE way to put the hand at a caller-chosen position
        # outside a streamed pattern: ACTIVATE's axis-6 TRAP_TRAJ ladder (same
        # gates, same 10 s timeout -> IDLE, same PASSTHROUGH hand-off on arrival)
        # with the target and cruise taken from the args instead of the constant
        # HAND_ACTIVATE_POSITION_REV. Exists for the hand-jam recovery (raise off a
        # ball pinched under the ring, then lower to park): the relay allow-table
        # deliberately carries no hand position command, and a latched guard can
        # only IDLE the hand or cut its current. Axis 6 only, target in
        # [0, HAND_MOTOR_MAX_POSITION], vel in (0, GENTLE_MOVE_VEL_LIMIT_RPS];
        # never touches the current limit. The reply is DEFERRED to the move's
        # end (the net task never waits) and carries ResultHandMoveTo; a second
        # HAND_MOVE_TO while one runs RETARGETS it and answers the first with
        # outcome SUPERSEDED. Not idempotent (host: retries forced to 0).
        ("HAND_MOVE_TO", 0x0061, "Hand-only TRAP_TRAJ move to a caller target (ACTIVATE's axis-6 ladder); deferred reply at arrival / timeout / supersede"),
        # ADDITIVE (2026-10-19, can-bridge FW 33 — no PROTOCOL_VERSION bump: no
        # existing message changes, and an FW <= 32 board answers the unknown id
        # through rpc.cpp's `default:` with ERR_UNKNOWN_METHOD, loudly). The Wave
        # camera adapter (an ESP32 on the cone-role bus, ADR-0014) records while
        # it keeps hearing this intent: the node streams it at 5 Hz whenever the
        # adapter's heartbeat is fresh, and the adapter auto-stops after 3 s of
        # silence. The arg bytes go out VERBATIM as the 8-byte WaveCameraCanId::CMD
        # frame. Idempotent: a re-dispatch resends the same cmd_seq, which the
        # adapter treats as a keepalive. The uplink rides CONE_FRAME (no new MsgType).
        ("WAVE_CMD",     0x0062, "Wave camera: send one WAVE_CMD intent frame on the cone bus"),
        # ADDITIVE (2026-11-07, can-bridge FW 41, no PROTOCOL_VERSION bump): a host on
        # an older board gets ERR_UNKNOWN_METHOD. The reply is the Platform's
        # HAND_FAN_STATUS frame, uplinked as a PLATFORM_FRAME.
        ("HAND_FAN_SET", 0x0063, "Relay: set the Platform Teensy's Hand fan mode and thresholds"),
        # ADDITIVE (2026-11-19, can-bridge FW 45, IDEA-20 P3a, no PROTOCOL_VERSION
        # bump: an FW <= 44 board answers ERR_UNKNOWN_METHOD). Both are allowed
        # while Armed (owner, 2026-11-19: the Jetson gates uploads to between
        # Attempts); READ's frame gap is clamped up to
        # PlatformImu::BRIDGE_ARMED_MIN_GAP_10US while Armed. OK means the IMU_CMD
        # frame is queued on the jugglebot bus; the Platform Teensy's verdict is its
        # IMU_REPLY (0x6E4), uplinked as a PLATFORM_FRAME. Contract:
        # ros_ws/docs/platform_imu_protocol.md section 6.
        ("PLATFORM_IMU_CTRL", 0x0064, "Relay: one Platform IMU control op (ENABLE/DISABLE/FREEZE/RESUME/ABORT) as an IMU_CMD frame"),
        ("PLATFORM_IMU_READ", 0x0065, "Relay: one Platform IMU READ block as an IMU_CMD frame, frame gap clamped while Armed"),
        # ADDITIVE (2026-11-25, can-bridge FW 51, BUG-130, no PROTOCOL_VERSION bump:
        # an FW <= 50 board answers ERR_UNKNOWN_METHOD). ACTIVATE with six caller
        # Leg targets (the Levelled Active pose the Jetson computes). The firmware
        # accepts each only within ACTIVATE_TO_BAND_REV of JBOp::ACTIVATE_POSITION_REVS
        # (canbridge_config.h), finite, all six Legs present; otherwise ERR_BAD_ARGS.
        # Same gates, same TRAP_TRAJ ladder and Hand park as ACTIVATE(AXIS_ALL);
        # ACTIVATE itself is unchanged.
        ("ACTIVATE_TO",  0x0066, "ACTIVATE(AXIS_ALL) to six caller Leg targets, each within ACTIVATE_TO_BAND_REV of the constant Active pose (the Levelled Active pose)"),
    ],
    "RpcStatus": [
        ("OK",            0x0000, "Success"),
        ("ERR_UNKNOWN_METHOD", 0x0001, "Method id not recognised"),
        ("ERR_BAD_ARGS",  0x0002, "Argument decode failed / wrong length"),
        ("ERR_BUS_DOWN",  0x0003, "Refused: CAN bus is down (never command a dead bus)"),
        ("ERR_TIMEOUT",   0x0004, "Downstream CAN op timed out"),
        ("ERR_REJECTED",  0x0005, "Refused by a safety gate"),
        ("ERR_NOT_IMPL",  0x0006, "Method not implemented in this firmware revision"),
        # HOLE: 0x0007 (ERR_HAND_SOURCE) removed at PROTOCOL_VERSION 7
        # (2026-09-11, skill-stack R1) with the hand-mastery latch it described.
        # Never reuse the value — a stale host decodes it by name.
        # BB_THROW absolute-release refusals (PROTOCOL_VERSION 10, FW 29): the
        # release instant, checked against the bridge wall clock at receipt.
        # Nothing is sent to CAN1 on any of them (no silent "throw now").
        ("ERR_RELEASE_PAST",     0x0008, "BB_THROW refused: release_wall_us is at or before the bridge's now"),
        ("ERR_RELEASE_TOO_SOON", 0x0009, "BB_THROW refused: release lead < BB_RELEASE_MIN_LEAD_US"),
        ("ERR_RELEASE_TOO_FAR",  0x000A, "BB_THROW refused: release lead > BB_RELEASE_MAX_LEAD_US"),
        # FW 57 (PROTOCOL_VERSION 16, I-FW-25): a firmware ladder owns the axis. 0x0007 stays a hole.
        ("ERR_LADDER_ACTIVE",    0x000B, "Refused, nothing on CAN: a firmware ladder (ACTIVATE, DEACTIVATE, HOMING, HAND_MOVE_TO, the deferred Stow) owns this axis, so a mode, limit, gain, absolute-position, SDO write or CLOSED_LOOP request on it would race the ladder (I-FW-25). Retry after the ladder ends (HeartbeatT2J flags bits 23-27 clear)"),
    ],
    "LinkState": [
        ("INIT",     0, "Ethernet up, no Jetson heartbeat yet"),
        ("UP",       1, "Healthy bidirectional link"),
        ("DEGRADED", 2, "Some missed heartbeats, not yet lost"),
        ("LOST",     3, "Link lost → legs to safe behaviour"),
    ],
    "BusHealth": [
        ("UNKNOWN", 0, "No frames seen yet"),
        ("OK",      1, "Frames flowing, no error frames"),
        ("WARN",    2, "Error counters rising"),
        ("BUS_OFF", 3, "Controller bus-off"),
    ],
    # Mirrors motor_guard GuardMode + can_node fault concepts on the Teensy side.
    "FaultState": [
        ("NONE",            0, "Nominal"),
        ("SETPOINT_STALE",  1, "Setpoint stream older than staleness threshold → E-STOP"),
        ("LINK_LOST",       2, "Jetson link lost → safe behaviour on legs"),
        ("MOTOR_OVERSPEED", 3, "A leg exceeded the overspeed limit"),
        ("MAX_DEVIATION",   4, "Commanded pos diverged too far from encoder"),
        ("ODRIVE_FATAL",    5, "Active ODrive error / disarm-while-closed-loop"),
        ("CAN_BUS_DOWN",    6, "one or more present legs silent on the Jugglebot bus (no frame of any kind "
                               "for CAN_AXIS_SILENCE_TIMEOUT_US); self-clears when all present legs are alive "
                               "again, then the firmware stows. Name kept for wire stability; until FW 23 the "
                               "predicate was heartbeat-only, which is why the 2026-09-15 trips fired on a "
                               "demonstrably healthy bus"),
        ("MOTOR_FB_STALE",  7, "Leg encoder feedback stale → suppress output (recoverable)"),
        ("HAND_STALL",      8, "The Hand lane stall guard (can-bridge FW 48, BUG-123) commanded the Hand IDLE: |iq| >= 40 A with |vel| <= 1 rev/s for 150 ms outside the ACTIVATE / HAND_MOVE_TO ladder. Latched, guard ESTOP (Legs held), released only by CLEAR_ERRORS; outranks the frozen guard reason. Additive value in the existing u8: no PROTOCOL_VERSION bump"),
    ],
    # Mirrors motor_guard GuardMode.
    "GuardMode": [
        ("DISABLED", 0, ""),
        ("ENABLED",  1, ""),
        ("ESTOP",    2, ""),
    ],
    # HeartbeatT2J.flags bitset (bits 0-3 single-bit flags + bits 8-13 the per-leg
    # torque-clamp mask) — generated single source for the bits the firmware
    # producer (Teensy_code_canbridge.ino) sets and the Jetson bridge
    # reads, replacing the prose that previously lived only in the field comment.
    # No new cold-start bit is added: is_homed/levelling/pose ride the relay
    # STATE_READ (a deliberate design decision), not a
    # heartbeat flag.
    # HandSensor.flags bitset — generated single source for the bits the firmware
    # producer (telemetry.cpp hand_sensor_uplink_step) sets and the Jetson bridge
    # reads, replacing prose that would otherwise live only in the field comment
    # (HeartbeatT2JFlags precedent).
    "HandSensorFlags": [
        ("RAW_HELD",       0x01, "bit0: raw per-sample bit (active-low decoded)"),
        ("DEBOUNCED_HELD", 0x02, "bit1: debounced verdict"),
        ("VALID",          0x04, "bit2: not UNKNOWN (fresh, gated good reply)"),
        ("STALE",          0x08, "bit3: no good reply within the staleness window"),
        ("TIME_SYNCED",    0x10, "bit4: bridge wall anchor set at the reply"),
    ],
    "StopRecordFlags": [
        # HeartbeatT2J.sr_flags[g] (FEAT-46, can-bridge FW 42). Per STOP record
        # slot g (0 = legs, 1 = Hand).
        ("HAND_C1",    0x01, "bit0: the record is a Hand C1 stop (FW 37: cover + the short C1 grace), not a C2 cover + grace stop"),
        ("NEXT_VALID", 0x02, "bit1: the sr_next_* fields hold the first frame queued for this group after the STOP; clear = none has arrived yet"),
        ("TB_VALID",   0x04, "bit2: sr_tb_rel_us / sr_tb_delta_us hold the last wall-offset change larger than 1 ms (step or slew) since boot; clear = none yet, both read 0"),
    ],
    "LadderId": [
        ("NONE",          0, "no ladder"),
        ("ACTIVATE",      1, "ACTIVATE / ACTIVATE_TO (its mid-rise RETURN is the same ladder)"),
        ("DEACTIVATE",    2, "DEACTIVATE"),
        ("HOMING",        3, "HOME"),
        ("HAND_MOVE",     4, "HAND_MOVE_TO"),
        ("DEFERRED_STOW", 5, "the deferred Stow descent the fault machine runs at CAN3 reconnect"),
    ],
    "LadderEventKind": [
        ("ABORT",             1, "The ladder aborted before the rise / descent (nothing moved, or a freeze): see reason"),
        ("RETURN_START",      2, "A mid-rise abort began the RETURN to Stow"),
        ("TIMEOUT",           3, "The ladder's clock expired with axes still holding it"),
        ("HELD",              4, "Axes ended HELD (frozen, not de-energised)"),
        ("HAND_PARK_TIMEOUT", 5, "The Legs arrived and the Hand did not reach its park tolerance inside the clock (the 2026-12-07 end)"),
        ("SLEW_CLAMP",        6, "Reserved: a Leg frame was clamped by the position choke during a ladder"),
        ("ARM_REFUSED",       7, "An arm (mpc_active rising edge) was refused because a ladder owns the drives; once per ladder"),
        ("STREAM_SUPPRESSED", 8, "The 500 Hz stream was suppressed for a Leg a ladder owns while armed; first tick of a run"),
        ("END_FAILED",        9, "The ladder ended with a non-OK result and no earlier event described it"),
    ],
    "LadderReason": [
        ("NONE",          0, "no reason recorded"),
        ("TIMEOUT",       1, "the ladder clock expired"),
        ("NOT_ALLOWED",   2, "the bus gate or Soft E-stop refused the ladder to continue (activate_allowed / deactivate_allowed)"),
        ("BUS_DOWN",      3, "CAN_BUS_DOWN fault: nothing is sent to a dead bus"),
        ("DROPPED",       4, "a target Leg left Closed-loop mid-move"),
        ("ERRORED",       5, "a target axis reported ODrive active_errors"),
        ("TX_FAILED",     6, "a ladder frame did not reach the wire"),
        ("UNCONFIRMED",   7, "Closed-loop was not confirmed in time"),
        ("HAND_STALL",    8, "the Hand stall guard commanded the Hand IDLE"),
        ("LANE_REFUSED",  9, "the Leg lane refused a goal or seed (stale encoder, out of range)"),
        ("LADDER_OWNS",  10, "an arm or stream was refused because a ladder owns the drives"),
    ],
    "StopEventKind": [
        # StopEvent.kind (can-bridge FW 56, U5). One value per ISR edge class.
        ("C1_STOP",            1, "Hand C1 stop entered at cover end + HAND_C1_STOP_GRACE_US (cover exhausted, Hand fast up)"),
        ("C2_STOP",            2, "C2 stop entered at cover end + the group's grace (cover exhausted)"),
        ("REFUSAL",            3, "First refused promotion while the group is in STOP/HOLD (the latch's false-to-true edge); later refusals only move the counters"),
        ("RESUME",             4, "A continuous promotion took the group out of STOP/HOLD back to PLAY (the latch clears)"),
        ("TENT_REFUSAL_STOP",  5, "FW 56 I-FW-20: a promotion refused in the tentative region stopped the playing group at once (a stop AND a refusal; s_sched_stops does not move)"),
        ("ENTRY_REFUSAL_STOP", 6, "FW 52 D3: a legacy-to-scheduled entry refused into a latched C2 stop from the legacy state (a stop AND a refusal)"),
    ],
    "StopEventFlags": [
        # StopEvent.flags (can-bridge FW 56, U5).
        ("LATCHED",       0x01, "bit0: the group is latched (heartbeat bit 15 for this group) after the edge"),
        ("OUTPUT_ENABLED", 0x02, "bit1: the interp output reached the wire at the edge (armed); clear = nothing was commanded"),
        ("C1_CURVE",      0x04, "bit2: the curve is the Hand C1 stop (hand_c1_stop_eval at SCHED_STOP_ACCEL_HAND_RPS2 / SCHED_STOP_JERK_HAND_RPS3); clear = the C2 quintic stop_eval(entry p,v,a, stop_d_s)"),
        ("IN_HOLD",       0x08, "bit3: the group was already in HOLD at the edge: entry_p = final_p, entry_v = entry_a = 0, stop_d_s = 0"),
        ("STOP_CAPPED",   0x10, "bit4: the C2 stop duration hit SCHED_STOP_MAX_S"),
        ("TIME_SYNCED",   0x20, "bit5: the bridge wall clock was synced at the edge (entry_wall_us and the *_wall_us stamps are on the CAN wall clock)"),
        ("PLAY_VALID",    0x40, "bit6: play_t_start_wall_us holds the frame whose stop this is; clear = none (a legacy-entry refusal)"),
        ("FRAME_VALID",   0x80, "bit7: edge_frame_t_start_wall_us holds the refused (REFUSAL / *_REFUSAL_STOP) or the resuming (RESUME) frame's stamp"),
    ],
    "ClockDiagFlags": [
        # ClockDiag.flags. Each bit answers a question a consumer MUST ask before
        # using a field, so none of them is cosmetic.
        ("STEPPED",      0x01, "bit0: this anchor STEPPED the offset (|err_us| > TIME_STEP_THRESHOLD_US, "
                               "or the first anchor) instead of slewing the IIR. A step means the measured "
                               "offset moved further in one interval than any crystal can explain "
                               "(>20 ms in 30 s = >666 ppm), i.e. boot, a re-acquisition after a link gap, "
                               "or a Jetson clock step — so freq_ppb over that interval is NOT a crystal "
                               "reading and FREQ_VALID is cleared with it"),
        ("FIRST_ANCHOR", 0x02, "bit1: the FIRST anchor since boot — there was no prior offset to difference "
                               "against, so err_us is reported as 0 because it does not EXIST, not because "
                               "it was zero"),
        ("FREQ_VALID",   0x04, "bit2: freq_ppb carries a real measurement. When CLEAR, freq_ppb is 0 and that "
                               "0 means NO SAMPLE — never 'zero frequency error'. The read site must branch "
                               "on this bit, which is why it is a positive assertion rather than an "
                               "invalid flag"),
    ],
    "RingDiagFlags": [
        # RingDiag.flags. Both bits exist for the same reason ClockDiag's
        # FREQ_VALID does: a lag field of 0 must never be readable as "no lag"
        # when what it actually means is "no measurement" or "the reference just
        # moved". Read them BEFORE lag_now_us / lag_hwm_us.
        ("LAG_SEEDED",           0x01, "bit0: the jugglebot arrival clock has been seeded (at least one "
                                       "frame has been folded since boot or since the last reseed), so "
                                       "lag_now_us / lag_hwm_us carry a real measurement. When CLEAR they "
                                       "are 0 because no reference exists — not because the lag is zero"),
        ("LAG_RESEED_IN_WINDOW", 0x02, "bit1: the arrival clock was RESEEDED during this window (an "
                                       "inter-delivery gap exceeded the wrap-safety bound, so the 16-bit "
                                       "capture-stamp unwrap could not be trusted). A reseed sets the zero "
                                       "reference to NOW, so lag_now_us in this window is not comparable "
                                       "with the previous window's — the consumer must SEGMENT the series "
                                       "here rather than reading a step as a jump in delivery lag. "
                                       "lag_reseeds is the cumulative counterpart"),
    ],
    "HeartbeatT2JFlags": [
        ("TIME_SYNCED",               0x1, "bit0: Teensy clock synced to the Jetson anchor"),
        ("STOW_PENDING_ON_RECONNECT", 0x2, "bit1: deferred-stow latch armed (awaiting confirmed CAN3 reconnect)"),
        ("ALL_AXIS_HEARTBEATS_OK",    0x4, "bit2: every present axis heartbeat is fresh"),
        ("MPC_ACTIVE",                0x8, "bit3: firmware-side mpc_active (lets a setpoint source verify its arm took)"),
        # Cone (physical CAN2) bus health as a 2-bit BusHealth value in bits 4-5
        # (see HEARTBEAT_CONE_HEALTH_SHIFT). Not a single-bit flag: BusHealth has
        # four states, and UNKNOWN == 0 makes a stale flash self-describing.
        ("CONE_HEALTH_MASK",         0x30, "bits 4-5: cone (CAN2) BusHealth (UNKNOWN=0/OK=1/WARN=2/"
                                           "BUS_OFF=3) << HEARTBEAT_CONE_HEALTH_SHIFT; reads 0 = "
                                           "UNKNOWN from a pre-cone-uplink flash"),
        # HOLE, bit 6 (0x40): HAND_SOURCE_STREAMED, the FW 17 hand-mastery latch,
        # retired at PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1). There is no
        # latch to report: the bridge is the one hand master and the lane follows
        # the HAS_HAND Setpoint bit. Left reserved rather than reused — a stale
        # host reads a set bit as "STREAMED", which would now be a lie by
        # accident.
        # Per-leg torque_ff ingest-clamp mask, packed into free bits of the same u32
        # (bits 6-7 stay reserved; the mask starts at bit 8 =
        # HEARTBEAT_TORQUE_CLAMP_SHIFT so it stays byte-aligned/readable).
        ("TORQUE_CLAMP_MASK",      0x3F00, "bits 8-13: bit (8+i) set = leg i's |torque_ff| was clamped to "
                                           "TORQUE_FF_FIRMWARE_CLAMP_WIRE_NM at UDP ingest on the last ACCEPTED "
                                           "setpoint frame (mirrors lead_clamp_mask; leg_interp.cpp interp_on_setpoint)"),
        # bits 14-15 (v8, can-bridge FW 22). Additive single bits riding the v8 bump.
        ("HAND_TORQUE_CLAMP",      0x4000, "bit14: the hand torque-FF saturation (HAND_TORQUE_FF_CLAMP_NM) engaged on the "
                                           "last 500 Hz tick (FW 22 torque path; reads 0 until that path lands)"),
        ("SCHED_HOLD_LATCHED",     0x8000, "bit15: a scheduled lane group is in a LATCHED hold — its cover exhausted, it ran "
                                           "the C2 stop, and a discontinuous resume was refused while armed. Clears on an "
                                           "accepted continuous promotion or the next disarm/arm cycle (FW 22)"),
        # bits 23-27 (v16, can-bridge FW 57, I-FW-25): which firmware ladder is running.
        ("ACTIVATE_ACTIVE",      0x0800000, "bit23: an ACTIVATE (or ACTIVATE_TO) ladder is pending or running (includes its mid-rise RETURN)"),
        ("DEACTIVATE_ACTIVE",    0x1000000, "bit24: a DEACTIVATE ladder is pending or running"),
        ("HOMING_ACTIVE",        0x2000000, "bit25: a HOME ladder is pending or running"),
        ("HAND_MOVE_ACTIVE",     0x4000000, "bit26: a HAND_MOVE_TO is latched or running"),
        ("DEFERRED_STOW_ACTIVE", 0x8000000, "bit27: the deferred Stow descent (CAN3 reconnect) is running"),
        # bit 28 (v16): reserved for, and zero until, the BUS_OFF episode timing lands.
        ("BUSOFF_SUSTAINED",     0x10000000, "bit28: a Jugglebot-bus BUS_OFF episode has lasted at least BUSOFF_SUSTAIN_US (50 ms) by the firmware clock (I-FW-26). ZERO in a build before the I-FW-26 episode timer"),
        # bits 16-22 (v9, can-bridge FW 23). The per-axis ODrive heartbeat-stale
        # mask, promoted from "computed and thrown away" to a live wire field.
        ("HB_STALE_MASK",       0x7F0000, "bits 16-22: bit (16+i) set = axis i's ODrive heartbeat is older than "
                                          "CAN_HEARTBEAT_STALE_US (0.5 s = 5 lost 10 Hz heartbeats); i in 0-5 legs, "
                                          "6 = hand; see HEARTBEAT_HB_STALE_SHIFT. REPORT-ONLY — no firmware fault "
                                          "reads it. Added at FW 23 because the pre-FW-23 fatal CAN_BUS_DOWN "
                                          "predicate read the heartbeat and NOTHING on the wire carried per-axis "
                                          "heartbeat age, so the 2026-09-15 double trip could not be attributed to "
                                          "a leg. Threshold is deliberately 4x SHARPER than the 2.0 s "
                                          "CAN_AXIS_SILENCE_TIMEOUT_US the fatal predicate now uses: a dropout "
                                          "worth reporting is much smaller than one worth stowing for. An axis "
                                          "that has never heartbeated reads 0 here (not stale) — read the "
                                          "DIAGNOSTIC frame's heartbeat_seen bit for presence"),
    ],
}

# ───────────────────────────────────────────────────────────────────────────
# MESSAGES  (payload layouts)
# ───────────────────────────────────────────────────────────────────────────

MESSAGES = [
    Message(
        "Setpoint", "SETPOINT", "J2T", "STREAM",
        summary=(
            "40 Hz setpoint knot waypoints, 7 channels (v6, 2026-09-01: legs 0..5 "
            "+ hand at index 6, unified-7dof-planner Phase 2). Legs carry "
            "motor-rev-space quantities (Jugglebot convention: positive = leg "
            "extension) exactly as motor_guard's interpolator consumed them; the "
            "hand lane is ODrive-convention absolute rev, NO sign flip — the "
            "firmware's encode_leg_setpoint already applies the per-axis wire "
            "scales (legs: negate + 1000/10000; hand: 100/1000 since FW 22, 100/100 before), so the host puts "
            "RAW rev values in this frame for every axis. The Jetson bridge does "
            "the mm→rev / pose conversions; the Teensy interpolator works purely "
            "in rev-space. `u1`/`u2`/hand/`v1` presence is signalled by the flags "
            "bits (NOT NaN sentinels). With HAS_V1 the 500 Hz Hermite endpoint "
            "velocity is transmitted exactly (float-exact for knot-aligned "
            "piecewise cubics — Phase 0 decision 2); with it clear the firmware "
            "falls back to the (u2-u1)/SEGMENT_T_S forward difference, the flown "
            "path. With HAS_HAND clear the firmware ignores index 6 and emits no "
            "hand frame."),
        fields=[
            Field("u0",        "f32", 7, "Current positions (rev); [0..5] legs, [6] hand"),
            Field("u1",        "f32", 7, "Next waypoint (rev); valid iff flags bit0"),
            Field("u2",        "f32", 7, "Next-next waypoint (rev); valid iff flags bit1 — C1 continuity"),
            Field("v0",        "f32", 7, "Velocity at the u0 knot (rev/s)"),
            Field("accel",     "f32", 7, "Acceleration for Taylor extrapolation (rev/s^2); [6] (hand) carries the plan's own hand acceleration at u0 for observability only -- FW 22 computes hand torque from the emitted curve, not from this field"),
            Field("torque_ff", "f32", 7, "Gravity+inertia feedforward (Nm); [6] is the optional slow hand torque-FF bias (clamped, rate-limited, FW 22) -- the host sends 0"),
            Field("v1",        "f32", 7, "Exact velocity at the u1 knot (rev/s); valid iff flags bit3"),
            Field("flags",     "u32", 1, "bit0: HAS_U1, bit1: HAS_U2, bit2: HAS_HAND (index 6 live), bit3: HAS_V1 (v1 transmitted-exact), bit4: HAS_V2 (v2 transmitted-exact; requires HAS_U2+HAS_V1), bit5: HAS_SCHED (play on t_origin_us; requires HAS_U1|HAS_U2|HAS_V1|HAS_V2 and a synced bridge clock, else counted and played as legacy — FW 22)"),
            Field("t_origin_us", "u64", 1, "Jetson CLOCK_REALTIME (us). With HAS_SCHED: the wall time at which knot u0 is PLAYED (same epoch as the bridge's now_wall_us); the frame covers [t, t+(frame_knots-1)T) with one Hermite span per adjacent knot pair (u0..u2 and, from v15, u3..u6). Without HAS_SCHED: informational, FW 21 arrival semantics"),
            Field("v2",        "f32", 7, "Exact velocity at the u2 knot (rev/s); valid iff flags bit4 (v8, FW 22 scheduled cover)"),
            Field("hand_ff_gain", "f32", 1, "Hand acceleration-FF gain K (dimensionless); firmware requires finite and clamps to [0, 1.5]; 0 = arm A (v8)"),
            Field("u3",        "f32", 7, "Knot 3 position (rev), played at t_origin_us + 3T; valid iff frame_knots > 3 (v15, FW 56 deep cover)"),
            Field("u4",        "f32", 7, "Knot 4 position (rev), played at t_origin_us + 4T; valid iff frame_knots > 4 (v15, FW 56 deep cover)"),
            Field("u5",        "f32", 7, "Knot 5 position (rev), played at t_origin_us + 5T; valid iff frame_knots > 5 (v15, FW 56 deep cover)"),
            Field("u6",        "f32", 7, "Knot 6 position (rev), played at t_origin_us + 6T; valid iff frame_knots > 6 (v15, FW 56 deep cover)"),
            Field("v3",        "f32", 7, "Exact velocity at the u3 knot (rev/s); valid iff frame_knots > 3 (v15, FW 56 deep cover)"),
            Field("v4",        "f32", 7, "Exact velocity at the u4 knot (rev/s); valid iff frame_knots > 4 (v15, FW 56 deep cover)"),
            Field("v5",        "f32", 7, "Exact velocity at the u5 knot (rev/s); valid iff frame_knots > 5 (v15, FW 56 deep cover)"),
            Field("v6",        "f32", 7, "Exact velocity at the u6 knot (rev/s); valid iff frame_knots > 6 (v15, FW 56 deep cover)"),
            Field("frame_knots", "u8", 1, "Knots this frame carries, MANDATORY on every frame, in [3, 7] (v15): u0..u[frame_knots-1] and v0..v[frame_knots-1] are the plan; a frame deeper than 3 also needs HAS_U1|HAS_U2|HAS_V1|HAS_V2. Out of range: dropped whole like a non-finite frame. FW 56 accepts every depth up to SCHED_FRAME_KNOTS_ACCEPT_MAX (7 since U2b: the deep-cover promotion rule I-FW-20 and the leg-guard reference I-FW-21)"),
            Field("committed_knots", "u8", 1, "Leading knots the planner guarantees never to change once published, MANDATORY on every frame, in [2, frame_knots] (v15); the rest are tentative"),
        ],
    ),
    Message(
        "HeartbeatJ2T", "HEARTBEAT_J2T", "J2T", "STREAM",
        summary="Jetson → Teensy liveness, ~10 Hz.",
        fields=[
            Field("t_jetson_us", "u64", 1, "Jetson wall-clock (us)"),
            Field("flags",       "u32", 1, "bit0: mpc_active (guard ENABLED)"),
        ],
    ),
    Message(
        "Telemetry", "TELEMETRY", "T2J", "STREAM",
        summary=(
            "100 Hz motor state for all axes (legs + hand). pos/vel are in the "
            "Jugglebot convention (positive = extension), already sign-corrected "
            "from the ODrive convention."),
        fields=[
            Field("t_teensy_us", "u64", 1, "Teensy wall-clock at sample (us)"),
            Field("pos_rev", "f32", 7, "Per-axis position (rev), axes 0..5 legs, 6 hand"),
            Field("vel_rps", "f32", 7, "Per-axis velocity (rev/s)"),
        ],
    ),
    Message(
        "EncoderAge", "ENCODER_AGE", "T2J", "STREAM",
        summary=(
            "Per-axis encoder SAMPLE AGE at the TELEMETRY tick (can-bridge FW 50, FEAT-64). "
            "TELEMETRY's pos/vel are the newest ODrive encoder estimate the bridge had at the tick, "
            "which arrived 0 to 10 ms before it; this frame says how long before, per axis, so an "
            "offline comparison can place each sample at (t_teensy_us - age_us) instead of assuming "
            "a constant. Emitted in the same telemetry tick as, and immediately BEFORE, the "
            "TELEMETRY frame it pairs with: `t_teensy_us` is the IDENTICAL value, so the host "
            "attaches it by exact match. age_us is the bridge's monotonic now minus the monotonic "
            "arrival time of the axis's last encoder frame, both read from the same snapshot the "
            "TELEMETRY pos/vel came from. Saturating, never wrapping: ENCODER_AGE_MAX (0xFFFE, "
            "65.534 ms) means that age or older; ENCODER_AGE_NONE (0xFFFF) means no encoder frame "
            "has arrived on that axis this boot. Additive, NO PROTOCOL_VERSION bump (the BbYawEstimate "
            "/ LegClampDiag precedent): an old host ignores the unknown msg_type, a new host against "
            "an FW <= 49 board just never sees it. INSTRUMENTATION ONLY: nothing in the firmware "
            "reads it and no control path changed."),
        fields=[
            Field("t_teensy_us", "u64", 1, "Teensy wall-clock at emit (us): IDENTICAL to the paired TELEMETRY t_teensy_us"),
            Field("age_us", "u16", 7, "Per-axis age of the encoder sample behind the paired TELEMETRY pos/vel (us), axes 0..5 legs, 6 hand; ENCODER_AGE_MAX saturates, ENCODER_AGE_NONE = no sample yet"),
        ],
    ),
    Message(
        "StopEvent", "STOP_EVENT", "T2J", "EVENT",
        summary=(
            "One lane-group STOP / refusal / resume edge of the scheduled interp (can-bridge FW 56, U5; "
            "I-FW-22 proposed: every STOP, refusal and resume edge is sent within 2 ms of the ISR edge, "
            "carrying the stop's final position). Captured in the 500 Hz interp ISR on the tick that takes "
            "the edge (the stop curve is evaluated at its duration there, so final_p is exactly what the "
            "scheduler will hold), sent to the Jetson on PORT_EVENT by the 1 kHz net task on its next pass "
            "and repeated at +2 and +5 ms with the SAME ev_seq (the host deduplicates; a gap in ev_seq is a "
            "lost edge). The curve: kind C1 (or flags C1_CURVE) = hand_c1_stop_eval(entry_p, entry_v, t); "
            "otherwise stop_eval(entry_p, entry_v, entry_a, stop_d_s, t), t = time since entry_mono_us; "
            "IN_HOLD = rest at final_p. REFUSAL and RESUME carry the curve the group was on at the edge "
            "(the same entry as its stop event while in STOP), so any one event of a stop is enough. "
            "Axis arrays are axis-indexed (legs 0..5, Hand 6); the other group's entries are 0. The "
            "HeartbeatT2J keeps carrying every counter as the backstop; sched_stops / sched_hand_c1_stops "
            "/ sched_refused are the heartbeat's counters snapshotted at the edge. Additive: no existing "
            "frame changes."),
        fields=[
            Field("ev_seq",       "u32", 1, "Event sequence number, 1.. per boot across both groups; repeats carry the same value; a gap = a lost edge (or a ring overflow, see ev_overflow)"),
            Field("group",        "u8",  1, "Lane group: 0 = legs (axes 0..5), 1 = Hand (axis 6)"),
            Field("kind",         "u8",  1, "StopEventKind"),
            Field("flags",        "u8",  1, "StopEventFlags bitset"),
            Field("repeat",       "u8",  1, "Copy index: 0 = first send, 1 = +2 ms, 2 = +5 ms"),
            Field("entry_wall_us", "u64", 1, "Curve entry instant (the stop's entry: cover end + grace, the C1 decision instant, or the refusing handover instant) on the bridge wall clock = the Setpoint t_origin_us domain (us)"),
            Field("entry_mono_us", "u64", 1, "The same instant on the bridge monotonic clock (micros64, us)"),
            Field("isr_mono_us",  "u64", 1, "Bridge monotonic time of the ISR tick that took the edge (us); >= entry_mono_us for a stop (exact cover-end entry), the edge instant for REFUSAL / RESUME"),
            Field("tx_mono_us",   "u64", 1, "Bridge monotonic time of this send (us): tx - isr is the edge-to-send latency (I-FW-22 bound 2 ms on the first copy)"),
            Field("stop_d_s",     "f32", 1, "Stop duration D (s): C2 = the quintic's D, C1 = the C1 profile's total duration; 0 in HOLD"),
            Field("play_t_start_wall_us", "u64", 1, "The playing frame whose stop this is: its t_start on the wall clock, = its t_origin_us at the current offset (valid iff PLAY_VALID)"),
            Field("edge_frame_t_start_wall_us", "u64", 1, "The refused frame (REFUSAL, *_REFUSAL_STOP) or the resuming frame (RESUME) on the wall clock (valid iff FRAME_VALID)"),
            Field("entry_p",      "f32", 7, "Curve entry position per axis (rev)"),
            Field("entry_v",      "f32", 7, "Curve entry velocity per axis (rev/s)"),
            Field("entry_a",      "f32", 7, "Curve entry acceleration per axis (rev/s^2); for C1 observability only (the C1 curve starts at -A)"),
            Field("final_p",      "f32", 7, "The position the group holds at rest: the curve evaluated at stop_d_s in the ISR at the edge"),
            Field("sched_stops",  "u32", 1, "HeartbeatT2J.sched_stops at the edge (cover exhaustions, both groups)"),
            Field("sched_hand_c1_stops", "u32", 1, "HeartbeatT2J.sched_hand_c1_stops at the edge"),
            Field("sched_refused", "u32", 1, "HeartbeatT2J.sched_refused at the edge (every refused frame, both groups)"),
            Field("g_stops",      "u32", 1, "This group's stop-entry edges (C1, C2, TENT_REFUSAL_STOP, ENTRY_REFUSAL_STOP), cumulative"),
            Field("g_refused",    "u32", 1, "This group's refused frames (every one, not only latch edges), cumulative"),
            Field("g_resumes",    "u32", 1, "This group's resumes, cumulative"),
            Field("g_tent_refused", "u32", 1, "This group's tentative-region refusals (I-FW-20), cumulative"),
            Field("ev_overflow",  "u32", 1, "Edges dropped because the ISR event ring was full (their ev_seq is skipped), cumulative"),
            Field("dn_port",      "u16", 2, "The two most recently active downlink source ports on PORT_STREAM (0 = none)"),
            Field("dn_port_seq_gaps", "u32", 2, "Sequence holes counted per source port (each sender has its own counter; HeartbeatT2J.dn_seq_gaps is their sum)"),
        ],
    ),
    Message(
        "Diagnostic", "DIAGNOSTIC", "T2J", "STREAM",
        summary=(
            "Per-axis diagnostics, published on-change (delta over threshold) OR "
            "on a 1 Hz heartbeat. One axis per frame."),
        fields=[
            Field("axis_id",       "u8",  1, "0..8 (0..5 legs, 6 hand — CAN3; 7 bb_pitch, 8 bb_hand — CAN1)"),
            Field("axis_state",    "u8",  1, "ODrive current_state"),
            Field("ctrl_mode",     "u8",  1, "ODrive controller mode"),
            Field("input_mode",    "u8",  1, "ODrive input mode"),
            Field("flags",         "u8",  1, "bit0: heartbeat_stale, bit1: heartbeat_seen (ever, this boot), bit2: activate_stall (the cold-start ladder's stall guard IDLEd this axis; sticky until the next ACTIVATE / HAND_MOVE_TO targeting it; can-bridge FW 36, BUG-56); bit3: lane_stall (the Hand lane stall guard IDLEd this axis, only ever axis 6; sticky until the next ACTIVATE / HAND_MOVE_TO targeting it; can-bridge FW 48, BUG-123)"),
            Field("homing_result", "u8",  1, "HomingResult for this Jugglebot axis (0 none/1 running/2 ok/3 failed); 0 for non-leg axes"),
            Field("homing_epoch",  "u8",  1, "Per-home epoch (u8, wraps): bumped on every ACCEPTED HOME of this axis, read with homing_result as one pair; a terminal result belongs to the HOME whose acceptance produced this epoch. 0 on an FW <= 33 board (the former pad byte) and for non-leg axes (can-bridge FW 34, BUG-18)"),
            Field("pad",           "u8",  1, "Alignment pad (zero)"),
            Field("active_errors", "u32", 1, "ODrive active_errors bitmask"),
            Field("disarm_reason", "u32", 1, "ODrive disarm_reason bitmask"),
            Field("iq_setpoint",   "f32", 1, "A"),
            Field("iq_measured",   "f32", 1, "A"),
            Field("temp_fet",      "f32", 1, "degC"),
            Field("temp_motor",    "f32", 1, "degC"),
            Field("bus_voltage",   "f32", 1, "V"),
            Field("bus_current",   "f32", 1, "A (DC bus, from ODrive Get_Bus_Voltage_Current)"),
        ],
    ),
    Message(
        "LadderEvent", "LADDER_EVENT", "T2J", "EVENT",
        summary=(
            "One firmware-ladder abort / abnormal end / ownership refusal (can-bridge FW 57, I-FW-25). Queued by "
            "the ladder task (or the net task for ARM_REFUSED, the heartbeat-rate sampler for STREAM_SUPPRESSED), "
            "sent on PORT_EVENT by the 1 kHz net task exactly as STOP_EVENT is: at once and repeated at +2 and +5 ms "
            "with the SAME ev_seq (one counter per boot; the host deduplicates; a gap is a lost event). `phase` is "
            "the ladder's own internal phase (ACTIVATE: 0 IDLE, 1 SETUP, 2 COMMAND, 3 MONITOR, 4 ABORT_WAIT, 5 RETURN; "
            "DEACTIVATE: its DPhase; HOMING: its Phase). holding_mask = axes still holding the ladder open (axis bit i, "
            "Hand = bit 6); holding_axis = the lowest such axis, 0xFF = none. Per-axis arrays are axis-indexed (legs "
            "0..5, Hand 6): target (rev, 0 when not a target), pos and vel (the cache at the event), input_mode "
            "(the Input_Mode the ladder commanded: 1 PASSTHROUGH, 5 TRAP_TRAJ, 0xFF = none), axis_state (the cache "
            "ODrive axis_state), result (the ladder's per-axis result). Additive: no existing frame changes."),
        fields=[
            Field("ev_seq",        "u32", 1, "Event sequence number, 1.. per boot; repeats carry the same value; a gap = a lost event"),
            Field("repeat",        "u8",  1, "Copy index: 0 = first send, 1 = +2 ms, 2 = +5 ms"),
            Field("ladder",        "u8",  1, "LadderId"),
            Field("kind",          "u8",  1, "LadderEventKind"),
            Field("reason",        "u8",  1, "LadderReason"),
            Field("phase",         "u8",  1, "The ladder's internal phase at the event (see summary)"),
            Field("holding_mask",  "u8",  1, "Axes still holding the ladder open (bit i = axis i)"),
            Field("holding_axis",  "u8",  1, "Lowest axis in holding_mask, 0xFF = none"),
            Field("owned_mask",    "u8",  1, "ladder_owned_mask() at the event"),
            Field("t_mono_us",     "u64", 1, "Bridge monotonic time of the event (micros64, us)"),
            Field("tx_mono_us",    "u64", 1, "Bridge monotonic time of this send (us)"),
            Field("ladder_tx_fail", "u32", 1, "Cumulative ignored-send counter (HeartbeatT2J.ladder_tx_fail) at the event"),
            Field("target",        "f32", 7, "Per-axis ladder target (rev); 0 for an axis that is not a target"),
            Field("pos",           "f32", 7, "Per-axis measured position at the event (rev)"),
            Field("vel",           "f32", 7, "Per-axis measured velocity at the event (rev/s)"),
            Field("input_mode",    "u8",  7, "Per-axis Input_Mode the ladder commanded (1 PASSTHROUGH, 5 TRAP_TRAJ, 0xFF none)"),
            Field("axis_state",    "u8",  7, "Per-axis ODrive axis_state in the cache at the event"),
            Field("result",        "u8",  7, "Per-axis ladder result (ACTIVATE_* / DEACTIVATE_* value)"),
        ],
    ),
    Message(
        "HeartbeatT2J", "HEARTBEAT_T2J", "T2J", "STREAM",
        summary="Teensy → Jetson liveness + link/bus health, ~10 Hz.",
        fields=[
            Field("t_teensy_us", "u64", 1, "Teensy wall-clock (us)"),
            Field("link_state",  "u8",  1, "LinkState enum"),
            Field("bus1_health", "u8",  1, "wire slot 1 = CAN3 (Jugglebot core: legs+hand) BusHealth enum"),
            Field("bus2_health", "u8",  1, "wire slot 2 = CAN1 (Ball Butler) BusHealth enum (cone/CAN2 not yet on uplink)"),
            Field("fault_state", "u8",  1, "FaultState enum"),
            Field("flags",       "u32", 1, "HeartbeatT2JFlags bitset: bits 0-3 TIME_SYNCED|STOW_PENDING_ON_RECONNECT|ALL_AXIS_HEARTBEATS_OK|MPC_ACTIVE; bits 4-5 CONE_HEALTH_MASK (cone/CAN2 BusHealth, see HEARTBEAT_CONE_HEALTH_SHIFT); bits 6-7 reserved (bit 6 was the FW 17 hand-mastery latch, retired at PROTOCOL_VERSION 7); bits 8-13 TORQUE_CLAMP_MASK (per-leg torque_ff ingest clamp, see HEARTBEAT_TORQUE_CLAMP_SHIFT); bit 14 HAND_TORQUE_CLAMP; bit 15 SCHED_HOLD_LATCHED (v8); bits 16-22 HB_STALE_MASK (per-axis ODrive heartbeat stale at CAN_HEARTBEAT_STALE_US, report-only, see HEARTBEAT_HB_STALE_SHIFT — v9/FW 23); bits 23-27 ladder active (ACTIVATE, DEACTIVATE, HOMING, HAND_MOVE, DEFERRED_STOW; v16/FW 57); bit 28 BUSOFF_SUSTAINED (v16, zero until the episode timing); bits 29-31 reserved"),
            Field("uptime_ms",   "u32", 1, "ms since boot"),
            # Ball Butler heartbeat snapshot (CAN1 0x7D1 decoded by the
            # can-bridge into bb_state and forwarded here at heartbeat rate).
            # Replaces the legacy can_node bb/heartbeat publisher; the bridge
            # node reassembles a BallButlerHeartbeat ROS msg from these fields.
            Field("bb_state",      "u8",  1, "BallButlerState enum (0..6, 127=ERROR)"),
            Field("bb_state_data", "u8",  1, "BB error code when bb_state == ERROR, else 0"),
            Field("bb_flags",      "u8",  1, "bit0 ball_in_hand, bit1 heartbeat_seen, bit2 heartbeat_stale"),
            Field("bb_yaw_deg",    "f32", 1, "BB yaw (deg), decoded with HeartbeatEncoding scale"),
            Field("bb_pitch_deg",  "f32", 1, "BB pitch (deg)"),
            Field("bb_hand_mm",    "f32", 1, "BB hand position (mm)"),
            # ── Leg guard-deviation diagnostics (2026-07-10 MAX_DEVIATION-runaway
            # forensics). Per-leg live deviation + lead-clamp state at 10 Hz, plus a
            # latch-event snapshot frozen at the MAX_DEVIATION crossing. The 2026-07-10
            # runaway could not be pinned because the 10 Hz link_status straddled the
            # crossing and no per-leg deviation was recorded; these fields make every
            # future stutter/latch bag self-diagnosing. Bridge publishes them as
            # /link_status KeyValues (recorded in the rosbag).
            Field("live_deviation",  "f32", 6, "Per-leg live deviation u0-encoder (rev) — the MAX_DEVIATION guard quantity"),
            Field("lead_clamp_mask", "u8",  1, "bit i set = axis i's interp lead clamp engaged on the last 500 Hz tick (bits 0-5 legs; bit 6 = the hand lane's MAX_LEAD_HAND_REV clamp since FW 17 — the lead-duty engagement bit)"),
            Field("max_dev_leg",     "u8",  1, "Leg that crossed MAX_DEVIATION at the last latch (0xFF = none since boot)"),
            Field("max_dev_value",   "f32", 1, "Deviation u0-encoder (rev) of max_dev_leg frozen at the latch crossing"),
            Field("max_dev_u0",      "f32", 1, "Commanded base u0 (rev) of max_dev_leg frozen at the latch crossing"),
            Field("max_dev_enc",     "f32", 1, "Encoder position (rev) of max_dev_leg frozen at the latch crossing"),
            # ── CAN_BUS_DOWN trip latch (v9, can-bridge FW 23) ──────────────
            # The max_dev_* block above exists because a MAX_DEVIATION latch that
            # named no leg could not be diagnosed. CAN_BUS_DOWN had exactly that
            # defect until FW 23 and it is worse there, because the fault
            # SELF-CLEARS as soon as one frame arrives — on 2026-09-15 inside a
            # single 10 Hz fault tick — so the operator saw nothing and the bag
            # held no per-leg liveness at all. Written ONCE at the trip and
            # deliberately NOT cleared by the self-clear.
            Field("can_fault_leg",    "u8",  1, "Leg found silent at the last CAN_BUS_DOWN trip (0xFF = none since boot, "
                                                "or released by an operator CLEAR_ERRORS). The FIRST silent leg in index "
                                                "order — with a whole-bus loss every leg is silent and this reads 0"),
            Field("can_fault_age_ms", "u16", 1, "Silence age (ms) of can_fault_leg frozen at the trip — how long that leg "
                                                "had sent NO frame of any kind. Saturating; > CAN_AXIS_SILENCE_TIMEOUT_US "
                                                "by construction, and a value barely over 2000 vs far over it separates a "
                                                "marginal dropout from a real bus loss"),
            Field("can_fault_count",  "u16", 1, "CAN_BUS_DOWN trips since boot (saturating). NOT released by CLEAR_ERRORS: "
                                                "a self-clearing fault whose census an operator clear could zero would make "
                                                "every trip of a sitting look like the first"),
            # ── Scheduled-playback promotion continuity (v8, can-bridge FW 22) ──
            # The on-robot C2 proof: at every promotion of a stamped frame the
            # firmware measures |dp|/|dv|/|da| between the outgoing curve and the
            # incoming frame at that instant. Maxima are per armed SESSION (zeroed on
            # the arm edge and by `hand7 reset`); the counters are cumulative since
            # boot (difference two reads, the census idiom).
            Field("hand_promo_dp_max", "f32", 1, "Hand: max |dp| (rev) at a scheduled promotion this armed session"),
            Field("hand_promo_dv_max", "f32", 1, "Hand: max |dv| (rev/s) at a scheduled promotion this armed session"),
            Field("hand_promo_da_max", "f32", 1, "Hand: max |da| (rev/s^2) at a scheduled promotion this armed session"),
            Field("leg_promo_dp_max",  "f32", 1, "Legs (max over legs): max |dp| (rev) at a scheduled promotion this armed session"),
            Field("leg_promo_dv_max",  "f32", 1, "Legs: max |dv| (rev/s) at a scheduled promotion this armed session"),
            Field("leg_promo_da_max",  "f32", 1, "Legs: max |da| (rev/s^2) at a scheduled promotion this armed session"),
            Field("hand_promo_over",   "u32", 1, "Hand promotions over the continuity tolerance (cumulative since boot)"),
            Field("leg_promo_over",    "u32", 1, "Leg promotions over the continuity tolerance (cumulative since boot)"),
            Field("sched_stops",       "u32", 1, "Cover exhaustions that ran the C2 stop, both lane groups (cumulative)"),
            Field("sched_expired",     "u32", 1, "Stamped frames dropped because their 2T cover had already expired (cumulative)"),
            Field("sched_refused",     "u32", 1, "Discontinuous promotions refused out of a stop/hold while armed (cumulative) — the latched-hold count"),
            Field("sched_demoted",     "u32", 1, "HAS_SCHED frames played as legacy (incomplete flags or unsynced clock) (cumulative)"),
            # ── Scheduled-lane observability (v11, can-bridge FW 38, BUG-58) ──
            # The remaining leg_interp scheduled-lane counters (cumulative since
            # boot, census idiom: difference two reads) plus a per-heartbeat-WINDOW
            # frame-age census. rx_age = bridge monotonic now − the frame's t_start,
            # taken in the net task at queue entry (O(1), off the 500 Hz ISR), for
            # every stamped frame that passed the future-drop check. A frame whose
            # age is already ≥ the 70 ms cover (2 knots + grace) when it arrives
            # cannot be promoted in time: the >70 bucket separates "frames arrive
            # late" from "the host never sent them". Window fields reset at every
            # HeartbeatT2J emission (~10 Hz).
            Field("sched_superseded",    "u32", 1, "Due frames beaten by a newer due frame in the same 500 Hz tick (cumulative)"),
            Field("sched_stale",         "u32", 1, "Frames older than the playing frame at promotion, not played (cumulative)"),
            Field("sched_hand_c1_stops", "u32", 1, "FW 37 hand C1 stops (BUG-55), a subset of sched_stops (cumulative)"),
            Field("sched_future_drops",  "u32", 1, "Stamped frames dropped at receipt for a t_start beyond SCHED_MAX_FUTURE_US (cumulative)"),
            Field("sched_q_overflow",    "u32", 1, "Schedule-queue overflows, oldest stamp dropped (cumulative)"),
            Field("rx_age_max_us",       "i32", 1, "This heartbeat window: max (now - t_start) at queue entry, us (negative = frame arrived ahead of its stamp; INT32_MIN when the window saw no stamped frame)"),
            Field("rx_age_le25",         "u16", 1, "This window: stamped frames with rx_age <= 25 ms (saturating)"),
            Field("rx_age_le50",         "u16", 1, "This window: 25 ms < rx_age <= 50 ms, late but still promotable (saturating)"),
            Field("rx_age_le70",         "u16", 1, "This window: 50 ms < rx_age <= 70 ms, past the 2T cover: dropped at promotion as sched_expired (saturating)"),
            Field("rx_age_gt70",         "u16", 1, "This window: rx_age > 70 ms, past cover + grace at arrival: the playing frame has already run out (saturating)"),
            # ── Downlink loss accounting (v12, can-bridge FW 40, FEAT-41) ──────────
            # Cumulative since boot (census idiom: difference two reads). The host
            # compares dn_rx_setpoints with its own setpoints_sent: the shortfall
            # is setpoints that left the Jetson and never reached the dispatcher.
            # dn_queue_dropped is the stream socket's own overwrite count (0 is the
            # invariant since the FW 40 queue of 8), dn_seq_gaps counts holes in
            # the shared setpoint+heartbeat sequence (any lost stream datagram),
            # and the sp_* / sched_frames counters close the ledger from datagram
            # to schedule queue: dn_rx_setpoints = sp_seq_drops + NaN drops +
            # legacy plays + sched_future_drops + sched_frames.
            Field("dn_rx_setpoints",     "u32", 1, "Valid SETPOINT datagrams dispatched to the interpolator, before its seq/NaN guards (cumulative)"),
            Field("dn_queue_dropped",    "u32", 1, "Stream-socket packets overwritten in the receive queue before the drain read them (QNEthernet droppedReceiveCount, cumulative; 0 is the invariant)"),
            Field("dn_seq_gaps",         "u32", 1, "Discontinuities in the downlink stream sequence, SETPOINT and HEARTBEAT_J2T share it (cumulative; one count per hole, not per lost frame)"),
            Field("dn_crc_errors",       "u32", 1, "Downlink frames dropped on CRC, magic, version or length, both sockets (cumulative)"),
            Field("sched_frames",        "u32", 1, "Setpoints accepted into the schedule queue (cumulative)"),
            Field("sp_seq_drops",        "u32", 1, "Setpoints dropped by the monotonic-sequence guard as stale or duplicate (cumulative)"),
            Field("sp_no_hand",          "u32", 1, "Setpoints parsed with HAS_HAND clear: a hand-less plan on the wire, or a lost flag (cumulative)"),
            Field("sp_no_sched",         "u32", 1, "Setpoints parsed with HAS_SCHED clear, played with arrival semantics (cumulative)"),
            # ── STOP record (v13, can-bridge FW 42, FEAT-46) ─────────────────────
            # One slot per lane group, index g: 0 = legs, 1 = Hand (the ring
            # arrays hold group g at [4g .. 4g+3], newest first). Each firmware
            # scheduler STOP (cover + grace, or the Hand C1 stop) overwrites its
            # group's slot; the heartbeat re-sends the latest record every time,
            # and the net task fills the sr_next_* part when the group's next
            # frame is queued. Relative times are int32 us, saturated beyond
            # +-35.8 min: *_start_rel / *_arrive_rel against the STOP entry on
            # the bridge monotonic clock (the playing frame's t_start + 70 ms,
            # or + 64 ms for a Hand C1 stop), *_origin_rel = the frame's
            # t_origin_us minus sr_entry_wall_us. So start_rel - origin_rel is
            # the wall-offset change between that frame's queueing and the STOP
            # (0 when the mapping held still). Observability only.
            Field("sr_seq",                "u32", 2, "STOP record sequence number (one counter for both slots, so records order across groups; 0 = no record since boot)"),
            Field("sr_overwritten",        "u32", 2, "Records in this slot replaced by a newer STOP before any heartbeat carried them (cumulative)"),
            Field("sr_entry_wall_us",      "u64", 2, "STOP entry instant mapped to the bridge wall clock (us, the Jetson CLOCK_REALTIME epoch) through the offset at the STOP"),
            Field("sr_play_start_rel_us",  "i32", 2, "The playing frame's t_start minus the STOP entry (us; -70000 for a C2 stop, -64000 for a Hand C1 stop by construction)"),
            Field("sr_q_head_rel_us",      "i32", 2, "The earliest frame queued for this group at the STOP: its t_start minus the STOP entry (us; INT32_MAX when none is queued). <= 0 = a due frame sat unpromoted"),
            Field("sr_ring_origin_rel_us", "i32", 8, "Last 4 frames queued for the group before the STOP (newest first, [4g..4g+3]): t_origin_us minus sr_entry_wall_us (us)"),
            Field("sr_ring_start_rel_us",  "i32", 8, "Same frames: mapped t_start minus the STOP entry (us)"),
            Field("sr_ring_arrive_rel_us", "i32", 8, "Same frames: bridge monotonic time at queueing minus the STOP entry (us)"),
            Field("sr_next_origin_rel_us", "i32", 2, "First frame queued for the group after the STOP (valid iff StopRecordFlags.NEXT_VALID): t_origin_us minus sr_entry_wall_us (us)"),
            Field("sr_next_start_rel_us",  "i32", 2, "That frame's mapped t_start minus the STOP entry (us)"),
            Field("sr_next_arrive_rel_us", "i32", 2, "That frame's queueing time minus the STOP entry (us)"),
            Field("sr_tb_rel_us",          "i32", 2, "The last wall-offset change > 1 ms before the STOP: its bridge monotonic time minus the STOP entry (us; valid iff TB_VALID)"),
            Field("sr_tb_delta_us",        "i32", 2, "That change: new offset minus old offset (us, saturated; a step is > 20 ms, a slew at most 1.25 ms)"),
            Field("sr_flags",              "u8",  2, "StopRecordFlags bitset: HAND_C1 | NEXT_VALID | TB_VALID"),
            Field("sr_ring_n",             "u8",  2, "Valid ring entries for the group (0..4)"),
            Field("sr_q_depth",            "u8",  2, "Frames queued for the group at the STOP (after that tick's promotion)"),
            # FW 57 safety block (PROTOCOL_VERSION 16, I-FW-25 / I-FW-24 / I-FW-26).
            Field("ladder_phase",          "u8",  1, "The running ladder's internal phase (LadderEvent.phase); 0 when none"),
            Field("ladder_holding_mask",   "u8",  1, "Axes still holding the running ladder open (bit i = axis i)"),
            Field("ladder_owned_mask",     "u8",  1, "ladder_owned_mask(): the axes a firmware ladder owns now (bit i = axis i, Hand = bit 6); RPCs that re-mode or re-limit them answer ERR_LADDER_ACTIVE"),
            Field("ladder_tx_fail_site",   "u8",  1, "The latest ActivateTxSite that failed (0 none); with ladder_tx_fail"),
            Field("leg_slew_clamps",       "u32", 1, "Leg Set_Input_Pos frames the position choke clamped, plus lane clamps, all Legs, cumulative (I-FW-24; 0 is the invariant of a healthy run)"),
            Field("leg_slew_excess_max",   "f32", 1, "Largest clamped excess over any Leg's bound since boot (rev)"),
            Field("leg_tx_refused",        "u32", 1, "Leg frames the choke refused (stale encoder after a gap, out-of-range seed), all Legs, cumulative"),
            Field("lane_start_refused",    "u32", 1, "Leg lane goals / stops / seeds refused at lane entry (non-present Leg, stale encoder), cumulative"),
            Field("stream_suppressed_ticks", "u32", 1, "500 Hz ticks with the stream enabled while a ladder owned a Leg (the backstop of the arm refusal; 0 is the invariant)"),
            Field("ladder_tx_fail",        "u32", 1, "Ladder sends whose result was not SENT (Activate Hand target / Hand IDLE / Leg IDLE / limit / mode, Deactivate Hand IDLE), cumulative; site in ladder_tx_fail_site"),
            Field("txq_jb_overwrites",     "u32", 1, "Jugglebot-bus software TX queue pushes that overwrote an unsent frame (the 64-slot txBuffer was full), cumulative"),
            Field("arm_refused_ladder",    "u32", 1, "Arm requests (mpc_active rising edge) refused because a ladder owns the drives, cumulative"),
            Field("busoff_entries",        "u32", 1, "Jugglebot-bus BUS_OFF entries, cumulative. filled by the I-FW-26 episode timer (FW 57 U6)"),
            Field("busoff_episodes_sustained", "u32", 1, "BUS_OFF episodes that reached BUSOFF_SUSTAIN_US, cumulative. filled by the I-FW-26 episode timer"),
            Field("busoff_episode_max_ms", "u16", 1, "Longest BUS_OFF episode since boot (ms, saturating). filled by the I-FW-26 episode timer"),
            Field("busoff_episode_open_ms", "u16", 1, "Length of the BUS_OFF episode open now (ms, saturating), 0 when none. filled by the I-FW-26 episode timer"),
        ],
    ),
    Message(
        "Profile", "PROFILE", "T2J", "STREAM",
        summary=(
            "1 Hz firmware instrumentation. Per-task CPU%, CAN bus utilisation, "
            "UDP round-trip/jitter, the 500 Hz interp deadline-miss counter, and "
            "free heap. Consumed by tools/probes/teensy_link_profiling/jetson."),
        fields=[
            Field("t_teensy_us",  "u64", 1, "Teensy wall-clock (us)"),
            Field("cpu_pct_x100", "u16", 9, "Per-task CPU load, pct*100 (PROFILE_NUM_TASKS)"),
            Field("can1_rx",      "u32", 1, "wire slot 1 = jugglebot role (physical CAN2 since 2026-07-31) frames received this window"),
            Field("can1_tx",      "u32", 1, "wire slot 1 = jugglebot role frames transmitted this window"),
            Field("can2_rx",      "u32", 1, "wire slot 2 = Ball Butler (physical CAN1) frames received this window"),
            Field("can2_tx",      "u32", 1, "wire slot 2 = Ball Butler (physical CAN1) frames transmitted this window"),
            Field("can1_util_x100", "u16", 1, "wire slot 1 = jugglebot role bus utilisation, pct*100"),
            Field("can2_util_x100", "u16", 1, "wire slot 2 = Ball Butler bus utilisation, pct*100"),
            Field("udp_rtt_us",   "u32", 1, "Last measured Jetson round-trip (us)"),
            Field("udp_jitter_us", "u32", 1, "RTT jitter estimate (us)"),
            Field("interp_deadline_misses", "u32", 1, "Cumulative 500 Hz deadline misses"),
            Field("interp_max_jitter_us", "u32", 1, "Worst interp tick jitter this window (us)"),
            Field("free_heap_bytes", "u32", 1, "FreeRTOS free heap (bytes)"),
            # Wire slot 3 (2026-07-31, PROTOCOL_VERSION 5): the cone role.
            # Appended at the END so every pre-existing field keeps its offset.
            Field("can3_rx",      "u32", 1, "wire slot 3 = cone role (physical CAN3 since 2026-07-31) frames received this window"),
            Field("can3_tx",      "u32", 1, "wire slot 3 = cone role frames transmitted this window"),
            Field("can3_util_x100", "u16", 1, "wire slot 3 = cone role bus utilisation, pct*100"),
        ],
    ),
    Message(
        "ConeFrame", "CONE_FRAME", "T2J", "STREAM",
        summary=(
            "Catching-cone CAN2 frame relay. The "
            "can-bridge forwards every frame received on the cone bus "
            "verbatim — CATCH_EVENT (0x7E0) and CONE_HEARTBEAT (0x7E1) today "
            "— so the Jetson reuses the tested jugglebot.can.catching_cone "
            "decoders unchanged and future cone frames flow without a wire "
            "change. The cone's microsecond impact timestamp travels INSIDE "
            "`data` (it is latched in the cone's piezo ISR); `t_bridge_us` "
            "only stamps bridge-side CAN RX for latency/diagnostic checks."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge wall-clock at CAN2 RX (us)"),
            Field("can_id",      "u32", 1, "CAN arbitration id (0x7E0 CATCH_EVENT / 0x7E1 CONE_HEARTBEAT)"),
            Field("dlc",         "u8",  1, "CAN payload length (0..8)"),
            Field("data",        "u8",  8, "Raw CAN payload bytes (zero-padded past dlc)"),
        ],
    ),
    Message(
        "CmdResultFrame", "CMD_RESULT", "T2J", "STREAM",
        summary=(
            "Ball Butler command-outcome relay (the loud outcome channel). The "
            "can-bridge forwards the BB CMD_RESULT CAN1 frame (0x7D5) verbatim so "
            "the host learns the firmware's terminal outcome of an operator command "
            "(throw today; reload/calibrate/home later) instead of only the "
            "bridge-side RPC ack. The decoded payload lives INSIDE `data`: "
            "byte0=command_type, byte1=command_outcome (shared base 0x00-0x0F + "
            "per-command extension >=0x20), bytes2-3=detail0 (int16 LE), "
            "bytes4-5=detail1 (int16 LE). `t_bridge_us` only stamps bridge-side "
            "CAN1 RX for latency/diagnostic checks."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge wall-clock at CAN1 RX (us)"),
            Field("can_id",      "u32", 1, "CAN arbitration id (0x7D5 CMD_RESULT)"),
            Field("dlc",         "u8",  1, "CAN payload length (0..8)"),
            Field("data",        "u8",  8, "Raw CAN payload bytes (zero-padded past dlc)"),
        ],
    ),
    Message(
        "BbAxisEstimates", "BB_AXIS_ESTIMATES", "T2J", "STREAM",
        summary=(
            "High-rate Ball Butler pitch(node 7)/hand(node 8) ODrive encoder "
            "estimates, forwarded for during-throw diagnostics (launch angle vs "
            "commanded pitch; hand launch speed vs commanded). The can-bridge "
            "decodes the CAN1 get_encoder_estimate frames into its bb_axes cache "
            "(can_buses.cpp) at the ODrive broadcast rate; this message snapshots "
            "that cache at the telemetry-task rate. Pitch position maps to barrel "
            "degrees via deg = 90 + 360*rev (PitchAxis.h); hand velocity maps to "
            "ball speed via v = vel_rps * 2*pi*HAND_SPOOL_RADIUS_M."),
        fields=[
            Field("t_bridge_us",  "u64", 1, "Bridge wall-clock at emit (us, time-synced to Jetson)"),
            Field("pitch_pos_rev", "f32", 1, "BB pitch (node 7) pos_estimate (rev)"),
            Field("pitch_vel_rps", "f32", 1, "BB pitch (node 7) vel_estimate (rev/s)"),
            Field("hand_pos_rev",  "f32", 1, "BB hand (node 8) pos_estimate (rev)"),
            Field("hand_vel_rps",  "f32", 1, "BB hand (node 8) vel_estimate (rev/s)"),
        ],
    ),
    Message(
        "BbYawEstimate", "BB_YAW_ESTIMATE", "T2J", "STREAM",
        summary=(
            "Ball Butler yaw at the BB_AXIS_ESTIMATES cadence, so /bb/axis_estimates "
            "can carry a sample-time-stamped yaw beside pitch/hand (2026-10-09; the "
            "10 Hz unstamped heartbeat yaw lagged mocap by a per-session 78-174 ms). "
            "Yaw is measured by BB's own Teensy (AS5047P, 150 Hz YawAxis ISR), not an "
            "ODrive, so it reaches the bridge as BB's CAN1 YAW_ESTIMATE frame "
            "(BallButlerCanId::YAW_ESTIMATE, one per fresh 150 Hz sample: f32 yaw_deg, "
            "i16 yaw vel at YawEstimateEncoding::vel_res_dps, u16 sample age at TX). "
            "Emitted in the same telemetry tick as, and immediately BEFORE, the "
            "BB_AXIS_ESTIMATES frame it pairs with: `t_bridge_us` is the IDENTICAL "
            "value, so the host attaches it to that frame by exact match. Sent only "
            "while a BB yaw frame is fresher than BB_YAW_FRESH_US; silence otherwise "
            "(old BB firmware, BB dark). Additive — no existing frame changes, so NO "
            "PROTOCOL_VERSION bump (the LegCmd precedent): an old host counts and "
            "ignores it; a new host against an old bridge just publishes no yaw."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge wall-clock at emit (us) — IDENTICAL to the paired BB_AXIS_ESTIMATES t_bridge_us"),
            Field("yaw_deg",     "f32", 1, "BB-local yaw (deg): the same Proprioception yaw the 0x7D1 heartbeat reports, unwrapped and untruncated (the heartbeat wraps to [0,360) and truncates to 0.01 deg)"),
            Field("yaw_vel_dps", "f32", 1, "BB yaw velocity (deg/s): YawAxis EMA-filtered vel_rps * 360, quantised to YawEstimateEncoding::vel_res_dps on CAN"),
            Field("yaw_age_us",  "u32", 1, "Age of the yaw SAMPLE at t_bridge_us (us): BB's sample-to-TX age + the bridge's RX-to-emit age, both on monotonic clocks (no cross-clock term). True sample time = t_bridge_us - yaw_age_us"),
            Field("bb_frames",   "u32", 1, "BB YAW_ESTIMATE CAN frames received this boot (rate/loss check: ~150/s)"),
        ],
    ),
    Message(
        "LegCmd", "LEG_CMD", "T2J", "STREAM",
        summary=(
            "The Teensy's COMMANDED leg interp output — the float32 cubic-Hermite "
            "ladder result (after the lead + stroke clamps) that leg_interp.cpp "
            "writes to axes[i].target_pos_rev each 500 Hz tick and would send to "
            "the leg ODrives — snapshotted at the telemetry-task rate. Additive "
            "diagnostic (no existing frame changes, so NO PROTOCOL_VERSION bump): "
            "it exposes the on-Teensy float32 interpolator output so a bench "
            "validation can measure the float32-vs-float64 interp residual "
            "DIRECTLY, rather than inferring it "
            "from the encoder. Written for all legs regardless of the output gate, "
            "so it reflects the interp even when CAN3 TX is suppressed. Jugglebot "
            "convention (positive = extension)."),
        fields=[
            Field("t_teensy_us", "u64", 1, "Teensy wall-clock at snapshot (us)"),
            Field("cmd_pos_rev", "f32", 6, "Per-leg commanded interp position (rev), post lead/stroke clamp"),
            Field("cmd_vel_rps", "f32", 6, "Per-leg commanded interp velocity FF (rev/s)"),
        ],
    ),
    Message(
        "PlatformFrame", "PLATFORM_FRAME", "T2J", "STREAM",
        summary=(
            "Verbatim Platform-Teensy relay-reply uplink. The can-bridge "
            "forwards every CAN3 frame "
            "it receives whose arbitration id is a Platform-Teensy reply "
            "(STATE_UPDATE 0x6E0 RobotState, TILT_READING 0x7DE inclinometer) "
            "verbatim, so the host owns the decode and the bridge stays decoupled "
            "from the Platform-Teensy byte layout (Teensy_code_platform.ino "
            "createStateCANMessage / LoopService::Tilt::Service in loop_service.h). The host correlates a reply to "
            "its pending relay read by (can_id, dlc): a STATE_READ awaits "
            "(0x6E0, 8); a TILT_READ awaits (0x7DE, 8). `t_bridge_us` only stamps "
            "bridge-side CAN3 RX for latency/diagnostics. NOTE(bench): the "
            "(id, dlc) discriminator is only sound if CAN3 SRX_DIS is set so the "
            "bridge's own 0x6E0 STATE_WRITE is not looped back as a reply — "
            "verify on the bench before trusting on hardware."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge wall-clock at CAN3 RX (us)"),
            Field("can_id",      "u32", 1, "CAN arbitration id (0x6E0 STATE_UPDATE / 0x7DE TILT_READING)"),
            Field("dlc",         "u8",  1, "CAN payload length (0..8)"),
            Field("data",        "u8",  8, "Raw CAN payload bytes (zero-padded past dlc)"),
        ],
    ),
    Message(
        "HandCmdEcho", "HAND_CMD_ECHO", "T2J", "STREAM",
        summary=(
            "Hand command-echo telemetry. The can-bridge sniffs the Platform "
            "Teensy's Set_Input_Pos "
            "command to the HAND ODrive (axis 6) on CAN3 — arb_id(6, set_input_pos, "
            "cmd 0x0C) — and forwards the raw 8-byte payload verbatim so the host "
            "echoes the hand's COMMANDED pos/vel_ff/tor_ff (can_node._handle_hand_"
            "input_pos parity; the hand_telemetry pos_cmd/vel_ff_cmd/tor_ff_cmd "
            "fields were hardcoded 0 on the bridge until now). The host decodes "
            "`data` as `<f h h>` (float32 pos_rev + int16 vel_ff + int16 tor_ff) and "
            "divides vel/tor by INPUT_SCALE_HAND_VEL / INPUT_SCALE_HAND_TOR (100.0 / 1000.0 since FW 22). "
            "Emitted at the telemetry-task rate only when a FRESH command was sniffed "
            "(event-driven; silent while the hand is idle). CAN3 SRX_DIS means the "
            "bridge never sniffs its own TX, so only genuine Platform→hand commands "
            "are echoed. `t_bridge_us` stamps CAN3 RX for latency/diagnostics."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge wall-clock at CAN3 RX of the hand Set_Input_Pos (us)"),
            Field("data",        "u8",  8, "Raw ODrive Set_Input_Pos payload: <f h h> = pos_rev, vel_ff, tor_ff"),
        ],
    ),
    Message(
        "HandSensor", "HAND_SENSOR", "T2J", "STREAM",
        summary=(
            "Hand ball-present sensor state. A switch in the hand shorts the hand "
            "ODrive Pro's G02 to GND when a ball is seated; no released ODrive "
            "firmware pushes GPIO state on CANSimple, so the bridge POLLS "
            "get_gpio_states over an RxSdo/TxSdo pair (gpio_poll.cpp) and publishes "
            "the decoded cache here. Additive message — no existing frame changes, "
            "so NO PROTOCOL_VERSION bump (LegCmd precedent); an old Jetson ignores "
            "the unknown msg_type and a new Jetson treats never-seen as UNKNOWN. "
            "Emitted from task_telem: one frame per NEW good reply (so naturally "
            "rate-limited to the poll rate), plus a 1 Hz keepalive while no new "
            "reply lands, so staleness is itself observable on the wire. "
            "plans/archived/hand-ball-sensor.md § Architecture is NORMATIVE for the "
            "signal semantics; these flags describe the bridge's cache and say "
            "nothing about the link, so the consumer applies its own RX-age gate."),
        fields=[
            Field("t_bridge_us", "u64", 1, "Bridge WALL-clock (now_wall_us()) at the last good TxSdo reply (us)"),
            Field("raw_states",  "u32", 1, "Last raw get_gpio_states word, verbatim (commissioning + diagnostics)"),
            Field("flags",       "u8",  1, "HandSensorFlags bitset (generated enum is the single source)"),
            Field("miss_count",  "u8",  1, "Consecutive EMPTY readings from good replies (saturating)"),
        ],
    ),
    Message(
        "CanErrors", "CAN_ERRORS", "T2J", "STREAM",
        summary=(
            "CAN3 wire-error + fault-confinement counters, 1 Hz. These numbers were "
            "already computed on every 1 kHz service tick (can_buses.cpp "
            "poll_bus_errors / service_bus) and then DISCARDED to the USB serial "
            "console — can_buses.h said outright that they are 'NOT on the UDP "
            "uplink'. That is exactly why the 2026-07-29 CAN3 bus-health flap could "
            "not be root-caused from an 8 MB bag: the bag proved the bus was entering "
            "error-passive at 42.4 % duty but carried nothing that could say WHICH "
            "wire-error class was driving it, so layer 2 of that investigation "
            "(logbook/2026-07-29-can3-bus-health-flap-hand-sensor-poller.md) stayed "
            "open pending a serial-console bench session. This message closes that "
            "gap: it is the Jetson-side half of the discriminator table in that "
            "entry. Additive — no existing frame changes, so NO PROTOCOL_VERSION bump "
            "(the LegCmd / HandSensor precedent): an old Jetson ignores the unknown "
            "msg_type and a new Jetson renders never-seen as unknown. CAN3 "
            "(the Jugglebot core bus) ONLY — CAN1/CAN2 keep their serial-only "
            "counters until something needs them, and a per-bus array would triple "
            "the wire cost for two buses nobody is currently debugging. All counters "
            "are CUMULATIVE SINCE BOOT (u32, free-running; the consumer differences "
            "them) except the three live/derived bytes at the end. Read tec_inc_sum "
            "vs rec_inc_sum to attribute error pressure to TX vs RX even when the "
            "live counters decay between 1 Hz samples."),
        fields=[
            Field("ack_cnt",       "u32", 1, "ACKERR snapshots — TX un-ACKed (no other node received it)"),
            Field("crc_cnt",       "u32", 1, "CRCERR snapshots — RX CRC mismatch (noise / signal integrity)"),
            Field("form_cnt",      "u32", 1, "FRMERR snapshots — RX fixed-form field violated"),
            Field("stuff_cnt",     "u32", 1, "STFERR snapshots — RX >5 equal bits (noise / clocking)"),
            Field("bit0_cnt",      "u32", 1, "BIT0ERR snapshots — TX sent dominant, read back recessive"),
            Field("bit1_cnt",      "u32", 1, "BIT1ERR snapshots — TX sent recessive, read back dominant"),
            Field("err_tx_ctx",    "u32", 1, "Wire-error snapshots with ESR1.TX set (error fired while transmitting)"),
            Field("err_rx_ctx",    "u32", 1, "Wire-error snapshots with ESR1.RX set (error fired while receiving)"),
            Field("tec_inc_sum",   "u32", 1, "Sum of positive inter-tick TEC deltas — TX-side error PRESSURE (+8/error)"),
            Field("rec_inc_sum",   "u32", 1, "Sum of positive inter-tick REC deltas — RX-side error pressure (+1/error)"),
            Field("tx_gated",      "u32", 1, "TX attempts refused by the bus-partner presence gate"),
            Field("tec_live",      "u8",  1, "ECR TXERRCNT at the last service tick (>=128 => error-passive)"),
            Field("rec_live",      "u8",  1, "ECR RXERRCNT at the last service tick"),
            Field("flt_live",      "u8",  1, "Live ESR1 FLTCONF: 0 active / 1 passive / 2 bus-off (INSTANTANEOUS)"),
            Field("flt_sustained", "u8",  1, "1 => flt_live>=1 held >= CAN_PASSIVE_SUSTAIN_US, i.e. the command "
                                             "gate is actually refusing (classify_command_gate). The one bit that "
                                             "distinguishes a harmless transient from a real command outage."),
        ],
    ),
    Message(
        "BridgeTxDiag", "BRIDGE_TX_DIAG", "T2J", "STREAM",
        summary=(
            "CAN TX-path pressure per bus, 1 Hz. The per-stage hand_* "
            "attribution counters it also carried were removed at "
            "PROTOCOL_VERSION 7 (2026-09-11, skill-stack R1) with the "
            "HAND_TRAJ_CMD conduit they measured: there is no longer a "
            "request/ack hand dispatch to attribute — the hand is the 7th lane "
            "of the 2 ms interp tick and its health is the lane's own "
            "telemetry. The struct shrinking is itself the wire change the "
            "version bump announces. "
            "tx_deferred is named for what it measures, and the name is "
            "load-bearing: FlexCAN_T4::write(const CAN_message_t&) returns 1 or "
            "-1 and NEVER 0, and -1 means no TX mailbox was free so the frame was "
            "pushed into the 64-slot software txBuffer that the TX-complete ISR "
            "drains. A refused send is therefore a DEFERRAL of ~0.1-1 ms, not a "
            "drop. The two paths that "
            "genuinely LOSE a frame are (a) txBuffer overflow, where a 65th "
            "pending entry silently overwrites the oldest, and (b) the vendored "
            "events() TX drain, which writes one peeked frame into every free "
            "mailbox while popping one queue entry per mailbox; tx_q_hwm "
            "approaching 64 is the observable for (a). ALL THREE buses carry both "
            "fields — a deliberate contrast with CanErrors' CAN3-only choice, "
            "whose per-bus cost was 15 fields against these 2. "
            "All counters are CUMULATIVE SINCE "
            "BOOT (the consumer differences them) except tx_q_hwm_*, which are "
            "high-water marks. Unconditional 1 Hz from task_telem rather than "
            "on-change, for the same reason as CanErrors: an operator "
            "differencing an A/B needs a continuous baseline, and 'silence means "
            "healthy' is exactly the ambiguity that cost the 2026-07-29 "
            "investigation a session. Additive — no existing frame changes, so NO "
            "PROTOCOL_VERSION bump (the LegCmd / HandSensor precedent): an old "
            "Jetson ignores the unknown msg_type and a new Jetson renders "
            "never-seen as unknown."),
        fields=[
            Field("tx_deferred_jb",   "u32", 1, "Jugglebot bus: sends whose write() returned -1 (mailbox full → "
                                                "queued to the software txBuffer). NOT a drop — see the summary"),
            Field("tx_deferred_bb",   "u32", 1, "Ball Butler bus: same deferral count"),
            Field("tx_deferred_cone", "u32", 1, "Cone bus: same deferral count"),
            Field("tx_q_hwm_jb",      "u16", 1, "Jugglebot bus: peak software txBuffer occupancy, sampled at SEND "
                                                "instants inside the send critical section (max 64; at/near 64 ⇒ "
                                                "overwrite-loss occurred or is imminent)"),
            Field("tx_q_hwm_bb",      "u16", 1, "Ball Butler bus: same high-water mark"),
            Field("tx_q_hwm_cone",    "u16", 1, "Cone bus: same high-water mark"),
        ],
    ),
    Message(
        "BridgeIdentity", "BRIDGE_IDENTITY", "T2J", "STREAM",
        summary=(
            "Can-bridge firmware identity, 1 Hz. FW_VERSION existed only in the "
            "USB serial boot banner, so a Jetson session could not tell WHICH "
            "firmware answered it — the same silent-skew defect the Platform "
            "Teensy's identity block closed on 2026-07-27 "
            "(ros_ws/docs/platform_fw_version.md). fw_version is the ACTIONABLE "
            "field: the host compares it against "
            "teensy_link.rpc_args.EXPECTED_BRIDGE_FW_VERSION and logs "
            "BRIDGE_FW_CHECK on a skew — reported, never enforced. "
            "NOTE on protocol_version: it is self-description, NOT skew "
            "detection. A PROTOCOL_VERSION mismatch makes decode_frame reject "
            "EVERY frame in both directions (the 24608bb total-darkness failure), "
            "including this one, so this field can never report the mismatch it "
            "appears to be about; it documents what the running build was "
            "compiled against once the link decodes at all. Additive — no "
            "existing frame changes, so NO PROTOCOL_VERSION bump (the LegCmd / "
            "HandSensor precedent): an old Jetson ignores the unknown msg_type "
            "and a new Jetson renders never-seen as unknown."),
        fields=[
            Field("fw_version",       "u16", 1, "canbridge_config.h FW_VERSION of the running build"),
            Field("protocol_version", "u8",  1, "PROTOCOL_VERSION the running build was compiled against "
                                                "(self-description — a mismatch makes this frame undecodable)"),
            Field("ctrl_jugglebot",   "u8",  1, "FW 57: FlexCAN controller number (1..3) the Jugglebot core bus "
                                                "runs on, from the can_bus.bridge_roles table the build was generated with"),
            Field("ctrl_ball_butler", "u8",  1, "FW 57: FlexCAN controller number (1..3) of the Ball Butler bus"),
            Field("ctrl_wave_camera", "u8",  1, "FW 57: FlexCAN controller number (1..3) of the third bus (Wave camera)"),
        ],
    ),
    Message(
        "ClockDiag", "CLOCK_DIAG", "T2J", "STREAM",
        summary=(
            "ONE SAMPLE PER ACCEPTED TIME-OF-DAY ANCHOR (~30 s steady state, "
            "500 ms during the pre-first-anchor fast retry), carrying the "
            "wall-clock discipline state that time_base.cpp::set_wall_anchor "
            "has always computed and then DISCARDED, plus the 500 Hz interp "
            "ladder's fallback-mode occupancy over the window since the "
            "previous emit. Built for "
            "'plans/archived/bridge-temporal-trustworthiness.md' P1 (arc closed 2026-08-15, "
            "logbook/2026-08-15-fw14-validated-arc-closed.md); it is the raw "
            "material the clock plan's "
            "Phase 1 needs before the servo in "
            "plans/active/bridge-clock-frequency-discipline.md is touched — "
            "the ACTUAL crystal ppm, its thermal coefficient, and the "
            "RTT-jitter floor that sets the achievable Kp/Ki — and the "
            "occupancy half closes the two remaining telemetry gaps named in "
            "the Addendum to logbook/2026-07-18-teensy-uptime-tracking-"
            "degradation.md (recover-slew and extrapolation-mode occupancy "
            "were not uplinked at all). "
            "WHY THE TWO HALVES SHARE A FRAME: they are read together. The "
            "question is whether a session's growing command lag is the "
            "transport (rtt_us climbing), the clock (err_us / freq_ppb "
            "wandering) or the interp ladder falling back to extrapolation — "
            "and a single frame makes those three answers simultaneous by "
            "construction rather than by a join across two cadences. "
            "SELF-CONTAINED BY DESIGN: every derived quantity here can be "
            "re-derived by the consumer from the raw fields on the same "
            "sample (measured offset = jetson_wall_us - t_local_us; "
            "freq_ppb = 1e9 * delta(measured offset) / dt_local_us), so a "
            "firmware arithmetic bug is falsifiable from a bag instead of "
            "having to be trusted. "
            "THE X-AXIS IS t_local_us (micros64, the raw crystal), NOT a wall "
            "stamp: the wall clock is the quantity under measurement and it "
            "STEPS, so stamping these samples with now_wall_us() would fold "
            "the measurand into its own time base. That is also why the frame "
            "needs no header timestamp from the host. "
            "Additive — no existing frame changes, so NO PROTOCOL_VERSION "
            "bump (the LegCmd / HandSensor / BridgeTxDiag precedent): an old "
            "Jetson ignores the unknown msg_type and a new Jetson renders "
            "never-seen as unknown. An FW 10 board never sends this frame, so "
            "its consumer surface must read EMPTY, never error."),
        fields=[
            Field("t_local_us",    "u64", 1,
                  "micros64() captured inside set_wall_anchor at this anchor. The pure-crystal "
                  "monotonic x-axis for every fit made from these samples — see the summary. "
                  "Also the epoch reference: measured offset = jetson_wall_us - t_local_us"),
            Field("jetson_wall_us", "u64", 1,
                  "The anchor value ACTUALLY APPLIED, i.e. the Jetson's stamp already advanced by "
                  "rtt/2 (time_sync_master.cpp::on_tod_response). Carried raw rather than as a "
                  "pre-computed offset so (a) the consumer derives the measured offset itself and "
                  "(b) the anchor can be cross-referenced against the Jetson's own bag clock, "
                  "which is what makes the one-way-delay asymmetry of the plan's coupling section "
                  "checkable at all"),
            Field("dt_local_us",   "u32", 1,
                  "micros64() elapsed since the PREVIOUS accepted anchor (0 on the first). The "
                  "denominator of freq_ppb, carried so the estimate is re-derivable AND so its "
                  "precision is visible: measurement noise is ~RTT-jitter, so implied-ppb noise "
                  "scales as 1/dt and a 500 ms fast-retry interval is orders of magnitude noisier "
                  "than a 30 s steady-state one. Consumers filter on this. Saturates at UINT32_MAX "
                  "(~71.6 min), and a saturating interval also clears FREQ_VALID"),
            Field("rtt_us",        "u32", 1,
                  "Round-trip of the TOD exchange that produced this anchor (micros64() at receipt "
                  "minus at send). THE shared discriminator of the arc: RTT growing with bridge "
                  "uptime implicates the UDP transport for the command-latency half AND invalidates "
                  "the rtt/2 symmetry assumption this very anchor rests on. Also the input to the "
                  "min-RTT anchor gating the clock plan's Phase 4 adds — the least-queued "
                  "round-trip is the most symmetric one"),
            Field("err_us",        "i32", 1,
                  "The offset error BEFORE this anchor was applied: (measured offset) - (offset the "
                  "servo was already holding). This is the `diff` set_wall_anchor computes on every "
                  "anchor and throws away, and it is the phase error a type-2 servo would act on. "
                  "i32 is provably wide enough on the branch that matters: the slew branch is "
                  "entered only when |diff| <= TIME_STEP_THRESHOLD_US (20 ms). On a STEP it "
                  "saturates at INT32_MIN/MAX (+-~35 min) — read STEPPED before reading a large "
                  "value. 0 with FIRST_ANCHOR set means no prior offset existed"),
            Field("freq_ppb",      "i32", 1,
                  "Implied fractional frequency error of the bridge crystal against the Jetson over "
                  "the interval since the previous anchor, in parts per BILLION: "
                  "1e9 * (measured offset now - measured offset then) / dt_local_us. Computed from "
                  "consecutive MEASUREMENTS, not from the servo's slewed state, so it is open-loop "
                  "with respect to the IIR and reports the crystal rather than the filter's "
                  "response. ppb not ppm because the interesting range is single-digit-to-tens of "
                  "ppm and a ppm integer would quantise the whole signal away. VALID ONLY when "
                  "FREQ_VALID is set; 0 otherwise, and that 0 is NO SAMPLE (see ClockDiagFlags)"),
            Field("anchor_seq",    "u32", 1,
                  "Count of accepted anchors since boot (1 on the first). This frame is emitted "
                  "once per anchor with no retransmission on a lossy transport, so without a "
                  "sequence a silently dropped sample would corrupt every interval-based "
                  "conclusion drawn downstream while looking like clean data. It is also the "
                  "de-duplication key for any consumer that re-renders the latest sample"),
            Field("interp_ticks",  "u32", 1,
                  "500 Hz interp ISR ticks in the window since the previous CLOCK_DIAG emit. THE "
                  "DENOMINATOR: the two occupancy counters below are duty cycles, and the window "
                  "length is NOT a constant (30 s steady state, 500 ms during fast retry, wider "
                  "still if a frame was lost), so a raw count without this is uninterpretable. "
                  "Doubles as a tick-loss detector — it should equal 500 * window_seconds, and a "
                  "shortfall is ISR starvation that interp_deadline_misses on the PROFILE frame "
                  "counts a different way. Counts EVERY tick including the ones that return early "
                  "(deferred stow, or before the first setpoint is latched); on an armed session "
                  "streaming setpoints those are zero"),
            Field("recover_slew_ticks", "u32", 1,
                  "Ticks in this window in which the re-enable recovery slew (leg_interp.cpp "
                  "s_recover_slewing, the 2026-07-11 clear-errors-jolt ramp) actually OVERRODE the "
                  "streamed command. Counted at the override, not at the flag, so a slew that is "
                  "armed but held (the cold-start carve-out, where the ramp is pinned to the live "
                  "encoder and skipped) does not inflate the number — the question the counter "
                  "exists to answer is how often the emitted command came from the ramp instead of "
                  "the trajectory"),
            Field("extrap_ticks",  "u32", 1,
                  "Ticks in this window that took the Mode-2 cubic-Taylor EXTRAPOLATION branch, "
                  "i.e. no u1 knot was available and the ladder ran open-loop off the last one. "
                  "This is the discriminator for 'the response shape also slows': a session whose "
                  "extrapolation occupancy rises is one whose setpoint stream is arriving late or "
                  "sparse at the Teensy, which is a different fault from the same lag appearing "
                  "with the ladder fully fed"),
            Field("flags",         "u8",  1,
                  "ClockDiagFlags bitfield: STEPPED / FIRST_ANCHOR / FREQ_VALID. Read this BEFORE "
                  "err_us or freq_ppb"),
        ],
    ),
    Message(
        "CacheDiag", "CACHE_DIAG", "T2J", "STREAM",
        summary=(
            "ENCODER-CACHE FRESHNESS CENSUS, 1 Hz. The confirmation instrument "
            "for the surviving question of "
            "logbook/2026-07-18-teensy-uptime-tracking-degradation.md. "
            "The S1 experiment (2026-08-12) localized the uptime command-latency "
            "drift to the Teensy: at 63 h of bridge uptime the end-to-end leg lag "
            "is 290-340 ms with the leg_interp lead clamp pinning the executed "
            "command at fb+MAX_LEAD_REV for 44-74 % of ticks (5.8 % on a fresh "
            "boot), while udp_rtt_us is flat at 1-3 ms, interp_deadline_misses is "
            "0, the heap is flat and CAN throughput is flat. Setpoints therefore "
            "ARRIVE on time and the ladder EXECUTES on time — so either the leg "
            "genuinely trails, or the `fb` the lead clamp measures against "
            "(axes[i].pos_rev, written by can_buses.cpp decode_into_cache on each "
            "ODrive get_encoder_estimate frame) is STALE and the clamp is pinning "
            "the command to a position the leg left hundreds of milliseconds ago. "
            "TODAY'S TELEMETRY CANNOT TELL THOSE APART: /robot_state and "
            "/leg_cmd_executed both read that same cache, so a stale cache moves "
            "both together and looks exactly like a real lag. This frame measures "
            "the cache's freshness DIRECTLY, which is the one observable that "
            "separates them. "
            "WHAT NOMINAL LOOKS LIKE: the ODrive broadcasts get_encoder_estimate "
            "per axis continuously, so age_min_us should sit near 0 and "
            "age_max_us near one broadcast period (a few ms) FOREVER, at any "
            "uptime. age_min_us is the headline: it is a FLOOR, and a floor "
            "cannot be produced by jitter, scheduling or sampling luck - only by "
            "the cache actually not being written. A floor that grows with uptime "
            "confirms the stale-cache mechanism; a floor that stays at the "
            "broadcast period while the lag grows REFUTES it and sends the hunt "
            "to the ODrive's own position loop. "
            "SAMPLED FROM TASK CONTEXT, NOT THE ISR (telemetry.cpp "
            "cache_diag_uplink_step, on task_telem at TELEM_RATE_HZ): the age is "
            "read through axis_state.h's existing snapshot_pos_vel seqlock, the "
            "same reader send_telemetry already uses for this triple at the same "
            "rate, so the census adds ZERO work to the 500 Hz interp ISR and "
            "opens no new IRQ-off window. Every accumulator behind this frame is "
            "written and read by that one task, so there is no cross-context "
            "counter to get wrong. "
            "WHY A PER-AXIS FRAME COUNTER SITS BESIDE THE AGES (enc_frames, added "
            "2026-08-12). The S1 bag forensics found the per-axis cache VALUE "
            "stalling for 30-500 ms in a fat tail — 9-18 % of refresh intervals "
            "> 30 ms on an aged bridge against 4.3 % fresh — while every "
            "AGGREGATE CAN RX counter stayed flat and the uplink cadence stayed "
            "perfect. That is not a contradiction: an aggregate cannot see ONE "
            "axis of seven go quiet, because the other six keep the total moving. "
            "So the aggregates could observe the stall's consequence and never "
            "its cause, and one question stayed open — did the ODrive pause "
            "broadcasting that axis, or did the frame arrive and the cache not "
            "update? enc_frames answers it directly, and the two answers have "
            "different owners. "
            "The RX-ring fields are the other half: depth_hwm and cap_hits have "
            "been computed on every 1 kHz service tick since the 2026-06-04 "
            "drain-to-empty fix (can_buses.cpp service_bus, CAN_RX_DRAIN_BUDGET) "
            "and were NEVER uplinked — CanErrors 0x8C deliberately carries only "
            "wire-error and fault-confinement fields. They are the direct witness "
            "of the one mechanism that could starve the cache from inside the "
            "bridge, and cap_hits is the documented overflow PRECURSOR that must "
            "stay 0. "
            "Additive — no existing frame changes, so NO PROTOCOL_VERSION bump "
            "(the LegCmd / HandSensor / BridgeTxDiag / ClockDiag precedent): an "
            "old Jetson ignores the unknown msg_type and a new Jetson renders "
            "never-seen as unknown. An FW <= 11 board never sends this frame, so "
            "its consumer surface must read EMPTY, never error. "
            "INSTRUMENTATION ONLY: nothing in the firmware reads any field or "
            "accumulator introduced for this frame, so a wrong value here cannot "
            "move a leg."),
        fields=[
            Field("t_local_us",     "u64", 1,
                  "micros64() at the emit instant — the pure-crystal monotonic clock, never the "
                  "steppable wall (time_base.h's clock-discipline invariant). This IS the bridge's "
                  "power-on uptime, which is the independent variable of the whole investigation, so "
                  "carrying it makes every sample self-locating without a join against /link_status "
                  "uptime_ms. Also the x-axis every age fit is plotted against"),
            Field("age_min_us",     "u32", 7,
                  "THE HEADLINE. Per-axis MINIMUM encoder-cache age over the window just closed, in "
                  "microseconds: min over the window of (micros64() at sample - axes[i].pos_timestamp_us). "
                  "Indices 0-5 are the legs, 6 is the HAND (the hand path shares this cache, and its "
                  "dispatch shift tracked the same uptime curve — 2026-07-28 anomaly-fixes sitting). "
                  "A MINIMUM rather than an instantaneous read because the quantity under test is a "
                  "FLOOR: between two encoder frames the age ramps 0 -> one broadcast period, so any "
                  "single read is a uniform sample of that ramp, whereas the minimum over ~100 reads "
                  "is the floor itself and cannot be explained by sampling luck. Nominal is near 0; "
                  "a floor of hundreds of ms is a cache that is not being written. Saturates at "
                  "UINT32_MAX (~71.6 min) rather than wrapping — a wrapped age would read as a small, "
                  "healthy number, which is the one failure this frame must never produce. An axis "
                  "whose bit is clear in seen_mask has never been cached at all and reads the "
                  "saturation rail; read seen_mask FIRST"),
            Field("age_max_us",     "u32", 7,
                  "Per-axis MAXIMUM cache age over the same window, same units and same saturation. "
                  "The burst detector, and the pair that makes the mechanism legible: min and max both "
                  "rising = the cache has a growing floor (staleness); min flat at ~0 with max rising = "
                  "the broadcast has GAPS but recovers, a different fault with a different owner. "
                  "It also recovers the per-axis frame RATE without touching the CAN RX decode path: "
                  "with the cache written every broadcast, max is one broadcast period, so a rate "
                  "collapse shows up here — though enc_frames below is the direct, unambiguous "
                  "witness of that and is what a stall analysis should read"),
            Field("enc_frames",     "u32", 7,
                  "Per-axis get_encoder_estimate frames DECODED AND CACHED, CUMULATIVE SINCE BOOT "
                  "(the consumer differences two samples — the BridgeTxDiag census idiom). Same "
                  "indexing as the age arrays: 0-5 legs, 6 hand. "
                  "THE SPLIT THIS EXISTS TO MAKE. The 2026-08-12 S1 bag forensics found the per-axis "
                  "cache VALUE stalling for 30-500 ms in a fat tail (9-18 % of refresh intervals "
                  "> 30 ms on an aged bridge against 4.3 % fresh) while every AGGREGATE CAN RX "
                  "counter stayed flat and the uplink cadence stayed perfect. An aggregate CANNOT "
                  "see one axis of seven go quiet — the other six keep the total moving — which is "
                  "why the existing counters could observe the stall's consequence and never its "
                  "cause. Read against a stall window: the counter STILL ADVANCING means frames "
                  "arrived and the decode ran, so the frozen value came in over the wire (an ODrive "
                  "sending a stale estimate) rather than being lost on the way in; the counter "
                  "PAUSED means nothing arrived for that axis, and the fault is upstream — the "
                  "ODrive's broadcast scheduler or a per-axis loss on the bus. Those are different "
                  "faults with different owners and no other field separates them. "
                  "Incremented AFTER write_pos_vel() in can_buses.cpp decode_into_cache, so the "
                  "invariant is one-directional and load-bearing: enc_frames[i] advanced ⇒ that "
                  "axis's cache write COMPLETED. A stalled value against an advancing counter "
                  "therefore places the fault at or above that line, never below it. "
                  "Unlike the ages, 0 here is a MEASUREMENT (that axis received nothing this "
                  "window), not a missing one — so the seen_mask 'n/a' discipline deliberately does "
                  "NOT extend to this field. u32 wraps at ~4.3e9 frames, i.e. ~182 days at the "
                  "~272 frames/s/axis broadcast rate, and unsigned differencing is wrap-correct"),
            Field("hb_frames",      "u32", 7,
                  "Per-axis ODrive HEARTBEAT frames decoded, CUMULATIVE SINCE BOOT (difference two "
                  "samples, the same census idiom as enc_frames above; same indexing, 0-5 legs, 6 hand). "
                  "THE SPLIT THIS EXISTS TO MAKE (2026-09-15). CAN_BUS_DOWN tripped twice on a bus with "
                  "0 wire errors, ring leak 0, ~1950 frames/s RX and a worst per-axis ENCODER age of "
                  "95 ms - i.e. enc_frames proved the 100 Hz stream healthy on every axis while the "
                  "10 Hz heartbeat, the ONLY stream the fatal predicate then read, had apparently gone "
                  "> 2 s silent on one of them. There was no counter for it, so the forensics could not "
                  "even establish which leg, let alone whether the heartbeats were never sent (ODrive TX "
                  "mailbox starvation under 62 % bus load - it DROPS rather than queues) or never "
                  "received. Read against a suspected window: hb_frames pausing while enc_frames for the "
                  "same axis advances is the signature of per-stream loss inside one node, which is a "
                  "different fault with a different owner than a bus or bridge problem. Incremented in "
                  "can_buses.cpp decode_into_cache's heartbeat case; nominal is 10/s/axis. Note the "
                  "fatal watchdog no longer reads this stream at all (FW 23) - it is pure diagnostics"),
            Field("seq",            "u32", 1,
                  "Emitted-frame counter since boot (1 on the first). This frame is one-shot per "
                  "window on a lossy transport with no retransmission, so without a sequence a "
                  "silently dropped sample would join two windows into one and inflate an age_max "
                  "while looking like clean data. Also the de-duplication key for a latest-value "
                  "consumer"),
            Field("window_us",      "u32", 1,
                  "micros64() elapsed since the previous emit (0 on the FIRST frame, where no window "
                  "exists). The honest window length: nominal 1 000 000, and a longer one means "
                  "task_telem was delayed — which would itself be a finding on a box whose command "
                  "latency is under investigation. Saturates at UINT32_MAX (~71.6 min)"),
            Field("rx_cap_hits_jb", "u32", 1,
                  "Jugglebot bus (ROLE, not controller number — the jugglebot/cone controllers are "
                  "swapped in the current operating config, can_buses.cpp): service ticks on which the "
                  "per-tick CAN_RX_DRAIN_BUDGET (32) bound with frames STILL QUEUED. can_buses.h calls "
                  "this the overflow PRECURSOR and says it must stay 0. This is the residual-pressure "
                  "witness for the FlexCAN_T4 one-frame-per-events() staleness bug fixed on 2026-06-04 "
                  "by the drain-to-empty loop: nonzero means the fix's budget is now the binding "
                  "constraint, and a value that GROWS with uptime is a bridge-internal path to a stale "
                  "cache. CUMULATIVE SINCE BOOT — the consumer differences two samples"),
            Field("rx_cap_hits_bb",   "u32", 1, "Ball Butler bus: same budget-bound tick count, cumulative"),
            Field("rx_cap_hits_cone", "u32", 1, "Cone bus: same budget-bound tick count, cumulative"),
            Field("decode_short",     "u32", 1,
                  "Jugglebot-bus frames that ARRIVED and were then DISCARDED by the decode because the "
                  "DLC was short (< 8). Carried because it is the only counter that distinguishes "
                  "'no encoder data arriving' from 'encoder data arriving and being thrown away' — the "
                  "second is a stale-cache mechanism that every other field here would render as "
                  "silence. Computed since the 2026-07-05 marginal-CAN3 work, never uplinked. "
                  "CUMULATIVE SINCE BOOT"),
            Field("decode_bad_axis",  "u32", 1,
                  "Same, for frames whose decoded node id was >= NUM_AXES. Cumulative since boot"),
            Field("rx_depth_hwm_jb",  "u16", 1,
                  "Jugglebot bus: peak rxBuffer occupancy observed at a service tick since boot (cap "
                  "256). A HIGH-WATER MARK, not a counter — it never decreases, so it is read as a "
                  "level and not differenced. can_buses.h: single digits in health, climbing toward "
                  "256 means task_can_rx is being starved. Paired with cap_hits it separates 'the "
                  "backlog got deep' from 'the drain gave up with work left'"),
            Field("rx_depth_hwm_bb",   "u16", 1, "Ball Butler bus: same high-water mark"),
            Field("rx_depth_hwm_cone", "u16", 1, "Cone bus: same high-water mark"),
            Field("samples",           "u16", 1,
                  "Telemetry ticks in this window — nominally TELEM_RATE_HZ (100 in the production "
                  "build, 250 in BENCH_SYSID_BUILD), and 1 on the first frame, which closes a "
                  "zero-length window. An UPPER BOUND on any axis's fold count: an axis first seen "
                  "mid-window, or never seen (its rail-painted extrema), folded fewer or zero. "
                  "The denominator that makes the extrema interpretable — a min over 100 samples is a "
                  "floor, a min over 2 is an anecdote — and an independent task_telem starvation "
                  "detector: samples well below window_us x TELEM_RATE_HZ / 1e6 means the telemetry "
                  "task itself was late, which would bias the extrema toward the ramp's low end. "
                  "Saturates rather than wrapping"),
            Field("seen_mask",         "u8",  1,
                  "Bit i set = axis i's pos_timestamp_us was nonzero during this window, i.e. an "
                  "encoder frame has EVER been cached for it. READ THIS BEFORE THE AGES: an absent "
                  "axis (the single-leg bench rig, a dark hand ODrive) has age_min == age_max == the "
                  "saturation rail, which is honest but indistinguishable from a catastrophically "
                  "stale cache. One byte closes that ambiguity at the source instead of asking every "
                  "consumer to cross-reference the heartbeat mask on another frame"),
        ],
    ),
    Message(
        "RingDiag", "RING_DIAG", "T2J", "STREAM",
        summary=(
            "CAN RX-RING TRUE-OCCUPANCY CENSUS, 1 Hz. The CONVICTION INSTRUMENT for the "
            "FlexCAN_T4 `_available` leak — the surviving candidate mechanism of the "
            "bridge-temporal arc after S2 (2026-08-13) killed the cache-AGE hypothesis. "
            "THE DEFECT (assembly-verified 2026-08-14, recorded in "
            "Teensy_code_canbridge/lib/FlexCAN_T4/PROVENANCE.md): FlexCAN_T4::events() pops "
            "the RX ring BEFORE its NVIC_DISABLE_IRQ guard, and Circular_Buffer's "
            "`_available` is read-modify-written non-atomically by BOTH the CAN ISR "
            "(increment, on push) and that unguarded task-side pop (decrement). The race is "
            "ONE-DIRECTIONAL — the ISR preempts the task, never the reverse — so ISR "
            "increments get swallowed and `_available` monotonically UNDER-counts. The "
            "bridge's drain loop (can_buses.cpp service_bus: do { events(); } while "
            "(++n < 32 && rx_remaining)) exits when `_available` reads 0 while the TRUE "
            "occupancy is still D > 0; from then on every frame it delivers is D frames "
            "old. D ratchets with uptime and caps at one ring depth, 256 slots ~= 114-135 ms "
            "at jugglebot-bus rates — which is the right order of magnitude for the "
            "290-340 ms end-to-end lag S1 measured at 63 h, and for the ~100-150 ms "
            "per-axis telemetry freezes S2 measured directly. "
            "WHY THIS FRAME HAS TO EXIST AT ALL: `getRXQueueCount()` returns `_available`, "
            "so the depth_hwm and cap_hits counters the bridge already keeps are computed "
            "from the very number the race corrupts. They are blind to this failure BY "
            "CONSTRUCTION and would read perfectly healthy through a fully-leaked ring. "
            "THE SINGLE NUMBER THAT CONVICTS is `true_depth_jb - avail_reported_jb`, "
            "sampled at the same instant, immediately AFTER the drain loop has run to "
            "completion: at that moment `_available` is 0 by definition (that is why the "
            "loop exited), so the residual true depth IS the leak. Nominal is 0 forever, at "
            "any uptime. Anything else, growing with uptime, is the mechanism. "
            "leak_hwm_* is the same quantity maximised over EVERY 1 kHz service tick since "
            "boot, so the verdict does not depend on the 1 Hz sample landing luckily. "
            "THE TWO CROSS-CHECKS, both on the jugglebot bus, both causal rather than "
            "correlational: (1) lag_now_us measures the delivery lag DIRECTLY from the "
            "FlexCAN hardware capture timestamp, which is stamped at frame reception and is "
            "therefore immune to whatever happens in the ring afterwards — immune to the RING, "
            "note, but NOT to that capture clock's own rate error against micros64(), measured "
            "2026-08-15 at a load-dependent 230 ppm idle to 580-670 ppm streaming, which is why "
            "the row to trend is lag_now_corrected_us and not this one, and why even that row is "
            "a growth channel rather than an absolute lag (see lag_now_us below); (2) "
            "sdo_rtt_min_us measures a real round trip over the same bus (the hand "
            "ball-sensor poll), whose floor must grow by exactly the ring delay. A ring leak "
            "of D predicts all three moving together by the same amount; a bus-level or "
            "ODrive-level fault does not. "
            "INSTRUMENTATION ONLY, AND THE LEAK IS DELIBERATELY NOT FIXED IN THIS FIRMWARE. "
            "Nothing in the bridge reads any field or accumulator introduced for this frame, "
            "so a wrong value here cannot move a leg; and the fix waits on the occupancy "
            "number so it can be judged against a measurement instead of a theory. "
            "Additive — no existing frame changes, so NO PROTOCOL_VERSION bump (the LegCmd / "
            "HandSensor / BridgeTxDiag / ClockDiag / CacheDiag precedent): an old Jetson "
            "ignores the unknown msg_type and a new Jetson renders never-seen as unknown. An "
            "FW <= 12 board never sends this frame, so its consumer surface must read EMPTY, "
            "never error."),
        fields=[
            Field("t_local_us",          "u64", 1,
                  "micros64() at the emit instant — the pure-crystal monotonic clock, never the "
                  "steppable wall (time_base.h's clock-discipline invariant). This IS the bridge's "
                  "power-on uptime, which is the independent variable of the entire arc: the leak "
                  "RATCHETS, so every field here is read as a function of this one. Carrying it "
                  "makes each sample self-locating without a join against /link_status uptime_ms"),
            Field("fifo_overflows_jb",   "u32", 1,
                  "Jugglebot bus (ROLE, not controller number — jugglebot/cone are swapped in the "
                  "current operating config, can_buses.cpp): hardware FIFO OVERFLOW events "
                  "(FlexCAN IFLAG1 bit 7), cumulative since boot. A frame LOST inside the "
                  "peripheral, upstream of the software ring and therefore upstream of every other "
                  "counter the bridge keeps — the one RX loss path that no existing telemetry can "
                  "see. Upstream FlexCAN_T4 clears this flag in the ISR and records nothing; the "
                  "vendored copy counts it at the clear site (PROVENANCE.md patch P2), in ISR "
                  "context, so unlike the `_available` counters it is EXACT and race-free. Nonzero "
                  "means the drain is not keeping up at the peripheral, which is a different and "
                  "worse failure than the ring leak: leaked frames are merely LATE, overflowed "
                  "frames are GONE. Must be 0"),
            Field("fifo_overflows_bb",   "u32", 1, "Ball Butler bus: same hardware-FIFO overflow count, cumulative"),
            Field("fifo_overflows_cone", "u32", 1, "Cone bus: same hardware-FIFO overflow count, cumulative"),
            Field("fifo_warns_jb",       "u32", 1,
                  "Jugglebot bus: hardware FIFO WARNING events (IFLAG1 bit 6 — the FIFO reached its "
                  "almost-full mark), cumulative since boot. The PRECURSOR to fifo_overflows above, "
                  "and carried for the same reason cap_hits is carried beside depth_hwm: it "
                  "separates 'the peripheral got close' from 'the peripheral lost a frame', which "
                  "are different points on the same failure and want different responses. Also the "
                  "only field here that can rise while the software ring still looks perfectly "
                  "drained, because it reports pressure UPSTREAM of the ring"),
            Field("fifo_warns_bb",       "u32", 1, "Ball Butler bus: same FIFO warning count, cumulative"),
            Field("fifo_warns_cone",     "u32", 1, "Cone bus: same FIFO warning count, cumulative"),
            Field("probe_ticks",         "u32", 1,
                  "Service ticks probed during THIS window (not cumulative), i.e. how many "
                  "post-drain occupancy samples the leak_hwm / true_depth_hwm extrema were reduced "
                  "from. Nominally ~1000 at the 1 kHz task_can_rx rate. The denominator that makes "
                  "a high-water mark interpretable — a maximum over 1000 samples is a finding, a "
                  "maximum over 3 is an anecdote — and an independent task_can_rx starvation "
                  "detector: a count far below window_us/1000 means the RX task itself was late, "
                  "which on this box would be a finding in its own right and would also mean the "
                  "ring had longer than usual to accumulate between drains"),
            Field("lag_now_us",          "i32", 1,
                  "JUGGLEBOT DELIVERY LAG at the last frame folded this window, microseconds, "
                  "RELATIVE TO THE FIRST FRAME AFTER SEEDING. Read flags.LAG_SEEDED FIRST. "
                  "HOW IT IS MEASURED. CAN_message_t.timestamp is the FlexCAN free-running timer "
                  "captured BY HARDWARE at frame reception (1 us/tick at 1 Mbit), so it is immune "
                  "to everything that happens to the frame afterwards — including sitting in a "
                  "leaked ring. It is only 16 bits, wrapping every 65.536 ms, so a naive "
                  "now-minus-timestamp is ambiguous. Instead the decode path accumulates "
                  "(uint16_t)(ts - ts_prev) into a 64-bit per-bus ARRIVAL CLOCK: delivery is "
                  "FIFO-ordered and inter-delivery gaps are ~0.45 ms at the jugglebot bus's "
                  "~2240 frames/s, so the unwrap is safe by a factor of ~100, and the one case "
                  "where it would not be (a real gap approaching the wrap) is detected and forces "
                  "a reseed rather than a silent corruption. This field is then "
                  "(micros64_now - micros64_at_seed) - (arrival_clock - arrival_clock_at_seed), "
                  "which telescopes EXACTLY to (delivery lag now) - (delivery lag at seed). "
                  "WHY THIS FORMULATION AND NOT THE PER-WINDOW DIVERGENCE. The alternative — "
                  "differencing capture-span against decode-span within each window — measures the "
                  "leak's RATE, and the estimated ratchet is ~40 ms/h, i.e. ~11 us per 1 s window: "
                  "below the sampling noise of a single window and indistinguishable from jitter. "
                  "This formulation INTEGRATES that same rate instead, so the ratchet appears as an "
                  "unmistakable ramp of tens of ms per hour. (The rate form is still recoverable "
                  "host-side from cap_span_us below, so nothing is lost by choosing the integral.) "
                  "THE ABSOLUTE VALUE HAS A BOOT-TIME OFFSET and is NOT the delivery lag: the "
                  "reference is whatever the lag happened to be at the seed instant. A fresh-boot "
                  "soak supplies that zero. THE TREND IS THE MEASUREMENT — BUT THE RAW TREND IS "
                  "NOT THE LEAK ALONE. Measured 2026-08-15 on FW 14 with leak == 0 on every bus, "
                  "this integral STILL ramps, at 229-323 us/s across four bags, because the "
                  "FlexCAN capture clock runs SLOW against micros64() at a LOAD-DEPENDENT rate: "
                  "~230 ppm with no setpoint stream, ~580-670 ppm while streaming, reverting "
                  "within a second of the stream stopping. The ratio cap_span_us/window_us "
                  "predicts the observed slope to better than 1 % in every bag (0.999761 -> "
                  "238.6 us/s predicted vs 238.8 measured; 0.999708 -> 292.2 vs 293.1; 0.999771 "
                  "-> 228.8 vs 229.0; 0.999678 -> 322.2 vs 323.2) — the two clocks in this very "
                  "frame are what convict the artefact. "
                  "PER-SECOND AND PER-FRAME ARE THE SAME NORMALISATION HERE, so do not read the "
                  "per-frame form as evidence of a per-frame mechanism: jb_lag_fold folds "
                  "jugglebot-bus RX frames (ODrive broadcast traffic, steady at ~1950/s), while "
                  "the 500 Hz setpoint stream is TX and is never folded, so the fold rate is "
                  "LOAD-INVARIANT at ~1950 frames/window in every bag, idle or streaming. ppm and "
                  "us-per-frame therefore rise by the identical factor (x2.46 and x2.47 between "
                  "an idle and a streaming bag). Representative: bag 10-06-14 (no stream) "
                  "236.8 ppm / 0.1215 us-per-frame at 1946-1985 frames/window; bag 10-08-06 "
                  "(streaming) 581.7 ppm / 0.3000 us-per-frame at 1864-1989 frames/window. "
                  "WHY bus load changes the capture clock's rate against micros64() at all is "
                  "UNEXPLAINED; the separate-dividers story below accounts for a constant ratio, "
                  "not a load-varying one. "
                  "Three consequences. (1) THE ABSOLUTE VALUE IS (time since the last reseed) x "
                  "that rate, and must NOT be read as a delivery lag. (2) A ramp here is NOT by "
                  "itself evidence of a leak: S3's '151-183 ms creeping ~0.35 ms/s' was this same "
                  "artefact (0.35 ms/s = 350 ppm) and its proximity to the true ~130 ms ring "
                  "delay was a coincidence — the ring's 135 ms one-lap physical cap is the sanity "
                  "bound this field can and did exceed while true_depth reported the ring empty. "
                  "(3) READ THE CORRECTED ROW. teensy_bridge_node's LagClockNormalizer "
                  "re-estimates the rate CONTINUOUSLY from ring-certified-clean windows "
                  "(abstaining on a leaking plant, where calibrating against the leak would be a "
                  "tautology — and continuously because a single rate pooled across a load "
                  "transition under-corrects by ~350 ppm) and publishes lag_now_corrected_us on "
                  "/ring_diag beside this raw value, with its calibration "
                  "(lag_corr_rate_us_per_frame, lag_corr_rate_ppm, lag_corr_windows) alongside so "
                  "the correction is auditable from the bag alone. Even corrected, that row is a "
                  "GROWTH/DELTA channel since the last reseed, never an absolute lag; leak_* "
                  "above remains the absolute-occupancy channel. This field itself is published "
                  "RAW and unchanged. "
                  "SIGNED because the FlexCAN timer and micros64() are separate dividers off the "
                  "same crystal, so a rate ratio can drift this either way; the measured sign is "
                  "POSITIVE (capture clock slow), and a fresh-boot soak at a FIXED bus load "
                  "measures the artefact as a straight line where the leak is a ratchet"),
            Field("lag_hwm_us",          "i32", 1,
                  "Maximum lag_now_us observed since the last seed (NOT since boot — a reseed "
                  "resets it, because after a reseed the two are not measured against the same "
                  "reference and a max across that boundary would be meaningless). The tail "
                  "detector for the ~100-150 ms per-axis freezes S2 measured: those are far shorter "
                  "than a 1 s window, so an instantaneous end-of-window read can miss every one of "
                  "them while the high-water mark cannot"),
            Field("cap_span_us",         "u32", 1,
                  "Arrival-clock advance across THIS window: the sum of the unwrapped inter-frame "
                  "CAPTURE intervals folded since the previous emit. Its counterpart is window_us, "
                  "the same interval measured in DECODE time, and the difference between the two is "
                  "the per-window lag divergence — the rate formulation named in lag_now_us above. "
                  "Carried despite being derivable from consecutive lag_now_us values because that "
                  "derivation silently breaks across a DROPPED UPLINK FRAME or a reseed, whereas "
                  "this one is self-contained within the window it describes. Four bytes to make "
                  "each sample independently interpretable. 0 with LAG_SEEDED clear"),
            Field("lag_frames",          "u32", 1,
                  "Jugglebot frames folded into the arrival clock during THIS window (not "
                  "cumulative). Nominally ~2240. The denominator for cap_span_us, and the field "
                  "that distinguishes 'lag_now_us did not move' from 'nothing arrived to move it' "
                  "— the same 0-is-not-a-measurement trap seen_mask closes on CacheDiag"),
            Field("lag_reseeds",         "u32", 1,
                  "Arrival-clock reseeds since boot, CUMULATIVE. A reseed happens when the "
                  "inter-delivery gap exceeds the wrap-safety bound, i.e. when the 16-bit capture "
                  "stamp could have wrapped unobserved (bus quiet: ODrives unpowered, or a "
                  "multi-tick task_can_rx stall). Reseeding is deliberately chosen over "
                  "accumulating a wrong unwrap: a corrupted arrival clock poisons every subsequent "
                  "sample forever, while a reseed costs one comparable pair and is VISIBLE here. "
                  "Every increment marks a discontinuity the consumer must segment the lag series "
                  "at; flags.LAG_RESEED_IN_WINDOW says whether one landed in THIS window"),
            Field("sdo_rtt_min_us",      "u32", 1,
                  "MINIMUM hand-ball-sensor SDO round-trip time over this window, microseconds: "
                  "from the request stamp (taken immediately BEFORE the CAN send in "
                  "gpio_poll_step) to the reply's arrival stamp in the RX decode. Read "
                  "sdo_rtt_count FIRST — 0 there means no round trip closed and all three RTT "
                  "fields are 0, not a measurement. "
                  "THE CAUSAL CROSS-CHECK. This is a REAL round trip over the jugglebot bus at "
                  "50 Hz (the poller already runs; nothing new is put on the wire for this), and "
                  "its return path goes through the same RX ring as everything else. If the ring "
                  "is holding D frames, this floor grows by exactly D's worth of delay — "
                  "aged-minus-fresh on this number is the ring delay, measured end-to-end through "
                  "a path that has an independent, physically-fixed floor (the ODrive's own SDO "
                  "service time). A leak predicts it moves with true_depth and lag_now_us; a bus "
                  "or ODrive fault does not move all three together. "
                  "A MINIMUM rather than a mean for the reason the CacheDiag age floor is a "
                  "minimum: the request stamp is taken on task_homing (priority 2, the lowest "
                  "real-work task), so a preemption between the stamp and the wire can only "
                  "INFLATE an individual sample. Inflation cannot move a floor drawn from ~50 "
                  "samples; it would corrupt a mean. Stamping before rather than after the send "
                  "is deliberate for the same reason — the other order would deflate samples and "
                  "put the corruption exactly where it does damage"),
            Field("sdo_rtt_max_us",      "u32", 1,
                  "MAXIMUM SDO round-trip time over the same window. The tail, and the pair that "
                  "makes the shape legible: min and max rising together = the whole path got "
                  "slower (what a ring leak predicts); min flat with max rising = occasional "
                  "stalls on an otherwise healthy path, which is a different fault. Also the "
                  "witness for the ~100-150 ms freeze events, which are too short to move a "
                  "1 Hz spot reading"),
            Field("sdo_rtt_last_us",     "u32", 1,
                  "The LAST SDO round-trip time folded this window. Neither an extremum nor a "
                  "reduction — the spot reading, carried so a live console watcher has an "
                  "unreduced number to sanity-check the pair above against. Cheap (one word, one "
                  "store) and it is the only field here that can be compared against a stopwatch"),
            Field("seq",                 "u32", 1,
                  "Emitted-frame counter since boot (1 on the first). This frame is one-shot per "
                  "window on a lossy transport with no retransmission, so without a sequence a "
                  "silently dropped sample would join two windows into one — inflating a "
                  "per-window count and hiding a reseed — while looking like clean data. Also the "
                  "de-duplication key for a latest-value consumer"),
            Field("window_us",           "u32", 1,
                  "micros64() elapsed since the previous emit (0 on the FIRST frame, where no "
                  "window exists). The honest window length in DECODE time: nominal 1 000 000, and "
                  "a longer one means task_telem was delayed. Paired with cap_span_us it is the "
                  "rate formulation of the delivery lag. Saturates at UINT32_MAX (~71.6 min)"),
            Field("true_depth_jb",       "u16", 1,
                  "THE HEADLINE, first half. Jugglebot bus: TRUE RX-ring occupancy, derived from "
                  "the ring's head/tail indices rather than from `_available`, sampled at the last "
                  "service tick of this window IMMEDIATELY AFTER the drain loop finished. Because "
                  "the drain loop exits when `_available` reads 0, this residual is the stranded "
                  "backlog itself. Nominal is 0 forever, at any uptime; the ring is 256 deep, so "
                  "the leak saturates there at ~114-135 ms of delivery delay at jugglebot-bus "
                  "rates. u16 rather than u32 deliberately: a wider field would imply a range the "
                  "hardware cannot produce"),
            Field("true_depth_bb",       "u16", 1, "Ball Butler bus: same post-drain true occupancy"),
            Field("true_depth_cone",     "u16", 1, "Cone bus: same post-drain true occupancy"),
            Field("avail_reported_jb",   "u16", 1,
                  "THE HEADLINE, second half. Jugglebot bus: the ring's own `_available` counter, "
                  "read at the SAME probe as true_depth_jb (and read AFTER it, so a push racing "
                  "the probe can only shrink the reported leak, never invent one). This is exactly "
                  "what getRXQueueCount() returns and therefore exactly what every pre-FW-13 "
                  "counter — depth_hwm, cap_hits, the drain loop's own exit test — is built on. "
                  "`true_depth_jb - avail_reported_jb` IS THE LEAK: one number, one comparison, and "
                  "the whole hypothesis stands or falls on it. Nominal is equality"),
            Field("avail_reported_bb",   "u16", 1, "Ball Butler bus: same `_available` reading at the same probe"),
            Field("avail_reported_cone", "u16", 1, "Cone bus: same `_available` reading at the same probe"),
            Field("leak_hwm_jb",         "u16", 1,
                  "Jugglebot bus: maximum (true_depth - avail_reported) observed at ANY service "
                  "tick since boot — a HIGH-WATER MARK, read as a level and never differenced. "
                  "The verdict field. true_depth_jb / avail_reported_jb above are a single 1 Hz "
                  "instant out of ~1000 probes per window, so on their own they could miss a leak "
                  "that only shows under load; this maximum cannot. It is also the field that "
                  "makes the ratchet claim testable: the leak is theorised to be monotonic, so "
                  "this and the instantaneous pair should track each other, and a high-water mark "
                  "far above a persistently-zero instantaneous reading would REFUTE the ratchet "
                  "and point at a transient instead"),
            Field("leak_hwm_bb",         "u16", 1, "Ball Butler bus: same leak high-water mark"),
            Field("leak_hwm_cone",       "u16", 1, "Cone bus: same leak high-water mark"),
            Field("true_depth_hwm_jb",   "u16", 1,
                  "Jugglebot bus: maximum post-drain TRUE occupancy since boot. Distinct from "
                  "leak_hwm above, and the pair separates two different failures that the existing "
                  "(blind) depth_hwm renders identically: true depth high WITH `_available` "
                  "tracking it = a genuine backlog the drain budget could not clear, which is a "
                  "throughput problem; true depth high with `_available` at 0 = the leak, which is "
                  "a correctness problem. Cap 256"),
            Field("true_depth_hwm_bb",   "u16", 1, "Ball Butler bus: same true-occupancy high-water mark"),
            Field("true_depth_hwm_cone", "u16", 1, "Cone bus: same true-occupancy high-water mark"),
            Field("sdo_rtt_count",       "u16", 1,
                  "SDO round trips that COMPLETED during this window, nominally ~50 at the "
                  "poller's 20 ms interval. READ THIS BEFORE THE THREE RTT FIELDS: 0 means no "
                  "round trip closed — the poller is off, parked on the version gate, or every "
                  "request timed out — and the three RTT fields are then 0 because there was "
                  "nothing to measure, NOT because the path was instant. Also the denominator that "
                  "makes sdo_rtt_min_us a floor rather than an anecdote. The poller's own health "
                  "is deliberately NOT duplicated here: HAND_SENSOR (0x8B) already carries its "
                  "validity and staleness at this same rate, and a second source of truth for one "
                  "fact is how the two disagree"),
            Field("flags",               "u8",  1,
                  "RingDiagFlags bitfield: LAG_SEEDED / LAG_RESEED_IN_WINDOW. Read this BEFORE "
                  "lag_now_us and lag_hwm_us — both are 0 when unseeded, and a 0 lag must never be "
                  "readable as a healthy measurement when it actually means no reference exists "
                  "(the ClockDiag FREQ_VALID discipline)"),
        ],
    ),
    Message(
        "LegClampDiag", "LEG_CLAMP_DIAG", "T2J", "STREAM",
        summary=(
            "PER-LEG LEAD-CLAMP CENSUS, 1 Hz (can-bridge FW 31, "
            "plans/archived/leg-lead-clamp-age-aware.md P1). Two cumulative-since-boot "
            "u32 counters per leg, written by the 500 Hz interp ISR and read by task_telem "
            "(the s_hand_lead_clamp_ticks / s_hand_stale_holds idiom: single writer, "
            "naturally-aligned words, the consumer differences two reads, nothing is ever "
            "read-then-cleared — a clear at the emit site would swallow ISR increments). "
            "WHY IT EXISTS: on 2026-10-24 three single-leg ~10 Hz vibrations (legs 1 and 2, "
            "two with the iq setpoint on the 15 A clamp) were the leg lead clamp pinning the "
            "command at a STALE encoder reading + MAX_LEAD_REV through 76-108 ms encoder-frame "
            "gaps, and the only wire witness was lead_clamp_mask on the 10 Hz heartbeat, which "
            "under-sampled a 500 Hz verdict so badly the engagement had to be INFERRED from the "
            "staircase. These counters make the 500 Hz truth readable at 1 Hz: lead_clamp_ticks "
            "advancing over a window says the clamp engaged on that leg and for how many ticks; "
            "stale_anchor_ticks advancing says that leg's encoder anchor was older than "
            "LEG_ANCHOR_STALE_US (30 ms; healthy p95 <= 10 ms, a drop is 76-108 ms) — i.e. a "
            "frame-drop episode happened on that leg whether or not the clamp engaged. "
            "The P3 Sitting gate reads both: a stale window WITHOUT clamp engagement is the "
            "age-aware anchor doing its job; a stale window WITH engagement is the residue. "
            "GATED like the hand lane (FW 18): lead_clamp_ticks counts only ticks whose command "
            "reached the wire (out_en && !coldstart), so an absolute read after an aborted stage "
            "is still meaningful; stale_anchor_ticks is NOT gated (an anchor's age is a fact "
            "about the bus, not about the output gate). "
            "Additive — no existing frame changes, so NO PROTOCOL_VERSION bump (the LegCmd / "
            "HandSensor / BridgeTxDiag / ClockDiag / CacheDiag / RingDiag precedent): an old "
            "Jetson ignores the unknown msg_type and a new Jetson renders never-seen as unknown. "
            "An FW <= 30 board never sends this frame, so its consumer surface must read EMPTY, "
            "never error. INSTRUMENTATION ONLY: nothing in the firmware reads these counters."),
        fields=[
            Field("lead_clamp_ticks",   "u32", 6,
                  "Per leg (0-5): 500 Hz ticks on which the leg lead clamp engaged AND the "
                  "command reached the wire, CUMULATIVE SINCE BOOT. Difference two samples for a "
                  "window count; 500 x window_seconds is the per-leg ceiling. u32 wraps after "
                  "~99 days of continuous engagement; unsigned differencing is wrap-correct"),
            Field("stale_anchor_ticks", "u32", 6,
                  "Per leg (0-5): 500 Hz ticks on which the leg's encoder anchor age "
                  "(now - pos_timestamp_us) exceeded LEG_ANCHOR_STALE_US (30 ms), CUMULATIVE "
                  "SINCE BOOT and NOT gated on the output enable. A 100 ms frame gap adds ~35 "
                  "(ticks 16..50 of the gap). An axis never seen (pos_timestamp_us == 0) is NOT "
                  "counted: its anchor has no age to census (the CacheDiag seen_mask 'n/a' "
                  "discipline), and a bench rig with absent legs must not spin six counters at 500 Hz"),
        ],
    ),
    Message(
        "PlatformImuBatch", "PLATFORM_IMU_BATCH", "T2J", "STREAM",
        summary=(
            "Platform IMU upload frames (IDEA-20 P3a, can-bridge FW 45). Every "
            "IMU_DATA (0x6E6) frame the bridge receives on the jugglebot bus goes "
            "into a dedicated lock-free ring (not the 8-slot Platform reply ring), "
            "and the telemetry task drains it into these batches, up to "
            "PLATFORM_IMU_BATCH_MAX_FRAMES per datagram and a bounded number of "
            "datagrams per tick. Each record in `frames` is the frame's 8 CAN data "
            "bytes verbatim, i.e. `[seq u16 LE][word 6 B]` (the CAN id is fixed, so "
            "it is not carried); records past `count` are zero. The ring drops the "
            "NEWEST frame when full and counts it: the Jetson finds the hole from "
            "`seq` and re-requests it with a READ. The counters are cumulative "
            "since bridge boot and ride every batch, so the Sitting's rate ramp "
            "reads them from the bag. Additive: no PROTOCOL_VERSION bump. "
            "Contract: ros_ws/docs/platform_imu_protocol.md section 6."),
        fields=[
            Field("t_bridge_us",  "u64", 1, "Bridge wall-clock when this batch was built (us); diagnostic only, sample time comes from the capture's anchors"),
            Field("count",        "u8",  1, "Valid 8-byte records in frames (0..PLATFORM_IMU_BATCH_MAX_FRAMES)"),
            Field("flags",        "u8",  1, "Reserved, 0"),
            Field("ring_hwm",     "u16", 1, "Largest IMU ring occupancy seen since boot (frames; ring capacity is the firmware's IMU_RING_CAP)"),
            Field("rx_frames",    "u32", 1, "IMU_DATA frames received from the jugglebot bus since boot, dropped ones included"),
            Field("ring_drops",   "u32", 1, "IMU_DATA frames dropped since boot because the ring was full (drop-newest)"),
            Field("batches_sent", "u32", 1, "PLATFORM_IMU_BATCH datagrams handed to UDP since boot, before this one"),
            Field("send_fails",   "u32", 1, "PLATFORM_IMU_BATCH datagrams UDP refused since boot (their frames are lost; recover by seq)"),
            Field("frames",       "u8",  192, "count x [seq u16 LE][word 6 B]: the IMU_DATA CAN payloads verbatim, zero past count (192 = 24 x 8)"),
        ],
    ),
    Message(
        "RpcRequest", "RPC_REQUEST", "J2T", "RPC",
        summary=(
            "Generic RPC envelope. `method` selects the operation; `args` is a "
            "method-specific blob (see docs). `req_id` is echoed in the response "
            "for matching independent of the frame sequence counter."),
        fields=[
            Field("method",  "u16", 1, "RpcMethod enum"),
            Field("req_id",  "u16", 1, "Caller-chosen id, echoed in response"),
            Field("arg_len", "u16", 1, "Bytes of args following the fixed head"),
            Field("pad",     "u16", 1, "Alignment pad (zero)"),
            # args[] follows — variable length, not a fixed struct field.
        ],
    ),
    Message(
        "RpcResponse", "RPC_RESPONSE", "T2J", "RPC",
        summary="Response to an RpcRequest. `result` is method-specific.",
        fields=[
            Field("method",  "u16", 1, "Echo of request method"),
            Field("req_id",  "u16", 1, "Echo of request req_id"),
            Field("status",  "u16", 1, "RpcStatus enum"),
            Field("res_len", "u16", 1, "Bytes of result following the fixed head"),
            # result[] follows — variable length.
        ],
    ),
]

# RpcRequest/RpcResponse carry a trailing variable blob, so their "struct" is
# only the fixed head. Mark them so the generator emits head-size constants.
VARIABLE_TAIL = {"RpcRequest", "RpcResponse"}


# ───────────────────────────────────────────────────────────────────────────
# RPC METHOD ARGUMENT LAYOUTS
#
# The per-method argument blobs that ride inside an RpcRequest (and the one
# result blob). Hoisted into this single-source generator when the
# Jetson UDP bridge became the second consumer. Emitted as packed,
# little-endian structs into the C++ header
# (JbUdp::RpcArgs), the Python module (dataclasses), and the markdown spec; the
# firmware's rpc.h consumes the generated C++ structs via `using` declarations,
# and teensy_link/rpc_args.py wraps the generated Python.
#
# Field names MUST match the firmware rpc.cpp dispatch (a.axis, a.state, ...).
# ───────────────────────────────────────────────────────────────────────────

@dataclass
class RpcArg:
    name: str            # struct name, e.g. "ArgAxisState"
    methods: str         # which RpcMethod(s) it serves (doc/comment only)
    fields: list         # list[Field] — scalar, packed little-endian
    summary: str = ""

    @property
    def size(self) -> int:
        return sum(f.width for f in self.fields)

    @property
    def struct_fmt(self) -> str:
        return "<" + "".join(f.struct_fmt for f in self.fields)


AXIS_ALL = 0xFF  # broadcast-to-all-legs sentinel (CLEAR_ERRORS / REBOOT_ODRIVES)

RPC_ARGS = [
    RpcArg("ArgAxisState", "SET_AXIS_STATE", [
        Field("axis",  "u8",  1, "ODrive axis 0..5 (or AXIS_ALL where supported)"),
        Field("state", "u32", 1, "ODrive requested AxisState (AXIS_STATES value)"),
    ]),
    RpcArg("ArgControllerMode", "SET_CONTROLLER_MODE", [
        Field("axis",  "u8",  1, "ODrive axis 0..5"),
        Field("ctrl",  "u32", 1, "ODrive control_mode (CONTROL_MODES value)"),
        Field("input", "u32", 1, "ODrive input_mode (INPUT_MODES value)"),
    ]),
    RpcArg("ArgVelCurr", "SET_VEL_CURR_LIMITS", [
        Field("axis",       "u8",  1, "ODrive axis 0..5"),
        Field("vel_limit",  "f32", 1, "velocity limit (rev/s)"),
        Field("curr_limit", "f32", 1, "current limit (A)"),
    ]),
    RpcArg("ArgPosGain", "SET_POS_GAIN", [
        Field("axis",     "u8",  1, "ODrive axis 0..5"),
        Field("pos_gain", "f32", 1, "position gain"),
    ]),
    RpcArg("ArgVelGains", "SET_VEL_GAINS", [
        Field("axis",         "u8",  1, "ODrive axis 0..5"),
        Field("vel_gain",     "f32", 1, "velocity gain"),
        Field("vel_int_gain", "f32", 1, "velocity integrator gain"),
    ]),
    RpcArg("ArgAbsPosition", "SET_ABSOLUTE_POSITION", [
        Field("axis",     "u8",  1, "ODrive axis 0..5"),
        Field("position", "f32", 1, "absolute position (rev), post-homing"),
    ]),
    RpcArg("ArgAxisOnly", "CLEAR_ERRORS / REBOOT_ODRIVES / ENCODER_SEARCH / HOME / ACTIVATE / DEACTIVATE", [
        Field("axis", "u8", 1, "ODrive axis 0..5, or AXIS_ALL for broadcast"),
    ]),
    RpcArg("ArgSdoRead", "SDO_READ", [
        Field("axis",     "u8",  1, "ODrive axis 0..5"),
        Field("endpoint", "u16", 1, "ODrive SDO endpoint id"),
    ]),
    RpcArg("ArgSdoWrite", "SDO_WRITE", [
        Field("axis",     "u8",  1, "ODrive axis 0..5"),
        Field("endpoint", "u16", 1, "ODrive SDO endpoint id"),
        Field("value",    "f32", 1, "value to write"),
    ]),
    RpcArg("ResultTimeOfDay", "TIME_OF_DAY_QUERY (result)", [
        Field("jetson_wall_us", "u64", 1, "Jetson CLOCK_REALTIME microseconds"),
    ]),
    # GET_AXIS_VERSIONS result.
    # GET_AXIS_VERSIONS takes NO args (like TILT_READ/STATE_READ) but, unlike the
    # relay reads, returns SYNCHRONOUSLY in the RPC response (the versions are a
    # bridge-LOCAL cache filled by the firmware's Get_Version sweep — no CAN3
    # round-trip on the pull). The blob carries the raw 8-byte ODrive Get_Version
    # payload for every Jugglebot axis (axis-major: axis 0..NUM_AXES-1, legs then
    # hand) plus a received bitmask (bit i set ⇒ axis i's reply has been cached).
    # The bridge decodes the set-bit axes via jugglebot.can.odrive.decode_get_version
    # and runs the existing tested MotorStateTracker.validate_group — ZERO version
    # semantics in the firmware. raw is u8[NUM_AXES*8] = u8[56] (NUM_AXES=7).
    RpcArg("ResultAxisVersions", "GET_AXIS_VERSIONS (result)", [
        Field("received_mask", "u8", 1, "bit i set ⇒ axis i Get_Version reply cached"),
        Field("raw", "u8", 56, "raw 8-byte Get_Version payload per axis (NUM_AXES*8, axis-major)"),
    ]),
    # GET_BB_AXIS_VERSIONS result — the Ball Butler twin of ResultAxisVersions
    # above, and deliberately a separate struct for the same reason the method is
    # separate (see the id table).  Same shape, same semantics-free contract: raw
    # 8-byte ODrive Get_Version payloads, axis-major from BB_FIRST_NODE, plus a
    # received bitmask whose bit i is axis BB_FIRST_NODE+i.  raw is
    # u8[NUM_BB_AXES*8] = u8[16] (NUM_BB_AXES=2: bb_pitch 7, bb_hand 8).
    #
    # WHY THE MASK IS BB-RELATIVE, not absolute axis ids: it mirrors
    # ResultAxisVersions bit-for-bit (bit i ⇒ the i-th axis of THIS blob), so the
    # host decoder is the same function with a different base.  An absolute mask
    # would waste seven bits and invite an off-by-BB_FIRST_NODE on both sides.
    RpcArg("ResultBbAxisVersions", "GET_BB_AXIS_VERSIONS (result)", [
        Field("received_mask", "u8", 1, "bit i set ⇒ axis BB_FIRST_NODE+i Get_Version reply cached"),
        Field("raw", "u8", 16, "raw 8-byte Get_Version payload per BB axis (NUM_BB_AXES*8, axis-major from BB_FIRST_NODE)"),
    ]),
    # GET_HAND_TORQUE_SCALE result (FW 22, additive). state: 0 never read, 1 read
    # in flight (no reply yet since the last trigger), 2 a reply is cached,
    # 3 refused — the hand ODrive's Get_Version is not the (board, fw) the
    # endpoint id belongs to (a wrong-but-existing id ANSWERS plausibly, the
    # 2026-07-29 endpoint-id contract), 4 refused — bus down / no partner.
    # value is the raw uint32 of the endpoint (the ODrive type), reply_seq counts
    # cached replies (the host's "newer than my trigger" test), age_ms is the
    # cached reply's age at the response (0xFFFFFFFF when none).
    RpcArg("ResultHandTorqueScale", "GET_HAND_TORQUE_SCALE (result)", [
        Field("state", "u8", 1, "0 never / 1 in flight / 2 cached / 3 fw mismatch / 4 bus down"),
        Field("pad", "u8", 3, "zero"),
        Field("value", "u32", 1, "cached axis0.config.can.input_torque_scale (uint32)"),
        Field("reply_seq", "u32", 1, "count of cached replies since boot"),
        Field("age_ms", "u32", 1, "age of the cached reply in ms (0xFFFFFFFF = none)"),
    ]),
    # HAND_MOVE_TO (FW 26, additive). Packed like ArgVelCurr (u8 + two f32 = 9 B).
    # The firmware validates everything (axis == 6, finite target inside
    # [0, HAND_MOTOR_MAX_POSITION], 0 < vel <= GENTLE_MOVE_VEL_LIMIT_RPS) and
    # answers ERR_BAD_ARGS otherwise; it never clips a bad target into range —
    # a caller asking for 12 rev has a bug, and a silent clip would hide it.
    RpcArg("ArgHandMoveTo", "HAND_MOVE_TO", [
        Field("axis",       "u8",  1, "must be 6 (the hand); anything else is ERR_BAD_ARGS"),
        Field("target_rev", "f32", 1, "hand target (rev, Jugglebot convention), finite, [0, HAND_MOTOR_MAX_POSITION]"),
        Field("vel_rps",    "f32", 1, "TRAP_TRAJ cruise (rev/s), 0 < v <= GENTLE_MOVE_VEL_LIMIT_RPS"),
    ]),
    # ACTIVATE_TO (FW 51, additive, BUG-130). Six f32 Leg targets = 24 B. The
    # firmware refuses (ERR_BAD_ARGS, nothing latched) any non-finite target, any
    # target further than ACTIVATE_TO_BAND_REV from JBOp::ACTIVATE_POSITION_REVS[i],
    # or a board with a Leg absent; it never clips a target into the band.
    RpcArg("ArgActivateTo", "ACTIVATE_TO", [
        Field("target_rev", "f32", 6, "Leg 0..5 targets (rev, Jugglebot convention), each within ACTIVATE_TO_BAND_REV of ACTIVATE_POSITION_REVS[i]"),
    ]),
    # HAND_MOVE_TO result, carried by the DEFERRED reply on every terminal path
    # (status OK: ARRIVED / SUPERSEDED; ERR_TIMEOUT / ERR_BUS_DOWN / ERR_REJECTED:
    # TIMEOUT / ABORTED / STALLED, the hand left IDLE). pos/vel are the measured hand state
    # at the reply, so the caller learns where the hand actually is.
    RpcArg("ResultHandMoveTo", "HAND_MOVE_TO (result)", [
        Field("outcome",    "u8",  1, "0 ARRIVED / 1 SUPERSEDED / 2 TIMEOUT / 3 ABORTED / 4 STALLED (FW 36)"),
        Field("pad",        "u8",  3, "zero"),
        Field("pos_rev",    "f32", 1, "measured hand position at the reply (rev)"),
        Field("vel_rps",    "f32", 1, "measured hand velocity at the reply (rev/s)"),
        Field("target_rev", "f32", 1, "the target this reply's request commanded (rev)"),
        Field("elapsed_ms", "u32", 1, "ms from the request's acceptance to the reply"),
    ]),
    # WAVE_CMD (FW 33, additive). 8 B, sent verbatim as the WaveCameraCanId::CMD
    # (0x7E2) frame on the cone bus. The firmware refuses desired > 1 or a
    # nonzero reserved byte with ERR_BAD_ARGS before it gates on the partner.
    RpcArg("ArgWaveCmd", "WAVE_CMD", [
        Field("desired",    "u8",  1, "1 = record, 0 = do not record"),
        Field("cmd_seq",    "u8",  1, "bumped by the node on every service call; repeats while streaming"),
        Field("flags",      "u8",  1, "bit0 CLEAR_FAULTS; other bits 0"),
        Field("reserved",   "u8",  1, "zero"),
        Field("session_id", "u32", 1, "node start time (Unix s); a change resets the adapter's per-session count"),
    ]),
    # Ball Butler — typed firmware-side encoders own the wire format (the can-bridge
    # refuses a malformed throw before it hits CAN1).
    # The Python encoder in jugglebot.can.ball_butler stays as the test spec; a
    # byte-level cross-reference test pins parity. RELOAD/RESET/CALIBRATE_LOC are
    # payloadless — no Arg struct (caller sends b"" — matches the NOP pattern).
    RpcArg("ArgBbThrow", "BB_THROW", [
        Field("yaw_rad",   "f32", 1, "Yaw angle in radians [-pi, pi)"),
        Field("pitch_rad", "f32", 1, "Pitch angle in radians [0, pi/2]"),
        Field("speed_mps", "f32", 1, "Throw speed in m/s [0, 6.5535]"),
        Field("release_wall_us", "u64", 1, "ABSOLUTE release instant (us, the bridge wall clock = Jetson CLOCK_REALTIME); lead at receipt must be in [BB_RELEASE_MIN_LEAD_US, BB_RELEASE_MAX_LEAD_US]. Ignored (the bridge stamps now) when speed_mps == 0 (aim/track)"),
    ]),
    # BB_THROW result (PROTOCOL_VERSION 10): the release lead the bridge measured
    # on receipt, on OK. The host's C1 log reads it: (host-computed lead −
    # lead_us) is the Jetson→bridge dispatch latency, which no longer moves the
    # release — it only spends lead margin.
    RpcArg("ResultBbThrow", "BB_THROW (result)", [
        Field("lead_us", "i32", 1, "release_wall_us − bridge now_wall_us at receipt (us), saturated to i32"),
    ]),
    # STATE_WRITE carries the WHOLE Platform-Teensy RobotState (the can-bridge is
    # the sole writer and does read-modify-write through its cache, so a homing
    # write preserves the levelling fields and vice versa). The firmware encodes
    # the 0x6E0 frame itself (mirroring Teensy_code_platform.ino createStateCANMessage) —
    # the can-bridge never forwards a Jetson-supplied raw frame (least-privilege).
    # (TILT_READ / STATE_READ take
    # no args — they only trigger a Platform-Teensy reply on 0x7DE / 0x6E0.)
    RpcArg("ArgRobotState", "STATE_WRITE", [
        Field("is_homed",          "u8",  1, "Legs+hand homing complete"),
        Field("levelling_complete", "u8", 1, "Platform levelling complete"),
        Field("pose_offset_tiltX", "f32", 1, "Levelling pose offset, tilt about X (rad)"),
        Field("pose_offset_tiltY", "f32", 1, "Levelling pose offset, tilt about Y (rad)"),
    ]),
    # HAND_FAN_SET (FW 41, additive). The firmware validates and encodes the
    # HAND_FAN_CMD frame itself (least-privilege, as STATE_WRITE above).
    # PLATFORM_IMU_CTRL / PLATFORM_IMU_READ (FW 45, additive, IDEA-20 P3a). The
    # bridge lays out the 8-byte IMU_CMD frame itself (least-privilege, as
    # STATE_WRITE). CTRL refuses op READ (and any op it does not know) with
    # ERR_BAD_ARGS, so a READ can only go through PLATFORM_IMU_READ and its
    # Armed gap clamp. `reason` is sent only for FREEZE and `capture_id` only for
    # RESUME; the Platform Teensy judges their values (its IMU_REPLY).
    RpcArg("ArgPlatformImuCtrl", "PLATFORM_IMU_CTRL", [
        Field("op",         "u8",  1, "PlatformImuOp: ENABLE 1, DISABLE 2, FREEZE 3, RESUME 4, ABORT 6 (READ 5 is ERR_BAD_ARGS)"),
        Field("reason",     "u8",  1, "FREEZE only: PlatformImuFreezeReason (ignored for other ops)"),
        Field("capture_id", "u16", 1, "RESUME only: the frozen capture's id (ignored for other ops)"),
    ]),
    RpcArg("ArgPlatformImuRead", "PLATFORM_IMU_READ", [
        Field("capture_id",     "u16", 1, "The frozen capture's id"),
        Field("first_seq",      "u16", 1, "First word of the block (the image address, spec section 3)"),
        Field("count",          "u16", 1, "Words in the block, 1..PlatformImu::READ_MAX_WORDS (else ERR_BAD_ARGS)"),
        Field("frame_gap_10us", "u8",  1, "Requested gap between IMU_DATA frames, 10 us units; raised to PlatformImu::BRIDGE_ARMED_MIN_GAP_10US while Armed"),
    ]),
    RpcArg("ArgHandFanSet", "HAND_FAN_SET", [
        Field("mode",        "u8",  1, "0 AUTO, 1 FORCE_ON, 2 FORCE_OFF"),
        Field("on_above_c",  "f32", 1, "Hand motor thermistor above this turns the fan on in AUTO (deg C)"),
        Field("off_below_c", "f32", 1, "Hand motor thermistor below this turns the fan off in AUTO (deg C)"),
    ]),
    # (ArgHandTraj / ArgHandSource lived here until PROTOCOL_VERSION 7
    # (2026-09-11, skill-stack R1). Both went with their methods: the hand is no
    # longer commanded by an RPC at all — it is lane 6 of the Setpoint frame the
    # 2 ms interp tick owns.)
    # Platform firmware-over-CAN (2026-09-09). Same typed-relay shape as
    # STATE_WRITE: the host supplies only the SEMANTIC arguments, and the bridge
    # encodes the dlc-8 0x6F0 FW_UPDATE_CMD frame itself (byte 0 = opcode
    # 0x01..0x04). One DATA frame per RPC is deliberate — no bulk framing, no
    # queue: ~25k RPCs for a 120 KB image, under a minute, and every chunk keeps
    # its own synchronous ack. `n` is validated 1..5 firmware-side (ERR_BAD_ARGS
    # out of range) so a malformed chunk never reaches CAN3.
    RpcArg("ArgPlatformFwBegin", "PLATFORM_FW_BEGIN, BB_FW_BEGIN", [
        Field("image_len", "u32", 1, "Total image length in bytes"),
    ]),
    RpcArg("ArgPlatformFwData", "PLATFORM_FW_DATA, BB_FW_DATA", [
        Field("seq",     "u16", 1, "Chunk sequence number (0-based)"),
        Field("n",       "u8",  1, "Valid payload bytes in this chunk, 1..5"),
        Field("payload", "u8",  5, "Image bytes; only payload[0..n) reach the CAN frame"),
    ]),
    RpcArg("ArgPlatformFwVerify", "PLATFORM_FW_VERIFY, BB_FW_VERIFY", [
        Field("crc32", "u32", 1, "CRC-32 over the whole staged image"),
    ]),
    # PLATFORM_FW_COMMIT is payloadless — no Arg struct (caller sends b"", the
    # NOP / BB_RELOAD pattern). The BB_FW_* methods (2026-09-28) share these
    # three structs: the frame layout is identical, only the CAN id and bus
    # differ, and those are the bridge's to choose. BB_FW_COMMIT and
    # BB_FW_INFO are payloadless.
]

# ───────────────────────────────────────────────────────────────────────────
# HAND AXIS-6 ALLOW-TABLE
#
# Which RpcMethods the can-bridge forwards to the HAND ODrive (axis 6) on CAN3,
# replacing the blanket `axis == HAND_AXIS` reject (rpc.cpp). The hand reuses the
# leg encoders behind this NARROW (method, axis) gate; everything not listed is
# rejected on axis 6, and every permitted op is still gated on
# jugglebot_commands_allowed() (the hand is gated like a leg, never ungated).
# Single source → C++ predicate (JbUdp::hand_axis6_permitted, consumed by rpc.cpp)
# + Python frozenset (the mirror test tests/firmware/test_hand_axis6_allow.py).
#
# Permit: the ODrive config + lifecycle ops hand homing needs (SET_AXIS_STATE,
# SET_CONTROLLER_MODE, the three gains, CLEAR_ERRORS, REBOOT_ODRIVES, HOME,
# SET_ABSOLUTE_POSITION). Reject: ENCODER_SEARCH (absolute encoder), ACTIVATE /
# DEACTIVATE (leg-specific cold-start moves), SDO_*, and the BB / time methods.
# ───────────────────────────────────────────────────────────────────────────

HAND_AXIS6_PERMITTED = [
    "SET_AXIS_STATE",
    "SET_CONTROLLER_MODE",
    "SET_POS_GAIN",
    "SET_VEL_GAINS",
    "SET_VEL_CURR_LIMITS",
    "CLEAR_ERRORS",
    "REBOOT_ODRIVES",
    "HOME",
    "SET_ABSOLUTE_POSITION",
]

# Fail the codegen if any allow-table entry is not a real RpcMethod (a rename
# would otherwise silently drop a permission and re-blanket-reject the hand).
_RPC_METHOD_NAMES = {name for name, _v, _c in ENUMS["RpcMethod"]}
for _m in HAND_AXIS6_PERMITTED:
    assert _m in _RPC_METHOD_NAMES, f"HAND_AXIS6_PERMITTED: unknown RpcMethod {_m!r}"


# ───────────────────────────────────────────────────────────────────────────
# CRC-16/CCITT-FALSE  (poly 0x1021, init 0xFFFF, no reflect, no xorout)
# ───────────────────────────────────────────────────────────────────────────

def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc & 0xFFFF


# ───────────────────────────────────────────────────────────────────────────
# C++ header generation
# ───────────────────────────────────────────────────────────────────────────

def _const_cpp_type(ctype: str) -> str:
    return TYPES[ctype][0]


def generate_cpp() -> str:
    L = []
    a = L.append
    a("#pragma once")
    a("// AUTO-GENERATED by config/generate_udp_protocol.py — DO NOT EDIT")
    a("// Jetson <-> can-bridge Teensy UDP wire protocol.")
    a("// See docs/teensy-udp-protocol.md. To regenerate: python config/generate_udp_protocol.py")
    a("")
    a("#include <cstdint>")
    a("#include <cstring>")
    a("")
    a("namespace JbUdp {")
    a("")
    a("// ── Constants ──────────────────────────────────────────────────────────")
    for name, val, ctype, comment in CONSTANTS:
        ct = _const_cpp_type(ctype)
        valstr = f"0x{val:X}" if (ctype.startswith("u") and val > 9 and name == "MAGIC") else str(val)
        suffix = "u" if ct.startswith("uint") else ""
        line = f"constexpr {ct} {name} = {valstr}{suffix};"
        if comment:
            line += f"  // {comment}"
        a(line)
    a("")

    a("// ── Enums ──────────────────────────────────────────────────────────────")
    for enum_name, members in ENUMS.items():
        ct = TYPES[ENUM_WIDTH[enum_name]][0]   # u8→uint8_t, u16→uint16_t, u32→uint32_t
        a(f"namespace {enum_name} {{")
        for member, value, comment in members:
            valstr = f"0x{value:04X}u" if ct == "uint16_t" else f"{value}u"
            line = f"  constexpr {ct} {member} = {valstr};"
            if comment:
                line += f"  // {comment}"
            a(line)
        a("}")
    a("")

    a("// ── Frame header (8 bytes) + trailing CRC-16 ───────────────────────────")
    a("// Wire frame = [Header(8)][payload(length)][crc16(2)], all little-endian.")
    a("#pragma pack(push, 1)")
    a("struct Header {")
    a("  uint16_t magic;     // == MAGIC")
    a("  uint8_t  version;   // == PROTOCOL_VERSION")
    a("  uint8_t  msg_type;  // MsgType")
    a("  uint16_t seq;       // per-(channel,direction) sequence counter")
    a("  uint16_t length;    // payload byte count")
    a("};")
    a("#pragma pack(pop)")
    a("static_assert(sizeof(Header) == 8, \"Header must be 8 bytes\");")
    a("")

    a("// ── Payload structs (packed; little-endian native on M7 & x86) ─────────")
    a("#pragma pack(push, 1)")
    for msg in MESSAGES:
        a(f"// {msg.name}: {msg.summary.strip()}")
        sname = f"{msg.name}Payload"
        a(f"struct {sname} {{")
        for f in msg.fields:
            line = f"  {f.cpp_decl}"
            if f.comment:
                line += f"  // {f.comment}"
            a(line)
        a("};")
        if msg.name in VARIABLE_TAIL:
            a(f"// NOTE: {sname} is the FIXED HEAD only; a variable blob follows on the wire.")
        a(f"static_assert(sizeof({sname}) == {msg.payload_size}, "
          f"\"{sname} size drift\");")
        a("")
    a("#pragma pack(pop)")
    a("")

    a("// ── Per-message constants ──────────────────────────────────────────────")
    for msg in MESSAGES:
        a(f"constexpr uint16_t {_screaming(msg.name)}_SIZE = {msg.payload_size}u;")
    a("")

    a("// ── RPC method argument layouts (packed; little-endian) ────────────────")
    a("// Per-method arg blobs riding inside RpcRequest, + the one result blob.")
    a("// The firmware rpc.h consumes these via `using JbUdp::RpcArgs::...`.")
    a("namespace RpcArgs {")
    a(f"constexpr uint8_t AXIS_ALL = 0x{AXIS_ALL:X}u;  // broadcast-to-all-legs sentinel")
    a("#pragma pack(push, 1)")
    for arg in RPC_ARGS:
        a(f"// {arg.name} ({arg.methods})")
        a(f"struct {arg.name} {{")
        for f in arg.fields:
            line = f"  {f.cpp_decl}"
            if f.comment:
                line += f"  // {f.comment}"
            a(line)
        a("};")
        a(f"static_assert(sizeof({arg.name}) == {arg.size}, \"{arg.name} size drift\");")
    a("#pragma pack(pop)")
    for arg in RPC_ARGS:
        a(f"constexpr uint16_t {_screaming(arg.name)}_SIZE = {arg.size}u;")
    a("}  // namespace RpcArgs")
    a("")

    a("// ── Hand axis-6 allow-table ──────────────────────────────────────────────")
    a("// True iff RpcMethod `method` may be forwarded to the HAND ODrive (axis 6)")
    a("// on CAN3, replacing the blanket axis==HAND_AXIS reject. Consumed by")
    a("// rpc.cpp's send_axis_frame; mirrored by tests/firmware/test_hand_axis6_allow.py.")
    a("inline bool hand_axis6_permitted(uint16_t method) {")
    a("  switch (method) {")
    for name in HAND_AXIS6_PERMITTED:
        a(f"    case RpcMethod::{name}:")
    a("      return true;")
    a("    default:")
    a("      return false;")
    a("  }")
    a("}")
    a("")

    a("// ── CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) ──────────────────────")
    a("inline uint16_t crc16_ccitt(const uint8_t* data, uint16_t len) {")
    a("  uint16_t crc = 0xFFFF;")
    a("  for (uint16_t i = 0; i < len; ++i) {")
    a("    crc ^= (uint16_t)data[i] << 8;")
    a("    for (uint8_t b = 0; b < 8; ++b) {")
    a("      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);")
    a("    }")
    a("  }")
    a("  return crc;")
    a("}")
    a("")

    a("// ── Framing helpers (zero-allocation; operate on caller buffers) ───────")
    a("// Encode a frame into `out` (capacity out_cap). Returns total bytes, or 0 on error.")
    a("inline uint16_t encode_frame(uint8_t msg_type, uint16_t seq,")
    a("                             const uint8_t* payload, uint16_t len,")
    a("                             uint8_t* out, uint16_t out_cap) {")
    a("  const uint16_t total = (uint16_t)(HEADER_SIZE + len + CRC_SIZE);")
    a("  if (len > MAX_PAYLOAD || total > out_cap) return 0;")
    a("  if (len && !payload) return 0;   // len>0 with a null payload would else CRC over")
    a("                                   // uninitialized bytes and return a 'valid' garbage frame")
    a("  Header h{ MAGIC, PROTOCOL_VERSION, msg_type, seq, len };")
    a("  memcpy(out, &h, HEADER_SIZE);")
    a("  if (len && payload) memcpy(out + HEADER_SIZE, payload, len);")
    a("  const uint16_t crc = crc16_ccitt(out, (uint16_t)(HEADER_SIZE + len));")
    a("  out[HEADER_SIZE + len]     = (uint8_t)(crc & 0xFF);")
    a("  out[HEADER_SIZE + len + 1] = (uint8_t)(crc >> 8);")
    a("  return total;")
    a("}")
    a("")
    a("// Validate + parse a received frame. On success fills *hdr and points")
    a("// *payload at the in-buffer payload, returning true. Rejects bad magic,")
    a("// version, length overrun, or CRC mismatch.")
    a("inline bool decode_frame(const uint8_t* in, uint16_t in_len,")
    a("                         Header* hdr, const uint8_t** payload) {")
    a("  if (in_len < HEADER_SIZE + CRC_SIZE) return false;")
    a("  memcpy(hdr, in, HEADER_SIZE);")
    a("  if (hdr->magic != MAGIC) return false;")
    a("  if (hdr->version != PROTOCOL_VERSION) return false;")
    a("  if ((uint16_t)(HEADER_SIZE + hdr->length + CRC_SIZE) != in_len) return false;")
    a("  if (hdr->length > MAX_PAYLOAD) return false;")
    a("  const uint16_t want = crc16_ccitt(in, (uint16_t)(HEADER_SIZE + hdr->length));")
    a("  const uint16_t got = (uint16_t)(in[HEADER_SIZE + hdr->length] |")
    a("                                  (in[HEADER_SIZE + hdr->length + 1] << 8));")
    a("  if (want != got) return false;")
    a("  *payload = in + HEADER_SIZE;")
    a("  return true;")
    a("}")
    a("")
    a("}  // namespace JbUdp")
    a("")
    return "\n".join(L)


def _screaming(camel: str) -> str:
    # Insert "_" only before a capital that follows a LOWERCASE LETTER, so a
    # digit→capital boundary is NOT split: HeartbeatJ2T → HEARTBEAT_J2T (not
    # HEARTBEAT_J2_T), RpcRequest → RPC_REQUEST, Setpoint → SETPOINT.
    out = []
    for i, c in enumerate(camel):
        if c.isupper() and i > 0 and camel[i - 1].islower():
            out.append("_")
        out.append(c.upper())
    return "".join(out)


# ───────────────────────────────────────────────────────────────────────────
# Python module generation
# ───────────────────────────────────────────────────────────────────────────

def generate_python() -> str:
    L = []
    a = L.append
    a('"""')
    a("AUTO-GENERATED by config/generate_udp_protocol.py — DO NOT EDIT")
    a("Jetson <-> can-bridge Teensy UDP wire protocol (Python side).")
    a("See docs/teensy-udp-protocol.md. To regenerate: python config/generate_udp_protocol.py")
    a('"""')
    a("from __future__ import annotations")
    a("import struct")
    a("from dataclasses import dataclass, field")
    a("from enum import IntEnum")
    a("")
    a("# ── Constants ──────────────────────────────────────────────────────────")
    for name, val, ctype, comment in CONSTANTS:
        line = f"{name} = {val}"
        if comment:
            line += f"  # {comment}"
        a(line)
    a("")

    a("# ── Enums ──────────────────────────────────────────────────────────────")
    for enum_name, members in ENUMS.items():
        a(f"class {enum_name}(IntEnum):")
        for member, value, comment in members:
            line = f"    {member} = {value}"
            if comment:
                line += f"  # {comment}"
            a(line)
        a("")

    a("# ── Decode errors ──────────────────────────────────────────────────────")
    a("class CrcError(ValueError):")
    a('    """decode_frame() raised this on a CRC-16 mismatch (a corrupted frame).')
    a("")
    a("    Subclasses ValueError so existing ``except ValueError`` handlers still")
    a("    catch it; callers that must distinguish a corrupted frame (bad CRC) from")
    a("    a structurally-malformed one (bad magic/version/length) catch CrcError")
    a("    specifically. See teensy_link/client.py's RX decode path,")
    a("    which counts crc_errors vs decode_errors off this distinction.")
    a('    """')
    a("")

    a("# ── CRC-16/CCITT-FALSE ─────────────────────────────────────────────────")
    a("def crc16_ccitt(data: bytes) -> int:")
    a("    crc = 0xFFFF")
    a("    for b in data:")
    a("        crc ^= b << 8")
    a("        for _ in range(8):")
    a("            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF")
    a("    return crc & 0xFFFF")
    a("")

    a("# ── Frame header ───────────────────────────────────────────────────────")
    a('_HEADER_FMT = "<HBBHH"  # magic, version, msg_type, seq, length')
    a("assert struct.calcsize(_HEADER_FMT) == HEADER_SIZE")
    a("")
    a("def encode_frame(msg_type: int, seq: int, payload: bytes) -> bytes:")
    a('    """Build a full wire frame: header + payload + CRC-16."""')
    a("    if len(payload) > MAX_PAYLOAD:")
    a('        raise ValueError(f"payload {len(payload)} > MAX_PAYLOAD {MAX_PAYLOAD}")')
    a("    head = struct.pack(_HEADER_FMT, MAGIC, PROTOCOL_VERSION, msg_type,")
    a("                       seq & 0xFFFF, len(payload))")
    a("    body = head + payload")
    a("    crc = crc16_ccitt(body)")
    a("    return body + struct.pack('<H', crc)")
    a("")
    a("def decode_frame(frame: bytes):")
    a('    """Validate + parse a wire frame. Returns (msg_type, seq, payload).')
    a("")
    a("    Raises ValueError on bad magic/version/length/CRC.")
    a('    """')
    a("    if len(frame) < HEADER_SIZE + CRC_SIZE:")
    a('        raise ValueError("frame too short")')
    a("    magic, version, msg_type, seq, length = struct.unpack_from(_HEADER_FMT, frame, 0)")
    a("    if magic != MAGIC:")
    a('        raise ValueError(f"bad magic 0x{magic:04X}")')
    a("    if version != PROTOCOL_VERSION:")
    a('        raise ValueError(f"bad version {version}")')
    a("    if HEADER_SIZE + length + CRC_SIZE != len(frame):")
    a('        raise ValueError(f"length {length} inconsistent with frame {len(frame)}")')
    a("    want = crc16_ccitt(frame[:HEADER_SIZE + length])")
    a("    got = struct.unpack_from('<H', frame, HEADER_SIZE + length)[0]")
    a("    if want != got:")
    a('        raise CrcError(f"CRC mismatch want 0x{want:04X} got 0x{got:04X}")')
    a("    payload = frame[HEADER_SIZE:HEADER_SIZE + length]")
    a("    return msg_type, seq, payload")
    a("")

    a("# ── Payload structs ────────────────────────────────────────────────────")
    for msg in MESSAGES:
        sname = msg.name
        a(f"# {msg.name}: {' '.join(msg.summary.split())}")
        a(f"{_screaming(msg.name)}_FMT = {msg.struct_fmt!r}")
        a(f"{_screaming(msg.name)}_SIZE = {msg.payload_size}")
        a(f"_{_screaming(msg.name)}_STRUCT = struct.Struct({_screaming(msg.name)}_FMT)")
        a(f"assert _{_screaming(msg.name)}_STRUCT.size == {msg.payload_size}")
        a("")
        # dataclass
        a("@dataclass")
        a(f"class {sname}:")
        for f in msg.fields:
            if f.count == 1:
                default = "0.0" if f.type in ("f32", "f64") else "0"
                a(f"    {f.name}: {_py_field_type(f)} = {default}")
            else:
                zero = "0.0" if f.type in ("f32", "f64") else "0"
                a(f"    {f.name}: tuple = field("
                  f"default_factory=lambda: ({zero},) * {f.count})")
        # pack
        a("")
        a("    def pack(self) -> bytes:")
        flat = []
        for f in msg.fields:
            if f.count == 1:
                flat.append(f"self.{f.name}")
            else:
                flat.append(f"*self.{f.name}")
        a(f"        return _{_screaming(msg.name)}_STRUCT.pack({', '.join(flat)})")
        a("")
        a("    @classmethod")
        a(f"    def unpack(cls, data: bytes) -> '{sname}':")
        a(f"        vals = _{_screaming(msg.name)}_STRUCT.unpack(data[:{msg.payload_size}])")
        # reconstruct fields, grouping arrays
        a("        it = iter(vals)")
        ctor = []
        for f in msg.fields:
            if f.count == 1:
                ctor.append(f"next(it)")
            else:
                ctor.append(f"tuple(next(it) for _ in range({f.count}))")
        a(f"        return cls({', '.join(ctor)})")
        a("")

    a("# ── RPC method argument layouts ────────────────────────────────────────")
    a(f"AXIS_ALL = {AXIS_ALL}  # broadcast-to-all-legs sentinel")
    a("")
    for arg in RPC_ARGS:
        sname = arg.name
        a(f"# {arg.name} ({arg.methods})")
        a(f"{_screaming(arg.name)}_FMT = {arg.struct_fmt!r}")
        a(f"{_screaming(arg.name)}_SIZE = {arg.size}")
        a(f"_{_screaming(arg.name)}_STRUCT = struct.Struct({_screaming(arg.name)}_FMT)")
        a(f"assert _{_screaming(arg.name)}_STRUCT.size == {arg.size}")
        a("")
        a("@dataclass")
        a(f"class {sname}:")
        for f in arg.fields:
            if f.count == 1:
                default = "0.0" if f.type in ("f32", "f64") else "0"
                a(f"    {f.name}: {_py_field_type(f)} = {default}")
            else:
                zero = "0.0" if f.type in ("f32", "f64") else "0"
                a(f"    {f.name}: tuple = field("
                  f"default_factory=lambda: ({zero},) * {f.count})")
        a("")
        a("    def pack(self) -> bytes:")
        flat = ", ".join(
            (f"*self.{f.name}" if f.count != 1 else f"self.{f.name}")
            for f in arg.fields)
        a(f"        return _{_screaming(arg.name)}_STRUCT.pack({flat})")
        a("")
        a("    @classmethod")
        a(f"    def unpack(cls, data: bytes) -> '{sname}':")
        a(f"        vals = _{_screaming(arg.name)}_STRUCT.unpack(data[:{arg.size}])")
        a("        it = iter(vals)")
        ctor = ", ".join(
            (f"tuple(next(it) for _ in range({f.count}))" if f.count != 1
             else "next(it)")
            for f in arg.fields)
        a(f"        return cls({ctor})")
        a("")

    a("# ── Hand axis-6 allow-table ──────────────────────────────────────────────")
    a("# RpcMethod ids the can-bridge forwards to the hand ODrive (axis 6); the")
    a("# single source mirrored by the firmware JbUdp::hand_axis6_permitted predicate.")
    a("HAND_AXIS6_PERMITTED = frozenset({")
    for name in HAND_AXIS6_PERMITTED:
        a(f"    int(RpcMethod.{name}),")
    a("})")
    a("")
    a("def hand_axis6_permitted(method: int) -> bool:")
    a('    """True iff `method` may be forwarded to the hand ODrive (axis 6)."""')
    a("    return int(method) in HAND_AXIS6_PERMITTED")
    a("")
    return "\n".join(L)


def _py_field_type(f: Field) -> str:
    return "float" if f.type in ("f32", "f64") else "int"


# ───────────────────────────────────────────────────────────────────────────
# Markdown doc generation
# ───────────────────────────────────────────────────────────────────────────

def _md_cell(s: str) -> str:
    # Escape `|` so a comment containing it (e.g. a flags bitset "A|B|C") renders
    # inside one table cell instead of splitting the row across extra columns.
    return s.replace("|", r"\|")


def generate_markdown() -> str:
    L = []
    a = L.append
    a("# Jetson ↔ can-bridge Teensy — UDP protocol")
    a("")
    a("> AUTO-GENERATED by `config/generate_udp_protocol.py` — **do not edit by hand**.")
    a("> Regenerate: `python config/generate_udp_protocol.py`")
    a("")
    a("This is the single source of truth for the wire protocol between the Jetson")
    a("and the new can-bridge Teensy 4.1.")
    a("")
    a("## Framing")
    a("")
    a("Every datagram is one fixed-layout, typed frame. **No COBS** — UDP datagrams")
    a("already carry message boundaries, so stream-framing is redundant; a fixed")
    a("per-type layout is zero-allocation and deterministic-timing, which the hard")
    a("real-time firmware requires.")
    a("")
    a("```")
    a("offset size field     type      notes")
    a("0      2    magic     u16 LE    0x4A42 (\"JB\")")
    a("2      1    version   u8        PROTOCOL_VERSION")
    a("3      1    msg_type  u8        MsgType")
    a("4      2    seq       u16 LE    per-(channel,direction) counter")
    a("6      2    length    u16 LE    payload byte count")
    a("8      N    payload   ...       type-specific (below)")
    a("8+N    2    crc16     u16 LE    CRC-16/CCITT-FALSE over bytes [0 .. 8+N-1]")
    a("```")
    a("")
    a("CRC-16/CCITT-FALSE: poly `0x1021`, init `0xFFFF`, no input/output reflection,")
    a("no final XOR. Computed over the header and payload (everything before the CRC).")
    a("")
    a("## Channels (UDP ports)")
    a("")
    a(f"- **Port {[v for n,v,_,_ in CONSTANTS if n=='PORT_STREAM'][0]} (STREAM)** — high-rate push: setpoint downlink, telemetry/")
    a("  diagnostic/profile/heartbeat uplink.")
    a(f"- **Port {[v for n,v,_,_ in CONSTANTS if n=='PORT_RPC'][0]} (RPC)** — request/response with retry-on-timeout: gain")
    a("  writes, state changes, encoder-search, SDO, homing, and the time-of-day query.")
    a(f"- **Port {[v for n,v,_,_ in CONSTANTS if n=='PORT_EVENT'][0]} (EVENT)** — T→J only: STOP_EVENT, the lane-group")
    a("  STOP / refusal / resume edges (can-bridge FW 56), within 2 ms of the ISR edge, repeated at +2 and +5 ms.")
    a("")
    a("Static IPs: Teensy `192.168.42.2`, Jetson `192.168.42.1` (`/30` point-to-point).")
    a("")
    a("## Constants")
    a("")
    a("| Name | Value | Notes |")
    a("|------|------:|-------|")
    for name, val, ctype, comment in CONSTANTS:
        vstr = f"0x{val:04X}" if name == "MAGIC" else str(val)
        a(f"| `{name}` | {vstr} | {_md_cell(comment)} |")
    a("")
    a("## Enums")
    a("")
    for enum_name, members in ENUMS.items():
        a(f"### {enum_name}")
        a("")
        a("| Member | Value | Notes |")
        a("|--------|------:|-------|")
        hexfmt = ENUM_WIDTH[enum_name] == "u16" or enum_name == "MsgType"
        for member, value, comment in members:
            vstr = (f"0x{value:04X}" if ENUM_WIDTH[enum_name] == "u16"
                    else f"0x{value:02X}" if enum_name == "MsgType" else str(value))
            a(f"| `{member}` | {vstr} | {_md_cell(comment)} |")
        a("")
    a("## Messages")
    a("")
    for msg in MESSAGES:
        a(f"### {msg.name} (`MsgType.{msg.msg_type}`, {msg.direction}, {msg.port} port)")
        a("")
        a(f"{msg.summary.strip()}")
        a("")
        if msg.name in VARIABLE_TAIL:
            a(f"Fixed head **{msg.payload_size} bytes**, followed by a variable blob.")
        else:
            a(f"Payload **{msg.payload_size} bytes**. Python struct fmt: `{msg.struct_fmt}`.")
        a("")
        a("| Field | Type | Count | Notes |")
        a("|-------|------|------:|-------|")
        for f in msg.fields:
            a(f"| `{f.name}` | {f.type} | {f.count} | {_md_cell(f.comment)} |")
        a("")
    a("## RPC method arguments")
    a("")
    a("Per-method argument blobs riding inside an `RpcRequest` (and the one")
    a("result blob). Packed, little-endian. The firmware `rpc.h` consumes the")
    a("generated `JbUdp::RpcArgs::*` structs; `teensy_link/rpc_args.py`")
    a(f"wraps the generated Python. `AXIS_ALL = 0x{AXIS_ALL:X}` broadcasts to all legs.")
    a("")
    for arg in RPC_ARGS:
        a(f"### {arg.name} (`{arg.methods}`)")
        a("")
        a(f"**{arg.size} bytes**. Python struct fmt: `{arg.struct_fmt}`.")
        a("")
        a("| Field | Type | Notes |")
        a("|-------|------|-------|")
        for f in arg.fields:
            a(f"| `{f.name}` | {f.type} | {_md_cell(f.comment)} |")
        a("")
    return "\n".join(L)


# ───────────────────────────────────────────────────────────────────────────
# Main
# ───────────────────────────────────────────────────────────────────────────

def _write(path: Path, content: str):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(content, encoding="utf-8")
    print(f"Generated: {path.relative_to(REPO_ROOT)}")


def _deliver(path: Path, content: str):
    if path.parent.exists():
        path.write_text(content, encoding="utf-8")
        print(f"Delivered: {path.relative_to(REPO_ROOT)}")
    else:
        print(f"Skipped (dir not found): {path}")


def main():
    cpp = generate_cpp()
    py = generate_python()
    md = generate_markdown()

    _write(OUTPUT_DIR / "udp_protocol.h", cpp)
    _write(OUTPUT_DIR / "udp_protocol.py", py)
    _write(DOCS_PATH, md)

    _deliver(FIRMWARE_DIR / "udp_protocol.h", cpp)
    _deliver(JETSON_TOOLS_DIR / "udp_protocol.py", py)

    # Self-report sizes — handy sanity check at generation time.
    print("\nMessage payload sizes:")
    for msg in MESSAGES:
        tag = " (fixed head)" if msg.name in VARIABLE_TAIL else ""
        print(f"  {msg.name:14s} type=0x{dict((m,v) for m,v,_ in ENUMS['MsgType'])[msg.msg_type]:02X} "
              f"{msg.payload_size:4d} B  frame={8 + msg.payload_size + 2:4d} B{tag}")


if __name__ == "__main__":
    main()
