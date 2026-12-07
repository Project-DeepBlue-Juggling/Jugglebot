"""Cross-language consistency tests for the Jetson <-> Teensy UDP protocol.

The protocol is generated from a single source (`config/generate_udp_protocol.py`)
into a C++ header, a Python module, and a markdown doc. These tests enforce that:

  1. The CRC-16/CCITT-FALSE implementation matches the canonical check value.
  2. Every message round-trips through pack/unpack and frame encode/decode.
  3. Framing rejects bad magic, bad version, length mismatch, and CRC corruption.
  4. The **committed generated files are in sync with the generator** — i.e. nobody
     hand-edited a generated artifact and nobody forgot to regenerate. This is the
     real cross-language guard: the C++ header and Python module both come from the
     same SPEC, so byte-layout drift between them is structurally impossible as long
     as the committed files equal a fresh generation.
  5. The C++ packed-struct sizes (from `static_assert`) equal the Python sizes.

Pure stdlib + the generated module — no ROS2, no hardware. Runs in `pytest tests/`.
"""

from __future__ import annotations

import importlib.util
import re
import sys
from pathlib import Path

import pytest

_REPO_ROOT = Path(__file__).resolve().parents[2]
_GEN_SCRIPT = _REPO_ROOT / "config" / "generate_udp_protocol.py"
_CPP_COMMITTED = _REPO_ROOT / "config" / "generated" / "udp_protocol.h"
_PY_COMMITTED = _REPO_ROOT / "config" / "generated" / "udp_protocol.py"
_FIRMWARE_CPP = _REPO_ROOT / "ros_ws" / "src" / "jugglebot" / "Teensy_code_canbridge" / "udp_protocol.h"
_JETSON_PY = _REPO_ROOT / "tools" / "probes" / "teensy_link_profiling" / "jetson" / "udp_protocol.py"


def _load_generator():
    spec = importlib.util.spec_from_file_location("gen_udp_protocol", _GEN_SCRIPT)
    mod = importlib.util.module_from_spec(spec)
    # Register before exec so @dataclass annotation resolution can find the
    # module in sys.modules (Python 3.8 dataclasses gotcha).
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def gen():
    return _load_generator()


@pytest.fixture(scope="module")
def proto():
    # config/generated is on sys.path via tests/conftest.py
    import udp_protocol
    return udp_protocol


# ── 1. CRC ──────────────────────────────────────────────────────────────────

def test_crc16_canonical_check_value(proto):
    # CRC-16/CCITT-FALSE of the ASCII string "123456789" is 0x29B1.
    assert proto.crc16_ccitt(b"123456789") == 0x29B1


def test_crc16_matches_generator(gen, proto):
    for blob in (b"", b"\x00", b"JB", bytes(range(256))):
        assert proto.crc16_ccitt(blob) == gen.crc16_ccitt(blob)


# ── 2. Round-trips ────────────────────────────────────────────────────────────

@pytest.mark.parametrize("name", [
    "Setpoint", "HeartbeatJ2T", "Telemetry", "Diagnostic",
    "HeartbeatT2J", "Profile", "PlatformFrame", "HandCmdEcho", "HandSensor",
    "CanErrors", "BridgeTxDiag", "BridgeIdentity", "LegClampDiag", "PlatformImuBatch",
    "EncoderAge",
    "RpcRequest", "RpcResponse",
])
def test_message_pack_unpack_roundtrip(proto, gen, name):
    # Build an instance with deterministic field values derived from the spec,
    # so we exercise arrays, mixed widths, and pad fields.
    msg_spec = next(m for m in gen.MESSAGES if m.name == name)
    cls = getattr(proto, name)
    kwargs = {}
    counter = 1
    for fld in msg_spec.fields:
        if fld.type in ("f32", "f64"):
            vals = [round(0.125 * (counter + i), 3) for i in range(fld.count)]
        else:
            vals = [(counter + i) % 200 for i in range(fld.count)]
        counter += fld.count
        kwargs[fld.name] = vals[0] if fld.count == 1 else tuple(vals)
    inst = cls(**kwargs)
    payload = inst.pack()
    size_const = getattr(proto, f"{_screaming(name)}_SIZE")
    assert len(payload) == size_const

    rt = cls.unpack(payload)
    for fld in msg_spec.fields:
        a, b = getattr(inst, fld.name), getattr(rt, fld.name)
        if fld.type in ("f32", "f64"):
            if fld.count == 1:
                assert abs(a - b) <= 1e-3
            else:
                assert all(abs(x - y) <= 1e-3 for x, y in zip(a, b))
        else:
            assert a == b


@pytest.mark.parametrize("name,msg_type_member", [
    ("Setpoint", "SETPOINT"), ("Telemetry", "TELEMETRY"),
    ("HeartbeatT2J", "HEARTBEAT_T2J"), ("Profile", "PROFILE"),
    ("PlatformFrame", "PLATFORM_FRAME"), ("HandCmdEcho", "HAND_CMD_ECHO"),
    ("HandSensor", "HAND_SENSOR"), ("CanErrors", "CAN_ERRORS"),
    ("BridgeTxDiag", "BRIDGE_TX_DIAG"), ("BridgeIdentity", "BRIDGE_IDENTITY"),
    ("LegClampDiag", "LEG_CLAMP_DIAG"), ("PlatformImuBatch", "PLATFORM_IMU_BATCH"),
    ("EncoderAge", "ENCODER_AGE"),
])
def test_frame_encode_decode_roundtrip(proto, gen, name, msg_type_member):
    msg_spec = next(m for m in gen.MESSAGES if m.name == name)
    cls = getattr(proto, name)
    kwargs = {f.name: (0 if f.count == 1 else tuple([0] * f.count)) for f in msg_spec.fields}
    payload = cls(**kwargs).pack()
    mt = int(getattr(proto.MsgType, msg_type_member))
    frame = proto.encode_frame(mt, 1234, payload)
    assert len(frame) == proto.HEADER_SIZE + len(payload) + proto.CRC_SIZE
    got_mt, got_seq, got_pl = proto.decode_frame(frame)
    assert got_mt == mt and got_seq == 1234 and got_pl == payload


# ── 3. Framing rejection ──────────────────────────────────────────────────────

def test_frame_rejects_bad_magic(proto):
    frame = bytearray(proto.encode_frame(int(proto.MsgType.HEARTBEAT_J2T), 0,
                                         proto.HeartbeatJ2T().pack()))
    frame[0] ^= 0xFF
    with pytest.raises(ValueError, match="magic"):
        proto.decode_frame(bytes(frame))


def test_frame_rejects_bad_version(proto):
    frame = bytearray(proto.encode_frame(int(proto.MsgType.HEARTBEAT_J2T), 0,
                                         proto.HeartbeatJ2T().pack()))
    frame[2] = 0xEE  # version byte
    with pytest.raises(ValueError, match="version"):
        proto.decode_frame(bytes(frame))


def test_frame_rejects_crc_corruption(proto):
    frame = bytearray(proto.encode_frame(int(proto.MsgType.TELEMETRY), 0,
                                         proto.Telemetry().pack()))
    frame[10] ^= 0x01  # flip a payload bit
    with pytest.raises(ValueError, match="CRC"):
        proto.decode_frame(bytes(frame))


def test_frame_rejects_length_mismatch(proto):
    frame = proto.encode_frame(int(proto.MsgType.TELEMETRY), 0, proto.Telemetry().pack())
    with pytest.raises(ValueError):
        proto.decode_frame(frame[:-1])  # truncate → length inconsistent


# ── 4. Generated files in sync with the generator (single-source guard) ───────

def test_committed_cpp_matches_generator(gen):
    assert _CPP_COMMITTED.read_text() == gen.generate_cpp(), (
        "config/generated/udp_protocol.h is stale — run "
        "`python config/generate_udp_protocol.py`")


def test_committed_python_matches_generator(gen):
    assert _PY_COMMITTED.read_text() == gen.generate_python(), (
        "config/generated/udp_protocol.py is stale — run "
        "`python config/generate_udp_protocol.py`")


def test_delivered_copies_match_canonical():
    assert _FIRMWARE_CPP.read_text() == _CPP_COMMITTED.read_text(), (
        "Teensy_code_canbridge/udp_protocol.h differs from config/generated — regenerate")
    assert _JETSON_PY.read_text() == _PY_COMMITTED.read_text(), (
        "jetson/udp_protocol.py differs from config/generated — regenerate")


# ── 5. C++ static_assert sizes == Python sizes ────────────────────────────────

def test_cpp_struct_sizes_match_python(gen, proto):
    cpp = _CPP_COMMITTED.read_text()
    # Header is fixed at 8.
    assert "static_assert(sizeof(Header) == 8" in cpp
    for msg in gen.MESSAGES:
        sname = f"{msg.name}Payload"
        m = re.search(rf"static_assert\(sizeof\({sname}\) == (\d+)", cpp)
        assert m, f"no size static_assert for {sname}"
        cpp_size = int(m.group(1))
        py_size = getattr(proto, f"{_screaming(msg.name)}_SIZE")
        assert cpp_size == py_size == msg.payload_size, (msg.name, cpp_size, py_size)


def test_cpp_field_order_matches_python_struct(gen):
    """C++ struct field declarations appear in the same order as the spec fields."""
    cpp = _CPP_COMMITTED.read_text()
    for msg in gen.MESSAGES:
        block = re.search(rf"struct {msg.name}Payload \{{(.*?)\}};", cpp, re.DOTALL)
        assert block, msg.name
        decl_names = re.findall(r"\b(?:uint\d+_t|int\d+_t|float|double)\s+(\w+)",
                                block.group(1))
        spec_names = [f.name for f in msg.fields]
        assert decl_names == spec_names, (msg.name, decl_names, spec_names)


def test_cpp_rpc_arg_sizes_match_python(gen, proto):
    """C++ RpcArgs static_assert sizes == Python sizes for every RPC arg/result
    struct (incl. Phase-3 ResultAxisVersions, the first RpcArg with an array field —
    mask byte + axis-major raw, the GET_AXIS_VERSIONS wire blob both ends use)."""
    cpp = _CPP_COMMITTED.read_text()
    assert "ResultAxisVersions" in {a.name for a in gen.RPC_ARGS}, \
        "ResultAxisVersions missing from the generator RPC_ARGS"
    for arg in gen.RPC_ARGS:
        m = re.search(rf"static_assert\(sizeof\({arg.name}\) == (\d+)", cpp)
        assert m, f"no size static_assert for {arg.name}"
        cpp_size = int(m.group(1))
        py_size = getattr(proto, f"{_screaming(arg.name)}_SIZE")
        assert cpp_size == py_size == arg.size, (arg.name, cpp_size, py_size, arg.size)


def _screaming(camel: str) -> str:
    # Must match generate_udp_protocol._screaming (split only on lowercase→capital).
    out = []
    for i, c in enumerate(camel):
        if c.isupper() and i > 0 and camel[i - 1].islower():
            out.append("_")
        out.append(c.upper())
    return "".join(out)


# ── 6. PROTOCOL_VERSION freeze + wire-layout freeze (Fable-5 hardening [15]) ───
#
# Coverage gap 16 (canhub-hardening.md): "PROTOCOL_VERSION layout freeze absent
# (one violation shipped in 0935c63)." A layout change WITHOUT a version bump ships
# two firmwares that memcpy incompatible structs at the same version — silent, and
# exactly what bit 0935c63. The version freeze pins the constant (a bump is
# deliberate + fleet-wide); the layout freeze hashes the entire on-wire contract so
# ANY field/size/enum change forces either a version bump or a deliberate re-pin.

def _spec_const(gen, name):
    return next(v for (n, v, *_rest) in gen.CONSTANTS if n == name)


def test_protocol_version_frozen(gen, proto):
    """PROTOCOL_VERSION is pinned across generator + Python module + C++ header.
    Bumping it is an INCOMPATIBLE-wire change that requires reflashing the whole
    fleet — this makes the bump deliberate and keeps all three artifacts in lockstep."""
    spec_ver = _spec_const(gen, "PROTOCOL_VERSION")
    assert spec_ver == 16, (  # 15→16 (FW 57: ladder ownership + safety block, LADDER_EVENT 0x98); 14→15 (FW 54: 466 B deep Setpoint, STOP_EVENT on PORT_EVENT); 13→14: 0x6E0 tilt fields become 0.1 mrad counts (can-bridge
                              # FW 43, 2026-11-10, BUG-7) — no layout change, darkness
                              # is the lockstep guard against a ten-times-wrong offset.
                              # 12→13: the firmware STOP record (can-bridge FW 42,
                              # 2026-11-08, FEAT-46) — HeartbeatT2J GROWS 190→380 B by
                              # one record per lane group (sr_* fields); darkness vs any
                              # FW ≤ 41 board is intended.
                              # 11→12: downlink loss accounting (can-bridge FW 40,
                              # 2026-11-06, FEAT-41) — HeartbeatT2J GROWS 158→190 B by
                              # eight cumulative u32 (dn_rx_setpoints, dn_queue_dropped,
                              # dn_seq_gaps, dn_crc_errors, sched_frames, sp_seq_drops,
                              # sp_no_hand, sp_no_sched); a grown heartbeat fails the
                              # exact-size decode ⇒ incompatible; darkness vs any
                              # FW ≤ 39 board is intended.
                              # 10→11: scheduled-lane observability (can-bridge FW 38,
                              # 2026-11-03, BUG-58) — HeartbeatT2J GROWS 126→158 B by
                              # five cumulative sched_* counters and the per-window
                              # frame-age census (rx_age_max_us + 4 buckets); a grown
                              # heartbeat misreads every counter ⇒ incompatible;
                              # darkness vs any FW ≤ 37 board is intended.
                              # 9→10: BB absolute release (can-bridge FW 29, 2026-10-12) —
                              # ArgBbThrow.delay_s (f32, relative-on-receipt) became
                              # release_wall_us (u64, absolute) and BB_THROW gained
                              # ResultBbThrow + ERR_RELEASE_PAST/TOO_SOON/TOO_FAR; a
                              # delay read as an epoch throws at the wrong instant ⇒
                              # incompatible; darkness vs any FW ≤ 28 board is intended.
                              # 8→9: axis-silence watchdog (can-bridge FW 23, 2026-09-15) —
                              # HeartbeatT2J GROWS by the CAN_BUS_DOWN trip latch
                              # (can_fault_leg/age_ms/count) + flags bits 16-22
                              # HB_STALE_MASK; CacheDiag GROWS by hb_frames[7]. The
                              # fatal predicate moved off the 10 Hz heartbeat onto
                              # any-frame axis liveness, so the heartbeat becomes a
                              # DIAGNOSTIC and needed a wire home. Both structs grow ⇒
                              # incompatible; darkness vs any FW ≤ 22 board is intended.
                              # 7→8: Setpoint + v2[7] + hand_ff_gain, HAS_V2/HAS_SCHED flag
                              # bits, HeartbeatT2J scheduled-playback promotion
                              # diagnostics + flags bits 14/15 (2026-09-14, hand C2 /
                              # can-bridge FW 22 — payload 208→240 B; darkness against
                              # any FW ≤ 21 board is the intended failure).   # 1→2: Diagnostic homing_result ([18A]); 2→3: HeartbeatT2J
                              # leg guard-deviation diagnostics (2026-07-10 forensics);
                              # 3→4: Diagnostic bus_current + heartbeat_seen flag
                              # (2026-07-24 BB robot_state restoration — payload 36→40 B);
                              # 4→5: Profile 3rd CAN slot can3_* (cone role traffic,
                              # 2026-07-31 — payload 66→76 B, fields appended);
                              # 5→6: Setpoint 6→7 lanes (index 6 = hand) + the v1[7]
                              # exact-velocity array + HAS_HAND/HAS_V1 flag bits
                              # (2026-09-01, unified-7dof-planner Phase 2 — payload
                              # 156→208 B; total link darkness vs FW ≤ 16 until the
                              # lockstep Phase 3 flash, loud and fail-closed by design);
                              # 6→7: HAND_TRAJ_CMD / HAND_SOURCE_SET / ERR_HAND_SOURCE
                              # REMOVED, HeartbeatT2J flags bit 6 (hand_source) retired
                              # and the BridgeTxDiag hand_ops counters dropped
                              # (2026-09-11, skill-stack R1 one-hand-master — removing
                              # message types is a wire change and darkness against any
                              # FW ≤ 20 board is the intended failure)
        f"PROTOCOL_VERSION changed to {spec_ver}. If this is an intentional "
        "incompatible-wire bump: update this pin, re-pin test_wire_layout_frozen, and "
        "reflash the whole fleet (Jetson + Teensy ship the same version).")
    assert proto.PROTOCOL_VERSION == spec_ver, "generated Python module out of sync"
    cpp = _CPP_COMMITTED.read_text()
    assert f"constexpr uint8_t PROTOCOL_VERSION = {spec_ver}u;" in cpp, (
        "C++ header PROTOCOL_VERSION differs from the spec")


def test_wire_layout_frozen(gen):
    """A stable hash over the ENTIRE wire contract — every message's field
    types/counts/order + payload size, every RPC-arg layout, the framed MsgType
    values, and the framing constants. ANY on-wire layout change flips this hash,
    forcing the author to either bump PROTOCOL_VERSION (incompatible) or, for a
    backward-compatible ADDITION, re-pin _EXPECTED deliberately. This is the guard
    the 0935c63 layout-without-bump regression would have tripped."""
    import hashlib
    h = hashlib.sha256()
    for c in ("PROTOCOL_VERSION", "MAGIC", "HEADER_SIZE", "CRC_SIZE", "MAX_PAYLOAD"):
        h.update(f"{c}={_spec_const(gen, c)};".encode())
    for msg in gen.MESSAGES:
        h.update(f"MSG {msg.name} type={msg.msg_type} sz={msg.payload_size} "
                 f"fmt={msg.struct_fmt};".encode())
        for f in msg.fields:
            h.update(f" {f.name}:{f.type}x{f.count}".encode())
    for arg in gen.RPC_ARGS:
        h.update(f"ARG {arg.name} sz={arg.size} fmt={arg.struct_fmt};".encode())
        for f in arg.fields:
            h.update(f" {f.name}:{f.type}x{f.count}".encode())
    for member, value, *_ in gen.ENUMS["MsgType"]:
        h.update(f"MT {member}={value};".encode())
    digest = h.hexdigest()
    # Re-pinned for the ADDITIVE Ball Butler Get_Version RPC (2026-09-09,
    # can-bridge FW 20): one new arg struct, ResultBbAxisVersions (u8
    # received_mask + u8 raw[16] = NUM_BB_AXES*8, 17 B), behind one new
    # RpcMethod GET_BB_AXIS_VERSIONS 0x005A. It restores the Ball Butler half of
    # can_node's BOOT firmware check, which commit 5875531 dropped when BB moved
    # to teensy_bridge_node over the now-removed USB-CAN and deferred to a
    # "phase B ... by decoding axes 7+8 on CAN1 and surfacing the result via
    # teensy_bridge_node (a new T2J flag or RPC)" that never landed. The RX
    # decode arrived long ago; this is the version half, as exactly the RPC that
    # message anticipated.
    # WHY A NEW STRUCT RATHER THAN WIDENING ResultAxisVersions. That blob is a
    # fixed u8[NUM_AXES*8] = u8[56] and its decode is an exact-size unpack on
    # both ends, so growing it to 9 axes would be an INCOMPATIBLE change — a
    # PROTOCOL_VERSION bump and a lockstep flash, to add two display rows and a
    # BB validation the orchestrator does not gate on. A second struct behind a
    # second method costs neither.
    # No MsgType is added and no existing message, arg or framing constant moves
    # — this is a new RpcMethod id inside the existing RpcRequest envelope — so
    # PROTOCOL_VERSION deliberately stays at 6 (the PLATFORM_FW_* /
    # HAND_SOURCE_SET precedent directly below: a board that predates the id
    # answers ERR_UNKNOWN_METHOD, loudly, and the two ends deploy in either
    # order — which here they again explicitly DO, the host decode shipping
    # while FW 20 is written and NOT flashed).
    # Previous pin: aed51051d7004a0d2809da9c3f62e16a5444e949fa055b806fdcd3db54096d45
    #   (the ADDITIVE Platform firmware-over-CAN RPC args — 2026-09-09,
    #    can-bridge FW 19).
    #
    # Re-pinned for the ADDITIVE Platform firmware-over-CAN RPC args (2026-09-09,
    # can-bridge FW 19): three new arg structs behind four new RpcMethods —
    # ArgPlatformFwBegin (u32 image_len, 4 B), ArgPlatformFwData (u16 seq, u8 n,
    # u8 payload[5] — 8 B) and ArgPlatformFwVerify (u32 crc32, 4 B); the fourth
    # method, PLATFORM_FW_COMMIT, is payloadless and has no struct. The Platform
    # Teensy's USB port is damaged, so its firmware now arrives over CAN3 through
    # the bridge's TYPED relay (BEGIN → DATA×N → VERIFY → COMMIT, each RPC laid
    # out firmware-side onto one 0x6F0 frame; the Platform answers on 0x6F1 and
    # the bridge uplinks that reply verbatim as an existing PLATFORM_FRAME).
    # No MsgType is added and no existing message, arg or framing constant moves
    # — these are new RpcMethod ids 0x0056-0x0059 inside the existing RpcRequest
    # envelope — so PROTOCOL_VERSION deliberately stays at 6 (the HAND_SOURCE_SET
    # precedent directly below: a board that predates the ids answers the unknown
    # method ERR_UNKNOWN_METHOD, loudly, and the two ends deploy in either order).
    # Previous pin: b5c54dbe1a44a464e48f691ac6be097c46c537832fd0c7706c02e21d23a9620c
    #   (the ADDITIVE HAND_SOURCE_SET RPC arg — 2026-09-02, can-bridge FW 17).
    #
    # Re-pinned for the ADDITIVE HAND_SOURCE_SET RPC arg (2026-09-02,
    # unified-7dof-planner Phase 3, can-bridge FW 17): a new 1-byte
    # ArgHandSource (u8 source: 0 = LEGACY_STROKE, 1 = STREAMED) for the new
    # RpcMethod HAND_SOURCE_SET 0x0055 — the firmware hand-mastery latch's only
    # switch. Additive on every axis of the contract: no existing message, arg
    # or framing constant moved, no MsgType changed (RPC methods ride the
    # RpcRequest envelope, not a MsgType), so PROTOCOL_VERSION deliberately
    # stays at 6 (the LegCmd / HandSensor precedent — an FW ≤ 16 board answers
    # the unknown method ERR_UNKNOWN_METHOD, loudly). The same commit also adds
    # RpcStatus ERR_HAND_SOURCE 0x0007 and HeartbeatT2JFlags
    # HAND_SOURCE_STREAMED 0x40 — neither is hashed here (statuses and flag
    # enums are additive by construction), listed so the re-pin names the whole
    # wire delta.
    # Previous pin: 989e50132fdff55a20507e4ecbf58cc92d3cff4d5f01f62c7f4787ab6e54d946
    #   (the INCOMPATIBLE Setpoint v6 widening — 2026-09-01, PROTOCOL_VERSION 6).
    #
    # Re-pinned for the INCOMPATIBLE Setpoint v6 widening (2026-09-01,
    # unified-7dof-planner Phase 2): every Setpoint f32 array widens 6 → 7
    # (index 6 = the hand lane, ODrive-convention absolute rev, no sign flip —
    # the firmware's encode_leg_setpoint already owns the per-axis wire
    # scales) and a new v1 f32[7] array — the exact velocity at the u1 knot —
    # lands after torque_ff behind new flag bit 3 HAS_V1 (bit 2 = HAS_HAND).
    # Payload 156 → 208 B. This is NOT an additive change: the Setpoint decode
    # is an exact-size unpack on both ends, so PROTOCOL_VERSION bumps 5 → 6
    # and the link is DELIBERATELY dark against any FW ≤ 16 board until the
    # Phase 3 lockstep flash (decode_frame hard-rejects on version, both
    # directions — loud and fail-closed, never a silent struct mismatch).
    # Why one widened frame instead of an additive HandSetpoint MsgType: the
    # ISR latches ONE staging slot atomically; two frames per knot would need
    # cross-frame latch coherence, a torn-knot class (hand and legs from
    # different knots in one tick) that single-frame widening makes
    # structurally impossible. See plans/archived/unified-7dof-planner.md § 2.3.
    # Previous pin: e7af7d13a5be329319b7dc0715a3c5bba1c6318ea111be703ad697453c7ed624
    #   (additive RING_DIAG 0x92 103 B — 2026-08-14 can-bridge FW 13).
    #
    # Re-pinned for the additive RING_DIAG message (2026-08-14, can-bridge FW 13,
    # the bridge-temporal arc): MsgType RING_DIAG 0x92 + a 103 B payload, plus a
    # new RingDiagFlags enum. It carries, per bus and per 1 s window, the CAN RX
    # ring's TRUE occupancy (derived from the ring's head/tail indices, probed the
    # instant after the drain loop finishes) beside the `_available` count the
    # rest of the firmware believes, the leak's high-water mark over every 1 kHz
    # service tick, and the hardware FIFO overflow/warning counts that upstream
    # FlexCAN_T4 clears without counting; plus two jugglebot-bus cross-checks —
    # delivery lag off the FlexCAN hardware capture timestamp, and the hand-sensor
    # SDO round-trip floor.
    # WHY IT COULD NOT BE A FIELD ON CACHE_DIAG 0x91. That frame already carries
    # rx_depth_hwm and rx_cap_hits, but both are computed from getRXQueueCount(),
    # which returns `_available` — the very counter the defect corrupts. They are
    # blind to this failure by construction. A new frame also avoids resizing a
    # payload whose decode is an exact-size unpack.
    # Backward-compatible ADDITION — no existing message, arg or framing constant
    # moved — so PROTOCOL_VERSION deliberately stays at 5 (the LegCmd /
    # HandSensor / CanErrors / ClockDiag / CacheDiag precedent: an old Jetson
    # ignores the unknown msg_type, a new one renders never-seen as unknown, and
    # the two ends deploy in either order — which here they again explicitly DO,
    # the host decode shipping while FW 13 is written and NOT flashed).
    # Previous pin: 6829255fff74613beb5de7524f623bf03d299eab2e4e1985cfb39f117bec2618
    #   (additive CACHE_DIAG 0x91 129 B — 2026-08-12 can-bridge FW 12).
    #
    # Re-pinned AGAIN within FW 12 (2026-08-12) for CACHE_DIAG's third per-axis
    # array, enc_frames[7] — the per-axis get_encoder_estimate frame counter,
    # 101 B -> 129 B. Driven by the S1 bag forensics: the per-axis cache VALUE
    # stalls for 30-500 ms in a fat tail (9-18 % of refresh intervals > 30 ms on
    # an aged bridge against 4.3 % fresh) while every AGGREGATE CAN RX counter
    # stays flat and the uplink cadence stays perfect — not a contradiction,
    # because an aggregate cannot see ONE axis of seven go quiet. Differenced
    # across a stall window the counter answers the split nothing else could:
    # still advancing ⇒ frames arrived and the decode ran (a stale estimate came
    # in over the wire); paused ⇒ nothing arrived (the ODrive's broadcast, or a
    # per-axis loss on the bus). FIELD APPENDED TO AN UNRELEASED MESSAGE, not to
    # a deployed one: CACHE_DIAG has never been on a wire (FW 12 is written and
    # unflashed, and no host before this commit decodes 0x91), so the exact-size
    # unpack hazard that forces a new MsgType for a DEPLOYED frame does not
    # apply, and no bag exists that this could invalidate. Every other message is
    # untouched, so PROTOCOL_VERSION deliberately stays at 5.
    # Previous pin: 5ab882feb633f043b8dbbaf27cdb438dafe52d32e3faa5bd4e7b1556241e8526
    #   (CACHE_DIAG 0x91 at 101 B, before enc_frames — same commit, never flashed).
    #
    # Re-pinned for the additive CACHE_DIAG message (2026-08-12, can-bridge
    # FW 12, 'plans/archived/bridge-temporal-trustworthiness.md'):
    # MsgType
    # CACHE_DIAG 0x91 + a 129 B payload carrying, once a second, the per-axis
    # ENCODER-CACHE AGE floor and peak over the window (reduced on-chip from a
    # sample per 100 Hz telemetry tick), the seen-mask that says which axes have
    # ever been cached at all, and the CAN RX-ring depth/cap-hit + decode-discard
    # counters that have been computed on the Teensy since 2026-06-04 /
    # 2026-07-05 and were never uplinked. It is the instrument that decides the
    # question S1 left open — stale encoder cache under the lead clamp, or a leg
    # that genuinely trails.
    # 0x91 OPENS A NEW UPLINK ID BLOCK ABOVE RpcResponse 0x90, because 0x81-0x8F
    # is now full (CLOCK_DIAG took the last one). Nothing was renumbered to make
    # room, and nothing anywhere routes on a MsgType range — the STREAM/RPC split
    # is which socket a frame was sent on, and both ends dispatch through a
    # msg_type table. Backward-compatible ADDITION — no existing message, arg or
    # framing constant moved — so PROTOCOL_VERSION deliberately stays at 5 (the
    # LegCmd / HandSensor / CanErrors / ClockDiag precedent: an old Jetson
    # ignores the unknown msg_type, a new one renders never-seen as unknown, and
    # the two ends deploy in either order — which here they again explicitly DO,
    # the host decode shipping while FW 12 is written but not flashed).
    # Previous pin: 6b66f062444b9b0816db6c7a0bedb6aac0f07ba8a77e7f5a677831fe5ccc6a73
    #   (additive CLOCK_DIAG 0x8F 49 B — 2026-08-11 can-bridge FW 11).
    #
    # Re-pinned for the additive CLOCK_DIAG message (2026-08-11, can-bridge
    # FW 11, 'plans/archived/bridge-temporal-trustworthiness.md'
    # P1): MsgType
    # CLOCK_DIAG 0x8F + a 49 B payload carrying one sample per accepted
    # time-of-day anchor — the pre-slew offset error that set_wall_anchor has
    # always computed and discarded, the exchange RTT, the implied crystal
    # frequency error in ppb, and the 500 Hz interp ladder's recover-slew /
    # Mode-2-extrapolation occupancy over the window since the previous emit.
    # 0x8F was the LAST free uplink id below RPC_RESPONSE 0x90, so nothing was
    # renumbered to make room; a future uplink needs a new id block, not a
    # shuffle of these. Backward-compatible ADDITION — no existing message, arg
    # or framing constant moved — so PROTOCOL_VERSION deliberately stays at 5
    # (the LegCmd / HandSensor / CanErrors precedent: an old Jetson ignores the
    # unknown msg_type, a new one renders never-seen as unknown, and the two ends
    # deploy in either order — which here they explicitly DO, the host decode
    # shipping while FW 11 stays unflashed until after the S1 experiment).
    # Previous pin: 8e1bd0a3dcd370859a781925487a9accee4109554494a40023dd1cf4549794df
    #   (additive BRIDGE_TX_DIAG 0x8D 42 B + BRIDGE_IDENTITY 0x8E 3 B —
    #    2026-08-02 ERR_TIMEOUT attribution instrumentation).
    # Previous pin: 0e1a4a8ea375ddc1155cfb6a75377af527cce98df3e7e8c3a593d37d20a86b31
    #   (Setpoint 6→7 lanes + v1[7], PROTOCOL_VERSION 6 — 2026-09-01).
    # Current pin re-taken 2026-09-11 (skill-stack R1): HAND_TRAJ_CMD /
    #   HAND_SOURCE_SET / ERR_HAND_SOURCE removed, HeartbeatT2J bit 6 retired,
    #   BridgeTxDiag 42→18 B. SUBTRACTIVE, hence PROTOCOL_VERSION 6→7.
    # Re-pinned 2026-09-14 (U2b, same v8 bump, ADDITIVE): ResultHandTorqueScale
    # (u8 state + u8 pad[3] + u32 value + u32 reply_seq + u32 age_ms = 16 B)
    # behind RpcMethod GET_HAND_TORQUE_SCALE 0x005B — the hand ODrive
    # can.input_torque_scale readback that gates the hand torque-FF gain.
    # Previous pin: 4cdef5ed736c0411d2b53271564e35cc07c21faeb7e6d1fd9399bcd68cb5e93e
    #   (v8: Setpoint 208→240 B + ResultHandTorqueScale — 2026-09-14/15, FW 22).
    # Re-pinned 2026-09-15 (FW 23 axis-silence watchdog), INCOMPATIBLE hence
    #   PROTOCOL_VERSION 8→9: HeartbeatT2J 121→126 B (+can_fault_leg u8 /
    #   can_fault_age_ms u16 / can_fault_count u16 — the CAN_BUS_DOWN trip latch,
    #   inserted after the max_dev_* block so the two fault latches read together)
    #   and CacheDiag 129→157 B (+hb_frames[7], the per-axis heartbeat census
    #   beside enc_frames). Both structs GROW, which is as incompatible as
    #   shrinking one.
    # Re-pinned for the ADDITIVE HAND_MOVE_TO RPC (2026-10-04, can-bridge FW 26):
    # two new arg structs, ArgHandMoveTo (u8 axis + f32 target_rev + f32 vel_rps,
    # 9 B) and ResultHandMoveTo (u8 outcome + u8 pad[3] + 3 x f32 + u32, 20 B),
    # behind one new RpcMethod 0x0061. No existing message, arg or MsgType
    # changed, so PROTOCOL_VERSION stays 9 and an FW 25 board answers 0x61 with
    # ERR_UNKNOWN_METHOD. Previous digest:
    #   1201acee8ab2cc6181a561036a2b994dd0c192822be14c5b62e5ba12f8e54e99
    # Re-pinned for the ADDITIVE BB_YAW_ESTIMATE uplink (2026-10-09, can-bridge
    # FW 28 / BB FW 6): MsgType 0x93 + a 24 B payload (u64 t_bridge_us identical
    # to the paired BB_AXIS_ESTIMATES, f32 yaw_deg, f32 yaw_vel_dps, u32
    # yaw_age_us, u32 bb_frames) — BB's yaw at the 100 Hz estimate cadence for
    # /bb/axis_estimates name bb_yaw. No existing message changed, so
    # PROTOCOL_VERSION stays 9; an old host ignores 0x93. Previous digest:
    #   1b70c6cfaf9bab68ae25c66753de991ac9a10c7a5528fe4a8c537732a1db92bc
    # Re-pinned for the INCOMPATIBLE BB absolute release (2026-10-12, can-bridge
    # FW 29, PROTOCOL_VERSION 9→10): ArgBbThrow's 4th field delay_s (f32,
    # relative) became release_wall_us (u64, absolute) — 16→20 B — and
    # ResultBbThrow (i32 lead_us, 4 B) was added. Previous digest:
    #   681bd26e16941f4b55ae8ba83741af1f674510b175f762d862399169339f5250
    # Re-pinned for the ADDITIVE LegClampDiag uplink (2026-10-24, can-bridge FW 31,
    # plan leg-lead-clamp-age-aware.md P1): MsgType 0x94 + 48 B (u32[6]
    # lead_clamp_ticks + u32[6] stale_anchor_ticks, cumulative since boot). No
    # existing message changed, so PROTOCOL_VERSION stays 10; an old host ignores
    # 0x94. Previous digest:
    #   2d9d7b7b0183535b6b486f49dba457cf2c09785126846bc4b8b0345eed946f8a
    # Re-pinned for the ADDITIVE WAVE_CMD RPC (2026-10-19, can-bridge FW 33 -
    # FW 31 on its branch, renumbered at the 2026-10-25 merge with main): one new
    # arg struct ArgWaveCmd (u8 desired + u8 cmd_seq + u8 flags + u8 reserved +
    # u32 session_id, 8 B) behind one new RpcMethod 0x0062, on top of the
    # LegClampDiag pin above. No existing message, arg or MsgType changed, so
    # PROTOCOL_VERSION stays 10 and an FW <= 32 board answers 0x62 with
    # ERR_UNKNOWN_METHOD. Previous digest (LegClampDiag only):
    #   b8f8027feb744910a7d13cb9a464bdb7783945cf7a8f1f5ea9623c68676e288d
    # Re-pinned for the ADDITIVE Diagnostic homing_epoch (2026-10-28, can-bridge
    # FW 34, BUG-18): pad[0] (u8, always zero) becomes homing_epoch, pad shrinks
    # 2 -> 1. Same 40 B payload and offsets. An older host ignores the byte, and a
    # newer host against an FW <= 33 board reads epoch 0 for ever, which never
    # reads newer, so HomingMonitor falls back to its saw_running gate. Both
    # mismatches degrade to the pre-FW 34 behaviour, so PROTOCOL_VERSION stays 10.
    # Previous digest (WAVE_CMD):
    #   2e17196c14b4b94fa7dd198609becd3a4ca30618d6fba7a92448eb0d56254cb3
    # Re-pinned for the INCOMPATIBLE scheduled-lane observability (2026-11-03,
    # can-bridge FW 38, BUG-58, PROTOCOL_VERSION 10→11): HeartbeatT2J GROWS
    # 126→158 B by five u32 sched_* counters, i32 rx_age_max_us and four u16
    # rx_age buckets. Previous digest (homing_epoch):
    #   b90f835978415dcfcc4e49643db9c2041ef6fdc7a518ebcf87e65cd8e50dd877
    # Re-pinned for the INCOMPATIBLE downlink loss accounting (2026-11-06,
    # can-bridge FW 40, FEAT-41, PROTOCOL_VERSION 11→12): HeartbeatT2J GROWS
    # 158→190 B by eight u32 (dn_rx_setpoints, dn_queue_dropped, dn_seq_gaps,
    # dn_crc_errors, sched_frames, sp_seq_drops, sp_no_hand, sp_no_sched).
    # Previous digest (scheduled-lane observability):
    #   e184b76e3d3c82ea08a24ff64e002452a4bf85388c59c6695dc55d062497426f
    # Re-pinned for the ADDITIVE HAND_FAN_SET RPC (2026-11-07, can-bridge FW 41): one
    # new arg struct ArgHandFanSet (u8 mode + f32 on_above_c + f32 off_below_c, 9 B)
    # behind one new RpcMethod 0x0063. No existing message, arg or MsgType changed, so
    # PROTOCOL_VERSION stays 12 and an FW <= 40 board answers 0x63 with
    # ERR_UNKNOWN_METHOD. Previous digest (downlink loss accounting):
    #   46ffadacb138cd393108ff2ff7d1d43ef845fb878e76bedf675e0a384dbda485
    # Re-pinned for the INCOMPATIBLE firmware STOP record (2026-11-08, can-bridge
    # FW 42, FEAT-46, PROTOCOL_VERSION 12→13): HeartbeatT2J GROWS 190→380 B by one
    # record per lane group (sr_seq .. sr_q_depth) and the StopRecordFlags enum.
    # Previous digest (HAND_FAN_SET):
    #   c7006d2abae2d2fd723da7f35ea61e9569f6a2a1650aa6312ec73ed1f080a576
    # Re-pinned for PROTOCOL_VERSION 13 -> 14 (2026-11-10, BUG-7): the hash covers
    # the version constant, and that is the only input that moved. No message,
    # RPC arg or MsgType changed; the 0x6E0 tilt counts ride inside a CAN payload.
    # Previous pin: da1ae9be7eedddfb4ec60776c35309531c4f6783d4c4b96bb6d251c8817724ed
    # Re-pinned for the ADDITIVE Platform IMU relay (2026-11-19, can-bridge FW 45,
    # IDEA-20 P3a): one new message PlatformImuBatch (220 B) on the new MsgType
    # PLATFORM_IMU_BATCH 0x95, two new arg structs ArgPlatformImuCtrl (4 B) and
    # ArgPlatformImuRead (7 B) behind RpcMethods 0x0064 / 0x0065. No existing
    # message, arg or MsgType changed, so PROTOCOL_VERSION stays 14.
    # Previous pin: 27eb4fcdb3cf7bc4031b56fcb83d4ee8010f09da60a64ce88001bbe5bc91d70a
    # Re-pinned for the ADDITIVE ENCODER_AGE uplink (2026-11-25, can-bridge FW 50,
    # FEAT-64): one new message EncoderAge (22 B: u64 t_teensy_us identical to the
    # paired TELEMETRY + u16 age_us[7]) on the new MsgType ENCODER_AGE 0x96, and
    # two u16 constants ENCODER_AGE_NONE 0xFFFF / ENCODER_AGE_MAX 0xFFFE. No
    # existing message, arg or MsgType changed, so PROTOCOL_VERSION stays 14.
    # Previous pin: e3dd17c7dd06a87b37bafd53d04b9ea698ce3e4e3dc315dc7a827c56305dce05
    # Re-pinned for the ADDITIVE ACTIVATE_TO RPC (2026-11-25, can-bridge FW 51,
    # BUG-130): one new arg struct ArgActivateTo (six f32 Leg targets, 24 B) behind
    # one new RpcMethod 0x0066. No existing message, arg or MsgType changed, so
    # PROTOCOL_VERSION stays 14 and an FW <= 50 board answers 0x66 ERR_UNKNOWN_METHOD.
    # Previous pin: e5e2803131cbb1be94af13bf7b03cb8bd87cf22bc5562b93c47359f94912f343
    # Re-pinned 2026-12-07 for PROTOCOL_VERSION 15->16 (can-bridge FW 57, U5): HeartbeatT2J 380->428 B (ladder
    # state + safety block), new LadderEvent 0x98, new LadderId/LadderEventKind/LadderReason enums, ERR_LADDER_ACTIVE.
    # Previous pin: da7f4a2bc6486bba72876639a56a1b3e4f9b2e7861a59d83a0ab461b3efc5f66
    # Re-pinned 2026-12-07 inside the same unflashed 16 (can-bridge FW 57, bus roles): BridgeIdentity 3->6 B by
    # ctrl_jugglebot / ctrl_ball_butler / ctrl_wave_camera (the board's bus role map, BUG-193).
    _EXPECTED = "23cc263734a6d5aff996f4b30b2abda23af6cc3c77758a05df466910f486c550"
    assert digest == _EXPECTED, (
        "The UDP wire LAYOUT changed (a message/arg field layout, a framed MsgType "
        "value, or a framing constant). If INCOMPATIBLE, bump PROTOCOL_VERSION. Either "
        f"way update _EXPECTED to:\n  {digest}")


# ── 7. Codegen lints (Fable-5 hardening [15]) ─────────────────────────────────

def test_all_enum_values_unique(gen):
    """Every enum's member VALUES are unique. A duplicate would alias two wire codes
    (e.g. two RpcMethods sharing an id → the dispatcher runs the wrong handler)."""
    for name, members in gen.ENUMS.items():
        values = [v for (_m, v, *_r) in members]
        dupes = {v for v in values if values.count(v) > 1}
        assert not dupes, f"{name} has duplicate enum values: {sorted(dupes)}"


def test_all_enum_member_names_unique(gen):
    for name, members in gen.ENUMS.items():
        names = [m for (m, *_r) in members]
        dupes = {m for m in names if names.count(m) > 1}
        assert not dupes, f"{name} has duplicate member names: {sorted(dupes)}"


def test_every_message_msg_type_is_a_unique_valid_enum_member(gen):
    """Every Message.msg_type names a real MsgType member, and no two messages claim
    the same MsgType — a collision would make decode_frame route a payload to the
    wrong unpacker."""
    mt_members = {m for (m, *_r) in gen.ENUMS["MsgType"]}
    claimed = {}
    for msg in gen.MESSAGES:
        assert msg.msg_type in mt_members, (
            f"{msg.name}.msg_type={msg.msg_type!r} is not a MsgType member")
        assert msg.msg_type not in claimed, (
            f"MsgType {msg.msg_type} claimed by both {claimed[msg.msg_type]} and {msg.name}")
        claimed[msg.msg_type] = msg.name


def test_payload_and_arg_sizes_within_budget(gen):
    """Every message payload AND every RPC arg fits MAX_PAYLOAD, so a spec addition
    can never define a struct the framing layer would refuse to encode."""
    budget = _spec_const(gen, "MAX_PAYLOAD")
    for msg in gen.MESSAGES:
        assert msg.payload_size <= budget, (msg.name, msg.payload_size, budget)
    for arg in gen.RPC_ARGS:
        assert arg.size <= budget, (arg.name, arg.size, budget)


def test_enum_values_fit_declared_width(gen):
    """Each enum's values fit the wire field width that carries it (ENUM_WIDTH). A
    value wider than its field would truncate on the wire."""
    cap = {"u8": 0xFF, "u16": 0xFFFF, "u32": 0xFFFFFFFF, "u64": (1 << 64) - 1}
    for name, members in gen.ENUMS.items():
        width = gen.ENUM_WIDTH[name]
        for (m, v, *_r) in members:
            assert 0 <= v <= cap[width], f"{name}.{m}={v} does not fit {width}"


def test_max_payload_parity_cpp_python(gen, proto):
    """MAX_PAYLOAD (the framing budget) agrees across generator, Python module, and
    C++ header — so both ends reject the same oversized frames."""
    spec = _spec_const(gen, "MAX_PAYLOAD")
    assert proto.MAX_PAYLOAD == spec, "generated Python MAX_PAYLOAD out of sync"
    cpp = _CPP_COMMITTED.read_text()
    m = re.search(r"constexpr uint16_t MAX_PAYLOAD = (\d+)u;", cpp)
    assert m and int(m.group(1)) == spec, "C++ MAX_PAYLOAD differs from the spec"
