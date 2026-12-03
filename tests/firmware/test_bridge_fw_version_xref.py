"""Cross-reference the can-bridge Teensy's ``FW_VERSION`` against what the host expects.

WHAT THIS GUARDS
----------------
The can-bridge has carried ``FW_VERSION`` in ``canbridge_config.h`` since FW 1,
but until 2026-08-02 it reached exactly one surface: the USB serial boot banner.
From a Jetson session there was no way at all to tell which firmware answered —
no field, no log line, no row — so every bench number was implicitly attributed
to whatever the source tree happened to say at the time.  The 2026-08-01
``ERR_TIMEOUT`` recount is the concrete cost: it reasoned about firmware
behaviour across a session without any evidence of which build was running.

The fix is the additive ``BridgeIdentity`` uplink (MsgType 0x8E) carrying
``FW_VERSION``, and a host-side expected value in ``teensy_link/rpc_args.py``.

Those are two INDEPENDENTLY-AUTHORED constants on purpose (see
``rpc_args.EXPECTED_BRIDGE_FW_VERSION``: the skew being detected is board vs
tree, and one shared generated value would agree with itself in exactly the
situation the check exists to catch).  Independent means they can drift, and a
drifted pair is worse than no check — it either cries wolf on a correctly-flashed
board or silently blesses a stale one.  **This file is the pin.**

Same shape as ``test_platform_fw_version_xref.py``: read the SHIPPED firmware
source rather than a copy of it.

WHAT IS DELIBERATELY NOT ASSERTED
---------------------------------
Nothing here asserts that a skew is *refused*.  It is not, by design — the
version is reported (a ``BRIDGE_FW_CHECK`` log line and the
``link_status/bridge_fw_version`` row) and never enforced.  Same warn-never-refuse
policy as ``ros_ws/docs/platform_fw_version.md``, and here the argument is even
simpler: the skew is purely diagnostic (an FW 8 bridge sends no counters), so a
refusal would convert a reporting gap into an outage.

Stdlib + the pure host module.  No compile, no ROS 2, no numpy, no hardware.
"""

from __future__ import annotations

import os
import re

from teensy_link import rpc_args


_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
_FW_DIR = os.path.join(_REPO_ROOT, 'ros_ws', 'src', 'jugglebot',
                       'Teensy_code_canbridge')
_CONFIG_H = os.path.join(_FW_DIR, 'canbridge_config.h')
_TELEMETRY_CPP = os.path.join(_FW_DIR, 'telemetry.cpp')


def _config_text() -> str:
    with open(_CONFIG_H, 'r', encoding='utf-8') as fh:
        return fh.read()


def _firmware_fw_version() -> int:
    """The shipped ``constexpr uint16_t FW_VERSION`` from canbridge_config.h."""
    m = re.search(r'^constexpr\s+uint16_t\s+FW_VERSION\s*=\s*(\d+)\s*;',
                  _config_text(), re.M)
    assert m is not None, (
        'no `constexpr uint16_t FW_VERSION = N;` in canbridge_config.h — the '
        'can-bridge identity constant was removed or renamed, which restores '
        'the exact defect the 0x8E uplink closed (a Jetson session unable to '
        'name the firmware that produced its numbers)')
    return int(m.group(1))


# ══════════════════════════════════════════════════════════════════════════════
#  The pin: firmware constant == host expectation
# ══════════════════════════════════════════════════════════════════════════════

def test_firmware_fw_version_matches_the_host_expectation():
    """``canbridge_config.h``'s ``FW_VERSION`` == ``EXPECTED_BRIDGE_FW_VERSION``.

    Fails in both drift directions.  Bumping the firmware without the host makes
    a correctly-flashed board report a skew every launch (the operator learns to
    ignore ``BRIDGE_FW_CHECK: FAIL``, which is how a detector dies); bumping the
    host without the firmware makes the check fire on a board that IS current.
    """
    assert _firmware_fw_version() == rpc_args.EXPECTED_BRIDGE_FW_VERSION


def test_zero_is_not_a_can_bridge_release():
    """No release may be numbered 0.

    Unlike the Platform Teensy there is no ``UNVERSIONED`` sentinel here — a
    bridge too old to know about 0x8E sends NOTHING, and absence already renders
    as ``unknown (never seen)``.  0 is reserved anyway, because a
    default-initialised payload reaching the host must never be mistaken for a
    real board reporting a real version.
    """
    assert _firmware_fw_version() > 0
    assert rpc_args.EXPECTED_BRIDGE_FW_VERSION > 0


def test_the_bump_history_records_what_this_version_carries():
    """The constant carries its bump history inline; this version's entry must
    name what it added.

    A version number with no record of what each bump MEANT degrades to a
    changed/unchanged bit, and the operator cannot tell whether a re-flash is
    urgent or cosmetic.  Pinned on the substance of each release, not on prose
    style.

    The history is CUMULATIVE, so every clause below stays asserted as the
    version climbs.  Add a clause for each new release: without one this test
    keeps passing forever on the old clauses while silently covering nothing —
    which is the same "detector dies quietly" failure the module docstring
    describes for a drifted version pin.
    """
    text = _config_text()
    m = re.search(r'^constexpr\s+uint16_t\s+FW_VERSION\s*=\s*\d+\s*;(.*)$',
                  text, re.M)
    assert m is not None
    history = m.group(1)
    # FW 9 — the two additive MsgTypes that release existed for.
    assert '8→9' in history or '8->9' in history, history
    assert 'BridgeTxDiag' in history and 'BridgeIdentity' in history, history
    # FW 10 — the ERR_TIMEOUT fix.  The substance an operator needs is the TX
    # mailbox raise (that is what stops the ~37 % hand-dispatch failures under
    # the 500 Hz leg stream) and, just as important, that the bump is
    # wire-invisible: an FW 9 board decodes identically, so "the link is fine"
    # is NOT evidence that the fix is on the board.
    assert '9→10' in history or '9->10' in history, history
    assert 'setMaxMB' in history, history
    assert 'handphase' in history, history
    # The wire-invisibility is the operationally dangerous half of this release:
    # an FW 9 board decodes every frame identically, so the usual "the link is
    # healthy" reflex says nothing about whether the fix is aboard.  If a future
    # edit drops this phrase, the operator loses the one written warning that
    # BRIDGE_FW_CHECK — not link health — is the check that matters here.
    assert 'NO WIRE CHANGE' in history, history
    # FW 17 — the unified-7dof hand lane.  The substance an operator needs is
    # the INVERSE of the 9→16 warnings: this bump is wire-INCOMPATIBLE (UDP
    # PROTOCOL_VERSION 5→6), so the failure mode of a non-lockstep flash is a
    # totally dark link, not a silently-missing behaviour — and the recovery is
    # named (reflash FW 16 + the pre-v6 host checkout).  The hand-mastery latch
    # and the hand's own guard constants are what the flash actually carries.
    assert '16→17' in history or '16->17' in history, history
    assert 'PROTOCOL_VERSION 5→6' in history or 'PROTOCOL_VERSION 5->6' in history, history
    assert 'LINK DARKNESS' in history, history
    assert 'hand_source' in history, history
    assert 'MAX_DEVIATION_HAND_REV' in history, history
    assert 'MAX_LEAD_HAND_REV' in history, history
    # FW 23 — the axis-silence watchdog.  The substance an operator needs is
    # (a) that a SAFETY PREDICATE changed, not an instrument: the fault that
    # stows the machine now reads any-frame liveness instead of the 10 Hz
    # heartbeat, which is what made the 2026-09-15 double CAN_BUS_DOWN fire on a
    # bus with zero errors; (b) that heartbeat dropouts are now REPORTED and no
    # longer stow; and (c) that the flash is wire-INCOMPATIBLE (PROTOCOL_VERSION
    # 8→9), so a non-lockstep flash is a dark link rather than a missing
    # behaviour.  Without (c) an operator flashing only one end reads the
    # darkness as a cable fault, which is exactly the trap the 16→17 clause
    # above exists to keep documented.
    assert '22→23' in history or '22->23' in history, history
    assert 'CAN_AXIS_SILENCE_TIMEOUT_US' in history, history
    assert 'can_fault_leg' in history, history
    assert 'PROTOCOL_VERSION 8→9' in history or 'PROTOCOL_VERSION 8->9' in history, history
    assert 'DARKNESS' in history, history
    # FW 26 — HAND_MOVE_TO.  From FW 24 the history continues on `// N→N+1:`
    # lines BELOW the constant, so this clause reads the whole file.  The
    # substance: a new hand-MOTION path exists (axis 6 only, ACTIVATE's gates),
    # its reply is deferred, and the bump is wire-compatible (an FW 25 board
    # answers ERR_UNKNOWN_METHOD — the recovery then has relief only).
    m26 = re.search(r'^// 25→26:(.*)$', text, re.M)
    assert m26 is not None, "FW 26 history line missing"
    assert 'HAND_MOVE_TO' in m26.group(1) and 'DEFERRED' in m26.group(1), m26.group(1)
    # FW 27 — hand guard freshness.  The substance: a SAFETY PREDICATE changed
    # on axis 6 in both directions — the deviation guard now IGNORES exceed ticks
    # on a stale (> HAND_DEV_FRESH_US) anchor, and MOTOR_FB_STALE suppression now
    # COVERS the hand — and the bump is wire-invisible, so only BRIDGE_FW_CHECK
    # (not link health) says whether the fix is aboard.
    m27 = re.search(r'^// 26→27:(.*)$', text, re.M)
    assert m27 is not None, "FW 27 history line missing"
    assert 'HAND_DEV_FRESH_US' in m27.group(1), m27.group(1)
    assert 'MOTOR_FB_STALE' in m27.group(1), m27.group(1)
    assert 'NO WIRE CHANGE' in m27.group(1), m27.group(1)
    assert 'NO WIRE CHANGE' in m26.group(1) and 'ERR_UNKNOWN_METHOD' in m26.group(1), m26.group(1)
    # FW 33 — the Wave camera adapter (FW 31 on its branch; renumbered at the
    # 2026-10-25 merge with main, whose FW 31/32 are the leg lead clamp).  The substance: one additive RpcMethod
    # that puts a frame on the CONE-ROLE bus (a new TX path there, presence-gated
    # by can_cone_tx), and the bump is wire-compatible (an FW <= 32 board answers
    # ERR_UNKNOWN_METHOD), so only BRIDGE_FW_CHECK says whether it is aboard.
    m33 = re.search(r'^// 32→33:(.*)$', text, re.M)
    assert m33 is not None, "FW 33 history line missing"
    assert 'WAVE_CMD' in m33.group(1) and 'WaveCameraCanId::CMD' in m33.group(1), m33.group(1)
    assert 'send_cone_frame' in m33.group(1) and 'ERR_BUS_DOWN' in m33.group(1), m33.group(1)
    assert 'NO WIRE CHANGE' in m33.group(1) and 'ERR_UNKNOWN_METHOD' in m33.group(1), m33.group(1)
    # FW 35 — BUG-19 suppress-edge hold flush.  The substance: a NEW TX on the
    # MOTOR_FB_STALE suppress edge (one vel_ff = 0 frame per lane at the last
    # input_pos), scoped to fb-stale only, and the bump is wire-invisible, so
    # only BRIDGE_FW_CHECK says whether it is aboard.
    m35 = re.search(r'^// 34→35:(.*)$', text, re.M)
    assert m35 is not None, "FW 35 history line missing"
    assert 'BUG-19' in m35.group(1) and 'MOTOR_FB_STALE' in m35.group(1), m35.group(1)
    assert 'vel_ff = 0' in m35.group(1) and 'torque_ff' in m35.group(1), m35.group(1)
    assert 'NO WIRE CHANGE' in m35.group(1), m35.group(1)
    # FW 36 — BUG-56 hand stall guard.  The substance: a SAFETY behaviour on the
    # cold-start ladder (the Hand is IDLEd after HAND_STALL_HOLD_US of high current
    # without motion; the legs carry on), named by a new HAND_MOVE_STALLED outcome
    # and a Diagnostic flags bit, both previously-zero values, so the bump is
    # wire-compatible and only BRIDGE_FW_CHECK says whether it is aboard.
    m36 = re.search(r'^// 35→36:(.*)$', text, re.M)
    assert m36 is not None, "FW 36 history line missing"
    assert 'BUG-56' in m36.group(1) and 'HAND_STALL_HOLD_US' in m36.group(1), m36.group(1)
    assert 'HAND_MOVE_STALLED' in m36.group(1) and 'bit2' in m36.group(1), m36.group(1)
    assert 'NO WIRE CHANGE' in m36.group(1), m36.group(1)
    # FW 37 — BUG-55 hand C1 stop.  The substance: the scheduled lane's stop for
    # a fast upward Hand (a short grace HAND_C1_STOP_GRACE_US, then a C1 entry at the
    # existing hand stop authority),
    # leg lanes and slow/downward Hands unchanged, and the bump is wire-invisible,
    # so only BRIDGE_FW_CHECK says whether it is aboard.
    m37 = re.search(r'^// 36→37:(.*)$', text, re.M)
    assert m37 is not None, "FW 37 history line missing"
    assert 'BUG-55' in m37.group(1) and 'HAND_C1_STOP_MIN_UP_VEL_RPS' in m37.group(1), m37.group(1)
    assert 'SCHED_GRACE_S' in m37.group(1) and 'SCHED_STOP_ACCEL_HAND_RPS2' in m37.group(1), m37.group(1)
    assert 'HAND_C1_STOP_GRACE_US' in m37.group(1), m37.group(1)
    assert 'NO WIRE CHANGE' in m37.group(1), m37.group(1)
    # FW 38 — BUG-58 scheduled-lane observability.  The substance: the
    # scheduled-lane counters and a per-heartbeat frame-age census reach the
    # Jetson, HeartbeatT2J GROWS, so the bump IS a wire change (PROTOCOL 10→11)
    # and darkness against an older board is the intended failure.
    m38 = re.search(r'^// 37→38:(.*)$', text, re.M)
    assert m38 is not None, "FW 38 history line missing"
    assert 'BUG-58' in m38.group(1) and 'HeartbeatT2J GROWS 126→158' in m38.group(1), m38.group(1)
    assert 'PROTOCOL_VERSION 10→11' in m38.group(1), m38.group(1)
    for name in ('sched_superseded', 'sched_stale', 'sched_hand_c1_stops',
                 'sched_future_drops', 'sched_q_overflow', 'rx_age_max_us',
                 'interp_sched_rx_age_take', 'SCHED_EXHAUST_US'):
        assert name in m38.group(1), name
    assert 'No behaviour change' in m38.group(1), m38.group(1)
    # FW 39 — BUG-66 hand C1 stop grace 6→14 ms.  The substance: the safety
    # constant HAND_C1_STOP_GRACE_US moved, wire-invisible, so only
    # BRIDGE_FW_CHECK says whether it is aboard.
    m39 = re.search(r'^// 38→39:(.*)$', text, re.M)
    assert m39 is not None, "FW 39 history line missing"
    assert 'BUG-66' in m39.group(1) and 'HAND_C1_STOP_GRACE_US 6000→14000' in m39.group(1), m39.group(1)
    assert 'NO WIRE CHANGE' in m39.group(1) and 'PROTOCOL_VERSION stays 11' in m39.group(1), m39.group(1)
    # FW 40 — FEAT-41 stream-socket receive queue + downlink ledger.  The
    # substance: the queue depth that stops a heartbeat overwriting a setpoint,
    # and the counters that make any recurrence a number; HeartbeatT2J GROWS,
    # so the bump IS a wire change (PROTOCOL 11→12).
    m40 = re.search(r'^// 39→40:(.*)$', text, re.M)
    assert m40 is not None, "FW 40 history line missing"
    assert 'FEAT-41' in m40.group(1) and 'STREAM_RX_QUEUE_CAPACITY = 8' in m40.group(1), m40.group(1)
    assert 'HeartbeatT2J GROWS 158→190' in m40.group(1), m40.group(1)
    assert 'PROTOCOL_VERSION 11→12' in m40.group(1), m40.group(1)
    for name in ('dn_rx_setpoints', 'dn_queue_dropped', 'dn_seq_gaps',
                 'dn_crc_errors', 'sched_frames', 'sp_seq_drops', 'sp_no_hand',
                 'sp_no_sched'):
        assert name in m40.group(1), name
    assert 'no lane behaviour change' in m40.group(1), m40.group(1)
    # FW 42 — FEAT-46 firmware STOP record.  HeartbeatT2J GROWS, so the bump
    # IS a wire change (PROTOCOL 12→13), and nothing in a lane reads it.
    m42 = re.search(r'^// 41→42:(.*)$', text, re.M)
    assert m42 is not None, "FW 42 history line missing"
    assert 'FEAT-46' in m42.group(1) and 'STOP RECORD' in m42.group(1), m42.group(1)
    assert 'HeartbeatT2J GROWS 190→380' in m42.group(1), m42.group(1)
    assert 'PROTOCOL_VERSION 12→13' in m42.group(1), m42.group(1)
    assert 'time_base_last_jump' in m42.group(1), m42.group(1)
    assert 'no lane behaviour change' in m42.group(1), m42.group(1)
    # FW 44 — the LEG scheduler grace 20→30 ms, the Hand's unchanged (owner
    # decision 2026-11-18): a lane behaviour change with no wire change; the
    # line must name both group constants, the new leg cover + grace and that
    # the Hand (its 70 ms and its 14 ms C1 stop) is untouched.
    m44 = re.search(r'^// 43→44:(.*)$', text, re.M)
    assert m44 is not None, "FW 44 history line missing"
    assert 'SCHED_GRACE_LEG_S 0.030' in m44.group(1), m44.group(1)
    assert 'SCHED_GRACE_HAND_S 0.020' in m44.group(1), m44.group(1)
    assert 'SCHED_EXHAUST_LEG_US 80000' in m44.group(1), m44.group(1)
    assert 'SCHED_EXHAUST_HAND_US 70000, unchanged' in m44.group(1), m44.group(1)
    assert 'HAND_C1_STOP_GRACE_US (14 ms) unchanged' in m44.group(1), m44.group(1)
    assert 'NO WIRE CHANGE' in m44.group(1) and 'PROTOCOL_VERSION stays 14' in m44.group(1), m44.group(1)
    # FW 45 — the Platform IMU relay (IDEA-20 P3a): additive only, so the line
    # must name the new MsgType and both RPCs, the dedicated ring, the Armed
    # clamp constant, and that PROTOCOL_VERSION did not move.
    m45 = re.search(r'^// 44→45:(.*)$', text, re.M)
    assert m45 is not None, "FW 45 history line missing"
    for needle in ('IDEA-20', 'PLATFORM_IMU_BATCH 0x95', 'PLATFORM_IMU_CTRL 0x64',
                   'PLATFORM_IMU_READ 0x65', 'imu_ring.h', 'BRIDGE_ARMED_MIN_GAP_10US',
                   'No ABORT at arming', 'No PROTOCOL_VERSION bump (stays 14)',
                   'no lane, guard, interp or task-priority change'):
        assert needle in m45.group(1), (needle, m45.group(1))
    # FW 46 — BUG-93 silence-predicate wrap.  The substance: a SAFETY PREDICATE
    # changed (the CAN_BUS_DOWN trip and its reconnect now age the receive stamp
    # through rx_older_than, so a stamp newer than the clock read is live), and
    # the bump is wire-invisible, so only BRIDGE_FW_CHECK says whether it is aboard.
    m46 = re.search(r'^// 45→46:(.*)$', text, re.M)
    assert m46 is not None, "FW 46 history line missing"
    assert 'BUG-93' in m46.group(1) and 'rx_older_than' in m46.group(1), m46.group(1)
    assert 'SAFETY PREDICATE' in m46.group(1), m46.group(1)
    assert 'CAN_AXIS_SILENCE_TIMEOUT_US' in m46.group(1), m46.group(1)
    assert 'NO WIRE CHANGE' in m46.group(1) and 'PROTOCOL_VERSION stays 14' in m46.group(1), m46.group(1)
    # FW 47 — SET_ODR relay (IDEA-20 run-time capture rate).  The substance: one
    # more op through the existing PLATFORM_IMU_CTRL RPC, allowed while Armed, and
    # no wire change, so only BRIDGE_FW_CHECK says whether the relay is aboard.
    m47 = re.search(r'^// 46→47:(.*)$', text, re.M)
    assert m47 is not None, "FW 47 history line missing"
    for needle in ('IDEA-20', 'SET_ODR 0x07', 'Platform FW 13', 'Allowed while Armed',
                   'NO WIRE CHANGE', 'PROTOCOL_VERSION stays 14'):
        assert needle in m47.group(1), (needle, m47.group(1))
    # FW 48 — BUG-123 Hand stall guard on the streamed lane and latched holds.
    # The substance: a SAFETY GUARD (the owner's 40 A / 1 rev/s / 150 ms, then
    # Hand IDLE and a named HAND_STALL latch), additive on the wire.
    m48 = re.search(r'^// 47→48:(.*)$', text, re.M)
    assert m48 is not None, "FW 48 history line missing"
    for needle in ('BUG-123', 'SAFETY GUARD', 'HAND_LANE_STALL_IQ_A', 'HAND_STALL',
                   'DIAG_FLAG_LANE_STALL', 'PROTOCOL_VERSION stays 14'):
        assert needle in m48.group(1), (needle, m48.group(1))
    # FW 49 — BUG-105 Hand vel_ff zeroed on every suppress edge.  The substance:
    # the Hand's hold flush widened from MOTOR_FB_STALE to every suppress reason
    # (keyed off !out_en), the Legs' scope unchanged, and the bump is
    # wire-invisible, so only BRIDGE_FW_CHECK says whether it is aboard.
    m49 = re.search(r'^// 48→49:(.*)$', text, re.M)
    assert m49 is not None, "FW 49 history line missing"
    for needle in ('BUG-105', 'vel_ff = 0', '!out_en', 'LEGS\' flush is UNCHANGED',
                   'NO WIRE CHANGE', 'PROTOCOL_VERSION stays 14'):
        assert needle in m49.group(1), (needle, m49.group(1))
    # FW 50 — BUG-99 observability and pins only.  The substance: the overflow-
    # safe stamp bound (unsigned difference, 2^31 us both ways, counted as a
    # future drop), the compiled lead-clamp headroom assert, a console-only
    # transition count, and one ADDITIVE message (FEAT-64 ENCODER_AGE, no
    # PROTOCOL bump), so only BRIDGE_FW_CHECK says whether it is aboard.
    m50 = re.search(r'^// 49→50:(.*)$', text, re.M)
    assert m50 is not None, "FW 50 history line missing"
    for needle in ('BUG-99', 'SCHED_STAMP_RANGE_US', 'UNSIGNED', 'sched_future_drops',
                   'static_assert', 'CONSOLE-ONLY', 'ENCODER_AGE', 'FEAT-64',
                   'NO EXISTING FRAME CHANGES', 'PROTOCOL_VERSION stays 14'):
        assert needle in m50.group(1), (needle, m50.group(1))
    # FW 51 — BUG-130 ACTIVATE_TO.  The substance: one ADDITIVE method with a
    # band of the constant Active pose, one enforcement point, ACTIVATE unchanged.
    m51 = re.search(r'^// 50→51:(.*)$', text, re.M)
    assert m51 is not None, "FW 51 history line missing"
    for needle in ('BUG-130', 'ACTIVATE_TO', '0x66', 'ACTIVATE_TO_BAND_REV', '0.10 rev',
                   'activate_to_request', 'ERR_BAD_ARGS', 'never clipped',
                   'bit-identical', 'PROTOCOL_VERSION stays 14'):
        assert needle in m51.group(1), (needle, m51.group(1))
    # FW 52 — BUG-99 owner decisions D1-D5.  The substance: one Armed predicate at
    # one enforcement point, the per-axis clear scope, the held clock offset with
    # its bound, the legacy entry as a resume, the Jetson-only source check.
    m52 = re.search(r'^// 51→52:(.*)$', text, re.M)
    assert m52 is not None, "FW 52 history line missing"
    for needle in ('BUG-99', 'refused_while_armed', 'send_axis_frame', 'ERR_REJECTED',
                   'SET_AXIS_STATE IDLE', 'fault_notify_clear_axis_errors',
                   'TIME_OFFSET_HOLD_MAX_US', 'RESUME', 'JETSON_IP', 'crc_errors',
                   'PROTOCOL_VERSION stays 14'):
        assert needle in m52.group(1), (needle, m52.group(1))
    # FW 53 — I-FW-19, no Leg leaves Closed-loop above Stow.  The history line
    # summarises ALL of FW 53 (U1-U5), not just the RPC layer that made it a release.
    m53 = re.search(r'^// 52→53:(.*)$', text, re.M)
    assert m53 is not None, "FW 53 history line missing"
    for needle in ('I-FW-19', 'leg_stow_gate', 'odrive_set_state_tx', 'rig_is_bench',
                   'DEACTIVATE', 'ACTIVATE', 'HOME(Leg)', 'HOMING_OWNER', 'encoders confirm Stow',
                   'ERR_REJECTED', 'DIAG_FLAG_LEG_HELD', 'DIAG_FLAG_RIG_BENCH',
                   'requires_platform_at_stow', 'EXPECTED_BRIDGE_FW_VERSION 53',
                   'PROTOCOL_VERSION stays 14'):
        assert needle in m53.group(1), (needle, m53.group(1))
    # FW 55 — FEAT-76, I-FW-23, the Stow current limit.  54 was never flashed: it was the stall work, now FW 56.
    m55 = re.search(r'^// 53→55:(.*)$', text, re.M)
    assert m55 is not None, "FW 55 history line missing"
    for needle in ('FEAT-76', 'I-FW-23', 'STOW_LEG_CURR_LIMIT_A', '8 A', 'leg_stow_gate',
                   'PROTOCOL_VERSION stays 14'):
        assert needle in m55.group(1), (needle, m55.group(1))
    # FW 56 — the stall work formerly called "FW 54" (54 never flashed, skipped),
    # merged onto FW 55: deep frames (PROTOCOL 14→15) and the STOP_EVENT, with
    # FW 55's Stow current limit kept.
    m56 = re.search(r'^// 55→56:(.*)$', text, re.M)
    assert m56 is not None, "FW 56 history line missing"
    for needle in ('formerly called "FW 54"', 'never flashed', 'PROTOCOL_VERSION 14→15',
                   'STOP_EVENT', 'I-FW-22', 'I-FW-23'):
        assert needle in m56.group(1), (needle, m56.group(1))
    assert re.search(r'^// 53→54 \(as built', text, re.M), "the stall work's as-built entries"


def test_the_version_this_release_pins_is_actually_uplinked():
    """``FW_VERSION`` must reach the wire, not just the boot banner.

    The whole defect this closes is a constant that exists but is unobservable
    from the Jetson.  A future edit that dropped the ``bridge_identity_uplink_step``
    fill would leave the constant, the host expectation and this xref all agreeing
    with each other while the row read ``unknown (never seen)`` forever.
    """
    with open(_TELEMETRY_CPP, 'r', encoding='utf-8') as fh:
        telem = fh.read()
    assert 'p.fw_version       = FW_VERSION;' in telem or \
           re.search(r'\.fw_version\s*=\s*FW_VERSION\s*;', telem), (
        'telemetry.cpp no longer fills BridgeIdentityPayload.fw_version from '
        'the canbridge_config.h constant')
    assert 'MsgType::BRIDGE_IDENTITY' in telem


def test_the_expectation_tracks_the_can_bridge_and_not_the_platform_board():
    """Three Teensys share this bench; this constant must be about the right one.

    ``rpc_args`` now holds two board-version expectations that bump on unrelated
    schedules.  The failure this catches is a copy-paste that pointed the new
    constant at ``Teensy_code_platform.ino``'s number: the pin above would still
    pass on the day the two boards happened to share a version, and would then
    quietly report OK against any can-bridge whatsoever.
    """
    bridge_fw = _firmware_fw_version()
    assert rpc_args.EXPECTED_BRIDGE_FW_VERSION == bridge_fw
    if bridge_fw != rpc_args.PLATFORM_FW_VERSION_EXPECTED:
        assert (rpc_args.EXPECTED_BRIDGE_FW_VERSION
                != rpc_args.PLATFORM_FW_VERSION_EXPECTED)
