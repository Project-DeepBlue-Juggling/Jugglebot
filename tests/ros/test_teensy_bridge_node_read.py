"""Read-side tests for teensy_bridge_node (the UDP→ROS read mirror).

Exercises the UDP→ROS mirror end-to-end on loopback: a ``FakeTeensy`` (reused
from ``tests/teensy_link/conftest.py``) injects T→J frames, the real
``TeensyLinkClient`` RX thread decodes + dispatches them to the node's
callbacks, and we assert the node publishes the right (production-named) messages.

ROS 2 is mocked by ``tests/ros/conftest.py`` (so ``create_publisher`` returns a
recording ``MockPublisher`` and timers don't auto-fire — we call the publish
methods directly). ``diagnostic_msgs`` is the real package (installed on the
Jetson).

The single most important assertion here is ``test_heartbeat_mpc_active_zero``:
the bridge MUST send ``mpc_active=0`` on every startup path.
"""

from __future__ import annotations

import re
import time

import pytest

from teensy_link import protocol as p
from teensy_link import (
    MsgType, LinkState, BusHealth, FaultState,
    HeartbeatJ2T, HeartbeatT2J, Telemetry, Diagnostic, Profile,
)

# Shared loopback harness (node construction, polling, teardown, builders).
from tests.ros._bridge_harness import (
    _build_paired_node, _messages, _teardown, _wait_until,
)


@pytest.fixture
def bridge():
    """Yield (teensy, node) wired on loopback; tear everything down on exit."""
    teensy, client, node = _build_paired_node()
    yield teensy, node
    _teardown(teensy, client, node)   # node → client → FakeTeensy, one order


def _telem(pos=None, vel=None):
    if pos is None:
        pos = tuple(float(i) for i in range(p.NUM_AXES))
    if vel is None:
        vel = tuple(0.1 * i for i in range(p.NUM_AXES))
    return Telemetry(t_teensy_us=123, pos_rev=tuple(pos), vel_rps=tuple(vel))


# ── Safety-critical: mpc_active=0 ──────────────────────────────

def test_heartbeat_mpc_active_zero(bridge):
    """The bridge MUST emit J→T heartbeats with mpc_active (flags bit0) = 0."""
    teensy, node = bridge
    got = teensy.wait_for(int(MsgType.HEARTBEAT_J2T), count=1, timeout=2.0)
    assert got, "no J→T heartbeat received"
    hb = HeartbeatJ2T.unpack(got[0].payload)
    assert hb.flags == 0, f"mpc_active flag set on startup! flags={hb.flags:#x}"
    # And the node's own mpc_active state is False.
    assert node._mpc_active is False


def test_enable_setpoint_output_defaults_false(bridge):
    """The setpoint-output parameter defaults to false (no setpoint stream)."""
    _, node = bridge
    assert bool(node.get_parameter('enable_setpoint_output').value) is False


# ── Topic namespace discipline ─────────────────────────────────

# The leg/hand cutover: the side-by-side ``/teensy/*`` namespace
# (the interim dual-publisher handoff) is fully retired. ``can_node`` is out of the production launch,
# so the dual-publisher risk it prevented is moot and the bridge owns the
# PRODUCTION topic/service names directly — which is what reconnects the GUI /
# orchestrator / consumers (they subscribe to the bare names). BB + cone were
# promoted in the Ball Butler cutover; the legs/hand follow here.


def test_no_publisher_under_teensy_namespace(bridge):
    """The rename is complete: NO publisher remains under the ``/teensy/*``
    namespace, and the leg/hand production names the GUI subscribes to are
    present."""
    _, node = bridge
    topics = list(node._publishers.keys())
    assert topics, "node created no publishers"
    for t in topics:
        assert not t.startswith('/teensy/') and not t.startswith('teensy/'), \
            f"leftover /teensy/* topic (rename incomplete): {t}"
    # The leg/hand production names must be published (GUI subscribes to these).
    for expected in ('robot_state', 'hand_telemetry', 'link_status', 'profile'):
        assert expected in topics, f"missing production topic: {expected}"


def test_leg_hand_services_use_production_names(bridge):
    """The leg/hand RPC services were promoted off /teensy/* to
    the production names the orchestrator's service clients depend on
    (encoder_search, odrive_command, set_motor_vel_curr_limits) plus the
    bridge-new ops (clear_errors, reboot_odrives, home). A typo here would
    silently disconnect the orchestrator, so pin the exact names."""
    _, node = bridge
    svcs = set(node._services.keys())
    subs = set(node._subscriptions.keys())
    expected_svcs = {'clear_errors', 'reboot_odrives', 'encoder_search',
                     'home', 'odrive_command'}
    assert expected_svcs <= svcs, f"missing services: {expected_svcs - svcs}"
    assert 'set_motor_vel_curr_limits' in subs
    for name in svcs | subs:
        assert not name.startswith('/teensy/') and not name.startswith('teensy/'), \
            f"leftover /teensy/* service/subscription: {name}"


# ── robot_state ────────────────────────────────────────────────

def test_robot_state_suppressed_before_telemetry(bridge):
    """No robot_state is published until the first Telemetry frame arrives."""
    _, node = bridge
    node._publish_robot_state()
    assert node.robot_state_pub.published == []


def test_robot_state_from_telemetry_and_diagnostic(bridge):
    teensy, node = bridge
    teensy.send_telemetry(pos_rev=_telem().pos_rev, vel_rps=_telem().vel_rps)
    # Diagnostic for leg axis 2: CLOSED_LOOP, an active error, temps.
    diag = Diagnostic(axis_id=2, axis_state=8, active_errors=0x40,
                      disarm_reason=0, iq_measured=1.5,
                      temp_fet=30.0, temp_motor=25.0, bus_voltage=48.0,
                      bus_current=2.5)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())

    assert _wait_until(lambda: node._latest_telemetry is not None
                       and 2 in node._latest_diag)
    node._publish_robot_state()
    assert len(node.robot_state_pub.published) == 1
    msg = node.robot_state_pub.published[0]
    assert len(msg.motor_states) == p.NUM_AXES
    # pos/vel mirror the telemetry, sign preserved (Jugglebot convention).
    assert msg.motor_states[2].pos_estimate == pytest.approx(2.0)
    assert msg.motor_states[2].vel_estimate == pytest.approx(0.2)
    # Diagnostic-sourced fields.
    assert msg.motor_states[2].current_state == 8
    assert msg.motor_states[2].active_errors == 0x40
    assert msg.motor_states[2].iq_measured == pytest.approx(1.5)
    assert msg.motor_states[2].bus_voltage == pytest.approx(48.0)
    assert msg.motor_states[2].bus_current == pytest.approx(2.5)


def _publish_with(teensy, node, **hbkw):
    teensy.send_telemetry()
    kw = dict(t_teensy_us=1, link_state=int(LinkState.UP), bus1_health=int(BusHealth.OK),
              bus2_health=int(BusHealth.OK), fault_state=int(FaultState.NONE), flags=0, uptime_ms=10)
    kw.update(hbkw)
    n0 = node._latest_heartbeat
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), HeartbeatT2J(**kw).pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None and node._latest_heartbeat is not n0
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    return node.robot_state_pub.published[-1]


def test_an_isolated_bus_off_sample_is_not_fatal(bridge):
    # FW 57, owner 2026-12-07: bus1_health == BUS_OFF is an instantaneous sample (a 1.4 ms
    # bus-off is seen with ~1.4 % probability); it must NEVER raise has_fatal_can_error.
    teensy, node = bridge
    msg = _publish_with(teensy, node, bus1_health=int(BusHealth.BUS_OFF))
    assert msg.has_fatal_can_error is False
    assert not [e for e in msg.error if e.startswith("Fatal CAN bus issue.")]


def test_has_fatal_can_error_from_the_sustained_busoff_flag(bridge):
    teensy, node = bridge
    sustained = int(p.HeartbeatT2JFlags.BUSOFF_SUSTAINED)
    msg = _publish_with(teensy, node, bus1_health=int(BusHealth.BUS_OFF), flags=sustained,
                        busoff_entries=9, busoff_episodes_sustained=1, busoff_episode_max_ms=71,
                        busoff_episode_open_ms=63)
    assert msg.has_fatal_can_error is True
    # The historical prefix stays (the GUI shows error[0] verbatim); the cause and
    # the Jugglebot bus counters follow it (2026-12-07, can_bus_log.fatal_can_text);
    # the controller name comes from the role map (FW 57).
    fatal = [e for e in msg.error if e.startswith("Fatal CAN bus issue.")]
    assert len(fatal) == 1
    from jugglebot import can_bus_log as _cbl
    assert f"sustained BUS_OFF episode on the Jugglebot core bus ({_cbl.jugglebot_ctrl()})" in fatal[0]
    assert "open 63 ms" in fatal[0] and "9 entries" in fatal[0]
    assert "CAN_BUS_DOWN" not in fatal[0]
    assert "bit1=" in fatal[0] or "counters unavailable" in fatal[0]


def test_has_fatal_can_error_from_a_sustained_episode_counter_rise(bridge):
    teensy, node = bridge
    msg = _publish_with(teensy, node, busoff_episodes_sustained=0)
    assert msg.has_fatal_can_error is False
    msg = _publish_with(teensy, node, busoff_episodes_sustained=1)      # flag already clear again
    assert msg.has_fatal_can_error is True


def test_bb_bus_off_alone_is_not_leg_fatal(bridge):
    # Contract (review #3): a BUS_OFF on bus2_health = Ball Butler (CAN1), with the
    # Jugglebot core bus (bus1_health) healthy and no CAN_BUS_DOWN fault, must NOT
    # raise has_fatal_can_error -- BB faults are isolated from the legs (ADR-0013).
    teensy, node = bridge
    teensy.send_telemetry()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK),
                      bus2_health=int(BusHealth.BUS_OFF),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=10)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_fatal_can_error is False


def test_has_fatal_can_error_from_fault_state(bridge):
    teensy, node = bridge
    teensy.send_telemetry()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.CAN_BUS_DOWN), flags=0, uptime_ms=10)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_can_error is True
    fatal = [e for e in msg.error if e.startswith("Fatal CAN bus issue.")]
    assert len(fatal) == 1 and "firmware CAN_BUS_DOWN" in fatal[0]
    assert "BUS_OFF" not in fatal[0]


def test_has_fatal_can_error_from_link_loss(bridge):
    """A dead Jetson↔Teensy UDP link raises has_fatal_can_error with a
    DISTINCT operator-facing string, even when the Teensy's own bus/fault flags
    look healthy. The orchestrator's ONLY health input is robot_state; without
    this OR-term a frozen link leaves it consuming stale-but-fresh-looking motor
    states forever (can_node coupled 2 s silence → fatal_can, dropped in the port)."""
    teensy, node = bridge
    teensy.send_telemetry()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=10)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and node._latest_telemetry is not None)
    # Force the link-loss latch as the 1 Hz watchdog would on heartbeat silence.
    node._link_latch.link_lost = True
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_can_error is True
    # The link-loss cause gets its OWN string, distinct from a CAN3 bus fault.
    assert "Teensy link lost (UDP) — telemetry is stale." in msg.error
    assert "Fatal CAN bus issue." not in msg.error


def test_fatal_odrive_not_masked_by_concurrent_fault(bridge):
    """A higher-priority single-valued Teensy fault (CAN_BUS_DOWN) must NOT mask a
    concurrent per-leg ODrive fault — the bridge ORs the raw per-leg signals in."""
    teensy, node = bridge
    teensy.send_telemetry()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.CAN_BUS_DOWN), flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    diag = Diagnostic(axis_id=1, axis_state=8, active_errors=0x40, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and 1 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_odrive_error is True   # not masked by CAN_BUS_DOWN
    assert msg.has_fatal_can_error is True


def test_fatal_odrive_from_disarm_while_closed_loop(bridge):
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=2, axis_state=8, active_errors=0,
                      disarm_reason=0x40)  # disarm while CLOSED_LOOP → fatal
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 2 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_fatal_odrive_error is True


def test_no_fatal_odrive_when_legs_clean(bridge):
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=0, axis_state=8, active_errors=0, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 0 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_fatal_odrive_error is False


def test_cross_axis_disarm_while_other_leg_closed_loop_is_fatal(bridge):
    """ANY leg disarmed while ANY (other) leg still holds CLOSED_LOOP is a
    fatal ODrive condition (fault_logic.py `any_disarmed and any_cl` parity). The
    prior per-leg conjunction (the SAME leg disarmed AND CLOSED_LOOP) essentially
    never fired — a disarmed ODrive leaves CLOSED_LOOP almost immediately — so the
    common real event (one leg drops torque while the others keep holding) slipped
    through exactly the OR-term meant to un-mask it."""
    teensy, node = bridge
    teensy.send_telemetry()
    # Leg 2: disarmed but already OUT of CLOSED_LOOP (IDLE=1) — the old per-leg AND
    # would see disarm-but-not-CL here and miss it.
    d2 = Diagnostic(axis_id=2, axis_state=1, active_errors=0, disarm_reason=0x40)
    # Leg 3: clean, still holding CLOSED_LOOP (8).
    d3 = Diagnostic(axis_id=3, axis_state=8, active_errors=0, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d2.pack())
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d3.pack())
    assert _wait_until(lambda: 2 in node._latest_diag and 3 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_fatal_odrive_error is True


def test_disarm_with_no_leg_closed_loop_is_not_fatal(bridge):
    """Contrast: a leg disarmed with NO leg in CLOSED_LOOP (a clean stow /
    powered-down state) is NOT fatal — the `any_cl` term keeps a deliberate
    deactivate from reading as a fault."""
    teensy, node = bridge
    teensy.send_telemetry()
    d2 = Diagnostic(axis_id=2, axis_state=1, active_errors=0, disarm_reason=0x40)
    d3 = Diagnostic(axis_id=3, axis_state=1, active_errors=0, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d2.pack())
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d3.pack())
    assert _wait_until(lambda: 2 in node._latest_diag and 3 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_fatal_odrive_error is False


def test_undervoltage_flag_from_active_error_bitwise(bridge):
    """UV is asserted from a BITWISE test on active_errors (mirrors can_node:436),
    and is robust to a UV bit combined with other error bits."""
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=0, axis_state=1,
                      active_errors=512 | 0x40,  # UV bit + another bit
                      disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 0 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_undervoltage is True
    assert "Undervoltage detected. Was the E-stop hit?" in msg.error


def test_undervoltage_not_asserted_from_disarm_only(bridge):
    """disarm_reason==UV alone must NOT assert has_undervoltage — can_node sets
    the flag only from active_errors (disarm==UV is its clear predicate). This
    keeps robot_state faithful to can_node's semantics for the recovered state."""
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=0, axis_state=1, active_errors=0, disarm_reason=512)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 0 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].has_undervoltage is False


def test_firmware_validated_conservative_false(bridge):
    """firmware_validated defaults to the CONSERVATIVE False until the
    GET_AXIS_VERSIONS handshake validates the ODrive versions (no version pull has
    happened here). It is no longer a hardcoded handoff gap — see the full
    handshake (match / mismatch / cannot-validate) in
    tests/ros/test_teensy_bridge_node_version.py."""
    teensy, node = bridge
    teensy.send_telemetry()
    assert _wait_until(lambda: node._latest_telemetry is not None)
    node._publish_robot_state()
    assert node.robot_state_pub.published[-1].firmware_validated is False


# ── hand_telemetry ─────────────────────────────────────────────

def test_hand_telemetry_axis6(bridge):
    teensy, node = bridge
    pos = [0.0] * p.NUM_AXES
    vel = [0.0] * p.NUM_AXES
    pos[p.NUM_LEGS] = 3.14   # hand = axis 6
    vel[p.NUM_LEGS] = -0.5
    teensy.send_telemetry(pos_rev=pos, vel_rps=vel)
    diag = Diagnostic(axis_id=p.NUM_LEGS, axis_state=8, iq_measured=2.2)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: node._latest_telemetry is not None
                       and p.NUM_LEGS in node._latest_diag)
    node._publish_hand_telemetry()
    assert len(node.hand_telemetry_pub.published) == 1
    msg = node.hand_telemetry_pub.published[0]
    assert msg.pos_meas == pytest.approx(3.14)
    assert msg.vel_meas == pytest.approx(-0.5)
    assert msg.iq_meas == pytest.approx(2.2)
    # No hand command path here yet → command fields are zero.
    assert msg.pos_cmd == 0.0 and msg.vel_ff_cmd == 0.0 and msg.tor_ff_cmd == 0.0


# ── link_status ────────────────────────────────────────────────

def test_link_status_reflects_heartbeat_and_mpc_active(bridge):
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE),
                      flags=0x1, uptime_ms=12345)  # bit0 = time_synced
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    assert len(node.link_status_pub.published) == 1
    msg = node.link_status_pub.published[0]
    kv = {v.key: v.value for v in msg.values}
    assert kv['mpc_active'] == '0'          # surfaced for operator confirmation
    assert kv['teensy_link'] == 'UP'
    assert kv['time_synced'] == '1'
    assert kv['uptime_ms'] == '12345'


def test_link_status_surfaces_guard_deviation_diagnostics(bridge):
    """The 2026-07-10 leg guard-deviation diagnostics (per-leg live deviation,
    lead-clamp bitmask, and the MAX_DEVIATION latch-event snapshot) surface as
    /link_status KeyValues so a future stutter/latch rosbag is self-diagnosing."""
    teensy, node = bridge
    # torque_clamp_mask rides HeartbeatT2J.flags bits 8-13 (the 2026-07-14
    # firmware ingest clamp — no new payload field). legs 1 and 3 clamped.
    tq_flags = 0b001010 << p.HEARTBEAT_TORQUE_CLAMP_SHIFT
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=tq_flags, uptime_ms=1,
                      live_deviation=(0.12, -0.03, 0.55, 0.0, 0.0, 0.0),
                      lead_clamp_mask=0b000101,   # legs 0 and 2 clamped
                      max_dev_leg=2, max_dev_value=0.55,
                      max_dev_u0=2.80, max_dev_enc=2.25)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['lead_clamp_mask'] == '5'
    assert kv['torque_clamp_mask'] == '10'   # 0b001010 — legs 1 and 3
    assert kv['live_deviation'].startswith('0.1200,-0.0300,0.5500')
    assert kv['max_dev_leg'] == '2'
    assert kv['max_dev_value'] == '0.5500'
    assert kv['max_dev_u0'] == '2.8000'
    assert kv['max_dev_enc'] == '2.2500'
    # An ACTIVE MAX_DEVIATION latch → guard_fault_leg mirrors the frozen leg.
    assert kv['guard_fault_leg'] == '2'


def test_link_status_surfaces_promotion_continuity_fields(bridge):
    """BUG-99 row 2: the eight scheduled-promotion discontinuity fields of the
    heartbeat (armed-session maxima in rev, rev/s, rev/s^2; cumulative over
    counts) ride /link_status under the wire names, so a rosbag holds them."""
    teensy, node = bridge
    vals = dict(hand_promo_dp_max=0.015625, hand_promo_dv_max=0.5,
                hand_promo_da_max=12.25, leg_promo_dp_max=0.03125,
                leg_promo_dv_max=0.75, leg_promo_da_max=40.5,
                hand_promo_over=3, leg_promo_over=7)
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      **vals)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['hand_promo_dp_max'] == '0.015625'
    assert kv['hand_promo_dv_max'] == '0.500000'
    assert kv['hand_promo_da_max'] == '12.250000'
    assert kv['leg_promo_dp_max'] == '0.031250'
    assert kv['leg_promo_dv_max'] == '0.750000'
    assert kv['leg_promo_da_max'] == '40.500000'
    assert kv['hand_promo_over'] == '3'
    assert kv['leg_promo_over'] == '7'


def test_link_status_max_dev_leg_none_when_unset(bridge):
    """max_dev_leg == 0xFF (no MAX_DEVIATION latch since boot) renders as 'none'."""
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      max_dev_leg=0xFF)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['max_dev_leg'] == 'none'


def test_link_status_error_on_fault(bridge):
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MOTOR_OVERSPEED),
                      flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    from diagnostic_msgs.msg import DiagnosticStatus
    assert node.link_status_pub.published[-1].level == DiagnosticStatus.ERROR


# ── guard-latch LOUD logging (edge + persistent reminder + clear) ──


def _messages(mock_method):
    """All positional first-arg strings across a MagicMock log method's calls."""
    return [c.args[0] for c in mock_method.call_args_list if c.args]


def test_guard_fault_edge_names_reason_and_leg(bridge):
    """The fault EDGE logs an unthrottled ERROR naming the guard REASON and,
    when identifiable from the per-axis diagnostics, the offending LEG."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    # Leg 3 carries an active ODrive error → the leg hint should name it.
    diag = Diagnostic(axis_id=3, active_errors=1)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 3 in node._latest_diag)

    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.ODRIVE_FATAL),
                      flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.ODRIVE_FATAL))
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, f"expected one edge ERROR, got {_messages(node._logger.error)}"
    assert 'ODRIVE_FATAL' in edge[0]
    assert 'leg 3' in edge[0]


def test_guard_fault_leg_hint_absent_for_bus_fault(bridge):
    """CAN_BUS_DOWN with no trip attributed yet (can_fault_leg=0xFF) names no
    leg (honest) — FW 23 (2026-09-15): see the CAN_BUS_DOWN-specific edge test
    below for the normal (attributed) case."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.CAN_BUS_DOWN),
                      flags=0, uptime_ms=1, can_fault_leg=0xFF)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    edge = [m for m in _messages(node._logger.error) if 'CAN_BUS_DOWN' in m]
    assert len(edge) == 1
    assert 'leg unknown' in edge[0]


# ── FW 23 CAN_BUS_DOWN axis-silence watchdog (2026-09-15) ──


def test_can_bus_down_edge_names_leg_age_and_count_no_clear_errors(bridge):
    """CAN_BUS_DOWN is the axis-silence watchdog, not a latched-until-
    CLEAR_ERRORS fault: it self-clears once every present leg is alive again
    and the firmware stows on the clear. The edge ERROR must be factual — name
    the leg/age/count from the trip latch — and must NOT tell the operator to
    run /clear_errors (logbook/2026-09-15-fw23-axis-silence-watchdog.md, "Host
    follow-on")."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.CAN_BUS_DOWN),
                      flags=0, uptime_ms=1,
                      can_fault_leg=4, can_fault_age_ms=2_345, can_fault_count=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.CAN_BUS_DOWN))
    node._publish_link_status()
    edge = [m for m in _messages(node._logger.error) if 'CAN_BUS_DOWN' in m]
    assert len(edge) == 1, f"expected one edge ERROR, got {_messages(node._logger.error)}"
    assert 'leg 4' in edge[0]
    assert '2345 ms' in edge[0]
    assert 'trip #1' in edge[0]
    assert 'self-clears' in edge[0]
    assert 'no CLEAR_ERRORS needed' in edge[0]
    assert 're-ACTIVATE after the stow' in edge[0]
    assert 'ros2 service call /clear_errors' not in edge[0]
    assert 'FAULT LATCHED' not in edge[0]   # other-fault wording must not leak in


def test_can_bus_down_edge_names_the_hand_not_leg_6(bridge):
    """`can_fault_leg` is an AXIS id: 6 is the Hand. The edge ERROR must say
    "hand", never "leg 6" (BUG-1: two 2026-09-13 Hand latches were read as Leg
    faults and sent the diagnosis to the wrong actuator)."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.CAN_BUS_DOWN),
                      flags=0, uptime_ms=1,
                      can_fault_leg=6, can_fault_age_ms=1_500, can_fault_count=2)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.CAN_BUS_DOWN))
    node._publish_link_status()
    edge = [m for m in _messages(node._logger.error) if 'CAN_BUS_DOWN' in m]
    assert len(edge) == 1, f"expected one edge ERROR, got {_messages(node._logger.error)}"
    assert 'CAN_BUS_DOWN — hand silent' in edge[0]
    assert 'leg 6' not in edge[0]


def test_can_bus_down_clear_info_mentions_stow_no_clear_errors_language(bridge):
    """The 'fault cleared' INFO line, for CAN_BUS_DOWN specifically, must say
    the firmware stowed and that no CLEAR_ERRORS was needed — distinct from the
    generic clear line other fault states get."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    faulted = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                           bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                           fault_state=int(FaultState.CAN_BUS_DOWN),
                           flags=0, uptime_ms=1,
                           can_fault_leg=4, can_fault_age_ms=2_100, can_fault_count=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), faulted.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.CAN_BUS_DOWN))
    node._publish_link_status()

    node._logger = MagicMock()
    cleared = HeartbeatT2J(t_teensy_us=2, link_state=int(LinkState.UP),
                           bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                           fault_state=int(FaultState.NONE), flags=0, uptime_ms=2,
                           # can_fault_leg/age/count are NOT cleared by the
                           # self-clear (latched fields) — still 4/2100/1 here.
                           can_fault_leg=4, can_fault_age_ms=2_100, can_fault_count=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), cleared.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state) == int(FaultState.NONE))
    node._publish_link_status()
    info = _messages(node._logger.info)
    cleared_lines = [m for m in info if 'fault cleared' in m]
    assert len(cleared_lines) == 1, f"expected one INFO, got {info}"
    assert 'stow' in cleared_lines[0]
    assert 'no CLEAR_ERRORS was needed' in cleared_lines[0]


def test_link_status_surfaces_can_fault_latch_fields(bridge):
    """/link_status carries the FW 23 CAN_BUS_DOWN trip latch verbatim,
    including the 255-means-none-since-boot case."""
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      can_fault_leg=5, can_fault_age_ms=2_468, can_fault_count=3)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['can_fault_leg'] == '5'
    assert kv['can_fault_age_ms'] == '2468'
    assert kv['can_fault_count'] == '3'


def test_link_status_can_fault_leg_255_means_none_since_boot(bridge):
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      can_fault_leg=0xFF, can_fault_age_ms=0, can_fault_count=0)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['can_fault_leg'] == '255'
    assert kv['can_fault_count'] == '0'


def test_link_status_surfaces_hb_stale_mask_and_axes(bridge):
    """HB_STALE_MASK (HeartbeatT2J.flags bits 16-22) surfaces as both the raw
    mask int and a readable axis list; legs 0/2 and the hand (axis 6) stale."""
    teensy, node = bridge
    stale_axes = 0b1000101   # axes 0, 2, 6
    flags = (stale_axes << p.HEARTBEAT_HB_STALE_SHIFT) & int(
        p.HeartbeatT2JFlags.HB_STALE_MASK)
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=flags, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['hb_stale_mask'] == str(stale_axes)
    assert kv['hb_stale_axes'] == '0,2,6'


def test_link_status_hb_stale_axes_dash_when_none_stale(bridge):
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['hb_stale_mask'] == '0'
    assert kv['hb_stale_axes'] == '-'


def _send_hb_stale(teensy, node, stale_axes):
    """Deliver a HeartbeatT2J whose HB_STALE_MASK is `stale_axes`, and wait for
    the node's cache to carry it (0 = the clearing edge)."""
    flags = (stale_axes << p.HEARTBEAT_HB_STALE_SHIFT) & int(
        p.HeartbeatT2JFlags.HB_STALE_MASK)
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=flags, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: (node._latest_heartbeat is not None
                                and int(node._latest_heartbeat.flags) == flags))


# ── hb-stale WARNs: ONE line per dropout EPISODE (2026-09-17) ─────────
# The 2026-09-17 census proved these are real per-axis leg-bus frame loss
# (heartbeat AND encoder, one axis at a time, ~0.9-1.9 s, every 15-35 s), so the
# 500 ms threshold stays and the SHAPE changed: the old code re-warned on every
# episode with no magnitude in the text, which is how an operator learns to
# ignore a real signal. See the _HB_STALE_ONSET_WARN_S block in the node.

def test_hb_stale_short_episode_is_silent_until_it_clears(bridge):
    """A typical (0.9-1.9 s) episode must not warn while it is running — its
    length only exists once it ends."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    _send_hb_stale(teensy, node, 0b0000010)      # leg 1
    node._logger = MagicMock()
    node._publish_link_status()
    node._publish_link_status()
    assert not any('heartbeat' in m and 'stale' in m
                   for m in _messages(node._logger.warning))
    assert node._hb_stale_since[1] is not None
    assert node._hb_stale_episodes[1] == 0       # not yet a completed episode


def test_hb_stale_episode_warns_once_on_the_clearing_edge(bridge):
    """ONE WARN per episode, on the clearing edge, naming the axis, the measured
    episode length and the axis's episode tally. A 1.0 s episode gets no encoder
    count: the census is 1 Hz (see the long-episode test below)."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    # A census at onset, then 25 more frames across a ~1.0 s episode: a difference
    # of one or two 1 Hz snapshots, which is what printed `0/80` on 2026-11-06.
    node._latest_enc_frames = [1000] * p.NUM_AXES
    _send_hb_stale(teensy, node, 0b0001000)      # leg 3
    node._publish_link_status()
    assert node._hb_stale_since[3] is not None
    node._hb_stale_since[3] = time.monotonic() - 1.0
    node._latest_enc_frames = [1025] * p.NUM_AXES
    node._logger = MagicMock()
    _send_hb_stale(teensy, node, 0)              # clearing edge
    node._publish_link_status()
    # Operator line: ONE short INFO (a diagnostic, not a fault); long form at DEBUG.
    infos = [m for m in _messages(node._logger.info) if 'heartbeat gap' in m]
    assert len(infos) == 1, _messages(node._logger.info)
    assert not _messages(node._logger.warning)
    assert 'leg 3' in infos[0] and 'episode 1' in infos[0]
    assert 'too short for an encoder count' in infos[0], infos[0]
    assert '25' not in infos[0].split('heartbeat gap')[1].split('(')[1], infos[0]
    warns = [m for m in _messages(node._logger.debug)
             if 'dropout episode ENDED' in m]
    assert len(warns) == 1, _messages(node._logger.debug)
    w = warns[0]
    assert 'leg 3' in w
    # The magnitude is IN THE TEXT (a few ms of real scheduling slop on top of
    # the 1.0 s the test backdated).
    ms = int(re.search(r'(\d+) ms stale', w).group(1))
    assert 1000 <= ms <= 1100, w
    assert 'too short for the 1 Hz encoder count' in w
    assert 'nominal' not in w and 'co-dropped' not in w
    assert 'episode 1 for this axis' in w
    assert 'not a fault' in w
    assert node._hb_stale_episodes[3] == 1
    assert 1000 <= node._hb_stale_ms_max[3] <= 1100
    # And the next publish with the mask clear does NOT re-warn.
    node._logger = MagicMock()
    node._publish_link_status()
    assert not any('heartbeat gap' in m for m in _messages(node._logger.info))
    assert not any('dropout episode' in m for m in _messages(node._logger.debug))


def test_hb_stale_long_episode_reports_a_measured_rate_not_a_nominal(bridge):
    """An episode several census windows long gets a rate from the count, with
    no nominal: the Hand sends 111 per s since 2026-11-06, which a 100 Hz
    nominal read as no loss at all until 11 % of its frames had gone."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._latest_enc_frames = [1000] * p.NUM_AXES
    _send_hb_stale(teensy, node, 0b1000000)      # the hand
    node._publish_link_status()
    node._hb_stale_since[6] = time.monotonic() - 4.0
    node._latest_enc_frames = [1000 + 200] * p.NUM_AXES
    node._logger = MagicMock()
    _send_hb_stale(teensy, node, 0)
    node._publish_link_status()
    infos = [m for m in _messages(node._logger.info) if 'heartbeat gap' in m]
    assert len(infos) == 1, _messages(node._logger.info)
    assert re.search(r'200 encoder frames, (49|50) per s', infos[0]), infos[0]
    dbg = [m for m in _messages(node._logger.debug) if 'dropout episode ENDED' in m]
    assert len(dbg) == 1 and '200 encoder frames in the window' in dbg[0], dbg
    assert 'nominal' not in dbg[0] and 'co-dropped' not in dbg[0], dbg


def test_hb_stale_episode_prints_encoder_age_max(bridge):
    """2026-11-01: a frame COUNT ('0 co-dropped', since removed) hid a 100 ms stale
    encoder; the episode lines must carry the axis's encoder age max."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._latest_enc_frames = [1000] * p.NUM_AXES
    node._latest_enc_age_max_us = [2000] * p.NUM_AXES
    _send_hb_stale(teensy, node, 0b1000000)      # the hand
    node._publish_link_status()
    node._hb_stale_since[6] = time.monotonic() - 1.0
    node._latest_enc_frames = [1100] * p.NUM_AXES
    node._latest_enc_age_max_us = [100_100] * p.NUM_AXES
    node._logger = MagicMock()
    _send_hb_stale(teensy, node, 0)
    node._publish_link_status()
    infos = [m for m in _messages(node._logger.info) if 'heartbeat gap' in m]
    assert len(infos) == 1 and 'encoder age max 100 ms' in infos[0], infos
    dbg = [m for m in _messages(node._logger.debug) if 'dropout episode ENDED' in m]
    assert len(dbg) == 1 and 'encoder age max 100 ms' in dbg[0], dbg


def test_hb_stale_episode_warn_says_so_when_no_census_is_available(bridge):
    """A pre-FW-23 bridge (or a session with no /cache_diag yet) still gets the
    episode line — it says the encoder census is unavailable rather than
    inventing a count."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._latest_enc_frames = None
    _send_hb_stale(teensy, node, 0b1000000)      # the hand
    node._publish_link_status()
    node._logger = MagicMock()
    _send_hb_stale(teensy, node, 0)
    node._publish_link_status()
    warns = [m for m in _messages(node._logger.info) if 'heartbeat gap' in m]
    assert len(warns) == 1 and 'hand' in warns[0]
    assert 'encoder census unavailable' in warns[0]


def test_hb_stale_long_episode_warns_at_onset_throttled(bridge):
    """An episode past the 2.0 s axis-silence window is qualitatively different
    from the measured population, so it warns WHILE it runs — once per axis per
    throttle window, not once per 10 Hz publish."""
    from unittest.mock import MagicMock
    from jugglebot.teensy_bridge_node import (
        _HB_STALE_WARN_REPEAT_S, _HB_STALE_ONSET_WARN_S)
    teensy, node = bridge
    _send_hb_stale(teensy, node, 0b0000001)      # leg 0
    node._publish_link_status()
    node._hb_stale_since[0] = time.monotonic() - (_HB_STALE_ONSET_WARN_S + 0.5)
    node._logger = MagicMock()
    node._publish_link_status()
    warns = [m for m in _messages(node._logger.warning) if 'STILL stale' in m]
    assert len(warns) == 1 and 'leg 0' in warns[0]
    held_ms = int(re.search(r'after (\d+) ms', warns[0]).group(1))
    assert 2500 <= held_ms <= 2600, warns[0]
    # Inside the throttle window: silent.
    node._logger = MagicMock()
    node._publish_link_status()
    assert not any('STILL stale' in m for m in _messages(node._logger.warning))
    # Backdate the per-axis anchor past the window → warns again.
    node._hb_stale_onset_warn_t[0] = (time.monotonic()
                                      - (_HB_STALE_WARN_REPEAT_S + 1.0))
    node._logger = MagicMock()
    node._publish_link_status()
    assert any('STILL stale' in m for m in _messages(node._logger.warning))


def test_hb_stale_episodes_are_tracked_per_axis(bridge):
    """Episodes rotate across axes (the 2026-09-17 cadence), so the tally and
    the onset state are per-axis, never shared."""
    teensy, node = bridge
    for mask in (0b0000010, 0, 0b0000010, 0, 0b0100000, 0):
        _send_hb_stale(teensy, node, mask)
        node._publish_link_status()
    assert node._hb_stale_episodes[1] == 2
    assert node._hb_stale_episodes[5] == 1
    assert node._hb_stale_episodes[0] == 0


def test_link_status_surfaces_hb_stale_episode_counters(bridge):
    """/link_status carries the cumulative per-axis episode census (axis order
    0..6) so a session can be compared before/after a frame-drop fix without
    grepping the log."""
    teensy, node = bridge
    _send_hb_stale(teensy, node, 0b0000100)      # leg 2
    node._publish_link_status()
    _send_hb_stale(teensy, node, 0)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['hb_stale_episodes'] == '0,0,1,0,0,0,0'
    assert int(kv['hb_stale_episode_ms_max'].split(',')[2]) >= 0


def test_link_status_diag_hb_stale_legs_from_diagnostic_flag_bit0(bridge):
    """Per-axis DIAGNOSTIC.flags bit 0 (heartbeat stale) for legs 0-5, the leg
    equivalent of the BB 7/8 gate in _bb_motor_states_for_robot_state."""
    teensy, node = bridge
    # Leg 2 stale (bit0 set), leg 4 fresh-and-clean (bit0 clear).
    d2 = Diagnostic(axis_id=2, flags=0x1)
    d4 = Diagnostic(axis_id=4, flags=0x2)   # HB_SEEN only, not stale
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d2.pack())
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), d4.pack())
    assert _wait_until(lambda: 2 in node._latest_diag and 4 in node._latest_diag)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['diag_hb_stale_legs'] == '2'


def test_link_status_diag_hb_stale_legs_dash_when_none(bridge):
    teensy, node = bridge
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['diag_hb_stale_legs'] == '-'


def test_guard_fault_repeats_every_5s_rate_exact(bridge):
    """While latched, a persistent 'TEENSY GUARD LATCHED' ERROR repeats every
    _GUARD_LATCH_REPEAT_S — rate-exact off the last-log timestamp, not throttle
    magic. Between repeats the reminder is silent."""
    from unittest.mock import MagicMock
    from jugglebot.teensy_bridge_node import _GUARD_LATCH_REPEAT_S
    teensy, node = bridge
    # max_dev_leg=1 (no ODrive diag sent → empty _latest_diag) so the reminder's
    # leg hint comes from the frozen MAX_DEVIATION snapshot fallback.
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1,
                      max_dev_leg=1, max_dev_value=-0.552)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)

    node._logger = MagicMock()
    node._publish_link_status()            # edge fires + anchors the reminder
    assert any('FAULT LATCHED' in m for m in _messages(node._logger.error))

    # A second publish within the interval must NOT emit a reminder.
    node._logger = MagicMock()
    node._publish_link_status()
    assert not any('TEENSY GUARD LATCHED' in m for m in _messages(node._logger.error))

    # Backdate the anchor past the interval → the reminder must fire once.
    node._logger = MagicMock()
    node._last_guard_latch_log_t = time.monotonic() - (_GUARD_LATCH_REPEAT_S + 1.0)
    node._publish_link_status()
    reminders = [m for m in _messages(node._logger.error)
                 if 'TEENSY GUARD LATCHED' in m]
    assert len(reminders) == 1
    assert 'MAX_DEVIATION' in reminders[0]
    assert 'CLEAR_ERRORS required' in reminders[0]
    # The persistent reminder now carries the culprit-leg hint too (it had NONE
    # before, even for ODRIVE_FATAL): reuse of _guard_fault_leg_hint() names the
    # leg from the frozen snapshot when the ODrive-diag cache is empty.
    assert 'leg 1' in reminders[0]


def test_max_deviation_latch_attributed_from_frozen_snapshot(bridge):
    """The EXACT 2026-07-16 S4 shape: a MAX_DEVIATION guard latch with ZERO
    ODrive errors, so _latest_diag is empty and the primary per-axis diag scan
    finds no culprit — the old _guard_fault_leg_hint() therefore printed nothing.

    The edge log must now (a) name the offending leg + trip deviation from the
    firmware's frozen max_dev_leg/max_dev_value snapshot, and (b) append the raw
    live-deviation vector for multi-leg context; /link_status must carry
    guard_fault_leg as a direct, already-gated field. Previously uncovered."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._logger = MagicMock()
    # NO Diagnostic frames sent → _latest_diag stays empty (all three real
    # 2026-07-16 latches had active_errors==0). Leg 1 crossed first (leg-1-first,
    # matching the forensics) at dev=-0.552 rev.
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1,
                      live_deviation=(-0.55, -0.31, 0.34, 0.33, -0.12, 0.41),
                      max_dev_leg=1, max_dev_value=-0.552,
                      max_dev_u0=0.52, max_dev_enc=1.07)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.MAX_DEVIATION))
    assert not node._latest_diag, "precondition: diag cache empty (zero ODrive errors)"
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, f"expected one edge ERROR, got {_messages(node._logger.error)}"
    assert 'MAX_DEVIATION' in edge[0]
    assert 'leg 1' in edge[0]                       # frozen-snapshot attribution
    assert 'dev=-0.552 rev at trip' in edge[0]      # trip deviation
    assert 'live_dev=[' in edge[0]                  # multi-leg context vector
    assert '-0.55' in edge[0] and '+0.41' in edge[0]

    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['guard_fault_leg'] == '1'             # direct gated field
    assert kv['max_dev_leg'] == '1'                 # raw frozen snapshot present


def test_guard_fault_leg_empty_when_cleared_but_snapshot_persists(bridge):
    """max_dev_leg is 'last latch since boot' and PERSISTS after /clear_errors,
    so a consumer asking 'is a leg AT FAULT right now?' must not read it raw.
    guard_fault_leg gates on an ACTIVE MAX_DEVIATION latch: with fault_state==NONE
    but max_dev_leg still 1 from a prior latch, guard_fault_leg is '' while the
    raw max_dev_leg snapshot stays visible."""
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      max_dev_leg=1, max_dev_value=-0.552)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['guard_fault_leg'] == ''              # gated off — fault cleared
    assert kv['max_dev_leg'] == '1'                 # raw snapshot still visible


def test_guard_fault_clear_logs_info_and_resets_anchor(bridge):
    """Clearing the fault (fault_state→NONE) logs an INFO and resets the
    persistent-reminder anchor so a future latch starts fresh."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    faulted = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                           bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                           fault_state=int(FaultState.ODRIVE_FATAL),
                           flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), faulted.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.ODRIVE_FATAL))
    node._publish_link_status()            # latch
    assert node._last_guard_latch_log_t is not None

    cleared = HeartbeatT2J(t_teensy_us=2, link_state=int(LinkState.UP),
                           bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                           fault_state=int(FaultState.NONE),
                           flags=0, uptime_ms=2)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), cleared.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.NONE))
    node._logger = MagicMock()
    node._publish_link_status()
    assert any('cleared' in m for m in _messages(node._logger.info))
    assert node._last_guard_latch_log_t is None


# ── F3: ODrive error decode / propagation ──────────────────────
#
# Until F3 the 32-bit active_errors + disarm_reason masks reached the Jetson
# intact and were then thrown away: robot_state collapsed them to booleans, the
# guard hint printed '(leg 3)' with no cause, and odrive.ERROR_CODES had zero
# consumers in the launched graph. These tests pin the three restored consumers.
#
# BOTH MASKS in every case — the 2026-08-10 leg-0 spinout had active_errors == 0
# and SPINOUT_DETECTED only in disarm_reason.

_SPINOUT = 0x4000000        # odrive.ERROR_CODES[67108864] = SPINOUT_DETECTED
_UV = 512                   # DC_BUS_UNDER_VOLTAGE
_MISSING_ESTIMATE = 8


def _odrive_error_lines(logger_mock):
    return [m for m in _messages(logger_mock.error) if 'ODrive error on' in m]


def _latch_odrive_fatal(teensy, node):
    """Drive the Teensy into an ODRIVE_FATAL latch and wait for it."""
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.ODRIVE_FATAL),
                      flags=0, uptime_ms=1)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.ODRIVE_FATAL))


# ── C1: guard-latch hint decodes both masks, all axes ──────────

def test_guard_hint_decodes_error_names_not_just_the_axis(bridge):
    """The guard-latch edge log must NAME the ODrive condition, not just the leg.

    Pre-F3 this printed ' (leg 3)' — an operator could not tell an undervoltage
    from a spinout from a thermistor without decoding the bag by hand."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    diag = Diagnostic(axis_id=3, active_errors=_SPINOUT, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 3 in node._latest_diag)

    node._logger = MagicMock()
    _latch_odrive_fatal(teensy, node)
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, _messages(node._logger.error)
    assert 'leg 3' in edge[0]
    assert 'active=[SPINOUT_DETECTED]' in edge[0]
    assert 'disarm=[]' in edge[0]
    # Raw hex kept beside the names so the line stays decodable against a
    # future firmware whose bits this table does not know.
    assert '0x4000000/0x0' in edge[0]


def test_guard_hint_decodes_disarm_only_fault_2026_08_10_shape(bridge):
    """The EXACT 2026-08-10 leg-0 spinout shape: active_errors == 0, the truth
    sticky in disarm_reason. A decoder that reads only active_errors is blind
    to it, so the hint must name it from disarm_reason alone."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    diag = Diagnostic(axis_id=0, active_errors=0, disarm_reason=_SPINOUT)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 0 in node._latest_diag)

    node._logger = MagicMock()
    _latch_odrive_fatal(teensy, node)
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, _messages(node._logger.error)
    assert 'leg 0' in edge[0]
    assert 'active=[]' in edge[0]
    assert 'disarm=[SPINOUT_DETECTED]' in edge[0]


def test_guard_hint_covers_hand_and_bb_axes(bridge):
    """A hand (6) or Ball Butler (7/8) fault produced a COMPLETELY EMPTY hint
    before F3 — the scan was range(_NUM_LEGS). The loudest line the bridge
    prints stayed silent about the only axis that was broken."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                          Diagnostic(axis_id=6, active_errors=0,
                                     disarm_reason=_MISSING_ESTIMATE).pack())
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                          Diagnostic(axis_id=7, active_errors=_UV,
                                     disarm_reason=0).pack())
    assert _wait_until(lambda: 6 in node._latest_diag and 7 in node._latest_diag)

    node._logger = MagicMock()
    _latch_odrive_fatal(teensy, node)
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, _messages(node._logger.error)
    # Both non-leg axes named, in axis order, joined with '; '.
    assert 'hand: active=[] disarm=[MISSING_ESTIMATE]' in edge[0]
    assert 'bb_pitch: active=[DC_BUS_UNDER_VOLTAGE]' in edge[0]
    assert edge[0].index('hand:') < edge[0].index('bb_pitch:')


def test_guard_hint_unknown_bits_are_surfaced_not_eaten(bridge):
    """An undecodable bit is exactly the datum a forensics line must not lose:
    it survives as one aggregate UNKNOWN(0x…) entry (odrive.error_names'
    contract), never as silence."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    diag = Diagnostic(axis_id=2, active_errors=(1 << 23) | _UV, disarm_reason=0)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 2 in node._latest_diag)

    node._logger = MagicMock()
    _latch_odrive_fatal(teensy, node)
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1
    assert 'DC_BUS_UNDER_VOLTAGE' in edge[0]
    assert 'UNKNOWN(0x800000)' in edge[0]


# ── C2: throttled per-axis error logging (can_node parity) ─────

def test_odrive_error_logged_once_per_throttle_window(bridge):
    """The 10 Hz link-status timer logs a decoded ERROR line per faulted axis,
    then goes quiet for the throttle window — can_node's per-(axis, code) 10 s
    throttle, whose scaffolding survived the port unused in can/motor_state.py.

    Without the throttle this would emit ten lines a second for a latched fault;
    without the logging an ODrive error was invisible in the launch shell unless
    the Teensy guard ALSO latched."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    diag = Diagnostic(axis_id=1, active_errors=_UV, disarm_reason=_UV)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 1 in node._latest_diag)

    node._logger = MagicMock()
    node._publish_link_status()
    lines = _odrive_error_lines(node._logger)
    assert len(lines) == 1, _messages(node._logger.error)
    assert 'ODrive error on leg 1' in lines[0]
    assert 'active=[DC_BUS_UNDER_VOLTAGE]' in lines[0]
    assert 'disarm=[DC_BUS_UNDER_VOLTAGE]' in lines[0]

    # Second tick inside the window: silent.
    node._logger = MagicMock()
    node._publish_link_status()
    assert _odrive_error_lines(node._logger) == []

    # Backdate the per-code stamps past the window → one more line.
    stamps = node._error_log.last_error_log_times(1)
    for code in list(stamps):
        stamps[code] -= (node._error_log.error_log_throttle_sec + 1.0)
    node._logger = MagicMock()
    node._publish_link_status()
    assert len(_odrive_error_lines(node._logger)) == 1


def test_new_error_code_logs_immediately_inside_the_window(bridge):
    """Throttling is per (axis, CODE), not per axis: a NEW condition appearing
    mid-window must log at once. That is the whole point of the per-code key —
    an axis already logging an undervoltage must not swallow the spinout that
    follows it."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                          Diagnostic(axis_id=4, active_errors=_UV).pack())
    assert _wait_until(lambda: 4 in node._latest_diag)
    node._logger = MagicMock()
    node._publish_link_status()
    assert len(_odrive_error_lines(node._logger)) == 1

    # Same axis, same window, an ADDITIONAL code.
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                          Diagnostic(axis_id=4,
                                     active_errors=_UV | _SPINOUT).pack())
    assert _wait_until(lambda: int(node._latest_diag[4].active_errors)
                       == (_UV | _SPINOUT))
    node._logger = MagicMock()
    node._publish_link_status()
    lines = _odrive_error_lines(node._logger)
    assert len(lines) == 1, _messages(node._logger.error)
    assert 'SPINOUT_DETECTED' in lines[0]


def test_no_odrive_error_log_when_masks_are_clean(bridge):
    """A healthy axis produces no line at all — the timer must not narrate
    silence (a clean bench log is what makes a real line visible)."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC),
                          Diagnostic(axis_id=0, axis_state=8,
                                     active_errors=0, disarm_reason=0).pack())
    assert _wait_until(lambda: 0 in node._latest_diag)
    node._logger = MagicMock()
    node._publish_link_status()
    assert _odrive_error_lines(node._logger) == []


# ── C3: decoded names in robot_state.error[], fatal-gated ──────

def test_robot_state_error_carries_decoded_names_when_fatal(bridge):
    """When has_fatal_odrive_error is already true, error[] gains one decoded
    line per faulted axis — the raw-error detail can_node carried and the port
    dropped. The coarse fault_state string stays FIRST (state-minimap.js renders
    error[0] as the headline)."""
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=5, axis_state=8,
                      active_errors=_SPINOUT, disarm_reason=_SPINOUT)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 5 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_odrive_error is True
    assert msg.error[0].startswith('Fatal ODrive issue')
    decoded = [e for e in msg.error if e.startswith('ODrive leg 5:')]
    assert len(decoded) == 1, msg.error
    assert 'active=[SPINOUT_DETECTED]' in decoded[0]
    assert 'disarm=[SPINOUT_DETECTED]' in decoded[0]
    assert '0x4000000/0x4000000' in decoded[0]


def test_robot_state_decoded_names_never_create_a_new_fault_path(bridge):
    """THE non-negotiable gate. orchestrator_node._tick force-FAULTs on ANY
    non-empty robot_state.error[], so a decoded line appended for a NON-fatal
    condition would manufacture a brand-new FAULT path out of pure
    observability.

    A hand-axis (6) error is exactly that case: has_fatal_odrive_error is
    computed from the LEG slice only, so the hand's mask leaves it False — and
    no 'ODrive …' line may appear."""
    teensy, node = bridge
    teensy.send_telemetry()
    diag = Diagnostic(axis_id=6, axis_state=8,
                      active_errors=_MISSING_ESTIMATE,
                      disarm_reason=_MISSING_ESTIMATE)
    teensy.send_to_jetson(int(MsgType.DIAGNOSTIC), diag.pack())
    assert _wait_until(lambda: 6 in node._latest_diag
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_odrive_error is False, \
        'precondition: a hand-axis error is not a fatal LEG condition'
    assert [e for e in msg.error if e.startswith('ODrive ')] == [], msg.error
    # The raw masks are still carried per-axis — the decode is a convenience
    # layer over them, never the only copy.
    assert msg.motor_states[6].active_errors == _MISSING_ESTIMATE


def test_robot_state_decoded_names_cover_every_faulted_axis(bridge):
    """Once fatal, EVERY axis with a non-zero mask is decoded (not just the
    leg that tripped the flag) — a bus-wide undervoltage names all of them,
    and the hand/BB axes are no longer invisible."""
    teensy, node = bridge
    teensy.send_telemetry()
    for axis in (0, 2, 6):
        teensy.send_to_jetson(
            int(MsgType.DIAGNOSTIC),
            Diagnostic(axis_id=axis, axis_state=8, active_errors=_UV).pack())
    assert _wait_until(lambda: {0, 2, 6} <= set(node._latest_diag)
                       and node._latest_telemetry is not None)
    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_odrive_error is True   # legs 0/2 carry active errors
    decoded = [e for e in msg.error if e.startswith('ODrive ')]
    assert len(decoded) == 3, msg.error
    assert decoded[0].startswith('ODrive leg 0:')
    assert decoded[1].startswith('ODrive leg 2:')
    assert decoded[2].startswith('ODrive hand:')


# ── C1 regression: the MAX_DEVIATION attribution is ADDITIVE ───
#
# F3 widened the diag scan from range(_NUM_LEGS) to every axis in _latest_diag,
# which was right — a hand or Ball Butler fault used to produce an empty hint.
# But the frozen-snapshot MAX_DEVIATION attribution sat in the ELSE branch of
# "did the scan find anything", and axes 7/8 carry a STICKY disarm_reason that
# is routinely non-zero for entirely benign historical reasons. So on any
# machine where BB had ever disarmed, the widened scan always found "a culprit"
# and the else-branch never ran — silently deleting the one line that names the
# leg, which is the documented 2026-07-16 S4 attribution shape.

def test_max_deviation_attribution_survives_a_sticky_bb_disarm_reason(bridge):
    """THE regression. A MAX_DEVIATION latch with a benign sticky BB
    disarm_reason in the cache must still print the leg + trip deviation."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    # A Ball Butler axis with a sticky disarm_reason and NO active error — the
    # benign residue of some earlier, unrelated disarm.
    teensy.send_to_jetson(
        int(MsgType.DIAGNOSTIC),
        Diagnostic(axis_id=7, axis_state=1,
                   active_errors=0, disarm_reason=_MISSING_ESTIMATE).pack())
    assert _wait_until(lambda: 7 in node._latest_diag)

    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1,
                      max_dev_leg=1, max_dev_value=-0.552)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.MAX_DEVIATION))
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert len(edge) == 1, _messages(node._logger.error)
    # BOTH sources present: the BB decode the widening added…
    assert 'bb_pitch' in edge[0] or 'ODrive' in edge[0] or 'pitch' in edge[0], edge[0]
    # …AND the frozen-snapshot leg attribution the else-branch was suppressing.
    assert 'leg 1' in edge[0], edge[0]
    assert 'dev=-0.552 rev at trip' in edge[0], edge[0]


def test_max_deviation_attribution_is_joined_not_replaced(bridge):
    """A LEG with a real ODrive error alongside a MAX_DEVIATION latch: the two
    answer different questions ('which axis reports an error' vs 'which leg
    crossed the limit first') and both must appear."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    teensy.send_to_jetson(
        int(MsgType.DIAGNOSTIC),
        Diagnostic(axis_id=4, axis_state=8, active_errors=_SPINOUT).pack())
    assert _wait_until(lambda: 4 in node._latest_diag)

    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1,
                      max_dev_leg=2, max_dev_value=+0.771)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.MAX_DEVIATION))
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert 'leg 4' in edge[0] and 'SPINOUT_DETECTED' in edge[0], edge[0]
    assert 'leg 2 first to cross' in edge[0], edge[0]
    assert 'dev=+0.771 rev at trip' in edge[0], edge[0]
    assert ' | ' in edge[0], f'the two clauses must be joined: {edge[0]}'


def test_max_deviation_on_the_hand_axis_is_named_hand_not_leg_6(bridge):
    """`max_dev_leg` is an axis id; the firmware's hand-lane guard reports
    HAND_AXIS (6). The 2026-09-13 R3 sitting latched twice on the hand and
    both lines read "leg 6 first to cross" beside a six-entry legs-only
    `live_dev` of zeros — the operator could not tell which axis moved."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    node._logger = MagicMock()
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1,
                      max_dev_leg=6, max_dev_value=+2.506)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None
                       and int(node._latest_heartbeat.fault_state)
                       == int(FaultState.MAX_DEVIATION))
    node._publish_link_status()

    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert 'hand first to cross' in edge[0], edge[0]
    assert 'leg 6' not in edge[0], edge[0]
    assert 'dev=+2.506 rev at trip' in edge[0], edge[0]


# ── C2/C3 honesty: a frozen diag cache stops being narrated ────
#
# _latest_diag is a last-value cache with NO eviction, so after a link loss it
# freezes and C2/C3 kept decoding it forever: a live-sounding 'ODrive error on
# leg 2: …' every 10 s, and a decoded string in every robot_state.error[],
# describing a bitfield minutes old — printed alongside the bridge's own "link
# lost" line, so the loudest thing on screen was the least current.
#
# C1 (_guard_fault_leg_hint) is deliberately NOT gated this way: at latch time
# the sticky disarm_reason is often the only surviving record of the cause.

def _age_diag(node, axis, seconds):
    """Backdate one axis's diagnostic arrival stamp (no sleeping)."""
    from jugglebot.teensy_bridge_node import _DIAG_NARRATE_FRESH_S
    with node._lock:
        node._latest_diag_mono[axis] -= seconds
    return _DIAG_NARRATE_FRESH_S


def test_c2_is_silent_about_a_stale_axis_but_not_a_fresh_one(bridge):
    """One stale axis, one fresh: only the fresh one is narrated."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    for axis in (1, 3):
        teensy.send_to_jetson(
            int(MsgType.DIAGNOSTIC),
            Diagnostic(axis_id=axis, axis_state=8, active_errors=_UV).pack())
    assert _wait_until(lambda: {1, 3} <= set(node._latest_diag))

    budget = _age_diag(node, 1, 10.0)
    assert budget < 10.0, 'precondition: 10 s is beyond the narration budget'

    node._logger = MagicMock()
    node._publish_link_status()
    lines = _odrive_error_lines(node._logger)
    assert not any('leg 1' in m for m in lines), \
        f'a frozen diagnostic was narrated as if current: {lines}'
    assert any('leg 3' in m for m in lines), \
        f'the fresh axis must still be decoded: {lines}'


def test_c3_omits_a_stale_axis_from_robot_state_errors(bridge):
    """Same rule on the published strings. The coarse fault headline stays —
    only the per-axis detail that can no longer be corroborated drops out."""
    teensy, node = bridge
    teensy.send_telemetry()
    for axis in (0, 2):
        teensy.send_to_jetson(
            int(MsgType.DIAGNOSTIC),
            Diagnostic(axis_id=axis, axis_state=8, active_errors=_SPINOUT).pack())
    assert _wait_until(lambda: {0, 2} <= set(node._latest_diag)
                       and node._latest_telemetry is not None)
    _age_diag(node, 0, 10.0)

    node._publish_robot_state()
    msg = node.robot_state_pub.published[-1]
    assert msg.has_fatal_odrive_error is True
    assert msg.error[0].startswith('Fatal ODrive issue'), msg.error
    decoded = [e for e in msg.error if e.startswith('ODrive ')]
    assert [e for e in decoded if e.startswith('ODrive leg 0:')] == [], \
        f'stale axis narrated in robot_state.error[]: {msg.error}'
    assert len([e for e in decoded if e.startswith('ODrive leg 2:')]) == 1, msg.error


def test_c1_still_names_a_stale_axis_at_latch_time(bridge):
    """The deliberate carve-out. A guard latch is a one-shot event and the
    sticky disarm_reason is frequently the ONLY record of what caused it —
    suppressing it on age would trade a stale-but-real attribution for none."""
    from unittest.mock import MagicMock
    teensy, node = bridge
    teensy.send_to_jetson(
        int(MsgType.DIAGNOSTIC),
        Diagnostic(axis_id=3, axis_state=8, active_errors=_SPINOUT).pack())
    assert _wait_until(lambda: 3 in node._latest_diag)
    _age_diag(node, 3, 60.0)

    node._logger = MagicMock()
    _latch_odrive_fatal(teensy, node)
    node._publish_link_status()
    edge = [m for m in _messages(node._logger.error) if 'FAULT LATCHED' in m]
    assert 'leg 3' in edge[0], \
        f'C1 must NOT inherit the C2/C3 staleness gate: {edge[0]}'
    assert 'SPINOUT_DETECTED' in edge[0], edge[0]


# ── profile ────────────────────────────────────────────────────

def test_profile_published(bridge):
    teensy, node = bridge
    prof = Profile(t_teensy_us=1, free_heap_bytes=40000,
                   interp_deadline_misses=0, udp_rtt_us=250)
    teensy.send_to_jetson(int(MsgType.PROFILE), prof.pack())
    assert _wait_until(lambda: node._latest_profile is not None)
    node._publish_profile()
    assert len(node.profile_pub.published) == 1
    msg = node.profile_pub.published[0]
    kv = {v.key: v.value for v in msg.values}
    assert kv['free_heap_bytes'] == '40000'
    assert kv['interp_deadline_misses'] == '0'


# ── TIME_OF_DAY responder (inbound RPC, ADR-0008) ─────────────

def test_time_of_day_responder(bridge):
    """The Teensy-initiated TIME_OF_DAY_QUERY gets an OK response with 8 bytes."""
    import struct
    from teensy_link import RpcMethod, RpcStatus, RpcResponse

    teensy, node = bridge
    teensy.send_rpc_request(int(RpcMethod.TIME_OF_DAY_QUERY), req_id=77)
    got = teensy.wait_for(int(MsgType.RPC_RESPONSE), count=1, timeout=2.0)
    assert got, "no RPC_RESPONSE to TIME_OF_DAY_QUERY"
    resp = RpcResponse.unpack(got[0].payload[:p.RPC_RESPONSE_SIZE])
    assert resp.req_id == 77
    assert resp.status == int(RpcStatus.OK)
    assert resp.res_len == 8
    blob = got[0].payload[p.RPC_RESPONSE_SIZE:p.RPC_RESPONSE_SIZE + resp.res_len]
    (wall_us,) = struct.unpack('<Q', blob)
    assert wall_us > 0
    # P2 (bridge-temporal-trustworthiness): HOW that stamp was built is bagged.
    # A silent userspace fallback would restore the +processing/2 anchor bias
    # invisibly, so /link_status carries the mode the responder actually used.
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['tod_stamp_mode'] == node._tod.stamp_mode
    assert kv['tod_stamp_mode'] in ('kernel-midpoint', 'userspace')


# ── ARMING_CONTRACT (A1 / A5) ──────────────────────────────────

def test_enable_setpoint_output_true_is_inert_no_boot_arm():
    """A1 — the boot-arm path is REMOVED: constructing the node with
    enable_setpoint_output=true must NOT arm. Boot-arming ran ZERO
    preconditions (nothing can legitimately stream at __init__), so it armed
    onto a silent :5557 and the firmware's MPC-staleness watchdog latched
    within one guard tick — reconfirmed live 2026-07-15 21:32. The parameter
    survives only so stale launch invocations fail loud (an ERROR log), not
    weird (an instant latch)."""
    from unittest.mock import patch
    from jugglebot.teensy_bridge_node import TeensyBridgeNode

    orig = TeensyBridgeNode.declare_parameter

    def declare(self, name, default_value):
        if name == 'enable_setpoint_output':
            default_value = True
        return orig(self, name, default_value)

    with patch.object(TeensyBridgeNode, 'declare_parameter', declare):
        teensy, client, node = _build_paired_node()
    try:
        assert bool(node.get_parameter('enable_setpoint_output').value) is True
        assert node._mpc_active is False          # NOT armed
        assert node._sp_thread is None            # no ingest thread
        assert node._sp_source is None            # no :5557 subscription
    finally:
        _teardown(teensy, client, node)


def test_link_status_surfaces_firmware_arm_took_bit(bridge):
    """A5 — HeartbeatT2J bit3 (the firmware's own mpc_active, put on the wire
    precisely so 'a setpoint source can verify its arm actually took') surfaces
    as 'teensy_mpc_active' on /link_status. A persistent split between it and
    the host 'mpc_active' KeyValue means an arm/disarm never took on the wire."""
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE),
                      flags=0x1 | 0x8, uptime_ms=1)  # bit0 time_synced, bit3 MPC_ACTIVE
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['teensy_mpc_active'] == '1'   # firmware says armed
    assert kv['mpc_active'] == '0'          # host disarmed — the split is visible




def test_link_status_surfaces_the_latched_scheduled_hold(bridge):
    """`sched_refused` / `sched_stops` on /link_status (2026-09-18).

    THE READING THIS ENABLES: the first MAX_DEVIATION latch of the 2026-09-18
    sitting had the hand not moving AT ALL (`vel_ff_cmd` 0.00, the `pos_cmd`
    echo flat at 9.627 rev) while the guard tripped at -3.28 rev. That is the
    FW 22 latched scheduled hold: the hand group's cover expired into a C2 stop
    (`sched_stops`), the next plan's opening REST was refused as a
    discontinuous resume (`sched_refused`, leg_interp.cpp:514-520), the group
    kept HOLDING, and the guard deliberately measured the REFUSED incoming
    command against the encoder (leg_interp.cpp:1226-1228). Both counters were
    on the wire and neither was surfaced, so the bag could not tell that state
    apart from a hand that was being commanded and failing to follow.
    """
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK), bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.MAX_DEVIATION),
                      flags=0, uptime_ms=1, sched_stops=4, sched_refused=2)
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._latest_heartbeat is not None)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert kv['sched_stops'] == '4'
    assert kv['sched_refused'] == '2'


def test_link_status_surfaces_the_fw38_sched_census_and_frame_ages(bridge):
    """FW 38 / PROTOCOL 11 (BUG-58): every scheduled-lane counter and the
    heartbeat window's frame-age census reach /link_status, so a bag holds the
    firmware side of every STOP; a window with no stamped frame reads 'none'."""
    teensy, node = bridge
    for gen, (age_max, want) in enumerate([(71_500, '71500'),
                                           (-2 ** 31, 'none')]):
        hb = HeartbeatT2J(t_teensy_us=1 + gen, link_state=int(LinkState.UP),
                          bus1_health=int(BusHealth.OK),
                          bus2_health=int(BusHealth.OK),
                          fault_state=int(FaultState.NONE), flags=0,
                          uptime_ms=1 + gen, sched_expired=5, sched_demoted=6,
                          sched_superseded=7, sched_stale=8,
                          sched_hand_c1_stops=9, sched_future_drops=10,
                          sched_q_overflow=12, rx_age_max_us=age_max,
                          rx_age_le25=3, rx_age_le50=1, rx_age_le70=0,
                          rx_age_gt70=2)
        before = node._heartbeat_gen
        teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
        assert _wait_until(lambda: node._heartbeat_gen != before)
        node._publish_link_status()
        kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
        assert (kv['sched_expired'], kv['sched_demoted'], kv['sched_superseded'],
                kv['sched_stale'], kv['sched_hand_c1_stops'],
                kv['sched_future_drops'], kv['sched_q_overflow']) == (
                    '5', '6', '7', '8', '9', '10', '12')
        assert kv['rx_age_max_us'] == want
        assert (kv['rx_age_le25'], kv['rx_age_le50'], kv['rx_age_le70'],
                kv['rx_age_gt70']) == ('3', '1', '0', '2')
        # sched_refused keeps its one, original KeyValue (no duplicate key).
        keys = [v.key for v in node.link_status_pub.published[-1].values]
        assert keys.count('sched_refused') == 1


def test_link_status_surfaces_the_fw40_downlink_ledger(bridge):
    """FW 40 / PROTOCOL 12 (FEAT-41): the firmware's downlink ledger reaches
    /link_status, with the host's own verdict beside it. No setpoint was sent
    here, so setpoints_lost is 0 whatever the firmware's counter says."""
    teensy, node = bridge
    hb = HeartbeatT2J(t_teensy_us=1, link_state=int(LinkState.UP),
                      bus1_health=int(BusHealth.OK),
                      bus2_health=int(BusHealth.OK),
                      fault_state=int(FaultState.NONE), flags=0, uptime_ms=1,
                      dn_rx_setpoints=4001, dn_queue_dropped=2, dn_seq_gaps=3,
                      dn_crc_errors=5, sched_frames=3990, sp_seq_drops=7,
                      sp_no_hand=11, sp_no_sched=13)
    before = node._heartbeat_gen
    teensy.send_to_jetson(int(MsgType.HEARTBEAT_T2J), hb.pack())
    assert _wait_until(lambda: node._heartbeat_gen != before)
    node._publish_link_status()
    kv = {v.key: v.value for v in node.link_status_pub.published[-1].values}
    assert (kv['dn_rx_setpoints'], kv['dn_queue_dropped'], kv['dn_seq_gaps'],
            kv['dn_crc_errors'], kv['sched_frames'], kv['sp_seq_drops'],
            kv['sp_no_hand'], kv['sp_no_sched']) == (
                '4001', '2', '3', '5', '3990', '7', '11', '13')
    assert kv['setpoints_lost'] == '0'


# ── FW 57: the can-bridge bus role map ─────────────────────────────────────────
def test_bridge_role_map_logged_and_matching_map_does_not_refuse(bridge):
    from types import SimpleNamespace
    from jugglebot import can_bus_log as _cbl
    _teensy, node = bridge
    exp = _cbl.expected_role_map()
    try:
        node._record_bridge_roles(SimpleNamespace(
            ctrl_jugglebot=exp['jugglebot'], ctrl_ball_butler=exp['ball_butler'],
            ctrl_wave_camera=exp['wave_camera']))
        assert node._bridge_role_mismatch is None
        ok, why = node._arm_setpoint_output_locked()
        assert 'MISMATCH' not in why
    finally:
        _cbl.set_reported_role_map(None)


def test_bridge_role_map_mismatch_refuses_to_arm(bridge):
    from types import SimpleNamespace
    from jugglebot import can_bus_log as _cbl
    _teensy, node = bridge
    exp = _cbl.expected_role_map()
    # The July layout as a board would report it if flashed from an old table.
    swapped = SimpleNamespace(ctrl_jugglebot=exp['ball_butler'], ctrl_ball_butler=exp['jugglebot'],
                              ctrl_wave_camera=exp['wave_camera'])
    try:
        node._record_bridge_roles(swapped)
        assert node._bridge_role_mismatch and 'MISMATCH' in node._bridge_role_mismatch
        ok, why = node._arm_setpoint_output_locked()
        assert ok is False and 'refuse to arm' in why
        # The console now names the controller the BOARD reported.
        assert _cbl.jugglebot_ctrl() == f"CAN{exp['ball_butler']}"
    finally:
        _cbl.set_reported_role_map(None)
