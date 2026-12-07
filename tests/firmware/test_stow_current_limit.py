"""I-FW-23 (FEAT-76): the return-to-Stow current limit, the pure-Python layer.

The behaviour (frames, order, restore on every exit) is pinned by the compiled
native drivers (`native/test_leg_deactivate.cpp` and `native/test_leg_activate.cpp`,
the "I-FW-23:" cases). What a single-TU native test cannot see is pinned here:

  * the config bounds of the one named constant, so an edit to the YAML that would
    starve a healthy Stow (a limit below the static hold drops the Platform) or
    make the limit meaningless (at or above the flight limit) fails the commit;
  * the call-site map: every firmware Stow target is preceded by the lowering, and
    the Set_Limits frame carrying the Stow constant is built in one place only.
"""
from __future__ import annotations

import re
from pathlib import Path

import jugglebot.hardware_config as hw  # on sys.path via tests/conftest

FW = Path(__file__).resolve().parents[2] / "ros_ws/src/jugglebot/Teensy_code_canbridge"

# Largest healthy |Iq setpoint| over nine Stow descents in the 2026-12-02 bags
# (two of them from tilted poses), any Leg, 1 s before to 2 s after the descent.
# Re-measure before lowering the floor below.
HEALTHY_STOW_PEAK_A = 4.4
# Floor: the healthy peak with a Tilt (x1.7 load share at 4 deg) and the 0.2 g
# deceleration stacked on the static hold lands near 6 A (logbook
# 2026-12-03-stow-current-limit, Discussion). Below it a Stow may saturate.
STOW_LIMIT_FLOOR_A = 6.0


def _src(name: str) -> str:
    return (FW / name).read_text()


def test_the_stow_limit_sits_between_a_healthy_stow_and_the_flight_limit():
    lim = hw.JB_OP_STOW_LEG_CURR_LIMIT_A
    assert lim >= STOW_LIMIT_FLOOR_A > HEALTHY_STOW_PEAK_A
    assert lim < hw.ODRIVE_LEG_CURR_LIMIT_A


def test_the_firmware_header_carries_the_generated_value():
    m = re.search(r"STOW_LEG_CURR_LIMIT_A\s*=\s*([0-9.]+)f;", _src("hardware_config.h"))
    assert m and float(m.group(1)) == hw.JB_OP_STOW_LEG_CURR_LIMIT_A


def test_the_stow_constant_reaches_the_wire_only_through_the_gate():
    for path in sorted(FW.glob("*.cpp")) + [FW / "Teensy_code_canbridge.ino"]:
        if path.name == "leg_stow_gate.cpp":
            continue
        code = re.sub(r"//[^\n]*", "", path.read_text())   # comments may name it
        assert "STOW_LEG_CURR_LIMIT_A" not in code, path.name


def test_every_stow_target_is_preceded_by_the_lowering():
    # Each firmware site that sends a Leg its Stow target over TRAP_TRAJ.
    for name in ("leg_deactivate.cpp",):
        lines = _src(name).splitlines()
        sites = [k for k, l in enumerate(lines)
                 if "encode_leg_setpoint(i, STOW_OFF_POSE_REV" in l]
        assert sites, name
        for k in sites:
            window = "\n".join(lines[max(0, k - 8):k])
            assert "stow_limit_lower_tx(i)" in window, (name, k + 1)
    # FW 57 U3: ACTIVATE's RETURN is one Leg lane goal to Stow (start_return); the
    # lowering is queued for every target Leg before that goal is posted.
    act = _src("leg_activate.cpp")
    body = act[act.index("static void start_return() {"):]
    body = body[:body.index("\n}")]
    assert "stow_limit_lower_tx(i)" in body
    assert body.index("stow_limit_lower_tx(i)") < body.index("lane_goal(legs, stow,")
    # The deferred stow lowers before interp_begin_stow and restores in end_stow.
    fm = _src("fault_machine.cpp")
    assert fm.index("stow_limit_lower_tx(i)") < fm.index("interp_begin_stow();")
    end = fm[fm.index("static void end_stow()"):]
    assert "stow_limit_restore_tx(" in end[:end.index("\n}")]


def test_every_descent_end_but_bus_down_restores():
    gate = _src("leg_stow_gate.cpp")
    body = gate[gate.index("DescentStep stow_descent_step("):]
    for outcome in ("DROPPED", "ARRIVED", "TIMED_OUT"):
        ret = body.index(f"return DescentStep::{outcome};")
        assert "stow_limit_restore_tx(targets)" in body[max(0, ret - 200):ret], outcome
    bus = body.index("return DescentStep::BUS_DOWN;")
    assert "stow_limit_restore_tx" not in body[max(0, bus - 200):bus]
    # ACTIVATE SETUP sends the flight limit to every Leg it configures.
    assert "stow_limit_flight_tx(i)" in _src("leg_activate.cpp")
