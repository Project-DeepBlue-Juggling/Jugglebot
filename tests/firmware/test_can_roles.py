"""The can-bridge bus role table (FW 57, BUG-193).

protocol_config.yaml ``can_bus.bridge_roles`` maps each bus role (jugglebot,
ball_butler, wave_camera) to a FlexCAN controller. ``config/generate_config.py``
emits it as ``CanBusRoles::`` into protocol_config.h and ``can_roles.h`` derives
the pins, register base and printed name from it; ``can_buses.cpp`` derives the
FlexCAN_T4 instance types. These tests build the generated header for two
mappings (today's, which is also the 2026-07-31 one, and the 2026-12-07 swap), compile ``can_roles.h`` against each
with the host g++ and assert the derived pins and controllers by static_assert,
then show that a duplicate controller or an FD role on a non-FD controller is
refused by the generator AND by the firmware's static_asserts.
"""
from __future__ import annotations

import copy
import importlib.util
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
FW = ROOT / "ros_ws/src/jugglebot/Teensy_code_canbridge"
_GXX = shutil.which("g++")
needs_gxx = pytest.mark.skipif(_GXX is None, reason="g++ not available")


def _gen():
    spec = importlib.util.spec_from_file_location("_gen_cfg", ROOT / "config/generate_config.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _cfg(roles: dict, need_fd=()):
    cfg = yaml.safe_load((ROOT / "config/protocol_config.yaml").read_text())
    cfg = copy.deepcopy(cfg)
    cfg["can_bus"]["bridge_roles"] = dict(roles)
    cfg["can_bus"]["bridge_roles_need_fd"] = list(need_fd)
    return cfg


TODAY = {"jugglebot": "CAN2", "ball_butler": "CAN1", "wave_camera": "CAN3"}
SWAP = {"jugglebot": "CAN1", "ball_butler": "CAN2", "wave_camera": "CAN3"}
PINS = {"CAN1": (22, 23), "CAN2": (1, 0), "CAN3": (31, 30)}


def _compile(tmp_path: Path, header: str, checks: str):
    """Compile can_roles.h against ``header`` (as protocol_config.h). Returns (rc, stderr)."""
    (tmp_path / "protocol_config.h").write_text(header)
    # Copy can_roles.h beside the synthetic header: a quoted include searches the
    # including file's directory first, so the firmware tree's copy would win.
    shutil.copy(FW / "can_roles.h", tmp_path / "can_roles.h")
    (tmp_path / "main.cpp").write_text('#include "can_roles.h"\nusing namespace CanBridge;\n' + checks)
    r = subprocess.run([_GXX, "-std=c++14", "-fsyntax-only", str(tmp_path / "main.cpp")],
                       capture_output=True, text=True)
    return r.returncode, r.stderr


def _checks(roles: dict) -> str:
    lines = []
    for idx, role in ((0, "ball_butler"), (1, "wave_camera"), (2, "jugglebot")):
        ctrl = roles[role]
        tx, rx = PINS[ctrl]
        n = int(ctrl[-1])
        lines.append(f'static_assert(role_ctrl({idx}) == {n}, "{role} controller");')
        lines.append(f'static_assert(can_ctrl_info(role_ctrl({idx})).tx_pin == {tx}, "{role} tx pin");')
        lines.append(f'static_assert(can_ctrl_info(role_ctrl({idx})).rx_pin == {rx}, "{role} rx pin");')
    return "\n".join(lines) + "\n"


def test_generator_validates_the_live_table():
    gen = _gen()
    live = yaml.safe_load((ROOT / "config/protocol_config.yaml").read_text())["can_bus"]
    assert gen.bridge_roles(live) == {"jugglebot": 2, "ball_butler": 1, "wave_camera": 3}


@pytest.mark.parametrize("roles", [TODAY, SWAP], ids=["2026-12-08", "2026-12-07"])
def test_generated_header_for_mapping(roles):
    gen = _gen()
    h = gen.generate_cpp(_cfg(roles))
    for role, ctrl in roles.items():
        assert f"constexpr uint8_t {role.upper()} = {ctrl[-1]}u;" in h


@needs_gxx
@pytest.mark.parametrize("roles", [TODAY, SWAP], ids=["2026-12-08", "2026-12-07"])
def test_can_roles_compiles_and_derives_pins(tmp_path, roles):
    gen = _gen()
    rc, err = _compile(tmp_path, gen.generate_cpp(_cfg(roles)), _checks(roles))
    assert rc == 0, err


@pytest.mark.parametrize("roles,need_fd,match", [
    ({"jugglebot": "CAN1", "ball_butler": "CAN1", "wave_camera": "CAN3"}, (), "two roles to one controller"),
    ({"jugglebot": "CAN4", "ball_butler": "CAN2", "wave_camera": "CAN3"}, (), "not one of"),
    ({"jugglebot": "CAN1", "ball_butler": "CAN2"}, (), "must name exactly"),
    (TODAY, ("jugglebot",), "not FD-capable"),
])
def test_generator_refuses_bad_tables(roles, need_fd, match):
    gen = _gen()
    with pytest.raises(ValueError, match=match):
        gen.generate_cpp(_cfg(roles, need_fd))


_HAND_HEADER = """#pragma once
#include <cstdint>
namespace CanBusRoles {{
  constexpr uint8_t JUGGLEBOT = {j}u;
  constexpr uint8_t BALL_BUTLER = {b}u;
  constexpr uint8_t WAVE_CAMERA = {w}u;
  constexpr bool JUGGLEBOT_NEEDS_FD = {jfd};
  constexpr bool BALL_BUTLER_NEEDS_FD = false;
  constexpr bool WAVE_CAMERA_NEEDS_FD = false;
}}
"""


@needs_gxx
def test_static_assert_refuses_duplicate_controller(tmp_path):
    # A hand-edited (non-generated) header bypasses the generator's check; the
    # firmware must still refuse to build.
    rc, err = _compile(tmp_path, _HAND_HEADER.format(j=1, b=1, w=3, jfd="false"), "")
    assert rc != 0 and "three different controllers" in err


@needs_gxx
def test_static_assert_refuses_fd_role_on_non_fd_controller(tmp_path):
    rc, err = _compile(tmp_path, _HAND_HEADER.format(j=1, b=2, w=3, jfd="true"), "")
    assert rc != 0 and "needs CAN-FD" in err
    rc, err = _compile(tmp_path, _HAND_HEADER.format(j=3, b=2, w=1, jfd="true"), "")
    assert rc == 0, err
