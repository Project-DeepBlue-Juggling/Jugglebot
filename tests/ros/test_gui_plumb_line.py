# -*- coding: utf-8 -*-
"""The GUI's Plumb Line scene layer (FEAT-27).

``tests/ros/js/plumb_line_harness.js`` runs the real DOM-free
``ros_ws/gui/js/plumb-line-model.js`` under node: what the layer draws from the
``plumb_line_*`` values of ``mocap/status``. The source-text half pins the key
strings against ``mocap_status.py`` and the wiring in ``main.js`` and
``plumb-line.js`` (no browser pass).
"""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from jugglebot import mocap_status as ms
from jugglebot.tracking.ballistics import GRAVITY_MMPS2
from tests.ros._node import find_node as _find_node

REPO = Path(__file__).resolve().parents[2]
JS = REPO / "ros_ws" / "gui" / "js"
HARNESS = REPO / "tests" / "ros" / "js" / "plumb_line_harness.js"
NODE = _find_node()


@pytest.fixture(scope="module")
def out(tmp_path_factory):
    if NODE is None:
        pytest.skip("node not installed")
    sb = tmp_path_factory.mktemp("plumbline")
    shutil.copy(JS / "plumb-line-model.js", sb / "plumb-line-model.js")
    shutil.copy(HARNESS, sb / "harness.js")
    (sb / "package.json").write_text('{"type": "module"}')
    res = subprocess.run([NODE, str(sb / "harness.js")], capture_output=True, text=True, timeout=60)
    assert res.returncode == 0, res.stderr
    return json.loads(res.stdout)


# -- source-text contracts ----------------------------------------------------

def test_key_strings_match_mocap_status():
    src = (JS / "plumb-line-model.js").read_text(encoding="utf-8")
    keys = dict(re.findall(r"export const (KEY_\w+) = '([^']+)';", src))
    assert keys == {
        "KEY_STATE": ms.KEY_PLUMB_LINE_STATE,
        "KEY_GX": ms.KEY_PLUMB_LINE_GX, "KEY_GY": ms.KEY_PLUMB_LINE_GY,
        "KEY_MEASURED_GX": ms.KEY_PLUMB_LINE_MEASURED_GX, "KEY_MEASURED_GY": ms.KEY_PLUMB_LINE_MEASURED_GY,
        "KEY_LENGTH_MM": ms.KEY_PLUMB_LINE_LENGTH_MM, "KEY_SWING_MM": ms.KEY_PLUMB_LINE_SWING_MM,
        "KEY_REASON": ms.KEY_PLUMB_LINE_REASON,
        "KEY_SUSPENSION_MM": ms.KEY_PLUMB_LINE_SUSPENSION_MM, "KEY_TIP_MM": ms.KEY_PLUMB_LINE_TIP_MM,
    }


def test_gravity_constant_matches_the_tracker(out):
    assert out["constants"]["GRAVITY_MMPS2"] == GRAVITY_MMPS2


def test_every_monitor_state_has_a_style(out):
    from jugglebot import plumb_line_monitor as mon
    states = {getattr(mon, n) for n in dir(mon) if n.startswith("S_")}
    assert states == {"DISABLED", "NOT_SEEN", "REFUSED", "PENDING", "ADOPTED", "DRIFTED"}
    fallback = out["styles"]["WHAT"]["colour"]
    for s in states:
        assert out["styles"][s]["text"] != s, s          # a real description, not the fallback
    assert out["styles"]["WHAT"]["text"] == "WHAT" and out["styles"][""]["text"] == "no status"
    assert out["styles"]["ADOPTED"]["colour"] != fallback


def test_main_wires_the_layer_and_the_view_menu_gets_a_toggle():
    main = (JS / "main.js").read_text(encoding="utf-8")
    assert "import { initPlumbLine, plumbLineOnMocapStatus, plumbLineReset } from './plumb-line.js';" in main
    # Registered before the Scene menu is built (the menu lists sceneGroups).
    assert main.index("initPlumbLine();") < main.index("initSceneMenu();")
    handler = main[main.index("function onMocapStatusMsg"):]
    assert "plumbLineOnMocapStatus(m);" in handler[:handler.index("\n}")]
    blank = main[main.index("export function blankDisconnectedState"):]
    assert "plumbLineReset();" in blank[:blank.index("\n}")]
    layer = (JS / "plumb-line.js").read_text(encoding="utf-8")
    assert "sceneGroups['Plumb Line'] = group;" in layer
    # The View toggle is the outer group; has-data visibility is the inner one, so the
    # first status never overrides an unticked box and the box defaults to ticked.
    assert "content.visible = true;" in layer and "group.visible" not in layer


# -- the model under node -----------------------------------------------------

def test_no_plumb_values_draws_nothing(out):
    assert out["noPlumbKeys"] is None and out["nullMsg"] is None and out["sceneOfNull"] is None


def test_parse_reads_numbers_and_positions(out):
    p = out["parsedPending"]
    assert p["state"] == "PENDING"
    assert p["inForce"] == {"gx": 43, "gy": 83}
    assert p["measured"] == {"gx": 14.2, "gy": 19.8}
    assert p["suspension"] == [-729.9, 214.0, 2288.5] and p["tip"] == [-727.6, 217.2, 700.3]
    n = out["parsedNotSeen"]
    assert n["measured"] is None and n["suspension"] is None and n["tip"] is None
    g = out["garbagePosition"]
    assert g["suspension"] is None and g["tip"] is None


def test_tilt_and_exaggerated_direction(out):
    t = out["tiltConfig"]
    assert t["x"] == pytest.approx(1000 * 43 / GRAVITY_MMPS2) and t["y"] == pytest.approx(1000 * 83 / GRAVITY_MMPS2)
    assert t["total"] == pytest.approx(math.hypot(t["x"], t["y"]))
    assert out["dirZero"] == [0, 0, -1]
    gain = out["constants"]["LEAN_GAIN"]
    d1, d = out["dirConfigGain1"], out["dirConfig"]
    for v in (d1, d):
        assert math.sqrt(sum(c * c for c in v)) == pytest.approx(1.0)
        assert v[2] < 0 and v[0] > 0 and v[1] > 0          # down, leaning +x +y as the vector does
    # Gain multiplies the slope, not the angle; the true direction is the Fit's own.
    assert d1[0] / -d1[2] == pytest.approx(43 / GRAVITY_MMPS2)
    assert d[0] / -d[2] == pytest.approx(gain * 43 / GRAVITY_MMPS2)
    assert d[1] / -d[2] == pytest.approx(gain * 83 / GRAVITY_MMPS2)


def test_not_seen_stands_at_the_default_with_one_arrow(out):
    s, c = out["notSeen"], out["constants"]
    assert s["seen"] is False and s["string"] is None
    assert s["anchor"] == c["DEFAULT_ANCHOR_MM"] and s["lengthMm"] == c["DEFAULT_LENGTH_MM"]
    assert s["inForce"]["dir"] == out["dirConfig"] and s["measured"] is None
    assert s["lines"][0] == "Plumb line: line not seen"
    assert not any(line.startswith("line ") for line in s["lines"])


def test_pending_shows_the_real_string_and_both_arrows(out):
    s, c = out["pending"], out["constants"]
    assert s["seen"] is True
    assert s["string"] == {"from": [-729.9, 214.0, 2288.5], "to": [-727.6, 217.2, 700.3]}
    assert s["anchor"] == [-729.9, 214.0, 2288.5] and s["lengthMm"] == 1588.2
    assert s["measured"]["colour"] == c["MEASURED_COLOUR"] != s["inForce"]["colour"]
    assert s["measured"]["dir"] != s["inForce"]["dir"]
    assert s["lines"][1].startswith("in force  x +4.4  y +8.5 mrad")
    assert s["lines"][2].startswith("measured  x +1.4  y +2.0 mrad")
    assert "line 1.59 m, swing 0.6 mm" in s["lines"] or "line 1.59 m, swing 0.5 mm" in s["lines"]
    # The floor ring is RING_MRAD of lean at the arrows' exaggeration, seen from the suspension height.
    assert s["ringRadiusMm"] == pytest.approx(2288.5 * c["LEAN_GAIN"] * c["RING_MRAD"] / 1000)


def test_adopted_draws_one_arrow_when_measured_equals_in_force(out):
    s = out["adopted"]
    assert s["measured"] is None and s["inForce"] is not None
    assert s["lines"][0] == "Plumb line: adopted this launch"
    assert not any(line.startswith("measured") for line in s["lines"])
