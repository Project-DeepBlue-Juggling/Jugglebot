"""I-FW-24 lint: every Leg Set_Input_Pos is encoded inside ``leg_position_tx``.

FW 57 (design-fw57.md section 3.1, owner decisions 2026-12-07) routes every Leg
position frame through one choke, ``leg_position_tx()`` in ``leg_interp.cpp``,
which bounds each frame against the last one sent to that Leg. A choke is only a
contract if nothing can go around it, and the way around it is to call the raw
encoder. This lint forbids, in every can-bridge firmware source except
``odrive_protocol.h`` (where the encoders are defined):

  * ``encode_leg_setpoint(`` and ``encode_set_input_pos(``;
  * a hand-built ``arb_id(..., ODriveCmd::set_input_pos)`` frame.

The one sanctioned use is inside the body of ``leg_position_tx`` in
``leg_interp.cpp``. A Hand frame uses ``encode_hand_setpoint`` (the same bytes,
a different name), so the rule can stay lexical.

MIGRATION (design section 8). U1 lands the choke and moves the stream frame and
the hold flush onto it; ``_ALLOWLIST`` below is the exact multiset of the Leg
sites still sending directly (the TRAP_TRAJ ladders, their seeds, the freeze and
the deferred Stow). They stay direct on purpose: the choke alone would clamp a
TRAP_TRAJ ladder's single far target to one tick of travel and the ladder would
never arrive. U2 (the lane, deferred Stow), U3 (ACTIVATE, the freeze) and U4
(DEACTIVATE) migrate their sites and DELETE the entries; the comparison is exact,
so a migrated site left in the list fails as loudly as a new direct site. U4
empties the list and adds ``test_allowlist_is_empty``.

Matching is on comment-stripped source lines, whitespace-collapsed, so a site is
identified by its code text rather than a line number that drifts.
"""

from __future__ import annotations

import re
from collections import Counter
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
FW_DIR = REPO_ROOT / "ros_ws" / "src" / "jugglebot" / "Teensy_code_canbridge"

_EXEMPT = {"odrive_protocol.h"}
_CHOKE_FILE = "leg_interp.cpp"
_CHOKE_FUNC = "leg_position_tx"

_FORBIDDEN = re.compile(
    r"\bencode_leg_setpoint\s*\("
    r"|\bencode_set_input_pos\s*\("
    r"|\barb_id\s*\([^;]*\bODriveCmd::set_input_pos\b"
)

# The Leg sites still sending directly after FW 57 U1 (file, collapsed code line),
# exact multiset. Each later unit deletes the entries it migrates.
_ALLOWLIST: list[tuple[str, str]] = [
    # U3: ACTIVATE's one far TRAP_TRAJ target (Legs and the Hand share this line
    # until U3 splits it: Legs to the lane, the Hand to encode_hand_setpoint).
    ("leg_activate.cpp", "ODrive::encode_leg_setpoint(i, activate_target_rev(i), 0.0f, 0.0f));"),
    # U3: the RETURN target.
    ("leg_activate.cpp", "if (can_jugglebot_send(ODrive::encode_leg_setpoint(i, STOW_OFF_POSE_REV, 0.0f, 0.0f)))"),
    # U3: the SETUP seed (Set_Input_Pos at the encoder).
    ("leg_activate.cpp", "ODrive::encode_set_input_pos(i, ODrive::leg_sign(i, cur), 0, 0)) && ok;"),
    # U4: DEACTIVATE's SETUP seed.
    ("leg_deactivate.cpp", "ODrive::encode_set_input_pos(i, ODrive::leg_sign(i, cur), 0, 0)) && ok;"),
    # U4: DEACTIVATE's one far target.
    ("leg_deactivate.cpp", "ODrive::encode_leg_setpoint(i, STOW_OFF_POSE_REV, 0.0f, 0.0f));"),
    # U3: leg_freeze_tx, the stopping-point target.
    ("leg_stow_gate.cpp", "ODrive::encode_set_input_pos(leg, ODrive::leg_sign(leg, target), 0, 0), TxCls::SAFETY));"),
    # U2: the deferred Stow's 500 Hz descent.
    ("leg_interp.cpp", "if (s_output_enabled && leg_present(i)) can_jugglebot_tx(ODrive::encode_leg_setpoint(i, p, v, 0.0f), TxCls::LEGS);"),
]


def _strip_comments(src: str) -> str:
    """Remove /* */ blocks (keeping their newlines, so line numbers hold) and // tails."""
    src = re.sub(r"/\*.*?\*/", lambda m: "\n" * m.group(0).count("\n"), src, flags=re.S)
    return "\n".join(line.split("//", 1)[0] for line in src.split("\n"))


def _function_body_span(src: str, name: str) -> tuple[int, int] | None:
    """Line span [first, last] (0-based) of the DEFINITION of `name` in comment-free src.

    The definition is the `name(` occurrence at the start of a declarator whose
    parameter list is followed by `{` (a declaration ends in `;`). The body is
    brace-matched from that `{`.
    """
    for m in re.finditer(r"\b" + re.escape(name) + r"\s*\(", src):
        depth, j = 0, m.end() - 1
        while j < len(src):            # the parameter list
            if src[j] == "(":
                depth += 1
            elif src[j] == ")":
                depth -= 1
                if depth == 0:
                    break
            j += 1
        k = j + 1
        while k < len(src) and src[k] in " \t\r\n":
            k += 1
        if k >= len(src) or src[k] != "{":
            continue                   # a call or a declaration, not the definition
        depth, e = 0, k
        while e < len(src):
            if src[e] == "{":
                depth += 1
            elif src[e] == "}":
                depth -= 1
                if depth == 0:
                    break
            e += 1
        return src.count("\n", 0, m.start()), src.count("\n", 0, e)
    return None


def scan_source(name: str, src: str) -> list[tuple[str, str]]:
    """Every (file, collapsed code line) holding a forbidden token, in order, minus
    the lines inside the choke's own body in leg_interp.cpp."""
    code = _strip_comments(src)
    span = _function_body_span(code, _CHOKE_FUNC) if name == _CHOKE_FILE else None
    hits = []
    for n, line in enumerate(code.split("\n")):
        if not _FORBIDDEN.search(line):
            continue
        if span and span[0] <= n <= span[1]:
            continue
        hits.append((name, " ".join(line.split())))
    return hits


def _firmware_sources() -> list[Path]:
    return sorted(p for p in FW_DIR.iterdir()
                  if p.is_file() and p.suffix in (".cpp", ".h", ".ino"))


def direct_sites() -> list[tuple[str, str]]:
    sites = []
    for p in _firmware_sources():
        if p.name in _EXEMPT:
            continue
        sites += scan_source(p.name, p.read_text(encoding="utf-8", errors="replace"))
    return sites


def test_leg_position_encoders_only_in_the_choke():
    found = Counter(direct_sites())
    allowed = Counter(_ALLOWLIST)
    new = found - allowed
    migrated = allowed - found
    assert not new, (
        "A Leg Set_Input_Pos is encoded outside leg_position_tx (I-FW-24). Route it "
        "through leg_position_tx (a Leg) or encode_hand_setpoint (the Hand):\n"
        f"{sorted(new.elements())}")
    assert not migrated, (
        "These allowlisted direct Leg sites no longer exist: delete their _ALLOWLIST "
        f"entries in this file:\n{sorted(migrated.elements())}")


def test_the_choke_encodes_exactly_once():
    """The choke exists in leg_interp.cpp and its body holds the one encoder call."""
    code = _strip_comments((FW_DIR / _CHOKE_FILE).read_text(encoding="utf-8"))
    span = _function_body_span(code, _CHOKE_FUNC)
    assert span, "leg_position_tx() is no longer defined in leg_interp.cpp"
    body = code.split("\n")[span[0]:span[1] + 1]
    calls = [ln for ln in body if _FORBIDDEN.search(ln)]
    assert len(calls) == 1 and "encode_leg_setpoint" in calls[0], calls


def test_stream_and_hold_flush_go_through_the_choke():
    """U1's two migrated sites: the streamed Leg frame and the BUG-19 hold flush."""
    code = _strip_comments((FW_DIR / _CHOKE_FILE).read_text(encoding="utf-8"))
    calls = re.findall(r"\bleg_position_tx\s*\(([^;]*)\)\s*;", code)
    whos = [c for c in calls if "LegTxWho::STREAM" in c]
    assert any("cmd_pos[i]" in c for c in whos), "the stream frame left the choke"
    assert any("s_leg_tx_pos[i]" in c for c in whos), "the hold flush left the choke"
    assert not [s for s in _ALLOWLIST if s[0] == _CHOKE_FILE and "cmd_pos" in s[1]]


def test_hand_frames_use_the_hand_encoder():
    """No source builds a Hand frame through the Leg encoder by name."""
    for p in _firmware_sources():
        if p.name in _EXEMPT:
            continue
        code = _strip_comments(p.read_text(encoding="utf-8", errors="replace"))
        assert not re.search(r"\bencode_leg_setpoint\s*\(\s*HAND_AXIS", code), p.name


def test_scan_covers_the_firmware_tree():
    names = {p.name for p in _firmware_sources()}
    assert _EXEMPT <= names, _EXEMPT - names
    assert {f for f, _ in _ALLOWLIST} <= names
    assert _CHOKE_FILE in names


def test_lint_self_test_catches_a_direct_site():
    """The scanner is not vacuous: each forbidden spelling in a synthetic source is
    found, a commented one is not, and the choke's own body is skipped."""
    src = (
        "void f() { can_jugglebot_tx(ODrive::encode_leg_setpoint(i, p, v, t), TxCls::LEGS); }\n"
        "void g() { ODrive::encode_set_input_pos (i, x, 0, 0); }\n"
        "void h() { f.id = arb_id(i, ODriveCmd::set_input_pos); }\n"
        "// ODrive::encode_leg_setpoint(i, 0.0f, 0, 0);\n"
        "/* encode_set_input_pos(i, 0, 0, 0); */\n"
    )
    assert len(scan_source("x.cpp", src)) == 3
    choke = (
        "LegTxOutcome leg_position_tx(uint8_t i, float p);\n"
        "LegTxOutcome leg_position_tx(uint8_t i, float p) {\n"
        "  if (p) { x(); }\n"
        "  o.r = can_jugglebot_tx(ODrive::encode_leg_setpoint(i, p, 0, 0), TxCls::LEGS);\n"
        "}\n"
        "void z() { ODrive::encode_leg_setpoint(i, 1.0f, 0, 0); }\n"
    )
    assert scan_source("leg_interp.cpp", choke) == [
        ("leg_interp.cpp", "void z() { ODrive::encode_leg_setpoint(i, 1.0f, 0, 0); }")]
    assert scan_source("other.cpp", choke) != scan_source("leg_interp.cpp", choke)
