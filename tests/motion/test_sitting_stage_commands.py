"""Every NOT-YET-FLOWN stroke_cut command a Sitting would type passes the stage's own validation.

Why (2026-12-05 Sitting, BUG-41): the sheet's stroke_cut commands (--stroke-peak-vel 21 / 30 / 42)
were refused by ``plan_stroke_cut`` at the bench, after a 35 s time-sync wait, because nobody had run
them through the planner. The planner is pure, so this test does it offline for:
  * every open hardware Item's ``## Sitting`` section (parsed by mapkit.sitting), and
  * every ``map/sheets/*.yaml`` whose ``.results.yaml`` is absent (flown sheets are history:
    never rewritten, never tested).
``$T`` / ``<bench top stop>`` become 10.45 rev (the owner's measured bench stop) and the Hand start 0.45.
The args -> plan path is ``hand_stroke_cut.plan_from_args``, the same function ``main()`` uses.
"""
from __future__ import annotations

import argparse
import glob
import os
import re
import shlex
import sys

import pytest
import yaml

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for _p in (_REPO, os.path.join(_REPO, "tests", "hardware"),
           os.path.join(_REPO, "tools", "probes")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import hand_stroke_cut as SC  # noqa: E402
from mapkit import sitting as sitting_mod  # noqa: E402

TOP_STOP = 10.45
START = 0.45
_MARK = "hand_stream_bench.py --stage stroke_cut"
_CODE_SPAN = re.compile(r"`([^`]+)`")


def _parse(cmd):
    """shlex-parse one stroke_cut command into the namespace plan_from_args reads."""
    cmd = cmd.replace("$T", repr(TOP_STOP)).replace("<bench top stop>", repr(TOP_STOP))
    # $P is the baseline the operator types from the last status read (a sheet's
    # --validate-only --assume-start $P line); the scan plans from START either way.
    cmd = cmd.replace("$P", repr(START))
    assert "$" not in cmd and "<" not in cmd, "unsubstituted placeholder in: " + cmd
    toks = shlex.split(cmd)
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--stage")
    ap.add_argument("--close-loop", action="store_true")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--top-stop", type=float, default=SC.HAND_CLIP_REV)
    ap.add_argument("--stroke-accel", type=float, default=SC.STROKE_ACCEL_DEFAULT)
    ap.add_argument("--stroke-top", type=float, default=8.5)
    ap.add_argument("--stroke-peak-vel", type=float, default=None)
    ap.add_argument("--cut-at-vel", type=float, default=None)
    ap.add_argument("--cut-mode", default="upstroke")
    ap.add_argument("--validate-only", action="store_true")
    ap.add_argument("--assume-start", type=float, default=None)
    ns, rest = ap.parse_known_args(toks[toks.index("tests/hardware/hand_stream_bench.py") + 1:]
                                   if "tests/hardware/hand_stream_bench.py" in toks else toks)
    assert not rest, "flag the test does not know: %r in %s" % (rest, cmd)
    return ns


def _item_commands():
    out = []
    for row in sitting_mod.collect(_REPO)["rows"]:
        for line in row.spec.do:
            for span in _CODE_SPAN.findall(line):
                if _MARK in span:
                    out.append(("%s do" % row.item_id, span))
    return out


def _sheet_commands():
    out = []
    for path in sorted(glob.glob(os.path.join(_REPO, "map", "sheets", "*.yaml"))):
        if path.endswith(".results.yaml"):
            continue
        if os.path.exists(path[:-len(".yaml")] + ".results.yaml"):
            continue                              # flown: history
        data = yaml.safe_load(open(path))
        for st in data.get("steps") or []:
            for act in st.get("actions") or []:
                cmd = (act or {}).get("command") or ""
                if _MARK in cmd:
                    out.append((os.path.basename(path), cmd))
    return out


def _all():
    return _item_commands() + _sheet_commands()


def test_scan_reads_the_surfaces():
    # the scan itself must run; an empty list is legal (nothing pending), a crash is not
    assert isinstance(_all(), list)


@pytest.mark.parametrize("where,cmd", _all(), ids=lambda v: str(v)[:60])
def test_unflown_stroke_cut_command_is_not_refused(where, cmd):
    ns = _parse(cmd)
    try:
        plan = SC.plan_from_args(ns, START)
    except SC.StrokeCutRefusal as e:
        pytest.fail("%s: refused from start %.2f / top stop %.2f:\n  %s\n  %s"
                    % (where, START, TOP_STOP, "\n  ".join(e.reasons), cmd))
    assert plan.mode == "upstroke" or ns.cut_mode != "upstroke"


def test_the_old_sheet_commands_are_what_the_test_would_catch():
    """The 2026-12-04 commands (peak 21 at the default cut 55) are refused, naming the minimum."""
    ns = _parse("python tests/hardware/hand_stream_bench.py --stage stroke_cut --close-loop "
                "--top-stop $T --stroke-accel 500 --stroke-peak-vel 21 --repeat 5")
    with pytest.raises(SC.StrokeCutRefusal) as ei:
        SC.plan_from_args(ns, START)
    assert any(">= 60" in r for r in ei.value.reasons), ei.value.reasons


@pytest.mark.parametrize("accel,top", [(500, 8.5), (1000, 8.0), (2000, 8.0)])
def test_bug41_corrected_commands_plan(accel, top):
    ns = _parse("python tests/hardware/hand_stream_bench.py --stage stroke_cut --close-loop "
                "--top-stop $T --stroke-accel %d --stroke-peak-vel 57 --cut-at-vel 52 "
                "--stroke-top %s --repeat 5" % (accel, top))
    for start in (START, 0.4526):
        assert SC.plan_from_args(ns, start).expected_path == "C1"
