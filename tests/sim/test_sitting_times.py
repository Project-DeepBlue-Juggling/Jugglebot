"""tools/sitting_times.py: measured Sitting times, the ledger, and the estimates read back from it.

Everything runs against synthetic sheet, results, Item and launch-log fixtures in tmp_path
(``--root`` and ``--logdir`` are arguments), so neither the real ledger nor ~/.ros/log is touched.
Fixture timeline (local time, 2030-01-05): launch log 10:00:30 to 10:09:00; step 3 flies two
Attempts (10:02:10-10:02:40, 10:03:00-10:03:30; saved 10:04), step 4 is skipped, step 5 is a
rehearsal with no Attempts (saved 10:06), step 6 flies one oval Attempt (10:07:10-10:07:40; saved 10:08).

The ``_boundary`` fixture is the real 2026-11-30 case that made the schema-1 tool refuse the whole
sheet: step 19 saved 19:59 and its last Attempt ended 19:59:52, step 20's `ros2 param set` came
at 19:59:12, and an off-sheet Columns Attempt flew at 20:04:14 after step 21's `param set`.
"""
from __future__ import annotations

import csv
import os
import sys
import time

import pytest
import yaml

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO, "tools"))
import sitting_times as st  # noqa: E402


def _t(hms: str, day: str = "2030-01-05") -> float:
    return time.mktime(time.strptime(day + " " + hms, "%Y-%m-%d %H:%M:%S"))


def _line(t, text, node="skill_node"):
    return "%.3f [%s-10] [INFO] [%.9f] [%s]: %s\n" % (t, node, t, node, text)


def _log(path, attempts, first="10:00:30", last="10:09:00", day="2030-01-05", extra=()):
    """attempts: (pattern, start, end, how) with how in ended|done|human|open; extra: (hms, text, node)."""
    ev = [(_t(first, day), _line(_t(first, day), "up"))]
    for pat, a, b, how in attempts:
        if how == "human":
            ev.append((_t(a, day), _line(_t(a, day), "jugglebot/juggle ACCEPTED: %s started: waiting at (-50, 0) mm" % pat)))
            ev.append((_t(b, day), _line(_t(b, day), "%s done: 0/0 caught" % pat)))
            continue
        ev.append((_t(a, day), _line(_t(a, day), "%s (reload) started: Ball Butler holds a ball" % pat)))
        if how == "open":
            continue
        ev.append((_t(b, day), _line(_t(b, day), "%s ENDED (MISSED_CATCH) at the CATCH" % pat if how == "ended"
                                     else "%s done (one ball held): 20/20 caught" % pat)))
    for hms, text, node in extra:
        ev.append((_t(hms, day), _line(_t(hms, day), text, node)))
    ev.append((_t(last, day), _line(_t(last, day), "bye")))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(x for _, x in sorted(ev, key=lambda e: e[0])))


def _item(root, num, minutes, do):
    d = root / "map"
    d.mkdir(exist_ok=True)
    (d / ("bug-x%d.md" % num)).write_text(
        "---\nid: BUG-%d\nkind: bug\n---\n\n# x\n\n## Sitting\n\n- setup: level\n- do:\n%s- pass: p\n- record: r\n- minutes: %d\n\n"
        "## Progress\n" % (num, "".join("  - %s\n" % x for x in do), minutes))


def _sheet(root, name, steps, res, date=None):
    sheets = root / "map" / "sheets"
    sheets.mkdir(parents=True, exist_ok=True)
    (sheets / (name + ".yaml")).write_text(yaml.safe_dump({"schema": 1, "date": date or name[:10], "rig": "robot", "steps": steps}))
    (sheets / (name + ".results.yaml")).write_text(yaml.safe_dump(res))


def _world(tmp_path, closed=True):
    root = tmp_path / "repo"
    steps = [
        {"n": 1, "kind": "setup", "title": "a", "serves": []},
        {"n": 2, "kind": "setup", "title": "launch", "new_launch": True, "serves": []},
        {"n": 3, "kind": "run", "title": "r", "serves": [{"item": "BUG-1", "do": [0]}]},
        {"n": 4, "kind": "run", "title": "skipped", "serves": [{"item": "BUG-2", "do": [0]}]},
        {"n": 5, "kind": "run", "title": "rehearsal", "serves": [{"item": "BUG-3", "do": [0]}]},
        {"n": 6, "kind": "run", "title": "oval", "serves": [{"item": "BUG-4", "do": [0]}]},
    ]
    res = {"schema": 2,
           "steps": {1: {"saved_at": "2030-01-05 10:00", "status": "done"},
                     2: {"saved_at": "2030-01-05 10:01", "status": "done"},
                     4: {"saved_at": "2030-01-05 10:04", "status": "skipped"},
                     5: {"saved_at": "2030-01-05 10:06", "status": "done"}},
           "verdicts": {3: {"BUG-1": {"saved_at": "2030-01-05 10:04", "notes": ""}},
                        6: {"BUG-4": {"saved_at": "2030-01-05 10:08", "notes": ""}}}}
    if closed:
        res["closed"] = {"at": "2030-01-05 11:00", "items": ["BUG-1"]}
    _sheet(root, "s1", steps, res, date="2030-01-05")
    _item(root, 1, 20, ["Fly 2 Columns Attempts (Apex 0.95)."])
    _item(root, 2, 10, ["Fly 3 Columns Attempts."])
    _item(root, 3, 5, ["Rehearse the plan."])
    _item(root, 4, 15, ["Fly 1 oval_1ball_fed Attempts."])
    logs = tmp_path / "logs"
    log = logs / "2030-01-05-10-00-30-x" / "launch.log"
    _log(log, [("columns", "10:02:10", "10:02:40", "ended"), ("columns", "10:03:00", "10:03:30", "done"),
               ("oval_1ball_fed", "10:07:10", "10:07:40", "done")])
    return root, logs, log


def _run(root, logs, *args):
    return st.main(list(args) + ["--root", str(root), "--logdir", str(logs)])


def _rows(root, kind=None):
    with open(root / "docs" / "sitting-times.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    return [r for r in rows if kind is None or r["kind"] == kind]


def _steps(root):
    return {(r["step"], r["item"]): r for r in _rows(root, "step")}


# ----------------------------------------------------------------------------- the basic record
def test_attempts_land_on_the_right_steps_and_skipped_step_is_absent(tmp_path):
    root, logs, _ = _world(tmp_path)
    assert _run(root, logs, "record", "s1") == 0          # no --log: found by time overlap
    rows = _rows(root, "step")
    assert "4" not in {r["step"] for r in rows} and "BUG-2" not in {r["item"] for r in rows}
    a = _steps(root)[("3", "BUG-1")]
    assert (a["attempts"], a["pattern"], a["source"], a["estimated_minutes"], a["confidence"]) == \
        ("2", "columns", "log", "20", "high")
    assert float(a["measured_minutes"]) == pytest.approx(80 / 60, abs=0.01)   # 10:02:10 -> 10:03:30
    assert float(a["minutes_per_attempt"]) == pytest.approx(40 / 60, abs=0.01)
    o = _steps(root)[("6", "BUG-4")]
    assert (o["attempts"], o["pattern"]) == ("1", "oval_1ball_fed")


def test_step_without_attempts_is_measured_from_saved_at(tmp_path):
    root, logs, _ = _world(tmp_path)
    _run(root, logs, "record", "s1")
    r = _steps(root)[("5", "BUG-3")]
    assert (r["source"], r["attempts"], r["minutes_per_attempt"]) == ("saved_at", "0", "")
    assert float(r["measured_minutes"]) == pytest.approx(2.0)   # 10:06 minus step 3's 10:04 (step 4 was skipped)


def test_sheet_launch_and_pattern_rows(tmp_path):
    root, logs, _ = _world(tmp_path)
    _run(root, logs, "record", "s1")
    (s,) = _rows(root, "sheet")
    assert (s["attempts"], s["launches"], s["planned_launches"], s["estimated_minutes"]) == ("3", "1", "1", "50")
    assert float(s["measured_minutes"]) == pytest.approx((_t("10:09:00") - _t("10:00:00")) / 60, abs=0.01)
    assert float(s["flying_minutes"]) == pytest.approx(1.5, abs=0.01)
    (L,) = _rows(root, "launch")
    assert L["attempts"] == "3" and L["launch"] == "2030-01-05-10-00-30"
    assert float(L["overhead_minutes"]) == pytest.approx((100 + 80) / 60, abs=0.01)
    assert float(L["measured_minutes"]) == pytest.approx(8.5, abs=0.01)
    p = {r["pattern"]: r for r in _rows(root, "pattern")}
    assert p["columns"]["attempts"] == "2"
    # cycle: 10:02:10 -> next start 10:03:00 (50 s) + the last one's own 30 s
    assert float(p["columns"]["measured_minutes"]) == pytest.approx(80 / 60, abs=0.01)


def test_rerecord_replaces_never_duplicates(tmp_path):
    root, logs, log = _world(tmp_path)
    _run(root, logs, "record", "s1", "--log", str(log))
    n = len(_rows(root))
    rows = st.read_ledger(str(root)) + [dict(dict.fromkeys(st.FIELDS, ""), sheet="other", kind="step", item="BUG-9")]
    st.write_ledger(str(root), rows)
    _run(root, logs, "record", "s1", "--log", str(log))
    rows = _rows(root)
    assert sum(r["sheet"] == "s1" for r in rows) == n
    assert [r["sheet"] for r in rows].count("other") == 1


# ----------------------------------------------------------------------------- refusals that remain
def test_open_sheet_is_refused(tmp_path, capsys):
    root, logs, log = _world(tmp_path, closed=False)
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 2
    assert not (root / "docs" / "sitting-times.csv").exists()
    assert "close it" in capsys.readouterr().err


def test_missing_sheet_is_refused_with_what_to_do(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    assert _run(root, logs, "record", "nope") == 2
    err = capsys.readouterr().err
    assert "missing" in err and "map/sheets" in err and "nothing written" in err


def test_no_launch_log_is_refused_with_what_to_do(tmp_path, capsys):
    root, _, _ = _world(tmp_path)
    assert _run(root, tmp_path / "empty", "record", "s1") == 2
    err = capsys.readouterr().err
    assert "--log" in err and "nothing written" in err
    assert not (root / "docs" / "sitting-times.csv").exists()


# ----------------------------------------------------------------------------- step-level ambiguity never refuses
def test_attempt_no_step_can_take_is_off_sheet_and_the_sheet_is_still_recorded(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:02:10", "10:02:40", "ended"), ("columns", "10:30:00", "10:30:30", "done")], last="10:31:00")
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    assert "off-sheet" in capsys.readouterr().out
    (s,) = _rows(root, "sheet")
    assert s["attempts"] == "2" and s["confidence"] == "medium"
    assert _steps(root)[("3", "BUG-1")]["attempts"] == "1"
    assert {r["pattern"]: r["attempts"] for r in _rows(root, "pattern")} == {"columns": "2"}


def test_borderline_attempt_is_recorded_without_a_flag(tmp_path):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:03:40", "10:04:50", "done")])    # ends 10 s inside step 3's bound (10:05:00)
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    assert _steps(root)[("3", "BUG-1")]["attempts"] == "1"
    assert _run(root, logs, "record", "s1", "--log", str(log), "--accept-borderline") == 0   # old flag still parses


def test_unterminated_attempt_is_counted_not_refused(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:02:10", "10:02:40", "open"), ("columns", "10:03:00", "10:03:30", "done")])
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    assert "has no end line" in capsys.readouterr().out
    assert _steps(root)[("3", "BUG-1")]["attempts"] == "2"


def test_run_step_without_saved_at_is_placed_by_its_neighbours(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    res = yaml.safe_load((root / "map" / "sheets" / "s1.results.yaml").read_text())
    res["verdicts"][3] = {"BUG-1": {"notes": "no stamp"}}
    (root / "map" / "sheets" / "s1.results.yaml").write_text(yaml.safe_dump(res))
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    out = capsys.readouterr().out
    assert "step 3 has no saved_at" in out
    assert _steps(root)[("3", "BUG-1")]["attempts"] == "2"


def test_launch_with_no_attempts_gets_a_launch_row(tmp_path):
    root, logs, log = _world(tmp_path)
    idle = logs / "2030-01-05-10-00-00-y" / "launch.log"
    _log(idle, [], first="10:00:00", last="10:00:20")
    assert _run(root, logs, "record", "s1") == 0
    L = {r["launch"]: r for r in _rows(root, "launch")}
    assert L["2030-01-05-10-00-00"]["attempts"] == "0"
    assert float(L["2030-01-05-10-00-00"]["overhead_minutes"]) == pytest.approx(20 / 60, abs=0.01)
    assert _rows(root, "sheet")[0]["launches"] == "2"


def test_step_flown_more_times_than_asked_keeps_every_attempt(tmp_path):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:02:%02d" % s, "10:02:%02d" % (s + 5), "done") for s in range(0, 50, 10)])
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    assert _steps(root)[("3", "BUG-1")]["attempts"] == "5"       # the Item asked for 2


def test_late_saved_at_edit_does_not_stretch_the_sitting(tmp_path):
    root, logs, log = _world(tmp_path)
    res = yaml.safe_load((root / "map" / "sheets" / "s1.results.yaml").read_text())
    res["steps"][1]["saved_at"] = "2030-01-06 09:00"             # comment edited the next morning
    (root / "map" / "sheets" / "s1.results.yaml").write_text(yaml.safe_dump(res))
    assert _run(root, logs, "record", "s1") == 0
    assert float(_rows(root, "sheet")[0]["measured_minutes"]) < 10


# ----------------------------------------------------------------------------- the real 2026-11-30 boundary
def _boundary(tmp_path):
    root = tmp_path / "repo"
    D = "2026-11-30"
    steps = [
        {"n": 18, "kind": "setup", "title": "Bring up Ball Butler", "serves": []},
        {"n": 19, "kind": "run", "title": "Eight Columns Attempts at the default 15 mm Catch authority",
         "actions": [{"where": "GUI", "text": "Juggle panel: Columns, Sep. 125, Apex 0.95."}],
         "serves": [{"item": "BUG-78", "do": [0]}]},
        {"n": 20, "kind": "run", "title": "Gravity vector off: at least 40 Columns Throws",
         "actions": [{"where": "Terminal 2", "command": 'ros2 param set /ball_tracker_node gravity_world_xy_mmps2 "[0.0, 0.0]"'},
                     {"where": "GUI", "text": "Juggle panel: Columns. Fly Attempts until 40 Throws."}],
         "serves": [{"item": "FEAT-27", "do": [0]}]},
        {"n": 21, "kind": "restore", "title": "Put the gravity vector back",
         "actions": [{"where": "Terminal 2", "command": 'ros2 param set /ball_tracker_node gravity_world_xy_mmps2 "[x, y]"'}],
         "serves": [{"item": "FEAT-27", "do": [1]}]},
        {"n": 22, "kind": "run", "title": "Turned Columns at 90 degrees: three Attempts",
         "actions": [{"where": "GUI", "text": "Juggle panel: 'Columns - turned', Angle 90."}],
         "serves": [{"item": "BUG-75", "do": [0]}]},
        {"n": 23, "kind": "run", "title": "Turned Columns at 45 degrees: two Attempts",
         "actions": [{"where": "GUI", "text": "Juggle panel: 'Columns - turned', Angle 45."}],
         "serves": [{"item": "BUG-75", "do": [1]}]},
        {"n": 29, "kind": "run", "title": "Human Throws: the robot Catches your lobs (15 planned)",
         "actions": [{"where": "Terminal 2", "command": "ros2 param set /ball_tracker_node detect_human_throws true"},
                     {"where": "Terminal 2", "command": 'ros2 action send_goal /jugglebot/juggle x "{pattern: human_catch, num_cycles: 15}"'}],
         "serves": [{"item": "IDEA-16", "do": [0]}]},
    ]
    steps[0]["new_launch"] = True
    res = {"schema": 2, "closed": {"at": D + " 22:03", "items": []},
           "steps": {18: {"saved_at": D + " 19:51", "status": "done"},
                     19: {"saved_at": D + " 19:59", "status": "done"},
                     21: {"saved_at": D + " 20:03", "status": "done"},
                     22: {"saved_at": D + " 20:08", "status": "done"}},
           "verdicts": {20: {"FEAT-27": {"saved_at": D + " 20:02"}},
                        23: {"BUG-75": {"saved_at": D + " 20:11"}},
                        29: {"IDEA-16": {"saved_at": D + " 20:26"}}}}
    _sheet(root, D + "-robot", steps, res)
    for num, idn in ((1, "BUG-78"), (2, "FEAT-27"), (3, "BUG-75"), (4, "IDEA-16")):
        (root / "map").mkdir(exist_ok=True)
        (root / "map" / ("x%d.md" % num)).write_text(
            "---\nid: %s\nkind: bug\n---\n\n## Sitting\n\n- do:\n  - x\n- minutes: 20\n" % idn)
    logs = tmp_path / "logs"
    log = logs / "2026-11-30-19-47-17-x" / "launch.log"
    _log(log, [("columns", "19:53:07", "19:53:33", "done"),
               ("columns", "19:58:15", "19:59:52", "done"),        # 8 s inside step 19's bound
               ("columns", "19:59:35", "20:00:10", "ended"),       # step 20
               ("columns", "20:04:14", "20:04:57", "ended"),       # off-sheet, after step 21's param set
               ("columns_turned", "20:07:43", "20:07:59", "ended"),
               ("columns_turned", "20:08:21", "20:08:37", "ended"),  # in step 22's minute and step 23's window
               ("columns_turned", "20:09:14", "20:09:40", "ended"),
               ("human_catch", "20:22:13", "20:23:35", "human")],
         first="19:47:17", last="20:26:40", day=D,
         extra=[("19:59:12", "gravity_world_xy_mmps2 -> (0.0, 0.0) (ros2 param set; FEAT-27)", "ball_tracker_node"),
                ("20:03:46", "gravity_world_xy_mmps2 -> (8.2, 17.8) (ros2 param set; FEAT-27)", "ball_tracker_node"),
                ("20:22:08", "detect_human_throws -> True (ros2 param set)", "ball_tracker_node")])
    # the turned Attempts carry their angle in the start line, as the real ones do
    txt = log.read_text().splitlines(True)
    for i, ln in enumerate(txt):
        if "columns_turned (reload) started" in ln:
            angle = "45" if "20:09" in time.strftime("%H:%M", time.localtime(float(ln.split()[0]))) else "90"
            txt[i] = ln.rstrip("\n") + " · dwell 0.27 s · sep 125 mm · angle %s deg\n" % angle
    log.write_text("".join(txt))
    return root, logs, D + "-robot"


def test_real_2026_11_30_boundary_is_recorded_with_every_attempt_placed(tmp_path, capsys):
    root, logs, name = _boundary(tmp_path)
    assert _run(root, logs, "record", name) == 0
    out = capsys.readouterr().out
    s = _steps(root)
    assert (s[("19", "BUG-78")]["attempts"], s[("19", "BUG-78")]["confidence"]) == ("2", "high")
    assert s[("20", "FEAT-27")]["attempts"] == "1"
    assert "off-sheet: columns Attempt 20:04:14" in out
    assert s[("22", "BUG-75")]["attempts"] == "2"                  # angle 90 settles the shared minute
    assert s[("22", "BUG-75")]["confidence"] == "medium"
    assert s[("23", "BUG-75")]["attempts"] == "1"
    assert (s[("29", "IDEA-16")]["attempts"], s[("29", "IDEA-16")]["pattern"]) == ("1", "human_catch")
    (sh,) = _rows(root, "sheet")
    assert sh["attempts"] == "8"
    assert {r["pattern"]: r["attempts"] for r in _rows(root, "pattern")} == \
        {"columns": "4", "columns_turned": "3", "human_catch": "1"}


def test_saved_at_with_seconds_closes_the_minute_ambiguity(tmp_path):
    """If the map app stores seconds, the shared minute is no longer ambiguous: high, not medium."""
    root, logs, name = _boundary(tmp_path)
    p = root / "map" / "sheets" / (name + ".results.yaml")
    res = yaml.safe_load(p.read_text())
    res["steps"][22]["saved_at"] = "2026-11-30 20:08:40"          # after the 20:08:21-20:08:37 Attempt
    p.write_text(yaml.safe_dump(res))
    assert st._epoch("2026-11-30T20:08:40Z") == st._epoch("2026-11-30 20:08:40")
    assert _run(root, logs, "record", name) == 0
    s = _steps(root)
    assert (s[("22", "BUG-75")]["attempts"], s[("22", "BUG-75")]["confidence"]) == ("2", "high")
    assert s[("23", "BUG-75")]["attempts"] == "1"


def test_step_pattern_reads_the_most_specific_pattern():
    vocab = ["columns", "columns_turned", "columns_rotating", "human_catch"]
    assert st.step_pattern({"title": "Turned Columns at 90 degrees"}, vocab) == "columns_turned"
    assert st.step_pattern({"title": "Eight Columns Attempts"}, vocab) == "columns"
    assert st.step_pattern({"title": "Human Throws: the robot Catches your lobs"}, vocab) == "human_catch"
    assert st.step_pattern({"title": "Rehearse every Pattern"}, vocab) is None
    assert st.step_pattern({"title": "x", "actions": [{"command": "send_goal {pattern: columns_rotating}"}]},
                           vocab) == "columns_rotating"


# ----------------------------------------------------------------------------- schema 1 stays readable
V1 = ("date,sheet,step,item,pattern,attempts,step_items,estimated_minutes,measured_minutes,minutes_per_attempt,source\n"
      "2026-11-28,2026-11-28-robot,7,BUG-160,columns,6,1,20,4.92,0.82,log\n"
      "2026-11-28,2026-11-28-robot,,-overhead-,,16,1,,3.25,,log\n")


def test_schema_1_ledger_is_upgraded_on_read_and_kept_on_write(tmp_path):
    root, logs, log = _world(tmp_path)
    (root / "docs").mkdir()
    (root / "docs" / "sitting-times.csv").write_text(V1)
    rows = st.read_ledger(str(root))
    assert [r["kind"] for r in rows] == ["step", "launch"]
    assert rows[1]["overhead_minutes"] == "3.25" and rows[1]["measured_minutes"] == "" and rows[1]["item"] == ""
    assert st.rate_for(rows, "columns")[0] == pytest.approx(0.82)
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 0
    old = [r for r in _rows(root) if r["sheet"] == "2026-11-28-robot"]
    assert {r["kind"] for r in old} == {"step", "launch"}
    assert list(_rows(root)[0].keys()) == st.FIELDS


# ----------------------------------------------------------------------------- estimates
def _seed(root, rows):
    st.write_ledger(str(root), [dict(dict.fromkeys(st.FIELDS, ""), **r) for r in rows])


def test_estimate_uses_pattern_median_then_all_patterns_then_default(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    _seed(root, [
        {"sheet": "a", "kind": "pattern", "pattern": "columns", "attempts": "4", "minutes_per_attempt": "0.50"},
        {"sheet": "b", "kind": "pattern", "pattern": "columns", "attempts": "4", "minutes_per_attempt": "0.70"},
        {"sheet": "b", "kind": "pattern", "pattern": "oval", "attempts": "1", "minutes_per_attempt": "2.00"},
    ])
    _run(root, logs, "estimate", "--pattern", "columns", "--attempts", "10")
    out = capsys.readouterr().out
    assert "6.0 min" in out and "2 measured value(s) of Pattern columns" in out
    _run(root, logs, "estimate", "--pattern", "nope", "--attempts", "2")
    out = capsys.readouterr().out
    assert "no rows for Pattern nope" in out and "over all Patterns" in out and "1.4 min" in out


def test_empty_ledger_estimate_states_the_default(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    _run(root, logs, "estimate", "--pattern", "columns", "--attempts", "10")
    out = capsys.readouterr().out
    assert "10.0 min" in out and "default 1.0 min/Attempt" in out


def test_estimate_item_parses_attempts_and_pattern(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    assert st.parse_attempts((root / "map" / "bug-x1.md").read_text()) == (2, "columns")
    _seed(root, [{"sheet": "a", "kind": "pattern", "pattern": "columns", "attempts": "2", "minutes_per_attempt": "1.00"}])
    _run(root, logs, "estimate", "--item", "BUG-1")
    out = capsys.readouterr().out
    assert "hand-written 20 min" in out and "2.0 min for 2 columns Attempts" in out and "ratio 0.10" in out


def test_estimate_item_unparseable_prints_overall_factor(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    _seed(root, [{"sheet": "a", "kind": "step", "step": "1", "item": "BUG-1", "pattern": "columns", "attempts": "2",
                  "step_items": "1", "estimated_minutes": "10", "measured_minutes": "5.00",
                  "minutes_per_attempt": "2.50", "source": "log"}])
    _run(root, logs, "estimate", "--item", "BUG-3")           # "Rehearse the plan." has no Attempt count
    out = capsys.readouterr().out
    assert "could not be parsed" in out and "overall correction factor 0.50" in out and "2.5 min corrected" in out


def _sheetrow(name, wall, hand, launches):
    return {"date": name[:10], "sheet": name, "kind": "sheet", "measured_minutes": str(wall),
            "estimated_minutes": str(hand), "planned_launches": str(launches), "launches": str(launches)}


def test_sheet_estimate_is_hand_written_times_the_median_ratio():
    hist = [_sheetrow("2030-01-01-a", 40, 200, 2), _sheetrow("2030-01-02-b", 30, 100, 2),
            _sheetrow("2030-01-03-c", 90, 100, 1)]                # ratios 0.20, 0.30, 0.90: the odd one cannot swing it
    est, why = st.sheet_estimate(hist, 300, 3)
    assert est == pytest.approx(90.0) and "x 0.30" in why and "3 launch(es) x 20.0 min = 60" in why
    assert st.sheet_estimate([], 300, 3)[0] is None


def test_backtest_uses_only_earlier_sheets():
    rows = [_sheetrow("2030-01-02-b", 20, 100, 2), _sheetrow("2030-01-01-a", 40, 200, 2), _sheetrow("2030-01-03-c", 30, 150, 2)]
    bt = st.backtest(rows)
    assert [r["sheet"] for r, _ in bt] == ["2030-01-01-a", "2030-01-02-b", "2030-01-03-c"]
    assert bt[0][1] is None
    assert bt[1][1] == pytest.approx(100 * 0.2)                   # from sheet a alone
    assert bt[2][1] == pytest.approx(150 * 0.2)                   # a and b both ran at 0.20


def test_estimate_sheet_and_report(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _seed(root, [_sheetrow("2030-01-01-a", 40, 200, 2)])
    _run(root, logs, "record", "s1", "--log", str(log))
    capsys.readouterr()
    assert _run(root, logs, "estimate", "--sheet", "s1") == 0
    out = capsys.readouterr().out
    # s1: hand-written 50; history = sheet a only (never s1 itself): ratio 0.20
    assert "data-based 10 min beside hand-written 50 min" in out
    assert "recorded: " in out
    assert _run(root, logs, "report") == 0
    rep = capsys.readouterr().out
    assert "columns" in rep and "oval_1ball_fed" in rep and "data err" in rep and "s1" in rep
    assert "next sheet: data-based = hand-written x" in rep
