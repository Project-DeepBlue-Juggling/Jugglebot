"""tools/sitting_times.py: measured Sitting times, the ledger, and the estimates read back from it.

Everything runs against synthetic sheet, results, Item and launch-log fixtures in tmp_path
(``--root`` and ``--logdir`` are arguments), so neither the real ledger nor ~/.ros/log is touched.
Fixture timeline (local time, 2030-01-05): launch log 10:00:30 to 10:09:00; step 3 flies two
Attempts (10:02:10-10:02:40, 10:03:00-10:03:30; saved 10:04), step 4 is skipped, step 5 is a
rehearsal with no Attempts (saved 10:06), step 6 flies one oval Attempt (10:07:10-10:07:40; saved 10:08).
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


def _t(hms: str) -> float:
    return time.mktime(time.strptime("2030-01-05 " + hms, "%Y-%m-%d %H:%M:%S"))


def _line(t, text):
    return "%.3f [skill_node-10] [INFO] [%.9f] [skill_node]: %s\n" % (t, t, text)


def _log(path, attempts, first="10:00:30", last="10:09:00"):
    lines = [_line(_t(first), "up")]
    for pat, a, b, how in attempts:
        lines.append(_line(_t(a), "%s (reload) started: Ball Butler holds a ball" % pat))
        lines.append(_line(_t(b), "%s ENDED (MISSED_CATCH) at the CATCH" % pat if how == "ended"
                           else "%s done (one ball held): 20/20 caught" % pat))
    lines.append(_line(_t(last), "bye"))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("".join(lines))


def _item(root, num, minutes, do):
    d = root / "map"
    d.mkdir(exist_ok=True)
    (d / ("bug-x%d.md" % num)).write_text(
        "---\nid: BUG-%d\nkind: bug\n---\n\n# x\n\n## Sitting\n\n- setup: level\n- do:\n%s- pass: p\n- record: r\n- minutes: %d\n\n"
        "## Progress\n" % (num, "".join("  - %s\n" % x for x in do), minutes))


def _world(tmp_path, closed=True):
    root = tmp_path / "repo"
    sheets = root / "map" / "sheets"
    sheets.mkdir(parents=True)
    steps = [
        {"n": 1, "kind": "setup", "title": "a", "serves": []},
        {"n": 2, "kind": "setup", "title": "launch", "new_launch": True, "serves": []},
        {"n": 3, "kind": "run", "title": "r", "serves": [{"item": "BUG-1", "do": [0]}]},
        {"n": 4, "kind": "run", "title": "skipped", "serves": [{"item": "BUG-2", "do": [0]}]},
        {"n": 5, "kind": "run", "title": "rehearsal", "serves": [{"item": "BUG-3", "do": [0]}]},
        {"n": 6, "kind": "run", "title": "oval", "serves": [{"item": "BUG-4", "do": [0]}]},
    ]
    (sheets / "s1.yaml").write_text(yaml.safe_dump({"schema": 1, "date": "2030-01-05", "rig": "robot", "steps": steps}))
    res = {"schema": 2,
           "steps": {1: {"saved_at": "2030-01-05 10:00", "status": "done"},
                     2: {"saved_at": "2030-01-05 10:01", "status": "done"},
                     4: {"saved_at": "2030-01-05 10:04", "status": "skipped"},
                     5: {"saved_at": "2030-01-05 10:06", "status": "done"}},
           "verdicts": {3: {"BUG-1": {"saved_at": "2030-01-05 10:04", "notes": ""}},
                        6: {"BUG-4": {"saved_at": "2030-01-05 10:08", "notes": ""}}}}
    if closed:
        res["closed"] = {"at": "2030-01-05 11:00", "items": ["BUG-1"]}
    (sheets / "s1.results.yaml").write_text(yaml.safe_dump(res))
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


def _rows(root):
    with open(root / "docs" / "sitting-times.csv", newline="") as fh:
        return list(csv.DictReader(fh))


def test_attempts_land_on_the_right_steps_and_skipped_step_is_absent(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    assert _run(root, logs, "record", "s1") == 0          # no --log: found by time overlap
    by = {(r["step"], r["item"]): r for r in _rows(root)}
    assert "4" not in {r["step"] for r in _rows(root)} and "BUG-2" not in {r["item"] for r in _rows(root)}
    a = by[("3", "BUG-1")]
    assert (a["attempts"], a["pattern"], a["source"], a["estimated_minutes"]) == ("2", "columns", "log", "20")
    assert float(a["measured_minutes"]) == pytest.approx(80 / 60, abs=0.01)   # 10:02:10 -> 10:03:30
    assert float(a["minutes_per_attempt"]) == pytest.approx(40 / 60, abs=0.01)
    o = by[("6", "BUG-4")]
    assert (o["attempts"], o["pattern"]) == ("1", "oval_1ball_fed")


def test_step_without_attempts_is_measured_from_saved_at(tmp_path):
    root, logs, _ = _world(tmp_path)
    _run(root, logs, "record", "s1")
    r = {(x["step"], x["item"]): x for x in _rows(root)}[("5", "BUG-3")]
    assert (r["source"], r["attempts"], r["minutes_per_attempt"]) == ("saved_at", "0", "")
    assert float(r["measured_minutes"]) == pytest.approx(2.0)   # 10:06 minus step 3's 10:04 (step 4 was skipped)


def test_overhead_row_is_launch_start_to_first_and_last_to_end(tmp_path):
    root, logs, _ = _world(tmp_path)
    _run(root, logs, "record", "s1")
    o = [r for r in _rows(root) if r["item"] == st.OVERHEAD]
    assert len(o) == 1 and o[0]["attempts"] == "3"
    assert float(o[0]["measured_minutes"]) == pytest.approx((100 + 80) / 60, abs=0.01)


def test_rerecord_replaces_never_duplicates(tmp_path):
    root, logs, log = _world(tmp_path)
    _run(root, logs, "record", "s1", "--log", str(log))
    first = (root / "docs" / "sitting-times.csv").read_text()
    other = root / "docs" / "sitting-times.csv"
    other.write_text(first + "2029-01-01,other,1,BUG-9,columns,1,1,5,1.00,1.00,log\n")
    _run(root, logs, "record", "s1", "--log", str(log))
    rows = _rows(root)
    assert sum(r["sheet"] == "s1" for r in rows) == len(first.splitlines()) - 1
    assert [r["sheet"] for r in rows].count("other") == 1


def test_unassignable_attempt_fails_and_writes_nothing(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:02:10", "10:02:40", "ended"), ("columns", "10:30:00", "10:30:30", "done")], last="10:31:00")
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 1
    assert not (root / "docs" / "sitting-times.csv").exists()
    assert "cannot assign" in capsys.readouterr().err


def test_borderline_attempt_is_refused_unless_accepted(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _log(log, [("columns", "10:03:40", "10:04:50", "done")])    # ends 10 s inside step 3's bound (10:05:00)
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 1
    assert "saved_at bound" in capsys.readouterr().err
    assert _run(root, logs, "record", "s1", "--log", str(log), "--accept-borderline") == 0


def test_open_sheet_is_refused(tmp_path):
    root, logs, log = _world(tmp_path, closed=False)
    assert _run(root, logs, "record", "s1", "--log", str(log)) == 2
    assert not (root / "docs" / "sitting-times.csv").exists()


def _seed(root, rows):
    st.write_ledger(str(root), [dict(dict.fromkeys(st.FIELDS, ""), **r) for r in rows])


def test_estimate_uses_pattern_median_then_all_patterns_then_default(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    _seed(root, [
        {"sheet": "a", "step": "1", "item": "BUG-1", "pattern": "columns", "attempts": "4", "step_items": "1",
         "measured_minutes": "2.00", "minutes_per_attempt": "0.50", "source": "log"},
        {"sheet": "a", "step": "2", "item": "BUG-1", "pattern": "columns", "attempts": "4", "step_items": "1",
         "measured_minutes": "3.00", "minutes_per_attempt": "0.70", "source": "log"},
        {"sheet": "a", "step": "3", "item": "BUG-4", "pattern": "oval", "attempts": "1", "step_items": "1",
         "measured_minutes": "2.00", "minutes_per_attempt": "2.00", "source": "log"},
    ])
    _run(root, logs, "estimate", "--pattern", "columns", "--attempts", "10")
    out = capsys.readouterr().out
    assert "6.0 min" in out and "2 measured step(s) of Pattern columns" in out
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
    _seed(root, [{"sheet": "a", "step": "1", "item": "BUG-1", "pattern": "columns", "attempts": "2", "step_items": "1",
                  "estimated_minutes": "10", "measured_minutes": "2.00", "minutes_per_attempt": "1.00", "source": "log"}])
    _run(root, logs, "estimate", "--item", "BUG-1")
    out = capsys.readouterr().out
    assert "hand-written 20 min" in out and "2.0 min for 2 columns Attempts" in out and "ratio 0.10" in out


def test_estimate_item_unparseable_prints_overall_factor(tmp_path, capsys):
    root, logs, _ = _world(tmp_path)
    _seed(root, [{"sheet": "a", "step": "1", "item": "BUG-1", "pattern": "columns", "attempts": "2", "step_items": "1",
                  "estimated_minutes": "10", "measured_minutes": "5.00", "minutes_per_attempt": "2.50", "source": "log"}])
    _run(root, logs, "estimate", "--item", "BUG-3")           # "Rehearse the plan." has no Attempt count
    out = capsys.readouterr().out
    assert "could not be parsed" in out and "overall correction factor 0.50" in out and "2.5 min corrected" in out


def test_estimate_sheet_and_report(tmp_path, capsys):
    root, logs, log = _world(tmp_path)
    _run(root, logs, "record", "s1", "--log", str(log))
    capsys.readouterr()
    assert _run(root, logs, "estimate", "--sheet", "s1") == 0
    out = capsys.readouterr().out
    assert "overhead 3 = 1 launch(es)" in out and "beside hand-written 50 min" in out
    assert _run(root, logs, "report") == 0
    rep = capsys.readouterr().out
    assert "columns" in rep and "oval_1ball_fed" in rep and "overall: median measured/estimated" in rep
