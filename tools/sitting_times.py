#!/usr/bin/env python3
"""Sitting time ledger: measure what each flown step of a Sitting sheet took, and use it to estimate.

The hand-written `minutes:` in an Item's `## Sitting` section runs high and nothing compared it
with reality. `record` measures a CLOSED sheet against the launch logs and appends the numbers to
`docs/sitting-times.csv` (append-only, one sheet's rows replaced on a re-record); `estimate` and
`report` read the ledger back. Standard library + PyYAML only. Normative description:
logbook/2026-11-29-sitting-time-ledger.md.

How a step is measured (the debrief skill's greps, section 1.A): an Attempt starts at a launch-log line
`<pattern> ... started:` and ends at the next ` ENDED` or `<pattern> done...: N/M caught` line;
each line begins with an epoch timestamp. An Attempt belongs to the first flown `run` step whose
`saved_at` (minute resolution, so up to +59 s) is at or after the Attempt's END, because an operator
cannot save a step's notes before its Attempts are over. A step's measured minutes are its first
Attempt's start to its last Attempt's end. A flown step with no Attempts is measured from the
difference of `saved_at` values and marked `source=saved_at` (coarse, +-1 minute; never used for a
per-Attempt rate). If Attempts cannot be assigned, `record` exits non-zero and writes nothing.
"""
from __future__ import annotations

import argparse
import csv
import glob
import os
import re
import statistics
import subprocess
import sys
import time
from typing import Dict, List, Optional, Tuple

import yaml

LEDGER = os.path.join("docs", "sitting-times.csv")
FIELDS = ["date", "sheet", "step", "item", "pattern", "attempts", "step_items",
          "estimated_minutes", "measured_minutes", "minutes_per_attempt", "source"]
OVERHEAD = "-overhead-"
DEFAULT_MIN_PER_ATTEMPT = 1.0   # stated fallback when the ledger holds no Attempt-measured row
SAVED_AT_SLACK_S = 60.0         # saved_at is a minute; the real save is up to 59 s later
BORDER_S = 20.0                 # warn when an Attempt ends this close to a step's bound

_START = re.compile(r"^(\d+\.\d+) .*\]: (\w+)[^:\n]*? started:")
_END = re.compile(r"^(\d+\.\d+) .*\]: \w+(?: \([^)]*\))? (?:ENDED|done\b.*: \d+/\d+ caught)")


class SheetError(Exception):
    pass


# ----------------------------------------------------------------------------- small helpers
def repo_root_default() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _epoch(saved_at: str) -> float:
    return time.mktime(time.strptime(str(saved_at), "%Y-%m-%d %H:%M"))


def _load(path: str):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _median(xs):
    return statistics.median(xs) if xs else None


def _f(x, nd=2) -> str:
    return "" if x is None else ("%.*f" % (nd, x))


# ----------------------------------------------------------------------------- launch logs
class Attempt:
    def __init__(self, start: float, end: float, pattern: str, log: str):
        self.start, self.end, self.pattern, self.log = start, end, pattern, log


def parse_launch_log(path: str) -> Tuple[float, float, List[Attempt]]:
    """(first line epoch, last line epoch, Attempts). A start with no end raises SheetError."""
    first = last = None
    attempts: List[Attempt] = []
    open_start: Optional[Tuple[float, str]] = None
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            m = re.match(r"^(\d+\.\d+) ", line)
            if not m:
                continue
            t = float(m.group(1))
            first = t if first is None else first
            last = t
            s = _START.match(line)
            if s:
                if open_start is not None:
                    raise SheetError("%s: an Attempt start at %.1f has no end before the next start" % (path, open_start[0]))
                open_start = (float(s.group(1)), s.group(2))
                continue
            e = _END.match(line)
            if e and open_start is not None:
                attempts.append(Attempt(open_start[0], float(e.group(1)), open_start[1], path))
                open_start = None
    if open_start is not None:
        raise SheetError("%s: the Attempt started at %.1f never ended" % (path, open_start[0]))
    if first is None:
        raise SheetError("%s: no timestamped lines" % path)
    return first, last, attempts


def find_logs(logdir: str, lo: float, hi: float) -> List[str]:
    """Launch logs under <logdir>/<date>-*/launch.log whose time span overlaps [lo, hi]."""
    out = []
    for p in sorted(glob.glob(os.path.join(logdir, "*", "launch.log"))):
        try:
            first, last, _ = parse_launch_log(p)
        except SheetError:
            continue
        if first <= hi and last >= lo:
            out.append(p)
    return out


# ----------------------------------------------------------------------------- Items
def _section_minutes(text: str) -> Optional[int]:
    sec = _sitting_section(text)
    m = re.search(r"^- minutes:\s*(\d+)\s*$", sec or "", re.M)
    return int(m.group(1)) if m else None


def _sitting_section(text: str) -> Optional[str]:
    m = re.search(r"^## Sitting[ \t]*\n(.*?)(?=^## |\Z)", text, re.M | re.S)
    return m.group(1) if m else None


def _git(root: str, *args: str) -> Optional[str]:
    try:
        r = subprocess.run(["git", "-C", root] + list(args), capture_output=True, text=True, timeout=60)
    except (OSError, subprocess.SubprocessError):
        return None
    return r.stdout if r.returncode == 0 else None


def item_text(root: str, item: str, rev: Optional[str] = None) -> Optional[str]:
    """The Item's map file, at git revision `rev` when given and resolvable, else the working tree."""
    pat = re.compile(r"^id: %s\s*$" % re.escape(item), re.M)
    if rev:
        names = _git(root, "grep", "-l", "-E", "^id: %s$" % item, rev, "--", "map/")
        if names:
            first = names.splitlines()[0]                       # "<rev>:map/<file>"
            txt = _git(root, "show", first)
            if txt:
                return txt
    for p in sorted(glob.glob(os.path.join(root, "map", "*.md"))):
        with open(p, encoding="utf-8") as fh:
            t = fh.read()
        if pat.search(t.split("\n---", 2)[0] if t.startswith("---") else t[:2000]):
            return t
    return None


def parse_attempts(text: str) -> Tuple[Optional[int], Optional[str]]:
    """(Attempt count, Pattern) from the `do:` lines, e.g. 'Fly 6 Columns Attempts'; (None, None) if unsure."""
    sec = _sitting_section(text) or ""
    do = re.search(r"^- do:\s*\n(.*?)(?=^- \w+:|\Z)", sec, re.M | re.S)
    body = do.group(1) if do else ""
    found = re.findall(r"\b(\d+)\s+([A-Za-z][\w-]*)\s+Attempts?\b", body)
    if not found or len({p.lower() for _, p in found}) != 1:
        return None, None
    return sum(int(n) for n, _ in found), found[0][1].lower()


# ----------------------------------------------------------------------------- ledger
def ledger_path(root: str) -> str:
    return os.path.join(root, LEDGER)


def read_ledger(root: str) -> List[Dict[str, str]]:
    p = ledger_path(root)
    if not os.path.exists(p):
        return []
    with open(p, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def write_ledger(root: str, rows: List[Dict[str, str]]) -> None:
    p = ledger_path(root)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def _num(r: Dict[str, str], k: str) -> Optional[float]:
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return None


def attempt_steps(rows) -> List[Dict[str, str]]:
    """One row per (sheet, step) measured from the log: the unit a per-Attempt rate is taken over."""
    seen, out = set(), []
    for r in rows:
        if r["item"] == OVERHEAD or r["source"] != "log" or _num(r, "minutes_per_attempt") is None:
            continue
        k = (r["sheet"], r["step"])
        if k not in seen:
            seen.add(k)
            out.append(r)
    return out


def item_ratios(rows) -> List[Tuple[str, str, str, float, float]]:
    """(sheet, item, pattern, measured, estimated) per Item with an estimate and a log-measured row.
    Measured sums every row of the Item (a step serving k Items is shared 1/k)."""
    acc: Dict[Tuple[str, str], Dict] = {}
    for r in rows:
        if r["item"] == OVERHEAD:
            continue
        a = acc.setdefault((r["sheet"], r["item"]), {"m": 0.0, "e": None, "log": False, "pat": ""})
        a["m"] += (_num(r, "measured_minutes") or 0.0) / max(1, int(_num(r, "step_items") or 1))
        a["e"] = _num(r, "estimated_minutes") if a["e"] is None else a["e"]
        if r["source"] == "log":
            a["log"] = True
            a["pat"] = a["pat"] or r["pattern"]
    return [(s, i, a["pat"], a["m"], a["e"]) for (s, i), a in acc.items() if a["log"] and a["e"]]


def rate_for(rows, pattern: Optional[str]) -> Tuple[float, int, str]:
    """(minutes per Attempt, rows it rests on, what it is)."""
    steps = attempt_steps(rows)
    same = [_num(r, "minutes_per_attempt") for r in steps if pattern and r["pattern"] == pattern]
    if same:
        return _median(same), len(same), "median of %d measured step(s) of Pattern %s" % (len(same), pattern)
    allr = [_num(r, "minutes_per_attempt") for r in steps]
    if allr:
        why = "no rows for Pattern %s, " % pattern if pattern else ""
        return _median(allr), len(allr), "%smedian of %d measured step(s) over all Patterns" % (why, len(allr))
    return DEFAULT_MIN_PER_ATTEMPT, 0, "default %.1f min/Attempt, the ledger holds no measured step" % DEFAULT_MIN_PER_ATTEMPT


def overall_ratio(rows) -> Optional[Tuple[float, int]]:
    rs = [m / e for _, _, _, m, e in item_ratios(rows)]
    return (_median(rs), len(rs)) if rs else None


# ----------------------------------------------------------------------------- record
def load_sheet(root: str, name: str):
    sp = os.path.join(root, "map", "sheets", name + ".yaml")
    rp = os.path.join(root, "map", "sheets", name + ".results.yaml")
    if not os.path.exists(sp) or not os.path.exists(rp):
        raise SheetError("need %s and %s" % (sp, rp))
    return _load(sp), _load(rp)


def flown_steps(sheet, results) -> Dict[int, Dict]:
    """{n: {saved: epoch|None, kind, items}} for every non-skipped step the results mention."""
    kinds = {int(s["n"]): s for s in sheet["steps"]}
    out: Dict[int, Dict] = {}
    res_steps = results.get("steps") or {}
    verdicts = results.get("verdicts") or {}
    for n, st in kinds.items():
        rs, vs = res_steps.get(n), verdicts.get(n)
        if rs is None and vs is None:
            continue
        if rs is not None and str(rs.get("status", "")).lower() == "skipped":
            continue
        times = [x["saved_at"] for x in ([rs] if rs else []) + list((vs or {}).values()) if x.get("saved_at")]
        items = []
        for sv in st.get("serves") or []:
            if sv["item"] not in items:
                items.append(sv["item"])
        out[n] = {"saved": max(_epoch(t) for t in times) if times else None, "kind": st["kind"],
                  "items": items, "new_launch": bool(st.get("new_launch"))}
    return out


def _prev_saved(flown, n) -> Optional[float]:
    """saved_at of the nearest lower-numbered flown step that has one (NOT the max: an early step's
    comments can be saved at the end of the Sitting, as 2026-11-28 step 1 was)."""
    lower = [k for k in flown if k < n and flown[k]["saved"] is not None]
    return flown[max(lower)]["saved"] if lower else None


def measure(sheet, results, logs: List[str], log: List[str], accept_borderline: bool = False):
    """Per flown run step: dict(step, attempts [Attempt], saved, items). Raises SheetError."""
    flown = flown_steps(sheet, results)
    all_attempts: List[Attempt] = []
    for p in logs:
        all_attempts += parse_launch_log(p)[2]
    all_attempts.sort(key=lambda a: a.start)
    run = [n for n in sorted(flown) if flown[n]["kind"] == "run"]
    for n in run:
        if flown[n]["saved"] is None:
            raise SheetError("flown run step %d has no saved_at" % n)
    order = sorted(run, key=lambda n: (flown[n]["saved"], n))
    got: Dict[int, List[Attempt]] = {n: [] for n in run}
    for a in all_attempts:
        home = next((n for n in order if flown[n]["saved"] + SAVED_AT_SLACK_S >= a.end), None)
        if home is None:
            raise SheetError("Attempt at %s (%s) ends after every flown step's saved_at: cannot assign" %
                             (time.strftime("%H:%M:%S", time.localtime(a.end)), a.pattern))
        lower = _prev_saved(flown, home)
        if lower is not None and a.start < lower:
            raise SheetError("Attempt at %s starts before step %d's predecessors were saved: cannot assign" %
                             (time.strftime("%H:%M:%S", time.localtime(a.start)), home))
        margin = flown[home]["saved"] + SAVED_AT_SLACK_S - a.end
        if margin < BORDER_S:
            msg = ("Attempt ending %s is only %.0f s inside step %d's saved_at bound (it may belong to the next step)" %
                   (time.strftime("%H:%M:%S", time.localtime(a.end)), margin, home))
            if not accept_borderline:
                raise SheetError(msg + "; re-run with --accept-borderline to take it as assigned")
            log.append("warning: " + msg)
        got[home].append(a)
    ties = [n for n in order if got[n] and any(m != n and flown[m]["saved"] == flown[n]["saved"] for m in run)]
    for n in ties:
        log.append("warning: step %d shares its saved_at minute with another run step; it took the Attempts" % n)
    return [{"step": n, "attempts": got[n], "saved": flown[n]["saved"], "items": flown[n]["items"]} for n in run], flown


def build_rows(root: str, name: str, sheet, results, logs: List[str], log: List[str],
               accept_borderline: bool = False) -> List[Dict[str, str]]:
    measured, flown = measure(sheet, results, logs, log, accept_borderline)
    rev = None
    out = _git(root, "log", "--diff-filter=A", "--format=%H", "--", "map/sheets/%s.yaml" % name)
    if out and out.split():
        rev = out.split()[-1]
    date = str(sheet.get("date") or name[:10])
    rows: List[Dict[str, str]] = []
    for m in measured:
        n, ats, items = m["step"], m["attempts"], m["items"]
        if not items:
            log.append("step %d: flown run step serves no Item; not recorded" % n)
            continue
        if ats:
            pats = sorted({a.pattern for a in ats})
            minutes = (max(a.end for a in ats) - min(a.start for a in ats)) / 60.0
            per, src, pat = minutes / len(ats), "log", "+".join(pats)
        else:
            prev = _prev_saved(flown, n)
            if prev is None:
                log.append("step %d: no Attempts and no earlier saved_at; not recorded" % n)
                continue
            minutes, per, src, pat = max(0.0, (m["saved"] - prev) / 60.0), None, "saved_at", ""
        for it in items:
            txt = item_text(root, it, rev)
            est = _section_minutes(txt) if txt else None
            if est is None:
                log.append("warning: no `minutes:` found for %s; its estimated column is blank" % it)
            rows.append({"date": date, "sheet": name, "step": str(n), "item": it, "pattern": pat,
                         "attempts": str(len(ats)), "step_items": str(len(items)),
                         "estimated_minutes": "" if est is None else str(est),
                         "measured_minutes": _f(minutes), "minutes_per_attempt": _f(per), "source": src})
    for p in logs:
        first, last, ats = parse_launch_log(p)
        if not ats:
            log.append("launch %s: no Attempts, no overhead row" % os.path.basename(os.path.dirname(p)))
            continue
        over = ((min(a.start for a in ats) - first) + (last - max(a.end for a in ats))) / 60.0
        rows.append({"date": date, "sheet": name, "step": "", "item": OVERHEAD, "pattern": "",
                     "attempts": str(len(ats)), "step_items": "1", "estimated_minutes": "",
                     "measured_minutes": _f(over), "minutes_per_attempt": "", "source": "log"})
    return rows


def cmd_record(a) -> int:
    root, log = a.root, []
    sheet, results = load_sheet(root, a.sheet)
    if not results.get("closed"):
        print("error: sheet %s is not closed (no `closed:` in its results file)" % a.sheet, file=sys.stderr)
        return 2
    stamps = [_epoch(s["saved_at"]) for s in (results.get("steps") or {}).values() if s.get("saved_at")]
    stamps += [_epoch(v["saved_at"]) for d in (results.get("verdicts") or {}).values() for v in d.values() if v.get("saved_at")]
    logs = list(a.log) if a.log else find_logs(a.logdir, min(stamps) - 60, max(stamps) + 60)
    print("launch logs: %s" % (", ".join(logs) or "none found"))
    if not logs:
        print("error: no launch log overlaps the sheet's saved_at range; pass --log", file=sys.stderr)
        return 2
    try:
        rows = build_rows(root, a.sheet, sheet, results, logs, log, a.accept_borderline)
    except SheetError as e:
        print("error: %s\nnothing written" % e, file=sys.stderr)
        return 1
    for line in log:
        print(line)
    kept = [r for r in read_ledger(root) if r["sheet"] != a.sheet]
    write_ledger(root, kept + rows)
    print("recorded %d rows for %s (its earlier rows, if any, were replaced)" % (len(rows), a.sheet))
    for r in rows:
        print("  step %-3s %-10s %-9s attempts %-3s measured %6s min  est %-4s %s" % (
            r["step"] or "-", r["item"], r["pattern"] or "-", r["attempts"], r["measured_minutes"],
            r["estimated_minutes"] or "-", r["source"]))
    return 0


# ----------------------------------------------------------------------------- estimate
def cmd_estimate(a) -> int:
    rows = read_ledger(a.root)
    if a.sheet:
        return _estimate_sheet(a, rows)
    if a.item:
        return _estimate_item(a, rows)
    if a.pattern and a.attempts:
        rate, n, why = rate_for(rows, a.pattern.lower())
        print("%s x %d Attempts: %.1f min  (%.2f min/Attempt, %s; flying time only, no launch overhead)" %
              (a.pattern, a.attempts, rate * a.attempts, rate, why))
        return 0
    print("error: give --pattern P --attempts N, or --item ID, or --sheet NAME", file=sys.stderr)
    return 2


def _item_figures(root, rows, item):
    """(hand-written minutes, attempts, pattern, text) for an Item; None parts when unknown."""
    txt = item_text(root, item)
    if txt is None:
        return None, None, None, None
    n, pat = parse_attempts(txt)
    return _section_minutes(txt), n, pat, txt


def _estimate_item(a, rows) -> int:
    hand, n, pat, txt = _item_figures(a.root, rows, a.item)
    if txt is None or hand is None:
        print("error: %s has no map file or no `minutes:` in a ## Sitting section" % a.item, file=sys.stderr)
        return 2
    if n:
        rate, k, why = rate_for(rows, pat)
        data = rate * n
        print("%s: hand-written %d min; data-based %.1f min for %d %s Attempts (%.2f min/Attempt, %s); ratio %.2f" %
              (a.item, hand, data, n, pat, rate, why, data / hand))
        print("note: the data-based figure is Attempt flying time only; other `do:` steps are not modelled.")
        return 0
    r = overall_ratio(rows)
    print("%s: hand-written %d min; the Attempt count and Pattern could not be parsed from its `do:` lines." % (a.item, hand))
    if r:
        print("overall correction factor %.2f (median measured/estimated over %d Items): %.1f min corrected" %
              (r[0], r[1], hand * r[0]))
    else:
        print("the ledger has no Item ratios yet; hand-written figure stands.")
    return 0


def _estimate_sheet(a, rows) -> int:
    try:
        sheet = _load(os.path.join(a.root, "map", "sheets", a.sheet + ".yaml"))
    except OSError as e:
        print("error: %s" % e, file=sys.stderr)
        return 2
    items, launches = [], 0
    for st in sheet["steps"]:
        launches += 1 if st.get("new_launch") else 0
        for sv in st.get("serves") or []:
            if sv["item"] not in items:
                items.append(sv["item"])
    ratio = overall_ratio(rows)
    tot_hand = tot_data = 0.0
    parsed = 0
    for it in items:
        hand, n, pat, txt = _item_figures(a.root, rows, it)
        if hand is None:
            print("  %-9s no `minutes:` found; not counted" % it)
            continue
        if n:
            rate, k, _ = rate_for(rows, pat)
            data, how = rate * n, "%d %s Attempts x %.2f (n=%d)" % (n, pat, rate, k)
            parsed += 1
        elif ratio:
            data, how = hand * ratio[0], "hand-written x overall ratio %.2f" % ratio[0]
        else:
            data, how = float(hand), "hand-written (no ledger ratio yet)"
        tot_hand += hand
        tot_data += data
        print("  %-9s hand-written %4d   data-based %6.1f   %s" % (it, hand, data, how))
    ov = [_num(r, "measured_minutes") for r in rows if r["item"] == OVERHEAD]
    ov_med = _median(ov) or 0.0
    over = ov_med * launches
    print("%s: data-based %.0f min (overhead %.0f = %d launch(es) x %.1f median of %d + Items %.0f) beside hand-written %.0f min" %
          (a.sheet, over + tot_data, over, launches, ov_med, len(ov), tot_data, tot_hand))
    print("note: %d of %d Items parsed as 'N <Pattern> Attempts' (Attempt flying time only; the rest at hand-written%s)." %
          (parsed, len(items), " x overall ratio" if ratio else ""))
    return 0


# ----------------------------------------------------------------------------- report
def cmd_report(a) -> int:
    rows = read_ledger(a.root)
    steps = attempt_steps(rows)
    ratios = item_ratios(rows)
    print("ledger %s: %d rows, %d Attempt-measured steps, %d Items with an estimate" %
          (LEDGER, len(rows), len(steps), len(ratios)))
    pats = sorted({r["pattern"] for r in steps})
    print("%-22s %5s %9s %14s %12s" % ("Pattern", "steps", "attempts", "median min/Att", "median ratio"))
    for p in pats:
        sr = [r for r in steps if r["pattern"] == p]
        rr = [m / e for _, _, pp, m, e in ratios if pp == p]
        print("%-22s %5d %9d %14s %12s" % (p, len(sr), sum(int(r["attempts"]) for r in sr),
                                           _f(_median([_num(r, "minutes_per_attempt") for r in sr])), _f(_median(rr))))
    o = overall_ratio(rows)
    if o:
        tm, te = sum(m for _, _, _, m, _ in ratios), sum(e for _, _, _, _, e in ratios)
        print("overall: median measured/estimated %.2f over %d Items; summed %.0f of %.0f estimated minutes (%.2f)" %
              (o[0], o[1], tm, te, tm / te))
    ov = [_num(r, "measured_minutes") for r in rows if r["item"] == OVERHEAD]
    if ov:
        print("launch overhead: median %.1f min over %d launch(es)" % (_median(ov), len(ov)))
    return 0


# ----------------------------------------------------------------------------- main
def main(argv=None) -> int:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--root", default=repo_root_default(), help="repo root (ledger, map/, sheets)")
    common.add_argument("--logdir", default=os.path.expanduser("~/.ros/log"), help="ROS log directory")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record", parents=[common], help="measure a closed sheet and append its rows")
    r.add_argument("sheet")
    r.add_argument("--log", action="append", help="launch.log (repeatable); default: found by time")
    r.add_argument("--accept-borderline", action="store_true",
                   help="take Attempts that end within 20 s of a step's saved_at bound as assigned (else refuse)")
    e = sub.add_parser("estimate", parents=[common], help="data-based estimate")
    e.add_argument("--pattern")
    e.add_argument("--attempts", type=int)
    e.add_argument("--item")
    e.add_argument("--sheet")
    sub.add_parser("report", parents=[common], help="per-Pattern table and overall ratio")
    a = ap.parse_args(argv)
    return {"record": cmd_record, "estimate": cmd_estimate, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
