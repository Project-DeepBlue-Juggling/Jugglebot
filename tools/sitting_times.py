#!/usr/bin/env python3
"""Sitting time ledger: measure what each closed Sitting sheet took, and use it to estimate the next one.

`record <sheet>` measures a CLOSED sheet against its launch logs and writes its rows to
`docs/sitting-times.csv` (a re-record replaces that sheet's rows); `estimate` and `report` read the
ledger back. Standard library + PyYAML only. Normative description: logbook/2026-11-29-sitting-time-ledger.md,
hardened by logbook/2026-11-30-sitting-times-hardening.md.

Rows, by `kind` (ledger schema 2; a schema-1 file, which has no `kind` column, is upgraded on read):
- `sheet`: one per sheet. Sitting wall time (first launch or step save to the last), launches flown and
  planned, Attempts, flying minutes, the hand-written total (sum of the served Items' `minutes:`).
  ALWAYS written: nothing about step assignment can stop it.
- `launch`: one per launch log. Duration, Attempts, flying minutes, overhead (bring-up before the first
  Attempt plus stand-down after the last; the whole launch when it flew none).
- `pattern`: one per Pattern flown. Attempts, flying minutes, cycle minutes (each Attempt's start to the
  next Attempt's start in the same launch, capped at CYCLE_CAP_S, the last at its own end).
- `step`: one per flown `run` step and served Item, best effort, with a `confidence` (high, medium, low).

How an Attempt is found: a launch-log line `<pattern> ... started:` (also `... ACCEPTED: <pattern> started:`)
to the next ` ENDED` or `<pattern> done...: N/M caught` line; a start with no end closes at the next start
or the log's last line and is counted, flagged `unterminated`. How it is put on a step (section `assign`):
the step's Pattern (from its title, or `pattern: X` in a command) must not contradict the Attempt's; a
`ros2 param set` line the step's commands name dates the step's start; the step's window runs from its
predecessor's `saved_at` to its own (minute resolution, so up to +59 s); the start line's degree settings
break ties. An Attempt no step can take is counted as off-sheet (sheet and Pattern rows only). `record`
refuses only when the sheet or its results are missing, the sheet is not closed, or no launch log is found.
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
FIELDS = ["date", "sheet", "kind", "step", "item", "pattern", "attempts", "step_items",
          "estimated_minutes", "measured_minutes", "minutes_per_attempt", "source", "confidence",
          "launch", "flying_minutes", "overhead_minutes", "launches", "planned_launches", "run_steps"]
OVERHEAD = "-overhead-"          # schema-1 launch rows carried this in `item`
DEFAULT_MIN_PER_ATTEMPT = 1.0    # stated fallback when the ledger holds no measured Pattern
SAVED_AT_SLACK_S = 60.0          # saved_at is a minute; the real save is up to 59 s later
CYCLE_CAP_S = 300.0              # a gap longer than this between Attempts is not reload time
STAMP_CLUSTER_GAP_S = 3 * 3600.0  # saved_at stamps further apart than this are a later edit, not the Sitting
CONF_RANK = {"high": 3, "medium": 2, "low": 1, "": 0}

_TS = re.compile(r"^(\d+\.\d+) ")
_START = re.compile(r"^(\d+\.\d+) .*\]: (?:\S+ ACCEPTED: )?(\w+)[^:\n]*? started:")
_END = re.compile(r"^(\d+\.\d+) .*\]: \w+(?: \([^)]*\))? (?:ENDED|done\b.*: \d+/\d+ caught)")
_PARAM = re.compile(r"^(\d+\.\d+) .*\]: ([A-Za-z_]\w*) -> .*param set")
_DEG_LOG = re.compile(r"\b(?:angle|step) (-?\d+(?:\.\d+)?) ?deg")
_DEG_TEXT = re.compile(r"(-?\d+(?:\.\d+)?) ?deg|[Aa]ngle (-?\d+(?:\.\d+)?)|_deg (-?\d+(?:\.\d+)?)")
_SET_CMD = re.compile(r"ros2 param set /\S+ ([A-Za-z_]\w*)")
_PAT_CMD = re.compile(r"pattern: ([a-z_0-9]+)")


class SheetError(Exception):
    """An input that cannot be used at all (missing sheet, no launch log)."""


# ----------------------------------------------------------------------------- small helpers
def repo_root_default() -> str:
    return os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _epoch(saved_at: str) -> float:
    """Local epoch of a `saved_at`: 'YYYY-MM-DD HH:MM' (the map app today), with ':SS' accepted too."""
    t = str(saved_at).replace("T", " ").rstrip("Z")
    fmt = "%Y-%m-%d %H:%M:%S" if len(t) >= 19 else "%Y-%m-%d %H:%M"
    return time.mktime(time.strptime(t[:19], fmt))


def _slack(saved_at: str) -> float:
    """How much later than the stamp the real save can be: 59 s for a minute stamp, 1 s with seconds."""
    return 1.0 if len(str(saved_at).replace("T", " ").rstrip("Z")) >= 19 else SAVED_AT_SLACK_S


def _hms(t: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(t))


def _load(path: str):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def _median(xs):
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def _f(x, nd=2) -> str:
    return "" if x is None else ("%.*f" % (nd, x))


def _num(r: Dict[str, str], k: str) -> Optional[float]:
    try:
        return float(r[k])
    except (KeyError, ValueError, TypeError):
        return None


# ----------------------------------------------------------------------------- launch logs
class Attempt:
    def __init__(self, start: float, end: float, pattern: str, log: str, text: str = "", ended: bool = True):
        self.start, self.end, self.pattern, self.log, self.text, self.ended = start, end, pattern, log, text, ended
        self.launch = os.path.basename(os.path.dirname(log))[:19]
        self.degs = {float(x) for x in _DEG_LOG.findall(text)}


class Launch:
    def __init__(self, path: str, first: float, last: float, attempts: List[Attempt], markers: List[Tuple[float, str]]):
        self.path, self.first, self.last, self.attempts, self.markers = path, first, last, attempts, markers
        self.name = os.path.basename(os.path.dirname(path))[:19]


def parse_launch_log(path: str) -> Optional[Launch]:
    """The launch's span, Attempts and `param set` markers; None when the file has no timestamped line.
    Never raises on content: a start with no end closes at the next start or the last line."""
    first = last = None
    attempts: List[Attempt] = []
    markers: List[Tuple[float, str]] = []
    open_start: Optional[Tuple[float, str, str]] = None
    try:
        fh = open(path, encoding="utf-8", errors="replace")
    except OSError:
        return None
    with fh:
        for line in fh:
            m = _TS.match(line)
            if not m:
                continue
            t = float(m.group(1))
            first = t if first is None else first
            last = t
            s = _START.match(line)
            if s:
                if open_start is not None:
                    attempts.append(Attempt(open_start[0], t, open_start[1], path, open_start[2], ended=False))
                open_start = (t, s.group(2), line)
                continue
            if open_start is not None and _END.match(line):
                attempts.append(Attempt(open_start[0], t, open_start[1], path, open_start[2]))
                open_start = None
                continue
            p = _PARAM.match(line)
            if p:
                markers.append((t, p.group(2)))
    if first is None:
        return None
    if open_start is not None:
        attempts.append(Attempt(open_start[0], last, open_start[1], path, open_start[2], ended=False))
    return Launch(path, first, last, attempts, markers)


def log_span(path: str) -> Optional[Tuple[float, float]]:
    """(first, last) timestamp of a launch log, reading only its head and tail."""
    try:
        with open(path, "rb") as fh:
            head = fh.read(65536).decode("utf-8", "replace").splitlines()
            fh.seek(0, os.SEEK_END)
            fh.seek(max(0, fh.tell() - 65536))
            tail = fh.read().decode("utf-8", "replace").splitlines()
    except OSError:
        return None
    firsts = [float(m.group(1)) for m in map(_TS.match, head) if m]
    lasts = [float(m.group(1)) for m in map(_TS.match, tail) if m]
    return (firsts[0], lasts[-1]) if firsts and lasts else None


def find_logs(logdir: str, lo: float, hi: float) -> List[str]:
    """Launch logs under <logdir>/*/launch.log whose time span overlaps [lo, hi]."""
    out = []
    for p in sorted(glob.glob(os.path.join(logdir, "*", "launch.log"))):
        span = log_span(p)
        if span is not None and span[0] <= hi and span[1] >= lo:
            out.append(p)
    return out


# ----------------------------------------------------------------------------- Items
def _sitting_section(text: str) -> Optional[str]:
    m = re.search(r"^## Sitting[ \t]*\n(.*?)(?=^## |\Z)", text, re.M | re.S)
    return m.group(1) if m else None


def _section_minutes(text: str) -> Optional[int]:
    m = re.search(r"^- minutes:\s*(\d+)\s*$", _sitting_section(text) or "", re.M)
    return int(m.group(1)) if m else None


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
            txt = _git(root, "show", names.splitlines()[0])          # "<rev>:map/<file>"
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


def upgrade_row(r: Dict[str, str]) -> Dict[str, str]:
    """A schema-1 row (no `kind`) in schema-2 form: the `-overhead-` row is a launch row whose only
    known figure is its overhead; every other row is a step row of unknown confidence."""
    out = dict.fromkeys(FIELDS, "")
    out.update({k: (v or "") for k, v in r.items() if k in FIELDS})
    if r.get("kind"):
        return out
    if r.get("item") == OVERHEAD:
        out.update(kind="launch", item="", overhead_minutes=r.get("measured_minutes") or "", measured_minutes="")
    else:
        out["kind"] = "step"
    return out


def read_ledger(root: str) -> List[Dict[str, str]]:
    p = ledger_path(root)
    if not os.path.exists(p):
        return []
    with open(p, newline="", encoding="utf-8") as fh:
        return [upgrade_row(r) for r in csv.DictReader(fh)]


def write_ledger(root: str, rows: List[Dict[str, str]]) -> None:
    p = ledger_path(root)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    with open(p, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS, lineterminator="\n")
        w.writeheader()
        w.writerows([dict(dict.fromkeys(FIELDS, ""), **{k: v for k, v in r.items() if k in FIELDS}) for r in rows])


def _kind(rows, k):
    return [r for r in rows if r.get("kind") == k]


def pattern_rates(rows) -> Dict[str, List[float]]:
    """Pattern -> cycle minutes per Attempt, one value per (sheet, Pattern). From `pattern` rows; a sheet
    with none (schema 1) contributes its log-measured step rows, which span first start to last end."""
    out: Dict[str, List[float]] = {}
    have = {r["sheet"] for r in _kind(rows, "pattern")}
    for r in _kind(rows, "pattern"):
        v = _num(r, "minutes_per_attempt")
        if v is not None:
            out.setdefault(r["pattern"], []).append(v)
    seen = set()
    for r in _kind(rows, "step"):
        k = (r["sheet"], r["step"])
        if r["sheet"] in have or r["source"] != "log" or k in seen or _num(r, "minutes_per_attempt") is None:
            continue
        seen.add(k)
        out.setdefault(r["pattern"], []).append(_num(r, "minutes_per_attempt"))
    return out


def rate_for(rows, pattern: Optional[str]) -> Tuple[float, int, str]:
    """(minutes per Attempt, values it rests on, what it is)."""
    rates = pattern_rates(rows)
    same = rates.get(pattern or "", [])
    if same:
        return _median(same), len(same), "median of %d measured value(s) of Pattern %s" % (len(same), pattern)
    allr = [v for vs in rates.values() for v in vs]
    if allr:
        why = "no rows for Pattern %s, " % pattern if pattern else ""
        return _median(allr), len(allr), "%smedian of %d measured value(s) over all Patterns" % (why, len(allr))
    return DEFAULT_MIN_PER_ATTEMPT, 0, "default %.1f min/Attempt, the ledger holds no measured Pattern" % DEFAULT_MIN_PER_ATTEMPT


def item_ratios(rows) -> List[Tuple[str, str, str, float, float]]:
    """(sheet, item, pattern, measured, estimated) per Item with an estimate and a log-measured step row.
    Measured sums every step row of the Item (a step serving k Items is shared 1/k)."""
    acc: Dict[Tuple[str, str], Dict] = {}
    for r in _kind(rows, "step"):
        a = acc.setdefault((r["sheet"], r["item"]), {"m": 0.0, "e": None, "log": False, "pat": ""})
        a["m"] += (_num(r, "measured_minutes") or 0.0) / max(1, int(_num(r, "step_items") or 1))
        a["e"] = _num(r, "estimated_minutes") if a["e"] is None else a["e"]
        if r["source"] == "log":
            a["log"] = True
            a["pat"] = a["pat"] or r["pattern"]
    return [(s, i, a["pat"], a["m"], a["e"]) for (s, i), a in acc.items() if a["log"] and a["e"]]


def overall_ratio(rows) -> Optional[Tuple[float, int]]:
    rs = [m / e for _, _, _, m, e in item_ratios(rows)]
    return (_median(rs), len(rs)) if rs else None


# ----------------------------------------------------------------------------- the sheet estimate
def sheet_history(rows) -> List[Dict[str, str]]:
    """Sheet rows with a wall time, a hand-written total and planned launches, oldest first."""
    out = [r for r in _kind(rows, "sheet")
           if _num(r, "measured_minutes") and _num(r, "estimated_minutes") and _num(r, "planned_launches")]
    return sorted(out, key=lambda r: (r["date"], r["sheet"]))


def sheet_estimate(history, hand: float, planned_launches: int) -> Tuple[Optional[float], str]:
    """The data-based Sitting total for a sheet of `hand` hand-written minutes, from the recorded sheets
    in `history`: hand x the MEDIAN over those sheets of (wall minutes / hand-written minutes).
    The hand-written total already knows what the sheet asks for; the ledger only removes its bias, and
    the median keeps one odd sheet (2026-11-30 ran at 0.18 against about 0.42) from swinging it.
    Chosen 2026-11-30 by back-testing each recorded sheet on the sheets before it (median |error| 16 %,
    against 20 % for a ratio of sums, 28 % per launch and 133 % per run step;
    logbook/2026-11-30-sitting-times-hardening.md). The per-launch figure (planned launches x median wall
    minutes per planned launch) is given in `why` as a cross-check. (None, why) with no history."""
    if not history:
        return None, "no recorded sheet yet"
    k = _median([_num(r, "measured_minutes") / _num(r, "estimated_minutes") for r in history])
    pl = launch_crosscheck(history, 1)
    return hand * k, ("hand-written %.0f x %.2f, the median wall/hand-written over %d sheet(s); cross-check "
                      "%d launch(es) x %.1f min = %.0f" % (hand, k, len(history), planned_launches, pl, planned_launches * pl))


def launch_crosscheck(history, planned_launches: int) -> Optional[float]:
    """planned launches x the median over `history` of wall minutes per planned launch."""
    v = _median([_num(r, "measured_minutes") / _num(r, "planned_launches") for r in history])
    return None if v is None else planned_launches * v


def backtest(rows) -> List[Tuple[Dict[str, str], Optional[float]]]:
    """Each recorded sheet with the estimate the ledger gave from the sheets before it."""
    hist = sheet_history(rows)
    return [(r, sheet_estimate(hist[:i], _num(r, "estimated_minutes"), int(_num(r, "planned_launches")))[0])
            for i, r in enumerate(hist)]


# ----------------------------------------------------------------------------- sheet facts
def load_sheet(root: str, name: str):
    sp = os.path.join(root, "map", "sheets", name + ".yaml")
    rp = os.path.join(root, "map", "sheets", name + ".results.yaml")
    missing = [p for p in (sp, rp) if not os.path.exists(p)]
    if missing:
        raise SheetError("missing %s: the sheet name is the file stem under map/sheets/, and the results file "
                         "is written by the map app (the debrief flushes it first)" % " and ".join(missing))
    return _load(sp), _load(rp)


def _step_text(st) -> Tuple[str, str]:
    """(title, title + every action's text and command)."""
    parts = [str(st.get("title") or "")]
    for a in st.get("actions") or []:
        if isinstance(a, dict):
            parts += [str(a.get("text") or ""), str(a.get("command") or "")]
        else:
            parts.append(str(a))
    return parts[0], "\n".join(parts)


def _words_match(pattern: str, text: str) -> bool:
    """Every word of the Pattern starts a word of the text ('catch' in 'Catches'); a word of five or more
    letters may also span a hyphen or space ('highlow' in 'High-low')."""
    toks = re.findall(r"[a-z0-9]+", text.lower())
    squashed = "".join(toks)
    return all(any(t.startswith(w) for t in toks) or (len(w) >= 5 and w in squashed)
               for w in pattern.split("_") if w)


def step_pattern(st, vocab) -> Optional[str]:
    """The Pattern a step flies: `pattern: X` in a command, else the most specific vocabulary Pattern
    whose words all appear in the title (then in the whole text); None when absent or ambiguous."""
    title, text = _step_text(st)
    cmd = set(_PAT_CMD.findall(text))
    if len(cmd) == 1:
        return cmd.pop()
    for src in (title, text):
        hits = [p for p in vocab if _words_match(p, src)]
        if hits:
            top = max(len(p.split("_")) for p in hits)
            best = [p for p in hits if len(p.split("_")) == top]
            return best[0] if len(best) == 1 else None
    return None


def flown_steps(sheet, results, vocab=()) -> Dict[int, Dict]:
    """{n: {...}} for every step the results mention that was not skipped."""
    out: Dict[int, Dict] = {}
    res_steps = results.get("steps") or {}
    verdicts = results.get("verdicts") or {}
    for st in sheet["steps"]:
        n = int(st["n"])
        rs, vs = res_steps.get(n), verdicts.get(n)
        if rs is None and vs is None:
            continue
        if rs is not None and str(rs.get("status", "")).lower() == "skipped":
            continue
        times = [x["saved_at"] for x in ([rs] if rs else []) + list((vs or {}).values())
                 if isinstance(x, dict) and x.get("saved_at")]
        items = []
        for sv in st.get("serves") or []:
            if sv["item"] not in items:
                items.append(sv["item"])
        title, text = _step_text(st)
        degs = set()
        for g in _DEG_TEXT.findall(text):
            degs |= {float(x) for x in g if x}
        last = max(times, key=_epoch) if times else None
        out[n] = {"n": n, "saved": _epoch(last) if last else None, "slack": _slack(last) if last else SAVED_AT_SLACK_S,
                  "kind": st["kind"],
                  "items": items, "new_launch": bool(st.get("new_launch")), "title": title,
                  "pattern": step_pattern(st, vocab), "params": set(_SET_CMD.findall(text)), "degs": degs}
    return out


def _prev_step(flown, n) -> Optional[int]:
    """The nearest lower-numbered flown step with a save not later than step n's (NOT the latest save:
    an early step's comments can be saved at the end of the Sitting, as 2026-11-28 step 1 was)."""
    own = flown[n]["saved"]
    lower = [k for k in flown if k < n and flown[k]["saved"] is not None and (own is None or flown[k]["saved"] <= own)]
    return max(lower) if lower else None


def _prev_saved(flown, n) -> Optional[float]:
    k = _prev_step(flown, n)
    return None if k is None else flown[k]["saved"]


def _next_saved(flown, n) -> Optional[float]:
    higher = [k for k in flown if k > n and flown[k]["saved"] is not None]
    return flown[min(higher)]["saved"] if higher else None


def step_markers(flown, launches: List[Launch]) -> Dict[int, float]:
    """Step -> time of the first `param set` line naming one of its commands' parameters inside the
    step's window (predecessor's save - 60 s to its own save + 60 s): when the step's action happened."""
    marks = sorted((t, name) for L in launches for t, name in L.markers)
    out = {}
    for n, s in flown.items():
        if not s["params"]:
            continue
        lo = _prev_saved(flown, n)
        hi = s["saved"] if s["saved"] is not None else _next_saved(flown, n)
        lo = -1e18 if lo is None else lo - 60.0
        hi = 1e18 if hi is None else hi + SAVED_AT_SLACK_S
        hit = next((t for t, name in marks if name in s["params"] and lo <= t <= hi), None)
        if hit is not None:
            out[n] = hit
    return out


# ----------------------------------------------------------------------------- assignment
def _time_class(a: Attempt, flown, n) -> str:
    """in: certainly inside the step's window; border: possible only within the minute resolution;
    nosave: the step has no saved_at and the Attempt fits between its neighbours; out: impossible."""
    s = flown[n]
    k = _prev_step(flown, n)
    lo = _prev_saved(flown, n)
    lo_ok = lo is None or a.start >= lo
    lo_cert = lo is None or a.start >= lo + flown[k]["slack"]
    if s["saved"] is None:
        nxt = _next_saved(flown, n)
        return "nosave" if lo_ok and (nxt is None or a.end < nxt + SAVED_AT_SLACK_S) else "out"
    unsaved_between = any(k is not None and k < m < n and flown[m]["kind"] == "run" and flown[m]["saved"] is None
                          for m in flown)
    if a.end <= s["saved"] and lo_cert and not unsaved_between:
        return "in"
    if a.end < s["saved"] + s["slack"] and lo_ok:
        return "border"
    return "out"


def assign(a: Attempt, flown, markers: Dict[int, float]) -> Tuple[Optional[int], str, str]:
    """(step or None for off-sheet, confidence, why) for one Attempt. Evidence, strongest first:
    a step whose Pattern contradicts the Attempt's never takes it; a step whose `param set` came after
    the Attempt ended, or that a later step's `param set` had already superseded when it started, never
    takes it; then the saved_at window; then the degree settings in the start line; then sheet order."""
    run = [n for n in sorted(flown) if flown[n]["kind"] == "run"]
    cands = []
    for n in run:
        s = flown[n]
        if s["pattern"] is not None and s["pattern"] != a.pattern:
            continue
        if n in markers and markers[n] >= a.end:
            continue
        if any(m > n and t <= a.start for m, t in markers.items()):
            continue
        cls = _time_class(a, flown, n)
        if cls == "out":
            continue
        deg = 0
        if a.degs and s["degs"]:
            deg = 1 if a.degs <= s["degs"] else -1
        cands.append((n, cls, s["pattern"] == a.pattern, deg, n in markers and markers[n] <= a.start))
    if not cands:
        return None, "", "no flown run step's Pattern, window and markers admit it"
    rank = {"in": 3, "border": 2, "nosave": 2}
    key = lambda c: (rank[c[1]], c[2], c[3], c[4])
    cands.sort(key=lambda c: (key(c), -c[0]), reverse=True)
    best = cands[0]
    if len(cands) == 1:
        conf = "high" if best[1] == "in" or (best[1] == "border" and best[2]) else "medium"
        why = "only step its Pattern, window and markers admit (%s)" % best[1]
    elif key(best) != key(cands[1]):
        conf, why = "medium", "preferred over step %d by window, Pattern, settings or marker" % cands[1][0]
    else:
        conf, why = "low", "tied with step %d; the earlier step took it" % cands[1][0]
    return best[0], conf, why


# ----------------------------------------------------------------------------- record
def _stamps(results) -> List[float]:
    st = [_epoch(s["saved_at"]) for s in (results.get("steps") or {}).values() if isinstance(s, dict) and s.get("saved_at")]
    st += [_epoch(v["saved_at"]) for d in (results.get("verdicts") or {}).values() for v in (d or {}).values()
           if isinstance(v, dict) and v.get("saved_at")]
    return sorted(st)


def sitting_stamps(stamps: List[float]) -> List[float]:
    """The largest run of saved_at stamps with no gap over STAMP_CLUSTER_GAP_S: a note edited the next
    morning must not stretch the Sitting or pull in another day's launches."""
    if not stamps:
        return []
    runs, cur = [], [stamps[0]]
    for t in stamps[1:]:
        if t - cur[-1] > STAMP_CLUSTER_GAP_S:
            runs.append(cur)
            cur = []
        cur.append(t)
    runs.append(cur)
    return max(runs, key=len)


def build_rows(root: str, name: str, sheet, results, launches: List[Launch], log: List[str]) -> List[Dict[str, str]]:
    attempts = sorted((a for L in launches for a in L.attempts), key=lambda a: a.start)
    vocab = sorted({a.pattern for a in attempts})
    flown = flown_steps(sheet, results, vocab)
    for n in sorted(flown):
        if flown[n]["kind"] == "run" and flown[n]["saved"] is None:
            log.append("note: flown run step %d has no saved_at; it is placed between its neighbours (low confidence)" % n)
    markers = step_markers(flown, launches)
    got: Dict[int, List[Tuple[Attempt, str]]] = {}
    off: List[Attempt] = []
    for a in attempts:
        if not a.ended:
            log.append("note: %s Attempt started %s has no end line; counted to %s" % (a.pattern, _hms(a.start), _hms(a.end)))
        n, conf, why = assign(a, flown, markers)
        if n is None:
            off.append(a)
            log.append("off-sheet: %s Attempt %s-%s (%s); counted for the sheet and the Pattern only" %
                       (a.pattern, _hms(a.start), _hms(a.end), why))
            continue
        got.setdefault(n, []).append((a, conf))
        if conf != "high":
            log.append("%s confidence: %s Attempt %s-%s on step %d (%s)" %
                       (conf, a.pattern, _hms(a.start), _hms(a.end), n, why))

    rev = None
    out = _git(root, "log", "--diff-filter=A", "--format=%H", "--", "map/sheets/%s.yaml" % name)
    if out and out.split():
        rev = out.split()[-1]
    date = str(sheet.get("date") or name[:10])
    est_cache: Dict[str, Optional[int]] = {}

    def est(it):
        if it not in est_cache:
            txt = item_text(root, it, rev)
            est_cache[it] = _section_minutes(txt) if txt else None
            if est_cache[it] is None:
                log.append("warning: no `minutes:` found for %s; its estimated column is blank" % it)
        return est_cache[it]

    rows: List[Dict[str, str]] = []
    base = {"date": date, "sheet": name}
    # ---- sheet
    stamps = sitting_stamps(_stamps(results))
    dropped = len(_stamps(results)) - len(stamps)
    if dropped:
        log.append("note: %d saved_at stamp(s) far from the rest ignored for the wall time" % dropped)
    first = min([L.first for L in launches] + stamps[:1])
    last = max([L.last for L in launches] + stamps[-1:])
    flying = sum(a.end - a.start for a in attempts) / 60.0
    items = []
    for st in sheet["steps"]:
        for sv in st.get("serves") or []:
            if sv["item"] not in items:
                items.append(sv["item"])
    hands = [est(it) for it in items]
    hand = sum(h for h in hands if h is not None)
    planned = sum(1 for st in sheet["steps"] if st.get("new_launch"))
    wall = (last - first) / 60.0
    rows.append(dict(base, kind="sheet", attempts=str(len(attempts)), estimated_minutes=str(hand),
                     measured_minutes=_f(wall), flying_minutes=_f(flying), overhead_minutes=_f(wall - flying),
                     launches=str(len(launches)), planned_launches=str(planned),
                     run_steps=str(sum(1 for st in sheet["steps"] if st["kind"] == "run")), source="log",
                     confidence="high" if not off else "medium"))
    # ---- launches
    for L in launches:
        fl = sum(a.end - a.start for a in L.attempts) / 60.0
        if L.attempts:
            over = ((min(a.start for a in L.attempts) - L.first) + (L.last - max(a.end for a in L.attempts))) / 60.0
        else:
            over = (L.last - L.first) / 60.0
        rows.append(dict(base, kind="launch", launch=L.name, attempts=str(len(L.attempts)),
                         measured_minutes=_f((L.last - L.first) / 60.0), flying_minutes=_f(fl),
                         overhead_minutes=_f(over), source="log"))
    # ---- patterns
    for p in vocab:
        ats = [a for a in attempts if a.pattern == p]
        cyc = 0.0
        for a in ats:
            nxt = next((b for b in attempts if b.start > a.start and b.launch == a.launch), None)
            if nxt is not None and nxt.pattern == p and nxt.start - a.start <= CYCLE_CAP_S:
                cyc += nxt.start - a.start
            else:
                cyc += a.end - a.start
        rows.append(dict(base, kind="pattern", pattern=p, attempts=str(len(ats)),
                         flying_minutes=_f(sum(a.end - a.start for a in ats) / 60.0),
                         measured_minutes=_f(cyc / 60.0), minutes_per_attempt=_f(cyc / 60.0 / len(ats)), source="log"))
    # ---- steps (best effort)
    for n in sorted(flown):
        s = flown[n]
        if s["kind"] != "run":
            continue
        if not s["items"]:
            log.append("step %d: flown run step serves no Item; no step row" % n)
            continue
        ats = got.get(n, [])
        if ats:
            minutes = (max(a.end for a, _ in ats) - min(a.start for a, _ in ats)) / 60.0
            per, src = minutes / len(ats), "log"
            pat = "+".join(sorted({a.pattern for a, _ in ats}))
            conf = min((c for _, c in ats), key=lambda c: CONF_RANK[c])
            launch = "+".join(sorted({a.launch for a, _ in ats}))
        else:
            prev = _prev_saved(flown, n)
            if prev is None or s["saved"] is None:
                log.append("step %d: no Attempts and no pair of saved_at to difference; no step row" % n)
                continue
            minutes, per, src, pat, conf, launch = max(0.0, (s["saved"] - prev) / 60.0), None, "saved_at", "", "", ""
        for it in s["items"]:
            e = est(it)
            rows.append(dict(base, kind="step", step=str(n), item=it, pattern=pat, attempts=str(len(ats)),
                             step_items=str(len(s["items"])), estimated_minutes="" if e is None else str(e),
                             measured_minutes=_f(minutes), minutes_per_attempt=_f(per), source=src,
                             confidence=conf, launch=launch))
    return rows


def cmd_record(a) -> int:
    root, log = a.root, []
    if a.accept_borderline:
        print("note: --accept-borderline is no longer needed; ambiguous Attempts are recorded with a confidence")
    try:
        sheet, results = load_sheet(root, a.sheet)
    except SheetError as e:
        print("error: %s\nnothing written" % e, file=sys.stderr)
        return 2
    if not results.get("closed"):
        print("error: sheet %s is not closed (no `closed:` in its results file); close it in the map app or "
              "let the debrief flush and close it, then re-run\nnothing written" % a.sheet, file=sys.stderr)
        return 2
    if a.log:
        paths = list(a.log)
    else:
        stamps = sitting_stamps(_stamps(results))
        paths = find_logs(a.logdir, stamps[0] - 60, stamps[-1] + 60) if stamps else []
    launches = []
    for p in paths:
        L = parse_launch_log(p)
        if L is None:
            print("warning: %s has no timestamped line; not used" % p)
        else:
            launches.append(L)
    print("launch logs: %s" % (", ".join(L.path for L in launches) or "none found"))
    if not launches:
        print("error: no usable launch log overlaps the sheet's saved_at range in %s; pass --log <launch.log> "
              "(repeatable), or --logdir if the logs live elsewhere\nnothing written" % a.logdir, file=sys.stderr)
        return 2
    rows = build_rows(root, a.sheet, sheet, results, launches, log)
    for line in log:
        print(line)
    kept = [r for r in read_ledger(root) if r["sheet"] != a.sheet]
    write_ledger(root, kept + rows)
    print("recorded %d rows for %s (its earlier rows, if any, were replaced)" % (len(rows), a.sheet))
    for r in rows:
        if r["kind"] == "sheet":
            print("  sheet    wall %s min, %s launch(es) (%s planned), %s Attempts, flying %s min, hand-written %s min" %
                  (r["measured_minutes"], r["launches"], r["planned_launches"], r["attempts"], r["flying_minutes"],
                   r["estimated_minutes"]))
        elif r["kind"] == "launch":
            print("  launch   %s  %s min, %s Attempts, flying %s, overhead %s" %
                  (r["launch"], r["measured_minutes"], r["attempts"], r["flying_minutes"], r["overhead_minutes"]))
        elif r["kind"] == "pattern":
            print("  pattern  %-18s %s Attempts, flying %s min, %s min/Attempt with reloads" %
                  (r["pattern"], r["attempts"], r["flying_minutes"], r["minutes_per_attempt"]))
        else:
            print("  step %-3s %-9s %-18s attempts %-3s measured %6s min  est %-4s %-8s %s" % (
                r["step"], r["item"], r["pattern"] or "-", r["attempts"], r["measured_minutes"],
                r["estimated_minutes"] or "-", r["source"], r["confidence"] or "-"))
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
        print("%s x %d Attempts: %.1f min  (%.2f min/Attempt with reloads, %s; no launch overhead)" %
              (a.pattern, a.attempts, rate * a.attempts, rate, why))
        return 0
    print("error: give --pattern P --attempts N, or --item ID, or --sheet NAME", file=sys.stderr)
    return 2


def _item_figures(root, item, rev=None):
    """(hand-written minutes, attempts, pattern, text) for an Item; None parts when unknown."""
    txt = item_text(root, item, rev)
    if txt is None:
        return None, None, None, None
    n, pat = parse_attempts(txt)
    return _section_minutes(txt), n, pat, txt


def _estimate_item(a, rows) -> int:
    hand, n, pat, txt = _item_figures(a.root, a.item)
    if txt is None or hand is None:
        print("error: %s has no map file or no `minutes:` in a ## Sitting section" % a.item, file=sys.stderr)
        return 2
    if n:
        rate, k, why = rate_for(rows, pat)
        data = rate * n
        print("%s: hand-written %d min; data-based %.1f min for %d %s Attempts (%.2f min/Attempt, %s); ratio %.2f" %
              (a.item, hand, data, n, pat, rate, why, data / hand))
        print("note: the data-based figure is Attempt time with reloads only; other `do:` steps are not modelled.")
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
    rev = None
    out = _git(a.root, "log", "--diff-filter=A", "--format=%H", "--", "map/sheets/%s.yaml" % a.sheet)
    if out and out.split():
        rev = out.split()[-1]
    items, planned = [], sum(1 for st in sheet["steps"] if st.get("new_launch"))
    for st in sheet["steps"]:
        for sv in st.get("serves") or []:
            if sv["item"] not in items:
                items.append(sv["item"])
    hand = 0
    for it in items:
        h = _item_figures(a.root, it, rev)[0]
        if h is None:
            print("  %-9s no `minutes:` found; not counted" % it)
        else:
            hand += h
    hist = [r for r in sheet_history(rows) if r["sheet"] != a.sheet]       # never estimate a sheet from itself
    data, why = sheet_estimate(hist, hand, planned)
    if data is None:
        print("%s: hand-written %d min over %d Items and %d launch(es); no recorded sheet yet, so no data-based "
              "total (record a closed sheet with `record`)" % (a.sheet, hand, len(items), planned))
        return 0
    errs = [(e - _num(r, "measured_minutes")) / _num(r, "measured_minutes") for r, e in backtest(rows) if e is not None]
    tail = (", median |error| %.0f %% over %d back-tested sheet(s)" % (100 * _median([abs(x) for x in errs]), len(errs))
            if errs else "")
    print("%s: data-based %.0f min beside hand-written %d min (%s%s)" % (a.sheet, data, hand, why, tail))
    cross = launch_crosscheck(hist, planned)
    if planned and cross and not (1 / 1.5 <= data / cross <= 1.5):
        print("  note: the per-launch cross-check (%.0f min) differs by %.1fx; when the Items' `minutes:` are much "
              "higher than this sheet flies (do: lines omitted, long Items flown in part), trust the cross-check more"
              % (cross, max(data / cross, cross / data)))
    mine = [r for r in _kind(rows, "sheet") if r["sheet"] == a.sheet]
    if mine and _num(mine[0], "measured_minutes"):
        print("  recorded: %s min of wall time, so the data-based figure is %+.0f %% and hand-written %+.0f %%" %
              (mine[0]["measured_minutes"], 100 * (data / _num(mine[0], "measured_minutes") - 1),
               100 * (hand / _num(mine[0], "measured_minutes") - 1)))
    return 0


# ----------------------------------------------------------------------------- report
def cmd_report(a) -> int:
    rows = read_ledger(a.root)
    rates = pattern_rates(rows)
    pats = {}
    for r in _kind(rows, "pattern"):
        pats.setdefault(r["pattern"], []).append(r)
    print("ledger %s: %d rows, %d sheet(s), %d launch(es), %d Pattern row(s), %d step row(s)" %
          (LEDGER, len(rows), len(_kind(rows, "sheet")), len(_kind(rows, "launch")), len(_kind(rows, "pattern")),
           len(_kind(rows, "step"))))
    print("%-22s %6s %9s %12s %16s" % ("Pattern", "sheets", "attempts", "flying min", "median min/Att"))
    for p in sorted(rates):
        pr = pats.get(p, [])
        print("%-22s %6d %9s %12s %16s" % (p, len(rates[p]), sum(int(r["attempts"]) for r in pr) if pr else "-",
                                          _f(sum(_num(r, "flying_minutes") or 0 for r in pr), 1) if pr else "-",
                                          _f(_median(rates[p]))))
    ov = [_num(r, "overhead_minutes") for r in _kind(rows, "launch")]
    du = [_num(r, "measured_minutes") for r in _kind(rows, "launch")]
    if ov:
        print("launch: median overhead %s min over %d launch(es); median duration %s min over %d" %
              (_f(_median(ov), 1), len([x for x in ov if x is not None]), _f(_median(du), 1),
               len([x for x in du if x is not None])))
    bt = backtest(rows)
    if bt:
        print("%-22s %8s %6s %8s %11s %11s %10s" % ("sheet", "launches", "wall", "hand", "data-based", "data err", "hand err"))
        for r, e in bt:
            w, h = _num(r, "measured_minutes"), _num(r, "estimated_minutes")
            print("%-22s %8s %6.0f %8.0f %11s %11s %+9.0f%%" % (
                r["sheet"], r["planned_launches"], w, h, "-" if e is None else "%.0f" % e,
                "-" if e is None else "%+.0f%%" % (100 * (e / w - 1)), 100 * (h / w - 1)))
        hist = sheet_history(rows)
        nxt, _ = sheet_estimate(hist, 1.0, 1)
        if nxt is not None:
            print("next sheet: data-based = hand-written x %.2f (median wall/hand-written over %d sheet(s))" %
                  (nxt, len(hist)))
    o = overall_ratio(rows)
    if o:
        print("Items: median measured/estimated %.2f over %d Item(s) (step rows, best effort)" % o)
    return 0


# ----------------------------------------------------------------------------- main
def main(argv=None) -> int:
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--root", default=repo_root_default(), help="repo root (ledger, map/, sheets)")
    common.add_argument("--logdir", default=os.path.expanduser("~/.ros/log"), help="ROS log directory")
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("record", parents=[common], help="measure a closed sheet and write its rows")
    r.add_argument("sheet")
    r.add_argument("--log", action="append", help="launch.log (repeatable); default: found by time")
    r.add_argument("--accept-borderline", action="store_true", help=argparse.SUPPRESS)
    e = sub.add_parser("estimate", parents=[common], help="data-based estimate")
    e.add_argument("--pattern")
    e.add_argument("--attempts", type=int)
    e.add_argument("--item")
    e.add_argument("--sheet")
    sub.add_parser("report", parents=[common], help="per-Pattern table, launches and per-sheet errors")
    a = ap.parse_args(argv)
    return {"record": cmd_record, "estimate": cmd_estimate, "report": cmd_report}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
