"""Delivery stall -> Hand STOP -> refusal -> walk-away -> MAX_DEVIATION guard -> E-STOP, replayed offline.

The chain (FW 53, emit lead 0): the host delivers one setpoint frame late (the bridge's newest-only
:5557 drain then forwards a successor stamped 50 ms on, one stamp skipped) -> the can-bridge Hand lane
runs out of cover (50 ms + 20 ms grace; a C1 stop at 64 ms when the Hand moves up faster than 50 rev/s)
-> hold latched, the following frames are refused as discontinuous -> the host plan walks away -> the
Hand MAX_DEVIATION guard (2.5 rev) reads the newest REFUSED frame's u0 against the held encoder -> the
10 Hz fault task latches an E-STOP.  No host hold lands within ~60-100 ms of the STOP = a lost Attempt.

Two back ends replay the SAME event schedule (build_events) and report the same fields (`Result`):

  * run_twin   - the Python twin (tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py)
                 plus the two MODEL PIECES below that stand in for what the twin lacks;
  * run_native - the REAL leg_interp.cpp + fault_machine.cpp host-compiled behind the fake HAL
                 (tests/firmware/native/stall_chain.cpp, built by tests/firmware/native/build.py) on one
                 fake clock.  THE NATIVE BUILD IS GROUND TRUTH; the twin back end exists for speed and
                 for the sweeps, and is cross-checked against the native one.

MODEL PIECES (delete each when the twin grows the real thing; both are native in run_native):
  * FAULT_TASK_MODEL  - the 10 Hz fault task (fault_machine.cpp ~611-650): latch MAX_DEVIATION when the
                        exceed-tick counter rose since the last poll and the lane is active.
  * ENCODER_FRESHNESS_MODEL - HAND_DEV_FRESH_US (30 ms): the plant here reports an encoder 4 ms old
                        every tick, so the gate is always open; the twin has no such gate.

Deterministic: no wall clock, no RNG.  Plant: the encoder is the interpolated command ENC_LAG_US ago.
Parameters: delay (ms), stall-start phase (`phase` + `off_us`), emit lead (0/1 Knots), drain policy
('newest' | 'all'), host-hold latency H (ms or None), stroke.  Run `python tools/probes/stall_chain_probe.py
--help`.  Outputs go to temp/probes/ (timestamped CSV).  Underpins tests/firmware/test_stall_stop_guard_chain.py
and the measurements in its docstrings.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import os
import subprocess
import sys
import time
from typing import Callable, List, Optional, Tuple

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools", "probes", "teensy_link_profiling", "hermite_xref"))
import teensy_interp as ti  # noqa: E402

T_US = 25_000                 # one Knot
TICK = 2_000                  # 500 Hz interpolator tick
T0 = 1_000_000_000            # stamp of Knot 0 (bridge wall == mono)
L0 = 2_000                    # nominal arrival: 2 ms after the stamp at lead 0
ENC_LAG_US = 4_000
POLL_US = 100_000             # 10 Hz fault task
GUARD_REV = 2.5


# ── strokes ────────────────────────────────────────────────────────────────────────────────────
def _q(u):
    return 10 * u**3 - 15 * u**4 + 6 * u**5, 30 * u**2 - 60 * u**3 + 30 * u**4


class QuinticStroke:
    """Synthetic stroke: up 1 -> 9 rev in 0.25 s (peak 60 rev/s), dwell 0.15 s, down 9 -> 1 in 0.5 s
    (peak 30 rev/s), starting at TS."""
    TS, P_LO, P_HI, UP_T, DWELL, DN_T = 0.2, 1.0, 9.0, 0.25, 0.15, 0.5
    # stroke-phase -> time of the planned STOP (s from t=0 of the plan)
    PHASES = {"peak_up": 0.2 + 0.125, "top_slow": 0.2 + 0.235, "down": 0.2 + 0.25 + 0.15 + 0.25}
    start = 1.0

    def plan(self, t: float) -> Tuple[float, float]:
        t -= self.TS
        D = self.P_HI - self.P_LO
        if t <= 0:
            return self.P_LO, 0.0
        if t < self.UP_T:
            s, ds = _q(t / self.UP_T)
            return self.P_LO + D * s, D * ds / self.UP_T
        if t < self.UP_T + self.DWELL:
            return self.P_HI, 0.0
        t2 = t - self.UP_T - self.DWELL
        if t2 < self.DN_T:
            s, ds = _q(t2 / self.DN_T)
            return self.P_HI - D * s, -D * ds / self.DN_T
        return self.P_LO, 0.0


def cruise_stroke(v: float, p0: float = 0.3, ramp_s: float = 0.04) -> Callable[[float], Tuple[float, float]]:
    """Constant-speed cruise (rev/s; v<0 mirrors about 10 rev) after a quintic velocity ramp."""
    def f(t):
        t -= QuinticStroke.TS
        if t <= 0:
            return p0, 0.0
        if t < ramp_s:
            u = t / ramp_s
            s, _ = _q(u)
            return p0 + v * ramp_s * (2.5 * u**4 - 3 * u**5 + u**6), v * s
        return p0 + v * ramp_s * 0.5 + v * (t - ramp_s), v
    if v >= 0:
        return f
    g = cruise_stroke(-v, p0, ramp_s)
    return lambda t: (10.0 - (g(t)[0] - p0), -g(t)[1])


def frame_for_stop(target_s: float) -> int:
    """Index j of the frame whose nominal-arrival stall puts the (lead 0) STOP at ~target_s."""
    return int(round((target_s - 0.070) / 0.025)) + 1


# ── event schedule (shared by both back ends) ──────────────────────────────────────────────────
Frame = Tuple[int, int]       # (arrival_us, k)


def build_events(j: int, delay_us: int, lead: int, off_us: int = 0, drain: str = "newest",
                 pre: int = 8, post: int = 40) -> List[Frame]:
    """Frames k0..j+post, frame k stamped T0+k*T_US and arriving at stamp - lead*T_US + L0.  Frames whose
    arrival falls in [ts, ts+delay) are held back by the stall (ts = A(j)+off) and delivered at its end:
    drain 'newest' delivers only the last held one (the bridge's recv_latest), 'all' delivers every one
    in order.  delay 0 = no stall."""
    A = lambda k: T0 + k * T_US - lead * T_US + L0
    ts = A(j) + off_us
    te = ts + delay_us
    ev: List[Frame] = []
    held: List[int] = []
    for k in range(max(0, j - pre), j + post):
        a = A(k)
        if delay_us > 0 and ts <= a < te:
            held.append(k)
        else:
            ev.append((a, k))
    if held:
        ev.extend([(te, held[-1])] if drain == "newest" else [(te, k) for k in held])
    ev.sort(key=lambda e: (e[0], e[1]))
    return ev


def frame_knots(plan, k: int):
    P = [plan(m * 0.025)[0] for m in (k, k + 1, k + 2)]
    V = [plan(m * 0.025)[1] for m in (k, k + 1, k + 2)]
    return T0 + k * T_US, P, V


@dataclasses.dataclass
class Result:
    stop: bool = False
    c1: bool = False
    t_stop_us: Optional[int] = None
    v_stop: Optional[float] = None
    refused: int = 0                 # refusals after the STOP
    t_exceed_ms: Optional[float] = None   # STOP -> first counted exceed tick
    t_latch_ms: Optional[float] = None    # STOP -> the 10 Hz task's MAX_DEVIATION latch
    latched: bool = False
    dev_max: float = 0.0
    resumed: bool = False            # STOP, then playing again with no hold latch
    succ_late_ms: Optional[float] = None  # successor arrival minus (playing stamp + cover + grace)
    succ_gap_ms: Optional[float] = None   # successor stamp minus playing stamp


def _succ(ev: List[Frame], t_stop: int, plan_stamp: Callable[[int], int]):
    """(late_ms, gap_ms) of the first frame delivered AFTER the stop's playing frame, from the events alone."""
    playing = max((k for a, k in ev if a <= t_stop), default=None)
    if playing is None:
        return None, None
    Sp = plan_stamp(playing)
    for a, k in ev:
        if plan_stamp(k) > Sp:
            return (a - (Sp + ti.SCHED_EXHAUST_HAND_US)) / 1000.0, (plan_stamp(k) - Sp) / 1000.0
    return None, None


# ── twin back end ──────────────────────────────────────────────────────────────────────────────
def run_twin(ev: List[Frame], plan, hold_us: Optional[int] = None, end_us: Optional[int] = None) -> Result:
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    r = Result()
    now = ev[0][0] - ev[0][0] % TICK + TICK
    ei = 0
    fb, fbv = plan((ev[0][1]) * 0.025)[0], 0.0
    hist: List[Tuple[int, float, float]] = []
    over_prev = poll_prev = 0
    poll_next = (now // POLL_US + 1) * POLL_US
    hold_pos = None
    t_end = end_us or ev[-1][0] + 450_000
    t_stop = None
    t_exceed = t_latch = None
    while now < t_end:
        while ei < len(ev) and ev[ei][0] <= now:
            a, k = ev[ei]
            ei += 1
            stamp, P, V = frame_knots(plan, k)
            if hold_us is not None and t_stop is not None and a >= t_stop + hold_us:
                if hold_pos is None:
                    hold_pos = it.hand_raw_pos
                P, V = [hold_pos] * 3, [0.0] * 3
            L = lambda x: [0.0] * 6 + [x]
            it.sched_on_setpoint(stamp, a, L(P[0]), L(P[1]), L(P[2]), L(V[0]), L(V[1]), L(V[2]), has_hand=True)
        s0, c0, f0 = it.sched_stops, it.sched_hand_c1_stops, it.sched_refused
        it.tick(now / 1e6, [0.0] * 6)
        out = it.tick_hand(now / 1e6, fb_rev=fb, fb_vel_rps=fbv, age_s=0.002)   # ENCODER_FRESHNESS_MODEL: age 2 ms
        if it.sched_stops != s0 and t_stop is None:
            t_stop = now
            r.stop, r.c1, r.v_stop = True, it.sched_hand_c1_stops != c0, it.hand_raw_vel
            over_prev = it.hand_dev_over_ticks
        if out is not None:
            hist.append((now, it.hand_raw_pos, it.hand_raw_vel))
            while len(hist) > 1 and hist[1][0] <= now - ENC_LAG_US:
                hist.pop(0)
            fb, fbv = hist[0][1], hist[0][2]
        if t_stop is not None and t_latch is None:     # after the E-STOP the real output is disabled: nothing is refused
            r.refused += it.sched_refused - f0
            if t_exceed is None and it.hand_dev_over_ticks > over_prev:
                t_exceed = now
        if now >= poll_next:                 # FAULT_TASK_MODEL (fault_machine.cpp ~611-650)
            if it.hand_dev_over_ticks > poll_prev and it.hand_active and t_latch is None and t_stop is not None:
                t_latch = now
            poll_prev = it.hand_dev_over_ticks
            poll_next += POLL_US
        now += TICK
    r.t_stop_us = t_stop
    r.dev_max = it.hand_dev_max
    r.resumed = r.stop and t_latch is None and not it._sg[1].latched and it.sched_phase(1) == 1
    if t_stop is not None:
        r.t_exceed_ms = None if t_exceed is None else (t_exceed - t_stop) / 1000.0
        r.t_latch_ms = None if t_latch is None else (t_latch - t_stop) / 1000.0
        r.latched = t_latch is not None
        r.succ_late_ms, r.succ_gap_ms = _succ(ev, t_stop, lambda k: T0 + k * T_US)
    return r


# ── native back end ────────────────────────────────────────────────────────────────────────────
def native_binary() -> str:
    if os.environ.get("STALL_CHAIN_BIN"):          # iterate on stall_chain.cpp without the full native rebuild
        return os.environ["STALL_CHAIN_BIN"]
    import importlib.util
    spec = importlib.util.spec_from_file_location("cb_native_build", os.path.join(REPO, "tests", "firmware", "native", "build.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    if not mod.have_gpp():
        raise RuntimeError("g++ not available")
    return str(mod.build_all()["stall_chain"])


def run_native(ev: List[Frame], plan, hold_us: Optional[int] = None, end_us: Optional[int] = None,
               binary: Optional[str] = None) -> Result:
    binary = binary or native_binary()
    enc0 = plan(ev[0][1] * 0.025)[0]
    lines = ["%d %.9f %d" % (-1 if hold_us is None else hold_us, enc0, end_us or ev[-1][0] + 450_000)]
    for a, k in ev:
        stamp, P, V = frame_knots(plan, k)
        lines.append("%d %d %s %s" % (a, stamp, " ".join("%.9f" % x for x in P), " ".join("%.9f" % x for x in V)))
    out = subprocess.run([binary], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout
    d = dict(l.split("=") for l in out.split())
    r = Result(stop=d["stop"] == "1", c1=d["c1"] == "1", v_stop=float(d["v_stop"]), refused=int(d["refused_after_stop"]),
               dev_max=float(d["dev_max"]), latched=d["latched"] == "1")
    r.resumed = r.stop and not r.latched and d["hold_latched"] == "0" and d["phase"] == "1"
    if r.stop:
        ts = int(d["t_stop_us"])
        r.t_stop_us = ts
        r.t_exceed_ms = (int(d["t_exceed_us"]) - ts) / 1000.0 if d["exceed"] == "1" else None
        r.t_latch_ms = (int(d["t_latch_us"]) - ts) / 1000.0 if r.latched else None
        r.succ_late_ms, r.succ_gap_ms = _succ(ev, ts, lambda k: T0 + k * T_US)
    return r


def run(j: int, delay_ms: float, lead: int = 0, off_us: int = 0, drain: str = "newest",
        hold_ms: Optional[float] = None, stroke=None, backend: str = "twin", horizon_ms: float = 450.0,
        **kw) -> Result:
    stroke = stroke or QuinticStroke()
    plan = stroke.plan if hasattr(stroke, "plan") else stroke
    ev = build_events(j, int(round(delay_ms * 1000)), lead, off_us, drain)
    hold = None if hold_ms is None else int(round(hold_ms * 1000))
    # the run ends `horizon_ms` after the stall ends (NOT after the last frame: the stream's own end is a STOP)
    end_us = T0 + j * T_US - lead * T_US + L0 + off_us + int(round(delay_ms * 1000)) + int(horizon_ms * 1000)
    return (run_native if backend == "native" else run_twin)(ev, plan, hold, end_us, **kw)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--phase", default="peak_up", choices=list(QuinticStroke.PHASES))
    ap.add_argument("--delays", default="30:80:2", help="start:stop:step ms")
    ap.add_argument("--off-ms", type=float, default=0.0, help="stall-start offset after the nominal arrival")
    ap.add_argument("--lead", type=int, default=0, choices=(0, 1))
    ap.add_argument("--drain", default="newest", choices=("newest", "all"))
    ap.add_argument("--hold-ms", type=float, default=None, help="host hold latency H after the STOP (None = no hold)")
    ap.add_argument("--backend", default="twin", choices=("twin", "native"))
    a = ap.parse_args(argv)
    lo, hi, st = (float(x) for x in a.delays.split(":"))
    j = frame_for_stop(QuinticStroke.PHASES[a.phase])
    rows = []
    d = lo
    while d < hi:
        r = run(j, d, a.lead, int(a.off_ms * 1000), a.drain, a.hold_ms, backend=a.backend)
        rows.append(dict(delay_ms=d, **dataclasses.asdict(r)))
        d += st
    os.makedirs(os.path.join(REPO, "temp", "probes"), exist_ok=True)
    path = os.path.join(REPO, "temp", "probes", "stall_chain_%s_%s.csv" % (a.backend, time.strftime("%Y%m%d_%H%M%S")))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print("D=%4.0f stop=%d %s ref=%d exc=%s latch=%s res=%d" % (r["delay_ms"], r["stop"], "C1" if r["c1"] else "C2", r["refused"], r["t_exceed_ms"], r["t_latch_ms"], r["resumed"]))
    print("->", path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
