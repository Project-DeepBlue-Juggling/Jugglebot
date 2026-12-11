"""Delivery stall -> Hand STOP -> refusal -> walk-away -> MAX_DEVIATION guard -> E-STOP, replayed offline.

The chain (FW 53, emit lead 0): the host delivers one setpoint frame late (the bridge's newest-only
:5557 drain then forwards a successor stamped 50 ms on, one stamp skipped) -> the can-bridge Hand lane
runs out of cover (50 ms + 20 ms grace; a C1 stop at 64 ms when the Hand moves up faster than 50 rev/s)
-> hold latched, the following frames are refused as discontinuous -> the host plan walks away -> the
Hand MAX_DEVIATION guard (2.5 rev) reads the newest REFUSED frame's u0 against the held encoder -> the
10 Hz fault task latches an E-STOP.  No host hold lands within ~60-100 ms of the STOP = a lost Attempt.

FW 56 (the stall work, formerly called FW 54) (PROTOCOL 15): a frame carries N = `nk` (3..7) Knots 25 ms apart, the first C = `ck` committed;
exhaustion is (N-1)T + grace, a successor inside (C-1)T + grace of the playing frame's stamp is
promoted as before, one past it must pass the RESUME tolerances or the Hand stops at once (an
"immediate" stop, Result.immediate).  N/C default to 3/3, which is FW 53's behaviour bit for bit.
`install` models the planner changing the TENTATIVE Knots mid-stall: an Install at plan time
`at_s` changes every Knot at plan time >= at_s + C*T for frames stamped at or after at_s (the
first C Knots seen at the install are immutable; frames already stamped keep the old plan).

Two back ends replay the SAME event schedule (build_events) and report the same fields (`Result`):

  * run_twin   - the Python twin (tools/probes/teensy_link_profiling/hermite_xref/teensy_interp.py),
                 which since FW 56 carries the 10 Hz fault-task latch (`fault_task_step`) and the 30 ms
                 encoder-freshness gate (HAND_DEV_FRESH_S) itself;
  * run_native - the REAL leg_interp.cpp + fault_machine.cpp host-compiled behind the fake HAL
                 (tests/firmware/native/stall_chain.cpp, built by tests/firmware/native/build.py) on one
                 fake clock.  THE NATIVE BUILD IS GROUND TRUTH; the twin back end exists for speed and
                 for the sweeps, and is cross-checked against the native one.

Deterministic: no wall clock, no RNG.  Plant: the encoder is the interpolated command ENC_LAG_US ago, reported
with an age of ENC_AGE_S (2 ms) every tick, so the freshness gate is always open.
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
ENC_AGE_S = 0.002             # the plant reports the encoder 2 ms old every tick (the freshness gate stays open)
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


@dataclasses.dataclass
class Install:
    """A planner install landing at plan time `at_s` (seconds from T0): Knots at plan time >=
    at_s + C*T of every frame stamped at or after at_s follow `fn` (a plan callable) instead."""
    at_s: float
    fn: Callable[[float], Tuple[float, float]]


def diverging(plan, tau0_s: float, d_rev: float = 2.0, scale_s: float = 0.03):
    """A second stroke: `plan` until tau0_s, then plan + d_rev * ((t - tau0)/scale)^2 (C1 at the join;
    past the 0.05 rev / 8 rev/s RESUME tolerances ~4 ms after the join)."""
    def f(t):
        p, v = plan(t)
        if t <= tau0_s:
            return p, v
        x = (t - tau0_s) / scale_s
        return p + d_rev * x * x, v + 2.0 * d_rev * x / scale_s
    return f


def frame_knots(plan, k: int, nk: int = 3, ck: int = 3, install: Optional[Install] = None):
    """Frame k: stamp and its nk Knots (position, velocity) from the plan at (k+m)*25 ms."""
    P, V = [], []
    for m in range(nk):
        t = (k + m) * 0.025
        fn = plan
        if install is not None and k * 0.025 >= install.at_s - 1e-12 and t >= install.at_s + ck * 0.025 - 1e-12:
            fn = install.fn
        p, v = fn(t)
        P.append(p)
        V.append(v)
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
    hold_latched: bool = False       # the group's refusal latch (HeartbeatT2J bit 15) was set at some tick after the STOP
    immediate: bool = False          # the STOP was an I-FW-20 tentative-region refusal, not an exhaustion
    tent_refused: int = 0
    promo_step: int = 0


def _succ(ev: List[Frame], t_stop: int, plan_stamp: Callable[[int], int], nk: int = 3):
    """(late_ms, gap_ms) of the first frame delivered AFTER the stop's playing frame, from the events alone."""
    playing = max((k for a, k in ev if a <= t_stop), default=None)
    if playing is None:
        return None, None
    Sp = plan_stamp(playing)
    for a, k in ev:
        if plan_stamp(k) > Sp:
            return (a - (Sp + ti.sched_exhaust_us(ti.HAND_AXIS, nk))) / 1000.0, (plan_stamp(k) - Sp) / 1000.0
    return None, None


# ── twin back end ──────────────────────────────────────────────────────────────────────────────
def run_twin(ev: List[Frame], plan, hold_us: Optional[int] = None, end_us: Optional[int] = None,
             nk: int = 3, ck: int = 3, install: Optional[Install] = None) -> Result:
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    r = Result()
    now = ev[0][0] - ev[0][0] % TICK + TICK
    ei = 0
    fb, fbv = plan((ev[0][1]) * 0.025)[0], 0.0
    hist: List[Tuple[int, float, float]] = []
    over_prev = 0
    poll_next = (now // POLL_US + 1) * POLL_US
    hold_pos = None
    t_end = end_us or ev[-1][0] + 450_000
    t_stop = None
    t_exceed = t_latch = None
    g = it._sg[1]
    while now < t_end:
        while ei < len(ev) and ev[ei][0] <= now:
            a, k = ev[ei]
            ei += 1
            stamp, P, V = frame_knots(plan, k, nk, ck, install)
            if hold_us is not None and t_stop is not None and a >= t_stop + hold_us:
                if hold_pos is None:
                    hold_pos = it.hand_raw_pos
                P, V = [hold_pos] * nk, [0.0] * nk
            L = lambda x: [0.0] * 6 + [x]
            it.sched_on_setpoint(stamp, a, L(P[0]), L(P[1]), L(P[2]), L(V[0]), L(V[1]), L(V[2]), has_hand=True,
                                 frame_knots=nk, committed_knots=ck,
                                 knots_u=[L(x) for x in P[3:]], knots_v=[L(x) for x in V[3:]])
        s0, f0, tr0 = it.sched_stops, it.sched_refused, g.tent_refused
        it.tick(now / 1e6, [0.0] * 6)
        out = it.tick_hand(now / 1e6, fb_rev=fb, fb_vel_rps=fbv, age_s=ENC_AGE_S)
        # the STOP is an exhaustion, a tentative-region refusal, or (a zero-duration stop at rest passes
        # through STOP -> HOLD inside one tick) the STOP phase itself
        if t_stop is None and (it.sched_stops != s0 or g.tent_refused != tr0 or it.sched_phase(1) == 2):
            t_stop = now
            r.stop, r.c1, r.v_stop = True, g.c1_stop, it.hand_raw_vel
            r.immediate = it.sched_stops == s0
            over_prev = it.hand_dev_over_ticks
        if out is not None:
            hist.append((now, out[0], out[1]))      # the plant follows the TRANSMITTED target (post lead + stroke clamps), as the native build's HAL does
            while len(hist) > 1 and hist[1][0] <= now - ENC_LAG_US:
                hist.pop(0)
            fb, fbv = hist[0][1], hist[0][2]
        if t_stop is not None and g.latched:
            r.hold_latched = True
        if t_stop is not None:   # the latched E-STOP closes the output gate (sched_out_en): nothing is refused after
            r.refused += it.sched_refused - f0
            if t_exceed is None and it.hand_dev_over_ticks > over_prev:
                t_exceed = now
        if now >= poll_next:
            if it.fault_task_step() and t_latch is None:
                t_latch = now
            poll_next += POLL_US
        now += TICK
    r.t_stop_us = t_stop
    r.dev_max = it.hand_dev_max
    r.tent_refused, r.promo_step = g.tent_refused, g.promo_step
    r.resumed = r.stop and t_latch is None and not g.latched and it.sched_phase(1) == 1
    if t_stop is not None:
        r.t_exceed_ms = None if t_exceed is None else (t_exceed - t_stop) / 1000.0
        r.t_latch_ms = None if t_latch is None else (t_latch - t_stop) / 1000.0
        r.latched = t_latch is not None
        r.succ_late_ms, r.succ_gap_ms = _succ(ev, t_stop, lambda k: T0 + k * T_US, nk)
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
               nk: int = 3, ck: int = 3, install: Optional[Install] = None, binary: Optional[str] = None) -> Result:
    binary = binary or native_binary()
    enc0 = plan(ev[0][1] * 0.025)[0]
    lines = ["%d %.9f %d %d %d" % (-1 if hold_us is None else hold_us, enc0, end_us or ev[-1][0] + 450_000, nk, ck)]
    for a, k in ev:
        stamp, P, V = frame_knots(plan, k, nk, ck, install)
        lines.append("%d %d %s %s" % (a, stamp, " ".join("%.9f" % x for x in P), " ".join("%.9f" % x for x in V)))
    out = subprocess.run([binary], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout
    d = dict(l.split("=") for l in out.split())
    r = Result(stop=d["stop"] == "1", c1=d["c1"] == "1", v_stop=float(d["v_stop"]), refused=int(d["refused_after_stop"]),
               dev_max=float(d["dev_max"]), latched=d["latched"] == "1", immediate=d["immediate"] == "1",
               tent_refused=int(d["tent_refused"]), promo_step=int(d["promo_step"]))
    r.hold_latched = d["ever_latched"] == "1"
    r.resumed = r.stop and not r.latched and d["hold_latched"] == "0" and d["phase"] == "1"
    if r.stop:
        ts = int(d["t_stop_us"])
        r.t_stop_us = ts
        r.t_exceed_ms = (int(d["t_exceed_us"]) - ts) / 1000.0 if d["exceed"] == "1" else None
        r.t_latch_ms = (int(d["t_latch_us"]) - ts) / 1000.0 if r.latched else None
        r.succ_late_ms, r.succ_gap_ms = _succ(ev, ts, lambda k: T0 + k * T_US, nk)
    return r


def make_install(plan, j: int, lead: int, off_us: int, install_ms: Optional[float], ck: int,
                 install_tau_k: int = 0) -> Optional[Install]:
    """The Install landing `install_ms` after the stall starts (the stall starts at frame j's nominal arrival
    + off), diverging from Knot (install + ck [+ install_tau_k]) onward.  None when install_ms is None."""
    if install_ms is None:
        return None
    at_s = (j * T_US - lead * T_US + L0 + off_us) * 1e-6 + install_ms * 1e-3
    return Install(at_s, diverging(plan, at_s + (ck + install_tau_k) * 0.025))


def run(j: int, delay_ms: float, lead: int = 0, off_us: int = 0, drain: str = "newest",
        hold_ms: Optional[float] = None, stroke=None, backend: str = "twin", horizon_ms: float = 450.0,
        nk: int = 3, ck: int = 3, install_ms: Optional[float] = None, install_tau_k: int = 0,
        **kw) -> Result:
    stroke = stroke or QuinticStroke()
    plan = stroke.plan if hasattr(stroke, "plan") else stroke
    ev = build_events(j, int(round(delay_ms * 1000)), lead, off_us, drain)
    install = make_install(plan, j, lead, off_us, install_ms, ck, install_tau_k)
    hold = None if hold_ms is None else int(round(hold_ms * 1000))
    # the run ends `horizon_ms` after the stall ends (NOT after the last frame: the stream's own end is a STOP)
    end_us = T0 + j * T_US - lead * T_US + L0 + off_us + int(round(delay_ms * 1000)) + int(horizon_ms * 1000)
    return (run_native if backend == "native" else run_twin)(ev, plan, hold, end_us, nk=nk, ck=ck, install=install, **kw)


# ── closed loop: the forwarder's hold logic (teensy_link.stream_hold, U7 / I-STREAM-2) vs the twin ──
# The forwarder receives emitter frame k at its stamp + FWD_RX_US (lead 0) and its sends reach the lane
# LINK_US later, so a frame on time reaches the lane at stamp + L0, as above.  The twin's lane-group
# edges become STOP_EVENT records (the FW 56 net task's edge detector) delivered EV_US after the ISR
# tick, with copies at +2 and +5 ms (all three dropped when `lose_events`).
FWD_RX_US = 1_000
LINK_US = 1_000
EV_US = 2_000


@dataclasses.dataclass
class CLResult:
    stop: bool = False
    c1: bool = False
    kind: Optional[str] = None
    t_stop_us: Optional[int] = None
    latched: bool = False            # the 10 Hz fault task latched the MAX_DEVIATION E-STOP
    ever_latched: bool = False       # the Hand group's refusal latch was set at some tick after the STOP
    exceed_after_stop: int = 0       # hand_dev_over_ticks gained after the STOP
    dev_max: float = 0.0             # the guard's own worst |deviation| over the run (rev)
    dev_after_stop: float = 0.0      # worst |deviation| after the STOP (rev)
    final_p: Optional[float] = None  # the stop's final position (rev)
    hold_err: Optional[float] = None # |commanded Hand position at the end - final_p|
    hold_frames: int = 0
    withheld: int = 0
    moving_after_event: int = 0      # frames sent after the forwarder knew of the stop whose Hand Knots move
    ev_to_first_send_ms: Optional[float] = None   # forwarder learns of the stop -> its next datagram
    first_send_after_event_is_hold: Optional[bool] = None
    resumed: bool = False
    end_phase: int = 0
    sent: list = dataclasses.field(default_factory=list)   # (lane_arrival_us, stamp, P, V) for the native replay
    tent_refused: int = 0            # the stroke group's I-FW-20 tentative-region refusals
    promo_step: int = 0              # the stroke group's promotions that stepped (the twin's own counter)
    predicted: int = 0               # the forwarder's predicted-exhaustion activations
    max_rate: float = 0.0            # worst |du0| between consecutive sent frames / max(arrival gap, T), rev/s
    pump_rejected: int = 0           # frames the pump's per-step rate gate refused (only with pump_gate)


def _sp_from_frame(stamp, P, V, nk, ck, group: int = 1):
    """group 1: the plan on the Hand (legs at 0); group 0: the plan on all six Legs (Hand at 0)."""
    from teensy_link.protocol import Setpoint
    L = ((lambda x: (0.0,) * 6 + (float(x),)) if group == 1 else (lambda x: (float(x),) * 6 + (0.0,)))
    z = (0.0,) * 7
    kw = {}
    for k in range(7):
        kw["u%d" % k] = L(P[k]) if k < nk else z
        kw["v%d" % k] = L(V[k]) if k < nk else z
    return Setpoint(flags=0x3F, t_origin_us=int(stamp), frame_knots=nk, committed_knots=ck, **kw)


class _EdgeDetector:
    """The FW 56 net task's per-group edge detector, on the twin's lane state after each tick."""

    def __init__(self, it):
        self.it = it
        self.seq = 0
        self.prev = {g: (it._sg[g].active, it._sg[g].phase, it._sg[g].latched, it._sg[g].tent_refused) for g in (0, 1)}

    def step(self, now):
        from teensy_link.stop_event import StopEventRecord
        import udp_protocol as gen
        K, F = gen.StopEventKind, gen.StopEventFlags
        out = []
        for gi in (0, 1):
            g = self.it._sg[gi]
            pa, pp, pl, pt = self.prev[gi]
            kind = None
            stopped = g.active and g.phase != ti.SCHED_PLAY
            if stopped and (not pa or pp == ti.SCHED_PLAY):
                kind = K.TENT_REFUSAL_STOP if g.tent_refused != pt else (K.C1_STOP if g.c1_stop else K.C2_STOP)
            elif stopped and g.latched and not pl:
                kind = K.REFUSAL
            elif pa and pp != ti.SCHED_PLAY and g.active and g.phase == ti.SCHED_PLAY:
                kind = K.RESUME
            self.prev[gi] = (g.active, g.phase, g.latched, g.tent_refused)
            if kind is None:
                continue
            axes = range(g.first, g.last)
            ep, ev_, ea = [0.0] * 7, [0.0] * 7, [0.0] * 7
            fin = [0.0] * 7
            in_hold = g.phase == ti.SCHED_HOLD or kind == K.RESUME and pp == ti.SCHED_HOLD
            D = 0.0 if in_hold else g.stop_D
            for i in axes:
                if in_hold or kind == K.RESUME:
                    ep[i] = fin[i] = g.P[0][i] if kind == K.RESUME else g.ep[i]
                else:
                    ep[i], ev_[i], ea[i] = g.ep[i], g.ev[i], g.ea[i]
                    fin[i] = (ti.hand_c1_stop_eval(ep[i], ev_[i], ti.STREAM_STOP_HAND_ACCEL_RPS2, ti.STREAM_STOP_HAND_JERK_RPS3, D)[0]
                              if g.c1_stop else ti.stop_eval(ep[i], ev_[i], ea[i], D, D)[0])
            flags = (F.LATCHED if g.latched else 0) | F.OUTPUT_ENABLED | F.TIME_SYNCED
            flags |= (F.C1_CURVE if (g.c1_stop and not in_hold) else 0) | (F.IN_HOLD if in_hold else 0)
            self.seq += 1
            out.append(StopEventRecord(
                ev_seq=self.seq, group=gi, kind=kind, flags=int(flags), repeat=0, entry_wall_us=int(g.t0_us),
                entry_mono_us=int(g.t0_us), isr_mono_us=now, tx_mono_us=now, stop_d_s=float(D),
                play_t_start_wall_us=None, edge_frame_t_start_wall_us=None, entry_p=tuple(ep), entry_v=tuple(ev_),
                entry_a=tuple(ea), final_p=tuple(fin), sched_stops=0, sched_hand_c1_stops=0, sched_refused=0,
                g_stops=0, g_refused=0, g_resumes=0, g_tent_refused=0, ev_overflow=0, dn_port_seq_gaps={}))
        return out


def run_closed_loop(j: int, delay_ms: float, where: str = "forwarder", off_us: int = 0, plan=None,
                    nk: int = 7, ck: int = 4, install_ms: Optional[float] = None, lose_events: bool = False,
                    hold_enabled: bool = True, horizon_ms: float = 450.0, post: int = 40,
                    actions: Optional[Callable] = None, group: int = 1,
                    emitter_events: Optional[List[Frame]] = None, pump_gate: bool = False) -> CLResult:
    """One stall, closed loop: emitter -> HoldLogic (the forwarder's decisions) -> twin lane -> edge events
    -> HoldLogic.  `where` = 'forwarder' (the forwarder process stalls: frames AND events queue, R1 applies at
    wake) or 'emitter' (the forwarder is alive, emitter frames stop arriving; the newest is delivered at the
    stall end).  `actions(t_us, logic)` may inject control messages (hold_clear, group_state).
    `group` 1 strokes the Hand, 0 the six Legs (`leg_stroke`).  `emitter_events` [(avail_us at the
    forwarder, k)] replaces the generated emitter schedule (`emitter_schedule`, the overrun rules of M4);
    `delay_ms` then only sets the run's end.  `pump_gate` applies the SetpointPump per-step VELOCITY gate
    (u0 step against rate x max(elapsed since the last accepted frame, T), the shipped default rates) to each
    emitter frame before the hold logic, as the forwarder's pump does; a refused frame is not forwarded."""
    from teensy_link.stream_hold import HoldLogic
    plan = plan or QuinticStroke().plan
    install = make_install(plan, j, 0, off_us, install_ms, ck)
    logic = HoldLogic(enabled=hold_enabled)
    it = ti.TeensyLegInterp([-1e9] * 6, [1e9] * 6)
    det = _EdgeDetector(it)
    E = lambda k: T0 + k * T_US + FWD_RX_US
    ts = E(j) + off_us
    te = ts + int(round(delay_ms * 1000))
    emitter = []                                   # (avail_us, k)
    held = []
    for k in range(max(0, j - 8), j + post):
        a = E(k)
        if emitter_events is not None:
            break
        if where == "emitter" and delay_ms > 0 and ts <= a < te:
            held.append(k)
        else:
            emitter.append((a, k))
    if emitter_events is not None:
        emitter = sorted(emitter_events)
    if held:
        emitter.append((te, held[-1]))
        emitter.sort()
    t_end = te + int(horizon_ms * 1000)
    now = emitter[0][0] - emitter[0][0] % TICK + TICK
    ei = 0
    lane_in: List[Tuple[int, object]] = []       # (arrival_us, Setpoint)
    ev_q: List[Tuple[int, object]] = []          # (arrival_us at the forwarder, record)
    r = CLResult()
    fb, fbv = plan(emitter[0][1] * 0.025)[0], 0.0
    hist: List[Tuple[int, float, float]] = []
    poll_next = (now // POLL_US + 1) * POLL_US
    over_at_stop = 0
    t_known = None
    pending_frame = None
    g = it._sg[group]
    ax = 6 if group == 1 else 0
    from teensy_link import setpoint_pump as _sp
    gate_rate = (_sp.DEFAULT_MAX_STEP_HAND_REV if group == 1 else _sp.DEFAULT_MAX_STEP_REV) * 1e6 / T_US
    pump_prev = None                               # (accept time us, u0) of the last frame the gate accepted
    step = 1_000
    while now < t_end:
        # ── the forwarder (1 ms resolution; it wakes on its sockets and every 4 ms) ──
        while ei < len(emitter) and emitter[ei][0] <= now:
            pending_frame = emitter[ei]               # newest-only (the SUB drain)
            ei += 1
        stalled = where == "forwarder" and ts <= now < te
        if actions is not None:
            actions(now, logic)
        if not stalled:
            sends = []
            while ev_q and ev_q[0][0] <= now:          # R1: every queued event before any frame
                _, rec = ev_q.pop(0)
                logic.on_event(rec, now)
                if t_known is None and r.stop and rec.group == group and not rec.is_resume:
                    t_known = now
            if pending_frame is not None:
                _, k = pending_frame
                pending_frame = None
                stamp, P, V = frame_knots(plan, k, nk, ck, install)
                if pump_gate:
                    if pump_prev is not None and abs(P[0] - pump_prev[1]) > gate_rate * max(now - pump_prev[0], T_US) * 1e-6:
                        r.pump_rejected += 1
                        P = None
                    else:
                        pump_prev = (now, P[0])
                out = None if P is None else logic.on_frame(_sp_from_frame(stamp, P, V, nk, ck, group), now)
                if out is not None:
                    sends.append(out)
            out = logic.tick(now)
            if out is not None:
                sends.append(out)
            for sp in sends:
                lane_in.append((now + LINK_US, sp))
                Pk = [sp.__dict__["u%d" % k][ax] for k in range(nk)]
                Vk = [sp.__dict__["v%d" % k][ax] for k in range(nk)]
                if r.sent:
                    a_prev, _, P_prev, _ = r.sent[-1]
                    r.max_rate = max(r.max_rate, abs(Pk[0] - P_prev[0]) * 1e6 / max(now + LINK_US - a_prev, T_US))
                r.sent.append((now + LINK_US, int(sp.t_origin_us), Pk, Vk))
                if t_known is not None:
                    moving = any(abs(v) > 0 for v in Vk) or max(Pk) - min(Pk) > 0
                    is_hold = not moving
                    if r.first_send_after_event_is_hold is None:
                        r.first_send_after_event_is_hold = is_hold
                        r.ev_to_first_send_ms = (now - t_known) / 1000.0
                    if moving and logic.stop[1] is not None:
                        r.moving_after_event += 1
        # ── the lane (500 Hz) ──
        if now % TICK == 0:
            while lane_in and lane_in[0][0] <= now:
                a, sp = lane_in.pop(0)
                U = [list(sp.__dict__["u%d" % k]) for k in range(7)]
                Vv = [list(sp.__dict__["v%d" % k]) for k in range(7)]
                n = int(sp.frame_knots)
                it.sched_on_setpoint(int(sp.t_origin_us), a, U[0], U[1], U[2], Vv[0], Vv[1], Vv[2],
                                     has_hand=bool(sp.flags & 0x4), frame_knots=n, committed_knots=int(sp.committed_knots),
                                     knots_u=U[3:n], knots_v=Vv[3:n])
            s0, tr0 = it.sched_stops, g.tent_refused
            it.tick(now / 1e6, list(it.cmd_pos) if group == 0 else [0.0] * 6)
            o = it.tick_hand(now / 1e6, fb_rev=fb, fb_vel_rps=fbv, age_s=ENC_AGE_S)
            for rec in det.step(now):
                if rec.group == group and not r.stop and rec.is_stop:
                    r.stop, r.t_stop_us, r.c1, r.kind = True, now, rec.c1_curve, rec.kind.name
                    r.final_p = rec.final_p[ax]
                    over_at_stop = it.hand_dev_over_ticks
                if not lose_events:
                    for c, dt in enumerate((0, 2_000, 5_000)):
                        ev_q.append((now + EV_US + dt, dataclasses.replace(rec, repeat=c)))
            ev_q.sort(key=lambda e: e[0])
            if o is not None:
                hist.append((now, o[0], o[1]))
                while len(hist) > 1 and hist[1][0] <= now - ENC_LAG_US:
                    hist.pop(0)
                fb, fbv = hist[0][1], hist[0][2]
            if r.stop:
                if g.latched:
                    r.ever_latched = True
                dev = abs(it.hand_base_pos - fb) if g.latched else abs(it.hand_raw_pos - fb)
                r.dev_after_stop = max(r.dev_after_stop, dev)
            if now >= poll_next:
                if it.fault_task_step():
                    r.latched = True
                poll_next += POLL_US
        now += step
    r.exceed_after_stop = (it.hand_dev_over_ticks - over_at_stop) if r.stop else 0
    r.dev_max = abs(it.hand_dev_max)
    r.hold_frames, r.withheld = logic.hold_frames, logic.r2_withheld
    r.end_phase = it.sched_phase(group)
    r.resumed = r.stop and not r.latched and not g.latched and r.end_phase == 1 and logic.hold_frames == 0
    r.tent_refused, r.promo_step, r.predicted = g.tent_refused, g.promo_step, logic.predicted_activations
    if r.final_p is not None:
        r.hold_err = abs((it.hand_raw_pos if group == 1 else it.raw_pos[0]) - r.final_p)
    r.logic = logic
    return r


# ── M4 (plans/active/emitter-process.md § 6): the emitter's overrun rule, skip vs catch-up ──────────
# trajectory_node._emitter_loop ticks on the absolute 25 ms grid; tick k stamps its frame k (lead 0) and
# the forwarder receives it FWD_RX_US after the send.  A delay inside one tick is injected either BEFORE
# the send ('pre': the tick's own frame goes out late) or AFTER it ('post': the frame is on time, the tick
# overruns).  At the tick's end, when the next grid instant has passed:
#   skip     - (the shipped rule) wait for the next grid instant still ahead, ceil(now); the overdue ones
#              are never sent;
#   catchup  - send the NEWEST grid instant that has arrived, floor(now), at once (never a not-yet-due
#              one), then re-sync to the grid.  At most one overdue frame per overrun.
# `delay2_ms` adds a second, pre-send delay to the first tick that WAITS after tick j (the 2026-12-07
# 662.2 reading "tick G overran after its send, then tick G+50 sent at least 8.5 ms late").
# `pair_gap_ms` separates a catch-up frame from the late frame before it (0 = same forwarder wake: the
# newest-only drain drops the older one; >= 1 ms = both are forwarded).
def leg_stroke():
    """The Quintic stroke scaled for the Legs (1.0 -> 2.2 rev, peak 9 rev/s, inside the 12 rev/s pump rate)."""
    q = QuinticStroke()
    return lambda t: tuple(0.15 * x for x in q.plan(t))


def emitter_schedule(j: int, delay_ms: float, rule: str, where: str = "post", delay2_ms: float = 0.0,
                     pair_gap_ms: float = 0.0, pre: int = 8, post: int = 40) -> List[Frame]:
    """[(avail_us at the forwarder, k)] for the emitter loop with one in-tick delay in tick j."""
    assert rule in ("skip", "catchup") and where in ("pre", "post")
    D, D2, gap = (int(round(x * 1000)) for x in (delay_ms, delay2_ms, pair_gap_ms))
    k = max(0, j - pre)
    now = T0 + k * T_US
    ev: List[Frame] = []
    waited = True                                # this tick was reached by sleeping to its grid instant
    d2_used = False
    while k < j + post:
        t_k = T0 + k * T_US
        wake = max(now, t_k)                     # a catch-up tick wakes at once (its grid instant has passed)
        send = wake + (D if (k == j and where == "pre") else 0)
        if D2 and not d2_used and k > j and waited:
            send += D2
            d2_used = True
        assert send >= t_k, "a frame was sent before its grid instant"
        ev.append((send + FWD_RX_US, k))
        end = send + (D if (k == j and where == "post") else 0)
        nxt = t_k + T_US
        if nxt > end:                            # on time: sleep to the next grid instant
            k, now, waited = k + 1, nxt, True
        elif rule == "skip":
            k = -(-(end - T0) // T_US)           # ceil: the next grid instant still ahead (or exactly now)
            now, waited = T0 + k * T_US, True
        else:
            k = (end - T0) // T_US               # floor: the newest grid instant that has arrived
            now, waited = end + gap, False
    return ev


M4_DELAYS = (20, 30, 40, 45, 50, 55, 60)
M4_PHASES = ("peak_up", "top_slow", "down")


def run_m4_cell(phase: str, group: int, where: str, delay_ms: float, rule: str, delay2_ms: float = 0.0,
                pair_gap_ms: float = 0.0, nk: int = 3, ck: int = 3) -> CLResult:
    j = frame_for_stop(QuinticStroke.PHASES[phase])
    ev = emitter_schedule(j, delay_ms, rule, where, delay2_ms, pair_gap_ms)
    plan = QuinticStroke().plan if group == 1 else leg_stroke()
    return run_closed_loop(j, delay_ms + delay2_ms, where="emitter", plan=plan, nk=nk, ck=ck, group=group,
                           emitter_events=ev, pump_gate=True)


def m4_x(phase: str, group: int, lo: int = 20, hi: int = 80, nk: int = 3, ck: int = 3) -> int:
    """The 3-Knot no-STOP delay X (ms, 1 ms steps) of this phase and lane, closed loop with the forwarder:
    the largest single delivery delay (the emitter's own frame late, `run_closed_loop` where='emitter')
    below which no delay gives a bad outcome."""
    j = frame_for_stop(QuinticStroke.PHASES[phase])
    plan = QuinticStroke().plan if group == 1 else leg_stroke()
    for d in range(lo, hi):
        r = run_closed_loop(j, float(d), where="emitter", plan=plan, nk=nk, ck=ck, group=group, pump_gate=True)
        if m4_bad(r):
            return d - 1
    return hi


def m4_bad(r: CLResult) -> bool:
    """The criterion's 'bad' outcome: a STOP, a refusal (tentative or latch) or a forwarder hold/withhold."""
    return bool(r.stop or r.tent_refused or r.ever_latched or r.withheld or r.hold_frames or r.latched
                or r.pump_rejected)


M4_FIELDS = ("phase", "lane", "where", "delay_ms", "delay2_ms", "pair_gap_ms", "rule", "bad", "stop", "kind",
             "tent_refused", "withheld", "hold_frames", "predicted", "latched", "promo_step", "max_rate",
             "pump_rejected")


def m4_rows(delays=M4_DELAYS, phases=M4_PHASES, replay: bool = True) -> List[dict]:
    """The M4 table: every (phase, lane, where, delay) cell under both rules, the catch-up 'pre' cells at
    both drain outcomes, and (replay) the 2026-12-07 662.2 readings."""
    cells = []
    for ph in phases:
        for grp in (1, 0):
            for where in ("post", "pre"):
                for d in delays:
                    cells.append((ph, grp, where, d, 0.0, 0.0, "skip"))
                    cells.append((ph, grp, where, d, 0.0, 0.0, "catchup"))
                    if where == "pre":
                        cells.append((ph, grp, where, d, 0.0, 1.0, "catchup"))
            if replay:   # 12-07 reading 2: tick G overran 25-50 ms after its send, the next sent >= 8.5 ms late
                for d1 in (30, 40, 45):
                    for d2 in (8.5, 15.0, 25.0):
                        for rule in ("skip", "catchup"):
                            cells.append((ph, grp, "post", d1, d2, 0.0, rule))
    rows = []
    for ph, grp, where, d, d2, gap, rule in cells:
        r = run_m4_cell(ph, grp, where, d, rule, d2, gap)
        rows.append(dict(phase=ph, lane="hand" if grp == 1 else "legs", where=where, delay_ms=d, delay2_ms=d2,
                         pair_gap_ms=gap, rule=rule, bad=int(m4_bad(r)), stop=int(r.stop), kind=r.kind or "",
                         tent_refused=r.tent_refused, withheld=r.withheld, hold_frames=r.hold_frames,
                         predicted=r.predicted, latched=int(r.latched), promo_step=r.promo_step,
                         max_rate=round(r.max_rate, 2), pump_rejected=r.pump_rejected))
    return rows


def m4_verdict(rows: List[dict], xs: dict) -> Tuple[bool, str]:
    """The pre-registered M4 criterion (emitter-process.md § 6): catch-up (both drain outcomes) is never
    bad where the delay is at or under X(phase, lane); it STOPs strictly less often than skip overall; and in
    no cell is it worse than skip: bad where skip is not, more stepping promotions, or a step reaching the
    lane beyond the pump gate's rate where skip's does not.  A pump REFUSAL in a cell both rules lose is the
    gate holding (nothing reaches the Hand or Legs): it is reported in the note, not counted as worse."""
    by = {}
    for r in rows:
        by.setdefault((r["phase"], r["lane"], r["where"], r["delay_ms"], r["delay2_ms"]), {})[
            (r["rule"], r["pair_gap_ms"])] = r
    fails, notes, n_skip, n_cu = [], [], 0, 0
    for key, v in sorted(by.items()):
        sk = v[("skip", 0.0)]
        n_skip += sk["stop"]
        n_cu += v[("catchup", 0.0)]["stop"]
        for (rule, gap), c in v.items():
            if rule != "catchup":
                continue
            tag = "%s gap=%g" % (key, gap)
            if key[4] == 0.0 and key[3] <= xs[(key[0], key[1])] and c["bad"]:
                fails.append("bad under X: " + tag)
            gate = 200.0 if key[1] == "hand" else 12.0      # DEFAULT_MAX_STEP_{HAND_,}REV / 25 ms, rev/s
            if (c["bad"] > sk["bad"] or c["promo_step"] > sk["promo_step"]
                    or (c["max_rate"] > gate + 1e-6 and sk["max_rate"] <= gate + 1e-6)):
                fails.append("worse than skip: " + tag)
            elif c["pump_rejected"] > sk["pump_rejected"]:
                notes.append("pump refusals %d vs skip %d, both lose the cell: %s"
                             % (c["pump_rejected"], sk["pump_rejected"], tag))
    if not n_cu < n_skip:
        fails.append("STOPs not fewer: catch-up %d vs skip %d" % (n_cu, n_skip))
    return not fails, (("STOPs catch-up %d vs skip %d; " % (n_cu, n_skip)) + ("; ".join(fails) or "no failing cell")
                       + ("" if not notes else " | NOTE " + "; ".join(notes)))


def m4_main() -> int:
    rows = m4_rows()
    os.makedirs(os.path.join(REPO, "temp", "probes"), exist_ok=True)
    path = os.path.join(REPO, "temp", "probes", "emit_catch_up_m4_%s.csv" % time.strftime("%Y%m%d_%H%M%S"))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(M4_FIELDS))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print("%-8s %-4s %-4s D=%4.1f D2=%4.1f gap=%.0f %-7s bad=%d stop=%d %-17s tent=%d wh=%d hold=%d pred=%d "
              "latch=%d step=%d rate=%.1f pump_rej=%d" % tuple(r[k] for k in M4_FIELDS))
    xs = {(ph, ln): m4_x(ph, 1 if ln == "hand" else 0) for ph in M4_PHASES for ln in ("hand", "legs")}
    ok, why = m4_verdict(rows, xs)
    print("X (ms):", xs)
    print("M4 VERDICT:", "PASS" if ok else "FAIL", "-", why)
    print("->", path)
    return 0


def run_native_frames(sent, enc0: float, end_us: int, nk: int, ck: int, binary: Optional[str] = None) -> Result:
    """Replay an explicit frame schedule [(lane_arrival_us, stamp, P[nk], V[nk])] (Hand Knots; the legs 0)
    into the native build: no host hold (H = -1), the frames exactly as the closed loop sent them."""
    binary = binary or native_binary()
    lines = ["%d %.9f %d %d %d" % (-1, enc0, end_us, nk, ck)]
    for a, stamp, P, V in sent:
        lines.append("%d %d %s %s" % (a, stamp, " ".join("%.9f" % x for x in P), " ".join("%.9f" % x for x in V)))
    out = subprocess.run([binary], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout
    d = dict(l.split("=") for l in out.split())
    r = Result(stop=d["stop"] == "1", c1=d["c1"] == "1", v_stop=float(d["v_stop"]), refused=int(d["refused_after_stop"]),
               dev_max=float(d["dev_max"]), latched=d["latched"] == "1", immediate=d["immediate"] == "1",
               tent_refused=int(d["tent_refused"]), promo_step=int(d["promo_step"]))
    r.hold_latched = d["ever_latched"] == "1"
    r.t_stop_us = int(d["t_stop_us"]) if r.stop else None
    r.t_exceed_ms = ((int(d["t_exceed_us"]) - r.t_stop_us) / 1000.0) if r.stop and d["exceed"] == "1" else None
    return r


def main(argv=None) -> int:
    if argv is None:
        argv = sys.argv[1:]
    if "--m4" in argv:
        return m4_main()
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--phase", default="peak_up", choices=list(QuinticStroke.PHASES))
    ap.add_argument("--delays", default="30:80:2", help="start:stop:step ms")
    ap.add_argument("--off-ms", type=float, default=0.0, help="stall-start offset after the nominal arrival")
    ap.add_argument("--lead", type=int, default=0, choices=(0, 1))
    ap.add_argument("--drain", default="newest", choices=("newest", "all"))
    ap.add_argument("--hold-ms", type=float, default=None, help="host hold latency H after the STOP (None = no hold)")
    ap.add_argument("--backend", default="twin", choices=("twin", "native"))
    ap.add_argument("--nk", type=int, default=3, help="frame_knots N (3..7)")
    ap.add_argument("--ck", type=int, default=3, help="committed_knots C (2..N)")
    ap.add_argument("--install-ms", type=float, default=None, help="a planner install lands this long after the stall starts")
    a = ap.parse_args(argv)
    lo, hi, st = (float(x) for x in a.delays.split(":"))
    j = frame_for_stop(QuinticStroke.PHASES[a.phase])
    rows = []
    d = lo
    while d < hi:
        r = run(j, d, a.lead, int(a.off_ms * 1000), a.drain, a.hold_ms, backend=a.backend, nk=a.nk, ck=a.ck, install_ms=a.install_ms)
        rows.append(dict(delay_ms=d, **dataclasses.asdict(r)))
        d += st
    os.makedirs(os.path.join(REPO, "temp", "probes"), exist_ok=True)
    path = os.path.join(REPO, "temp", "probes", "stall_chain_%s_%s.csv" % (a.backend, time.strftime("%Y%m%d_%H%M%S")))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for r in rows:
        print("D=%4.0f stop=%d %s%s ref=%d exc=%s latch=%s res=%d" % (r["delay_ms"], r["stop"], "C1" if r["c1"] else "C2", " imm" if r["immediate"] else "", r["refused"], r["t_exceed_ms"], r["t_latch_ms"], r["resumed"]))
    print("->", path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
