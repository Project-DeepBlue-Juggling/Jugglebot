#!/usr/bin/env python3
"""FW 56 (the stall work, formerly called FW 54) bench stall validation: 3 phases x 8 delays (30-160 ms) x plan-change {no, yes}, one verdict page.

WHAT IT DOES
------------
FW 56 / PROTOCOL 15 frames carry 7 Knots of which 4 are committed, so the can-bridge rides through a
late frame; a frame too late still STOPs the Hand, the firmware sends a STOP_EVENT and the stream
forwarder (stream_forwarder:=true) holds the stopped group so the Hand MAX_DEVIATION guard (2.5 rev)
cannot latch.  Offline (stall_chain_probe, twin + host-compiled firmware) at 7/4: no STOP up to a
predicted 68 ms for any install timing, up to 143 ms with no plan change, first stops 98-100 ms (plan
change) / 144-146 ms (none), worst guard deviation 0.24 rev with the hold on.  THIS PROBE REPEATS THE
GRID ON THE BENCH HAND and writes one CSV row per cell plus a verdict against the pass criteria.

  python tools/probes/fw54_bench_stall.py --dry-run [--grid reduced]     # offline, no hardware
  python tools/probes/fw54_bench_stall.py --validate-only --top-stop 6.0 # live /link_status, no motion
  python tools/probes/fw54_bench_stall.py --top-stop 6.0                 # THE BENCH RUN (moves the Hand)

REUSE, NOT REWRITE.  The stroke is tests/hardware/hand_stroke_cut.py ``stroke_profile`` (+ its
``effective_limit_rev``, ``stroke_accel_refusal``, ``sched_setpoint_cmd``): the same S-curve the BUG-55
stroke_cut stage streams.  The offline numbers come from tools/probes/stall_chain_probe.py
(``run_closed_loop``: emitter -> HoldLogic -> twin lane -> edge events), which the dry-run drives
with THIS stroke as the plan.  The frames are validated through the production SetpointPump.

HOW A CELL RUNS (real mode)
---------------------------
This process owns :5557 (it binds the PUB; trajectory_node must NOT be running) and streams the Hand
stroke as 40 Hz ``setpoint_cmd`` frames with ``frame_knots=7 committed_knots=4``; the Legs are a
pinned hold at 0.0 rev (the bench Legs read 0.000).  ONE publisher thread (``SetpointStreamer``) owns
the PUB socket for the whole run; the main thread never touches it.  Per cell: /hand_move_to the
start (disarmed; a refused move is an ABORT, never retried), stream a TRUE hold at the start for
``PRE_ARM_STREAM_S`` (the bridge's arm check opens a fresh SUB and needs a frame within 0.5 s),
arm (/set_setpoint_output) WHILE the hold streams, set the stroke clock t0 only AFTER the arm reply
(``STROKE_LEAD_S`` later, on the frame grid), run the stroke, request the stall (/fwd_fault_delay,
SetFloat ms; exists only with stream_forwarder_fault_injection:=bench-only-i-understand; its reply
and a fwd_fault_delays delta of exactly 1 are checked, else the cell is NO-STALL), keep streaming
the end hold, read /link_status and the /rosout STOP_EVENT line, disarm WHILE streaming, keep
streaming ``POST_DISARM_S`` so the firmware has dropped Armed before the next HAND_MOVE_TO, then
check that the hold released and fault_state is NONE (recovery by re-arm alone, no CLEAR_ERRORS).
An abort criterion stops the whole run and disarms; the CSV and verdict are written for the rows
collected so far on an abort or a Ctrl-C.

THE STREAM NEVER STOPS WHILE THE OUTPUT MAY BE ARMED, on any exit path: every disarm is requested
with the stream on and is followed by ``POST_DISARM_S`` of stream; a refused or unanswered disarm is
retried (``DISARM_TRIES``); if it is still unconfirmed the probe prints an operator block and keeps
streaming the hold, retrying, until a confirmed disarm or the operator's Ctrl-C.  A Ctrl-C during a
disarm or its stream is deferred.  A broken publisher thread is noticed within one 10 ms spin and
the probe disarms at once (no stream can follow then; the firmware's SETPOINT_STALE E-stop is the net).

GRIDS (owner 2026-12-05).  ``--grid full`` (48 cells: 3 phases x D 30..160 ms x plan change no/yes)
and ``--grid reduced`` (20 cells) hold only D <= 160 ms.  ``--grid stale-tail`` (2 cells, D = 200
then 240, run LAST and only on request) EXPECTS the firmware SETPOINT_STALE E-stop (250 ms; the wire
gap is about D + 65 ms): it records the fault as the expected outcome, never clears errors, never
moves the Hand afterwards, and STOPS after the first cell that faults, printing what the operator
must do before ``--tail-cell N`` runs the next one.  Tail cells never enter the main-grid criteria.

PHASE ACCURACY.  The stall starts at the first frame the forwarder reads after the control message
reaches it: the service round trip (``--svc-lead-ms``, default 40, typically 5-30 ms on a loaded
Jetson) plus up to one frame period (25 ms) of quantisation.  Expect +-25..50 ms of phase jitter; the
phases are 100-250 ms wide so the cell stays in its phase, and the CSV records the phase the STOP
actually fell in (``stop_stroke_t``, from the STOP_EVENT entry time) when there is a STOP.

PLAN CHANGE.  POSSIBLE ON THE BENCH because this probe IS the plan source: for plan_change=yes the
frames stamped from the install instant on carry a different TENTATIVE tail (stall_chain_probe
``Install``/``frame_knots``: the first C=4 Knots stay), a smoothstep offset of ``--change-rev`` that
leaves the 0.05 rev / 8 rev/s RESUME tolerances within ~60 ms, bounded so the Hand never leaves
[0.3, top].  The dry-run swaps stall_chain_probe's unbounded 2 rev divergence for this same bounded change, so
its table models what the bench run installs (the offline 98-100 ms figure used the unbounded one).

The verdict is mechanical (see ``verdict``); exit 0 = all criteria pass, 1 = fail, 2 = refused/abort.
Outputs: temp/probes/fw54_bench_stall_<mode>_<stamp>.csv and .txt.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for _p in (REPO, os.path.join(REPO, "tests", "hardware"), os.path.join(REPO, "tools", "probes")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import hand_stroke_cut as hsc  # noqa: E402
import stall_chain_probe as scp  # noqa: E402

PHASES = ("peak-up", "slow-top", "down")
# Owner 2026-12-05: the main grids stop at D = 160 ms.  D = 200 / 240 cross the firmware's 250 ms
# SETPOINT_STALE bound on the wire (gap ~ D + 65 ms on loopback) and live in the explicit stale tail.
MAIN_MAX_DELAY_MS = 160
DELAYS_MS = (30, 50, 66, 80, 100, 120, 140, 160)
REDUCED_DELAYS_MS = (30, 66, 100, 140, 160)
STALE_TAIL = (("peak-up", 200, False), ("peak-up", 240, False))   # run LAST, one fault per invocation
GRIDS = ("full", "reduced", "stale-tail")
NK, CK = 7, 4
T_KNOT = 0.025
FRAME_PERIOD_MS = 25.0
FAULT_MAX_MS = 300.0             # the bridge's /fwd_fault_delay cap; every grid delay must be <= it
EXPECT_FW, EXPECT_PROTO = 56, 15   # FW 56 = the stall work formerly called FW 54 (54 never flashed)
START_REV = 0.3
STROKE_LEAD_S = 0.6              # hold frames between the arm REPLY and the stroke's t=0
PRE_ARM_STREAM_S = 0.6           # hold streamed before the arm call (the bridge wants a frame within 0.5 s)
END_HOLD_S = 1.0                 # end hold streamed (armed) after the stroke, before the disarm
POST_DISARM_S = 0.5              # hold streamed after the disarm; the next HAND_MOVE_TO waits this long
DISARM_TRIES = 3                 # disarm requests per cell before the run holds the stream for the operator
DISARM_RETRY_S = 1.0             # stream-holding pause between disarm requests
BOUND_NO_STOP_ANY = 66           # D <= this: no STOP at any phase
BOUND_NO_STOP_UNCHANGED = 140    # D <= this: no STOP when the plan did not change
HOLD_WITHIN_MS = FRAME_PERIOD_MS
# ev_to_hold_ms_ub: an UPPER BOUND on this cell's STOP_EVENT -> hold latency.  The twin gives the exact
#   per-cell value; /link_status only has the forwarder-LIFETIME max (fwd_hold_ev_to_hold_ms_max), which
#   bounds every earlier cell's value too, so a bench cell can only be confirmed <= it.
# dev_max_rev: the twin's per-cell peak guard deviation (dry-run only; blank on the bench).
# latch_dev_rev: the bench's max_dev_value, the deviation the firmware FREEZES at a MAX_DEVIATION latch
#   crossing (0 = no latch crossed).  Not a per-cell peak: never compare it with dev_max_rev.
# latch: a MAX_DEVIATION latch (the twin's E-STOP; the bench's guard_fault_leg or a MAX_DEV fault_state).
# refusal_latch: the Hand group's refusal latch (resume refused after a STOP; cleared by disarm/re-arm).
#   Informational, NOT a MAX_DEVIATION latch and not a pass criterion.
CSV_FIELDS = ("phase", "delay_ms", "plan_change", "status", "stop", "stop_kind", "hold_started",
              "ev_to_hold_ms_ub", "dev_max_rev", "latch_dev_rev", "latch", "refusal_latch", "fault",
              "fault_state", "rearm_ok", "fwd_lat_max_ms", "stop_event_lat_ms", "stop_final_p",
              "stop_stroke_t", "note")
OK_STATUSES = ("OK", "OK-twin")
TAIL_STATUSES = ("STALE-EXPECTED", "NO-STALE")


# ── the bench stroke (hand_stroke_cut's, nothing new) ────────────────────────────────────────────
class BenchStroke:
    """start -> top -> start, via hand_stroke_cut.stroke_profile; phase instants derived from it."""

    def __init__(self, top_stop: float, peak_vel: float = 40.0, accel: float = 800.0,
                 start: float = START_REV, margin: float = hsc.BENCH_OVERSHOOT_REV):
        refusals = []
        r = hsc.stroke_accel_refusal(accel)
        if r:
            refusals.append(r)
        limit = hsc.effective_limit_rev(top_stop)
        top = limit - margin
        if not top > start + 1.0:
            refusals.append("top %.2f (top stop %.2f - %.1f margin) leaves < 1 rev of stroke over %.2f"
                            % (top, limit, margin, start))
        if refusals:
            raise ValueError("; ".join(refusals))
        self.start, self.top, self.limit = start, top, limit
        v = peak_vel
        # a stroke too short for the plateau: lower the peak until the S-curve fits (never raise it)
        while v > 5.0 and top - start < hsc.scurve_min_distance(v, accel, hsc.STROKE_JERK_T):
            v *= 0.9
        self.peak_vel, self.accel = v, accel
        self.traj = hsc.stroke_profile(start, top, v, accel)
        self.duration = self.traj.duration
        ts = [i * 0.001 for i in range(int(self.duration * 1000) + 1)]
        smp = [(t,) + tuple(self.traj.sample(t)) for t in ts]
        self.t_peak_up = max(smp, key=lambda s: s[2])[0]
        self.t_down = min(smp, key=lambda s: s[2])[0]
        self.t_slow_top = next(s[0] for s in smp if s[1] >= start + 0.97 * (top - start))
        self.phase_t = {"peak-up": self.t_peak_up, "slow-top": self.t_slow_top, "down": self.t_down}

    def plan(self, t: float) -> Tuple[float, float]:
        p, v, _ = self.traj.sample(t)
        return p, v


def bounded_change(plan: Callable, tau0: float, offset_rev: float, ramp_s: float = 0.06,
                   lo: float = START_REV, hi: Optional[float] = None) -> Callable:
    """`plan` until tau0, then plan + offset*smoothstep((t-tau0)/ramp): C1 at the join, bounded."""
    def f(t):
        p, v = plan(t)
        if t <= tau0:
            return p, v
        x = min((t - tau0) / ramp_s, 1.0)
        s, ds = 3 * x * x - 2 * x ** 3, (6 * x - 6 * x * x) / ramp_s if x < 1.0 else 0.0
        q = p + offset_rev * s
        if hi is not None:
            q = min(q, hi)
        return max(q, lo), v + offset_rev * ds
    return f


# ── frames: the production pump's input, 7 Knots / 4 committed ───────────────────────────────────
def deep_cmd(plan: Callable, k: int, epoch_us: int, leg_rev=(0.0,) * 6, nk: int = NK, ck: int = CK,
             install: Optional["scp.Install"] = None) -> dict:
    """Frame k (stage time k*25 ms) as a setpoint_cmd dict (hand_stroke_cut.sched_setpoint_cmd + deep keys)."""
    _stamp, P, V = scp.frame_knots(plan, k, nk, ck, install)
    kn = (P[0], V[0], P[1], V[1], P[2], V[2], 0.0)
    cmd = hsc.sched_setpoint_cmd([0.0] * 6, list(leg_rev), epoch_us, kn)
    n_deep = nk - 3
    cmd.update({"frame_knots": nk, "committed_knots": ck,
                "cmd_deep_mm": [[0.0] * 6 for _ in range(n_deep)],
                "vel_deep_mm_s": [[0.0] * 6 for _ in range(n_deep)],
                "hand_deep_rev": [float(x) for x in P[3:nk]],
                "hand_deep_vel_rps": [float(x) for x in V[3:nk]]})
    return cmd


def validate_frames(stroke: BenchStroke, n_frames: Optional[int] = None) -> List[str]:
    """Run every frame of the stroke through the production SetpointPump; return all reasons."""
    from teensy_link.setpoint_pump import SetpointPump
    pump = SetpointPump(mm_to_rev=[1.0] * 6, max_step_rev=0.3)
    bad = []
    n = n_frames or int(stroke.duration / T_KNOT) + 4
    for k in range(n):
        sp, why = pump.build(deep_cmd(stroke.plan, k, 1_700_000_000_000_000 + k * 25_000), 0)
        if why is not None:
            bad.append("frame %d: %s" % (k, why))
    return bad


# ── preflight: every refusal at once ─────────────────────────────────────────────────────────────
def preflight(kv: Dict[str, str]) -> List[str]:
    out = []
    fw = kv.get("bridge_fw_version", "")
    if not (fw.startswith("%d " % EXPECT_FW) and "proto %d" % EXPECT_PROTO in fw):
        out.append("bridge identity %r is not FW %d / PROTOCOL %d" % (fw, EXPECT_FW, EXPECT_PROTO))
    if kv.get("stream_forwarder") != "1" or kv.get("fwd_alive") != "1":
        out.append("the stream forwarder is not running (stream_forwarder:=true needed)")
    if kv.get("fwd_fault_injection") != "1":
        out.append("fwd_fault_injection != 1: launch with stream_forwarder_fault_injection:=bench-only-i-understand")
    if kv.get("rig_bench") != "1":
        out.append("rig_bench != 1: the firmware does not report the bench rig (refusing: never the robot)")
    if str(kv.get("fault_state", "NONE")).upper() not in ("NONE", "OK", ""):
        out.append("fault_state is %r at start" % kv.get("fault_state"))
    if kv.get("fwd_event_socket") != "1":
        out.append("fwd_event_socket != 1: no STOP_EVENTs would reach the forwarder")
    return out


def funnel_refusals(pub_addr: str) -> List[str]:
    """The probe must be the ONLY binder of the :5557 Setpoint funnel.  trajectory_node binds it at
    startup in every mode, so the launch must carry ``bench_stream_probe:=true`` (which starts neither
    trajectory_node nor skill_node).  Checked by a trial bind, released at once."""
    import zmq
    ctx = zmq.Context()
    s = ctx.socket(zmq.PUB)
    s.setsockopt(zmq.LINGER, 0)
    try:
        s.bind(pub_addr)
    except zmq.ZMQError as e:
        return ["cannot bind %s (%s): another publisher owns the Setpoint funnel; relaunch with "
                "bench_stream_probe:=true so trajectory_node and skill_node are not started" % (pub_addr, e)]
    finally:
        s.close()
        ctx.term()
    return []


def twin_kv() -> Dict[str, str]:
    return {"bridge_fw_version": "%d (proto %d)" % (EXPECT_FW, EXPECT_PROTO), "stream_forwarder": "1",
            "fwd_alive": "1", "fwd_fault_injection": "1", "rig_bench": "1", "fault_state": "NONE",
            "fwd_event_socket": "1"}


# ── the cell grid and the dry-run (twin) back end ────────────────────────────────────────────────
def grid(kind: str) -> List[Tuple[str, int, bool]]:
    if kind == "stale-tail":
        cells = list(STALE_TAIL)
    else:
        if kind == "reduced":
            phases, delays = PHASES[:2], REDUCED_DELAYS_MS
        else:
            phases, delays = PHASES, DELAYS_MS
        cells = [(ph, d, ch) for ph in phases for d in delays for ch in (False, True)]
        assert all(d <= MAIN_MAX_DELAY_MS for _, d, _ in cells), "main grids hold only D <= 160 ms"
    assert all(d <= FAULT_MAX_MS for _, d, _ in cells)
    return cells


def dry_cell(stroke: BenchStroke, phase: str, delay_ms: int, change: bool, change_rev: float = 0.5) -> dict:
    """One cell on the twin: stroke as the plan, 7/4, forwarder-side stall, hold ON."""
    ts = scp.QuinticStroke.TS
    plan = lambda t: stroke.plan(max(0.0, t - ts))      # noqa: E731
    j = scp.frame_for_stop(ts + stroke.phase_t[phase])
    sgn = -1.0 if stroke.plan(stroke.phase_t[phase])[0] > 0.5 * (stroke.start + stroke.top) else 1.0
    orig = scp.diverging
    # the SAME bounded change the bench run installs (stall_chain_probe's own is an unbounded 2 rev quadratic)
    scp.diverging = lambda p, tau0, d_rev=2.0, scale_s=0.03: bounded_change(   # noqa: E731
        p, tau0, sgn * change_rev, lo=stroke.start, hi=stroke.top)
    try:
        r = scp.run_closed_loop(j, float(delay_ms), where="forwarder", plan=plan, nk=NK, ck=CK,
                                install_ms=(10.0 if change else None), hold_enabled=True)
    finally:
        scp.diverging = orig
    kind = "" if not r.stop else ("C1" if r.c1 else "C2")
    return dict(phase=phase, delay_ms=delay_ms, plan_change=int(change), status="OK-twin",
                stop=int(r.stop), stop_kind=kind,
                hold_started=int(bool(r.hold_frames) or r.ev_to_first_send_ms is not None) if r.stop else 0,
                ev_to_hold_ms_ub=("" if r.ev_to_first_send_ms is None else round(r.ev_to_first_send_ms, 1)),
                dev_max_rev=round(r.dev_max, 3), latch_dev_rev="", latch=int(bool(r.latched)),
                refusal_latch=int(bool(r.ever_latched)), fault=int(bool(r.latched)), fault_state="n/a-twin",
                rearm_ok="n/a-twin", fwd_lat_max_ms="n/a-twin",
                stop_event_lat_ms="n/a-twin", stop_final_p=("" if r.final_p is None else round(r.final_p, 3)),
                stop_stroke_t="", note="")


# ── verdict ──────────────────────────────────────────────────────────────────────────────────────
def _cell(r) -> str:
    return "%s/D%s/%s" % (r["phase"], r["delay_ms"], "chg" if int(r["plan_change"]) else "nochg")


def _num(v) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def verdict(rows: List[dict], unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED,
            planned: Optional[int] = None) -> Tuple[bool, List[str]]:
    """Mechanical pass criteria for a MAIN grid (D <= 160 ms); returns (all_pass, report lines).

    ``planned`` is the number of cells the run set out to fly: an aborted, refused or interrupted run
    fails criterion 0, so it can never print an overall PASS.  Stale-tail cells never enter here."""
    main = [r for r in rows if int(r["delay_ms"]) <= MAIN_MAX_DELAY_MS and r["status"] not in TAIL_STATUSES]
    ok_rows = [r for r in main if r["status"] in OK_STATUSES]
    n_plan = len(main) if planned is None else planned
    lines, results = [], []

    def crit(name, bad):
        results.append(not bad)
        lines.append("%-4s %s%s" % ("PASS" if not bad else "FAIL", name,
                                    "" if not bad else "  <- " + "; ".join(bad[:6])))

    not_ok = ["%s=%s" % (_cell(r), r["status"]) for r in main
              if r["status"] not in OK_STATUSES and not r["status"].startswith("NOT")]
    if n_plan > len(main):
        not_ok.append("%d planned cell(s) never ran" % (n_plan - len(main)))
    crit("every one of the %d planned cells ran OK (no ABORT, NO-STALL or missing cell)" % n_plan, not_ok)
    crit("no STOP for D <= %d ms at any phase" % BOUND_NO_STOP_ANY,
         [_cell(r) for r in ok_rows if int(r["delay_ms"]) <= BOUND_NO_STOP_ANY and int(r["stop"])])
    crit("no STOP for D <= %d ms with no plan change" % unchanged_bound_ms,
         [_cell(r) for r in ok_rows if int(r["delay_ms"]) <= unchanged_bound_ms
          and not int(r["plan_change"]) and int(r["stop"])])
    crit("no MAX_DEVIATION latch and no FAULT in ANY cell",
         [_cell(r) for r in ok_rows if int(r["latch"]) or int(r["fault"])])
    crit("hold started within one frame period (%.0f ms) of every STOP event (bench: lifetime-max bound)"
         % HOLD_WITHIN_MS,
         [_cell(r) for r in ok_rows if int(r["stop"]) and (
             not int(r["hold_started"]) or _num(r.get("ev_to_hold_ms_ub")) is None
             or float(r["ev_to_hold_ms_ub"]) > HOLD_WITHIN_MS)])
    crit("recovery by disarm/re-arm alone (no CLEAR_ERRORS) in every cell",
         [_cell(r) for r in ok_rows if str(r["rearm_ok"]) not in ("1", "n/a-twin")])
    lines.append("")
    rl = [_cell(r) for r in ok_rows if str(r.get("refusal_latch", "")) == "1"]
    lines.append("INFO Hand group refusal latch (resume refused after a STOP, cleared by disarm/re-arm; NOT a "
                 "MAX_DEVIATION latch, not a criterion): %s"
                 % (("%d cell(s): %s" % (len(rl), "; ".join(rl[:8]))) if rl else "none"))
    lines.append("first STOP delay (ms) per phase / plan change   [offline: 98-100 changed, 144-146 unchanged]:")
    for ph in PHASES:
        for ch in (0, 1):
            ds = [int(r["delay_ms"]) for r in ok_rows if r["phase"] == ph and int(r["plan_change"]) == ch and int(r["stop"])]
            if any(r["phase"] == ph and int(r["plan_change"]) == ch for r in ok_rows):
                lines.append("  %-9s %-6s %s" % (ph, "chg" if ch else "nochg", min(ds) if ds else "none up to the grid max"))
    n_np = [r for r in main if r["status"].startswith("NOT")]
    if n_np:
        lines.append("%d cell(s) NOT POSSIBLE ON BENCH (excluded from the criteria)" % len(n_np))
    devs = [_num(r.get("dev_max_rev")) for r in ok_rows if _num(r.get("dev_max_rev")) is not None]
    if devs:
        lines.append("worst guard deviation (twin, per-cell peak) %.3f rev (offline worst with hold: 0.24; guard 2.5)"
                     % max(devs))
    ldevs = [_num(r.get("latch_dev_rev")) for r in ok_rows if _num(r.get("latch_dev_rev")) is not None]
    if ldevs:
        lines.append("max_dev_value %.4f rev (bench: FROZEN at a MAX_DEVIATION latch crossing, 0 = none crossed; "
                     "not a per-cell peak, not comparable with the twin's deviation)" % max(ldevs))
    return all(results), lines


def tail_verdict(rows: List[dict], planned: Optional[int] = None) -> Tuple[bool, List[str]]:
    """The stale tail: every cell either ends in the EXPECTED SETPOINT_STALE E-stop (and the run stops
    there) or runs clean (NO-STALE); anything else fails."""
    lines, results = [], []

    def crit(name, bad):
        results.append(not bad)
        lines.append("%-4s %s%s" % ("PASS" if not bad else "FAIL", name,
                                    "" if not bad else "  <- " + "; ".join(bad[:6])))

    bad = ["%s=%s" % (_cell(r), r["status"]) for r in rows if r["status"] not in TAIL_STATUSES]
    stale = [r for r in rows if r["status"] == "STALE-EXPECTED"]
    n_plan = len(rows) if planned is None else planned
    if not stale and n_plan > len(rows):
        bad.append("%d planned tail cell(s) never ran" % (n_plan - len(rows)))
    crit("every tail cell ran to its end (no ABORT, NO-STALL or unexpected fault)", bad)
    crit("every tail fault is the SETPOINT_STALE E-stop with no MAX_DEVIATION latch",
         ["%s fault_state=%s latch=%s" % (_cell(r), r.get("fault_state"), r.get("latch"))
          for r in rows if int(r["fault"]) and r["status"] != "STALE-EXPECTED"])
    last = STALE_TAIL[-1]
    ran_last = [r for r in rows if (r["phase"], int(r["delay_ms"]), bool(int(r["plan_change"]))) == last
                and r["status"] in TAIL_STATUSES]
    crit("the SETPOINT_STALE E-stop came by D = %d ms" % last[1],
         ["no stale fault in any tail cell run"] if ran_last and not stale else [])
    lines.append("")
    lines.append("first stale fault: %s" % (_cell(stale[0]) if stale else "none in this invocation"))
    return all(results), lines


def write_outputs(rows: List[dict], mode: str, out_dir: Optional[str] = None,
                  unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED, planned: Optional[int] = None,
                  tail: bool = False, header_note: str = "") -> Tuple[str, str, bool]:
    out_dir = out_dir or os.path.join(REPO, "temp", "probes")
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(out_dir, "fw54_bench_stall_%s_%s" % (mode, stamp))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(CSV_FIELDS))
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in CSV_FIELDS})
    ok, lines = tail_verdict(rows, planned) if tail else verdict(rows, unchanged_bound_ms, planned)
    n_plan = len(rows) if planned is None else planned
    text = ["FW 56 bench stall verdict (%s, %d of %d planned cells%s): %s"
            % (mode, len(rows), n_plan, header_note, "PASS" if ok else "FAIL")] + lines
    with open(base + ".txt", "w") as f:
        f.write("\n".join(text) + "\n")
    return base + ".csv", "\n".join(text), ok


# ── dry-run wire check: the REAL forwarder process + fault_delay + a fake UDP Teensy ─────────────
def wire_check(delay_ms: float = 120.0) -> Tuple[bool, str]:
    """Spawn the real forwarder with --allow-fault-injection (ephemeral ports), stream deep frames at
    40 Hz, request one stall and measure the datagram gap at the fake Teensy.  Proves the control
    path (fault_delay -> one stall of ~D ms) and that the 7/4 frames pass the production pump."""
    import socket
    import msgpack
    import zmq
    from teensy_link.stream_forwarder import ForwarderProcess
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind("tcp://127.0.0.1:*")
    addr = pub.getsockopt(zmq.LAST_ENDPOINT).decode()
    tsn = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tsn.bind(("127.0.0.1", 0))
    tsn.settimeout(0.05)
    fp = ForwarderProcess(sub_addr=addr, teensy_addr=("127.0.0.1", tsn.getsockname()[1]),
                          extra_args=["--allow-fault-injection", "--event-port", "0"],
                          sys_path=[REPO], pdeathsig=False)
    stroke = BenchStroke(top_stop=8.0)
    stamps: List[float] = []
    try:
        end = time.monotonic() + 15
        while time.monotonic() < end and fp.read_stats() is None:
            time.sleep(0.02)
        fp.send("config", pump=dict(mm_to_rev=[1.0] * 6, max_step_rev=0.3))
        fp.send("link", allowed=True)
        fp.send("enable")
        k, t_next, t_fault, sent_fault = 0, time.monotonic(), None, False
        t_stop = t_next + 1.6
        while time.monotonic() < t_stop:
            now = time.monotonic()
            if now >= t_next:
                pub.send_multipart([b"setpoint", msgpack.packb(
                    deep_cmd(stroke.plan, k, int(time.time() * 1e6)), use_bin_type=True)])
                k += 1
                t_next += T_KNOT
                if k == 20 and not sent_fault:
                    fp.send("fault_delay", ms=float(delay_ms))
                    sent_fault = True
            try:
                tsn.recvfrom(4096)
                stamps.append(time.monotonic())
            except socket.timeout:
                pass
        gaps = [(b - a) * 1e3 for a, b in zip(stamps, stamps[1:])]
        st = fp.read_stats() or {}
    finally:
        fp.kill()
        pub.close(0)
        tsn.close()
        ctx.term()
    big = max(gaps) if gaps else 0.0
    ok = bool(gaps) and delay_ms * 0.8 <= big <= delay_ms + 150.0 and int(st.get("fault_delays", 0)) >= 1
    return ok, ("wire check: %d datagrams, max gap %.0f ms for a %.0f ms request, forwarder fault_delays=%s refused=%s"
                % (len(stamps), big, delay_ms, st.get("fault_delays"), st.get("fault_refused")))


# ── real-mode back end (rclpy + the :5557 publisher); needs the ROS environment ──────────────────
class RosIO:                                              # pragma: no cover  (bench only)
    """Thin rclpy wrapper: services, /link_status, /rosout.  Imports rclpy lazily."""

    def __init__(self):
        import rclpy
        from diagnostic_msgs.msg import DiagnosticStatus
        from rcl_interfaces.msg import Log
        from std_srvs.srv import SetBool
        from jugglebot_interfaces.srv import SetFloat
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("fw54_bench_stall")
        self.kv: Dict[str, str] = {}
        self.log: List[Tuple[float, str]] = []
        self.node.create_subscription(DiagnosticStatus, "/link_status",
                                      lambda m: self.kv.update({v.key: v.value for v in m.values}), 10)
        self.node.create_subscription(Log, "/rosout", lambda m: self.log.append((time.time(), m.msg)), 100)
        self._arm = self.node.create_client(SetBool, "/set_setpoint_output")
        self._fault = self.node.create_client(SetFloat, "/fwd_fault_delay")
        self._move = self.node.create_client(SetFloat, "/hand_move_to")
        self._SetBool, self._SetFloat = SetBool, SetFloat

    def spin(self, s: float = 0.0):
        self.rclpy.spin_once(self.node, timeout_sec=s)

    def call(self, cli, req, timeout: float = 10.0):
        fut = cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            self.spin(0.01)
        return fut.result() if fut.done() else None

    def arm(self, on: bool):
        r = self.call(self._arm, self._SetBool.Request(data=bool(on)))
        return bool(r and r.success), (r.message if r else "no reply")

    def move_to(self, rev: float):
        q = self._SetFloat.Request()
        q.data = float(rev)
        r = self.call(self._move, q, timeout=60.0)
        return bool(r and r.success), (r.message if r else "no reply")

    def fault_call_async(self, ms: float):
        q = self._SetFloat.Request()
        q.data = float(ms)
        return self._fault.call_async(q)


class StreamBroken(RuntimeError):
    """The publisher thread can no longer stream (frame build/send error, or the thread died)."""


class SetpointStreamer:
    """The ONLY owner of the :5557 PUB socket: its own thread creates, binds, sends on and closes it
    (ZMQ sockets are not thread-safe; the main thread never touches it).  It publishes at most one
    frame per 25 ms slot of a fixed wall-clock grid (``g0 + n*T_KNOT``), from whatever source the main
    thread installed with ``set_source``; ``None`` = publish nothing.  The frame epoch is the slot
    instant, so epochs never repeat or run backwards."""

    def __init__(self, addr: str):
        self.addr = addr
        self.bound_addr: Optional[str] = None
        self.error: Optional[str] = None
        self.g0: Optional[float] = None
        self.sent: List[Tuple[float, int, float, float]] = []   # (wall s, knot_epoch_us, hand u0, hand v0)
        self._src: Optional[Callable[[float], dict]] = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._th = threading.Thread(target=self._run, name="setpoint-pub", daemon=True)

    def start(self, timeout: float = 5.0) -> "SetpointStreamer":
        self._th.start()
        if not self._ready.wait(timeout) or self.bound_addr is None:
            raise RuntimeError("setpoint streamer could not bind %s: %s" % (self.addr, self.error))
        return self

    def set_source(self, src: Optional[Callable[[float], dict]]):
        self._src = src                    # one reference store: atomic for the reading thread

    @property
    def source(self) -> Optional[Callable[[float], dict]]:
        return self._src

    def broken(self) -> Optional[str]:
        """Why the stream cannot be trusted to hold an armed output (None = streaming as asked)."""
        if self.error:
            return self.error
        if self._ready.is_set() and not self._th.is_alive() and not self._stop.is_set():
            return "the publisher thread has died"
        return None

    def check(self):
        why = self.broken()
        if why:
            raise StreamBroken(why)

    def slot_at_or_after(self, t: float) -> float:
        n = math.ceil((t - self.g0) / T_KNOT - 1e-9)
        return self.g0 + n * T_KNOT

    def close(self):
        self._src = None
        self._stop.set()
        self._th.join(timeout=2.0)

    def _run(self):
        import msgpack
        import zmq
        ctx = zmq.Context()
        pub = ctx.socket(zmq.PUB)
        pub.setsockopt(zmq.LINGER, 0)
        try:
            pub.bind(self.addr)
        except zmq.ZMQError as e:
            self.error = str(e)
            pub.close()
            ctx.term()
            self._ready.set()
            return
        self.bound_addr = pub.getsockopt(zmq.LAST_ENDPOINT).decode()
        self.g0 = time.time()
        self._ready.set()
        last_n = None
        try:
            while not self._stop.is_set():
                now = time.time()
                n = int((now - self.g0) // T_KNOT)
                src = self._src
                if src is not None and n != last_n:
                    try:
                        cmd = src(self.g0 + n * T_KNOT)
                        pub.send_multipart([b"setpoint", msgpack.packb(cmd, use_bin_type=True)])
                        self.sent.append((now, cmd["knot_epoch_us"], cmd.get("hand_rev"), cmd.get("hand_vel_rps")))
                    except Exception as e:       # recorded; the main thread aborts the run on it
                        self.error = "frame build/send failed: %r" % (e,)
                    last_n = n
                self._stop.wait(max(0.0005, self.g0 + (n + 1) * T_KNOT + 0.0005 - time.time()))
        finally:
            pub.close()
            ctx.term()


class CellSource:
    """One cell's frames as a function of the slot instant.  Before ``t0`` is set: a TRUE hold at the
    stroke start (every Knot = start, v = 0).  After: frame kf = (epoch - t0)/T_KNOT of the stroke plan,
    Knot m at plan time (kf + m)*T_KNOT (``scp.frame_knots``).

    What holds, Knot by Knot (pinned by ``test_committed_knots_never_change_across_a_cell``): a Knot
    INSTANT carries the same position and velocity in every frame that carries it, through hold ->
    stroke -> end hold, committed and tentative alike.  The hold -> stroke join is exact, not merely
    continuous: the plan (``hand_stroke_cut.stroke_profile``) reads exactly (start, 0) for
    t <= ``PRE_HOLD_S`` (0.5 s), and t0 lies at least ``STROKE_LEAD_S`` (0.6 s, 24 slots) after the
    arm reply, so a frame built after t0 is known has kf <= -24 and all 7 of its Knots at t < 0: the
    hold frame's values.  The end hold is the plan's terminal value in every frame.  The one change is
    the plan-change cell's, and it is the experiment: frames stamped from the install instant on carry
    the change only in Knots at >= install + CK*T_KNOT, which every earlier frame carried as TENTATIVE
    Knots, so a COMMITTED Knot never changes value."""

    def __init__(self, stroke: BenchStroke, install: Optional["scp.Install"] = None):
        self.stroke, self.install = stroke, install
        self.t0: Optional[float] = None
        start = stroke.start
        self._hold = lambda t: (start, 0.0)              # noqa: E731

    def __call__(self, epoch_s: float) -> dict:
        t0 = self.t0
        if t0 is None:
            return deep_cmd(self._hold, 0, int(round(epoch_s * 1e6)))
        kf = int(round((epoch_s - t0) / T_KNOT))
        return deep_cmd(self.stroke.plan, kf, int(round(epoch_s * 1e6)), install=self.install)


class HoldSource:
    """A true hold: every Knot at ``rev``, v = 0, a = 0 (run_real's belt-and-braces disarm streams it)."""

    def __init__(self, rev: float):
        self.rev = float(rev)

    def __call__(self, epoch_s: float) -> dict:
        return deep_cmd(lambda t: (self.rev, 0.0), 0, int(round(epoch_s * 1e6)))


def _spin_until(io, t_wall: float, sample: Optional[Callable[[], None]] = None):
    while True:
        left = t_wall - time.time()
        if left <= 0:
            return
        io.spin(min(0.01, left))
        if sample is not None:
            sample()


def _wait(io, seconds: float):
    """Spin rclpy for ``seconds`` (sleep if rclpy is gone).  A Ctrl-C propagates."""
    end = time.time() + seconds
    while True:
        left = end - time.time()
        if left <= 0:
            return
        try:
            io.spin(min(0.01, left))
        except Exception:                          # noqa: BLE001  (rclpy torn down: just wait)
            time.sleep(min(0.01, left))


def _stream_for(io, seconds: float) -> bool:
    """The publisher thread streams on while this waits ``seconds``.  A Ctrl-C here is DEFERRED (the
    return value says one came): this wait is what makes a disarm safe, so it is never cut short."""
    end = time.time() + seconds
    interrupted = False
    while time.time() < end:
        try:
            _wait(io, end - time.time())
        except KeyboardInterrupt:
            interrupted = True
            print("Ctrl-C deferred: the stream keeps holding the Hand until %.1f s after the disarm" % seconds)
    return interrupted


def disarm_streaming(io, tries: Optional[int] = None) -> Tuple[bool, str, int, bool]:
    """Disarm WHILE the stream runs.  A refused, unanswered, raising or Ctrl-C'd request is retried,
    up to ``tries`` (``DISARM_TRIES``) requests ``DISARM_RETRY_S`` apart, the stream holding throughout;
    a confirmed one is followed by ``POST_DISARM_S`` more of stream (the bridge stages the disarm to its
    next 10 Hz heartbeat).  It NEVER stops the stream: the caller stops it only on a confirmed disarm.
    Returns (confirmed, last reply message, requests sent, a Ctrl-C was deferred)."""
    tries = DISARM_TRIES if tries is None else tries
    interrupted, msg, n = False, "", 0
    for n in range(1, tries + 1):
        try:
            ok, msg = io.arm(False)
        except KeyboardInterrupt:
            interrupted, ok, msg = True, False, "interrupted by Ctrl-C (the request may be in flight)"
        except Exception as e:                     # noqa: BLE001
            ok, msg = False, "raised %r" % (e,)
        if ok:
            interrupted |= _stream_for(io, POST_DISARM_S)
            return True, msg, n, interrupted
        print("DISARM request %d of %d not confirmed (%s); the stream keeps holding the Hand" % (n, tries, msg))
        if n < tries:
            interrupted |= _stream_for(io, DISARM_RETRY_S)
    return False, msg, n, interrupted


def armed_held_text(streamer: SetpointStreamer, msg: str, n: int) -> str:
    src = streamer.source
    try:
        held = "%.2f rev" % src(time.time() + 3600.0)["hand_rev"] if src is not None else "?"
    except Exception:                              # noqa: BLE001
        held = "?"
    bar = "!" * 100
    return "\n".join([
        bar,
        "SETPOINT OUTPUT MAY STILL BE ARMED: %d disarm request(s) not confirmed (last: %s)." % (n, msg),
        "This probe KEEPS STREAMING the cell's plan, which ends in a hold at %s (v = 0), so the Hand" % held,
        "stays held; it retries the disarm every %.0f s and never stops the stream by itself. Operator:" % DISARM_RETRY_S,
        "  1. Disarm from another terminal:",
        "       ros2 service call /set_setpoint_output std_srvs/srv/SetBool \"{data: false}\"",
        "     The launch console prints 'setpoint output DISARMED'; this probe's next retry then confirms and it exits.",
        "  2. If that call gets no reply either, or the Hand moves: press the E-stop button.",
        "  3. Only after 1 or 2, Ctrl-C here. Ctrl-C stops the stream: an output still armed then trips the",
        "     firmware's SETPOINT_STALE E-stop within 250 ms.",
        bar])


def hold_until_disarmed(io, streamer: SetpointStreamer, msg: str, n: int) -> bool:
    """The output may still be armed and the stream is what holds the Hand: keep it streaming, retry
    the disarm every ``DISARM_RETRY_S``, and return only on a confirmed disarm (after ``POST_DISARM_S``
    more of stream) or the operator's Ctrl-C.  A broken stream holds nothing: say so, return at once."""
    print(armed_held_text(streamer, msg, n))
    while True:
        why = streamer.broken()
        if why:
            print("THE SETPOINT STREAM IS BROKEN (%s): it holds nothing. The firmware's SETPOINT_STALE E-stop "
                  "is the net; press the E-stop button if the Hand moves." % why)
            return False
        try:
            _wait(io, DISARM_RETRY_S)
            try:
                ok, m = io.arm(False)
            except Exception as e:                 # noqa: BLE001
                ok, m = False, "raised %r" % (e,)
        except KeyboardInterrupt:
            print("Ctrl-C: the operator stops the stream with the output possibly ARMED; the firmware's "
                  "SETPOINT_STALE E-stop takes over within 250 ms.")
            return False
        if ok:
            print("disarm confirmed (%s); streaming %.1f s more, then stopping" % (m, POST_DISARM_S))
            _stream_for(io, POST_DISARM_S)
            return True
        print("disarm still not confirmed (%s); still streaming the hold" % m)


def _kv_int(kv: Dict[str, str], key: str) -> int:
    try:
        return int(float(kv.get(key) or 0))
    except ValueError:
        return 0


def real_cell(io: "RosIO", streamer: SetpointStreamer, stroke: BenchStroke, phase: str, delay_ms: int,
              change: bool, a) -> dict:
    """One armed cell (see the module docstring).  The row carries ``_timing`` (wall s) for the tests.

    Exit invariant: once the arm has been requested, the stream stops only after a CONFIRMED disarm
    plus ``POST_DISARM_S`` of stream.  An unconfirmed disarm leaves the cell's source streaming (row
    ABORT, "DISARM NOT CONFIRMED") for run_real's finally, which holds it until a confirmed disarm or
    the operator's Ctrl-C.  A Ctrl-C during the disarm or its stream is deferred and re-raised after."""
    row = dict(phase=phase, delay_ms=delay_ms, plan_change=int(change), status="OK", stop=0, stop_kind="",
               hold_started=0, ev_to_hold_ms_ub="", dev_max_rev="", latch_dev_rev="", latch=0,
               refusal_latch=0, fault=0, fault_state="", rearm_ok=0, fwd_lat_max_ms="",
               stop_event_lat_ms="", stop_final_p="", stop_stroke_t="", note="")
    timing: Dict[str, float] = {}
    row["_timing"] = timing
    ok, msg = io.move_to(stroke.start)             # disarmed: the last cell ended POST_DISARM_S after its disarm
    if not ok:
        row.update(status="ABORT", note="move_to start: %s (a refused Hand move is never retried)" % msg)
        return row
    t_phase = stroke.phase_t[phase]
    install = None
    if change:
        sgn = -1.0 if stroke.plan(t_phase)[0] > 0.5 * (stroke.start + stroke.top) else 1.0
        t_inst = t_phase + 0.01
        install = scp.Install(t_inst, bounded_change(stroke.plan, t_inst, sgn * a.change_rev,
                                                     lo=stroke.start, hi=stroke.top))
    src = CellSource(stroke, install)
    refusal = [False]

    def watch():                                   # a broken stream is noticed within one 10 ms spin
        streamer.check()

    def sample():
        watch()
        if io.kv.get("sched_hold_latched") == "1":
            refusal[0] = True

    arm_sent = deferred_ctrl_c = False
    streamer.set_source(src)                       # the hold starts streaming now
    try:
        _spin_until(io, time.time() + PRE_ARM_STREAM_S, watch)
        timing["arm_req"] = time.time()
        arm_sent = True
        ok, msg = io.arm(True)                     # the thread keeps streaming the hold through the call
        timing["arm_reply"] = time.time()
        watch()
        if not ok:
            row.update(status="ABORT", note="arm refused: %s" % msg)
        else:
            src.t0 = timing["t0"] = streamer.slot_at_or_after(timing["arm_reply"] + STROKE_LEAD_S)
            base = dict(io.kv)
            log0 = len(io.log)
            _spin_until(io, src.t0 + t_phase - a.svc_lead_ms / 1e3, sample)
            fut = io.fault_call_async(float(delay_ms))
            timing["fault_call"] = time.time()
            _spin_until(io, src.t0 + stroke.duration + END_HOLD_S, sample)   # the end hold is still streaming
            kv = dict(io.kv)
            reply = fut.result() if (fut is not None and fut.done()) else None
            d_delays = _kv_int(kv, "fwd_fault_delays") - _kv_int(base, "fwd_fault_delays")
            if reply is None or not reply.success or d_delays != 1:
                row.update(status="NO-STALL", note="stall not confirmed: /fwd_fault_delay %s, fwd_fault_delays delta %d "
                           "(want 1), fwd_fault_refused %s; excluded from the stall criteria" % (
                               "no reply" if reply is None else ("ok" if reply.success else "REFUSED: %s" % reply.message),
                               d_delays, kv.get("fwd_fault_refused", "?")))
            ev = [m for (_, m) in io.log[log0:] if "STOP_EVENT" in m]
            if ev:
                e, parts = ev[0], ev[0].split()
                # 'firmware STOP_EVENT #<seq> <group> <kind>: entry <wall s>, final [..] rev, latched N, event->forwarder X ms'
                row["stop"] = 1
                row["stop_kind"] = ("C1" if "C1" in e else "C2" if "C2" in e
                                    else (parts[4].rstrip(":") if len(parts) > 4 else "?"))
                try:
                    row["stop_final_p"] = float(e.split("final [")[1].split("]")[0].split()[-1])
                    row["stop_event_lat_ms"] = float(e.rsplit("event->forwarder", 1)[1].split()[0])
                    row["stop_stroke_t"] = round(float(e.split("entry ")[1].split(",")[0]) - src.t0, 3)
                except (IndexError, ValueError):
                    pass
                row["hold_started"] = int(_kv_int(kv, "fwd_hold_frames") > _kv_int(base, "fwd_hold_frames"))
                row["ev_to_hold_ms_ub"] = kv.get("fwd_hold_ev_to_hold_ms_max", "")
            row["latch_dev_rev"] = kv.get("max_dev_value", "")
            row["fwd_lat_max_ms"] = kv.get("fwd_lat_max_ms", "")
            row["refusal_latch"] = int(refusal[0])
            fs = str(kv.get("fault_state", "NONE"))
            row["fault_state"] = fs
            row["fault"] = int(fs.upper() not in ("NONE", "OK", ""))
            row["latch"] = int("MAX_DEV" in fs.upper() or kv.get("guard_fault_leg", "none") not in ("none", "-1", ""))
    except StreamBroken as e:
        row.update(status="ABORT", note="setpoint streamer: %s (disarmed at once: the stream could not hold "
                                        "the Hand; the firmware's SETPOINT_STALE E-stop is the net)" % e)
    finally:
        if arm_sent:                               # disarm WHILE the cell's plan (its end hold) still streams
            timing["disarm_req"] = time.time()
            d_ok, d_msg, d_n, deferred_ctrl_c = disarm_streaming(io)
            timing["disarm_done"] = time.time()
            if d_ok:
                streamer.set_source(None)          # disarmed and drained: stopping the stream is harmless
                if d_n > 1:
                    row["note"] = (row["note"] + "; " if row["note"] else "") + "disarm confirmed at request %d" % d_n
            else:                                  # the stream stays ON; run_real's finally holds it
                row.update(status="ABORT", note=(row["note"] + "; " if row["note"] else "")
                           + "DISARM NOT CONFIRMED after %d request(s): %s" % (d_n, d_msg))
        else:
            streamer.set_source(None)              # never armed: stopping the stream is harmless
    if deferred_ctrl_c:
        raise KeyboardInterrupt
    if row["status"] == "ABORT":
        return row
    t_rel = time.monotonic() + 3.0
    while time.monotonic() < t_rel and io.kv.get("fwd_hold_active_hand", "0") != "0":
        io.spin(0.05)
    row["rearm_ok"] = int(io.kv.get("fwd_hold_active_hand", "0") == "0"
                          and str(io.kv.get("fault_state", "NONE")).upper() in ("NONE", "OK"))
    if row["stop_final_p"] not in ("", None) and float(row["stop_final_p"]) > stroke.limit:
        row.update(status="ABORT", note="STOP ended past the stroke clip %.2f" % stroke.limit)
    return row


def stale_tail_instructions(row: dict, next_cell: Optional[int], top_stop: float) -> str:
    nxt = ("python tools/probes/fw54_bench_stall.py --top-stop %g --grid stale-tail --tail-cell %d"
           % (top_stop, next_cell)) if next_cell else "nothing: that was the last tail cell"
    return "\n".join([
        "STALE TAIL: %s faulted as EXPECTED (fault_state=%s). The probe has disarmed and stops here."
        % (_cell(row), row.get("fault_state")),
        "It did NOT clear errors and will NOT move the Hand. Before the next tail cell, the operator:",
        "  1. Confirms the Hand is still and notes its position (console hand7 line or /robot_state).",
        "  2. Keeps this .txt and .csv and notes fault_state from /link_status.",
        "  3. Clears the latch: ros2 service call /clear_errors std_srvs/srv/Trigger",
        "  4. If the Hand drive shows any error or MISSING_ESTIMATE, re-homes it before anything else:",
        "     the home is USB-only and needs the launch DOWN: stop the launch, run",
        "     python tests/hardware/bench_hand_frame_bench.py home, relaunch with the same launch line, wait 10 s.",
        "  5. Parks it: ros2 service call /hand_move_to jugglebot_interfaces/srv/SetFloat \"{data: 0.3}\"",
        "     and confirms 0.30 +- 0.02 rev and fault_state NONE.",
        "  6. Runs: %s" % nxt])


def run_real(a, io=None) -> int:
    stroke = BenchStroke(a.top_stop, a.peak_vel, a.accel)
    tail = a.grid == "stale-tail"
    cells = grid(a.grid)
    arg_refusals = []
    if tail:
        if not 1 <= a.tail_cell <= len(cells):
            arg_refusals.append("--tail-cell %d: the stale tail has cells 1..%d" % (a.tail_cell, len(cells)))
        cells = cells[a.tail_cell - 1:]
    elif a.tail_cell != 1:
        arg_refusals.append("--tail-cell is only for --grid stale-tail")
    bad = validate_frames(stroke)
    if io is None:                                         # pragma: no cover  (bench only)
        io = RosIO()
    for _ in range(100):
        io.spin(0.05)
        if io.kv:
            break
    refusals = arg_refusals + preflight(io.kv) + ["pump rejected " + b for b in bad[:3]]
    refusals += funnel_refusals(a.pub_addr)
    print("stroke: %.2f -> %.2f rev (top stop %.2f), peak %.1f rev/s, accel %.0f, %.2f s; phases %s"
          % (stroke.start, stroke.top, a.top_stop, stroke.peak_vel, stroke.accel, stroke.duration,
             {k: round(v, 3) for k, v in stroke.phase_t.items()}))
    print("grid %s: %d cell(s)%s" % (a.grid, len(cells), " (EXPECTS the SETPOINT_STALE E-stop)" if tail else ""))
    if refusals:
        print("REFUSED:\n  " + "\n  ".join(refusals))
        return 2
    if a.validate_only:
        print("validate-only: all preflight checks pass; %d frames accepted by the pump" % (int(stroke.duration / T_KNOT) + 4))
        return 0
    try:
        streamer = SetpointStreamer(a.pub_addr).start()
    except RuntimeError as e:
        print("REFUSED: %s" % e)
        return 2
    rows: List[dict] = []
    interrupted = False
    mode = "bench-stale-tail" if tail else "bench"
    try:
        time.sleep(1.0)                                    # the forwarder's SUB (re)connects to the new PUB
        for i, (ph, d, ch) in enumerate(cells):
            row = real_cell(io, streamer, stroke, ph, d, ch, a)
            if streamer.error and row["status"] == "OK":
                row.update(status="ABORT", note="setpoint streamer: %s" % streamer.error)
            if tail and row["status"] == "OK":
                if row["fault"] and "STALE" in str(row["fault_state"]).upper() and not row["latch"]:
                    row["status"] = "STALE-EXPECTED"
                elif row["fault"] or row["latch"]:
                    row.update(status="ABORT", note="UNEXPECTED fault in the stale tail: %s" % row["fault_state"])
                else:
                    row["status"] = "NO-STALE"
            rows.append(row)
            print("%-8s D=%3d %-5s %-14s stop=%s %s latch=%s fault=%s(%s) rearm=%s %s" % (
                ph, d, "chg" if ch else "nochg", row["status"], row["stop"], row["stop_kind"], row["latch"],
                row["fault"], row["fault_state"], row["rearm_ok"], row["note"]))
            if row["status"] == "STALE-EXPECTED":
                nxt = a.tail_cell + i + 1
                print(stale_tail_instructions(row, nxt if nxt <= len(STALE_TAIL) else None, a.top_stop))
                break
            if row["status"] in ("ABORT", "NO-STALL") or (not tail and (row["latch"] or row["fault"])):
                print("ABORT CRITERION: stopping the run (see status / note / latch / fault)")
                break
    except KeyboardInterrupt:
        interrupted = True
        print("INTERRUPTED: disarming with the stream still on, then writing the rows collected so far")
    finally:
        # Belt and braces, and the one place an unconfirmed disarm is resolved.  A source still
        # installed means a cell left the output possibly ARMED (its disarm unconfirmed, or the cell cut
        # short): keep streaming it.  Otherwise stream a true hold at the last commanded position.
        # Either way: disarm, stream POST_DISARM_S more, and only then close the socket.
        if streamer.source is None:
            streamer.set_source(HoldSource(streamer.sent[-1][2] if streamer.sent else stroke.start))
        d_ok, d_msg, d_n, d_int = disarm_streaming(io)
        interrupted = interrupted or d_int
        if not d_ok:
            hold_until_disarmed(io, streamer, d_msg, d_n)
        streamer.close()
        csv_path, text, ok = write_outputs(rows, mode, a.out_dir, a.unchanged_bound_ms, planned=len(cells),
                                           tail=tail, header_note=", INTERRUPTED" if interrupted else "")
        print(text + "\n->", csv_path)
    if interrupted or any(r["status"] in ("ABORT", "NO-STALL") for r in rows):
        return 2
    if not tail and any(int(r["latch"]) or int(r["fault"]) for r in rows):
        return 2
    return 0 if ok else 1


def run_dry(a) -> int:
    if a.grid == "stale-tail":
        print("REFUSED: the stale tail has no dry-run: the twin does not model the SETPOINT_STALE E-stop")
        return 2
    stroke = BenchStroke(a.top_stop, a.peak_vel, a.accel)
    bad = validate_frames(stroke)
    refusals = preflight(twin_kv()) + ["pump rejected " + b for b in bad[:3]]
    print("stroke: %.2f -> %.2f rev (top stop %.2f), peak %.1f rev/s, %.2f s; phases %s"
          % (stroke.start, stroke.top, a.top_stop, stroke.peak_vel, stroke.duration,
             {k: round(v, 3) for k, v in stroke.phase_t.items()}))
    print("preflight on the synthetic good kv: %s" % ("clean" if not refusals else refusals))
    assert len(preflight(dict(twin_kv(), fwd_fault_injection="0", rig_bench="0"))) == 2, "preflight must refuse both"
    if refusals:
        return 2
    rows = [dry_cell(stroke, ph, d, ch, a.change_rev) for (ph, d, ch) in grid(a.grid)]
    if not a.no_wire_check:
        ok, msg = wire_check()
        print(msg, "->", "ok" if ok else "FAILED")
        if not ok:
            return 2
    csv_path, text, ok = write_outputs(rows, "dryrun", a.out_dir, a.unchanged_bound_ms, planned=len(rows))
    print(text + "\n->", csv_path)
    return 0 if ok else 1


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dry-run", action="store_true", help="whole sequence on the twin + a real forwarder on loopback")
    ap.add_argument("--validate-only", action="store_true", help="live preflight + frame validation, no motion")
    ap.add_argument("--top-stop", type=float, required=True,
                    help="the BENCH Hand's measured top stop (rev); the bench stroke is SHORTER than the robot's")
    ap.add_argument("--peak-vel", type=float, default=40.0)
    ap.add_argument("--accel", type=float, default=hsc.STROKE_ACCEL_DEFAULT)
    ap.add_argument("--grid", choices=GRIDS, default="full",
                    help="full (48 cells) / reduced (20), both D <= 160 ms; stale-tail (D 200, 240: EXPECTS "
                         "the SETPOINT_STALE E-stop, stops after the first fault)")
    ap.add_argument("--tail-cell", type=int, default=1,
                    help="--grid stale-tail only: start at this tail cell (1-based), after the operator "
                         "cleared the previous cell's expected fault")
    ap.add_argument("--svc-lead-ms", type=float, default=40.0, help="fault call issued this long before the phase instant")
    ap.add_argument("--change-rev", type=float, default=0.5, help="tentative-tail offset for plan_change=yes")
    ap.add_argument("--pub-addr", default="tcp://*:5557")
    ap.add_argument("--unchanged-bound-ms", type=int, default=BOUND_NO_STOP_UNCHANGED,
                    help="criterion 2 bound (the twin puts the bench stroke's first unchanged STOP at 138-144 ms)")
    ap.add_argument("--no-wire-check", action="store_true")
    ap.add_argument("--out-dir", default=None)
    return ap.parse_args(argv)


def main(argv=None) -> int:
    a = parse_args(argv)
    try:
        return run_dry(a) if a.dry_run else run_real(a)
    except ValueError as e:
        print("REFUSED: %s" % e)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
