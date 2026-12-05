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

WHAT COUNTS AS A STOP (BUG-182, bench Sitting 2026-12-05 second run).  The bridge logs every relayed
firmware STOP_EVENT as one /rosout WARN, ``firmware STOP_EVENT #<seq> <Hand|Legs> <C1_STOP|C2_STOP|
RESUME>: entry <wall s>, final [..] rev, latched N, event->forwarder X ms``.  The probe classifies
each event by its OWN entry time (never by arrival order, and never ``ev[0]``): a STALL STOP is a
non-RESUME event with entry in [t0, the disarm request); a non-RESUME event with entry after the
disarm request is the DISARM-EDGE STOP (the firmware's lane cover expiring at rest, in EVERY cell, not a
stall); a RESUME whose entry precedes the arm request is the previous armed period's, logged after the
arm.  The old probe took the first STOP_EVENT line after the arm and so counted that carried-over
RESUME as the cell's stop (19 of 20 cells "stopped" at D = 30 ms).  The three are separate CSV columns.

THE STROKE RAN (HIJACK).  /hand_telemetry ``pos_meas`` (100 Hz) is recorded per cell.  Before the
stroke clock t0 the Hand must sit within ``HAND_START_TOL_REV`` (0.10 rev, hand_stroke_cut's
``CMD_TOL_REV``) of the stroke start from the arm request on, because every streamed frame is a true
hold there; the BUG-182 signature is a slew at 1 rev/s to an OLD position (2.376 rev) while armed.
It is checked live: a violation disarms at once (streaming a hold at the start) and the cell is HIJACK.
A cell with no stall STOP and no forwarder hold must also peak within ``PEAK_TOL_REV`` (0.2 rev) of the planned top
(a stop or a hold legitimately ends the stroke short; the measured full-grid strokes of 2026-12-05 peaked 9.49-9.53 against 9.40).  HIJACK
and NO-TELEMETRY (no pos_meas samples: the stroke cannot be verified) abort the run like ABORT and the
row records where the Hand went.

THE STREAM NEVER STOPS WHILE THE OUTPUT MAY BE ARMED, on any exit path: every disarm is requested
with the stream on and is followed by ``POST_DISARM_S`` of stream; a refused or unanswered disarm is
retried (``DISARM_TRIES``); if it is still unconfirmed the probe prints an operator block and keeps
streaming the hold, retrying, until a confirmed disarm or the operator's Ctrl-C.  A Ctrl-C during a
disarm or its stream is deferred.  A broken publisher thread is noticed within one 10 ms spin and
the probe disarms at once (no stream can follow then; the firmware's SETPOINT_STALE E-stop is the net).

GRIDS (owner 2026-12-05).  ``--grid full`` (48 cells: 3 phases x D 30..160 ms x plan change no/yes)
and ``--grid reduced`` (20 cells) hold only D <= 160 ms.  There is NO stale tail: the bridge caps the
injected delay at 300 ms (``FAULT_MAX_MS``) and the firmware's SETPOINT_STALE E-stop is only guaranteed
from a 350 ms gap, so the bench cannot show it (the 2026-12-05 tail cells D = 200/240 never faulted,
BUG-181); the E-stop is covered by the firmware native test, not by this probe.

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

The verdict is mechanical (see ``verdict``) and quotes BUG-182's ``pass:``; exit 0 = all criteria
pass, 1 = fail, 2 = refused/abort (including HIJACK).
Outputs: temp/probes/fw54_bench_stall_<mode>_<stamp>.csv and .txt.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import re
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
# Owner 2026-12-05: the main grids stop at D = 160 ms (the stale tail was removed: see GRIDS above).
MAIN_MAX_DELAY_MS = 160
DELAYS_MS = (30, 50, 66, 80, 100, 120, 140, 160)
REDUCED_DELAYS_MS = (30, 66, 100, 140, 160)
GRIDS = ("full", "reduced")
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
BOUND_NO_STOP_UNCHANGED = 120    # BUG-182 pass: no stall STOP for D <= this at any phase, plan unchanged
HOLD_WITHIN_MS = FRAME_PERIOD_MS   # INFO only since BUG-182: the bench has only the lifetime-max latency
HAND_START_TOL_REV = hsc.CMD_TOL_REV   # 0.10 rev: Hand vs stroke.start from the arm request to t0 (a true hold)
PEAK_TOL_REV = 0.2               # a cell with no stall STOP: Hand peak within this of the planned top (BUG-182 pass)
PEAK_WINDOW_TAIL_S = 0.3         # peak sought in [t0, t0 + stroke duration + this]
# ev_to_hold_ms_ub: an UPPER BOUND on this cell's STOP_EVENT -> hold latency.  The twin gives the exact
#   per-cell value; /link_status only has the forwarder-LIFETIME max (fwd_hold_ev_to_hold_ms_max), which
#   bounds every earlier cell's value too, so a bench cell can only be confirmed <= it.
# dev_max_rev: the twin's per-cell peak guard deviation (dry-run only; blank on the bench).
# latch_dev_rev: the bench's max_dev_value, the deviation the firmware FREEZES at a MAX_DEVIATION latch
#   crossing (0 = no latch crossed).  Not a per-cell peak: never compare it with dev_max_rev.
# latch: a MAX_DEVIATION latch (the twin's E-STOP; the bench's guard_fault_leg or a MAX_DEV fault_state).
# refusal_latch: the Hand group's refusal latch (resume refused after a STOP; cleared by disarm/re-arm).
#   Informational, NOT a MAX_DEVIATION latch and not a pass criterion.
# stop / stop_kind / stop_group / stop_final_p / stop_stroke_t / stop_after_fault_ms / stop_event_lat_ms: the
#   cell's first STALL STOP (non-RESUME, entry in [t0, disarm request)); stop_after_fault_ms = its entry minus
#   the instant /fwd_fault_delay was called (the stall itself starts up to svc_lead + one frame later).
# disarm_stop: non-RESUME STOP events with entry after the disarm request (the firmware's lane cover expiring
#   at rest); disarm_stop_after_ms the first one's entry minus the disarm request.  resume_at_arm: RESUME events
#   logged in this cell whose entry precedes the arm request (the previous period's).  carryin_stop: non-RESUME
#   events logged here whose entry precedes the arm request (a previous cell's disarm STOP arriving late).
# stroke_ran: 1/0 (n/a-twin); hand_at_arm_rev: pos_meas at the arm reply; hand_pre_t0_dev_rev: max |pos - start|
#   from the arm request to t0; hand_peak_rev: peak in [t0, end]; hand_end_rev: last sample of the cell.
# arm_releases: how many arm edges released a hold/stop/pending group during this cell (forwarder counter delta).
CSV_FIELDS = ("phase", "delay_ms", "plan_change", "status", "stop", "stop_kind", "stop_group",
              "stop_after_fault_ms", "stop_stroke_t", "stop_final_p", "stop_event_lat_ms", "hold_started",
              "ev_to_hold_ms_ub", "dev_max_rev", "latch_dev_rev", "latch", "refusal_latch", "fault",
              "fault_state", "rearm_ok", "fwd_lat_max_ms", "disarm_stop", "disarm_stop_after_ms",
              "resume_at_arm", "carryin_stop", "stroke_ran", "hand_at_arm_rev", "hand_pre_t0_dev_rev",
              "hand_peak_rev", "hand_end_rev", "arm_releases", "note")
OK_STATUSES = ("OK", "OK-twin")
NON_OK_ABORT = ("ABORT", "NO-STALL", "HIJACK", "NO-TELEMETRY")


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
                stop=int(r.stop), stop_kind=kind, stop_group="n/a-twin", stop_after_fault_ms="",
                disarm_stop="n/a-twin", disarm_stop_after_ms="", resume_at_arm="n/a-twin",
                carryin_stop="n/a-twin", stroke_ran="n/a-twin", hand_at_arm_rev="", hand_pre_t0_dev_rev="",
                hand_peak_rev="", hand_end_rev="", arm_releases="",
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


def _ints(rows, key) -> List[int]:
    out = []
    for r in rows:
        v = _num(r.get(key))
        if v is not None:
            out.append(int(v))
    return out


def verdict(rows: List[dict], unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED,
            planned: Optional[int] = None) -> Tuple[bool, List[str]]:
    """Mechanical pass criteria for a grid (D <= 160 ms); returns (all_pass, report lines).  They quote the
    ``pass:`` of BUG-182 (map/bug-stream-forwarder-keeps-a-stop-that-arrives-after-hold-clear.md).

    ``planned`` is the number of cells the run set out to fly: an aborted, refused or interrupted run
    fails criterion 0, so it can never print an overall PASS."""
    main = [r for r in rows if int(r["delay_ms"]) <= MAIN_MAX_DELAY_MS]
    ok_rows = [r for r in main if r["status"] in OK_STATUSES]
    n_plan = len(main) if planned is None else planned
    lines, results = [], []

    def crit(name, bad):
        results.append(not bad)
        lines.append("%-4s %s%s" % ("PASS" if not bad else "FAIL", name,
                                    "" if not bad else "  <- " + "; ".join(bad[:6])))

    not_ok = ["%s=%s" % (_cell(r), r["status"]) for r in main
              if r["status"] not in OK_STATUSES and not r["status"].startswith("NOT")]
    not_ok += ["%s=stroke did not run" % _cell(r) for r in ok_rows if str(r.get("stroke_ran", "1")) == "0"]
    if n_plan > len(main):
        not_ok.append("%d planned cell(s) never ran" % (n_plan - len(main)))
    crit("every one of the %d planned cells ran OK and its stroke ran (no ABORT, HIJACK, NO-STALL or missing cell)"
         % n_plan, not_ok)
    crit("no stall STOP for D <= %d ms at any phase with the plan unchanged" % unchanged_bound_ms,
         [_cell(r) for r in ok_rows if int(r["delay_ms"]) <= unchanged_bound_ms
          and not int(r["plan_change"]) and int(r["stop"])])
    crit("no MAX_DEVIATION latch and no Fault in ANY cell",
         [_cell(r) for r in ok_rows if int(r["latch"]) or int(r["fault"])])
    crit("recovery by disarm and re-arm alone (no CLEAR_ERRORS) in every cell",
         [_cell(r) for r in ok_rows if str(r["rearm_ok"]) not in ("1", "n/a-twin")])
    lines.append("")
    lines.append("INFO disarm-edge STOPs (non-RESUME, entry after the disarm request: the firmware's lane cover "
                 "expiring at rest; never counted as a stall STOP): %s"
                 % ("%d event(s) in %d of %d cell(s)" % (sum(_ints(ok_rows, "disarm_stop")),
                                                          sum(1 for v in _ints(ok_rows, "disarm_stop") if v > 0),
                                                          len(ok_rows))
                    if _ints(ok_rows, "disarm_stop") else "n/a (twin)"))
    lines.append("INFO RESUME events seen at an arm (entry before the arm request: the previous period's): %s"
                 % (sum(_ints(ok_rows, "resume_at_arm")) if _ints(ok_rows, "resume_at_arm") else "n/a (twin)"))
    ci = _ints(ok_rows, "carryin_stop")
    if ci and sum(ci):
        lines.append("INFO non-RESUME STOP events from BEFORE an arm, logged inside the cell (a previous disarm STOP "
                     "arriving late): %d in cell(s) %s" % (sum(ci), "; ".join(
                         _cell(r) for r in ok_rows if _num(r.get("carryin_stop")) and int(r["carryin_stop"]) > 0)[:200]))
    ar = _ints(ok_rows, "arm_releases")
    lines.append("INFO arm edges that released a hold/stop/pending group (fwd_hold_arm_releases): %s"
                 % (("%d of %d cell(s)" % (sum(1 for v in ar if v > 0), len(ar))) if ar else
                    "not reported (twin, or a bridge build without the key)"))
    nostop = [_cell(r) for r in ok_rows if int(r.get("hold_started") or 0) and not int(r["stop"])]
    lines.append("INFO forwarder holds with NO stall STOP event (a predicted hold; its stroke stops short, so the peak check "
                 "is waived): %s" % (("%d cell(s): %s" % (len(nostop), "; ".join(nostop[:8]))) if nostop else "none"))
    rl = [_cell(r) for r in ok_rows if str(r.get("refusal_latch", "")) == "1"]
    lines.append("INFO Hand group refusal latch (resume refused after a STOP, cleared by disarm/re-arm; NOT a "
                 "MAX_DEVIATION latch, not a criterion): %s"
                 % (("%d cell(s): %s" % (len(rl), "; ".join(rl[:8]))) if rl else "none"))
    stalls = [r for r in ok_rows if int(r["stop"])]
    took = [r for r in stalls if int(r.get("hold_started") or 0)]
    lat = [_num(r.get("ev_to_hold_ms_ub")) for r in took if _num(r.get("ev_to_hold_ms_ub")) is not None]
    lines.append("INFO stall STOPs: %d; took a hold: %d%s (event->hold %s; on the bench only the forwarder-LIFETIME max, "
                 "which also covers disarm-edge holds: an upper bound, not a criterion)"
                 % (len(stalls), len(took), "" if not stalls else "; no hold: " + (
                     "; ".join(_cell(r) for r in stalls if r not in took)[:160] or "none"),
                    ("max %.1f ms" % max(lat)) if lat else "n/a"))
    rel = [_num(r.get("stop_after_fault_ms")) for r in stalls if _num(r.get("stop_after_fault_ms")) is not None]
    if rel:
        lines.append("INFO stall STOP entry relative to the /fwd_fault_delay call (ms): min %.0f  max %.0f  (n=%d)"
                     % (min(rel), max(rel), len(rel)))
    lines.append("first stall STOP delay D (ms) per phase / plan change   [BUG-182 pass: none at D <= %d with the plan "
                 "unchanged; the other cells are data]:" % unchanged_bound_ms)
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
    hij = [r for r in main if r["status"] in ("HIJACK", "NO-TELEMETRY")]
    for r in hij:
        lines.append("%s %s: %s" % (r["status"], _cell(r), r.get("note", "")))
    return all(results), lines


def write_outputs(rows: List[dict], mode: str, out_dir: Optional[str] = None,
                  unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED, planned: Optional[int] = None,
                  header_note: str = "") -> Tuple[str, str, bool]:
    out_dir = out_dir or os.path.join(REPO, "temp", "probes")
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(out_dir, "fw54_bench_stall_%s_%s" % (mode, stamp))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(CSV_FIELDS))
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in CSV_FIELDS})
    ok, lines = verdict(rows, unchanged_bound_ms, planned)
    n_plan = len(rows) if planned is None else planned
    text = ["FW 56 bench stall verdict (%s, %d of %d planned cells%s): %s"
            % (mode, len(rows), n_plan, header_note, "PASS" if ok else "FAIL")] + lines
    with open(base + ".txt", "w") as f:
        f.write("\n".join(text) + "\n")
    return base + ".csv", "\n".join(text), ok


# ── STOP_EVENT classification (BUG-182) and the Hand-position checks: pure, tested offline ───────
_EV_RE = re.compile(r"STOP_EVENT #(\d+) (\S+) (\S+): entry ([0-9.]+), final \[([^\]]*)\] rev, "
                    r"latched (\d+), event->forwarder (-?[0-9.]+) ms")


def parse_stop_event(msg: str) -> Optional[dict]:
    """The bridge's /rosout WARN (teensy_bridge_node._fwd_take_stop_events) -> fields, or None.  ``entry`` is
    the firmware's own entry wall time (s); the kind is normalised C1_STOP/C2_STOP -> C1/C2, RESUME stays."""
    m = _EV_RE.search(msg or "")
    if not m:
        return None
    kind = m.group(3)
    final = m.group(5).split()
    return dict(seq=int(m.group(1)), group=m.group(2), kind=kind.replace("_STOP", ""), entry=float(m.group(4)),
                final=(float(final[-1]) if final else None), latched=int(m.group(6)), lat_ms=float(m.group(7)))


def classify_events(msgs: List[str], arm_req: float, t0: float, disarm_req: float) -> dict:
    """Sort a cell's STOP_EVENT lines by their OWN entry time.  stall = non-RESUME with entry in
    [t0, disarm_req); disarm_edge = non-RESUME with entry >= disarm_req; carryin = non-RESUME with entry
    < arm_req (a previous cell's disarm STOP logged late); pre_t0 = non-RESUME in [arm_req, t0) (never
    expected: the stream is a true hold there); resume_at_arm = RESUME with entry < arm_req."""
    out = dict(stall=[], disarm_edge=[], carryin=[], pre_t0=[], resume_at_arm=[], resume_in_cell=[])
    for m in msgs:
        e = parse_stop_event(m)
        if e is None:
            continue
        if e["kind"] == "RESUME":
            out["resume_at_arm" if e["entry"] < arm_req else "resume_in_cell"].append(e)
        elif e["entry"] < arm_req:
            out["carryin"].append(e)
        elif e["entry"] < t0:
            out["pre_t0"].append(e)
        elif e["entry"] < disarm_req:
            out["stall"].append(e)
        else:
            out["disarm_edge"].append(e)
    for k in out:
        out[k].sort(key=lambda e: e["entry"])
    return out


def hand_checks(samples: List[Tuple[float, float]], arm_req: float, arm_reply: float, t0: float,
                t_end: float, start: float, top: float) -> dict:
    """Hand position facts of one cell from (wall s, pos_meas) samples: position at the arm reply, the
    worst |pos - start| from the arm request to t0, the peak in [t0, t_end], the last sample."""
    pre = [(t, p) for (t, p) in samples if arm_req <= t <= t0]
    at_arm = [p for (t, p) in samples if t <= arm_reply]
    run = [p for (t, p) in samples if t0 <= t <= t_end]
    return dict(n=len(samples), at_arm=(at_arm[-1] if at_arm else None),
                pre_dev=(max(abs(p - start) for _t, p in pre) if pre else None),
                peak=(max(run) if run else None), end=(samples[-1][1] if samples else None))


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
        from jugglebot_interfaces.msg import HandTelemetryMessage
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node("fw54_bench_stall")
        self.kv: Dict[str, str] = {}
        self.log: List[Tuple[float, str]] = []
        self.hand: List[Tuple[float, float]] = []         # (wall s at receipt, /hand_telemetry pos_meas rev)
        self.node.create_subscription(HandTelemetryMessage, "/hand_telemetry",
                                      lambda m: self.hand.append((time.time(), float(m.pos_meas))), 50)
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


class HandHijack(RuntimeError):
    """The Hand left the stroke start while the stream was a true hold there (BUG-182's signature)."""


def real_cell(io: "RosIO", streamer: SetpointStreamer, stroke: BenchStroke, phase: str, delay_ms: int,
              change: bool, a) -> dict:
    """One armed cell (see the module docstring).  The row carries ``_timing`` (wall s) for the tests.

    Exit invariant: once the arm has been requested, the stream stops only after a CONFIRMED disarm
    plus ``POST_DISARM_S`` of stream.  An unconfirmed disarm leaves the cell's source streaming (row
    ABORT, "DISARM NOT CONFIRMED") for run_real's finally, which holds it until a confirmed disarm or
    the operator's Ctrl-C.  A Ctrl-C during the disarm or its stream is deferred and re-raised after.

    STOP accounting and the stroke-ran check: see the module docstring (WHAT COUNTS AS A STOP, THE STROKE RAN)."""
    row = dict(phase=phase, delay_ms=delay_ms, plan_change=int(change), status="OK", stop=0, stop_kind="",
               stop_group="", stop_after_fault_ms="", hold_started=0, ev_to_hold_ms_ub="", dev_max_rev="",
               latch_dev_rev="", latch=0, refusal_latch=0, fault=0, fault_state="", rearm_ok=0,
               fwd_lat_max_ms="", stop_event_lat_ms="", stop_final_p="", stop_stroke_t="", disarm_stop=0,
               disarm_stop_after_ms="", resume_at_arm=0, carryin_stop=0, stroke_ran="", hand_at_arm_rev="",
               hand_pre_t0_dev_rev="", hand_peak_rev="", hand_end_rev="", arm_releases="", note="")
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
    log_pre = len(io.log)                          # every STOP_EVENT line of this cell, arm to post-disarm
    hand_pre = len(io.hand)
    kv_pre = dict(io.kv)
    kv = base = None
    cursor = [hand_pre]
    hijack: List[str] = []

    def hand_guard():
        """Live: from the arm request to t0 every frame is a true hold at the start, so the Hand must stay
        within HAND_START_TOL_REV of it.  A violation raises HandHijack (the cell then streams a hold and
        disarms at once)."""
        t0_ = src.t0
        new = io.hand[cursor[0]:]
        cursor[0] += len(new)
        for (t, p) in new:
            if timing.get("arm_req") is not None and t >= timing["arm_req"] and (t0_ is None or t <= t0_) \
                    and abs(p - stroke.start) > HAND_START_TOL_REV:
                raise HandHijack("Hand at %.3f rev, %.3f rev from the stroke start %.2f (tol %.2f) at %.3f s "
                                 "after the arm request, before the stroke clock t0" % (
                                     p, abs(p - stroke.start), stroke.start, HAND_START_TOL_REV,
                                     t - timing["arm_req"]))

    def watch():                                   # a broken stream is noticed within one 10 ms spin
        streamer.check()
        if src.t0 is None or time.time() <= src.t0:
            hand_guard()

    def sample():
        watch()
        if io.kv.get("sched_hold_latched") == "1":
            refusal[0] = True

    arm_sent = deferred_ctrl_c = False
    streamer.set_source(src)                       # the hold starts streaming now
    try:
        _spin_until(io, time.time() + PRE_ARM_STREAM_S, streamer.check)
        timing["arm_req"] = time.time()
        arm_sent = True
        ok, msg = io.arm(True)                     # the thread keeps streaming the hold through the call
        timing["arm_reply"] = time.time()
        if not ok:
            streamer.check()
            row.update(status="ABORT", note="arm refused: %s" % msg)
        else:
            src.t0 = timing["t0"] = streamer.slot_at_or_after(timing["arm_reply"] + STROKE_LEAD_S)
            watch()
            base = dict(io.kv)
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
            row["latch_dev_rev"] = kv.get("max_dev_value", "")
            row["fwd_lat_max_ms"] = kv.get("fwd_lat_max_ms", "")
            row["refusal_latch"] = int(refusal[0])
            fs = str(kv.get("fault_state", "NONE"))
            row["fault_state"] = fs
            row["fault"] = int(fs.upper() not in ("NONE", "OK", ""))
            row["latch"] = int("MAX_DEV" in fs.upper() or kv.get("guard_fault_leg", "none") not in ("none", "-1", ""))
    except HandHijack as e:
        hijack.append(str(e))
        streamer.set_source(HoldSource(stroke.start))   # never let the stroke start on a Hand held elsewhere
        row.update(status="HIJACK", note="%s; disarmed at once (streaming a hold at the start)" % e)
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
    if row["status"] == "ABORT" or "arm_req" not in timing or "t0" not in timing:
        return row
    # ── the cell's STOP events, by their own entry time ──
    ev = classify_events([m for (_, m) in io.log[log_pre:] if "STOP_EVENT" in m],
                         timing["arm_req"], timing["t0"], timing["disarm_req"])
    row["resume_at_arm"] = len(ev["resume_at_arm"])
    row["carryin_stop"] = len(ev["carryin"])
    row["disarm_stop"] = len(ev["disarm_edge"])
    if ev["disarm_edge"]:
        row["disarm_stop_after_ms"] = round((ev["disarm_edge"][0]["entry"] - timing["disarm_req"]) * 1e3)
    notes = []
    if ev["pre_t0"]:
        notes.append("%d STOP event(s) before the stroke clock (a hold-phase stop: unexpected)" % len(ev["pre_t0"]))
    if ev["stall"]:
        e = ev["stall"][0]
        row["stop"] = 1
        row["stop_kind"] = e["kind"]
        row["stop_group"] = "+".join(sorted({x["group"] for x in ev["stall"]}))
        row["stop_final_p"] = e["final"] if e["final"] is not None else ""
        row["stop_event_lat_ms"] = e["lat_ms"]
        row["stop_stroke_t"] = round(e["entry"] - timing["t0"], 3)
        if "fault_call" in timing:
            row["stop_after_fault_ms"] = round((e["entry"] - timing["fault_call"]) * 1e3)
        if kv is not None and base is not None:
            row["ev_to_hold_ms_ub"] = kv.get("fwd_hold_ev_to_hold_ms_max", "")
    if kv is not None and base is not None:      # any hold, with or without a STOP_EVENT (a predicted hold has none)
        row["hold_started"] = int(_kv_int(kv, "fwd_hold_frames") > _kv_int(base, "fwd_hold_frames"))
        if row["hold_started"] and not ev["stall"]:
            notes.append("forwarder hold with no stall STOP_EVENT (a predicted hold: the event was late or lost)")
    if kv is not None and "fwd_hold_arm_releases" in kv and "fwd_hold_arm_releases" in kv_pre:
        row["arm_releases"] = _kv_int(kv, "fwd_hold_arm_releases") - _kv_int(kv_pre, "fwd_hold_arm_releases")
    # ── did the stroke run? ──
    # a plan change that lowers the target by change_rev legitimately lowers the peak by as much (2026-12-05
    # rehearsal: slow-top/D66/chg peaked 8.90 against a 9.40 top, a false HIJACK)
    peak_floor = stroke.top - PEAK_TOL_REV - (a.change_rev if change else 0.0)
    t_end = timing["t0"] + stroke.duration + PEAK_WINDOW_TAIL_S
    hc = hand_checks(io.hand[hand_pre:], timing["arm_req"], timing["arm_reply"], timing["t0"], t_end,
                     stroke.start, stroke.top)
    for k, v in (("hand_at_arm_rev", hc["at_arm"]), ("hand_pre_t0_dev_rev", hc["pre_dev"]),
                 ("hand_peak_rev", hc["peak"]), ("hand_end_rev", hc["end"])):
        row[k] = "" if v is None else round(v, 3)
    if row["status"] == "HIJACK":
        row["stroke_ran"] = 0
    elif hc["n"] == 0 or hc["at_arm"] is None:
        row.update(status="NO-TELEMETRY", stroke_ran=0,
                   note="no /hand_telemetry samples by the arm reply: the stroke cannot be verified")
    elif hc["at_arm"] is not None and abs(hc["at_arm"] - stroke.start) > HAND_START_TOL_REV:
        row.update(status="HIJACK", stroke_ran=0, note="Hand at %.3f rev at the arm reply, stroke start %.2f (tol %.2f)"
                   % (hc["at_arm"], stroke.start, HAND_START_TOL_REV))
    elif not ev["stall"] and not row["hold_started"] and row["status"] == "OK" and (hc["peak"] is None or hc["peak"] < peak_floor):
        row.update(status="HIJACK", stroke_ran=0, note="no stall STOP and the Hand peaked at %s rev, expected at least %.2f "
                   "(planned top %.2f%s, tol %.1f): the stroke did not run" % (
                       "none" if hc["peak"] is None else "%.3f" % hc["peak"], peak_floor, stroke.top,
                       " less the %.2f rev plan change" % a.change_rev if change else "", PEAK_TOL_REV))
    else:
        row["stroke_ran"] = 1
    if notes:
        row["note"] = (row["note"] + "; " if row["note"] else "") + "; ".join(notes)
    t_rel = time.monotonic() + 3.0
    while time.monotonic() < t_rel and io.kv.get("fwd_hold_active_hand", "0") != "0":
        io.spin(0.05)
    row["rearm_ok"] = int(io.kv.get("fwd_hold_active_hand", "0") == "0"
                          and str(io.kv.get("fault_state", "NONE")).upper() in ("NONE", "OK"))
    if row["stop_final_p"] not in ("", None) and float(row["stop_final_p"]) > stroke.limit:
        row.update(status="ABORT", note="STOP ended past the stroke clip %.2f" % stroke.limit)
    return row


def run_real(a, io=None) -> int:
    stroke = BenchStroke(a.top_stop, a.peak_vel, a.accel)
    cells = grid(a.grid)
    bad = validate_frames(stroke)
    if io is None:                                         # pragma: no cover  (bench only)
        io = RosIO()
    for _ in range(100):
        io.spin(0.05)
        if io.kv:
            break
    refusals = preflight(io.kv) + ["pump rejected " + b for b in bad[:3]]
    refusals += funnel_refusals(a.pub_addr)
    print("stroke: %.2f -> %.2f rev (top stop %.2f), peak %.1f rev/s, accel %.0f, %.2f s; phases %s"
          % (stroke.start, stroke.top, a.top_stop, stroke.peak_vel, stroke.accel, stroke.duration,
             {k: round(v, 3) for k, v in stroke.phase_t.items()}))
    print("grid %s: %d cell(s)" % (a.grid, len(cells)))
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
    mode = "bench"
    try:
        time.sleep(1.0)                                    # the forwarder's SUB (re)connects to the new PUB
        for i, (ph, d, ch) in enumerate(cells):
            row = real_cell(io, streamer, stroke, ph, d, ch, a)
            if streamer.error and row["status"] == "OK":
                row.update(status="ABORT", note="setpoint streamer: %s" % streamer.error)
            rows.append(row)
            print("%-8s D=%3d %-5s %-12s stall_stop=%s %s disarm_stop=%s resume_at_arm=%s ran=%s peak=%s latch=%s "
                  "fault=%s(%s) rearm=%s %s" % (
                      ph, d, "chg" if ch else "nochg", row["status"], row["stop"], row["stop_kind"],
                      row["disarm_stop"], row["resume_at_arm"], row["stroke_ran"], row["hand_peak_rev"],
                      row["latch"], row["fault"], row["fault_state"], row["rearm_ok"], row["note"]))
            if row["status"] in NON_OK_ABORT or row["latch"] or row["fault"]:
                if row["status"] in ("HIJACK", "NO-TELEMETRY"):
                    print("%s: the Hand was not where the stream put it (or could not be read). The probe has disarmed. "
                          "Do NOT re-run: read the status, stand down, roll back." % row["status"])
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
                                           header_note=", INTERRUPTED" if interrupted else "")
        print(text + "\n->", csv_path)
    if interrupted or any(r["status"] in NON_OK_ABORT for r in rows):
        return 2
    if any(int(r["latch"]) or int(r["fault"]) for r in rows):
        return 2
    return 0 if ok else 1


def run_dry(a) -> int:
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
                    help="full (48 cells) / reduced (20), both D <= 160 ms")
    ap.add_argument("--svc-lead-ms", type=float, default=40.0, help="fault call issued this long before the phase instant")
    ap.add_argument("--change-rev", type=float, default=0.5, help="tentative-tail offset for plan_change=yes")
    ap.add_argument("--pub-addr", default="tcp://*:5557")
    ap.add_argument("--unchanged-bound-ms", type=int, default=BOUND_NO_STOP_UNCHANGED,
                    help="criterion 2 bound: no stall STOP up to this D with the plan unchanged (BUG-182 pass: 120)")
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
