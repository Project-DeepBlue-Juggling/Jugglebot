#!/usr/bin/env python3
"""FW 56 (the stall work, formerly called FW 54) bench stall validation: 3 phases x 10 delays x plan-change {no, yes}, one verdict page.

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
stroke as 40 Hz ``setpoint_cmd`` frames with ``frame_knots=7 committed_knots=4``, legs a pinned hold at
``--leg-rev``.  Per cell: /hand_move_to the start (disarmed), stream the hold, arm (/set_setpoint_output),
run the stroke, request the stall (/fwd_fault_delay, SetFloat ms; exists only with
stream_forwarder_fault_injection:=bench-only-i-understand), read /link_status and the /rosout
STOP_EVENT line, disarm, check that the hold released and fault_state is NONE (recovery by re-arm
alone, no CLEAR_ERRORS), and re-arm at the next cell.  An abort criterion stops the whole run and
disarms.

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
import time
from typing import Callable, Dict, List, Optional, Tuple

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for _p in (REPO, os.path.join(REPO, "tests", "hardware"), os.path.join(REPO, "tools", "probes")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import hand_stroke_cut as hsc  # noqa: E402
import stall_chain_probe as scp  # noqa: E402

PHASES = ("peak-up", "slow-top", "down")
DELAYS_MS = (30, 50, 66, 80, 100, 120, 140, 160, 200, 240)
NK, CK = 7, 4
T_KNOT = 0.025
FRAME_PERIOD_MS = 25.0
FAULT_MAX_MS = 300.0
EXPECT_FW, EXPECT_PROTO = 56, 15   # FW 56 = the stall work formerly called FW 54 (54 never flashed)
START_REV = 0.3
STROKE_LEAD_S = 0.6              # hold frames before the stroke's t=0
BOUND_NO_STOP_ANY = 66           # D <= this: no STOP at any phase
BOUND_NO_STOP_UNCHANGED = 140    # D <= this: no STOP when the plan did not change
HOLD_WITHIN_MS = FRAME_PERIOD_MS
CSV_FIELDS = ("phase", "delay_ms", "plan_change", "status", "stop", "stop_kind", "hold_started",
              "ev_to_hold_ms", "dev_max_rev", "latch", "fault", "rearm_ok", "fwd_lat_max_ms",
              "stop_event_lat_ms", "stop_final_p", "stop_stroke_t", "note")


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
        phases, delays = PHASES[:2], (30, 66, 100, 140, 160, 240)
    else:
        phases, delays = PHASES, DELAYS_MS
    return [(ph, d, ch) for ph in phases for d in delays for ch in (False, True)]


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
                ev_to_hold_ms=("" if r.ev_to_first_send_ms is None else round(r.ev_to_first_send_ms, 1)),
                dev_max_rev=round(r.dev_max, 3), latch=int(bool(r.latched or r.ever_latched)),
                fault=int(bool(r.latched)), rearm_ok="n/a-twin", fwd_lat_max_ms="n/a-twin",
                stop_event_lat_ms="n/a-twin", stop_final_p=("" if r.final_p is None else round(r.final_p, 3)),
                stop_stroke_t="", note="")


# ── verdict ──────────────────────────────────────────────────────────────────────────────────────
def verdict(rows: List[dict], unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED) -> Tuple[bool, List[str]]:
    """Mechanical pass criteria; returns (all_pass, report lines)."""
    ok_rows = [r for r in rows if r["status"].startswith("OK")]
    lines, results = [], []

    def crit(name, bad):
        results.append(not bad)
        lines.append("%-4s %s%s" % ("PASS" if not bad else "FAIL", name,
                                    "" if not bad else "  <- " + "; ".join(bad[:6])))

    cell = lambda r: "%s/D%s/%s" % (r["phase"], r["delay_ms"], "chg" if int(r["plan_change"]) else "nochg")  # noqa: E731
    crit("no STOP for D <= %d ms at any phase" % BOUND_NO_STOP_ANY,
         [cell(r) for r in ok_rows if int(r["delay_ms"]) <= BOUND_NO_STOP_ANY and int(r["stop"])])
    crit("no STOP for D <= %d ms with no plan change" % unchanged_bound_ms,
         [cell(r) for r in ok_rows if int(r["delay_ms"]) <= unchanged_bound_ms
          and not int(r["plan_change"]) and int(r["stop"])])
    crit("no MAX_DEVIATION latch and no FAULT in ANY cell",
         [cell(r) for r in ok_rows if int(r["latch"]) or int(r["fault"])])
    crit("hold started within one frame period (%.0f ms) of every STOP event" % HOLD_WITHIN_MS,
         [cell(r) for r in ok_rows if int(r["stop"]) and (
             not int(r["hold_started"]) or r["ev_to_hold_ms"] in ("", None)
             or float(r["ev_to_hold_ms"]) > HOLD_WITHIN_MS)])
    crit("recovery by disarm/re-arm alone (no CLEAR_ERRORS) in every cell",
         [cell(r) for r in ok_rows if str(r["rearm_ok"]) not in ("1", "n/a-twin")])
    lines.append("")
    lines.append("first STOP delay (ms) per phase / plan change   [offline: 98-100 changed, 144-146 unchanged]:")
    for ph in PHASES:
        for ch in (0, 1):
            ds = [int(r["delay_ms"]) for r in ok_rows if r["phase"] == ph and int(r["plan_change"]) == ch and int(r["stop"])]
            if any(r["phase"] == ph and int(r["plan_change"]) == ch for r in ok_rows):
                lines.append("  %-9s %-6s %s" % (ph, "chg" if ch else "nochg", min(ds) if ds else "none up to the grid max"))
    n_np = [r for r in rows if r["status"].startswith("NOT")]
    if n_np:
        lines.append("%d cell(s) NOT POSSIBLE ON BENCH (excluded from the criteria)" % len(n_np))
    devs = [float(r["dev_max_rev"]) for r in ok_rows if r["dev_max_rev"] not in ("", None)]
    if devs:
        lines.append("worst guard deviation %.3f rev (offline worst with hold: 0.24; guard 2.5)" % max(devs))
    return all(results), lines


def write_outputs(rows: List[dict], mode: str, out_dir: Optional[str] = None,
                  unchanged_bound_ms: int = BOUND_NO_STOP_UNCHANGED) -> Tuple[str, str, bool]:
    out_dir = out_dir or os.path.join(REPO, "temp", "probes")
    os.makedirs(out_dir, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    base = os.path.join(out_dir, "fw54_bench_stall_%s_%s" % (mode, stamp))
    with open(base + ".csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(CSV_FIELDS))
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k, "") for k in CSV_FIELDS})
    ok, lines = verdict(rows, unchanged_bound_ms)
    text = ["FW 56 bench stall verdict (%s, %d cells): %s" % (mode, len(rows), "PASS" if ok else "FAIL")] + lines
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


def real_cell(io: "RosIO", pub, stroke: BenchStroke, phase: str, delay_ms: int, change: bool,
              a) -> dict:                                  # pragma: no cover  (bench only)
    import msgpack
    row = dict(phase=phase, delay_ms=delay_ms, plan_change=int(change), status="OK", stop=0, stop_kind="",
               hold_started=0, ev_to_hold_ms="", dev_max_rev="", latch=0, fault=0, rearm_ok=0,
               fwd_lat_max_ms="", stop_event_lat_ms="", stop_final_p="", stop_stroke_t="", note="")
    ok, msg = io.move_to(stroke.start)
    if not ok:
        row.update(status="ABORT", note="move_to start: %s" % msg)
        return row
    t_phase = stroke.phase_t[phase]
    install = None
    if change:
        sgn = -1.0 if stroke.plan(t_phase)[0] > 0.5 * (stroke.start + stroke.top) else 1.0
        t_inst = t_phase + 0.01
        install = scp.Install(t_inst, bounded_change(stroke.plan, t_inst, sgn * a.change_rev,
                                                     lo=stroke.start, hi=stroke.top))
    log0, kv_dev0 = len(io.log), 0.0
    t0 = time.time() + STROKE_LEAD_S                        # wall time of stroke t = 0
    k, armed, called = 0, False, False
    t_end = t0 + stroke.duration + 1.0
    t_call = t0 + t_phase - a.svc_lead_ms / 1e3
    t_next = time.monotonic()
    fut = None
    while time.time() < t_end:
        now = time.time()
        if time.monotonic() >= t_next:
            tk = now - t0
            kf = max(0, int(tk / T_KNOT))                    # frame index; tk < 0 = the hold before the stroke
            epoch = (t0 + kf * T_KNOT) if tk >= 0 else now
            pub.send_multipart([b"setpoint", msgpack.packb(
                deep_cmd(stroke.plan, kf, int(epoch * 1e6), install=install), use_bin_type=True)])
            t_next += T_KNOT
        if not armed and now >= t0 - 0.25:
            ok, msg = io.arm(True)
            armed = True
            if not ok:
                row.update(status="ABORT", note="arm refused: %s" % msg)
                break
        if armed and not called and now >= t_call:
            fut = io.fault_call_async(float(delay_ms))
            called = True
        io.spin(0.002)
    for _ in range(40):
        io.spin(0.025)
    kv = dict(io.kv)
    ev = [m for (_, m) in io.log[log0:] if "STOP_EVENT" in m]
    if ev:
        row["stop"], row["stop_kind"] = 1, ("C1" if "C1" in ev[0] else "C2" if "C2" in ev[0] else ev[0].split()[3])
        try:
            row["stop_final_p"] = float(ev[0].split("final [")[1].split("]")[0].split()[-1])
            row["stop_event_lat_ms"] = float(ev[0].rsplit("event->forwarder", 1)[1].split()[0])
        except (IndexError, ValueError):
            pass
        row["hold_started"] = int(kv.get("fwd_hold_frames", "0") not in ("0", ""))
        row["ev_to_hold_ms"] = kv.get("fwd_hold_ev_to_hold_ms_max", "")
    row["dev_max_rev"] = kv.get("max_dev_value", "")
    row["fwd_lat_max_ms"] = kv.get("fwd_lat_max_ms", "")
    bad_fault = str(kv.get("fault_state", "NONE")).upper() not in ("NONE", "OK")
    row["fault"] = int(bad_fault)
    row["latch"] = int(bad_fault or kv.get("guard_fault_leg", "none") not in ("none", "-1", ""))
    io.arm(False)
    t_rel = time.monotonic() + 3.0
    while time.monotonic() < t_rel and io.kv.get("fwd_hold_active_hand", "0") != "0":
        io.spin(0.05)
    row["rearm_ok"] = int(io.kv.get("fwd_hold_active_hand", "0") == "0"
                          and str(io.kv.get("fault_state", "NONE")).upper() in ("NONE", "OK"))
    if row["stop_final_p"] not in ("", None) and float(row["stop_final_p"]) > stroke.limit:
        row.update(status="ABORT", note="STOP ended past the stroke clip %.2f" % stroke.limit)
    return row


def run_real(a) -> int:                                    # pragma: no cover  (bench only)
    import zmq
    stroke = BenchStroke(a.top_stop, a.peak_vel, a.accel)
    bad = validate_frames(stroke)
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
    if refusals:
        print("REFUSED:\n  " + "\n  ".join(refusals))
        return 2
    if a.validate_only:
        print("validate-only: all preflight checks pass; %d frames accepted by the pump" % (int(stroke.duration / T_KNOT) + 4))
        return 0
    ctx = zmq.Context()
    pub = ctx.socket(zmq.PUB)
    pub.bind(a.pub_addr)
    time.sleep(1.0)
    rows = []
    try:
        for (ph, d, ch) in grid(a.grid):
            row = real_cell(io, pub, stroke, ph, d, ch, a)
            rows.append(row)
            print("%-8s D=%3d %-5s stop=%s %s latch=%s fault=%s rearm=%s %s" % (
                ph, d, "chg" if ch else "nochg", row["stop"], row["stop_kind"], row["latch"],
                row["fault"], row["rearm_ok"], row["note"]))
            if row["status"] == "ABORT" or row["latch"] or row["fault"]:
                print("ABORT CRITERION: stopping the run (see note / latch / fault)")
                break
    finally:
        io.arm(False)
    csv_path, text, ok = write_outputs(rows, "bench", None, a.unchanged_bound_ms)
    print(text + "\n->", csv_path)
    return 2 if any(r["status"] == "ABORT" or r["latch"] for r in rows) else (0 if ok else 1)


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
    csv_path, text, ok = write_outputs(rows, "dryrun", a.out_dir, a.unchanged_bound_ms)
    print(text + "\n->", csv_path)
    return 0 if ok else 1


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--dry-run", action="store_true", help="whole sequence on the twin + a real forwarder on loopback")
    ap.add_argument("--validate-only", action="store_true", help="live preflight + frame validation, no motion")
    ap.add_argument("--top-stop", type=float, required=True,
                    help="the BENCH Hand's measured top stop (rev); the bench stroke is SHORTER than the robot's")
    ap.add_argument("--peak-vel", type=float, default=40.0)
    ap.add_argument("--accel", type=float, default=hsc.STROKE_ACCEL_DEFAULT)
    ap.add_argument("--grid", choices=("full", "reduced"), default="full")
    ap.add_argument("--svc-lead-ms", type=float, default=40.0, help="fault call issued this long before the phase instant")
    ap.add_argument("--change-rev", type=float, default=0.5, help="tentative-tail offset for plan_change=yes")
    ap.add_argument("--pub-addr", default="tcp://*:5557")
    ap.add_argument("--unchanged-bound-ms", type=int, default=BOUND_NO_STOP_UNCHANGED,
                    help="criterion 2 bound (the twin puts the bench stroke's first unchanged STOP at 138-144 ms)")
    ap.add_argument("--no-wire-check", action="store_true")
    ap.add_argument("--out-dir", default=None)
    a = ap.parse_args(argv)
    try:
        return run_dry(a) if a.dry_run else run_real(a)
    except ValueError as e:
        print("REFUSED: %s" % e)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
