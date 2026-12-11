"""tools/probes/fw54_bench_stall.py: the FW 56 bench stall procedure, rehearsed offline.

Deterministic twin (stall_chain_probe.run_closed_loop) plus one real forwarder process on loopback
ephemeral ports (the wire check).  The reduced grid keeps it quick.

The real-mode cell (``real_cell`` / ``run_real``) runs against ``FakeBridgeIO``, whose arm does what
teensy_bridge_node's arm precondition (b) does: a FRESH SUB with ``_SetpointCommandSource``'s socket
options connects to the probe's PUB and must receive a frame within 0.5 s.  The probe before the
2026-12-05 fix streamed only from the thread that blocked in the arm call, so this check refused it
every time (bench Sitting 2026-12-05 step 11, 3/3; the same 3/3 offline against this fake).
"""
from __future__ import annotations

import csv
import os
import socket
import sys
import time

import pytest

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "tools", "probes"))
import fw54_bench_stall as fb  # noqa: E402


def test_dry_run_end_to_end_reproduces_the_offline_pattern(tmp_path, capsys):
    rc = fb.main(["--dry-run", "--top-stop", "6.0", "--grid", "reduced", "--out-dir", str(tmp_path)])
    out = capsys.readouterr().out
    assert rc in (0, 1), out                      # 2 = refused / wire check failed
    assert "wire check" in out and "-> ok" in out
    csvs = list(tmp_path.glob("fw54_bench_stall_dryrun_*.csv"))
    assert len(csvs) == 1 and list(tmp_path.glob("fw54_bench_stall_dryrun_*.txt"))
    rows = list(csv.DictReader(open(str(csvs[0]))))
    assert len(rows) == len(fb.grid("reduced")) and set(rows[0]) == set(fb.CSV_FIELDS)
    assert max(int(r["delay_ms"]) for r in rows) == fb.MAIN_MAX_DELAY_MS
    assert "INFO Hand group refusal latch" in out and "MAX_DEVIATION latch and no Fault" in out
    for r in rows:
        d, stop = int(r["delay_ms"]), int(r["stop"])
        if d <= 66:
            assert not stop, r                      # 7/4 rides through: no STOP at 30/50/66
        if d >= fb.MAIN_MAX_DELAY_MS:
            assert stop and r["stop_kind"] in ("C1", "C2"), r      # past the tolerance at T = 6.0
        assert not int(r["latch"]) and not int(r["fault"]), r      # never a latch with the hold on
        if stop:
            assert int(r["hold_started"]) and float(r["ev_to_hold_ms_ub"]) <= fb.HOLD_WITHIN_MS, r
        assert r["plan_change"] in ("0", "1")
    # the changed plan can only make the STOP come sooner or equal
    first = lambda ch: min(int(r["delay_ms"]) for r in rows if int(r["plan_change"]) == ch and int(r["stop"]))  # noqa: E731
    assert first(1) <= first(0)


def test_preflight_reports_every_refusal_at_once():
    assert fb.preflight(fb.twin_kv()) == []
    bad = dict(fb.twin_kv(), bridge_fw_version="53 (proto 14)", fwd_fault_injection="0", rig_bench="0",
               fault_state="MAX_DEVIATION", fwd_event_socket="0")
    assert len(fb.preflight(bad)) == 5
    assert len(fb.preflight({})) >= 5                     # a dark bridge refuses on every count


def test_stroke_refuses_a_top_stop_that_leaves_no_stroke():
    with pytest.raises(ValueError):
        fb.BenchStroke(top_stop=1.5)
    s = fb.BenchStroke(top_stop=6.0)
    assert s.top <= 6.0 - 1.0 + 1e-9 and s.phase_t["peak-up"] < s.phase_t["slow-top"] < s.phase_t["down"]
    assert fb.validate_frames(s) == []                    # every 7/4 frame passes the production pump


def test_verdict_flags_each_criterion_and_excludes_not_possible_rows():
    base = dict(phase="peak-up", delay_ms=30, plan_change=0, status="OK", stop=0, stop_kind="",
                hold_started=0, ev_to_hold_ms_ub="", dev_max_rev="0.1", latch=0, fault=0, rearm_ok=1,
                stroke_ran=1)
    assert fb.verdict([base])[0]
    assert not fb.verdict([dict(base, stop=1, hold_started=1, ev_to_hold_ms_ub="1")])[0]            # stall STOP at 30
    assert not fb.verdict([dict(base, delay_ms=120, stop=1)])[0]                                      # the 120 bound
    assert fb.verdict([dict(base, delay_ms=140, stop=1, hold_started=1, ev_to_hold_ms_ub="40")])[0]   # D 140 may STOP (info)
    assert fb.verdict([dict(base, delay_ms=100, plan_change=1, stop=1)])[0]                           # plan changed: table only
    assert not fb.verdict([dict(base, latch=1)])[0]
    assert not fb.verdict([dict(base, rearm_ok=0)])[0]
    assert not fb.verdict([dict(base, stroke_ran=0)])[0]                                              # the stroke did not run
    assert not fb.verdict([dict(base, status="HIJACK", stroke_ran=0)])[0]
    assert fb.verdict([base, dict(base, status="NOT POSSIBLE ON BENCH", latch=1)])[0]


def test_verdict_lines_match_bug_182_pass_text_and_drop_the_old_bounds():
    base = dict(phase="peak-up", delay_ms=30, plan_change=0, status="OK", stop=0, stop_kind="",
                hold_started=0, ev_to_hold_ms_ub="", latch=0, fault=0, rearm_ok=1, stroke_ran=1)
    ok, lines = fb.verdict([base, dict(base, delay_ms=160, stop=1, hold_started=1, ev_to_hold_ms_ub="40",
                                       stop_after_fault_ms="35", disarm_stop=1, resume_at_arm=1, arm_releases=1)],
                           planned=2)
    text = "\n".join(lines)
    assert ok
    assert "ran OK and its stroke ran" in lines[0]
    assert lines[1] == "PASS no stall STOP for D <= 120 ms at any phase with the plan unchanged"
    assert "no MAX_DEVIATION latch and no Fault in ANY cell" in lines[2]
    assert "recovery by disarm and re-arm alone (no CLEAR_ERRORS)" in lines[3]
    for old in ("D <= 66", "D <= 140", "hold started within one frame period"):
        assert old not in text, old
    assert "INFO disarm-edge STOPs" in text and "1 event(s) in 1 of 2 cell(s)" in text
    assert "INFO RESUME events seen at an arm" in text and "INFO arm edges that released" in text
    assert "1 of 1 cell(s)" in text                                       # arm_releases
    assert "min 35  max 35" in text                                       # stall STOP entry vs the fault call
    assert "first stall STOP delay D (ms) per phase" in text and "peak-up   nochg  160" in text


def test_the_preflight_refuses_when_another_publisher_owns_the_setpoint_funnel():
    """trajectory_node binds :5557 at startup in every mode, so on a plain launch the probe's own
    bind would fail AFTER validate-only had passed.  ``funnel_refusals`` trial-binds the address and
    names the cure (``bench_stream_probe:=true``); a free address gives no refusal and is left free."""
    import zmq
    ctx = zmq.Context()
    owner = ctx.socket(zmq.PUB)
    owner.setsockopt(zmq.LINGER, 0)
    port = owner.bind_to_random_port("tcp://127.0.0.1")
    addr = "tcp://127.0.0.1:%d" % port
    try:
        out = fb.funnel_refusals(addr)
        assert len(out) == 1 and "bench_stream_probe:=true" in out[0]
    finally:
        owner.close()
        ctx.term()
    assert fb.funnel_refusals(addr) == []
    assert fb.funnel_refusals(addr) == []                 # the trial bind released it


# ── real mode, offline: the arm / stream / fault / verdict contract (2026-12-05 bench step 11) ─────
import zmq  # noqa: E402


class _Reply:
    def __init__(self, success, message=""):
        self.success, self.message = success, message


class _Fut:
    def __init__(self, reply):
        self._r = reply

    def done(self):
        return True

    def result(self):
        return self._r


def _fresh_sub_gets_a_frame(addr, within_s=0.5):
    """teensy_bridge_node arm precondition (b): a NEW _SetpointCommandSource SUB polled for 0.5 s."""
    ctx = zmq.Context.instance()
    s = ctx.socket(zmq.SUB)
    s.setsockopt(zmq.LINGER, 0)
    s.setsockopt(zmq.RECONNECT_IVL, 100)
    s.setsockopt(zmq.RECONNECT_IVL_MAX, 200)
    s.setsockopt(zmq.RCVHWM, 2)
    s.connect(addr)
    s.setsockopt(zmq.SUBSCRIBE, b"setpoint")
    deadline = time.time() + within_s
    try:
        while time.time() < deadline:
            if s.poll(20):
                s.recv_multipart()
                return True
        return False
    finally:
        s.close()


_SEQ = [0]


def ev_line(group, kind, entry, final=0.3):
    """The bridge's WARN (teensy_bridge_node._fwd_take_stop_events), verbatim format."""
    _SEQ[0] += 1
    return ("firmware STOP_EVENT #%d %s %s: entry %.6f, final [%.3f] rev, latched 0, event->forwarder 3.0 ms"
            % (_SEQ[0], group, kind, entry, final))


class FakeBridgeIO:
    """RosIO stand-in with the bridge's arm pre-check.  ``addr`` is the probe's PUB endpoint."""

    def __init__(self, addr, fault_ok=True, count_delay=True, fault_state_on_stall=None, interrupt_at_move=None,
                 disarm_replies=(), interrupt_after_arm_s=None, on_spin=None, streamer=None, hand_fn=None):
        self.addr = addr
        self.streamer = streamer                       # () -> the probe's SetpointStreamer (the Hand follows its command)
        self.hand_fn = hand_fn                         # (io, wall s) -> pos_meas; default: the last streamed u0
        self.hand = []                                 # (wall s, pos_meas), as RosIO's /hand_telemetry subscription
        self.no_telemetry = False
        self.ev_on_arm = None                          # (io, t) -> [(entry s, group, kind, final)] logged right after the arm reply
        self.ev_on_stall = None                        # (io, t) -> same, logged at the /fwd_fault_delay call
        self.ev_on_disarm = None                       # (io, t) -> same, logged at the (first confirmed) disarm call
        self.disarm_replies = list(disarm_replies)     # per disarm request: (ok, msg) or an exception class
        self.interrupt_after_arm_s = interrupt_after_arm_s   # one Ctrl-C this long after the arm reply
        self.on_spin = on_spin
        self._fired = False
        self.kv = dict(fb.twin_kv(), fwd_fault_delays="0", fwd_fault_refused="0", fwd_hold_frames="0",
                       fwd_hold_active_hand="0", max_dev_value="0.0000", guard_fault_leg="none")
        self.log = []
        self.events = []
        self.events_side = []                          # (kind, wall s, ok) kept out of the ordered event list
        self.fault_ok, self.count_delay = fault_ok, count_delay
        self.fault_state_on_stall = fault_state_on_stall
        self.interrupt_at_move = interrupt_at_move

    def _hand_pos(self, now):
        if self.hand_fn is not None:
            return self.hand_fn(self, now)
        try:
            st = self.streamer() if self.streamer else None
        except IndexError:                             # run_real has not started its streamer yet
            st = None
        return st.sent[-1][2] if st is not None and st.sent else fb.START_REV

    def spin(self, s=0.0):
        if not self.no_telemetry:
            self.hand.append((time.time(), self._hand_pos(time.time())))
        if self.on_spin is not None:
            self.on_spin(self)
        if self.interrupt_after_arm_s is not None and not self._fired:
            arms = self.events_side
            if arms and time.time() >= arms[0][1] + self.interrupt_after_arm_s:
                self._fired = True
                raise KeyboardInterrupt
        time.sleep(s)

    def move_to(self, rev):
        self.events.append(("move_to", time.time(), rev))
        if self.interrupt_at_move == sum(1 for e in self.events if e[0] == "move_to"):
            raise KeyboardInterrupt
        return True, "ARRIVED"

    def arm(self, on):
        t = time.time()
        if not on:
            r = self.disarm_replies.pop(0) if self.disarm_replies else (True, "disarmed")
            if isinstance(r, type) and issubclass(r, BaseException):
                self.events.append(("disarm", t, None))
                raise r
            self.events.append(("disarm", t, r[0]))
            if r[0]:
                self._log_events(self.ev_on_disarm, t)
            return r
        addr = self.addr() if callable(self.addr) else self.addr
        ok = _fresh_sub_gets_a_frame(addr)
        self.events.append(("arm", t, ok))
        self.arm_reply_t = time.time()
        if ok:
            self.events_side.append(("arm_reply", self.arm_reply_t, ok))
            self._log_events(self.ev_on_arm, self.arm_reply_t)
        return ok, ("armed" if ok else "no setpoint frame on :5557 within 0.5 s")

    def _log_events(self, fn, t):
        for (entry, group, kind, final) in (fn(self, t) if fn else []):
            self.log.append((t, ev_line(group, kind, entry, final)))

    def fault_call_async(self, ms):
        self.events.append(("fault", time.time(), ms))
        self._log_events(self.ev_on_stall, time.time())
        if getattr(self, "hold_on_stall", False):
            self.kv["fwd_hold_frames"] = str(int(self.kv["fwd_hold_frames"]) + 5)
        if self.fault_ok and self.count_delay:
            self.kv["fwd_fault_delays"] = str(int(self.kv["fwd_fault_delays"]) + 1)
        if self.fault_state_on_stall:
            self.kv["fault_state"] = self.fault_state_on_stall
        return _Fut(_Reply(self.fault_ok, "" if self.fault_ok else "refused: not RIG_BENCH"))


def _args(*extra):
    return fb.parse_args(["--top-stop", "6.0", "--pub-addr", "tcp://127.0.0.1:*"] + list(extra))


@pytest.fixture(scope="module")
def armed_cell():
    """One full armed cell with the production timing constants."""
    stroke = fb.BenchStroke(top_stop=6.0)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    io = FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st)
    try:
        row = fb.real_cell(io, st, stroke, "peak-up", 30, False, _args())
    finally:
        st.close()
    return row, io, list(st.sent), stroke


def test_arm_passes_the_bridge_fresh_sub_check_because_the_hold_streams_through_the_call(armed_cell):
    row, io, _sent, _ = armed_cell
    arms = [e for e in io.events if e[0] == "arm"]
    assert len(arms) == 1 and arms[0][2] is True, io.events
    assert row["status"] == "OK", row
    assert [e[0] for e in io.events] == ["move_to", "arm", "fault", "disarm"]


def test_no_publish_gap_while_armed(armed_cell):
    """SETPOINT_STALE latches at 250 ms without a frame; the old probe left the armed output silent ~1 s."""
    row, _io, sent, _ = armed_cell
    tm = row["_timing"]
    ts = [tm["arm_reply"]] + [t for (t, _e, _u, _v) in sent if tm["arm_reply"] <= t <= tm["disarm_req"]] \
        + [tm["disarm_req"]]
    assert len(ts) > 40
    assert max(b - a for a, b in zip(ts, ts[1:])) < 0.200
    after = [t for (t, _e, _u, _v) in sent if t > tm["disarm_req"]]
    assert after and after[-1] - tm["disarm_req"] >= 0.8 * fb.POST_DISARM_S   # still streaming after the disarm


def test_first_armed_frame_is_the_hold_and_the_stream_has_no_jump(armed_cell):
    row, _io, sent, stroke = armed_cell
    tm = row["_timing"]
    post = [f for f in sent if f[0] >= tm["arm_reply"]]
    assert post[0][2] == stroke.start and post[0][3] == 0.0
    pre = [f for f in sent if f[0] < tm["arm_req"]]
    assert pre and all(u == stroke.start and v == 0.0 for (_t, _e, u, v) in pre)   # a TRUE hold before the arm
    # one plan from hold to end hold: frame-to-frame u0 / v0 steps stay within the stroke's own limits
    epochs = [e for (_t, e, _u, _v) in sent]
    assert all(b > a for a, b in zip(epochs, epochs[1:]))
    for (t1, e1, u1, v1), (t2, e2, u2, v2) in zip(sent, sent[1:]):
        dt = (e2 - e1) / 1e6
        if dt <= 2 * fb.T_KNOT + 1e-6:
            assert abs(u2 - u1) <= stroke.peak_vel * dt * 1.05 + 1e-9
            assert abs(v2 - v1) <= stroke.accel * dt * 1.05 + 1e-9
    assert sent[-1][2] == pytest.approx(stroke.start, abs=1e-9) and abs(sent[-1][3]) < 1e-9   # end hold


def test_stroke_clock_starts_only_after_the_arm_reply(armed_cell):
    row, io, _sent, _ = armed_cell
    tm = row["_timing"]
    assert tm["t0"] >= tm["arm_reply"] + fb.STROKE_LEAD_S - 1e-6
    assert tm["arm_req"] - next(e[1] for e in io.events if e[0] == "move_to") >= fb.PRE_ARM_STREAM_S - 0.01


def test_a_refused_or_uncounted_stall_is_not_an_ok_cell(monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    stroke = fb.BenchStroke(top_stop=6.0)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    try:
        r1 = fb.real_cell(FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st, fault_ok=False), st, stroke, "peak-up", 30, False, _args())
        r2 = fb.real_cell(FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st, count_delay=False), st, stroke, "peak-up", 30, False, _args())
    finally:
        st.close()
    assert r1["status"] == "NO-STALL" and "REFUSED" in r1["note"], r1
    assert r2["status"] == "NO-STALL" and "delta 0" in r2["note"], r2
    ok, lines = fb.verdict([r1, r2], planned=2)
    assert not ok and lines[0].startswith("FAIL every one of the 2 planned cells ran OK")


def test_an_abort_only_or_partial_run_never_prints_pass():
    abort = dict(phase="peak-up", delay_ms=30, plan_change=0, status="ABORT", stop=0, stop_kind="",
                 hold_started=0, ev_to_hold_ms_ub="", dev_max_rev="", latch=0, fault=0, rearm_ok=0)
    assert not fb.verdict([abort])[0]
    good = dict(abort, status="OK", rearm_ok=1)
    assert fb.verdict([good], planned=1)[0]
    assert not fb.verdict([good], planned=20)[0]                         # 19 cells never ran
    assert not fb.verdict([], planned=20)[0]


def test_main_grids_stop_at_160_ms_and_there_is_no_stale_tail():
    for kind, n in (("full", 48), ("reduced", 20)):
        cells = fb.grid(kind)
        assert len(cells) == n and max(d for _p, d, _c in cells) == fb.MAIN_MAX_DELAY_MS == 160
    assert fb.GRIDS == ("full", "reduced")                                # the stale tail is gone (BUG-181: unshowable < 350 ms)
    with pytest.raises(SystemExit):
        fb.parse_args(["--top-stop", "6.0", "--grid", "stale-tail"])


def _recording_streamer(monkeypatch):
    """run_real binds its own PUB; bind it on an ephemeral port (tcp://127.0.0.1:*) and hand the
    bound endpoint to the fake by recording the streamer run_real starts (no bind-close-reuse race)."""
    made = []

    class Rec(fb.SetpointStreamer):
        closed_at = None

        def start(self, timeout=5.0):
            made.append(self)
            return super().start(timeout)

        def close(self):
            super().close()
            self.closed_at = time.time()

    monkeypatch.setattr(fb, "SetpointStreamer", Rec)
    return made, "tcp://127.0.0.1:*"


def test_ctrl_c_writes_the_rows_collected_so_far_and_fails_the_verdict(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    made, addr = _recording_streamer(monkeypatch)
    io = FakeBridgeIO(lambda: made[-1].bound_addr, streamer=lambda: made[-1], interrupt_at_move=2)
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "reduced", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    assert rc == 2 and "INTERRUPTED" in out
    assert "(bench, 1 of 20 planned cells, INTERRUPTED): FAIL" in out
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_bench_*.csv"))))))
    assert len(rows) == 1 and rows[0]["status"] == "OK"


# ── 2026-12-05 audit fixes (P3): disarm confirmed with the stream on, Ctrl-C edges, broken stream, Knots ──
def _max_gap(ts):
    return max(b - a for a, b in zip(ts, ts[1:]))


def _frames_between(sent, t_a, t_b):
    return [t for (t, _e, _u, _v) in sent if t_a <= t <= t_b]


def test_ctrl_c_while_armed_disarms_then_streams_then_stops(tmp_path, capsys, monkeypatch):
    """Ctrl-C mid-stroke (armed), a SECOND Ctrl-C inside the disarm call, then run_real's final
    disarm: every confirmed disarm is followed by >= POST_DISARM_S of stream, and the stream stops
    only after the last one (before the fix the 2nd Ctrl-C skipped the cell's post-disarm stream and
    run_real closed the socket the instant its final disarm returned)."""
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    monkeypatch.setattr(fb, "DISARM_RETRY_S", 0.1)
    made, addr = _recording_streamer(monkeypatch)
    io = FakeBridgeIO(lambda: made[-1].bound_addr, streamer=lambda: made[-1], interrupt_after_arm_s=0.9,
                      disarm_replies=[KeyboardInterrupt])
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "reduced", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    st = made[-1]
    assert rc == 2 and "INTERRUPTED" in out, out
    t_arm = io.events_side[0][1]
    disarms = [e for e in io.events if e[0] == "disarm"]
    assert disarms[0][1] > t_arm and disarms[0][2] is None            # the 2nd Ctrl-C landed in the disarm call
    confirmed = [t for (_k, t, ok) in disarms if ok]
    assert len(confirmed) >= 2, disarms                               # the cell's retry, then run_real's own
    for t in confirmed:                                               # disarm, THEN stream, for each one
        assert _frames_between(st.sent, t + 0.9 * fb.POST_DISARM_S, t + 10.0), (t, out)
    ts = _frames_between(st.sent, t_arm, confirmed[-1] + 0.9 * fb.POST_DISARM_S + 0.2)
    assert ts[-1] >= confirmed[-1] + 0.9 * fb.POST_DISARM_S and _max_gap(ts) < 0.200                                       # never a silent armed output
    assert st.sent[-1][0] <= st.closed_at                             # THEN stop
    assert [e[0] for e in io.events].count("move_to") == 1


def test_a_refused_disarm_is_retried_while_the_stream_holds(monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    monkeypatch.setattr(fb, "DISARM_RETRY_S", 0.2)
    stroke = fb.BenchStroke(top_stop=6.0)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    io = FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st, disarm_replies=[(False, "busy")])
    try:
        row = fb.real_cell(io, st, stroke, "peak-up", 30, False, _args())
        sent = list(st.sent)
    finally:
        st.close()
    disarms = [e for e in io.events if e[0] == "disarm"]
    assert [ok for (_k, _t, ok) in disarms] == [False, True], disarms
    assert row["status"] == "OK" and "disarm confirmed at request 2" in row["note"], row
    tm = row["_timing"]
    ts = _frames_between(sent, tm["arm_reply"], disarms[-1][1] + 0.9 * fb.POST_DISARM_S + 0.2)
    assert ts[-1] >= disarms[-1][1] + 0.9 * fb.POST_DISARM_S and _max_gap(ts) < 0.200
    assert abs(sent[-1][3]) < 1e-9                                    # the end hold (v = 0) is what streamed


def test_an_unconfirmed_disarm_holds_the_stream_until_a_confirmed_one(tmp_path, capsys, monkeypatch):
    """Three refused requests in the cell, one more in run_real's final disarm, one in the operator
    wait, then the operator's disarm from another terminal is confirmed: the stream never stops."""
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    monkeypatch.setattr(fb, "DISARM_RETRY_S", 0.1)
    made, addr = _recording_streamer(monkeypatch)
    no = (False, "no reply")
    io = FakeBridgeIO(lambda: made[-1].bound_addr, streamer=lambda: made[-1], disarm_replies=[no] * (2 * fb.DISARM_TRIES + 1))
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "reduced", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    st = made[-1]
    assert rc == 2 and "SETPOINT OUTPUT MAY STILL BE ARMED" in out and "disarm confirmed" in out, out
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_bench_*.csv"))))))
    assert len(rows) == 1 and rows[0]["status"] == "ABORT" and "DISARM NOT CONFIRMED after 3" in rows[0]["note"]
    disarms = [e for e in io.events if e[0] == "disarm"]
    assert [ok for (_k, _t, ok) in disarms] == [False] * (2 * fb.DISARM_TRIES + 1) + [True]
    t_ok = disarms[-1][1]
    ts = _frames_between(st.sent, io.events_side[0][1], t_ok + 0.9 * fb.POST_DISARM_S + 0.2)
    assert ts[-1] >= t_ok + 0.9 * fb.POST_DISARM_S and _max_gap(ts) < 0.200
    assert [e[0] for e in io.events].count("move_to") == 1


def test_a_broken_stream_is_noticed_within_a_frame_and_disarms_at_once(monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    stroke = fb.BenchStroke(top_stop=6.0)
    broke = {}
    real_deep = fb.deep_cmd

    def deep(*args, **kw):
        if broke:
            broke.setdefault("first", time.time())
            raise RuntimeError("injected frame build failure")
        return real_deep(*args, **kw)

    def on_spin(io):
        if io.events_side and time.time() >= io.events_side[0][1] + 0.4:
            broke.setdefault("set", True)

    monkeypatch.setattr(fb, "deep_cmd", deep)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    io = FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st, on_spin=on_spin)
    try:
        row = fb.real_cell(io, st, stroke, "peak-up", 30, False, _args())
    finally:
        st.close()
    assert row["status"] == "ABORT" and "setpoint streamer" in row["note"], row
    assert row["_timing"]["disarm_req"] - broke["first"] < 0.050      # about one frame period, not the cell's end
    assert [e[0] for e in io.events] == ["move_to", "arm", "disarm"]  # no stall requested on a dead stream


def test_committed_knots_never_change_across_a_cell():
    """Every Knot instant keeps its (position, velocity) across hold -> stroke -> end hold; with a plan
    change only TENTATIVE Knots change (and some do: that is the experiment)."""
    stroke = fb.BenchStroke(top_stop=10.45)
    args = _args()
    for phase in fb.PHASES:
        for change in (False, True):
            install = None
            if change:
                t_phase = stroke.phase_t[phase]
                sgn = -1.0 if stroke.plan(t_phase)[0] > 0.5 * (stroke.start + stroke.top) else 1.0
                install = fb.scp.Install(t_phase + 0.01, fb.bounded_change(
                    stroke.plan, t_phase + 0.01, sgn * args.change_rev, lo=stroke.start, hi=stroke.top))
            src = fb.CellSource(stroke, install)
            g0, n_t0_known = 1_000.0, 40                     # t0 becomes known at slot 40 ...
            seen, changed_tentative = {}, 0
            for n in range(0, n_t0_known + 24 + int((stroke.duration + 1.0) / fb.T_KNOT)):
                if n == n_t0_known:
                    src.t0 = g0 + (n + 24) * fb.T_KNOT       # ... STROKE_LEAD_S (24 slots) ahead, as real_cell
                f = src(g0 + n * fb.T_KNOT)
                P = [f["hand_rev"], f["hand_next_rev"], f["hand_next2_rev"]] + f["hand_deep_rev"]
                V = [f["hand_vel_rps"], f["hand_next_vel_rps"], f["hand_next2_vel_rps"]] + f["hand_deep_vel_rps"]
                assert len(P) == fb.NK and f["committed_knots"] == fb.CK
                for m in range(fb.NK):
                    inst = n + m
                    if inst in seen:
                        (p0, v0, was_committed) = seen[inst]
                        if (P[m], V[m]) != (p0, v0):
                            assert not was_committed, (phase, change, n, m, p0, P[m])
                            changed_tentative += 1
                    seen[inst] = (P[m], V[m], (seen[inst][2] if inst in seen else False) or m < fb.CK)
            assert (changed_tentative > 0) == change, (phase, change, changed_tentative)



# ── BUG-182: STOP accounting by the event's own entry time, and "the stroke ran" (HIJACK) ──────────────
def test_stop_events_are_classified_by_entry_time_not_arrival_order():
    arm, t0, dis = 1000.0, 1000.7, 1003.0
    msgs = [ev_line("Legs", "RESUME", 990.0, 0.3),          # the previous period's RESUME, logged after the arm
            ev_line("Hand", "RESUME", 990.0, 0.3),
            ev_line("Hand", "C2_STOP", 999.0, 7.2),         # a previous disarm STOP that arrived late
            ev_line("Hand", "C2_STOP", 1001.2, 5.5),        # the stall STOP
            ev_line("Legs", "C1_STOP", 1001.21, 0.0),
            ev_line("Hand", "RESUME", 1001.4, 5.5),         # in-cell RESUME after the stall
            ev_line("Hand", "C2_STOP", 1003.14, 0.3),       # the disarm-edge STOP
            "firmware STOP record #3 (C2) had no STOP_EVENT",    # not an event line: ignored
            ]
    c = fb.classify_events(msgs, arm, t0, dis)
    assert [(e["group"], e["kind"]) for e in c["stall"]] == [("Hand", "C2"), ("Legs", "C1")]
    assert len(c["resume_at_arm"]) == 2 and len(c["resume_in_cell"]) == 1
    assert [e["entry"] for e in c["carryin"]] == [999.0] and [e["entry"] for e in c["disarm_edge"]] == [1003.14]
    assert fb.parse_stop_event(msgs[3])["final"] == 5.5 and fb.parse_stop_event("nothing") is None


def test_hand_checks_report_arm_start_pre_t0_deviation_and_peak():
    smp = [(t / 100.0, 0.3) for t in range(0, 100)] + [(1.0 + t / 100.0, 0.3 + t / 100.0 * 2) for t in range(0, 100)]
    hc = fb.hand_checks(smp, arm_req=0.2, arm_reply=0.4, t0=1.0, t_end=2.0, start=0.3, top=2.3)
    assert hc["at_arm"] == 0.3 and hc["pre_dev"] == 0.0 and hc["peak"] == pytest.approx(0.3 + 0.99 * 2)
    assert fb.hand_checks([], 0, 0, 0, 0, 0.3, 2.3)["at_arm"] is None


def _cell(io_kw, monkeypatch, phase="peak-up", delay=30, change=False):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    stroke = fb.BenchStroke(top_stop=6.0)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    io = FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st)
    for k, v in io_kw.items():
        setattr(io, k, v)
    try:
        row = fb.real_cell(io, st, stroke, phase, delay, change, _args())
    finally:
        st.close()
    return row, io


def test_a_previous_cells_resume_and_a_disarm_edge_stop_are_not_this_cells_stall_stop(monkeypatch):
    """The 2026-12-05 bench counted ev[0], the first STOP_EVENT after the arm: the firmware's RESUME for the
    PREVIOUS cell's disarm STOP (stop=1 in 19 of 20 cells at D = 30 ms).  Same sequence here: a RESUME with an
    OLD entry logged at the arm, no stall, and this cell's own disarm-edge STOP 140 ms after its disarm."""
    row, io = _cell(dict(ev_on_arm=lambda io, t: [(t - 40.0, "Legs", "RESUME", 0.3), (t - 40.0, "Hand", "RESUME", 0.3)],
                         ev_on_disarm=lambda io, t: [(t + 0.14, "Legs", "C2_STOP", 0.0), (t + 0.14, "Hand", "C2_STOP", 0.3)]),
                    monkeypatch)
    assert row["status"] == "OK" and row["stroke_ran"] == 1, row
    assert row["stop"] == 0 and row["stop_kind"] == "" and row["hold_started"] == 0     # the old code: stop=1, kind RESUME
    assert row["resume_at_arm"] == 2 and row["disarm_stop"] == 2 and row["carryin_stop"] == 0
    assert 100 <= row["disarm_stop_after_ms"] <= 200
    ok, lines = fb.verdict([row], planned=1)
    assert ok, lines


def test_a_real_stall_stop_is_counted_with_its_entry_relative_to_the_fault_call(monkeypatch):
    row, io = _cell(dict(ev_on_stall=lambda io, t: [(t + 0.035, "Hand", "C2_STOP", 4.2)]), monkeypatch, delay=140)
    assert row["stop"] == 1 and row["stop_kind"] == "C2" and row["stop_group"] == "Hand", row
    assert row["stop_after_fault_ms"] == 35 and row["stop_final_p"] == 4.2
    assert row["stroke_ran"] == 1 and row["status"] == "OK"          # a stalled cell is not required to reach the top


def test_the_bug_182_slew_after_the_arm_is_a_hijack_and_the_run_stops(tmp_path, capsys, monkeypatch):
    """The forwarder held the previous period's stop: after the arm the Hand slewed 0.30 -> 2.376 at 1 rev/s.
    Caught live before t0 (HAND_START_TOL_REV), disarmed at once streaming a hold at the start, never retried."""
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    made, addr = _recording_streamer(monkeypatch)

    def slew(io, now):
        t = getattr(io, "arm_reply_t", None)
        return fb.START_REV if t is None else min(2.376, fb.START_REV + 1.0 * max(0.0, now - t))

    io = FakeBridgeIO(lambda: made[-1].bound_addr, streamer=lambda: made[-1], hand_fn=slew)
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "reduced", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    assert rc == 2 and "HIJACK" in out and "Do NOT re-run" in out, out
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_bench_*.csv"))))))
    assert len(rows) == 1 and rows[0]["status"] == "HIJACK" and rows[0]["stroke_ran"] == "0", rows
    assert float(rows[0]["hand_pre_t0_dev_rev"]) > fb.HAND_START_TOL_REV and "before the stroke clock" in rows[0]["note"]
    assert "(bench, 1 of 20 planned cells): FAIL" in out
    kinds = [e[0] for e in io.events]
    assert kinds.count("move_to") == 1 and "fault" not in kinds          # never went on to drive the stroke or the stall
    arm_t = io.arm_reply_t
    dis = [e for e in io.events if e[0] == "disarm"][0]
    assert dis[1] - arm_t < fb.STROKE_LEAD_S                             # disarmed before t0
    st = made[-1]
    assert all(abs(u - fb.START_REV) < 1e-9 for (_t, _e, u, _v) in st.sent)   # only holds at the start were ever streamed


def test_a_stroke_that_never_reached_the_top_is_a_hijack_only_when_no_stall_stop_explains_it(monkeypatch):
    stuck = lambda io, now: fb.START_REV       # noqa: E731  (the Hand never leaves the start)
    row, _ = _cell(dict(hand_fn=stuck), monkeypatch)
    assert row["status"] == "HIJACK" and "did not run" in row["note"] and row["hand_peak_rev"] == 0.3, row
    row, _ = _cell(dict(hand_fn=stuck, ev_on_stall=lambda io, t: [(t + 0.03, "Hand", "C2_STOP", 0.3)]),
                   monkeypatch, delay=140)
    assert row["status"] == "OK" and row["stop"] == 1                    # a stall STOP explains the missing top


def test_a_hand_not_at_the_start_at_the_arm_reply_or_unreadable_is_not_ok(monkeypatch):
    row, _ = _cell(dict(hand_fn=lambda io, now: 0.9), monkeypatch)
    assert row["status"] == "HIJACK" and row["hand_at_arm_rev"] == 0.9, row
    row, _ = _cell(dict(no_telemetry=True), monkeypatch)
    assert row["status"] == "NO-TELEMETRY" and row["stroke_ran"] == 0, row
    assert not fb.verdict([row], planned=1)[0]


def test_a_predicted_hold_with_no_stop_event_waives_the_peak_check_and_is_reported(monkeypatch):
    """The offline rig (real forwarder, fake can-bridge that never STOPs): a stall at D = 140 makes the forwarder hold on
    its own prediction, the Hand stops at 7.2 rev and no STOP_EVENT exists.  Not a hijack; it is an INFO line."""
    stuck = lambda io, now: fb.START_REV       # noqa: E731
    row, _ = _cell(dict(hand_fn=stuck, hold_on_stall=True), monkeypatch, delay=140)
    assert row["status"] == "OK" and row["stop"] == 0 and row["hold_started"] == 1, row
    assert "predicted hold" in row["note"]
    ok, lines = fb.verdict([row], planned=1)
    assert ok and any(l.startswith("INFO forwarder holds with NO stall STOP") and "1 cell(s)" in l for l in lines), lines


def test_a_plan_change_that_lowers_the_target_lowers_the_expected_peak_by_the_change(monkeypatch):
    """Found in the 2026-12-05 offline rehearsal: slow-top/D66/chg peaked 8.90 against a 9.40 top and was a false HIJACK.
    The plan change is change_rev (0.5) toward the middle, so a changed cell is expected to peak at top - change_rev - tol."""
    top = fb.BenchStroke(top_stop=6.0).top
    t_first = []

    def short_by(drop):
        def f(io, now):
            t_first.append(now) if not t_first else None
            return fb.START_REV if now - t_first[0] < 1.3 else top - drop
        return f
    for drop, change, want in ((0.5, True, "OK"), (0.5, False, "HIJACK"), (1.5, True, "HIJACK")):
        t_first.clear()
        row, _ = _cell(dict(hand_fn=short_by(drop)), monkeypatch, phase="slow-top", delay=66, change=change)
        assert row["status"] == want, (drop, change, row["note"], row["hand_peak_rev"], row["hand_pre_t0_dev_rev"])


# ── publisher-side send patterns (--pattern skip / catchup): schedules, depth, dry-run cells ─────────────
T_US = 25_000


def _frame_instants(sends, owned):
    """(send_us, frame offset) -> checks shared by both patterns."""
    stamps = [off for _us, off in sends]
    assert stamps == sorted(set(stamps)), "stamps strictly increasing"
    for us, off in sends:
        assert us >= off * T_US, "a not-yet-due frame was sent"     # never before its own grid instant
        assert 0 <= off < owned
    assert [us for us, _ in sends] == sorted(us for us, _ in sends)


def test_default_pattern_is_the_stall_grid_unchanged():
    a = fb.parse_args(["--top-stop", "6.0"])
    assert a.pattern == "stall" and fb.depth_of(a) == (fb.NK, fb.CK) == (7, 4)
    cells = fb.run_cells(a)
    assert [(ph, d, ch) for (_p, ph, d, ch, _g) in cells] == fb.grid("full") and all(c[0] == "stall" for c in cells)
    assert len(cells) == 48 and all(c[4] == 0.0 for c in cells)


@pytest.mark.parametrize("d", (20, 25, 30, 40, 50, 60))
def test_skip_never_sends_k_and_the_successor_is_on_its_own_grid_time(d):
    sends, owned = fb.pattern_sends("skip", d)
    _frame_instants(sends, owned)
    assert len(sends) == 1 and sends[0][1] != 0                       # frame k absent
    us, off = sends[0]
    assert us == off * T_US and off == -(-d * 1000 // T_US)           # at its grid time, ceil(d / 25 ms) Knots after k-1
    assert owned == off + 1                                           # the grid resumes right after it


@pytest.mark.parametrize("gap", (0.0, 3.0))
@pytest.mark.parametrize("d", (20, 24, 25, 30, 40, 49, 50, 55, 70))
def test_catchup_sends_k_late_then_only_the_newest_overdue_frame_then_the_grid(d, gap):
    sends, owned = fb.pattern_sends("catchup", d, gap)
    _frame_instants(sends, owned)
    assert sends[0] == (d * 1000, 0)                                  # frame k, d ms late, stamped on its own grid time
    if d < 25:                                                        # the successor waits for its grid instant
        assert sends == [(d * 1000, 0)] and owned == 1
    else:                                                             # k+1's grid instant has passed
        us, off = sends[1]
        assert off == d // 25 and us == d * 1000 + int(gap * 1000)    # the NEWEST overdue grid frame, at once
        assert us >= off * T_US
    # no frame past the last send is due before the grid resumes at slot `owned`
    assert max(us for us, _ in sends) < owned * T_US + T_US


@pytest.mark.parametrize("gap", (0.0, 3.0))
@pytest.mark.parametrize("d", (20, 30, 40, 50))
def test_catchup_schedule_equals_the_twins_emitter_schedule(d, gap):
    """The bench publishes exactly what stall_chain_probe.emitter_schedule(rule=catchup, where=pre) models."""
    scp = fb.scp
    j = 100
    sends, owned = fb.pattern_sends("catchup", d, gap)
    mine = sorted([(scp.T0 + k * scp.T_US + scp.FWD_RX_US, k) for k in range(j - 8, j + 40) if not j <= k < j + owned]
                  + [(scp.T0 + j * scp.T_US + us + scp.FWD_RX_US, j + off) for us, off in sends])
    assert mine == sorted(scp.emitter_schedule(j, d, "catchup", "pre", 0.0, gap))


def test_pattern_depth_follows_the_config_default_and_is_stated():
    hw_nk, hw_ck = fb.PATTERN_NK, fb.PATTERN_CK
    assert (hw_nk, hw_ck) == (3, 3)
    for p in ("skip", "catchup", "both"):
        a = fb.parse_args(["--top-stop", "6.0", "--pattern", p])
        assert fb.depth_of(a) == (3, 3)
    assert fb.depth_of(fb.parse_args(["--top-stop", "6.0", "--pattern", "skip", "--depth", "7/4"])) == (7, 4)
    cmd = fb.deep_cmd(lambda t: (1.0, 0.0), 0, 1_700_000_000_000_000, nk=3, ck=3)
    assert cmd["frame_knots"] == 3 and cmd["committed_knots"] == 3 and "hand_deep_rev" not in cmd
    assert fb.validate_frames(fb.BenchStroke(top_stop=6.0), nk=3, ck=3) == []     # the production pump accepts 3/3 frames


def test_pattern_grid_is_12_skip_and_24_catchup_cells():
    assert len(fb.pattern_grid("skip")) == 12 and len(fb.pattern_grid("catchup")) == 24 and len(fb.pattern_grid("both")) == 36
    assert {d for _p, _ph, d, _g in fb.pattern_grid("both")} == {20, 30, 40, 50}
    assert {g for p, _ph, _d, g in fb.pattern_grid("both") if p == "catchup"} == {0.0, 3.0}


def test_hand_step_is_the_largest_consecutive_pos_meas_change_inside_the_window():
    smp = [(0.00, 1.0), (0.01, 1.1), (0.02, 1.9), (0.03, 2.0), (0.50, 9.0)]
    assert fb.hand_step(smp, 0.0, 0.1) == pytest.approx(0.8)
    assert fb.hand_step(smp, 0.021, 0.1) is None            # one sample in the window: no step
    assert fb.hand_step([], 0.0, 1.0) is None


def test_streamer_pattern_sends_k_late_and_never_a_skipped_slot(monkeypatch):
    """Real publisher thread: skip leaves slot k out, catchup sends k late then the overdue frame; no pattern = every slot."""
    monkeypatch.setattr(fb, "T_KNOT", 0.025)
    ctx = zmq.Context()
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    sub = ctx.socket(zmq.SUB)
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.connect(st.bound_addr)
    time.sleep(0.3)
    st.set_source(fb.HoldSource(1.0, 3, 3))
    n_now = int((time.time() - st.g0) // 0.025)
    n0 = n_now + 8
    sends, owned = fb.pattern_sends("catchup", 30, 0.0)             # k at +30 ms, k+1 at +30 ms
    st.set_pattern(n0, sends, owned)
    time.sleep((n0 + owned + 4) * 0.025 - (time.time() - st.g0))
    st.set_pattern(None)
    st.close()
    sub.close(0)
    ctx.term()
    slots = [int(round((e / 1e6 - st.g0) / 0.025)) for (_w, e, _u, _v) in st.sent]
    k, k1 = n0, n0 + 1
    walls = {int(round((e / 1e6 - st.g0) / 0.025)): w for (w, e, _u, _v) in st.sent}
    assert k in walls and k1 in walls
    assert walls[k] - (st.g0 + k * 0.025) >= 0.028                  # the late frame went out >= ~30 ms late
    assert walls[k1] - (st.g0 + k1 * 0.025) >= 0.004                # and its successor at once, after its own grid time
    assert abs(walls[k1] - walls[k]) < 0.012                        # back to back
    assert len(set(slots)) == len(slots)                            # every slot at most once


def test_dry_run_pattern_cells_print_the_twins_prediction_and_write_the_csv(tmp_path, capsys):
    rc = fb.main(["--dry-run", "--top-stop", "6.0", "--pattern", "both", "--no-wire-check", "--out-dir", str(tmp_path)])
    out = capsys.readouterr().out
    assert rc in (0, 1), out
    assert "frame depth 3/3" in out and "pattern both" in out
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_dryrun_both_*.csv"))))))
    assert len(rows) == 36 and set(rows[0]) == set(fb.CSV_FIELDS)
    by = {(r["pattern"], r["phase"], int(r["delay_ms"]), r["pair_gap_ms"]): r for r in rows}
    # headline cells: 20 ms is clean under both patterns; 30 ms is the cell the rules separate (skip STOPs, catch-up rides)
    for ph in fb.PHASES:
        assert by[("skip", ph, 20, "0.0")]["stop"] == "0" and by[("catchup", ph, 20, "0.0")]["stop"] == "0"
        assert by[("skip", ph, 30, "0.0")]["stop"] == "1" and by[("catchup", ph, 30, "0.0")]["stop"] == "0"
        assert by[("catchup", ph, 30, "3.0")]["stop"] == "0"
    assert all(r["depth"] == "3/3" and r["latch"] == "0" and r["fault"] == "0" for r in rows)


def test_a_bench_pattern_cell_makes_no_fault_delay_call_and_records_the_pair_columns(monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    stroke = fb.BenchStroke(top_stop=6.0)
    st = fb.SetpointStreamer("tcp://127.0.0.1:*").start()
    io = FakeBridgeIO(lambda: st.bound_addr, streamer=lambda: st)
    io.kv.update(fwd_seq="100", fwd_drops_total="0")
    try:
        row = fb.real_cell(io, st, stroke, "slow-top", 30, False, _args("--pattern", "catchup"), "catchup", 0.0)
    finally:
        st.close()
    assert not [e for e in io.events if e[0] == "fault"]               # fault_delay is never used for a pattern cell
    assert row["status"] == "OK" and row["pattern"] == "catchup" and row["depth"] == "3/3"
    assert row["both_forwarded"] == 1 and row["fwd_coalesced"] == 0    # the fake bridge reports no drops
    assert row["pair_gap_actual_ms"] == 0.0 and int(row["pub_frames"]) > 40
    assert row["hand_step_rev"] != "" and row["rearm_ok"] == 1
