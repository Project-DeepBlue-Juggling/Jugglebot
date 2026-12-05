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
    assert "INFO Hand group refusal latch" in out and "MAX_DEVIATION latch and no FAULT" in out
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
                hold_started=0, ev_to_hold_ms_ub="", dev_max_rev="0.1", latch=0, fault=0, rearm_ok=1)
    assert fb.verdict([base])[0]
    assert not fb.verdict([dict(base, stop=1, hold_started=1, ev_to_hold_ms_ub="1")])[0]          # STOP at 30
    assert not fb.verdict([dict(base, delay_ms=160, stop=1, hold_started=1, ev_to_hold_ms_ub="40")])[0]  # slow hold
    assert not fb.verdict([dict(base, latch=1)])[0]
    assert not fb.verdict([dict(base, rearm_ok=0)])[0]
    assert fb.verdict([base, dict(base, status="NOT POSSIBLE ON BENCH", latch=1)])[0]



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


class FakeBridgeIO:
    """RosIO stand-in with the bridge's arm pre-check.  ``addr`` is the probe's PUB endpoint."""

    def __init__(self, addr, fault_ok=True, count_delay=True, fault_state_on_stall=None, interrupt_at_move=None):
        self.addr = addr
        self.kv = dict(fb.twin_kv(), fwd_fault_delays="0", fwd_fault_refused="0", fwd_hold_frames="0",
                       fwd_hold_active_hand="0", max_dev_value="0.0000", guard_fault_leg="none")
        self.log = []
        self.events = []
        self.fault_ok, self.count_delay = fault_ok, count_delay
        self.fault_state_on_stall = fault_state_on_stall
        self.interrupt_at_move = interrupt_at_move

    def spin(self, s=0.0):
        time.sleep(s)

    def move_to(self, rev):
        self.events.append(("move_to", time.time(), rev))
        if self.interrupt_at_move == sum(1 for e in self.events if e[0] == "move_to"):
            raise KeyboardInterrupt
        return True, "ARRIVED"

    def arm(self, on):
        t = time.time()
        if not on:
            self.events.append(("disarm", t))
            return True, "disarmed"
        addr = self.addr() if callable(self.addr) else self.addr
        ok = _fresh_sub_gets_a_frame(addr)
        self.events.append(("arm", t, ok))
        return ok, ("armed" if ok else "no setpoint frame on :5557 within 0.5 s")

    def fault_call_async(self, ms):
        self.events.append(("fault", time.time(), ms))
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
    io = FakeBridgeIO(lambda: st.bound_addr)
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
        r1 = fb.real_cell(FakeBridgeIO(lambda: st.bound_addr, fault_ok=False), st, stroke, "peak-up", 30, False, _args())
        r2 = fb.real_cell(FakeBridgeIO(lambda: st.bound_addr, count_delay=False), st, stroke, "peak-up", 30, False, _args())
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


def test_main_grids_stop_at_160_ms_and_the_stale_tail_is_separate():
    for kind, n in (("full", 48), ("reduced", 20)):
        cells = fb.grid(kind)
        assert len(cells) == n and max(d for _p, d, _c in cells) == fb.MAIN_MAX_DELAY_MS == 160
    tail = fb.grid("stale-tail")
    assert [d for _p, d, _c in tail] == [200, 240] and all(d <= fb.FAULT_MAX_MS for _p, d, _c in tail)
    # a tail row (even a faulted one) never enters the main criteria
    ok_row = dict(phase="peak-up", delay_ms=30, plan_change=0, status="OK", stop=0, stop_kind="",
                  hold_started=0, ev_to_hold_ms_ub="", latch=0, fault=0, rearm_ok=1)
    tail_row = dict(ok_row, delay_ms=200, status="STALE-EXPECTED", fault=1, fault_state="SETPOINT_STALE", rearm_ok=0)
    assert fb.verdict([ok_row, tail_row], planned=1)[0]
    assert fb.tail_verdict([tail_row], planned=2)[0]
    assert not fb.tail_verdict([dict(tail_row, status="ABORT")], planned=2)[0]
    assert not fb.tail_verdict([dict(tail_row, status="NO-STALE", fault=0),
                                dict(tail_row, delay_ms=240, status="NO-STALE", fault=0)], planned=2)[0]
    assert fb.main(["--dry-run", "--top-stop", "6.0", "--grid", "stale-tail"]) == 2   # the twin cannot model it


def _free_addr():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return "tcp://127.0.0.1:%d" % port


def test_stale_tail_records_the_expected_fault_and_stops_without_clearing_or_moving(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    addr = _free_addr()
    io = FakeBridgeIO(addr, fault_state_on_stall="SETPOINT_STALE")
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "stale-tail", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    assert rc == 0, out
    assert [e[0] for e in io.events].count("move_to") == 1               # stopped after the first faulted cell
    assert "STALE-EXPECTED" in out and "--tail-cell 2" in out and "/clear_errors" in out
    assert not hasattr(io, "clear_errors")                               # the fake has no clear: never called
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_bench-stale-tail_*.csv"))))))
    assert len(rows) == 1 and rows[0]["status"] == "STALE-EXPECTED" and rows[0]["delay_ms"] == "200"


def test_ctrl_c_writes_the_rows_collected_so_far_and_fails_the_verdict(tmp_path, capsys, monkeypatch):
    monkeypatch.setattr(fb, "END_HOLD_S", 0.2)
    addr = _free_addr()
    io = FakeBridgeIO(addr, interrupt_at_move=2)
    a = fb.parse_args(["--top-stop", "6.0", "--grid", "reduced", "--pub-addr", addr, "--out-dir", str(tmp_path)])
    rc = fb.run_real(a, io=io)
    out = capsys.readouterr().out
    assert rc == 2 and "INTERRUPTED" in out
    assert "(bench, 1 of 20 planned cells, INTERRUPTED): FAIL" in out
    rows = list(csv.DictReader(open(str(next(tmp_path.glob("fw54_bench_stall_bench_*.csv"))))))
    assert len(rows) == 1 and rows[0]["status"] == "OK"
