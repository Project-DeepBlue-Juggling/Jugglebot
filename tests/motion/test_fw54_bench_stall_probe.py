"""tools/probes/fw54_bench_stall.py --dry-run: the FW 54 bench procedure, rehearsed offline.

Deterministic twin (stall_chain_probe.run_closed_loop) plus one real forwarder process on loopback
ephemeral ports (the wire check).  The reduced grid keeps it quick.
"""
from __future__ import annotations

import csv
import os
import sys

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
    for r in rows:
        d, stop = int(r["delay_ms"]), int(r["stop"])
        if d <= 66:
            assert not stop, r                      # 7/4 rides through: no STOP at 30/50/66
        if d >= 240:
            assert stop and r["stop_kind"] in ("C1", "C2"), r      # well past any tolerance
        assert not int(r["latch"]) and not int(r["fault"]), r      # never a latch with the hold on
        if stop:
            assert int(r["hold_started"]) and float(r["ev_to_hold_ms"]) <= fb.HOLD_WITHIN_MS, r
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
                hold_started=0, ev_to_hold_ms="", dev_max_rev="0.1", latch=0, fault=0, rearm_ok=1)
    assert fb.verdict([base])[0]
    assert not fb.verdict([dict(base, stop=1, hold_started=1, ev_to_hold_ms="1")])[0]          # STOP at 30
    assert not fb.verdict([dict(base, delay_ms=240, stop=1, hold_started=1, ev_to_hold_ms="40")])[0]  # slow hold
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
