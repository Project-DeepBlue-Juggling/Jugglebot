"""The Hand delivery-stall chain, reproduced offline (FW 53 behaviour = FW 54 at frame_knots 3 / committed 3; emit lead 0, newest-only drain).

THE CHAIN.  One setpoint frame is delivered late -> the bridge's newest-only :5557 drain forwards a
successor stamped 50 ms on (one stamp skipped) -> the can-bridge Hand lane runs out of cover (50 ms +
20 ms Hand grace; a C1 stop at 64 ms when the Hand moves up faster than 50 rev/s) -> STOP, hold
latched, the following frames refused as discontinuous -> the host plan walks away -> the Hand
MAX_DEVIATION guard (2.5 rev; latched, it reads the newest REFUSED frame's u0 against the held,
age-extrapolated encoder) counts exceed ticks -> the 10 Hz fault task latches an E-STOP.  These tests
PIN that chain as it is today; they are the reproduction, not a contract: a fix unit that changes the
chain (a lead, a hold, a drain change) changes these numbers on purpose and says so.

TWO BACK ENDS, ONE SCHEDULE (tools/probes/stall_chain_probe.py).  `native` = the REAL leg_interp.cpp +
fault_machine.cpp host-compiled on one fake clock (tests/firmware/native/stall_chain.cpp) -- ground
truth; `twin` = the Python twin, which since FW 54 carries the 10 Hz fault-task latch
(`fault_task_step`) and the 30 ms encoder-freshness gate itself (no probe-side model pieces).  Every pin runs on both; the native one skips without g++.  `test_twin_equals_native`
pins the 405-cell agreement that justifies using the twin for sweeps.

MEASURED RECIPE (2026-11-29, `python tools/probes/stall_chain_probe.py --backend native --phase <p>
--delays 30:84:2 [--off-ms o] [--hold-ms H]`, plus the same through `--backend twin`; stroke = the
probe's QuinticStroke: up 1 -> 9 rev in 0.25 s peak ~59 rev/s, dwell, down 9 -> 1 in 0.5 s peak
-30 rev/s; fault task polled at multiples of 100 ms; plant encoder = command 4 ms ago):

  smallest delay that STOPs (stall starting at the nominal arrival, off 0): peak_up 38 ms (C1 stop,
      v 58.8 rev/s), top_slow 46 ms (C2, v ~0), down 46 ms (C2, v -30); a stall starting 10 ms after
      the nominal arrival needs 54 / 60 / 60 ms;
  STOP -> first counted exceed tick: peak_up 64 ms (64..88 over stall offsets 0..20 ms), down
      106 ms (106..132);  STOP -> E-STOP latch (next 10 Hz poll): peak_up 86..160 ms, down 154..230 ms;
  top_slow: STOPs from 46 ms and resumes with NO refusal for every delay 46..82 (dev_max 0.24 rev);
  largest host-hold latency H (the hold frame lands H ms after the STOP; 1 ms steps, D = 60): peak_up
      63 ms, down 106 ms -- the hold must land before the first exceed tick, and it is quantised by the
      25 ms frame grid.
  twin == native on every cell of 3 phases x 27 delays x 5 offsets (0 diffs; 2026-11-29).

FW 54 RE-MEASUREMENT (2026-11-29, twin with the FW 54 scheduler and stall_chain.cpp rebuilt on the FW 54
leg_interp.cpp, frames sent at N = C = 3): smallest STOPping delay 38 / 46 / 46 ms, largest safe hold
latency 63 (peak_up) / 106 (down) ms, STOP -> first exceed 64 / 106 ms, STOP -> latch 86 / 154 ms, twin ==
native on the same 405 cells (0 diffs): every number above reproduced unchanged.  What deeper frames do to
the chain is tests/firmware/test_stream_stall_twin.py (I-STREAM-1).

Thresholds below are the measured numbers with a stated margin (>= 4 ms on the delay edge, >= 16 ms
on H); none is copied from a brief.
"""
from __future__ import annotations

import os
import sys

import pytest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "tools", "probes"))

import stall_chain_probe as sc  # noqa: E402

try:
    import importlib.util as _iu
    _spec = _iu.spec_from_file_location("cb_native_build", os.path.join(_REPO, "tests", "firmware", "native", "build.py"))
    _b = _iu.module_from_spec(_spec)
    _spec.loader.exec_module(_b)
    _HAVE_GPP = _b.have_gpp()
except Exception:                                   # pragma: no cover
    _HAVE_GPP = False

BACKENDS = ["twin", pytest.param("native", marks=pytest.mark.skipif(not _HAVE_GPP, reason="g++ not available (the Jetson run is authoritative)"))]
J = {ph: sc.frame_for_stop(t) for ph, t in sc.QuinticStroke.PHASES.items()}


def run(phase, delay_ms, backend, hold_ms=None, off_ms=0):
    return sc.run(J[phase], delay_ms, 0, int(off_ms * 1000), "newest", hold_ms, backend=backend)


@pytest.mark.parametrize("backend", BACKENDS)
def test_a_delay_below_the_stop_threshold_makes_no_stop(backend):
    """Peak upward speed: the smallest STOPping delay is 38 ms; 30 ms (8 ms below) and a clean stream do not."""
    for d in (0, 30):
        for off in (0, 10, 20):                     # a later stall start only raises the threshold
            r = run("peak_up", d, backend, off_ms=off)
            assert not r.stop and r.refused == 0 and not r.latched, (d, off, r)


@pytest.mark.parametrize("backend", BACKENDS)
def test_b_a_delay_just_above_the_threshold_stops_refuses_and_trips_the_guard(backend):
    """Peak upward speed, 42 ms (4 ms above 38): C1 STOP at ~59 rev/s, the walking frames are refused, the
    guard counts its first exceed tick ~64 ms after the STOP, and the 10 Hz task latches MAX_DEVIATION
    within the next poll (<= 100 ms later).  A host hold at H = 150 ms is far too late (>63)."""
    r = run("peak_up", 42, backend, hold_ms=150)
    assert r.stop and r.c1 and r.v_stop > 50.0
    assert r.refused >= 1
    assert r.t_exceed_ms is not None and 60.0 <= r.t_exceed_ms <= 70.0       # measured 64, +-4/+6 ms
    assert r.latched and r.t_exceed_ms <= r.t_latch_ms <= r.t_exceed_ms + 100.0
    assert not r.resumed
    # the same without any host hold is the same chain (the hold was too late to matter)
    r0 = run("peak_up", 42, backend)
    assert (r0.stop, r0.c1, r0.latched, r0.t_exceed_ms) == (r.stop, r.c1, r.latched, r.t_exceed_ms)
    # the successor (stamp gap 2 knots) lands within ~10 ms of cover + grace: the C1 stop fired at 64 ms,
    # 6 ms before the 70 ms limit, and the successor arrives at 69 ms (measured -1.0 ms vs 70) at this edge
    assert r.succ_gap_ms == pytest.approx(50.0) and -8.0 < r.succ_late_ms < 12.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_b2_the_down_move_takes_longer_to_trip(backend):
    """Down move (-30 rev/s): C2 STOP from 46 ms; first exceed ~106 ms after the STOP (measured 106..132)."""
    r = run("down", 60, backend)
    assert r.stop and not r.c1 and r.v_stop < -20.0
    assert r.refused >= 1 and r.latched
    assert 100.0 <= r.t_exceed_ms <= 135.0


@pytest.mark.parametrize("backend", BACKENDS)
def test_c_the_same_stall_at_the_slow_top_stops_and_resumes_without_refusal(backend):
    """At the slow top the successor is continuous with the held state: STOP, then a clean resume, no
    refusal, no exceed, no latch -- for every delay from 46 ms (smallest STOP) to 82 ms."""
    for d in (46, 60, 82):
        r = run("top_slow", d, backend)
        assert r.stop and not r.c1, (d, r)
        assert r.refused == 0 and r.t_exceed_ms is None and not r.latched and r.resumed, (d, r)
        assert r.dev_max < 1.0, (d, r.dev_max)                               # measured 0.24 rev


@pytest.mark.parametrize("backend", BACKENDS)
def test_d_a_small_enough_host_hold_avoids_the_latch(backend):
    """A hold frame (constant position at the held position) landing H ms after the STOP is accepted as a
    continuous resume.  Largest safe H measured 63 ms (peak_up) / 106 ms (down): 40 ms and 90 ms are safe
    with >= 16 ms margin, 80 ms and 120 ms are not."""
    for ph, safe, unsafe in (("peak_up", 40, 80), ("down", 90, 120)):
        ok = run(ph, 60, backend, hold_ms=safe)
        assert ok.stop and not ok.latched and ok.resumed and ok.t_exceed_ms is None, (ph, safe, ok)
        bad = run(ph, 60, backend, hold_ms=unsafe)
        assert bad.stop and bad.latched and not bad.resumed, (ph, unsafe, bad)


@pytest.mark.skipif(not _HAVE_GPP, reason="g++ not available")
def test_twin_equals_native():
    """The Python twin + its model pieces reproduce the REAL firmware's chain on a grid (the whole sweep,
    3 phases x 27 delays x 5 offsets, agreed on 2026-11-29); here a 3 x 5 x 2 sample.  A divergence means
    the twin's model pieces (fault task, freshness gate) or the twin itself drifted from leg_interp.cpp."""
    key = lambda r: (r.stop, r.c1, r.refused, r.t_exceed_ms, r.t_latch_ms, r.resumed)
    for ph in J:
        for d in (30, 38, 46, 60, 80):
            for off in (0, 10):
                assert key(run(ph, d, "twin", off_ms=off)) == key(run(ph, d, "native", off_ms=off)), (ph, d, off)
