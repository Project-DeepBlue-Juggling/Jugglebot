"""M4 (plans/active/emitter-process.md § 6): the emitter's catch-up overrun rule against the shipped
skip rule, closed loop on the FW 56 twin with the forwarder's hold logic and the pump's per-step gate,
3 Knots / 3 committed (tools/probes/stall_chain_probe.py `run_m4_cell`; the full table is
`python tools/probes/stall_chain_probe.py --m4`, run 2026-12-11: M4 VERDICT PASS, STOPs catch-up 26 vs
skip 65 over the gap-0 cells, no cell worse than skip).  These are its headline cells, pinned so the
result is reproducible.  Deterministic: no wall clock, no RNG."""

from __future__ import annotations

import os
import sys

import pytest

_REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(_REPO, "tools", "probes"))

import stall_chain_probe as sc  # noqa: E402

HAND, LEGS = 1, 0


def _cell(phase, group, where, d, rule, d2=0.0, gap=0.0):
    return sc.run_m4_cell(phase, group, where, d, rule, d2, gap)


def test_schedule_skip_drops_the_overdue_frame_catch_up_sends_the_newest():
    j = 11
    rel = lambda ev: [((a - sc.T0) / 1000 - j * 25, k - j) for a, k in ev if j - 1 <= k <= j + 3]
    assert rel(sc.emitter_schedule(j, 45, "skip", "post")) == [(-24, -1), (1, 0), (51, 2), (76, 3)]
    assert rel(sc.emitter_schedule(j, 45, "catchup", "post")) == [(-24, -1), (1, 0), (46, 1), (51, 2), (76, 3)]
    # a delay BEFORE the send: the tick's own frame is late under both rules; catch-up adds the next one
    assert rel(sc.emitter_schedule(j, 45, "catchup", "pre")) == [(-24, -1), (46, 0), (46, 1), (51, 2), (76, 3)]
    # one overdue frame per overrun: a 120 ms tick sends index j+4 only (j+1..j+3 dropped)
    ks = [k for _, k in sc.emitter_schedule(j, 120, "catchup", "post")]
    assert ks[ks.index(j) + 1] == j + 4


def test_replay_2026_12_07_overrun_then_late_send_skip_stops_catch_up_does_not():
    """The 662.2 event, reading 2: tick G overran after its send (40 ms), the next waiting tick sent
    8.5 ms late.  Skip: the successor (stamped +50) reaches the forwarder past the C1 prediction line,
    is withheld, the Hand STOPs mid-stroke.  Catch-up: G+25 went out at +41, so the late one is in cover."""
    sk = _cell("peak_up", HAND, "post", 40, "skip", d2=8.5)
    cu = _cell("peak_up", HAND, "post", 40, "catchup", d2=8.5)
    assert sk.stop and sk.kind == "C1_STOP" and sk.withheld >= 1
    assert not sc.m4_bad(cu)


@pytest.mark.parametrize("phase", ["peak_up", "top_slow", "down"])
def test_post_send_overrun_55ms_skip_stops_catch_up_clean(phase):
    for grp in (HAND, LEGS):
        assert _cell(phase, grp, "post", 55, "skip").stop
        assert not sc.m4_bad(_cell(phase, grp, "post", 55, "catchup"))


def test_legs_pre_send_30ms_skip_trips_the_pump_gate_catch_up_does_not():
    """Skip sends frame j 30 ms late then j+2 20 ms later: two Knots inside the pump's one-Knot floor, so
    the pump refuses it and the Legs run out.  Catch-up's j+1 is one Knot: accepted (either drain outcome)."""
    sk = _cell("peak_up", LEGS, "pre", 30, "skip")
    assert sk.pump_rejected >= 1 and sk.stop
    for gap in (0.0, 1.0):
        assert not sc.m4_bad(_cell("peak_up", LEGS, "pre", 30, "catchup", gap=gap))


def test_catch_up_cannot_rescue_a_late_own_frame_or_a_tick_past_the_prediction_line():
    """Reading 1 of 662.2 (one tick blocked about 40 ms BEFORE its send) and a 60 ms post-send overrun at
    peak up (the caught-up frame reaches the forwarder 61 ms after the playing stamp, past the 59 ms C1
    prediction line): both rules lose these cells, identically."""
    for where, d in (("pre", 40), ("post", 60)):
        sk = _cell("peak_up", HAND, where, d, "skip")
        cu = _cell("peak_up", HAND, where, d, "catchup")
        assert sk.stop and cu.stop and sk.kind == cu.kind == "C1_STOP"


def test_no_stop_delay_x_peak_up_hand_is_31ms_closed_loop():
    """The 3-Knot no-STOP delay at the Hand's worst phase with the forwarder in the loop: 31 ms (the
    twin alone gives 38; R2 tests a late frame from 5 ms before the 64 ms C1 decision)."""
    assert sc.m4_x("peak_up", HAND, lo=28, hi=40) == 31
